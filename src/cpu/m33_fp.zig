//! The Cortex-M33's floating point instructions (FPv5, single precision). The arithmetic is
//! `vfp.zig`'s, which the ARM cores use: Thumb-2's encodings of it are ARM's with the condition
//! `0xe`, and the Armv8 additions are the same in both. What is here is what M-profile does its
//! own way: the loads and stores, the moves to and from the core's registers, and VMRS/VMSR.

const std = @import("std");
const vfp = @import("vfp.zig");

const Fault = error{Fault};

/// Runs the floating point instruction `hw1`, `hw2` (coprocessor 10 or 11) for `ex`, a
/// `m33_thumb` executor.
pub fn execute(comptime Exec: type, ex: *Exec, hw1: u16, hw2: u16) Fault!void {
    const cpu = ex.core();
    const fpu = &cpu.fpu;
    const inst = (@as(u32, hw1) << 16) | hw2;
    const double = hw2 & (1 << 8) != 0;

    if (hw1 >> 8 == 0xfe) {
        // VSEL, VMAXNM, VMINNM, VRINT{A,N,P,M}, VCVT{A,N,P,M}: single precision only
        if (double or !vfp.executeArmv8(fpu, inst, cpu.apsr)) return cpu.raise(.undefinstr);
        return;
    }

    if (hw1 & 0xfe00 == 0xec00) {
        const rn: u4 = @truncate(hw1);
        const op: u5 = @truncate(hw1 >> 4);
        if (op & 0b11110 == 0b00100) {
            // VMOV two core registers to or from two singles, or a double
            const rt: u4 = @truncate(hw2 >> 12);
            const rt2 = rn;
            const m: u5 = @truncate(((hw2 & 0xf) << 1) | ((hw2 >> 5) & 1));
            const first: u5 = if (double) @truncate((hw2 & 0xf) << 1) else m;
            if (double and hw2 & (1 << 5) != 0) return cpu.raise(.undefinstr);
            if (first == 31) return cpu.raise(.undefinstr);
            if (op & 1 != 0) {
                cpu.r[rt] = fpu.s[first];
                cpu.r[rt2] = fpu.s[first + 1];
            } else {
                fpu.s[first] = cpu.r[rt];
                fpu.s[first + 1] = cpu.r[rt2];
            }
            return;
        }
        if (op & 0b11110 == 0b00010 and hw2 & 0xefff == 0x0a00) {
            // VLSTM, VLLDM: the Non-secure FP state around a call into it; with no Non-secure
            // code, there is none to keep
            return;
        }
        // VLDR, VSTR, VLDM, VSTM, VPUSH, VPOP
        const p = op & 0b10000 != 0;
        const u = op & 0b01000 != 0;
        const w = op & 0b00010 != 0;
        const load = op & 0b00001 != 0;
        const imm8: u32 = hw2 & 0xff;
        const d: u5 = if (double)
            @truncate(((hw2 >> 12) & 0xf) << 1)
        else
            @truncate((((hw2 >> 12) & 0xf) << 1) | ((hw1 >> 6) & 1));
        if (double and hw1 & (1 << 6) != 0) return cpu.raise(.undefinstr);
        const base = if (rn == 15) cpu.reg(15) & ~@as(u32, 3) else cpu.r[rn];
        if (p and !w) {
            // VLDR, VSTR
            const addr = if (u) base +% imm8 * 4 else base -% imm8 * 4;
            const words: u32 = if (double) 2 else 1;
            for (0..words) |i| {
                const a = addr +% @as(u32, @intCast(i)) * 4;
                if (load) fpu.s[d + i] = try ex.fpLoad(a) else try ex.fpStore(a, fpu.s[d + i]);
            }
            return;
        }
        // VLDM, VSTM: increment after, or decrement before with writeback (VPUSH, VPOP)
        if (p == u or (p and !w)) return cpu.raise(.undefinstr);
        const count = imm8; // in words; FLDMX's odd count moves one more word than it names
        if (count == 0 or d + (if (double) count & ~@as(u32, 1) else count) > 32) return cpu.raise(.undefinstr);
        const regs = if (double) count & ~@as(u32, 1) else count;
        var addr = if (u) base else base -% count * 4;
        for (0..regs) |i| {
            if (load) fpu.s[d + i] = try ex.fpLoad(addr) else try ex.fpStore(addr, fpu.s[d + i]);
            addr +%= 4;
        }
        if (w) cpu.r[rn] = if (u) base +% count * 4 else base -% count * 4;
        return;
    }

    if (hw1 & 0xff00 == 0xee00 and hw2 & (1 << 4) != 0) {
        const rt: u4 = @truncate(hw2 >> 12);
        const load = hw1 & (1 << 4) != 0;
        const op: u3 = @truncate(hw1 >> 5);
        if (op == 0b111 and !double) {
            // VMRS, VMSR: FPSCR, or (VMRS to the PC) its flags to APSR's
            if (hw1 & 0xf != 1) return cpu.raise(.undefinstr);
            if (!load) {
                fpu.fpscr = cpu.r[rt] & 0xf7c0_009f;
            } else if (rt == 15) {
                cpu.apsr = (cpu.apsr & 0x0fff_ffff) | (fpu.fpscr & 0xf000_0000);
            } else {
                cpu.r[rt] = fpu.fpscr;
            }
            return;
        }
        if (op == 0b000 and !double) {
            // VMOV between a core register and a single
            const n: u5 = @truncate(((hw1 & 0xf) << 1) | ((hw2 >> 7) & 1));
            if (load) cpu.r[rt] = fpu.s[n] else fpu.s[n] = cpu.r[rt];
            return;
        }
        if (op & 0b110 == 0 and double and hw2 & 0x6f == 0) {
            // VMOV between a core register and half of a double (Dd[x])
            const n: u5 = @truncate((((hw1 & 0xf) | ((hw2 >> 3) & 0x10)) << 1) | ((hw1 >> 5) & 1));
            if (load) cpu.r[rt] = fpu.s[n] else fpu.s[n] = cpu.r[rt];
            return;
        }
        return cpu.raise(.undefinstr);
    }

    if (hw1 & 0xff00 == 0xee00) {
        // Data processing, as ARM's: single precision only (FPv5-SP)
        if (double) return cpu.raise(.undefinstr);
        // VCVT.F64.F32 is encoded on its single source
        if (hw1 & 0x00bf == 0x00b7 and hw2 & 0x00c0 == 0x00c0) return cpu.raise(.undefinstr);
        fpu.executeDataProc(0xe000_0000 | (inst & 0x0fff_ffff));
        return;
    }
    return cpu.raise(.undefinstr);
}
