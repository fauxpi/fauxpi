//! Thumb and Thumb-2 (T32): the instructions of the Cortex-M33 (Armv8-M Mainline with the DSP
//! extension) and of the Cortex-A53 in AArch32's Thumb state, decoded as the Architecture
//! Reference Manuals lay them out. What they do is shared with the ARM cores where the operations
//! are the same: the shifter, add with carry, the conditions and CRC32 (`decoder.zig`), and the
//! DSP and bitfield instructions (re-encoded as their ARM forms for `decoder.executeMedia`).
//!
//! What differs between the profiles goes to the core (`Core`, passed to `execute`), which has:
//! - `r: *[16]u32` and `psr: *u32` (the flags, as a CPSR has them) fields;
//! - `profile`: `.m` or `.a` (the encodings only one has, such as TT or LDREXD);
//! - `read`, `write(T, addr, unprivileged)`, `readAligned`, `writeAligned` (for LDM, LDRD and the
//!   like, which must be aligned), `loadExclusive`, `storeExclusive` (whether it stored) and
//!   `clearExclusive`;
//! - `branchWritePc(v)`: an interworking branch (BX, BLX, LDR PC, POP PC), giving where to go;
//! - `inItBlock()` and `setItState(it)`;
//! - `undefinedInstruction()`, `udf(imm)`, `svc(imm)`, `bkpt(imm)`, `hlt(imm)`,
//!   `hint(op)`, `barrier(op)`, `misc16(hw)` (CPS, SETEND), `system32(hw1, hw2)` (MSR, MRS,
//!   CPS.W, exception returns, SRS, RFE: an address to go to, if it branches),
//!   `coprocessor(hw1, hw2)` (and the FPU and Advanced SIMD), `divideByZero()` and
//!   `cycles(n)`.
//!
//! An error is an exception the core has taken (or pended): the instruction does not finish.

const std = @import("std");
const dec = @import("decoder.zig");

pub const Profile = enum { m, a };

const Fault = error{Fault};

/// ThumbExpandImm_C: a modified immediate's value and carry out.
pub fn thumbExpandImmC(imm12: u12, carry_in: u1) dec.ShiftResult {
    if (imm12 >> 10 == 0) {
        const b: u32 = imm12 & 0xff;
        const v: u32 = switch (@as(u2, @truncate(imm12 >> 8))) {
            0 => b,
            1 => (b << 16) | b,
            2 => (b << 24) | (b << 8),
            3 => (b << 24) | (b << 16) | (b << 8) | b,
        };
        return .{ .val = v, .carry = carry_in };
    }
    const unrotated: u32 = 0x80 | (imm12 & 0x7f);
    const v = std.math.rotr(u32, unrotated, @as(u32, imm12 >> 7));
    return .{ .val = v, .carry = @truncate(v >> 31) };
}

fn signExtend(v: u32, comptime bits: u5) u32 {
    const shift: u5 = 32 - @as(u6, bits);
    return @bitCast(@as(i32, @bitCast(v << shift)) >> shift);
}

fn signedSat(v: i64, n: u6) struct { value: u32, sat: bool } {
    const max: i64 = (@as(i64, 1) << @intCast(n - 1)) - 1;
    const min: i64 = -(@as(i64, 1) << @intCast(n - 1));
    if (v > max) return .{ .value = @truncate(@as(u64, @bitCast(max))), .sat = true };
    if (v < min) return .{ .value = @truncate(@as(u64, @bitCast(min))), .sat = true };
    return .{ .value = @truncate(@as(u64, @bitCast(v))), .sat = false };
}

/// An ARM media instruction (`cond 011 op1 .... op2 1 ....`), for `decoder.executeMedia`.
fn armMedia(op1: u5, op2: u3, fields: u32) u32 {
    return 0xe000_0000 | (0b011 << 25) | (@as(u32, op1) << 20) | (@as(u32, op2) << 5) | (1 << 4) | fields;
}

/// Whether `hw1` is the first halfword of a 32-bit instruction.
pub inline fn is32(hw1: u16) bool {
    return hw1 >> 11 >= 0b11101;
}

/// Runs the instruction `hw1` (and `hw2`, for a 32-bit one) at `pc`; the address of the next to
/// run.
pub fn execute(comptime Core: type, core: *Core, hw1: u16, hw2: u16, pc: u32) Fault!u32 {
    var ex: Exec(Core) = .{ .core = core, .pc = pc, .next = pc +% @as(u32, if (is32(hw1)) 4 else 2) };
    if (is32(hw1)) try ex.exec32(hw1, hw2) else try ex.exec16(hw1);
    return ex.next;
}

fn Exec(comptime Core: type) type {
    return struct {
        const Self = @This();
        const profile: Profile = Core.profile;
        core: *Core,
        /// The instruction's address.
        pc: u32,
        /// Where to go next: the following instruction, unless the instruction branches.
        next: u32,

        /// Register `n`; the PC reads as the instruction's address plus 4.
        inline fn reg(self: *Self, n: u4) u32 {
            return if (n == 15) self.pc +% 4 else self.core.r[n];
        }

        inline fn carryFlag(self: *Self) u1 {
            return @truncate(self.core.psr.* >> 29);
        }

        inline fn conditionPassed(self: *Self, cond: u4) bool {
            return dec.checkCond(cond, self.core.psr.*);
        }

        inline fn branched(self: *Self) void {
            self.core.cycles(1);
        }

        /// Writes `v` to register `d`; to the PC it is a plain branch (ALUWritePC, BranchWritePC).
        fn setReg(self: *Self, d: u4, v: u32) void {
            if (d == 15) {
                self.next = v & ~@as(u32, 1);
                self.branched();
            } else {
                self.core.r[d] = v;
            }
        }

        /// LoadWritePC and BXWritePC: an interworking branch (or exception return).
        fn loadPc(self: *Self, v: u32) Fault!void {
            self.next = try self.core.branchWritePc(v);
            self.branched();
        }

        fn setNz(self: *Self, v: u32) void {
            const nz: u32 = (v & 0x8000_0000) | (@as(u32, @intFromBool(v == 0)) << 30);
            self.core.psr.* = (self.core.psr.* & 0x3fff_ffff) | nz;
        }

        fn setNzc(self: *Self, v: u32, c: u1) void {
            self.setNz(v);
            self.core.psr.* = (self.core.psr.* & ~dec.PsrFlags.C) | (@as(u32, c) << 29);
        }

        fn setNzcv(self: *Self, r: dec.AddSubResult) void {
            const f = (@as(u32, r.n) << 31) | (@as(u32, r.z) << 30) | (@as(u32, r.c) << 29) | (@as(u32, r.v) << 28);
            self.core.psr.* = (self.core.psr.* & 0x0fff_ffff) | f;
        }

        fn setQ(self: *Self) void {
            self.core.psr.* |= dec.PsrFlags.Q;
        }

        /// Runs an ARM media instruction's operation (see `armMedia`).
        fn media(self: *Self, arm: u32, n: u32, m: u32, d: u32, a: u32) Fault!u32 {
            return dec.executeMedia(arm, n, m, d, a, self.core.psr) orelse self.undefined_();
        }

        fn undefined_(self: *Self) Fault {
            return self.core.undefinedInstruction();
        }

        fn load(self: *Self, comptime T: type, addr: u32) Fault!T {
            self.core.cycles(1);
            return self.core.read(T, addr, false);
        }

        fn store(self: *Self, comptime T: type, addr: u32, v: T) Fault!void {
            self.core.cycles(1);
            return self.core.write(T, addr, v, false);
        }

        /// Whether a 16-bit data processing instruction sets the flags (it does outside an IT
        /// block).
        fn setflags16(self: *Self) bool {
            return !self.core.inItBlock();
        }

        // ================================ 16-bit ==============================================

        fn exec16(self: *Self, hw: u16) Fault!void {
            const cpu = self.core;
            switch (hw >> 12) {
                0x0, 0x1 => {
                    const op: u2 = @truncate(hw >> 11);
                    const rd: u4 = @truncate(hw & 7);
                    const rm: u4 = @truncate((hw >> 3) & 7);
                    if (op == 3) {
                        // ADD/SUB register or 3-bit immediate
                        const rn = rm;
                        const operand: u32 = if (hw & (1 << 10) != 0) (hw >> 6) & 7 else cpu.r[(hw >> 6) & 7];
                        const sub = hw & (1 << 9) != 0;
                        const r = if (sub) dec.addWithCarry(cpu.r[rn], ~operand, 1) else dec.addWithCarry(cpu.r[rn], operand, 0);
                        cpu.r[rd] = r.val;
                        if (self.setflags16()) self.setNzcv(r);
                        return;
                    }
                    // LSL/LSR/ASR immediate
                    const r = dec.barrelShiftImm(cpu.r[rm], op, @truncate(hw >> 6), self.carryFlag());
                    cpu.r[rd] = r.val;
                    if (self.setflags16()) self.setNzc(r.val, r.carry);
                },
                0x2, 0x3 => {
                    const rdn: u4 = @truncate((hw >> 8) & 7);
                    const imm: u32 = hw & 0xff;
                    switch (@as(u2, @truncate(hw >> 11))) {
                        0 => {
                            cpu.r[rdn] = imm;
                            if (self.setflags16()) self.setNz(imm);
                        },
                        1 => self.setNzcv(dec.addWithCarry(cpu.r[rdn], ~imm, 1)),
                        2 => {
                            const r = dec.addWithCarry(cpu.r[rdn], imm, 0);
                            cpu.r[rdn] = r.val;
                            if (self.setflags16()) self.setNzcv(r);
                        },
                        3 => {
                            const r = dec.addWithCarry(cpu.r[rdn], ~imm, 1);
                            cpu.r[rdn] = r.val;
                            if (self.setflags16()) self.setNzcv(r);
                        },
                    }
                },
                0x4 => {
                    if (hw & (1 << 11) != 0) {
                        // LDR literal
                        const rt: u4 = @truncate((hw >> 8) & 7);
                        const addr = (self.reg(15) & ~@as(u32, 3)) + (@as(u32, hw & 0xff) << 2);
                        cpu.r[rt] = try self.load(u32, addr);
                    } else if (hw & (1 << 10) == 0) {
                        try self.dataProc16(hw);
                    } else {
                        try self.special16(hw);
                    }
                },
                0x5 => {
                    const rt: u4 = @truncate(hw & 7);
                    const rn: u4 = @truncate((hw >> 3) & 7);
                    const rm: u4 = @truncate((hw >> 6) & 7);
                    const addr = cpu.r[rn] +% cpu.r[rm];
                    switch (@as(u3, @truncate(hw >> 9))) {
                        0 => try self.store(u32, addr, cpu.r[rt]),
                        1 => try self.store(u16, addr, @truncate(cpu.r[rt])),
                        2 => try self.store(u8, addr, @truncate(cpu.r[rt])),
                        3 => cpu.r[rt] = signExtend(try self.load(u8, addr), 8),
                        4 => cpu.r[rt] = try self.load(u32, addr),
                        5 => cpu.r[rt] = try self.load(u16, addr),
                        6 => cpu.r[rt] = try self.load(u8, addr),
                        7 => cpu.r[rt] = signExtend(try self.load(u16, addr), 16),
                    }
                },
                0x6, 0x7, 0x8 => {
                    const rt: u4 = @truncate(hw & 7);
                    const rn: u4 = @truncate((hw >> 3) & 7);
                    const imm5: u32 = (hw >> 6) & 0x1f;
                    const is_load = hw & (1 << 11) != 0;
                    switch (hw >> 12) {
                        0x6 => {
                            const addr = cpu.r[rn] +% (imm5 << 2);
                            if (is_load) cpu.r[rt] = try self.load(u32, addr) else try self.store(u32, addr, cpu.r[rt]);
                        },
                        0x7 => {
                            const addr = cpu.r[rn] +% imm5;
                            if (is_load) cpu.r[rt] = try self.load(u8, addr) else try self.store(u8, addr, @truncate(cpu.r[rt]));
                        },
                        else => {
                            const addr = cpu.r[rn] +% (imm5 << 1);
                            if (is_load) cpu.r[rt] = try self.load(u16, addr) else try self.store(u16, addr, @truncate(cpu.r[rt]));
                        },
                    }
                },
                0x9 => {
                    const rt: u4 = @truncate((hw >> 8) & 7);
                    const addr = cpu.r[13] +% (@as(u32, hw & 0xff) << 2);
                    if (hw & (1 << 11) != 0) cpu.r[rt] = try self.load(u32, addr) else try self.store(u32, addr, cpu.r[rt]);
                },
                0xa => {
                    const rd: u4 = @truncate((hw >> 8) & 7);
                    const imm: u32 = @as(u32, hw & 0xff) << 2;
                    cpu.r[rd] = if (hw & (1 << 11) != 0) cpu.r[13] +% imm else (self.reg(15) & ~@as(u32, 3)) +% imm;
                },
                0xb => try self.misc16(hw),
                0xc => {
                    const rn: u4 = @truncate((hw >> 8) & 7);
                    const list: u16 = hw & 0xff;
                    var addr = cpu.r[rn];
                    if (list == 0) return self.undefined_();
                    if (hw & (1 << 11) != 0) {
                        // LDM: writes back unless the base is loaded
                        var i: u4 = 0;
                        while (i < 8) : (i += 1) {
                            if (list & (@as(u16, 1) << i) == 0) continue;
                            cpu.r[i] = try self.loadWord(addr);
                            addr +%= 4;
                        }
                        if (list & (@as(u16, 1) << rn) == 0) cpu.r[rn] = addr;
                    } else {
                        var i: u4 = 0;
                        while (i < 8) : (i += 1) {
                            if (list & (@as(u16, 1) << i) == 0) continue;
                            try self.storeWord(addr, cpu.r[i]);
                            addr +%= 4;
                        }
                        cpu.r[rn] = addr;
                    }
                },
                0xd => {
                    const cond: u4 = @truncate(hw >> 8);
                    if (cond == 0xe) return cpu.udf(hw & 0xff);
                    if (cond == 0xf) return cpu.svc(@truncate(hw));
                    if (self.conditionPassed(cond)) {
                        self.next = self.reg(15) +% signExtend(@as(u32, hw & 0xff) << 1, 9);
                        self.branched();
                    }
                },
                0xe => {
                    // B (unconditional)
                    self.next = self.reg(15) +% signExtend(@as(u32, hw & 0x7ff) << 1, 12);
                    self.branched();
                },
                else => return self.undefined_(),
            }
        }

        fn loadWord(self: *Self, addr: u32) Fault!u32 {
            self.core.cycles(1);
            return self.core.readAligned(addr);
        }

        fn storeWord(self: *Self, addr: u32, v: u32) Fault!void {
            self.core.cycles(1);
            return self.core.writeAligned(addr, v);
        }

        fn dataProc16(self: *Self, hw: u16) Fault!void {
            const cpu = self.core;
            const rdn: u4 = @truncate(hw & 7);
            const rm: u4 = @truncate((hw >> 3) & 7);
            const a = cpu.r[rdn];
            const b = cpu.r[rm];
            const sf = self.setflags16();
            const c = self.carryFlag();
            switch (@as(u4, @truncate(hw >> 6))) {
                0x0 => self.logic16(rdn, a & b, c, sf),
                0x1 => self.logic16(rdn, a ^ b, c, sf),
                0x2, 0x3, 0x4, 0x7 => {
                    const kind: u2 = switch (@as(u4, @truncate(hw >> 6))) {
                        0x2 => 0,
                        0x3 => 1,
                        0x4 => 2,
                        else => 3,
                    };
                    const r = dec.barrelShiftReg(a, kind, @truncate(b), c);
                    self.logic16(rdn, r.val, r.carry, sf);
                },
                0x5 => self.arith16(rdn, dec.addWithCarry(a, b, c), sf),
                0x6 => self.arith16(rdn, dec.addWithCarry(a, ~b, c), sf),
                0x8 => self.setNzc(a & b, c), // TST
                0x9 => self.arith16(rdn, dec.addWithCarry(~b, 0, 1), sf), // RSB #0
                0xa => self.setNzcv(dec.addWithCarry(a, ~b, 1)), // CMP
                0xb => self.setNzcv(dec.addWithCarry(a, b, 0)), // CMN
                0xc => self.logic16(rdn, a | b, c, sf),
                0xd => {
                    const v = a *% b;
                    cpu.r[rdn] = v;
                    if (sf) self.setNz(v);
                },
                0xe => self.logic16(rdn, a & ~b, c, sf),
                0xf => self.logic16(rdn, ~b, c, sf),
            }
        }

        fn logic16(self: *Self, rd: u4, v: u32, c: u1, sf: bool) void {
            self.core.r[rd] = v;
            if (sf) self.setNzc(v, c);
        }

        fn arith16(self: *Self, rd: u4, r: dec.AddSubResult, sf: bool) void {
            self.core.r[rd] = r.val;
            if (sf) self.setNzcv(r);
        }

        fn special16(self: *Self, hw: u16) Fault!void {
            const cpu = self.core;
            const rm: u4 = @truncate((hw >> 3) & 0xf);
            const rdn: u4 = @truncate((hw & 7) | ((hw >> 4) & 8));
            switch (@as(u2, @truncate(hw >> 8))) {
                0 => {
                    // ADD (high registers)
                    const v = self.reg(rdn) +% self.reg(rm);
                    if (rdn == 15) {
                        self.next = v & ~@as(u32, 1);
                        self.branched();
                    } else cpu.r[rdn] = v;
                },
                1 => self.setNzcv(dec.addWithCarry(self.reg(rdn), ~self.reg(rm), 1)),
                2 => {
                    const v = self.reg(rm);
                    if (rdn == 15) {
                        self.next = v & ~@as(u32, 1);
                        self.branched();
                    } else cpu.r[rdn] = v;
                },
                3 => {
                    const target = self.reg(rm);
                    if (hw & (1 << 7) != 0) {
                        // BLX register
                        const ret = self.next | 1;
                        try self.loadPc(target);
                        cpu.r[14] = ret;
                    } else {
                        try self.loadPc(target);
                    }
                },
            }
        }

        fn misc16(self: *Self, hw: u16) Fault!void {
            const cpu = self.core;
            switch (@as(u4, @truncate(hw >> 8))) {
                0x0 => {
                    const imm: u32 = @as(u32, hw & 0x7f) << 2;
                    cpu.r[13] = if (hw & 0x80 != 0) cpu.r[13] -% imm else cpu.r[13] +% imm;
                },
                0x1, 0x3, 0x9, 0xb => {
                    // CBZ/CBNZ
                    const rn: u4 = @truncate(hw & 7);
                    const imm: u32 = (@as(u32, (hw >> 3) & 0x1f) << 1) | (@as(u32, (hw >> 9) & 1) << 6);
                    const nonzero = hw & (1 << 11) != 0;
                    if ((cpu.r[rn] != 0) == nonzero) {
                        self.next = self.reg(15) +% imm;
                        self.branched();
                    }
                },
                0x2 => {
                    const rd: u4 = @truncate(hw & 7);
                    const m = cpu.r[(hw >> 3) & 7];
                    cpu.r[rd] = switch (@as(u2, @truncate(hw >> 6))) {
                        0 => signExtend(m & 0xffff, 16),
                        1 => signExtend(m & 0xff, 8),
                        2 => m & 0xffff,
                        3 => m & 0xff,
                    };
                },
                0x4, 0x5 => {
                    // PUSH
                    const list: u16 = (hw & 0xff) | (if (hw & 0x100 != 0) @as(u16, 1 << 14) else 0);
                    if (list == 0) return self.undefined_();
                    var addr = cpu.r[13] -% 4 * @as(u32, @popCount(list));
                    const start = addr;
                    var i: u5 = 0;
                    while (i < 16) : (i += 1) {
                        if (list & (@as(u16, 1) << @intCast(i)) == 0) continue;
                        try self.storeWord(addr, cpu.r[i]);
                        addr +%= 4;
                    }
                    cpu.r[13] = start;
                },
                0x6 => return cpu.misc16(hw), // CPS, SETEND
                0xa => {
                    const rd: u4 = @truncate(hw & 7);
                    const m = cpu.r[(hw >> 3) & 7];
                    switch (@as(u2, @truncate(hw >> 6))) {
                        0 => cpu.r[rd] = @byteSwap(m),
                        1 => cpu.r[rd] = ((m & 0xff00ff00) >> 8) | ((m & 0x00ff00ff) << 8),
                        2 => return cpu.hlt(@truncate(hw & 0x3f)),
                        3 => cpu.r[rd] = signExtend(@as(u32, @byteSwap(@as(u16, @truncate(m)))), 16),
                    }
                },
                0xc, 0xd => {
                    // POP
                    const list: u16 = (hw & 0xff) | (if (hw & 0x100 != 0) @as(u16, 1 << 15) else 0);
                    if (list == 0) return self.undefined_();
                    var addr = cpu.r[13];
                    var pc_value: ?u32 = null;
                    var i: u5 = 0;
                    while (i < 16) : (i += 1) {
                        if (list & (@as(u16, 1) << @intCast(i)) == 0) continue;
                        const v = try self.loadWord(addr);
                        addr +%= 4;
                        if (i == 15) pc_value = v else cpu.r[i] = v;
                    }
                    cpu.r[13] = addr;
                    if (pc_value) |v| try self.loadPc(v);
                },
                0xe => return cpu.bkpt(@truncate(hw)),
                0xf => {
                    if (hw & 0xf != 0) {
                        // IT
                        if (cpu.inItBlock() or hw & 0xf0 == 0xf0) return self.undefined_();
                        cpu.setItState(@truncate(hw));
                        return;
                    }
                    // NOP, YIELD, WFE, WFI, SEV, SEVL
                    cpu.hint(@as(u4, @truncate(hw >> 4)));
                },
                else => return self.undefined_(),
            }
        }

        // ================================ 32-bit ==============================================

        fn exec32(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const op1: u2 = @truncate(hw1 >> 11);
            const op2: u7 = @truncate(hw1 >> 4);
            switch (op1) {
                1 => {
                    if (op2 & 0b1100100 == 0) return self.loadStoreMultiple(hw1, hw2);
                    if (op2 & 0b1100100 == 0b0000100) return self.loadStoreDualExclusive(hw1, hw2);
                    if (op2 & 0b1100000 == 0b0100000) return self.dataProcShiftedReg(hw1, hw2);
                    return self.coprocessor(hw1, hw2);
                },
                2 => {
                    if (hw2 & 0x8000 != 0) return self.branchMisc(hw1, hw2);
                    if (op2 & 0b0100000 == 0) return self.dataProcModifiedImm(hw1, hw2);
                    return self.dataProcPlainImm(hw1, hw2);
                },
                3 => {
                    if (op2 & 0b1000000 != 0) return self.coprocessor(hw1, hw2);
                    if (op2 & 0b1110001 == 0) return self.storeSingle(hw1, hw2);
                    if (op2 & 0b1100111 == 0b0000001) return self.loadSingle(hw1, hw2, u8);
                    if (op2 & 0b1100111 == 0b0000011) return self.loadSingle(hw1, hw2, u16);
                    if (op2 & 0b1100111 == 0b0000101) return self.loadSingle(hw1, hw2, u32);
                    if (op2 & 0b1110000 == 0b0100000) return self.dataProcReg(hw1, hw2);
                    if (op2 & 0b1111000 == 0b0110000) return self.multiply(hw1, hw2);
                    if (op2 & 0b1111000 == 0b0111000) return self.longMultiply(hw1, hw2);
                    return self.undefined_();
                },
                0 => return self.undefined_(),
            }
        }

        fn loadStoreMultiple(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const rn: u4 = @truncate(hw1);
            const is_load = hw1 & (1 << 4) != 0;
            const wback = hw1 & (1 << 5) != 0;
            const op: u2 = @truncate(hw1 >> 7);
            const list: u16 = hw2;
            const count: u32 = @popCount(list);
            if (op != 1 and op != 2) {
                // SRS, RFE: A-profile's
                if (profile == .m) return self.undefined_();
                if (try cpu.system32(hw1, hw2)) |target| self.next = target;
                return;
            }
            const increment = op == 1;
            var addr = if (increment) cpu.r[rn] else cpu.r[rn] -% 4 * count;
            const final = if (increment) cpu.r[rn] +% 4 * count else cpu.r[rn] -% 4 * count;
            if (is_load) {
                var pc_value: ?u32 = null;
                var i: u5 = 0;
                while (i < 16) : (i += 1) {
                    if (list & (@as(u16, 1) << @intCast(i)) == 0) continue;
                    const v = try self.loadWord(addr);
                    addr +%= 4;
                    if (i == 15) pc_value = v else cpu.r[i] = v;
                }
                if (wback and list & (@as(u16, 1) << rn) == 0) cpu.r[rn] = final;
                if (pc_value) |v| try self.loadPc(v);
            } else {
                var i: u5 = 0;
                while (i < 16) : (i += 1) {
                    if (list & (@as(u16, 1) << @intCast(i)) == 0) continue;
                    try self.storeWord(addr, self.reg(@intCast(i)));
                    addr +%= 4;
                }
                if (wback) cpu.r[rn] = final;
            }
        }

        fn loadStoreDualExclusive(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const rn: u4 = @truncate(hw1);
            const rt: u4 = @truncate(hw2 >> 12);
            const rt2: u4 = @truncate(hw2 >> 8);
            const op1: u2 = @truncate(hw1 >> 7);
            const op2: u2 = @truncate(hw1 >> 4);
            const op3: u4 = @truncate(hw2 >> 4);
            if (profile == .m and hw1 == 0xe97f and hw2 == 0xe97f) return; // SG: already Secure
            if (op1 == 0 and op2 == 0) {
                if (profile == .m and rt == 15 and hw2 & 0x3f == 0) {
                    // TT, TTT, TTA, TTAT: the address's attributes (all Secure, no MPU regions)
                    cpu.r[rt2] = 0x0040_0000; // S
                    return;
                }
                // STREX
                const addr = cpu.r[rn] +% (@as(u32, hw2 & 0xff) << 2);
                cpu.r[rt2] = try self.storeExclusive(u32, addr, cpu.r[rt]);
                return;
            }
            if (op1 == 0 and op2 == 1) {
                // LDREX
                const addr = cpu.r[rn] +% (@as(u32, hw2 & 0xff) << 2);
                cpu.r[rt] = try self.loadExclusive(u32, addr);
                return;
            }
            if ((op1 & 2 == 0 and op2 & 2 != 0) or (op1 & 2 != 0)) {
                // LDRD/STRD (immediate, and literal)
                const p = hw1 & (1 << 8) != 0;
                const u = hw1 & (1 << 7) != 0;
                const w = hw1 & (1 << 5) != 0;
                const imm: u32 = @as(u32, hw2 & 0xff) << 2;
                const base = if (rn == 15) self.reg(15) & ~@as(u32, 3) else cpu.r[rn];
                const offset_addr = if (u) base +% imm else base -% imm;
                const addr = if (p) offset_addr else base;
                if (hw1 & (1 << 4) != 0) {
                    const a = try self.loadWord(addr);
                    const b = try self.loadWord(addr +% 4);
                    cpu.r[rt] = a;
                    cpu.r[rt2] = b;
                } else {
                    try self.storeWord(addr, cpu.r[rt]);
                    try self.storeWord(addr +% 4, cpu.r[rt2]);
                }
                if (w) cpu.r[rn] = offset_addr;
                return;
            }
            if (op1 == 1 and op2 == 0) {
                // STREXB/H, STLB/H, STL, STLEXB/H, STLEX
                const rd: u4 = @truncate(hw2);
                const addr = cpu.r[rn];
                switch (op3) {
                    0b0100 => cpu.r[rd] = try self.storeExclusive(u8, addr, @truncate(cpu.r[rt])),
                    0b0101 => cpu.r[rd] = try self.storeExclusive(u16, addr, @truncate(cpu.r[rt])),
                    0b0111, 0b1111 => {
                        // STREXD, STLEXD: A-profile's
                        if (profile == .m) return self.undefined_();
                        cpu.r[rd] = try self.storeExclusive(u64, addr, (@as(u64, cpu.r[rt2]) << 32) | cpu.r[rt]);
                    },
                    0b1000 => try self.store(u8, addr, @truncate(cpu.r[rt])),
                    0b1001 => try self.store(u16, addr, @truncate(cpu.r[rt])),
                    0b1010 => try self.store(u32, addr, cpu.r[rt]),
                    0b1100 => cpu.r[rd] = try self.storeExclusive(u8, addr, @truncate(cpu.r[rt])),
                    0b1101 => cpu.r[rd] = try self.storeExclusive(u16, addr, @truncate(cpu.r[rt])),
                    0b1110 => cpu.r[rd] = try self.storeExclusive(u32, addr, cpu.r[rt]),
                    else => return self.undefined_(),
                }
                return;
            }
            if (op1 == 1 and op2 == 1) {
                const addr = cpu.r[rn];
                switch (op3) {
                    0b0000, 0b0001 => {
                        // TBB, TBH
                        const rm: u4 = @truncate(hw2);
                        const base = self.reg(rn);
                        const half: u32 = if (op3 == 0) try self.load(u8, base +% cpu.r[rm]) else try self.load(u16, base +% (cpu.r[rm] << 1));
                        self.next = self.reg(15) +% 2 * half;
                        self.branched();
                    },
                    0b0100 => cpu.r[rt] = try self.loadExclusive(u8, addr),
                    0b0101 => cpu.r[rt] = try self.loadExclusive(u16, addr),
                    0b0111, 0b1111 => {
                        // LDREXD, LDAEXD: A-profile's
                        if (profile == .m) return self.undefined_();
                        const v = try cpu.loadExclusive(u64, addr);
                        cpu.r[rt] = @truncate(v);
                        cpu.r[rt2] = @truncate(v >> 32);
                    },
                    0b1000 => cpu.r[rt] = try self.load(u8, addr),
                    0b1001 => cpu.r[rt] = try self.load(u16, addr),
                    0b1010 => cpu.r[rt] = try self.load(u32, addr),
                    0b1100 => cpu.r[rt] = try self.loadExclusive(u8, addr),
                    0b1101 => cpu.r[rt] = try self.loadExclusive(u16, addr),
                    0b1110 => cpu.r[rt] = try self.loadExclusive(u32, addr),
                    else => return self.undefined_(),
                }
                return;
            }
            return self.undefined_();
        }

        fn loadExclusive(self: *Self, comptime T: type, addr: u32) Fault!u32 {
            self.core.cycles(1);
            return try self.core.loadExclusive(T, addr);
        }

        /// A store exclusive: 0 if it stored, 1 if the monitor was lost.
        fn storeExclusive(self: *Self, comptime T: type, addr: u32, v: T) Fault!u32 {
            self.core.cycles(1);
            return @intFromBool(!try self.core.storeExclusive(T, addr, v));
        }

        /// The data processing operations with a modified immediate or shifted register operand.
        fn dataOp(self: *Self, op: u4, s: bool, rn: u4, rd: u4, operand: u32, carry: u1) Fault!void {
            const a = self.reg(rn);
            switch (op) {
                0x0, 0x1, 0x2, 0x3, 0x4 => {
                    const v = switch (op) {
                        0x0 => a & operand,
                        0x1 => a & ~operand,
                        0x2 => if (rn == 15) operand else a | operand,
                        0x3 => if (rn == 15) ~operand else a | ~operand,
                        else => a ^ operand,
                    };
                    // TST, TEQ: AND, EOR to no register
                    if (rd != 15 or !s or (op != 0 and op != 4)) self.setReg(rd, v);
                    if (s) self.setNzc(v, carry);
                },
                0x8, 0xa, 0xb, 0xd, 0xe => {
                    const r = switch (op) {
                        0x8 => dec.addWithCarry(a, operand, 0),
                        0xa => dec.addWithCarry(a, operand, self.carryFlag()),
                        0xb => dec.addWithCarry(a, ~operand, self.carryFlag()),
                        0xd => dec.addWithCarry(a, ~operand, 1),
                        else => dec.addWithCarry(~a, operand, 1),
                    };
                    // CMN, CMP: ADD, SUB to no register
                    if (rd != 15 or !s or (op != 0x8 and op != 0xd)) self.setReg(rd, r.val);
                    if (s) self.setNzcv(r);
                },
                else => return self.undefined_(),
            }
        }

        fn dataProcShiftedReg(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op: u4 = @truncate(hw1 >> 5);
            const s = hw1 & (1 << 4) != 0;
            const rn: u4 = @truncate(hw1);
            const rd: u4 = @truncate(hw2 >> 8);
            const rm: u4 = @truncate(hw2);
            const imm5: u5 = @truncate(((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3));
            const kind: u2 = @truncate(hw2 >> 4);
            if (op == 0x6) {
                // PKHBT, PKHTB
                const tb: u3 = if (hw2 & (1 << 5) != 0) 0b010 else 0b000;
                cpu.r[rd] = try self.media(armMedia(0b01000, tb, @as(u32, imm5) << 7), cpu.r[rn], cpu.r[rm], 0, 0);
                return;
            }
            const r = dec.barrelShiftImm(self.reg(rm), kind, imm5, self.carryFlag());
            return self.dataOp(op, s, rn, rd, r.val, r.carry);
        }

        fn dataProcModifiedImm(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const op: u4 = @truncate(hw1 >> 5);
            const s = hw1 & (1 << 4) != 0;
            const rn: u4 = @truncate(hw1);
            const rd: u4 = @truncate(hw2 >> 8);
            const imm12: u12 = @truncate((@as(u32, (hw1 >> 10) & 1) << 11) | (@as(u32, (hw2 >> 12) & 7) << 8) | (hw2 & 0xff));
            const r = thumbExpandImmC(imm12, self.carryFlag());
            return self.dataOp(op, s, rn, rd, r.val, r.carry);
        }

        fn dataProcPlainImm(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op: u5 = @truncate(hw1 >> 4);
            const rn: u4 = @truncate(hw1);
            const rd: u4 = @truncate(hw2 >> 8);
            const imm12: u32 = (@as(u32, (hw1 >> 10) & 1) << 11) | (@as(u32, (hw2 >> 12) & 7) << 8) | (hw2 & 0xff);
            const imm16: u32 = (@as(u32, hw1 & 0xf) << 12) | imm12;
            const lsb: u32 = ((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3);
            const field: u32 = hw2 & 0x1f;
            const sh: u32 = (hw1 >> 5) & 1;
            switch (op) {
                0b00000 => cpu.r[rd] = if (rn == 15) (self.reg(15) & ~@as(u32, 3)) +% imm12 else cpu.r[rn] +% imm12,
                0b01010 => cpu.r[rd] = if (rn == 15) (self.reg(15) & ~@as(u32, 3)) -% imm12 else self.reg(rn) -% imm12,
                0b00100 => cpu.r[rd] = imm16,
                0b01100 => cpu.r[rd] = (cpu.r[rd] & 0xffff) | (imm16 << 16),
                // The saturates and bitfields, as their ARM forms
                0b10000, 0b10010, 0b11000, 0b11010 => {
                    const unsigned = op & 0b01000 != 0;
                    const arm: u32 = if (op & 0b10 != 0 and lsb == 0)
                        // SSAT16, USAT16
                        armMedia(if (unsigned) 0b01110 else 0b01010, 0b001, (field & 0xf) << 16)
                    else
                        // SSAT, USAT
                        (0xe000_0000 | (@as(u32, if (unsigned) 0b0110111 else 0b0110101) << 21) | (field << 16) | (lsb << 7) | (sh << 6) | (1 << 4));
                    cpu.r[rd] = try self.media(arm, 0, cpu.r[rn], 0, 0);
                },
                0b10100, 0b11100 => {
                    // SBFX, UBFX
                    if (lsb + field + 1 > 32) return self.undefined_();
                    const arm = 0xe000_0000 | (@as(u32, if (op == 0b11100) 0b0111111 else 0b0111101) << 21) | (field << 16) | (lsb << 7) | (0b101 << 4);
                    cpu.r[rd] = try self.media(arm, 0, cpu.r[rn], 0, 0);
                },
                0b10110 => {
                    // BFI, BFC (Rn = 15)
                    if (field < lsb) return self.undefined_();
                    const arm = 0xe000_0000 | (0b0111110 << 21) | (field << 16) | (lsb << 7) | (0b001 << 4) | rn;
                    cpu.r[rd] = try self.media(arm, 0, if (rn == 15) 0 else cpu.r[rn], cpu.r[rd], 0);
                },
                else => return self.undefined_(),
            }
        }

        fn branchMisc(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op1: u3 = @truncate(hw2 >> 12);
            const op: u7 = @truncate(hw1 >> 4);
            const s: u32 = (hw1 >> 10) & 1;
            const j1: u32 = (hw2 >> 13) & 1;
            const j2: u32 = (hw2 >> 11) & 1;
            if (op1 & 0b101 == 0) {
                if (op & 0b0111000 != 0b0111000) {
                    // B<cond>.W
                    const cond: u4 = @truncate(hw1 >> 6);
                    const imm = (s << 20) | (j2 << 19) | (j1 << 18) | (@as(u32, hw1 & 0x3f) << 12) | (@as(u32, hw2 & 0x7ff) << 1);
                    if (self.conditionPassed(cond)) {
                        self.next = self.reg(15) +% signExtend(imm, 21);
                        self.branched();
                    }
                    return;
                }
                switch (op) {
                    0b0111010 => {
                        // Hints, or (A-profile's) CPS.W
                        if (hw2 & 0x0700 == 0) {
                            cpu.hint(@truncate(hw2));
                            return;
                        }
                    },
                    0b0111011 => {
                        // CLREX, DSB, DMB, ISB, SB
                        const opc: u4 = @truncate(hw2 >> 4);
                        if (opc == 0b0010) cpu.clearExclusive() else cpu.barrier(opc);
                        return;
                    },
                    0b1111111 => {
                        if (op1 == 0b010) return cpu.udf((@as(u16, hw1 & 0xf) << 12) | (hw2 & 0xfff)); // UDF.W
                    },
                    else => {},
                }
                // MSR, MRS, and A-profile's CPS.W, BXJ, SUBS PC, LR, HVC, SMC
                if (try cpu.system32(hw1, hw2)) |target| {
                    self.next = target;
                    self.branched();
                }
                return;
            }
            const i_1 = (~(j1 ^ s)) & 1;
            const i_2 = (~(j2 ^ s)) & 1;
            const imm = (s << 24) | (i_1 << 23) | (i_2 << 22) | (@as(u32, hw1 & 0x3ff) << 12) | (@as(u32, hw2 & 0x7ff) << 1);
            const target = self.reg(15) +% signExtend(imm, 25);
            if (op1 & 0b101 == 0b001) {
                self.next = target;
                self.branched();
            } else if (op1 & 0b101 == 0b101) {
                // BL
                cpu.r[14] = self.next | 1;
                self.next = target;
                self.branched();
            } else {
                // BLX (immediate): to ARM state, where an M-profile core faults
                cpu.r[14] = self.next | 1;
                self.next = try cpu.branchWritePc((self.reg(15) & ~@as(u32, 3)) +% signExtend(imm, 25));
                self.branched();
            }
        }

        fn storeSingle(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const size: u2 = @truncate(hw1 >> 5);
            const rn: u4 = @truncate(hw1);
            const rt: u4 = @truncate(hw2 >> 12);
            const a = try self.address(hw1, hw2, rn) orelse return self.undefined_();
            const v = cpu.r[rt];
            cpu.cycles(1);
            switch (size) {
                0 => try cpu.write(u8, a.addr, @truncate(v), a.unprivileged),
                1 => try cpu.write(u16, a.addr, @truncate(v), a.unprivileged),
                2 => try cpu.write(u32, a.addr, v, a.unprivileged),
                3 => return self.undefined_(),
            }
            if (a.writeback) |wb| cpu.r[rn] = wb;
        }

        /// A single load or store's address; LDRT, STRT and the like are `unprivileged`.
        const Address = struct { addr: u32, writeback: ?u32, unprivileged: bool = false };

        /// The address of a single load or store (imm12, imm8 with indexing, register, literal).
        fn address(self: *Self, hw1: u16, hw2: u16, rn: u4) Fault!?Address {
            const cpu = self.core;
            if (rn == 15) {
                const base = self.reg(15) & ~@as(u32, 3);
                const imm: u32 = hw2 & 0xfff;
                return .{ .addr = if (hw1 & (1 << 7) != 0) base +% imm else base -% imm, .writeback = null };
            }
            if (hw1 & (1 << 7) != 0) return .{ .addr = cpu.r[rn] +% (hw2 & 0xfff), .writeback = null };
            if (hw2 & (1 << 11) != 0) {
                const p = hw2 & (1 << 10) != 0;
                const u = hw2 & (1 << 9) != 0;
                const w = hw2 & (1 << 8) != 0;
                const imm: u32 = hw2 & 0xff;
                const offset_addr = if (u) cpu.r[rn] +% imm else cpu.r[rn] -% imm;
                if (p and u and !w) return .{ .addr = offset_addr, .writeback = null, .unprivileged = true };
                if (!p and !w) return null;
                return .{ .addr = if (p) offset_addr else cpu.r[rn], .writeback = if (w) offset_addr else null };
            }
            if ((hw2 >> 6) & 0x3f == 0) {
                const rm: u4 = @truncate(hw2);
                const shift: u5 = @truncate((hw2 >> 4) & 3);
                return .{ .addr = cpu.r[rn] +% (cpu.r[rm] << shift), .writeback = null };
            }
            return null;
        }

        fn loadSingle(self: *Self, hw1: u16, hw2: u16, comptime T: type) Fault!void {
            const cpu = self.core;
            const signed = hw1 & (1 << 8) != 0;
            const rn: u4 = @truncate(hw1);
            const rt: u4 = @truncate(hw2 >> 12);
            const a = try self.address(hw1, hw2, rn) orelse return self.undefined_();
            if (rt == 15 and T != u32) return; // PLD, PLI: hints
            cpu.cycles(1);
            const raw = try cpu.read(T, a.addr, a.unprivileged);
            const v: u32 = if (signed and T != u32) signExtend(raw, @bitSizeOf(T)) else raw;
            if (a.writeback) |wb| cpu.r[rn] = wb;
            if (rt == 15) {
                try self.loadPc(v);
            } else {
                cpu.r[rt] = v;
            }
        }

        fn dataProcReg(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op1: u4 = @truncate(hw1 >> 4);
            const op2: u4 = @truncate(hw2 >> 4);
            const rn: u4 = @truncate(hw1);
            const rd: u4 = @truncate(hw2 >> 8);
            const rm: u4 = @truncate(hw2);
            const n = cpu.r[rn];
            const m = cpu.r[rm];
            if (op1 & 0b1000 == 0 and op2 == 0) {
                // LSL/LSR/ASR/ROR register
                const r = dec.barrelShiftReg(n, @truncate(op1 >> 1), @truncate(m), self.carryFlag());
                cpu.r[rd] = r.val;
                if (op1 & 1 != 0) self.setNzc(r.val, r.carry);
                return;
            }
            if (op1 & 0b1000 == 0 and op2 & 0b1000 != 0) {
                // SXTAH, UXTAH, SXTAB16, UXTAB16, SXTAB, UXTAB (no add when Rn = 15)
                const arm_op1: u5 = switch (op1) {
                    0b0000 => 0b01011,
                    0b0001 => 0b01111,
                    0b0010 => 0b01000,
                    0b0011 => 0b01100,
                    0b0100 => 0b01010,
                    0b0101 => 0b01110,
                    else => return self.undefined_(),
                };
                const rot: u32 = (hw2 >> 4) & 3;
                cpu.r[rd] = try self.media(armMedia(arm_op1, 0b011, rot << 10), if (rn == 15) 0 else n, m, 0, 0);
                return;
            }
            if (op1 & 0b1000 != 0 and op2 & 0b1000 == 0) {
                // Parallel add and subtract: as ARM's, with its prefix and operation numbers
                const prefix: u5 = switch (@as(u3, @truncate(op2))) {
                    0b000 => 0b001, // S
                    0b001 => 0b010, // Q
                    0b010 => 0b011, // SH
                    0b100 => 0b101, // U
                    0b101 => 0b110, // UQ
                    0b110 => 0b111, // UH
                    else => return self.undefined_(),
                };
                const arm_op2: u3 = switch (@as(u3, @truncate(op1))) {
                    0b001 => 0b000, // ADD16
                    0b010 => 0b001, // ASX
                    0b110 => 0b010, // SAX
                    0b101 => 0b011, // SUB16
                    0b000 => 0b100, // ADD8
                    0b100 => 0b111, // SUB8
                    else => return self.undefined_(),
                };
                cpu.r[rd] = try self.media(armMedia(prefix, arm_op2, 0), n, m, 0, 0);
                return;
            }
            if (op1 & 0b1100 == 0b1000 and op2 & 0b1100 == 0b1000) {
                switch (@as(u2, @truncate(op1))) {
                    0 => {
                        // QADD, QDADD, QSUB, QDSUB
                        const sn: i64 = @as(i32, @bitCast(n));
                        const sm: i64 = @as(i32, @bitCast(m));
                        var doubled = sn;
                        if (op2 & 1 != 0) {
                            const d = signedSat(2 * sn, 32);
                            doubled = @as(i32, @bitCast(d.value));
                            if (d.sat) self.setQ();
                        }
                        const r = if (op2 & 2 != 0) signedSat(sm - doubled, 32) else signedSat(sm + doubled, 32);
                        cpu.r[rd] = r.value;
                        if (r.sat) self.setQ();
                    },
                    1 => {
                        // REV, REV16, RBIT, REVSH
                        const arm: u32 = switch (@as(u2, @truncate(op2))) {
                            0 => armMedia(0b01011, 0b001, 0xf << 16),
                            1 => armMedia(0b01011, 0b101, 0xf << 16),
                            2 => armMedia(0b01111, 0b001, 0xf << 16),
                            3 => armMedia(0b01111, 0b101, 0xf << 16),
                        };
                        cpu.r[rd] = try self.media(arm, 0, m, 0, 0);
                    },
                    2 => cpu.r[rd] = try self.media(armMedia(0b01000, 0b101, 0), n, m, 0, 0), // SEL
                    3 => cpu.r[rd] = @clz(m),
                }
                return;
            }
            if (profile == .a and op1 & 0b1110 == 0b1100 and op2 & 0b1100 == 0b1000) {
                // CRC32, CRC32C (Armv8-A's)
                if (op2 & 3 == 3) return self.undefined_();
                cpu.r[rd] = dec.crc32(n, m, @as(u3, 1) << @intCast(op2 & 3), op1 & 1 != 0);
                return;
            }
            return self.undefined_();
        }

        fn multiply(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op1: u3 = @truncate(hw1 >> 4);
            const op2: u2 = @truncate(hw2 >> 4);
            const rn: u4 = @truncate(hw1);
            const ra: u4 = @truncate(hw2 >> 12);
            const rd: u4 = @truncate(hw2 >> 8);
            const rm: u4 = @truncate(hw2);
            const n = cpu.r[rn];
            const m = cpu.r[rm];
            const acc: u32 = if (ra == 15) 0 else cpu.r[ra];
            const half = struct {
                fn f(v: u32, top: bool) i64 {
                    return @as(i16, @bitCast(@as(u16, @truncate(if (top) v >> 16 else v))));
                }
            }.f;
            switch (op1) {
                0 => {
                    if (op2 == 0) cpu.r[rd] = acc +% n *% m else if (op2 == 1) cpu.r[rd] = cpu.r[ra] -% n *% m else return self.undefined_();
                },
                1 => {
                    // SMULxy, SMLAxy
                    const p = half(n, hw2 & (1 << 5) != 0) * half(m, hw2 & (1 << 4) != 0);
                    const r = p + @as(i32, @bitCast(acc));
                    cpu.r[rd] = @truncate(@as(u64, @bitCast(r)));
                    if (r > std.math.maxInt(i32) or r < std.math.minInt(i32)) self.setQ();
                },
                3 => {
                    // SMULWy, SMLAWy
                    const p = @as(i64, @as(i32, @bitCast(n))) * half(m, hw2 & (1 << 4) != 0);
                    const r = (p >> 16) + @as(i32, @bitCast(acc));
                    cpu.r[rd] = @truncate(@as(u64, @bitCast(r)));
                    if (r > std.math.maxInt(i32) or r < std.math.minInt(i32)) self.setQ();
                },
                // As their ARM forms: SMUAD/SMLAD, SMUSD/SMLSD (X: hw2 bit 4), SMMUL/SMMLA,
                // SMMLS (R: hw2 bit 4), USAD8/USADA8; Ra = 15 for no accumulate
                2, 4, 5, 6, 7 => {
                    const x: u3 = @truncate((hw2 >> 4) & 1);
                    const arm: u32 = switch (op1) {
                        2 => armMedia(0b10000, x, 0),
                        4 => armMedia(0b10000, 0b010 | x, 0),
                        5 => armMedia(0b10101, x, 0),
                        6 => armMedia(0b10101, 0b110 | x, 0),
                        else => armMedia(0b11000, 0b000, 0),
                    } | (@as(u32, ra) << 12);
                    cpu.r[rd] = try self.media(arm, n, m, 0, acc);
                },
            }
        }

        fn longMultiply(self: *Self, hw1: u16, hw2: u16) Fault!void {
            const cpu = self.core;
            const op1: u3 = @truncate(hw1 >> 4);
            const op2: u4 = @truncate(hw2 >> 4);
            const rn: u4 = @truncate(hw1);
            const rd_lo: u4 = @truncate(hw2 >> 12);
            const rd_hi: u4 = @truncate(hw2 >> 8);
            const rm: u4 = @truncate(hw2);
            const n = cpu.r[rn];
            const m = cpu.r[rm];
            const acc: u64 = (@as(u64, cpu.r[rd_hi]) << 32) | cpu.r[rd_lo];
            var result: u64 = undefined;
            switch (op1) {
                0b000 => result = @bitCast(@as(i64, @as(i32, @bitCast(n))) * @as(i32, @bitCast(m))),
                0b010 => result = @as(u64, n) * m,
                0b001, 0b011 => {
                    // SDIV, UDIV (Rd in hw2[11:8]), as their ARM forms
                    cpu.cycles(4);
                    if (m == 0) try cpu.divideByZero();
                    cpu.r[rd_hi] = try self.media(armMedia(if (op1 == 0b011) 0b10011 else 0b10001, 0b000, 0), n, m, 0, 0);
                    return;
                },
                0b100 => {
                    if (op2 == 0) {
                        result = acc +% @as(u64, @bitCast(@as(i64, @as(i32, @bitCast(n))) * @as(i32, @bitCast(m))));
                    } else if (op2 & 0b1100 == 0b1000) {
                        // SMLALxy
                        const a: i64 = @as(i16, @bitCast(@as(u16, @truncate(if (op2 & 2 != 0) n >> 16 else n))));
                        const b: i64 = @as(i16, @bitCast(@as(u16, @truncate(if (op2 & 1 != 0) m >> 16 else m))));
                        result = acc +% @as(u64, @bitCast(a * b));
                    } else if (op2 & 0b1110 == 0b1100) {
                        result = dec.dualMultiplyAccumulateLong(n, m, acc, op2 & 1 != 0, false);
                    } else return self.undefined_();
                },
                0b101 => {
                    if (op2 & 0b1110 != 0b1100) return self.undefined_();
                    result = dec.dualMultiplyAccumulateLong(n, m, acc, op2 & 1 != 0, true);
                },
                0b110 => {
                    if (op2 == 0) {
                        result = acc +% @as(u64, n) * m;
                    } else if (op2 == 0b0110) {
                        // UMAAL
                        result = @as(u64, n) * m + cpu.r[rd_hi] + cpu.r[rd_lo];
                    } else return self.undefined_();
                },
                else => return self.undefined_(),
            }
            cpu.r[rd_lo] = @truncate(result);
            cpu.r[rd_hi] = @truncate(result >> 32);
        }

        fn coprocessor(self: *Self, hw1: u16, hw2: u16) Fault!void {
            return self.core.coprocessor(hw1, hw2);
        }

    };
}
