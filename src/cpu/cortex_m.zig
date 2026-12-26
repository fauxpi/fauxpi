//! ARM Cortex-M33 processor core (Armv8-M Mainline, with the DSP extension and FPv5 single
//! precision floating point), as the RP2350 has two of: its registers, its exceptions (the
//! NVIC's interrupts, SysTick, faults; priorities, stacking and returns) and its System Control
//! Space (`0xe000e000`). The instructions are run by `thumb2.zig`, which the Cortex-A53 uses for
//! its Thumb state too, with what is M-profile's here (`T32`); it shares the ALU and the DSP
//! instructions with the ARM cores (`decoder.zig`), and the floating point unit is VFP's
//! (`m33_fp.zig`, `vfp.zig`). The flags are kept as those cores keep them, in a CPSR-layout word.
//!
//! The core is always in Secure state, as the Pico SDK runs (`rp2350-arm-s`): the Security
//! Extension's Non-secure state is not modelled. Faults escalate to HardFault (as they do while
//! the configurable faults are not enabled in `SHCSR`), recording why in `CFSR`.
//!
//! `Bus` is the chip around the core. It provides:
//! - `read8`, `read16`, `read32(bus, core, addr) error{BusFault}!T` and the matching `write`s,
//!   for everything outside the core's own System Control Space;
//! - `coprocessor(bus, core, op) error{Undefined}!u64` for the coprocessors that are not the
//!   FPU's (on the RP2350: GPIO (0), the double precision coprocessor (4) and the redundancy
//!   coprocessor (7));
//! - `sendEvent(bus, core)`, for `SEV`.
//!
//! And optionally `hostCall(bus, core: *CortexM33(Bus), imm8) bool`: whether the chip ran a
//! 16-bit `UDF #imm8` itself (it returns to the next instruction).
//!
//! The same core is the RP2040's Cortex-M0+ (Armv6-M, `CortexM0Plus`), limited to what that
//! has: Armv6-M's Thumb instructions (the 32-bit ones only BL, MSR, MRS, the barriers and
//! UDF), PRIMASK but not BASEPRI or FAULTMASK, two bits of priority, every fault a HardFault,
//! and no unaligned accesses.

const std = @import("std");
const dec = @import("decoder.zig");
const vfp = @import("vfp.zig");
const thumb2 = @import("thumb2.zig");
const fp = @import("m33_fp.zig");

/// Which architecture a core has: Armv8-M Mainline (the Cortex-M33) or Armv6-M (the
/// Cortex-M0+).
pub const Arch = enum { v8m_main, v6m };

/// A coprocessor instruction, for `Bus.coprocessor`.
pub const CoprocessorOp = struct {
    pub const Kind = enum { mcr, mrc, mcrr, mrrc, cdp };
    kind: Kind,
    cp: u4,
    opc1: u4,
    opc2: u3 = 0,
    crn: u4 = 0,
    crm: u4,
    crd: u4 = 0,
    /// What is written (`mcr`: the low word; `mcrr`: both).
    value: u64 = 0,
    /// `mrc` with Rt = 15: the result's top four bits go to the APSR flags.
    to_flags: bool = false,
    /// The second form (MCR2, MRC2, MCRR2, MRRC2, CDP2).
    two: bool = false,
};

/// The exception numbers of the system exceptions.
pub const Exception = struct {
    pub const reset = 1;
    pub const nmi = 2;
    pub const hard_fault = 3;
    pub const mem_manage = 4;
    pub const bus_fault = 5;
    pub const usage_fault = 6;
    pub const secure_fault = 7;
    pub const svcall = 11;
    pub const debug_monitor = 12;
    pub const pendsv = 14;
    pub const systick = 15;
    /// The first external interrupt.
    pub const irq0 = 16;
};

/// The external interrupts the NVIC has (the RP2350's).
pub const num_irqs = 52;

/// The address of the System Control Space, which the core decodes itself.
pub const scs_base: u32 = 0xe000e000;
pub const scs_end: u32 = 0xe000f000;
/// The Data Watchpoint and Trace unit: its cycle counter.
pub const dwt_base: u32 = 0xe0001000;

/// Why a fault was raised: its bit in `CFSR`.
pub const FaultCause = enum(u32) {
    /// Bus fault on an instruction fetch.
    ibuserr = 1 << 8,
    /// Bus fault on a data access.
    preciserr = 1 << 9,
    /// An undefined instruction.
    undefinstr = 1 << 16,
    /// An invalid state: a branch to an address without the Thumb bit.
    invstate = 1 << 17,
    /// An invalid EXC_RETURN.
    invpc = 1 << 18,
    /// A coprocessor that is disabled or absent.
    nocp = 1 << 19,
    /// An unaligned access where it is not allowed.
    unaligned = 1 << 24,
    /// A division by zero (with `CCR.DIV_0_TRP`).
    divbyzero = 1 << 25,
};

pub fn CortexM33(comptime Bus: type) type {
    return CortexM(Bus, .v8m_main);
}

pub fn CortexM0Plus(comptime Bus: type) type {
    return CortexM(Bus, .v6m);
}

/// Whether Armv6-M has the 32-bit instruction `hw1`, `hw2`: BL, MSR, MRS, DSB, DMB, ISB, UDF.W.
fn v6mHas32(hw1: u16, hw2: u16) bool {
    if (hw1 & 0xf800 == 0xf000 and hw2 & 0xd000 == 0xd000) return true; // BL
    if (hw1 & 0xfff0 == 0xf380 and hw2 & 0xff00 == 0x8800) return true; // MSR
    if (hw1 == 0xf3ef and hw2 & 0xf000 == 0x8000) return true; // MRS
    if (hw1 == 0xf3bf and (hw2 & 0xfff0 == 0x8f40 or hw2 & 0xfff0 == 0x8f50 or hw2 & 0xfff0 == 0x8f60)) return true; // DSB, DMB, ISB
    if (hw1 & 0xfff0 == 0xf7f0 and hw2 & 0xf000 == 0xa000) return true; // UDF.W
    return false;
}

/// Whether Armv6-M has the 16-bit instruction `hw`: all of Thumb's but CBZ, CBNZ and IT.
fn v6mHas16(hw: u16) bool {
    if (hw & 0xf500 == 0xb100) return false; // CBZ, CBNZ
    if (hw & 0xff00 == 0xbf00 and hw & 0xf != 0) return false; // IT
    return true;
}

pub fn CortexM(comptime Bus: type, comptime arch: Arch) type {
    return struct {
        const Self = @This();

        pub const architecture = arch;
        /// The priority bits an exception has (the rest read as zero).
        const prio_mask: u8 = if (arch == .v6m) 0xc0 else 0xf0;

        /// R0 to R15. While an instruction runs, R15 is its own address (reads of the PC as an
        /// operand see it plus 4, through `reg`).
        r: [16]u32 = @splat(0),
        /// APSR: N, Z, C, V and Q, and GE in bits 19:16 (as a CPSR has them, for `decoder.zig`).
        apsr: u32 = 0,
        /// ITSTATE: the condition (top four bits) and mask of the IT block being run.
        it: u8 = 0,
        /// The exception being handled (0 in Thread mode).
        ipsr: u9 = 0,
        msp: u32 = 0,
        psp: u32 = 0,
        msplim: u32 = 0,
        psplim: u32 = 0,
        primask: bool = false,
        faultmask: bool = false,
        basepri: u8 = 0,
        /// CONTROL: nPRIV (bit 0), SPSEL (1), FPCA (2), SFPA (3).
        control: u32 = 0,
        /// The FPU: FPv5 single precision, in VFP's registers.
        fpu: vfp.Vfp = .{},
        /// A reset requested through `AIRCR.SYSRESETREQ`, for the chip to act on.
        reset_requested: bool = false,

        /// Which of the chip's cores this is.
        core_id: u1 = 0,

        // The NVIC, a bit an interrupt.
        irq_enabled: u64 = 0,
        irq_pending: u64 = 0,
        irq_active: u64 = 0,
        /// The interrupt lines as the chip drives them: a line held high stays pending.
        irq_level: u64 = 0,
        irq_priority: [num_irqs]u8 = @splat(0),
        // The system exceptions, a bit an exception number.
        sys_pending: u16 = 0,
        sys_active: u16 = 0,
        /// SHPR1-3: the priorities of exceptions 4 to 15.
        shpr: [12]u8 = @splat(0),

        vtor: u32 = 0,
        prigroup: u3 = 0,
        scr: u32 = 0,
        /// CCR: STKALIGN and the rest as they reset.
        ccr: u32 = 0x201,
        cpacr: u32 = 0,
        nsacr: u32 = 0,
        shcsr: u32 = 0,
        cfsr: u32 = 0,
        hfsr: u32 = 0,
        mmfar: u32 = 0,
        bfar: u32 = 0,
        fpccr: u32 = 0xc000_0004,
        fpcar: u32 = 0,
        fpdscr: u32 = 0,
        actlr: u32 = 0,
        mpu_regs: [16]u32 = @splat(0),
        sau_ctrl: u32 = 0,
        demcr: u32 = 0,
        dwt_ctrl: u32 = 0x4000_0000,

        syst_csr: u32 = 0,
        syst_rvr: u32 = 0,
        syst_cvr: u32 = 0,
        /// Core cycles counted towards SysTick's external reference (1 µs ticks).
        systick_ref_frac: u32 = 0,
        /// The core clock in cycles a microsecond, for SysTick's external reference.
        cycles_per_us: u32 = 150,

        /// Cycles run (and slept), counted by `DWT.CYCCNT` too.
        cycles: u64 = 0,
        /// The cycle count `DWT.CYCCNT` was set at, and to.
        cyccnt_base: u64 = 0,
        cyccnt_set: u32 = 0,
        /// Asleep in `WFI` (until an interrupt pends) or `WFE` (until an event).
        sleep: enum { awake, wfi, wfe } = .awake,
        /// The event register `WFE` waits on.
        event: bool = false,
        /// Stopped: a fault in a fault handler (Arm's "lockup"), or a breakpoint.
        halted: ?Halt = null,
        /// The address a load exclusive marked, if it still is.
        exclusive: ?u32 = null,

        pub const Halt = enum { lockup, breakpoint };

        // ---- Registers ----------------------------------------------------------------------

        /// Register `n` as an operand: the PC reads as the instruction's address plus 4.
        pub inline fn reg(self: *const Self, n: u4) u32 {
            return if (n == 15) self.r[15] +% 4 else self.r[n];
        }

        pub fn xpsr(self: *const Self) u32 {
            var v: u32 = (self.apsr & 0xf80f_0000) | self.ipsr;
            v |= @as(u32, self.it & 3) << 25;
            v |= @as(u32, self.it >> 2) << 10;
            v |= 1 << 24; // T
            return v;
        }

        fn setXpsr(self: *Self, v: u32) void {
            self.apsr = v & 0xf80f_0000;
            self.it = @truncate(((v >> 25) & 3) | (((v >> 10) & 0x3f) << 2));
            self.ipsr = @truncate(v);
        }

        /// Sets the flags N, Z, C, V and Q from the top bits of `v`.
        pub fn setFlags(self: *Self, v: u32) void {
            self.apsr = (self.apsr & 0x000f_0000) | (v & 0xf800_0000);
        }

        pub inline fn carry(self: *const Self) u1 {
            return @truncate(self.apsr >> 29);
        }

        pub fn handlerMode(self: *const Self) bool {
            return self.ipsr != 0;
        }

        /// Whether the stack pointer in use is PSP.
        fn usingPsp(self: *const Self) bool {
            return !self.handlerMode() and self.control & 2 != 0;
        }

        /// Puts the SP in use into its bank (MSP or PSP), as it is about to change.
        pub fn saveSp(self: *Self) void {
            if (self.usingPsp()) self.psp = self.r[13] else self.msp = self.r[13];
        }

        /// Loads R13 from the bank in use.
        pub fn loadSp(self: *Self) void {
            self.r[13] = if (self.usingPsp()) self.psp else self.msp;
        }

        // ---- Reset --------------------------------------------------------------------------

        /// Resets the core and starts it through the vector table at `vtor`: SP from its first
        /// word, PC from its second.
        pub fn reset(self: *Self, bus: *Bus, vtor: u32) void {
            const id = self.core_id;
            const per_us = self.cycles_per_us;
            const cycles = self.cycles;
            self.* = .{ .core_id = id, .cycles_per_us = per_us, .cycles = cycles };
            self.vtor = vtor;
            self.msp = (bus.read32(id, vtor) catch 0) & ~@as(u32, 3);
            self.r[13] = self.msp;
            self.r[14] = 0xffff_ffff;
            self.r[15] = (bus.read32(id, vtor + 4) catch 0) & ~@as(u32, 1);
        }

        /// What is M-profile's in running Thumb-2 (see `thumb2.zig`): this core, as the shared
        /// decoder sees it.
        pub const T32 = struct {
            pub const profile: thumb2.Profile = .m;
            cpu: *Self,
            bus: *Bus,
            r: *[16]u32,
            psr: *u32,
            /// Cycles beyond the instruction's first.
            cost: u32 = 0,

            pub inline fn cycles(self: *T32, n: u32) void {
                self.cost += n;
            }

            pub fn read(self: *T32, comptime T: type, addr: u32, unprivileged: bool) Fault!T {
                _ = unprivileged; // no MPU: the same either way
                if (arch == .v6m and addr & (@sizeOf(T) - 1) != 0) return self.cpu.raise(.unaligned);
                return self.cpu.read(self.bus, T, addr);
            }

            pub fn write(self: *T32, comptime T: type, addr: u32, v: T, unprivileged: bool) Fault!void {
                _ = unprivileged;
                if (arch == .v6m and addr & (@sizeOf(T) - 1) != 0) return self.cpu.raise(.unaligned);
                self.noteStore(addr);
                return self.cpu.write(self.bus, T, addr, v);
            }

            pub fn readAligned(self: *T32, addr: u32) Fault!u32 {
                return self.cpu.readAligned(self.bus, addr);
            }

            pub fn writeAligned(self: *T32, addr: u32, v: u32) Fault!void {
                self.noteStore(addr);
                return self.cpu.writeAligned(self.bus, addr, v);
            }

            fn noteStore(self: *T32, addr: u32) void {
                if (self.cpu.exclusive) |a| if (a & ~@as(u32, 3) == addr & ~@as(u32, 3)) {
                    self.cpu.exclusive = null;
                };
                if (@hasDecl(Bus, "noteStore")) self.bus.noteStore(self.cpu.core_id, addr);
            }

            pub fn loadExclusive(self: *T32, comptime T: type, addr: u32) Fault!T {
                if (addr & (@sizeOf(T) - 1) != 0) return self.cpu.raise(.unaligned);
                const v = try self.cpu.read(self.bus, T, addr);
                self.cpu.exclusive = addr;
                if (@hasDecl(Bus, "markExclusive")) self.bus.markExclusive(self.cpu.core_id, addr);
                return v;
            }

            pub fn storeExclusive(self: *T32, comptime T: type, addr: u32, v: T) Fault!bool {
                if (addr & (@sizeOf(T) - 1) != 0) return self.cpu.raise(.unaligned);
                const held = self.cpu.exclusive == addr and (if (@hasDecl(Bus, "checkExclusive")) self.bus.checkExclusive(self.cpu.core_id, addr) else true);
                // Its reservation goes back to open: an exclusivity event (so a WFE straight after
                // a spin lock's store exclusive returns at once, as the RP2350's SDK relies on)
                if (self.cpu.exclusive != null) self.cpu.event = true;
                self.cpu.exclusive = null;
                if (!held) return false;
                try self.write(T, addr, v, false);
                return true;
            }

            pub fn clearExclusive(self: *T32) void {
                self.cpu.exclusive = null;
            }

            pub fn branchWritePc(self: *T32, v: u32) Fault!u32 {
                return self.cpu.branchWritePc(self.bus, v);
            }

            pub fn inItBlock(self: *T32) bool {
                return self.cpu.inItBlock();
            }

            pub fn setItState(self: *T32, it: u8) void {
                self.cpu.it = it;
            }

            pub fn undefinedInstruction(self: *T32) Fault {
                return self.cpu.raise(.undefinstr);
            }

            /// UDF, unless the chip runs it as a call into itself (a stand-in ROM's functions).
            pub fn udf(self: *T32, imm: u16) Fault!void {
                if (imm <= 0xff and @hasDecl(Bus, "hostCall") and self.bus.hostCall(self.cpu, @truncate(imm))) return;
                return self.cpu.raise(.undefinstr);
            }

            pub fn svc(self: *T32, imm: u8) Fault!void {
                _ = imm;
                const cpu = self.cpu;
                if (cpu.excPriority(Exception.svcall) >= cpu.executionPriority()) {
                    cpu.hfsr |= 1 << 30;
                    cpu.sys_pending |= 1 << Exception.hard_fault;
                } else {
                    cpu.sys_pending |= 1 << Exception.svcall;
                }
            }

            /// BKPT, HLT: with no debugger, the core stops there.
            pub fn bkpt(self: *T32, imm: u8) Fault!void {
                _ = imm;
                self.cpu.halted = .breakpoint;
                return error.Fault;
            }

            pub fn hlt(self: *T32, imm: u6) Fault!void {
                return self.bkpt(imm);
            }

            /// NOP, YIELD, WFE, WFI, SEV.
            pub fn hint(self: *T32, op: u8) void {
                const cpu = self.cpu;
                switch (op) {
                    2 => {
                        if (cpu.event) cpu.event = false else cpu.sleep = .wfe;
                    },
                    3 => cpu.sleep = .wfi,
                    4 => self.bus.sendEvent(cpu.core_id),
                    else => {},
                }
            }

            pub fn barrier(_: *T32, _: u4) void {}

            /// CPSIE, CPSID (of PRIMASK, FAULTMASK).
            pub fn misc16(self: *T32, hw: u16) Fault!void {
                const cpu = self.cpu;
                if (hw & 0xffe0 != 0xb660) return cpu.raise(.undefinstr);
                if (cpu.control & 1 != 0 and !cpu.handlerMode()) return;
                const disable = hw & (1 << 4) != 0;
                if (hw & 2 != 0) cpu.primask = disable;
                if (hw & 1 != 0 and arch != .v6m) cpu.faultmask = disable;
            }

            /// MSR and MRS, of the M-profile special registers.
            pub fn system32(self: *T32, hw1: u16, hw2: u16) Fault!?u32 {
                const cpu = self.cpu;
                switch ((hw1 >> 4) & 0x7f) {
                    0b0111000, 0b0111001 => self.msr(hw1, hw2),
                    0b0111110, 0b0111111 => self.mrs(hw2),
                    else => return cpu.raise(.undefinstr),
                }
                return null;
            }

            fn msr(self: *T32, hw1: u16, hw2: u16) void {
                const cpu = self.cpu;
                const v = cpu.r[hw1 & 0xf];
                const sysm: u8 = @truncate(hw2);
                const privileged = cpu.handlerMode() or cpu.control & 1 == 0;
                switch (sysm) {
                    0...3 => {
                        const mask: u2 = @truncate(hw2 >> 10);
                        if (mask & 2 != 0) cpu.setFlags(v);
                        if (mask & 1 != 0) cpu.apsr = (cpu.apsr & ~dec.PsrFlags.GE_MASK) | (v & dec.PsrFlags.GE_MASK);
                    },
                    else => {
                        if (!privileged) return;
                        // Armv6-M has only the stack pointers, PRIMASK and CONTROL
                        if (arch == .v6m and sysm != 8 and sysm != 9 and sysm != 16 and sysm != 20) return;
                        switch (sysm) {
                            8 => {
                                cpu.saveSp();
                                cpu.msp = v & ~@as(u32, 3);
                                cpu.loadSp();
                            },
                            9 => {
                                cpu.saveSp();
                                cpu.psp = v & ~@as(u32, 3);
                                cpu.loadSp();
                            },
                            10 => cpu.msplim = v & ~@as(u32, 7),
                            11 => cpu.psplim = v & ~@as(u32, 7),
                            16 => cpu.primask = v & 1 != 0,
                            17 => cpu.basepri = @as(u8, @truncate(v)) & 0xf0,
                            18 => {
                                const b = @as(u8, @truncate(v)) & 0xf0;
                                if (b != 0 and (cpu.basepri == 0 or b < cpu.basepri)) cpu.basepri = b;
                            },
                            19 => {
                                if (cpu.executionPriority() > -1) cpu.faultmask = v & 1 != 0;
                            },
                            20 => {
                                cpu.saveSp();
                                var mask: u32 = if (arch == .v6m) 0b0001 else 0b1101; // nPRIV, FPCA, SFPA
                                if (!cpu.handlerMode()) mask |= 2; // SPSEL
                                cpu.control = (cpu.control & ~mask) | (v & mask);
                                cpu.loadSp();
                            },
                            else => {},
                        }
                    },
                }
            }

            fn mrs(self: *T32, hw2: u16) void {
                const cpu = self.cpu;
                const rd: u4 = @truncate(hw2 >> 8);
                const sysm: u8 = @truncate(hw2);
                cpu.saveSp();
                const psr = cpu.xpsr();
                cpu.r[rd] = switch (sysm) {
                    0, 2 => psr & 0xf80f_0000,
                    1, 3 => psr & 0xf80f_01ff,
                    5, 6, 7 => psr & 0x1ff,
                    8 => cpu.msp,
                    9 => cpu.psp,
                    10, 11, 17, 18, 19 => if (arch == .v6m) 0 else switch (sysm) {
                        10 => cpu.msplim,
                        11 => cpu.psplim,
                        17, 18 => cpu.basepri,
                        else => @intFromBool(cpu.faultmask),
                    },
                    16 => @intFromBool(cpu.primask),
                    20 => cpu.control,
                    else => 0,
                };
            }

            /// SDIV, UDIV by zero: a UsageFault if CCR.DIV_0_TRP says so (else the result is 0).
            pub fn divideByZero(self: *T32) Fault!void {
                if (self.cpu.ccr & (1 << 4) != 0) return self.cpu.raise(.divbyzero);
            }

            /// The FPU (coprocessors 10 and 11), or the chip's coprocessors.
            pub fn coprocessor(self: *T32, hw1: u16, hw2: u16) Fault!void {
                const cpu = self.cpu;
                const cp: u4 = @truncate(hw2 >> 8);
                if (cp == 10 or cp == 11) {
                    if (!cpu.coprocessorEnabled(10)) return cpu.raise(.nocp);
                    cpu.control |= 4; // FPCA: the FPU is in use
                    return fp.execute(T32, self, hw1, hw2);
                }
                if (!cpu.coprocessorEnabled(cp)) return cpu.raise(.nocp);
                const op1: u6 = @truncate(hw1 >> 4);
                const two = hw1 & 0x1000 != 0;
                const rt: u4 = @truncate(hw2 >> 12);
                const crm: u4 = @truncate(hw2);
                if (op1 & 0b111110 == 0b000100) {
                    const rt2: u4 = @truncate(hw1);
                    const opc1: u4 = @truncate(hw2 >> 4);
                    if (op1 & 1 == 0) {
                        _ = self.bus.coprocessor(cpu.core_id, .{
                            .kind = .mcrr,
                            .two = two,
                            .cp = cp,
                            .opc1 = opc1,
                            .crm = crm,
                            .value = (@as(u64, cpu.r[rt2]) << 32) | cpu.r[rt],
                        }) catch return cpu.raise(.undefinstr);
                    } else {
                        const v = self.bus.coprocessor(cpu.core_id, .{ .kind = .mrrc, .cp = cp, .opc1 = opc1, .crm = crm, .two = two }) catch return cpu.raise(.undefinstr);
                        cpu.r[rt] = @truncate(v);
                        cpu.r[rt2] = @truncate(v >> 32);
                    }
                    return;
                }
                if (op1 & 0b110000 == 0b100000) {
                    const crn: u4 = @truncate(hw1);
                    const opc2: u3 = @truncate(hw2 >> 5);
                    if (hw2 & (1 << 4) == 0) {
                        _ = self.bus.coprocessor(cpu.core_id, .{
                            .kind = .cdp,
                            .two = two,
                            .cp = cp,
                            .opc1 = @truncate(hw1 >> 4),
                            .opc2 = opc2,
                            .crn = crn,
                            .crm = crm,
                            .crd = rt,
                        }) catch return cpu.raise(.undefinstr);
                        return;
                    }
                    const opc1: u4 = @truncate((hw1 >> 5) & 7);
                    if (op1 & 1 == 0) {
                        _ = self.bus.coprocessor(cpu.core_id, .{
                            .kind = .mcr,
                            .two = two,
                            .cp = cp,
                            .opc1 = opc1,
                            .opc2 = opc2,
                            .crn = crn,
                            .crm = crm,
                            .value = cpu.r[rt],
                        }) catch return cpu.raise(.undefinstr);
                    } else {
                        const v: u32 = @truncate(self.bus.coprocessor(cpu.core_id, .{
                            .kind = .mrc,
                            .two = two,
                            .cp = cp,
                            .opc1 = opc1,
                            .opc2 = opc2,
                            .crn = crn,
                            .crm = crm,
                            .to_flags = rt == 15,
                        }) catch return cpu.raise(.undefinstr));
                        if (rt == 15) cpu.apsr = (cpu.apsr & 0x0fff_ffff) | (v & 0xf000_0000) else cpu.r[rt] = v;
                    }
                    return;
                }
                return cpu.raise(.undefinstr);
            }

            // For m33_fp.zig
            pub fn core(self: *T32) *Self {
                return self.cpu;
            }

            pub fn fpLoad(self: *T32, addr: u32) Fault!u32 {
                self.cost += 1;
                return self.cpu.read(self.bus, u32, addr);
            }

            pub fn fpStore(self: *T32, addr: u32, v: u32) Fault!void {
                self.cost += 1;
                return self.write(u32, addr, v, false);
            }
        };

        const Fault = error{Fault};

        // ---- Memory -------------------------------------------------------------------------

        pub fn read(self: *Self, bus: *Bus, comptime T: type, addr: u32) error{Fault}!T {
            if (addr >= 0xe000_0000) return self.readPpb(bus, T, addr);
            const align_mask: u32 = @sizeOf(T) - 1;
            if (addr & align_mask != 0) {
                // Unaligned: the bus sees bytes
                var v: T = 0;
                for (0..@sizeOf(T)) |i| {
                    const b = bus.read8(self.core_id, addr +% @as(u32, @intCast(i))) catch return self.busFault(addr);
                    v |= @as(T, b) << @intCast(i * 8);
                }
                return v;
            }
            return switch (T) {
                u8 => bus.read8(self.core_id, addr),
                u16 => bus.read16(self.core_id, addr),
                u32 => bus.read32(self.core_id, addr),
                else => @compileError("unsupported width"),
            } catch self.busFault(addr);
        }

        pub fn write(self: *Self, bus: *Bus, comptime T: type, addr: u32, val: T) error{Fault}!void {
            if (addr >= 0xe000_0000) return self.writePpb(bus, T, addr, val);
            const align_mask: u32 = @sizeOf(T) - 1;
            if (addr & align_mask != 0) {
                for (0..@sizeOf(T)) |i| {
                    bus.write8(self.core_id, addr +% @as(u32, @intCast(i)), @truncate(val >> @intCast(i * 8))) catch return self.busFault(addr);
                }
                return;
            }
            return switch (T) {
                u8 => bus.write8(self.core_id, addr, val),
                u16 => bus.write16(self.core_id, addr, val),
                u32 => bus.write32(self.core_id, addr, val),
                else => @compileError("unsupported width"),
            } catch self.busFault(addr);
        }

        /// A word access that must be aligned (LDM, LDRD, exclusives and the like).
        pub fn readAligned(self: *Self, bus: *Bus, addr: u32) error{Fault}!u32 {
            if (addr & 3 != 0) return self.raise(.unaligned);
            return self.read(bus, u32, addr);
        }

        pub fn writeAligned(self: *Self, bus: *Bus, addr: u32, val: u32) error{Fault}!void {
            if (addr & 3 != 0) return self.raise(.unaligned);
            return self.write(bus, u32, addr, val);
        }

        fn busFault(self: *Self, addr: u32) error{Fault} {
            self.bfar = addr;
            self.cfsr |= (1 << 15); // BFARVALID
            return self.raise(.preciserr);
        }

        /// Records a fault's cause and pends it, to be taken in place of the instruction.
        pub fn raise(self: *Self, cause: FaultCause) error{Fault} {
            self.cfsr |= @backingInt(cause);
            const exc: u4 = switch (cause) {
                .ibuserr, .preciserr => Exception.bus_fault,
                else => Exception.usage_fault,
            };
            const enabled = switch (exc) {
                Exception.bus_fault => self.shcsr & (1 << 17) != 0,
                else => self.shcsr & (1 << 18) != 0,
            };
            if (enabled and self.excPriority(exc) < self.executionPriority()) {
                self.sys_pending |= @as(u16, 1) << exc;
            } else {
                self.hfsr |= 1 << 30; // FORCED
                self.sys_pending |= 1 << Exception.hard_fault;
            }
            return error.Fault;
        }

        // ---- Running ------------------------------------------------------------------------

        /// Runs one instruction (or takes an exception, or sleeps a cycle).
        pub fn step(self: *Self, bus: *Bus) void {
            if (self.halted != null) return;
            if (self.takePendingException(bus)) return;
            if (self.sleep != .awake) {
                self.tick(1);
                return;
            }
            const pc = self.r[15];
            const hw1 = self.read(bus, u16, pc) catch {
                self.cfsr |= @backingInt(FaultCause.ibuserr);
                self.hfsr |= 1 << 30;
                self.sys_pending |= 1 << Exception.hard_fault;
                return;
            };
            const wide = hw1 >> 11 >= 0b11101;
            const hw2: u16 = if (wide) self.read(bus, u16, pc +% 2) catch {
                self.cfsr |= @backingInt(FaultCause.ibuserr);
                self.hfsr |= 1 << 30;
                self.sys_pending |= 1 << Exception.hard_fault;
                return;
            } else 0;
            const len: u32 = if (wide) 4 else 2;
            if (arch == .v6m and !(if (wide) v6mHas32(hw1, hw2) else v6mHas16(hw1))) {
                self.raise(.undefinstr) catch {};
                self.tick(1);
                return;
            }
            var cost: u32 = 1;
            // An instruction in an IT block runs only if its condition holds (IT itself, and
            // BKPT, always run)
            const in_it = self.it & 0xf != 0;
            const runs = !in_it or self.conditionPassed(@truncate(self.it >> 4));
            if (runs) {
                const it_before = self.it;
                self.r[15] = pc;
                var t32: T32 = .{ .cpu = self, .bus = bus, .r = &self.r, .psr = &self.apsr };
                const next = thumb2.execute(T32, &t32, hw1, hw2, pc) catch {
                    cost += t32.cost;
                    // A fault: taken in place of the instruction, which is run again after
                    self.tick(cost);
                    return;
                };
                cost += t32.cost;
                // IT sets up its own block: the instructions after it advance it
                if (it_before != 0 or !isIt(hw1)) self.advanceIt();
                self.r[15] = next;
            } else {
                self.advanceIt();
                self.r[15] = pc +% len;
            }
            self.tick(cost);
        }

        fn isIt(hw1: u16) bool {
            return hw1 & 0xff00 == 0xbf00 and hw1 & 0xf != 0;
        }

        fn advanceIt(self: *Self) void {
            if (self.it & 7 == 0) self.it = 0 else self.it = (self.it & 0xe0) | ((self.it << 1) & 0x1f);
        }

        pub fn inItBlock(self: *const Self) bool {
            return self.it & 0xf != 0;
        }

        pub fn lastInItBlock(self: *const Self) bool {
            return self.it & 0xf == 8;
        }

        pub inline fn conditionPassed(self: *const Self, cond: u4) bool {
            return dec.checkCond(cond, self.apsr);
        }

        /// Where the core is: the chip asks both of its kinds of core this.
        pub fn programCounter(self: *const Self) u32 {
            return self.r[15];
        }

        /// Everything that decides what the core does next, in one number: where two reads of
        /// a peripheral register with the same one are the same read, gone round again.
        pub fn stateHash(self: *const Self) u64 {
            var h = std.hash.Wyhash.init(0);
            h.update(std.mem.asBytes(&self.r));
            h.update(std.mem.asBytes(&self.apsr));
            h.update(std.mem.asBytes(&self.it));
            h.update(std.mem.asBytes(&self.ipsr));
            return h.final();
        }

        /// An event arrived: a core waiting on one carries on.
        pub fn wakeOnEvent(self: *Self) void {
            if (self.sleep == .wfe) self.sleep = .awake;
        }

        /// Counts `n` cycles: the cycle counter, and SysTick.
        pub fn tick(self: *Self, n: u32) void {
            self.cycles += n;
            if (self.syst_csr & 1 == 0) return;
            var ticks = n;
            if (self.syst_csr & 4 == 0) {
                // The external reference: a tick a microsecond
                self.systick_ref_frac += n;
                ticks = self.systick_ref_frac / self.cycles_per_us;
                self.systick_ref_frac %= self.cycles_per_us;
            }
            while (ticks > 0) {
                if (self.syst_cvr >= ticks) {
                    self.syst_cvr -= ticks;
                    if (self.syst_cvr == 0) {
                        self.syst_cvr = 0; // reloads on the next tick
                    }
                    break;
                }
                ticks -= self.syst_cvr + 1;
                // Wrapped: reload, flag it, and interrupt if enabled
                self.syst_cvr = self.syst_rvr & 0xff_ffff;
                self.syst_csr |= 1 << 16;
                if (self.syst_csr & 2 != 0) self.sys_pending |= 1 << Exception.systick;
                if (self.syst_rvr == 0) break;
            }
        }

        /// How many cycles until SysTick next fires (for sleeping through), if it will.
        pub fn cyclesToSystick(self: *const Self) ?u64 {
            if (self.syst_csr & 3 != 3 or self.syst_rvr == 0) return null;
            const ticks: u64 = @as(u64, self.syst_cvr) + 1;
            return if (self.syst_csr & 4 != 0) ticks else ticks * self.cycles_per_us;
        }

        // ---- Exceptions ---------------------------------------------------------------------

        /// Sets the external interrupt lines (a bit an IRQ).
        pub fn setIrqLevels(self: *Self, levels: u64) void {
            self.irq_level = levels;
        }

        fn groupPriority(self: *const Self, prio: u8) i16 {
            const sub_bits: u4 = @as(u4, self.prigroup) + 1;
            return @as(i16, prio >> @intCast(@min(sub_bits, 8))) << @intCast(@min(sub_bits, 8));
        }

        pub fn excPriority(self: *const Self, n: u32) i16 {
            return switch (n) {
                Exception.reset => -4,
                Exception.nmi => -2,
                Exception.hard_fault => -1,
                4...15 => self.groupPriority(self.shpr[n - 4]),
                else => self.groupPriority(self.irq_priority[n - 16]),
            };
        }

        /// The priority the core runs at: that of the active exceptions and the masks.
        pub fn executionPriority(self: *const Self) i16 {
            var p: i16 = 256;
            var act = self.sys_active;
            while (act != 0) {
                const n = @ctz(act);
                act &= act - 1;
                p = @min(p, self.excPriority(n));
            }
            var irqs = self.irq_active;
            while (irqs != 0) {
                const n = @ctz(irqs);
                irqs &= irqs - 1;
                p = @min(p, self.excPriority(16 + n));
            }
            if (self.basepri != 0) p = @min(p, self.groupPriority(self.basepri));
            if (self.primask) p = @min(p, 0);
            if (self.faultmask) p = @min(p, -1);
            return p;
        }

        /// The pending exception that would be taken next (ignoring the masks), if any.
        fn highestPending(self: *Self) ?u32 {
            // A line held high pends its interrupt (again, once it is no longer active)
            self.irq_pending |= self.irq_level & ~self.irq_active;
            var best: ?u32 = null;
            var best_p: i16 = 0x7fff;
            var sys = self.sys_pending;
            while (sys != 0) {
                const n: u32 = @ctz(sys);
                sys &= sys - 1;
                const p = self.excPriority(n);
                if (p < best_p) {
                    best = n;
                    best_p = p;
                }
            }
            var irqs = self.irq_pending & self.irq_enabled;
            while (irqs != 0) {
                const n: u32 = @ctz(irqs);
                irqs &= irqs - 1;
                const p = self.excPriority(16 + n);
                if (p < best_p) {
                    best = 16 + n;
                    best_p = p;
                }
            }
            return best;
        }

        /// Whether an interrupt is pending that wakes the core from `WFI` (masked or not).
        pub fn wakePending(self: *Self) bool {
            return self.highestPending() != null;
        }

        /// Takes the highest priority pending exception, if it preempts what runs.
        fn takePendingException(self: *Self, bus: *Bus) bool {
            const n = self.highestPending() orelse return false;
            if (self.excPriority(n) >= self.executionPriority()) {
                // Masked: still wakes WFI (and WFE, with SEVONPEND)
                if (self.sleep == .wfi) self.sleep = .awake;
                if (self.sleep == .wfe and self.scr & (1 << 4) != 0) self.sleep = .awake;
                return false;
            }
            if (n == Exception.hard_fault and self.sys_active & (1 << Exception.hard_fault) != 0) {
                // A fault while handling a HardFault
                self.halted = .lockup;
                return true;
            }
            self.enterException(bus, n);
            return true;
        }

        fn enterException(self: *Self, bus: *Bus, n: u32) void {
            const return_addr = self.r[15];
            self.sleep = .awake;
            const fp_frame = self.control & 4 != 0;
            const frame_size: u32 = if (fp_frame) 0x68 else 0x20;
            self.saveSp();
            const thread = !self.handlerMode();
            const psp = self.usingPsp();
            var sp = if (psp) self.psp else self.msp;
            const realign = sp & 4 != 0;
            sp = (sp -% frame_size) & ~@as(u32, 7);
            var psr = self.xpsr();
            if (realign) psr |= 1 << 9;
            const words = [8]u32{ self.r[0], self.r[1], self.r[2], self.r[3], self.r[12], self.r[14], return_addr, psr };
            var ok = true;
            for (words, 0..) |w, i| self.write(bus, u32, sp + @as(u32, @intCast(i * 4)), w) catch {
                ok = false;
            };
            if (fp_frame) {
                for (0..16) |i| self.write(bus, u32, sp + 0x20 + @as(u32, @intCast(i * 4)), self.fpu.s[i]) catch {
                    ok = false;
                };
                self.write(bus, u32, sp + 0x60, self.fpu.fpscr) catch {
                    ok = false;
                };
            }
            if (psp) self.psp = sp else self.msp = sp;
            if (!ok) {
                // A fault stacking: carry on (as with an imprecise BusFault)
                self.cfsr |= 1 << 12; // STKERR
            }
            // EXC_RETURN: Secure, default stacking of callee registers, the frame type, the mode
            // and stack returned to, and taken from Secure state
            var exc_return: u32 = 0xffff_ffe1;
            if (!fp_frame) exc_return |= 1 << 4;
            if (thread) exc_return |= 1 << 3;
            if (psp) exc_return |= 1 << 2;
            self.r[14] = exc_return;
            self.ipsr = @intCast(n);
            self.it = 0;
            self.control &= ~@as(u32, 4 | 2);
            self.r[13] = self.msp;
            if (n < 16) {
                self.sys_pending &= ~(@as(u16, 1) << @intCast(n));
                self.sys_active |= @as(u16, 1) << @intCast(n);
            } else {
                const bit = @as(u64, 1) << @intCast(n - 16);
                self.irq_pending &= ~bit;
                self.irq_active |= bit;
            }
            self.exclusive = null;
            const vector = self.read(bus, u32, self.vtor + n * 4) catch 0;
            self.r[15] = vector & ~@as(u32, 1);
            self.tick(12);
        }

        /// Returns from the exception being handled, with EXC_RETURN `exc_return`.
        pub fn exceptionReturn(self: *Self, bus: *Bus, exc_return: u32) error{Fault}!u32 {
            const n = self.ipsr;
            if (n < 16) {
                self.sys_active &= ~(@as(u16, 1) << @intCast(n));
            } else {
                self.irq_active &= ~(@as(u64, 1) << @intCast(n - 16));
            }
            // Leaving a fault handler clears FAULTMASK
            if (n != Exception.nmi) self.faultmask = false;
            const to_thread = exc_return & (1 << 3) != 0;
            const to_psp = exc_return & (1 << 2) != 0;
            const fp_frame = exc_return & (1 << 4) == 0;
            if (!to_thread and to_psp) return self.raise(.invpc);
            self.saveSp();
            var sp = if (to_thread and to_psp) self.psp else self.msp;
            var words: [8]u32 = undefined;
            for (&words, 0..) |*w, i| w.* = try self.read(bus, u32, sp + @as(u32, @intCast(i * 4)));
            if (fp_frame) {
                for (0..16) |i| self.fpu.s[i] = try self.read(bus, u32, sp + 0x20 + @as(u32, @intCast(i * 4)));
                self.fpu.fpscr = try self.read(bus, u32, sp + 0x60);
            }
            sp +%= if (fp_frame) @as(u32, 0x68) else 0x20;
            if (words[7] & (1 << 9) != 0) sp +%= 4;
            if (to_thread and to_psp) self.psp = sp else self.msp = sp;
            self.r[0] = words[0];
            self.r[1] = words[1];
            self.r[2] = words[2];
            self.r[3] = words[3];
            self.r[12] = words[4];
            self.r[14] = words[5];
            self.setXpsr(words[7]);
            if (to_thread) self.ipsr = 0;
            if (to_thread and self.ipsr != 0) return self.raise(.invpc);
            self.control = (self.control & ~@as(u32, 4 | 2)) | (if (fp_frame) @as(u32, 4) else 0) | (if (to_thread and to_psp) @as(u32, 2) else 0);
            self.loadSp();
            self.exclusive = null;
            self.tick(10);
            return words[6] & ~@as(u32, 1);
        }

        /// Writes `addr` to the PC as an interworking branch (BX, BLX, POP and LDR to the PC):
        /// an EXC_RETURN in Handler mode returns from the exception.
        pub fn branchWritePc(self: *Self, bus: *Bus, addr: u32) error{Fault}!u32 {
            if (self.handlerMode() and addr >> 24 == 0xff) return self.exceptionReturn(bus, addr);
            if (addr & 1 == 0) return self.raise(.invstate);
            return addr & ~@as(u32, 1);
        }

        // ---- The Private Peripheral Bus -----------------------------------------------------

        fn readPpb(self: *Self, bus: *Bus, comptime T: type, addr: u32) error{Fault}!T {
            if (addr >= scs_base and addr < scs_end) {
                const word = self.readScs(addr & ~@as(u32, 3));
                return @truncate(word >> @intCast((addr & 3) * 8));
            }
            if (addr >= dwt_base and addr < dwt_base + 0x1000) {
                const word: u32 = switch (addr & 0xffc) {
                    0x000 => self.dwt_ctrl,
                    0x004 => self.cyccnt(),
                    else => 0,
                };
                return @truncate(word >> @intCast((addr & 3) * 8));
            }
            return switch (T) {
                u8 => bus.read8(self.core_id, addr),
                u16 => bus.read16(self.core_id, addr),
                u32 => bus.read32(self.core_id, addr),
                else => unreachable,
            } catch self.busFault(addr);
        }

        fn writePpb(self: *Self, bus: *Bus, comptime T: type, addr: u32, val: T) error{Fault}!void {
            if ((addr >= scs_base and addr < scs_end) or (addr >= dwt_base and addr < dwt_base + 0x1000)) {
                const base = addr & ~@as(u32, 3);
                const shift: u5 = @intCast((addr & 3) * 8);
                if (T == u32) return self.writeSysWord(base, val);
                // Narrow writes: byte-addressed registers (priorities) take them as they are
                if (base >= scs_base + 0x400 and base < scs_base + 0x400 + num_irqs) {
                    if (T == u8) {
                        self.irq_priority[addr - (scs_base + 0x400)] = val & prio_mask;
                        return;
                    }
                }
                if (base >= scs_base + 0xd18 and base < scs_base + 0xd24 and T == u8) {
                    self.shpr[addr - (scs_base + 0xd18)] = val & prio_mask;
                    return;
                }
                const old = if (addr >= scs_base and addr < scs_end) self.readScs(base) else 0;
                const mask = @as(u32, std.math.maxInt(T)) << shift;
                return self.writeSysWord(base, (old & ~mask) | (@as(u32, val) << shift));
            }
            return switch (T) {
                u8 => bus.write8(self.core_id, addr, val),
                u16 => bus.write16(self.core_id, addr, val),
                u32 => bus.write32(self.core_id, addr, val),
                else => unreachable,
            } catch self.busFault(addr);
        }

        fn writeSysWord(self: *Self, addr: u32, val: u32) void {
            if (addr >= dwt_base and addr < dwt_base + 0x1000) {
                switch (addr & 0xffc) {
                    0x000 => self.dwt_ctrl = (self.dwt_ctrl & 0xf000_0000) | (val & 0x0fff_ffff),
                    0x004 => {
                        self.cyccnt_set = val;
                        self.cyccnt_base = self.cycles;
                    },
                    else => {},
                }
                return;
            }
            self.writeScs(addr, val);
        }

        fn cyccnt(self: *const Self) u32 {
            return self.cyccnt_set +% @as(u32, @truncate(self.cycles - self.cyccnt_base));
        }

        fn irqWord(bits: u64, word: u32) u32 {
            return if (word < 2) @truncate(bits >> @intCast(word * 32)) else 0;
        }

        fn readScs(self: *Self, addr: u32) u32 {
            const off = addr - scs_base;
            return switch (off) {
                0x004 => 1, // ICTR: up to 64 interrupts
                0x008 => self.actlr,
                0x010 => self.syst_csr_read(),
                0x014 => self.syst_rvr,
                0x018 => self.syst_cvr,
                0x01c => 0x4000_0000 | 1000, // CALIB: no exact 10 ms value
                0x100...0x13c => irqWord(self.irq_enabled, (off - 0x100) / 4),
                0x180...0x1bc => irqWord(self.irq_enabled, (off - 0x180) / 4),
                0x200...0x23c => irqWord(self.irq_pending | (self.irq_level & ~self.irq_active), (off - 0x200) / 4),
                0x280...0x2bc => irqWord(self.irq_pending | (self.irq_level & ~self.irq_active), (off - 0x280) / 4),
                0x300...0x33c => irqWord(self.irq_active, (off - 0x300) / 4),
                0x380...0x3bc => 0, // ITNS: all Secure
                0x400...0x5ec => blk: {
                    const i = off - 0x400;
                    var v: u32 = 0;
                    for (0..4) |b| {
                        if (i + b < num_irqs) v |= @as(u32, self.irq_priority[i + b]) << @intCast(b * 8);
                    }
                    break :blk v;
                },
                0xd00 => 0x411f_d210, // CPUID: Cortex-M33 r1p0
                0xd04 => self.icsr(),
                0xd08 => self.vtor,
                0xd0c => 0xfa05_0000 | (@as(u32, self.prigroup) << 8),
                0xd10 => self.scr,
                0xd14 => self.ccr,
                0xd18, 0xd1c, 0xd20 => std.mem.readInt(u32, self.shpr[off - 0xd18 ..][0..4], .little),
                0xd24 => self.shcsrRead(),
                0xd28 => self.cfsr,
                0xd2c => self.hfsr,
                0xd34 => self.mmfar,
                0xd38 => self.bfar,
                0xd40 => 0x0000_0030, // ID_PFR0: Thumb, Thumb-2
                0xd44 => 0x0000_0520, // ID_PFR1: M profile, Security Extension
                0xd88 => self.cpacr,
                0xd8c => self.nsacr,
                0xd90 => 0x0000_0800, // MPU_TYPE: 8 regions
                0xd94...0xdcc => self.mpu_regs[(off - 0xd94) / 4],
                0xdd0 => self.sau_ctrl,
                0xdd4 => 8, // SAU_TYPE: 8 regions
                0xdf0 => 0, // DHCSR: no debugger
                0xdfc => self.demcr,
                0xf34 => self.fpccr,
                0xf38 => self.fpcar,
                0xf3c => self.fpdscr,
                0xf40 => 0x1011_0021, // MVFR0: single precision, square root, divide
                0xf44 => 0x1100_0011, // MVFR1
                0xf48 => 0x0000_0040, // MVFR2: VRINT, VSEL, VMAXNM and the like
                else => 0,
            };
        }

        fn syst_csr_read(self: *Self) u32 {
            const v = self.syst_csr;
            self.syst_csr &= ~@as(u32, 1 << 16); // COUNTFLAG clears on read
            return v;
        }

        fn icsr(self: *Self) u32 {
            var v: u32 = self.ipsr;
            if (self.highestPending()) |n| v |= n << 12;
            if (self.irq_pending != 0 or self.sys_pending != 0) v |= 1 << 22; // ISRPENDING
            if (self.sys_pending & (1 << Exception.systick) != 0) v |= 1 << 26;
            if (self.sys_pending & (1 << Exception.pendsv) != 0) v |= 1 << 28;
            if (self.sys_pending & (1 << Exception.nmi) != 0) v |= 1 << 31;
            // RETTOBASE: no other exception active
            const others = (@popCount(self.sys_active) + @popCount(self.irq_active)) <= 1;
            if (others) v |= 1 << 11;
            return v;
        }

        fn shcsrRead(self: *const Self) u32 {
            var v = self.shcsr & 0x007f_0000;
            if (self.sys_active & (1 << Exception.mem_manage) != 0) v |= 1 << 0;
            if (self.sys_active & (1 << Exception.bus_fault) != 0) v |= 1 << 1;
            if (self.sys_active & (1 << Exception.hard_fault) != 0) v |= 1 << 2;
            if (self.sys_active & (1 << Exception.usage_fault) != 0) v |= 1 << 3;
            if (self.sys_active & (1 << Exception.svcall) != 0) v |= 1 << 7;
            if (self.sys_active & (1 << Exception.debug_monitor) != 0) v |= 1 << 8;
            if (self.sys_active & (1 << Exception.pendsv) != 0) v |= 1 << 10;
            if (self.sys_active & (1 << Exception.systick) != 0) v |= 1 << 11;
            if (self.sys_pending & (1 << Exception.svcall) != 0) v |= 1 << 15;
            return v;
        }

        fn writeScs(self: *Self, addr: u32, val: u32) void {
            const off = addr - scs_base;
            switch (off) {
                0x008 => self.actlr = val,
                0x010 => self.syst_csr = (self.syst_csr & (1 << 16)) | (val & 7),
                0x014 => self.syst_rvr = val & 0xff_ffff,
                0x018 => {
                    self.syst_cvr = 0;
                    self.syst_csr &= ~@as(u32, 1 << 16);
                },
                0x100...0x13c => self.irq_enabled |= @as(u64, val) << @intCast(((off - 0x100) / 4) * 32),
                0x180...0x1bc => self.irq_enabled &= ~(@as(u64, val) << @intCast(((off - 0x180) / 4) * 32)),
                0x200...0x23c => self.irq_pending |= @as(u64, val) << @intCast(((off - 0x200) / 4) * 32),
                0x280...0x2bc => self.irq_pending &= ~(@as(u64, val) << @intCast(((off - 0x280) / 4) * 32)),
                0x400...0x5ec => {
                    const i = off - 0x400;
                    for (0..4) |b| {
                        if (i + b < num_irqs) self.irq_priority[i + b] = @as(u8, @truncate(val >> @intCast(b * 8))) & prio_mask;
                    }
                },
                0xd04 => {
                    if (val & (1 << 31) != 0) self.sys_pending |= 1 << Exception.nmi;
                    if (val & (1 << 28) != 0) self.sys_pending |= 1 << Exception.pendsv;
                    if (val & (1 << 27) != 0) self.sys_pending &= ~@as(u16, 1 << Exception.pendsv);
                    if (val & (1 << 26) != 0) self.sys_pending |= 1 << Exception.systick;
                    if (val & (1 << 25) != 0) self.sys_pending &= ~@as(u16, 1 << Exception.systick);
                },
                0xd08 => self.vtor = val & 0xffff_ff80,
                0xd0c => {
                    if (val >> 16 != 0x05fa) return;
                    if (arch != .v6m) self.prigroup = @truncate(val >> 8);
                    if (val & (1 << 2) != 0) self.reset_requested = true;
                },
                0xd10 => self.scr = val & 0x1e,
                0xd14 => self.ccr = (val & 0x0000_031a) | 0x201,
                0xd18, 0xd1c, 0xd20 => {
                    const i = off - 0xd18;
                    for (0..4) |b| self.shpr[i + b] = @as(u8, @truncate(val >> @intCast(b * 8))) & prio_mask;
                },
                0xd24 => {
                    // (Armv6-M has no configurable faults to enable: they are all HardFaults)
                    self.shcsr = val & (if (arch == .v6m) 0 else 0x007f_0000);
                    if (val & (1 << 15) != 0) self.sys_pending |= 1 << Exception.svcall;
                },
                0xd28 => self.cfsr &= ~val,
                0xd2c => self.hfsr &= ~val,
                0xd34 => self.mmfar = val,
                0xd38 => self.bfar = val,
                0xd88 => self.cpacr = val & 0x00f0_ffff,
                0xd8c => self.nsacr = val,
                0xd94...0xdcc => self.mpu_regs[(off - 0xd94) / 4] = val,
                0xdd0 => self.sau_ctrl = val & 3,
                0xdfc => self.demcr = val,
                0xf00 => {
                    // STIR: pend an interrupt
                    if (val & 0x1ff < num_irqs) self.irq_pending |= @as(u64, 1) << @intCast(val & 0x1ff);
                },
                0xf34 => self.fpccr = val,
                0xf38 => self.fpcar = val,
                0xf3c => self.fpdscr = val,
                else => {},
            }
        }

        /// Whether the coprocessor `cp` may be used (CPACR).
        pub fn coprocessorEnabled(self: *const Self, cp: u4) bool {
            return (self.cpacr >> (@as(u5, cp) * 2)) & 3 != 0;
        }
    };
}

/// A bus of RAM, for the tests.
const TestBus = struct {
    mem: [0x1000]u8 = @splat(0),

    fn at(self: *TestBus, addr: u32, n: u32) error{BusFault}![]u8 {
        if (addr < 0x2000_0000 or addr - 0x2000_0000 + n > self.mem.len) return error.BusFault;
        return self.mem[addr - 0x2000_0000 ..][0..n];
    }
    pub fn read8(self: *TestBus, _: u1, addr: u32) error{BusFault}!u8 {
        return (try self.at(addr, 1))[0];
    }
    pub fn read16(self: *TestBus, _: u1, addr: u32) error{BusFault}!u16 {
        return std.mem.readInt(u16, (try self.at(addr, 2))[0..2], .little);
    }
    pub fn read32(self: *TestBus, _: u1, addr: u32) error{BusFault}!u32 {
        return std.mem.readInt(u32, (try self.at(addr, 4))[0..4], .little);
    }
    pub fn write8(self: *TestBus, _: u1, addr: u32, v: u8) error{BusFault}!void {
        (try self.at(addr, 1))[0] = v;
    }
    pub fn write16(self: *TestBus, _: u1, addr: u32, v: u16) error{BusFault}!void {
        std.mem.writeInt(u16, (try self.at(addr, 2))[0..2], v, .little);
    }
    pub fn write32(self: *TestBus, _: u1, addr: u32, v: u32) error{BusFault}!void {
        std.mem.writeInt(u32, (try self.at(addr, 4))[0..4], v, .little);
    }
    pub fn coprocessor(_: *TestBus, _: u1, _: CoprocessorOp) error{Undefined}!u64 {
        return error.Undefined;
    }
    pub fn sendEvent(_: *TestBus, _: u1) void {}
};

/// Runs `code` (Thumb, from 0x20000100) until it stops at a BKPT.
fn runTest(bus: *TestBus, core: anytype, code: []const u8) !void {
    std.mem.writeInt(u32, bus.mem[0..4], 0x2000_1000, .little); // SP
    std.mem.writeInt(u32, bus.mem[4..8], 0x2000_0101, .little); // PC
    @memcpy(bus.mem[0x100..][0..code.len], code);
    core.reset(bus, 0x2000_0000);
    core.cpacr = 0xf << 20; // the FPU on
    for (0..1000) |_| {
        core.step(bus);
        if (core.halted != null) return;
    }
    return error.TestDidNotStop;
}

test "the M33 runs Thumb-2 integer, DSP and floating point instructions" {
    // movs r0, #5; movw r1, #0x1234; movt r1, #0x5678; adds r2, r0, r1; uxtb r3, r1;
    // rev r4, r1; ubfx r5, r1, #4, #8; sdiv r6, r1, r0; smlad r7, r0, r1, r2; vmov s0, r0;
    // vcvt.f32.s32 s0, s0; vmul.f32 s1, s0, s0; vcvt.s32.f32 s2, s1; vmov r8, s2;
    // vpush {s0-s1}; vpop {s2-s3}; vmrs APSR_nzcv, fpscr; cmp r0, #5; it eq; moveq r9, #1;
    // bkpt #0
    const hex = "052041f23421c5f278614218cbb20cbac1f3071591fbf0f620fb012700ee100ab8eec00a60ee000abdeee01a11ee108a2ded020abdec021af1ee10fa052808bf4ff0010900be";
    var code: [hex.len / 2]u8 = undefined;
    _ = try std.fmt.hexToBytes(&code, hex);
    var bus: TestBus = .{};
    var core: CortexM33(TestBus) = .{};
    try runTest(&bus, &core, &code);
    const r1: u32 = 0x5678_1234;
    try std.testing.expectEqual(r1, core.r[1]);
    try std.testing.expectEqual(r1 + 5, core.r[2]);
    try std.testing.expectEqual(@as(u32, 0x34), core.r[3]);
    try std.testing.expectEqual(@as(u32, 0x3412_7856), core.r[4]);
    try std.testing.expectEqual(@as(u32, 0x23), core.r[5]);
    try std.testing.expectEqual(r1 / 5, core.r[6]);
    try std.testing.expectEqual(5 * 0x1234 +% (r1 + 5), core.r[7]);
    try std.testing.expectEqual(@as(u32, 25), core.r[8]);
    try std.testing.expectEqual(@as(f32, 25.0), core.fpu.getS(3));
    try std.testing.expectEqual(@as(u32, 1), core.r[9]);
    try std.testing.expectEqual(@as(u32, 0x2000_1000), core.r[13]);
}

test "the M0+ runs Armv6-M's instructions, and faults on the rest" {
    // movs r0, #5; lsls r1, r0, #2; bl (the next); dsb; bkpt #0
    const ok = [_]u8{ 0x05, 0x20, 0x81, 0x00, 0x00, 0xf0, 0x00, 0xf8, 0xbf, 0xf3, 0x4f, 0x8f, 0x00, 0xbe };
    var bus: TestBus = .{};
    var core: CortexM0Plus(TestBus) = .{};
    // Its HardFault handler: BKPT at 0x180
    std.mem.writeInt(u32, bus.mem[12..16], 0x2000_0181, .little);
    std.mem.writeInt(u16, bus.mem[0x180..0x182], 0xbe00, .little);
    try runTest(&bus, &core, &ok);
    try std.testing.expectEqual(@as(u32, 20), core.r[1]);
    try std.testing.expectEqual(@as(u9, 0), core.ipsr);

    // Not Armv6-M's: CBZ, IT, a 32-bit MOVW; and an unaligned LDR (adr r0, .; adds r0, #1; ldr r1, [r0])
    const bad = [_][]const u8{
        &.{ 0x00, 0xb1, 0x00, 0xbe },
        &.{ 0x08, 0xbf, 0x00, 0xbe },
        &.{ 0x41, 0xf2, 0x34, 0x21, 0x00, 0xbe },
        &.{ 0x00, 0xa0, 0x01, 0x30, 0x01, 0x68, 0x00, 0xbe },
    };
    for (bad) |code| {
        core = .{};
        try runTest(&bus, &core, code);
        try std.testing.expectEqual(@as(u9, 3), core.ipsr);
        try std.testing.expectEqual(@as(u32, 0x2000_0180), core.r[15]);
    }

    // Two bits of priority
    try core.write(&bus, u8, scs_base + 0x400, 0xff);
    try std.testing.expectEqual(@as(u8, 0xc0), core.irq_priority[0]);
}

test "a store exclusive is an event: a WFE after it returns at once" {
    // ldrex r1, [r0]; strex r2, r1, [r0]; wfe; wfe
    const code = [_]u8{ 0x50, 0xe8, 0x00, 0x1f, 0x40, 0xe8, 0x00, 0x12, 0x20, 0xbf, 0x20, 0xbf };
    var bus: TestBus = .{};
    var core: CortexM33(TestBus) = .{};
    std.mem.writeInt(u32, bus.mem[0..4], 0x2000_1000, .little);
    std.mem.writeInt(u32, bus.mem[4..8], 0x2000_0101, .little);
    @memcpy(bus.mem[0x100..][0..code.len], &code);
    core.reset(&bus, 0x2000_0000);
    core.r[0] = 0x2000_0200;
    for (0..3) |_| core.step(&bus);
    try std.testing.expectEqual(@as(u32, 0), core.r[2]); // it held
    try std.testing.expectEqual(.awake, core.sleep);
    core.step(&bus);
    try std.testing.expectEqual(.wfe, core.sleep);
}

test "WFE and WFI sleep, and an event keeps WFE awake once" {
    // wfe; wfe
    const code = [_]u8{ 0x20, 0xbf, 0x20, 0xbf };
    var bus: TestBus = .{};
    var core: CortexM33(TestBus) = .{};
    std.mem.writeInt(u32, bus.mem[0..4], 0x2000_1000, .little);
    std.mem.writeInt(u32, bus.mem[4..8], 0x2000_0101, .little);
    @memcpy(bus.mem[0x100..][0..code.len], &code);
    core.reset(&bus, 0x2000_0000);
    core.event = true;
    core.step(&bus);
    try std.testing.expectEqual(.awake, core.sleep);
    try std.testing.expect(!core.event);
    core.step(&bus);
    try std.testing.expectEqual(.wfe, core.sleep);

    // wfi
    std.mem.writeInt(u16, bus.mem[0x100..][0..2], 0xbf30, .little);
    core.reset(&bus, 0x2000_0000);
    core.step(&bus);
    try std.testing.expectEqual(.wfi, core.sleep);
}
