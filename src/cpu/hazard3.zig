//! Hazard3, the RISC-V core the RP2350 has two of beside its Cortex-M33s: a small in-order
//! machine-mode RV32 core. What the Pico SDK's `rp2350-riscv` builds need of it is RV32IMAC
//! with Zicsr and Zifencei, the bit manipulation extensions (Zba, Zbb, Zbs, Zbkb), the
//! compressed extras (Zcb, Zcmp), and Hazard3's own additions: its external interrupt
//! controller in CSRs where an Arm core has the NVIC, and `h3.block`/`h3.unblock` where an Arm
//! core has WFE and SEV.
//!
//! `Bus` is the chip around the core, the same contract `cortex_m.zig` asks for, since it is
//! the same chip on the other side of it:
//! - `read8`, `read16`, `read32(bus, core, addr) error{BusFault}!T` and the matching `write`s;
//! - `sendEvent(bus, core)`, for `h3.unblock`.
//!
//! And optionally `hostCall(bus, core: *Hazard3(Bus), imm8) bool`: whether the chip ran a
//! custom-0 instruction itself, which is how the made-up boot ROM's functions are run here
//! (`rp2.zig`), as `UDF #imm8` is on the Arm side. The core is always in machine mode: the
//! SDK's firmware never leaves it, so user mode and the PMP are not modelled.
//!
//! There is no vector table and no System Control Space: the core starts at an address and
//! traps through `mtvec`, and everything else it talks to is on the bus.

const std = @import("std");

/// Why the core stopped.
pub const Halt = enum { lockup, breakpoint };

/// The exception codes `mcause` takes (with its top bit clear).
pub const Cause = struct {
    pub const insn_misaligned: u32 = 0;
    pub const insn_fault: u32 = 1;
    pub const illegal_insn: u32 = 2;
    pub const breakpoint: u32 = 3;
    pub const load_misaligned: u32 = 4;
    pub const load_fault: u32 = 5;
    pub const store_misaligned: u32 = 6;
    pub const store_fault: u32 = 7;
    pub const ecall_u: u32 = 8;
    pub const ecall_m: u32 = 11;
};

/// The interrupt codes `mcause` takes (with its top bit set), which are `mie` and `mip`'s bits.
pub const Irq = struct {
    pub const software: u5 = 3;
    pub const timer: u5 = 7;
    pub const external: u5 = 11;
};

/// The external interrupt lines the chip has, as the Arm side's NVIC has.
pub const num_irqs = 52;

/// `meicontext`'s fields: the interrupt a handler is in, and the bits around setting the
/// standard timer and soft interrupts aside while it runs.
const meicontext_mreteirq: u32 = 1 << 0;
const meicontext_clearts: u32 = 1 << 1;
const meicontext_msiesave: u32 = 1 << 2;
const meicontext_mtiesave: u32 = 1 << 3;
const meicontext_ts: u32 = meicontext_clearts | meicontext_msiesave | meicontext_mtiesave;
const meicontext_irq_lsb = 4;

/// `mcountinhibit`'s bits: the cycle counter, and the one for instructions retired.
const countinhibit_cy: u32 = 1 << 0;
const countinhibit_ir: u32 = 1 << 2;

/// `mstatus`'s bits, of the few that mean anything in a machine-mode-only core.
const mstatus_mie: u32 = 1 << 3;
const mstatus_mpie: u32 = 1 << 7;
const mstatus_mpp: u32 = 3 << 11;
/// Machine mode borrows user mode's reach for loads and stores.
const mstatus_mprv: u32 = 1 << 17;
/// Whether user mode may wait for an interrupt.
const mstatus_tw: u32 = 1 << 21;
const mstatus_mask: u32 = mstatus_mie | mstatus_mpie | mstatus_mpp | mstatus_mprv | mstatus_tw;

/// The levels the core runs at: Hazard3 has machine and user, and no supervisor between.
pub const Priv = enum(u2) { user = 0, machine = 3 };

/// The protection regions the RP2350's Hazard3 has, of the sixteen the standard allows;
/// the rest are not there and read as zero.
pub const num_pmp = 8;
/// A region's configuration. The RP2350 has read and execute the other way round from
/// where the standard puts them (erratum RP2350-E6).
const pmp_x: u8 = 1 << 0;
const pmp_w: u8 = 1 << 1;
const pmp_r: u8 = 1 << 2;
const pmp_a_lsb = 3;
/// The only kind of region the chip matches: naturally aligned and a power of two.
const pmp_a_napot: u8 = 3;
const pmp_l: u8 = 1 << 7;
/// An address counts four bytes at a time, and holds thirty-four bits' worth.
const pmp_addr_mask: u32 = 0x3fff_ffff;
/// The triggers the RP2350 has, each of which watches for one instruction's address.
pub const num_triggers = 4;
/// `tdata1`'s fields. Its type says what the trigger watches for, and is fixed: an
/// address, matched whole, which only an instruction being executed can trip.
const tdata1_type_lsb = 28;
const tdata1_type_match: u32 = 2;
const tdata1_dmode: u32 = 1 << 27;
const tdata1_hit: u32 = 1 << 20;
const tdata1_action: u32 = 0xf << 12;
const tdata1_m: u32 = 1 << 6;
const tdata1_u: u32 = 1 << 3;
const tdata1_execute: u32 = 1 << 2;
/// What a program may put in it: whether the trigger is on at each level, what trips it,
/// and whether it has been tripped. A debugger is the only thing that could ask for any
/// of the rest, and there is none here.
const tdata1_mask: u32 = tdata1_hit | tdata1_m | tdata1_u | tdata1_execute;

/// The smallest region is thirty-two bytes, which is three of an address's low bits.
const pmp_granule = 3;

pub fn Hazard3(comptime Bus: type) type {
    return struct {
        const Self = @This();

        /// x0 to x31. x0 is always zero: `set` drops what is written to it.
        x: [32]u32 = @splat(0),
        pc: u32 = 0,

        /// Which of the chip's cores this is.
        core_id: u1 = 0,

        mstatus: u32 = 0,
        mie: u32 = 0,
        /// The pending bits the core raises itself; the external line is worked out from the
        /// interrupt controller's own state (`externalPending`).
        mip: u32 = 0,
        mtvec: u32 = 0,
        mepc: u32 = 0,
        mcause: u32 = 0,
        mtval: u32 = 0,
        mscratch: u32 = 0,
        /// What `mcycle` and `minstret` are offset by, where firmware has written to them.
        mcycle_offset: u64 = 0,
        minstret_offset: u64 = 0,
        /// `mcountinhibit`: which counters are stopped, and what each read while it was
        mcountinhibit: u32 = 0,
        /// `mcounteren`: which counters user mode may read for itself.
        mcounteren: u32 = 0,
        /// The level the core is running at, which starts at machine.
        priv: Priv = .machine,
        /// The protection regions: what each covers and what it allows, and which of them
        /// machine mode holds itself to without locking them (`pmpcfgm0`).
        pmpcfg: [num_pmp]u8 = @splat(0),
        pmpaddr: [num_pmp]u32 = @splat(0),
        pmpcfgm: u32 = 0,
        /// The triggers: what each watches for, and the address it watches.
        tdata1: [num_triggers]u32 = @splat(0),
        tdata2: [num_triggers]u32 = @splat(0),
        tselect: u32 = 0,
        /// Which triggers are armed, so that a core with none need not look at them.
        triggers_armed: u32 = 0,

        /// Which regions are on, so that a core with none need not look at them at all.
        pmp_active: u8 = 0,
        mcycle_stopped: u64 = 0,
        minstret_stopped: u64 = 0,
        /// Instructions retired, for `minstret`.
        instret: u64 = 0,

        /// The external interrupt lines as the chip drives them: a line held high stays pending.
        irq_level: u64 = 0,
        irq_enabled: u64 = 0,
        irq_force: u64 = 0,
        /// What each interrupt's priority is, which decides which is taken first and which
        /// may interrupt the handler of another.
        irq_priority: [num_irqs]u4 = @splat(0),
        /// `meicontext`: the interrupt the handler is in and the priorities around it. Its
        /// `preempt` field is the lowest priority that may interrupt what is running.
        meicontext: u32 = 0,
        /// `msleep`: how deeply the core sleeps, which only the chip's power saving cares
        /// about.
        msleep: u32 = 0,

        /// Cycles run (and slept), which `mcycle` counts.
        cycles: u64 = 0,
        /// The core clock in cycles a microsecond, which the chip's timers go by.
        cycles_per_us: u32 = 150,

        /// Asleep in `wfi` (until an interrupt pends) or `h3.block` (until an event).
        sleep: enum { awake, wfi, block } = .awake,
        /// The event register `h3.block` waits on, which `h3.unblock` sets.
        event: bool = false,
        /// Stopped: an `ebreak`, or a trap with nowhere to go.
        halted: ?Halt = null,
        /// The address a load reserved, if the reservation still stands.
        exclusive: ?u32 = null,
        /// A reset the firmware asked for, for the chip to act on.
        reset_requested: bool = false,

        /// A trap taken: the instruction it happened in is over, and the core is at `mtvec`.
        const Trap = error{Trap};

        // ---- Registers ----------------------------------------------------------------------

        /// Writes a register, unless it is x0, which stays zero.
        pub inline fn set(self: *Self, r: u5, v: u32) void {
            if (r != 0) self.x[r] = v;
        }

        // ---- Reset --------------------------------------------------------------------------

        /// Resets the core and starts it at `entry`. A RISC-V core has no vector table: where
        /// it begins is simply an address, which on the RP2350 the boot ROM has worked out.
        pub fn reset(self: *Self, bus: *Bus, entry: u32) void {
            _ = bus;
            const id = self.core_id;
            const per_us = self.cycles_per_us;
            const cycles = self.cycles;
            self.* = .{ .core_id = id, .cycles_per_us = per_us, .cycles = cycles };
            self.pc = entry;
        }

        // ---- Memory protection --------------------------------------------------------------

        /// What a region covers: its first and last byte.
        const Range = struct { base: u32, last: u32 };

        /// The stretch a region's address stands for. The run of ones at the bottom of the
        /// address says how far it reaches, and the chip's own smallest is thirty-two bytes,
        /// so the bits below that count as set however they were written.
        fn pmpRange(a: u32) Range {
            const addr = (a & pmp_addr_mask) | ((1 << (pmp_granule - 1)) - 1);
            // The smallest a region on is comes to eight bytes, doubling with each further
            // bit set at the bottom of the address
            const bits = @ctz(~addr) + 3;
            if (bits >= 32) return .{ .base = 0, .last = std.math.maxInt(u32) };
            const size = @as(u32, 1) << @intCast(bits);
            const base = (addr << 2) & ~(size - 1);
            return .{ .base = base, .last = base + (size - 1) };
        }

        /// Whether the regions let an access of `len` bytes at `addr` go ahead. The
        /// lowest-numbered region the address falls in is the one that decides, and where
        /// none of them covers it, only machine mode may go on.
        fn pmpAllows(self: *const Self, addr: u32, len: u32, want: u8, priv: Priv) bool {
            if (self.pmp_active == 0) return priv == .machine;
            for (self.pmpcfg, self.pmpaddr, 0..) |cfg, a, n| {
                if (self.pmp_active & (@as(u8, 1) << @intCast(n)) == 0) continue;
                const r = pmpRange(a);
                const end = addr +% (len - 1);
                if (end < r.base or addr > r.last) continue;
                // An access only partly inside a region does not go ahead at all
                if (addr < r.base or end > r.last) return false;
                // A region holds machine mode to it only where it is locked, or where
                // `pmpcfgm0` says to without locking it
                const on_m = cfg & pmp_l != 0 or self.pmpcfgm & (@as(u32, 1) << @intCast(n)) != 0;
                if (priv == .machine and !on_m) return true;
                return cfg & want != 0;
            }
            return priv == .machine;
        }

        /// The level a load or store goes at, which machine mode can take from the level it
        /// came from: that is what `mstatus.MPRV` is for. A fetch always goes at its own.
        fn dataPriv(self: *const Self) Priv {
            if (self.priv != .machine or self.mstatus & mstatus_mprv == 0) return self.priv;
            return if (self.mstatus & mstatus_mpp == mstatus_mpp) .machine else .user;
        }

        // ---- Memory -------------------------------------------------------------------------

        /// Loads from the bus. Hazard3 has no hardware for unaligned accesses: they trap.
        fn load(self: *Self, bus: *Bus, comptime T: type, addr: u32) Trap!T {
            const n = @bitSizeOf(T) / 8;
            if (n > 1 and addr % n != 0) return self.trap(Cause.load_misaligned, addr);
            if (!self.pmpAllows(addr, n, pmp_r, self.dataPriv())) return self.trap(Cause.load_fault, addr);
            const v = switch (T) {
                u8 => bus.read8(self.core_id, addr),
                u16 => bus.read16(self.core_id, addr),
                u32 => bus.read32(self.core_id, addr),
                else => @compileError("no such load"),
            };
            return v catch self.trap(Cause.load_fault, addr);
        }

        fn store(self: *Self, bus: *Bus, comptime T: type, addr: u32, v: T) Trap!void {
            const n = @bitSizeOf(T) / 8;
            if (n > 1 and addr % n != 0) return self.trap(Cause.store_misaligned, addr);
            if (!self.pmpAllows(addr, n, pmp_w, self.dataPriv())) {
                _ = self.trap(Cause.store_fault, addr) catch {};
                return error.Trap;
            }
            const done = switch (T) {
                u8 => bus.write8(self.core_id, addr, v),
                u16 => bus.write16(self.core_id, addr, v),
                u32 => bus.write32(self.core_id, addr, v),
                else => @compileError("no such store"),
            };
            return done catch {
                _ = self.trap(Cause.store_fault, addr) catch {};
                return error.Trap;
            };
        }

        // ---- Traps --------------------------------------------------------------------------

        /// Takes a trap: what the instruction was doing is given up, `mepc` is left at the
        /// instruction itself (a trap is returned from by running it again, bar `ecall` and
        /// `ebreak`), and the core goes to `mtvec`.
        fn trap(self: *Self, cause: u32, tval: u32) Trap {
            self.enter(cause, tval, self.pc);
            return error.Trap;
        }

        fn enter(self: *Self, cause: u32, tval: u32, epc: u32) void {
            // Nowhere to go: firmware that traps before it has set mtvec would spin at zero on
            // the chip, which is of no use to anyone watching it here
            if (self.mtvec & ~@as(u32, 3) == 0) {
                self.halted = .lockup;
                return;
            }
            self.mepc = epc;
            self.mcause = cause;
            self.mtval = tval;
            self.mstatus = (self.mstatus & ~(mstatus_mpie | mstatus_mie | mstatus_mpp)) |
                (if (self.mstatus & mstatus_mie != 0) mstatus_mpie else 0) |
                (if (self.priv == .machine) mstatus_mpp else 0);
            self.priv = .machine;
            const base = self.mtvec & ~@as(u32, 3);
            // Vectored mode, which the SDK uses: an interrupt goes to its own entry, four
            // bytes apart; everything else goes to the base
            self.pc = if (self.mtvec & 3 == 1 and cause >> 31 != 0)
                base +% (cause & 0x7fff_ffff) *% 4
            else
                base;
        }

        // ---- Interrupts ---------------------------------------------------------------------

        /// Sets the external interrupt lines (a bit an IRQ).
        pub fn setIrqLevels(self: *Self, levels: u64) void {
            self.irq_level = levels;
        }

        /// The interrupts that are through to the controller: enabled, and either driven by
        /// the chip or forced by the firmware.
        fn irqsThrough(self: *const Self) u64 {
            return (self.irq_level | self.irq_force) & self.irq_enabled;
        }

        /// The lowest priority that may interrupt what is running, from `meicontext`.
        fn preemptLevel(self: *const Self) u8 {
            return @truncate(self.meicontext >> 16 & 0x1f);
        }

        /// The interrupt to take next: the highest priority of those through, and the
        /// lowest-numbered of those. Null where none is through at all.
        pub fn nextIrq(self: *const Self) ?u32 {
            var through = self.irqsThrough();
            var best: ?u32 = null;
            var best_prio: u8 = 0;
            while (through != 0) {
                const n = @ctz(through);
                through &= through - 1;
                if (n >= num_irqs) break;
                const prio: u8 = self.irq_priority[n];
                if (best == null or prio > best_prio) {
                    best = n;
                    best_prio = prio;
                }
            }
            return best;
        }

        /// Whether an external interrupt is through, and high enough priority to interrupt
        /// what is running.
        pub fn externalPending(self: *const Self) bool {
            const n = self.nextIrq() orelse return false;
            return @as(u8, self.irq_priority[n]) + 1 > self.preemptLevel();
        }

        /// What `mip` reads: what the core has pending, with the external bit as the interrupt
        /// controller has it.
        fn mipRead(self: *const Self) u32 {
            const ext = @as(u32, 1) << Irq.external;
            return (self.mip & ~ext) | (if (self.externalPending()) ext else 0);
        }

        /// The interrupt to take, if one is through and interrupts are on. External first, then
        /// software, then the timer, as the privileged spec orders them.
        fn pendingIrq(self: *const Self) ?u5 {
            if (self.mstatus & mstatus_mie == 0) return null;
            const through = self.mipRead() & self.mie;
            for ([_]u5{ Irq.external, Irq.software, Irq.timer }) |n| {
                if (through >> n & 1 != 0) return n;
            }
            return null;
        }

        /// Whether anything is pending that would wake the core from `wfi`, which does not
        /// care whether interrupts are enabled.
        pub fn wakePending(self: *const Self) bool {
            return self.mipRead() & self.mie != 0;
        }

        /// Takes a pending interrupt, if there is one. `mepc` is the instruction that has not
        /// run yet.
        fn takeInterrupt(self: *Self) bool {
            const n = self.pendingIrq() orelse return false;
            self.enter((1 << 31) | @as(u32, n), 0, self.pc);
            self.sleep = .awake;
            return true;
        }

        // ---- Running ------------------------------------------------------------------------

        /// Where the core is: the chip asks both of its kinds of core this.
        pub fn programCounter(self: *const Self) u32 {
            return self.pc;
        }

        /// Everything that decides what the core does next, in one number: where two reads of
        /// a peripheral register with the same one are the same read, gone round again.
        pub fn stateHash(self: *const Self) u64 {
            var h = std.hash.Wyhash.init(0);
            h.update(std.mem.asBytes(&self.x));
            h.update(std.mem.asBytes(&self.pc));
            h.update(std.mem.asBytes(&self.mstatus));
            return h.final();
        }

        /// An event arrived: a core blocked on one carries on.
        pub fn wakeOnEvent(self: *Self) void {
            if (self.sleep == .block) self.sleep = .awake;
        }

        /// Counts `n` cycles.
        pub fn tick(self: *Self, n: u32) void {
            self.cycles += n;
        }

        /// Runs one instruction (or sleeps a cycle, or takes a trap).
        pub fn step(self: *Self, bus: *Bus) void {
            if (self.halted != null) return;
            if (self.sleep == .wfi and self.wakePending()) self.sleep = .awake;
            if (self.sleep == .block and self.event) {
                self.event = false;
                self.sleep = .awake;
            }
            if (self.takeInterrupt()) return;
            if (self.sleep != .awake) {
                self.tick(1);
                return;
            }
            const pc = self.pc;
            if (self.triggerFires(pc)) {
                self.markTrigger(pc);
                _ = self.trap(Cause.breakpoint, pc) catch {};
                self.tick(1);
                return;
            }
            if (!self.pmpAllows(pc, 2, pmp_x, self.priv)) {
                _ = self.trap(Cause.insn_fault, pc) catch {};
                self.tick(1);
                return;
            }
            const lo = bus.read16(self.core_id, pc) catch {
                _ = self.trap(Cause.insn_fault, pc) catch {};
                self.tick(1);
                return;
            };
            // The bottom two bits say how long it is: 16 bits unless both are set
            if (lo & 3 != 3) {
                if (self.runCompressed(lo, pc, bus)) |next| {
                    self.pc = next;
                    self.instret += 1;
                } else |_| {}
                self.tick(1);
                return;
            }
            if (!self.pmpAllows(pc +% 2, 2, pmp_x, self.priv)) {
                _ = self.trap(Cause.insn_fault, pc) catch {};
                self.tick(1);
                return;
            }
            const hi = bus.read16(self.core_id, pc +% 2) catch {
                _ = self.trap(Cause.insn_fault, pc) catch {};
                self.tick(1);
                return;
            };
            const insn = @as(u32, lo) | @as(u32, hi) << 16;
            if (self.run(bus, insn, pc)) |next| {
                self.pc = next;
                self.instret += 1;
            } else |_| {}
            self.tick(1);
        }

        // ---- The instructions -----------------------------------------------------------------

        inline fn rd(i: u32) u5 {
            return @truncate(i >> 7);
        }
        inline fn rs1(i: u32) u5 {
            return @truncate(i >> 15);
        }
        inline fn rs2(i: u32) u5 {
            return @truncate(i >> 20);
        }
        inline fn funct3(i: u32) u3 {
            return @truncate(i >> 12);
        }
        inline fn funct7(i: u32) u7 {
            return @truncate(i >> 25);
        }
        /// The immediate of an I-type instruction, sign extended.
        inline fn immI(i: u32) u32 {
            return @bitCast(@as(i32, @bitCast(i)) >> 20);
        }
        inline fn immS(i: u32) u32 {
            const v = (i >> 7 & 0x1f) | (i >> 25 << 5);
            return signExtend(v, 12);
        }
        inline fn immB(i: u32) u32 {
            const v = (i >> 8 & 0xf) << 1 | (i >> 25 & 0x3f) << 5 | (i >> 7 & 1) << 11 | (i >> 31) << 12;
            return signExtend(v, 13);
        }
        inline fn immU(i: u32) u32 {
            return i & 0xffff_f000;
        }
        inline fn immJ(i: u32) u32 {
            const v = (i >> 21 & 0x3ff) << 1 | (i >> 20 & 1) << 11 | (i >> 12 & 0xff) << 12 | (i >> 31) << 20;
            return signExtend(v, 21);
        }

        inline fn signExtend(v: u32, comptime bits: u5) u32 {
            const shift: u5 = @intCast(32 - @as(u32, bits));
            return @bitCast(@as(i32, @bitCast(v << shift)) >> shift);
        }

        /// Runs one 32-bit instruction at `pc`; what comes back is where to go next.
        fn run(self: *Self, bus: *Bus, i: u32, pc: u32) Trap!u32 {
            const a = self.x[rs1(i)];
            const b = self.x[rs2(i)];
            const next = pc +% 4;
            switch (@as(u7, @truncate(i))) {
                // LUI, AUIPC
                0x37 => self.set(rd(i), immU(i)),
                0x17 => self.set(rd(i), pc +% immU(i)),
                // JAL, JALR
                0x6f => {
                    self.set(rd(i), next);
                    return pc +% immJ(i);
                },
                0x67 => {
                    if (funct3(i) != 0) return self.trap(Cause.illegal_insn, i);
                    const to = (a +% immI(i)) & ~@as(u32, 1);
                    self.set(rd(i), next);
                    return to;
                },
                // Branches
                0x63 => {
                    const taken = switch (funct3(i)) {
                        0 => a == b,
                        1 => a != b,
                        4 => @as(i32, @bitCast(a)) < @as(i32, @bitCast(b)),
                        5 => @as(i32, @bitCast(a)) >= @as(i32, @bitCast(b)),
                        6 => a < b,
                        7 => a >= b,
                        else => return self.trap(Cause.illegal_insn, i),
                    };
                    if (taken) return pc +% immB(i);
                },
                // Loads
                0x03 => {
                    const addr = a +% immI(i);
                    const v: u32 = switch (funct3(i)) {
                        0 => signExtend(try self.load(bus, u8, addr), 8),
                        1 => signExtend(try self.load(bus, u16, addr), 16),
                        2 => try self.load(bus, u32, addr),
                        4 => try self.load(bus, u8, addr),
                        5 => try self.load(bus, u16, addr),
                        else => return self.trap(Cause.illegal_insn, i),
                    };
                    self.set(rd(i), v);
                },
                // Stores
                0x23 => {
                    const addr = a +% immS(i);
                    switch (funct3(i)) {
                        0 => try self.store(bus, u8, addr, @truncate(b)),
                        1 => try self.store(bus, u16, addr, @truncate(b)),
                        2 => try self.store(bus, u32, addr, b),
                        else => return self.trap(Cause.illegal_insn, i),
                    }
                },
                // Register and immediate arithmetic
                0x13 => self.set(rd(i), try self.opImm(i, a)),
                0x33 => {
                    // Hazard3 puts its two power instructions in `slt`s that write x0, which
                    // do nothing at all on another RISC-V core: h3.block waits for an event
                    // the way the Arm side's WFE does, and h3.unblock sends one. Were the
                    // encoding not these, they would simply be the no-ops they look like.
                    if (i == 0x0000_2033) { // h3.block
                        if (self.event) self.event = false else self.sleep = .block;
                        return next;
                    }
                    if (i == 0x0010_2033) { // h3.unblock
                        self.event = true;
                        bus.sendEvent(self.core_id);
                        return next;
                    }
                    self.set(rd(i), try self.op(i, a, b));
                },
                // FENCE and FENCE.I: this core runs one instruction at a time and has no
                // caches of its own, so there is nothing to order
                0x0f => {},
                // custom-0: Hazard3's multi-bit extracts, and the made-up instruction the
                // chip runs the boot ROM's functions by, as `UDF #imm8` is on the Arm side
                0x0b => switch (funct3(i)) {
                    // h3.bextm, h3.bextmi: some bits out of the middle of a word, where the
                    // width is in the instruction and the position in a register or with it
                    0 => self.set(rd(i), a >> @truncate(b & 0x1f) & bextMask(funct7(i) >> 1)),
                    4 => self.set(rd(i), a >> @truncate(immI(i) & 0x1f) & bextMask(@truncate(immI(i) >> 6))),
                    7 => {
                        if (!@hasDecl(Bus, "hostCall")) return self.trap(Cause.illegal_insn, i);
                        if (!bus.hostCall(self, @truncate(i >> 20))) return self.trap(Cause.illegal_insn, i);
                    },
                    else => return self.trap(Cause.illegal_insn, i),
                },
                // The A extension: the reservation pair, and the read-modify-writes
                0x2f => {
                    if (funct3(i) != 2) return self.trap(Cause.illegal_insn, i);
                    try self.atomic(bus, i, a, b);
                },
                0x73 => return self.system(i, pc),
                else => return self.trap(Cause.illegal_insn, i),
            }
            return next;
        }

        /// OP-IMM: the immediate arithmetic and shifts, and the single-operand instructions
        /// the bit manipulation extensions put in the room left by the shifts' funct7.
        fn opImm(self: *Self, i: u32, a: u32) Trap!u32 {
            const imm = immI(i);
            const shamt: u5 = @truncate(rs2(i));
            return switch (funct3(i)) {
                0 => a +% imm,
                1 => switch (funct7(i)) {
                    0x00 => a << shamt,
                    0x14 => a | @as(u32, 1) << shamt, // bseti
                    0x24 => a & ~(@as(u32, 1) << shamt), // bclri
                    0x34 => a ^ @as(u32, 1) << shamt, // binvi
                    0x30 => switch (rs2(i)) {
                        0 => @clz(a),
                        1 => @ctz(a),
                        2 => @popCount(a),
                        4 => signExtend(a & 0xff, 8), // sext.b
                        5 => signExtend(a & 0xffff, 16), // sext.h
                        else => self.trap(Cause.illegal_insn, i),
                    },
                    0x04 => if (rs2(i) == 0x0f) zip(a) else self.trap(Cause.illegal_insn, i),
                    else => self.trap(Cause.illegal_insn, i),
                },
                2 => @intFromBool(@as(i32, @bitCast(a)) < @as(i32, @bitCast(imm))),
                3 => @intFromBool(a < imm),
                4 => a ^ imm,
                5 => switch (funct7(i)) {
                    0x00 => a >> shamt,
                    0x20 => @bitCast(@as(i32, @bitCast(a)) >> shamt),
                    0x24 => a >> shamt & 1, // bexti
                    0x30 => std.math.rotr(u32, a, @as(u32, shamt)), // rori
                    0x14 => if (rs2(i) == 7) orcb(a) else self.trap(Cause.illegal_insn, i),
                    0x34 => switch (rs2(i)) {
                        0x18 => @byteSwap(a), // rev8
                        0x07 => brev8(a),
                        else => self.trap(Cause.illegal_insn, i),
                    },
                    0x04 => if (rs2(i) == 0x0f) unzip(a) else self.trap(Cause.illegal_insn, i),
                    else => self.trap(Cause.illegal_insn, i),
                },
                6 => a | imm,
                7 => a & imm,
            };
        }

        /// OP: the register arithmetic, and the two-operand bit manipulation.
        fn op(self: *Self, i: u32, a: u32, b: u32) Trap!u32 {
            const shamt: u5 = @truncate(b);
            const sa: i32 = @bitCast(a);
            const sb: i32 = @bitCast(b);
            return switch (funct7(i)) {
                1 => self.mulDiv(i, a, b),
                0x00 => switch (funct3(i)) {
                    0 => a +% b,
                    1 => a << shamt,
                    2 => @intFromBool(sa < sb), // (slt, which is also h3.block: see `run`)
                    3 => @intFromBool(a < b),
                    4 => a ^ b,
                    5 => a >> shamt,
                    6 => a | b,
                    7 => a & b,
                },
                0x20 => switch (funct3(i)) {
                    0 => a -% b,
                    4 => ~(a ^ b), // xnor
                    5 => @bitCast(sa >> shamt),
                    6 => a | ~b, // orn
                    7 => a & ~b, // andn
                    else => self.trap(Cause.illegal_insn, i),
                },
                // Zba: the shifted adds, which an array index compiles to
                0x10 => switch (funct3(i)) {
                    2 => (a << 1) +% b,
                    4 => (a << 2) +% b,
                    6 => (a << 3) +% b,
                    else => self.trap(Cause.illegal_insn, i),
                },
                0x05 => switch (funct3(i)) {
                    4 => @bitCast(@min(sa, sb)),
                    5 => @min(a, b),
                    6 => @bitCast(@max(sa, sb)),
                    7 => @max(a, b),
                    else => self.trap(Cause.illegal_insn, i),
                },
                0x30 => switch (funct3(i)) {
                    1 => std.math.rotl(u32, a, @as(u32, shamt)),
                    5 => std.math.rotr(u32, a, @as(u32, shamt)),
                    else => self.trap(Cause.illegal_insn, i),
                },
                // Zbs: the single bit instructions
                0x14 => if (funct3(i) == 1) a | @as(u32, 1) << shamt else self.trap(Cause.illegal_insn, i),
                0x24 => switch (funct3(i)) {
                    1 => a & ~(@as(u32, 1) << shamt), // bclr
                    5 => a >> shamt & 1, // bext
                    else => self.trap(Cause.illegal_insn, i),
                },
                0x34 => if (funct3(i) == 1) a ^ @as(u32, 1) << shamt else self.trap(Cause.illegal_insn, i),
                // Zbkb: putting halves and bytes together (zext.h is pack with x0)
                0x04 => switch (funct3(i)) {
                    4 => (a & 0xffff) | b << 16,
                    7 => (a & 0xff) | (b & 0xff) << 8,
                    else => self.trap(Cause.illegal_insn, i),
                },
                else => self.trap(Cause.illegal_insn, i),
            };
        }

        /// How many bits `h3.bextm` keeps: one to eight, the field being one less than that.
        fn bextMask(nbits_less_one: u32) u32 {
            return @as(u32, 0xff) >> @intCast(7 - (nbits_less_one & 7));
        }

        /// orc.b: each byte becomes all ones where any of its bits was set.
        fn orcb(a: u32) u32 {
            var out: u32 = 0;
            for (0..4) |n| {
                const sh: u5 = @intCast(n * 8);
                if (a >> sh & 0xff != 0) out |= @as(u32, 0xff) << sh;
            }
            return out;
        }

        /// brev8: the bits of each byte turned round, the bytes left where they are.
        fn brev8(a: u32) u32 {
            var out: u32 = 0;
            for (0..4) |n| {
                const sh: u5 = @intCast(n * 8);
                out |= @as(u32, @bitReverse(@as(u8, @truncate(a >> sh)))) << sh;
            }
            return out;
        }

        /// zip: the two halves shuffled together, a bit of each in turn.
        fn zip(a: u32) u32 {
            var out: u32 = 0;
            for (0..16) |n| {
                const bit: u5 = @intCast(n);
                out |= (a >> bit & 1) << (bit * 2);
                out |= (a >> (bit + 16) & 1) << (bit * 2 + 1);
            }
            return out;
        }

        /// unzip: what `zip` did, undone.
        fn unzip(a: u32) u32 {
            var out: u32 = 0;
            for (0..16) |n| {
                const bit: u5 = @intCast(n);
                out |= (a >> (bit * 2) & 1) << bit;
                out |= (a >> (bit * 2 + 1) & 1) << (bit + 16);
            }
            return out;
        }

        /// The M extension: multiply and divide. Division by zero and the one overflowing
        /// division have answers of their own, rather than trapping.
        fn mulDiv(self: *Self, i: u32, a: u32, b: u32) Trap!u32 {
            _ = self;
            const sa: i32 = @bitCast(a);
            const sb: i32 = @bitCast(b);
            return switch (funct3(i)) {
                0 => a *% b,
                1 => @truncate(@as(u64, @bitCast(@as(i64, sa) * @as(i64, sb))) >> 32),
                2 => @truncate(@as(u64, @bitCast(@as(i64, sa) * @as(i64, @as(u32, b)))) >> 32),
                3 => @truncate((@as(u64, a) * @as(u64, b)) >> 32),
                4 => if (b == 0) 0xffff_ffff else if (sa == std.math.minInt(i32) and sb == -1) a else @bitCast(@divTrunc(sa, sb)),
                5 => if (b == 0) 0xffff_ffff else a / b,
                6 => if (b == 0) a else if (sa == std.math.minInt(i32) and sb == -1) 0 else @bitCast(@rem(sa, sb)),
                7 => if (b == 0) a else a % b,
            };
        }

        /// SYSTEM: the CSR instructions, and the handful that are not.
        fn system(self: *Self, i: u32, pc: u32) Trap!u32 {
            const next = pc +% 4;
            if (funct3(i) == 0) {
                return switch (i >> 20) {
                    // ECALL, EBREAK
                    0 => {
                        self.enter(if (self.priv == .machine) Cause.ecall_m else Cause.ecall_u, 0, pc);
                        return error.Trap;
                    },
                    1 => {
                        // No debugger is attached, so this stops the core, as BKPT does on the
                        // Arm side: it is what firmware that has given up runs
                        self.halted = .breakpoint;
                        return next;
                    },
                    // MRET
                    0x302 => {
                        if (self.priv != .machine) return self.trap(Cause.illegal_insn, i);
                        self.mstatus = (self.mstatus & ~mstatus_mie) |
                            (if (self.mstatus & mstatus_mpie != 0) mstatus_mie else 0) | mstatus_mpie;
                        // Back to the level that was interrupted, leaving MPP at the lowest
                        // the core has. Machine mode's reach goes back with it.
                        const back: Priv = if (self.mstatus & mstatus_mpp == mstatus_mpp) .machine else .user;
                        self.mstatus &= ~mstatus_mpp;
                        if (back != .machine) self.mstatus &= ~mstatus_mprv;
                        self.priv = back;
                        // Where the handler asked for it, the preemption levels move back a
                        // place as well, so that what the interrupted code could be
                        // interrupted by it can be interrupted by again
                        if (self.meicontext & 1 != 0) {
                            const ppreempt = self.meicontext >> 24 & 0xf;
                            const pppreempt = self.meicontext >> 28 & 0xf;
                            self.meicontext = (self.meicontext & 0x0000_fffe) |
                                (ppreempt << 16) | (pppreempt << 24);
                        }
                        return self.mepc;
                    },
                    // WFI
                    0x105 => {
                        // User mode may wait only where mstatus.TW lets it
                        if (self.priv != .machine and self.mstatus & mstatus_tw != 0)
                            return self.trap(Cause.illegal_insn, i);
                        if (!self.wakePending()) self.sleep = .wfi;
                        return next;
                    },
                    else => self.trap(Cause.illegal_insn, i),
                };
            }
            const num: u12 = @truncate(i >> 20);
            // User mode reaches only the CSRs meant for it, and only the counters that
            // `mcounteren` hands it
            if (self.priv != .machine) {
                if ((num >> 8) & 3 != 0 or !self.counterAllowed(num))
                    return self.trap(Cause.illegal_insn, i);
            }
            if (num >= 0xbe0 and num <= 0xbe4) return self.arrayCsr(i, pc);
            if (num == 0xbe5) return self.meicontextCsr(i, pc);
            const write_only = rd(i) == 0;
            // The immediate forms (bit 2 of funct3) take the value from the rs1 field itself
            const v = if (funct3(i) & 4 != 0) @as(u32, rs1(i)) else self.x[rs1(i)];
            const read_only = funct3(i) & 3 != 1 and rs1(i) == 0;
            const old = if (write_only and funct3(i) & 3 == 1) 0 else self.csrRead(num) orelse
                return self.trap(Cause.illegal_insn, i);
            if (!read_only) {
                const new = switch (funct3(i) & 3) {
                    1 => v,
                    2 => old | v,
                    else => old & ~v,
                };
                if (!self.csrWrite(num, new)) return self.trap(Cause.illegal_insn, i);
            }
            self.set(rd(i), old);
            return next;
        }

        /// The A extension, word width: `lr.w` and `sc.w` on a reservation the chip breaks for
        /// us when the other core writes the same place, and the read-modify-writes, which are
        /// one step here and so are atomic by construction.
        fn atomic(self: *Self, bus: *Bus, i: u32, addr: u32, v: u32) Trap!void {
            const op5: u5 = @truncate(funct7(i) >> 2);
            if (op5 == 0x02) { // lr.w
                const old = try self.load(bus, u32, addr);
                self.exclusive = addr;
                self.set(rd(i), old);
                return;
            }
            if (op5 == 0x03) { // sc.w: zero where it held, one where it did not
                const held = self.exclusive != null and self.exclusive.? == addr;
                if (addr % 4 != 0) return self.trap(Cause.store_misaligned, addr);
                if (held) try self.store(bus, u32, addr, v);
                self.exclusive = null;
                self.set(rd(i), @intFromBool(!held));
                return;
            }
            const old = try self.load(bus, u32, addr);
            const so: i32 = @bitCast(old);
            const sv: i32 = @bitCast(v);
            const new: u32 = switch (op5) {
                0x00 => old +% v, // amoadd.w
                0x01 => v, // amoswap.w
                0x04 => old ^ v, // amoxor.w
                0x08 => old | v, // amoor.w
                0x0c => old & v, // amoand.w
                0x10 => if (so < sv) old else v, // amomin.w
                0x14 => if (so > sv) old else v, // amomax.w
                0x18 => @min(old, v), // amominu.w
                0x1c => @max(old, v), // amomaxu.w
                else => return self.trap(Cause.illegal_insn, i),
            };
            try self.store(bus, u32, addr, new);
            self.set(rd(i), old);
        }

        // ---- The compressed instructions ------------------------------------------------------

        /// The registers the three-bit fields pick: x8 to x15.
        inline fn rdShort(hw: u16) u5 {
            return @as(u5, @truncate(hw >> 2 & 7)) + 8;
        }
        inline fn rs1Short(hw: u16) u5 {
            return @as(u5, @truncate(hw >> 7 & 7)) + 8;
        }

        /// Runs one 16-bit instruction. They are the common instructions in half the room, so
        /// each is a shorthand for one of the instructions above.
        fn runCompressed(self: *Self, hw: u16, pc: u32, bus: *Bus) Trap!u32 {
            const i: u32 = hw;
            const next = pc +% 2;
            const f3: u3 = @truncate(i >> 13);
            const rd_full: u5 = @truncate(i >> 7);
            const rs2_full: u5 = @truncate(i >> 2);
            switch (@as(u2, @truncate(i))) {
                // Quadrant 0: the stack-pointer-relative address, and the short loads and stores
                0 => switch (f3) {
                    0 => { // c.addi4spn
                        const imm = (i >> 11 & 3) << 4 | (i >> 7 & 0xf) << 6 | (i >> 6 & 1) << 2 | (i >> 5 & 1) << 3;
                        if (imm == 0) return self.trap(Cause.illegal_insn, i);
                        self.set(rdShort(hw), self.x[2] +% imm);
                    },
                    2 => { // c.lw
                        const addr = self.x[rs1Short(hw)] +% lwOffset(i);
                        self.set(rdShort(hw), try self.load(bus, u32, addr));
                    },
                    6 => { // c.sw
                        const addr = self.x[rs1Short(hw)] +% lwOffset(i);
                        try self.store(bus, u32, addr, self.x[rdShort(hw)]);
                    },
                    // Zcb: the short byte and halfword loads and stores
                    4 => {
                        const base = self.x[rs1Short(hw)];
                        const half = (i >> 5 & 1) << 1;
                        const byte = half | (i >> 6 & 1);
                        switch (@as(u2, @truncate(i >> 10))) {
                            0 => self.set(rdShort(hw), try self.load(bus, u8, base +% byte)), // c.lbu
                            1 => { // c.lh, c.lhu
                                const v = try self.load(bus, u16, base +% half);
                                self.set(rdShort(hw), if (i >> 6 & 1 != 0) signExtend(v, 16) else v);
                            },
                            2 => try self.store(bus, u8, base +% byte, @truncate(self.x[rdShort(hw)])), // c.sb
                            3 => try self.store(bus, u16, base +% half, @truncate(self.x[rdShort(hw)])), // c.sh
                        }
                    },
                    else => return self.trap(Cause.illegal_insn, i),
                },
                // Quadrant 1: the short arithmetic, jumps and branches
                1 => switch (f3) {
                    0 => self.set(rd_full, self.x[rd_full] +% ciImm(i)), // c.addi, c.nop
                    1 => { // c.jal
                        self.set(1, next);
                        return pc +% cjOffset(i);
                    },
                    2 => self.set(rd_full, ciImm(i)), // c.li
                    3 => { // c.lui, c.addi16sp
                        if (rd_full == 2) {
                            const imm = signExtend((i >> 12 & 1) << 9 | (i >> 6 & 1) << 4 |
                                (i >> 5 & 1) << 6 | (i >> 3 & 3) << 7 | (i >> 2 & 1) << 5, 10);
                            if (imm == 0) return self.trap(Cause.illegal_insn, i);
                            self.x[2] = self.x[2] +% imm;
                        } else {
                            const imm = signExtend((i >> 12 & 1) << 17 | (i >> 2 & 0x1f) << 12, 18);
                            if (imm == 0 or rd_full == 0) return self.trap(Cause.illegal_insn, i);
                            self.set(rd_full, imm);
                        }
                    },
                    4 => { // the short arithmetic
                        const r = rs1Short(hw);
                        const shamt: u5 = @truncate((i >> 12 & 1) << 5 | (i >> 2 & 0x1f));
                        switch (@as(u2, @truncate(i >> 10))) {
                            0 => self.x[r] = self.x[r] >> shamt, // c.srli
                            1 => self.x[r] = @bitCast(@as(i32, @bitCast(self.x[r])) >> shamt), // c.srai
                            2 => self.x[r] = self.x[r] & ciImm(i), // c.andi
                            3 => {
                                const b2 = self.x[rdShort(hw)];
                                if (i >> 12 & 1 == 0) {
                                    self.x[r] = switch (@as(u2, @truncate(i >> 5))) {
                                        0 => self.x[r] -% b2, // c.sub
                                        1 => self.x[r] ^ b2, // c.xor
                                        2 => self.x[r] | b2, // c.or
                                        3 => self.x[r] & b2, // c.and
                                    };
                                } else switch (@as(u2, @truncate(i >> 5))) {
                                    // Zcb: a short multiply, and the extensions of a byte or
                                    // a halfword that a cast compiles to
                                    2 => self.x[r] = self.x[r] *% b2, // c.mul
                                    3 => self.x[r] = switch (@as(u3, @truncate(i >> 2))) {
                                        0 => self.x[r] & 0xff, // c.zext.b
                                        1 => signExtend(self.x[r] & 0xff, 8), // c.sext.b
                                        2 => self.x[r] & 0xffff, // c.zext.h
                                        3 => signExtend(self.x[r] & 0xffff, 16), // c.sext.h
                                        5 => ~self.x[r], // c.not
                                        else => return self.trap(Cause.illegal_insn, i),
                                    },
                                    else => return self.trap(Cause.illegal_insn, i),
                                }
                            },
                        }
                    },
                    5 => return pc +% cjOffset(i), // c.j
                    6 => if (self.x[rs1Short(hw)] == 0) return pc +% cbOffset(i), // c.beqz
                    7 => if (self.x[rs1Short(hw)] != 0) return pc +% cbOffset(i), // c.bnez
                },
                // Quadrant 2: the stack-pointer-relative loads and stores, and the register moves
                2 => switch (f3) {
                    0 => { // c.slli
                        const shamt: u5 = @truncate((i >> 12 & 1) << 5 | (i >> 2 & 0x1f));
                        self.set(rd_full, self.x[rd_full] << shamt);
                    },
                    2 => { // c.lwsp
                        if (rd_full == 0) return self.trap(Cause.illegal_insn, i);
                        const off = (i >> 12 & 1) << 5 | (i >> 4 & 7) << 2 | (i >> 2 & 3) << 6;
                        self.set(rd_full, try self.load(bus, u32, self.x[2] +% off));
                    },
                    4 => {
                        const link = i >> 12 & 1 != 0;
                        if (rs2_full == 0) {
                            if (rd_full == 0) {
                                // c.ebreak: nothing is listening, so it stops the core
                                if (!link) return self.trap(Cause.illegal_insn, i);
                                self.halted = .breakpoint;
                                return next;
                            }
                            // c.jr, c.jalr
                            const to = self.x[rd_full] & ~@as(u32, 1);
                            if (link) self.set(1, next);
                            return to;
                        }
                        // c.mv, c.add
                        self.set(rd_full, (if (link) self.x[rd_full] else 0) +% self.x[rs2_full]);
                    },
                    6 => { // c.swsp
                        const off = (i >> 9 & 0xf) << 2 | (i >> 7 & 3) << 6;
                        try self.store(bus, u32, self.x[2] +% off, self.x[rs2_full]);
                    },
                    5 => return self.zcmp(i, pc, bus),
                    else => return self.trap(Cause.illegal_insn, i),
                },
                3 => unreachable, // (not a compressed instruction)
            }
            return next;
        }

        /// The registers `cm.push` and `cm.pop` work through, in the order they are stacked:
        /// the return address first, at the top, then the saved registers.
        fn listReg(n: u32) u5 {
            return switch (n) {
                0 => 1, // ra
                1 => 8, // s0
                2 => 9, // s1
                else => @intCast(18 + (n - 3)), // s2 to s11
            };
        }

        /// The register a three-bit saved-register field picks: s0, s1, then s2 upwards.
        fn sreg(n: u3) u5 {
            return if (n < 2) @as(u5, 8) + n else @as(u5, 16) + n;
        }

        /// Zcmp: one instruction for a whole prologue or epilogue. `cm.push` makes room on the
        /// stack and saves the registers at the top of it; `cm.pop` takes them back, and its
        /// return forms carry straight on to the return address.
        fn zcmp(self: *Self, i: u32, pc: u32, bus: *Bus) Trap!u32 {
            const next = pc +% 2;
            switch (@as(u3, @truncate(i >> 10))) {
                // cm.mvsa01, cm.mva01s: the arguments into saved registers and back
                3 => {
                    const r1 = sreg(@truncate(i >> 7));
                    const r2 = sreg(@truncate(i >> 2));
                    switch (@as(u2, @truncate(i >> 5))) {
                        1 => {
                            self.set(r1, self.x[10]);
                            self.set(r2, self.x[11]);
                        },
                        3 => {
                            self.set(10, self.x[r1]);
                            self.set(11, self.x[r2]);
                        },
                        else => return self.trap(Cause.illegal_insn, i),
                    }
                    return next;
                },
                6, 7 => {},
                else => return self.trap(Cause.illegal_insn, i),
            }
            const rlist: u4 = @truncate(i >> 4);
            if (rlist < 4) return self.trap(Cause.illegal_insn, i);
            // Thirteen registers at the top of the list: s10 is not one of them
            const count: u32 = if (rlist == 15) 13 else @as(u32, rlist) - 3;
            // The stack stays sixteen-byte aligned, and the spimm field adds whole sixteens
            const adj = (count * 4 + 15) / 16 * 16 + (i >> 2 & 3) * 16;
            const pop = i >> 10 & 1 != 0 or i >> 8 & 3 == 2;
            if (i >> 8 & 3 != 0 and i >> 8 & 3 != 2) return self.trap(Cause.illegal_insn, i);

            if (!pop) { // cm.push
                var addr = self.x[2];
                for (0..count) |n| {
                    addr -%= 4;
                    try self.store(bus, u32, addr, self.x[listReg(@intCast(n))]);
                }
                self.x[2] = self.x[2] -% adj;
                return next;
            }
            const top = self.x[2] +% adj;
            var addr = top;
            for (0..count) |n| {
                addr -%= 4;
                self.set(listReg(@intCast(n)), try self.load(bus, u32, addr));
            }
            self.x[2] = top;
            // cm.popretz and cm.popret go on to the return address; cm.popretz answers zero
            if (i >> 10 & 1 == 0) return next;
            if (i >> 8 & 3 == 0) self.set(10, 0);
            return self.x[1] & ~@as(u32, 1);
        }

        /// The offset of `c.lw` and `c.sw`.
        inline fn lwOffset(i: u32) u32 {
            return (i >> 10 & 7) << 3 | (i >> 6 & 1) << 2 | (i >> 5 & 1) << 6;
        }

        /// The six-bit signed immediate of `c.addi`, `c.li` and `c.andi`.
        inline fn ciImm(i: u32) u32 {
            return signExtend((i >> 12 & 1) << 5 | (i >> 2 & 0x1f), 6);
        }

        /// The jump offset of `c.j` and `c.jal`.
        inline fn cjOffset(i: u32) u32 {
            const v = (i >> 12 & 1) << 11 | (i >> 11 & 1) << 4 | (i >> 9 & 3) << 8 |
                (i >> 8 & 1) << 10 | (i >> 7 & 1) << 6 | (i >> 6 & 1) << 7 |
                (i >> 3 & 7) << 1 | (i >> 2 & 1) << 5;
            return signExtend(v, 12);
        }

        /// The branch offset of `c.beqz` and `c.bnez`.
        inline fn cbOffset(i: u32) u32 {
            const v = (i >> 12 & 1) << 8 | (i >> 10 & 3) << 3 | (i >> 5 & 3) << 6 |
                (i >> 3 & 3) << 1 | (i >> 2 & 1) << 5;
            return signExtend(v, 9);
        }

        /// Hazard3's interrupt controller is a handful of CSRs rather than a block of
        /// registers like the NVIC. Four of them are windows onto an array -- the value
        /// written picks the window in its low half and carries the bits to change in its
        /// high half -- and `meinext` hands the handler the interrupt to run next.
        fn arrayCsr(self: *Self, i: u32, pc: u32) Trap!u32 {
            const num: u12 = @truncate(i >> 20);
            const v = if (funct3(i) & 4 != 0) @as(u32, rs1(i)) else self.x[rs1(i)];
            const how: u2 = @truncate(funct3(i));
            const index = v & 0xffff;
            const data: u16 = @truncate(v >> 16);

            if (num == 0xbe4) { // meinext
                const next_irq = self.nextIrq();
                const old: u32 = if (next_irq) |n| n * 4 else 1 << 31;
                // Handing an interrupt out takes it off the force array, whether or not the
                // handler asks for the context to move on: firmware that sets an interrupt off
                // itself (as the SDK's low priority workers do) leaves the clearing to this,
                // and would otherwise be handed the same one for ever
                if (next_irq) |n| if (!(how == 1 and rd(i) == 0)) {
                    self.irq_force &= ~(@as(u64, 1) << @intCast(n));
                };
                // Writing with the update bit set moves meicontext on to this interrupt, so
                // that only something higher priority may interrupt its handler
                if (!(how != 1 and rs1(i) == 0) and v & 1 != 0) self.updateContext(next_irq);
                self.set(rd(i), old);
                return pc +% 4;
            }

            const old: u32 = (@as(u32, self.arrayWindow(num, index)) << 16) | index;
            if (!(how != 1 and rs1(i) == 0)) {
                const was = self.arrayWindow(num, index);
                const now: u16 = switch (how) {
                    1 => data,
                    2 => was | data,
                    else => was & ~data,
                };
                self.setArrayWindow(num, index, now);
            }
            self.set(rd(i), old);
            return pc +% 4;
        }

        /// The sixteen bits (or four priorities) a window holds.
        fn arrayWindow(self: *const Self, num: u12, index: u32) u16 {
            if (num == 0xbe3) { // meipra: four priorities of four bits
                var out: u16 = 0;
                for (0..4) |n| {
                    const irq = index * 4 + n;
                    if (irq < num_irqs) out |= @as(u16, self.irq_priority[irq]) << @intCast(n * 4);
                }
                return out;
            }
            if (index >= 4) return 0;
            const shift: u6 = @intCast(index * 16);
            const bits = switch (num) {
                0xbe0 => self.irq_enabled,
                0xbe1 => self.irq_level | self.irq_force, // meipa, which is read only
                else => self.irq_force, // meifa
            };
            return @truncate(bits >> shift);
        }

        fn setArrayWindow(self: *Self, num: u12, index: u32, v: u16) void {
            if (num == 0xbe3) {
                for (0..4) |n| {
                    const irq = index * 4 + n;
                    if (irq < num_irqs) self.irq_priority[irq] = @truncate(v >> @intCast(n * 4));
                }
                return;
            }
            if (index >= 4) return;
            const shift: u6 = @intCast(index * 16);
            const window = @as(u64, 0xffff) << shift;
            const set_to = (@as(u64, v) << shift) & window;
            switch (num) {
                0xbe0 => self.irq_enabled = (self.irq_enabled & ~window) | set_to,
                0xbe1 => {}, // meipa is what the chip drives, not something to write
                else => self.irq_force = (self.irq_force & ~window) | set_to,
            }
        }

        /// What `meinext` does to `meicontext` when the handler asks for the next interrupt:
        /// the old preemption levels move up a place, and the new one is one above the
        /// priority of the interrupt now being handled, so that only something higher
        /// priority interrupts it.
        /// `meicontext`, whose low bits are not plain storage: `clearts` puts the standard
        /// timer and soft interrupts out of the way, so that a handler may let higher priority
        /// external ones in without the two that know nothing of this controller coming too,
        /// and hands back in the same read what `mie` had them at. Writing those bits back,
        /// as the SDK's handler does on its way out, turns them on again.
        fn meicontextCsr(self: *Self, i: u32, pc: u32) Trap!u32 {
            const v = if (funct3(i) & 4 != 0) @as(u32, rs1(i)) else self.x[rs1(i)];
            const read_only = funct3(i) & 3 != 1 and rs1(i) == 0;
            // clearts and the two saved bits read as zero: only this access's own clear shows them
            const stored = self.meicontext & ~@as(u32, meicontext_ts);
            var old = stored;
            if (!read_only) {
                const new = switch (funct3(i) & 3) {
                    1 => v,
                    2 => stored | v,
                    else => stored & ~v,
                };
                if (new & meicontext_clearts != 0) {
                    if (self.mie & @as(u32, 1) << Irq.timer != 0) old |= meicontext_mtiesave;
                    if (self.mie & @as(u32, 1) << Irq.software != 0) old |= meicontext_msiesave;
                }
                if (new & meicontext_mtiesave != 0) self.mie |= @as(u32, 1) << Irq.timer;
                if (new & meicontext_msiesave != 0) self.mie |= @as(u32, 1) << Irq.software;
                // The clear wins over the set, where firmware asks for both at once
                if (new & meicontext_clearts != 0)
                    self.mie &= ~(@as(u32, 1) << Irq.timer | @as(u32, 1) << Irq.software);
                self.meicontext = new & ~@as(u32, meicontext_ts) & 0xff1f_9fff;
            }
            self.set(rd(i), old);
            return pc +% 4;
        }

        fn updateContext(self: *Self, next_irq: ?u32) void {
            const preempt = self.meicontext >> 16 & 0x1f;
            const ppreempt = self.meicontext >> 24 & 0xf;
            var ctx: u32 = (self.meicontext & meicontext_mreteirq) | (ppreempt << 28) | (preempt & 0xf) << 24;
            if (next_irq) |n| {
                ctx |= (@as(u32, self.irq_priority[n]) + 1) << 16;
                ctx |= (n & 0x1ff) << meicontext_irq_lsb;
            } else {
                ctx |= 1 << 15; // noirq
            }
            self.meicontext = ctx;
        }

        // ---- CSRs ---------------------------------------------------------------------------

        /// What a CSR reads, or null where there is no such CSR.
        fn csrRead(self: *Self, num: u12) ?u32 {
            const cycle = self.mcycleRead();
            const retired = self.minstretRead();
            return switch (num) {
                0x300 => self.mstatus,
                // misa: RV32 with I, M, A, C, a user level, and the rest of what Hazard3
                // has under X, none of which the standard gives a letter of its own
                0x301 => (1 << 30) | (1 << 0) | (1 << 2) | (1 << 8) | (1 << 12) | (1 << 20) | (1 << 23),
                0x304 => self.mie,
                0x305 => self.mtvec,
                0x340 => self.mscratch,
                0x341 => self.mepc,
                0x342 => self.mcause,
                0x343 => self.mtval,
                0x344 => self.mipRead(),
                0xb00, 0xc00 => @truncate(cycle),
                0xb02, 0xc02 => @truncate(retired),
                0xb80, 0xc80 => @truncate(cycle >> 32),
                0xb82, 0xc82 => @truncate(retired >> 32),
                // Who made the core, which design it is, and which build of it. There is no
                // configuration structure to point mconfigptr at.
                0xf11 => 0x493,
                0xf12 => 0x1b,
                0xf13 => 0x86fc_4e3f,
                0xf15 => 0,
                0xf14 => self.core_id,
                0xbe5 => self.meicontext,
                0xbf0 => self.msleep,
                0x320 => self.mcountinhibit,
                0x7a0 => self.tselect,
                0x7a1 => (tdata1_type_match << tdata1_type_lsb) | self.tdata1[self.triggerAt()],
                0x7a2 => self.tdata2[self.triggerAt()],
                0x3a0, 0x3a1, 0x3a2, 0x3a3 => self.pmpcfgRead(@truncate(num - 0x3a0)),
                0x3b0...0x3bf => self.pmpaddrRead(@truncate(num - 0x3b0)),
                0xbd0 => self.pmpcfgm,
                // The core has these, with nothing in them to report: no interrupts are
                // delegated, the counters a program may add are not there, and neither is
                // a trigger for a debugger to set
                0x306 => self.mcounteren,
                0x303, 0x30a, 0x310, 0x31a => 0,
                0x323...0x33f => 0, // mhpmevent3-31
                0xb03...0xb1f, 0xb83...0xb9f => 0, // mhpmcounter3-31
                0xc03...0xc1f, 0xc83...0xc9f => 0, // and as a program reads them
                else => null,
            };
        }

        /// `mcycle`, which stops where `mcountinhibit` says to and picks up from there.
        fn mcycleRead(self: *const Self) u64 {
            if (self.mcountinhibit & countinhibit_cy != 0) return self.mcycle_stopped;
            return self.cycles +% self.mcycle_offset;
        }

        /// `minstret`, the same way.
        fn minstretRead(self: *const Self) u64 {
            if (self.mcountinhibit & countinhibit_ir != 0) return self.minstret_stopped;
            return self.instret +% self.minstret_offset;
        }

        /// Notes on each trigger that watched for this address that it has been tripped.
        fn markTrigger(self: *Self, pc: u32) void {
            const here: u32 = if (self.priv == .machine) tdata1_m else tdata1_u;
            for (&self.tdata1, self.tdata2, 0..) |*cfg, at, n| {
                if (self.triggers_armed & (@as(u32, 1) << @intCast(n)) == 0) continue;
                if (cfg.* & here != 0 and at == pc) cfg.* |= tdata1_hit;
            }
        }

        /// The trigger `tselect` is pointing at.
        fn triggerAt(self: *const Self) u2 {
            return @truncate(self.tselect);
        }

        fn writeTdata1(self: *Self, v: u32) void {
            const n = self.triggerAt();
            // Only a debugger can write one it has claimed, and only a debugger can claim
            // one: the action a program may ask for is a breakpoint it handles itself
            if (self.tdata1[n] & tdata1_dmode != 0) return;
            if (v & tdata1_action != 0) return;
            self.tdata1[n] = v & tdata1_mask;
            const bit = @as(u32, 1) << n;
            if (self.tdata1[n] & tdata1_execute != 0 and self.tdata1[n] & (tdata1_m | tdata1_u) != 0)
                self.triggers_armed |= bit
            else
                self.triggers_armed &= ~bit;
        }

        /// Whether a trigger is watching for this instruction, which stops the core before
        /// it runs: the program's own handler is left to make what it will of it.
        fn triggerFires(self: *const Self, pc: u32) bool {
            if (self.triggers_armed == 0) return false;
            const here: u32 = if (self.priv == .machine) tdata1_m else tdata1_u;
            for (self.tdata1, self.tdata2, 0..) |cfg, at, n| {
                if (self.triggers_armed & (@as(u32, 1) << @intCast(n)) == 0) continue;
                if (cfg & here == 0 or at != pc) continue;
                return true;
            }
            return false;
        }

        /// Whether the core will let user mode read a counter, one bit of `mcounteren` each.
        fn counterAllowed(self: *const Self, num: u12) bool {
            if (num < 0xc00 or num > 0xc9f) return true; // not one of them
            return self.mcounteren & (@as(u32, 1) << @truncate(num & 0x1f)) != 0;
        }

        /// Four regions' configuration at a time, as `pmpcfg0` and `pmpcfg1` hold it.
        fn pmpcfgRead(self: *const Self, which: u2) u32 {
            var v: u32 = 0;
            for (0..4) |b| {
                const n = @as(usize, which) * 4 + b;
                if (n < num_pmp) v |= @as(u32, self.pmpcfg[n]) << @intCast(b * 8);
            }
            return v;
        }

        fn pmpcfgWrite(self: *Self, which: u2, v: u32) void {
            for (0..4) |b| {
                const n = @as(usize, which) * 4 + b;
                if (n >= num_pmp) continue;
                // A locked region stays as it is until the core is reset
                if (self.pmpcfg[n] & pmp_l != 0) continue;
                const byte: u8 = @truncate(v >> @intCast(b * 8));
                const kept = byte & (pmp_l | (3 << pmp_a_lsb) | pmp_r | pmp_w | pmp_x);
                // The chip has no top-of-range or four-byte regions: either turns it off
                self.pmpcfg[n] = if ((kept >> pmp_a_lsb) & 3 == pmp_a_napot)
                    kept
                else
                    kept & ~@as(u8, 3 << pmp_a_lsb);
                const bit = @as(u8, 1) << @intCast(n);
                if ((self.pmpcfg[n] >> pmp_a_lsb) & 3 == pmp_a_napot)
                    self.pmp_active |= bit
                else
                    self.pmp_active &= ~bit;
            }
        }

        fn pmpaddrRead(self: *const Self, n: u4) u32 {
            if (n >= num_pmp) return 0;
            const v = self.pmpaddr[n] & pmp_addr_mask;
            // Below the chip's smallest region the bits read as set where it is on, and as
            // clear where it is off
            return if ((self.pmpcfg[n] >> pmp_a_lsb) & 3 == pmp_a_napot)
                v | ((1 << (pmp_granule - 1)) - 1)
            else
                v & ~@as(u32, (1 << pmp_granule) - 1);
        }

        fn pmpaddrWrite(self: *Self, n: u4, v: u32) void {
            if (n >= num_pmp or self.pmpcfg[n] & pmp_l != 0) return;
            self.pmpaddr[n] = v & pmp_addr_mask;
        }

        /// Stops and starts the counters `mcountinhibit` names, each going on from what it
        /// last read rather than from where it would have got to.
        fn writeCountInhibit(self: *Self, v: u32) void {
            const next = v & (countinhibit_cy | countinhibit_ir);
            if (next & countinhibit_cy != self.mcountinhibit & countinhibit_cy) {
                if (next & countinhibit_cy != 0)
                    self.mcycle_stopped = self.mcycleRead()
                else
                    self.mcycle_offset = self.mcycle_stopped -% self.cycles;
            }
            if (next & countinhibit_ir != self.mcountinhibit & countinhibit_ir) {
                if (next & countinhibit_ir != 0)
                    self.minstret_stopped = self.minstretRead()
                else
                    self.minstret_offset = self.minstret_stopped -% self.instret;
            }
            self.mcountinhibit = next;
        }

        /// Writes a CSR; false where there is no such CSR, or it cannot be written.
        fn csrWrite(self: *Self, num: u12, v: u32) bool {
            switch (num) {
                0x300 => self.mstatus = (v & (mstatus_mask & ~mstatus_mpp)) |
                    // MPP holds machine or user, and rounds to the nearer of them
                    (if ((v >> 11) & 3 >= 2) mstatus_mpp else 0),
                0x301 => {}, // misa is fixed
                0x304 => self.mie = v,
                0x305 => self.mtvec = v,
                0x340 => self.mscratch = v,
                0x341 => self.mepc = v & ~@as(u32, 1),
                0x342 => self.mcause = v,
                0x343 => self.mtval = v,
                0x344 => self.mip = v & ~(@as(u32, 1) << Irq.external),
                0xb00 => {
                    self.mcycle_offset = v -% @as(u32, @truncate(self.cycles));
                    self.mcycle_stopped = (self.mcycle_stopped & ~@as(u64, 0xffff_ffff)) | v;
                },
                0xb02 => {
                    self.minstret_offset = v -% @as(u32, @truncate(self.instret));
                    self.minstret_stopped = (self.minstret_stopped & ~@as(u64, 0xffff_ffff)) | v;
                },
                0xb80, 0xb82 => {},
                0x320 => self.writeCountInhibit(v),
                0x7a0 => self.tselect = v & (num_triggers - 1),
                0x7a1 => self.writeTdata1(v),
                0x7a2 => if (self.tdata1[self.triggerAt()] & tdata1_dmode == 0) {
                    self.tdata2[self.triggerAt()] = v;
                },
                0x3a0, 0x3a1, 0x3a2, 0x3a3 => self.pmpcfgWrite(@truncate(num - 0x3a0), v),
                0x3b0...0x3bf => self.pmpaddrWrite(@truncate(num - 0x3b0), v),
                0xbd0 => self.pmpcfgm = v & ((1 << num_pmp) - 1),
                // Nothing to put in the ones the core keeps empty
                0x306 => self.mcounteren = v & 7,
                0x303, 0x30a, 0x310, 0x31a => {},
                0x323...0x33f => {},
                0xb03...0xb1f, 0xb83...0xb9f => {},
                0xbe5 => self.meicontext = v,
                0xbf0 => self.msleep = v,
                0xf11, 0xf12, 0xf13, 0xf14, 0xf15 => return false,
                else => return false,
            }
            return true;
        }
    };
}

// ---- Tests ----------------------------------------------------------------------------------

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
    pub fn sendEvent(_: *TestBus, _: u1) void {}
};

/// Puts RV32 instructions together, so the tests read as the assembler writes them.
pub const asm32 = struct {
    pub fn rType(opcode: u7, f3: u3, f7: u7, d: u5, a: u5, b: u5) u32 {
        return @as(u32, opcode) | @as(u32, d) << 7 | @as(u32, f3) << 12 |
            @as(u32, a) << 15 | @as(u32, b) << 20 | @as(u32, f7) << 25;
    }
    pub fn iType(opcode: u7, f3: u3, d: u5, a: u5, imm: i32) u32 {
        return @as(u32, opcode) | @as(u32, d) << 7 | @as(u32, f3) << 12 |
            @as(u32, a) << 15 | @as(u32, @as(u12, @truncate(@as(u32, @bitCast(imm))))) << 20;
    }
    pub fn sType(opcode: u7, f3: u3, a: u5, b: u5, imm: i32) u32 {
        const v: u32 = @bitCast(imm);
        return @as(u32, opcode) | (v & 0x1f) << 7 | @as(u32, f3) << 12 |
            @as(u32, a) << 15 | @as(u32, b) << 20 | (v >> 5 & 0x7f) << 25;
    }
    pub fn bType(opcode: u7, f3: u3, a: u5, b: u5, imm: i32) u32 {
        const v: u32 = @bitCast(imm);
        return @as(u32, opcode) | (v >> 11 & 1) << 7 | (v >> 1 & 0xf) << 8 | @as(u32, f3) << 12 |
            @as(u32, a) << 15 | @as(u32, b) << 20 | (v >> 5 & 0x3f) << 25 | (v >> 12 & 1) << 31;
    }
    pub fn uType(opcode: u7, d: u5, imm: u32) u32 {
        return @as(u32, opcode) | @as(u32, d) << 7 | (imm & 0xffff_f000);
    }
    pub fn jType(opcode: u7, d: u5, imm: i32) u32 {
        const v: u32 = @bitCast(imm);
        return @as(u32, opcode) | @as(u32, d) << 7 | (v >> 12 & 0xff) << 12 |
            (v >> 11 & 1) << 20 | (v >> 1 & 0x3ff) << 21 | (v >> 20 & 1) << 31;
    }

    pub fn lui(d: u5, imm: u32) u32 {
        return uType(0x37, d, imm);
    }
    pub fn auipc(d: u5, imm: u32) u32 {
        return uType(0x17, d, imm);
    }
    pub fn jal(d: u5, imm: i32) u32 {
        return jType(0x6f, d, imm);
    }
    pub fn jalr(d: u5, a: u5, imm: i32) u32 {
        return iType(0x67, 0, d, a, imm);
    }
    pub fn beq(a: u5, b: u5, imm: i32) u32 {
        return bType(0x63, 0, a, b, imm);
    }
    pub fn bne(a: u5, b: u5, imm: i32) u32 {
        return bType(0x63, 1, a, b, imm);
    }
    pub fn blt(a: u5, b: u5, imm: i32) u32 {
        return bType(0x63, 4, a, b, imm);
    }
    pub fn lw(d: u5, a: u5, imm: i32) u32 {
        return iType(0x03, 2, d, a, imm);
    }
    pub fn lbu(d: u5, a: u5, imm: i32) u32 {
        return iType(0x03, 4, d, a, imm);
    }
    pub fn lb(d: u5, a: u5, imm: i32) u32 {
        return iType(0x03, 0, d, a, imm);
    }
    pub fn sw(a: u5, b: u5, imm: i32) u32 {
        return sType(0x23, 2, a, b, imm);
    }
    pub fn sb(a: u5, b: u5, imm: i32) u32 {
        return sType(0x23, 0, a, b, imm);
    }
    pub fn addi(d: u5, a: u5, imm: i32) u32 {
        return iType(0x13, 0, d, a, imm);
    }
    pub fn slti(d: u5, a: u5, imm: i32) u32 {
        return iType(0x13, 2, d, a, imm);
    }
    pub fn xori(d: u5, a: u5, imm: i32) u32 {
        return iType(0x13, 4, d, a, imm);
    }
    pub fn ori(d: u5, a: u5, imm: i32) u32 {
        return iType(0x13, 6, d, a, imm);
    }
    pub fn andi(d: u5, a: u5, imm: i32) u32 {
        return iType(0x13, 7, d, a, imm);
    }
    pub fn slli(d: u5, a: u5, sh: u5) u32 {
        return rType(0x13, 1, 0, d, a, sh);
    }
    pub fn srli(d: u5, a: u5, sh: u5) u32 {
        return rType(0x13, 5, 0, d, a, sh);
    }
    pub fn srai(d: u5, a: u5, sh: u5) u32 {
        return rType(0x13, 5, 0x20, d, a, sh);
    }
    pub fn add(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 0, 0, d, a, b);
    }
    pub fn sub(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 0, 0x20, d, a, b);
    }
    pub fn sll(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 1, 0, d, a, b);
    }
    pub fn sltu(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 3, 0, d, a, b);
    }
    pub fn xorReg(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 4, 0, d, a, b);
    }
    pub fn mul(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 0, 1, d, a, b);
    }
    pub fn mulh(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 1, 1, d, a, b);
    }
    pub fn divu(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 5, 1, d, a, b);
    }
    pub fn remu(d: u5, a: u5, b: u5) u32 {
        return rType(0x33, 7, 1, d, a, b);
    }
    /// The A extension's instructions, word width and without the ordering bits.
    pub fn amo(op5: u5, d: u5, a: u5, b: u5) u32 {
        return rType(0x2f, 2, @as(u7, op5) << 2, d, a, b);
    }
    /// The bit manipulation instructions, which are told apart by their funct7.
    pub fn bitOp(f7: u7, f3: u3, d: u5, a: u5, b: u5) u32 {
        return rType(0x33, f3, f7, d, a, b);
    }
    pub fn bitImm(f7: u7, f3: u3, d: u5, a: u5, imm: u5) u32 {
        return rType(0x13, f3, f7, d, a, imm);
    }
    pub fn csrrw(d: u5, csr: u12, a: u5) u32 {
        return iType(0x73, 1, d, a, @as(i32, csr));
    }
    pub fn csrrs(d: u5, csr: u12, a: u5) u32 {
        return iType(0x73, 2, d, a, @as(i32, csr));
    }
    pub fn csrrci(d: u5, csr: u12, imm: u5) u32 {
        return iType(0x73, 7, d, imm, @as(i32, csr));
    }
    /// The made-up instruction the boot ROM's stubs are, which the chip runs itself.
    pub fn hostCall(imm: u8) u32 {
        return iType(0x0b, 7, 0, 0, @as(i32, imm));
    }
    /// `ret`, which is a jump to the return address.
    pub fn ret() u32 {
        return jalr(0, 1, 0);
    }
    pub fn ecall() u32 {
        return 0x73;
    }
    pub fn ebreak() u32 {
        return 0x0010_0073;
    }
    pub fn mret() u32 {
        return 0x3020_0073;
    }
    pub fn wfi() u32 {
        return 0x1050_0073;
    }
};

const start = 0x2000_0100;

/// Runs `code` from 0x20000100 until it stops at an `ebreak`.
fn runTest(bus: *TestBus, core: *Hazard3(TestBus), code: []const u32) !void {
    for (code, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(bus, start);
    for (0..1000) |_| {
        core.step(bus);
        if (core.halted != null) return;
    }
    return error.TestDidNotStop;
}

test "the RISC-V core runs the RV32I instructions, and multiply and divide" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    try runTest(&bus, &core, &.{
        a.lui(1, 0x1234_5000), //      x1 = 0x12345000
        a.addi(1, 1, 0x678), //        x1 += 0x678
        a.addi(2, 0, -5), //           x2 = -5
        a.add(3, 1, 2), //             x3 = x1 - 5
        a.sub(4, 1, 2), //             x4 = x1 + 5
        a.slli(5, 2, 4), //            x5 = -80
        a.srai(6, 5, 4), //            x6 = -5
        a.srli(7, 2, 28), //           x7 = 0xf
        a.andi(8, 1, 0x7f), //         x8 = 0x78
        a.ori(9, 0, 0x55), //          x9 = 0x55
        a.xori(10, 9, -1), //          x10 = ~0x55
        a.slti(11, 2, 0), //           x11 = 1 (-5 < 0)
        a.sltu(12, 2, 1), //           x12 = 0 (-5 unsigned is large)
        a.addi(13, 0, 7),
        a.mul(14, 13, 13), //          x14 = 49
        a.addi(15, 0, -3),
        a.mulh(16, 15, 15), //         x16 = 0 (9 fits)
        a.divu(17, 14, 13), //         x17 = 7
        a.remu(18, 14, 13), //         x18 = 0
        a.ebreak(),
    });
    try std.testing.expectEqual(@as(u32, 0x1234_5678), core.x[1]);
    try std.testing.expectEqual(@as(u32, 0x1234_5678 - 5), core.x[3]);
    try std.testing.expectEqual(@as(u32, 0x1234_5678 + 5), core.x[4]);
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -80))), core.x[5]);
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -5))), core.x[6]);
    try std.testing.expectEqual(@as(u32, 0xf), core.x[7]);
    try std.testing.expectEqual(@as(u32, 0x78), core.x[8]);
    try std.testing.expectEqual(@as(u32, 0x55), core.x[9]);
    try std.testing.expectEqual(~@as(u32, 0x55), core.x[10]);
    try std.testing.expectEqual(@as(u32, 1), core.x[11]);
    try std.testing.expectEqual(@as(u32, 0), core.x[12]);
    try std.testing.expectEqual(@as(u32, 49), core.x[14]);
    try std.testing.expectEqual(@as(u32, 0), core.x[16]);
    try std.testing.expectEqual(@as(u32, 7), core.x[17]);
    try std.testing.expectEqual(@as(u32, 0), core.x[18]);
    // x0 stays zero, whatever is written to it
    try std.testing.expectEqual(@as(u32, 0), core.x[0]);
}

test "the RISC-V core branches, jumps and reaches memory" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    try runTest(&bus, &core, &.{
        a.lui(1, 0x2000_0000), //      x1 = the RAM
        a.addi(2, 0, 0x7b), //         x2 = 123
        a.sw(1, 2, 0x20), //           [x1 + 0x20] = 123
        a.sb(1, 2, 0x24), //           [x1 + 0x24] = 123 (a byte)
        a.lw(3, 1, 0x20), //           x3 = 123
        a.lbu(4, 1, 0x24), //          x4 = 123
        a.addi(5, 0, -1),
        a.sb(1, 5, 0x28),
        a.lb(6, 1, 0x28), //           x6 = -1, sign extended
        a.lbu(7, 1, 0x28), //          x7 = 255
        // A loop of four, counting in x8
        a.addi(8, 0, 0), //            x8 = 0
        a.addi(9, 0, 4), //            x9 = 4
        a.addi(8, 8, 1), //         <- the loop
        a.blt(8, 9, -4), //            back while x8 < 4
        a.jal(10, 8), //               x10 = the return address, skipping one
        a.addi(11, 0, 1), //           (skipped)
        a.addi(12, 0, 2), //           x12 = 2
        a.ebreak(),
    });
    try std.testing.expectEqual(@as(u32, 123), core.x[3]);
    try std.testing.expectEqual(@as(u32, 123), core.x[4]);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), core.x[6]);
    try std.testing.expectEqual(@as(u32, 255), core.x[7]);
    try std.testing.expectEqual(@as(u32, 4), core.x[8]);
    try std.testing.expectEqual(@as(u32, 0), core.x[11]);
    try std.testing.expectEqual(@as(u32, 2), core.x[12]);
}

test "the RISC-V core takes a trap through mtvec and returns from it" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    // The handler sits at 0x20000200: it counts the trap, steps mepc past the ecall, and
    // returns there
    const handler: u32 = 0x2000_0200;
    for ([_]u32{
        a.csrrs(22, 0x342, 0), //      x22 = mcause
        a.addi(20, 20, 1), //          one more trap
        a.csrrs(23, 0x341, 0), //      x23 = mepc
        a.addi(23, 23, 4), //          past the ecall
        a.csrrw(0, 0x341, 23),
        a.mret(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x200 + n * 4 ..][0..4], insn, .little);

    try runTest(&bus, &core, &.{
        a.lui(1, handler),
        a.addi(1, 1, handler & 0xfff), // (lui takes only the top twenty bits)
        a.csrrw(0, 0x305, 1), //       mtvec = the handler, in direct mode
        a.addi(20, 0, 0),
        a.ecall(), //                  into the handler
        a.addi(21, 0, 9), //           and back here
        a.ebreak(),
    });
    try std.testing.expectEqual(@as(u32, 1), core.x[20]);
    try std.testing.expectEqual(@as(u32, 9), core.x[21]);
    try std.testing.expectEqual(Cause.ecall_m, core.x[22]);
    // Interrupts were turned off going in and put back by mret
    try std.testing.expectEqual(@as(u32, 0), core.mstatus & mstatus_mie);
}

test "the RISC-V core takes an interrupt where the firmware has interrupts on" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    const handler: u32 = 0x2000_0200;
    for ([_]u32{
        a.csrrs(22, 0x342, 0), //      x22 = mcause
        a.addi(20, 20, 1),
        a.mret(), //                   back to the instruction it interrupted
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x200 + n * 4 ..][0..4], insn, .little);

    for ([_]u32{
        a.lui(1, handler),
        a.addi(1, 1, handler & 0xfff),
        a.csrrw(0, 0x305, 1), //       mtvec = the handler
        a.addi(2, 0, 1 << 11),
        a.csrrs(0, 0x304, 2), //       mie: the external interrupt
        a.addi(3, 0, 8),
        a.csrrs(0, 0x300, 3), //       mstatus.MIE
        a.addi(21, 0, 1), //        <- a loop, waiting for it
        a.jal(0, 0),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);

    // Nothing is pending yet, so it goes round the loop
    for (0..20) |_| core.step(&bus);
    try std.testing.expectEqual(@as(u32, 0), core.x[20]);

    // An interrupt line driven, and enabled in the controller, is taken
    core.irq_enabled = 1 << 3;
    core.setIrqLevels(1 << 3);
    for (0..20) |_| core.step(&bus);
    try std.testing.expect(core.x[20] >= 1);
    try std.testing.expectEqual((1 << 31) | @as(u32, Irq.external), core.x[22]);

    // Let go of, it stops being taken
    core.setIrqLevels(0);
    const taken = core.x[20];
    for (0..20) |_| core.step(&bus);
    try std.testing.expectEqual(taken, core.x[20]);
}

test "the RISC-V core sleeps in wfi until something is pending" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.addi(2, 0, 1 << 11),
        a.csrrs(0, 0x304, 2), //       mie: the external interrupt, but mstatus.MIE off
        a.wfi(),
        a.addi(21, 0, 7),
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);

    for (0..20) |_| core.step(&bus);
    try std.testing.expect(core.sleep == .wfi);
    try std.testing.expectEqual(@as(u32, 0), core.x[21]);
    const slept = core.cycles;

    // wfi wakes on anything pending, whether or not interrupts are enabled, and with them off
    // the core simply carries on past it
    core.irq_enabled = 1;
    core.setIrqLevels(1);
    for (0..20) |_| core.step(&bus);
    try std.testing.expect(core.cycles > slept);
    try std.testing.expectEqual(@as(u32, 7), core.x[21]);
    try std.testing.expect(core.halted == .breakpoint);
}

/// Puts compressed instructions together, as `asm32` does the long ones. The short register
/// fields only reach x8 to x15, which is what `short` takes.
pub const asm16 = struct {
    fn short(r: u5) u16 {
        return @as(u16, r - 8) & 7;
    }
    pub fn cLi(d: u5, imm: i32) u16 {
        const v: u32 = @bitCast(imm);
        return 0b010 << 13 | @as(u16, @intCast(v >> 5 & 1)) << 12 | @as(u16, d) << 7 |
            @as(u16, @intCast(v & 0x1f)) << 2 | 1;
    }
    pub fn cAddi(d: u5, imm: i32) u16 {
        const v: u32 = @bitCast(imm);
        return @as(u16, @intCast(v >> 5 & 1)) << 12 | @as(u16, d) << 7 |
            @as(u16, @intCast(v & 0x1f)) << 2 | 1;
    }
    pub fn cSlli(d: u5, sh: u5) u16 {
        return @as(u16, d) << 7 | @as(u16, sh & 0x1f) << 2 | 2;
    }
    pub fn cMv(d: u5, b: u5) u16 {
        return 0b100 << 13 | @as(u16, d) << 7 | @as(u16, b) << 2 | 2;
    }
    pub fn cAdd(d: u5, b: u5) u16 {
        return 0b100 << 13 | 1 << 12 | @as(u16, d) << 7 | @as(u16, b) << 2 | 2;
    }
    pub fn cSwsp(b: u5, off: u32) u16 {
        return 0b110 << 13 | @as(u16, @intCast(off >> 2 & 0xf)) << 9 |
            @as(u16, @intCast(off >> 6 & 3)) << 7 | @as(u16, b) << 2 | 2;
    }
    pub fn cLwsp(d: u5, off: u32) u16 {
        return 0b010 << 13 | @as(u16, @intCast(off >> 5 & 1)) << 12 | @as(u16, d) << 7 |
            @as(u16, @intCast(off >> 2 & 7)) << 4 | @as(u16, @intCast(off >> 6 & 3)) << 2 | 2;
    }
    pub fn cAddi4spn(d: u5, imm: u32) u16 {
        return @as(u16, @intCast(imm >> 4 & 3)) << 11 | @as(u16, @intCast(imm >> 6 & 0xf)) << 7 |
            @as(u16, @intCast(imm >> 2 & 1)) << 6 | @as(u16, @intCast(imm >> 3 & 1)) << 5 |
            short(d) << 2;
    }
    pub fn cLw(d: u5, a: u5, off: u32) u16 {
        return 0b010 << 13 | @as(u16, @intCast(off >> 3 & 7)) << 10 | short(a) << 7 |
            @as(u16, @intCast(off >> 2 & 1)) << 6 | @as(u16, @intCast(off >> 6 & 1)) << 5 | short(d) << 2;
    }
    pub fn cSw(b: u5, a: u5, off: u32) u16 {
        return 0b110 << 13 | @as(u16, @intCast(off >> 3 & 7)) << 10 | short(a) << 7 |
            @as(u16, @intCast(off >> 2 & 1)) << 6 | @as(u16, @intCast(off >> 6 & 1)) << 5 | short(b) << 2;
    }
    pub fn cSub(d: u5, b: u5) u16 {
        return 0b100 << 13 | 0b11 << 10 | short(d) << 7 | short(b) << 2 | 1;
    }
    pub fn cBeqz(a: u5, off: i32) u16 {
        const v: u32 = @bitCast(off);
        return 0b110 << 13 | @as(u16, @intCast(v >> 8 & 1)) << 12 | @as(u16, @intCast(v >> 3 & 3)) << 10 |
            short(a) << 7 | @as(u16, @intCast(v >> 6 & 3)) << 5 | @as(u16, @intCast(v >> 1 & 3)) << 3 |
            @as(u16, @intCast(v >> 5 & 1)) << 2 | 1;
    }
    pub fn cJ(off: i32) u16 {
        const v: u32 = @bitCast(off);
        return 0b101 << 13 | @as(u16, @intCast(v >> 11 & 1)) << 12 | @as(u16, @intCast(v >> 4 & 1)) << 11 |
            @as(u16, @intCast(v >> 8 & 3)) << 9 | @as(u16, @intCast(v >> 10 & 1)) << 8 |
            @as(u16, @intCast(v >> 6 & 1)) << 7 | @as(u16, @intCast(v >> 7 & 1)) << 6 |
            @as(u16, @intCast(v >> 1 & 7)) << 3 | @as(u16, @intCast(v >> 5 & 1)) << 2 | 1;
    }
    pub fn cEbreak() u16 {
        return 0x9002;
    }
    /// Zcmp's stack instructions: `kind` is bits 12:8 of the encoding, which say which of
    /// push, pop, popret and popretz it is.
    pub fn cmStack(kind: u5, rlist: u4, spimm: u2) u16 {
        return 0b101 << 13 | @as(u16, kind) << 8 | @as(u16, rlist) << 4 | @as(u16, spimm) << 2 | 2;
    }
};

/// A run of instructions of either length, as a firmware image has them.
const Code = struct {
    buf: [512]u8 = @splat(0),
    len: usize = 0,

    fn w32(self: *Code, v: u32) void {
        std.mem.writeInt(u32, self.buf[self.len..][0..4], v, .little);
        self.len += 4;
    }
    fn w16(self: *Code, v: u16) void {
        std.mem.writeInt(u16, self.buf[self.len..][0..2], v, .little);
        self.len += 2;
    }
};

/// Runs a mixture of long and short instructions from 0x20000100, until it stops.
fn runCode(bus: *TestBus, core: *Hazard3(TestBus), code: *const Code) !void {
    @memcpy(bus.mem[0x100..][0..code.len], code.buf[0..code.len]);
    core.reset(bus, start);
    for (0..1000) |_| {
        core.step(bus);
        if (core.halted != null) return;
    }
    return error.TestDidNotStop;
}

test "the RISC-V core runs the compressed instructions beside the long ones" {
    const c = asm16;
    var code: Code = .{};
    code.w32(asm32.lui(2, 0x2000_0000)); //    sp = the RAM
    code.w16(c.cLi(8, 5));
    code.w16(c.cAddi(8, 3)); //                x8 = 8
    code.w16(c.cLi(9, 1));
    code.w16(c.cSlli(9, 4)); //                x9 = 16
    code.w16(c.cMv(10, 8));
    code.w16(c.cAdd(10, 9)); //                x10 = 24
    code.w16(c.cSwsp(10, 8)); //               [sp + 8] = 24
    code.w16(c.cLwsp(11, 8)); //               x11 = 24
    code.w16(c.cAddi4spn(12, 64)); //          x12 = sp + 64
    code.w16(c.cSw(10, 12, 0));
    code.w16(c.cLw(13, 12, 0)); //             x13 = 24
    code.w16(c.cSub(13, 8)); //                x13 = 16
    code.w16(c.cBeqz(14, 4)); //               x14 is zero, so the next one is skipped
    code.w16(c.cLi(15, 1));
    code.w16(c.cLi(15, 2));
    code.w16(c.cJ(4)); //                      over the next one
    code.w16(c.cLi(15, 3));
    code.w16(c.cEbreak());

    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    try runCode(&bus, &core, &code);
    try std.testing.expectEqual(@as(u32, 8), core.x[8]);
    try std.testing.expectEqual(@as(u32, 16), core.x[9]);
    try std.testing.expectEqual(@as(u32, 24), core.x[10]);
    try std.testing.expectEqual(@as(u32, 24), core.x[11]);
    try std.testing.expectEqual(@as(u32, 24), core.x[13] + 8);
    try std.testing.expectEqual(@as(u32, 2), core.x[15]);
    try std.testing.expectEqual(@as(u32, 24), std.mem.readInt(u32, bus.mem[0x40..][0..4], .little));
}

test "the RISC-V core reserves a word, swaps and adds to it" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    try runTest(&bus, &core, &.{
        a.lui(1, 0x2000_0000),
        a.addi(4, 1, 0x40), //         x4 = the word
        a.addi(2, 0, 5),
        a.sw(4, 2, 0), //              [x4] = 5
        a.amo(0x02, 3, 4, 0), //       lr.w x3, (x4): x3 = 5
        a.addi(5, 0, 9),
        a.amo(0x03, 6, 4, 5), //       sc.w x6, x5, (x4): held, so x6 = 0 and [x4] = 9
        a.amo(0x03, 7, 4, 5), //       again: the reservation is gone, so x7 = 1
        a.amo(0x00, 8, 4, 5), //       amoadd.w: x8 = 9, [x4] = 18
        a.amo(0x01, 9, 4, 0), //       amoswap.w: x9 = 18, [x4] = 0
        a.lw(10, 4, 0),
        a.ebreak(),
    });
    try std.testing.expectEqual(@as(u32, 5), core.x[3]);
    try std.testing.expectEqual(@as(u32, 0), core.x[6]);
    try std.testing.expectEqual(@as(u32, 1), core.x[7]);
    try std.testing.expectEqual(@as(u32, 9), core.x[8]);
    try std.testing.expectEqual(@as(u32, 18), core.x[9]);
    try std.testing.expectEqual(@as(u32, 0), core.x[10]);
    // A word another core writes breaks the reservation, which is the chip's to do: here it
    // is simply gone once the store exclusive has run
    try std.testing.expectEqual(@as(?u32, null), core.exclusive);
}

test "the RISC-V core runs the bit manipulation instructions the SDK is built with" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    try runTest(&bus, &core, &.{
        a.lui(1, 0x1234_5000),
        a.addi(1, 1, 0x678), //        x1 = 0x12345678
        a.addi(2, 0, 4), //            x2 = 4
        a.bitOp(0x10, 4, 3, 2, 1), //  sh2add x3, x2, x1
        a.bitOp(0x20, 7, 4, 1, 2), //  andn x4, x1, x2
        a.bitImm(0x30, 1, 5, 2, 0), // clz x5, x2
        a.bitImm(0x30, 1, 6, 2, 1), // ctz x6, x2
        a.bitImm(0x30, 1, 7, 1, 2), // cpop x7, x1
        a.bitImm(0x34, 5, 8, 1, 0x18), // rev8 x8, x1
        a.bitImm(0x14, 5, 9, 2, 7), // orc.b x9, x2
        a.bitOp(0x05, 4, 10, 1, 2), // min x10, x1, x2
        a.bitImm(0x30, 5, 11, 2, 1), // rori x11, x2, 1
        a.bitOp(0x14, 1, 12, 0, 2), // bset x12, x0, x2
        a.bitOp(0x24, 5, 13, 1, 2), // bext x13, x1, x2
        a.bitOp(0x04, 4, 14, 1, 2), // pack x14, x1, x2
        a.bitOp(0x04, 7, 15, 1, 2), // packh x15, x1, x2
        a.bitImm(0x30, 1, 16, 1, 4), // sext.b x16, x1
        a.bitImm(0x34, 5, 17, 2, 7), // brev8 x17, x2
        a.bitOp(0x30, 1, 18, 2, 2), // rol x18, x2, x2
        a.ebreak(),
    });
    const v: u32 = 0x1234_5678;
    try std.testing.expectEqual((4 << 2) +% v, core.x[3]);
    try std.testing.expectEqual(v & ~@as(u32, 4), core.x[4]);
    try std.testing.expectEqual(@as(u32, 29), core.x[5]);
    try std.testing.expectEqual(@as(u32, 2), core.x[6]);
    try std.testing.expectEqual(@as(u32, @popCount(v)), core.x[7]);
    try std.testing.expectEqual(@as(u32, 0x7856_3412), core.x[8]);
    try std.testing.expectEqual(@as(u32, 0xff), core.x[9]);
    try std.testing.expectEqual(@as(u32, 4), core.x[10]);
    try std.testing.expectEqual(@as(u32, 2), core.x[11]);
    try std.testing.expectEqual(@as(u32, 16), core.x[12]);
    try std.testing.expectEqual(@as(u32, 1), core.x[13]);
    try std.testing.expectEqual(@as(u32, 0x0004_5678), core.x[14]);
    try std.testing.expectEqual(@as(u32, 0x0478), core.x[15]);
    try std.testing.expectEqual(@as(u32, 0x78), core.x[16]);
    try std.testing.expectEqual(@as(u32, 0x20), core.x[17]);
    try std.testing.expectEqual(@as(u32, 64), core.x[18]);
}

test "the RISC-V core pushes and pops a function's registers in one instruction" {
    const a = asm32;
    const c = asm16;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    // Where cm.popretz will return to
    std.mem.writeInt(u32, bus.mem[0x80..][0..4], a.ebreak(), .little);

    var code: Code = .{};
    code.w32(a.lui(2, 0x2000_0000));
    code.w32(a.addi(2, 2, 0x200)); //          sp = 0x20000200
    code.w32(a.lui(1, 0x2000_0000));
    code.w32(a.addi(1, 1, 0x080)); //          ra = the ebreak
    code.w32(a.addi(8, 0, 11)); //             s0
    code.w32(a.addi(9, 0, 22)); //             s1
    code.w16(c.cmStack(0b11000, 6, 0)); //     cm.push {ra, s0-s1}, -16
    code.w32(a.addi(1, 0, 0)); //              and lose all three
    code.w32(a.addi(8, 0, 0));
    code.w32(a.addi(9, 0, 0));
    code.w32(a.addi(10, 0, 5)); //             a0 = 5, which popretz zeroes
    code.w16(c.cmStack(0b11100, 6, 0)); //     cm.popretz {ra, s0-s1}, 16

    try runCode(&bus, &core, &code);
    try std.testing.expectEqual(@as(u32, 0x2000_0080), core.x[1]);
    try std.testing.expectEqual(@as(u32, 11), core.x[8]);
    try std.testing.expectEqual(@as(u32, 22), core.x[9]);
    try std.testing.expectEqual(@as(u32, 0), core.x[10]);
    try std.testing.expectEqual(@as(u32, 0x2000_0200), core.x[2]);
    try std.testing.expect(core.halted == .breakpoint);
    // The three were stacked below the stack pointer, the return address at the top
    try std.testing.expectEqual(@as(u32, 0x2000_0080), std.mem.readInt(u32, bus.mem[0x1fc..][0..4], .little));
    try std.testing.expectEqual(@as(u32, 11), std.mem.readInt(u32, bus.mem[0x1f8..][0..4], .little));
    try std.testing.expectEqual(@as(u32, 22), std.mem.readInt(u32, bus.mem[0x1f4..][0..4], .little));
}

test "the RISC-V core's interrupt controller enables, prioritises and hands out interrupts" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.lui(1, (1 << 5) << 16), //   the bit for IRQ 5, in a window's high half
        a.csrrs(0, 0xbe0, 1), //       meiea: enable it, in window 0
        a.lui(2, (3 << 4) << 16),
        a.addi(2, 2, 1), //            window 1 (IRQs 4 to 7), IRQ 5 at priority 3
        a.csrrw(0, 0xbe3, 2), //       meipra
        a.csrrs(4, 0xbe1, 0), //       meipa, window 0: what is pending
        a.csrrs(5, 0xbe4, 0), //       meinext: which to run, without taking it on
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    core.setIrqLevels(1 << 5);
    for (0..40) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }
    try std.testing.expectEqual(@as(u64, 1 << 5), core.irq_enabled);
    try std.testing.expectEqual(@as(u4, 3), core.irq_priority[5]);
    try std.testing.expectEqual(@as(u32, 1 << 5), core.x[4] >> 16);
    try std.testing.expectEqual(@as(u32, 5 * 4), core.x[5]);
    try std.testing.expect(core.externalPending());

    // An interrupt only gets through where it is higher priority than what is running
    core.meicontext = 5 << 16;
    try std.testing.expect(!core.externalPending());
    core.meicontext = 3 << 16;
    try std.testing.expect(core.externalPending());

    // A line nothing drives can still be set off by the firmware itself, through meifa
    core.setIrqLevels(0);
    try std.testing.expect(!core.externalPending());
    core.irq_force = 1 << 5;
    try std.testing.expect(core.externalPending());
}

test "the RISC-V core blocks until an event, as the Arm side waits on one" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        0x0000_2033, //                h3.block
        a.addi(5, 0, 1),
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);

    for (0..10) |_| core.step(&bus);
    try std.testing.expect(core.sleep == .block);
    try std.testing.expectEqual(@as(u32, 0), core.x[5]);

    // The event it was waiting for, which on the chip comes from the other core
    core.event = true;
    for (0..10) |_| core.step(&bus);
    try std.testing.expectEqual(@as(u32, 1), core.x[5]);
    try std.testing.expect(core.halted == .breakpoint);

    // An event that arrives first is kept, so blocking on it does not wait
    core.halted = null;
    core.event = true;
    core.pc = start;
    core.step(&bus);
    try std.testing.expect(core.sleep == .awake);
    try std.testing.expect(!core.event);
}

test "a RISC-V interrupt handler's preemption level comes back with mret" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};

    // A handler's three steps: ask which interrupt it is, which raises the level that may
    // interrupt it, then hand the level back on the way out
    for ([_]u32{
        a.addi(1, 0, 1),
        a.csrrw(2, 0xbe4, 1), //       meinext, asking it to move the context on
        a.csrrs(0, 0xbe5, 1), //       meicontext.mreteirq: give the level back on mret
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    core.irq_enabled = 1 << 5;
    core.irq_priority[5] = 3;
    core.setIrqLevels(1 << 5);
    for (0..10) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }
    // Only something above priority 3 may interrupt it now
    try std.testing.expectEqual(@as(u32, 4), core.meicontext >> 16 & 0x1f);
    try std.testing.expect(!core.externalPending());

    // And on the way out it is back to where it was, so the same interrupt is through again
    core.halted = null;
    core.mepc = start;
    core.pc = start;
    std.mem.writeInt(u32, bus.mem[0x100..][0..4], a.mret(), .little);
    core.step(&bus);
    try std.testing.expectEqual(@as(u32, 0), core.meicontext >> 16 & 0x1f);
    try std.testing.expect(core.externalPending());
}

test "meicontext tells a RISC-V handler which interrupt it is in, and sets the timer's aside" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};

    // What the SDK's external interrupt vector does on its way in: save meicontext and, in the
    // same breath, put the standard timer and soft interrupts out of the way
    for ([_]u32{
        a.addi(1, 0, 1), //            the update bit
        a.addi(5, 0, 2), //            and clearts
        a.csrrw(2, 0xbe4, 1), //       meinext, asking it to move the context on
        a.csrrs(3, 0xbe5, 5), //       meicontext.clearts, with what it saved in x3
        a.csrrs(4, 0xbe5, 0), //       and meicontext itself, read plainly
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    core.mie = @as(u32, 1) << Irq.timer | @as(u32, 1) << Irq.software;
    core.irq_enabled = 1 << 37;
    core.setIrqLevels(1 << 37);
    for (0..10) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }

    // The interrupt's own number, four bits up, is what the handler indexes its table by
    try std.testing.expectEqual(@as(u32, 37), core.x[4] >> 4 & 0x1ff);
    try std.testing.expectEqual(@as(u32, 37 * 4), core.x[2]);
    // clearts hands back what mie had the two at, and they are off until they are written back
    try std.testing.expectEqual(@as(u32, 0xc), core.x[3] & 0xf);
    try std.testing.expectEqual(@as(u32, 0), core.mie);
    // It reads as gone, so that saving and restoring meicontext does not set it off again
    try std.testing.expectEqual(@as(u32, 0), core.x[4] & 0xe);

    // Writing the saved value back, as the vector does on its way out, turns the two on again
    core.halted = null;
    core.pc = start;
    std.mem.writeInt(u32, bus.mem[0x100..][0..4], a.csrrw(0, 0xbe5, 3), .little);
    core.step(&bus);
    try std.testing.expectEqual(core.mie, @as(u32, 1) << Irq.timer | @as(u32, 1) << Irq.software);
}

test "reading an interrupt out of meinext takes it off the RISC-V force array" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.addi(1, 0, 1), //            the update bit
        a.csrrw(2, 0xbe4, 1), //       meinext: the interrupt to run
        a.csrrw(3, 0xbe4, 1), //       and again, with nothing left to hand out
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    // An interrupt the firmware set off itself, as a low priority worker's is
    core.irq_enabled = 1 << 51;
    core.irq_force = 1 << 51;
    for (0..10) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }

    try std.testing.expectEqual(@as(u32, 51 * 4), core.x[2]);
    // The hardware clears it, so the handler is not handed the same one for ever
    try std.testing.expectEqual(@as(u64, 0), core.irq_force);
    try std.testing.expectEqual(@as(u32, 1) << 31, core.x[3]);
}

test "the counters a RISC-V program cannot have read as zero rather than trapping" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.csrrs(1, 0xb03, 0), //       mhpmcounter3
        a.csrrs(2, 0x323, 0), //       mhpmevent3
        a.csrrs(3, 0x310, 0), //       mstatush
        a.csrrs(4, 0x30a, 0), //       menvcfg
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    for (0..10) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }

    try std.testing.expect(core.halted == .breakpoint);
    // Not a trap: the core has them, with nothing in them to report
    try std.testing.expectEqual(@as(u32, 0), core.mcause);
    for (core.x[1..5]) |v| try std.testing.expectEqual(@as(u32, 0), v);
}

test "mcountinhibit stops a RISC-V counter where it stood" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.addi(1, 0, countinhibit_cy),
        a.csrrw(0, 0x320, 1), //       stop counting cycles
        a.csrrs(2, 0xb00, 0), //       mcycle, twice over
        a.csrrs(3, 0xb00, 0),
        a.csrrw(0, 0x320, 0), //       and start again
        a.csrrs(4, 0xb00, 0),
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    for (0..20) |_| {
        core.step(&bus);
        if (core.halted != null) break;
    }

    // It stood still while it was stopped, then picked up from there
    try std.testing.expectEqual(core.x[2], core.x[3]);
    try std.testing.expect(core.x[4] >= core.x[3]);
    try std.testing.expect(core.x[4] - core.x[3] < 8);
}

test "user level on a RISC-V core cannot reach machine's own registers" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.csrrs(5, 0x340, 0), //       mscratch, which is machine's alone
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    // User level reaches nothing at all unless a region lets it, so give it the code
    try std.testing.expect(core.csrWrite(0x3b0, (start | 0xfff) >> 2));
    try std.testing.expect(core.csrWrite(0x3a0, (@as(u32, pmp_a_napot) << pmp_a_lsb) | pmp_r | pmp_x));
    core.priv = .user;
    core.mtvec = start + 0x40;
    core.step(&bus);

    try std.testing.expectEqual(Cause.illegal_insn, core.mcause);
    // The trap goes up to machine level, and remembers what it came from
    try std.testing.expectEqual(Priv.machine, core.priv);
    try std.testing.expectEqual(@as(u32, 0), core.mstatus & mstatus_mpp);
}

test "a RISC-V protection region keeps even machine mode out of a stack guard" {
    const a = asm32;
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    for ([_]u32{
        a.lui(3, 0x2000_0000),
        a.addi(4, 0, 42),
        a.sw(3, 4, 0x200), //          into the guard
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, bus.mem[0x100 + n * 4 ..][0..4], insn, .little);
    core.reset(&bus, start);
    core.mtvec = start + 0x40;

    // Set up as the SDK's stack guard does: thirty-two bytes, nothing allowed in them, and
    // machine mode held to it without the region being locked
    const guard: u32 = 0x2000_0200;
    try std.testing.expect(core.csrWrite(0x3b0, (guard | 0xf) >> 2));
    try std.testing.expect(core.csrWrite(0xbd0, 1));
    try std.testing.expect(core.csrWrite(0x3a0, @as(u32, pmp_a_napot) << pmp_a_lsb));

    try std.testing.expect(!core.pmpAllows(guard, 4, pmp_w, .machine));
    try std.testing.expect(!core.pmpAllows(guard + 28, 4, pmp_w, .machine));
    // and only those thirty-two bytes
    try std.testing.expect(core.pmpAllows(guard + 32, 4, pmp_w, .machine));
    try std.testing.expect(core.pmpAllows(guard - 4, 4, pmp_w, .machine));

    for (0..3) |_| core.step(&bus);
    try std.testing.expectEqual(Cause.store_fault, core.mcause);
    try std.testing.expectEqual(guard, core.mtval);
    // It never reached memory
    try std.testing.expectEqual(@as(u32, 0), std.mem.readInt(u32, bus.mem[0x200..][0..4], .little));
}

test "a RISC-V region has read and execute where the RP2350 puts them, not where the standard does" {
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    core.reset(&bus, start);
    try std.testing.expect(core.csrWrite(0x3b0, (start | 0xfff) >> 2)); // a wide region
    try std.testing.expect(core.csrWrite(0x3a0, (@as(u32, pmp_a_napot) << pmp_a_lsb) | 4));

    // Bit 2 is read, as the erratum has it, and so bit 0 is execute
    try std.testing.expect(core.pmpAllows(start, 4, pmp_r, .user));
    try std.testing.expect(!core.pmpAllows(start, 4, pmp_x, .user));
    try std.testing.expect(!core.pmpAllows(start, 4, pmp_w, .user));
}

test "a RISC-V region the chip cannot match is turned off instead" {
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    core.reset(&bus, start);

    for ([_]u32{ 1, 2 }) |kind| { // top of range, and four bytes
        try std.testing.expect(core.csrWrite(0x3a0, (kind << pmp_a_lsb) | 7));
        try std.testing.expectEqual(@as(u32, 0), core.csrRead(0x3a0).? & (3 << pmp_a_lsb));
        try std.testing.expectEqual(@as(u8, 0), core.pmp_active);
    }

    // A locked region stays as it is, until the core is reset
    try std.testing.expect(core.csrWrite(0x3a0, pmp_l | (@as(u32, pmp_a_napot) << pmp_a_lsb)));
    try std.testing.expect(core.csrWrite(0x3a0, 0));
    try std.testing.expect(core.csrRead(0x3a0).? & pmp_l != 0);
    core.reset(&bus, start);
    try std.testing.expectEqual(@as(u32, 0), core.csrRead(0x3a0).?);
}

test "a RISC-V core says which core it is and what it can do" {
    var bus: TestBus = .{};
    var core: Hazard3(TestBus) = .{};
    core.reset(&bus, start);

    // Thirty-two bit, with the extensions it has and a user level to drop to
    const misa = core.csrRead(0x301).?;
    try std.testing.expectEqual(@as(u32, 1), misa >> 30);
    for ([_]u5{ 0, 2, 8, 12, 20, 23 }) |letter| { // A, C, I, M, U, and the rest under X
        try std.testing.expect(misa & (@as(u32, 1) << letter) != 0);
    }

    // Who made it, which design, and which build
    try std.testing.expectEqual(@as(u32, 0x493), core.csrRead(0xf11).?);
    try std.testing.expectEqual(@as(u32, 0x1b), core.csrRead(0xf12).?);
    try std.testing.expectEqual(@as(u32, 0x86fc_4e3f), core.csrRead(0xf13).?);
    // None of them is a program's to set
    try std.testing.expect(!core.csrWrite(0xf11, 1));
}
