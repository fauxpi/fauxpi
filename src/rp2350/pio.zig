//! The RP2350's three PIO blocks: four state machines each, running programs from the block's
//! 32-instruction memory, cycle by cycle (as their clock dividers let them), on the pins the
//! blocks own.
//!
//! The blocks run together (`Pios.run`), as state machines in one may wait on IRQ flags set in
//! another. They are driven by the chip's system clock: `run` catches them up to a cycle, from
//! one state machine clock tick to the next, and skips ahead when every running state machine
//! is stalled (as only the system, or the pins changing, can then let one go on).
//!
//! What is not modelled: the inputs' 2-cycle synchronisers (inputs are seen at once), OUT_STICKY
//! and INLINE_OUT_EN, the DMA requests, and Secure/Non-secure access.

const std = @import("std");

pub const num_blocks = 3;
pub const num_sms = 4;
/// The blocks' registers, at these addresses.
pub const bases = [num_blocks]u32{ 0x5020_0000, 0x5030_0000, 0x5040_0000 };
/// Each block's two interrupt lines: IRQ_0 is this + 2 × block, IRQ_1 one after it.
pub const first_irq = 15;

/// What the PIO needs from the chip around it.
pub fn Host(comptime T: type) type {
    return struct {
        /// The GPIOs' input levels, as `block` sees them (from its GPIOBASE).
        pub fn inputs(host: *T, block: usize) u32 {
            return host.pioInputs(block);
        }
        /// `block`'s pins changed (its outputs or their directions), at system clock `cycle`.
        pub fn pinsChanged(host: *T, cycle: u64) void {
            host.pioPinsChanged(cycle);
        }
    };
}

pub const StateMachine = struct {
    clkdiv: u32 = 1 << 16,
    execctrl: u32 = 0x1f << 12, // WRAP_TOP: 31
    shiftctrl: u32 = (1 << 19) | (1 << 18), // both shifting right
    pinctrl: u32 = 5 << 26, // SET_COUNT: 5

    pc: u5 = 0,
    x: u32 = 0,
    y: u32 = 0,
    isr: u32 = 0,
    osr: u32 = 0,
    /// How many bits have been shifted in to the ISR, and out of the OSR (0 to 32).
    isr_count: u6 = 0,
    osr_count: u6 = 32,
    /// Idle cycles still to wait, after an instruction with a delay.
    delay: u5 = 0,
    /// An instruction to run next, rather than one from the memory (from OUT EXEC or MOV EXEC,
    /// or one written to INSTR that stalled), and whether it was written to INSTR.
    latch: ?u16 = null,
    latch_forced: bool = false,
    /// An IRQ WAIT has set its flag and waits for it to be cleared.
    irq_waiting: bool = false,
    /// The last instruction stalled, and nothing has run since that could let it go on.
    stalled: bool = false,

    /// The FIFOs: TX (from the system) and RX (to it), 4 words each, or one 8 deep if joined.
    tx: Fifo = .{},
    rx: Fifo = .{},

    /// When the clock divider next lets the state machine run (a system clock cycle), and its
    /// fractional part's running total.
    next: u64 = 0,
    frac_acc: u8 = 0,
    /// The ticks it has run.
    ticks: u64 = 0,
    /// Its last instruction jumped back (or wrapped), from `back_from`: it may be in a loop.
    back: bool = false,
    back_from: u5 = 0,

    fn sideSetCount(self: *const StateMachine) u3 {
        return @truncate(self.pinctrl >> 29);
    }
    fn setCount(self: *const StateMachine) u6 {
        return @min(5, (self.pinctrl >> 26) & 7);
    }
    fn outCount(self: *const StateMachine) u6 {
        return @intCast(@min(32, (self.pinctrl >> 20) & 0x3f));
    }
    fn inBase(self: *const StateMachine) u5 {
        return @truncate(self.pinctrl >> 15);
    }
    fn sideSetBase(self: *const StateMachine) u5 {
        return @truncate(self.pinctrl >> 10);
    }
    fn setBase(self: *const StateMachine) u5 {
        return @truncate(self.pinctrl >> 5);
    }
    fn outBase(self: *const StateMachine) u5 {
        return @truncate(self.pinctrl);
    }
    fn wrapTop(self: *const StateMachine) u5 {
        return @truncate(self.execctrl >> 12);
    }
    fn wrapBottom(self: *const StateMachine) u5 {
        return @truncate(self.execctrl >> 7);
    }
    fn jmpPin(self: *const StateMachine) u5 {
        return @truncate(self.execctrl >> 24);
    }
    fn pullThresh(self: *const StateMachine) u6 {
        const t: u6 = @truncate((self.shiftctrl >> 25) & 0x1f);
        return if (t == 0) 32 else t;
    }
    fn pushThresh(self: *const StateMachine) u6 {
        const t: u6 = @truncate((self.shiftctrl >> 20) & 0x1f);
        return if (t == 0) 32 else t;
    }
    fn autopull(self: *const StateMachine) bool {
        return self.shiftctrl & (1 << 17) != 0;
    }
    fn autopush(self: *const StateMachine) bool {
        return self.shiftctrl & (1 << 16) != 0;
    }
    fn outRight(self: *const StateMachine) bool {
        return self.shiftctrl & (1 << 19) != 0;
    }
    fn inRight(self: *const StateMachine) bool {
        return self.shiftctrl & (1 << 18) != 0;
    }
    /// How many IN-mapped pins are read (the rest read 0).
    fn inMask(self: *const StateMachine) u32 {
        return lowBits(@intCast(if (self.shiftctrl & 0x1f == 0) 32 else self.shiftctrl & 0x1f));
    }
    /// FJOIN_RX_PUT or FJOIN_RX_GET: the RX FIFO's storage is registers, not a FIFO.
    fn rxRegisters(self: *const StateMachine) bool {
        return self.shiftctrl & (3 << 14) != 0;
    }

    /// The FIFOs' sizes, as FJOIN sets them.
    fn sizeFifos(self: *StateMachine) void {
        const join_tx = self.shiftctrl & (1 << 30) != 0;
        const join_rx = self.shiftctrl & (1 << 31) != 0;
        self.tx.cap = if (join_tx and join_rx) 0 else if (join_tx) 8 else if (join_rx) 0 else 4;
        self.rx.cap = if (join_tx and join_rx) 0 else if (join_rx) 8 else if (join_tx) 0 else 4;
    }

    /// SM_RESTART: clears what the state machine is part way through (not its configuration,
    /// its scratch registers, nor its FIFOs).
    fn restart(self: *StateMachine) void {
        self.isr = 0;
        self.isr_count = 0;
        self.osr_count = 32;
        self.delay = 0;
        self.latch = null;
        self.latch_forced = false;
        self.irq_waiting = false;
        self.stalled = false;
    }

    /// The clock divider, as a whole number of cycles and 256ths.
    fn divider(self: *const StateMachine) struct { int: u32, frac: u8 } {
        const int = self.clkdiv >> 16;
        return .{ .int = if (int == 0) 65536 else int, .frac = @truncate(self.clkdiv >> 8) };
    }

    /// Moves the clock divider on from one tick to the next.
    fn advanceClock(self: *StateMachine) void {
        const d = self.divider();
        const sum = @as(u16, self.frac_acc) + d.frac;
        self.frac_acc = @truncate(sum);
        self.next += d.int + (sum >> 8);
        self.ticks += 1;
    }

    /// Moves the clock divider on `k` ticks.
    fn advanceTicks(self: *StateMachine, k: u64) void {
        const d = self.divider();
        const fsum = @as(u64, self.frac_acc) + k * d.frac;
        self.next += k * d.int + (fsum >> 8);
        self.frac_acc = @truncate(fsum);
        self.ticks += k;
    }

    /// Moves the clock divider on to its first tick at or after `cycle` (without running). How
    /// many ticks that skipped.
    fn skipClockTo(self: *StateMachine, cycle: u64) u64 {
        if (self.next >= cycle) return 0;
        const d = self.divider();
        const per256 = @as(u64, d.int) * 256 + d.frac;
        // Whole ticks to skip, short by up to one; then step the rest
        var k = ((cycle - self.next) * 256) / per256;
        self.advanceTicks(k);
        while (self.next < cycle) {
            self.advanceClock();
            k += 1;
        }
        return k;
    }
};

pub const Fifo = struct {
    buf: [8]u32 = @splat(0),
    head: u3 = 0,
    len: u4 = 0,
    cap: u4 = 4,

    pub fn full(self: *const Fifo) bool {
        return self.len >= self.cap;
    }
    pub fn empty(self: *const Fifo) bool {
        return self.len == 0;
    }
    fn push(self: *Fifo, v: u32) void {
        self.buf[(@as(u4, self.head) + self.len) & 7] = v;
        self.len += 1;
    }
    fn pop(self: *Fifo) u32 {
        const v = self.buf[self.head];
        self.head +%= 1;
        self.len -= 1;
        return v;
    }
    fn clear(self: *Fifo) void {
        self.head = 0;
        self.len = 0;
    }
};

pub const Block = struct {
    imem: [32]u16 = @splat(0),
    sms: [num_sms]StateMachine = @splat(.{}),
    enabled: u4 = 0,
    /// The 8 IRQ flags.
    irq: u8 = 0,
    /// The pins' output levels and enables, as the state machines last wrote them.
    pad_out: u32 = 0,
    pad_oe: u32 = 0,
    input_sync_bypass: u32 = 0,
    /// 0 or 16: which 32 of the GPIOs the block sees.
    gpiobase: u6 = 0,
    inte: [2]u32 = .{ 0, 0 },
    intf: [2]u32 = .{ 0, 0 },
    fdebug: u32 = 0,

    /// INTR: the RX FIFOs not empty, the TX FIFOs not full, and the IRQ flags.
    fn intr(self: *const Block) u32 {
        var v: u32 = @as(u32, self.irq) << 8;
        for (self.sms, 0..) |sm, i| {
            if (!sm.rx.empty() and !sm.rxRegisters()) v |= @as(u32, 1) << @intCast(i);
            if (!sm.tx.full()) v |= @as(u32, 1) << @intCast(4 + i);
        }
        return v;
    }

    /// Whether interrupt line `line` (0 or 1) is raised.
    pub fn irqPending(self: *const Block, line: u1) bool {
        return (self.intr() | self.intf[line]) & self.inte[line] != 0;
    }

    fn fstat(self: *const Block) u32 {
        var v: u32 = 0;
        for (self.sms, 0..) |sm, i| {
            const b = @as(u32, 1) << @intCast(i);
            if (sm.rx.full()) v |= b;
            if (sm.rx.empty()) v |= b << 8;
            if (sm.tx.full()) v |= b << 16;
            if (sm.tx.empty()) v |= b << 24;
        }
        return v;
    }

    fn flevel(self: *const Block) u32 {
        var v: u32 = 0;
        for (self.sms, 0..) |sm, i| v |= (@as(u32, sm.tx.len) | (@as(u32, sm.rx.len) << 4)) << @intCast(i * 8);
        return v;
    }
};

pub const Pios = struct {
    blocks: [num_blocks]Block = @splat(.{}),
    /// The system clock cycle they have run to.
    cycle: u64 = 0,
    /// The enabled state machines (block × 4 + state machine), in the order they run in.
    active: [num_blocks * num_sms]u8 = undefined,
    active_count: usize = 0,
    /// An IRQ flag changed (so state machines waiting on one look again).
    irq_changed: bool = false,
    /// Something the rest of the chip could see happened: the pins, the IRQ flags, or the FIFOs
    /// changed.
    event: bool = false,
    /// Counts the times something outside a state machine changed what it could see (`wake`).
    epoch: u64 = 0,
    /// Each state machine's state as it last jumped back, to see if it goes round a loop that
    /// repeats exactly.
    snaps: [num_blocks * num_sms]?Snap = @splat(null),
    /// The ticks fast-forwarding has skipped.
    skipped: u64 = 0,

    /// Whether a state machine is running (not stalled), so time can not be skipped.
    pub fn busy(self: *const Pios) bool {
        for (&self.blocks) |*b| {
            for (b.sms, 0..) |sm, i| {
                if (b.enabled & (@as(u4, 1) << @intCast(i)) != 0 and !sm.stalled) return true;
            }
        }
        return false;
    }

    /// Something outside changed (a register, or the pins): stalled state machines look again.
    pub fn wake(self: *Pios) void {
        self.epoch += 1;
        for (&self.blocks) |*b| for (&b.sms) |*sm| {
            sm.stalled = false;
        };
    }

    /// Runs the state machines up to system clock cycle `until`.
    pub fn run(self: *Pios, host: anytype, until: u64) void {
        self.runTo(host, until, false);
    }

    /// Runs the state machines up to `until`, or (sooner) to the end of a cycle in which they did
    /// something the rest of the chip could see (as an interrupt could follow). How far they got.
    pub fn runUntilEvent(self: *Pios, host: anytype, until: u64) u64 {
        self.runTo(host, until, true);
        return self.cycle;
    }

    fn runTo(self: *Pios, host: anytype, until: u64, stop_on_event: bool) void {
        const active = self.active[0..self.active_count];
        self.event = false;
        while (self.cycle < until) {
            // The next tick of any running state machine
            var t: u64 = until;
            var any_running = false;
            for (active) |n| {
                const sm = &self.blocks[n / num_sms].sms[n % num_sms];
                if (!sm.stalled) any_running = true;
                t = @min(t, sm.next);
            }
            if (!any_running or t >= until) {
                // Nothing can happen before `until`: the clocks move on
                for (active) |n| _ = self.blocks[n / num_sms].sms[n % num_sms].skipClockTo(until);
                self.cycle = until;
                return;
            }
            self.cycle = t;
            var pins_changed = false;
            for (active) |n| {
                const sm = &self.blocks[n / num_sms].sms[n % num_sms];
                if (sm.next != t) continue;
                sm.advanceClock();
                const event_before = self.event;
                self.event = false;
                var own_pins = false;
                self.tick(host, n / num_sms, n % num_sms, &own_pins);
                // A state machine doing something others can see is not going round a loop
                // that repeats exactly
                if (self.event or own_pins or self.irq_changed) self.snaps[n] = null;
                self.event = self.event or event_before;
                pins_changed = pins_changed or own_pins;
                self.fastForward(host, n / num_sms, n % num_sms, until);
                // Only the IRQ flags and the pins are shared: other state machines look again
                // when they change
                if (self.irq_changed) {
                    self.irq_changed = false;
                    self.event = true;
                    self.wake();
                }
            }
            if (pins_changed) {
                self.event = true;
                Host(@TypeOf(host.*)).pinsChanged(host, t);
                // The pins this changed may let a WAIT or JMP PIN go on
                self.wake();
            }
            if (stop_on_event and self.event) {
                self.cycle = t + 1;
                return;
            }
        }
    }

    /// After state machine `si` of block `bi` jumped back: if it goes round a loop that does
    /// nothing the rest of the chip can see, the rounds of it before `until` in one go. (If the
    /// system stops it, or forces an instruction on it, part way, it may be found further on
    /// than it would have been.)
    fn fastForward(self: *Pios, host: anytype, bi: usize, si: usize, until: u64) void {
        const sm = &self.blocks[bi].sms[si];
        if (!sm.back) return;
        sm.back = false;
        // (Not worth looking for a few cycles)
        if (until < self.cycle + ff_least) return;
        if (sm.latch != null or sm.stalled or sm.delay != 0) return;
        // Autopull would refill the OSR
        if (sm.autopull() and sm.osr_count >= sm.pullThresh() and !sm.tx.empty()) return;
        if (self.skipCounted(bi, si, until)) return;
        self.skipRepeats(host, bi, si, until);
    }

    /// Fast-forwarding looks for loops only when it has at least this many cycles to skip.
    const ff_least = 64;

    /// A loop closed by a JMP X-- (or Y--) whose rounds only count X or Y down, and branch on
    /// them: the rounds that go the same way, skipped (to before `until`). Whether it was such a
    /// loop.
    fn skipCounted(self: *Pios, bi: usize, si: usize, until: u64) bool {
        const blk = &self.blocks[bi];
        const sm = &blk.sms[si];
        const end = sm.back_from;
        const end_instr = blk.imem[end];
        const end_cond: u3 = @truncate(end_instr >> 5);
        if (end_instr >> 13 != 0 or (end_cond != 2 and end_cond != 4) or @as(u5, @truncate(end_instr)) != sm.pc) return false;
        // One round, recording the branches' conditions
        var x: u64 = sm.x;
        var y: u64 = sm.y;
        var dx: u64 = 0;
        var dy: u64 = 0;
        var pc = sm.pc;
        var per: u64 = 0;
        const Branch = struct { cond: u3, x: u64, y: u64 };
        var branches: [32]Branch = undefined;
        var nb: usize = 0;
        var steps: usize = 0;
        while (true) : (steps += 1) {
            if (steps == 32) return false;
            const instr = blk.imem[pc];
            if (sideSets(sm, instr)) return false;
            per += 1 + delayOf(sm, instr);
            var next = if (pc == sm.wrapTop()) sm.wrapBottom() else pc +% 1;
            switch (instr >> 13) {
                0b000 => {
                    const cond: u3 = @truncate(instr >> 5);
                    const take = switch (cond) {
                        0 => true,
                        1 => x == 0,
                        2 => x != 0,
                        3 => y == 0,
                        4 => y != 0,
                        5 => x != y,
                        6 => return false, // a pin
                        7 => sm.osr_count < sm.pullThresh(),
                    };
                    if (cond != 0 and cond != 7) {
                        branches[nb] = .{ .cond = cond, .x = x, .y = y };
                        nb += 1;
                    }
                    if (cond == 2) {
                        if (x == 0) return false;
                        x -= 1;
                        dx += 1;
                    }
                    if (cond == 4) {
                        if (y == 0) return false;
                        y -= 1;
                        dy += 1;
                    }
                    if (take) next = @truncate(instr);
                    if (pc == end) {
                        if (!take) return false;
                        break;
                    }
                },
                0b101 => {
                    // Only a NOP (MOV X, X or Y, Y)
                    const dst: u3 = @truncate(instr >> 5);
                    if (instr & 0x18 != 0 or dst != instr & 7 or (dst != 1 and dst != 2)) return false;
                },
                else => return false,
            }
            pc = next;
        }
        // How many more rounds take every branch the same way
        var rounds: u64 = std.math.maxInt(u64);
        for (branches[0..nb]) |b| {
            const limit: u64 = switch (b.cond) {
                1, 2 => if (dx == 0) continue else if (b.x == 0) 0 else (b.x - 1) / dx,
                3, 4 => if (dy == 0) continue else if (b.y == 0) 0 else (b.y - 1) / dy,
                5 => ne: {
                    const d: i64 = @as(i64, @intCast(b.x)) - @as(i64, @intCast(b.y));
                    const r: i64 = @as(i64, @intCast(dx)) - @as(i64, @intCast(dy));
                    if (r == 0) continue;
                    if (d == 0) break :ne 0;
                    if (@rem(d, r) != 0 or @divTrunc(d, r) <= 0) continue;
                    break :ne @intCast(@divTrunc(d, r) - 1);
                },
                else => unreachable,
            };
            rounds = @min(rounds, limit);
        }
        var probe = sm.*;
        const m = @min(rounds, probe.skipClockTo(until) / per);
        if (m > 0) {
            sm.x = @truncate(sm.x -% m * dx);
            sm.y = @truncate(sm.y -% m * dy);
            sm.advanceTicks(m * per);
            self.skipped += m * per;
        }
        return true;
    }

    /// A state machine's state, as it jumped back, and when.
    const Snap = struct {
        pc: u5,
        x: u32,
        y: u32,
        isr: u32,
        osr: u32,
        isr_count: u6,
        osr_count: u6,
        irq_waiting: bool,
        fdebug: u32,
        ticks: u64,
        epoch: u64,

        fn of(sm: *const StateMachine, fdebug: u32, epoch: u64) Snap {
            return .{ .pc = sm.pc, .x = sm.x, .y = sm.y, .isr = sm.isr, .osr = sm.osr, .isr_count = sm.isr_count, .osr_count = sm.osr_count, .irq_waiting = sm.irq_waiting, .fdebug = fdebug, .ticks = sm.ticks, .epoch = epoch };
        }

        fn sameState(a: Snap, b: Snap) bool {
            return a.pc == b.pc and a.x == b.x and a.y == b.y and a.isr == b.isr and a.osr == b.osr and
                a.isr_count == b.isr_count and a.osr_count == b.osr_count and a.irq_waiting == b.irq_waiting and
                a.fdebug == b.fdebug and a.epoch == b.epoch;
        }
    };

    /// A loop whose rounds leave the state machine just as they found it, and do nothing others
    /// can see (such as one polling pins that do not change): its rounds skipped, up to `until`
    /// or until another state machine runs (and could change what it sees).
    fn skipRepeats(self: *Pios, host: anytype, bi: usize, si: usize, until: u64) void {
        _ = host;
        const n = bi * num_sms + si;
        const sm = &self.blocks[bi].sms[si];
        const now = Snap.of(sm, self.blocks[bi].fdebug, self.epoch);
        if (self.snaps[n]) |*prev| {
            if (prev.pc == sm.pc and prev.sameState(now) and sm.ticks > prev.ticks) {
                const per = sm.ticks - prev.ticks;
                var limit = until;
                for (self.active[0..self.active_count]) |o| {
                    if (o == n) continue;
                    const other = &self.blocks[o / num_sms].sms[o % num_sms];
                    if (!other.stalled) limit = @min(limit, other.next);
                }
                var probe = sm.*;
                const m = probe.skipClockTo(limit) / per;
                if (m > 0) {
                    sm.advanceTicks(m * per);
                    self.skipped += m * per;
                }
                prev.ticks = sm.ticks;
                return;
            }
            // A different loop, part way round this one, or one round of it changed something
            if (prev.pc != sm.pc and sm.ticks - prev.ticks < 256) return;
        }
        self.snaps[n] = now;
    }

    /// Runs one cycle of state machine `si` of block `bi`.
    fn tick(self: *Pios, host: anytype, bi: usize, si: usize, pins_changed: *bool) void {
        const sm = &self.blocks[bi].sms[si];
        // Between OUTs, autopull refills the OSR once it is empty
        const instr_next = sm.latch orelse self.blocks[bi].imem[sm.pc];
        if (sm.autopull() and instr_next >> 13 != 0b011) self.autopullRefill(sm);
        if (sm.delay > 0) {
            sm.delay -= 1;
            return;
        }
        const from_latch = sm.latch != null;
        const forced = sm.latch_forced;
        const r = self.execute(host, bi, si, instr_next, false, pins_changed);
        if (r.stalled) {
            // (A stall that goes on by itself, next cycle, is not one that waits)
            sm.stalled = !r.progress;
            return;
        }
        sm.stalled = false;
        sm.irq_waiting = false;
        if (from_latch and sm.latch != null and r.exec == null) {
            sm.latch = null;
            sm.latch_forced = false;
        }
        if (r.exec) |e| {
            sm.latch = e;
            sm.latch_forced = false;
        }
        if (r.jump) |to| {
            if (!from_latch and to <= sm.pc) {
                sm.back = true;
                sm.back_from = sm.pc;
            }
            sm.pc = to;
        } else if (!from_latch) {
            if (sm.pc == sm.wrapTop()) {
                sm.back = true;
                sm.back_from = sm.pc;
                sm.pc = sm.wrapBottom();
            } else sm.pc +%= 1;
        }
        // An EXEC's own delay is ignored (its executee's is not), as is a forced instruction's
        sm.delay = if (r.exec != null or forced) 0 else r.delay;
        // Idle cycles in which autopull has nothing to do pass at once
        if (sm.delay > 0 and !(sm.autopull() and sm.osr_count >= sm.pullThresh())) {
            for (0..sm.delay) |_| sm.advanceClock();
            sm.delay = 0;
        }
    }

    fn autopullRefill(self: *Pios, sm: *StateMachine) void {
        if (sm.osr_count >= sm.pullThresh() and !sm.tx.empty()) {
            sm.osr = sm.tx.pop();
            sm.osr_count = 0;
            self.event = true;
        }
    }

    /// Runs `instr`, written to state machine `si`'s INSTR register, at once. If it stalls, it
    /// stays latched, and runs as the state machine next can.
    pub fn force(self: *Pios, host: anytype, bi: usize, si: usize, instr: u16) void {
        const sm = &self.blocks[bi].sms[si];
        var pins_changed = false;
        // A forced OUT whose OSR is empty takes its autopull at once (as the SDK's
        // `pio_sm_put` then `pio_sm_exec(out x, 32)`, with the state machine stopped, relies on)
        if (instr >> 13 == 0b011 and sm.autopull()) self.autopullRefill(sm);
        const r = self.execute(host, bi, si, instr, true, &pins_changed);
        if (r.stalled) {
            // It takes the place of any instruction latched before
            sm.latch = instr;
            sm.latch_forced = true;
            sm.stalled = true;
        } else {
            // (An instruction latched before still runs, as the state machine next can)
            if (r.jump) |to| {
                sm.pc = to;
                sm.irq_waiting = false;
            }
            if (r.exec) |e| {
                sm.latch = e;
                sm.latch_forced = false;
            }
        }
        if (pins_changed) Host(@TypeOf(host.*)).pinsChanged(host, self.cycle);
        self.wake();
    }

    const Result = struct {
        stalled: bool = false,
        /// Though it stalled, it did something (and goes on next cycle).
        progress: bool = false,
        jump: ?u5 = null,
        exec: ?u16 = null,
        delay: u5 = 0,
    };

    /// Runs `instr` on state machine `si` of block `bi`: as its clock lets it, or `forced` (written
    /// to INSTR, so outside its clock, where autopull does not refill the OSR as an OUT empties it).
    fn execute(self: *Pios, host: anytype, bi: usize, si: usize, instr: u16, forced: bool, pins_changed: *bool) Result {
        const blk = &self.blocks[bi];
        const sm = &blk.sms[si];
        // The delay/side-set field
        const ss_count = sm.sideSetCount();
        const ds: u5 = @truncate(instr >> 8);
        const delay_bits: u3 = 5 - @min(5, ss_count);
        var r: Result = .{ .delay = @truncate(ds & lowBits(delay_bits)) };
        var side: ?struct { value: u32, bits: u6 } = null;
        if (ss_count > 0) {
            var v: u32 = ds >> delay_bits;
            var n: u6 = @min(5, ss_count);
            const enabled = if (sm.execctrl & (1 << 30) != 0) blk: {
                n -= 1;
                const en = v >> @intCast(n) & 1 != 0;
                v &= lowBits(n);
                break :blk en;
            } else true;
            if (enabled) side = .{ .value = v, .bits = n };
        }

        // The pins, read only by the instructions that need them
        const In = struct {
            h: @TypeOf(host),
            b: usize,
            fn get(i: @This()) u32 {
                return Host(@TypeOf(i.h.*)).inputs(i.h, i.b);
            }
        };
        const inputs: In = .{ .h = host, .b = bi };
        r.stalled = switch (instr >> 13) {
            0b000 => blk: { // JMP
                const cond: u3 = @truncate(instr >> 5);
                const take = switch (cond) {
                    0 => true,
                    1 => sm.x == 0,
                    2 => x: {
                        const t = sm.x != 0;
                        sm.x -%= 1;
                        break :x t;
                    },
                    3 => sm.y == 0,
                    4 => y: {
                        const t = sm.y != 0;
                        sm.y -%= 1;
                        break :y t;
                    },
                    5 => sm.x != sm.y,
                    6 => inputs.get() >> sm.jmpPin() & 1 != 0,
                    7 => sm.osr_count < sm.pullThresh(),
                };
                if (take) r.jump = @truncate(instr);
                break :blk false;
            },
            0b001 => blk: { // WAIT
                const pol = instr & 0x80 != 0;
                const idx: u5 = @truncate(instr);
                switch (@as(u2, @truncate(instr >> 5))) {
                    0 => break :blk (inputs.get() >> idx & 1 != 0) != pol, // GPIO
                    1 => break :blk (inputs.get() >> (sm.inBase() +% idx) & 1 != 0) != pol, // PIN
                    2 => { // IRQ
                        const f = self.irqFlag(bi, si, idx);
                        const set = self.blocks[f.block].irq & f.bit != 0;
                        if (set != pol) break :blk true;
                        if (pol) {
                            self.blocks[f.block].irq &= ~f.bit;
                            self.irq_changed = true;
                        }
                        break :blk false;
                    },
                    3 => break :blk (inputs.get() >> (sm.jmpPin() +% @as(u5, @truncate(idx & 3))) & 1 != 0) != pol, // JMPPIN
                }
            },
            0b010 => blk: { // IN
                const n = bitCount(instr);
                const data: u32 = switch (@as(u3, @truncate(instr >> 5))) {
                    0 => std.math.rotr(u32, inputs.get(), sm.inBase()) & sm.inMask(),
                    1 => sm.x,
                    2 => sm.y,
                    6 => sm.isr,
                    7 => sm.osr,
                    else => 0,
                };
                const isr = shiftIn(sm.isr, data, n, sm.inRight());
                const count: u6 = @min(32, @as(u7, sm.isr_count) + n);
                if (sm.autopush() and count >= sm.pushThresh()) {
                    if (sm.rx.full()) {
                        blk.fdebug |= @as(u32, 1) << @intCast(si); // RXSTALL
                        break :blk true;
                    }
                    sm.rx.push(isr);
                    self.event = true;
                    sm.isr = 0;
                    sm.isr_count = 0;
                } else {
                    sm.isr = isr;
                    sm.isr_count = count;
                }
                break :blk false;
            },
            0b011 => blk: { // OUT
                if (sm.autopull() and sm.osr_count >= sm.pullThresh()) {
                    // The OSR is empty: refill it (if there is data), and OUT on the next cycle
                    if (!sm.tx.empty()) {
                        sm.osr = sm.tx.pop();
                        sm.osr_count = 0;
                        self.event = true;
                        r.progress = true;
                    } else blk.fdebug |= @as(u32, 1) << @intCast(24 + si); // TXSTALL
                    break :blk true;
                }
                const n = bitCount(instr);
                const data = shiftOut(&sm.osr, n, sm.outRight());
                sm.osr_count = @min(32, @as(u7, sm.osr_count) + n);
                switch (@as(u3, @truncate(instr >> 5))) {
                    0 => pins_changed.* = writePins(&blk.pad_out, sm.outBase(), sm.outCount(), data) or pins_changed.*,
                    1 => sm.x = data,
                    2 => sm.y = data,
                    3 => {},
                    4 => pins_changed.* = writePins(&blk.pad_oe, sm.outBase(), sm.outCount(), data) or pins_changed.*,
                    5 => r.jump = @truncate(data),
                    6 => {
                        sm.isr = data;
                        sm.isr_count = n;
                    },
                    7 => r.exec = @truncate(data),
                }
                if (sm.autopull() and !forced) self.autopullRefill(sm);
                break :blk false;
            },
            0b100 => blk: {
                const pull = instr & 0x80 != 0;
                if (instr & 0x10 != 0) {
                    // MOV to or from the RX FIFO's registers
                    const idx: u2 = @truncate(if (instr & 0x8 != 0) instr else sm.y);
                    if (pull) {
                        sm.osr = sm.rx.buf[idx];
                        sm.osr_count = 0;
                    } else sm.rx.buf[idx] = sm.isr;
                    break :blk false;
                }
                const if_cond = instr & 0x40 != 0;
                const block = instr & 0x20 != 0;
                if (!pull) { // PUSH
                    if (if_cond and sm.isr_count < sm.pushThresh()) break :blk false;
                    if (sm.rx.full()) {
                        blk.fdebug |= @as(u32, 1) << @intCast(si); // RXSTALL
                        if (block) break :blk true;
                    } else {
                        sm.rx.push(sm.isr);
                        self.event = true;
                    }
                    sm.isr = 0;
                    sm.isr_count = 0;
                    break :blk false;
                }
                // PULL: with autopull (or IfEmpty), nothing to do unless the OSR is empty
                if ((if_cond or sm.autopull()) and sm.osr_count < sm.pullThresh()) break :blk false;
                if (sm.tx.empty()) {
                    blk.fdebug |= @as(u32, 1) << @intCast(24 + si); // TXSTALL
                    if (block) break :blk true;
                    sm.osr = sm.x;
                } else {
                    sm.osr = sm.tx.pop();
                    self.event = true;
                }
                sm.osr_count = 0;
                break :blk false;
            },
            0b101 => blk: { // MOV
                var v: u32 = switch (@as(u3, @truncate(instr))) {
                    0 => std.math.rotr(u32, inputs.get(), sm.inBase()) & sm.inMask(),
                    1 => sm.x,
                    2 => sm.y,
                    5 => self.status(bi, si),
                    6 => sm.isr,
                    7 => sm.osr,
                    else => 0,
                };
                switch (@as(u2, @truncate(instr >> 3))) {
                    1 => v = ~v,
                    2 => v = @bitReverse(v),
                    else => {},
                }
                switch (@as(u3, @truncate(instr >> 5))) {
                    0 => pins_changed.* = writePins(&blk.pad_out, sm.outBase(), sm.outCount(), v) or pins_changed.*,
                    1 => sm.x = v,
                    2 => sm.y = v,
                    3 => pins_changed.* = writePins(&blk.pad_oe, sm.outBase(), sm.outCount(), v) or pins_changed.*,
                    4 => r.exec = @truncate(v),
                    5 => r.jump = @truncate(v),
                    6 => {
                        sm.isr = v;
                        sm.isr_count = 0;
                    },
                    7 => {
                        sm.osr = v;
                        sm.osr_count = 0;
                    },
                }
                break :blk false;
            },
            0b110 => blk: { // IRQ
                const f = self.irqFlag(bi, si, @truncate(instr));
                const target = &self.blocks[f.block];
                if (instr & 0x40 != 0) {
                    if (target.irq & f.bit != 0) self.irq_changed = true;
                    target.irq &= ~f.bit;
                    break :blk false;
                }
                if (target.irq & f.bit == 0) self.irq_changed = true;
                if (instr & 0x20 == 0) {
                    target.irq |= f.bit;
                    break :blk false;
                }
                // IRQ WAIT: set the flag, then wait until it is cleared
                if (!sm.irq_waiting) {
                    target.irq |= f.bit;
                    sm.irq_waiting = true;
                }
                if (target.irq & f.bit != 0) break :blk true;
                sm.irq_waiting = false;
                break :blk false;
            },
            0b111 => blk: { // SET
                const data: u32 = instr & 0x1f;
                switch (@as(u3, @truncate(instr >> 5))) {
                    0 => pins_changed.* = writePins(&blk.pad_out, sm.setBase(), sm.setCount(), data) or pins_changed.*,
                    1 => sm.x = data,
                    2 => sm.y = data,
                    4 => pins_changed.* = writePins(&blk.pad_oe, sm.setBase(), sm.setCount(), data) or pins_changed.*,
                    else => {},
                }
                break :blk false;
            },
            else => unreachable,
        };
        // Side-set, even if the instruction stalled; over what the instruction wrote
        if (side) |s| {
            const regs = if (sm.execctrl & (1 << 29) != 0) &blk.pad_oe else &blk.pad_out;
            pins_changed.* = writePins(regs, sm.sideSetBase(), s.bits, s.value) or pins_changed.*;
        }
        return r;
    }

    /// The IRQ flag an IRQ or WAIT instruction's index field names: in this block (as is, or
    /// relative to the state machine), the previous one, or the next.
    fn irqFlag(self: *const Pios, bi: usize, si: usize, field: u5) struct { block: usize, bit: u8 } {
        _ = self;
        var idx: u3 = @truncate(field);
        var block = bi;
        switch (@as(u2, @truncate(field >> 3))) {
            0 => {},
            1 => block = (bi + num_blocks - 1) % num_blocks,
            2 => idx = (idx & 4) | @as(u3, @truncate((idx +% si) & 3)),
            3 => block = (bi + 1) % num_blocks,
        }
        return .{ .block = block, .bit = @as(u8, 1) << idx };
    }

    /// MOV's STATUS: all ones if the TX or RX FIFO holds fewer than N words, or IRQ flag N is set.
    fn status(self: *const Pios, bi: usize, si: usize) u32 {
        const sm = &self.blocks[bi].sms[si];
        const n: u5 = @truncate(sm.execctrl);
        const yes = switch (@as(u2, @truncate(sm.execctrl >> 5))) {
            0 => sm.tx.len < n,
            1 => sm.rx.len < n,
            2 => irq: {
                const block = switch (n >> 3) {
                    1 => (bi + num_blocks - 1) % num_blocks,
                    2 => (bi + 1) % num_blocks,
                    else => bi,
                };
                break :irq self.blocks[block].irq >> @as(u3, @truncate(n)) & 1 != 0;
            },
            3 => false,
        };
        return if (yes) 0xffff_ffff else 0;
    }

    // ---- The registers ------------------------------------------------------------------------

    /// A register, without what reading it does (to work out an atomic alias's write).
    pub fn peek(self: *Pios, bi: usize, off: u32) u32 {
        const b = &self.blocks[bi];
        return switch (off) {
            0x000 => b.enabled,
            0x004 => b.fstat(),
            0x008 => b.fdebug,
            0x00c => b.flevel(),
            0x030 => b.irq,
            0x038 => b.input_sync_bypass,
            0x03c => b.pad_out,
            0x040 => b.pad_oe,
            0x044 => (1 << 28) | (32 << 16) | (num_sms << 8) | 8, // DBG_CFGINFO: version 1
            0x0c8...0x127 => blk: {
                const sm = &b.sms[(off - 0xc8) / 0x18];
                break :blk switch ((off - 0xc8) % 0x18) {
                    0x00 => sm.clkdiv,
                    0x04 => sm.execctrl | (@as(u32, @intFromBool(sm.latch_forced and sm.latch != null)) << 31),
                    0x08 => sm.shiftctrl,
                    0x0c => sm.pc,
                    0x10 => sm.latch orelse b.imem[sm.pc],
                    0x14 => sm.pinctrl,
                    else => 0,
                };
            },
            0x128...0x167 => blk: {
                const sm = &b.sms[(off - 0x128) / 0x10];
                break :blk sm.rx.buf[((off - 0x128) % 0x10) / 4];
            },
            0x168 => b.gpiobase,
            0x16c => b.intr(),
            0x170, 0x17c => b.inte[(off - 0x170) / 12],
            0x174, 0x180 => b.intf[(off - 0x174) / 12],
            0x178, 0x184 => (b.intr() | b.intf[(off - 0x178) / 12]) & b.inte[(off - 0x178) / 12],
            else => 0,
        };
    }

    pub fn read(self: *Pios, bi: usize, off: u32) u32 {
        const b = &self.blocks[bi];
        if (off >= 0x020 and off < 0x030) {
            // RXF: pops a word (an empty FIFO's read is an underflow)
            const si = (off - 0x020) / 4;
            const sm = &b.sms[si];
            self.wake();
            if (sm.rx.empty()) {
                b.fdebug |= @as(u32, 1) << @intCast(8 + si); // RXUNDER
                return 0;
            }
            return sm.rx.pop();
        }
        return self.peek(bi, off);
    }

    /// Writes `val` (`raw` as written, through atomic alias `alias`) to a register of block `bi`.
    pub fn write(self: *Pios, host: anytype, bi: usize, off: u32, val: u32, raw: u32, alias: u2) void {
        const b = &self.blocks[bi];
        self.wake();
        switch (off) {
            0x000 => self.writeCtrl(bi, val),
            // FDEBUG and IRQ: writing 1s clears (as the set and XOR aliases do)
            0x008 => if (alias != 3) {
                b.fdebug &= ~raw;
            },
            0x030 => if (alias != 3) {
                b.irq &= ~@as(u8, @truncate(raw));
            },
            0x034 => b.irq |= @truncate(raw), // IRQ_FORCE
            0x010...0x01c => {
                // TXF: a full FIFO's write is an overflow
                const si = (off - 0x010) / 4;
                const sm = &b.sms[si];
                if (sm.tx.full()) {
                    b.fdebug |= @as(u32, 1) << @intCast(16 + si); // TXOVER
                } else sm.tx.push(raw);
            },
            0x038 => b.input_sync_bypass = val,
            0x048...0x0c4 => b.imem[(off - 0x048) / 4] = @truncate(val),
            0x0c8...0x127 => {
                const si = (off - 0xc8) / 0x18;
                const sm = &b.sms[si];
                switch ((off - 0xc8) % 0x18) {
                    0x00 => sm.clkdiv = val & 0xffff_ff00,
                    0x04 => sm.execctrl = val & 0x7fff_ffff,
                    0x08 => {
                        const joins: u32 = (3 << 30) | (3 << 14);
                        if ((sm.shiftctrl ^ val) & joins != 0) {
                            // Changing FJOIN discards what the FIFOs hold
                            sm.tx.clear();
                            sm.rx.clear();
                        }
                        sm.shiftctrl = val;
                        sm.sizeFifos();
                    },
                    0x10 => self.force(host, bi, si, @truncate(raw)),
                    0x14 => sm.pinctrl = val,
                    else => {},
                }
            },
            0x128...0x167 => {
                const sm = &b.sms[(off - 0x128) / 0x10];
                sm.rx.buf[((off - 0x128) % 0x10) / 4] = val;
            },
            0x168 => b.gpiobase = @truncate(val & 0x10),
            0x170, 0x17c => b.inte[(off - 0x170) / 12] = val & 0xffff,
            0x174, 0x180 => b.intf[(off - 0x174) / 12] = val & 0xffff,
            else => {},
        }
    }

    fn writeCtrl(self: *Pios, bi: usize, v: u32) void {
        const b = &self.blocks[bi];
        self.setEnabled(bi, @truncate(v));
        const restart: u4 = @truncate(v >> 4);
        const clk_restart: u4 = @truncate(v >> 8);
        for (&b.sms, 0..) |*sm, i| {
            const bit = @as(u4, 1) << @intCast(i);
            if (restart & bit != 0) sm.restart();
            if (clk_restart & bit != 0) {
                sm.next = self.cycle;
                sm.frac_acc = 0;
            }
        }
        // NEXTPREV: state machines in the neighbouring blocks, started or stopped (or their
        // clocks restarted) in step
        const prev_mask: u4 = @truncate(v >> 16);
        const next_mask: u4 = @truncate(v >> 20);
        const others = [_]struct { block: usize, mask: u4 }{
            .{ .block = (bi + num_blocks - 1) % num_blocks, .mask = prev_mask },
            .{ .block = (bi + 1) % num_blocks, .mask = next_mask },
        };
        for (others) |o| {
            if (o.mask == 0) continue;
            const ob = &self.blocks[o.block];
            if (v & (1 << 24) != 0) self.setEnabled(o.block, ob.enabled | o.mask);
            if (v & (1 << 25) != 0) self.setEnabled(o.block, ob.enabled & ~o.mask);
            if (v & (1 << 26) != 0) for (&ob.sms, 0..) |*sm, i| {
                if (o.mask & (@as(u4, 1) << @intCast(i)) != 0) {
                    sm.next = self.cycle;
                    sm.frac_acc = 0;
                }
            };
        }
    }

    fn setEnabled(self: *Pios, bi: usize, enabled: u4) void {
        const b = &self.blocks[bi];
        // A state machine starting runs from the next cycle
        for (&b.sms, 0..) |*sm, i| {
            const bit = @as(u4, 1) << @intCast(i);
            if (enabled & bit != 0 and b.enabled & bit == 0) sm.next = self.cycle;
        }
        b.enabled = enabled;
        self.active_count = 0;
        for (&self.blocks, 0..) |*blk, n| {
            for (0..num_sms) |i| {
                if (blk.enabled & (@as(u4, 1) << @intCast(i)) == 0) continue;
                self.active[self.active_count] = @intCast(n * num_sms + i);
                self.active_count += 1;
            }
        }
    }

    /// Whether interrupt `irq` (of the chip's) is raised by a block.
    pub fn irqLevels(self: *const Pios) u64 {
        var levels: u64 = 0;
        for (&self.blocks, 0..) |*b, i| {
            if (b.irqPending(0)) levels |= @as(u64, 1) << @intCast(first_irq + i * 2);
            if (b.irqPending(1)) levels |= @as(u64, 1) << @intCast(first_irq + i * 2 + 1);
        }
        return levels;
    }
};

/// The delay in an instruction's delay/side-set field.
fn delayOf(sm: *const StateMachine, instr: u16) u5 {
    const delay_bits: u3 = 5 - @min(5, sm.sideSetCount());
    return @truncate((instr >> 8) & lowBits(delay_bits));
}

/// Whether an instruction side-sets pins.
fn sideSets(sm: *const StateMachine, instr: u16) bool {
    const ss_count = sm.sideSetCount();
    if (ss_count == 0) return false;
    if (sm.execctrl & (1 << 30) == 0) return true;
    // Optional: its top bit enables it
    return (instr >> 12) & 1 != 0;
}

fn lowBits(n: u6) u32 {
    return if (n >= 32) 0xffff_ffff else (@as(u32, 1) << @intCast(n)) - 1;
}

/// An IN or OUT's bit count: 1 to 32 (0 meaning 32).
fn bitCount(instr: u16) u6 {
    const n: u6 = @truncate(instr & 0x1f);
    return if (n == 0) 32 else n;
}

fn shiftIn(isr: u32, data: u32, n: u6, right: bool) u32 {
    if (n == 32) return data;
    const d = data & lowBits(n);
    return if (right) (isr >> @intCast(n)) | (d << @intCast(32 - n)) else (isr << @intCast(n)) | d;
}

/// Shifts `n` bits out of the OSR: the low bits if shifting right, else the high.
fn shiftOut(osr: *u32, n: u6, right: bool) u32 {
    if (n == 32) {
        const v = osr.*;
        osr.* = 0;
        return v;
    }
    if (right) {
        const v = osr.* & lowBits(n);
        osr.* >>= @intCast(n);
        return v;
    }
    const v = osr.* >> @intCast(32 - n);
    osr.* <<= @intCast(n);
    return v;
}

/// Writes `count` bits of `data` to `regs` from bit `base` (wrapping after 31). Whether it changed.
fn writePins(regs: *u32, base: u5, count: u6, data: u32) bool {
    if (count == 0) return false;
    const mask = std.math.rotl(u32, lowBits(count), base);
    const old = regs.*;
    regs.* = (old & ~mask) | (std.math.rotl(u32, data, base) & mask);
    return regs.* != old;
}

// ---- Tests --------------------------------------------------------------------------------------

const TestHost = struct {
    inputs_: u32 = 0,
    changes: usize = 0,
    pios: *Pios,

    pub fn pioInputs(self: *TestHost, block: usize) u32 {
        _ = block;
        // The pins loop back: what the PIO drives (where it does), else what is outside
        const b = &self.pios.blocks[0];
        return (b.pad_out & b.pad_oe) | (self.inputs_ & ~b.pad_oe);
    }
    pub fn pioPinsChanged(self: *TestHost, cycle: u64) void {
        _ = cycle;
        self.changes += 1;
    }
};

test "a square wave, with a delay and wrapping" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // squarewave_wrap: set pindirs, 1; .wrap_target set pins, 1 [1]; set pins, 0 [1]; .wrap
    b.imem[0] = 0xe081;
    b.imem[1] = 0xe101;
    b.imem[2] = 0xe100;
    b.sms[0].pinctrl = 1 << 26; // SET_COUNT 1, SET_BASE 0
    b.sms[0].execctrl = (2 << 12) | (1 << 7);
    p.write(&h, 0, 0x000, 1, 1, 0);
    var levels: [9]u1 = undefined;
    for (&levels, 1..) |*l, c| {
        p.run(&h, c);
        l.* = @truncate(b.pad_out);
    }
    try std.testing.expectEqual(@as(u32, 1), b.pad_oe);
    // Cycle 0: pindirs; 1-2: high; 3-4: low; ...
    try std.testing.expectEqualSlices(u1, &.{ 0, 1, 1, 0, 0, 1, 1, 0, 0 }, &levels);
}

test "data loops back through autopull and autopush" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // out x, 32; in x, 32
    b.imem[0] = 0x6020;
    b.imem[1] = 0x4020;
    b.sms[0].shiftctrl = (1 << 17) | (1 << 16) | (1 << 19) | (1 << 18);
    b.sms[0].execctrl = (1 << 12);
    p.write(&h, 0, 0x000, 1, 1, 0);
    for (0..4) |i| p.write(&h, 0, 0x010, @intCast(i * 7), @intCast(i * 7), 0);
    p.run(&h, 100);
    p.write(&h, 0, 0x010, 28, 28, 0);
    p.run(&h, 150);
    // Four fit in the RX FIFO; the fifth waits in the ISR's place
    for (0..4) |i| try std.testing.expectEqual(@as(u32, @intCast(i * 7)), p.read(0, 0x020));
    p.run(&h, 200);
    try std.testing.expectEqual(@as(u32, 28), p.read(0, 0x020));
    // Nothing more: everything is stalled, so time can pass without running
    p.run(&h, 300);
    try std.testing.expect(!p.busy());
    p.run(&h, 1_000_000_000);
    try std.testing.expectEqual(@as(u32, 0x100), b.fstat() & 0x100);
}

test "a clock divider of 2.5 runs 2 instructions in 5 cycles" {
    var sm: StateMachine = .{ .clkdiv = (2 << 16) | (128 << 8) };
    var ticks: usize = 0;
    while (sm.next < 1000) {
        sm.advanceClock();
        ticks += 1;
    }
    try std.testing.expectEqual(@as(usize, 400), ticks);
    var a: StateMachine = .{ .clkdiv = (2 << 16) | (128 << 8) };
    _ = a.skipClockTo(1000);
    var c: StateMachine = .{ .clkdiv = (2 << 16) | (128 << 8) };
    while (c.next < 1000) c.advanceClock();
    try std.testing.expectEqual(c.next, a.next);
    try std.testing.expectEqual(c.frac_acc, a.frac_acc);
}

test "IRQ WAIT holds until the flag is cleared, and REL indexes by state machine" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // irq wait 0 rel; set x, 1
    b.imem[0] = 0xc030;
    b.imem[1] = 0xe021;
    b.sms[1].execctrl = (1 << 12);
    p.write(&h, 0, 0x000, 2, 2, 0);
    p.run(&h, 10);
    try std.testing.expectEqual(@as(u8, 2), b.irq); // flag 0 + state machine 1
    try std.testing.expectEqual(@as(u32, 0), b.sms[1].x);
    try std.testing.expect(b.irqPending(0) == false);
    b.inte[0] = 1 << 9;
    try std.testing.expect(b.irqPending(0));
    p.write(&h, 0, 0x030, 2, 2, 0);
    p.run(&h, 20);
    try std.testing.expectEqual(@as(u32, 1), b.sms[1].x);
}

test "a forced instruction runs at once, even with the state machine stopped" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    // set y, 7 (with a delay, which is ignored); jmp 5
    p.write(&h, 0, 0x0d8, 0xe347, 0xe347, 0);
    try std.testing.expectEqual(@as(u32, 7), p.blocks[0].sms[0].y);
    try std.testing.expectEqual(@as(u5, 0), p.blocks[0].sms[0].delay);
    p.write(&h, 0, 0x0d8, 0x0005, 0x0005, 0);
    try std.testing.expectEqual(@as(u5, 5), p.blocks[0].sms[0].pc);
}

test "draining the TX FIFO with forced OUTs leaves the OSR empty (as the SDK's I2C expects)" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // A state machine stalled in irq wait, autopull at 16 bits, with words still to send
    b.imem[0] = 0xc020;
    b.imem[1] = 0xa042; // nop, wrapping onto itself
    b.sms[0].execctrl = (1 << 12) | (1 << 7);
    b.sms[0].shiftctrl = (1 << 17) | (16 << 25);
    b.sms[0].clkdiv = 100 << 16;
    p.write(&h, 0, 0x000, 1, 1, 0);
    p.run(&h, 1);
    b.sms[0].osr = 0x1111_1111;
    b.sms[0].osr_count = 0;
    for ([_]u32{ 0x2222_2222, 0x3333_3333, 0x4444_4444 }) |w| p.write(&h, 0, 0x010, w, w, 0);
    // pio_sm_drain_tx_fifo, then a jump: the CPU is quicker than the state machine's clock
    while (!b.sms[0].tx.empty()) p.write(&h, 0, 0x0d8, 0x6060, 0x6060, 0);
    p.write(&h, 0, 0x0d8, 0x0001, 0x0001, 0);
    p.run(&h, 400);
    try std.testing.expectEqual(@as(u6, 32), b.sms[0].osr_count);
    try std.testing.expectEqual(@as(u5, 1), b.sms[0].pc);
}

test "side-set drives its pins even when the instruction stalls" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // pull block side 1 (one side-set bit, at pin 3)
    b.imem[0] = 0x90a0;
    b.sms[0].pinctrl = (1 << 29) | (3 << 10);
    p.write(&h, 0, 0x000, 1, 1, 0);
    p.run(&h, 10);
    try std.testing.expectEqual(@as(u32, 1 << 3), b.pad_out);
    try std.testing.expect(!p.busy());
}

test "WAIT on a pin goes on when the pin changes" {
    var p: Pios = .{};
    var h: TestHost = .{ .pios = &p };
    const b = &p.blocks[0];
    // wait 1 gpio 4; set x, 3
    b.imem[0] = 0x2084;
    b.imem[1] = 0xe023;
    b.sms[0].execctrl = (1 << 12);
    p.write(&h, 0, 0x000, 1, 1, 0);
    p.run(&h, 10);
    try std.testing.expectEqual(@as(u32, 0), b.sms[0].x);
    h.inputs_ = 1 << 4;
    p.wake();
    p.run(&h, 20);
    try std.testing.expectEqual(@as(u32, 3), b.sms[0].x);
}

const RecordingHost = struct {
    inputs_: u32 = 0,
    pios: *Pios,
    /// When the pins changed, and what PIO 0 then drove.
    log: std.ArrayList([2]u64) = .empty,

    pub fn pioInputs(self: *RecordingHost, block: usize) u32 {
        _ = block;
        const b = &self.pios.blocks[0];
        return (b.pad_out & b.pad_oe) | (self.inputs_ & ~b.pad_oe);
    }
    pub fn pioPinsChanged(self: *RecordingHost, cycle: u64) void {
        self.log.append(std.testing.allocator, .{ cycle, self.pios.blocks[0].pad_out }) catch unreachable;
    }
};

/// Runs a program set up by `setup` to `end` twice: in two long runs (so loops are fast-forwarded),
/// and a cycle at a time (so they are not), with `change` made at `change_at`. Both must drive the
/// pins at the same times, and end in the same state.
fn expectFastForwardExact(setup: *const fn (*Pios, *RecordingHost) void, change_at: u64, change: *const fn (*Pios, *RecordingHost) void, end: u64) !void {
    var fast: Pios = .{};
    var hf: RecordingHost = .{ .pios = &fast };
    defer hf.log.deinit(std.testing.allocator);
    setup(&fast, &hf);
    fast.run(&hf, change_at);
    change(&fast, &hf);
    fast.run(&hf, end);

    var slow: Pios = .{};
    var hs: RecordingHost = .{ .pios = &slow };
    defer hs.log.deinit(std.testing.allocator);
    setup(&slow, &hs);
    var c: u64 = 1;
    while (c <= end) : (c += 1) {
        slow.run(&hs, c);
        if (c == change_at) change(&slow, &hs);
    }

    try std.testing.expect(fast.skipped > fast.blocks[0].sms[0].ticks / 2);
    try std.testing.expectEqual(@as(u64, 0), slow.skipped);
    try std.testing.expectEqualSlices([2]u64, hs.log.items, hf.log.items);
    for (fast.blocks[0].sms, slow.blocks[0].sms) |f, sl| {
        try std.testing.expectEqual(sl.pc, f.pc);
        try std.testing.expectEqual(sl.x, f.x);
        try std.testing.expectEqual(sl.y, f.y);
        try std.testing.expectEqual(sl.isr, f.isr);
        try std.testing.expectEqual(sl.osr, f.osr);
        try std.testing.expectEqual(sl.ticks, f.ticks);
        try std.testing.expectEqual(sl.next, f.next);
    }
}

test "fast-forwarding a counted loop (pio_pwm's) matches running it" {
    const S = struct {
        fn setup(p: *Pios, h: *RecordingHost) void {
            const b = &p.blocks[0];
            // .side_set 1 opt: pull noblock side 0; mov x, osr; mov y, isr; countloop: jmp x!=y
            // noset; jmp skip side 1; noset: nop; skip: jmp y-- countloop
            for ([_]u16{ 0x9080, 0xa027, 0xa046, 0x00a5, 0x1806, 0xa042, 0x0083 }, 0..) |w, i| b.imem[i] = w;
            b.pad_oe = 1;
            b.sms[0].pinctrl = 2 << 29;
            b.sms[0].execctrl = (1 << 30) | (6 << 12);
            b.sms[0].isr = 100; // the period
            b.sms[0].clkdiv = (1 << 16) | (64 << 8); // 1.25
            p.write(h, 0, 0x010, 30, 30, 0);
            p.write(h, 0, 0x000, 1, 1, 0);
        }
        fn change(p: *Pios, h: *RecordingHost) void {
            p.write(h, 0, 0x010, 70, 70, 0);
        }
    };
    try expectFastForwardExact(S.setup, 2345, S.change, 6000);
}

test "fast-forwarding a loop polling a pin matches running it" {
    const S = struct {
        fn setup(p: *Pios, h: *RecordingHost) void {
            const b = &p.blocks[0];
            // poll: mov isr, null; in pins, 1; mov x, isr; jmp !x, poll; set pins, 1; jmp 5
            for ([_]u16{ 0xa0c3, 0x4001, 0xa026, 0x0020, 0xe001, 0x0005 }, 0..) |w, i| b.imem[i] = w;
            b.pad_oe = 1 << 2;
            b.sms[0].pinctrl = (1 << 26) | (2 << 5) | (1 << 15);
            b.sms[0].clkdiv = 3 << 16;
            p.write(h, 0, 0x000, 1, 1, 0);
        }
        fn change(p: *Pios, h: *RecordingHost) void {
            h.inputs_ = 1 << 1;
            p.wake();
        }
    };
    try expectFastForwardExact(S.setup, 3001, S.change, 6000);
}
