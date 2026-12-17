//! The RP2350's PWM: 12 slices, each a 16-bit counter that counts up to TOP and wraps (or, phase
//! correct, back down), driving two outputs, A and B, high while the count is below their compare
//! levels. A slice counts at a rate its 8.4 fractional divider sets: freely, or (its B pin then an
//! input) while B is high, or on B's rising or falling edges. TOP and the compare levels are
//! double buffered: a running slice takes them up as it wraps.
//!
//! Slices are not run a cycle at a time: each works out when it next wraps or changes an output
//! (an event), and the counter is moved on to it in one go.

const std = @import("std");

pub const base = 0x400a_8000;
pub const num_slices = 12;
/// PWM_IRQ_WRAP_0 and PWM_IRQ_WRAP_1.
pub const first_irq = 8;
/// DREQ_PWM_WRAP0, the first of the slices' DMA requests.
pub const first_dreq = 32;

/// What PWM needs from the chip around it: `host.pwmInputs()`, each slice's B input (as the GPIOs
/// with the PWM function set on them see it), and `host.pwmPinsChanged(cycle)`, told when an
/// output changes (at that system clock cycle).
pub const Slice = struct {
    csr: u32 = 0,
    div: u32 = 1 << 4,
    /// The compare levels (B << 16 | A) and TOP as written, and as the counter uses them.
    cc: u32 = 0,
    top: u16 = 0xffff,
    cc_used: u32 = 0,
    top_used: u16 = 0xffff,
    /// Where the counter is in its period (counting up from 0, then, phase correct, back down).
    pos: u32 = 0,
    /// The divider's running total, in 16ths of a count's worth of pulses.
    phase: u32 = 0,
    /// The system clock cycle the slice has been moved on to.
    time: u64 = 0,
    /// When it next wraps or changes an output (null: not until something else changes).
    next: ?u64 = null,
    /// The B input, as last seen.
    b_in: bool = false,

    fn enabled(self: *const Slice) bool {
        return self.csr & 1 != 0;
    }
    fn phaseCorrect(self: *const Slice) bool {
        return self.csr & 2 != 0;
    }
    fn divMode(self: *const Slice) u2 {
        return @truncate(self.csr >> 4);
    }
    /// The divider, in 16ths (DIV_INT of 0 is 256).
    fn divider(self: *const Slice) u32 {
        const int = (self.div >> 4) & 0xff;
        return (if (int == 0) 256 * 16 else int * 16) + (self.div & 0xf);
    }
    fn period(self: *const Slice) u32 {
        const n = @as(u32, self.top_used) + 1;
        return if (self.phaseCorrect()) 2 * n else n;
    }
    pub fn count(self: *const Slice) u16 {
        const top: u32 = self.top_used;
        return @truncate(if (!self.phaseCorrect() or self.pos <= top) self.pos else 2 * top + 1 - self.pos);
    }
    /// Output A (0) or B (1).
    fn output(self: *const Slice, ch: u1) bool {
        const level: u32 = @as(u16, @truncate(self.cc_used >> (@as(u5, ch) * 16)));
        const inv = self.csr & (@as(u32, 4) << ch) != 0;
        return (self.count() < level) != inv;
    }
    /// Whether output B drives its pins (it is an input unless the slice runs freely).
    fn drivesB(self: *const Slice) bool {
        return self.divMode() == 0;
    }

    /// The pulses the divider counts in `cycles` system clock cycles.
    fn pulsesIn(self: *const Slice, cycles: u64) u64 {
        return switch (self.divMode()) {
            0 => cycles,
            1 => if (self.b_in) cycles else 0,
            else => 0,
        };
    }

    /// Positions in the period after `pos` where an output changes or the counter wraps: the
    /// nearest, as a number of counts on.
    fn countsToEvent(self: *const Slice) u32 {
        const p = self.period();
        var best = p - self.pos; // the wrap
        const top: u32 = self.top_used;
        for (0..2) |c| {
            if (c == 1 and !self.drivesB()) continue;
            const level: u32 = @as(u16, @truncate(self.cc_used >> @intCast(c * 16)));
            if (level == 0 or level > top) continue;
            const falls = level;
            const rises = if (self.phaseCorrect()) 2 * top + 2 - level else p;
            for ([2]u32{ falls, rises }) |at| {
                if (at > self.pos and at - self.pos < best) best = at - self.pos;
            }
        }
        return best;
    }

    /// Works out `next`, from `time`.
    fn plan(self: *Slice) void {
        self.next = null;
        if (!self.enabled()) return;
        switch (self.divMode()) {
            0 => {},
            1 => if (!self.b_in) return,
            else => return,
        }
        const k: u64 = self.countsToEvent();
        // Pulses until the k-th count: the divider's total reaches k × the divider
        const need = k * self.divider() - self.phase;
        self.next = self.time + (need + 15) / 16;
    }

    /// Feeds the divider `pulses`, moving the counter on (by no further than its next event).
    /// Whether it wrapped.
    fn feed(self: *Slice, pulses: u64) bool {
        if (!self.enabled() or pulses == 0) return false;
        const d = self.divider();
        const total = @as(u64, self.phase) + 16 * pulses;
        const counts = total / d;
        self.phase = @intCast(total % d);
        return self.step(counts);
    }

    /// Moves the counter on `counts`. Whether it wrapped.
    fn step(self: *Slice, counts: u64) bool {
        if (counts == 0) return false;
        const pos = self.pos + counts;
        if (pos < self.period()) {
            self.pos = @intCast(pos);
            return false;
        }
        // It wraps: TOP and the levels written take effect
        self.pos = @intCast((pos - self.period()) % (@as(u64, self.top) + 1));
        self.top_used = self.top;
        self.cc_used = self.cc;
        return true;
    }
};

pub const Pwm = struct {
    slices: [num_slices]Slice = @splat(.{}),
    /// The slices' wraps (INTR), and each IRQ's enables and forces.
    intr: u16 = 0,
    inte: [2]u16 = @splat(0),
    intf: [2]u16 = @splat(0),
    /// Wraps not yet taken up by DMA (as its DREQ counters would count them), for the slices DMA
    /// is waiting on.
    dreqs: [num_slices]u8 = @splat(0),
    dreq_wanted: u16 = 0,
    /// The system clock cycle it has run to.
    cycle: u64 = 0,
    /// The outputs as the host was last told of them.
    last_outputs: u32 = 0,

    /// Runs the slices up to system clock cycle `until`.
    pub fn run(self: *Pwm, host: anytype, until: u64) void {
        while (self.nextEvent()) |t| {
            if (t > until) break;
            self.advanceTo(host, t);
            self.afterChange(host, t);
        }
        if (until > self.cycle) self.cycle = until;
    }

    /// When a slice next wraps or changes an output.
    pub fn nextEvent(self: *const Pwm) ?u64 {
        var best: ?u64 = null;
        for (self.slices) |s| {
            if (s.next) |t| best = @min(best orelse t, t);
        }
        return best;
    }

    /// When one of `mask`'s slices next wraps or changes an output.
    pub fn nextEventOf(self: *const Pwm, mask: u16) ?u64 {
        var best: ?u64 = null;
        for (self.slices, 0..) |s, i| {
            if (mask & bit(@intCast(i)) == 0) continue;
            if (s.next) |t| best = @min(best orelse t, t);
        }
        return best;
    }

    /// The slices whose wraps something waits on: an interrupt, or DMA.
    pub fn wrapsWanted(self: *const Pwm) u16 {
        return self.inte[0] | self.inte[1] | self.dreq_wanted;
    }

    /// Moves every slice on to `t` (no slice has an event before it).
    fn advanceTo(self: *Pwm, host: anytype, t: u64) void {
        _ = host;
        for (&self.slices, 0..) |*s, i| {
            if (t <= s.time) continue;
            const did_wrap = s.feed(s.pulsesIn(t - s.time));
            s.time = t;
            if (did_wrap) self.wrapped(@intCast(i));
        }
        if (t > self.cycle) self.cycle = t;
    }

    fn wrapped(self: *Pwm, n: u4) void {
        self.intr |= bit(n);
        if (self.dreq_wanted & bit(n) != 0) self.dreqs[n] = @min(63, self.dreqs[n] + 1);
    }

    /// After slices changed at `t`: tells the host if outputs changed, takes up the B inputs
    /// again, and plans the next events.
    fn afterChange(self: *Pwm, host: anytype, t: u64) void {
        const outs = self.outputs();
        if (outs != self.last_outputs) {
            self.last_outputs = outs;
            host.pwmPinsChanged(t);
        }
        self.takeInputs(host, t);
        for (&self.slices) |*s| s.plan();
    }

    /// Each slice's outputs: A at bit 2n, B at 2n + 1.
    pub fn outputs(self: *const Pwm) u32 {
        var v: u32 = 0;
        for (self.slices, 0..) |s, i| {
            if (s.output(0)) v |= @as(u32, 1) << @intCast(2 * i);
            if (s.output(1)) v |= @as(u32, 2) << @intCast(2 * i);
        }
        return v;
    }

    /// The slices whose B is an output.
    pub fn bOutputs(self: *const Pwm) u16 {
        var m: u16 = 0;
        for (self.slices, 0..) |s, i| {
            if (s.drivesB()) m |= bit(@intCast(i));
        }
        return m;
    }

    /// Looks at the B inputs again (at `t`, which the slices have been moved on to): an edge
    /// counts in the edge modes, and the level gates the divider in the level mode.
    fn takeInputs(self: *Pwm, host: anytype, t: u64) void {
        var any = false;
        for (self.slices) |s| {
            if (s.divMode() != 0) any = true;
        }
        if (!any) return;
        const ins: u16 = host.pwmInputs();
        for (&self.slices, 0..) |*s, i| {
            const b = ins & bit(@intCast(i)) != 0;
            defer s.b_in = b;
            const edge = switch (s.divMode()) {
                2 => b and !s.b_in,
                3 => !b and s.b_in,
                else => false,
            };
            if (edge and s.time == t and s.feed(1)) self.wrapped(@intCast(i));
        }
        // (An edge may have changed an output)
        const outs = self.outputs();
        if (outs != self.last_outputs) {
            self.last_outputs = outs;
            host.pwmPinsChanged(t);
        }
    }

    /// The B inputs may have changed (at `t`, at or after where PWM has run to).
    pub fn inputsChanged(self: *Pwm, host: anytype, t: u64) void {
        self.run(host, t);
        self.advanceTo(host, t);
        self.afterChange(host, t);
    }

    /// The interrupt lines (bits from `first_irq`).
    pub fn irqLevels(self: *const Pwm) u64 {
        var levels: u64 = 0;
        for (0..2) |i| {
            if (self.ints(i) != 0) levels |= @as(u64, 1) << @intCast(first_irq + i);
        }
        return levels;
    }

    fn ints(self: *const Pwm, i: usize) u16 {
        return (self.intr & self.inte[i]) | self.intf[i];
    }

    // ---- DMA ----------------------------------------------------------------------------------

    pub fn dreq(self: *const Pwm, n: usize) bool {
        return self.dreqs[n] > 0;
    }

    /// DMA made a transfer paced by slice `n`'s wraps.
    pub fn dreqTaken(self: *Pwm, n: usize) void {
        self.dreqs[n] -|= 1;
    }

    /// Whether DMA waits on each slice's wraps (as a busy channel's DREQ).
    pub fn setDreqWanted(self: *Pwm, mask: u16) void {
        self.dreq_wanted = mask;
        for (&self.dreqs, 0..) |*d, i| {
            if (mask & bit(@intCast(i)) == 0) d.* = 0;
        }
    }

    // ---- Registers ----------------------------------------------------------------------------

    /// A register, at system clock cycle `now`.
    pub fn read(self: *const Pwm, now: u64, off: u32) u32 {
        if (off < num_slices * 0x14) {
            const s = &self.slices[off / 0x14];
            return switch (off % 0x14) {
                0x0 => s.csr & 0x3f, // (PH_ADV and PH_RET are done at once)
                0x4 => s.div,
                0x8 => blk: {
                    // The counter as it is now (slices are only moved on at their events)
                    var at = s.*;
                    if (now > at.time) _ = at.feed(at.pulsesIn(now - at.time));
                    break :blk at.count();
                },
                0xc => s.cc,
                else => s.top,
            };
        }
        return switch (off) {
            0xf0 => blk: {
                var v: u32 = 0;
                for (self.slices, 0..) |s, i| {
                    if (s.enabled()) v |= @as(u32, 1) << @intCast(i);
                }
                break :blk v;
            },
            0xf4 => self.intr,
            0xf8 => self.inte[0],
            0xfc => self.intf[0],
            0x100 => self.ints(0),
            0x104 => self.inte[1],
            0x108 => self.intf[1],
            0x10c => self.ints(1),
            else => 0,
        };
    }

    /// A write at system clock cycle `now` of `val` (the atomic alias's result), or `raw` (what was
    /// written).
    pub fn write(self: *Pwm, host: anytype, now: u64, off: u32, val: u32, raw: u32) void {
        self.run(host, now);
        self.advanceTo(host, now);
        if (off < num_slices * 0x14) {
            const n: u4 = @intCast(off / 0x14);
            const s = &self.slices[n];
            switch (off % 0x14) {
                0x0 => {
                    s.csr = val & 0x3f;
                    // Phase advance: a count now; retard: one fewer
                    if (val & 0x80 != 0 and s.enabled() and s.step(1)) self.wrapped(n);
                    if (val & 0x40 != 0 and s.enabled() and s.pos > 0) s.pos -= 1;
                },
                0x4 => s.div = val & 0xfff,
                0x8 => s.pos = @as(u16, @truncate(val)) % s.period(),
                0xc => s.cc = val,
                else => s.top = @truncate(val),
            }
            // A stopped slice takes TOP and the levels as they are written
            if (!s.enabled()) {
                s.cc_used = s.cc;
                s.top_used = s.top;
                s.pos %= s.period();
            }
        } else switch (off) {
            0xf0 => for (&self.slices, 0..) |*s, i| {
                s.csr = (s.csr & ~@as(u32, 1)) | ((val >> @intCast(i)) & 1);
            },
            0xf4 => self.intr &= ~@as(u16, @truncate(raw)),
            0xf8 => self.inte[0] = @truncate(val),
            0xfc => self.intf[0] = @truncate(val),
            0x104 => self.inte[1] = @truncate(val),
            0x108 => self.intf[1] = @truncate(val),
            else => {},
        }
        self.afterChange(host, now);
    }
};

fn bit(n: u4) u16 {
    return @as(u16, 1) << n;
}

/// The slice and channel (A, B) on a GPIO.
pub fn channelOf(pin: usize) struct { slice: u4, b: bool } {
    const slice: usize = if (pin < 32) (pin >> 1) & 7 else 8 + ((pin >> 1) & 3);
    return .{ .slice = @intCast(slice), .b = pin & 1 != 0 };
}

// ---- Tests ------------------------------------------------------------------------------------

const TestHost = struct {
    pwm: *Pwm,
    b_inputs: u16 = 0,
    /// When the outputs changed, and to what.
    log: std.ArrayList([2]u64) = .empty,

    pub fn pwmInputs(self: *TestHost) u16 {
        return self.b_inputs;
    }
    pub fn pwmPinsChanged(self: *TestHost, cycle: u64) void {
        self.log.append(std.testing.allocator, .{ cycle, self.pwm.outputs() }) catch unreachable;
    }
};

test "a slice counts 0 to TOP, A high below its level, and wraps with an interrupt" {
    var p: Pwm = .{};
    var h: TestHost = .{ .pwm = &p };
    defer h.log.deinit(std.testing.allocator);
    // hello_pwm: TOP 3, A at 1, B at 3; then a divider of 2
    p.write(&h, 0, 0x10, 3, 3);
    p.write(&h, 0, 0x0c, 3 << 16 | 1, 0);
    p.write(&h, 0, 0x04, 2 << 4, 0);
    p.write(&h, 0, 0xf8, 1, 0);
    p.write(&h, 0, 0x00, 1, 0);
    try std.testing.expectEqual(@as(u32, 0b11), p.outputs());
    p.run(&h, 16);
    // Counts 0 1 2 3 at cycles 0, 2, 4, 6: A falls at 2, B at 6, both rise as it wraps at 8
    try std.testing.expectEqualSlices([2]u64, &.{ .{ 0, 0b11 }, .{ 2, 0b10 }, .{ 6, 0b00 }, .{ 8, 0b11 }, .{ 10, 0b10 }, .{ 14, 0b00 }, .{ 16, 0b11 } }, h.log.items);
    try std.testing.expectEqual(@as(u64, 1 << first_irq), p.irqLevels());
    p.write(&h, 16, 0xf4, 1, 1);
    try std.testing.expectEqual(@as(u64, 0), p.irqLevels());
}

test "levels written while running take effect at the wrap; phase correct counts back down" {
    var p: Pwm = .{};
    var h: TestHost = .{ .pwm = &p };
    defer h.log.deinit(std.testing.allocator);
    p.write(&h, 0, 0x10, 4, 4);
    p.write(&h, 0, 0x0c, 2, 0);
    p.write(&h, 0, 0x00, 0b11, 0); // phase correct
    p.run(&h, 3);
    p.write(&h, 3, 0x0c, 4, 0);
    try std.testing.expectEqual(@as(u32, 0), p.outputs() & 1);
    // 0 1 2 3 4 4 3 2 1 0 | 0 1 2 ...: A (below 2) high for 0 1, then 1 0, 0 1 across the wrap
    p.run(&h, 12);
    try std.testing.expectEqualSlices([2]u64, &.{ .{ 0, 1 }, .{ 2, 0 }, .{ 8, 1 } }, h.log.items);
    // From the wrap (at 10) A's level is 4: at a count of 2 it stays high
    try std.testing.expectEqual(@as(u32, 2), p.read(12, 0x08));
    try std.testing.expectEqual(@as(u32, 1), p.outputs() & 1);
}

test "a slice measures B's duty cycle, gated by its level" {
    var p: Pwm = .{};
    var h: TestHost = .{ .pwm = &p };
    defer h.log.deinit(std.testing.allocator);
    p.write(&h, 0, 0x14 + 0x00, 1 << 4 | 1, 0); // slice 1: level mode
    // B high for 30 cycles in each 100
    var t: u64 = 0;
    while (t < 1000) : (t += 100) {
        h.b_inputs = 2;
        p.inputsChanged(&h, t);
        h.b_inputs = 0;
        p.inputsChanged(&h, t + 30);
    }
    p.run(&h, 1000);
    try std.testing.expectEqual(@as(u32, 300), p.read(1000, 0x14 + 0x08));
    // Rising edges, with a divider of 2
    p.write(&h, 1000, 0x14 + 0x00, 0, 0);
    p.write(&h, 1000, 0x14 + 0x08, 0, 0);
    p.write(&h, 1000, 0x14 + 0x04, 2 << 4, 0);
    p.write(&h, 1000, 0x14 + 0x00, 2 << 4 | 1, 0);
    t = 1000;
    while (t < 2000) : (t += 100) {
        h.b_inputs = 2;
        p.inputsChanged(&h, t + 10);
        h.b_inputs = 0;
        p.inputsChanged(&h, t + 40);
    }
    try std.testing.expectEqual(@as(u32, 5), p.read(2000, 0x14 + 0x08));
}

test "GPIOs map to slices as the datasheet tables them" {
    try std.testing.expectEqual(@as(u4, 0), channelOf(16).slice);
    try std.testing.expectEqual(@as(u4, 7), channelOf(31).slice);
    try std.testing.expect(channelOf(31).b);
    try std.testing.expectEqual(@as(u4, 8), channelOf(32).slice);
    try std.testing.expectEqual(@as(u4, 11), channelOf(39).slice);
    try std.testing.expectEqual(@as(u4, 8), channelOf(40).slice);
}
