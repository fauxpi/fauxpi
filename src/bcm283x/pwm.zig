//! BCM2835 PWM controller (`brcm,bcm2835-pwm`) at `0x2020c000` (size `0x28`).
//!
//! Two channels, each counting at the PWM clock (the clock manager's: `cprman.zig`). What a
//! channel does with `RNG` and `DAT` is its mode:
//!
//! - Mark-space (`MSEN`): `DAT` cycles high, then `RNG - DAT` low. This is ordinary PWM, and
//!   what everything that drives a pin uses — Linux's `pwm-bcm2835` sets `MSEN` always, and so
//!   does pigpio's hardware PWM.
//! - Balanced (`MSEN` clear): the datasheet's algorithm, which spreads `DAT` high cycles evenly
//!   through every `RNG` of them, the accumulator carrying the remainder over. The pin is
//!   dithered rather than pulsed, which is what the analogue audio output wants.
//!
//! A channel drives whichever of its pins `GPFSEL` has selected for it (`bcm2835-common.dtsi`):
//! PWM0 on GPIO12 (`ALT0`), GPIO18 (`ALT5`) and GPIO40 (`ALT0`); PWM1 on GPIO13 (`ALT0`),
//! GPIO19 (`ALT5`), GPIO41 and GPIO45 (`ALT0`). Writing the FIFO instead feeds the board's
//! audio, which is how a Raspberry Pi's headphone socket is driven.
//!
//! Where a device watches one of those pins, it is shown every edge at the moment it falls
//! rather than wherever the guest's next slice happens to end: a channel's edges follow from
//! its registers and the PWM clock, so they are known exactly whatever the CPU is doing. That
//! is what lets a servo be timed to the microsecond on a board whose own clock moves in steps
//! of tens of them.

const std = @import("std");
const AudioFifo = @import("audio.zig").AudioFifo;

pub const Pwm = struct {
    pub const BASE_ADDR: u32 = 0x2020c000;
    pub const SIZE: u32 = 0x28;

    pub const PWM_CTL: u32 = 0x00;
    pub const PWM_STA: u32 = 0x04;
    pub const PWM_DMAC: u32 = 0x08;
    pub const PWM_RNG1: u32 = 0x10;
    pub const PWM_DAT1: u32 = 0x14;
    pub const PWM_FIF1: u32 = 0x18;
    pub const PWM_RNG2: u32 = 0x20;
    pub const PWM_DAT2: u32 = 0x24;

    /// `CTL`, a channel's bits 8 apart (`PWM_CONTROL_SHIFT` in Linux's `pwm-bcm2835`).
    pub const CTL_PWEN: u32 = 1 << 0;
    pub const CTL_MODE: u32 = 1 << 1;
    pub const CTL_RPTL: u32 = 1 << 2;
    pub const CTL_SBIT: u32 = 1 << 3;
    pub const CTL_POLA: u32 = 1 << 4;
    pub const CTL_USEF: u32 = 1 << 5;
    pub const CTL_MSEN: u32 = 1 << 7;
    /// `CLRF1` is channel 1's alone (bit 14, where channel 2's would be, is reserved).
    pub const CTL_CLRF1: u32 = 1 << 6;

    pub const STA_FULL1: u32 = 1 << 0;
    pub const STA_EMPT1: u32 = 1 << 1;
    pub const STA_WERR1: u32 = 1 << 2;
    pub const STA_RERR1: u32 = 1 << 3;
    pub const STA_STA1: u32 = 1 << 9;
    pub const STA_STA2: u32 = 1 << 10;

    /// The pins a channel reaches the outside on, and the function that selects it there.
    pub const Pin = struct { pin: u6, alt: Alt, channel: u1 };
    pub const Alt = enum { alt0, alt5 };
    pub const pins = [_]Pin{
        .{ .pin = 12, .alt = .alt0, .channel = 0 },
        .{ .pin = 18, .alt = .alt5, .channel = 0 },
        .{ .pin = 40, .alt = .alt0, .channel = 0 },
        .{ .pin = 13, .alt = .alt0, .channel = 1 },
        .{ .pin = 19, .alt = .alt5, .channel = 1 },
        .{ .pin = 41, .alt = .alt0, .channel = 1 },
        .{ .pin = 45, .alt = .alt0, .channel = 1 },
    };

    /// The most edges followed one by one in a single advance. A balanced channel on a fast
    /// clock flips every cycle, which nothing on a pin could tell apart from the next; past
    /// this many the counters are taken on in one step instead, which leaves what a watching
    /// device integrates very slightly short over that span and costs nothing.
    const max_edges_per_advance: usize = 4096;

    ctl: u32 = 0,
    dmac: u32 = 0,
    rng: [2]u32 = @splat(0x20),
    dat: [2]u32 = @splat(0),

    /// Where each channel's counter has reached in its `RNG` cycles (mark-space), and its
    /// balanced accumulator, which carries the remainder from one cycle to the next.
    count: [2]u32 = @splat(0),
    accum: [2]u32 = @splat(0),
    /// What each channel is putting out now, before `POLA`.
    high: [2]bool = @splat(false),

    /// The board time the channels have been run to, and the nanoseconds of it not yet turned
    /// into whole PWM clock cycles (as `cycles_num`, scaled by the clock's rate).
    at_ns: u64 = 0,
    cycles_num: u64 = 0,

    pending_left: i16 = 0,
    has_pending_left: bool = false,

    const ns_per_s: u64 = 1_000_000_000;

    pub fn enabled(self: *const Pwm, ch: u1) bool {
        return (self.ctl >> (@as(u5, ch) * 8)) & CTL_PWEN != 0;
    }

    fn ctlBit(self: *const Pwm, ch: u1, bit: u32) bool {
        return (self.ctl >> (@as(u5, ch) * 8)) & bit != 0;
    }

    /// Whether channel `ch` spreads its high cycles through the period rather than pulsing once.
    fn balanced(self: *const Pwm, ch: u1) bool {
        return !self.ctlBit(ch, CTL_MSEN);
    }

    /// The level channel `ch` is driving its pins to: what it is putting out, inverted by
    /// `POLA`; with the channel off, its `SBIT` idle level.
    pub fn output(self: *const Pwm, ch: u1) bool {
        const level = if (self.enabled(ch)) self.high[ch] else self.ctlBit(ch, CTL_SBIT);
        return level != self.ctlBit(ch, CTL_POLA);
    }

    /// What both channels are driving their pins to.
    pub fn outputs(self: *const Pwm) [2]bool {
        return .{ self.output(0), self.output(1) };
    }

    /// How much of the time channel `ch` is high for, 0 to 1: what an LED on its pin settles to.
    /// Both modes put out `DAT` cycles in every `RNG`, however they are spread.
    pub fn duty(self: *const Pwm, ch: u1) f32 {
        if (!self.enabled(ch)) return if (self.output(ch)) 1 else 0;
        const rng = self.rng[ch];
        if (rng == 0) return 0;
        const part = @min(@as(f32, @floatFromInt(self.dat[ch])) / @as(f32, @floatFromInt(rng)), 1);
        return if (self.ctlBit(ch, CTL_POLA)) 1 - part else part;
    }

    /// Whether channel `ch` ever changes level where it is now: a `DAT` of none or of the whole
    /// range holds the pin, as does a `RNG` of nothing (which stops the counter).
    fn steady(self: *const Pwm, ch: u1) bool {
        if (!self.enabled(ch)) return true;
        const rng = self.rng[ch];
        return rng == 0 or self.dat[ch] == 0 or self.dat[ch] >= rng;
    }

    /// How many PWM clock cycles until channel `ch`'s output changes; null where it never does.
    fn cyclesToChange(self: *const Pwm, ch: u1) ?u32 {
        if (self.steady(ch)) return null;
        const rng = self.rng[ch];
        const dat = self.dat[ch];
        if (!self.balanced(ch)) {
            // Mark-space: it falls as the count reaches DAT, and rises as the period wraps
            return if (self.count[ch] < dat) dat - self.count[ch] else rng - self.count[ch];
        }
        // Balanced: the accumulator takes DAT a cycle and gives up RNG whenever it can
        const a = self.accum[ch];
        if (self.high[ch]) {
            // It has just given up RNG: it can do so again while it still holds RNG - DAT
            return (a / (rng - dat)) + 1;
        }
        return (rng - a + dat - 1) / dat;
    }

    /// Runs channel `ch` on `cycles` cycles without following its edges, for a span nothing is
    /// watching.
    fn skip(self: *Pwm, ch: u1, cycles: u64) void {
        const rng: u64 = self.rng[ch];
        if (cycles == 0 or rng == 0) return;
        if (!self.balanced(ch)) {
            self.count[ch] = @intCast((self.count[ch] + cycles % rng) % rng);
            self.high[ch] = self.count[ch] < self.dat[ch];
            return;
        }
        // (`n * DAT` modulo RNG follows `n` modulo RNG, so a long span reduces before it grows)
        const dat: u64 = @min(self.dat[ch], rng);
        const a: u64 = self.accum[ch];
        // (Each count reduces on its own: the cycle before the last is not the last less one
        // once they have been taken modulo the range)
        const last: u64 = cycles % rng;
        const before_last: u64 = (cycles -| 1) % rng;
        const before: u64 = @intCast((a + @as(u128, before_last) * dat) % rng);
        self.accum[ch] = @intCast((a + @as(u128, last) * dat) % rng);
        self.high[ch] = before + dat >= rng;
    }

    /// Sets channel `ch`'s output to what its counter, just reset, puts out.
    fn resetOutput(self: *Pwm, ch: u1) void {
        self.high[ch] = if (self.balanced(ch))
            self.rng[ch] != 0 and self.dat[ch] >= self.rng[ch]
        else
            self.dat[ch] != 0;
    }

    /// Takes channel `ch` through one cycle, as the datasheet's algorithm has it. `skip` does
    /// the same in one step; the tests hold the two to each other.
    fn stepOne(self: *Pwm, ch: u1) void {
        const rng = self.rng[ch];
        if (rng == 0) return;
        if (!self.balanced(ch)) {
            self.count[ch] += 1;
            if (self.count[ch] >= rng) self.count[ch] = 0;
            self.high[ch] = self.count[ch] < self.dat[ch];
            return;
        }
        self.accum[ch] += @min(self.dat[ch], rng);
        if (self.accum[ch] >= rng) {
            self.accum[ch] -= rng;
            self.high[ch] = true;
        } else {
            self.high[ch] = false;
        }
    }

    /// Runs both channels on to `to_ns` on the board's clock, the PWM clock running at
    /// `clock_hz`. Where `follow` is set, `sink.pwmEdge(at_ns, outputs)` is called at each
    /// moment one of them changes level, for a device watching the pins; otherwise the counters
    /// are simply taken on. A `clock_hz` of nothing (the clock gated, or its source grounded)
    /// stops them where they are, as it does on the board.
    ///
    /// (The levels go to the sink rather than its reading them back: the sink is likely to be
    /// whatever holds this block, so it must not have to reach into it while it is running.)
    pub fn advance(self: *Pwm, clock_hz: u64, to_ns: u64, follow: bool, sink: anytype) void {
        if (to_ns <= self.at_ns) {
            self.at_ns = @max(self.at_ns, to_ns);
            return;
        }
        const span_ns = to_ns - self.at_ns;
        if (clock_hz == 0) {
            self.at_ns = to_ns;
            self.cycles_num = 0;
            return;
        }
        // (Nanoseconds scaled by the rate, so that a clock the board's microseconds do not
        // divide neither drifts nor loses cycles across advances)
        self.cycles_num += span_ns *| clock_hz;
        var cycles = self.cycles_num / ns_per_s;
        self.cycles_num %= ns_per_s;
        self.at_ns = to_ns;
        if (cycles == 0) return;

        if (!follow) {
            self.skip(0, cycles);
            self.skip(1, cycles);
            return;
        }

        // Each channel's next change, in cycles from here: the nearer is the next edge
        var done: u64 = 0;
        var edges: usize = 0;
        const start_ns = to_ns - span_ns;
        while (edges < max_edges_per_advance) : (edges += 1) {
            var step: ?u64 = null;
            for ([_]u1{ 0, 1 }) |ch| {
                const n = self.cyclesToChange(ch) orelse continue;
                step = @min(step orelse n, n);
            }
            const n = step orelse break;
            if (done + n > cycles) break;
            // (Both channels reach the same cycle, so one that changes there does so together;
            // the stretch up to it passes in one step, however many cycles long it is)
            self.skip(0, n);
            self.skip(1, n);
            done += n;
            const at = start_ns + (span_ns * done) / cycles;
            sink.pwmEdge(@min(at, to_ns), self.outputs());
        }
        // Whatever is left of the span: the rest of a steady stretch, or a channel flipping
        // faster than there is any point following
        cycles -= done;
        if (cycles == 0) return;
        const was = .{ self.output(0), self.output(1) };
        self.skip(0, cycles);
        self.skip(1, cycles);
        if (was[0] != self.output(0) or was[1] != self.output(1)) sink.pwmEdge(to_ns, self.outputs());
    }

    /// When either channel next changes level, as nanoseconds on the board's clock; null where
    /// neither ever does. A core asleep with a device on a PWM pin must be woken for it.
    pub fn nextEdgeNs(self: *const Pwm, clock_hz: u64) ?u64 {
        if (clock_hz == 0) return null;
        var step: ?u64 = null;
        for ([_]u1{ 0, 1 }) |ch| {
            const n = self.cyclesToChange(ch) orelse continue;
            step = @min(step orelse @as(u64, n), @as(u64, n));
        }
        const n = step orelse return null;
        const ns = (n * ns_per_s -| self.cycles_num + clock_hz - 1) / clock_hz;
        return self.at_ns + @max(ns, 1);
    }

    pub fn read32(self: *const Pwm, offset: u32) u32 {
        return switch (offset) {
            PWM_CTL => self.ctl,
            PWM_STA => STA_EMPT1 |
                (if (self.enabled(0)) STA_STA1 else 0) |
                (if (self.enabled(1)) STA_STA2 else 0),
            PWM_DMAC => self.dmac,
            PWM_RNG1 => self.rng[0],
            PWM_DAT1 => self.dat[0],
            PWM_RNG2 => self.rng[1],
            PWM_DAT2 => self.dat[1],
            else => 0,
        };
    }

    pub fn write32(
        self: *Pwm,
        offset: u32,
        val: u32,
        audio_fifo: *AudioFifo,
        audio_connected: bool,
    ) void {
        switch (offset) {
            PWM_CTL => {
                const was = self.ctl;
                self.ctl = val & ~CTL_CLRF1;
                if ((val & CTL_CLRF1) != 0) self.has_pending_left = false;
                // A channel starting up counts from the beginning of its period
                for ([_]u1{ 0, 1 }) |ch| {
                    const shift: u5 = @as(u5, ch) * 8;
                    if ((val >> shift) & CTL_PWEN != 0 and (was >> shift) & CTL_PWEN == 0) {
                        self.count[ch] = 0;
                        self.accum[ch] = 0;
                        self.resetOutput(ch);
                    }
                }
            },
            PWM_DMAC => self.dmac = val,
            PWM_RNG1 => self.rng[0] = val,
            PWM_DAT1 => self.dat[0] = val,
            PWM_RNG2 => self.rng[1] = val,
            PWM_DAT2 => self.dat[1] = val,
            PWM_FIF1 => self.pushFifo(val, audio_fifo, audio_connected),
            else => {},
        }
    }

    /// A sample written to the FIFO: the channels take them in turn, so a pair of them is a
    /// frame of stereo audio.
    fn pushFifo(self: *Pwm, val: u32, audio_fifo: *AudioFifo, audio_connected: bool) void {
        const pcm = self.sampleOf(val);
        if (!self.has_pending_left) {
            self.pending_left = pcm;
            self.has_pending_left = true;
        } else {
            self.has_pending_left = false;
            if (audio_connected) audio_fifo.pushStereoSample(self.pending_left, pcm, 48_000);
        }
    }

    /// What a FIFO word is as audio: how far `RNG1` either side of the middle it sits.
    fn sampleOf(self: *const Pwm, val: u32) i16 {
        const range: i32 = @intCast(@max(self.rng[0], 2));
        const half: i32 = @divTrunc(range, 2);
        const centered: i32 = @as(i32, @intCast(@min(val, self.rng[0]))) - half;
        return @intCast(std.math.clamp(@divTrunc(centered * 32767, @max(half, 1)), -32768, 32767));
    }

    pub fn writeFif1Bulk(
        self: *Pwm,
        src: []const u8,
        audio_fifo: *AudioFifo,
        audio_connected: bool,
    ) bool {
        var off: usize = 0;
        while (off + 4 <= src.len) : (off += 4) {
            self.pushFifo(std.mem.readInt(u32, src[off..][0..4], .little), audio_fifo, audio_connected);
        }
        return true;
    }
};

/// The tests' audio FIFO (64 KiB of it, so they share one) and a sink that counts the edges it
/// is told of.
var test_fifo: AudioFifo = .{};

const CountingSink = struct {
    edges: usize = 0,
    last_ns: u64 = 0,
    out: [2]bool = @splat(false),
    fn pwmEdge(self: *CountingSink, at_ns: u64, out: [2]bool) void {
        self.edges += 1;
        self.last_ns = at_ns;
        self.out = out;
    }
};

test "a mark-space channel holds its pin high for DAT of every RNG cycles" {
    var p: Pwm = .{};
    var sink: CountingSink = .{};
    // 1 MHz, a period of 1000 cycles (1 kHz) with a quarter of it high
    const clock: u64 = 1_000_000;
    p.write32(Pwm.PWM_RNG1, 1000, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 250, &test_fifo, false);
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);
    try std.testing.expect(p.output(0));
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), p.duty(0), 0.001);

    // A quarter of the way through the period it falls, and at the end of it rises again
    p.advance(clock, 249_000, true, &sink);
    try std.testing.expect(p.output(0));
    p.advance(clock, 251_000, true, &sink);
    try std.testing.expect(!p.output(0));
    p.advance(clock, 999_000, true, &sink);
    try std.testing.expect(!p.output(0));
    p.advance(clock, 1_001_000, true, &sink);
    try std.testing.expect(p.output(0));

    // Two edges a period, and no more: 10 ms of it is 10 periods
    sink = .{};
    p.advance(clock, 11_001_000, true, &sink);
    try std.testing.expectEqual(@as(usize, 20), sink.edges);
}

test "a servo pulse comes out the length the registers ask for" {
    var p: Pwm = .{};
    // How a servo is driven on a Pi: a 1 MHz clock, a 20 ms period, and the pulse in
    // microseconds — 1.5 ms is the middle
    const clock: u64 = 1_000_000;
    p.write32(Pwm.PWM_RNG1, 20_000, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 1_500, &test_fifo, false);
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);

    const Timer = struct {
        rose_ns: ?u64 = null,
        pulse_ns: ?u64 = null,
        fn pwmEdge(self: *@This(), at_ns: u64, out: [2]bool) void {
            if (out[0]) self.rose_ns = at_ns else if (self.rose_ns) |r| self.pulse_ns = at_ns - r;
        }
    };
    var t: Timer = .{};
    // It starts high, so the first edge is the fall; the next rise opens a whole pulse
    p.advance(clock, 60_000_000, true, &t);
    try std.testing.expect(t.pulse_ns != null);
    // 1.5 ms, to within the nanosecond the edge is placed at
    try std.testing.expect(t.pulse_ns.? > 1_499_000 and t.pulse_ns.? < 1_501_000);
}

test "a balanced channel spreads DAT high cycles through every RNG of them" {
    var p: Pwm = .{};
    var sink: CountingSink = .{};
    const clock: u64 = 1_000_000;
    // A quarter high, balanced: every fourth cycle, not 1 in 4 then 3 off
    p.write32(Pwm.PWM_RNG1, 4, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 1, &test_fifo, false);
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN, &test_fifo, false);
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), p.duty(0), 0.001);

    var high: usize = 0;
    for (1..401) |i| {
        p.advance(clock, i * 1000, true, &sink);
        if (p.output(0)) high += 1;
    }
    // A quarter of the 400 cycles, and never two of them running
    try std.testing.expectEqual(@as(usize, 100), high);

    // The same count of high cycles as mark-space would give, differently spread
    var ms: Pwm = .{};
    ms.write32(Pwm.PWM_RNG1, 4, &test_fifo, false);
    ms.write32(Pwm.PWM_DAT1, 1, &test_fifo, false);
    ms.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);
    var ms_high: usize = 0;
    for (1..401) |i| {
        ms.advance(clock, i * 1000, true, &sink);
        if (ms.output(0)) ms_high += 1;
    }
    try std.testing.expectEqual(high, ms_high);
}

test "POLA inverts the pin and SBIT holds it while the channel is off" {
    var p: Pwm = .{};
    p.write32(Pwm.PWM_RNG1, 100, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 25, &test_fifo, false);

    // Off, the pin sits at SBIT
    try std.testing.expect(!p.output(0));
    p.write32(Pwm.PWM_CTL, Pwm.CTL_SBIT, &test_fifo, false);
    try std.testing.expect(p.output(0));
    // Which POLA inverts, as it does everything else
    p.write32(Pwm.PWM_CTL, Pwm.CTL_SBIT | Pwm.CTL_POLA, &test_fifo, false);
    try std.testing.expect(!p.output(0));

    // Running and inverted: a quarter high becomes three quarters
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN | Pwm.CTL_POLA, &test_fifo, false);
    try std.testing.expectApproxEqAbs(@as(f32, 0.75), p.duty(0), 0.001);
    try std.testing.expect(!p.output(0));
    var sink: CountingSink = .{};
    p.advance(1_000_000, 50_000, true, &sink);
    try std.testing.expect(p.output(0));
}

test "a DAT of none or of the whole range holds the pin, and so does a RNG of nothing" {
    var p: Pwm = .{};
    var sink: CountingSink = .{};
    p.write32(Pwm.PWM_RNG1, 100, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 0, &test_fifo, false);
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);
    p.advance(1_000_000, 1_000_000, true, &sink);
    try std.testing.expect(!p.output(0));
    try std.testing.expectEqual(@as(usize, 0), sink.edges);

    // A DAT of the whole range takes it high and holds it there: one edge as it goes, no more
    p.write32(Pwm.PWM_DAT1, 100, &test_fifo, false);
    p.advance(1_000_000, 2_000_000, true, &sink);
    try std.testing.expect(p.output(0));
    try std.testing.expectEqual(@as(usize, 1), sink.edges);
    p.advance(1_000_000, 3_000_000, true, &sink);
    try std.testing.expect(p.output(0));
    try std.testing.expectEqual(@as(usize, 1), sink.edges);

    // RNG of nothing: no range to count through, so it stays as it was
    p.write32(Pwm.PWM_RNG1, 0, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 0, &test_fifo, false);
    p.advance(1_000_000, 4_000_000, true, &sink);
    try std.testing.expect(p.output(0));
    try std.testing.expectEqual(@as(usize, 1), sink.edges);
}

test "the channels keep time across advances that do not land on a whole cycle" {
    var p: Pwm = .{};
    var sink: CountingSink = .{};
    // 19.2 MHz, which no whole number of nanoseconds divides
    const clock: u64 = 19_200_000;
    p.write32(Pwm.PWM_RNG1, 19_200, &test_fifo, false); // 1 kHz
    p.write32(Pwm.PWM_DAT1, 9_600, &test_fifo, false); // half of it
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);

    // A second of it, in 7 us steps: 1000 periods, two edges each, with no drift
    var t: u64 = 0;
    while (t < 1_000_000_000) : (t += 7_000) p.advance(clock, t, true, &sink);
    p.advance(clock, 1_000_000_000, true, &sink);
    try std.testing.expectEqual(@as(usize, 2000), sink.edges);
}

test "a channel nothing watches still keeps up, and says when it next changes" {
    var p: Pwm = .{};
    var sink: CountingSink = .{};
    const clock: u64 = 1_000_000;
    p.write32(Pwm.PWM_RNG1, 1000, &test_fifo, false);
    p.write32(Pwm.PWM_DAT1, 250, &test_fifo, false);
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | Pwm.CTL_MSEN, &test_fifo, false);

    // Run it with nothing following: no edges reported, but the pin is where it should be
    p.advance(clock, 500_000, false, &sink);
    try std.testing.expectEqual(@as(usize, 0), sink.edges);
    try std.testing.expect(!p.output(0)); // 500 cycles in, past DAT
    p.advance(clock, 1_100_000, false, &sink);
    try std.testing.expect(p.output(0)); // 1100 in: 100 into the next period

    // It falls 150 us from here, as the count reaches DAT again
    const next = p.nextEdgeNs(clock).?;
    try std.testing.expect(next > 1_249_000 and next <= 1_251_000);
    // A clock that is gated has nothing to say
    try std.testing.expectEqual(@as(?u64, null), p.nextEdgeNs(0));
}

test "the FIFO still feeds the audio, a frame to a pair of samples" {
    var p: Pwm = .{};
    var fifo: AudioFifo = .{};
    p.write32(Pwm.PWM_RNG1, 1024, &fifo, true);
    // Silence is the middle of the range; a pair of them is one stereo frame
    p.write32(Pwm.PWM_FIF1, 512, &fifo, true);
    try std.testing.expect(p.has_pending_left);
    p.write32(Pwm.PWM_FIF1, 512, &fifo, true);
    try std.testing.expect(!p.has_pending_left);

    // Hard over either way comes out at either end of a sample
    p.write32(Pwm.PWM_FIF1, 1024, &fifo, true);
    try std.testing.expectEqual(@as(i16, 32767), p.pending_left);
    p.write32(Pwm.PWM_FIF1, 512, &fifo, true);
    p.write32(Pwm.PWM_FIF1, 0, &fifo, true);
    try std.testing.expectEqual(@as(i16, -32767), p.pending_left);

    // CLRF1 drops a sample left waiting for the other half of its frame
    p.write32(Pwm.PWM_CTL, Pwm.CTL_CLRF1, &fifo, true);
    try std.testing.expect(!p.has_pending_left);
    // And is not kept: it is a one-shot, not a mode
    try std.testing.expectEqual(@as(u32, 0), p.read32(Pwm.PWM_CTL));
}

test "STA says which channels are transmitting" {
    var p: Pwm = .{};
    try std.testing.expectEqual(Pwm.STA_EMPT1, p.read32(Pwm.PWM_STA));
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN, &test_fifo, false);
    try std.testing.expectEqual(Pwm.STA_EMPT1 | Pwm.STA_STA1, p.read32(Pwm.PWM_STA));
    p.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | (Pwm.CTL_PWEN << 8), &test_fifo, false);
    try std.testing.expectEqual(Pwm.STA_EMPT1 | Pwm.STA_STA1 | Pwm.STA_STA2, p.read32(Pwm.PWM_STA));
}

test "taking a stretch of cycles in one step lands where stepping through them does" {
    // Over a spread of ranges and marks, in both modes: `skip` is the datasheet's algorithm run
    // n times, so the two must agree on the counter, the accumulator and the output.
    const cases = [_][2]u32{ .{ 4, 1 }, .{ 4, 3 }, .{ 100, 25 }, .{ 7, 5 }, .{ 1000, 1 }, .{ 13, 8 }, .{ 2, 1 }, .{ 255, 254 } };
    for (cases) |c| {
        for ([_]bool{ false, true }) |mark_space| {
            for ([_]u64{ 1, 2, 3, 5, 17, 99, 1000, 4097 }) |n| {
                var stepped: Pwm = .{};
                stepped.write32(Pwm.PWM_RNG1, c[0], &test_fifo, false);
                stepped.write32(Pwm.PWM_DAT1, c[1], &test_fifo, false);
                stepped.write32(Pwm.PWM_CTL, Pwm.CTL_PWEN | (if (mark_space) Pwm.CTL_MSEN else 0), &test_fifo, false);
                var skipped = stepped;

                for (0..n) |_| stepped.stepOne(0);
                skipped.skip(0, n);

                try std.testing.expectEqual(stepped.count[0], skipped.count[0]);
                try std.testing.expectEqual(stepped.accum[0], skipped.accum[0]);
                try std.testing.expectEqual(stepped.high[0], skipped.high[0]);
            }
        }
    }
}

test "a DMA burst into the FIFO comes out as the same frames a word at a time would" {
    var bulk: Pwm = .{};
    var one_at_a_time: Pwm = .{};
    var bulk_fifo: AudioFifo = .{};
    var word_fifo: AudioFifo = .{};
    for ([_]*Pwm{ &bulk, &one_at_a_time }) |p| p.write32(Pwm.PWM_RNG1, 1024, &test_fifo, false);

    // Four stereo frames, as `bcm2835-pwm` pushes them through DMA (PERMAP 5)
    const words = [_]u32{ 512, 512, 1024, 0, 0, 1024, 768, 256 };
    var bytes: [words.len * 4]u8 = undefined;
    for (words, 0..) |w, i| std.mem.writeInt(u32, bytes[i * 4 ..][0..4], w, .little);

    try std.testing.expect(bulk.writeFif1Bulk(&bytes, &bulk_fifo, true));
    for (words) |w| one_at_a_time.write32(Pwm.PWM_FIF1, w, &word_fifo, true);

    try std.testing.expectEqual(@as(u32, 4), bulk_fifo.availableFrames());
    try std.testing.expectEqual(word_fifo.availableFrames(), bulk_fifo.availableFrames());
    var a: [8]i16 = undefined;
    var b: [8]i16 = undefined;
    try std.testing.expectEqual(@as(usize, 4), bulk_fifo.popFrames(&a));
    try std.testing.expectEqual(@as(usize, 4), word_fifo.popFrames(&b));
    try std.testing.expectEqualSlices(i16, &b, &a);
    // Silence in the middle, then hard over either way
    try std.testing.expectEqual(@as(i16, 0), a[0]);
    try std.testing.expectEqual(@as(i16, 32767), a[2]);
    try std.testing.expectEqual(@as(i16, -32767), a[3]);
}
