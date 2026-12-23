//! A strip of addressable colour LEDs, as the firmware shifts its colours out pin by pin: a
//! WS2812 ("NeoPixel") chain, which takes a bit as a long pulse or a short one on the one wire,
//! or an APA102 ("DotStar") chain, which takes it on a data pin by a clock. Both of them hold
//! each LED's colour in the LED, and pass the rest of what they are sent down the line.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How many LEDs the strip has: as many as the examples drive.
pub const count = 150;
/// It is shown wound round in rows of this many, as a long strip is laid out to look at.
pub const per_row = 30;
const cell = 10;
pub const width = per_row * cell + cell;
pub const height = (count + per_row - 1) / per_row * cell + cell;

/// How long a WS2812 bit lasts, in nanoseconds, and the pulse that tells a one from a zero: a
/// bit is 1.25 µs, high for 0.4 µs as a zero and 0.8 µs as a one, so half way between is where
/// to draw the line. Low for 50 µs or more latches what has been sent into the LEDs.
const ws2812_one_ns = 600;
const ws2812_reset_ns = 50_000;

pub const Variant = enum {
    ws2812,
    apa102,

    /// Whether its data pin is clocked by one of its own, rather than timed.
    pub fn clocked(v: Variant) bool {
        return v == .apa102;
    }
};

pub const LedStrip = struct {
    variant: Variant = .ws2812,
    /// What each LED is showing: red, green and blue, as bright as it would look.
    leds: [count][3]u8 = @splat(@splat(0)),
    /// The bits shifted in so far for the LED being sent, and how many of them.
    shift: u32 = 0,
    bits: u6 = 0,
    /// Which LED the next colour is for.
    at: usize = 0,
    /// Changes whenever what it shows does.
    gen: u32 = 0,
    /// The levels its pins were at when it last looked, and when the data pin last changed.
    data_high: bool = false,
    clk_high: bool = false,
    edge_ns: u64 = 0,
    /// Whether an APA102's start frame has been seen, so that the words after it are colours.
    started: bool = false,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 2,
    clk_pin: u6 = 3,

    pub fn wire(self: *LedStrip, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.clk_pin = lines.clk;
    }

    /// Takes whatever the pins have done since it last looked. A WS2812 is timed, so it must be
    /// shown every edge; an APA102 only cares which way its clock went.
    pub fn pinsPoll(self: *LedStrip, levels: u64, now_ns: u64) ?u64 {
        const data = levels >> self.data_pin & 1 != 0;
        if (self.variant.clocked()) {
            const clk = levels >> self.clk_pin & 1 != 0;
            defer self.clk_high = clk;
            if (clk and !self.clk_high) self.take(data);
            return null;
        }
        defer self.data_high = data;
        if (data != self.data_high) {
            // A bit is as long as the pulse that started it, measured when it ends
            if (!data) self.take(now_ns - self.edge_ns >= ws2812_one_ns);
            self.edge_ns = now_ns;
        } else if (!data and now_ns - self.edge_ns >= ws2812_reset_ns) {
            // Held low long enough: what has been sent is the strip's to show, and the next
            // pulse starts the strip again at its first LED
            self.at = 0;
            self.bits = 0;
            return null;
        }
        // While it is high there is nothing to wait for; while it is low, the latch is
        return if (data) null else self.edge_ns + ws2812_reset_ns;
    }

    /// Shifts a bit in, and takes the colour it completes.
    fn take(self: *LedStrip, bit: bool) void {
        self.shift = self.shift << 1 | @intFromBool(bit);
        self.bits += 1;
        if (self.bits < self.wordBits()) return;
        self.bits = 0;
        const w = self.shift;
        switch (self.variant) {
            // Green, then red, then blue, which is the order they are wired in
            .ws2812 => self.show(.{ @truncate(w >> 8), @truncate(w >> 16), @truncate(w) }),
            .apa102 => {
                // A word of nothing starts a frame, one of all ones ends it, and in between
                // each has its own brightness on top of its colour
                if (w == 0) {
                    self.at = 0;
                    self.started = true;
                } else if (w >> 29 == 0b111 and self.started) {
                    const bright: u32 = (w >> 24) & 0x1f;
                    const dim = struct {
                        fn f(v: u32, b: u32) u8 {
                            return @intCast(v * b / 31);
                        }
                    }.f;
                    self.show(.{
                        dim(w & 0xff, bright),
                        dim(w >> 8 & 0xff, bright),
                        dim(w >> 16 & 0xff, bright),
                    });
                } else self.started = false;
            },
        }
    }

    /// How many bits a colour takes: a WS2812's three bytes, or an APA102's word.
    fn wordBits(self: *const LedStrip) u6 {
        return if (self.variant.clocked()) 32 else 24;
    }

    /// Puts a colour on the next LED along; anything past the end of the strip falls off it.
    fn show(self: *LedStrip, rgb: [3]u8) void {
        if (self.at < self.leds.len) {
            if (!std.mem.eql(u8, &self.leds[self.at], &rgb)) self.gen +%= 1;
            self.leds[self.at] = rgb;
        }
        self.at += 1;
    }

    /// How many of its LEDs are lit at all.
    pub fn litCount(self: *const LedStrip) usize {
        var n: usize = 0;
        for (self.leds) |c| {
            if (c[0] != 0 or c[1] != 0 or c[2] != 0) n += 1;
        }
        return n;
    }

    /// Draws the strip, wound round in rows.
    pub fn render(self: *const LedStrip, out: []u32) void {
        @memset(out, 0xff101010);
        for (self.leds, 0..) |c, i| {
            const colour: u32 = 0xff000000 | @as(u32, c[0]) << 16 | @as(u32, c[1]) << 8 | c[2];
            const cx = (i % per_row + 1) * cell;
            const cy = (i / per_row + 1) * cell;
            const r2 = (cell * 4 / 10) * (cell * 4 / 10);
            for (cy - cell / 2..cy + cell / 2) |py| for (cx - cell / 2..cx + cell / 2) |px| {
                const dx = @as(isize, @intCast(px)) * 2 + 1 - @as(isize, @intCast(cx)) * 2;
                const dy = @as(isize, @intCast(py)) * 2 + 1 - @as(isize, @intCast(cy)) * 2;
                if (@as(usize, @intCast(dx * dx + dy * dy)) <= r2 * 4) out[py * width + px] = colour;
            };
        }
    }

    pub fn pinWatcher(self: *LedStrip) pin_watch.Watcher {
        return .of(LedStrip, self);
    }

    pub fn powerOn(self: *LedStrip) void {
        self.leds = @splat(@splat(0));
        self.shift = 0;
        self.bits = 0;
        self.at = 0;
        self.started = false;
        self.gen +%= 1;
    }
};

test "a WS2812 strip takes a colour as the pulses that spell it out" {
    var s: LedStrip = .{};
    // 0x00ff00 as green, red, blue is a red LED: the first byte on the wire is the green one
    const colour: u24 = 0x00ff00;
    var now: u64 = 1_000_000;
    var bit: u5 = 24;
    while (bit > 0) {
        bit -= 1;
        const one = colour >> bit & 1 != 0;
        _ = s.pinsPoll(1 << 2, now);
        now += if (one) 800 else 400;
        _ = s.pinsPoll(0, now);
        now += if (one) 450 else 850;
    }
    try std.testing.expectEqual([3]u8{ 0xff, 0, 0 }, s.leds[0]);
    try std.testing.expectEqual(@as(usize, 1), s.at);
    // Asked to come back when the line has been low long enough to latch, it starts again
    try std.testing.expectEqual(@as(?u64, now - 850 + ws2812_reset_ns), s.pinsPoll(0, now));
    _ = s.pinsPoll(0, now + ws2812_reset_ns);
    try std.testing.expectEqual(@as(usize, 0), s.at);
}

test "an APA102 strip takes its words on its clock, dimmed by the brightness each carries" {
    var s: LedStrip = .{ .variant = .apa102 };
    s.data_pin = 3;
    s.clk_pin = 2;
    const words = [_]u32{ 0, 0x7 << 29 | 16 << 24 | 0x40 << 16 | 0x20 << 8 | 0x80 };
    for (words) |w| {
        var bit: u6 = 32;
        while (bit > 0) {
            bit -= 1;
            const d: u64 = @as(u64, (w >> @intCast(bit)) & 1) << 3;
            _ = s.pinsPoll(d, 0);
            _ = s.pinsPoll(d | 1 << 2, 0);
        }
    }
    // Half brightness (16 of 31) halves each of them
    try std.testing.expectEqual([3]u8{ 0x80 * 16 / 31, 0x20 * 16 / 31, 0x40 * 16 / 31 }, s.leds[0]);
}
