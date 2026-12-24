//! An LED on a pin, and an RGB one with a pin a colour. There is nothing to decode: it is lit
//! while its pin is high, and how bright it looks is how much of the time that is — which is
//! what a firmware fading one with PWM is counting on, the eye averaging what the pin does over
//! a frame or so. So that is what this does, over a window of its own.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How it is drawn: the lens, and the space around it.
const margin = 10;
const radius = 30;
pub const width = 2 * (margin + radius);
pub const height = width;

const background: u32 = 0xff0e0e10;
/// How dark the lens is with nothing driving it (its own colour, well down).
const unlit = 0.12;

pub const Led = struct {
    /// How many lights are in the package: one, or an RGB's three.
    channels: u2 = 1,
    /// What each is when it is full on, as 0xaarrggbb.
    colours: [3]u32 = one_colour,

    /// How much of its window each pin was high for, as the last whole one had it.
    brightness: [3]f32 = @splat(0),
    /// What the pins are now, and how long each has been high in the window so far.
    level: [3]bool = @splat(false),
    high_ns: [3]u64 = @splat(0),
    /// How long a window is: about a frame, which is as much as an eye averages over.
    window_ns: u64 = 20_000_000,
    window_from: u64 = 0,
    last_ns: u64 = 0,
    started: bool = false,

    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    /// Its pins: one a colour, the first the only one of a single LED.
    channel_pins: [3]u6 = .{ 15, 14, 13 },

    pub fn wire(self: *Led, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.channel_pins = .{ lines.data, lines.a, lines.b };
    }

    /// Adds up the time each pin spends high. Between two looks the pin is taken to have stayed
    /// as it was at the first, which is exact: the chip shows a watcher every edge.
    pub fn pinsPoll(self: *Led, levels: u64, now_ns: u64) ?u64 {
        if (!self.started) {
            self.started = true;
            self.window_from = now_ns;
            self.last_ns = now_ns;
        }
        const dt = now_ns -| self.last_ns;
        self.last_ns = now_ns;
        for (0..self.channels) |c| {
            if (self.level[c]) self.high_ns[c] += dt;
            self.level[c] = levels >> self.channel_pins[c] & 1 != 0;
        }

        const window = now_ns -| self.window_from;
        if (window >= self.window_ns) {
            for (0..self.channels) |c| {
                const was = self.brightness[c];
                self.brightness[c] = @min(1, @as(f32, @floatFromInt(self.high_ns[c])) / @as(f32, @floatFromInt(window)));
                if (@abs(self.brightness[c] - was) > 0.004) self.gen +%= 1;
                self.high_ns[c] = 0;
            }
            self.window_from = now_ns;
        }
        return self.window_from + self.window_ns;
    }

    /// How bright channel `c` is, counting the time since the last whole window as well: a pin
    /// held high lights it at once rather than a window later.
    pub fn lit(self: *const Led, c: usize) f32 {
        if (c >= self.channels) return 0;
        const so_far = self.last_ns -| self.window_from;
        if (so_far == 0) return self.brightness[c];
        const part = @as(f32, @floatFromInt(self.high_ns[c])) / @as(f32, @floatFromInt(so_far));
        const weight = @min(1, @as(f32, @floatFromInt(so_far)) / @as(f32, @floatFromInt(self.window_ns)));
        return @min(1, self.brightness[c] * (1 - weight) + part * weight);
    }

    /// What it looks like: its one colour at how bright it is, or its three mixed.
    pub fn colour(self: *const Led) u32 {
        var out: [3]f32 = @splat(0);
        for (0..self.channels) |c| {
            const b = unlit + (1 - unlit) * self.lit(c);
            const full = self.colours[c];
            out[0] += b * @as(f32, @floatFromInt(full >> 16 & 0xff));
            out[1] += b * @as(f32, @floatFromInt(full >> 8 & 0xff));
            out[2] += b * @as(f32, @floatFromInt(full & 0xff));
        }
        var v: u32 = 0xff000000;
        for (out, 0..) |ch, i| {
            const byte: u32 = @intFromFloat(@min(255, @round(ch)));
            v |= byte << @intCast(16 - 8 * i);
        }
        return v;
    }

    pub fn render(self: *const Led, out: []u32) void {
        @memset(out, background);
        const lens = self.colour();
        const centre: f32 = @floatFromInt(width / 2);
        for (0..height) |y| {
            for (0..width) |x| {
                const dx = @as(f32, @floatFromInt(x)) + 0.5 - centre;
                const dy = @as(f32, @floatFromInt(y)) + 0.5 - centre;
                if (dx * dx + dy * dy <= radius * radius) out[y * width + x] = lens;
            }
        }
    }

    pub fn pinWatcher(self: *Led) pin_watch.Watcher {
        return .of(Led, self);
    }

    /// Makes it the one light it is: a single LED, or an RGB's three.
    pub fn beRgb(self: *Led, three: bool) void {
        self.channels = if (three) 3 else 1;
        self.colours = if (three) rgb_colours else one_colour;
    }

    pub fn powerOn(self: *Led) void {
        self.brightness = @splat(0);
        self.level = @splat(false);
        self.high_ns = @splat(0);
        self.started = false;
        self.gen +%= 1;
    }
};

/// A plain LED's colour: a red one's, which is the usual thing on a breadboard.
pub const one_colour: [3]u32 = .{ 0xffff3b30, 0, 0 };
/// An RGB LED's three, each as pure as a die of that colour is, so that what they mix to is the
/// colour the package shows.
pub const rgb_colours: [3]u32 = .{ 0xffff0000, 0xff00ff00, 0xff0000ff };

test "a pin held high lights it, and one pulsed lights it by how long it is high for" {
    var l: Led = .{};
    const pin: u6 = 15;
    const on: u64 = @as(u64, 1) << pin;

    // Held high for a whole window: full on
    _ = l.pinsPoll(on, 0);
    _ = l.pinsPoll(on, l.window_ns);
    try std.testing.expectApproxEqAbs(@as(f32, 1), l.brightness[0], 0.001);

    // Pulsed a quarter of the time, at 1 kHz: a quarter lit
    l = .{};
    var t: u64 = 0;
    _ = l.pinsPoll(0, t);
    while (t < 20 * std.time.ns_per_ms) : (t += std.time.ns_per_ms) {
        _ = l.pinsPoll(on, t);
        _ = l.pinsPoll(0, t + 250 * std.time.ns_per_us);
    }
    _ = l.pinsPoll(0, t);
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), l.brightness[0], 0.01);
    // Which is what it looks like, too: a quarter of the way up its own red
    const c = l.colour();
    const red = c >> 16 & 0xff;
    try std.testing.expect(red > 0x40 and red < 0x90);
    // (A red LED is red: what little else there is in it stays well under that)
    try std.testing.expect(c >> 8 & 0xff < red / 2 and c & 0xff < red / 2);
}

test "an RGB LED mixes what its three pins are doing" {
    var l: Led = .{};
    l.beRgb(true);
    l.channel_pins = .{ 2, 3, 4 };
    // Red and green on, blue off: yellow
    const on = (@as(u64, 1) << 2) | (@as(u64, 1) << 3);
    _ = l.pinsPoll(on, 0);
    _ = l.pinsPoll(on, l.window_ns);
    const c = l.colour();
    try std.testing.expect(c >> 16 & 0xff > 0xc0);
    try std.testing.expect(c >> 8 & 0xff > 0xc0);
    try std.testing.expect(c & 0xff < 0x40);
}
