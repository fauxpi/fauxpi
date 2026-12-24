//! A seven-segment LED digit, each segment on a GPIO of its own, with the push button that the
//! example for it wires up alongside: nothing to decode, since what is on the pins is what is
//! lit. The button pulls its pin down while it is held, as a button to ground does.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How the digit is drawn: a segment's thickness and length, and the space around it.
const thickness = 10;
const length = 44;
const margin = 8;
pub const width = margin + thickness + length + thickness + margin;
pub const height = margin + 3 * thickness + 2 * length + margin;

const lit_colour: u32 = 0xffff3b30;
const dark_colour: u32 = 0xff2d1412;
const background: u32 = 0xff120806;

pub const SevenSegment = struct {
    /// Which segments are lit, from A at bit 0 round to G at bit 6.
    segments: u7 = 0,
    /// Whether its button is being held down.
    pressed: bool = false,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    /// Its first segment's pin — the rest follow it — and its button's.
    data_pin: u6 = 2,
    button_pin: u6 = 9,

    pub fn wire(self: *SevenSegment, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.button_pin = lines.int;
        self.showButton();
    }

    /// Takes the segments off the pins. Nothing is timed here: a segment is lit while its pin is
    /// high, and the eye does the rest.
    pub fn pinsPoll(self: *SevenSegment, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        const v: u7 = @truncate(levels >> self.data_pin);
        if (v != self.segments) {
            self.segments = v;
            self.gen +%= 1;
        }
        return null;
    }

    /// Holds its pin down while the button is held, and lets it go otherwise: the pull-up the
    /// firmware turns on is what takes it back up.
    fn showButton(self: *SevenSegment) void {
        if (self.pins) |p| p.drive(self.button_pin, if (self.pressed) false else null);
    }

    pub fn press(self: *SevenSegment, down: bool) void {
        if (self.pressed == down) return;
        self.pressed = down;
        self.showButton();
        self.gen +%= 1;
    }

    /// The digit it is showing, if what is lit is one.
    pub fn digit(self: *const SevenSegment) ?u4 {
        const patterns = [10]u7{ 0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x67 };
        for (patterns, 0..) |p, i| if (p == self.segments) return @intCast(i);
        return null;
    }

    /// Where each segment sits: from the left and the top, and how wide and tall it is.
    fn box(segment: usize) [4]usize {
        const across = margin + thickness;
        const down = margin + thickness;
        const middle = down + length;
        const bottom = middle + thickness + length;
        return switch (segment) {
            0 => .{ across, margin, length, thickness }, // A, the top
            1 => .{ across + length, down, thickness, length }, // B, up on the right
            2 => .{ across + length, middle + thickness, thickness, length }, // C, down on the right
            3 => .{ across, bottom, length, thickness }, // D, the bottom
            4 => .{ margin, middle + thickness, thickness, length }, // E, down on the left
            5 => .{ margin, down, thickness, length }, // F, up on the left
            else => .{ across, middle, length, thickness }, // G, the middle
        };
    }

    pub fn render(self: *const SevenSegment, out: []u32) void {
        @memset(out, background);
        for (0..7) |s| {
            const b = box(s);
            const colour = if (self.segments >> @intCast(s) & 1 != 0) lit_colour else dark_colour;
            for (b[1]..b[1] + b[3]) |y| @memset(out[y * width + b[0] ..][0..b[2]], colour);
        }
    }

    pub fn pinWatcher(self: *SevenSegment) pin_watch.Watcher {
        return .of(SevenSegment, self);
    }

    pub fn powerOn(self: *SevenSegment) void {
        self.segments = 0;
        self.gen +%= 1;
        self.showButton();
    }
};

test "it lights the segments its pins are driving" {
    var s: SevenSegment = .{};
    _ = s.pinsPoll(0x3f << 2, 0);
    try std.testing.expectEqual(@as(?u4, 0), s.digit());
    _ = s.pinsPoll(0x66 << 2, 0);
    try std.testing.expectEqual(@as(?u4, 4), s.digit());
    // (Its button is not one of its segments, so holding it changes nothing it shows)
    _ = s.pinsPoll(0x66 << 2 | 1 << 9, 0);
    try std.testing.expectEqual(@as(?u4, 4), s.digit());
    _ = s.pinsPoll(0, 0);
    try std.testing.expectEqual(@as(?u4, null), s.digit());

    var pixels: [width * height]u32 = undefined;
    _ = s.pinsPoll(0x3f << 2, 0);
    s.render(&pixels);
    // The middle segment is dark in a nought, and the top is lit
    const g = SevenSegment.box(6);
    const a = SevenSegment.box(0);
    try std.testing.expectEqual(dark_colour, pixels[(g[1] + 1) * width + g[0] + 1]);
    try std.testing.expectEqual(lit_colour, pixels[(a[1] + 1) * width + a[0] + 1]);
}
