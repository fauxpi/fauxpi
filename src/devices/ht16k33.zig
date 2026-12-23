//! A Holtek HT16K33 LED driver on I2C, at 0x70 (one of eight its address pins pick), on the
//! four-digit fourteen-segment display the breakouts carry: each digit is a sixteen-bit word of
//! its display RAM, a bit a segment, written low byte first.
//!
//! It takes the oscillator, display and brightness commands, and blinks at the rate it is set
//! to. Its key scan and its interrupt pin are not modelled: nothing is wired to them here.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const Clock = @import("clock.zig").Clock;

pub const digits = 4;
const cell_w = 30;
const cell_h = 56;
pub const width = digits * cell_w + 8;
pub const height = cell_h + 8;

/// A segment of a digit, as a line across its cell from (x0, y0) to (x1, y1) in sixteenths of
/// the cell, in the order the display's bits are in: A, B, C, D, E, F, G1, G2, then the four
/// diagonals and two verticals of the middle, then the decimal point.
const Segment = struct { x0: f32, y0: f32, x1: f32, y1: f32 };
const segments = [15]Segment{
    .{ .x0 = 1, .y0 = 0, .x1 = 15, .y1 = 0 }, // A, across the top
    .{ .x0 = 16, .y0 = 1, .x1 = 16, .y1 = 15 }, // B, upper right
    .{ .x0 = 16, .y0 = 17, .x1 = 16, .y1 = 31 }, // C, lower right
    .{ .x0 = 1, .y0 = 32, .x1 = 15, .y1 = 32 }, // D, across the bottom
    .{ .x0 = 0, .y0 = 17, .x1 = 0, .y1 = 31 }, // E, lower left
    .{ .x0 = 0, .y0 = 1, .x1 = 0, .y1 = 15 }, // F, upper left
    .{ .x0 = 1, .y0 = 16, .x1 = 7, .y1 = 16 }, // G1, the middle's left
    .{ .x0 = 9, .y0 = 16, .x1 = 15, .y1 = 16 }, // G2, the middle's right
    .{ .x0 = 1, .y0 = 1, .x1 = 7, .y1 = 15 }, // H, the top left diagonal
    .{ .x0 = 8, .y0 = 1, .x1 = 8, .y1 = 15 }, // I, the top's middle
    .{ .x0 = 15, .y0 = 1, .x1 = 9, .y1 = 15 }, // J, the top right diagonal
    .{ .x0 = 1, .y0 = 31, .x1 = 7, .y1 = 17 }, // K, the bottom left diagonal
    .{ .x0 = 8, .y0 = 17, .x1 = 8, .y1 = 31 }, // L, the bottom's middle
    .{ .x0 = 15, .y0 = 31, .x1 = 9, .y1 = 17 }, // M, the bottom right diagonal
    .{ .x0 = 18, .y0 = 32, .x1 = 18, .y1 = 32 }, // The decimal point, beside it
};

pub const Ht16k33 = struct {
    i2c_addr: u7 = 0x70,

    /// Its display RAM: two bytes a digit, and the eight more it would drive.
    ram: [16]u8 = @splat(0),
    /// Its oscillator, which it does nothing without.
    running: bool = false,
    display_on: bool = false,
    /// How fast it blinks: 0 not at all, then 2 Hz, 1 Hz and half a hertz.
    blink: u2 = 0,
    brightness: u4 = 15,
    /// Which way round its rows and commons are driven (the ROW/INT command), kept as written.
    row_int: u8 = 0,

    clock: ?Clock = null,
    /// Where in the RAM a write is, as it walks up it.
    addr: u4 = 0,
    expect_addr: bool = false,
    /// What has been shown, so that a window knows when to draw it again.
    gen: u32 = 0,

    pub fn useClock(self: *Ht16k33, c: Clock) void {
        self.clock = c;
    }

    /// The word of a digit: the segments it has lit.
    pub fn digit(self: *const Ht16k33, i: usize) u16 {
        return (@as(u16, self.ram[i * 2 + 1]) << 8) | self.ram[i * 2];
    }

    /// Whether anything is lit at all: it is running, on, and not in the dark half of a blink.
    pub fn showing(self: *const Ht16k33) bool {
        if (!self.running or !self.display_on) return false;
        if (self.blink == 0) return true;
        // 2 Hz, 1 Hz, then half a hertz
        const period_ms: u64 = @as(u64, 500) << (self.blink - 1);
        const ms = if (self.clock) |c| c.nowUs() / 1000 else 0;
        return (ms / (period_ms / 2)) % 2 == 0;
    }

    /// Whether the segment `s` of digit `i` is lit.
    pub fn lit(self: *const Ht16k33, i: usize, s: usize) bool {
        return self.showing() and self.digit(i) & (@as(u16, 1) << @intCast(s)) != 0;
    }

    fn command(self: *Ht16k33, b: u8) void {
        switch (b & 0xf0) {
            0x20 => self.running = b & 1 != 0,
            0x80 => {
                self.display_on = b & 1 != 0;
                self.blink = @truncate((b >> 1) & 3);
            },
            0xa0 => self.row_int = b,
            0xe0 => self.brightness = @truncate(b),
            else => {},
        }
        self.gen +%= 1;
    }

    // ---- Drawing ----

    /// How far (x, y) is from the segment's line, in the cell's own sixteenths.
    fn distance(s: Segment, x: f32, y: f32) f32 {
        const dx = s.x1 - s.x0;
        const dy = s.y1 - s.y0;
        const len2 = dx * dx + dy * dy;
        const t = if (len2 == 0) 0 else std.math.clamp(((x - s.x0) * dx + (y - s.y0) * dy) / len2, 0, 1);
        const px = s.x0 + t * dx - x;
        const py = s.y0 + t * dy - y;
        return @sqrt(px * px + py * py);
    }

    /// Draws the display, `width` by `height`, in `out`.
    pub fn render(self: *const Ht16k33, out: []u32) void {
        const level: u32 = 0x60 + @as(u32, self.brightness) * 0x9f / 15;
        const on: u32 = 0xff000000 | (level << 16) | ((level * 0x30 / 0xff) << 8) | (level * 0x20 / 0xff);
        const off: u32 = 0xff181010;
        @memset(out, 0xff0c0808);
        for (0..digits) |d| {
            const ox: f32 = @floatFromInt(4 + d * cell_w);
            for (0..cell_h) |py| for (0..cell_w) |px| {
                // (The cell is 16 sixteenths wide and 32 tall, with room for the point beside it)
                const fx = (@as(f32, @floatFromInt(px)) - 2) * 16 / (cell_w - 10);
                const fy = @as(f32, @floatFromInt(py)) * 32 / (cell_h - 4);
                for (segments, 0..) |s, i| {
                    if (distance(s, fx, fy) > 1.2) continue;
                    const x: usize = @intFromFloat(ox + @as(f32, @floatFromInt(px)));
                    const y = 4 + py;
                    if (x < width and y < height) out[y * width + x] = if (self.lit(d, i)) on else off;
                }
            };
        }
    }

    // ---- I2C: a write is a command, or the RAM address and the bytes to put there ----

    pub fn i2cAcks(self: *Ht16k33, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Ht16k33, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_addr = !is_read;
    }
    pub fn i2cWrite(self: *Ht16k33, byte: u8) ?bool {
        if (self.expect_addr) {
            self.expect_addr = false;
            // Below 0x10 it is the display RAM's address; above, a command of its own
            if (byte < 0x10) {
                self.addr = @truncate(byte);
            } else {
                self.command(byte);
            }
            return true;
        }
        self.ram[self.addr] = byte;
        self.addr +%= 1;
        self.gen +%= 1;
        return true;
    }
    pub fn i2cRead(self: *Ht16k33, last: bool) ?u8 {
        _ = last;
        _ = self;
        // Its key scan, which nothing is wired to
        return 0;
    }
    pub fn i2cStop(self: *Ht16k33) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Ht16k33) i2c_bus.Device {
        return i2c_bus.Device.of(Ht16k33, self);
    }
};

test "an HT16K33 lights the segments its host writes, once it is running" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    var s: Ht16k33 = .{};
    s.useClock(Clock.of(@TypeOf(chip), &chip));
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x70) and !d.acks(0x71));

    // A letter before it is running shows nothing
    d.start(0x70, false);
    for ([_]u8{ 0x00, 0xf7, 0x00 }) |b| _ = d.write(b); // An A, at the first digit
    d.stop();
    try std.testing.expectEqual(@as(u16, 0xf7), s.digit(0));
    try std.testing.expect(!s.lit(0, 0));

    // The example's own setup: the oscillator, the row driving, and the display on
    for ([_]u8{ 0x21, 0xa0, 0x81 }) |b| {
        d.start(0x70, false);
        _ = d.write(b);
        d.stop();
    }
    try std.testing.expect(s.running and s.display_on);
    // An A is its top, both sides above the middle, its lower left and right, and the middle
    try std.testing.expect(s.lit(0, 0) and s.lit(0, 1) and s.lit(0, 6) and s.lit(0, 7));
    try std.testing.expect(!s.lit(0, 3)); // but not the bottom

    // The RAM's address walks on as it is written, a digit every two bytes
    d.start(0x70, false);
    for ([_]u8{ 0x02, 0x00, 0x15 }) |b| _ = d.write(b); // A Y, at the second digit
    d.stop();
    try std.testing.expectEqual(@as(u16, 0x1500), s.digit(1));
    try std.testing.expect(s.lit(1, 8) and s.lit(1, 10) and s.lit(1, 12));

    // Blinking at 1 Hz, it is dark for half of each second
    d.start(0x70, false);
    _ = d.write(0x85);
    d.stop();
    try std.testing.expect(s.showing());
    chip.us = 700_000;
    try std.testing.expect(!s.showing());
    chip.us = 1_200_000;
    try std.testing.expect(s.showing());

    // Drawn, the segments that are lit are brighter than the ones that are not
    var out: [width * height]u32 = undefined;
    chip.us = 0;
    s.render(&out);
    var bright: usize = 0;
    for (out) |p| {
        if (p & 0xff0000 > 0x500000) bright += 1;
    }
    try std.testing.expect(bright > 100);

    // Off, nothing is lit, whatever the RAM holds
    d.start(0x70, false);
    _ = d.write(0x80);
    d.stop();
    try std.testing.expect(!s.lit(0, 0));
    s.render(&out);
    for (out) |p| try std.testing.expect(p & 0xff0000 <= 0x500000);
}
