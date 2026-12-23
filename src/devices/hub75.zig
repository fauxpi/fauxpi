//! A HUB75 LED matrix panel, 128 × 64, as the firmware shifts it out: six colour pins (a red, a
//! green and a blue for each of the panel's two halves), five that pick which pair of rows is
//! lit, a clock, a latch, and an output enable that is low while the row is on.
//!
//! A panel like this has no memory and no brightness of its own: each LED is simply on or off,
//! and a shade comes from how long it is on for. The firmware sends the same row eight times
//! over, a bit-plane at a time, and lights it for twice as long on each pass, so what this
//! device does is add up how long each LED was lit over a frame and take the colour from that.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

pub const width = 128;
pub const height = 64;
/// How many rows the five address pins pick: each lights one row in each half of the panel.
const rows = height / 2;

/// How long a lit LED is measured in: hundreds of nanoseconds, which keeps a frame's worth of
/// them well inside the counters below.
const tick_ns = 100;

pub const Hub75 = struct {
    /// How long each LED has been lit for in the frame being drawn, and the colours that came
    /// out of the frame before it.
    lit: [height][width][3]u16 = @splat(@splat(@splat(0))),
    shown: [height][width][3]u8 = @splat(@splat(@splat(0))),
    /// How long the row being drawn has been lit for in all, which is what its LEDs' times are
    /// a fraction of.
    row_total: u32 = 0,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    /// The panel's shift register, which every column's bits move along on each tick of the
    /// clock, with `head` where the next one goes in. The firmware clocks a pixel of its own in
    /// before each row and another after it, so a row is only lined up once all of it is in.
    shift: [width]u6 = @splat(0),
    head: usize = 0,
    /// The column data as the latch took it, which is what the row is lit from.
    latched: [width]u6 = @splat(0),
    /// The pair of rows being lit, and whether anything has been latched into it yet.
    row: u5 = 0,
    latched_row: ?u5 = null,

    /// The levels its pins were at when it last looked, and when the output enable went down.
    clk_high: bool = false,
    latch_high: bool = false,
    oe_low: bool = false,
    oe_fell_ns: u64 = 0,

    pins: ?spi_bus.Pins = null,
    /// The first of its six colour pins, the first of its five row pins, its clock, and its
    /// latch — with its output enable on the pin after the latch, as the panel's connector and
    /// the program that drives it both have them.
    data_pin: u6 = 0,
    row_pin: u6 = 6,
    clk_pin: u6 = 11,
    latch_pin: u6 = 12,

    pub fn wire(self: *Hub75, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.row_pin = lines.a;
        self.clk_pin = lines.clk;
        self.latch_pin = lines.b;
    }

    fn oePin(self: *const Hub75) u6 {
        return self.latch_pin +% 1;
    }

    /// Takes a column on each tick of the clock, a row on each latch, and how long the row was
    /// lit for from the output enable.
    pub fn pinsPoll(self: *Hub75, levels: u64, now_ns: u64) ?u64 {
        const clk = levels >> self.clk_pin & 1 != 0;
        const latch = levels >> self.latch_pin & 1 != 0;
        const oe_low = levels >> self.oePin() & 1 == 0;
        defer {
            self.clk_high = clk;
            self.latch_high = latch;
            self.oe_low = oe_low;
        }
        if (clk and !self.clk_high) {
            self.shift[self.head] = @truncate(levels >> self.data_pin);
            self.head = (self.head + 1) % width;
        }
        if (latch and !self.latch_high) self.latchRow(@truncate(levels >> self.row_pin));
        if (oe_low and !self.oe_low) self.oe_fell_ns = now_ns;
        if (!oe_low and self.oe_low) self.light((now_ns - self.oe_fell_ns) / tick_ns);
        return null;
    }

    /// The row the five address pins pick takes what has been clocked in.
    fn latchRow(self: *Hub75, row: u5) void {
        // A row of its own: whatever the one before it added up to is what it shows
        if (self.latched_row != null and self.latched_row.? != row) self.finish(self.latched_row.?);
        if (self.latched_row == null or self.latched_row.? != row) {
            self.lit[row] = @splat(@splat(0));
            self.lit[@as(usize, row) + rows] = @splat(@splat(0));
            self.row_total = 0;
        }
        self.latched_row = row;
        self.row = row;
        // The bits clocked in longest ago have moved the furthest along the panel
        for (0..width) |x| self.latched[x] = self.shift[(self.head + x) % width];
    }

    /// The row was lit for `ticks`: every LED of it that was on was on for that long.
    fn light(self: *Hub75, ticks: u64) void {
        const row = self.latched_row orelse return;
        const t: u16 = @intCast(@min(ticks, std.math.maxInt(u16)));
        self.row_total += t;
        for (self.latched, 0..) |bits, x| {
            // The panel's top half is on the first three colour pins and its bottom half on the
            // next three
            for (0..3) |c| {
                if (bits >> @intCast(c) & 1 != 0) self.lit[row][x][c] +|= t;
                if (bits >> @intCast(3 + c) & 1 != 0) self.lit[@as(usize, row) + rows][x][c] +|= t;
            }
        }
    }

    /// Turns how long each of a row's LEDs was lit for into the colour it looked.
    fn finish(self: *Hub75, row: u5) void {
        if (self.row_total == 0) return;
        for ([2]usize{ row, @as(usize, row) + rows }) |y| {
            for (0..width) |x| {
                for (0..3) |c| {
                    // (Rounded, since how long each plane lit the row for is only measured to
                    // the nearest tick)
                    const lit = @as(u32, self.lit[y][x][c]) * 255 + self.row_total / 2;
                    const v: u8 = @intCast(@min(255, lit / self.row_total));
                    if (self.shown[y][x][c] != v) self.gen +%= 1;
                    self.shown[y][x][c] = v;
                }
            }
        }
    }

    /// How many of its LEDs are lit at all.
    pub fn litCount(self: *const Hub75) usize {
        var n: usize = 0;
        for (self.shown) |r| for (r) |c| {
            if (c[0] != 0 or c[1] != 0 or c[2] != 0) n += 1;
        };
        return n;
    }

    pub fn render(self: *const Hub75, out: []u32) void {
        for (self.shown, 0..) |r, y| for (r, 0..) |c, x| {
            out[y * width + x] = 0xff000000 | @as(u32, c[0]) << 16 | @as(u32, c[1]) << 8 | c[2];
        };
    }

    pub fn pinWatcher(self: *Hub75) pin_watch.Watcher {
        return .of(Hub75, self);
    }

    pub fn powerOn(self: *Hub75) void {
        self.lit = @splat(@splat(@splat(0)));
        self.shown = @splat(@splat(@splat(0)));
        self.shift = @splat(0);
        self.latched = @splat(0);
        self.head = 0;
        self.latched_row = null;
        self.row_total = 0;
        self.gen +%= 1;
    }
};

test "a HUB75 panel takes its colour from how long each bit-plane lights a row for" {
    var p: Hub75 = .{};
    // Red on the top half and blue on the bottom, in the first column of row 3
    const clk: u64 = 1 << 11;
    const latch: u64 = 1 << 12;
    const oe: u64 = 1 << 13;
    const row: u64 = 3 << 6;
    const colour: u64 = 1 | 1 << 5;
    var now: u64 = 0;
    // Two passes over the same row: the first with the pixel lit, the second without, so it
    // comes out at half of what it could be
    for ([2]u64{ colour, 0 }) |bits| {
        for (0..width) |x| {
            const d: u64 = if (x == 0) bits else 0;
            _ = p.pinsPoll(d | oe, now);
            _ = p.pinsPoll(d | clk | oe, now);
            now += 100;
        }
        _ = p.pinsPoll(row | latch | oe, now);
        _ = p.pinsPoll(row | oe, now);
        // Lit for 100 µs
        _ = p.pinsPoll(row, now);
        now += 100_000;
        _ = p.pinsPoll(row | oe, now);
    }
    // Still being drawn: it shows once a row of its own comes along
    _ = p.pinsPoll(4 << 6 | latch, now);
    try std.testing.expectEqual(@as(u8, 128), p.shown[3][0][0]);
    try std.testing.expectEqual(@as(u8, 0), p.shown[3][0][2]);
    try std.testing.expectEqual(@as(u8, 128), p.shown[3 + rows][0][2]);
    try std.testing.expectEqual(@as(usize, 2), p.litCount());
}
