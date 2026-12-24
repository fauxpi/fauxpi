//! A DVI monitor, as the HSTX drives one: three data lanes and a clock, each a pair of pins, and
//! nothing else. There is no protocol on top of them to speak of — the three lanes carry ten
//! bits for every pixel, one colour each, and between the lines they carry four symbols that
//! stand for nothing but say where a line and a frame begin.
//!
//! So this listens to the lanes bit by bit, finds where the symbols start by waiting for one of
//! those four to come past, and puts the pixels where the syncs say they go.
//!
//! The chip has one HSTX, so there is one monitor's worth of pixels here, kept outside the
//! device itself: a frame is more than a megabyte, and the devices are passed about by value.

const std = @import("std");
const hstx = @import("../rp2/hstx.zig");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// The mode it shows: the one the example for it drives, and the one every monitor takes.
pub const width = 640;
pub const height = 480;

/// The pixels, which are not kept in the device for how many of them there are.
var frame: [height][width]u32 = @splat(@splat(0xff000000));

pub const Dvi = struct {
    /// What each lane has taken, ten bits at a time, and how far through a symbol it is.
    lane: [3]u10 = @splat(0),
    at: u4 = 0,
    /// Whether it has found where the symbols start.
    locked: bool = false,
    /// Where the pixels coming in are going.
    x: u16 = 0,
    y: u16 = 0,
    /// Whether the line and the frame syncs are pulsing (they rest high and pulse low).
    hsync: bool = false,
    vsync: bool = false,
    /// How many frames have come in, and how many pixels of the one being drawn.
    frames: u32 = 0,
    pixels: u32 = 0,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    /// The first of its eight pins: its lanes and clock are the pairs from there, as the board
    /// that breaks them out to a DVI socket has them (lane 0, the clock, lane 2, lane 1).
    data_pin: u6 = 12,

    pub fn wire(self: *Dvi, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
    }

    /// Which pin a lane's positive half is on.
    fn lanePin(self: *const Dvi, n: usize) u6 {
        return self.data_pin +% @as(u6, switch (n) {
            0 => 0,
            1 => 6,
            else => 4,
        });
    }

    /// Takes a bit from each lane. The HSTX shows it the pins once for every bit it sends, since
    /// a lane that sends the same bit twice over moves nothing that could be noticed.
    pub fn pinsPoll(self: *Dvi, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        for (&self.lane, 0..) |*l, n| {
            const bit: u10 = @intFromBool(levels >> self.lanePin(n) & 1 != 0);
            // The symbols come least significant bit first
            l.* = l.* >> 1 | bit << 9;
        }
        if (!self.locked) {
            // A symbol that stands for nothing is a line's edge, and says where symbols start
            for (hstx.control) |c| if (self.lane[0] == c) {
                self.locked = true;
                self.at = 0;
                self.symbols();
                return null;
            };
            return null;
        }
        self.at += 1;
        if (self.at == 10) {
            self.at = 0;
            self.symbols();
        }
        return null;
    }

    /// A symbol has come in on each lane: a pixel, or where a line or frame begins.
    fn symbols(self: *Dvi) void {
        const blue = hstx.untmds(self.lane[0]) orelse {
            self.blanking();
            return;
        };
        const green = hstx.untmds(self.lane[1]) orelse 0;
        const red = hstx.untmds(self.lane[2]) orelse 0;
        if (self.y < height and self.x < width) {
            const v = 0xff000000 | @as(u32, red) << 16 | @as(u32, green) << 8 | blue;
            if (frame[self.y][self.x] != v) self.gen +%= 1;
            frame[self.y][self.x] = v;
        }
        self.x +|= 1;
        self.pixels +|= 1;
    }

    /// Between the lines: lane 0's symbol says whether the line and frame syncs are pulsing.
    fn blanking(self: *Dvi) void {
        const which = for (hstx.control, 0..) |c, i| {
            if (self.lane[0] == c) break i;
        } else return;
        // The two bits it stands for: the line's sync, then the frame's, both resting high
        const h = which & 1 == 0;
        const v = which & 2 == 0;
        // A line's worth of pixels ends where its sync comes round. Which lines between the
        // frames carry no pixels is the monitor's own business, so the ones that did are what
        // it counts: the first line with pixels in it is the top of the picture.
        if (h and !self.hsync) {
            if (self.x > 0) self.y +|= 1;
            self.x = 0;
        }
        // And the frame starts again from the top
        if (v and !self.vsync) {
            self.y = 0;
            self.x = 0;
            self.frames +%= 1;
            self.pixels = 0;
            self.gen +%= 1;
        }
        self.hsync = h;
        self.vsync = v;
    }

    pub fn render(self: *const Dvi, out: []u32) void {
        _ = self;
        for (&frame, 0..) |row, y| @memcpy(out[y * width ..][0..width], &row);
    }

    pub fn pinWatcher(self: *Dvi) pin_watch.Watcher {
        return .of(Dvi, self);
    }

    pub fn powerOn(self: *Dvi) void {
        const pins = self.pins;
        const pin = self.data_pin;
        self.* = .{ .pins = pins, .data_pin = pin };
        frame = @splat(@splat(0xff000000));
        self.gen +%= 1;
    }
};

test "it finds where the symbols start and takes the pixels off the lanes" {
    var d: Dvi = .{};
    var balance: [3]i8 = @splat(0);

    // Puts a symbol on each lane, a bit at a time, as the HSTX would
    const Send = struct {
        fn go(dev: *Dvi, syms: [3]u10) void {
            for (0..10) |i| {
                var levels: u64 = 0;
                for (syms, 0..) |s, n| {
                    if (s >> @intCast(i) & 1 != 0) levels |= @as(u64, 1) << dev.lanePin(n);
                }
                _ = dev.pinsPoll(levels, 0);
            }
        }
    };

    // A line's sync, then the frame's, then a few pixels
    const idle = [3]u10{ hstx.control[3], hstx.control[0], hstx.control[0] };
    var line = idle;
    line[0] = hstx.control[2];
    var frame_start = idle;
    frame_start[0] = hstx.control[0];
    for (0..3) |_| Send.go(&d, idle);
    Send.go(&d, frame_start);
    Send.go(&d, line);
    Send.go(&d, idle);
    try std.testing.expect(d.locked);

    for (0..4) |i| {
        const v: u8 = @intCast(i * 0x11);
        Send.go(&d, .{ hstx.tmds(v, &balance[0]), hstx.tmds(0x40, &balance[1]), hstx.tmds(0x80, &balance[2]) });
    }
    try std.testing.expectEqual(@as(u32, 4), d.pixels);
    try std.testing.expectEqual(@as(u32, 0xff804000), frame[0][0]);
    try std.testing.expectEqual(@as(u32, 0xff804022), frame[0][2]);
}
