//! A Sitronix ST7789 colour LCD, 240 × 240, as the firmware bit-bangs it: a clock and a data
//! pin, with a chip select and a pin that says whether a byte is a command or what follows one.
//! The same controller is behind most of the small round and square IPS panels.
//!
//! Only what it takes to put a picture up is modelled: the address window, writes into its RAM,
//! and whether the screen is on. Its gamma, porches, tearing line and partial modes are kept but
//! do nothing.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

pub const width = 240;
pub const height = 240;

const Cmd = struct {
    const swreset = 0x01;
    const sleep_in = 0x10;
    const sleep_out = 0x11;
    const inv_off = 0x20;
    const inv_on = 0x21;
    const display_off = 0x28;
    const display_on = 0x29;
    const caset = 0x2a;
    const raset = 0x2b;
    const ramwr = 0x2c;
    const madctl = 0x36;
    const colmod = 0x3a;
};

pub const St7789 = struct {
    /// What is in its RAM, as it was written: a 16-bit colour for each pixel.
    fb: [width * height]u16 = @splat(0),
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    /// The byte being clocked in, and how much of it there is.
    shift: u8 = 0,
    bits: u4 = 0,
    /// The command the bytes coming in belong to, and the ones taken so far.
    cmd: u8 = 0,
    args: [4]u8 = @splat(0),
    arg_count: usize = 0,
    /// The high byte of a pixel, waiting for the low one.
    pixel_hi: ?u8 = null,

    /// The window writes go into, and where in it the next pixel goes.
    x0: u16 = 0,
    x1: u16 = width - 1,
    y0: u16 = 0,
    y1: u16 = height - 1,
    x: u16 = 0,
    y: u16 = 0,

    on: bool = false,
    sleeping: bool = true,
    /// Whether its colours are inverted. These panels are wired so that inversion on is what
    /// shows true colour, which is why every driver for them turns it on, so that is how it is
    /// taken here: on, the picture is as it was written.
    inverted: bool = false,
    madctl: u8 = 0,
    colmod: u8 = 0x55,

    /// The levels its pins were at when it last looked.
    clk_high: bool = false,
    selected: bool = false,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 0,
    clk_pin: u6 = 1,
    cs_pin: u6 = 2,
    dc_pin: u6 = 3,

    pub fn wire(self: *St7789, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.clk_pin = lines.clk;
        self.cs_pin = lines.cs;
        self.dc_pin = lines.dc;
    }

    /// Clocks a bit in on each rise of the clock, while it is selected.
    pub fn pinsPoll(self: *St7789, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        // Letting go of its chip select lines its shift register up again, so that whatever was
        // on the pins while it was not listening leaves nothing behind
        const selected = levels >> self.cs_pin & 1 == 0;
        defer self.selected = selected;
        if (!selected) {
            if (self.selected) {
                self.shift = 0;
                self.bits = 0;
            }
            self.clk_high = levels >> self.clk_pin & 1 != 0;
            return null;
        }
        const clk = levels >> self.clk_pin & 1 != 0;
        defer self.clk_high = clk;
        if (!clk or self.clk_high) return null;
        self.shift = self.shift << 1 | @intFromBool(levels >> self.data_pin & 1 != 0);
        self.bits += 1;
        if (self.bits < 8) return null;
        self.bits = 0;
        const byte = self.shift;
        if (levels >> self.dc_pin & 1 != 0) self.argument(byte) else self.command(byte);
        return null;
    }

    /// Takes a command byte.
    fn command(self: *St7789, byte: u8) void {
        self.cmd = byte;
        self.arg_count = 0;
        self.pixel_hi = null;
        switch (byte) {
            Cmd.swreset => self.reset(),
            Cmd.sleep_in => self.sleeping = true,
            Cmd.sleep_out => self.sleeping = false,
            Cmd.inv_off => self.inverted = true,
            Cmd.inv_on => self.inverted = false,
            Cmd.display_off => self.on = false,
            Cmd.display_on => self.on = true,
            // Writes start at the top left of the window
            Cmd.ramwr => {
                self.x = self.x0;
                self.y = self.y0;
            },
            else => {},
        }
    }

    /// Takes a byte that belongs to the command before it.
    fn argument(self: *St7789, byte: u8) void {
        switch (self.cmd) {
            Cmd.ramwr => {
                if (self.pixel_hi) |hi| {
                    self.pixel_hi = null;
                    self.put(@as(u16, hi) << 8 | byte);
                } else self.pixel_hi = byte;
            },
            Cmd.caset, Cmd.raset => {
                if (self.arg_count < self.args.len) self.args[self.arg_count] = byte;
                self.arg_count += 1;
                if (self.arg_count != 4) return;
                const a = @as(u16, self.args[0]) << 8 | self.args[1];
                const b = @as(u16, self.args[2]) << 8 | self.args[3];
                if (self.cmd == Cmd.caset) {
                    self.x0 = a;
                    self.x1 = b;
                } else {
                    self.y0 = a;
                    self.y1 = b;
                }
            },
            Cmd.madctl => self.madctl = byte,
            Cmd.colmod => self.colmod = byte,
            else => {},
        }
    }

    /// Puts a colour where the window has got to, and moves along it.
    fn put(self: *St7789, colour: u16) void {
        if (self.x < width and self.y < height) {
            const i = @as(usize, self.y) * width + self.x;
            if (self.fb[i] != colour) self.gen +%= 1;
            self.fb[i] = colour;
        }
        if (self.x >= self.x1) {
            self.x = self.x0;
            self.y = if (self.y >= self.y1) self.y0 else self.y + 1;
        } else self.x += 1;
    }

    /// How many of its pixels are not black.
    pub fn litCount(self: *const St7789) usize {
        var n: usize = 0;
        for (self.fb) |c| {
            if (c != 0) n += 1;
        }
        return n;
    }

    pub fn render(self: *const St7789, out: []u32) void {
        for (self.fb, 0..) |c, i| {
            if (!self.on or self.sleeping) {
                out[i] = 0xff000000;
                continue;
            }
            const v = if (self.inverted) ~c else c;
            // Five bits of red and blue and six of green, each spread over the whole byte
            const r: u32 = (v >> 11 & 0x1f) * 255 / 31;
            const g: u32 = (v >> 5 & 0x3f) * 255 / 63;
            const b: u32 = (v & 0x1f) * 255 / 31;
            out[i] = 0xff000000 | r << 16 | g << 8 | b;
        }
    }

    fn reset(self: *St7789) void {
        self.fb = @splat(0);
        self.x0 = 0;
        self.x1 = width - 1;
        self.y0 = 0;
        self.y1 = height - 1;
        self.x = 0;
        self.y = 0;
        self.on = false;
        self.sleeping = true;
        self.inverted = false;
        self.gen +%= 1;
    }

    pub fn pinWatcher(self: *St7789) pin_watch.Watcher {
        return .of(St7789, self);
    }

    pub fn powerOn(self: *St7789) void {
        self.reset();
        self.shift = 0;
        self.bits = 0;
        self.cmd = 0;
        self.arg_count = 0;
        self.pixel_hi = null;
    }
};

test "an ST7789 takes a window and the pixels written into it, bit by clocked bit" {
    var s: St7789 = .{};
    s.data_pin = 0;
    s.clk_pin = 1;
    s.cs_pin = 2;
    s.dc_pin = 3;
    const send = struct {
        fn f(d: *St7789, dc: bool, byte: u8) void {
            var bit: u4 = 8;
            while (bit > 0) {
                bit -= 1;
                const data: u64 = @as(u64, (byte >> @intCast(bit)) & 1) | (if (dc) @as(u64, 1) << 3 else 0);
                _ = d.pinsPoll(data, 0);
                _ = d.pinsPoll(data | 1 << 1, 0);
            }
        }
    }.f;
    // Awake, inverted as these panels want, and on
    for ([_]u8{ Cmd.sleep_out, Cmd.inv_on, Cmd.display_on }) |c| send(&s, false, c);
    // A window of two pixels across the top left, then two colours into it
    send(&s, false, Cmd.caset);
    for ([_]u8{ 0, 0, 0, 1 }) |b| send(&s, true, b);
    send(&s, false, Cmd.raset);
    for ([_]u8{ 0, 0, 0, 0 }) |b| send(&s, true, b);
    send(&s, false, Cmd.ramwr);
    for ([_]u8{ 0xf8, 0x00, 0x00, 0x1f }) |b| send(&s, true, b);
    try std.testing.expectEqual(@as(u16, 0xf800), s.fb[0]);
    try std.testing.expectEqual(@as(u16, 0x001f), s.fb[1]);
    try std.testing.expect(s.on and !s.sleeping and !s.inverted);
    // Red, then blue
    var out: [width * height]u32 = undefined;
    s.render(&out);
    try std.testing.expectEqual(@as(u32, 0xffff0000), out[0]);
    try std.testing.expectEqual(@as(u32, 0xff0000ff), out[1]);
    // Nothing is clocked in while it is not selected
    const was = s.fb[2];
    _ = s.pinsPoll(1 << 2, 0);
    _ = s.pinsPoll(1 << 2 | 1 << 1, 0);
    try std.testing.expectEqual(was, s.fb[2]);
}
