//! A Solomon SSD1306 or SSD1309 driving a 128 x 64 monochrome OLED panel. The two take the same
//! commands; the modules they come on differ in how the host talks to them, so this one takes
//! either an I2C bus (at 0x3C, or 0x3D with its SA0 pin high) or an SPI bus with a D/C pin.
//!
//! Over I2C, a write's bytes each follow a control byte: its D/C# bit says whether they are
//! commands or display data, its Co bit whether only the one byte does (and then another control
//! byte comes). Over SPI the D/C pin says which the bytes are.
//! Display data goes into its 128 x 8 page RAM (a byte a column of 8 pixels, LSB at the top) at
//! the address its addressing mode moves on through. Its scrolling is not modelled.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const spi_bus = @import("spi_bus.zig");
const pin_lines = @import("pin_lines.zig");

pub const width = 128;
pub const height = 64;
const pages = height / 8;

/// Which of them it is: the same commands, a different panel behind them.
pub const Variant = enum { ssd1306, ssd1309 };

pub const Ssd13xx = struct {
    variant: Variant = .ssd1306,
    i2c_addr: u7 = 0x3c,
    /// The SPI pins, where it is on an SPI bus rather than I2C, and its D/C pin.
    pins: ?spi_bus.Pins = null,
    dc: u6 = 0,

    ram: [pages][width]u8 = @splat(@splat(0)),
    on: bool = false,
    contrast: u8 = 0x7f,
    inverse: bool = false,
    /// Every pixel on, whatever the RAM has (A5).
    all_on: bool = false,
    /// Column 127 is the panel's first segment (A1).
    seg_remap: bool = false,
    /// It scans its rows from the last (C8).
    com_flip: bool = false,
    /// The RAM row shown at the top.
    start_line: u6 = 0,
    /// Rows it drives (its multiplex ratio), from the top.
    mux: u7 = 64,
    offset: u6 = 0,

    mode: enum { horizontal, vertical, page } = .page,
    col: u7 = 0,
    page: u3 = 0,
    col_start: u7 = 0,
    col_end: u7 = width - 1,
    page_start: u3 = 0,
    page_end: u3 = pages - 1,

    /// Changes when what it shows does.
    gen: u32 = 0,

    // A write under way: whether the next byte is a control byte, the current one's D/C# bit,
    // and a command's argument bytes still to come
    expect_control: bool = true,
    continuation: bool = false,
    data: bool = false,
    cmd: u8 = 0,
    args: [6]u8 = undefined,
    args_needed: u8 = 0,
    args_got: u8 = 0,

    fn command(self: *Ssd13xx, b: u8) void {
        if (self.args_needed > self.args_got) {
            self.args[self.args_got] = b;
            self.args_got += 1;
            if (self.args_got == self.args_needed) self.run(self.cmd, self.args[0..self.args_got]);
            return;
        }
        self.cmd = b;
        self.args_got = 0;
        self.args_needed = switch (b) {
            0x20, 0x81, 0x8d, 0xa8, 0xd3, 0xd5, 0xd8, 0xd9, 0xda, 0xdb => 1,
            0x21, 0x22, 0xa3 => 2,
            0x29, 0x2a => 5,
            0x26, 0x27 => 6,
            else => 0,
        };
        if (self.args_needed == 0) self.run(b, &.{});
    }

    fn run(self: *Ssd13xx, cmd: u8, args: []const u8) void {
        switch (cmd) {
            0x00...0x0f => self.col = (self.col & 0x70) | @as(u7, @truncate(cmd)),
            0x10...0x17 => self.col = (self.col & 0x0f) | (@as(u7, @truncate(cmd & 7)) << 4),
            0x20 => self.mode = switch (args[0] & 3) {
                0 => .horizontal,
                1 => .vertical,
                else => .page,
            },
            0x21 => {
                self.col_start = @truncate(args[0]);
                self.col_end = @truncate(args[1]);
                self.col = self.col_start;
            },
            0x22 => {
                self.page_start = @truncate(args[0]);
                self.page_end = @truncate(args[1]);
                self.page = self.page_start;
            },
            0x40...0x7f => self.start_line = @truncate(cmd),
            0x81 => self.contrast = args[0],
            0xa0, 0xa1 => self.seg_remap = cmd == 0xa1,
            0xa4, 0xa5 => self.all_on = cmd == 0xa5,
            0xa6, 0xa7 => self.inverse = cmd == 0xa7,
            0xa8 => self.mux = @max(16, @as(u7, @truncate(args[0] & 0x3f)) + 1),
            0xae, 0xaf => self.on = cmd == 0xaf,
            0xb0...0xb7 => self.page = @truncate(cmd),
            0xc0, 0xc8 => self.com_flip = cmd == 0xc8,
            0xd3 => self.offset = @truncate(args[0]),
            else => {},
        }
        self.gen +%= 1;
    }

    fn writeData(self: *Ssd13xx, b: u8) void {
        self.ram[self.page][self.col] = b;
        self.gen +%= 1;
        switch (self.mode) {
            .page => self.col +%= 1,
            .horizontal => if (self.col >= self.col_end) {
                self.col = self.col_start;
                self.page = if (self.page >= self.page_end) self.page_start else self.page + 1;
            } else {
                self.col += 1;
            },
            .vertical => if (self.page >= self.page_end) {
                self.page = self.page_start;
                self.col = if (self.col >= self.col_end) self.col_start else self.col + 1;
            } else {
                self.page += 1;
            },
        }
    }

    /// Whether the panel's pixel at `x`, `y` (from its top left, as the module is held) is lit.
    pub fn lit(self: *const Ssd13xx, x: usize, y: usize) bool {
        if (!self.on) return false;
        // (The panel's rows past what it drives stay dark)
        const com: usize = if (self.com_flip) y else height - 1 - y;
        if (com >= self.mux) return false;
        if (self.all_on) return true;
        const row = (com + self.start_line + self.offset) % height;
        const col = if (self.seg_remap) x else width - 1 - x;
        const on = self.ram[row / 8][col] >> @intCast(row % 8) & 1 != 0;
        return on != self.inverse;
    }

    /// Draws the panel, `width` by `height`, in `out`.
    pub fn render(self: *const Ssd13xx, out: []u32) void {
        // (Brighter with more contrast)
        const level: u32 = 0xa0 + @as(u32, self.contrast) * 0x5f / 0xff;
        const lit_color: u32 = 0xff000000 | (level * 0xd0 / 0xff) << 16 | (level * 0xe8 / 0xff) << 8 | level;
        for (0..height) |y| for (0..width) |x| {
            out[y * width + x] = if (self.lit(x, y)) lit_color else 0xff080a0c;
        };
    }

    // ---- I2C: a write is control bytes and what follows each; a read reads its status ----

    pub fn i2cAcks(self: *Ssd13xx, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Ssd13xx, addr: u7, is_read: bool) void {
        _ = addr;
        _ = is_read;
        self.expect_control = true;
    }
    pub fn i2cWrite(self: *Ssd13xx, byte: u8) ?bool {
        if (self.expect_control) {
            self.continuation = byte & 0x80 != 0;
            self.data = byte & 0x40 != 0;
            self.expect_control = false;
            return true;
        }
        if (self.data) self.writeData(byte) else self.command(byte);
        // (Co set: a control byte comes next)
        if (self.continuation) self.expect_control = true;
        return true;
    }
    pub fn i2cRead(self: *Ssd13xx, last: bool) ?u8 {
        _ = last;
        // (Its status: bit 6, the display off)
        return if (self.on) 0 else 0x40;
    }
    pub fn i2cStop(self: *Ssd13xx) void {
        self.expect_control = true;
    }

    pub fn i2cDevice(self: *Ssd13xx) i2c_bus.Device {
        return i2c_bus.Device.of(Ssd13xx, self);
    }

    // ---- SPI: the same commands and data, with the D/C pin saying which a byte is ----

    /// Wires it to `pins`, with its D/C pin on GPIO `dc`. It has no BUSY pin.
    pub fn wire(self: *Ssd13xx, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        const dc = lines.dc;
        self.pins = pins;
        self.dc = dc;
    }

    pub fn spiSelect(self: *Ssd13xx, selected: bool) void {
        _ = self;
        _ = selected;
    }

    pub fn spiTransfer(self: *Ssd13xx, out: u16, bits: u5) u16 {
        _ = bits;
        const byte: u8 = @truncate(out);
        // High for display data, low for a command
        if (if (self.pins) |p| p.level(self.dc) else true) self.writeData(byte) else self.command(byte);
        return 0;
    }

    pub fn spiDevice(self: *Ssd13xx) spi_bus.Device {
        return spi_bus.Device.of(Ssd13xx, self);
    }
};

test "an SSD1306 shows what is written to its RAM, as its commands set it up" {
    var s = Ssd13xx{};
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x3c) and !d.acks(0x3d));
    // As Linux's and the Pico examples' drivers set it up: on, the segments and rows flipped (so
    // the RAM's first column and row are at the top left), horizontal addressing
    d.start(0x3c, false);
    for ([_]u8{ 0x00, 0xae, 0x20, 0x00, 0xa1, 0xc8, 0x21, 0, 127, 0x22, 0, 7, 0xaf }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(s.on);
    // Data: a column of 8 pixels a byte, then the next column
    d.start(0x3c, false);
    for ([_]u8{ 0x40, 0x01, 0x80 }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(s.lit(0, 0) and !s.lit(0, 1) and s.lit(1, 7) and !s.lit(2, 0));
    // A control byte with Co set, before each command
    d.start(0x3c, false);
    for ([_]u8{ 0x80, 0xa7 }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(!s.lit(0, 0) and s.lit(0, 1));
    // Not flipped, the RAM's first column and row are at the bottom right
    d.start(0x3c, false);
    for ([_]u8{ 0x00, 0xa6, 0xa0, 0xc0 }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(s.lit(width - 1, height - 1) and !s.lit(0, 0));
    // Off, nothing is lit
    d.start(0x3c, false);
    for ([_]u8{ 0x00, 0xae }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(!s.lit(width - 1, height - 1));
}

test "an SSD1309 takes the same commands over SPI, told apart by its D/C pin" {
    var pins = struct {
        dc: bool = false,

        pub fn devicePinLevel(self: *@This(), pin: u6) bool {
            return pin == 8 and self.dc;
        }
        pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
            _ = self;
            _ = pin;
            _ = l;
        }
    }{};
    var s = Ssd13xx{ .variant = .ssd1309 };
    s.wire(spi_bus.Pins.of(@TypeOf(pins), &pins), .{ .dc = 8 });
    const d = s.spiDevice();

    // Commands, with D/C low: on, and the page and column to write at
    d.select(true);
    for ([_]u8{ 0xaf, 0xa1, 0xc8, 0xb0, 0x01, 0x10 }) |b| _ = d.transfer(b, 8);
    try std.testing.expect(s.on);

    // Display data, with D/C high
    pins.dc = true;
    _ = d.transfer(0x81, 8);
    d.select(false);
    try std.testing.expect(s.lit(1, 0) and !s.lit(1, 1) and s.lit(1, 7) and !s.lit(0, 0));
}
