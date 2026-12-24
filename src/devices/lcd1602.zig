//! A 16 x 2 character LCD: an HD44780 (or a compatible) behind a PCF8574 I2C backpack (at 0x27,
//! or 0x3F with a PCF8574A), as the common modules are.
//!
//! The PCF8574's outputs are the LCD's RS (P0), RW (P1) and E (P2) lines, its backlight (P3), and
//! its data lines D4 to D7 (P4 to P7): the LCD takes what is on them as E falls, in 4-bit mode
//! a byte as two halves, the high first. It starts in 8-bit mode (with D0 to D3 low), as the
//! usual initialisation (three 8-bit function sets, then a 4-bit one) expects.
//! The same display is sold behind a serial backpack instead, which takes a byte stream on a
//! UART: a byte is a character to show, unless 0xfe came before it, in which case it is one of
//! the backpack's own commands (with its arguments after it), which the backpack turns into the
//! LCD's.
//!
//! Its characters are its ROM's (the A00 one's ASCII, ¥ for \, the arrows, and °) or the eight it
//! has in its CGRAM.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const uart_bus = @import("uart_bus.zig");

pub const cols = 16;
pub const rows = 2;

/// The picture: each dot `dot` pixels and a pixel apart, the characters a dot apart, in a
/// margin of `margin` dots.
const dot = 3;
const pitch = dot + 1;
const margin = 3;
pub const width = (cols * 6 - 1 + 2 * margin) * pitch;
pub const height = (rows * 9 - 1 + 2 * margin) * pitch;

pub const Lcd1602 = struct {
    i2c_addr: u7 = 0x27,
    /// What the PCF8574 drives its pins to.
    port: u8 = 0xff,

    eight_bit: bool = true,
    /// In 4-bit mode, the first half of a byte, until the second comes.
    high: ?u4 = null,

    ddram: [0x80]u8 = @splat(' '),
    cgram: [64]u8 = @splat(0),
    addr: u7 = 0,
    /// Data goes into the CGRAM (since an address in it was set), not the DDRAM.
    to_cgram: bool = false,
    increment: bool = true,
    /// The display moves with each character written (an entry mode's S).
    shift_display: bool = false,
    /// How far the display has moved left.
    shift: u6 = 0,
    two_lines: bool = false,
    display_on: bool = false,
    cursor: bool = false,
    blink: bool = false,

    /// Changes when what it shows does.
    gen: u32 = 0,

    /// The serial backpack's end of it: the command 0xfe began, if one did, and the arguments it
    /// is still waiting for. Its brightness and contrast are kept but change nothing, as the
    /// panel's lighting is not modelled that finely.
    command: ?u8 = null,
    args: [cols * rows]u8 = @splat(0),
    args_got: u8 = 0,
    args_want: u8 = 0,
    brightness: u8 = 0xff,
    contrast: u8 = 0x80,

    fn latch(self: *Lcd1602, pins: u8) void {
        const nibble: u4 = @truncate(pins >> 4);
        const rs = pins & 1 != 0;
        // (Reading its busy flag and address: it is never busy)
        if (pins & 2 != 0) return;
        if (self.eight_bit) {
            self.high = null;
            return self.byte(@as(u8, nibble) << 4, rs);
        }
        if (self.high) |h| {
            self.high = null;
            self.byte(@as(u8, h) << 4 | nibble, rs);
        } else self.high = nibble;
    }

    fn byte(self: *Lcd1602, b: u8, rs: bool) void {
        self.gen +%= 1;
        if (rs) return self.writeData(b);
        if (b & 0x80 != 0) {
            self.addr = @truncate(b);
            self.to_cgram = false;
        } else if (b & 0x40 != 0) {
            self.addr = @truncate(b & 0x3f);
            self.to_cgram = true;
        } else if (b & 0x20 != 0) {
            self.eight_bit = b & 0x10 != 0;
            self.two_lines = b & 0x08 != 0;
        } else if (b & 0x10 != 0) {
            const right = b & 0x04 != 0;
            if (b & 0x08 != 0) {
                self.shift = if (right) (self.shift + 39) % 40 else (self.shift + 1) % 40;
            } else self.moveAddr(right);
        } else if (b & 0x08 != 0) {
            self.display_on = b & 0x04 != 0;
            self.cursor = b & 0x02 != 0;
            self.blink = b & 0x01 != 0;
        } else if (b & 0x04 != 0) {
            self.increment = b & 0x02 != 0;
            self.shift_display = b & 0x01 != 0;
        } else if (b & 0x02 != 0) {
            self.addr = 0;
            self.to_cgram = false;
            self.shift = 0;
        } else if (b & 0x01 != 0) {
            self.ddram = @splat(' ');
            self.addr = 0;
            self.to_cgram = false;
            self.shift = 0;
            self.increment = true;
        }
    }

    fn writeData(self: *Lcd1602, b: u8) void {
        if (self.to_cgram) {
            self.cgram[self.addr & 0x3f] = b;
            self.addr = (self.addr & 0x40) | ((if (self.increment) self.addr +% 1 else self.addr -% 1) & 0x3f);
            return;
        }
        self.ddram[self.addr] = b;
        self.moveAddr(self.increment);
        if (self.shift_display) self.shift = if (self.increment) (self.shift + 1) % 40 else (self.shift + 39) % 40;
    }

    /// The DDRAM address on (or back) one: each line's 40 characters, the second's from 0x40.
    fn moveAddr(self: *Lcd1602, forward: bool) void {
        if (!self.two_lines) {
            self.addr = if (forward) (if (self.addr >= 79) 0 else self.addr + 1) else (if (self.addr == 0) 79 else self.addr - 1);
            return;
        }
        const line: u7 = self.addr & 0x40;
        const col: u7 = self.addr & 0x3f;
        if (forward) {
            self.addr = if (col < 39) line | (col + 1) else (line ^ 0x40);
        } else {
            self.addr = if (col > 0) line | (col - 1) else ((line ^ 0x40) | 39);
        }
    }

    /// The character at column `col` of row `row` of the display.
    pub fn charAt(self: *const Lcd1602, row: usize, col: usize) u8 {
        const i = (col + self.shift) % 40;
        if (!self.two_lines) return if (row == 0) self.ddram[i] else ' ';
        return self.ddram[row * 0x40 + i];
    }

    /// Whether dot `x` (of 5), `y` (of 8) of character `c` is dark.
    fn dotOf(self: *const Lcd1602, c: u8, x: usize, y: usize) bool {
        if (c < 0x10) return self.cgram[@as(usize, c & 7) * 8 + y] >> @intCast(4 - x) & 1 != 0;
        if (y == 7) return false;
        const cols5 = font(c) orelse return false;
        return cols5[x] >> @intCast(y) & 1 != 0;
    }

    /// Draws the display, `width` by `height`, in `out`.
    pub fn render(self: *const Lcd1602, out: []u32) void {
        // (Yellow-green; dimmer with its backlight off)
        const lit = self.port & 0x08 != 0;
        const bg: u32 = if (lit) 0xff9ec53a else 0xff4f5f24;
        const off_dot: u32 = if (lit) 0xff93b936 else 0xff4a5922;
        const on_dot: u32 = if (lit) 0xff1f3110 else 0xff1a240c;
        @memset(out, bg);
        const cursor_at: ?usize = if (self.to_cgram or !self.display_on) null else blk: {
            const line: usize = if (self.two_lines and self.addr & 0x40 != 0) 1 else 0;
            const col = ((self.addr & 0x3f) + 40 - @as(usize, self.shift)) % 40;
            break :blk if (col < cols) line * cols + col else null;
        };
        for (0..rows) |row| for (0..cols) |col| {
            const c = self.charAt(row, col);
            const here = cursor_at != null and cursor_at.? == row * cols + col;
            for (0..8) |y| for (0..5) |x| {
                const dark = self.display_on and (self.dotOf(c, x, y) or (here and self.blink) or (here and self.cursor and y == 7));
                const px = (margin + col * 6 + x) * pitch;
                const py = (margin + row * 9 + y) * pitch;
                for (0..dot) |dy| @memset(out[(py + dy) * width + px ..][0..dot], if (dark) on_dot else off_dot);
            };
        };
    }

    // ---- A serial backpack: a byte stream, 0xfe before each of its own commands ----

    /// How many arguments the backpack's command `cmd` takes.
    fn commandArgs(cmd: u8) u8 {
        return switch (cmd) {
            0x40 => cols * rows, // The splash screen, a character for each of its own
            0x47, 0xd1 => 2, // Where to put the cursor; how big the display is
            0x42, 0x50, 0x99 => 1, // On (for so many minutes); the contrast; the brightness
            0xd0 => 3, // The backlight's colour, on the ones that have one
            else => 0,
        };
    }

    /// Tells the LCD what is on and what the cursor looks like, as its display control does.
    fn showControl(self: *Lcd1602) void {
        self.byte(0x08 | @as(u8, @intFromBool(self.display_on)) << 2 |
            @as(u8, @intFromBool(self.cursor)) << 1 | @intFromBool(self.blink), false);
    }

    /// Does what the backpack's command `cmd` asks, its arguments in `args`.
    fn backpackCommand(self: *Lcd1602, cmd: u8, args: []const u8) void {
        switch (cmd) {
            // On and off: the backlight and the display go together on these
            0x42 => {
                self.display_on = true;
                self.showControl();
            },
            0x46 => {
                self.display_on = false;
                self.showControl();
            },
            0x58 => self.byte(0x01, false), // Clear
            0x48 => self.byte(0x02, false), // Home
            // Where to put the cursor: its column and row, from one
            0x47 => if (args.len == 2) {
                const col = @min(args[0], cols) -| 1;
                const row: u8 = if (args[1] >= 2) 0x40 else 0;
                self.byte(0x80 | row | col, false);
            },
            0x4c => self.byte(0x10, false), // The cursor back one
            0x4d => self.byte(0x14, false), // And on one
            0x4a, 0x4b => {
                self.cursor = cmd == 0x4a;
                self.showControl();
            },
            0x53, 0x54 => {
                self.blink = cmd == 0x53;
                self.showControl();
            },
            // Whether the display moves along as characters are written
            0x51, 0x52 => self.byte(0x04 | 0x02 | @as(u8, @intFromBool(cmd == 0x51)), false),
            0x99 => if (args.len == 1) {
                self.brightness = args[0];
            },
            0x50 => if (args.len == 1) {
                self.contrast = args[0];
            },
            // The splash screen, the display's size and its backlight's colour: it takes them
            // and shows nothing different for them
            0x40, 0xd0, 0xd1 => {},
            else => {},
        }
    }

    /// A byte the host has sent it.
    pub fn uartReceive(self: *Lcd1602, b: u8) void {
        if (self.args_want > 0) {
            self.args[self.args_got] = b;
            self.args_got += 1;
            if (self.args_got < self.args_want) return;
            const cmd = self.command.?;
            const got = self.args_got;
            self.command = null;
            self.args_want = 0;
            self.args_got = 0;
            return self.backpackCommand(cmd, self.args[0..got]);
        }
        if (self.command != null) {
            // (0xfe twice over: the second is the command)
            const cmd = b;
            self.command = cmd;
            self.args_want = commandArgs(cmd);
            self.args_got = 0;
            if (self.args_want == 0) {
                self.command = null;
                self.backpackCommand(cmd, &.{});
            }
            return;
        }
        if (b == 0xfe) {
            self.command = b;
            return;
        }
        // A newline puts it at the start of the other row, as a terminal's does
        if (b == '\n') return self.byte(0x80 | (if (self.addr & 0x40 != 0) @as(u8, 0) else 0x40), false);
        if (b == '\r') return self.byte(0x80 | @as(u8, self.addr & 0x40), false);
        self.byte(b, true);
    }

    /// It only listens: the backpack has nothing to say back.
    pub fn wireUart(self: *Lcd1602, line: uart_bus.Line) void {
        _ = self;
        _ = line;
    }

    pub fn uartDevice(self: *Lcd1602) uart_bus.Device {
        return uart_bus.Device.of(Lcd1602, self);
    }

    /// How a backpack leaves the LCD: two lines, and on.
    pub fn powerOnSerial(self: *Lcd1602) void {
        self.eight_bit = false;
        self.two_lines = true;
        self.display_on = true;
        self.gen +%= 1;
    }

    // ---- I2C, to the PCF8574: each byte written sets its pins; a read reads them ----

    pub fn i2cAcks(self: *Lcd1602, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Lcd1602, addr: u7, is_read: bool) void {
        _ = self;
        _ = addr;
        _ = is_read;
    }
    pub fn i2cWrite(self: *Lcd1602, b: u8) ?bool {
        const was = self.port;
        self.port = b;
        // (E falling)
        if (was & 0x04 != 0 and b & 0x04 == 0) self.latch(was);
        if ((was ^ b) & 0x08 != 0) self.gen +%= 1;
        return true;
    }
    pub fn i2cRead(self: *Lcd1602, last: bool) ?u8 {
        _ = last;
        // (With RW and E high, the LCD drives D7 low: not busy)
        return if (self.port & 0x06 == 0x06) self.port & 0x7f else self.port;
    }
    pub fn i2cStop(self: *Lcd1602) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Lcd1602) i2c_bus.Device {
        return i2c_bus.Device.of(Lcd1602, self);
    }
};

/// Character `c`'s 5 columns of 7 dots (the LSB at the top), from the A00 ROM.
fn font(c: u8) ?*const [5]u8 {
    if (c == 0xdf) return &.{ 0x00, 0x07, 0x05, 0x07, 0x00 };
    if (c < 0x20 or c > 0x7f) return null;
    return &ascii[c - 0x20];
}

const ascii = [96][5]u8{
    .{ 0x00, 0x00, 0x00, 0x00, 0x00 }, .{ 0x00, 0x00, 0x5f, 0x00, 0x00 }, .{ 0x00, 0x07, 0x00, 0x07, 0x00 }, .{ 0x14, 0x7f, 0x14, 0x7f, 0x14 },
    .{ 0x24, 0x2a, 0x7f, 0x2a, 0x12 }, .{ 0x23, 0x13, 0x08, 0x64, 0x62 }, .{ 0x36, 0x49, 0x55, 0x22, 0x50 }, .{ 0x00, 0x05, 0x03, 0x00, 0x00 },
    .{ 0x00, 0x1c, 0x22, 0x41, 0x00 }, .{ 0x00, 0x41, 0x22, 0x1c, 0x00 }, .{ 0x14, 0x08, 0x3e, 0x08, 0x14 }, .{ 0x08, 0x08, 0x3e, 0x08, 0x08 },
    .{ 0x00, 0x50, 0x30, 0x00, 0x00 }, .{ 0x08, 0x08, 0x08, 0x08, 0x08 }, .{ 0x00, 0x60, 0x60, 0x00, 0x00 }, .{ 0x20, 0x10, 0x08, 0x04, 0x02 },
    .{ 0x3e, 0x51, 0x49, 0x45, 0x3e }, .{ 0x00, 0x42, 0x7f, 0x40, 0x00 }, .{ 0x42, 0x61, 0x51, 0x49, 0x46 }, .{ 0x21, 0x41, 0x45, 0x4b, 0x31 },
    .{ 0x18, 0x14, 0x12, 0x7f, 0x10 }, .{ 0x27, 0x45, 0x45, 0x45, 0x39 }, .{ 0x3c, 0x4a, 0x49, 0x49, 0x30 }, .{ 0x01, 0x71, 0x09, 0x05, 0x03 },
    .{ 0x36, 0x49, 0x49, 0x49, 0x36 }, .{ 0x06, 0x49, 0x49, 0x29, 0x1e }, .{ 0x00, 0x36, 0x36, 0x00, 0x00 }, .{ 0x00, 0x56, 0x36, 0x00, 0x00 },
    .{ 0x08, 0x14, 0x22, 0x41, 0x00 }, .{ 0x14, 0x14, 0x14, 0x14, 0x14 }, .{ 0x00, 0x41, 0x22, 0x14, 0x08 }, .{ 0x02, 0x01, 0x51, 0x09, 0x06 },
    .{ 0x32, 0x49, 0x79, 0x41, 0x3e }, .{ 0x7e, 0x11, 0x11, 0x11, 0x7e }, .{ 0x7f, 0x49, 0x49, 0x49, 0x36 }, .{ 0x3e, 0x41, 0x41, 0x41, 0x22 },
    .{ 0x7f, 0x41, 0x41, 0x22, 0x1c }, .{ 0x7f, 0x49, 0x49, 0x49, 0x41 }, .{ 0x7f, 0x09, 0x09, 0x09, 0x01 }, .{ 0x3e, 0x41, 0x49, 0x49, 0x7a },
    .{ 0x7f, 0x08, 0x08, 0x08, 0x7f }, .{ 0x00, 0x41, 0x7f, 0x41, 0x00 }, .{ 0x20, 0x40, 0x41, 0x3f, 0x01 }, .{ 0x7f, 0x08, 0x14, 0x22, 0x41 },
    .{ 0x7f, 0x40, 0x40, 0x40, 0x40 }, .{ 0x7f, 0x02, 0x0c, 0x02, 0x7f }, .{ 0x7f, 0x04, 0x08, 0x10, 0x7f }, .{ 0x3e, 0x41, 0x41, 0x41, 0x3e },
    .{ 0x7f, 0x09, 0x09, 0x09, 0x06 }, .{ 0x3e, 0x41, 0x51, 0x21, 0x5e }, .{ 0x7f, 0x09, 0x19, 0x29, 0x46 }, .{ 0x46, 0x49, 0x49, 0x49, 0x31 },
    .{ 0x01, 0x01, 0x7f, 0x01, 0x01 }, .{ 0x3f, 0x40, 0x40, 0x40, 0x3f }, .{ 0x1f, 0x20, 0x40, 0x20, 0x1f }, .{ 0x3f, 0x40, 0x38, 0x40, 0x3f },
    .{ 0x63, 0x14, 0x08, 0x14, 0x63 }, .{ 0x07, 0x08, 0x70, 0x08, 0x07 }, .{ 0x61, 0x51, 0x49, 0x45, 0x43 }, .{ 0x00, 0x7f, 0x41, 0x41, 0x00 },
    .{ 0x15, 0x16, 0x7c, 0x16, 0x15 }, .{ 0x00, 0x41, 0x41, 0x7f, 0x00 }, .{ 0x04, 0x02, 0x01, 0x02, 0x04 }, .{ 0x40, 0x40, 0x40, 0x40, 0x40 },
    .{ 0x00, 0x01, 0x02, 0x04, 0x00 }, .{ 0x20, 0x54, 0x54, 0x54, 0x78 }, .{ 0x7f, 0x48, 0x44, 0x44, 0x38 }, .{ 0x38, 0x44, 0x44, 0x44, 0x20 },
    .{ 0x38, 0x44, 0x44, 0x48, 0x7f }, .{ 0x38, 0x54, 0x54, 0x54, 0x18 }, .{ 0x08, 0x7e, 0x09, 0x01, 0x02 }, .{ 0x0c, 0x52, 0x52, 0x52, 0x3e },
    .{ 0x7f, 0x08, 0x04, 0x04, 0x78 }, .{ 0x00, 0x44, 0x7d, 0x40, 0x00 }, .{ 0x20, 0x40, 0x44, 0x3d, 0x00 }, .{ 0x7f, 0x10, 0x28, 0x44, 0x00 },
    .{ 0x00, 0x41, 0x7f, 0x40, 0x00 }, .{ 0x7c, 0x04, 0x18, 0x04, 0x78 }, .{ 0x7c, 0x08, 0x04, 0x04, 0x78 }, .{ 0x38, 0x44, 0x44, 0x44, 0x38 },
    .{ 0x7c, 0x14, 0x14, 0x14, 0x08 }, .{ 0x08, 0x14, 0x14, 0x18, 0x7c }, .{ 0x7c, 0x08, 0x04, 0x04, 0x08 }, .{ 0x48, 0x54, 0x54, 0x54, 0x20 },
    .{ 0x04, 0x3f, 0x44, 0x40, 0x20 }, .{ 0x3c, 0x40, 0x40, 0x20, 0x7c }, .{ 0x1c, 0x20, 0x40, 0x20, 0x1c }, .{ 0x3c, 0x40, 0x30, 0x40, 0x3c },
    .{ 0x44, 0x28, 0x10, 0x28, 0x44 }, .{ 0x0c, 0x50, 0x50, 0x50, 0x3c }, .{ 0x44, 0x64, 0x54, 0x4c, 0x44 }, .{ 0x00, 0x08, 0x36, 0x41, 0x00 },
    .{ 0x00, 0x00, 0x7f, 0x00, 0x00 }, .{ 0x00, 0x41, 0x36, 0x08, 0x00 }, .{ 0x08, 0x08, 0x2a, 0x1c, 0x08 }, .{ 0x08, 0x1c, 0x2a, 0x08, 0x08 },
};

test "a 16 x 2 LCD takes its instructions and characters through its backpack, in halves" {
    var lcd = Lcd1602{};
    const d = lcd.i2cDevice();
    const send = struct {
        /// As the Pico SDK's example sends a byte: each half with E pulsed, the backlight on.
        fn f(dev: i2c_bus.Device, b: u8, rs: bool) void {
            const mode: u8 = @as(u8, @intFromBool(rs)) | 0x08;
            for ([_]u8{ b & 0xf0, b << 4 }) |half| for ([_]u8{ half | mode | 0x04, half | mode }) |pins| {
                dev.start(0x27, false);
                _ = dev.write(pins);
                dev.stop();
            };
        }
    }.f;
    // 8-bit mode three times, then 4-bit; two lines, on, cleared
    for ([_]u8{ 0x03, 0x03, 0x03, 0x02, 0x06, 0x28, 0x0c, 0x01 }) |b| send(d, b, false);
    try std.testing.expect(!lcd.eight_bit and lcd.two_lines and lcd.display_on);
    for ("Hi") |c| send(d, c, true);
    send(d, 0xc0, false); // the second line
    for ("\\") |c| send(d, c, true);
    try std.testing.expectEqual(@as(u8, 'H'), lcd.charAt(0, 0));
    try std.testing.expectEqual(@as(u8, 'i'), lcd.charAt(0, 1));
    try std.testing.expectEqual(@as(u8, '\\'), lcd.charAt(1, 0));
    try std.testing.expectEqual(@as(u8, ' '), lcd.charAt(1, 1));
    // A character of its own, in the CGRAM: a dot at its top left
    send(d, 0x40, false);
    send(d, 0x10, true);
    send(d, 0x80, false);
    send(d, 0x00, true);
    try std.testing.expect(lcd.dotOf(lcd.charAt(0, 0), 0, 0) and !lcd.dotOf(lcd.charAt(0, 0), 1, 0));
    // Its backlight is P3
    try std.testing.expect(lcd.port & 0x08 != 0);
}

test "a serial backpack takes its own commands and shows what follows them" {
    var lcd: Lcd1602 = .{};
    lcd.powerOnSerial();
    // As the example for it sets it up: on, 16 by 2, its contrast and brightness, no cursor
    for ([_]u8{ 0xfe, 0x42, 0x00, 0xfe, 0xd1, 16, 2, 0xfe, 0x50, 155, 0xfe, 0x99, 255, 0xfe, 0x54, 0xfe, 0x4b }) |b| lcd.uartReceive(b);
    try std.testing.expect(lcd.display_on);
    try std.testing.expect(!lcd.cursor and !lcd.blink);

    // A splash screen it keeps to itself, then a clear and a line on each row
    for ([_]u8{ 0xfe, 0x40 }) |b| lcd.uartReceive(b);
    for ("Hello LCD, from Pi Towers!      ") |b| lcd.uartReceive(b);
    for ([_]u8{ 0xfe, 0x58 }) |b| lcd.uartReceive(b);
    for ("Hi\nthere") |b| lcd.uartReceive(b);
    try std.testing.expectEqualStrings("Hi              ", &[_]u8{
        lcd.charAt(0, 0),  lcd.charAt(0, 1),  lcd.charAt(0, 2),  lcd.charAt(0, 3),
        lcd.charAt(0, 4),  lcd.charAt(0, 5),  lcd.charAt(0, 6),  lcd.charAt(0, 7),
        lcd.charAt(0, 8),  lcd.charAt(0, 9),  lcd.charAt(0, 10), lcd.charAt(0, 11),
        lcd.charAt(0, 12), lcd.charAt(0, 13), lcd.charAt(0, 14), lcd.charAt(0, 15),
    });
    try std.testing.expectEqualStrings("there           ", &[_]u8{
        lcd.charAt(1, 0),  lcd.charAt(1, 1),  lcd.charAt(1, 2),  lcd.charAt(1, 3),
        lcd.charAt(1, 4),  lcd.charAt(1, 5),  lcd.charAt(1, 6),  lcd.charAt(1, 7),
        lcd.charAt(1, 8),  lcd.charAt(1, 9),  lcd.charAt(1, 10), lcd.charAt(1, 11),
        lcd.charAt(1, 12), lcd.charAt(1, 13), lcd.charAt(1, 14), lcd.charAt(1, 15),
    });

    // Where it puts the cursor, counted from one
    for ([_]u8{ 0xfe, 0x47, 4, 1 }) |b| lcd.uartReceive(b);
    lcd.uartReceive('!');
    try std.testing.expectEqual(@as(u8, '!'), lcd.charAt(0, 3));
}
