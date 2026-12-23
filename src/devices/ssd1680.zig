//! A Solomon SSD1680 driving a 2.13" black and white e-paper panel, 122 x 250, on SPI, as the
//! common modules are: its D/C pin says whether a byte is a command (low) or a command's data
//! (high); it drives its BUSY pin high while it is busy (here, never: it is low).
//!
//! What is written to its black and white RAM (a bit a pixel, 1 white, 8 across a byte) goes
//! where its address counters are, and they move on as its data entry mode says, within the
//! window set. Its panel shows the RAM as it was when its display was last updated (by master
//! activation), and keeps showing it, as e-paper does, without power. Its waveforms (LUTs), its
//! red RAM (a black and white panel's "previous picture", for a partial update) and its
//! temperature sensor are not modelled.
//!
//! The panel is shown on its side, 250 x 122, as the usual drivers draw on it (rotated 90°).

const std = @import("std");
const spi_bus = @import("spi_bus.zig");
const pin_lines = @import("pin_lines.zig");

/// The panel's sources (pixels across its RAM's rows), and its gates (its rows).
const sources = 122;
const gates = 250;
const row_bytes = (sources + 7) / 8;

pub const width = gates;
pub const height = sources;

pub const Ssd1680 = struct {
    /// Its D/C pin, and its BUSY pin, on the chip's GPIOs.
    pins: ?spi_bus.Pins = null,
    dc: u6 = 0,
    busy: u6 = 0,

    ram: [gates][row_bytes]u8 = @splat(@splat(0xff)),
    /// What the panel shows.
    shown: [gates][row_bytes]u8 = @splat(@splat(0xff)),
    /// How many times it has been updated.
    updates: u32 = 0,

    // Its address counters, the window they move in (X in bytes), and how they move
    x: u8 = 0,
    y: u16 = 0,
    x_start: u8 = 0,
    x_end: u8 = row_bytes - 1,
    y_start: u16 = 0,
    y_end: u16 = gates - 1,
    entry_mode: u3 = 0b011,
    asleep: bool = false,

    /// The command whose data comes next, and how many of its bytes have come.
    cmd: u8 = 0,
    arg: usize = 0,
    args: [4]u8 = undefined,

    /// Changes when what it shows does.
    gen: u32 = 0,

    /// Wires it to `pins`: its D/C pin GPIO `dc`, its BUSY pin `busy` (not busy).
    pub fn wire(self: *Ssd1680, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        const dc = lines.dc;
        const busy = lines.busy;
        self.pins = pins;
        self.dc = dc;
        self.busy = busy;
        pins.drive(busy, false);
    }

    /// As it starts when powered: the panel keeps its picture.
    pub fn powerOn(self: *Ssd1680) void {
        const shown = self.shown;
        const updates = self.updates;
        self.* = .{ .shown = shown, .updates = updates, .gen = self.gen +% 1 };
    }

    fn command(self: *Ssd1680, c: u8) void {
        self.cmd = c;
        self.arg = 0;
        switch (c) {
            // (Software reset: its registers, not its RAM)
            0x12 => {
                self.entry_mode = 0b011;
                self.x_start = 0;
                self.x_end = row_bytes - 1;
                self.y_start = 0;
                self.y_end = gates - 1;
                self.x = 0;
                self.y = 0;
                self.asleep = false;
            },
            // Master activation: the panel shows what is in its RAM
            0x20 => if (!self.asleep) {
                self.shown = self.ram;
                self.updates +%= 1;
                self.gen +%= 1;
            },
            else => {},
        }
    }

    fn data(self: *Ssd1680, b: u8) void {
        defer self.arg += 1;
        if (self.arg < self.args.len) self.args[self.arg] = b;
        const a = self.args;
        switch (self.cmd) {
            0x10 => self.asleep = b & 3 != 0,
            0x11 => self.entry_mode = @truncate(b),
            0x44 => switch (self.arg) {
                0 => self.x_start = @min(b & 0x3f, row_bytes - 1),
                1 => self.x_end = @min(b & 0x3f, row_bytes - 1),
                else => {},
            },
            0x45 => if (self.arg == 3) {
                self.y_start = @min(@as(u16, a[1] & 1) << 8 | a[0], gates - 1);
                self.y_end = @min(@as(u16, a[3] & 1) << 8 | a[2], gates - 1);
            },
            0x4e => if (self.arg == 0) {
                self.x = @min(b & 0x3f, row_bytes - 1);
            },
            0x4f => switch (self.arg) {
                0 => self.y = (self.y & 0x100) | b,
                1 => self.y = @min((self.y & 0xff) | @as(u16, b & 1) << 8, gates - 1),
                else => {},
            },
            0x24 => {
                self.ram[self.y][self.x] = b;
                self.advance();
            },
            // (The red RAM: for a black and white panel, the previous picture; its address
            // counters move on the same)
            0x26 => self.advance(),
            else => {},
        }
    }

    /// Moves its address counters on, after a byte written to its RAM.
    fn advance(self: *Ssd1680) void {
        const x_first = self.entry_mode & 0b100 == 0;
        if (x_first) {
            if (!step8(&self.x, self.x_start, self.x_end, self.entry_mode & 1 != 0)) return;
            _ = step16(&self.y, self.y_start, self.y_end, self.entry_mode & 2 != 0);
        } else {
            if (!step16(&self.y, self.y_start, self.y_end, self.entry_mode & 2 != 0)) return;
            _ = step8(&self.x, self.x_start, self.x_end, self.entry_mode & 1 != 0);
        }
    }

    /// Moves a counter on (up, or down) in its window: whether it went round.
    fn step8(v: *u8, a: u8, b: u8, up: bool) bool {
        var w: u16 = v.*;
        const wrapped = step(&w, a, b, up);
        v.* = @intCast(w);
        return wrapped;
    }
    fn step16(v: *u16, a: u16, b: u16, up: bool) bool {
        return step(v, a, b, up);
    }
    fn step(v: *u16, a: u16, b: u16, up: bool) bool {
        const lo = @min(a, b);
        const hi = @max(a, b);
        if (up) {
            if (v.* >= hi) {
                v.* = lo;
                return true;
            }
            v.* += 1;
        } else {
            if (v.* <= lo) {
                v.* = hi;
                return true;
            }
            v.* -= 1;
        }
        return false;
    }

    /// Whether the panel's pixel at `x`, `y` (as it is shown, on its side) is black.
    pub fn black(self: *const Ssd1680, x: usize, y: usize) bool {
        const src = sources - 1 - y;
        return self.shown[x][src / 8] >> @intCast(7 - src % 8) & 1 == 0;
    }

    /// Draws the panel, `width` by `height`, in `out`.
    pub fn render(self: *const Ssd1680, out: []u32) void {
        for (0..height) |y| for (0..width) |x| {
            out[y * width + x] = if (self.black(x, y)) 0xff26272a else 0xffe4e2da;
        };
    }

    // ---- SPI: each byte a command or its data, as its D/C pin is ----

    pub fn spiSelect(self: *Ssd1680, selected: bool) void {
        _ = self;
        _ = selected;
    }
    pub fn spiTransfer(self: *Ssd1680, out: u16, bits: u5) u16 {
        if (bits != 8) return 0;
        const is_data = if (self.pins) |p| p.level(self.dc) else true;
        if (is_data) self.data(@truncate(out)) else self.command(@truncate(out));
        return 0;
    }

    pub fn spiDevice(self: *Ssd1680) spi_bus.Device {
        return spi_bus.Device.of(Ssd1680, self);
    }
};

test "an SSD1680's panel shows its RAM once its display is updated, and keeps it" {
    const Pins = struct {
        levels: u64 = 0,
        driven: u64 = 0,
        pub fn devicePinLevel(self: *@This(), pin: u6) bool {
            return self.levels >> pin & 1 != 0;
        }
        pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
            self.driven |= @as(u64, 1) << pin;
            if (l orelse false) self.levels |= @as(u64, 1) << pin else self.levels &= ~(@as(u64, 1) << pin);
        }
    };
    var pins: Pins = .{ .levels = 1 << 13 };
    var e = Ssd1680{};
    e.wire(spi_bus.Pins.of(Pins, &pins), .{ .dc = 8, .busy = 13 });
    // Not busy
    try std.testing.expect(pins.levels >> 13 & 1 == 0 and pins.driven >> 13 & 1 != 0);
    const d = e.spiDevice();
    const send = struct {
        fn f(p: *Pins, dev: spi_bus.Device, cmd: u8, args: []const u8) void {
            p.levels &= ~@as(u64, 1 << 8);
            _ = dev.transfer(cmd, 8);
            p.levels |= 1 << 8;
            for (args) |a| _ = dev.transfer(a, 8);
        }
    }.f;
    // As Waveshare's driver sets it up: X and Y increasing, the whole panel
    send(&pins, d, 0x12, &.{});
    send(&pins, d, 0x11, &.{0x03});
    send(&pins, d, 0x44, &.{ 0, 15 });
    send(&pins, d, 0x45, &.{ 0, 0, 249, 0 });
    send(&pins, d, 0x4e, &.{0});
    send(&pins, d, 0x4f, &.{ 0, 0 });
    // The RAM's first byte black, at its first row's left: the picture's bottom left
    send(&pins, d, 0x24, &.{ 0x00, 0xff });
    try std.testing.expect(!e.black(0, height - 1));
    send(&pins, d, 0x22, &.{0xf7});
    send(&pins, d, 0x20, &.{});
    try std.testing.expect(e.black(0, height - 1) and e.black(0, height - 8) and !e.black(0, height - 9) and !e.black(1, height - 1));
    // The second byte went on along the row
    try std.testing.expectEqual(@as(u8, 0xff), e.shown[0][1]);
    // Powered off and on, the panel keeps its picture
    e.powerOn();
    try std.testing.expect(e.black(0, height - 1));
}
