//! A 32 x 8 LED matrix: four MAX7219s in a chain, each driving an 8 x 8 matrix, on SPI, as the
//! common "4 in 1" modules are.
//!
//! While it is selected, what it is sent shifts through the chain's 16-bit registers (a byte at a
//! time); as its chip select goes high, each chip takes what is in its register: a register
//! address (in bits 8 to 11) and a value. The last 16 bits sent are the first chip's (the one
//! its DIN goes to), and the first chip is the matrix at the right: so a transfer's words fill
//! the matrices from the left. Each chip's digit registers 1 to 8 are its rows from the top,
//! bit 7 at the left.

const std = @import("std");
const spi_bus = @import("spi_bus.zig");

pub const chips = 4;

/// The picture: each LED in a cell of `cell` pixels, in a margin of half a cell.
const cell = 10;
pub const width = (chips * 8 + 1) * cell;
pub const height = (8 + 1) * cell;

pub const Chip = struct {
    rows: [8]u8 = @splat(0),
    intensity: u4 = 0,
    scan_limit: u3 = 0,
    shutdown: bool = true,
    test_mode: bool = false,

    fn write(self: *Chip, word: u16) void {
        const v: u8 = @truncate(word);
        switch (@as(u4, @truncate(word >> 8))) {
            1...8 => |r| self.rows[r - 1] = v,
            0xa => self.intensity = @truncate(v),
            0xb => self.scan_limit = @truncate(v),
            0xc => self.shutdown = v & 1 == 0,
            0xf => self.test_mode = v & 1 != 0,
            // (No-op, and its decode mode: on a matrix, its digits are drawn as they are)
            else => {},
        }
    }

    /// Whether the LED in row `y`, column `x` (from the top left) is on; and how bright.
    fn lit(self: *const Chip, x: usize, y: usize) ?u4 {
        if (self.test_mode) return 15;
        if (self.shutdown or y > self.scan_limit) return null;
        return if (self.rows[y] >> @intCast(7 - x) & 1 != 0) self.intensity else null;
    }
};

pub const Max7219 = struct {
    chips: [chips]Chip = @splat(.{}),
    /// The chain's shift registers, the first chip's in the low bits.
    shifted: u64 = 0,
    /// Changes when what it shows does.
    gen: u32 = 0,

    /// How bright the LED in row `y`, column `x` of the whole matrix is, if it is on.
    pub fn lit(self: *const Max7219, x: usize, y: usize) ?u4 {
        return self.chips[chips - 1 - x / 8].lit(x % 8, y);
    }

    /// Draws the matrix, `width` by `height`, in `out`.
    pub fn render(self: *const Max7219, out: []u32) void {
        @memset(out, 0xff101010);
        for (0..8) |y| for (0..chips * 8) |x| {
            const color: u32 = if (self.lit(x, y)) |i| blk: {
                // (Dimmer at a lower intensity, as its duty cycle is)
                const level: u32 = 0x70 + @as(u32, i) * 0x8f / 15;
                break :blk 0xff000000 | level << 16 | (level * 0x30 / 0xff) << 8 | (level * 0x20 / 0xff);
            } else 0xff2a1818;
            // A round LED, in its cell
            const cx = (x + 1) * cell;
            const cy = (y + 1) * cell;
            const r2 = (cell * 4 / 10) * (cell * 4 / 10);
            for (cy - cell / 2..cy + cell / 2) |py| for (cx - cell / 2..cx + cell / 2) |px| {
                const dx = @as(isize, @intCast(px)) * 2 + 1 - @as(isize, @intCast(cx)) * 2;
                const dy = @as(isize, @intCast(py)) * 2 + 1 - @as(isize, @intCast(cy)) * 2;
                if (@as(usize, @intCast(dx * dx + dy * dy)) <= r2 * 4) out[py * width + px] = color;
            };
        };
    }

    // ---- SPI: what is sent shifts through the chain, taken as its chip select goes high ----

    pub fn spiSelect(self: *Max7219, selected: bool) void {
        if (selected) return;
        for (&self.chips, 0..) |*c, i| c.write(@truncate(self.shifted >> @intCast(16 * i)));
        self.gen +%= 1;
    }
    pub fn spiTransfer(self: *Max7219, out: u16, bits: u5) u16 {
        // (What comes out of the last chip's DOUT isn't wired back)
        self.shifted = self.shifted << bits | (out & ((@as(u64, 1) << bits) - 1));
        return 0;
    }

    pub fn spiDevice(self: *Max7219) spi_bus.Device {
        return spi_bus.Device.of(Max7219, self);
    }
};

test "a chain of MAX7219s takes the words sent to it as its chip select goes high" {
    var m = Max7219{};
    const d = m.spiDevice();
    const writeAll = struct {
        fn f(dev: spi_bus.Device, words: [chips]u16) void {
            dev.select(true);
            for (words) |w| {
                _ = dev.transfer(w >> 8, 8);
                _ = dev.transfer(w & 0xff, 8);
            }
            dev.select(false);
        }
    }.f;
    // Shut down at first
    writeAll(d, @splat(0x0180));
    try std.testing.expect(m.lit(0, 0) == null);
    // On, all rows scanned, at intensity 8
    writeAll(d, @splat(0x0c01));
    writeAll(d, @splat(0x0b07));
    writeAll(d, @splat(0x0a08));
    try std.testing.expectEqual(@as(?u4, 8), m.lit(0, 0));
    try std.testing.expect(m.lit(1, 0) == null);
    // The first word sent is the leftmost matrix's
    writeAll(d, .{ 0x0201, 0x0200, 0x0200, 0x0280 });
    try std.testing.expect(m.lit(7, 1) != null and m.lit(24, 1) != null and m.lit(31, 1) == null);
    // Its display test lights every LED
    writeAll(d, @splat(0x0f01));
    try std.testing.expectEqual(@as(?u4, 15), m.lit(31, 7));
}
