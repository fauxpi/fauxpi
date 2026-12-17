//! IO_BANK0's interrupts: each pin's level and edges (INTR), and for each core which of them
//! interrupt it (PROCn_INTE, forced by PROCn_INTF, the result in PROCn_INTS) on IO_IRQ_BANK0.
//! Each pin has four bits, eight pins to a register: level low, level high, edge low and edge
//! high. The edges are latched until written with 1; the levels are the pin's now.
//!
//! What the chip sees of a pin (`inputs`) is its pad's level, while the pad's input is enabled
//! and not isolated.

const std = @import("std");

pub const irq = 21;

pub const num_regs = 6;

pub const IoBank0Irqs = struct {
    /// The latched edges: to high, and to low.
    rose: u64 = 0,
    fell: u64 = 0,
    /// What the pins were, to find their edges.
    last: u64 = 0,
    /// PROC0, PROC1 and DORMANT_WAKE's enables and forces.
    inte: [3][num_regs]u32 = @splat(@splat(0)),
    intf: [3][num_regs]u32 = @splat(@splat(0)),
    /// The pins' levels now, as the chip sees them.
    inputs: u64 = 0,

    /// The pins as the chip now sees them: their edges are latched.
    pub fn sample(self: *IoBank0Irqs, inputs: u64) void {
        self.rose |= inputs & ~self.last;
        self.fell |= ~inputs & self.last;
        self.last = inputs;
        self.inputs = inputs;
    }

    /// INTR's register `r`: eight pins' level low, level high, edge low and edge high.
    pub fn intr(self: *const IoBank0Irqs, r: usize) u32 {
        var v: u32 = 0;
        for (0..8) |i| {
            const pin = r * 8 + i;
            if (pin >= 48) break;
            const bit = @as(u64, 1) << @intCast(pin);
            var nib: u32 = 0;
            if (self.inputs & bit == 0) nib |= 1;
            if (self.inputs & bit != 0) nib |= 2;
            if (self.fell & bit != 0) nib |= 4;
            if (self.rose & bit != 0) nib |= 8;
            v |= nib << @intCast(i * 4);
        }
        return v;
    }

    /// Writing INTR clears the edges written with 1.
    pub fn clearEdges(self: *IoBank0Irqs, r: usize, v: u32) void {
        for (0..8) |i| {
            const pin = r * 8 + i;
            if (pin >= 48) break;
            const bit = @as(u64, 1) << @intCast(pin);
            const nib = v >> @intCast(i * 4);
            if (nib & 4 != 0) self.fell &= ~bit;
            if (nib & 8 != 0) self.rose &= ~bit;
        }
    }

    /// PROC0 (0), PROC1 (1) or DORMANT_WAKE (2)'s INTS register `r`.
    pub fn ints(self: *const IoBank0Irqs, who: usize, r: usize) u32 {
        return (self.intr(r) & self.inte[who][r]) | self.intf[who][r];
    }

    /// Whether core `who`'s IO_IRQ_BANK0 is raised.
    pub fn pending(self: *const IoBank0Irqs, who: usize) bool {
        for (0..num_regs) |r| if (self.ints(who, r) != 0) return true;
        return false;
    }

    /// Reads IO_BANK0's register at `off`, if it is one of these.
    pub fn read(self: *const IoBank0Irqs, off: u32) ?u32 {
        return switch (off) {
            0x230...0x244 => self.intr((off - 0x230) / 4),
            0x248...0x25c => self.inte[0][(off - 0x248) / 4],
            0x260...0x274 => self.intf[0][(off - 0x260) / 4],
            0x278...0x28c => self.ints(0, (off - 0x278) / 4),
            0x290...0x2a4 => self.inte[1][(off - 0x290) / 4],
            0x2a8...0x2bc => self.intf[1][(off - 0x2a8) / 4],
            0x2c0...0x2d4 => self.ints(1, (off - 0x2c0) / 4),
            0x2d8...0x2ec => self.inte[2][(off - 0x2d8) / 4],
            0x2f0...0x304 => self.intf[2][(off - 0x2f0) / 4],
            0x308...0x31c => self.ints(2, (off - 0x308) / 4),
            else => null,
        };
    }

    /// Writes IO_BANK0's register at `off` (`val` the alias's result, `raw` what was written),
    /// if it is one of these.
    pub fn write(self: *IoBank0Irqs, off: u32, val: u32, raw: u32, alias: u2) bool {
        switch (off) {
            0x230...0x244 => if (alias != 2) self.clearEdges((off - 0x230) / 4, raw),
            0x248...0x25c => self.inte[0][(off - 0x248) / 4] = val,
            0x260...0x274 => self.intf[0][(off - 0x260) / 4] = val,
            0x290...0x2a4 => self.inte[1][(off - 0x290) / 4] = val,
            0x2a8...0x2bc => self.intf[1][(off - 0x2a8) / 4] = val,
            0x2d8...0x2ec => self.inte[2][(off - 0x2d8) / 4] = val,
            0x2f0...0x304 => self.intf[2][(off - 0x2f0) / 4] = val,
            0x278...0x28c, 0x2c0...0x2d4, 0x308...0x31c => {}, // INTS: read only
            else => return false,
        }
        return true;
    }
};

test "a pin's edges are latched until cleared, and interrupt a core that enables them" {
    var b: IoBank0Irqs = .{};
    b.sample(0);
    // GP9: register 1, nibble 1
    try std.testing.expect(b.write(0x24c, 0x4 << 4, 0x4 << 4, 0)); // PROC0_INTE1: GP9 falling
    try std.testing.expect(!b.pending(0));
    b.sample(1 << 9);
    // GP9's nibble (the others' pins are low)
    const gp9 = struct {
        fn f(v: u32) u32 {
            return (v >> 4) & 0xf;
        }
    }.f;
    try std.testing.expectEqual(@as(u32, 0xa), gp9(b.read(0x234).?)); // level high, rose
    try std.testing.expect(!b.pending(0));
    b.sample(0);
    try std.testing.expectEqual(@as(u32, 0xd), gp9(b.read(0x234).?)); // level low, fell (and rose)
    try std.testing.expect(b.pending(0));
    try std.testing.expect(!b.pending(1));
    _ = b.write(0x234, 0xc << 4, 0xc << 4, 0);
    try std.testing.expectEqual(@as(u32, 0x1), gp9(b.read(0x234).?));
    try std.testing.expect(!b.pending(0));
}
