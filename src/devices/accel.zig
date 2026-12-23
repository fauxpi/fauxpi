//! A three-axis accelerometer on I2C: an ST LIS3DH (at 0x18) or an NXP MMA8451 (at 0x1D). The
//! two are told apart by the register map and the scale they report at, and have the same thing
//! to report: how hard the board is being accelerated along each axis, which is a steady 1 g
//! downwards while it sits still. A LIS3DH has a thermometer on its auxiliary ADC as well.
//!
//! Each reports nothing but zeroes until the host brings it out of the state it powers up in,
//! and at whichever full-scale range the host has put it in. Its FIFO, its tap and movement
//! detectors and its interrupt pins are not modelled.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");

/// Which of them it is.
pub const Variant = enum {
    lis3dh,
    mma8451,

    /// The address it answers to, with its address pin low.
    pub fn address(v: Variant) u7 {
        return switch (v) {
            .lis3dh => 0x18,
            .mma8451 => 0x1d,
        };
    }

    /// What it answers with when asked who it is.
    pub fn whoAmI(v: Variant) u8 {
        return switch (v) {
            .lis3dh => 0x33,
            .mma8451 => 0x1a,
        };
    }

    /// Whether it has a thermometer to read as well.
    pub fn hasThermometer(v: Variant) bool {
        return v == .lis3dh;
    }
};

pub const Accel = struct {
    variant: Variant = .lis3dh,
    i2c_addr: u7 = 0x18,
    /// How hard it is being accelerated along each axis, in thousandths of a g.
    milli_g: [3]i32 = .{ 0, 0, 1000 },
    centi_celsius: i32 = 2500,

    /// The LIS3DH's CTRL_REG1, or the MMA8451's CTRL_REG1: what wakes it up.
    ctrl1: u8 = 0,
    /// The LIS3DH's CTRL_REG4, or the MMA8451's XYZ_DATA_CFG: what sets the range.
    range_cfg: u8 = 0,
    /// The LIS3DH's TEMP_CFG_REG, which turns its auxiliary ADC on.
    temp_cfg: u8 = 0,

    // A transfer: which register it is at, and whether the next byte written says so
    reg: u8 = 0,
    expect_reg: bool = false,

    fn reset(self: *Accel) void {
        self.ctrl1 = 0;
        self.range_cfg = 0;
        self.temp_cfg = 0;
    }

    /// Whether it is measuring at all: each powers up idle, waiting to be told to start.
    pub fn measuring(self: *const Accel) bool {
        return switch (self.variant) {
            .lis3dh => self.ctrl1 & 0xf0 != 0, // Its output data rate has been set
            .mma8451 => self.ctrl1 & 0x01 != 0, // It has been taken out of standby
        };
    }

    /// How many counts of the reading one g is, at the range it is in.
    pub fn countsPerG(self: *const Accel) i32 {
        return switch (self.variant) {
            // 4, 8, 16 or 48 thousandths of a g for each count of the ten bits it measures
            .lis3dh => switch ((self.range_cfg >> 4) & 3) {
                0 => 250,
                1 => 125,
                2 => 62,
                else => 20,
            },
            // 4096, 2048 or 1024 counts of the fourteen it measures
            .mma8451 => @as(i32, 4096) >> @intCast(@min(self.range_cfg & 3, 2)),
        };
    }

    /// The reading of an axis, in the register pair's own left-aligned form.
    pub fn axis(self: *const Accel, i: usize) u16 {
        if (!self.measuring()) return 0;
        const counts = @divTrunc(self.milli_g[i] * self.countsPerG(), 1000);
        return switch (self.variant) {
            // Ten bits of it, at the top of the pair
            .lis3dh => @bitCast(@as(i16, @intCast(std.math.clamp(counts, -512, 511))) << 6),
            // Fourteen bits of it, at the top of the pair
            .mma8451 => @bitCast(@as(i16, @intCast(std.math.clamp(counts, -8192, 8191))) << 2),
        };
    }

    /// What the LIS3DH's auxiliary ADC reads the temperature as.
    fn temperature(self: *const Accel) u16 {
        if (!self.measuring() or self.temp_cfg & 0xc0 == 0) return 0;
        return @bitCast(@as(i16, @intCast(@divTrunc(self.centi_celsius * 64, 100))));
    }

    /// One byte of a register pair, the low byte first.
    fn byteOf(v: u16, high: bool) u8 {
        return if (high) @truncate(v >> 8) else @truncate(v);
    }

    pub fn readReg(self: *const Accel, reg: u8) u8 {
        return switch (self.variant) {
            .lis3dh => switch (reg) {
                // The auxiliary ADC's third channel, where its thermometer is
                0x0c, 0x0d => byteOf(self.temperature(), reg == 0x0d),
                0x0f => self.variant.whoAmI(),
                0x1f => self.temp_cfg,
                0x20 => self.ctrl1,
                0x23 => self.range_cfg,
                0x27 => 0x0f, // STATUS: a reading of every axis is ready
                0x28...0x2d => byteOf(self.axis((reg - 0x28) / 2), (reg & 1) != 0),
                else => 0,
            },
            .mma8451 => switch (reg) {
                0x00 => 0xff, // STATUS: a reading of every axis is ready
                0x01...0x06 => byteOf(self.axis((reg - 1) / 2), (reg & 1) != 0),
                0x0d => self.variant.whoAmI(),
                0x0e => self.range_cfg,
                0x2a => self.ctrl1,
                else => 0,
            },
        };
    }

    pub fn writeReg(self: *Accel, reg: u8, v: u8) void {
        switch (self.variant) {
            .lis3dh => switch (reg) {
                0x1f => self.temp_cfg = v,
                0x20 => self.ctrl1 = v,
                0x23 => self.range_cfg = v,
                else => {},
            },
            .mma8451 => switch (reg) {
                0x0e => self.range_cfg = v,
                // Bit 6 resets it, and the rest of the register says whether it is measuring
                0x2b => if (v & 0x40 != 0) self.reset(),
                0x2a => self.ctrl1 = v,
                else => {},
            },
        }
    }

    /// Whether a read of more than one byte walks up the registers. An MMA8451 always does; a
    /// LIS3DH does when the host asks for it, with the top bit of the register it names.
    fn autoIncrements(self: *const Accel) bool {
        return self.variant == .mma8451 or (self.reg & 0x80) != 0;
    }

    // ---- I2C: the register to start at is written first, then read or written ----

    pub fn i2cAcks(self: *Accel, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Accel, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
    }
    pub fn i2cWrite(self: *Accel, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else {
            self.writeReg(self.reg & 0x7f, byte);
            if (self.autoIncrements()) self.reg +%= 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Accel, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg & 0x7f);
        if (self.autoIncrements()) self.reg +%= 1;
        return v;
    }
    pub fn i2cStop(self: *Accel) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Accel) i2c_bus.Device {
        return i2c_bus.Device.of(Accel, self);
    }
};

/// Writes a register, as the examples do.
fn write(d: i2c_bus.Device, addr: u7, reg: u8, v: u8) void {
    d.start(addr, false);
    _ = d.write(reg);
    _ = d.write(v);
    d.stop();
}

/// Reads one or more bytes from a register.
fn read(d: i2c_bus.Device, addr: u7, reg: u8, buf: []u8) void {
    d.start(addr, false);
    _ = d.write(reg);
    d.start(addr, true);
    for (buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();
}

test "a LIS3DH reads nothing until it is started, then a tenth of a g at a time" {
    var s: Accel = .{ .variant = .lis3dh, .milli_g = .{ 0, 0, 1000 } };
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x18) and !d.acks(0x1d));

    var buf: [1]u8 = undefined;
    read(d, 0x18, 0x0f, &buf);
    try std.testing.expectEqual(@as(u8, 0x33), buf[0]);

    // Asleep, every axis reads as nothing
    read(d, 0x18, 0x2c, &buf);
    try std.testing.expectEqual(@as(u8, 0), buf[0]);

    // Normal mode at 1.344 kHz, as the example sets it
    write(d, 0x18, 0x20, 0x97);
    // The example reads the two halves of an axis one at a time, the low one first
    var lsb: [1]u8 = undefined;
    var msb: [1]u8 = undefined;
    read(d, 0x18, 0x2c, &lsb);
    read(d, 0x18, 0x2d, &msb);
    const z: i16 = @bitCast((@as(u16, msb[0]) << 8) | lsb[0]);
    // 1 g at 4 thousandths of a g for each of the ten bits it measures, at the top of the pair
    try std.testing.expectEqual(@as(i16, 250 << 6), z);

    // Four times the range, a quarter of the reading
    write(d, 0x18, 0x23, 0x30);
    read(d, 0x18, 0x2c, &lsb);
    read(d, 0x18, 0x2d, &msb);
    try std.testing.expectEqual(@as(i16, 20 << 6), @as(i16, @bitCast((@as(u16, msb[0]) << 8) | lsb[0])));

    // Its thermometer answers once the auxiliary ADC is on
    write(d, 0x18, 0x1f, 0xc0);
    read(d, 0x18, 0x0c, &lsb);
    read(d, 0x18, 0x0d, &msb);
    try std.testing.expectEqual(@as(i16, 25 * 64), @as(i16, @bitCast((@as(u16, msb[0]) << 8) | lsb[0])));

    // A read of several registers at once only walks up them when asked to
    var pair: [2]u8 = undefined;
    read(d, 0x18, 0x2c, &pair);
    try std.testing.expectEqual(pair[0], pair[1]);
    read(d, 0x18, 0x80 | 0x2c, &pair);
    try std.testing.expectEqual(@as(u8, 20 << 6 & 0xff), pair[0]);
}

test "an MMA8451 measures once it is active, at the range its host picks" {
    var s: Accel = .{ .variant = .mma8451, .i2c_addr = 0x1d, .milli_g = .{ 0, 0, -1000 } };
    const d = s.i2cDevice();

    var buf: [1]u8 = undefined;
    read(d, 0x1d, 0x0d, &buf);
    try std.testing.expectEqual(@as(u8, 0x1a), buf[0]);

    // Standing by, and then active at the example's range of 4 g
    var pair: [2]u8 = undefined;
    read(d, 0x1d, 0x05, &pair);
    try std.testing.expectEqualSlices(u8, &.{ 0, 0 }, &pair);
    write(d, 0x1d, 0x0e, 0x01);
    write(d, 0x1d, 0x2a, 0x01);

    // A burst read walks up the registers of its own accord
    read(d, 0x1d, 0x05, &pair);
    const raw: u16 = (@as(u16, pair[0]) << 6) | (pair[1] >> 2);
    // 2048 counts for a g at this range, downwards: the example's own way of reading it
    try std.testing.expectEqual(@as(i16, -2048), @as(i16, @bitCast(raw << 2)) >> 2);
}
