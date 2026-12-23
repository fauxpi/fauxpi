//! An InvenSense MPU-6050 six-axis motion sensor, on I2C (at 0x68, or 0x69 with AD0 high), or the
//! MPU-9250 that is the same but for its name and its temperature scale, on I2C or SPI: each reads
//! a set acceleration, rotation and temperature, as the raw readings its configured full-scale
//! range turns them into.
//!
//! Asleep (as it is until the host clears the sleep bit) it measures nothing, and its measurements
//! take no time: every read of its data registers sees a fresh one.
//!
//! The magnetometer an MPU-9250 carries alongside (an AK8963, behind its own I2C bus) is not
//! modelled, and neither are its FIFO, its interrupts or its digital low-pass filter: the readings
//! are steady, so filtering them would settle on them anyway.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const spi_bus = @import("spi_bus.zig");

/// Which of the two it is.
pub const Variant = enum {
    mpu6050,
    mpu9250,

    /// What it answers WHO_AM_I with.
    pub fn whoAmI(v: Variant) u8 {
        return switch (v) {
            .mpu6050 => 0x68,
            .mpu9250 => 0x71,
        };
    }

    /// Its temperature scale: hundredths of a LSB per degree C, and the temperature at a
    /// reading of zero (hundredths of a degree C).
    pub fn centiLsbPerDegree(v: Variant) i32 {
        return switch (v) {
            .mpu6050 => 34000,
            .mpu9250 => 33387,
        };
    }

    pub fn centiCelsiusAtZero(v: Variant) i32 {
        return switch (v) {
            .mpu6050 => 3653,
            .mpu9250 => 2100,
        };
    }
};

pub const Mpu = struct {
    variant: Variant = .mpu6050,
    i2c_addr: u7 = 0x68,
    /// What it measures: thousandths of g on each axis, hundredths of a degree per second on
    /// each, and hundredths of a degree C. At rest it is held up against gravity.
    milli_g: [3]i32 = .{ 0, 0, 1000 },
    centi_dps: [3]i32 = .{ 0, 0, 0 },
    centi_celsius: i32 = 2500,

    /// Asleep when it starts, as the chip does.
    pwr_mgmt_1: u8 = 0x40,
    gyro_config: u8 = 0,
    accel_config: u8 = 0,

    // A transfer: the register it is at, and (writing) whether the next byte is a register address
    reg: u8 = 0,
    expect_reg: bool = false,
    spi_first: bool = false,
    spi_read: bool = false,

    fn reset(self: *Mpu) void {
        self.pwr_mgmt_1 = 0x40;
        self.gyro_config = 0;
        self.accel_config = 0;
    }

    pub fn asleep(self: *const Mpu) bool {
        return self.pwr_mgmt_1 & 0x40 != 0;
    }

    /// How many LSBs of the acceleration registers a g is, at the range AFS_SEL picks.
    pub fn accelLsbPerG(self: *const Mpu) i32 {
        const afs: u2 = @truncate(self.accel_config >> 3);
        return @as(i32, 16384) >> afs;
    }

    /// Hundredths of a LSB of the rotation registers per degree per second, at FS_SEL's range:
    /// the datasheet's own figures, which halving 131.0 three times does not quite give.
    fn gyroCentiLsbPerDps(self: *const Mpu) i32 {
        const fs: u2 = @truncate(self.gyro_config >> 3);
        return ([4]i32{ 13100, 6550, 3280, 1640 })[fs];
    }

    /// The acceleration range in thousandths of a g, as the datasheet names it.
    pub fn accelRangeMilliG(self: *const Mpu) i32 {
        const afs: u2 = @truncate(self.accel_config >> 3);
        return @as(i32, 2000) << afs;
    }

    /// The rotation range in degrees per second.
    pub fn gyroRangeDps(self: *const Mpu) i32 {
        const fs: u2 = @truncate(self.gyro_config >> 3);
        return @as(i32, 250) << fs;
    }

    fn clamp16(v: i64) i16 {
        return @intCast(std.math.clamp(v, -32768, 32767));
    }

    /// The reading of one acceleration axis: nothing while it is asleep.
    fn accelReading(self: *const Mpu, axis: usize) i16 {
        if (self.asleep()) return 0;
        return clamp16(@divTrunc(@as(i64, self.milli_g[axis]) * self.accelLsbPerG(), 1000));
    }

    fn gyroReading(self: *const Mpu, axis: usize) i16 {
        if (self.asleep()) return 0;
        return clamp16(@divTrunc(@as(i64, self.centi_dps[axis]) * self.gyroCentiLsbPerDps(), 10_000));
    }

    fn tempReading(self: *const Mpu) i16 {
        if (self.asleep()) return 0;
        const above: i64 = self.centi_celsius - self.variant.centiCelsiusAtZero();
        return clamp16(@divTrunc(above * self.variant.centiLsbPerDegree(), 10_000));
    }

    pub fn readReg(self: *Mpu, reg: u8) u8 {
        return switch (reg) {
            0x1b => self.gyro_config,
            0x1c => self.accel_config,
            // The measurements, each the high byte of a 16-bit reading and then its low one
            // (each pair is the high byte at the odd register, then the low one)
            0x3b...0x40 => byteOf(self.accelReading((reg - 0x3b) / 2), reg % 2 == 1),
            0x41...0x42 => byteOf(self.tempReading(), reg % 2 == 1),
            0x43...0x48 => byteOf(self.gyroReading((reg - 0x43) / 2), reg % 2 == 1),
            0x6b => self.pwr_mgmt_1,
            0x75 => self.variant.whoAmI(),
            else => 0,
        };
    }

    pub fn writeReg(self: *Mpu, reg: u8, v: u8) void {
        switch (reg) {
            0x1b => self.gyro_config = v,
            0x1c => self.accel_config = v,
            0x6b => {
                // A reset leaves it as it starts, asleep
                if (v & 0x80 != 0) self.reset() else self.pwr_mgmt_1 = v;
            },
            else => {},
        }
    }

    // ---- I2C: a write is a register address and then the bytes to write from it on; a read
    // goes on from the register address ----

    pub fn i2cAcks(self: *Mpu, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Mpu, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
    }
    pub fn i2cWrite(self: *Mpu, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else {
            self.writeReg(self.reg, byte);
            self.reg +%= 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Mpu, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg);
        self.reg +%= 1;
        return v;
    }
    pub fn i2cStop(self: *Mpu) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Mpu) i2c_bus.Device {
        return i2c_bus.Device.of(Mpu, self);
    }

    // ---- SPI (an MPU-9250's, modes 0 and 3): the control byte's bit 7 says read and the rest
    // is the register, and the bytes that follow are read or written from it on ----

    pub fn spiSelect(self: *Mpu, selected: bool) void {
        if (selected) self.spi_first = true;
    }
    pub fn spiTransfer(self: *Mpu, out: u16, bits: u5) u16 {
        if (bits != 8) return 0xffff;
        const b: u8 = @truncate(out);
        if (self.spi_first) {
            self.spi_first = false;
            self.spi_read = b & 0x80 != 0;
            self.reg = b & 0x7f;
            return 0xff;
        }
        if (self.spi_read) {
            const v = self.readReg(self.reg);
            self.reg +%= 1;
            return v;
        }
        self.writeReg(self.reg, b);
        self.reg +%= 1;
        return 0xff;
    }

    pub fn spiDevice(self: *Mpu) spi_bus.Device {
        return spi_bus.Device.of(Mpu, self);
    }
};

/// One byte of a 16-bit reading, the high one first.
fn byteOf(reading: i16, high: bool) u8 {
    const u: u16 = @bitCast(reading);
    return @truncate(if (high) u >> 8 else u);
}

test "an MPU-6050 reads back what it was set to, once it is awake" {
    var s: Mpu = .{ .milli_g = .{ -250, 500, 1000 }, .centi_dps = .{ 1000, -2000, 50 }, .centi_celsius = 2134 };
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x68) and !d.acks(0x69));

    // Its name, whether it is awake or not
    d.start(0x68, false);
    _ = d.write(0x75);
    d.start(0x68, true);
    try std.testing.expectEqual(@as(?u8, 0x68), d.read(true));
    d.stop();

    // Asleep, it measures nothing
    try std.testing.expect(s.asleep());
    try std.testing.expectEqual(@as(u8, 0), s.readReg(0x3b));

    // Reset, then awake, as the example does it
    d.start(0x68, false);
    for ([_]u8{ 0x6b, 0x80 }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(s.asleep());
    d.start(0x68, false);
    for ([_]u8{ 0x6b, 0x00 }) |b| _ = d.write(b);
    d.stop();
    try std.testing.expect(!s.asleep());

    // The acceleration, at the ±2 g it starts at: 16384 of them to a g
    d.start(0x68, false);
    _ = d.write(0x3b);
    d.start(0x68, true);
    var buf: [6]u8 = undefined;
    for (&buf) |*b| b.* = d.read(false).?;
    d.stop();
    try std.testing.expectEqual(@as(i16, -4096), std.mem.readInt(i16, buf[0..2], .big));
    try std.testing.expectEqual(@as(i16, 8192), std.mem.readInt(i16, buf[2..4], .big));
    try std.testing.expectEqual(@as(i16, 16384), std.mem.readInt(i16, buf[4..6], .big));

    // The rotation, at ±250 degrees per second: 131 to a degree
    d.start(0x68, false);
    _ = d.write(0x43);
    d.start(0x68, true);
    for (&buf) |*b| b.* = d.read(false).?;
    d.stop();
    try std.testing.expectEqual(@as(i16, 1310), std.mem.readInt(i16, buf[0..2], .big));
    try std.testing.expectEqual(@as(i16, -2620), std.mem.readInt(i16, buf[2..4], .big));
    try std.testing.expectEqual(@as(i16, 65), std.mem.readInt(i16, buf[4..6], .big));

    // The temperature, as the datasheet's formula reads it back
    d.start(0x68, false);
    _ = d.write(0x41);
    d.start(0x68, true);
    const t = std.mem.readInt(i16, &[_]u8{ d.read(false).?, d.read(true).? }, .big);
    d.stop();
    const centi: i32 = @divTrunc(@as(i32, t) * 10_000, 34000) + 3653;
    try std.testing.expect(centi >= 2133 and centi <= 2135);
}

test "the full-scale range it is set to is the scale of its readings" {
    var s: Mpu = .{ .milli_g = .{ 1000, 0, 0 }, .centi_dps = .{ 10000, 0, 0 }, .pwr_mgmt_1 = 0 };
    try std.testing.expectEqual(@as(i32, 2000), s.accelRangeMilliG());
    try std.testing.expectEqual(@as(i32, 250), s.gyroRangeDps());
    try std.testing.expectEqual(@as(u8, 0x40), s.readReg(0x3b)); // 16384, high byte

    // ±16 g and ±2000 degrees per second: an eighth and a sixteenth of the reading
    s.writeReg(0x1c, 3 << 3);
    s.writeReg(0x1b, 3 << 3);
    try std.testing.expectEqual(@as(i32, 16000), s.accelRangeMilliG());
    try std.testing.expectEqual(@as(i32, 2000), s.gyroRangeDps());
    try std.testing.expectEqual(@as(u8, 0x08), s.readReg(0x3b)); // 2048
    try std.testing.expectEqual(@as(i16, 1640), std.mem.readInt(i16, &[_]u8{ s.readReg(0x43), s.readReg(0x44) }, .big));

    // More than the range reads as far as it goes, and no further
    s.milli_g = .{ 20000, 0, 0 };
    try std.testing.expectEqual(@as(i16, 32767), std.mem.readInt(i16, &[_]u8{ s.readReg(0x3b), s.readReg(0x3c) }, .big));
}

test "over SPI an MPU-9250 answers with its own name" {
    var s: Mpu = .{ .variant = .mpu9250, .milli_g = .{ 0, 0, 1000 } };
    const d = s.spiDevice();

    d.select(true);
    _ = d.transfer(0x75 | 0x80, 8);
    try std.testing.expectEqual(@as(u16, 0x71), d.transfer(0, 8));
    d.select(false);

    // Awake, and then a burst read of the acceleration
    d.select(true);
    _ = d.transfer(0x6b, 8);
    _ = d.transfer(0x00, 8);
    d.select(false);
    try std.testing.expect(!s.asleep());

    d.select(true);
    _ = d.transfer(0x3b | 0x80, 8);
    var buf: [6]u8 = undefined;
    for (&buf) |*b| b.* = @truncate(d.transfer(0, 8));
    d.select(false);
    try std.testing.expectEqual(@as(i16, 0), std.mem.readInt(i16, buf[0..2], .big));
    try std.testing.expectEqual(@as(i16, 16384), std.mem.readInt(i16, buf[4..6], .big));
}
