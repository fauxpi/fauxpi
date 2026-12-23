//! A Microchip MCP9808 temperature sensor on I2C, at 0x18 (one of eight its three address pins
//! pick). It reports the temperature in sixteenths of a degree, and raises the flags that say
//! whether it has passed the upper, lower or critical limit its host has set.
//!
//! Its alert pin, its shutdown mode and the hysteresis around the limits are not modelled, and
//! its resolution register is kept but changes nothing: a reading that takes no time has no
//! resolution to trade time for.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");

pub const Mcp9808 = struct {
    i2c_addr: u7 = 0x18,
    /// What it is measuring, in hundredths of a degree C.
    centi_celsius: i32 = 2500,

    config: u16 = 0,
    /// The limits, as written: a degree in quarters, in bits 12 to 2.
    upper: u16 = 0,
    lower: u16 = 0,
    critical: u16 = 0,
    resolution: u8 = 3,

    // A transfer: which register the pointer is at, how far a read has got, and what a write
    // has gathered so far
    reg: u8 = 0,
    read_pos: usize = 0,
    wrote: [2]u8 = @splat(0),
    wrote_len: usize = 0,
    expect_reg: bool = false,

    /// The temperature in sixteenths of a degree, as its registers count it.
    pub fn sixteenths(self: *const Mcp9808) i32 {
        return @divTrunc(self.centi_celsius * 16, 100);
    }

    /// A limit register's value in sixteenths of a degree: eleven bits of it, and its sign.
    fn limitSixteenths(reg: u16) i32 {
        const bits: i16 = @bitCast(reg << 3);
        return @as(i32, bits) >> 3;
    }

    /// The ambient temperature register: the reading, and the flags for the limits it has
    /// passed.
    pub fn ambient(self: *const Mcp9808) u16 {
        const t = self.sixteenths();
        var v: u16 = @as(u13, @truncate(@as(u32, @bitCast(t))));
        if (t >= limitSixteenths(self.critical)) v |= 0x8000;
        if (t > limitSixteenths(self.upper)) v |= 0x4000;
        if (t < limitSixteenths(self.lower)) v |= 0x2000;
        return v;
    }

    pub fn readReg(self: *const Mcp9808, reg: u8) u16 {
        return switch (reg) {
            0x01 => self.config,
            0x02 => self.upper,
            0x03 => self.lower,
            0x04 => self.critical,
            0x05 => self.ambient(),
            0x06 => 0x0054, // Microchip
            0x07 => 0x0400, // An MCP9808
            0x08 => self.resolution,
            else => 0,
        };
    }

    pub fn writeReg(self: *Mcp9808, reg: u8, v: u16) void {
        switch (reg) {
            0x01 => self.config = v,
            // The limits hold whole quarters of a degree, and nothing below them
            0x02 => self.upper = v & 0x1ffc,
            0x03 => self.lower = v & 0x1ffc,
            0x04 => self.critical = v & 0x1ffc,
            0x08 => self.resolution = @truncate(v),
            else => {},
        }
    }

    // ---- I2C: a write names the register the pointer goes to and then fills it; a read takes
    // the register the pointer is at, most significant byte first ----

    pub fn i2cAcks(self: *Mcp9808, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Mcp9808, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
        self.read_pos = 0;
        if (!is_read) self.wrote_len = 0;
    }
    pub fn i2cWrite(self: *Mcp9808, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else if (self.wrote_len < self.wrote.len) {
            self.wrote[self.wrote_len] = byte;
            self.wrote_len += 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Mcp9808, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg);
        // The resolution register is the only one byte wide
        const byte: u8 = if (self.reg == 0x08)
            @truncate(v)
        else if (self.read_pos % 2 == 0)
            @truncate(v >> 8)
        else
            @truncate(v);
        self.read_pos += 1;
        return byte;
    }
    pub fn i2cStop(self: *Mcp9808) void {
        if (self.wrote_len == 1) {
            self.writeReg(self.reg, self.wrote[0]);
        } else if (self.wrote_len == 2) {
            self.writeReg(self.reg, (@as(u16, self.wrote[0]) << 8) | self.wrote[1]);
        }
        self.wrote_len = 0;
    }

    pub fn i2cDevice(self: *Mcp9808) i2c_bus.Device {
        return i2c_bus.Device.of(Mcp9808, self);
    }
};

fn write16(d: i2c_bus.Device, reg: u8, v: u16) void {
    d.start(0x18, false);
    for ([_]u8{ reg, @truncate(v >> 8), @truncate(v) }) |b| _ = d.write(b);
    d.stop();
}

fn read16(d: i2c_bus.Device, reg: u8) u16 {
    d.start(0x18, false);
    _ = d.write(reg);
    d.start(0x18, true);
    const hi = d.read(false).?;
    const lo = d.read(true).?;
    d.stop();
    return (@as(u16, hi) << 8) | lo;
}

test "an MCP9808 reports the temperature in sixteenths, with the limits it has passed" {
    var s: Mcp9808 = .{ .centi_celsius = 2500 };
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x18) and !d.acks(0x19));

    try std.testing.expectEqual(@as(u16, 0x0054), read16(d, 0x06));
    try std.testing.expectEqual(@as(u16, 0x0400), read16(d, 0x07));

    // The example's limits: 30, 20 and 40 degrees
    write16(d, 0x02, 0x01e0);
    write16(d, 0x03, 0x0140);
    write16(d, 0x04, 0x0280);

    // 25 degrees is between the limits, so no flag is raised
    var t = read16(d, 0x05);
    try std.testing.expectEqual(@as(u16, 0), t & 0xe000);
    try std.testing.expectEqual(@as(u16, 25 * 16), t & 0x1fff);
    // The example's own way of reading it: the upper byte in sixteens, the lower in sixteenths
    try std.testing.expectEqual(@as(f32, 25), @as(f32, @floatFromInt((t & 0x1f00) >> 8)) * 16 + @as(f32, @floatFromInt(t & 0xff)) / 16);

    // Above the upper limit, and then above the critical one as well
    s.centi_celsius = 3500;
    t = read16(d, 0x05);
    try std.testing.expectEqual(@as(u16, 0x4000), t & 0xe000);
    s.centi_celsius = 4500;
    t = read16(d, 0x05);
    try std.testing.expectEqual(@as(u16, 0xc000), t & 0xe000);

    // Below the lower limit, and below freezing, where the reading runs backwards from zero
    s.centi_celsius = -1000;
    t = read16(d, 0x05);
    try std.testing.expectEqual(@as(u16, 0x2000), t & 0xe000);
    // The datasheet's own way of reading a reading below zero, which gives how far below
    const whole: u8 = @truncate((t & 0x1f00) >> 8);
    try std.testing.expect(whole & 0x10 != 0);
    try std.testing.expectEqual(@as(f32, 10), 256 - (@as(f32, @floatFromInt(whole & 0x0f)) * 16 + @as(f32, @floatFromInt(t & 0xff)) / 16));
}
