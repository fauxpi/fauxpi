//! A Texas Instruments INA current and power monitor on I2C (at 0x40, or one of 15 others its two
//! address pins pick): an INA219, an INA228, an INA237 or an INA260. Each watches the same thing —
//! a bus voltage, and the current through the shunt resistor it is wired across — and reports it
//! in the registers and at the scale of its own datasheet, working the current and the power out
//! of the shunt's voltage and the calibration the host has written, as the chip does.
//!
//! An INA260 measures through a shunt of its own, so it needs no calibration; the others are
//! wired across one, and a breakout's usual value is what each starts with.
//!
//! Its measurements take no time: every read of its registers sees a fresh one. An INA228's
//! energy and charge accumulate over time, which a device with no clock of its own cannot do, so
//! they read as nothing. Alerts, averaging and conversion times are not modelled either: the
//! readings are steady, so averaging them would settle on them anyway.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");

/// Which of them it is.
pub const Variant = enum {
    ina219,
    ina228,
    ina237,
    ina260,

    /// The shunt a breakout of it carries, in microhms: an INA260's is inside the chip.
    pub fn shuntMicroOhms(v: Variant) i32 {
        return switch (v) {
            .ina219 => 100_000, // 0.1 ohm
            .ina228, .ina237 => 15_000, // 15 milliohms
            .ina260 => 2_000, // 2 milliohms, its own
        };
    }

    /// Whether the host's calibration is what turns the shunt's voltage into a current.
    pub fn needsCalibration(v: Variant) bool {
        return v != .ina260;
    }

    /// How many bytes a register of it holds.
    pub fn regBytes(v: Variant, reg: u8) usize {
        return switch (v) {
            .ina228 => switch (reg) {
                0x04, 0x05, 0x07, 0x08 => 3, // The 20-bit measurements, and the power
                0x09, 0x0a => 5, // Energy and charge
                else => 2,
            },
            .ina237 => switch (reg) {
                0x08 => 3, // Power
                else => 2,
            },
            else => 2,
        };
    }
};

pub const Ina = struct {
    variant: Variant = .ina219,
    i2c_addr: u7 = 0x40,
    /// What it is watching: millivolts on the bus, milliamps through the shunt, and (where it
    /// has a thermometer) hundredths of a degree C.
    milli_volts: i32 = 12_000,
    milli_amps: i32 = 100,
    centi_celsius: i32 = 2500,
    /// The shunt it is wired across, in microhms.
    shunt_micro_ohms: i32 = 100_000,

    config: u16 = 0,
    adc_config: u16 = 0,
    /// The INA219's calibration register, and the others' SHUNT_CAL.
    calibration: u16 = 0,

    // A transfer: the register pointer, how far a read of it has got, and the bytes of a write
    reg: u8 = 0,
    read_pos: usize = 0,
    wrote: [4]u8 = @splat(0),
    wrote_len: usize = 0,
    expect_reg: bool = false,

    fn reset(self: *Ina) void {
        self.config = 0;
        self.adc_config = 0;
        self.calibration = 0;
    }

    /// Whether it is measuring the shunt at the finer of its two ranges.
    fn fineRange(self: *const Ina) bool {
        return switch (self.variant) {
            .ina228, .ina237 => self.config & 0x0010 != 0,
            else => false,
        };
    }

    /// How much finer: four times, at the finer range.
    fn rangeScale(self: *const Ina) i64 {
        return if (self.fineRange()) 4 else 1;
    }

    /// The voltage across the shunt, in nanovolts (milliamps through microhms).
    pub fn shuntNanoVolts(self: *const Ina) i64 {
        return @as(i64, self.milli_amps) * self.shunt_micro_ohms;
    }

    /// What the load is taking, in microwatts.
    pub fn microWatts(self: *const Ina) i64 {
        return @as(i64, self.milli_volts) * self.milli_amps;
    }

    /// What its current register reads: the shunt's voltage, as the calibration scales it.
    fn currentReading(self: *const Ina) i64 {
        const cal: i64 = self.calibration;
        return switch (self.variant) {
            // Current = Shunt Voltage Register × Calibration / 4096
            .ina219 => if (cal == 0) 0 else @divTrunc(self.rawShunt() * cal, 4096),
            // 1.25 mA for each LSB, through the shunt the chip carries
            .ina260 => @divTrunc(@as(i64, self.milli_amps) * 4, 5),
            // The current LSB that SHUNT_CAL stands for, as the datasheet works it out
            .ina237 => if (cal == 0) 0 else @divTrunc(@as(i64, self.milli_amps) * self.shunt_micro_ohms * 8192 * self.rangeScale(), 10_000 * cal),
            .ina228 => if (cal == 0) 0 else @divTrunc(@as(i64, self.milli_amps) * self.shunt_micro_ohms * 131_072 * self.rangeScale(), 10_000 * cal),
        };
    }

    /// What its power register reads.
    fn powerReading(self: *const Ina) i64 {
        const cal: i64 = self.calibration;
        return switch (self.variant) {
            // Power = Current Register × Bus Voltage Register / 5000
            .ina219 => @divTrunc(self.currentReading() * @divTrunc(@as(i64, self.milli_volts), 4), 5000),
            // 10 mW for each LSB
            .ina260 => @divTrunc(self.microWatts(), 10_000),
            // Both work out the same way from their current LSB, at a fifth and at 3.2 of it
            .ina237, .ina228 => if (cal == 0) 0 else @divTrunc(self.microWatts() * self.shunt_micro_ohms * 4096 * self.rangeScale(), 1_000_000 * cal),
        };
    }

    /// What its shunt voltage register reads.
    fn rawShunt(self: *const Ina) i64 {
        const nv = self.shuntNanoVolts();
        return switch (self.variant) {
            .ina219 => @divTrunc(nv, 10_000), // 10 microvolts for each LSB
            .ina237 => @divTrunc(nv, @as(i64, if (self.fineRange()) 1250 else 5000)),
            // 312.5 nV for each LSB, or 78.125 nV at the finer range: in eighths of a nanovolt
            .ina228 => @divTrunc(nv * 8, @as(i64, if (self.fineRange()) 625 else 2500)),
            .ina260 => 0, // It does not report the voltage across its own shunt
        };
    }

    /// What its bus voltage register reads.
    fn rawBus(self: *const Ina) i64 {
        const mv: i64 = self.milli_volts;
        return switch (self.variant) {
            // 4 mV for each LSB, three bits up, and the conversion-ready flag below it
            .ina219 => (@divTrunc(mv, 4) << 3) | 0x02,
            .ina260 => @divTrunc(mv * 4, 5), // 1.25 mV for each LSB
            .ina237 => @divTrunc(mv * 8, 25), // 3.125 mV for each LSB
            .ina228 => @divTrunc(mv * 8_000_000, 1_562_500), // 195.3125 microvolts for each LSB
        };
    }

    /// What its thermometer reads, where it has one.
    fn rawTemperature(self: *const Ina) i64 {
        const centi: i64 = self.centi_celsius;
        return switch (self.variant) {
            // 125 m degrees for each LSB, in the top 12 bits of the register
            .ina237 => @divTrunc(centi * 2, 25) << 4,
            .ina228 => @divTrunc(centi * 128, 100), // 7.8125 m degrees for each LSB
            else => 0,
        };
    }

    /// The value of a register, as many bits wide as it holds.
    pub fn readReg(self: *const Ina, reg: u8) i64 {
        return switch (self.variant) {
            .ina219 => switch (reg) {
                0x00 => self.config,
                0x01 => self.rawShunt(),
                0x02 => self.rawBus(),
                0x03 => self.powerReading(),
                0x04 => self.currentReading(),
                0x05 => self.calibration,
                else => 0,
            },
            .ina260 => switch (reg) {
                0x00 => self.config,
                0x01 => self.currentReading(),
                0x02 => self.rawBus(),
                0x03 => self.powerReading(),
                0xfe => 0x5449, // Manufacturer: "TI"
                0xff => 0x2270, // Die
                else => 0,
            },
            // The INA228 and the INA237 share a register map, bar the widths and the accumulators
            .ina228, .ina237 => switch (reg) {
                0x00 => self.config,
                0x01 => self.adc_config,
                0x02 => self.calibration,
                0x04 => if (self.variant == .ina228) self.rawShunt() << 4 else self.rawShunt(),
                0x05 => if (self.variant == .ina228) self.rawBus() << 4 else self.rawBus(),
                0x06 => self.rawTemperature(),
                0x07 => if (self.variant == .ina228) self.currentReading() << 4 else self.currentReading(),
                0x08 => self.powerReading(),
                // Energy and charge are accumulated over time, which it cannot do
                0x09, 0x0a => 0,
                // No alert has gone off, and a conversion it takes no time over is always ready
                0x0b => 0x0002,
                0xfe => 0x5449,
                0xff => if (self.variant == .ina228) 0x2281 else 0x2371,
                else => 0,
            },
        };
    }

    pub fn writeReg(self: *Ina, reg: u8, v: u16) void {
        switch (self.variant) {
            .ina219 => switch (reg) {
                0x00 => if (v & 0x8000 != 0) self.reset() else {
                    self.config = v;
                },
                0x05 => self.calibration = v,
                else => {},
            },
            .ina260 => switch (reg) {
                0x00 => if (v & 0x8000 != 0) self.reset() else {
                    self.config = v;
                },
                else => {},
            },
            .ina228, .ina237 => switch (reg) {
                0x00 => if (v & 0x8000 != 0) self.reset() else {
                    self.config = v;
                },
                0x01 => self.adc_config = v,
                0x02 => self.calibration = v,
                else => {},
            },
        }
    }

    /// One byte of a register, the most significant first.
    fn regByte(self: *const Ina, reg: u8, i: usize) u8 {
        const n = self.variant.regBytes(reg);
        if (i >= n) return 0;
        const v: u64 = @bitCast(self.readReg(reg));
        const shift: u6 = @intCast((n - 1 - i) * 8);
        return @truncate(v >> shift);
    }

    // ---- I2C: a write is the register pointer and then the bytes to put in it; a read is of
    // the register the pointer is at ----

    pub fn i2cAcks(self: *Ina, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Ina, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
        self.read_pos = 0;
        if (!is_read) self.wrote_len = 0;
    }
    pub fn i2cWrite(self: *Ina, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else if (self.wrote_len < self.wrote.len) {
            self.wrote[self.wrote_len] = byte;
            self.wrote_len += 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Ina, last: bool) ?u8 {
        _ = last;
        const v = self.regByte(self.reg, self.read_pos);
        self.read_pos += 1;
        return v;
    }
    pub fn i2cStop(self: *Ina) void {
        // The bytes written to a register take effect as one, at the end of the transfer
        if (self.wrote_len >= 2) {
            self.writeReg(self.reg, (@as(u16, self.wrote[0]) << 8) | self.wrote[1]);
        }
        self.wrote_len = 0;
    }

    pub fn i2cDevice(self: *Ina) i2c_bus.Device {
        return i2c_bus.Device.of(Ina, self);
    }
};

/// Reads a register over I2C, as the examples do: the pointer, then a read of as many bytes.
fn read(d: i2c_bus.Device, addr: u7, reg: u8, buf: []u8) void {
    d.start(addr, false);
    _ = d.write(reg);
    d.start(addr, true);
    for (buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();
}

fn write16(d: i2c_bus.Device, addr: u7, reg: u8, v: u16) void {
    d.start(addr, false);
    for ([_]u8{ reg, @truncate(v >> 8), @truncate(v) }) |b| _ = d.write(b);
    d.stop();
}

test "an INA219 works the current out of the shunt's voltage and the host's calibration" {
    // 12 V and 100 mA through the 0.1 ohm shunt an Adafruit breakout carries: 10 mV across it
    var s: Ina = .{ .variant = .ina219, .milli_volts = 12_000, .milli_amps = 100 };
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x40) and !d.acks(0x41));

    write16(d, 0x40, 0x00, 0x06ef); // Its configuration, as the example sets it
    write16(d, 0x40, 0x05, 4096); // 0.1 mA for each LSB of the current
    try std.testing.expectEqual(@as(u16, 0x06ef), s.config);
    try std.testing.expectEqual(@as(u16, 4096), s.calibration);

    var buf: [2]u8 = undefined;
    read(d, 0x40, 0x01, &buf);
    // 10 mV at 10 microvolts for each LSB
    try std.testing.expectEqual(@as(i16, 1000), std.mem.readInt(i16, &buf, .big));
    read(d, 0x40, 0x02, &buf);
    const bus = std.mem.readInt(u16, &buf, .big);
    try std.testing.expectEqual(@as(u16, 12_000 / 4), bus >> 3);
    read(d, 0x40, 0x04, &buf);
    // 100 mA at 0.1 mA for each LSB
    try std.testing.expectEqual(@as(i16, 1000), std.mem.readInt(i16, &buf, .big));
    read(d, 0x40, 0x03, &buf);
    // 1.2 W at 2 mW for each LSB
    try std.testing.expectEqual(@as(i16, 600), std.mem.readInt(i16, &buf, .big));

    // Reset, and it has forgotten its calibration
    write16(d, 0x40, 0x00, 0x8000);
    try std.testing.expectEqual(@as(u16, 0), s.calibration);
}

test "an INA260 measures through its own shunt, with no calibration to write" {
    var s: Ina = .{ .variant = .ina260, .milli_volts = 5000, .milli_amps = 250, .shunt_micro_ohms = 2000 };
    const d = s.i2cDevice();
    var buf: [2]u8 = undefined;

    read(d, 0x40, 0x01, &buf);
    // 250 mA at 1.25 mA for each LSB
    try std.testing.expectEqual(@as(i16, 200), std.mem.readInt(i16, &buf, .big));
    read(d, 0x40, 0x02, &buf);
    // 5 V at 1.25 mV for each LSB
    try std.testing.expectEqual(@as(u16, 4000), std.mem.readInt(u16, &buf, .big));
    read(d, 0x40, 0x03, &buf);
    // 1.25 W at 10 mW for each LSB
    try std.testing.expectEqual(@as(u16, 125), std.mem.readInt(u16, &buf, .big));
    read(d, 0x40, 0xfe, &buf);
    try std.testing.expectEqualStrings("TI", &buf);
}

test "an INA237 reports at the range it is put in, and its own temperature" {
    // The example's: a 15 milliohm shunt, 250 mA at most, at the finer of the two ranges
    var s: Ina = .{ .variant = .ina237, .milli_volts = 3300, .milli_amps = 200, .shunt_micro_ohms = 15_000, .centi_celsius = 3050 };
    const d = s.i2cDevice();
    // SHUNT_CAL = 819.2e6 × (0.25 A / 32768) × 0.015 ohm × 4, as the datasheet has it
    const shunt_cal: u16 = @intFromFloat(819.2e6 * (0.25 / 32768.0) * 0.015 * 4);

    write16(d, 0x40, 0x00, 0x0010); // ADCRANGE: ±40.96 mV
    write16(d, 0x40, 0x02, shunt_cal);

    var buf: [2]u8 = undefined;
    // 200 mA through 15 milliohms is 3 mV, at 1.25 microvolts for each LSB
    read(d, 0x40, 0x04, &buf);
    try std.testing.expectEqual(@as(i16, 2400), std.mem.readInt(i16, &buf, .big));
    // 3.3 V at 3.125 mV for each LSB
    read(d, 0x40, 0x05, &buf);
    try std.testing.expectEqual(@as(u16, 1056), std.mem.readInt(u16, &buf, .big));
    // 30.5 degrees at 125 m degrees for each LSB, in the top 12 bits
    read(d, 0x40, 0x06, &buf);
    try std.testing.expectEqual(@as(i16, 244), std.mem.readInt(i16, &buf, .big) >> 4);
    // Its power register is three bytes wide
    var p: [3]u8 = undefined;
    read(d, 0x40, 0x08, &p);
    try std.testing.expect(std.mem.readInt(u24, &p, .big) > 0);
}

test "an INA228 reads 20 bits of shunt voltage, and nothing of what it has not accumulated" {
    var s: Ina = .{ .variant = .ina228, .milli_volts = 12_000, .milli_amps = 50, .shunt_micro_ohms = 15_000 };
    const d = s.i2cDevice();
    var buf: [3]u8 = undefined;

    // 50 mA through 15 milliohms is 750 microvolts, at 312.5 nV for each LSB: 2400, four bits up
    read(d, 0x40, 0x04, &buf);
    try std.testing.expectEqual(@as(u24, 2400), std.mem.readInt(u24, &buf, .big) >> 4);
    // 12 V at 195.3125 microvolts for each LSB
    read(d, 0x40, 0x05, &buf);
    try std.testing.expectEqual(@as(u24, 61440), std.mem.readInt(u24, &buf, .big) >> 4);

    // Four times finer, and the reading is four times as big
    write16(d, 0x40, 0x00, 0x0010);
    read(d, 0x40, 0x04, &buf);
    try std.testing.expectEqual(@as(u24, 9600), std.mem.readInt(u24, &buf, .big) >> 4);

    // Energy and charge are five bytes wide, and hold nothing
    var acc: [5]u8 = undefined;
    read(d, 0x40, 0x09, &acc);
    try std.testing.expectEqualSlices(u8, &@as([5]u8, @splat(0)), &acc);

    // A conversion it takes no time over is ready as soon as it is asked for
    var diag: [2]u8 = undefined;
    read(d, 0x40, 0x0b, &diag);
    try std.testing.expectEqual(@as(u16, 0x0002), std.mem.readInt(u16, &diag, .big));
}
