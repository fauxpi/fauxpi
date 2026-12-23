//! A Bosch BMP280 temperature and pressure sensor, or the BME280 that measures humidity too, on
//! I2C (at 0x76, or 0x77 with SDO high) or SPI: it reads a set temperature, pressure and humidity,
//! as the raw readings that its calibration (the datasheet's example values) turns back into them.
//!
//! The two chips are the same but for the humidity: the BME280 answers with its own chip ID, has
//! its humidity calibration at 0xa1 and 0xe1 and its oversampling at 0xf2, and measures into two
//! registers of its own.
//!
//! Its measurements take no time: in normal mode each read of its data registers sees a fresh one,
//! and a forced measurement is ready at once. Its IIR filter is not modelled (the readings are
//! steady, so it would settle on them anyway).

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const spi_bus = @import("spi_bus.zig");

pub const chip_id = 0x58;
pub const bme280_chip_id = 0x60;

/// Which of the two it is.
pub const Variant = enum {
    bmp280,
    bme280,

    pub fn chipId(v: Variant) u8 {
        return switch (v) {
            .bmp280 => chip_id,
            .bme280 => bme280_chip_id,
        };
    }

    pub fn measuresHumidity(v: Variant) bool {
        return v == .bme280;
    }
};

/// The datasheet's example calibration (section 3.12).
const calib = struct {
    const t1: i64 = 27504;
    const t2: i64 = 26435;
    const t3: i64 = -1000;
    const p1: i64 = 36477;
    const p2: i64 = -10685;
    const p3: i64 = 3024;
    const p4: i64 = 2855;
    const p5: i64 = 140;
    const p6: i64 = -7;
    const p7: i64 = 15500;
    const p8: i64 = -14600;
    const p9: i64 = 6000;
};

/// The humidity calibration of a BME280: the datasheet has no worked example for it, so these
/// are a real part's, in the range the datasheet gives for each.
const calib_h = struct {
    const h1: i64 = 75;
    const h2: i64 = 362;
    const h3: i64 = 0;
    const h4: i64 = 302;
    const h5: i64 = 50;
    const h6: i64 = 30;
};

/// What a skipped measurement reads as.
const skipped: u32 = 0x80000;

/// What a skipped humidity measurement reads as.
const skipped_h: u16 = 0x8000;

pub const Bmp280 = struct {
    variant: Variant = .bmp280,
    i2c_addr: u7 = 0x76,
    /// What it measures: hundredths of a degree C, pascals, and hundredths of a percent of
    /// relative humidity (a BME280 only).
    centi_celsius: i32 = 2500,
    pascals: u32 = 101325,
    centi_percent_rh: u16 = 4500,

    ctrl_meas: u8 = 0,
    ctrl_hum: u8 = 0,
    config: u8 = 0,
    /// The last measurement: 20-bit raw readings, and a 16-bit one for the humidity.
    adc_t: u32 = skipped,
    adc_p: u32 = skipped,
    adc_h: u16 = skipped_h,

    // A transfer: the register it is at, and (writing) whether the next byte is a register address
    reg: u8 = 0,
    expect_reg: bool = false,
    spi_byte: u8 = 0,
    spi_first: bool = false,
    spi_read: bool = false,

    fn reset(self: *Bmp280) void {
        self.ctrl_meas = 0;
        self.ctrl_hum = 0;
        self.config = 0;
        self.adc_t = skipped;
        self.adc_p = skipped;
        self.adc_h = skipped_h;
    }

    pub fn mode(self: *const Bmp280) u2 {
        return @truncate(self.ctrl_meas);
    }

    /// Takes a measurement at the oversampling ctrl_meas sets (skipped if 0): x1 is 16 bits, each
    /// doubling one more.
    fn measure(self: *Bmp280) void {
        const osrs_t: u3 = @truncate(self.ctrl_meas >> 5);
        const osrs_p: u3 = @truncate(self.ctrl_meas >> 2);
        const t = rawTemperature(self.centi_celsius);
        self.adc_t = resolve(t, osrs_t);
        self.adc_p = resolve(rawPressure(self.pascals, fineTemperature(t)), osrs_p);
        // A BMP280 has no humidity to measure, and a BME280 skips it until it is asked for
        const osrs_h: u3 = @truncate(self.ctrl_hum);
        self.adc_h = if (!self.variant.measuresHumidity() or osrs_h == 0)
            skipped_h
        else
            rawHumidity(self.centi_percent_rh, fineTemperature(t));
    }

    fn resolve(raw: u32, osrs: u3) u32 {
        if (osrs == 0) return skipped;
        const bits: u5 = @min(20, 15 + @as(u5, osrs));
        return raw & ~((@as(u32, 1) << (20 - bits)) - 1);
    }

    pub fn readReg(self: *Bmp280, reg: u8) u8 {
        // Normal mode: a read of the data registers is of the latest measurement
        if (reg == 0xf7 and self.mode() == 3) self.measure();
        if (self.variant.measuresHumidity()) switch (reg) {
            0xa1 => return @truncate(@as(u64, @bitCast(calib_h.h1))),
            0xe1...0xe7 => return calibHumidityByte(reg - 0xe1),
            0xf2 => return self.ctrl_hum,
            0xfd => return @truncate(self.adc_h >> 8),
            0xfe => return @truncate(self.adc_h),
            else => {},
        };
        return switch (reg) {
            0x88...0x9f => calibByte(reg - 0x88),
            0xd0 => self.variant.chipId(),
            0xf3 => 0, // not measuring or copying its NVM
            0xf4 => self.ctrl_meas,
            0xf5 => self.config,
            0xf7 => @truncate(self.adc_p >> 12),
            0xf8 => @truncate(self.adc_p >> 4),
            0xf9 => @truncate(self.adc_p << 4),
            0xfa => @truncate(self.adc_t >> 12),
            0xfb => @truncate(self.adc_t >> 4),
            0xfc => @truncate(self.adc_t << 4),
            else => 0,
        };
    }

    pub fn writeReg(self: *Bmp280, reg: u8, v: u8) void {
        switch (reg) {
            0xe0 => if (v == 0xb6) self.reset(),
            // Set before the mode is, and taken up by the measurement that follows
            0xf2 => if (self.variant.measuresHumidity()) {
                self.ctrl_hum = v & 0x07;
            },
            0xf4 => {
                self.ctrl_meas = v;
                // Forced mode: one measurement, then asleep again
                if (self.mode() == 1 or self.mode() == 2) {
                    self.measure();
                    self.ctrl_meas &= 0xfc;
                } else if (self.mode() == 3) self.measure();
            },
            0xf5 => self.config = v & 0xfd,
            else => {},
        }
    }

    // ---- I2C: a write is a register address and then (register, value) pairs; a read goes on
    // from the register address ----

    pub fn i2cAcks(self: *Bmp280, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Bmp280, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
    }
    pub fn i2cWrite(self: *Bmp280, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
        } else {
            self.writeReg(self.reg, byte);
        }
        self.expect_reg = !self.expect_reg;
        return true;
    }
    pub fn i2cRead(self: *Bmp280, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg);
        self.reg +%= 1;
        return v;
    }
    pub fn i2cStop(self: *Bmp280) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Bmp280) i2c_bus.Device {
        return i2c_bus.Device.of(Bmp280, self);
    }

    // ---- SPI (modes 0 and 3): the control byte's bit 7 says read, the rest is the register
    // (bit 7 of it is set); writes are (control byte, value) pairs ----

    pub fn spiSelect(self: *Bmp280, selected: bool) void {
        if (selected) self.spi_first = true;
    }
    pub fn spiTransfer(self: *Bmp280, out: u16, bits: u5) u16 {
        if (bits != 8) return 0xffff;
        const b: u8 = @truncate(out);
        if (self.spi_first) {
            self.spi_first = false;
            self.spi_read = b & 0x80 != 0;
            self.reg = b | 0x80;
            return 0xff;
        }
        if (self.spi_read) {
            const v = self.readReg(self.reg);
            self.reg +%= 1;
            return v;
        }
        self.writeReg(self.reg, b);
        self.spi_first = true;
        return 0xff;
    }

    pub fn spiDevice(self: *Bmp280) spi_bus.Device {
        return spi_bus.Device.of(Bmp280, self);
    }
};

fn calibHumidityByte(i: u8) u8 {
    const h2: u16 = @bitCast(@as(i16, @truncate(calib_h.h2)));
    const h4: u16 = @bitCast(@as(i16, @truncate(calib_h.h4)));
    const h5: u16 = @bitCast(@as(i16, @truncate(calib_h.h5)));
    return switch (i) {
        0 => @truncate(h2), // 0xe1
        1 => @truncate(h2 >> 8), // 0xe2
        2 => @truncate(@as(u64, @bitCast(calib_h.h3))), // 0xe3
        3 => @truncate(h4 >> 4), // 0xe4: H4's top 8 bits
        4 => @truncate((h4 & 0x0f) | (h5 << 4)), // 0xe5: H4's bottom 4, then H5's
        5 => @truncate(h5 >> 4), // 0xe6: H5's top 8 bits
        6 => @truncate(@as(u64, @bitCast(calib_h.h6))), // 0xe7
        else => 0,
    };
}

fn calibByte(i: u8) u8 {
    const words = [12]i64{ calib.t1, calib.t2, calib.t3, calib.p1, calib.p2, calib.p3, calib.p4, calib.p5, calib.p6, calib.p7, calib.p8, calib.p9 };
    const w: u16 = @bitCast(@as(i16, @truncate(words[i / 2])));
    return @truncate(if (i % 2 == 0) w else w >> 8);
}

// ---- The datasheet's compensation (its 32-bit integer version), and its inverse ----

fn fineTemperature(adc_t: u32) i64 {
    const a: i64 = adc_t;
    const var1 = (((a >> 3) - (calib.t1 << 1)) * calib.t2) >> 11;
    const d = (a >> 4) - calib.t1;
    const var2 = (((d * d) >> 12) * calib.t3) >> 14;
    return var1 + var2;
}

/// Hundredths of a degree C.
pub fn compensateTemperature(adc_t: u32) i32 {
    return @intCast((fineTemperature(adc_t) * 5 + 128) >> 8);
}

/// Pascals.
pub fn compensatePressure(adc_p: u32, t_fine: i64) u32 {
    var var1 = (t_fine >> 1) - 64000;
    var var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * calib.p6;
    var2 = var2 + ((var1 * calib.p5) << 1);
    var2 = (var2 >> 2) + (calib.p4 << 16);
    var1 = (((calib.p3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) + ((calib.p2 * var1) >> 1)) >> 18;
    var1 = ((32768 + var1) * calib.p1) >> 15;
    if (var1 == 0) return 0;
    var p: u32 = @truncate(@as(u64, @bitCast(((1048576 - @as(i64, adc_p)) - (var2 >> 12)) *% 3125)));
    p = if (p < 0x8000_0000) (p << 1) / @as(u32, @intCast(var1)) else (p / @as(u32, @intCast(var1))) * 2;
    const pp: i64 = p;
    var1 = (calib.p9 * (((pp >> 3) * (pp >> 3)) >> 13)) >> 12;
    var2 = ((pp >> 2) * calib.p8) >> 13;
    return @intCast(pp + ((var1 + var2 + calib.p7) >> 4));
}

/// The raw reading that compensates to `centi_celsius` (the nearest one).
fn rawTemperature(centi_celsius: i32) u32 {
    // The temperature rises with the reading
    var lo: u32 = 0;
    var hi: u32 = (1 << 20) - 1;
    while (lo < hi) {
        const mid = lo + (hi - lo) / 2;
        if (compensateTemperature(mid) < centi_celsius) lo = mid + 1 else hi = mid;
    }
    return lo;
}

/// The datasheet's humidity compensation: 1024ths of a percent of relative humidity.
pub fn compensateHumidity(adc_h: u16, t_fine: i64) u32 {
    var v: i64 = t_fine - 76800;
    v = (((((@as(i64, adc_h) << 14) - (calib_h.h4 << 20) - (calib_h.h5 * v)) + 16384) >> 15) *
        (((((((v * calib_h.h6) >> 10) * (((v * calib_h.h3) >> 11) + 32768)) >> 10) + 2097152) *
            calib_h.h2 + 8192) >> 14));
    v = v - (((((v >> 15) * (v >> 15)) >> 7) * calib_h.h1) >> 4);
    v = std.math.clamp(v, 0, 419430400);
    return @intCast(v >> 12);
}

/// The raw reading that compensates to `centi_percent_rh` at temperature `t_fine`.
fn rawHumidity(centi_percent_rh: u16, t_fine: i64) u16 {
    // 1024ths of a percent, from hundredths of one
    const want: u32 = (@as(u32, centi_percent_rh) * 1024 + 50) / 100;
    // The humidity rises with the reading
    var lo: u16 = 0;
    var hi: u16 = 0xffff;
    while (lo < hi) {
        const mid = lo + (hi - lo) / 2;
        if (compensateHumidity(mid, t_fine) < want) lo = mid + 1 else hi = mid;
    }
    return lo;
}

/// The raw reading that compensates to `pascals` at temperature `t_fine`.
fn rawPressure(pascals: u32, t_fine: i64) u32 {
    // The pressure falls as the reading rises
    var lo: u32 = 0;
    var hi: u32 = (1 << 20) - 1;
    while (lo < hi) {
        const mid = lo + (hi - lo) / 2;
        if (compensatePressure(mid, t_fine) > pascals) lo = mid + 1 else hi = mid;
    }
    return lo;
}

test "the datasheet's example compensates to 25.08 C and (with 32-bit integers) 100656 Pa" {
    const t_fine = fineTemperature(519888);
    try std.testing.expectEqual(@as(i64, 128422), t_fine);
    try std.testing.expectEqual(@as(i32, 2508), compensateTemperature(519888));
    try std.testing.expectEqual(@as(u32, 100656), compensatePressure(415148, t_fine));
}

test "over I2C it reads back what it was set to" {
    var s: Bmp280 = .{ .centi_celsius = 2134, .pascals = 98765 };
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x76) and !d.acks(0x77));
    // Its ID, and its calibration's T1
    d.start(0x76, false);
    _ = d.write(0xd0);
    d.start(0x76, true);
    try std.testing.expectEqual(@as(?u8, chip_id), d.read(true));
    d.stop();
    // Before a measurement, the readings are skipped ones
    d.start(0x76, false);
    _ = d.write(0xfa);
    d.start(0x76, true);
    try std.testing.expectEqual(@as(?u8, 0x80), d.read(false));
    d.stop();
    // Normal mode, x16 oversampling: a write of (register, value) pairs
    d.start(0x76, false);
    for ([_]u8{ 0xf5, 0x90, 0xf4, 0xb7 }) |b| _ = d.write(b);
    d.stop();
    d.start(0x76, false);
    _ = d.write(0x88);
    d.start(0x76, true);
    var cal: [24]u8 = undefined;
    for (&cal) |*b| b.* = d.read(false).?;
    d.stop();
    try std.testing.expectEqual(@as(u16, 27504), std.mem.readInt(u16, cal[0..2], .little));
    try std.testing.expectEqual(@as(i16, -14600), std.mem.readInt(i16, cal[20..22], .little));
    d.start(0x76, false);
    _ = d.write(0xf7);
    d.start(0x76, true);
    var raw: [6]u8 = undefined;
    for (&raw) |*b| b.* = d.read(false).?;
    d.stop();
    const adc_p = (@as(u32, raw[0]) << 12) | (@as(u32, raw[1]) << 4) | (raw[2] >> 4);
    const adc_t = (@as(u32, raw[3]) << 12) | (@as(u32, raw[4]) << 4) | (raw[5] >> 4);
    try std.testing.expectEqual(@as(i32, 2134), compensateTemperature(adc_t));
    const p = compensatePressure(adc_p, fineTemperature(adc_t));
    try std.testing.expect(p >= 98764 and p <= 98766);
}

test "over SPI: a read with the top bit set, writes in pairs" {
    var s: Bmp280 = .{};
    const d = s.spiDevice();
    d.select(true);
    _ = d.transfer(0x74, 8); // ctrl_meas, written: forced, x1 both
    _ = d.transfer(0x25, 8);
    d.select(false);
    d.select(true);
    _ = d.transfer(0xd0, 8);
    try std.testing.expectEqual(@as(u16, chip_id), d.transfer(0, 8));
    d.select(false);
    // Forced mode measured once, and went back to sleep
    try std.testing.expectEqual(@as(u8, 0x24), s.ctrl_meas);
    try std.testing.expect(s.adc_t != skipped and s.adc_t & 0xf == 0);
}

test "a BME280 reads back the humidity it was set to, and says which chip it is" {
    var s: Bmp280 = .{ .variant = .bme280, .centi_celsius = 2134, .centi_percent_rh = 4512 };
    const d = s.i2cDevice();

    d.start(0x76, false);
    _ = d.write(0xd0);
    d.start(0x76, true);
    try std.testing.expectEqual(@as(?u8, bme280_chip_id), d.read(true));
    d.stop();

    // Humidity oversampling first, then the mode, as the datasheet has it
    d.start(0x76, false);
    for ([_]u8{ 0xf2, 0x01, 0xf4, 0x27 }) |b| _ = d.write(b);
    d.stop();

    // Pressure, temperature and humidity come out of the one burst read
    d.start(0x76, false);
    _ = d.write(0xf7);
    d.start(0x76, true);
    var raw: [8]u8 = undefined;
    for (&raw) |*b| b.* = d.read(false).?;
    d.stop();
    const adc_t = (@as(u32, raw[3]) << 12) | (@as(u32, raw[4]) << 4) | (raw[5] >> 4);
    const adc_h = (@as(u16, raw[6]) << 8) | raw[7];
    try std.testing.expectEqual(@as(i32, 2134), compensateTemperature(adc_t));
    // 1024ths of a percent: the 45.12% it was set to, to within a step of the raw reading
    const want: u32 = (@as(u32, 4512) * 1024 + 50) / 100;
    const rh = compensateHumidity(adc_h, fineTemperature(adc_t));
    try std.testing.expect(rh >= want and rh - want <= 16);
}

test "a BMP280 has no humidity, and a BME280's calibration reads back as the datasheet packs it" {
    var plain: Bmp280 = .{};
    try std.testing.expectEqual(@as(u8, chip_id), plain.readReg(0xd0));
    plain.writeReg(0xf2, 0x01);
    plain.writeReg(0xf4, 0x27);
    try std.testing.expectEqual(@as(u8, 0), plain.readReg(0xf2));
    try std.testing.expectEqual(skipped_h, plain.adc_h);

    var s: Bmp280 = .{ .variant = .bme280 };
    try std.testing.expectEqual(@as(u8, 75), s.readReg(0xa1));
    const e4 = s.readReg(0xe4);
    const e5 = s.readReg(0xe5);
    const e6 = s.readReg(0xe6);
    try std.testing.expectEqual(@as(u16, 362), @as(u16, s.readReg(0xe1)) | (@as(u16, s.readReg(0xe2)) << 8));
    try std.testing.expectEqual(@as(i16, 302), @as(i16, @bitCast(@as(u16, e4) << 4 | (e5 & 0x0f))));
    try std.testing.expectEqual(@as(i16, 50), @as(i16, @bitCast((e5 >> 4) | (@as(u16, e6) << 4))));
    try std.testing.expectEqual(@as(u8, 30), s.readReg(0xe7));
}
