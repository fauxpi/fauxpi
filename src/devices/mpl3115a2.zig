//! An NXP MPL3115A2 altimeter and barometer on I2C, at 0x60. It measures how high it is, how
//! hard the air is pressing and how warm it is, as often as its oversampling ratio allows,
//! stacks the readings up in its 32-sample FIFO, and pulls its interrupt pin down when the FIFO
//! overflows.
//!
//! Its watermark interrupt, its pressure and altitude thresholds, its autonomous data-logging
//! and its offset registers are not modelled.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const spi_bus = @import("spi_bus.zig");
const Lines = @import("pin_lines.zig").Lines;

pub const fifo_depth = 32;
/// Each sample is three bytes of altitude or pressure, and two of temperature.
pub const sample_bytes = 5;

pub const Mpl3115a2 = struct {
    i2c_addr: u7 = 0x60,

    /// What it is measuring: centimetres above sea level, pascals, and hundredths of a degree.
    centi_metres: i32 = 4500,
    pressure_pa: i32 = 101_325,
    centi_celsius: i32 = 2300,

    /// The sea-level pressure it works its altitude out against, in pascals.
    bar_in_pa: i32 = 101_325,
    control: [5]u8 = @splat(0), // CTRL_REG1 to CTRL_REG5
    pt_data_cfg: u8 = 0,
    f_setup: u8 = 0,
    /// Whatever its interrupts have to report (INT_SOURCE).
    int_source: u8 = 0,
    /// Whether the FIFO has overflowed, which is what its interrupt is for here.
    overflowed: bool = false,

    fifo: [fifo_depth][sample_bytes]u8 = @splat(@splat(0)),
    count: usize = 0,
    /// Where a read of the FIFO has got to in the sample it is in the middle of.
    read_pos: usize = 0,
    /// When it last took a reading, on the board's clock.
    sampled_us: u64 = 0,
    sampled_any: bool = false,

    pins: ?spi_bus.Pins = null,
    int_pin: u6 = 0,

    // A transfer: which register it is at, and whether the next byte written says so
    reg: u8 = 0,
    expect_reg: bool = false,

    /// Wires its interrupt pin, which it holds high until it has something to say.
    pub fn wire(self: *Mpl3115a2, pins: spi_bus.Pins, lines: Lines) void {
        self.pins = pins;
        self.int_pin = lines.int;
        pins.drive(lines.int, true);
    }

    /// Whether it is measuring, rather than standing by.
    pub fn active(self: *const Mpl3115a2) bool {
        return self.control[0] & 0x01 != 0;
    }

    /// Whether it reports how high it is, rather than how hard the air presses.
    pub fn altimeter(self: *const Mpl3115a2) bool {
        return self.control[0] & 0x80 != 0;
    }

    /// How long a reading takes, in microseconds: 6 ms for each time it is oversampled.
    pub fn periodUs(self: *const Mpl3115a2) u64 {
        const os: u3 = @truncate((self.control[0] >> 3) & 7);
        return @as(u64, 6000) << os;
    }

    /// Whether the FIFO is taking samples at all (its mode, in F_SETUP's top two bits).
    fn fifoOn(self: *const Mpl3115a2) bool {
        return self.f_setup & 0xc0 != 0;
    }

    /// Whether it should be pulling its interrupt pin down: the FIFO has overflowed, and the
    /// host has asked for that interrupt on INT1.
    fn interrupting(self: *const Mpl3115a2) bool {
        return self.overflowed and self.control[3] & 0x40 != 0;
    }

    fn updateInterruptPin(self: *Mpl3115a2) void {
        const p = self.pins orelse return;
        // Active low, unless the host has asked for the other way round (CTRL_REG3)
        const active_high = self.control[2] & 0x02 != 0;
        const asserted = self.interrupting();
        p.drive(self.int_pin, if (asserted) active_high else !active_high);
    }

    /// The reading it would take now, as the FIFO holds it.
    pub fn sample(self: *const Mpl3115a2) [sample_bytes]u8 {
        var s: [sample_bytes]u8 = @splat(0);
        if (self.altimeter()) {
            // Metres, with four bits of fraction below them
            const sixteenths = @divTrunc(self.centi_metres * 16, 100);
            const v: u32 = @bitCast(sixteenths << 4);
            s[0] = @truncate(v >> 16);
            s[1] = @truncate(v >> 8);
            s[2] = @truncate(v);
        } else {
            // Pascals in eighteen bits, with two of fraction below them
            const pa: u32 = @intCast(@max(self.pressure_pa, 0));
            s[0] = @truncate(pa >> 10);
            s[1] = @truncate(pa >> 2);
            s[2] = @truncate((pa & 3) << 6);
        }
        // Degrees, with four bits of fraction below them
        const t: u16 = @bitCast(@as(i16, @intCast(@divTrunc(self.centi_celsius * 16, 100))) << 4);
        s[3] = @truncate(t >> 8);
        s[4] = @truncate(t);
        return s;
    }

    /// Takes whatever readings are due: it measures while nothing is talking to it, which is
    /// what its FIFO is for.
    pub fn tick(self: *Mpl3115a2, now_us: u64) void {
        if (!self.active()) {
            self.sampled_any = false;
            return;
        }
        if (!self.sampled_any) {
            self.sampled_any = true;
            self.sampled_us = now_us;
        }
        const period = self.periodUs();
        while (now_us -| self.sampled_us >= period) {
            self.sampled_us += period;
            self.push();
        }
        self.updateInterruptPin();
    }

    /// Stacks a reading up, as the FIFO's mode says: stopping when it is full, or dropping the
    /// oldest to make room.
    fn push(self: *Mpl3115a2) void {
        if (!self.fifoOn()) {
            // Not stacking them up: the latest reading is all it keeps
            self.fifo[0] = self.sample();
            self.count = 1;
            self.read_pos = 0;
            return;
        }
        if (self.count == fifo_depth) {
            self.overflowed = true;
            self.int_source |= 0x40; // SRC_FIFO
            // Stopping on overflow keeps what it has; otherwise the oldest goes
            if (self.f_setup & 0x80 != 0) return;
            std.mem.copyForwards([sample_bytes]u8, self.fifo[0 .. fifo_depth - 1], self.fifo[1..]);
            self.count -= 1;
        }
        self.fifo[self.count] = self.sample();
        self.count += 1;
    }

    /// F_STATUS: how many samples are waiting, and whether it has overflowed.
    fn fifoStatus(self: *const Mpl3115a2) u8 {
        var v: u8 = @truncate(self.count);
        if (self.count != 0) v |= 0x20; // F_WMRK_FLAG, a sample is there
        if (self.overflowed) v |= 0x80; // F_OVF
        return v;
    }

    /// The next byte of the FIFO, which empties as it is read.
    fn popByte(self: *Mpl3115a2) u8 {
        if (self.count == 0) return 0;
        const b = self.fifo[0][self.read_pos];
        self.read_pos += 1;
        if (self.read_pos == sample_bytes) {
            self.read_pos = 0;
            std.mem.copyForwards([sample_bytes]u8, self.fifo[0 .. fifo_depth - 1], self.fifo[1..]);
            self.count -= 1;
        }
        return b;
    }

    pub fn readReg(self: *Mpl3115a2, reg: u8) u8 {
        return switch (reg) {
            0x00 => blk: {
                // Reading the status is what clears the overflow, and lets the pin go
                const v = self.fifoStatus();
                self.overflowed = false;
                self.int_source &= ~@as(u8, 0x40);
                self.updateInterruptPin();
                break :blk v;
            },
            // Stacking readings up, this is the FIFO, which empties as it is read; otherwise
            // it is the first byte of the latest reading, as OUT_P_MSB
            0x01 => if (self.fifoOn()) self.popByte() else (if (self.count != 0) self.fifo[0][0] else 0),
            0x02...0x05 => if (self.count != 0) self.fifo[0][reg - 1] else 0,
            0x0c => 0xc4, // WHO_AM_I
            0x0f => self.f_setup,
            0x12 => self.int_source,
            0x13 => self.pt_data_cfg,
            0x14 => @truncate(@as(u32, @intCast(@divTrunc(self.bar_in_pa, 2))) >> 8),
            0x15 => @truncate(@as(u32, @intCast(@divTrunc(self.bar_in_pa, 2)))),
            0x26...0x2a => self.control[reg - 0x26],
            else => 0,
        };
    }

    pub fn writeReg(self: *Mpl3115a2, reg: u8, v: u8) void {
        switch (reg) {
            0x0f => {
                self.f_setup = v;
                // Changing its mode empties it
                self.count = 0;
                self.read_pos = 0;
                self.overflowed = false;
            },
            0x13 => self.pt_data_cfg = v,
            0x14 => self.bar_in_pa = (@as(i32, v) << 9) | (self.bar_in_pa & 0x1ff),
            0x15 => self.bar_in_pa = (self.bar_in_pa & ~@as(i32, 0x1ff)) | (@as(i32, v) << 1),
            0x26 => {
                // Bit 2 resets it to how it powers up; bit 1 asks for a one-shot reading
                if (v & 0x04 != 0) {
                    self.* = .{
                        .i2c_addr = self.i2c_addr,
                        .centi_metres = self.centi_metres,
                        .pressure_pa = self.pressure_pa,
                        .centi_celsius = self.centi_celsius,
                        .pins = self.pins,
                        .int_pin = self.int_pin,
                    };
                    self.updateInterruptPin();
                    return;
                }
                const one_shot = v & 0x02 != 0 and self.control[0] & 0x02 == 0;
                self.control[0] = v & ~@as(u8, 0x02);
                if (one_shot) self.push();
            },
            0x27...0x2a => {
                self.control[reg - 0x26] = v;
                self.updateInterruptPin();
            },
            else => {},
        }
    }

    // ---- I2C: the register to start at is written first, and it walks up from there ----

    pub fn i2cAcks(self: *Mpl3115a2, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Mpl3115a2, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
    }
    pub fn i2cWrite(self: *Mpl3115a2, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else {
            self.writeReg(self.reg, byte);
            self.reg +%= 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Mpl3115a2, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg);
        // A read of the FIFO stays on it, draining it; anything else walks up the registers
        if (!(self.reg == 0x01 and self.fifoOn())) self.reg +%= 1;
        return v;
    }
    pub fn i2cStop(self: *Mpl3115a2) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Mpl3115a2) i2c_bus.Device {
        return i2c_bus.Device.of(Mpl3115a2, self);
    }
};

const TestPins = struct {
    int: bool = true,

    pub fn devicePinLevel(self: *@This(), pin: u6) bool {
        _ = pin;
        return self.int;
    }
    pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
        if (pin == 16) self.int = l orelse true;
    }
};

test "an MPL3115A2 stacks its readings up and pulls its pin down when the FIFO overflows" {
    var pins: TestPins = .{};
    var s: Mpl3115a2 = .{ .centi_metres = 12_300, .centi_celsius = 2300 };
    s.wire(spi_bus.Pins.of(TestPins, &pins), .{ .int = 16 });
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x60) and !d.acks(0x61));
    try std.testing.expectEqual(@as(u8, 0xc4), s.readReg(0x0c));

    // The example's own setup: an altimeter oversampling 128 times, the interrupt on INT1,
    // a FIFO that stops when it is full, and then active
    for ([_][2]u8{ .{ 0x26, 0xb8 }, .{ 0x27, 0x00 }, .{ 0x28, 0x01 }, .{ 0x29, 0x40 }, .{ 0x2a, 0x40 }, .{ 0x0f, 0x80 }, .{ 0x26, 0xb9 } }) |w| {
        d.start(0x60, false);
        _ = d.write(w[0]);
        _ = d.write(w[1]);
        d.stop();
    }
    try std.testing.expect(s.active() and s.altimeter());
    try std.testing.expectEqual(@as(u64, 768_000), s.periodUs());

    // Its pin is up until it has something to say
    try std.testing.expect(pins.int);

    // Readings come in as the board runs
    s.tick(0);
    s.tick(800_000);
    try std.testing.expectEqual(@as(usize, 1), s.count);

    // Full, it has overflowed and its pin is down
    s.tick(100_000_000);
    try std.testing.expectEqual(@as(usize, fifo_depth), s.count);
    try std.testing.expect(s.overflowed and !pins.int);

    // The example drains all 160 bytes at once, and reads the status to let the pin go
    var buf: [fifo_depth * sample_bytes]u8 = undefined;
    d.start(0x60, false);
    _ = d.write(0x01);
    d.start(0x60, true);
    for (&buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();
    try std.testing.expectEqual(@as(usize, 0), s.count);

    // The altitude, as the example works it out: 123 metres, and 23 degrees
    const h: i32 = (@as(i32, buf[0]) << 24) | (@as(i32, buf[1]) << 16) | (@as(i32, buf[2]) << 8);
    try std.testing.expectEqual(@as(f32, 123), @as(f32, @floatFromInt(h)) / 65536);
    const t: i16 = @bitCast((@as(u16, buf[3]) << 8) | buf[4]);
    try std.testing.expectEqual(@as(f32, 23), @as(f32, @floatFromInt(t)) / 256);

    d.start(0x60, false);
    _ = d.write(0x00);
    d.start(0x60, true);
    _ = d.read(true);
    d.stop();
    try std.testing.expect(!s.overflowed and pins.int);
}

test "an MPL3115A2 measures the pressure when it is not told to measure the height" {
    var s: Mpl3115a2 = .{ .pressure_pa = 101_325, .centi_celsius = 2300 };
    const d = s.i2cDevice();

    // A barometer, taking one reading when it is asked to
    d.start(0x60, false);
    _ = d.write(0x26);
    _ = d.write(0x3a);
    d.stop();
    try std.testing.expect(!s.altimeter());
    try std.testing.expectEqual(@as(usize, 1), s.count);

    // Pascals, with two bits of fraction below them, as the datasheet has it
    const p = (@as(u32, s.readReg(0x01)) << 16) | (@as(u32, s.readReg(0x02)) << 8) | s.readReg(0x03);
    try std.testing.expectEqual(@as(u32, 101_325), p >> 6);

    // The sea-level pressure it is set to comes back as it was written, in units of 2 Pa
    d.start(0x60, false);
    _ = d.write(0x14);
    _ = d.write(0xc5);
    _ = d.write(0xe1);
    d.stop();
    try std.testing.expectEqual(@as(i32, 0xc5e1 * 2), s.bar_in_pa);
}
