//! An NXP PCF8523 real-time clock on I2C, at 0x68. It keeps a calendar in BCD, counts on with
//! the board's clock, and raises its alarm flag when the minute, hour, day or weekday the host
//! has set comes round.
//!
//! Its battery switch-over, its clock output, its timers and its interrupt pin are not modelled,
//! and neither is the offset register: the board's clock is as accurate as the host's.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const calendar = @import("calendar.zig");
const Clock = @import("clock.zig").Clock;

/// The seconds of 2000-01-01, counted from 0000-03-01 as the calendar does.
const epoch_s: i64 = calendar.daysFromCivil(2000, 1, 1) * 86400;

/// A time as its registers hold it.
pub const Time = struct {
    year: u8 = 0, // Since 2000
    month: u8 = 1,
    day: u8 = 1,
    weekday: u8 = 6, // 2000-01-01 was a Saturday
    hour: u8 = 0,
    minute: u8 = 0,
    second: u8 = 0,
};

pub const Pcf8523 = struct {
    i2c_addr: u7 = 0x68,

    control_1: u8 = 0,
    control_2: u8 = 0,
    control_3: u8 = 0,
    /// The alarms: a minute, an hour, a day of the month and a weekday, each ignored while the
    /// top bit of its register is set.
    alarm: [4]u8 = @splat(0x80),

    /// The time it was last set to, in seconds since 2000-01-01, and the board's clock then.
    base_s: i64 = 0,
    base_us: u64 = 0,
    /// How far the alarm has been looked at, so that a minute passing between two reads is not
    /// missed.
    checked_s: i64 = 0,
    clock: ?Clock = null,

    // A transfer: which register it is at, and whether the next byte written says so
    reg: u8 = 0,
    expect_reg: bool = false,

    pub fn useClock(self: *Pcf8523, c: Clock) void {
        self.clock = c;
        self.base_us = c.nowUs();
        self.checked_s = self.base_s;
    }

    fn nowUs(self: *const Pcf8523) u64 {
        return if (self.clock) |c| c.nowUs() else self.base_us;
    }

    /// Whether it is counting: the host can stop it while it sets the time.
    pub fn running(self: *const Pcf8523) bool {
        return self.control_1 & 0x20 == 0;
    }

    /// The time now, in seconds since 2000-01-01.
    pub fn seconds(self: *const Pcf8523) i64 {
        if (!self.running()) return self.base_s;
        const us = self.nowUs();
        const elapsed: i64 = @intCast((us -| self.base_us) / 1_000_000);
        return self.base_s + elapsed;
    }

    /// The time now, as its registers hold it.
    pub fn time(self: *const Pcf8523) Time {
        return timeOf(self.seconds());
    }

    fn timeOf(s: i64) Time {
        const total = s + epoch_s;
        const days = @divFloor(total, 86400);
        const in_day = @mod(total, 86400);
        const c = calendar.civilFromDays(days);
        return .{
            // 0000-03-01 was a Wednesday, as the calendar counts from
            .weekday = @intCast(@mod(days + 3, 7)),
            .year = @intCast(@mod(c[0], 100)),
            .month = c[1],
            .day = c[2],
            .hour = @intCast(@divTrunc(in_day, 3600)),
            .minute = @intCast(@divTrunc(@mod(in_day, 3600), 60)),
            .second = @intCast(@mod(in_day, 60)),
        };
    }

    /// Sets the time to what the registers now hold, as the host has written them.
    fn setTime(self: *Pcf8523, t: Time) void {
        const days = calendar.daysFromCivil(2000 + @as(i64, t.year), @max(t.month, 1), @max(t.day, 1));
        self.base_s = days * 86400 - epoch_s + @as(i64, t.hour) * 3600 + @as(i64, t.minute) * 60 + t.second;
        self.base_us = self.nowUs();
        self.checked_s = self.base_s;
    }

    /// Whether `t` is what the alarm was set for: each of its four parts matches, or is ignored.
    fn alarmMatches(self: *const Pcf8523, t: Time) bool {
        var any = false;
        inline for (.{ .{ 0, t.minute }, .{ 1, t.hour }, .{ 2, t.day }, .{ 3, t.weekday } }) |p| {
            if (self.alarm[p[0]] & 0x80 == 0) {
                any = true;
                if (fromBcd(self.alarm[p[0]] & 0x7f) != p[1]) return false;
            }
        }
        // It matches on the second the minute turns over
        return any and t.second == 0;
    }

    /// Looks at every second since the last look, so that the alarm is not missed between two
    /// reads of its flag.
    fn checkAlarm(self: *Pcf8523) void {
        const now_s = self.seconds();
        // (No further back than a day: a longer gap is looked at as one moment)
        var s = @max(self.checked_s, now_s - 86400);
        while (s <= now_s) : (s += 1) {
            if (self.alarmMatches(timeOf(s))) {
                self.control_2 |= 0x08; // AF
                break;
            }
        }
        self.checked_s = now_s + 1;
    }

    fn toBcd(v: u8) u8 {
        return ((v / 10) << 4) | (v % 10);
    }

    fn fromBcd(v: u8) u8 {
        return (v >> 4) * 10 + (v & 0x0f);
    }

    pub fn readReg(self: *Pcf8523, reg: u8) u8 {
        const t = self.time();
        return switch (reg) {
            0x00 => self.control_1,
            0x01 => blk: {
                self.checkAlarm();
                break :blk self.control_2;
            },
            0x02 => self.control_3,
            0x03 => toBcd(t.second), // Its oscillator has not stopped, so no OS flag
            0x04 => toBcd(t.minute),
            0x05 => toBcd(t.hour),
            0x06 => toBcd(t.day),
            0x07 => t.weekday,
            0x08 => toBcd(t.month),
            0x09 => toBcd(t.year),
            0x0a...0x0d => self.alarm[reg - 0x0a],
            else => 0,
        };
    }

    pub fn writeReg(self: *Pcf8523, reg: u8, v: u8) void {
        switch (reg) {
            // Writing the software reset value clears it to how it powers up
            0x00 => if (v & 0x58 == 0x58) {
                self.* = .{ .i2c_addr = self.i2c_addr, .clock = self.clock, .base_us = self.nowUs() };
            } else {
                // Stopped, it keeps the time it has got to; started again, it counts on from it
                const was_running = self.running();
                const now_s = self.seconds();
                self.control_1 = v;
                if (was_running != self.running()) {
                    self.base_s = now_s;
                    self.base_us = self.nowUs();
                    self.checked_s = now_s;
                }
            },
            0x01 => self.control_2 = v,
            0x02 => self.control_3 = v,
            0x03...0x09 => {
                var t = self.time();
                switch (reg) {
                    0x03 => t.second = fromBcd(v & 0x7f),
                    0x04 => t.minute = fromBcd(v & 0x7f),
                    0x05 => t.hour = fromBcd(v & 0x3f),
                    0x06 => t.day = fromBcd(v & 0x3f),
                    0x07 => t.weekday = v & 0x07,
                    0x08 => t.month = fromBcd(v & 0x1f),
                    0x09 => t.year = fromBcd(v),
                    else => unreachable,
                }
                self.setTime(t);
            },
            0x0a...0x0d => {
                self.alarm[reg - 0x0a] = v;
                self.checked_s = self.seconds();
            },
            else => {},
        }
    }

    // ---- I2C: the register to start at is written first, and it walks up from there ----

    pub fn i2cAcks(self: *Pcf8523, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Pcf8523, addr: u7, is_read: bool) void {
        _ = addr;
        self.expect_reg = !is_read;
    }
    pub fn i2cWrite(self: *Pcf8523, byte: u8) ?bool {
        if (self.expect_reg) {
            self.reg = byte;
            self.expect_reg = false;
        } else {
            self.writeReg(self.reg, byte);
            self.reg +%= 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Pcf8523, last: bool) ?u8 {
        _ = last;
        const v = self.readReg(self.reg);
        self.reg +%= 1;
        return v;
    }
    pub fn i2cStop(self: *Pcf8523) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Pcf8523) i2c_bus.Device {
        return i2c_bus.Device.of(Pcf8523, self);
    }
};

test "a PCF8523 counts on from the time it is set to, and keeps a calendar" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    var s: Pcf8523 = .{};
    s.useClock(Clock.of(@TypeOf(chip), &chip));
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x68) and !d.acks(0x69));

    // 2026-12-31, a Thursday, at 23:59:58, as the example writes it: a register at a time
    for ([_][2]u8{ .{ 0x03, 0x58 }, .{ 0x04, 0x59 }, .{ 0x05, 0x23 }, .{ 0x06, 0x31 }, .{ 0x07, 4 }, .{ 0x08, 0x12 }, .{ 0x09, 0x26 } }) |w| {
        d.start(0x68, false);
        _ = d.write(w[0]);
        _ = d.write(w[1]);
        d.stop();
    }

    // Three seconds later it is the new year's day, a Friday
    chip.us = 3_000_000;
    var buf: [7]u8 = undefined;
    d.start(0x68, false);
    _ = d.write(0x03);
    d.start(0x68, true);
    for (&buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();
    try std.testing.expectEqualSlices(u8, &.{ 0x01, 0x00, 0x00, 0x01, 5, 0x01, 0x27 }, &buf);

    // Stopped, it keeps its time
    d.start(0x68, false);
    _ = d.write(0x00);
    _ = d.write(0x20);
    d.stop();
    chip.us = 60_000_000;
    try std.testing.expectEqual(@as(u8, 0x01), s.readReg(0x03));
}

test "a PCF8523 raises its alarm flag when the minute it was set for comes round" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    var s: Pcf8523 = .{};
    s.useClock(Clock.of(@TypeOf(chip), &chip));
    const d = s.i2cDevice();

    // The example's: a reset, the time zeroed, and an alarm on the first minute of the hour
    d.start(0x68, false);
    _ = d.write(0x00);
    _ = d.write(0x58);
    d.stop();
    for ([_][2]u8{ .{ 0x0a, 0x01 }, .{ 0x0b, 0x80 }, .{ 0x0c, 0x80 }, .{ 0x0d, 0x80 } }) |w| {
        d.start(0x68, false);
        _ = d.write(w[0]);
        _ = d.write(w[1]);
        d.stop();
    }
    try std.testing.expectEqual(@as(u8, 0), s.readReg(0x01) & 0x08);

    // Half a minute in, nothing yet; a minute in, it is ringing, even if nobody looked on the
    // second it turned over
    chip.us = 30_000_000;
    try std.testing.expectEqual(@as(u8, 0), s.readReg(0x01) & 0x08);
    chip.us = 95_000_000;
    try std.testing.expectEqual(@as(u8, 0x08), s.readReg(0x01) & 0x08);
}
