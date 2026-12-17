//! The RP2040's real-time clock: a calendar (year, month, day, day of the week, hour, minute,
//! second) that counts seconds of clk_rtc (46.875 kHz, divided by CLKDIV_M1 + 1), and raises
//! its interrupt when the time matches its alarm.
//!
//! The interrupt is raised once for a second that matches: the SDK clears it by turning
//! matching off (and back on, for an alarm that repeats), which it would otherwise keep
//! raising for the rest of that second.

const std = @import("std");

/// clk_rtc: the 12 MHz crystal, divided by 256.
pub const clk_hz = 46_875;

pub const Rtc = struct {
    clkdiv_m1: u32 = 0,
    setup: [2]u32 = @splat(0),
    irq_setup: [2]u32 = @splat(0),
    inte: u32 = 0,
    intf: u32 = 0,
    enabled: bool = false,
    /// The time it had when it last started (or stopped): days since 0000-03-01, the second of
    /// that day, its day of the week; and when it started (in the chip's microseconds).
    days: i64 = 0,
    second: i64 = 0,
    dotw: i64 = 0,
    since_us: u64 = 0,
    /// The second (since `since_us`'s time) its alarm was last cleared in: it is not raised
    /// again for it.
    cleared: ?i64 = null,

    const match_ena = 1 << 28;

    pub fn read(self: *Rtc, off: u32, now_us: u64) u32 {
        return switch (off) {
            0x00 => self.clkdiv_m1,
            0x04, 0x08 => self.setup[(off - 0x04) / 4],
            0x0c => @as(u32, @intFromBool(self.enabled)) | @as(u32, @intFromBool(self.enabled)) << 1, // RTC_ENABLE, RTC_ACTIVE
            // IRQ_SETUP_0, with MATCH_ACTIVE as MATCH_ENA
            0x10 => self.irq_setup[0] | (self.irq_setup[0] & match_ena) << 1,
            0x14 => self.irq_setup[1],
            0x18 => blk: {
                const t = self.now(now_us);
                break :blk @as(u32, @intCast(t.year)) << 12 | @as(u32, t.month) << 8 | t.day;
            },
            0x1c => blk: {
                const t = self.now(now_us);
                break :blk @as(u32, t.dotw) << 24 | @as(u32, t.hour) << 16 | @as(u32, t.min) << 8 | t.sec;
            },
            0x20 => @intFromBool(self.matched(now_us)),
            0x24 => self.inte,
            0x28 => self.intf,
            0x2c => @intFromBool(self.irqPending(now_us)),
            else => 0,
        };
    }

    pub fn write(self: *Rtc, off: u32, v: u32, now_us: u64) void {
        switch (off) {
            0x00 => self.clkdiv_m1 = v & 0xffff,
            0x04 => self.setup[0] = v & 0xff_ff1f,
            0x08 => self.setup[1] = v & 0x71f_3f3f,
            0x0c => {
                if (v & (1 << 4) != 0) self.load(now_us);
                const enable = v & 1 != 0;
                if (enable != self.enabled) {
                    // It keeps its time while stopped
                    self.freeze(now_us);
                    self.enabled = enable;
                }
            },
            0x10 => {
                // Matching turned off clears the interrupt, for the rest of this second
                if (self.irq_setup[0] & match_ena != 0 and v & match_ena == 0) self.cleared = self.ticks(now_us);
                self.irq_setup[0] = v & 0x17ff_ff1f;
            },
            0x14 => self.irq_setup[1] = v & 0xf71f_3f3f,
            0x24 => self.inte = v & 1,
            0x28 => self.intf = v & 1,
            else => {},
        }
    }

    pub fn irqPending(self: *const Rtc, now_us: u64) bool {
        return (self.matched(now_us) or self.intf != 0) and self.inte != 0;
    }

    /// When it next ticks (if it is counting, and its alarm could be raised by it).
    pub fn nextTickUs(self: *const Rtc, now_us: u64) ?u64 {
        if (!self.enabled or self.irq_setup[0] & match_ena == 0 or self.inte == 0) return null;
        const per = self.tickUs();
        const n: u64 = @intCast(self.ticks(now_us) + 1);
        return self.since_us + (n * per[0] + per[1] - 1) / per[1];
    }

    /// A tick's length: microseconds, as a fraction.
    fn tickUs(self: *const Rtc) [2]u64 {
        return .{ (@as(u64, self.clkdiv_m1) + 1) * 1_000_000, clk_hz };
    }

    /// The seconds counted since `since_us`.
    fn ticks(self: *const Rtc, now_us: u64) i64 {
        if (!self.enabled) return 0;
        const per = self.tickUs();
        return @intCast((now_us -| self.since_us) * per[1] / per[0]);
    }

    /// The setup registers' time, as its time now.
    fn load(self: *Rtc, now_us: u64) void {
        const s0 = self.setup[0];
        const s1 = self.setup[1];
        self.days = daysFromCivil(@intCast(s0 >> 12), @intCast((s0 >> 8) & 0xf), @intCast(s0 & 0x1f));
        self.second = @as(i64, (s1 >> 16) & 0x1f) * 3600 + @as(i64, (s1 >> 8) & 0x3f) * 60 + (s1 & 0x3f);
        self.dotw = (s1 >> 24) & 7;
        self.since_us = now_us;
        self.cleared = null;
    }

    /// Its time now becomes its starting time.
    fn freeze(self: *Rtc, now_us: u64) void {
        const total = self.second + self.ticks(now_us);
        self.days += @divFloor(total, 86400);
        self.dotw = @mod(self.dotw + @divFloor(total, 86400), 7);
        self.second = @mod(total, 86400);
        self.since_us = now_us;
        self.cleared = null;
    }

    pub const Time = struct { year: u16, month: u8, day: u8, dotw: u8, hour: u8, min: u8, sec: u8 };

    pub fn now(self: *const Rtc, now_us: u64) Time {
        const total = self.second + self.ticks(now_us);
        const days = self.days + @divFloor(total, 86400);
        const sod: u32 = @intCast(@mod(total, 86400));
        const c = civilFromDays(days);
        return .{
            .year = @intCast(std.math.clamp(c[0], 0, 4095)),
            .month = c[1],
            .day = c[2],
            .dotw = @intCast(@mod(self.dotw + @divFloor(total, 86400), 7)),
            .hour = @intCast(sod / 3600),
            .min = @intCast(sod / 60 % 60),
            .sec = @intCast(sod % 60),
        };
    }

    /// Whether the time matches its alarm (in a second it has not been cleared for).
    fn matched(self: *const Rtc, now_us: u64) bool {
        const a = self.irq_setup[0];
        const b = self.irq_setup[1];
        if (a & match_ena == 0) return false;
        if (self.cleared) |c| if (c == self.ticks(now_us)) return false;
        const t = self.now(now_us);
        if (a & (1 << 26) != 0 and t.year != (a >> 12) & 0xfff) return false;
        if (a & (1 << 25) != 0 and t.month != (a >> 8) & 0xf) return false;
        if (a & (1 << 24) != 0 and t.day != a & 0x1f) return false;
        if (b & (1 << 31) != 0 and t.dotw != (b >> 24) & 7) return false;
        if (b & (1 << 30) != 0 and t.hour != (b >> 16) & 0x1f) return false;
        if (b & (1 << 29) != 0 and t.min != (b >> 8) & 0x3f) return false;
        if (b & (1 << 28) != 0 and t.sec != b & 0x3f) return false;
        return true;
    }
};

/// Days since 0000-03-01 (Howard Hinnant's algorithm), for a date of the proleptic Gregorian
/// calendar.
fn daysFromCivil(year: i64, month: i64, day: i64) i64 {
    const y = if (month <= 2) year - 1 else year;
    const era = @divFloor(y, 400);
    const yoe = y - era * 400;
    const mp = @mod(month + 9, 12);
    const doy = @divFloor(153 * mp + 2, 5) + day - 1;
    const doe = yoe * 365 + @divFloor(yoe, 4) - @divFloor(yoe, 100) + doy;
    return era * 146097 + doe;
}

fn civilFromDays(days: i64) struct { i64, u8, u8 } {
    const era = @divFloor(days, 146097);
    const doe = days - era * 146097;
    const yoe = @divFloor(doe - @divFloor(doe, 1460) + @divFloor(doe, 36524) - @divFloor(doe, 146096), 365);
    const doy = doe - (365 * yoe + @divFloor(yoe, 4) - @divFloor(yoe, 100));
    const mp = @divFloor(5 * doy + 2, 153);
    const day: u8 = @intCast(doy - @divFloor(153 * mp + 2, 5) + 1);
    const month: u8 = @intCast(if (mp < 10) mp + 3 else mp - 9);
    const y = yoe + era * 400;
    return .{ if (month <= 2) y + 1 else y, month, day };
}

test "the RTC counts seconds into the next day, month and year" {
    var rtc: Rtc = .{};
    rtc.write(0x00, clk_hz - 1, 0);
    // 2020-12-31, Thursday (4), 23:59:58
    rtc.write(0x04, 2020 << 12 | 12 << 8 | 31, 0);
    rtc.write(0x08, 4 << 24 | 23 << 16 | 59 << 8 | 58, 0);
    rtc.write(0x0c, 1 << 4, 0);
    rtc.write(0x0c, 1, 0);
    try std.testing.expectEqual(@as(u32, 3), rtc.read(0x0c, 0));
    const t = rtc.now(3_000_000);
    try std.testing.expectEqual(Rtc.Time{ .year = 2021, .month = 1, .day = 1, .dotw = 5, .hour = 0, .min = 0, .sec = 1 }, t);
    // Stopped, it keeps its time
    rtc.write(0x0c, 0, 3_000_000);
    try std.testing.expectEqual(t, rtc.now(60_000_000));
    // Leap years
    try std.testing.expectEqual(daysFromCivil(2024, 3, 1) - 1, daysFromCivil(2024, 2, 29));
}

test "an RTC alarm is raised once for its second, until it is cleared" {
    var rtc: Rtc = .{};
    rtc.write(0x00, clk_hz - 1, 0);
    rtc.write(0x04, 2020 << 12 | 1 << 8 | 1, 0);
    rtc.write(0x08, 0, 0);
    rtc.write(0x0c, 1 << 4, 0);
    rtc.write(0x0c, 1, 0);
    // At 00:00:05, each minute
    rtc.write(0x14, 1 << 28 | 5, 0);
    rtc.write(0x10, Rtc.match_ena, 0);
    rtc.write(0x24, 1, 0);
    try std.testing.expect(!rtc.irqPending(4_000_000));
    try std.testing.expectEqual(@as(?u64, 5_000_000), rtc.nextTickUs(4_500_000));
    try std.testing.expect(rtc.irqPending(5_000_000));
    // Cleared (and matching again, as for a repeating alarm): not raised for the rest of it
    rtc.write(0x10, 0, 5_100_000);
    rtc.write(0x10, Rtc.match_ena, 5_100_000);
    try std.testing.expect(!rtc.irqPending(5_500_000));
    try std.testing.expect(rtc.irqPending(65_000_000));
}
