//! Dates, for whatever keeps a calendar: a chip's real-time clock, or a clock on its buses.

const std = @import("std");

/// Days since 0000-03-01 (Howard Hinnant's algorithm), for a date of the proleptic Gregorian
/// calendar.
pub fn daysFromCivil(year: i64, month: i64, day: i64) i64 {
    const y = if (month <= 2) year - 1 else year;
    const era = @divFloor(y, 400);
    const yoe = y - era * 400;
    const mp = @mod(month + 9, 12);
    const doy = @divFloor(153 * mp + 2, 5) + day - 1;
    const doe = yoe * 365 + @divFloor(yoe, 4) - @divFloor(yoe, 100) + doy;
    return era * 146097 + doe;
}

/// The date `days` days after 0000-03-01: its year, month and day.
pub fn civilFromDays(days: i64) struct { i64, u8, u8 } {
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

test "a date and the days it is after 0000-03-01 convert to each other" {
    try std.testing.expectEqual(@as(i64, 0), daysFromCivil(0, 3, 1));
    try std.testing.expectEqual(daysFromCivil(2024, 3, 1) - 1, daysFromCivil(2024, 2, 29));
    for ([_][3]i64{ .{ 1970, 1, 1 }, .{ 2000, 2, 29 }, .{ 2021, 1, 1 }, .{ 2026, 12, 24 } }) |d| {
        const back = civilFromDays(daysFromCivil(d[0], d[1], d[2]));
        try std.testing.expectEqual(d[0], back[0]);
        try std.testing.expectEqual(@as(u8, @intCast(d[1])), back[1]);
        try std.testing.expectEqual(@as(u8, @intCast(d[2])), back[2]);
    }
}
