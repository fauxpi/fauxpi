//! The board's clock, as a device on its buses sees it: how long the board has been running, in
//! microseconds. A device that keeps time of its own — a real-time clock, a receiver that reports
//! the time of day — reads it rather than the host's, so that a run whose clock counts
//! instructions rather than seconds is still the same run each time.

const std = @import("std");

pub const Clock = struct {
    ptr: *anyopaque,
    nowFn: *const fn (ptr: *anyopaque) u64,

    /// How long the board has been running, in microseconds.
    pub fn nowUs(self: Clock) u64 {
        return self.nowFn(self.ptr);
    }

    /// The clock of a chip of type `T`, which tells the time with `nowUs`.
    pub fn of(comptime T: type, p: *T) Clock {
        const Gen = struct {
            fn nowFn(ptr: *anyopaque) u64 {
                return T.nowUs(@ptrCast(@alignCast(ptr)));
            }
        };
        return .{ .ptr = p, .nowFn = Gen.nowFn };
    }
};

test "a clock tells a device how long the board has been running" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    const c = Clock.of(@TypeOf(chip), &chip);
    try std.testing.expectEqual(@as(u64, 0), c.nowUs());
    chip.us = 1_500_000;
    try std.testing.expectEqual(@as(u64, 1_500_000), c.nowUs());
}
