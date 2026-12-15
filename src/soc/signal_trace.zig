//! What a board's pins did over time, for a timeline to draw: each change of the pins' levels
//! (and which of them were driven), and the lines printed on its serial console, each with the
//! time it happened in the board's microseconds. The oldest go when it is full.

const std = @import("std");

pub const SignalTrace = struct {
    changes: Ring(Change, 1 << 16) = .{},
    lines: Ring(Line, 1024) = .{},
    /// The pins that have ever been outputs or inputs: the timeline's rows.
    used: u64 = 0,
    /// The pins as they were before the first change kept.
    initial: Change = .{ .at_us = 0 },
    /// The line being printed.
    partial: Line = .{ .at_us = 0 },
    /// The board's time now.
    now_us: u64 = 0,

    pub const Change = struct {
        at_us: u64,
        /// The pins' levels, where they are `defined` (driven, or pulled).
        levels: u64 = 0,
        defined: u64 = 0,
        /// The pins the board drives, and the inputs it reads (that may be driven from outside).
        outputs: u64 = 0,
        inputs: u64 = 0,

        fn same(a: Change, b: Change) bool {
            return a.levels & a.defined == b.levels & b.defined and a.defined == b.defined and
                a.outputs == b.outputs and a.inputs == b.inputs;
        }
    };

    pub const max_line = 60;

    pub const Line = struct {
        at_us: u64,
        len: u8 = 0,
        buf: [max_line]u8 = undefined,

        pub fn text(l: *const Line) []const u8 {
            return l.buf[0..l.len];
        }
    };

    pub fn clear(self: *SignalTrace) void {
        self.* = .{};
    }

    /// Records the pins as they are (at `c.at_us`), if they changed.
    pub fn record(self: *SignalTrace, c: Change) void {
        if (c.same(self.latest())) return;
        self.used |= c.outputs | c.inputs;
        if (self.changes.full()) self.initial = self.changes.get(0).*;
        self.changes.push(c);
    }

    /// The pins as they are now.
    pub fn latest(self: *const SignalTrace) Change {
        return if (self.changes.len == 0) self.initial else self.changes.get(self.changes.len - 1).*;
    }

    /// The pins as they were at `at_us`.
    pub fn at(self: *const SignalTrace, at_us: u64) Change {
        const i = self.firstAfter(at_us);
        return if (i == 0) self.initial else self.changes.get(i - 1).*;
    }

    /// The index of the first change after `at_us` (`changes.len` if none is).
    pub fn firstAfter(self: *const SignalTrace, at_us: u64) usize {
        var lo: usize = 0;
        var hi: usize = self.changes.len;
        while (lo < hi) {
            const mid = (lo + hi) / 2;
            if (self.changes.get(mid).at_us <= at_us) lo = mid + 1 else hi = mid;
        }
        return lo;
    }

    /// Records what was printed at `at_us`: each line as it ends (or fills).
    pub fn print(self: *SignalTrace, at_us: u64, bytes: []const u8) void {
        for (bytes) |b| {
            if (b == '\r') continue;
            if (b == '\n' or self.partial.len == max_line) {
                self.partial.at_us = at_us;
                self.lines.push(self.partial);
                self.partial.len = 0;
                if (b == '\n') continue;
            }
            // Only what can be shown: control characters are dropped
            if (b < 0x20) continue;
            self.partial.buf[self.partial.len] = b;
            self.partial.len += 1;
        }
    }
};

/// The latest `capacity` things pushed, oldest first.
fn Ring(comptime T: type, comptime capacity: usize) type {
    return struct {
        buf: [capacity]T = undefined,
        start: usize = 0,
        len: usize = 0,

        const Self = @This();

        fn full(self: *const Self) bool {
            return self.len == capacity;
        }

        fn push(self: *Self, v: T) void {
            if (self.len == capacity) {
                self.buf[self.start] = v;
                self.start = (self.start + 1) % capacity;
            } else {
                self.buf[(self.start + self.len) % capacity] = v;
                self.len += 1;
            }
        }

        pub fn get(self: *const Self, i: usize) *const T {
            return &self.buf[(self.start + i) % capacity];
        }
    };
}

test "a trace keeps the pins' changes, and finds their levels at a time" {
    const t = try std.testing.allocator.create(SignalTrace);
    defer std.testing.allocator.destroy(t);
    t.* = .{};
    const led: u64 = 1 << 25;
    t.record(.{ .at_us = 10, .levels = 0, .defined = led, .outputs = led });
    t.record(.{ .at_us = 20, .levels = led, .defined = led, .outputs = led });
    t.record(.{ .at_us = 25, .levels = led, .defined = led, .outputs = led }); // no change
    t.record(.{ .at_us = 30, .levels = 0, .defined = led, .outputs = led });
    try std.testing.expectEqual(@as(usize, 3), t.changes.len);
    try std.testing.expectEqual(@as(u64, 1 << 25), t.used);
    try std.testing.expectEqual(@as(u64, 0), t.at(5).defined);
    try std.testing.expectEqual(@as(u64, 1 << 25), t.at(20).levels);
    try std.testing.expectEqual(@as(u64, 1 << 25), t.at(29).levels);
    try std.testing.expectEqual(@as(u64, 0), t.at(30).levels);
    try std.testing.expectEqual(@as(usize, 2), t.firstAfter(20));

    // A pin's level counts only while it is defined
    t.record(.{ .at_us = 40, .levels = 1 << 3, .defined = led, .outputs = led });
    try std.testing.expectEqual(@as(usize, 3), t.changes.len);
}

test "a trace keeps what was printed, a line at a time" {
    const t = try std.testing.allocator.create(SignalTrace);
    defer std.testing.allocator.destroy(t);
    t.* = .{};
    t.print(5, "Hel");
    t.print(7, "lo\r\nnext");
    try std.testing.expectEqual(@as(usize, 1), t.lines.len);
    try std.testing.expectEqualStrings("Hello", t.lines.get(0).text());
    try std.testing.expectEqual(@as(u64, 7), t.lines.get(0).at_us);
    try std.testing.expectEqualStrings("next", t.partial.text());
}
