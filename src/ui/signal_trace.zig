//! What a board's pins did over time, for a timeline to draw: each change of the pins' levels
//! (and which of them were driven), with the time it happened in the board's microseconds. The
//! oldest go when it is full.

const std = @import("std");

pub const SignalTrace = struct {
    changes: Ring(Change, 1 << 16) = .{},
    /// The pins that have ever been outputs or inputs: the timeline's rows.
    used: u64 = 0,
    /// The pins as they were before the first change kept.
    initial: Change = .{ .at_us = 0 },
    /// The board's time now.
    now_us: u64 = 0,
    /// What each pin is set up as now (where it is a bus's).
    roles: [64]Role = @splat(.{}),
    /// Inputs not shown as active for being inputs alone (a Raspberry Pi's, which are all
    /// inputs until set up otherwise, unless watched for edges or pulled otherwise).
    quiet_inputs: u64 = 0,

    /// The bus a pin is set up for, and which of its lines it is (as the Pico's pinout names
    /// them: "UART0 TX", "SPI1 CSn", "I2C0 SDA"); or the ADC's input it is ("ADC0"), or the PWM
    /// channel driving it ("PWM0").
    pub const Role = struct {
        bus: Bus = .none,
        instance: u1 = 0,
        line: u2 = 0,

        pub const Bus = enum(u3) { none, uart, spi, i2c, adc, pwm };

        /// Whether it is on the pin the Pico's SDK has for it by default (as the Pico's pinout
        /// marks them): UART0 on GP0 and GP1, I2C0 on GP4 and GP5, SPI0 on GP16 to GP19.
        pub fn sdkDefault(r: Role, pin: u6) bool {
            if (r.instance != 0) return false;
            return switch (r.bus) {
                .none => false,
                .uart => pin == r.line,
                .i2c => pin == 4 + @as(u6, r.line),
                .spi => pin == 16 + @as(u6, r.line),
                // (Its inputs, and a PWM channel's outputs, are on their pins only)
                .adc, .pwm => true,
            };
        }

        pub fn name(r: Role, buf: []u8) []const u8 {
            const bus, const lines = switch (r.bus) {
                .none => return "",
                .adc => return std.fmt.bufPrint(buf, "ADC{d}", .{r.line}) catch "",
                .pwm => return std.fmt.bufPrint(buf, "PWM{d}", .{r.instance}) catch "",
                .uart => .{ "UART", [4][]const u8{ "TX", "RX", "CTS", "RTS" } },
                .spi => .{ "SPI", [4][]const u8{ "RX", "CSn", "SCK", "TX" } },
                .i2c => .{ "I2C", [4][]const u8{ "SDA", "SCL", "", "" } },
            };
            return std.fmt.bufPrint(buf, "{s}{d} {s}", .{ bus, r.instance, lines[r.line] }) catch "";
        }
    };

    pub const Change = struct {
        at_us: u64,
        /// The pins' levels, where they are `defined` (driven, or pulled).
        levels: u64 = 0,
        defined: u64 = 0,
        /// The pins the board drives, and the inputs it reads (that may be driven from outside).
        outputs: u64 = 0,
        inputs: u64 = 0,
        /// The voltages on the ADC's inputs (0 to 3), in millivolts, where they are its: `no_mv`
        /// where nothing sets one (or the pin is not the ADC's).
        analog_mv: [4]u16 = @splat(no_mv),

        pub const no_mv: u16 = 0xffff;

        fn same(a: Change, b: Change) bool {
            return a.levels & a.defined == b.levels & b.defined and a.defined == b.defined and
                a.outputs == b.outputs and a.inputs == b.inputs and std.mem.eql(u16, &a.analog_mv, &b.analog_mv);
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
