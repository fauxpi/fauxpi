//! A rotary quadrature encoder: a shaft with two switches a quarter of a turn out of step, so
//! that which of them changes first says which way it is going. It drives both pins itself, a
//! step at a time, at whatever speed it is being turned.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// The levels on A and B in each of the four states a step moves it through, in the order
/// turning one way goes round them: one channel changes at a time, which is the whole point of
/// it (a step is never missed, and a shaft at rest between two states cannot rattle past them).
const phases = [4][2]bool{
    .{ false, false },
    .{ false, true },
    .{ true, true },
    .{ true, false },
};

pub const Encoder = struct {
    /// How fast it is being turned, in steps a second: four steps to a cycle of its two
    /// channels, and negative the other way round.
    speed: i32 = 480,
    /// How far it has turned, in steps.
    position: i64 = 0,
    /// When the step it is in now started, in nanoseconds on the board's clock.
    stepped_ns: u64 = 0,
    /// The GPIOs its two channels are on, and the chip to drive them through.
    pins: [2]u6 = .{ 10, 11 },
    chip_pins: ?spi_bus.Pins = null,

    /// Where it is wired: channel A on the A pin, channel B on the B pin.
    pub fn wire(self: *Encoder, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.chip_pins = pins;
        self.pins = .{ lines.a, lines.b };
        self.drive();
    }

    /// How long a step takes at the speed it is being turned, in nanoseconds; none, if it is
    /// standing still.
    pub fn stepNs(self: *const Encoder) ?u64 {
        if (self.speed == 0) return null;
        return @intCast(@divTrunc(@as(i64, 1_000_000_000), @abs(self.speed)));
    }

    /// Turns it as far as the time that has passed takes it, and says when its next step is
    /// due. The pins the chip drives are no business of an encoder's: it only puts its own
    /// channels where its shaft has got to.
    pub fn pinsPoll(self: *Encoder, levels: u64, now_ns: u64) ?u64 {
        _ = levels;
        const step = self.stepNs() orelse {
            self.stepped_ns = now_ns;
            return null;
        };
        // One step at a time, however late it is looked at: a shaft that jumped four steps at
        // once would look to the firmware like one back the other way, since only the two
        // channels say where it is, not a count.
        if (now_ns >= self.stepped_ns + step) {
            self.position += if (self.speed < 0) -1 else 1;
            self.stepped_ns += step;
            self.drive();
            // Behind, and with further to go: come back for the rest of it at once
            if (now_ns >= self.stepped_ns + step) return now_ns;
        }
        return self.stepped_ns + step;
    }

    /// Puts its two channels where its position has them.
    fn drive(self: *Encoder) void {
        const p = self.chip_pins orelse return;
        const phase = phases[@intCast(@mod(self.position, 4))];
        p.drive(self.pins[0], phase[0]);
        p.drive(self.pins[1], phase[1]);
    }

    pub fn pinWatcher(self: *Encoder) pin_watch.Watcher {
        return .of(Encoder, self);
    }

    pub fn powerOn(self: *Encoder) void {
        self.position = 0;
        self.stepped_ns = 0;
        self.drive();
    }
};

const TestPins = struct {
    levels: u64 = 0,
    driven: u64 = 0,

    pub fn devicePinLevel(self: *@This(), pin: u6) bool {
        return self.levels >> pin & 1 != 0;
    }
    pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
        const bit = @as(u64, 1) << pin;
        if (l) |v| {
            self.driven |= bit;
            self.levels = if (v) self.levels | bit else self.levels & ~bit;
        } else self.driven &= ~bit;
    }
};

test "an encoder takes its two channels round in step with how fast it is turned" {
    var pins: TestPins = .{};
    var e: Encoder = .{ .speed = 1000 };
    e.wire(spi_bus.Pins.of(TestPins, &pins), .{ .a = 10, .b = 11 });
    // A thousand steps a second is a step a millisecond, and the first of them puts B up
    try std.testing.expectEqual(@as(?u64, 1_000_000), e.pinsPoll(0, 0));
    try std.testing.expect(!pins.devicePinLevel(10) and !pins.devicePinLevel(11));
    _ = e.pinsPoll(0, 1_000_000);
    try std.testing.expectEqual(@as(i64, 1), e.position);
    try std.testing.expect(!pins.devicePinLevel(10) and pins.devicePinLevel(11));
    // Then A follows it up, and B comes down first
    _ = e.pinsPoll(0, 2_000_000);
    try std.testing.expect(pins.devicePinLevel(10) and pins.devicePinLevel(11));
    _ = e.pinsPoll(0, 3_000_000);
    try std.testing.expect(pins.devicePinLevel(10) and !pins.devicePinLevel(11));
    // Looked at late, it takes the steps it owes one at a time, asking to be looked at again
    // until it has caught up
    for (0..9) |_| _ = e.pinsPoll(0, 13_000_000);
    try std.testing.expectEqual(@as(i64, 12), e.position);
    try std.testing.expectEqual(@as(?u64, 14_000_000), e.pinsPoll(0, 13_000_000));
    try std.testing.expectEqual(@as(i64, 13), e.position);
    // The other way round, B leads
    e.speed = -1000;
    e.position = 0;
    _ = e.pinsPoll(0, 14_000_001);
    try std.testing.expectEqual(@as(i64, -1), e.position);
    try std.testing.expect(pins.devicePinLevel(10) and !pins.devicePinLevel(11));
    // Standing still, it has nothing to come back for
    e.speed = 0;
    try std.testing.expectEqual(@as(?u64, null), e.pinsPoll(0, 15_000_000));
}
