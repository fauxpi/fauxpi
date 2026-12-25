//! An HC-SR04 ultrasonic range finder: two pins, one to set it off and one it answers on. The
//! firmware holds Trig high for ten microseconds; the module chirps, and a little later puts
//! Echo up for as long as the chirp takes to come back — 58 microseconds a centimetre there
//! and back, at the speed of sound.
//!
//! Nothing further is decoded, because there is nothing further: the whole part is the width
//! of that one pulse, which is why every library for it is a stopwatch.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How long the echo is for a centimetre of what it is looking at: sound covers a centimetre
/// and back in 58 microseconds.
pub const us_per_cm: f32 = 58;
/// How far it can see, in centimetres. Nearer than this it cannot tell, since its own chirp is
/// still going; further, nothing comes back.
pub const nearest_cm: f32 = 2;
pub const furthest_cm: f32 = 400;
/// How long after the trigger the chirp comes back at all, which is the module's own doing.
const chirp_ns: u64 = 500_000;
/// What it puts out with nothing in range: a pulse far too long to be a distance.
const no_echo_ns: u64 = 38_000_000;

pub const RangeFinder = struct {
    const State = enum { waiting, chirping, echoing };

    /// How far away what it is looking at is, in centimetres.
    distance_cm: f32 = 50,
    /// How many times it has been set off since the board came up.
    pings: u32 = 0,

    state: State = .waiting,
    /// When what it is doing now is over, in nanoseconds on the board's clock.
    until_ns: u64 = 0,
    trig_level: bool = false,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    /// The GPIOs it is wired to: the one that sets it off, and the one it answers on.
    trig_pin: u6 = 17,
    echo_pin: u6 = 16,

    /// Where it is wired: Trig on the data pin, Echo on the A pin.
    pub fn wire(self: *RangeFinder, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.trig_pin = lines.data;
        self.echo_pin = lines.a;
        self.driveEcho(false);
    }

    /// How long its echo is for what it is looking at: nothing in range is a pulse of its own,
    /// which is what the module does rather than leaving the pin alone.
    pub fn echoNs(self: *const RangeFinder) u64 {
        if (self.distance_cm > furthest_cm) return no_echo_ns;
        const cm = @max(self.distance_cm, nearest_cm);
        return @intFromFloat(cm * us_per_cm * 1000);
    }

    /// Set off by a pulse on Trig, and answering on Echo a little later.
    pub fn pinsPoll(self: *RangeFinder, levels: u64, now_ns: u64) ?u64 {
        const trig = levels >> self.trig_pin & 1 != 0;
        defer self.trig_level = trig;
        switch (self.state) {
            .waiting => {
                // Set off by the trigger going up; its ten microseconds are the firmware's to
                // get right, and a module answers whatever it is given
                if (trig and !self.trig_level) {
                    self.pings +%= 1;
                    self.state = .chirping;
                    self.until_ns = now_ns + chirp_ns;
                    self.gen +%= 1;
                }
            },
            .chirping => if (now_ns >= self.until_ns) {
                self.state = .echoing;
                self.until_ns = now_ns + self.echoNs();
                self.driveEcho(true);
            },
            .echoing => if (now_ns >= self.until_ns) {
                self.state = .waiting;
                self.driveEcho(false);
                self.gen +%= 1;
            },
        }
        return if (self.state == .waiting) null else self.until_ns;
    }

    fn driveEcho(self: *RangeFinder, high: bool) void {
        const p = self.pins orelse return;
        p.drive(self.echo_pin, high);
    }

    pub fn echoing(self: *const RangeFinder) bool {
        return self.state == .echoing;
    }

    pub fn pinWatcher(self: *RangeFinder) pin_watch.Watcher {
        return .of(RangeFinder, self);
    }

    pub fn powerOn(self: *RangeFinder) void {
        self.state = .waiting;
        self.until_ns = 0;
        self.trig_level = false;
        self.pings = 0;
        self.gen +%= 1;
        self.driveEcho(false);
    }
};

const TestPins = struct {
    levels: u64 = 0,

    pub fn devicePinLevel(self: *@This(), pin: u6) bool {
        return self.levels >> pin & 1 != 0;
    }
    pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
        const bit = @as(u64, 1) << pin;
        self.levels = if (l orelse false) self.levels | bit else self.levels & ~bit;
    }
};

test "a range finder answers a trigger with an echo as long as the distance it is looking at" {
    var pins: TestPins = .{};
    var r: RangeFinder = .{ .distance_cm = 100 };
    r.wire(spi_bus.Pins.of(TestPins, &pins), .{ .data = 17, .a = 16 });
    const trig: u64 = 1 << 17;

    // Quiet until it is set off
    try std.testing.expectEqual(@as(?u64, null), r.pinsPoll(0, 0));
    try std.testing.expect(!pins.devicePinLevel(16));

    // The trigger goes up: it chirps, and the echo follows half a millisecond later
    const chirp_due = r.pinsPoll(trig, 1_000_000).?;
    _ = r.pinsPoll(0, 1_000_010);
    try std.testing.expect(!pins.devicePinLevel(16));
    try std.testing.expectEqual(@as(u32, 1), r.pings);
    const echo_due = r.pinsPoll(0, chirp_due).?;
    try std.testing.expect(pins.devicePinLevel(16));
    try std.testing.expect(r.echoing());

    // A metre is 5.8 ms of echo, there and back
    try std.testing.expectApproxEqAbs(@as(f32, 5_800_000), @as(f32, @floatFromInt(echo_due - chirp_due)), 1000);
    _ = r.pinsPoll(0, r.until_ns);
    try std.testing.expect(!pins.devicePinLevel(16));
    try std.testing.expect(!r.echoing());

    // Nothing in range: a pulse far too long to be a distance
    r.distance_cm = 500;
    try std.testing.expectEqual(no_echo_ns, r.echoNs());
    // And nearer than it can see reads as the nearest it can
    r.distance_cm = 0;
    try std.testing.expectEqual(@as(u64, 2 * 58 * 1000), r.echoNs());
}
