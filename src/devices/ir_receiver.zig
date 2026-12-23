//! An infrared remote detector — a VS1838B and its like — with the LED that shines at it: the
//! firmware drives one pin with bursts of a 38 kHz carrier, and the detector answers on another,
//! which it holds low for as long as it can see a burst and lets go a moment after it ends. The
//! carrier itself never reaches the firmware, which is the point of the thing: what is left is
//! the pattern of bursts and gaps a remote's protocol is made of.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How long after the last edge of a carrier it decides the burst has ended, in nanoseconds: a
/// little over two cycles of the slowest carrier it is built for (30 kHz), so that the gaps
/// within a burst do not look like the end of one.
const hold_ns = 70_000;

pub const IrReceiver = struct {
    /// Whether it can see a burst, and when it last saw an edge of the carrier.
    burst: bool = false,
    edge_ns: u64 = 0,
    /// The level the LED's pin was at when it last looked.
    led_high: bool = false,

    pins: ?spi_bus.Pins = null,
    /// The pin the LED is on, which it watches, and its own output, which it drives.
    led_pin: u6 = 14,
    out_pin: u6 = 15,

    pub fn wire(self: *IrReceiver, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.led_pin = lines.a;
        self.out_pin = lines.data;
        self.drive();
    }

    /// Watches the LED, and holds its output down while it is flashing.
    pub fn pinsPoll(self: *IrReceiver, levels: u64, now_ns: u64) ?u64 {
        const led = levels >> self.led_pin & 1 != 0;
        defer self.led_high = led;
        if (led != self.led_high) {
            self.edge_ns = now_ns;
            if (!self.burst) {
                self.burst = true;
                self.drive();
            }
        } else if (self.burst and now_ns - self.edge_ns >= hold_ns) {
            self.burst = false;
            self.drive();
            return null;
        }
        return if (self.burst) self.edge_ns + hold_ns else null;
    }

    /// Its output is active low: down while it sees a burst, and up the rest of the time.
    fn drive(self: *IrReceiver) void {
        const p = self.pins orelse return;
        p.drive(self.out_pin, !self.burst);
    }

    pub fn pinWatcher(self: *IrReceiver) pin_watch.Watcher {
        return .of(IrReceiver, self);
    }

    pub fn powerOn(self: *IrReceiver) void {
        self.burst = false;
        self.drive();
    }
};

const TestPins = struct {
    levels: u64 = 0,

    pub fn devicePinLevel(self: *@This(), pin: u6) bool {
        return self.levels >> pin & 1 != 0;
    }
    pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
        const bit = @as(u64, 1) << pin;
        if (l) |v| self.levels = if (v) self.levels | bit else self.levels & ~bit;
    }
};

test "an IR detector holds its output down through a burst and lets go after it" {
    var pins: TestPins = .{};
    var r: IrReceiver = .{};
    r.wire(spi_bus.Pins.of(TestPins, &pins), .{ .a = 14, .data = 15 });
    try std.testing.expect(pins.devicePinLevel(15));
    // A 38 kHz carrier at a quarter duty: high for 6.6 µs in every 26.3
    var now: u64 = 1_000_000;
    for (0..21) |_| {
        _ = r.pinsPoll(1 << 14, now);
        try std.testing.expect(!pins.devicePinLevel(15));
        now += 6_600;
        _ = r.pinsPoll(0, now);
        // The gaps within the burst are no end to it
        try std.testing.expect(!pins.devicePinLevel(15));
        now += 19_700;
    }
    // The space after it: it waits a moment, then lets its output back up
    try std.testing.expectEqual(@as(?u64, now - 19_700 + hold_ns), r.pinsPoll(0, now));
    try std.testing.expect(!pins.devicePinLevel(15));
    _ = r.pinsPoll(0, now + hold_ns);
    try std.testing.expect(pins.devicePinLevel(15));
}
