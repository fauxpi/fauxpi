//! A knob or a light sensor on one of the converter's pins: either way a divider across the
//! 3.3 V rail, with the pin on the middle of it, so what the firmware reads is how far round
//! the knob is or how much light is falling on the sensor.
//!
//! A real light sensor is a photoresistor with a fixed resistor under it, which is not linear
//! in light at all; what it is here is linear, since a dial that reads as what it is set to is
//! worth more in a simulator than the curve of one particular part.

const std = @import("std");
const analog_pin = @import("analog_pin.zig");
const pin_lines = @import("pin_lines.zig");
const spi_bus = @import("spi_bus.zig");

/// The rail it is across: a Pico's 3.3 V.
pub const supply_mv: u16 = 3300;

pub const Potentiometer = struct {
    pub const Variant = enum { potentiometer, light_sensor };

    variant: Variant = .potentiometer,
    /// How far round it is turned, or how bright the light on it is, in thousandths of the
    /// whole: 0 is one end of its travel (or the dark), 1000 the other.
    position: i32 = 500,
    /// The GPIO its wiper is on, which has to be one of the converter's (26 to 29).
    pin: u6 = 26,

    /// Where it is wired: its wiper on the data pin, its ends across the rail.
    pub fn wire(self: *Potentiometer, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        _ = pins;
        self.pin = lines.data;
    }

    /// The voltage on its wiper, which does not change of itself: a knob stays where it is put.
    pub fn analogMv(self: *Potentiometer, pin: u6, now_us: u64) u16 {
        _ = pin;
        _ = now_us;
        return self.wiperMv();
    }

    pub fn wiperMv(self: *const Potentiometer) u16 {
        const p = std.math.clamp(self.position, 0, 1000);
        return @intCast(@divTrunc(@as(i32, supply_mv) * p, 1000));
    }

    pub fn analogSource(self: *Potentiometer) analog_pin.Source {
        return .of(Potentiometer, self);
    }

    pub fn powerOn(self: *Potentiometer) void {
        _ = self;
    }
};

test "a knob's wiper is as far up the rail as the knob is round" {
    var k: Potentiometer = .{};
    try std.testing.expectEqual(@as(u16, 1650), k.wiperMv());
    k.position = 0;
    try std.testing.expectEqual(@as(u16, 0), k.wiperMv());
    k.position = 1000;
    try std.testing.expectEqual(@as(u16, 3300), k.wiperMv());
    k.position = 250;
    try std.testing.expectEqual(@as(u16, 825), k.analogMv(26, 0));
    // No further round than the end of its travel
    k.position = 4000;
    try std.testing.expectEqual(@as(u16, 3300), k.wiperMv());
}
