//! A two-axis analogue joystick: a thumbstick with a potentiometer each way, as the Pico's ADC
//! reads them. Each axis is a divider across 3.3 V, so the middle of its travel is half of it.

const std = @import("std");
const analog_pin = @import("analog_pin.zig");
const pin_lines = @import("pin_lines.zig");
const spi_bus = @import("spi_bus.zig");

/// The voltage its pins are across: a Pico's 3.3 V rail.
pub const supply_mv: u16 = 3300;

pub const Joystick = struct {
    /// How far it is pushed along each axis (X, then Y), in thousandths of its travel: -1000
    /// hard over one way, 1000 the other, 0 in the middle, where it springs back to.
    position: [2]i32 = .{ 0, 0 },
    /// The GPIOs its two wipers are on, which must be the ADC's (26 to 29).
    pins: [2]u6 = .{ 26, 27 },

    /// Where it is wired: its X axis on the A pin, its Y axis on the B pin.
    pub fn wire(self: *Joystick, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        _ = pins;
        self.pins = .{ lines.a, lines.b };
    }

    /// The voltage on one of its wipers, which does not change of itself: a joystick stays
    /// where it is put.
    pub fn analogMv(self: *Joystick, pin: u6, now_us: u64) u16 {
        _ = now_us;
        const axis: usize = if (pin == self.pins[1]) 1 else 0;
        return axisMv(self.position[axis]);
    }

    /// Where a wiper sits for a position: the middle of the supply, give or take half of it.
    pub fn axisMv(position: i32) u16 {
        const p = std.math.clamp(position, -1000, 1000);
        return @intCast(@divTrunc(@as(i32, supply_mv) * (1000 + p), 2000));
    }

    pub fn analogSource(self: *Joystick) analog_pin.Source {
        return .of(Joystick, self);
    }

    pub fn powerOn(self: *Joystick) void {
        _ = self;
    }
};

test "a joystick's wipers sit at half its supply in the middle, and at either end hard over" {
    var j: Joystick = .{};
    j.pins = .{ 26, 27 };
    try std.testing.expectEqual(@as(u16, 1650), j.analogMv(26, 0));
    try std.testing.expectEqual(@as(u16, 1650), j.analogMv(27, 0));
    j.position = .{ 1000, -1000 };
    try std.testing.expectEqual(@as(u16, 3300), j.analogMv(26, 0));
    try std.testing.expectEqual(@as(u16, 0), j.analogMv(27, 0));
    // Past its travel is no further than the end of it
    j.position = .{ 5000, 0 };
    try std.testing.expectEqual(@as(u16, 3300), j.analogMv(26, 0));
}
