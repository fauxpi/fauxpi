//! An electret microphone on a board with an amplifier, as the Pico's ADC reads it: its output
//! sits at half the supply when it is quiet and swings either side of that with the sound it
//! hears, which here is a tone.

const std = @import("std");
const analog_pin = @import("analog_pin.zig");
const pin_lines = @import("pin_lines.zig");
const spi_bus = @import("spi_bus.zig");

/// Where its output sits with nothing to hear: half of the 3.3 V it is run from.
pub const bias_mv: u16 = 1650;

pub const Microphone = struct {
    /// The tone it hears, in hertz.
    frequency: u32 = 440,
    /// How loud, as the swing either side of its bias in millivolts.
    amplitude_mv: u32 = 200,
    /// The GPIO its output is on, which must be one of the ADC's (26 to 29).
    pin: u6 = 26,

    pub fn wire(self: *Microphone, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        _ = pins;
        self.pin = lines.data;
    }

    /// Its output now: the tone, sampled at `now_us`.
    pub fn analogMv(self: *Microphone, pin: u6, now_us: u64) u16 {
        _ = pin;
        if (self.frequency == 0 or self.amplitude_mv == 0) return bias_mv;
        const phase = @as(f64, @floatFromInt((now_us * self.frequency) % 1_000_000)) / 1_000_000.0;
        const swing = @as(f64, @floatFromInt(self.amplitude_mv)) * @sin(phase * 2.0 * std.math.pi);
        const mv = @as(f64, bias_mv) + swing;
        return @intFromFloat(std.math.clamp(mv, 0, 3300));
    }

    pub fn analogSource(self: *Microphone) analog_pin.Source {
        return .of(Microphone, self);
    }

    pub fn powerOn(self: *Microphone) void {
        _ = self;
    }
};

test "a microphone swings either side of its bias at the tone it hears" {
    var m: Microphone = .{ .frequency = 1000, .amplitude_mv = 300 };
    // A millisecond is one cycle of a kilohertz: a quarter in is the top of it, half the bias
    // again, and three quarters the bottom
    try std.testing.expectEqual(@as(u16, bias_mv), m.analogMv(26, 0));
    try std.testing.expectEqual(@as(u16, bias_mv + 300), m.analogMv(26, 250));
    try std.testing.expectEqual(@as(u16, bias_mv), m.analogMv(26, 500));
    try std.testing.expectEqual(@as(u16, bias_mv - 300), m.analogMv(26, 750));
    // Quiet, it sits at its bias
    m.amplitude_mv = 0;
    try std.testing.expectEqual(@as(u16, bias_mv), m.analogMv(26, 250));
}
