//! A 28BYJ-48 stepper motor behind a ULN2003 driver board: four pins, one a coil, and the
//! order they are energised in is where the shaft goes. Wave drive, full step and half step
//! are all the same thing seen at different resolutions, so this reads the pattern on the four
//! pins as one of the eight half-step positions and follows it round, whichever a firmware is
//! driving it with.
//!
//! The motor itself is geared down about 64 to 1, so a turn of the shaft is 4096 half steps,
//! which is why one of these is slow and strong rather than quick.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How it is drawn: a shaft seen end on, with a mark on it to see it turn by.
pub const width = 120;
pub const height = 120;
const background: u32 = 0xff0e0e10;
const body_colour: u32 = 0xff3a3f4b;
const shaft_colour: u32 = 0xffb8bdc9;
const mark_colour: u32 = 0xffff9f0a;

/// Half steps to a turn of the output shaft: 64 steps a turn of the motor, geared down 64 to 1.
pub const half_steps_per_turn: i64 = 4096;

/// Which half-step position each pattern of energised coils is, by the four pins as a nibble
/// (coil 1 the lowest bit); null where it is not one at all, which includes the coils simply
/// being off.
fn phaseOf(coils: u4) ?i64 {
    return switch (coils) {
        0b0001 => 0,
        0b0011 => 1,
        0b0010 => 2,
        0b0110 => 3,
        0b0100 => 4,
        0b1100 => 5,
        0b1000 => 6,
        0b1001 => 7,
        else => null,
    };
}

pub const Stepper = struct {
    /// Where the shaft is, in half steps from where it started.
    position: i64 = 0,
    /// The half-step position the coils have it at, as far as it has seen.
    phase: ?i64 = null,
    /// Whether any coil is energised at all: let go of, a stepper is free to be turned by hand
    /// and holds nothing.
    holding: bool = false,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    /// The GPIOs its four coils are on, in the order they are driven.
    coil_pins: [4]u6 = .{ 10, 11, 12, 13 },

    /// Where it is wired: coils 1 to 4 on the data, clock, A and B pins.
    pub fn wire(self: *Stepper, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.coil_pins = .{ lines.data, lines.clk, lines.a, lines.b };
    }

    /// Follows the coils round. Between two patterns it takes the shorter way round, which is
    /// what the shaft does: four half steps either way is as far as it can be asked to go in
    /// one move, and a firmware that jumps further than that is one the motor would not keep
    /// up with anyway.
    pub fn pinsPoll(self: *Stepper, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        var coils: u4 = 0;
        for (self.coil_pins, 0..) |pin, i| {
            if (levels >> pin & 1 != 0) coils |= @as(u4, 1) << @intCast(i);
        }
        const holding = coils != 0;
        if (holding != self.holding) {
            self.holding = holding;
            self.gen +%= 1;
        }
        const phase = phaseOf(coils) orelse return null;
        const was = self.phase orelse {
            self.phase = phase;
            self.gen +%= 1;
            return null;
        };
        if (phase != was) {
            self.position += @mod(phase - was + 4, 8) - 4;
            self.phase = phase;
            self.gen +%= 1;
        }
        return null;
    }

    /// Where the shaft is pointing, in degrees from where it started.
    pub fn angleDeg(self: *const Stepper) f32 {
        const turns = @as(f32, @floatFromInt(@mod(self.position, half_steps_per_turn)));
        return turns * 360 / @as(f32, @floatFromInt(half_steps_per_turn));
    }

    /// How far it has turned, in whole steps (two half steps each), which is what a firmware
    /// counts.
    pub fn steps(self: *const Stepper) i64 {
        return @divTrunc(self.position, 2);
    }

    pub fn render(self: *const Stepper, out: []u32) void {
        @memset(out, background);
        const cx = width / 2;
        const cy = height / 2;
        drawDisc(out, cx, cy, 44, body_colour);
        drawDisc(out, cx, cy, 16, shaft_colour);
        // The mark on the shaft, where the coils have it
        const rad = (self.angleDeg() - 90) * std.math.pi / 180;
        var along: f32 = 10;
        while (along <= 38) : (along += 0.5) {
            const x = @as(f32, cx) + @cos(rad) * along;
            const y = @as(f32, cy) + @sin(rad) * along;
            drawDisc(out, @intFromFloat(@round(x)), @intFromFloat(@round(y)), 3, mark_colour);
        }
    }

    fn drawDisc(out: []u32, cx: usize, cy: usize, r: usize, colour: u32) void {
        const ri: isize = @intCast(r);
        var dy: isize = -ri;
        while (dy <= ri) : (dy += 1) {
            var dx: isize = -ri;
            while (dx <= ri) : (dx += 1) {
                if (dx * dx + dy * dy > ri * ri) continue;
                const x = @as(isize, @intCast(cx)) + dx;
                const y = @as(isize, @intCast(cy)) + dy;
                if (x < 0 or y < 0 or x >= width or y >= height) continue;
                out[@as(usize, @intCast(y)) * width + @as(usize, @intCast(x))] = colour;
            }
        }
    }

    pub fn pinWatcher(self: *Stepper) pin_watch.Watcher {
        return .of(Stepper, self);
    }

    pub fn powerOn(self: *Stepper) void {
        self.position = 0;
        self.phase = null;
        self.holding = false;
        self.gen +%= 1;
    }
};

test "a stepper follows its coils round, whichever way they are driven" {
    var s: Stepper = .{};
    s.coil_pins = .{ 10, 11, 12, 13 };
    const coil = struct {
        fn f(bits: u4) u64 {
            var levels: u64 = 0;
            for (0..4) |i| {
                if (bits >> @intCast(i) & 1 != 0) levels |= @as(u64, 1) << @intCast(10 + i);
            }
            return levels;
        }
    }.f;

    // Wave drive, a coil at a time: four full steps forwards, so eight half steps
    for ([_]u4{ 0b0001, 0b0010, 0b0100, 0b1000, 0b0001 }) |bits| _ = s.pinsPoll(coil(bits), 0);
    try std.testing.expectEqual(@as(i64, 8), s.position);
    try std.testing.expectEqual(@as(i64, 4), s.steps());
    try std.testing.expect(s.holding);

    // The same sequence backwards takes it back where it started
    for ([_]u4{ 0b1000, 0b0100, 0b0010, 0b0001 }) |bits| _ = s.pinsPoll(coil(bits), 0);
    try std.testing.expectEqual(@as(i64, 0), s.position);

    // Half stepping: eight patterns to a full cycle, so a half step at a time
    for ([_]u4{ 0b0011, 0b0010, 0b0110, 0b0100 }) |bits| _ = s.pinsPoll(coil(bits), 0);
    try std.testing.expectEqual(@as(i64, 4), s.position);

    // The coils off: it holds nothing, and stays where it was left
    _ = s.pinsPoll(0, 0);
    try std.testing.expect(!s.holding);
    try std.testing.expectEqual(@as(i64, 4), s.position);

    // A whole turn of the shaft is 4096 half steps, and comes back round to nothing
    s.position = half_steps_per_turn;
    try std.testing.expectApproxEqAbs(@as(f32, 0), s.angleDeg(), 0.01);
    s.position = half_steps_per_turn / 4;
    try std.testing.expectApproxEqAbs(@as(f32, 90), s.angleDeg(), 0.01);
}
