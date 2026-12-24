//! A hobby servo on a pin. It is told where to go by how long its pin is held high: the
//! standard pulse is 1 ms hard over one way, 1.5 ms in the middle and 2 ms hard over the other,
//! repeated every 20 ms or so. The arm takes its time getting there, as a real one's does, and
//! stays where it was left when the pulses stop.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How it is drawn: the case, and the arm turning on its horn.
pub const width = 120;
pub const height = 120;
const case_w = 46;
const case_h = 62;
const arm_length = 44;
const arm_thickness = 7;

const background: u32 = 0xff0e0e10;
const case_colour: u32 = 0xff2c6bed;
const horn_colour: u32 = 0xffe6e6ea;
const arm_colour: u32 = 0xfff2f2f7;

pub const Servo = struct {
    /// The pulses it answers to, and how far over each takes it. A hobby servo's own range is
    /// about 180°, which is what it is held to: a longer pulse than it knows takes it no
    /// further than hard over.
    min_pulse_us: u32 = 1000,
    max_pulse_us: u32 = 2000,
    range_deg: f32 = 180,
    /// How fast the arm turns: 0.1 s for 60° is a common figure, so 600°/s.
    speed_deg_s: f32 = 600,

    /// The last pulse it was sent, and where that asks it to go (degrees from the middle).
    pulse_us: ?f32 = null,
    target_deg: f32 = 0,
    /// Where the arm is now, on its way there.
    angle_deg: f32 = 0,
    /// Changes whenever what it shows does.
    gen: u32 = 0,

    /// What the pin is doing, and when it went high.
    high: bool = false,
    rose_ns: ?u64 = null,
    moved_us: ?u64 = null,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 15,

    pub fn wire(self: *Servo, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
    }

    /// Times the pulses on its pin: each one that it knows asks it for an angle.
    pub fn pinsPoll(self: *Servo, levels: u64, now_ns: u64) ?u64 {
        const high = levels >> self.data_pin & 1 != 0;
        if (high == self.high) return null;
        self.high = high;
        if (high) {
            self.rose_ns = now_ns;
            return null;
        }
        const rose = self.rose_ns orelse return null;
        self.rose_ns = null;
        const us = @as(f32, @floatFromInt(now_ns -| rose)) / 1000;
        // Anything far outside the standard is not a pulse for it (nor is a PWM carrier)
        if (us < 400 or us > 3000) return null;
        self.pulse_us = us;
        self.target_deg = self.angleFor(us);
        return null;
    }

    /// Where a pulse of `us` asks for, hard over at either end of what it can do.
    fn angleFor(self: *const Servo, us: f32) f32 {
        const min: f32 = @floatFromInt(self.min_pulse_us);
        const max: f32 = @floatFromInt(self.max_pulse_us);
        const part = (us - min) / (max - min);
        return (std.math.clamp(part, 0, 1) - 0.5) * self.range_deg;
    }

    /// Turns the arm towards where it was last asked for, no faster than it can go.
    pub fn tick(self: *Servo, now_us: u64) void {
        const last = self.moved_us orelse {
            self.moved_us = now_us;
            return;
        };
        self.moved_us = now_us;
        const dt = @as(f32, @floatFromInt(now_us -| last)) / 1_000_000;
        const left = self.target_deg - self.angle_deg;
        if (@abs(left) < 0.01) return;
        const step = self.speed_deg_s * dt;
        self.angle_deg += if (@abs(left) <= step) left else std.math.sign(left) * step;
        self.gen +%= 1;
    }

    pub fn render(self: *const Servo, out: []u32) void {
        @memset(out, background);
        // Its case, stood up in the middle, with the horn on top
        const cx = width / 2;
        const case_top = height / 2 - 10;
        for (case_top..@min(height, case_top + case_h)) |y| {
            @memset(out[y * width + cx - case_w / 2 ..][0..case_w], case_colour);
        }
        drawDisc(out, cx, case_top, 9, horn_colour);

        // The arm, out of the horn at the angle it is at (0° straight up)
        const rad = (self.angle_deg - 90) * std.math.pi / 180;
        const dx = @cos(rad);
        const dy = @sin(rad);
        var along: f32 = 0;
        while (along <= arm_length) : (along += 0.5) {
            const x = @as(f32, @floatFromInt(cx)) + dx * along;
            const y = @as(f32, @floatFromInt(case_top)) + dy * along;
            drawDisc(out, @intFromFloat(@round(x)), @intFromFloat(@round(y)), arm_thickness / 2, arm_colour);
        }
        drawDisc(out, cx, case_top, 4, case_colour);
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

    pub fn pinWatcher(self: *Servo) pin_watch.Watcher {
        return .of(Servo, self);
    }

    pub fn powerOn(self: *Servo) void {
        self.pulse_us = null;
        self.high = false;
        self.rose_ns = null;
        self.moved_us = null;
        self.gen +%= 1;
    }
};

test "the pulse on its pin says where to go, and the arm takes its time getting there" {
    var s: Servo = .{};
    const on: u64 = @as(u64, 1) << 15;

    // The middle pulse leaves it where it is
    _ = s.pinsPoll(on, 0);
    _ = s.pinsPoll(0, 1500 * std.time.ns_per_us);
    try std.testing.expectApproxEqAbs(@as(f32, 0), s.target_deg, 0.01);

    // Hard over one way, and the other
    _ = s.pinsPoll(on, 20 * std.time.ns_per_ms);
    _ = s.pinsPoll(0, 20 * std.time.ns_per_ms + 1000 * std.time.ns_per_us);
    try std.testing.expectApproxEqAbs(@as(f32, -90), s.target_deg, 0.01);
    _ = s.pinsPoll(on, 40 * std.time.ns_per_ms);
    _ = s.pinsPoll(0, 40 * std.time.ns_per_ms + 2000 * std.time.ns_per_us);
    try std.testing.expectApproxEqAbs(@as(f32, 90), s.target_deg, 0.01);
    // A longer one than it knows takes it no further
    _ = s.pinsPoll(on, 60 * std.time.ns_per_ms);
    _ = s.pinsPoll(0, 60 * std.time.ns_per_ms + 2600 * std.time.ns_per_us);
    try std.testing.expectApproxEqAbs(@as(f32, 90), s.target_deg, 0.01);

    // The arm turns at its own speed: 90° takes it 150 ms, not one frame
    s.angle_deg = 0;
    s.tick(0);
    s.tick(16_000);
    try std.testing.expect(s.angle_deg > 8 and s.angle_deg < 11);
    var t: u64 = 16_000;
    while (t < 200_000) : (t += 16_000) s.tick(t);
    try std.testing.expectApproxEqAbs(@as(f32, 90), s.angle_deg, 0.01);
}

test "a PWM carrier it cannot answer leaves it where it was" {
    var s: Servo = .{};
    s.target_deg = 30;
    const on: u64 = @as(u64, 1) << 15;
    // A 10 kHz carrier: every pulse is far too short to be one of its own
    var t: u64 = 0;
    while (t < std.time.ns_per_ms) : (t += 100 * std.time.ns_per_us) {
        _ = s.pinsPoll(on, t);
        _ = s.pinsPoll(0, t + 50 * std.time.ns_per_us);
    }
    try std.testing.expectApproxEqAbs(@as(f32, 30), s.target_deg, 0.01);
    try std.testing.expectEqual(@as(?f32, null), s.pulse_us);
}
