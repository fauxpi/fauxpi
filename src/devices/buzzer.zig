//! A buzzer on a pin: a piezo disc that sounds at whatever rate the pin is driven, which is
//! how every tone a Pico plays is made. There is nothing to decode but the time between
//! edges, so that is what this measures — the frequency the firmware is asking for, and the
//! note it is nearest to.
//!
//! An active buzzer (one with its own oscillator) sounds while its pin is simply held high;
//! this is a passive one, which is what the examples drive, and silence is a pin that is not
//! moving at all.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// How long a pin can go without an edge before the tone has stopped. A sixteenth of a second
/// is under the lowest note anything plays, and short enough that a rest is heard as one.
pub const silence_ns: u64 = 62_500_000;

pub const Buzzer = struct {
    /// What it is sounding at, in hertz; zero while it is silent.
    hz: f32 = 0,
    /// How much of the time its pin is high, which is the tone's shape rather than how loud it
    /// is: a piezo is as loud as the voltage across it, and that is all or nothing here.
    duty: f32 = 0,

    /// When its pin last went up, and the period before that one.
    rose_ns: ?u64 = null,
    period_ns: u64 = 0,
    high_ns: u64 = 0,
    level: bool = false,
    last_ns: u64 = 0,
    started: bool = false,

    /// Changes whenever what it shows does.
    gen: u32 = 0,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 16,

    pub fn wire(self: *Buzzer, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
    }

    /// Times the pin: a cycle is one rising edge to the next, and its high part is the duty.
    /// Left alone for long enough, it has stopped sounding.
    pub fn pinsPoll(self: *Buzzer, levels: u64, now_ns: u64) ?u64 {
        if (!self.started) {
            self.started = true;
            self.last_ns = now_ns;
            self.level = levels >> self.data_pin & 1 != 0;
            return now_ns + silence_ns;
        }
        const high = levels >> self.data_pin & 1 != 0;
        // What the pin was doing since the last look, which is what it was at that look: the
        // chip shows a watcher every edge, so there is nothing in between to miss.
        if (self.level) self.high_ns += now_ns -| self.last_ns;
        self.last_ns = now_ns;

        if (high and !self.level) {
            // A cycle's worth: what it has been doing since the last time it went up
            if (self.rose_ns) |from| {
                const period = now_ns -| from;
                if (period > 0) {
                    self.period_ns = period;
                    self.set(1_000_000_000.0 / @as(f32, @floatFromInt(period)), @as(f32, @floatFromInt(self.high_ns)) / @as(f32, @floatFromInt(period)));
                }
            }
            self.rose_ns = now_ns;
            self.high_ns = 0;
        }
        self.level = high;

        // Nothing for a while: it has gone quiet
        if (self.rose_ns) |from| {
            if (now_ns -| from >= silence_ns) {
                self.rose_ns = null;
                self.high_ns = 0;
                self.set(0, 0);
            }
        }
        return (self.rose_ns orelse now_ns) + silence_ns;
    }

    fn set(self: *Buzzer, hz: f32, duty: f32) void {
        const d = std.math.clamp(duty, 0, 1);
        if (self.hz == hz and self.duty == d) return;
        self.hz = hz;
        self.duty = d;
        self.gen +%= 1;
    }

    pub fn sounding(self: *const Buzzer) bool {
        return self.hz > 0;
    }

    /// The note it is nearest to, as its letter and the octave it is in (A4 is 440 Hz), and
    /// how far off that note it is in hundredths of a semitone.
    pub fn note(self: *const Buzzer) ?struct { name: []const u8, octave: i32, cents: i32 } {
        if (!self.sounding()) return null;
        const names = [12][]const u8{ "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
        const from_a4 = 12 * std.math.log2(self.hz / 440.0);
        const midi = from_a4 + 69;
        const nearest: i32 = @intFromFloat(@round(midi));
        if (nearest < 0 or nearest > 127) return null;
        return .{
            .name = names[@intCast(@mod(nearest, 12))],
            .octave = @divFloor(nearest, 12) - 1,
            .cents = @intFromFloat(@round((midi - @as(f32, @floatFromInt(nearest))) * 100)),
        };
    }

    pub fn pinWatcher(self: *Buzzer) pin_watch.Watcher {
        return .of(Buzzer, self);
    }

    pub fn powerOn(self: *Buzzer) void {
        self.hz = 0;
        self.duty = 0;
        self.rose_ns = null;
        self.period_ns = 0;
        self.high_ns = 0;
        self.level = false;
        self.started = false;
        self.gen +%= 1;
    }
};

test "a buzzer sounds at the rate its pin is driven, and names the note" {
    var b: Buzzer = .{};
    b.data_pin = 16;
    const pin: u64 = 1 << 16;
    // A kilohertz, half the time high: a millisecond a cycle
    _ = b.pinsPoll(0, 0);
    var t: u64 = 0;
    for (0..20) |_| {
        _ = b.pinsPoll(pin, t);
        _ = b.pinsPoll(0, t + 500_000);
        t += 1_000_000;
    }
    try std.testing.expectApproxEqAbs(@as(f32, 1000), b.hz, 1);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), b.duty, 0.01);
    try std.testing.expect(b.sounding());

    // 440 Hz is an A, in the fourth octave, and bang on it
    var a: Buzzer = .{};
    a.data_pin = 16;
    _ = a.pinsPoll(0, 0);
    t = 0;
    const period: u64 = 1_000_000_000 / 440;
    for (0..20) |_| {
        _ = a.pinsPoll(pin, t);
        _ = a.pinsPoll(0, t + period / 2);
        t += period;
    }
    const n = a.note().?;
    try std.testing.expectEqualStrings("A", n.name);
    try std.testing.expectEqual(@as(i32, 4), n.octave);
    try std.testing.expect(@abs(n.cents) <= 2);

    // Left alone, it stops: no edge for longer than a note is held
    const due = b.pinsPoll(0, t + silence_ns + 1);
    try std.testing.expect(!b.sounding());
    try std.testing.expectEqual(@as(f32, 0), b.hz);
    try std.testing.expect(due != null);
    // And a pin simply held high is not a tone either
    _ = b.pinsPoll(pin, t + 2 * silence_ns);
    _ = b.pinsPoll(pin, t + 4 * silence_ns);
    try std.testing.expect(!b.sounding());
}
