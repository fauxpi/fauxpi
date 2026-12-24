//! A DHT22 temperature and humidity sensor: one pin, held up by a resistor, which either end
//! pulls down. The host asks for a reading by holding the line down for a moment; the sensor
//! answers with forty bits whose lengths are the bits themselves — a short time high is a zero
//! and a long one is a one — so all of this is timed rather than clocked.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// The timings it keeps to, in nanoseconds: the host's ask is at least a millisecond of the line
/// held down; the sensor waits a moment, answers with a low and a high of 80 µs each, and then
/// sends each bit as 50 µs down and a time up that says what the bit is.
const ask_ns = 1_000_000;
const answer_wait_ns = 30_000;
const answer_ns = 80_000;
const bit_low_ns = 50_000;
const zero_ns = 27_000;
const one_ns = 70_000;

pub const Dht = struct {
    /// How warm and how damp it is: tenths of a degree, and tenths of a percent.
    deci_celsius: i16 = 225,
    deci_humidity: u16 = 483,

    /// What it is in the middle of saying.
    state: enum {
        /// Nothing: waiting for the host to ask.
        idle,
        /// The low and then the high that say it heard.
        answer_low,
        answer_high,
        /// The low that starts a bit, and the high whose length is the bit.
        bit_low,
        bit_high,
        /// The low after the last bit, which is what makes that bit's length readable, and the
        /// letting go of the line that ends the whole thing.
        done_low,
        done,
    } = .idle,
    /// When what it is saying is over, and which bit it has got to.
    until_ns: u64 = 0,
    bit: u6 = 0,
    /// The reading it is sending, taken when the host asked for it.
    sending: [5]u8 = @splat(0),

    /// Whether it is holding the line down, and what the line was at when it last looked.
    driving: bool = false,
    line_high: bool = true,
    /// When the host pulled the line down, if it is still down.
    fell_ns: ?u64 = null,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 15,

    pub fn wire(self: *Dht, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.release();
    }

    /// The five bytes it sends: the humidity and the temperature, each in tenths and most
    /// significant byte first, and then a check byte.
    pub fn reading(self: *const Dht) [5]u8 {
        var out: [5]u8 = undefined;
        std.mem.writeInt(u16, out[0..2], self.deci_humidity, .big);
        const warmth: u16 = @intCast(@abs(self.deci_celsius));
        std.mem.writeInt(u16, out[2..4], if (self.deci_celsius < 0) warmth | 0x8000 else warmth, .big);
        out[4] = @truncate(@as(u16, out[0]) + out[1] + out[2] + out[3]);
        return out;
    }

    /// Takes the line as it is now, and says when it next has something to do.
    pub fn pinsPoll(self: *Dht, levels: u64, now_ns: u64) ?u64 {
        if (self.state != .idle and now_ns >= self.until_ns) self.next(now_ns);
        // (What it has just done to the line is not in `levels`, which is how the pins were
        // before this look at them, so the line itself is what to go by where there is one)
        const high = if (self.pins != null) self.levelNow() else levels >> self.data_pin & 1 != 0;
        if (!self.driving and high != self.line_high) {
            self.line_high = high;
            if (!high) {
                self.fell_ns = now_ns;
            } else if (self.fell_ns) |fell| {
                // The host has let the line back up: a long enough hold is an ask
                self.fell_ns = null;
                if (self.state == .idle and now_ns - fell >= ask_ns) {
                    self.sending = self.reading();
                    self.bit = 0;
                    self.state = .answer_low;
                    self.until_ns = now_ns + answer_wait_ns;
                }
            }
        }
        return if (self.state == .idle) null else self.until_ns;
    }

    /// Moves on to the next part of what it is saying.
    fn next(self: *Dht, now_ns: u64) void {
        switch (self.state) {
            .idle => {},
            // It heard: the line goes down and back up for 80 µs each
            .answer_low => {
                self.hold();
                self.state = .answer_high;
                self.until_ns = now_ns + answer_ns;
            },
            .answer_high => {
                self.release();
                self.state = .bit_low;
                self.until_ns = now_ns + answer_ns;
            },
            // Each bit begins with the line down for 50 µs
            .bit_low => {
                self.hold();
                self.state = .bit_high;
                self.until_ns = now_ns + bit_low_ns;
            },
            // And then up for as long as the bit says
            .bit_high => {
                self.release();
                const one = self.sending[self.bit / 8] >> @intCast(7 - self.bit % 8) & 1 != 0;
                self.bit += 1;
                self.state = if (self.bit >= 40) .done_low else .bit_low;
                self.until_ns = now_ns + @as(u64, if (one) one_ns else zero_ns);
            },
            // The line goes down once more, so that the last bit has an end to it
            .done_low => {
                self.hold();
                self.state = .done;
                self.until_ns = now_ns + bit_low_ns;
            },
            .done => {
                self.release();
                self.state = .idle;
            },
        }
    }

    fn levelNow(self: *const Dht) bool {
        const p = self.pins orelse return true;
        return p.level(self.data_pin);
    }

    /// Holds the line down, which is how it says anything at all.
    fn hold(self: *Dht) void {
        self.driving = true;
        self.line_high = false;
        if (self.pins) |p| p.drive(self.data_pin, false);
    }

    /// Lets the line back up: the resistor that holds a line like this up is the device's to
    /// stand in for, and the host's own output wins over it when the host pulls down.
    fn release(self: *Dht) void {
        self.driving = false;
        self.line_high = true;
        if (self.pins) |p| p.drive(self.data_pin, true);
    }

    pub fn pinWatcher(self: *Dht) pin_watch.Watcher {
        return .of(Dht, self);
    }

    pub fn powerOn(self: *Dht) void {
        self.state = .idle;
        self.bit = 0;
        self.fell_ns = null;
        self.release();
    }
};

test "it answers a hold of the line with forty bits whose lengths are the bits" {
    // The line itself: the device holds it down or lets it up, and the host pulling it down
    // wins over the resistor that otherwise holds it there, as a driven pin beats a pull-up
    const Line = struct {
        device_low: bool = false,
        host_low: bool = false,
        pub fn devicePinLevel(self: *@This(), pin: u6) bool {
            _ = pin;
            return !self.host_low and !self.device_low;
        }
        pub fn driveDevicePin(self: *@This(), pin: u6, l: ?bool) void {
            _ = pin;
            self.device_low = if (l) |v| !v else false;
        }
    };
    var line: Line = .{};
    var d: Dht = .{ .deci_celsius = -115, .deci_humidity = 652 };
    d.wire(spi_bus.Pins.of(Line, &line), .{ .data = 15 });

    const r = d.reading();
    try std.testing.expectEqual([5]u8{ 0x02, 0x8c, 0x80, 0x73, 0x81 }, r);

    // The host holds the line down for 20 ms and lets it up
    var now: u64 = 0;
    line.host_low = true;
    _ = d.pinsPoll(0, now);
    now += 20_000_000;
    line.host_low = false;
    var due = d.pinsPoll(0, now);

    // Then it reads each bit off how long the line stays up
    var bits: [40]u1 = undefined;
    var n: usize = 0;
    var up_from: ?u64 = null;
    var was = true;
    while (due) |at| {
        now = at;
        due = d.pinsPoll(0, now);
        const high = line.devicePinLevel(15);
        if (high != was) {
            if (high) up_from = now else if (up_from) |from| {
                // (The 80 µs that says it heard comes before the bits)
                if (now - from < answer_ns and n < bits.len) {
                    bits[n] = @intFromBool(now - from > (zero_ns + one_ns) / 2);
                    n += 1;
                }
            }
            was = high;
        }
    }
    try std.testing.expectEqual(@as(usize, 40), n);
    var got: [5]u8 = @splat(0);
    for (bits, 0..) |b, i| got[i / 8] = got[i / 8] << 1 | b;
    try std.testing.expectEqual(r, got);
}
