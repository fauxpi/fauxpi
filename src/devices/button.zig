//! A push button or a switch on a pin: a contact between the pin and ground, which is how
//! nearly every board wires one. While it is down it holds the pin low; while it is up it lets
//! go of the pin, and whatever the pin is pulled to decides what the firmware reads — a
//! pull-up, usually, so down reads 0 and up reads 1.
//!
//! It is also what a switch is: the only difference between the two is whether a finger off it
//! lets it back up, which is the panel's business rather than the pin's.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

pub const Button = struct {
    /// Whether it is held down.
    down: bool = false,
    /// How many times it has been pressed since the board came up.
    presses: u32 = 0,
    /// The GPIO it is on, and the chip to hold it down through.
    pin: u6 = 15,
    chip_pins: ?spi_bus.Pins = null,

    /// Where it is wired: its contact on the data pin, its other side to ground.
    pub fn wire(self: *Button, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.chip_pins = pins;
        self.pin = lines.data;
        self.drive();
    }

    /// Presses it or lets it go.
    pub fn press(self: *Button, down: bool) void {
        if (down and !self.down) self.presses +%= 1;
        self.down = down;
        self.drive();
    }

    /// Holds the pin down while it is, and lets go of it while it is not: a button is a piece
    /// of wire, so up it is nothing at all to the pin.
    fn drive(self: *Button) void {
        const p = self.chip_pins orelse return;
        p.drive(self.pin, if (self.down) false else null);
    }

    /// It has nothing to do of its own accord: it is where it is put, until a finger moves it.
    pub fn pinsPoll(self: *Button, levels: u64, now_ns: u64) ?u64 {
        _ = levels;
        _ = now_ns;
        self.drive();
        return null;
    }

    pub fn pinWatcher(self: *Button) pin_watch.Watcher {
        return .of(Button, self);
    }

    /// Keeps the pin where the panel's switch has it, while the board runs.
    pub fn tick(self: *Button, now_us: u64) void {
        _ = now_us;
        self.drive();
    }

    pub fn powerOn(self: *Button) void {
        self.presses = 0;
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
        } else {
            self.driven &= ~bit;
            // (The pin is pulled up, as a button's is)
            self.levels |= bit;
        }
    }
};

test "a button holds its pin down while it is pressed, and lets go of it otherwise" {
    var pins: TestPins = .{};
    var b: Button = .{};
    b.wire(spi_bus.Pins.of(TestPins, &pins), .{ .data = 15 });
    // Up: it is not driving the pin at all, so the pull decides
    try std.testing.expectEqual(@as(u64, 0), pins.driven);
    try std.testing.expect(pins.devicePinLevel(15));

    b.press(true);
    try std.testing.expectEqual(@as(u64, 1) << 15, pins.driven);
    try std.testing.expect(!pins.devicePinLevel(15));
    try std.testing.expectEqual(@as(u32, 1), b.presses);
    // Held down, it is still one press
    b.press(true);
    try std.testing.expectEqual(@as(u32, 1), b.presses);

    b.press(false);
    try std.testing.expectEqual(@as(u64, 0), pins.driven);
    try std.testing.expect(pins.devicePinLevel(15));
    b.press(true);
    try std.testing.expectEqual(@as(u32, 2), b.presses);
    // Switched off and on again, it has been pressed no times
    b.powerOn();
    try std.testing.expectEqual(@as(u32, 0), b.presses);
}
