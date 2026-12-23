//! An I2C device on two GPIOs rather than on one of the chip's I2C controllers: what the
//! firmware bit-bangs, with PIO or by hand. Both lines are open collector — either end pulls one
//! down and a resistor holds it up — so all this does is pull SDA down when it has something to
//! say, and read the bus off the edges of the clock the master makes.
//!
//! The device itself is any of the ones on I2C (`i2c_bus.Device`): this only puts the bits
//! together into the bytes it already knows how to answer.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

pub const PinI2c = struct {
    /// The device the bytes are for, once there is one to give them to.
    device: ?i2c_bus.Device = null,
    pins: ?spi_bus.Pins = null,
    sda: u6 = 2,
    scl: u6 = 3,

    /// The levels the two lines were at when it last looked.
    sda_high: bool = true,
    scl_high: bool = true,
    /// What the transfer under way is doing.
    state: enum {
        /// Nothing: between a STOP and the next START, or after a NACK.
        idle,
        /// Taking the address byte that follows a START.
        address,
        /// Taking bytes the master is writing.
        write,
        /// Giving bytes the master is reading.
        read,
    } = .idle,
    /// Which bit of the byte the clock is on: 0 to 7 for the byte itself, 8 for the
    /// acknowledgement that follows it, and 9 once that has been clocked too.
    slot: u4 = 0,
    /// The bits taken so far, and the byte being given out.
    shift: u8 = 0,
    out: u8 = 0,
    /// Whether it is holding SDA down, so that what it sees there is its own doing.
    driving: bool = false,

    /// Shows it the lines. It has nothing to come back for of its own: everything it does is on
    /// an edge of the master's clock.
    pub fn pinsPoll(self: *PinI2c, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        const sda = self.levelOf(levels, self.sda);
        const scl = self.levelOf(levels, self.scl);
        const was_sda = self.sda_high;
        const was_scl = self.scl_high;
        self.sda_high = sda;
        self.scl_high = scl;
        // SDA moving while the clock is up is a START or a STOP, not a bit
        if (scl and was_scl and sda != was_sda and !self.driving) {
            if (sda) self.stop() else self.start();
            return null;
        }
        if (scl and !was_scl) self.clockRose(sda);
        if (!scl and was_scl) self.clockFell();
        return null;
    }

    /// A line's level: the bus itself where there is one, since what this device has just done
    /// to it is not in the levels it was shown.
    fn levelOf(self: *const PinI2c, levels: u64, pin: u6) bool {
        if (self.pins) |p| return p.level(pin);
        return levels >> pin & 1 != 0;
    }

    fn start(self: *PinI2c) void {
        self.release();
        self.state = .address;
        self.slot = 0;
        self.shift = 0;
    }

    fn stop(self: *PinI2c) void {
        self.release();
        if (self.state != .idle) {
            if (self.device) |d| d.stop();
        }
        self.state = .idle;
        self.slot = 0;
    }

    /// The clock went up: whoever is listening reads the bit that is on the line.
    fn clockRose(self: *PinI2c, sda: bool) void {
        if (self.state == .idle) return;
        if (self.slot < 8) {
            // The master's bit to take, unless this byte is the device's to give
            if (self.state != .read) self.shift = self.shift << 1 | @intFromBool(sda);
        } else if (self.state == .read and sda) {
            // The master did not acknowledge the byte it read: it has had enough of them
            self.state = .idle;
        }
        if (self.slot < 9) self.slot += 1;
    }

    /// The clock went down: whoever is speaking next puts its bit on the line.
    fn clockFell(self: *PinI2c) void {
        self.release();
        if (self.state == .idle) return;
        switch (self.slot) {
            // The byte is complete: acknowledge it, or let the master acknowledge the device's
            8 => {
                switch (self.state) {
                    .address => self.addressed(),
                    .write => {
                        const ack = if (self.device) |d| d.write(self.shift) orelse true else false;
                        if (ack) self.hold() else self.state = .idle;
                    },
                    else => {},
                }
                self.shift = 0;
            },
            // And after the acknowledgement, on to the next byte
            9 => {
                self.slot = 0;
                if (self.state == .read) self.nextOut();
            },
            else => if (self.state == .read) self.bitOut(),
        }
    }

    /// The address byte is in: whether this device answers to it, and which way the bytes after
    /// it are going.
    fn addressed(self: *PinI2c) void {
        const addr: u7 = @truncate(self.shift >> 1);
        const is_read = self.shift & 1 != 0;
        const d = self.device orelse {
            self.state = .idle;
            return;
        };
        if (!d.acks(addr)) {
            self.state = .idle;
            return;
        }
        d.start(addr, is_read);
        self.state = if (is_read) .read else .write;
        self.hold();
    }

    /// Takes the next byte to give out, now that the one before it was acknowledged.
    fn nextOut(self: *PinI2c) void {
        const d = self.device orelse return;
        self.out = d.read(false) orelse 0xff;
        self.bitOut();
    }

    /// Puts the bit the clock has reached on the line, most significant first.
    fn bitOut(self: *PinI2c) void {
        if (self.out >> @intCast(7 - @min(self.slot, 7)) & 1 == 0) self.hold();
    }

    fn hold(self: *PinI2c) void {
        self.driving = true;
        self.sda_high = false;
        if (self.pins) |p| p.drive(self.sda, false);
    }

    fn release(self: *PinI2c) void {
        if (!self.driving) return;
        self.driving = false;
        if (self.pins) |p| p.drive(self.sda, null);
    }

    pub fn watcher(self: *PinI2c) pin_watch.Watcher {
        return .of(PinI2c, self);
    }
};

/// A master bit-banging the bus, for the tests: both lines are open collector, so SDA is up only
/// while neither end holds it down.
const TestMaster = struct {
    bus: *PinI2c,
    /// Whether the master is letting each line up.
    sda: bool = true,
    scl: bool = true,
    /// Whether the device is holding SDA down.
    device_low: bool = false,

    const sda_pin: u6 = 2;
    const scl_pin: u6 = 3;

    pub fn devicePinLevel(self: *TestMaster, pin: u6) bool {
        if (pin == scl_pin) return self.scl;
        return self.sda and !self.device_low;
    }
    pub fn driveDevicePin(self: *TestMaster, pin: u6, l: ?bool) void {
        _ = pin;
        self.device_low = if (l) |v| !v else false;
    }

    fn poll(self: *TestMaster) void {
        _ = self.bus.pinsPoll(0, 0);
    }
    fn setScl(self: *TestMaster, v: bool) void {
        self.scl = v;
        self.poll();
    }
    fn setSda(self: *TestMaster, v: bool) void {
        self.sda = v;
        self.poll();
    }

    fn start(self: *TestMaster) void {
        self.setSda(true);
        self.setScl(true);
        self.setSda(false);
        self.setScl(false);
    }
    fn stop(self: *TestMaster) void {
        self.setSda(false);
        self.setScl(true);
        self.setSda(true);
    }
    fn writeBit(self: *TestMaster, bit: bool) void {
        self.setSda(bit);
        self.setScl(true);
        self.setScl(false);
    }
    fn readBit(self: *TestMaster) bool {
        self.setSda(true);
        self.setScl(true);
        const v = self.devicePinLevel(sda_pin);
        self.setScl(false);
        return v;
    }
    /// Writes a byte; whether the device acknowledged it (held SDA down for the ninth bit).
    fn writeByte(self: *TestMaster, byte: u8) bool {
        var bit: u4 = 8;
        while (bit > 0) {
            bit -= 1;
            self.writeBit(byte >> @intCast(bit) & 1 != 0);
        }
        return !self.readBit();
    }
    /// Reads a byte, acknowledging it (or not, which says it wants no more).
    fn readByte(self: *TestMaster, ack: bool) u8 {
        var v: u8 = 0;
        for (0..8) |_| v = v << 1 | @intFromBool(self.readBit());
        self.writeBit(!ack);
        return v;
    }
};

test "an I2C device on two pins answers to its address and reads out over them" {
    const Mcp9808 = @import("mcp9808.zig").Mcp9808;
    var dev: Mcp9808 = .{};
    var bus: PinI2c = .{ .device = dev.i2cDevice() };
    var master: TestMaster = .{ .bus = &bus };
    bus.pins = spi_bus.Pins.of(TestMaster, &master);

    // Nothing else on the bus answers
    master.start();
    try std.testing.expect(!master.writeByte(0x30 << 1));
    master.stop();

    // Its manufacturer is Microchip, in the two bytes of register 6
    master.start();
    try std.testing.expect(master.writeByte(0x18 << 1));
    try std.testing.expect(master.writeByte(0x06));
    master.start();
    try std.testing.expect(master.writeByte(0x18 << 1 | 1));
    const hi = master.readByte(true);
    const lo = master.readByte(false);
    master.stop();
    try std.testing.expectEqual(@as(u16, 0x0054), @as(u16, hi) << 8 | lo);
}
