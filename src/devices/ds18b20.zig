//! A Maxim DS18B20 thermometer on a 1-Wire bus: one pin, pulled up, which either end pulls down
//! to speak. The master starts everything — a reset, then a slot for each bit — and the device
//! answers inside the slots the master makes for it, which is why all of this is timed from the
//! edges rather than clocked.

const std = @import("std");
const pin_lines = @import("pin_lines.zig");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

/// The timings the bus runs to, in nanoseconds: a reset is the master holding the line down for
/// 480 µs or more; a device answers it after a moment with a presence pulse of its own. In a
/// slot, the master holds the line down briefly for a one and for the whole slot for a zero, so
/// half way through is where to read it; a device sending a zero holds the line down itself for
/// the rest of the slot.
const reset_ns = 410_000;
const presence_wait_ns = 30_000;
const presence_ns = 120_000;
const sample_ns = 30_000;
const slot_ns = 60_000;

/// What each command asks of it.
const Command = struct {
    const read_rom = 0x33;
    const match_rom = 0x55;
    const skip_rom = 0xcc;
    const search_rom = 0xf0;
    const alarm_search = 0xec;
    const convert_t = 0x44;
    const write_scratchpad = 0x4e;
    const read_scratchpad = 0xbe;
};

/// How long it takes to measure, in nanoseconds: its longest, at twelve bits.
const convert_ns = 750_000_000;

pub const Ds18b20 = struct {
    /// How warm it is, in hundredths of a degree.
    centi_celsius: i32 = 2500,
    /// Its 48-bit serial number, which with its family code and a check byte is the ROM code
    /// that tells it from the others on the bus.
    serial: u48 = 0x00_0016_f1a4_c3,
    /// Its alarm thresholds and configuration, as the scratchpad holds them.
    th: u8 = 0x4b,
    tl: u8 = 0x46,
    config: u8 = 0x7f,

    /// What the next byte (or bit) off the bus means.
    expect: enum {
        /// A ROM command, which says which devices the rest is for.
        rom_cmd,
        /// The ROM code of the device a MATCH ROM is for.
        match_rom,
        /// A function command, for the devices still listening.
        fn_cmd,
        /// The three bytes of a WRITE SCRATCHPAD.
        write_scratchpad,
        /// The bits of a ROM search, which this device is in until it differs from the master.
        search,
        /// Nothing: the rest of this is for another device.
        ignore,
    } = .rom_cmd,
    /// What has been shifted in off the bus, least significant bit first, and how much of it.
    rx: u8 = 0,
    rx_bits: u4 = 0,
    /// How many bytes of a run of them have come in.
    rx_count: usize = 0,
    /// What it has to send, least significant bit of the first byte first.
    tx: [9]u8 = @splat(0),
    tx_bits: u8 = 0,
    tx_sent: u8 = 0,
    /// Where a ROM search has got to: which bit, and which of the three slots of it.
    search_bit: u6 = 0,
    search_step: u2 = 0,
    /// When the measurement it was asked for will be ready, if it is measuring.
    convert_at_ns: ?u64 = null,

    /// What it is waiting to do, and when.
    action: enum { none, presence_start, presence_end, sample, release } = .none,
    at_ns: u64 = 0,
    /// Whether it is holding the line down itself, and the level it last saw.
    driving: bool = false,
    line_high: bool = true,
    /// When the line last went down.
    fell_ns: u64 = 0,

    pins: ?spi_bus.Pins = null,
    data_pin: u6 = 15,

    pub fn wire(self: *Ds18b20, pins: spi_bus.Pins, lines: pin_lines.Lines) void {
        self.pins = pins;
        self.data_pin = lines.data;
        self.release();
    }

    /// Its ROM code: the family code of a DS18B20, its serial number, and a check byte.
    pub fn rom(self: *const Ds18b20) u64 {
        var bytes: [8]u8 = undefined;
        bytes[0] = 0x28;
        std.mem.writeInt(u48, bytes[1..7], self.serial, .little);
        bytes[7] = crc8(bytes[0..7]);
        return std.mem.readInt(u64, &bytes, .little);
    }

    /// Its scratchpad: the measurement in sixteenths of a degree, its thresholds, and the bytes
    /// the datasheet fixes.
    pub fn scratchpad(self: *const Ds18b20) [9]u8 {
        const sixteenths: i16 = @intCast(@divTrunc(self.centi_celsius * 16, 100));
        var out: [9]u8 = .{ 0, 0, self.th, self.tl, self.config, 0xff, 0x0c, 0x10, 0 };
        std.mem.writeInt(i16, out[0..2], sixteenths, .little);
        out[8] = crc8(out[0..8]);
        return out;
    }

    /// Takes the bus as it is now, and says when it next has something to do.
    pub fn pinsPoll(self: *Ds18b20, levels: u64, now_ns: u64) ?u64 {
        if (self.action != .none and now_ns >= self.at_ns) self.act(now_ns);
        // (What it has just done to the line is not in `levels`, which is how the pins were
        // before this look at them, so the line itself is what to go by where there is one)
        const high = if (self.pins != null) self.levelNow() else levels >> self.data_pin & 1 != 0;
        // While it is holding the line down itself, what is on the bus is its own doing
        if (!self.driving and high != self.line_high) {
            self.line_high = high;
            if (!high) self.fell(now_ns) else self.rose(now_ns);
        }
        return if (self.action == .none) null else self.at_ns;
    }

    /// Does whatever it was waiting to do.
    fn act(self: *Ds18b20, now_ns: u64) void {
        const what = self.action;
        self.action = .none;
        switch (what) {
            .none => {},
            // Answering a reset: it holds the line down long enough for the master to see it
            .presence_start => {
                self.hold();
                self.after(.presence_end, now_ns + presence_ns);
            },
            .presence_end, .release => self.release(),
            // Half way through a slot the master made for a bit of its own
            .sample => self.take(self.levelNow(), now_ns),
        }
    }

    /// The line's level now, as the chip has it.
    fn levelNow(self: *const Ds18b20) bool {
        const p = self.pins orelse return true;
        return p.level(self.data_pin);
    }

    /// The master pulled the line down: the start of a slot, or of a reset.
    fn fell(self: *Ds18b20, now_ns: u64) void {
        self.fell_ns = now_ns;
        if (self.owes()) {
            // A slot for a bit of its own: a zero it must hold the line down for, a one it
            // need do nothing about
            if (!self.nextBit(now_ns)) {
                self.hold();
                self.after(.release, now_ns + slot_ns);
            }
        } else if (self.expect != .ignore) {
            self.after(.sample, now_ns + sample_ns);
        }
    }

    /// The line came back up: a reset, if it was down long enough.
    fn rose(self: *Ds18b20, now_ns: u64) void {
        if (now_ns - self.fell_ns < reset_ns) return;
        self.expect = .rom_cmd;
        self.rx = 0;
        self.rx_bits = 0;
        self.rx_count = 0;
        self.tx_bits = 0;
        self.tx_sent = 0;
        self.convert_at_ns = null;
        self.after(.presence_start, now_ns + presence_wait_ns);
    }

    /// Whether the next slot is one for it to answer in.
    fn owes(self: *const Ds18b20) bool {
        if (self.expect == .search) return self.search_step != 2;
        if (self.convert_at_ns != null) return true;
        return self.tx_sent < self.tx_bits;
    }

    /// The next bit it has to send.
    fn nextBit(self: *Ds18b20, now_ns: u64) bool {
        if (self.expect == .search) {
            const bit = self.rom() >> self.search_bit & 1 != 0;
            const answer = if (self.search_step == 0) bit else !bit;
            self.search_step += 1;
            return answer;
        }
        // While it is measuring it answers a read with zeros, and with ones once it is done,
        // which it keeps doing until the next reset
        if (self.convert_at_ns) |at_ns| return now_ns >= at_ns;
        const bit = self.tx[self.tx_sent / 8] >> @intCast(self.tx_sent % 8) & 1 != 0;
        self.tx_sent += 1;
        return bit;
    }

    /// Takes a bit the master sent.
    fn take(self: *Ds18b20, bit: bool, now_ns: u64) void {
        if (self.expect == .search) {
            // The master says which way to go: a device it does not pick drops out until the
            // next reset
            const mine = self.rom() >> self.search_bit & 1 != 0;
            self.search_step = 0;
            if (bit != mine) {
                self.expect = .ignore;
                return;
            }
            if (self.search_bit == 63) {
                self.expect = .fn_cmd;
                return;
            }
            self.search_bit += 1;
            return;
        }
        self.rx = self.rx >> 1 | @as(u8, @intFromBool(bit)) << 7;
        self.rx_bits += 1;
        if (self.rx_bits < 8) return;
        const byte = self.rx;
        self.rx = 0;
        self.rx_bits = 0;
        self.command(byte, now_ns);
    }

    /// Takes a whole byte the master sent, which is a command or part of one.
    fn command(self: *Ds18b20, byte: u8, now_ns: u64) void {
        switch (self.expect) {
            .rom_cmd => switch (byte) {
                Command.read_rom => self.send(&std.mem.toBytes(self.rom()), 64),
                Command.skip_rom => self.expect = .fn_cmd,
                Command.match_rom => {
                    self.expect = .match_rom;
                    self.rx_count = 0;
                },
                Command.search_rom => {
                    self.expect = .search;
                    self.search_bit = 0;
                    self.search_step = 0;
                },
                // It has no alarm set off, so it keeps out of an alarm search
                Command.alarm_search => self.expect = .ignore,
                else => self.expect = .ignore,
            },
            // The ROM code of the device the rest is for, a byte at a time
            .match_rom => {
                const want: u8 = @truncate(self.rom() >> @intCast(self.rx_count * 8));
                self.rx_count += 1;
                if (byte != want) {
                    self.expect = .ignore;
                } else if (self.rx_count == 8) {
                    self.expect = .fn_cmd;
                }
            },
            .fn_cmd => switch (byte) {
                // It measures, and answers a read with zeros until it has finished
                Command.convert_t => self.convert_at_ns = now_ns + convert_ns,
                Command.read_scratchpad => self.send(&self.scratchpad(), 72),
                Command.write_scratchpad => {
                    self.expect = .write_scratchpad;
                    self.rx_count = 0;
                },
                else => self.expect = .ignore,
            },
            .write_scratchpad => {
                switch (self.rx_count) {
                    0 => self.th = byte,
                    1 => self.tl = byte,
                    else => self.config = byte,
                }
                self.rx_count += 1;
                if (self.rx_count == 3) self.expect = .fn_cmd;
            },
            .search, .ignore => {},
        }
    }

    /// Lines up `bits` of `bytes` to send, one slot at a time.
    fn send(self: *Ds18b20, bytes: []const u8, bits: u8) void {
        @memset(&self.tx, 0);
        @memcpy(self.tx[0..@min(bytes.len, self.tx.len)], bytes[0..@min(bytes.len, self.tx.len)]);
        self.tx_bits = bits;
        self.tx_sent = 0;
    }

    fn hold(self: *Ds18b20) void {
        self.driving = true;
        self.line_high = false;
        if (self.pins) |p| p.drive(self.data_pin, false);
    }

    /// Lets the line back up. A 1-Wire bus is held up by a resistor and pulled down by whichever
    /// end has something to say; the resistor is this device's to stand in for, so letting go
    /// means holding the line up — and the chip's own output, when the master pulls down, wins
    /// over it, as a pull-up loses to a driven pin.
    fn release(self: *Ds18b20) void {
        self.driving = false;
        self.line_high = true;
        if (self.pins) |p| p.drive(self.data_pin, true);
    }

    fn after(self: *Ds18b20, what: @TypeOf(self.action), when_ns: u64) void {
        self.action = what;
        self.at_ns = when_ns;
    }

    pub fn pinWatcher(self: *Ds18b20) pin_watch.Watcher {
        return .of(Ds18b20, self);
    }

    pub fn powerOn(self: *Ds18b20) void {
        self.expect = .rom_cmd;
        self.rx = 0;
        self.rx_bits = 0;
        self.tx_bits = 0;
        self.tx_sent = 0;
        self.convert_at_ns = null;
        self.action = .none;
        self.release();
    }
};

/// The 1-Wire check byte: the CRC-8 of `bytes`, with the polynomial Maxim's devices use.
pub fn crc8(bytes: []const u8) u8 {
    var crc: u8 = 0;
    for (bytes) |b| {
        var x = b;
        for (0..8) |_| {
            const mix = (crc ^ x) & 1;
            crc >>= 1;
            if (mix != 0) crc ^= 0x8c;
            x >>= 1;
        }
    }
    return crc;
}

/// A 1-Wire bus with a master on it, for the tests: either end pulls it down, and a resistor
/// (the device, here) holds it up.
const TestBus = struct {
    dev: *Ds18b20,
    master_low: bool = false,
    device_low: bool = false,
    now: u64 = 1_000_000,

    pub fn devicePinLevel(self: *TestBus, pin: u6) bool {
        _ = pin;
        return !(self.master_low or self.device_low);
    }
    pub fn driveDevicePin(self: *TestBus, pin: u6, l: ?bool) void {
        _ = pin;
        self.device_low = if (l) |v| !v else false;
    }

    fn poll(self: *TestBus) void {
        _ = self.dev.pinsPoll(0, self.now);
    }
    fn wait(self: *TestBus, ns: u64) void {
        self.now += ns;
        self.poll();
    }

    /// Resets the bus, and says whether anything answered.
    fn reset(self: *TestBus) bool {
        self.master_low = true;
        self.poll();
        self.wait(480_000);
        self.master_low = false;
        self.poll();
        self.wait(70_000);
        const present = !self.devicePinLevel(0);
        self.wait(410_000);
        return present;
    }

    /// A slot with a bit of the master's in it: down for a moment for a one, for the whole slot
    /// for a zero.
    fn writeBit(self: *TestBus, bit: bool) void {
        self.master_low = true;
        self.poll();
        if (bit) {
            self.wait(6_000);
            self.master_low = false;
            self.poll();
            self.wait(24_000);
            self.wait(40_000);
        } else {
            self.wait(30_000);
            self.wait(30_000);
            self.master_low = false;
            self.poll();
            self.wait(10_000);
        }
    }

    /// A slot for a bit of the device's: the master starts it, then reads the line.
    fn readBit(self: *TestBus) bool {
        self.master_low = true;
        self.poll();
        self.wait(6_000);
        self.master_low = false;
        self.poll();
        self.wait(9_000);
        const bit = self.devicePinLevel(0);
        self.wait(60_000);
        return bit;
    }

    fn writeByte(self: *TestBus, byte: u8) void {
        for (0..8) |i| self.writeBit(byte >> @intCast(i) & 1 != 0);
    }
    fn readByte(self: *TestBus) u8 {
        var v: u8 = 0;
        for (0..8) |i| v |= @as(u8, @intFromBool(self.readBit())) << @intCast(i);
        return v;
    }
};

test "a DS18B20 answers a reset, gives its ROM code and reads out how warm it is" {
    var dev: Ds18b20 = .{ .centi_celsius = 2500 };
    var bus: TestBus = .{ .dev = &dev };
    dev.wire(spi_bus.Pins.of(TestBus, &bus), .{ .data = 15 });

    try std.testing.expect(bus.reset());
    bus.writeByte(Command.read_rom);
    var code: u64 = 0;
    for (0..8) |i| code |= @as(u64, bus.readByte()) << @intCast(i * 8);
    try std.testing.expectEqual(dev.rom(), code);
    // Its family code comes first, and its check byte is the one Maxim's devices work out
    try std.testing.expectEqual(@as(u8, 0x28), @as(u8, @truncate(code)));
    try std.testing.expectEqual(crc8(std.mem.toBytes(code)[0..7]), @as(u8, @truncate(code >> 56)));

    try std.testing.expect(bus.reset());
    bus.writeByte(Command.skip_rom);
    bus.writeByte(Command.read_scratchpad);
    var pad: [9]u8 = undefined;
    for (&pad) |*b| b.* = bus.readByte();
    try std.testing.expectEqual(dev.scratchpad(), pad);
    // 25 °C is 400 sixteenths of a degree
    try std.testing.expectEqual(@as(i16, 400), std.mem.readInt(i16, pad[0..2], .little));
}

test "a DS18B20 answers a read with zeros while it is measuring, and with ones once it is done" {
    var dev: Ds18b20 = .{};
    var bus: TestBus = .{ .dev = &dev };
    dev.wire(spi_bus.Pins.of(TestBus, &bus), .{ .data = 15 });
    try std.testing.expect(bus.reset());
    bus.writeByte(Command.skip_rom);
    bus.writeByte(Command.convert_t);
    try std.testing.expect(!bus.readBit());
    bus.now += convert_ns;
    try std.testing.expect(bus.readBit());
}
