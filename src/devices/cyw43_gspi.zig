//! The CYW43's gSPI bus (as the Pico W's CYW43439 has it, on three of the RP2040's pins): the
//! functions of its SDIO interface (F1 the backplane, F2 the WLAN frames) over a half-duplex
//! SPI, with gSPI's own registers as function 0.
//!
//! It is driven pin by pin: the host clocks a 32-bit command, then either data to write, or
//! (after one more clock, to turn the data pin round) the reply, which goes on the data pin at
//! each rising edge for the host to sample while the clock is low. While it is not selected,
//! the data pin is its interrupt line.
//!
//! Until the host sets WORD_LENGTH_32, a 32-bit word goes as its low 16 bits then its high 16
//! (each MSB first); after, as its bytes in order (each MSB first).

const std = @import("std");
const Cyw43430 = @import("cyw43430.zig").Cyw43430;

pub const Gspi = struct {
    wifi: *Cyw43430,
    /// Whether it has power (WL_ON high): without, it is held in reset.
    powered: bool = false,

    // Function 0's registers
    bus_control: u8 = 0,
    resp_delay: [4]u8 = @splat(0),
    status_enable: u8 = 0,
    int_latched: u16 = 0,
    int_enable: u16 = 0,

    // The transaction
    selected: bool = false,
    clock: bool = false,
    /// Rising edges since it was selected, and the bits they brought.
    edges: u32 = 0,
    command_bits: u32 = 0,
    command: ?Command = null,
    /// What it drives the data pin to, while it replies.
    out: bool = false,
    /// The reply (its response delay, then the data), or what is being written.
    buf: [max_len + 64]u8 = undefined,
    buf_len: usize = 0,

    const max_len = 2048;
    const word_length_32 = 0x01;
    const interrupt_polarity_high = 0x20;
    const test_pattern: u32 = 0xfeed_bead;

    // SPI_INTERRUPT_REGISTER
    const f2_packet_available: u16 = 0x0020;
    // SPI_STATUS_REGISTER
    const status_f2_rx_ready: u32 = 0x20;
    const status_f2_pkt_available: u32 = 0x100;

    pub const Command = struct {
        write: bool,
        incr: bool,
        func: u2,
        addr: u17,
        len: u32,

        fn decode(v: u32) Command {
            const len: u32 = v & 0x7ff;
            return .{
                .write = v & (1 << 31) != 0,
                .incr = v & (1 << 30) != 0,
                .func = @truncate(v >> 28),
                .addr = @truncate(v >> 11),
                .len = if (len == 0) max_len else len,
            };
        }
    };

    /// The levels on its pins: its chip select, clock and the data pin (as the host drives it).
    /// Returns what it drives the data pin to, if anything: its reply, or (while it is not
    /// selected) its interrupt.
    pub fn pins(self: *Gspi, cs: bool, clock: bool, data: bool) ?bool {
        self.powered = true;
        const selected = !cs;
        if (selected and !self.selected) {
            self.edges = 0;
            self.command_bits = 0;
            self.command = null;
            self.buf_len = 0;
        } else if (!selected and self.selected) {
            self.finish();
        }
        self.selected = selected;
        if (!selected) {
            self.clock = clock;
            return self.interrupt();
        }
        const rising = clock and !self.clock;
        self.clock = clock;
        if (rising) self.edge(data);
        if (self.command) |c| if (!c.write and self.edges > 32) return self.out;
        return null;
    }

    /// WL_ON low: it is held in reset, and forgets what it was told.
    pub fn powerOff(self: *Gspi) void {
        if (!self.powered) return;
        self.* = .{ .wifi = self.wifi };
        self.wifi.reset();
    }

    /// Its interrupt line: active while an enabled interrupt is pending.
    pub fn interrupt(self: *const Gspi) bool {
        const pending = self.interrupts() & self.int_enable != 0;
        return if (self.bus_control & interrupt_polarity_high != 0) pending else !pending;
    }

    fn interrupts(self: *const Gspi) u16 {
        var v = self.int_latched;
        if (self.wifi.pendingFrameLen() != 0) v |= f2_packet_available;
        return v;
    }

    fn edge(self: *Gspi, data: bool) void {
        const n = self.edges;
        self.edges += 1;
        if (n < 32) {
            self.command_bits = self.command_bits << 1 | @intFromBool(data);
            if (n == 31) self.decode();
            return;
        }
        const c = self.command orelse return;
        if (c.write) {
            // The data written, a bit at a time
            const i = (n - 32) / 8;
            if (i >= self.buf.len) return;
            if ((n - 32) % 8 == 0) self.buf[i] = 0;
            self.buf[i] = self.buf[i] << 1 | @intFromBool(data);
            self.buf_len = i + 1;
        } else {
            // The reply: from the edge after the command (the turnaround's)
            const k = n - 32;
            const i = k / 8;
            self.out = i < self.buf_len and self.buf[i] & (@as(u8, 0x80) >> @intCast(k % 8)) != 0;
        }
    }

    fn wordMode32(self: *const Gspi) bool {
        return self.bus_control & word_length_32 != 0;
    }

    /// The command, from the bits as they came.
    fn decode(self: *Gspi) void {
        const r = self.command_bits;
        const v = if (self.wordMode32()) @byteSwap(r) else std.math.rotl(u32, r, 16);
        const c = Command.decode(v);
        self.command = c;
        if (c.write) return;
        // The reply: the function's response delay (F1's), then its data
        const delay: usize = if (c.func == 1) self.resp_delay[1] else 0;
        @memset(self.buf[0..delay], 0);
        const data = self.buf[delay..][0..c.len];
        self.read(c, data);
        self.buf_len = delay + c.len;
        if (!self.wordMode32()) swapHalves(self.buf[delay..][0 .. c.len & ~@as(usize, 1)]);
    }

    /// Deselected: what was written takes effect.
    fn finish(self: *Gspi) void {
        const c = self.command orelse return;
        if (!c.write) return;
        const data = self.buf[0..@min(self.buf_len, c.len)];
        if (!self.wordMode32()) swapHalves(data[0 .. data.len & ~@as(usize, 1)]);
        self.writeData(c, data);
        self.command = null;
    }

    /// In 16-bit mode, each 16-bit word's bytes go high first.
    fn swapHalves(b: []u8) void {
        var i: usize = 0;
        while (i + 1 < b.len) : (i += 2) std.mem.swap(u8, &b[i], &b[i + 1]);
    }

    fn read(self: *Gspi, c: Command, out: []u8) void {
        switch (c.func) {
            0 => for (out, 0..) |*b, i| {
                b.* = self.readRegister(@as(u32, c.addr) + @as(u32, @intCast(i)));
            },
            1 => self.wifi.readExtended(1, c.addr, c.incr, out),
            2 => self.wifi.readExtended(2, c.addr, c.incr, out),
            3 => @memset(out, 0), // (Bluetooth's)
        }
    }

    fn writeData(self: *Gspi, c: Command, data: []const u8) void {
        switch (c.func) {
            0 => for (data, 0..) |b, i| self.writeRegister(@as(u32, c.addr) + @as(u32, @intCast(i)), b),
            1 => self.wifi.writeExtended(1, c.addr, c.incr, data),
            2 => self.wifi.writeExtended(2, c.addr, c.incr, data),
            3 => {},
        }
    }

    fn status(self: *const Gspi) u32 {
        var v: u32 = 0;
        if (self.wifi.arm_running) v |= status_f2_rx_ready;
        const len = self.wifi.pendingFrameLen();
        if (len != 0) v |= status_f2_pkt_available | (@as(u32, @intCast(@min(len, 0x7ff))) << 9);
        return v;
    }

    fn readRegister(self: *const Gspi, addr: u32) u8 {
        return switch (addr) {
            0x00 => self.bus_control,
            0x01 => self.resp_delay[0],
            0x02 => self.status_enable,
            0x03 => 0,
            0x04, 0x05 => @truncate(self.interrupts() >> @intCast((addr - 0x04) * 8)),
            0x06, 0x07 => @truncate(self.int_enable >> @intCast((addr - 0x06) * 8)),
            0x08...0x0b => @truncate(self.status() >> @intCast((addr - 0x08) * 8)),
            // F1, F2 and F3's info: enabled and ready (F2 once the firmware runs), and their
            // largest transfers
            0x0c => 0x01 | 0x02,
            0x0d => 0x40 >> 6,
            0x0e => 0x01 | @as(u8, if (self.wifi.arm_running) 0x02 else 0),
            0x0f => 0x800 >> 10,
            0x14...0x17 => @truncate(test_pattern >> @intCast((addr - 0x14) * 8)),
            0x1c...0x1f => self.resp_delay[addr - 0x1c],
            else => 0,
        };
    }

    fn writeRegister(self: *Gspi, addr: u32, v: u8) void {
        switch (addr) {
            0x00 => self.bus_control = v & ~@as(u8, 0x80), // (WAKE_UP is not kept)
            0x01 => self.resp_delay[0] = v,
            0x02 => self.status_enable = v,
            // The latched interrupts are cleared by writing 1s
            0x04, 0x05 => self.int_latched &= ~(@as(u16, v) << @intCast((addr - 0x04) * 8)),
            0x06 => self.int_enable = (self.int_enable & 0xff00) | v,
            0x07 => self.int_enable = (self.int_enable & 0x00ff) | @as(u16, v) << 8,
            0x1c...0x1f => self.resp_delay[addr - 0x1c] = v,
            else => {},
        }
    }
};

/// A CYW43439 on its gSPI bus, for a board to put on its pins: its network reached through
/// `io`, as a Raspberry Pi's Wi-Fi's is.
pub fn create(gpa: std.mem.Allocator, io: ?std.Io, mac: [6]u8) !*Gspi {
    const wifi = try gpa.create(Cyw43430);
    errdefer gpa.destroy(wifi);
    wifi.* = .{ .chip = .cyw43439, .mac_address = mac };
    wifi.net.io = io;
    wifi.reset();
    const g = try gpa.create(Gspi);
    g.* = .{ .wifi = wifi };
    return g;
}

pub fn destroy(g: *Gspi, gpa: std.mem.Allocator) void {
    g.wifi.deinit();
    gpa.destroy(g.wifi);
    gpa.destroy(g);
}

/// A host for the tests: it clocks words in and out as the Pico W's PIO program does.
const TestHost = struct {
    g: *Gspi,

    fn clockOut(self: TestHost, bytes: []const u8) void {
        for (bytes) |b| {
            for (0..8) |i| {
                const bit = b & (@as(u8, 0x80) >> @intCast(i)) != 0;
                _ = self.g.pins(false, false, bit);
                _ = self.g.pins(false, true, bit);
            }
        }
    }

    fn clockIn(self: TestHost, out: []u8) void {
        // The turnaround's clock, then a bit sampled with the clock low after each rising edge
        _ = self.g.pins(false, false, false);
        for (out) |*b| {
            b.* = 0;
            for (0..8) |_| {
                _ = self.g.pins(false, true, false);
                const bit = self.g.pins(false, false, false) orelse false;
                b.* = b.* << 1 | @intFromBool(bit);
            }
        }
    }

    fn transfer(self: TestHost, tx: []const u8, rx: []u8) void {
        _ = self.g.pins(false, false, false);
        self.clockOut(tx);
        if (rx.len != 0) self.clockIn(rx);
        _ = self.g.pins(true, false, false);
    }

    fn cmd(write: bool, func: u32, addr: u32, len: u32) u32 {
        return @as(u32, @intFromBool(write)) << 31 | 1 << 30 | func << 28 | (addr & 0x1ffff) << 11 | len;
    }
};

test "gSPI: the test pattern in 16-bit mode, then 32-bit mode's registers" {
    const wifi = try std.testing.allocator.create(Cyw43430);
    defer std.testing.allocator.destroy(wifi);
    wifi.* = .{ .chip = .cyw43439 };
    var g: Gspi = .{ .wifi = wifi };
    const host: TestHost = .{ .g = &g };

    // 16-bit mode: a word goes as its low half, then its high half
    const swap = struct {
        fn f(v: u32) [4]u8 {
            const r = std.math.rotl(u32, v, 16);
            return .{ @truncate(r >> 24), @truncate(r >> 16), @truncate(r >> 8), @truncate(r) };
        }
    }.f;
    var rx: [4]u8 = undefined;
    host.transfer(&swap(TestHost.cmd(false, 0, 0x14, 4)), &rx);
    const got = std.math.rotl(u32, std.mem.readInt(u32, &rx, .big), 16);
    try std.testing.expectEqual(@as(u32, 0xfeed_bead), got);

    // Into 32-bit mode, with a response delay of 4
    var w: [8]u8 = undefined;
    w[0..4].* = swap(TestHost.cmd(true, 0, 0x00, 4));
    w[4..8].* = swap(0x0004_00b3);
    host.transfer(&w, &.{});
    try std.testing.expectEqual(@as(u8, 0x33), g.bus_control);

    // 32-bit mode: bytes in order; F0's test pattern read back as little-endian bytes
    var c: [4]u8 = undefined;
    std.mem.writeInt(u32, &c, TestHost.cmd(false, 0, 0x14, 4), .little);
    host.transfer(&c, &rx);
    try std.testing.expectEqual(@as(u32, 0xfeed_bead), std.mem.readInt(u32, &rx, .little));

    // F1 reads come after F1's response delay
    var d: [5]u8 = undefined;
    std.mem.writeInt(u32, d[0..4], TestHost.cmd(true, 0, 0x1d, 1), .little);
    d[4] = 4;
    host.transfer(d[0..5], &.{});
    try std.testing.expectEqual(@as(u8, 4), g.resp_delay[1]);

    // Not selected, the data pin is its interrupt (none pending: low, its polarity being high)
    try std.testing.expectEqual(@as(?bool, false), g.pins(true, false, false));
}
