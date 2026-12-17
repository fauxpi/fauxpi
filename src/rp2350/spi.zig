//! The RP2350's SPI controllers (Arm PL022), as masters: each frame in the TX FIFO goes out at the
//! bit rate its prescaler sets, and what comes back goes into the RX FIFO. The host says what
//! comes back (`host.spiTransfer(instance, out, bits)`: from a selected device, or the RX pin);
//! in loopback (LBM) it is what went out. Slave mode is not modelled.

const std = @import("std");

pub const bases = [2]u32{ 0x4008_0000, 0x4008_8000 };
/// SPI0_IRQ and SPI1_IRQ.
pub const first_irq = 31;
/// DREQ_SPI0_TX: then SPI0_RX, SPI1_TX, SPI1_RX.
pub const first_dreq = 24;
const fifo_depth = 8;

const ror = 1 << 0;
const rt = 1 << 1;
const rx_half = 1 << 2;
const tx_half = 1 << 3;

fn Fifo() type {
    return struct {
        buf: [fifo_depth]u16 = undefined,
        head: u3 = 0,
        len: u4 = 0,

        fn push(self: *@This(), v: u16) bool {
            if (self.len == fifo_depth) return false;
            self.buf[self.head +% @as(u3, @truncate(self.len))] = v;
            self.len += 1;
            return true;
        }
        fn pop(self: *@This()) ?u16 {
            if (self.len == 0) return null;
            const v = self.buf[self.head];
            self.head +%= 1;
            self.len -= 1;
            return v;
        }
    };
}

pub const Spi = struct {
    instance: u1,
    cr0: u32 = 0,
    cr1: u32 = 0,
    cpsr: u32 = 0,
    imsc: u32 = 0,
    /// ROR and RT, the interrupts a write to ICR clears (the others follow the FIFOs).
    ris: u32 = 0,
    dmacr: u32 = 0,
    tx: Fifo() = .{},
    rx: Fifo() = .{},
    /// The frame going out, and when it is done (a system clock cycle).
    shifting: ?u16 = null,
    done_at: u64 = 0,
    /// When it last finished a frame (for the receive timeout).
    idle_from: u64 = 0,
    cycle: u64 = 0,

    fn enabled(self: *const Spi) bool {
        return self.cr1 & 2 != 0;
    }
    fn master(self: *const Spi) bool {
        return self.cr1 & 4 == 0;
    }
    pub fn bits(self: *const Spi) u5 {
        return @as(u5, @truncate(self.cr0 & 0xf)) + 1;
    }
    /// System clock cycles a bit (clk_peri is clk_sys).
    fn bitCycles(self: *const Spi) u64 {
        const scr = (self.cr0 >> 8) & 0xff;
        return @max(2, self.cpsr & 0xfe) * (1 + scr);
    }
    /// The clock's idle level (SPO).
    pub fn clockIdle(self: *const Spi) bool {
        return self.cr0 & (1 << 6) != 0;
    }

    /// Whether it is sending or has frames to send.
    pub fn busy(self: *const Spi) bool {
        return self.shifting != null or (self.enabled() and self.master() and self.tx.len > 0);
    }

    pub fn nextEvent(self: *const Spi) ?u64 {
        return if (self.shifting != null) self.done_at else null;
    }

    pub fn run(self: *Spi, host: anytype, until: u64) void {
        while (true) {
            if (self.shifting == null) self.begin(self.cycle);
            if (self.shifting == null or self.done_at > until) break;
            self.cycle = self.done_at;
            self.finish(host);
        }
        if (until > self.cycle) self.cycle = until;
    }

    fn begin(self: *Spi, t: u64) void {
        if (!self.enabled() or !self.master()) return;
        const out = self.tx.pop() orelse return;
        self.shifting = out;
        self.done_at = t + @as(u64, self.bits()) * self.bitCycles();
    }

    fn finish(self: *Spi, host: anytype) void {
        const mask: u16 = @truncate((@as(u32, 1) << self.bits()) - 1);
        const out = self.shifting.? & mask;
        const in = if (self.cr1 & 1 != 0) out else host.spiTransfer(self.instance, out, self.bits()) & mask;
        self.shifting = null;
        if (@hasDecl(@TypeOf(host.*), "spiFrame")) host.spiFrame(self.instance, out, in, self.bits(), self.tx.len == 0);
        if (!self.rx.push(in)) self.ris |= ror;
        self.idle_from = self.done_at;
    }

    fn rawIntr(self: *const Spi) u32 {
        var v = self.ris & (ror | rt);
        if (self.rx.len >= fifo_depth / 2) v |= rx_half;
        if (self.tx.len <= fifo_depth / 2) v |= tx_half;
        // Receive timeout: data waiting, and nothing for 32 bit periods
        if (self.rx.len > 0 and self.shifting == null and self.cycle >= self.idle_from + 32 * self.bitCycles()) v |= rt;
        return v;
    }

    pub fn irqPending(self: *const Spi) bool {
        return self.rawIntr() & self.imsc != 0;
    }

    pub fn txDreq(self: *const Spi) bool {
        return self.dmacr & 2 != 0 and self.tx.len < fifo_depth;
    }
    pub fn rxDreq(self: *const Spi) bool {
        return self.dmacr & 1 != 0 and self.rx.len > 0;
    }

    fn status(self: *const Spi) u32 {
        var v: u32 = 0;
        if (self.tx.len == 0) v |= 1;
        if (self.tx.len < fifo_depth) v |= 2;
        if (self.rx.len > 0) v |= 4;
        if (self.rx.len == fifo_depth) v |= 8;
        if (self.busy()) v |= 16;
        return v;
    }

    pub fn peek(self: *const Spi, off: u32) u32 {
        return switch (off) {
            0x00 => self.cr0,
            0x04 => self.cr1,
            0x08 => if (self.rx.len > 0) self.rx.buf[self.rx.head] else 0,
            0x0c => self.status(),
            0x10 => self.cpsr,
            0x14 => self.imsc,
            0x18 => self.rawIntr(),
            0x1c => self.rawIntr() & self.imsc,
            0x24 => self.dmacr,
            0xfe0 => 0x22,
            0xfe4 => 0x10,
            0xfe8 => 0x34,
            0xfec => 0x00,
            0xff0 => 0x0d,
            0xff4 => 0xf0,
            0xff8 => 0x05,
            0xffc => 0xb1,
            else => 0,
        };
    }

    pub fn read(self: *Spi, off: u32) u32 {
        if (off == 0x08) return self.rx.pop() orelse 0;
        return self.peek(off);
    }

    pub fn write(self: *Spi, host: anytype, now: u64, off: u32, val: u32) void {
        self.run(host, now);
        switch (off) {
            0x00 => self.cr0 = val & 0xffff,
            0x04 => self.cr1 = val & 0xf,
            0x08 => _ = self.tx.push(@truncate(val)),
            0x10 => self.cpsr = val & 0xff,
            0x14 => self.imsc = val & 0xf,
            0x20 => self.ris &= ~(val & (ror | rt)),
            0x24 => self.dmacr = val & 3,
            else => {},
        }
        if (self.shifting == null) self.begin(now);
    }
};

/// The SPI instance and line on a GPIO with the SPI function.
pub const Line = enum { rx, csn, sck, tx };
pub fn lineOf(pin: usize) struct { instance: u1, line: Line } {
    return .{ .instance = @truncate(pin >> 3), .line = @fromBackingInt(@intCast(pin & 3)) };
}

// ---- Tests ------------------------------------------------------------------------------------

const TestHost = struct {
    sent: std.ArrayList(u16) = .empty,

    pub fn spiTransfer(self: *TestHost, instance: u1, out: u16, n: u5) u16 {
        _ = instance;
        _ = n;
        self.sent.append(std.testing.allocator, out) catch unreachable;
        return ~out;
    }
};

test "frames go out at the bit rate, and what comes back is read" {
    var h: TestHost = .{};
    defer h.sent.deinit(std.testing.allocator);
    var s: Spi = .{ .instance = 0 };
    // 8 bits, prescaler 4, SCR 1: 8 cycles a bit, 64 a frame
    s.write(&h, 0, 0x00, 7 | 1 << 8);
    s.write(&h, 0, 0x10, 4);
    s.write(&h, 0, 0x04, 2);
    s.write(&h, 0, 0x08, 0x12);
    s.write(&h, 0, 0x08, 0x34);
    try std.testing.expect(s.peek(0x0c) & 16 != 0);
    s.run(&h, 127);
    try std.testing.expectEqual(@as(u32, 1), s.peek(0x0c) >> 2 & 1);
    try std.testing.expectEqual(@as(usize, 1), h.sent.items.len);
    s.run(&h, 128);
    try std.testing.expect(s.peek(0x0c) & 16 == 0);
    try std.testing.expectEqualSlices(u16, &.{ 0x12, 0x34 }, h.sent.items);
    try std.testing.expectEqual(@as(u32, 0xed), s.read(0x08));
    try std.testing.expectEqual(@as(u32, 0xcb), s.read(0x08));
}

test "loopback returns what is sent, and a full RX FIFO overruns" {
    var h: TestHost = .{};
    defer h.sent.deinit(std.testing.allocator);
    var s: Spi = .{ .instance = 1 };
    s.write(&h, 0, 0x00, 15);
    s.write(&h, 0, 0x10, 2);
    s.write(&h, 0, 0x04, 3);
    for (0..9) |i| {
        s.write(&h, i * 40, 0x08, 0xabc0 + @as(u32, @intCast(i)));
        s.run(&h, i * 40 + 32);
    }
    try std.testing.expectEqual(@as(usize, 0), h.sent.items.len);
    try std.testing.expect(s.peek(0x18) & ror != 0);
    try std.testing.expectEqual(@as(u32, 0xabc0), s.read(0x08));
}
