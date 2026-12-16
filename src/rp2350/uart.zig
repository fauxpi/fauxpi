//! The RP2040's and RP2350's UARTs (Arm PL011). What is written to DR goes into the TX FIFO, and
//! out on TX a frame at a time at the baud rate IBRD and FBRD set (from clk_peri, which is
//! clk_sys), in the format LCR_H sets: a start bit, the data bits (the least first), a parity bit
//! if it has one, and its stop bits. What comes in on RX (`receive`) arrives the same way. TX's
//! level, and RX's (as a terminal on it drives it), are the pins' while their function is the
//! UART's. Flow control (CTS and RTS) is not modelled.

const std = @import("std");

/// Its interrupts' bits (in RIS, IMSC, MIS and ICR).
const rx_int = 1 << 4;
const tx_int = 1 << 5;
const rt_int = 1 << 6;
const oe_int = 1 << 10;

const fifo_depth = 32;
/// The most typed and waiting to come in on RX.
const pending_depth = 256;

fn Fifo(comptime n: usize) type {
    return struct {
        buf: [n]u8 = undefined,
        head: usize = 0,
        len: usize = 0,

        fn push(self: *@This(), v: u8) void {
            self.buf[(self.head + self.len) % n] = v;
            self.len += 1;
        }
        fn pop(self: *@This()) ?u8 {
            if (self.len == 0) return null;
            const v = self.buf[self.head];
            self.head = (self.head + 1) % n;
            self.len -= 1;
            return v;
        }
    };
}

/// A frame on the line: its bits (the first, the start bit, at bit 0), how many, and when it
/// started (a system clock cycle).
const Frame = struct {
    bits: u16,
    len: u4,
    start: u64,
    data: u8,
};

pub const Uart = struct {
    ibrd: u32 = 0,
    fbrd: u32 = 0,
    lcrh: u32 = 0,
    cr: u32 = 0x300,
    ifls: u32 = 0x12,
    imsc: u32 = 0,
    /// RT and OE, which last until cleared (TX and RX follow the FIFOs).
    ris: u32 = 0,
    dmacr: u32 = 0,
    tx: Fifo(fifo_depth) = .{},
    rx: Fifo(fifo_depth) = .{},
    /// What is typed, waiting to come in on RX.
    pending: Fifo(pending_depth) = .{},
    /// The frames going out on TX, and coming in on RX.
    tx_frame: ?Frame = null,
    rx_frame: ?Frame = null,
    /// When it last received a frame (for the receive timeout).
    rx_idle_from: u64 = 0,
    /// Where it has got to (a system clock cycle).
    cycle: u64 = 0,
    /// The levels on TX and RX when last looked at.
    shown_levels: u2 = 0b11,

    fn enabled(self: *const Uart) bool {
        return self.cr & 1 != 0;
    }
    fn fifoDepth(self: *const Uart) usize {
        return if (self.lcrh & 0x10 != 0) fifo_depth else 1;
    }

    /// System clock cycles 64 bits take (a bit is 16 of the baud divisor's periods).
    fn bits64(self: *const Uart) u64 {
        return 16 * @max(@as(u64, self.ibrd) * 64 + (self.fbrd & 0x3f), 64);
    }
    /// When bit `k` of a frame that started at `start` starts.
    fn bitAt(self: *const Uart, start: u64, k: u64) u64 {
        return start + k * self.bits64() / 64;
    }
    fn frameEnd(self: *const Uart, f: Frame) u64 {
        return self.bitAt(f.start, f.len);
    }

    /// `data`'s frame, as LCR_H has it, starting at `start`.
    fn frame(self: *const Uart, data: u8, start: u64) Frame {
        const wlen: u4 = 5 + @as(u4, @truncate((self.lcrh >> 5) & 3));
        const d: u16 = data & ((@as(u16, 1) << wlen) - 1);
        var bits: u16 = d << 1;
        var len: u4 = 1 + wlen;
        if (self.lcrh & 2 != 0) {
            // Parity: even (EPS) or odd, or stuck (SPS) at the opposite of EPS
            const even = self.lcrh & 4 != 0;
            const p: u16 = if (self.lcrh & 0x80 != 0) @intFromBool(!even) else @intFromBool((@popCount(d) % 2 == 1) == even);
            bits |= p << len;
            len += 1;
        }
        const stop: u4 = if (self.lcrh & 8 != 0) 2 else 1;
        bits |= ((@as(u16, 1) << stop) - 1) << len;
        return .{ .bits = bits, .len = len + stop, .start = start, .data = data };
    }

    /// The level of a frame's line at `t`: idle (high) outside it.
    fn levelOf(self: *const Uart, f: ?Frame, t: u64) bool {
        const fr = f orelse return true;
        if (t < fr.start or t >= self.frameEnd(fr)) return true;
        const k = (t - fr.start) * 64 / self.bits64();
        return (fr.bits >> @intCast(@min(k, 15))) & 1 != 0;
    }

    /// The level it drives TX to (low while it sends a break).
    pub fn txLevel(self: *const Uart) bool {
        return self.lcrh & 1 == 0 and self.levelOf(self.tx_frame, self.cycle);
    }

    /// The level the terminal on RX drives it to.
    pub fn rxLevel(self: *const Uart) bool {
        return self.levelOf(self.rx_frame, self.cycle);
    }

    /// When something next happens: a frame ends, or the receive timeout; or (`edges`, for whom
    /// its pins are watched) the next bit starts.
    pub fn nextEvent(self: *const Uart, edges: bool) ?u64 {
        var at: ?u64 = null;
        for ([_]?Frame{ self.tx_frame, self.rx_frame }) |f| {
            const fr = f orelse continue;
            var t = self.frameEnd(fr);
            if (edges and self.cycle >= fr.start) {
                const k = (self.cycle - fr.start) * 64 / self.bits64() + 1;
                t = @min(t, self.bitAt(fr.start, k));
            }
            at = @min(at orelse t, t);
        }
        if (self.imsc & rt_int != 0 and self.ris & rt_int == 0 and self.rx.len > 0) {
            const t = self.rx_idle_from + 32 * self.bits64() / 64;
            at = @min(at orelse t, t);
        }
        return at;
    }

    /// Whether running on could change anything: a frame goes out or comes in, or one waits, or
    /// the receive timeout may come. (While not, `run` may be left until it is next used.)
    pub fn active(self: *const Uart) bool {
        return self.tx_frame != null or self.rx_frame != null or self.tx.len > 0 or self.pending.len > 0 or
            (self.rx.len > 0 and self.ris & rt_int == 0);
    }

    /// Runs on to `until`; true if TX's or RX's level changed.
    pub fn run(self: *Uart, until: u64) bool {
        if (until <= self.cycle) return false;
        if (!self.active()) {
            self.cycle = until;
            return false;
        }
        while (true) {
            if (self.tx_frame == null) self.beginTx(self.cycle);
            if (self.rx_frame == null) self.beginRx(self.cycle);
            var end: u64 = until;
            if (self.tx_frame) |f| end = @min(end, self.frameEnd(f));
            if (self.rx_frame) |f| end = @min(end, self.frameEnd(f));
            self.cycle = end;
            if (self.tx_frame) |f| if (self.frameEnd(f) <= end) {
                self.tx_frame = null;
                // Looped back (LBE), it is what comes in
                if (self.cr & 0x80 != 0) self.received(f.data);
            };
            if (self.rx_frame) |f| if (self.frameEnd(f) <= end) {
                self.rx_frame = null;
                if (self.cr & 0x80 == 0) self.received(f.data);
            };
            if (end >= until) break;
        }
        // (The next frames start as these end)
        if (self.tx_frame == null) self.beginTx(self.cycle);
        if (self.rx_frame == null) self.beginRx(self.cycle);
        self.receiveTimeout();
        const levels: u2 = @as(u2, @intFromBool(self.rxLevel())) << 1 | @intFromBool(self.txLevel());
        defer self.shown_levels = levels;
        return levels != self.shown_levels;
    }

    fn beginTx(self: *Uart, t: u64) void {
        if (!self.enabled() or self.cr & 0x100 == 0) return;
        const data = self.tx.pop() orelse return;
        self.tx_frame = self.frame(data, t);
    }

    fn beginRx(self: *Uart, t: u64) void {
        const data = self.pending.pop() orelse return;
        self.rx_frame = self.frame(data, t);
    }

    fn received(self: *Uart, data: u8) void {
        self.rx_idle_from = self.cycle;
        self.ris &= ~@as(u32, rt_int);
        if (!self.enabled() or self.cr & 0x200 == 0) return;
        if (self.rx.len == self.fifoDepth()) {
            self.ris |= oe_int;
            return;
        }
        self.rx.push(data);
    }

    /// Data waiting, and nothing more for 32 bits' time: the receive timeout.
    fn receiveTimeout(self: *Uart) void {
        if (self.rx.len > 0 and self.cycle >= self.rx_idle_from + 32 * self.bits64() / 64) self.ris |= rt_int;
    }

    /// What is typed, to come in on RX at `now`. How many of `bytes` it took.
    pub fn receive(self: *Uart, now: u64, bytes: []const u8) usize {
        _ = self.run(now);
        var n: usize = 0;
        for (bytes) |b| {
            if (self.pending.len == pending_depth) break;
            self.pending.push(b);
            n += 1;
        }
        if (self.rx_frame == null) self.beginRx(now);
        return n;
    }

    /// The trigger level IFLS sets for a FIFO (its 3 bits at `shift`), in entries.
    fn trigger(self: *const Uart, shift: u5) usize {
        return switch ((self.ifls >> shift) & 7) {
            0 => 4,
            1 => 8,
            2 => 16,
            3 => 24,
            else => 28,
        };
    }

    fn rawIntr(self: *const Uart) u32 {
        var v = self.ris & (rt_int | oe_int);
        const fifo = self.lcrh & 0x10 != 0;
        if (self.rx.len >= if (fifo) self.trigger(3) else 1) v |= rx_int;
        if (self.tx.len <= if (fifo) self.trigger(0) else 0) v |= tx_int;
        return v;
    }

    pub fn irqPending(self: *const Uart) bool {
        return self.rawIntr() & self.imsc != 0;
    }

    pub fn txDreq(self: *const Uart) bool {
        return self.dmacr & 2 != 0 and self.tx.len < self.fifoDepth();
    }
    pub fn rxDreq(self: *const Uart) bool {
        return self.dmacr & 1 != 0 and self.rx.len > 0;
    }

    fn flags(self: *const Uart) u32 {
        var v: u32 = 0;
        if (self.tx_frame != null or self.tx.len > 0) v |= 1 << 3; // BUSY
        if (self.rx.len == 0) v |= 1 << 4; // RXFE
        if (self.tx.len == self.fifoDepth()) v |= 1 << 5; // TXFF
        if (self.rx.len == self.fifoDepth()) v |= 1 << 6; // RXFF
        if (self.tx.len == 0) v |= 1 << 7; // TXFE
        return v;
    }

    pub fn peek(self: *const Uart, off: u32) u32 {
        return switch (off) {
            0x00 => if (self.rx.len > 0) self.rx.buf[self.rx.head] else 0,
            0x18 => self.flags(),
            0x24 => self.ibrd,
            0x28 => self.fbrd,
            0x2c => self.lcrh,
            0x30 => self.cr,
            0x34 => self.ifls,
            0x38 => self.imsc,
            0x3c => self.rawIntr(),
            0x40 => self.rawIntr() & self.imsc,
            0x48 => self.dmacr,
            // PrimeCell's PeriphID (PL011 r1p5) and CellID
            0xfe0 => 0x11,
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

    pub fn read(self: *Uart, now: u64, off: u32) u32 {
        _ = self.run(now);
        if (off == 0x00) {
            const v = self.rx.pop() orelse 0;
            // (Emptied, the receive timeout starts again)
            if (self.rx.len == 0) self.ris &= ~@as(u32, rt_int);
            return v;
        }
        return self.peek(off);
    }

    /// Writes register `off` at `now`; true if it was a byte to send that it took (written to DR
    /// with room in the TX FIFO).
    pub fn write(self: *Uart, now: u64, off: u32, val: u32) bool {
        _ = self.run(now);
        var sent = false;
        switch (off) {
            0x00 => if (self.tx.len < self.fifoDepth()) {
                self.tx.push(@truncate(val));
                sent = true;
            },
            0x24 => self.ibrd = val & 0xffff,
            0x28 => self.fbrd = val & 0x3f,
            0x2c => self.lcrh = val & 0xff,
            0x30 => self.cr = val & 0xff87,
            0x34 => self.ifls = val & 0x3f,
            0x38 => self.imsc = val & 0x7ff,
            0x44 => self.ris &= ~(val & (rt_int | oe_int)),
            0x48 => self.dmacr = val & 7,
            else => {},
        }
        if (self.tx_frame == null) self.beginTx(now);
        return sent;
    }
};

/// The UART instance a GPIO's UART function is (UART0 on GPIO0 to 3, UART1 on 4 to 11, and so
/// on).
pub fn instanceOf(pin: usize) u1 {
    return @intCast(((pin + 4) / 8) % 2);
}

/// The UART instance and line on a GPIO with a UART function (`aux`: the RP2350's UART_AUX,
/// which has TX and RX where CTS and RTS are), if it is TX or RX.
pub fn lineOf(pin: usize, aux: bool) ?struct { instance: u1, rx: bool } {
    const at = pin % 4;
    const line = if (aux) (if (at >= 2) at - 2 else return null) else (if (at < 2) at else return null);
    return .{ .instance = instanceOf(pin), .rx = line == 1 };
}

/// A UART at 115200 baud from 125 MHz (IBRD 67, FBRD 52), 8N1, its FIFOs on.
fn testUart() Uart {
    return .{ .ibrd = 67, .fbrd = 52, .lcrh = 0x70, .cr = 0x301 };
}

test "a byte goes out on TX as a frame: start bit, data least first, stop bit" {
    var u = testUart();
    try std.testing.expect(u.write(0, 0x00, 'A')); // 0x41
    // 125 MHz / 115200: about 1085 cycles a bit
    const bit = u.bits64() / 64;
    try std.testing.expectEqual(@as(u64, 1085), bit);
    const want = [_]bool{ false, true, false, false, false, false, false, true, false, true };
    for (want, 0..) |level, k| {
        _ = u.run(k * u.bits64() / 64 + bit / 2);
        try std.testing.expectEqual(level, u.txLevel());
    }
    try std.testing.expect(u.peek(0x18) & (1 << 3) != 0); // BUSY
    _ = u.run(10 * u.bits64() / 64);
    try std.testing.expect(u.txLevel());
    try std.testing.expectEqual(@as(u32, (1 << 4) | (1 << 7)), u.peek(0x18)); // RXFE, TXFE: done
}

test "its TX FIFO fills, and takes no more until a frame has gone" {
    var u = testUart();
    for (0..33) |i| try std.testing.expectEqual(i < 33, u.write(0, 0x00, 'x'));
    // One went out at once: 32 wait
    try std.testing.expect(u.peek(0x18) & (1 << 5) != 0); // TXFF
    try std.testing.expect(!u.write(0, 0x00, 'y'));
    _ = u.run(u.frameEnd(u.tx_frame.?));
    try std.testing.expect(u.peek(0x18) & (1 << 5) == 0);
    // Without its FIFOs, it holds one
    var v = testUart();
    v.lcrh = 0x60;
    try std.testing.expect(v.write(0, 0x00, 'a'));
    try std.testing.expect(v.write(0, 0x00, 'b'));
    try std.testing.expect(!v.write(0, 0x00, 'c'));
}

test "what is typed comes in on RX at the baud rate, and the receive timeout follows" {
    var u = testUart();
    u.imsc = rt_int | rx_int;
    try std.testing.expectEqual(@as(usize, 2), u.receive(0, "hi"));
    try std.testing.expect(!u.rxLevel()); // its start bit
    _ = u.run(10 * u.bits64() / 64);
    try std.testing.expectEqual(@as(usize, 1), u.rx.len);
    _ = u.run(20 * u.bits64() / 64);
    try std.testing.expectEqual(@as(usize, 2), u.rx.len);
    try std.testing.expect(!u.irqPending()); // below the trigger level, not yet timed out
    try std.testing.expectEqual(20 * u.bits64() / 64 + 32 * u.bits64() / 64, u.nextEvent(false).?);
    _ = u.run(60 * u.bits64() / 64);
    try std.testing.expect(u.irqPending());
    try std.testing.expectEqual(@as(u32, 'h'), u.read(60 * u.bits64() / 64, 0x00));
    try std.testing.expectEqual(@as(u32, 'i'), u.read(60 * u.bits64() / 64, 0x00));
    try std.testing.expect(!u.irqPending());
}

test "looped back, what goes out comes in" {
    var u = testUart();
    u.cr |= 0x80;
    _ = u.write(0, 0x00, 0x5a);
    _ = u.run(u.bits64());
    try std.testing.expectEqual(@as(u32, 0x5a), u.read(u.bits64(), 0x00));
}

test "the UARTs' pins: TX and RX, or on the RP2350's UART_AUX, where CTS and RTS are" {
    try std.testing.expectEqual(@as(u1, 0), lineOf(0, false).?.instance);
    try std.testing.expect(lineOf(1, false).?.rx);
    try std.testing.expect(lineOf(2, false) == null);
    try std.testing.expectEqual(@as(u1, 1), lineOf(4, false).?.instance);
    try std.testing.expectEqual(@as(u1, 1), lineOf(8, false).?.instance);
    try std.testing.expectEqual(@as(u1, 0), lineOf(12, false).?.instance);
    try std.testing.expectEqual(@as(u1, 0), lineOf(28, false).?.instance);
    try std.testing.expect(!lineOf(2, true).?.rx);
    try std.testing.expect(lineOf(3, true).?.rx);
    try std.testing.expect(lineOf(0, true) == null);
}
