const std = @import("std");
const host_posix = @import("../host/posix.zig");
const spi_mod = @import("spi.zig");

/// What a UART has sent, kept for the window's console (when `enabled`), until it takes it.
pub const ConsoleOut = struct {
    enabled: bool = false,
    buf: [4096]u8 = undefined,
    len: usize = 0,
    /// Whether it has sent anything since it was reset.
    sent: bool = false,

    fn put(self: *ConsoleOut, ch: u8) void {
        self.sent = true;
        if (!self.enabled or self.len == self.buf.len) return;
        self.buf[self.len] = ch;
        self.len += 1;
    }

    /// What it has sent since this was last called (valid until it sends more).
    pub fn take(self: *ConsoleOut) []const u8 {
        defer self.len = 0;
        return self.buf[0..self.len];
    }
};

/// ARM PrimeCell PL011 UART0 (`0x20201000`, size `0x1000` for AMBA PeriphID at `0xfe0..0xffc`).
/// What a UART puts on its TX pin: the bytes software has written, laid out as frames at the
/// baud rate, so the pin carries what the wire would rather than sitting at idle.
///
/// Software outruns the wire. This model's transmit FIFO is never full, so a kernel writes its
/// boot log far faster than 115200 baud could carry it, and a line that queued every byte would
/// fall further and further behind the console. The line holds what the chip's FIFO holds and
/// no more: past that the byte waiting longest is dropped and the wire runs on. The console and
/// the log keep every byte; this is only what the pin shows, and a line saturated like that is
/// what a real Pi shows there too.
pub const TxLine = struct {
    /// A frame on the wire: its bits, the start bit first (bit 0), and when it began.
    const Frame = struct { bits: u16, len: u5, start_ns: u64 };

    /// How many bytes the chip's transmit FIFO holds.
    depth: u8,
    /// A bit's time, from the baud divisor: zero while that is unset, when nothing is followed.
    bit_ns: u64 = 0,
    /// The data bits a frame carries, its parity bit (even, or odd) if it has one, and its stops.
    data_bits: u4 = 8,
    parity_even: ?bool = null,
    stop_bits: u2 = 1,
    /// The frame on the wire, when the wire is free again, and the bytes waiting behind it.
    frame: ?Frame = null,
    free_ns: u64 = 0,
    queue: [16]u8 = @splat(0),
    head: u8 = 0,
    len: u8 = 0,

    /// Nothing on the wire and nothing waiting.
    pub fn clear(self: *TxLine) void {
        self.frame = null;
        self.head = 0;
        self.len = 0;
    }

    fn cap(self: *const TxLine) u8 {
        return @min(self.depth, @as(u8, self.queue.len));
    }

    /// Takes a byte software has written. The byte waiting longest goes when the FIFO is full.
    pub fn put(self: *TxLine, ch: u8) void {
        const n = self.cap();
        if (n == 0) return;
        if (self.len == n) {
            self.head = (self.head + 1) % n;
            self.len -= 1;
        }
        self.queue[(self.head + self.len) % n] = ch;
        self.len += 1;
    }

    fn take(self: *TxLine) u8 {
        const ch = self.queue[self.head];
        self.head = (self.head + 1) % self.cap();
        self.len -= 1;
        return ch;
    }

    /// `ch`'s frame, as the line is set up, starting at `start_ns`.
    fn frameOf(self: *const TxLine, ch: u8, start_ns: u64) Frame {
        const d: u16 = ch & ((@as(u16, 1) << self.data_bits) - 1);
        // The start bit is low, the data follow least first, and the stop bits are high
        var bits: u16 = d << 1;
        var len: u5 = 1 + @as(u5, self.data_bits);
        if (self.parity_even) |even| {
            const odd = @popCount(d) % 2 == 1;
            bits |= @as(u16, @intFromBool(odd == even)) << @intCast(len);
            len += 1;
        }
        bits |= ((@as(u16, 1) << self.stop_bits) - 1) << @intCast(len);
        return .{ .bits = bits, .len = len + self.stop_bits, .start_ns = start_ns };
    }

    fn endOf(self: *const TxLine, f: Frame) u64 {
        return f.start_ns + @as(u64, f.len) * self.bit_ns;
    }

    /// Runs the wire up to `now_ns`: a frame that has gone by makes way for the byte behind it,
    /// which follows it immediately while any are waiting.
    pub fn advance(self: *TxLine, now_ns: u64) void {
        if (self.bit_ns == 0) return self.clear();
        // With nothing on the wire it has been idle since `free_ns`, and a byte written now
        // goes out now; behind a frame, the next byte follows the moment that frame ends.
        if (self.frame == null and self.free_ns < now_ns) self.free_ns = now_ns;
        while (true) {
            if (self.frame) |f| {
                const end = self.endOf(f);
                if (now_ns < end) return;
                self.frame = null;
                self.free_ns = end;
            }
            if (self.len == 0) return;
            self.frame = self.frameOf(self.take(), self.free_ns);
        }
    }

    /// The level on the wire at `now_ns`: idle, which is high, outside a frame.
    pub fn level(self: *const TxLine, now_ns: u64) bool {
        const f = self.frame orelse return true;
        if (now_ns < f.start_ns or now_ns >= self.endOf(f)) return true;
        const k = (now_ns - f.start_ns) / self.bit_ns;
        return (f.bits >> @intCast(@min(k, 15))) & 1 != 0;
    }

    /// Whether a frame is on the wire or waiting to go out.
    pub fn busy(self: *const TxLine) bool {
        return self.frame != null or self.len != 0;
    }

    /// When the wire next moves: the next bit of the frame on it, or its end.
    pub fn nextEdgeNs(self: *const TxLine, now_ns: u64) ?u64 {
        if (self.bit_ns == 0) return null;
        const f = self.frame orelse return if (self.len != 0) now_ns else null;
        const end = self.endOf(f);
        if (now_ns >= end or now_ns < f.start_ns) return end;
        const k = (now_ns - f.start_ns) / self.bit_ns + 1;
        return @min(f.start_ns + k * self.bit_ns, end);
    }
};

pub const Pl011Uart = struct {
    pub const BASE_ADDR: u32 = 0x20201000;
    pub const SIZE: u32 = 0x1000;

    pub const INT_RX: u32 = 1 << 4;
    pub const INT_TX: u32 = 1 << 5;
    pub const INT_RT: u32 = 1 << 6;

    rx_fifo: [64]u8 = @splat(0),
    rx_head: u6 = 0,
    rx_tail: u6 = 0,
    rx_count: u7 = 0,

    ibrd: u32 = 0,
    fbrd: u32 = 0,
    lcrh: u32 = 0,
    cr: u32 = 0x0300,
    ifls: u32 = 0x12,
    imsc: u32 = 0,
    ris: u32 = INT_TX, // TX is always ready

    stdout_enabled: bool = true,
    console: ConsoleOut = .{},
    /// What the guest has sent, for a test to read back. A guest that reports rather than answers
    /// fills this quickly -- the hardware oracle prints a line per register -- and a log that
    /// truncated would turn a wrong value into a missing one, which reads like a hang.
    tx_log: [2048]u8 = @splat(0),
    tx_log_len: usize = 0,

    /// When set, transmitted bytes are held in `tx_capture_buf` for an attached device
    /// (the Bluetooth controller) instead of going to the console.
    tx_capture: bool = false,
    /// When set, they are kept there for a device on the line as well as going to the console:
    /// a device wired to the header does not take the console away from whoever is reading it.
    tx_tap: bool = false,
    tx_capture_buf: [64]u8 = undefined,
    tx_capture_len: usize = 0,

    /// What its TX pin carries, for the window and a device watching that pin.
    tx_line: TxLine = .{ .depth = 16 },

    /// The clock a Raspberry Pi's firmware gives the PL011, which IBRD and FBRD divide.
    pub const UART_CLOCK_HZ: u64 = 48_000_000;

    /// Settles what a frame looks like and how long its bits are, from the baud divisor and
    /// LCR_H. Called wherever either is written, and nowhere else.
    fn refreshLine(self: *Pl011Uart) void {
        // baud = clock / (16 * (IBRD + FBRD/64)), so a bit is 16 * that divisor's clock periods
        const div64 = @as(u64, self.ibrd) * 64 + (self.fbrd & 0x3f);
        self.tx_line.bit_ns = if (div64 == 0) 0 else 16 * div64 * 1_000_000_000 / (64 * UART_CLOCK_HZ);
        self.tx_line.data_bits = 5 + @as(u4, @truncate((self.lcrh >> 5) & 3));
        self.tx_line.parity_even = if (self.lcrh & 2 == 0) null else (self.lcrh & 4 != 0);
        self.tx_line.stop_bits = if (self.lcrh & 8 != 0) 2 else 1;
    }

    pub fn rxSpace(self: *const Pl011Uart) usize {
        return 64 - @as(usize, self.rx_count);
    }

    pub fn pushRx(self: *Pl011Uart, byte: u8) void {
        if (self.rx_count < 64) {
            self.rx_fifo[self.rx_tail] = byte;
            self.rx_tail +%= 1;
            self.rx_count += 1;
            self.ris |= INT_RX | INT_RT;
        }
    }

    fn popRx(self: *Pl011Uart) u8 {
        if (self.rx_count == 0) return 0;
        const b = self.rx_fifo[self.rx_head];
        self.rx_head +%= 1;
        self.rx_count -= 1;
        if (self.rx_count == 0) {
            self.ris &= ~(INT_RX | INT_RT);
        }
        return b;
    }

    pub fn irqPending(self: *const Pl011Uart) bool {
        return (self.ris & self.imsc) != 0;
    }

    pub fn read32(self: *Pl011Uart, offset: u32) u32 {
        return switch (offset) {
            0x00 => self.popRx(), // DR
            0x04 => 0, // RSRECR
            0x18 => blk: { // FR
                var fr: u32 = 1 << 7; // TXFE (TX FIFO empty)
                if (self.rx_count == 0) fr |= (1 << 4); // RXFE
                if (self.rx_count >= 64) fr |= (1 << 6); // RXFF
                break :blk fr;
            },
            0x24 => self.ibrd,
            0x28 => self.fbrd,
            0x2c => self.lcrh,
            0x30 => self.cr,
            0x34 => self.ifls,
            0x38 => self.imsc,
            0x3c => self.ris,
            0x40 => self.ris & self.imsc, // MIS
            // AMBA PrimeCell PeriphID (PL011 r1p5 = 0x00241011)
            0xfe0 => 0x11,
            0xfe4 => 0x10,
            0xfe8 => 0x24,
            0xfec => 0x00,
            // AMBA PrimeCell CellID (0xb105f00d)
            0xff0 => 0x0d,
            0xff4 => 0xf0,
            0xff8 => 0x05,
            0xffc => 0xb1,
            else => 0,
        };
    }

    pub fn write32(self: *Pl011Uart, offset: u32, val: u32) void {
        switch (offset) {
            0x00 => { // DR
                const ch: u8 = @truncate(val);
                self.ris |= INT_TX;
                if (self.tx_capture or self.tx_tap) {
                    if (self.tx_capture_len < self.tx_capture_buf.len) {
                        self.tx_capture_buf[self.tx_capture_len] = ch;
                        self.tx_capture_len += 1;
                    }
                    if (self.tx_capture) return;
                }
                if (self.tx_log_len < self.tx_log.len) {
                    self.tx_log[self.tx_log_len] = ch;
                    self.tx_log_len += 1;
                }
                self.console.put(ch);
                self.tx_line.put(ch);
                if (self.stdout_enabled) {
                    const buf = [1]u8{ch};
                    host_posix.writeStdout(&buf);
                }
                self.ris |= INT_TX;
            },
            0x24 => {
                self.ibrd = val;
                self.refreshLine();
            },
            0x28 => {
                self.fbrd = val;
                self.refreshLine();
            },
            0x2c => {
                self.lcrh = val;
                self.refreshLine();
            },
            0x30 => self.cr = val,
            0x34 => self.ifls = val,
            0x38 => self.imsc = val,
            0x44 => { // ICR
                self.ris &= ~val;
                if (self.rx_count > 0) self.ris |= INT_RX;
            },
            else => {},
        }
    }
};

/// BCM2835 AUX Peripherals (`brcm,bcm2835-aux` at `0x20215000`, size `0x100`):
/// - `0x00..0x07`: `AUX_IRQ` and `AUX_ENABLES` (bit 0 = Mini-UART, bit 1 = SPI1, bit 2 = SPI2)
/// - `0x40..0x6b`: Mini-UART1 (`brcm,bcm2835-aux-uart`)
/// - `0x80..0xbf`: Auxiliary SPI1 (`brcm,bcm2835-aux-spi`)
/// - `0xc0..0xff`: Auxiliary SPI2 (`brcm,bcm2835-aux-spi`)
pub const AuxMiniUart = struct {
    pub const BASE_ADDR: u32 = 0x20215000;
    pub const SIZE: u32 = 0x100;

    pub const AUX_ENABLE_MU: u32 = 1 << 0;
    pub const AUX_ENABLE_SPI1: u32 = 1 << 1;
    pub const AUX_ENABLE_SPI2: u32 = 1 << 2;

    enables: u32 = AUX_ENABLE_MU, // Mini-UART enabled by default
    ier: u32 = 0,
    lcr: u32 = 3,
    mcr: u32 = 0,
    scratch: u32 = 0,
    cntl: u32 = 3,
    baud: u32 = 270,
    dll: u32 = 0,
    dlm: u32 = 0,
    tx_irq_pending: bool = false,

    rx_fifo: [64]u8 = @splat(0),
    rx_head: u6 = 0,
    rx_tail: u6 = 0,
    rx_count: u7 = 0,

    spi1: spi_mod.AuxSpi = .{},
    spi2: spi_mod.AuxSpi = .{},

    stdout_enabled: bool = true,
    console: ConsoleOut = .{},

    /// When set, transmitted bytes are held in `tx_capture_buf` for an attached device
    /// (the Bluetooth controller with `dtoverlay=miniuart-bt`) instead of going to the console.
    tx_capture: bool = false,
    /// When set, they are kept there for a device on the line as well as going to the console.
    tx_tap: bool = false,
    tx_capture_buf: [64]u8 = undefined,
    tx_capture_len: usize = 0,

    /// What its TX pin carries, for the window and a device watching that pin.
    tx_line: TxLine = .{ .depth = 8, .bit_ns = 8 * (270 + 1) * 1_000_000_000 / CORE_CLOCK_HZ },

    /// The VPU core clock, which the firmware fixes at 250 MHz while this UART is the primary
    /// one, and which BAUD divides.
    pub const CORE_CLOCK_HZ: u64 = 250_000_000;

    /// Settles what a frame looks like and how long its bits are, from BAUD and the LCR. Called
    /// wherever either is written, and nowhere else.
    fn refreshLine(self: *AuxMiniUart) void {
        // baud = core clock / (8 * (BAUD + 1))
        self.tx_line.bit_ns = 8 * (@as(u64, self.baud & 0xffff) + 1) * 1_000_000_000 / CORE_CLOCK_HZ;
        // The mini UART has no parity and one stop bit, and sends seven data bits or eight
        self.tx_line.data_bits = if (self.lcr & 3 == 3) 8 else 7;
    }

    pub fn rxSpace(self: *const AuxMiniUart) usize {
        return 64 - @as(usize, self.rx_count);
    }

    pub fn pushRx(self: *AuxMiniUart, byte: u8) void {
        if (self.rx_count < 64) {
            self.rx_fifo[self.rx_tail] = byte;
            self.rx_tail +%= 1;
            self.rx_count += 1;
        }
    }

    fn muIrqPending(self: *const AuxMiniUart) bool {
        if ((self.enables & AUX_ENABLE_MU) == 0) return false;
        const rx_irq = (self.ier & 1) != 0 and self.rx_count > 0;
        const tx_irq = (self.ier & 2) != 0 and self.tx_irq_pending;
        return rx_irq or tx_irq;
    }

    pub fn auxIrqStatus(self: *const AuxMiniUart) u32 {
        var irq: u32 = 0;
        if (self.muIrqPending()) irq |= AUX_ENABLE_MU;
        if ((self.enables & AUX_ENABLE_SPI1) != 0 and self.spi1.irqPending()) irq |= AUX_ENABLE_SPI1;
        if ((self.enables & AUX_ENABLE_SPI2) != 0 and self.spi2.irqPending()) irq |= AUX_ENABLE_SPI2;
        return irq;
    }

    pub fn irqPending(self: *const AuxMiniUart) bool {
        return self.auxIrqStatus() != 0;
    }

    pub fn read32(self: *AuxMiniUart, offset: u32) u32 {
        if (offset >= 0x80 and offset < 0xc0) {
            return self.spi1.read32(offset - 0x80);
        }
        if (offset >= 0xc0 and offset < 0x100) {
            return self.spi2.read32(offset - 0xc0);
        }
        return switch (offset) {
            0x00 => self.auxIrqStatus(), // AUX_IRQ
            0x04 => self.enables, // AUX_ENABLES
            0x40 => blk: { // AUX_MU_IO_REG
                if ((self.lcr & 0x80) != 0) break :blk self.dll;
                if (self.rx_count == 0) break :blk 0;
                const b = self.rx_fifo[self.rx_head];
                self.rx_head +%= 1;
                self.rx_count -= 1;
                break :blk b;
            },
            0x44 => if ((self.lcr & 0x80) != 0) self.dlm else self.ier,
            0x48 => blk: { // AUX_MU_IIR_REG
                if ((self.ier & 1) != 0 and self.rx_count > 0) break :blk 0xc4; // RX data available
                if ((self.ier & 2) != 0 and self.tx_irq_pending) {
                    self.tx_irq_pending = false;
                    break :blk 0xc2; // TX holding register empty
                }
                break :blk 0xc1; // No interrupt pending
            },
            0x4c => self.lcr,
            0x50 => self.mcr,
            0x54 => 0x60 | @as(u32, if (self.rx_count > 0) 1 else 0), // LSR: TX empty+idle | DR
            0x58 => 0,
            0x5c => self.scratch,
            0x60 => self.cntl,
            0x64 => 0x30e | @as(u32, if (self.rx_count > 0) 1 else 0), // STAT
            0x68 => self.baud,
            else => 0,
        };
    }

    pub fn write32(self: *AuxMiniUart, offset: u32, val: u32) void {
        if (offset >= 0x80 and offset < 0xc0) {
            self.spi1.write32(offset - 0x80, val);
            return;
        }
        if (offset >= 0xc0 and offset < 0x100) {
            self.spi2.write32(offset - 0xc0, val);
            return;
        }
        switch (offset) {
            0x04 => self.enables = val & 0x07,
            0x40 => {
                if ((self.lcr & 0x80) != 0) {
                    self.dll = val & 0xff;
                } else {
                    const ch: u8 = @truncate(val);
                    if (self.tx_capture or self.tx_tap) {
                        if (self.tx_capture_len < self.tx_capture_buf.len) {
                            self.tx_capture_buf[self.tx_capture_len] = ch;
                            self.tx_capture_len += 1;
                        }
                    }
                    if (!self.tx_capture) {
                        self.console.put(ch);
                        self.tx_line.put(ch);
                        if (self.stdout_enabled) {
                            const buf = [1]u8{ch};
                            host_posix.writeStdout(&buf);
                        }
                    }
                    if ((self.ier & 2) != 0) self.tx_irq_pending = true;
                }
            },
            0x44 => {
                if ((self.lcr & 0x80) != 0) {
                    self.dlm = val & 0xff;
                } else {
                    self.ier = val & 0x0f;
                    if ((self.ier & 2) != 0) self.tx_irq_pending = true;
                }
            },
            0x48 => {
                if ((val & 2) != 0) {
                    self.rx_head = 0;
                    self.rx_tail = 0;
                    self.rx_count = 0;
                }
            },
            0x4c => {
                self.lcr = val;
                self.refreshLine();
            },
            0x50 => self.mcr = val,
            0x5c => self.scratch = val,
            0x60 => self.cntl = val,
            0x68 => {
                self.baud = val;
                self.refreshLine();
            },
            else => {},
        }
    }
};

const testing = std.testing;

/// The byte a frame carries, read back off the wire: the data bits between the start and the stop.
fn frameByte(f: anytype, data_bits: u4) u8 {
    return @truncate((f.bits >> 1) & ((@as(u16, 1) << data_bits) - 1));
}

test "a mini UART at 115200 baud puts a byte on its pin as a frame, the least bit first" {
    var u: AuxMiniUart = .{};
    u.stdout_enabled = false;
    u.write32(0x4c, 3); // LCR: eight data bits
    u.write32(0x68, 270); // BAUD: 250 MHz / (8 * 271), which is 115,207 baud

    // A bit is 8.68 us, which the microsecond the pins are recorded at can tell apart
    const bit = u.tx_line.bit_ns;
    try testing.expectEqual(@as(u64, 8672), bit);

    u.write32(0x40, 'A'); // 0x41: a low start bit, 1000 0010, then a high stop bit
    u.tx_line.advance(0);
    const want = [_]bool{ false, true, false, false, false, false, false, true, false, true };
    for (want, 0..) |level, k| {
        // (Sampled in the middle of each bit, where a receiver samples it)
        try testing.expectEqual(level, u.tx_line.level(k * bit + bit / 2));
    }
    // And the wire idles high once the frame has gone by
    try testing.expect(u.tx_line.level(want.len * bit));
    u.tx_line.advance(want.len * bit);
    try testing.expect(!u.tx_line.busy());
}

test "a PL011's frame is the shape LCR_H gives it: its data bits, parity and stop bits" {
    var u: Pl011Uart = .{};
    u.stdout_enabled = false;
    u.write32(0x24, 26); // IBRD, with FBRD 3: 48 MHz / (16 * 26.05), which is 115,207 baud
    u.write32(0x28, 3);
    try testing.expectEqual(@as(u64, 8682), u.tx_line.bit_ns);

    // Seven data bits, even parity, two stop bits: 1 + 7 + 1 + 2 bits to a frame
    u.write32(0x2c, (2 << 5) | 8 | 4 | 2);
    try testing.expectEqual(@as(u4, 7), u.tx_line.data_bits);
    try testing.expectEqual(@as(?bool, true), u.tx_line.parity_even);
    try testing.expectEqual(@as(u2, 2), u.tx_line.stop_bits);

    u.write32(0x00, 'A'); // 0x41: two bits set, so even parity's bit is low
    u.tx_line.advance(0);
    const f = u.tx_line.frame.?;
    try testing.expectEqual(@as(u5, 11), f.len);
    try testing.expectEqual(@as(u8, 'A'), frameByte(f, 7));
    try testing.expect(!u.tx_line.level(8 * u.tx_line.bit_ns + 1)); // the parity bit
    try testing.expect(u.tx_line.level(9 * u.tx_line.bit_ns + 1)); // both stop bits
    try testing.expect(u.tx_line.level(10 * u.tx_line.bit_ns + 1));

    // An odd number of bits set puts the parity bit high instead
    u.tx_line.clear();
    u.write32(0x00, 'C'); // 0x43: three bits set
    u.tx_line.advance(0);
    try testing.expect(u.tx_line.level(8 * u.tx_line.bit_ns + 1));
}

test "the TX line holds what the chip's FIFO holds, and drops the byte waiting longest" {
    var line: TxLine = .{ .depth = 2, .bit_ns = 1000 };
    for ("abcd") |c| line.put(c);
    // Software outran the wire: of the four written, the two it had room for are what is left
    try testing.expectEqual(@as(u8, 2), line.len);
    line.advance(0);
    try testing.expectEqual(@as(u8, 'c'), frameByte(line.frame.?, 8));

    // The byte behind it follows immediately, so the wire stays saturated rather than drifting
    // further behind the console with every byte
    const frame_ns = 10 * line.bit_ns;
    line.advance(frame_ns + 500);
    try testing.expectEqual(@as(u8, 'd'), frameByte(line.frame.?, 8));
    try testing.expectEqual(@as(u64, frame_ns), line.frame.?.start_ns);

    // And with nothing left to send the wire goes idle
    line.advance(2 * frame_ns);
    try testing.expect(line.frame == null);
    try testing.expect(line.level(2 * frame_ns));
}

test "a line with no baud divisor set carries nothing: there is no frame to lay out" {
    var line: TxLine = .{ .depth = 8 };
    line.put('A');
    line.advance(0);
    try testing.expect(!line.busy());
    try testing.expect(line.level(0));
    try testing.expectEqual(@as(?u64, null), line.nextEdgeNs(0));
}

test "the next edge is the next bit of the frame on the wire, then its end" {
    var line: TxLine = .{ .depth = 8, .bit_ns = 100 };
    line.put('A');
    line.advance(0);
    try testing.expectEqual(@as(?u64, 100), line.nextEdgeNs(0));
    try testing.expectEqual(@as(?u64, 100), line.nextEdgeNs(50));
    try testing.expectEqual(@as(?u64, 200), line.nextEdgeNs(100));
    // The frame's last bit runs to its end, and nothing is pending behind it
    try testing.expectEqual(@as(?u64, 1000), line.nextEdgeNs(950));
    line.advance(1000);
    try testing.expectEqual(@as(?u64, null), line.nextEdgeNs(1000));
}
