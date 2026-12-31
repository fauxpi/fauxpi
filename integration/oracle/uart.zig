//! The PL011, and a copy of everything said through it.
//!
//! The copy is the point rather than a convenience: the board this image is written for has no
//! serial console the user can reach, so the serial port is only useful for running the oracle
//! here, and what goes out over the wire is the same text. Keeping one buffer means the two can
//! never disagree about what was found.

const board = @import("board.zig");

/// How long to wait for room in the transmit FIFO. A character takes about 87 microseconds to go
/// out at 115200 baud, so this is thousands of characters' worth and never reached by a working
/// port -- its job is to let a dead one go.
const tx_wait: u32 = 100_000;

var log_buf: [2048]u8 = undefined;
var log_len: usize = 0;

/// Everything said so far, which is what gets sent once there is an address to send it from.
pub fn log() []const u8 {
    return log_buf[0..log_len];
}

fn mmio(at: u32) *volatile u32 {
    return @ptrFromInt(at);
}

/// Brings the PL011 up and puts it on the header's pins, rather than trusting the firmware to have
/// done either.
///
/// On a Pi 3 and a Pi 4 the PL011 belongs to Bluetooth and GPIO 14 carries the mini UART instead,
/// so an image that only writes the data register can be talking to a transmitter that is switched
/// off. A switched-off transmitter never empties its FIFO, which is how a polite wait for room
/// becomes a hang -- and the hang arrives after the first few characters, far from the line that
/// caused it. FauxPi's PL011 reports room whatever its control register says, so no test here can
/// fail on this: it is a fix for the board, and `tx_wait` is the belt to this pair of braces.
pub fn init() void {
    // GPIO 14 and 15 to ALT0, which is the PL011's TXD and RXD.
    const gpfsel1 = mmio(board.periph + 0x20_0004);
    gpfsel1.* = (gpfsel1.* & ~@as(u32, 0x3f << 12)) | (0b100 << 12) | (0b100 << 15);
    // 115200 baud from the 48 MHz the firmware gives the port: 48e6 / (16 * 115200) is 26 and
    // 2.67 sixty-fourths.
    mmio(board.uart + 0x30).* = 0; // CR: off while the rest is set
    mmio(board.uart + 0x44).* = 0x7ff; // ICR: clear what the firmware left pending
    mmio(board.uart + 0x24).* = 26; // IBRD
    mmio(board.uart + 0x28).* = 3; // FBRD
    mmio(board.uart + 0x2c).* = (3 << 5) | (1 << 4); // LCRH: eight bits, no parity, FIFOs on
    mmio(board.uart + 0x30).* = (1 << 0) | (1 << 8) | (1 << 9); // CR: UARTEN, TXE, RXE
}

pub fn putc(c: u8) void {
    if (log_len < log_buf.len) {
        log_buf[log_len] = c;
        log_len += 1;
    }
    const fr = mmio(board.uart + 0x18);
    var spins: u32 = 0;
    while (fr.* & (1 << 5) != 0) : (spins += 1) { // TXFF: wait for room
        // A port that never makes room is a port nobody is reading. The log has the character
        // already and the wire carries the same text, so give up on it rather than on the report.
        if (spins == tx_wait) return;
    }
    mmio(board.uart).* = c;
}

pub fn puts(s: []const u8) void {
    for (s) |c| putc(c);
}

pub fn putHex(v: u32) void {
    var shift: u5 = 28;
    while (true) : (shift -= 4) {
        const nibble: u8 = @truncate((v >> shift) & 0xf);
        putc(if (nibble < 10) '0' + nibble else 'a' + nibble - 10);
        if (shift == 0) break;
    }
}

pub fn putHex8(v: u8) void {
    const digits = "0123456789abcdef";
    putc(digits[v >> 4]);
    putc(digits[v & 0xf]);
}

pub fn putDec(v: u8) void {
    if (v >= 100) putc('0' + v / 100);
    if (v >= 10) putc('0' + (v / 10) % 10);
    putc('0' + v % 10);
}

/// A named register and its value, which is the whole shape of the oracle's output.
pub fn report(name: []const u8, v: u32) void {
    puts(name);
    putc('=');
    putHex(v);
    putc('\n');
}
