//! The PL011, and a copy of everything said through it.
//!
//! The copy is the point rather than a convenience: the board this image is written for has no
//! serial console the user can reach, so the serial port is only useful for running the oracle
//! here, and what goes out over the wire is the same text. Keeping one buffer means the two can
//! never disagree about what was found.

const board = @import("board.zig");

var log_buf: [2048]u8 = undefined;
var log_len: usize = 0;

/// Everything said so far, which is what gets sent once there is an address to send it from.
pub fn log() []const u8 {
    return log_buf[0..log_len];
}

fn mmio(at: u32) *volatile u32 {
    return @ptrFromInt(at);
}

pub fn putc(c: u8) void {
    if (log_len < log_buf.len) {
        log_buf[log_len] = c;
        log_len += 1;
    }
    const fr = mmio(board.uart + 0x18);
    while (fr.* & (1 << 5) != 0) {} // TXFF: wait for room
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
