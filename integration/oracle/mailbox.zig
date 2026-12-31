//! Asking the firmware for things, which on a Pi 3 is how the GPU gets its power.
//!
//! This is the part of the two boards that is most nearly opposite. A BCM2711 has a power manager
//! the ARM drives itself, so the Pi 4 oracle writes `GRAFX` and watches it come up. A BCM2837 has
//! no such register for V3D: the VideoCore firmware owns the domain, and the only way to ask is to
//! post a message in the mailbox and wait for it to come back. `raspberrypi-power` in Linux does
//! exactly this, with the same tags.
//!
//! The reply is written back over the request, in the same buffer, so the buffer has to live where
//! the VideoCore can reach it and be 16-byte aligned -- its low four bits are where the channel
//! number goes, so an unaligned buffer would be read as a different channel entirely.
//!
//! Under FauxPi the domain tags answer "powered" whatever is asked of them and store nothing, so
//! `DOMAIN_BEFORE` cannot be wrong here and cannot be interesting either. On a real Pi 3 it is a
//! measurement, and the same one the Pi 4's `GRAFX_BEFORE` exists to take.

const board = @import("board.zig");

const base: u32 = board.periph + 0x00_b880;
const READ = 0x00;
const STATUS0 = 0x18;
const WRITE = 0x20;
const STATUS1 = 0x38;

const EMPTY: u32 = 1 << 30;
const FULL: u32 = 1 << 31;

/// The property channel, which is the one with tags on it.
const channel_property: u32 = 8;

/// The uncached alias. The firmware reads this buffer behind the CPU's back, so handing over an
/// address the CPU has cached is a way to send it yesterday's message.
const bus_alias: u32 = 0xc000_0000;

/// `RPI_POWER_DOMAIN_V3D` from `dt-bindings/power/raspberrypi-power.h`, which is the number Linux
/// puts in the same tag.
pub const domain_v3d: u32 = 10;

const TAG_GET_DOMAIN_STATE: u32 = 0x0003_0030;
const TAG_SET_DOMAIN_STATE: u32 = 0x0003_8030;

const spin_limit: u32 = 1_000_000;

/// The message buffer, aligned as the channel encoding requires. It sits in RAM the image does not
/// use: the kernel loads at 0x80000 and the USB buffers start at 0x100000.
const buf_at: u32 = 0x8_0000 - 0x1000;

fn reg(off: u32) *volatile u32 {
    return @ptrFromInt(base + off);
}

/// Posts a property-channel message that somebody else built, at a physical address they chose,
/// and waits for the firmware to hand it back. Returns whether it answered and said yes.
///
/// This exists because one message may carry several tags, and some things can only be asked for
/// that way: a framebuffer is a size, a depth and a request to allocate, and the firmware wants
/// them together -- asked one message at a time it will allocate against whatever size it had
/// before. So the buffer is the caller's to lay out, and this only does the handshake.
///
/// `at` must be 16-byte aligned: its low four bits are where the channel number goes, so an
/// unaligned buffer is posted to a different channel entirely.
pub fn postAt(at: u32) bool {
    var spins: u32 = 0;
    while (reg(STATUS1).* & FULL != 0) : (spins += 1) {
        if (spins >= spin_limit) return false;
    }
    reg(WRITE).* = (bus_alias | at) | channel_property;

    spins = 0;
    while (true) : (spins += 1) {
        if (spins >= spin_limit) return false;
        if (reg(STATUS0).* & EMPTY != 0) continue;
        const got = reg(READ).*;
        if (got & 0xf == channel_property) break;
    }

    const status: *volatile u32 = @ptrFromInt(at + 4);
    return status.* & 0x8000_0000 != 0;
}

fn word(i: u32) *volatile u32 {
    return @ptrFromInt(buf_at + i * 4);
}

/// Posts one tag with one argument and returns the two words that come back, or nothing if the
/// firmware never answered or refused the request.
fn call(tag: u32, arg0: u32, arg1: ?u32) ?[2]u32 {
    const args: u32 = if (arg1 == null) 1 else 2;
    const total: u32 = (6 + 2) * 4;

    word(0).* = total;
    word(1).* = 0; // a request
    word(2).* = tag;
    word(3).* = 8; // room for two words of reply
    word(4).* = args * 4;
    word(5).* = arg0;
    word(6).* = arg1 orelse 0;
    word(7).* = 0; // end of tags

    var spins: u32 = 0;
    while (reg(STATUS1).* & FULL != 0) : (spins += 1) {
        if (spins >= spin_limit) return null;
    }
    reg(WRITE).* = (bus_alias | buf_at) | channel_property;

    spins = 0;
    while (true) : (spins += 1) {
        if (spins >= spin_limit) return null;
        if (reg(STATUS0).* & EMPTY != 0) continue;
        const got = reg(READ).*;
        if (got & 0xf == channel_property) break;
    }

    // Bit 31 of the second word is the firmware saying it answered
    if (word(1).* & 0x8000_0000 == 0) return null;
    return .{ word(5).*, word(6).* };
}

/// What state a power domain is in, as the firmware reports it.
pub fn domainState(domain: u32) ?u32 {
    const got = call(TAG_GET_DOMAIN_STATE, domain, 0) orelse return null;
    return got[1];
}

/// Asks for a domain to be powered up, and reports whether the firmware agreed.
pub fn setDomainState(domain: u32, state: u32) bool {
    const got = call(TAG_SET_DOMAIN_STATE, domain, state) orelse return false;
    return got[1] == state;
}
