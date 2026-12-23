//! A serial flash memory chip, 512 Kbit, of the kind that sits next to a microcontroller to hold
//! what will not fit on it: a command byte, three bytes of address, and then bytes read out or
//! written in, until the chip select is let go.
//!
//! Flash is erased a sector at a time, which sets all of its bits, and written a page at a time,
//! which only clears them — so a byte written over another comes out as the two of them with
//! their bits anded together, as it does on the real part.

const std = @import("std");
const spi_bus = @import("spi_bus.zig");

/// 512 Kbit, in 4 KB sectors of 256-byte pages.
pub const size = 64 * 1024;
pub const sector_size = 4096;
pub const page_size = 256;

/// What the chip calls itself when it is asked (a Winbond part of this size).
const jedec_id = [3]u8{ 0xef, 0x30, 0x13 };

const cmd = struct {
    const page_program = 0x02;
    const read = 0x03;
    const read_status = 0x05;
    const write_enable = 0x06;
    const sector_erase = 0x20;
    const chip_erase = 0xc7;
    const jedec = 0x9f;
};

pub const SerialFlash = struct {
    mem: [size]u8 = @splat(0xff),
    /// Changes whenever what it holds does.
    gen: u32 = 0,
    /// Whether a write or an erase has been allowed, which each one takes back.
    write_enabled: bool = false,

    /// What the bytes coming in are, now that the command has said.
    state: enum { command, address, read, program, id, idle } = .command,
    /// The command under way, the address it is at, and how much of the address is still to come.
    command: u8 = 0,
    addr: u32 = 0,
    addr_left: u2 = 0,
    /// Where in its three bytes an identity read has got to.
    id_at: u2 = 0,

    pub fn spiSelect(self: *SerialFlash, selected: bool) void {
        // Letting the chip select go ends whatever was under way, and a write it allowed
        if (!selected) {
            if (self.state == .program) self.write_enabled = false;
            self.state = .command;
        }
        self.command = 0;
        self.addr_left = 0;
        self.id_at = 0;
    }

    /// A byte sent to it: what it answers with, which goes out over the byte after this one, as
    /// it must — a chip cannot answer a byte while it is still arriving.
    pub fn spiTransfer(self: *SerialFlash, out: u16, bits: u5) u16 {
        _ = bits;
        const byte: u8 = @truncate(out);
        switch (self.state) {
            .command => return self.take(byte),
            .address => {
                self.addr = self.addr << 8 | byte;
                self.addr_left -= 1;
                if (self.addr_left != 0) return 0xff;
                // The whole address is in: what happens next is the command's own doing
                switch (self.command) {
                    cmd.read => {
                        self.state = .read;
                        return self.readByte();
                    },
                    cmd.page_program => {
                        self.state = .program;
                        return 0xff;
                    },
                    cmd.sector_erase => {
                        self.erase(self.addr & ~@as(u32, sector_size - 1), sector_size);
                        self.state = .idle;
                        return 0xff;
                    },
                    else => {
                        self.state = .idle;
                        return 0xff;
                    },
                }
            },
            .read => return self.readByte(),
            .program => {
                self.program(byte);
                return 0xff;
            },
            .id => {
                const v = jedec_id[self.id_at];
                if (self.id_at < 2) self.id_at += 1;
                return v;
            },
            .idle => return 0xff,
        }
    }

    /// Reads the command byte, and says what it answers with.
    fn take(self: *SerialFlash, byte: u8) u8 {
        self.command = byte;
        switch (byte) {
            cmd.read, cmd.page_program, cmd.sector_erase => {
                self.state = .address;
                self.addr = 0;
                self.addr_left = 3;
            },
            // Its status, which goes out over the byte that follows this one
            cmd.read_status => {
                self.state = .idle;
                return if (self.write_enabled) 0x02 else 0x00;
            },
            cmd.write_enable => {
                self.write_enabled = true;
                self.state = .idle;
            },
            cmd.chip_erase => {
                self.erase(0, size);
                self.state = .idle;
            },
            cmd.jedec => {
                self.state = .id;
                self.id_at = 0;
                return jedec_id[0];
            },
            else => self.state = .idle,
        }
        return 0xff;
    }

    fn readByte(self: *SerialFlash) u8 {
        const v = self.mem[self.addr % size];
        self.addr +%= 1;
        return v;
    }

    /// Writes a byte of a page: flash only clears bits, so this is what was there and over it.
    fn program(self: *SerialFlash, byte: u8) void {
        if (!self.write_enabled) return;
        const at = self.addr % size;
        const was = self.mem[at];
        self.mem[at] = was & byte;
        if (self.mem[at] != was) self.gen +%= 1;
        // A page program wraps around within its page rather than running on into the next
        const page = at & ~@as(u32, page_size - 1);
        self.addr = page | (at + 1) % page_size;
    }

    fn erase(self: *SerialFlash, from: u32, len: u32) void {
        if (!self.write_enabled) return;
        self.write_enabled = false;
        for (self.mem[from % size ..][0..len]) |*b| {
            if (b.* != 0xff) self.gen +%= 1;
            b.* = 0xff;
        }
    }

    /// How much of it has been written to.
    pub fn usedBytes(self: *const SerialFlash) usize {
        var n: usize = 0;
        for (self.mem) |b| {
            if (b != 0xff) n += 1;
        }
        return n;
    }

    pub fn spiDevice(self: *SerialFlash) spi_bus.Device {
        return .of(SerialFlash, self);
    }

    pub fn powerOn(self: *SerialFlash) void {
        self.state = .command;
        self.write_enabled = false;
        self.addr = 0;
        self.addr_left = 0;
    }
};

test "a serial flash chip is erased a sector at a time and written a page at a time" {
    var f: SerialFlash = .{};
    const d = f.spiDevice();
    // A write with nothing to allow it does nothing
    d.select(true);
    _ = d.transfer(cmd.page_program, 8);
    for (0..3) |_| _ = d.transfer(0, 8);
    _ = d.transfer(0x5a, 8);
    d.select(false);
    try std.testing.expectEqual(@as(u8, 0xff), f.mem[0]);

    // Allowed, it writes: a chip only clears bits, so 0xff takes the byte as it is
    d.select(true);
    _ = d.transfer(cmd.write_enable, 8);
    d.select(false);
    d.select(true);
    _ = d.transfer(cmd.page_program, 8);
    for (0..3) |_| _ = d.transfer(0, 8);
    _ = d.transfer(0x5a, 8);
    _ = d.transfer(0x0f, 8);
    d.select(false);
    try std.testing.expectEqual(@as(u8, 0x5a), f.mem[0]);
    try std.testing.expectEqual(@as(u8, 0x0f), f.mem[1]);

    // Read back: its answer to a byte goes out over the one after it, so the first byte of the
    // memory answers the last byte of the address
    d.select(true);
    _ = d.transfer(cmd.read, 8);
    _ = d.transfer(0, 8);
    _ = d.transfer(0, 8);
    try std.testing.expectEqual(@as(u16, 0x5a), d.transfer(0, 8));
    try std.testing.expectEqual(@as(u16, 0x0f), d.transfer(0, 8));
    try std.testing.expectEqual(@as(u16, 0xff), d.transfer(0, 8));
    d.select(false);

    // And erasing a sector sets all of it again
    d.select(true);
    _ = d.transfer(cmd.write_enable, 8);
    d.select(false);
    d.select(true);
    _ = d.transfer(cmd.sector_erase, 8);
    for (0..3) |_| _ = d.transfer(0, 8);
    d.select(false);
    try std.testing.expectEqual(@as(usize, 0), f.usedBytes());
}
