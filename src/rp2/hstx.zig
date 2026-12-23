//! The RP2350's HSTX, which shifts words out of a FIFO onto eight pins faster than the cores
//! could drive them: each word goes to a shift register, which rotates a few bits at a time, and
//! each of the eight outputs shows whichever bit of that register it was told to, or the clock
//! the shifting goes by. That is enough to make an SPI, a DVI link, or whatever else the bits
//! are arranged into.
//!
//! What this does not do is the command expander, which turns pixels into TMDS symbols on the
//! way past: words set to go through it are shifted out as they are instead, so the FIFO still
//! drains and a program driving it keeps running, but what comes out is not a picture.

const std = @import("std");

/// DREQ_HSTX: what paces a DMA writing into its FIFO.
pub const dreq = 52;
/// Its bit in RESETS.
pub const reset_bit = 3;
/// The GPIO its first output is on; the other seven follow it.
pub const first_pin = 12;
pub const num_pins = 8;
/// How many words its FIFO holds.
pub const depth = 8;

/// A bit of CSR, and of each output's own register.
const csr_en = 1 << 0;
const csr_expand_en = 1 << 1;
const bit_inv = 1 << 16;
const bit_clk = 1 << 17;

pub const Hstx = struct {
    csr: u32 = 0x1005_0600,
    bit: [num_pins]u32 = @splat(0),
    expand_shift: u32 = 0x0100_0101,
    expand_tmds: u32 = 0,

    /// The words waiting to be shifted out, and whether one was written that would not fit.
    words: [depth]u32 = @splat(0),
    count: usize = 0,
    overflowed: bool = false,

    /// The word being shifted out, and how many shifts of it are left before the next is taken.
    shifter: u32 = 0,
    shifts_left: u6 = 0,
    /// Where the generated clock has got to, in half cycles of the HSTX clock.
    phase: u8 = 0,
    /// The levels it is driving on its eight outputs.
    out: u8 = 0,
    /// The cycle it has shifted up to.
    cycle: u64 = 0,

    pub fn enabled(self: *const Hstx) bool {
        return self.csr & csr_en != 0;
    }

    /// Whether words written to it are meant for the command expander, which is not simulated.
    pub fn expanding(self: *const Hstx) bool {
        return self.csr & csr_expand_en != 0;
    }

    pub fn full(self: *const Hstx) bool {
        return self.count == depth;
    }

    /// How many HSTX clock cycles each output clock period takes (0 meaning 16).
    fn clkdiv(self: *const Hstx) u8 {
        const v: u8 = @truncate(self.csr >> 28 & 0xf);
        return if (v == 0) 16 else v;
    }

    /// How far the shift register rotates right each cycle.
    fn shift(self: *const Hstx) u5 {
        return @truncate(self.csr >> 8 & 0x1f);
    }

    /// How many cycles a word is shifted for before the next is taken (0 meaning 32).
    fn nShifts(self: *const Hstx) u6 {
        const v: u6 = @truncate(self.csr >> 16 & 0x1f);
        return if (v == 0) 32 else v;
    }

    fn clkphase(self: *const Hstx) u8 {
        return @truncate(self.csr >> 24 & 0xf);
    }

    // ---- Its registers --------------------------------------------------------------------

    pub fn readCtrl(self: *const Hstx, off: u32) u32 {
        return switch (off) {
            0x00 => self.csr,
            0x04...0x20 => self.bit[(off - 4) / 4],
            0x24 => self.expand_shift,
            0x28 => self.expand_tmds,
            else => 0,
        };
    }

    pub fn writeCtrl(self: *Hstx, off: u32, v: u32) void {
        switch (off) {
            0x00 => {
                const was = self.enabled();
                self.csr = v;
                // Stopping it puts the clock back to the phase it starts at
                if (!self.enabled() or !was) {
                    self.phase = self.clkphase();
                    self.shifts_left = 0;
                }
            },
            0x04...0x20 => self.bit[(off - 4) / 4] = v,
            0x24 => self.expand_shift = v,
            0x28 => self.expand_tmds = v,
            else => {},
        }
    }

    /// Its FIFO's window: STAT, and the FIFO itself.
    pub fn readFifo(self: *const Hstx, off: u32) u32 {
        if (off != 0) return 0;
        var v: u32 = @intCast(self.count);
        if (self.full()) v |= 1 << 8;
        if (self.count == 0) v |= 1 << 9;
        if (self.overflowed) v |= 1 << 10;
        return v;
    }

    pub fn writeFifo(self: *Hstx, off: u32, v: u32) void {
        // Writing STAT clears the record of a word that did not fit
        if (off == 0) {
            if (v & 1 << 10 != 0) self.overflowed = false;
            return;
        }
        if (self.full()) {
            self.overflowed = true;
            return;
        }
        self.words[self.count] = v;
        self.count += 1;
    }

    /// Takes the next word, if it has caught up with the shifter.
    fn pop(self: *Hstx) ?u32 {
        if (self.count == 0) return null;
        const v = self.words[0];
        std.mem.copyForwards(u32, self.words[0 .. self.count - 1], self.words[1..self.count]);
        self.count -= 1;
        return v;
    }

    // ---- What it drives -------------------------------------------------------------------

    /// The levels its eight outputs are at, as the shift register and the clock stand.
    fn levels(self: *const Hstx) u8 {
        const clock_high = self.phase % (2 * @as(u16, self.clkdiv())) >= self.clkdiv();
        var v: u8 = 0;
        for (self.bit, 0..) |b, i| {
            const high = if (b & bit_clk != 0) clock_high else self.shifter >> @truncate(b & 0x1f) & 1 != 0;
            if (high != (b & bit_inv != 0)) v |= @as(u8, 1) << @intCast(i);
        }
        return v;
    }

    /// Shifts the word in the shifter on by one cycle, telling `host` of each change to the pins
    /// as it happens: the data goes out first, and the clock moves on under it.
    fn shiftOnce(self: *Hstx, host: anytype) void {
        self.show(host);
        for (0..2) |_| {
            const period = 2 * @as(u16, self.clkdiv());
            self.phase = @truncate((self.phase + 1) % period);
            self.show(host);
        }
        const by = self.shift();
        self.shifter = std.math.rotr(u32, self.shifter, by);
        self.shifts_left -= 1;
    }

    /// Puts what it is driving on the pins, where that has changed.
    fn show(self: *Hstx, host: anytype) void {
        const v = self.levels();
        if (v == self.out) return;
        self.out = v;
        host.hstxPinsChanged(self.cycle);
    }

    /// Shifts out whatever the FIFO holds, up to system clock `until`: a cycle of the HSTX
    /// clock for each of the chip's, which is as fast as it can go.
    pub fn run(self: *Hstx, host: anytype, until: u64) void {
        if (!self.enabled()) {
            self.cycle = until;
            return;
        }
        while (self.cycle < until) {
            if (self.shifts_left == 0) {
                self.shifter = self.pop() orelse break;
                self.shifts_left = self.nShifts();
            }
            self.cycle += 1;
            self.shiftOnce(host);
        }
        self.cycle = until;
    }

    pub fn reset(self: *Hstx) void {
        self.* = .{};
    }
};

test "it shifts a word out of its FIFO, a bit at a time, under a clock of its own" {
    // As the SPI example has it: the data on output 0 from bit 7, a clock on output 1, and
    // eight shifts to the left (which is what rotating right by 31 comes to) of one word
    var h: Hstx = .{};
    h.writeCtrl(0x04, 7);
    h.writeCtrl(0x08, bit_clk);
    h.writeCtrl(0x00, csr_en | 31 << 8 | 8 << 16 | 1 << 28);
    h.writeFifo(0x04, 0xa5);

    const Host = struct {
        /// Each level the data pin was at when the clock went up.
        bits: [16]u1 = @splat(0),
        count: usize = 0,
        hstx: *Hstx,
        was_clock: bool = false,
        pub fn hstxPinsChanged(self: *@This(), cycle: u64) void {
            _ = cycle;
            const clock = self.hstx.out & 2 != 0;
            if (clock and !self.was_clock and self.count < self.bits.len) {
                self.bits[self.count] = @intFromBool(self.hstx.out & 1 != 0);
                self.count += 1;
            }
            self.was_clock = clock;
        }
    };
    var host: Host = .{ .hstx = &h };
    h.run(&host, 20);

    try std.testing.expectEqual(@as(usize, 8), host.count);
    var v: u8 = 0;
    for (host.bits[0..8]) |b| v = v << 1 | b;
    try std.testing.expectEqual(@as(u8, 0xa5), v);
    try std.testing.expectEqual(@as(usize, 0), h.count);
}
