//! The RP2350's HSTX, which shifts words out of a FIFO onto eight pins faster than the cores
//! could drive them: each word goes to a shift register, which rotates a few bits at a time, and
//! each of the eight outputs shows whichever bit of that register it was told to, or the clock
//! the shifting goes by. That is enough to make an SPI, a DVI link, or whatever else the bits
//! are arranged into.
//!
//! Words can go through the command expander on the way, which reads them as commands saying
//! how many of the words after them to send and whether to encode them: that is how a DVI link
//! is driven, where each pixel becomes three ten-bit TMDS symbols, one for each colour.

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

/// What a word tells the command expander to do with the words after it (its top four bits).
pub const Command = enum(u4) {
    /// Send each of the next words as it is.
    raw = 0x0,
    /// Send the next word over and over.
    raw_repeat = 0x1,
    /// Send the next words as pixels, each encoded into three TMDS symbols.
    tmds = 0x2,
    /// Send the next word as a pixel, over and over.
    tmds_repeat = 0x3,
    nop = 0xf,
    _,

    fn repeats(c: Command) bool {
        return c == .raw_repeat or c == .tmds_repeat;
    }
    fn encodes(c: Command) bool {
        return c == .tmds or c == .tmds_repeat;
    }
};

/// A bit of CSR, and of each output's own register.
const csr_en = 1 << 0;
const csr_expand_en = 1 << 1;
const bit_inv = 1 << 16;
const bit_clk = 1 << 17;

/// Turns a byte into the ten bits that go down a TMDS lane: eight of them chained through
/// exclusive ors, which keeps the line from switching more than it has to, and the other two
/// saying how that was done and whether the whole lot was flipped to even out the ones and
/// zeros the lane has sent so far (`balance`, which this keeps).
pub fn tmds(byte: u8, balance: *i8) u10 {
    // Chaining with XNOR rather than XOR where that leaves fewer ones to send
    const ones = @popCount(byte);
    const xnor = ones > 4 or (ones == 4 and byte & 1 == 0);
    var q: u9 = byte & 1;
    for (1..8) |i| {
        const bit = (q >> @intCast(i - 1) & 1) ^ (byte >> @intCast(i) & 1);
        q |= @as(u9, if (xnor) ~bit & 1 else bit) << @intCast(i);
    }
    if (!xnor) q |= 1 << 8;

    const n1: i8 = @intCast(@popCount(q & 0xff));
    const n0: i8 = 8 - n1;
    const low: u8 = @truncate(q);
    const chained = q >> 8 & 1 != 0;
    var out: u10 = undefined;
    if (balance.* == 0 or n1 == n0) {
        out = @as(u10, @intFromBool(!chained)) << 9 | @as(u10, q & 0x1ff);
        if (!chained) out = (out & ~@as(u10, 0xff)) | ~low;
        balance.* += if (!chained) n0 - n1 else n1 - n0;
    } else if ((balance.* > 0 and n1 > n0) or (balance.* < 0 and n0 > n1)) {
        // More of what it has too many of already: the opposite of it goes instead
        out = 1 << 9 | @as(u10, @intFromBool(chained)) << 8 | ~low;
        balance.* += 2 * @as(i8, @intFromBool(chained)) + (n0 - n1);
    } else {
        out = @as(u10, @intFromBool(chained)) << 8 | low;
        balance.* += -2 * @as(i8, @intFromBool(!chained)) + (n1 - n0);
    }
    return out;
}

/// The byte a TMDS symbol carries, undoing `tmds`; or null where it is one of the four symbols
/// that carry no data but say where a line and a frame begin.
pub fn untmds(symbol: u10) ?u8 {
    for (control) |c| if (symbol == c) return null;
    const flipped = symbol >> 9 & 1 != 0;
    const low: u8 = if (flipped) ~@as(u8, @truncate(symbol)) else @truncate(symbol);
    const chained = symbol >> 8 & 1 != 0;
    var byte: u8 = low & 1;
    for (1..8) |i| {
        const bit = (low >> @intCast(i) & 1) ^ (low >> @intCast(i - 1) & 1);
        byte |= @as(u8, if (chained) bit else ~bit & 1) << @intCast(i);
    }
    return byte;
}

/// The symbols a lane sends between the pixels, by the two control bits they stand for: on lane
/// 0 those are where a line and a frame begin.
pub const control = [4]u10{ 0x354, 0x0ab, 0x154, 0x2ab };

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

    /// What the command expander is in the middle of, and how many more lots of bits it owes the
    /// output shifter for it.
    command: Command = .nop,
    left: u12 = 0,
    /// The word the expander is taking those from, and how many more it has in it.
    held: u32 = 0,
    held_left: u6 = 0,
    /// Each TMDS lane's running count of the ones it has sent over the zeros, which is what
    /// decides between a symbol and its opposite: a link has to even out.
    balance: [3]i8 = @splat(0),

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

    /// The bits for the output shifter to send next: the next word of the FIFO, or what the
    /// command expander makes of the words it reads. Null while there is nothing to send.
    fn next(self: *Hstx) ?u32 {
        if (!self.expanding()) return self.pop();
        while (true) {
            // Between commands: the next word says what the ones after it are
            if (self.left == 0) {
                const w = self.pop() orelse return null;
                self.command = @fromBackingInt(@intCast(w >> 12 & 0xf));
                self.left = @truncate(w & 0xfff);
                self.held_left = 0;
                continue;
            }
            if (self.held_left == 0) {
                self.held = self.pop() orelse return null;
                // One word over and over, or a word's worth at a time
                self.held_left = if (self.command.repeats()) 63 else self.heldShifts();
            }
            const bits = if (self.command.encodes()) self.encodeTmds(self.held) else self.held;
            self.left -= 1;
            if (self.command.repeats()) {
                // (The one word stays, and goes when the command has had its fill)
                if (self.left == 0) self.held_left = 0;
            } else {
                self.held = std.math.rotr(u32, self.held, self.heldShift());
                self.held_left -= 1;
            }
            return bits;
        }
    }

    /// How many lots of bits the expander takes from a word before it reads another.
    fn heldShifts(self: *const Hstx) u6 {
        const v: u6 = @truncate(if (self.command.encodes()) self.expand_shift >> 24 & 0x1f else self.expand_shift >> 8 & 0x1f);
        return if (v == 0) 32 else v;
    }

    /// How far the expander rotates a word right between those.
    fn heldShift(self: *const Hstx) u5 {
        return @truncate(if (self.command.encodes()) self.expand_shift >> 16 & 0x1f else self.expand_shift & 0x1f);
    }

    /// A pixel as the three lanes' symbols, ten bits each: the colour each lane carries is the
    /// bits EXPAND_TMDS picks out of the word for it.
    fn encodeTmds(self: *Hstx, word: u32) u32 {
        var v: u32 = 0;
        for (0..3) |lane| {
            const conf = self.expand_tmds >> @intCast(lane * 8);
            const rot: u5 = @truncate(conf & 0x1f);
            const nbits: u3 = @truncate(conf >> 5 & 0x7);
            // Its bits, down from bit 7 of the rotated word, with the rest of the byte dropped
            const byte: u8 = @truncate(std.math.rotr(u32, word, rot));
            const keep = @as(u8, 0xff) << @intCast(7 - @as(u8, nbits));
            v |= @as(u32, tmds(byte & keep, &self.balance[lane])) << @intCast(lane * 10);
        }
        return v;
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

    /// The levels its eight outputs are at, as the shift register and the clock stand: in the
    /// second half of a cycle an output shows the bit SEL_N picks rather than SEL_P's, which is
    /// how two bits a cycle go out on one pin.
    fn levels(self: *const Hstx, half: u1) u8 {
        const clock_high = self.phase % (2 * @as(u16, self.clkdiv())) >= self.clkdiv();
        var v: u8 = 0;
        for (self.bit, 0..) |b, i| {
            const sel: u5 = @truncate(if (half == 0) b else b >> 8);
            const high = if (b & bit_clk != 0) clock_high else self.shifter >> sel & 1 != 0;
            if (high != (b & bit_inv != 0)) v |= @as(u8, 1) << @intCast(i);
        }
        return v;
    }

    /// Shifts the word in the shifter on by one cycle, telling `host` of each change to the pins
    /// as it happens: the data goes out first, and the clock moves on under it.
    fn shiftOnce(self: *Hstx, host: anytype) void {
        for (0..2) |half| {
            self.show(host, @intCast(half));
            const period = 2 * @as(u16, self.clkdiv());
            self.phase = @truncate((self.phase + 1) % period);
        }
        const by = self.shift();
        self.shifter = std.math.rotr(u32, self.shifter, by);
        self.shifts_left -= 1;
    }

    /// Puts what it is driving on the pins. A link whose data is its own clock (the expander's
    /// is) has to be looked at every bit, whether or not anything moved; a clock of the HSTX's
    /// own marks the bits on the others, so only what changes need be said.
    fn show(self: *Hstx, host: anytype, half: u1) void {
        const v = self.levels(half);
        const moved = v != self.out;
        self.out = v;
        if (moved or self.expanding()) host.hstxPinsChanged(self.cycle);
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
                self.shifter = self.next() orelse break;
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
    // As the SPI example has it: the data on output 0 from bit 7 in both halves of each cycle,
    // a clock on output 1, and eight shifts to the left (which is what rotating right by 31
    // comes to) of one word
    var h: Hstx = .{};
    h.writeCtrl(0x04, 7 | 7 << 8);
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

test "a TMDS symbol carries its byte back out again, and keeps the lane even" {
    var balance: i8 = 0;
    for (0..256) |i| {
        const byte: u8 = @intCast(i);
        const sym = tmds(byte, &balance);
        try std.testing.expectEqual(byte, untmds(sym).?);
        // No symbol it makes can be mistaken for one of the four that say where a line begins
        for (control) |c| try std.testing.expect(sym != c);
        // (Nor can the lane drift far: that is what the flipping is for)
        try std.testing.expect(balance >= -8 and balance <= 8);
    }
    for (control) |c| try std.testing.expectEqual(@as(?u8, null), untmds(c));
}

test "the command expander sends a word over and over, and turns pixels into symbols" {
    var h: Hstx = .{};
    // As the DVI example has it: ten bits a lane, five shifts of two bits each
    h.writeCtrl(0x24, 4 << 24 | 8 << 16 | 1 << 8 | 0 << 0);
    h.writeCtrl(0x28, 2 << 21 | 0 << 16 | 2 << 13 | 29 << 8 | 1 << 5 | 26 << 0);
    h.writeCtrl(0x00, csr_en | csr_expand_en | 2 << 8 | 5 << 16 | 5 << 28);

    // Three of the same control symbol, then four pixels out of one word
    h.writeFifo(0x04, @as(u32, @backingInt(Command.raw_repeat)) << 12 | 3);
    h.writeFifo(0x04, 0x354 | 0x354 << 10 | 0x354 << 20);
    h.writeFifo(0x04, @as(u32, @backingInt(Command.tmds)) << 12 | 4);
    h.writeFifo(0x04, 0xe3 << 24 | 0x1c << 16 | 0x03 << 8 | 0x00);

    for (0..3) |_| try std.testing.expectEqual(@as(?u32, 0x354 | 0x354 << 10 | 0x354 << 20), h.next());
    // Each pixel's red, green and blue come back out of its three symbols: the word holds
    // 0x00 (black), 0x03 (blue), 0x1c (green) and 0xe3 (red and blue) in RGB332
    for ([4]u32{ 0x00, 0x03, 0x1c, 0xe3 }) |px| {
        const v = h.next().?;
        const blue = untmds(@truncate(v)).?;
        const green = untmds(@truncate(v >> 10)).?;
        const red = untmds(@truncate(v >> 20)).?;
        try std.testing.expectEqual(@as(u8, @truncate(px << 6)), blue);
        try std.testing.expectEqual(@as(u8, @truncate(px << 3 & 0xe0)), green);
        try std.testing.expectEqual(@as(u8, @truncate(px & 0xe0)), red);
    }
    try std.testing.expectEqual(@as(?u32, null), h.next());
}
