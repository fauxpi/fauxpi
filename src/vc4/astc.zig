//! ASTC, as a V3D 4.2 texture unit reads it: one 128-bit block holding a whole rectangle of
//! pixels, from four by four up to twelve by twelve.
//!
//! Every other compressed format this simulator reads keeps its pixels in fixed places. ASTC does
//! not. A block says how big its own grid of interpolation weights is, how finely those weights
//! are quantised, how many pieces the block is cut into and how the colour at each end of each
//! piece was encoded -- and then stores the weights from the top of the block downwards, in
//! reversed bit order, while the colours grow from the bottom up, so that the two meet wherever
//! the configuration leaves them. Nothing can be read until the mode at the bottom has been.
//!
//! Three things make it awkward beyond that bookkeeping.
//!
//! **The weight grid is not the pixel grid.** A block of ten by six pixels may carry weights on a
//! grid of five by three, and the weight at a pixel is then a bilinear blend of the four grid
//! points around it. The chip works that blend out in fixed point from the block's dimensions,
//! so the arithmetic below is exactly the specification's and not an approximation of it: a
//! rounding of one's own invention shows up as a seam between blocks.
//!
//! **Weights and colours are stored in bases that are not two.** A range of 0..2 is a trit and a
//! range of 0..4 a quint, and five trits or three quints are packed together into a bit pattern
//! that is decoded as a unit, because five base-three digits fit in eight bits with less waste
//! than five three-bit fields would. The unpacking below reads one such group at a time.
//!
//! **A pixel's colour comes from the piece it falls in.** A block cut into two, three or four
//! pieces does not record which pixel belongs to which; both the encoder and the chip run the
//! same hash of the block's partition seed and the pixel's position and get the same answer. So
//! the hash has to be bit-exact, and it is the one part of this file that cannot be checked by
//! reasoning about it -- only against known blocks.
//!
//! What is not here is HDR: the LDR profile is what a VideoCore VI exposes, and a block asking
//! for an HDR endpoint mode or an HDR void extent is refused rather than guessed at. The
//! VideoCore IV has no ASTC at all, so unlike the ETC decoding beside this there is nothing to
//! share with it.

const std = @import("std");

/// The pixels one block covers. A V3D 4.2 texture format names one of fourteen of these; the
/// block is 128 bits whichever it is, so a wider block is simply a coarser one.
pub const BlockSize = struct { width: u32, height: u32 };

/// A 128-bit block, read as the four little-endian words the chip stores it as. Bit numbering
/// below counts from the low end of the first word, which is how the specification numbers it.
const Bits = struct {
    data: [4]u32,

    fn init(raw: *const [16]u8) Bits {
        return .{ .data = .{
            std.mem.readInt(u32, raw[0..4], .little),
            std.mem.readInt(u32, raw[4..8], .little),
            std.mem.readInt(u32, raw[8..12], .little),
            std.mem.readInt(u32, raw[12..16], .little),
        } };
    }

    /// `count` bits starting at `offset`, which may straddle any of the word boundaries.
    fn get(self: Bits, offset: u32, count: u32) u32 {
        return @truncate(self.get64(offset, count));
    }

    /// The same for a field too wide for one word: a group of five trits carrying six bits each
    /// is thirty-eight bits, and reading it as thirty-two silently drops the last of the five.
    fn get64(self: Bits, offset: u32, count: u32) u64 {
        if (count == 0) return 0;
        var out: u64 = 0;
        var got: u32 = 0;
        var at = offset;
        while (got < count) {
            const word = at / 32;
            if (word >= 4) break;
            const in_word = at % 32;
            const take = @min(count - got, 32 - in_word);
            const chunk: u64 = (self.data[word] >> @intCast(in_word)) & mask32(take);
            out |= chunk << @intCast(got);
            got += take;
            at += take;
        }
        return out & mask64(count);
    }

    /// The same, but reading downwards from `offset` and reversing the bits: the weights are
    /// stored from the top of the block towards the bottom so that they and the colours can grow
    /// towards each other, and a weight's own bits run the other way with them.
    fn getRev(self: Bits, offset: u32, count: u32) u32 {
        if (count == 0 or count > offset) return 0;
        const tmp = self.get(offset - count, count);
        var out: u32 = 0;
        for (0..count) |i| {
            out |= ((tmp >> @intCast(i)) & 1) << @intCast(count - 1 - i);
        }
        return out;
    }
};

fn mask32(n: u32) u32 {
    return if (n >= 32) 0xffff_ffff else (@as(u32, 1) << @intCast(n)) - 1;
}

fn mask64(n: u32) u64 {
    return if (n >= 64) 0xffff_ffff_ffff_ffff else (@as(u64, 1) << @intCast(n)) - 1;
}

/// How a run of values is quantised: a count of trits or quints, and a count of plain bits. The
/// three are not alternatives -- a value may be a trit and two bits, which is a range of 0..11.
const Quant = struct { max: u8, trits: u8, quints: u8, bits: u8 };

/// The ranges a colour endpoint may use, smallest first. Which one a block uses is not recorded:
/// it is the largest that fits in the bits the configuration and the weights left over, so a
/// reader has to work out the same answer the encoder did.
const cem_ranges = [_]Quant{
    .{ .max = 5, .trits = 1, .quints = 0, .bits = 1 },
    .{ .max = 7, .trits = 0, .quints = 0, .bits = 3 },
    .{ .max = 9, .trits = 0, .quints = 1, .bits = 1 },
    .{ .max = 11, .trits = 1, .quints = 0, .bits = 2 },
    .{ .max = 15, .trits = 0, .quints = 0, .bits = 4 },
    .{ .max = 19, .trits = 0, .quints = 1, .bits = 2 },
    .{ .max = 23, .trits = 1, .quints = 0, .bits = 3 },
    .{ .max = 31, .trits = 0, .quints = 0, .bits = 5 },
    .{ .max = 39, .trits = 0, .quints = 1, .bits = 3 },
    .{ .max = 47, .trits = 1, .quints = 0, .bits = 4 },
    .{ .max = 63, .trits = 0, .quints = 0, .bits = 6 },
    .{ .max = 79, .trits = 0, .quints = 1, .bits = 4 },
    .{ .max = 95, .trits = 1, .quints = 0, .bits = 5 },
    .{ .max = 127, .trits = 0, .quints = 0, .bits = 7 },
    .{ .max = 159, .trits = 0, .quints = 1, .bits = 5 },
    .{ .max = 191, .trits = 1, .quints = 0, .bits = 6 },
    .{ .max = 255, .trits = 0, .quints = 0, .bits = 8 },
};

/// Five values in a packed group of 5n+8 bits, where each is a trit and n bits. The trits are not
/// stored as pairs of bits: all five share one eight-bit field that is decoded here as a whole,
/// which is what saves the format its space.
fn unpackTritBlock(n: u32, in: u64, out: *[5]u8) void {
    const t0b: u8 = @intCast((in >> @intCast(n)) & 1);
    const t1b: u8 = @intCast((in >> @intCast(n + 1)) & 1);
    const t2b: u8 = @intCast((in >> @intCast(2 * n + 2)) & 1);
    const t3b: u8 = @intCast((in >> @intCast(2 * n + 3)) & 1);
    const t4b: u8 = @intCast((in >> @intCast(3 * n + 4)) & 1);
    const t5b: u8 = @intCast((in >> @intCast(4 * n + 5)) & 1);
    const t6b: u8 = @intCast((in >> @intCast(4 * n + 6)) & 1);
    const t7b: u8 = @intCast((in >> @intCast(5 * n + 7)) & 1);
    const mm: u64 = mask64(n);
    const m0: u8 = @intCast(in & mm);
    const m1: u8 = @intCast((in >> @intCast(n + 2)) & mm);
    const m2: u8 = @intCast((in >> @intCast(2 * n + 4)) & mm);
    const m3: u8 = @intCast((in >> @intCast(3 * n + 5)) & mm);
    const m4: u8 = @intCast((in >> @intCast(4 * n + 7)) & mm);

    var c: u8 = undefined;
    var t: [5]u8 = undefined;
    if (((t4b << 2) | (t3b << 1) | t2b) == 0x7) {
        c = (t7b << 4) | (t6b << 3) | (t5b << 2) | (t1b << 1) | t0b;
        t[4] = 2;
        t[3] = 2;
    } else {
        c = (t4b << 4) | (t3b << 3) | (t2b << 2) | (t1b << 1) | t0b;
        if (((t6b << 1) | t5b) == 0x3) {
            t[4] = 2;
            t[3] = t7b;
        } else {
            t[4] = t7b;
            t[3] = (t6b << 1) | t5b;
        }
    }

    if ((c & 0x3) == 0x3) {
        t[2] = 2;
        t[1] = (c >> 4) & 1;
        const c3 = (c >> 3) & 1;
        const c2 = (c >> 2) & 1;
        t[0] = (c3 << 1) | (c2 & ~c3 & 1);
    } else if (((c >> 2) & 0x3) == 0x3) {
        t[2] = 2;
        t[1] = 2;
        t[0] = c & 0x3;
    } else {
        t[2] = (c >> 4) & 1;
        t[1] = (c >> 2) & 0x3;
        const c1 = (c >> 1) & 1;
        const c0 = c & 1;
        t[0] = (c1 << 1) | (c0 & ~c1 & 1);
    }

    for (0..5) |i| out[i] = (t[i] << @intCast(n)) | ([_]u8{ m0, m1, m2, m3, m4 })[i];
}

/// Three values in a packed group of 3n+7 bits, each a quint and n bits. The same trick as the
/// trits, one digit wider.
fn unpackQuintBlock(n: u32, in: u32, out: *[3]u8) void {
    const q0b: u8 = @intCast((in >> @intCast(n)) & 1);
    const q1b: u8 = @intCast((in >> @intCast(n + 1)) & 1);
    const q2b: u8 = @intCast((in >> @intCast(n + 2)) & 1);
    const q3b: u8 = @intCast((in >> @intCast(2 * n + 3)) & 1);
    const q4b: u8 = @intCast((in >> @intCast(2 * n + 4)) & 1);
    const q5b: u8 = @intCast((in >> @intCast(3 * n + 5)) & 1);
    const q6b: u8 = @intCast((in >> @intCast(3 * n + 6)) & 1);
    const mm = mask32(n);
    const m0: u8 = @intCast(in & mm);
    const m1: u8 = @intCast((in >> @intCast(n + 3)) & mm);
    const m2: u8 = @intCast((in >> @intCast(2 * n + 5)) & mm);

    var q: [3]u8 = undefined;
    if (((q6b << 3) | (q5b << 2) | (q2b << 1) | q1b) == 0x3) {
        q[2] = (q0b << 2) | ((q4b & ~q0b & 1) << 1) | (q3b & ~q0b & 1);
        q[1] = 4;
        q[0] = 4;
    } else {
        var c: u8 = undefined;
        if (((q2b << 1) | q1b) == 0x3) {
            q[2] = 4;
            c = (q4b << 4) | (q3b << 3) | ((~q6b & 1) << 2) | ((~q5b & 1) << 1) | q0b;
        } else {
            q[2] = (q6b << 1) | q5b;
            c = (q4b << 4) | (q3b << 3) | (q2b << 2) | (q1b << 1) | q0b;
        }
        if ((c & 0x7) == 0x5) {
            q[1] = 4;
            q[0] = (c >> 3) & 0x3;
        } else {
            q[1] = (c >> 3) & 0x3;
            q[0] = c & 0x7;
        }
    }
    for (0..3) |i| out[i] = (q[i] << @intCast(n)) | ([_]u8{ m0, m1, m2 })[i];
}

/// The hash that decides which piece of a multi-part block a pixel belongs to. Neither the
/// encoder nor the chip stores the answer: both run this and agree.
fn hash52(seed: u32) u32 {
    var p = seed;
    p ^= p >> 15;
    p -%= p << 17;
    p +%= p << 7;
    p +%= p << 4;
    p ^= p >> 5;
    p +%= p << 16;
    p ^= p >> 7;
    p ^= p >> 3;
    p ^= p << 6;
    p ^= p >> 17;
    return p;
}

fn selectPartition(seed_in: u32, x_in: u32, y_in: u32, count: u32, small_block: bool) u32 {
    var x = x_in;
    var y = y_in;
    // A block of fewer than 31 pixels is hashed as though its coordinates were doubled, so that
    // the same seed gives a small block a pattern of the same scale as a large one's.
    if (small_block) {
        x <<= 1;
        y <<= 1;
    }
    const seed = seed_in +% (count - 1) * 1024;
    const rnum = hash52(seed);
    var s: [12]u32 = .{
        rnum & 0xf,         (rnum >> 4) & 0xf,  (rnum >> 8) & 0xf,
        (rnum >> 12) & 0xf, (rnum >> 16) & 0xf, (rnum >> 20) & 0xf,
        (rnum >> 24) & 0xf, (rnum >> 28) & 0xf, (rnum >> 18) & 0xf,
        (rnum >> 22) & 0xf, (rnum >> 26) & 0xf, ((rnum >> 30) | (rnum << 2)) & 0xf,
    };
    for (&s) |*v| v.* = v.* * v.*;

    var sh1: u5 = undefined;
    var sh2: u5 = undefined;
    if ((seed & 1) != 0) {
        sh1 = if ((seed & 2) != 0) 4 else 5;
        sh2 = if (count == 3) 6 else 5;
    } else {
        sh1 = if (count == 3) 6 else 5;
        sh2 = if ((seed & 2) != 0) 4 else 5;
    }
    const sh3: u5 = if ((seed & 0x10) != 0) sh1 else sh2;

    s[0] >>= sh1;
    s[1] >>= sh2;
    s[2] >>= sh1;
    s[3] >>= sh2;
    s[4] >>= sh1;
    s[5] >>= sh2;
    s[6] >>= sh1;
    s[7] >>= sh2;
    s[8] >>= sh3;
    s[9] >>= sh3;
    s[10] >>= sh3;
    s[11] >>= sh3;

    // The z terms of the original drop out: these are two-dimensional blocks.
    const a = (s[0] *% x +% s[1] *% y +% (rnum >> 14)) & 0x3f;
    const b = (s[2] *% x +% s[3] *% y +% (rnum >> 10)) & 0x3f;
    var c = (s[4] *% x +% s[5] *% y +% (rnum >> 6)) & 0x3f;
    var d = (s[6] *% x +% s[7] *% y +% (rnum >> 2)) & 0x3f;
    if (count < 4) d = 0;
    if (count < 3) c = 0;

    if (a >= b and a >= c and a >= d) return 0;
    if (b >= c and b >= d) return 1;
    if (c >= d) return 2;
    return 3;
}

/// Two colours, at the ends of one piece's line through colour space.
const Endpoints = struct { e0: [4]u8, e1: [4]u8 };

fn clamped(a: i32, b: i32, c: i32, d: i32) [4]u8 {
    return .{
        @intCast(std.math.clamp(a, 0, 255)),
        @intCast(std.math.clamp(b, 0, 255)),
        @intCast(std.math.clamp(c, 0, 255)),
        @intCast(std.math.clamp(d, 0, 255)),
    };
}

/// Pulls the red and green channels towards blue. The encoder picks this when the three
/// endpoints' sum says the line runs the other way, which lets a block spend its precision on
/// the part of the range the pixels actually occupy.
fn blueContract(r: i32, g: i32, b: i32, a: i32) [4]u8 {
    return .{
        @intCast(@as(u8, @truncate(@as(u32, @bitCast((r + b) >> 1))))),
        @intCast(@as(u8, @truncate(@as(u32, @bitCast((g + b) >> 1))))),
        @intCast(@as(u8, @truncate(@as(u32, @bitCast(b))))),
        @intCast(@as(u8, @truncate(@as(u32, @bitCast(a))))),
    };
}

fn blueContractClamped(r: i32, g: i32, b: i32, a: i32) [4]u8 {
    return clamped((r + b) >> 1, (g + b) >> 1, b, a);
}

/// Moves a value's low bit into its partner's high bit and reads what is left as signed. A pair
/// of endpoints encoded this way stores the first colour and an offset to the second, which
/// costs less than two colours when the two are close -- as the ends of one block's range
/// usually are.
fn bitTransferSigned(a: *i32, b: *i32) void {
    b.* >>= 1;
    b.* |= a.* & 0x80;
    a.* >>= 1;
    a.* &= 0x3f;
    if ((a.* & 0x20) != 0) a.* -= 0x40;
}

/// One texel of an ASTC block: the pixel at `px`, `py` within a block covering `size`. Null for a
/// block this does not read -- an HDR one, or an encoding the specification marks illegal.
///
/// Only the asked-for pixel is worked out. The weights have to be unpacked whole, because a
/// pixel's weight is blended from the grid points around it, but the partition hash and the
/// interpolation are done once rather than for all 144 pixels of a block that the caller will
/// ask about one at a time.
pub fn texel(raw: *const [16]u8, size: BlockSize, px: u32, py: u32) ?[4]u8 {
    if (px >= size.width or py >= size.height) return null;
    const in = Bits.init(raw);

    const dual_plane_bit = in.get(10, 1) != 0;
    const high_prec = in.get(9, 1) != 0;

    var wt_w: u32 = 0;
    var wt_h: u32 = 0;
    var wt_range: u32 = 0;
    var dual_plane = dual_plane_bit;
    var hp = high_prec;

    if (in.get(0, 2) != 0) {
        wt_range = (in.get(0, 2) << 1) | in.get(4, 1);
        const a = in.get(5, 2);
        const b = in.get(7, 2);
        switch (in.get(2, 2)) {
            0 => {
                wt_w = b + 4;
                wt_h = a + 2;
            },
            1 => {
                wt_w = b + 8;
                wt_h = a + 2;
            },
            2 => {
                wt_w = a + 2;
                wt_h = b + 8;
            },
            else => {
                if ((b & 2) == 0) {
                    wt_w = a + 2;
                    wt_h = b + 6;
                } else {
                    wt_w = (b & 1) + 2;
                    wt_h = a + 2;
                }
            },
        }
    } else {
        if (in.get(6, 3) == 0x7) {
            // A void extent: the whole block is one colour, and the rest of the bits say over
            // what range of the texture that colour is known to hold, which a sampler that reads
            // one texel at a time has no use for.
            if (in.get(0, 9) != 0x1fc) return null;
            if (in.get(9, 1) != 0) return null; // HDR
            const min_s = in.get(12, 13);
            const max_s = in.get(25, 13);
            const min_t = in.get(38, 13);
            const max_t = in.get(51, 13);
            const no_extent = min_s == 0x1fff and max_s == 0x1fff and min_t == 0x1fff and max_t == 0x1fff;
            if (!no_extent and (min_s >= max_s or min_t >= max_t)) return null;
            return .{
                @intCast(in.get(64, 16) >> 8),
                @intCast(in.get(80, 16) >> 8),
                @intCast(in.get(96, 16) >> 8),
                @intCast(in.get(112, 16) >> 8),
            };
        }
        if (in.get(0, 4) == 0) return null; // reserved
        wt_range = in.get(1, 3) | in.get(4, 1);
        const a = in.get(5, 2);
        switch (in.get(7, 2)) {
            0 => {
                wt_w = 12;
                wt_h = a + 2;
            },
            1 => {
                wt_w = a + 2;
                wt_h = 12;
            },
            3 => {
                if (in.get(5, 1) == 0) {
                    wt_w = 6;
                    wt_h = 10;
                } else {
                    wt_w = 10;
                    wt_h = 6;
                }
            },
            else => {
                wt_w = a + 6;
                wt_h = in.get(9, 2) + 6;
                dual_plane = false;
                hp = false;
            },
        }
    }

    // What the weight range means, which the mode gives as an index rather than a count.
    var wq: Quant = .{ .max = 0, .trits = 0, .quints = 0, .bits = 0 };
    if (!hp) {
        wq = switch (wt_range) {
            2 => .{ .max = 1, .trits = 0, .quints = 0, .bits = 1 },
            3 => .{ .max = 2, .trits = 1, .quints = 0, .bits = 0 },
            4 => .{ .max = 3, .trits = 0, .quints = 0, .bits = 2 },
            5 => .{ .max = 4, .trits = 0, .quints = 1, .bits = 0 },
            6 => .{ .max = 5, .trits = 1, .quints = 0, .bits = 1 },
            7 => .{ .max = 7, .trits = 0, .quints = 0, .bits = 3 },
            else => return null,
        };
    } else {
        wq = switch (wt_range) {
            2 => .{ .max = 9, .trits = 0, .quints = 1, .bits = 1 },
            3 => .{ .max = 11, .trits = 1, .quints = 0, .bits = 2 },
            4 => .{ .max = 15, .trits = 0, .quints = 0, .bits = 4 },
            5 => .{ .max = 19, .trits = 0, .quints = 1, .bits = 2 },
            6 => .{ .max = 23, .trits = 1, .quints = 0, .bits = 3 },
            7 => .{ .max = 31, .trits = 0, .quints = 0, .bits = 5 },
            else => return null,
        };
    }

    var num_weights = wt_w * wt_h;
    if (dual_plane) num_weights *= 2;
    const weight_bits =
        (num_weights * 8 * wq.trits + 4) / 5 +
        (num_weights * 7 * wq.quints + 2) / 3 +
        num_weights * wq.bits;

    // A grid finer than the block it sits on is illegal: there would be weights no pixel reads.
    if (wt_w > size.width or wt_h > size.height) return null;
    if (num_weights > 64) return null;
    if (weight_bits < 24 or weight_bits > 96) return null;

    const num_parts = in.get(11, 2) + 1;
    if (dual_plane and num_parts > 3) return null;

    // Which endpoint mode each piece uses. One mode for the lot is the common case and sits in
    // four bits; pieces with different modes need a base class and a per-piece offset, and the
    // offsets are split between the configuration bits at the bottom and a field just under the
    // weights, because by then there is nowhere else to put them.
    var cems: [4]u32 = .{ 0, 0, 0, 0 };
    var cem_base_class: u32 = 0;
    var is_multi_cem = false;
    var extra_cem_bits: u32 = 0;
    var num_extra_cem_bits: u32 = 0;
    var partition_index: u32 = 0;
    var ce_data_offset: u32 = 17;

    if (num_parts > 1) {
        partition_index = in.get(13, 10);
        const cem = in.get(23, 6);
        if ((cem & 0x3) == 0) {
            const single = cem >> 2;
            cem_base_class = single >> 2;
            for (0..num_parts) |i| cems[i] = single;
        } else {
            cem_base_class = (cem & 0x3) - 1;
            is_multi_cem = true;
            const offset = 128 - weight_bits;
            if (offset < 8) return null;
            switch (num_parts) {
                2 => {
                    const c0 = in.get(25, 1);
                    const c1 = in.get(26, 1);
                    extra_cem_bits = c0 + c1;
                    num_extra_cem_bits = 2;
                    cems[0] = ((cem_base_class + c0) << 2) | in.get(27, 2);
                    cems[1] = ((cem_base_class + c1) << 2) | in.get(offset - 2, 2);
                },
                3 => {
                    const c0 = in.get(25, 1);
                    const c1 = in.get(26, 1);
                    const c2 = in.get(27, 1);
                    extra_cem_bits = c0 + c1 + c2;
                    num_extra_cem_bits = 5;
                    const m0 = in.get(28, 1) | (in.get(128 - weight_bits - 5, 1) << 1);
                    cems[0] = ((cem_base_class + c0) << 2) | m0;
                    cems[1] = ((cem_base_class + c1) << 2) | in.get(offset - 4, 2);
                    cems[2] = ((cem_base_class + c2) << 2) | in.get(offset - 2, 2);
                },
                else => {
                    const c0 = in.get(25, 1);
                    const c1 = in.get(26, 1);
                    const c2 = in.get(27, 1);
                    const c3 = in.get(28, 1);
                    extra_cem_bits = c0 + c1 + c2 + c3;
                    num_extra_cem_bits = 8;
                    cems[0] = ((cem_base_class + c0) << 2) | in.get(offset - 8, 2);
                    cems[1] = ((cem_base_class + c1) << 2) | in.get(offset - 6, 2);
                    cems[2] = ((cem_base_class + c2) << 2) | in.get(offset - 4, 2);
                    cems[3] = ((cem_base_class + c3) << 2) | in.get(offset - 2, 2);
                },
            }
        }
        ce_data_offset = 29;
    } else {
        const cem = in.get(13, 4);
        cem_base_class = cem >> 2;
        cems[0] = cem;
    }

    const num_cem_values = ((cem_base_class + 1) * num_parts + extra_cem_bits) * 2;
    if (num_cem_values > 18) return null;

    // How many bits the colours have to themselves, and so how finely they were quantised: the
    // largest range that fits, which is how the encoder chose it.
    var config_bits: u32 = if (num_parts > 1) (if (is_multi_cem) 25 + 3 * num_parts else 29) else 17;
    if (dual_plane) config_bits += 2;
    if (config_bits + weight_bits > 128) return null;
    const remaining_bits = 128 - config_bits - weight_bits;
    if (remaining_bits < (13 * num_cem_values + 4) / 5) return null;

    var cq: Quant = undefined;
    var ce_bit_count: u32 = 0;
    {
        var i: usize = cem_ranges.len;
        var found = false;
        while (i > 0) {
            i -= 1;
            const r = cem_ranges[i];
            const bits =
                (num_cem_values * 8 * r.trits + 4) / 5 +
                (num_cem_values * 7 * r.quints + 2) / 3 +
                num_cem_values * r.bits;
            if (bits <= remaining_bits) {
                cq = r;
                ce_bit_count = bits;
                found = true;
                break;
            }
        }
        if (!found) return null;
    }

    // The colours, read out of their packed groups and spread back over 0..255.
    var ce_quant: [18]u8 = @splat(0);
    if (cq.trits != 0) {
        var offset = ce_data_offset;
        var left = ce_bit_count;
        var i: usize = 0;
        while (i < num_cem_values) : (i += 5) {
            const step = 8 + cq.bits * 5;
            const to_read = @min(left, step);
            var group: [5]u8 = @splat(0);
            unpackTritBlock(cq.bits, in.get64(offset, to_read), &group);
            for (0..5) |k| if (i + k < num_cem_values) {
                ce_quant[i + k] = group[k];
            };
            offset += step;
            left -|= step;
        }
    } else if (cq.quints != 0) {
        var offset = ce_data_offset;
        var left = ce_bit_count;
        var i: usize = 0;
        while (i < num_cem_values) : (i += 3) {
            const step = 7 + cq.bits * 3;
            const to_read = @min(left, step);
            var group: [3]u8 = @splat(0);
            unpackQuintBlock(cq.bits, in.get(offset, to_read), &group);
            for (0..3) |k| if (i + k < num_cem_values) {
                ce_quant[i + k] = group[k];
            };
            offset += step;
            left -|= step;
        }
    } else {
        var offset = ce_data_offset;
        for (0..num_cem_values) |i| {
            ce_quant[i] = @intCast(in.get(offset, cq.bits));
            offset += cq.bits;
        }
    }

    var ce: [18]u8 = @splat(0);
    for (0..num_cem_values) |i| {
        const v: u16 = ce_quant[i];
        if (cq.trits != 0 or cq.quints != 0) {
            const a: u16 = if ((v & 1) != 0) 0x1ff else 0;
            var b: u16 = 0;
            var c: u16 = 0;
            var d: u16 = 0;
            if (cq.trits != 0) {
                switch (cq.bits) {
                    1 => {
                        b = 0;
                        c = 204;
                        d = v >> 1;
                    },
                    2 => {
                        b = if ((v & 2) != 0) 0x116 else 0;
                        c = 93;
                        d = v >> 2;
                    },
                    3 => {
                        const t = (v >> 1) & 0x3;
                        b = t | (t << 2) | (t << 7);
                        c = 44;
                        d = v >> 3;
                    },
                    4 => {
                        const t = (v >> 1) & 0x7;
                        b = t | (t << 6);
                        c = 22;
                        d = v >> 4;
                    },
                    5 => {
                        const t = (v >> 1) & 0xf;
                        b = (t >> 2) | (t << 5);
                        c = 11;
                        d = v >> 5;
                    },
                    6 => {
                        b = ((v & 0x3e) << 3) | ((v >> 5) & 1);
                        c = 5;
                        d = v >> 6;
                    },
                    else => return null,
                }
            } else {
                switch (cq.bits) {
                    1 => {
                        b = 0;
                        c = 113;
                        d = v >> 1;
                    },
                    2 => {
                        b = if ((v & 2) != 0) 0x10c else 0;
                        c = 54;
                        d = v >> 2;
                    },
                    3 => {
                        const t = (v >> 1) & 0x3;
                        b = (t >> 1) | (t << 1) | (t << 7);
                        c = 26;
                        d = v >> 3;
                    },
                    4 => {
                        const t = (v >> 1) & 0x7;
                        b = (t >> 1) | (t << 6);
                        c = 13;
                        d = v >> 4;
                    },
                    5 => {
                        const t = (v >> 1) & 0xf;
                        b = (t >> 4) | (t << 5);
                        c = 6;
                        d = v >> 5;
                    },
                    else => return null,
                }
            }
            var tt: u16 = d *% c +% b;
            tt ^= a;
            tt = (a & 0x80) | (tt >> 2);
            ce[i] = @truncate(tt);
        } else {
            // A plain binary value is spread over the whole range by repeating its own bits,
            // which puts nought at nought and the maximum at 255 without a divide.
            ce[i] = switch (cq.bits) {
                1 => if (v != 0) 0xff else 0,
                2 => @truncate((v << 6) | (v << 4) | (v << 2) | v),
                3 => @truncate((v << 5) | (v << 2) | (v >> 1)),
                4 => @truncate((v << 4) | v),
                5 => @truncate((v << 3) | (v >> 2)),
                6 => @truncate((v << 2) | (v >> 4)),
                7 => @truncate((v << 1) | (v >> 6)),
                8 => @truncate(v),
                else => return null,
            };
        }
    }

    // What the pairs of values mean, which is what the endpoint mode says. The modes left out
    // here are the HDR ones.
    var eps: [4]Endpoints = @splat(.{ .e0 = .{ 0, 0, 0, 0 }, .e1 = .{ 0, 0, 0, 0 } });
    {
        var idx: usize = 0;
        for (0..num_parts) |part| {
            // A mode wanting more values than the block had room for is malformed.
            if (idx + ((cems[part] >> 2) + 1) * 2 > num_cem_values) return null;
            var v: [8]i32 = @splat(0);
            for (0..8) |k| v[k] = if (idx + k < ce.len) ce[idx + k] else 0;
            idx += ((cems[part] >> 2) + 1) * 2;

            var e0: [4]u8 = undefined;
            var e1: [4]u8 = undefined;
            switch (cems[part]) {
                0 => {
                    e0 = .{ @intCast(v[0]), @intCast(v[0]), @intCast(v[0]), 0xff };
                    e1 = .{ @intCast(v[1]), @intCast(v[1]), @intCast(v[1]), 0xff };
                },
                1 => {
                    const l0 = (v[0] >> 2) | (v[1] & 0xc0);
                    var l1 = l0 + (v[1] & 0x3f);
                    if (l1 > 0xff) l1 = 0xff;
                    e0 = .{ @intCast(l0), @intCast(l0), @intCast(l0), 0xff };
                    e1 = .{ @intCast(l1), @intCast(l1), @intCast(l1), 0xff };
                },
                4 => {
                    e0 = .{ @intCast(v[0]), @intCast(v[0]), @intCast(v[0]), @intCast(v[2]) };
                    e1 = .{ @intCast(v[1]), @intCast(v[1]), @intCast(v[1]), @intCast(v[3]) };
                },
                5 => {
                    bitTransferSigned(&v[1], &v[0]);
                    bitTransferSigned(&v[3], &v[2]);
                    e0 = clamped(v[0], v[0], v[0], v[2]);
                    e1 = clamped(v[0] + v[1], v[0] + v[1], v[0] + v[1], v[2] + v[3]);
                },
                6 => {
                    e0 = .{
                        @intCast(@divTrunc(v[0] * v[3], 256)),
                        @intCast(@divTrunc(v[1] * v[3], 256)),
                        @intCast(@divTrunc(v[2] * v[3], 256)),
                        0xff,
                    };
                    e1 = .{ @intCast(v[0]), @intCast(v[1]), @intCast(v[2]), 0xff };
                },
                8 => {
                    if (v[1] + v[3] + v[5] >= v[0] + v[2] + v[4]) {
                        e0 = .{ @intCast(v[0]), @intCast(v[2]), @intCast(v[4]), 0xff };
                        e1 = .{ @intCast(v[1]), @intCast(v[3]), @intCast(v[5]), 0xff };
                    } else {
                        e0 = blueContract(v[1], v[3], v[5], 0xff);
                        e1 = blueContract(v[0], v[2], v[4], 0xff);
                    }
                },
                9 => {
                    bitTransferSigned(&v[1], &v[0]);
                    bitTransferSigned(&v[3], &v[2]);
                    bitTransferSigned(&v[5], &v[4]);
                    if (v[1] + v[3] + v[5] >= 0) {
                        e0 = .{ @intCast(v[0]), @intCast(v[2]), @intCast(v[4]), 0xff };
                        e1 = clamped(v[0] + v[1], v[2] + v[3], v[4] + v[5], 0xff);
                    } else {
                        e0 = blueContractClamped(v[0] + v[1], v[2] + v[3], v[4] + v[5], 0xff);
                        e1 = blueContract(v[0], v[2], v[4], 0xff);
                    }
                },
                10 => {
                    e0 = .{
                        @intCast(@divTrunc(v[0] * v[3], 256)),
                        @intCast(@divTrunc(v[1] * v[3], 256)),
                        @intCast(@divTrunc(v[2] * v[3], 256)),
                        @intCast(v[4]),
                    };
                    e1 = .{ @intCast(v[0]), @intCast(v[1]), @intCast(v[2]), @intCast(v[5]) };
                },
                12 => {
                    if (v[1] + v[3] + v[5] >= v[0] + v[2] + v[4]) {
                        e0 = .{ @intCast(v[0]), @intCast(v[2]), @intCast(v[4]), @intCast(v[6]) };
                        e1 = .{ @intCast(v[1]), @intCast(v[3]), @intCast(v[5]), @intCast(v[7]) };
                    } else {
                        e0 = blueContract(v[1], v[3], v[5], v[7]);
                        e1 = blueContract(v[0], v[2], v[4], v[6]);
                    }
                },
                13 => {
                    bitTransferSigned(&v[1], &v[0]);
                    bitTransferSigned(&v[3], &v[2]);
                    bitTransferSigned(&v[5], &v[4]);
                    bitTransferSigned(&v[7], &v[6]);
                    if (v[1] + v[3] + v[5] >= 0) {
                        e0 = .{ @intCast(v[0]), @intCast(v[2]), @intCast(v[4]), @intCast(v[6]) };
                        e1 = clamped(v[0] + v[1], v[2] + v[3], v[4] + v[5], v[6] + v[7]);
                    } else {
                        e0 = blueContractClamped(v[0] + v[1], v[2] + v[3], v[4] + v[5], v[6] + v[7]);
                        e1 = blueContract(v[0], v[2], v[4], v[6]);
                    }
                },
                // 2, 3, 7, 11, 14 and 15 are the HDR modes, which a VideoCore VI does not read.
                else => return null,
            }
            eps[part] = .{ .e0 = e0, .e1 = e1 };
        }
    }

    const ccs: u32 = if (dual_plane) blk: {
        const off = 128 - weight_bits - num_extra_cem_bits - 2;
        break :blk in.get(off, 2);
    } else 0;

    // The weights, read down from the top of the block. One past the end of each row and column
    // is read by the blend below, where it is multiplied by nothing; those stay nought.
    var wq_vals: [64]u8 = @splat(0);
    if (wq.trits != 0) {
        var offset: u32 = 128;
        var left = weight_bits;
        var i: usize = 0;
        while (i < num_weights) : (i += 5) {
            const step = 8 + wq.bits * 5;
            const to_read = @min(left, step);
            var group: [5]u8 = @splat(0);
            unpackTritBlock(wq.bits, in.getRev(offset, to_read), &group);
            for (0..5) |k| if (i + k < num_weights) {
                wq_vals[i + k] = group[k];
            };
            offset -|= step;
            left -|= step;
        }
    } else if (wq.quints != 0) {
        var offset: u32 = 128;
        var left = weight_bits;
        var i: usize = 0;
        while (i < num_weights) : (i += 3) {
            const step = 7 + wq.bits * 3;
            const to_read = @min(left, step);
            var group: [3]u8 = @splat(0);
            unpackQuintBlock(wq.bits, in.getRev(offset, to_read), &group);
            for (0..3) |k| if (i + k < num_weights) {
                wq_vals[i + k] = group[k];
            };
            offset -|= step;
            left -|= step;
        }
    } else {
        var offset: u32 = 128;
        for (0..num_weights) |i| {
            wq_vals[i] = @intCast(in.getRev(offset, wq.bits));
            offset -|= wq.bits;
        }
    }

    // Weights run 0..64, not 0..63: the midpoint has to be exactly half, so that a weight of a
    // half gives the mean of the two endpoints and not a value one step off it. That is what the
    // step over 32 below is for.
    var weights: [320]u8 = @splat(0);
    for (0..num_weights) |i| {
        const v: u8 = wq_vals[i];
        var w: u16 = 0;
        if (wq.trits != 0 and wq.bits == 0) {
            w = @as(u16, v) * 32;
        } else if (wq.quints != 0 and wq.bits == 0) {
            w = @as(u16, v) * 16;
        } else if (wq.trits != 0 or wq.quints != 0) {
            const a: u16 = if ((v & 1) != 0) 0x7f else 0;
            var b: u16 = 0;
            var c: u16 = 0;
            var d: u16 = 0;
            if (wq.trits != 0) {
                switch (wq.bits) {
                    1 => {
                        b = 0;
                        c = 50;
                        d = v >> 1;
                    },
                    2 => {
                        b = if ((v & 2) != 0) 0x45 else 0;
                        c = 23;
                        d = v >> 2;
                    },
                    3 => {
                        b = ((v & 0x6) >> 1) | (@as(u16, v & 0x6) << 4);
                        c = 11;
                        d = v >> 3;
                    },
                    else => return null,
                }
            } else {
                switch (wq.bits) {
                    1 => {
                        b = 0;
                        c = 28;
                        d = v >> 1;
                    },
                    2 => {
                        b = if ((v & 2) != 0) 0x42 else 0;
                        c = 13;
                        d = v >> 2;
                    },
                    else => return null,
                }
            }
            var t: u16 = d *% c +% b;
            t ^= a;
            t = (a & 0x20) | (t >> 2);
            if (t > 32) t += 1;
            w = t;
        } else {
            w = switch (wq.bits) {
                1 => if (v != 0) 0x3f else 0,
                2 => @as(u16, v) | (@as(u16, v) << 2) | (@as(u16, v) << 4),
                3 => @as(u16, v) | (@as(u16, v) << 3),
                4 => (@as(u16, v) >> 2) | (@as(u16, v) << 2),
                5 => (@as(u16, v) >> 4) | (@as(u16, v) << 1),
                else => return null,
            };
            w &= 0x3f;
            if (w > 32) w += 1;
        }
        weights[i] = @truncate(w);
    }

    // Where this pixel sits on the weight grid, in the fixed point the chip uses. The constants
    // are the specification's: a step of 1024 across the block, scaled to the grid and rounded to
    // sixteenths, so that the four grid points around a pixel are weighted by exact fractions.
    const ds: u32 = if (size.width <= 1) 0 else (1024 + size.width / 2) / (size.width - 1);
    const dt: u32 = if (size.height <= 1) 0 else (1024 + size.height / 2) / (size.height - 1);
    const gs = (ds * px * (wt_w - 1) + 32) >> 6;
    const gt = (dt * py * (wt_h - 1) + 32) >> 6;
    const js = gs >> 4;
    const fs = gs & 0xf;
    const jt = gt >> 4;
    const ft = gt & 0xf;

    const w11: i32 = @intCast((fs * ft + 8) >> 4);
    const w10: i32 = @as(i32, @intCast(ft)) - w11;
    const w01: i32 = @as(i32, @intCast(fs)) - w11;
    const w00: i32 = 16 - @as(i32, @intCast(fs)) - @as(i32, @intCast(ft)) + w11;

    const v0 = js + jt * wt_w;
    var wsel: [4]u32 = undefined;
    if (dual_plane) {
        const p00: i32 = weights[v0 * 2];
        const p01: i32 = weights[(v0 + 1) * 2];
        const p10: i32 = weights[(v0 + wt_w) * 2];
        const p11: i32 = weights[(v0 + wt_w + 1) * 2];
        const plane0: u32 = @intCast((p00 * w00 + p01 * w01 + p10 * w10 + p11 * w11 + 8) >> 4);
        const q00: i32 = weights[v0 * 2 + 1];
        const q01: i32 = weights[(v0 + 1) * 2 + 1];
        const q10: i32 = weights[(v0 + wt_w) * 2 + 1];
        const q11: i32 = weights[(v0 + wt_w + 1) * 2 + 1];
        const plane1: u32 = @intCast((q00 * w00 + q01 * w01 + q10 * w10 + q11 * w11 + 8) >> 4);
        wsel = .{ plane0, plane0, plane0, plane0 };
        // The second plane drives one channel only, named by the colour component selector: a
        // block whose alpha moves differently from its colour is the case this exists for.
        wsel[ccs] = plane1;
    } else {
        const p00: i32 = weights[v0];
        const p01: i32 = weights[v0 + 1];
        const p10: i32 = weights[v0 + wt_w];
        const p11: i32 = weights[v0 + wt_w + 1];
        const w0: u32 = @intCast((p00 * w00 + p01 * w01 + p10 * w10 + p11 * w11 + 8) >> 4);
        wsel = .{ w0, w0, w0, w0 };
    }

    const small_block = size.width * size.height < 31;
    const part: u32 = if (num_parts > 1)
        selectPartition(partition_index, px, py, num_parts, small_block)
    else
        0;
    if (part >= num_parts) return null;

    // The endpoints are interpolated at sixteen bits and only then narrowed, which is why each
    // eight-bit endpoint is first doubled into its own high and low halves: a colour of 255 has
    // to come back as 255 and not 254.
    const e0 = eps[part].e0;
    const e1 = eps[part].e1;
    var out: [4]u8 = undefined;
    for (0..4) |ch| {
        const c0: u32 = (@as(u32, e0[ch]) << 8) | e0[ch];
        const c1: u32 = (@as(u32, e1[ch]) << 8) | e1[ch];
        const w = wsel[ch];
        const c = (c0 * (64 - w) + c1 * w + 32) >> 6;
        out[ch] = @intCast(c >> 8);
    }
    return out;
}
test "an ASTC block decodes as the reference decoder decodes it" {
    // The weight-grid blend and the partition hash are not things that can be checked by
    // reasoning about them: either they match the hardware bit for bit or they do not. These
    // blocks, and the pixels they decode to, come from Mesa's own ASTC decoder. There is one for
    // every combination of the fourteen block shapes a V3D 4.2 names, one to four pieces, and a
    // second weight plane or not, plus the void extents; the set was cut down from a sweep of
    // 2907 random blocks that this agreed with the reference on to the last bit.
    //
    // A block Mesa paints its error colour for is not among them. Those are the HDR endpoint
    // modes, which this refuses outright rather than inventing a colour for, so there is nothing
    // to compare: Mesa blends the magenta in and carries on.
    const Vector = struct { w: u32, h: u32, block: *const [32]u8, want: []const u8 };
    const vectors = [_]Vector{
        .{ .w = 4, .h = 4, .block = "538206e97feb65959635ec7f757263fe", .want = "6a6a6aaba0a0a09ba9a9a999737373a9e8e8e8868e8e8ea1808080a56a6a6aab8e8e8ea1f5f5f582c8c8c88fa0a0a09b9292929f9b9b9b9d808080a59b9b9b9d" },
        .{ .w = 4, .h = 4, .block = "8dc7b243d959b075bbfc550713a70f20", .want = "4c1b53ff304334ff495550ff9e55acff572e5fff495550ff4f6456ff796084ff684371ff6b6d75ff66796eff496a50ff74557eff858090ff6b8a75ff257528ff" },
        .{ .w = 4, .h = 4, .block = "112a81cc2c67132381a8c03f41910f2c", .want = "1d1d1dff434343ff9b9b9b0978787818262626ff4d4d4d2c8989891182828214303030ff666666217474741a9191910d5151512a78787818626262229b9b9b09" },
        .{ .w = 4, .h = 4, .block = "cd6d40774babc551fc4d9f7fb5e013bb", .want = "4c83ea6c4c83ea83a9b3d954a9b3d9674c83ea8e33589e7728457c7723252d4c28457c6c4170c8834c83ea8ea9b3d94c4c83ea6c33589e6c28457c6c28457c6c" },
        .{ .w = 4, .h = 4, .block = "9f13ee50b4e354f0b75f5b4074b977c7", .want = "c5c5c5ffe1e1e1fff1f1f1fff6f6f6ffd5d5d5ffe2e2e2ffeaeaeafff4f4f4ffe6e6e6ffdbdbdbffe0e0e0fff1f1f1fff6f6f6ffdcdcdcffdadadaffeeeeeeff" },
        .{ .w = 4, .h = 4, .block = "df354f8020d0cfd26a96cd08599c2593", .want = "3a3a3aff2d2d2dff2a2a2affcdcdcdff090909ff242424ffcdcdcdff313131ff3a3a3aff262626ffbababaff3a3a3aff3a3a3affafafafff1c1c1cff313131ff" },
        .{ .w = 4, .h = 4, .block = "cfbb204224f92dee11dda024b6d9a51d", .want = "4e4e4eff4e4e4eff4f4f4fff4f4f4fff4e4e4eff4f4f4fff4f4f4fff4f4f4fff4e4e4eff4e4e4eff4e4e4eff4f4f4fff4f4f4fff4e4e4eff4e4e4eff4e4e4eff" },
        .{ .w = 4, .h = 4, .block = "fc21fe04e06574a69e8e755f7a06a849", .want = "8e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f06498e5f0649" },
        .{ .w = 5, .h = 4, .block = "1182509e5f61b6ae0f9b9ae80faa5db6", .want = "c2c2c23a7171717764646481797979719393935eb8b8b84289898965838383698b8b8b6376767673adadad4aa0a0a054a8a8a84e9898985a5252528fa3a3a352bababa40cacaca34a8a8a84e353535a5" },
        .{ .w = 5, .h = 4, .block = "43848c75b8ec97091eb8e0ee23e1da31", .want = "5252525d3b3b3b51636363348b8b8b1f7373732b5252520c97979724a0a0a0348b8b8b307373730caeaeae2b525252457171712d909090203434345d5252520c9797973d818181346363632b9292925d" },
        .{ .w = 5, .h = 4, .block = "a3ca3f43c9da06914c212f087ae7e99c", .want = "50a65eff4cb266ff5d7d43ff69592bff6d4d23ff569351ff569351ff1b1b1b8b0c0c0c933c3c3c7b588e4eff656834ff090909941919198c3939397c569351ff7b2508ff0c0c0c93569351ff723f19ff" },
        .{ .w = 5, .h = 4, .block = "5d4d323140f22093a25efa726c6db862", .want = "14f5d2ff11dcbcff0fc3a7ff0da991ff0b907bff005704ff005704ff005704ff005704ff005704ff019207ff019207ff019207ff019207ff019207ff007405ff007405ff007405ff007405ff007405ff" },
        .{ .w = 5, .h = 4, .block = "32d01d4cd5c499026805226e226381f7", .want = "90c203ff90c203ffa7e104ffbafa04ffafeb04ff48420cff48420cff4e480dff554f0eff56510fff46410cff4b460dff4c470dff504a0dff58520fff46410cff56510fff514b0eff90c203ffbeff05ff" },
        .{ .w = 5, .h = 4, .block = "1f351ce01ca38eac0202c92087d745ef", .want = "646466ff666669ff69696cff6b6b6fff9090caff686865ff696968ff6b6b69ff6d6d6cff6f6f6eff6c6c65ff6d6d65ff6d6d66ff6f6f68ff6f6f68ff707064ff707064ff707064ff707064ff707064ff" },
        .{ .w = 5, .h = 4, .block = "fc39cc14bb5fa2f584615d33a6ae4bfc", .want = "6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc6133aefc" },
        .{ .w = 5, .h = 5, .block = "e220313d6d606fcdc922c7d0be0e50cb", .want = "dbb3ceffcc9bdbffd1a3d7ffdbb3ceffd6abd3ffd6abd3ffcc9bdbffcc9bdbffcc9bdbffcc9bdbffdbb3ceffd1a3d7ffd1a3d7ffdbb3ceffdbb3ceffd1a3d7ffdbb3ceffd6abd3ffcc9bdbffcc9bdbffdbb3ceffcc9bdbffd6abd3ffdbb3ceffcc9bdbff" },
        .{ .w = 5, .h = 5, .block = "0e072d2c8ee0e86498c1b672e6782f2d", .want = "2c5a43ff2c5a43ff2c5b43ff2c5c43ff2c5d43ff32584fff31594dff30594bff2f5a48ff2e5b46ff38565aff365656ff345752ff32584eff30594aff3d5464ff3a555eff375659ff345653ff31574dff435270ff3f5368ff3b5460ff375558ff335650ff" },
        .{ .w = 5, .h = 5, .block = "edebb346d9429b7802cd30e6aa10dc23", .want = "aaaaaa29aaaaaa29646464e8797979ce8c8c8cb7a0a0a02e606060ed515151ff646464e8777777d0515151ff737373d5969696ab797979ce5a5a5af4838383c3969696aba9a9a993969696ab838383c3515151ff515151ff515151ff646464e895959533" },
        .{ .w = 5, .h = 5, .block = "d16c56e298efc5fb9ed29080fb52172f", .want = "717171ff8f8f8fffadadadffadadadff8f8f8fff9e9e9eff787878ff808080ff979797ffa6a6a6ff9e9e9eff717171ff717171ff9e9e9eff8f8f8fff979797ff808080ff717171ffadadadff717171ffadadadffadadadff717171ffadadadff717171ff" },
        .{ .w = 5, .h = 5, .block = "3250456a744d81a109c08f30766da767", .want = "80808010808080108181811c818181268181812272727296232323752424247524242475242424757171719424242475242424752424247524242475808080198080801b2424247524242475242424758181811c8181811c818181222525257524242475" },
        .{ .w = 5, .h = 5, .block = "ae350228baa98eed2f7d6d7ee5e69c10", .want = "4a4a4a674a4a4a9d393939ef6969699d8484846aa5a5a59d8080808a777777dba5a5a5a080808077ffffffd67373738fb5b5b5c9e3e3e3a07b7b7b84ffffffbaabababc9e3e3e384d2d2d2777b7b7b6a73737384a2a2a2b5c4c4c467c4c4c44b7b7b7b52" },
        .{ .w = 5, .h = 5, .block = "c3d81e0249e902f9c7ce0d2ad75cbacc", .want = "bababaffa4a4a4ff393939ffafafafffafafafff363636ff303030ffb4b4b4ffbebebeff525252ff9a9a9affa5a5a5ffafafafff525252ff3f3f3fff909090ffadadadffacacacffaaaaaaff949494ff898989ffa4a4a4ffb7b7b7ffb7b7b7ff9b9b9bff" },
        .{ .w = 6, .h = 5, .block = "922028af424bfbd31ea6e85f3b89d363", .want = "707070ff676767ff737373ff7c7c7cff7c7c7cff7c7c7cff737373ff6b6b6bff707070ff797979ff7c7c7cff7c7c7cff767676ff6f6f6fff6f6f6fff757575ff7c7c7cff7c7c7cff797979ff737373ff6c6c6cff727272ff7c7c7cff7c7c7cff7c7c7cff777777ff6b6b6bff6e6e6eff7c7c7cff7c7c7cff" },
        .{ .w = 6, .h = 5, .block = "4d2706bb81d553526547002175bfc97c", .want = "e4e4e4ffe5e5e5ffe7e7e7ffe9e9e9ffebebebffedededffe9e9e9ffeaeaeaffecececffeeeeeefff0f0f0fff2f2f2ffeeeeeeffefefeffff2f2f2fff4f4f4fff7f7f7fff9f9f9ffedededffeeeeeefff1f1f1fff3f3f3fff6f6f6fff8f8f8ffe0e0e0ffe2e2e2ffe3e3e3ffe4e4e4ffe5e5e5ffe7e7e7ff" },
        .{ .w = 6, .h = 5, .block = "fea9ef76ee40adc40e30596c1a3d7789", .want = "acacaca3acacaca24c7829ffacacaca2acacaca4acacaca676bb41ff84d048ffababab9c8dde4dff6ead3cff53832dff76bb41ff69a63affacacaca05a8e31ff69a63aff76bb41ff0c1306ff416723ffababab9dababab9c6ead3cff53832dff0c1306ff416723ffababab9dababab9cababab9d76bb41ff" },
        .{ .w = 6, .h = 5, .block = "9d4f2e73ee6f01fc6a48ebe85a1cbda6", .want = "f74f17fff74f17fff74f17fff95017ff9bdcfd44ff5218ff8fccea3191ceed40e84a15ffef4c16fff95017ffff5218ffc94012ffd04213ffda4614ffe44915fff24d16ffff5218ff7cb0cb3781b7d34686bedb568cc7e45b95d4f4549cdeff4e9c310dffab360fffbc3c11ffce4213ff93d1f0599cdeff54" },
        .{ .w = 6, .h = 5, .block = "a1f27ee569ed3c5814642ddcbe6405f4", .want = "44162dff3b1327ff381225ff381225ff321021ff190810ff541b38ff2f0f1fff3c1428ff47172fff3f152aff2f0f1fff7e5212ffc9c9c9b67b5112ff7d5212ff6f6f6fb67b5112ff7c5112ff989898b67a5112ff7b5112ff575757b67c5112ff7a5112ff7c5112ff795112ff7a5112ff3f3f3fb67d5212ff" },
        .{ .w = 6, .h = 5, .block = "12b5abac4f98d493a4d64ff60dde4769", .want = "74a317ff6929d0ff742ee8ff34490aff74a312ff1f2b06ff6f9c16ff6a2ad3ff742ee8ff445f0cff6f9c11ff344907ff699414ff6c2ad6ff742ee8ff54760eff699410ff496708ff702cf7ff6d2bd9ff74a30eff648d10ff648d0fff5f8509ff6e2bf4ff6e2bdcff74a30eff74a312ff5f850eff74a30aff" },
        .{ .w = 6, .h = 5, .block = "6f39fe7657b4ecc13ea7bea39647e9f4", .want = "808080ff848484ff878787ff282828d4282828d3282828d2767676ff7a7a7aff7d7d7dff292929d6292929d6282828d5767676ff767676ff767676ff2a2a2ada2a2a2ada2a2a2ada6d6d6dff6b6b6bff6a6a6aff2b2b2bdd2c2c2cde2c2c2cde929292ff8e8e8eff8c8c8cff292929d5292929d6292929d7" },
        .{ .w = 6, .h = 5, .block = "fc49eb9abde485e04c414505af1fe6f8", .want = "41051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff841051ff8" },
        .{ .w = 6, .h = 6, .block = "c122fb21a3578f4de330e6b3f6655be0", .want = "3b9338ff2d862dff2d862dff308930ff358e33ff40983dff3e973bff328b31ff328b32ff368f35ff3a9238ff3e973bff40983dff358e33ff368f34ff399237ff3b9338ff3a9238ff40983dff358e33ff379035ff389136ff338c32ff2d862dff40983dff348d33ff389136ff399237ff328b31ff2e872eff40983dff328b32ff3a9238ff3c9439ff358e33ff358e33ff" },
        .{ .w = 6, .h = 6, .block = "2f07b8e1fac07c8b6b344a161c605366", .want = "b486b4ffb984b9ffbe83beffc581c5ffca7fcaffcf7dcfffc0a3c0ffbea1beffbc9fbcffb49cb4ffb299b2ffb097b0ffcdc5cdffc5c3c5ffb4c0b4ffa6baa6ff95b795ff8db48dffc5d1c5ffb9cbb9ffaac6aaff99c099ff88bc88ff7cb77cffa3c8a3ff9cc09cff95b995ff88af88ff81a881ff7a9f7aff86c186ff83b783ff81ad81ff7d9f7dff7a957aff788b78ff" },
        .{ .w = 6, .h = 6, .block = "52c96f809e480a14dd3d13a312e87730", .want = "a0a0a0ff656565ff525252ffa0a0a0ff8d8d8dff797979ff949494ff7e7e7eff838383ff6f6f6fff686868ff797979ff909090ff898989ff999999ff525252ff5d5d5dff727272ff9c9c9cff7d7d7dff808080ff525252ff828282ff595959ff919191ff797979ff727272ff616161ff8d8d8dff6f6f6fff797979ff797979ff656565ff797979ff8d8d8dffa0a0a0ff" },
        .{ .w = 6, .h = 6, .block = "4fafa5843e1b2e5dd2db75e12d0f62cc", .want = "b543b5ffbc45bcffc749c7ffd24dd2ffdc51dcffe354e3ff802f80ff8e348eff9c399cffaa3faaffb944b9ffc749c7ff676767ff6c6c6cff757575ff7e7e7eff858585ff8d8d8dff616161ff656565ff676767ff6a6a6aff6c6c6cff717171ff792c79ff792c79ff792c79ff752b75ff752b75ff752b75ffbc45bcffb543b5ffae40aeffa33ca3ff9c399cff953795ff" },
        .{ .w = 6, .h = 6, .block = "5e3027e1e79c0f7c9ac639a9d81c7738", .want = "ffff92ff7c7c7c77787878796f6f6f7e7474747b7f7f7f757a7a7a77787878797777777a7a7a7a787575757a6d6d6d7f7a7a7a777575757b7373737c79797978797979787676767a7171717c7474747b7676767a7676767a7676767a005391ff7676767a7070707d6e6e6e7f7171717d7070707d6c6c3eff7f7f7f757777777a7272727c7575757a7474747b919153ff" },
        .{ .w = 6, .h = 6, .block = "6f15422c1b26900314b7ded4f2eb2fd5", .want = "000062ff000057ff00004bff00003cff000032ff000026ff000032ff000035ff000041ff000048ff000053ff000057ff000032ff00003bff000044ff000050ff000059ff000062ff000048ff00004eff000054ff00005cff000062ff000069ff000057ff00005aff00005dff000062ff000065ff000069ff000026ff000029ff00002dff000032ff000036ff000039ff" },
        .{ .w = 6, .h = 6, .block = "4e5b501130ac405966572911b1c3216c", .want = "0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d0000006d" },
        .{ .w = 8, .h = 5, .block = "d2c0d610d48fddb50f726e7cba377969", .want = "6b08eaff6b08eaff6907e7ff6307d8ff6107d4ff6407dbff6807e3ff6b08eaff5d06ccff6007d2ff6207d6ff6007d1ff5e06cdff5c06c9ff5d06cbff5d06ccff5906c3ff6007d2ff6307daff5c06c9ff5d06cbff6107d4ff6007d3ff5f07d0ff5c06c9ff6207d6ff6507ddff5d06ccff5e06cfff6607e0ff6807e5ff6607e0ff6507ddff5b06c7ff5606bcff6307daff6907e6ff6607dfff6807e3ff6b08eaff" },
        .{ .w = 8, .h = 5, .block = "0784d5b9e731abf394cb43a6e1ff476a", .want = "4982c4a75db0e3d58b6db6928bc7f2eb8bb0e3d574dbffffb6dbffff74c7f2eb4e7cc1a162bbeadf917ec2a380b5e6da8ba4dbc97ac5f1e9b6c5f1e974c7f2eb5377bd9c69c7f2eb978fcdb475a4dbc98b9ad4bf80aee2d3b6aee2d374c7f2eb5872ba976ed1f9f59d9fd7c46993cfb88b8eccb38698d3bdb698d3bd74c7f2eb5d6db69274dbffffa2b0e3d55d82c4a78b82c4a78b82c4a7b682c4a774c7f2eb" },
        .{ .w = 8, .h = 5, .block = "b16851a767deeb8a854b16d162c3231f", .want = "26a25bff289e55ff299c51ff9a8f81ff939092ff939092ff9d8e7bffaa8d5dff26a25bff279f57ff9b8f7eff8e909cff909099ff9b8f7eff9d8e7bff9e8e77ff7b92c7ff8891a9ff909099ff8291b7ff8a91a6ffa48e6affa08e74ff939092ff7b92c7ff8191baff8891a9ff919095ff988f85ffa78d64ffa08e74ff939092ff7b92c7ff7b92c7ff8191baff9b8f7effaa8d5dffaa8d5dffa08e74ff939092ff" },
        .{ .w = 8, .h = 5, .block = "924c214a3eb2790eca7793e4a2fee379", .want = "73737399696969e6686869e47272739b7070729f6a6a70aa6d6d6fa473736f997070709e696969e4696969e57171739c6f6f71a169696eab6c6c6ea671716f9c6e6e6ea3696968e4696968e77171729d6e6e71a268686dad6a6a6da86f6f6e9f6b6b6ba7686868e2696968e77171719d6d6d70a467676bae69696baa6e6e6da3686868ac686868e0696968e97171719d6c6c70a566666ab068686aad6c6c6ca6" },
        .{ .w = 8, .h = 5, .block = "92b04669665a8d02b3afba890afe0483", .want = "628c46ff5b934cff59954fff678741ff7fa786ff779e7eff709577ff698b6fff668942ff638b45ff638b45ff6d823cff83ad8aff7ea685ff789f7fff739879ff69863fff6d813bff707f38ff727c36ff87b38fff83ae8bff80aa87ff7ca483ff6c833cff757933ff7a752eff7a752eff8bb893ff8ab692ff87b38fff86b18dff6f8039ff7d722bff866822ff7f6f29ff8fbd98ff8fbd98ff8fbd98ff8fbd98ff" },
        .{ .w = 8, .h = 5, .block = "8d17d3a1629531a409436fdc9a9a8c23", .want = "892029ff8d222bff91232dff952430ff952430ff91232dff8d222bff892029ff8c212aff90222dff93232eff952430ff962430ff92232eff8e222cff8b2129ff8f222cff91232eff93242fff962531ff962430ff92232eff8f222cff8c212aff92232eff93242fff942430ff962531ff962430ff93232eff90222dff8d212bff952430ff952430ff962531ff972531ff962430ff93232fff91232dff8e222bff" },
        .{ .w = 8, .h = 5, .block = "bd9b0648b46fe1390e1186d87d053c19", .want = "0808085b131313771c1c1c8e262626aa313131da5d5d5de61010106e0404044e1414147b13131377131313776f6f6feb757575ec1010106e2a2a2a881d1d1d882020209b161616802d2d2d88adadadfb121212880404044e06060655393939cc4949498844444488696969e911111173121212755d5d5db1686868a9737373a116161680191919881c1c1c8e7575759f808080978e8e8e8c9b9b9b82aaaaaa77" },
        .{ .w = 8, .h = 6, .block = "ce03f5565f8a10d567bc80157d22d31d", .want = "953bbeff983cc4ff9a3dc9ff9d3fcfff9e3fd0ff9e3fd0ff9e3fd0ff9e3fd0ff9d3fcfff993dc7ff953bbeff9139b6ff8f38b3ff8f38b3ff8f38b3ff8f38b3ffa341dbff9c3eccff963bc1ff8f38b2ff8c37abff8b36aaff8a36a8ff8936a7ffa743e3ffa341daff9f3fd2ff9b3ecaff993cc6ff963bc1ff953bbeff933ab9ffa341dbff9d3fcfff993dc7ff943abcff9139b6ff8f38b2ff8d37aeff8b36aaff9b3ecaff9239b8ff8a36a8ff813296ff7d308eff7c2f8bff7b2f8aff7a2f88ff" },
        .{ .w = 8, .h = 6, .block = "9f2734b6688519e7cb3945beff6172a5", .want = "4a4a58ff4e4e56ff515154ff555551ff575752ff585858ff5a5a5cff5b5b61ff4d4d57ff4f4f55ff505052ff525250ff555551ff565655ff575758ff58585dff505056ff505054ff515152ff51514fff52524fff535352ff545455ff555559ff545455ff525252ff505050ff4d4d4dff4e4e4dff4f4f50ff505051ff525254ff575754ff535351ff50504fff4d4d4cff4b4b4bff4c4c4dff4d4d4eff4f4f50ff5a5a52ff545450ff50504eff4a4a4bff48484aff49494bff4a4a4bff4c4c4cff" },
        .{ .w = 8, .h = 6, .block = "c2684777038661da5ed48199b0d8ebf8", .want = "de0b5863de0b5863ce0a516f7f0532ac2c3521510f120b2b6c042abbde0b5863880636a5880636a5880636a5a20740917f9760bd758a57afa808428cb5084783550321cc4c031dd3590322ca9f073e94a5c37ceeb2d386ffb8084980820633aa550321cc390216e229010fee550321cc728755aca5c37cee8f0638a02c0111ec3c0217e02f0112e9360115e55c0324c764774b9b859d64c4850634a746021bd8130007ff390216e25f0425c5850634a7677b4d9e4755357475052eb49b073d96" },
        .{ .w = 8, .h = 6, .block = "918ccb8aace99015b749e60b512103ce", .want = "83b8b8ffa17c7cffb84d4dffb84d4dffb86e6effb8ababffa18989ff834d4dff83b8b8ffa18989ffb86161ffab5a5affab6e6effb89797ffa18383ff836161ff83b8b8ffa19090ffb27272ff9d6868ff9d6e6effb28d8dffa18989ff837575ff83b8b8ffa1a4a4ffb28d8dff897878ff897272ffb27272ffa17c7cff839090ff83b8b8ffa1ababffab9d9dff7c8686ff7c7272ffab6868ffa18383ff83a4a4ff83b8b8ffa1b8b8ffabb2b2ff6e9393ff6e7272ffab5454ffa17c7cff83b8b8ff" },
        .{ .w = 8, .h = 6, .block = "12b3184c4e0234a8f09e41953a0f6448", .want = "296129ff193c19ff225222ff3a893aff439f43ff2c692cff214e21ff388538ff2c692cff1d451dff265a26ff3b8d3bff429d42ff2c692cff214e21ff3a893aff2e6e2eff214e21ff296129ff3d903dff439f43ff2b672bff214e21ff3b8d3bff327832ff265a26ff2e6d2eff3f963fff429d42ff2a652aff214e21ff3d903dff357d35ff2a632aff317431ff419a41ff439f43ff2a652aff214e21ff3e943eff388538ff2e6d2eff347c34ff429d42ff429d42ff2a632aff214e21ff409840ff" },
        .{ .w = 8, .h = 6, .block = "1174754252b19d3e19799cec5f7cec08", .want = "a4a4a4ffa6a4a6ffa9a4a9ffa8a6a8ffa6a8a6ffa5aaa5fff5f9f5fffdfffdffa5a4a5ffa7a4a7ffa9a5a9ffa8a7a8ffa6a9a6ffa5aba5fff5f9f5fffefffeffa6a4a6ffa8a5a8ffaaa6aaffa9a8a9ffa6a9a6ffa5aba5fff5f9f5fffefffeffa7a4a7ffa9a5a9ffaca7acffaaa9aaffa7aba7ffa5ada5fff6faf6ffffffffffa8a4a8ffaaa6aaffada8adffaaaaaaffa7aca7ffa5ada5fff6faf6ffffffffffa9a4a9ffaba6abffaea9aeffabababffa7ada7ffa5aea5fff7faf7ffffffffff" },
        .{ .w = 8, .h = 6, .block = "e3b82460e051bfde04c658a9de238627", .want = "d1d1d1ffcbcbcbffcfcfcfffe5e5e5fff5f5f5fffefefeffdadadaff555555ffe9e9e9ffd9d9d9ffc7c7c7ffbdbdbdffbdbdbdffc5c5c5ffcfcfcfffaaaaaaffcececeffe1e1e1ffe7e7e7ffd5d5d5ffcdcdcdffcfcfcfffcacacaffbebebeffc7c7c7ffdededeffeaeaeaffddddddffd3d3d3ffcdcdcdffc3c3c3ffb6b6b6ffd5d5d5ffcdcdcdffc5c5c5ffc9c9c9ffc2c2c2ffb1b1b1ffbababaffc9c9c9ffaaaaaaffaaaaaaffaeaeaeffc1c1c1ffc6c6c6ffbdbdbdffbababaffe9e9e9ff" },
        .{ .w = 8, .h = 8, .block = "4540f91391f7c64f6e5a66ba17f46db0", .want = "fc89c827794160e3fc89c827fc89c827794160e3794160e3794160e3794160e3c3699b79b3608e91fc89c827c3699b79b3608e91b3608e91794160e3b3608e91894a6dccec80bb3efc89c827894a6dccec80bb3eec80bb3e794160e3ec80bb3ea25781a8fc89c827fc89c827a25781a8d372a862fc89c827794160e3d372a862d372a862fc89c827fc89c827d372a862a25781a8fc89c827794160e3a25781a8ec80bb3eec80bb3eec80bb3efc89c827794160e3fc89c827894a6dcc894a6dccb3608e91b3608e91b3608e91fc89c827794160e3fc89c827c3699b79c3699b79794160e3794160e3794160e3fc89c827794160e3fc89c827fc89c827fc89c827" },
        .{ .w = 8, .h = 8, .block = "4f272b664f489fa7779de4b7a478c71e", .want = "337809ff337709ff337709ff337709ff337709ff337709ff337709ff337609ff3a7211ff397210ff38720fff37730eff37730eff36730cff35730cff35730bff406d18ff3f6d17ff3d6e15ff3b6e13ff3a6e11ff396f10ff376f0eff35700cff406f19ff3f6f18ff3d6f15ff3c7014ff3a6f12ff397011ff37700eff36700dff3f7417ff3e7416ff3c7314ff3b7313ff3a7211ff397211ff38710fff36710dff3d7715ff3c7714ff3b7613ff3a7512ff397411ff397310ff37730eff37720eff3b7313ff3b7312ff3a7311ff397311ff397210ff38720fff37720eff36720dff3a6f12ff3a6f11ff397010ff38700fff38710fff37710eff36720dff36720cff" },
        .{ .w = 8, .h = 8, .block = "4de8cb6ea82f9f48e088b29a17860688", .want = "1f1f1f5e2020206b202020782121217c2121217c0202029402020294020202941f1f1f5e2020206b20202078020202942121217c0202029402020294020202942020206b20202073060606982121217c2121217c0202029402020294020202942121217c060606980a0a0a9c20202078202020780a0a0a9c06060698020202942121217c1b1b1bad1f1f1f651f1f1f621f1f1f62353535c51b1b1bad02020294282828b9242424b52020206f2020206f2020206f1b1b1bad0e0e0ea002020294353535c52020206b2020207120202074202020740e0e0ea00a0a0a9c02020294020202942020206f1f1f1f621f1f1f5e1f1f1f5e3e3e3ecd202020b102020294" },
        .{ .w = 8, .h = 8, .block = "3d0f322b0d964432b72d21e79a9f80ba", .want = "151c07ff151807ff151307ff151007ff150c07ff150906ff140406ff140106ff141605ff141505ff141106ff140e05ff140c06ff140905ff140606ff140406ff121204ff131004ff130f04ff130d05ff130c05ff130a05ff140905ff140705ff110c02ff110d03ff120b03ff120c03ff120c04ff130c04ff130b05ff130b05ff586a58665f6c5f65656565656c686c64736a7363796a79628065806186688661617b6165637563656a706a646c6a6c646e636e63705f70637758776279547962688968646a826a646c756c646a686a646c636c646c566c646c496c64704470636e986e636c8b6c646a776a646a6a6a64685f686468526864653e656563316365" },
        .{ .w = 8, .h = 8, .block = "9330e2504b00d811fc205913993d31c7", .want = "3b3b3bff3b3b3bff171717ff171717ff3c3c3cff3d3d3dff3b3b3bffc0c0c0ff3a3a3aff3b3b3bff3c3c3cff171717ff3b3b3bff3d3d3dffa9a9a9ffbebebeff3a3a3aff3c3c3cff3d3d3dff171717ff3b3b3bffa0a0a0ffacacacffbababaff3a3a3aff3c3c3cff3d3d3dff3c3c3cff3c3c3cffa5a5a5ffadadadffb7b7b7ff3a3a3aff3c3c3cff3d3d3dff3c3c3cffa6a6a6ffa9a9a9ffaeaeaeffb4b4b4ff393939ff3c3c3cff3e3e3eff171717ffa3a3a3ffadadadffafafafffb1b1b1ff393939ff3c3c3cff3e3e3eff171717ffa4a4a4ffb1b1b1ffb2b2b2ffadadadff393939ff3c3c3cff181818ff171717ffa6a6a6ffb5b5b5ffb3b3b3ffabababff" },
        .{ .w = 8, .h = 8, .block = "11d6104aafc3a214c606d908d0f6064f", .want = "9794945ba4a4a4d7a4a4a4d8a4a4a4d7a4a4a4d5a4a4a4d2a4a3a3cfa4a3a3cc9794945b9594945ba4a4a4d6a4a4a4d5a4a4a4d3a4a4a4d1a4a3a3cfa4a3a3cd9694945b9595955b9495955b9596965ba4a4a4d1a3a4a4d0a3a4a4d0a4a4a4d09593935b9595955b9596965b9697975b9898985ba3a3a3cfa3a4a4d09897975ba4a4a4d9a4a4a4d5a4a4a4d0a4a3a3cfa3a3a3cea3a3a3cee2e0e024e2dfdf24a4a4a4daa4a4a4d4a4a3a3cea4a3a3cca3a3a3cca3a3a3cce3e0e024e3dede24a4a4a4dba4a4a4d4a4a3a3cda3a3a3caa3a3a3ca9b99995b9b97975b9b94945ba4a4a4dba4a4a4d3a4a3a3cba3a3a3c89a9b9b5b9b9a9a5b9b96965b9b93935b" },
        .{ .w = 8, .h = 8, .block = "b1984de528d177b1b669a56985d632c6", .want = "bd14a8ffbd14a8ff525252ff585858ff585858ff525252ff565656ff5c5c5cfebd14a8ffc114acffc515afff5a5a5aff5a5a5aff555555ff565656ff585858ffbd14a8ffc415aeffca15b3ffcf16b8ff5a5a5aff585858ff565656ff565656ffbd14a8ffc715b1ffcf16b8ffd016b9ff5b5b5bff5a5a5aff575757ff525252ffc014aaffc915b2ffcf16b8ffd016b9ffd016b9ff5a5a5aff575757ff525252ffc615b0ffc715b1ffca15b3ffcf16b8ffcf16b8ffca15b3ff565656ff565656ffcb16b5ffc715b1ffc515afffce16b7ffce16b7ffc515afff565656ff585858ffd117baffc615b0ffc014aaffcb16b5ffcb16b5ffc014aaffc615b0ff5c5c5cfe" },
        .{ .w = 10, .h = 5, .block = "42004d9bee157e5957c17c2fa97d40bc", .want = "8e85b2ff999fb6ffa7c1bbffb2dbbfffb2dbbfffb2dbbfffb2dbbfffa1b3b9ff8d83b2ff7c5bacff9ca7b7ff9595b5ff908bb3ff8a7bb1ff8a7bb1ff8a7bb1ff8a7bb1ff8673b0ff7f63adff7c5bacffa0b1b9ffa0afb9ff9ba5b7ff979bb6ff979bb6ff979bb6ff979bb6ff9493b5ff908bb3ff8f87b3ff9ca7b7ffa0b1b9ffa5bbbaffa9c5bcffa9c5bcffa9c5bcffa9c5bcffa5bdbbffa4b9baffa0b1b9ff8e85b2ff8e85b2ff8e85b2ff8e85b2ff8e85b2ff8e85b2ff8e85b2ff9493b5ff9aa3b7ffa0b1b9ff" },
        .{ .w = 10, .h = 5, .block = "bd25ccb0c3639a19d85a798c23afe309", .want = "d9d9d9ffdcd9dcffdfd9dfffe2d9e2ffe4d9e4ffe5dbe5ffe5dde5ffe5e0e5ffe5e3e5ffe5e5e5ffd9e5d9ffdee4deffe2e2e2ffe6e1e6ffe9e0e9ffebe0ebffe9e1e9ffe8e2e8ffe6e4e6ffe5e5e5ffd9f1d9ffdfeedfffe4ece4ffeae9eaffeee7eefff0e5f0ffeee5eeffebe5ebffe8e5e8ffe5e5e5ffdfebdfffe4e8e4ffe7e6e7ffebe3ebffefe1effff0dff0ffeedfeeffebdfebffe8dfe8ffe5dfe5ffe5e5e5ffe8e2e8ffebe0ebffeeddeefff0dbf0fff0d9f0ffeed9eeffebd9ebffe8d9e8ffe5d9e5ff" },
        .{ .w = 10, .h = 5, .block = "c2e95a0898ec9e2812ee073b2c387593", .want = "969696ad76767669626262630000004790909071bbbbbb7d565656652e2e2e37b8b8b87c8d8d8d70656565754141415a4f4f4f5e9e9e9e758080806c5252525fb3b3b3ce313131554545455b58585861b1b1b17a343434561a1a1a4e696969658d8d8d7076767689b3b3b3ce585858614f4f4f5e242424519e9e9e754f4f4f5e2727275234343456484848543f3f3f4a4545455ba7a7a7788d8d8d701010104c0000004762626263a4a4a4771a1a1a201a1a1a203f3f3f4a4545455ba7a7a7789e9e9e754545455b" },
        .{ .w = 10, .h = 5, .block = "dfcd5b6841f848f9d14d3ee5441f2c1a", .want = "92c0922495bd952599b999269cb69c27a0b3a028a5ada52aaca7ac2cb3a0b32fbb97bb32c092c033d8f0d83bcee6ce38c7dfc736bbd6bb32b1ceb12eb1c7b12eb8c4b830bfbfbf33c7b9c736ceb4ce38d1d1d139d3ced33ad8d0d83bdaceda3cd6cad63bd5cad53aced0ce38c7d3c736c2d8c234c2d8c234c0b1c033c9b9c936cebfce38d6c7d63bdaccda3ce6d0e640d8dad83bd0dfd039c7e6c736c5e9c535f0e1f044d8e9d83bc7eec736aff5af2e9efc9e28a0faa028b4f2b42fd0e6d039ebdaeb42ffd1ff49" },
        .{ .w = 10, .h = 5, .block = "af93942a00b59df960a65534a09fc44c", .want = "7f7f7f487f7f7f437f7f7f3f7f7f7f397f7f7f357f7f7f367f7f7f3b7f7f7f427f7f7f487f7f7f4d7f7f7f467f7f7f437f7f7f417f7f7f3e7f7f7f3b7f7f7f3a7f7f7f3b7f7f7f3d7f7f7f3f7f7f7f427f7f7f447f7f7f437f7f7f427f7f7f417f7f7f407f7f7f3f7f7f7f3d7f7f7f3b7f7f7f397f7f7f377f7f7f497f7f7f477f7f7f467f7f7f447f7f7f427f7f7f407f7f7f3e7f7f7f3b7f7f7f387f7f7f367f7f7f4e7f7f7f4b7f7f7f497f7f7f477f7f7f457f7f7f427f7f7f3f7f7f7f3b7f7f7f387f7f7f35" },
        .{ .w = 10, .h = 5, .block = "d1d47cc0813a48cbc0af29b1d6195435", .want = "f9f9f9ffebebebffdcdcdcffdededeffe6e6e6ffb3b3b3ffe0e0e0fff3f3f3ffc6c6c6ffe9e9e9ff343434ff6d6d6dffa0a0a0ffadadadffa0a0a0ffebebebffeeeeeefff1f1f1fff3f3f3fff5f5f5ff676767ff939393ffe3e3e3ffe4e4e4ffe8e8e8ffebebebffeeeeeefff2f2f2ff5f5f5fff686868ffe9e9e9ffe4e4e4ffdfdfdfffe0e0e0ffe4e4e4ffe7e7e7ff404040ff494949ff5a5a5aff686868ffe9e9e9ffe9e9e9ffe9e9e9ffe4e4e4ff151515ff232323ff4b4b4bff686868ff686868ff686868ff" },
        .{ .w = 10, .h = 5, .block = "5578110c12c2852eea499f910480e0e9", .want = "e50089ff001919ff002828ff2c0059ff1f003effe20087ffe50089ffda0082ff230046ff330066ffd2007dff000606ff001414ff27004eff1e003cffd0007cffd2007dff1f003eff1f003eff230046ff000000ff000000ff000e0eff25004aff1e003dffd70080ffe20087ff230046ff1e003cff1e003cff000606ff000606ff001414ff280050ff210042ffe20087ffd7562bff2c0059ff220044ff1e003cff001919ff001919ff002828ff2f005fff280051ffe50089ffd7562bffff6633ff2d005bff1e003cff" },
        .{ .w = 10, .h = 5, .block = "fce12b8e790a41f6b72003bd009a82cf", .want = "20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf20bd9acf" },
        .{ .w = 10, .h = 6, .block = "86a0917d48dab9537a7bc04b4ebd574a", .want = "798b7b72669170606c8f73666e8f7568748d786d798b7b72798b7b727b8b7d748189807a6e8f75687b8b7d746c8f7366708e7569708e766a728e776c778c7a70798b7c73798b7c737f897f786c8f73667d8a7e76718e766b728e776b728e776c728e776c778c7a707a8b7c74778c7a717d8a7e766a9072647f898078798b7b72758c796f758d796e6f8e7569738d786d7a8b7c73758d796e7a8b7c74689170628189817a7d8a7e76778c7a71778c7a706f8e7569738d786d7b8b7d74738d786c788b7b7266916f608388827c8388827c7b8b7d74798b7b726d8f7467728e776b7b8b7d74718e766b768c7a7064926e5e" },
        .{ .w = 10, .h = 6, .block = "aea57abdb5974dff67f120155da0c5be", .want = "d9cdd9e5d6d0d6e0d4d2d4dcd1d5d1d8cfd7cfd4cddacdd2cddbcdd2cddccdd2cdddcdd2cddecdd2d7cfd7e1d6d2d6e0d5d3d5ded3d6d3dbd2d8d2dad2dad2dad2dbd2dad3dcd3dbd3ddd3dcd4ded4dcd4d2d4ddd5d4d5ded6d5d6dfd6d7d6e0d6d8d6e0d7dad7e2d8dbd8e3d9dcd9e5dadddae7dbdedbe8d3d3d3dbd4d4d4dcd5d5d5ded6d6d6dfd6d7d6e0d7d8d7e2d9d9d9e5dbdadbe8dddbddeadedcdeedd3d3d3dbd2d3d2dad3d4d3dbd2d4d2dad2d5d2d9d3d6d3dbd6d6d6dfd9d6d9e5dcd7dceaded7deedd3d3d3dbd2d3d2d9d1d3d1d7cfd3cfd5ced3ced4cfd3cfd6d3d3d3dbd7d3d7e2dbd3dbe8ded3deed" },
        .{ .w = 10, .h = 6, .block = "852a2f8797c3d138b15aa288498cbaf0", .want = "b6edffffa59ecaffa291c2ffa8abd3ffadc2e2ffc28954ffb67948ffdfb071ff9e5930ff9e5930ffb2d9f2ffa396c5ffa087bbffd19e63ffdcab6effbd824fffb67948ffdcab6effac6b3effa36035ffe4b776ffbd824fffb17243ffd19e63ffdaa96cffbb804dffb47746ffd8a76affb67948ffa76438ffd19e63ffb87b4affa76438ffd09b62ffce9960ffb17243ffb17243ffd19e63ffc9925bffad6d3fffc48b56ffb17243ff9e5930ffce9960ffcc975effb17243ffaf7041ffc58d57ffd3a065ffb17243ffb67948ffac6b3eff975029ffcc975effc58d57ffaa693cffaf7041ffc28954ffe1b273ffb67948ff" },
        .{ .w = 10, .h = 6, .block = "112cac2d7378593839e1b17cd73313d2", .want = "558bffff558effff5591ffff5593ffff5f91feff6a8efcff6179ab446479ab486879ac4e6c79ac53558cffff578effff5991ffff5b93ffff6191feff6575ac496377ab476578ac4a6878ac4e6b79ac51558dffff598fffff5d91feff6193feff6292fdff6674ac4a6576ac496677ac4b6878ac4e6a79ac50558effff5b8fffff6291fdff6893fcff6672ac4a6773ac4c6874ac4d6875ac4e6877ac4e6879ac4e558effff5d90feff6692fdff6e93fbff6571ac496872ac4d6a72ac506974ac4f6877ac4e6779ac4d558fffff5f90feff6a92fcff6171ab446471ab486871ac4e6c71ac536a73ac506876ac4e6679ac4b" },
        .{ .w = 10, .h = 6, .block = "b15076aa0bd35c652ab1ccd69288f13a", .want = "555555aa5f5f5fac6a6a6aaf656565aebbbbbbd1bbbbbbd0bcbcbccabdbdbdc6bdbdbdc6bdbdbdc6bbbbbbcebcbcbccebcbcbccbbcbcbcccbcbcbccebbbbbbcebcbcbcccbcbcbccbbcbcbccabdbdbdc9bdbdbdc9bcbcbccdbbbbbbcfbbbbbbcebcbcbccabcbcbccabbbbbbcebbbbbbd0bbbbbbcebcbcbcccbdbdbdc7bcbcbccdbbbbbbd2bbbbbbd0676767ae656565ae5c5c5cac565656aa5a5a5aab5f5f5fac656565ae5e5e5eac575757ab5a5a5aab626262ad626262ad5a5a5aab565656aa575757ab595959ab616161ad5c5c5cac565656aa595959ab5f5f5fac5e5e5eac595959ab555555aa555555aa555555aa" },
        .{ .w = 10, .h = 6, .block = "2f95caa86d2feb41a9613751a420ca0a", .want = "c1cbcbffbcc4c4ffb8bdbdffb5babaffb1b3b3ffadacacffa8a5a5ffa6a1a1ffa29a9aff9e9393ffc1c7c7ffbfc3c3ffbdbfbfffbbbbbbffbab7b7ffb5b0b0ffb4acacffb4ababffb0a4a4ffaea0a0ffc1c3c3ffc2c2c2ffc1bdbdffc1bcbcffc3bbbbffc1b7b7ffc3b5b5ffc3b4b4ffc2b0b0ffc3afafffb8c3c3ffbac2c2ffbabdbdffbbbcbcffbcbbbbffbcb7b7ffbeb5b5ffbfb4b4ffbfb0b0ffc1afafffa4c7c7ffa5c3c3ffa5bcbcffa6bbbbffa6b7b7ffa6b0b0ffa6acacffa6a8a8ffa7a4a4ffa8a0a0ff93cbcbff93c4c4ff93bdbdff93babaff93b3b3ff93acacff93a5a5ff93a1a1ff939a9aff939393ff" },
        .{ .w = 10, .h = 6, .block = "83793d8a91ee4f55cf5055b2aa152f3b", .want = "1b1b1b101e1e1e0a2020200820202008bdbdbd7c7c7c7c727e7e7e73bebebe7a78787870808080741b1b1b0f1e1e1e0a1f1f1f08bebebe7abdbdbd7c7c7c7c72f2f2f24dbebebe7a787878707e7e7e731c1c1c0eededed45bebebe7abfbfbf7a797979707b7b7b72f2f2f24dbebebe7a777777707c7c7c727a7a7a71ededed45bebebe7a7575756e787878707b7b7b71f2f2f24dbebebe7a7676766f7a7a7a7179797971ededed467777776f7474746e78787870efefef49f2f2f24dbebebe7a7575756f78787870ededed46ededed46777777707474746e77777770efefef48f2f2f24dbebebe7a7575756eebebeb42" },
        .{ .w = 10, .h = 8, .block = "59a02cce9b440723d0fc9d0f816c388c", .want = "858585af878787ac898989a98b8b8ba6898989a9878787ac858585af858585af858585af858585af8b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba67e7e7eb77e7e7eb77e7e7eb77e7e7eb77e7e7eb77e7e7eb77e7e7eb7808080b5828282b1858585af858585af858585af858585af858585af878787ac898989a98b8b8ba6898989a9878787ac858585af8b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba68b8b8ba6898989a9878787ac858585af8b8b8ba68b8b8ba68b8b8ba68b8b8ba6898989a9878787ac858585af858585af858585af858585af7e7e7eb7808080b5828282b1858585af828282b1808080b57e7e7eb7808080b5828282b1858585af858585af858585af858585af858585af828282b1808080b57e7e7eb7828282b2878787ab8b8b8ba6" },
        .{ .w = 10, .h = 8, .block = "7e277c0012eec2796bab83b020aeb165", .want = "0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff0f0f0fff" },
        .{ .w = 10, .h = 8, .block = "228844b106a26ec20abde56a1f425cf3", .want = "e8e8e857e8e8e857e8e8e857e8e8e857bbbbbb4a8484843a5656562d8484843abbbbbb4a351075ffd8d8d852d8d8d852d8d8d852d8d8d852c4c4c44c989898408484843a8d8d8d3cb1b1b147250b53ffcdcdcd4fcdcdcd4fcdcdcd4fcdcdcd4fc4c4c44cb1b1b147a8a8a8449f9f9f429f9f9f429696963fbfbfbf4bbfbfbf4bbfbfbf4bbfbfbf4bc1c1c14cd4d4d451d6d6d652bbbbbb4a8484843a68686832240b51ff220a4cff220a4cff200949ff240b51ff2b0d5fff2e0e67ff230a4eff100525ff05010dff240b51ff200949ff1a083bff150631ff180737ff1c083eff1f0945ff180736ff110528ff6a6a6a33240b51ff1e0943ff14062dff0d041eff0f0423ff100525ff12052aff0f0423ff8181813976767636240b51ff1a083bff0d041eff030108ff030108ff030108ff5656562d66666631767676368686863b" },
        .{ .w = 10, .h = 8, .block = "8ecd1428dc343bd1da7eac2dedde02e4", .want = "f6f6f666f4f4f465f2f2f265efefef64ededed63e9e9e963e5e5e563e0e0e063dadada63d6d6d663f2f2f266f2f2f266f0f0f065eeeeee64eeeeee64eaeaea64e8e8e864e2e2e264dedede63dadada63ececec66ececec66ededed66ededed65eeeeee65eeeeee65ebebeb65e7e7e764e3e3e364e0e0e064e8e8e866ebebeb66ececec66eeeeee66efefef66efefef66ececec65eaeaea65e7e7e765e4e4e464e4e4e466e7e7e766eaeaea66ededed66f0f0f067f0f0f066efefef66ececec66eaeaea65e8e8e865e0e0e066e6e6e667e9e9e967eeeeee67f2f2f268f2f2f267f0f0f067efefef66eeeeee66ececec65dadada66e2e2e267e6e6e667eeeeee68f1f1f168f5f5f568f4f4f468f4f4f467f2f2f266f2f2f266d6d6d666dedede67e4e4e468ececec69f2f2f269f6f6f669f6f6f669f6f6f668f6f6f667f6f6f666" },
        .{ .w = 10, .h = 8, .block = "5ab05ca2fa54fd7bf868b6105ed897c8", .want = "bdbdbdffb9b9b9ffb5b5b5fff5f5f5fff2f2f2ffeeeeeeffeaeaeaffeeeeeefff2f2f2fff5f5f5ffb2b2b2ffb2b2b2fff5f5f5fff5f5f5fff3f3f3fff1f1f1fff0f0f0fff0f0f0fff0f0f0fff0f0f0fffffffffff9f9f9fff1f1f1ffeaeaeaffeeeeeefff2f2f2fff5f5f5fff5f5f5fff5f5f5fff5f5f5fffffffffffffffffffffffffffffffffffffffffffffffffffffffffffbfbfbfff5f5f5fff0f0f0ffeaeaeaffecececffeeeeeefff0f0f0fff3f3f3fff7f7f7fffafafafffafafafffafafafffafafaffeaeaeaffefefeffff5f5f5fffafafafff7f7f7fff3f3f3fff0f0f0ffeeeeeeffecececffeaeaeafffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffafafafff7f7f7fff3f3f3fff0f0f0fff5f5f5fffbfbfbffffffffffffffffffffffffffffffffff" },
        .{ .w = 10, .h = 8, .block = "8e771cc8ad32fc74f551a87ed124c0b2", .want = "d34cd3a48ed38e85913391956b226b8c4f184f85d3ecd363b7bab7e5b7bab7e3482948844c2c4c85cf52cfa38acc8a87983e9896722c728d6425648ac6e4c669b7bab7e0b6bab6de4c254c854f2c4f85c860c8a1b052b09c9f4c9f98863e86927537758eb9ddb970b5b9b5d5b5b9b5d6562956874f294f85c567c5a1b75db79da956a99a9b4c9b978a418a93acd5ac76b3b8b3c9b5b9b5d15929598852255286c16ec1a0b364b39db05db09ca256a2999f4f9f989fce9f7cb3b8b3c47237728d642c648a52255286be75be9fbe6ebe9fb767b79db760b79db359b39d93c69383944894957c3a7c90642c648a56225687b783b79dc17cc1a0be75be9fcc72cca2c56bc5a1ba5dba9ead56ad9b8a3e8a937230728d59225988b38ab39dbe86be9fc880c8a1d37cd3a4da79daa5cf6bcfa3b759b79d944594957230728d591e5988" },
        .{ .w = 10, .h = 8, .block = "c1f9474c232684dc7be3a9dff492bde6", .want = "86bcc9ff86bcc9ff86bcc9ff86bcc9ff5f858fff143f5bff4d6c74ff1900d9ff86bcc9ff86bcc9ff6d99a4ff7fb2bfff7fb2bfff6d99a4ff69949fff1c5880ff668f99ff7badb9ff86bcc9ff86bcc9ff54767fff1900dbff78a8b4ff54767fff74a3afff2572a5ff7fb2bfff82b7c4ff86bcc9ff86bcc9ff4d6c74ff74a3afff7badb9ff5f858fff719ea9ff216795ff1900d9ff7fb2bfff7fb2bfff74a3afff4d6c74ff74a3afff7fb2bfff74a3afff628a94ff1a5175ff1700cbff7badb9ff78a8b4ff5f858fff4d6c74ff74a3afff82b7c4ff7fb2bfff5f858fff164665ff54767fff78a8b4ff74a3afff54767fff1600bfff74a3afff7badb9ff668f99ff69949fff1f608aff6d99a4ff5c1a35ff5c1a35ff6d99a4ff4d6c74ff74a3afff74a3afff4d6c74ff5a1a34ff2879afff86bcc9ff86bcc9ff86bcc9ff86bcc9ff" },
        .{ .w = 10, .h = 8, .block = "fc8d3b089df05b8e381811261f856b3a", .want = "1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a1826853a" },
        .{ .w = 10, .h = 10, .block = "09c2f089bf27153fd47b1efe498bb548", .want = "9a798affa58295ffb18c9fffb891a5ffc39ab0ffcfa3baffdbadc5ffe1b2cbffedbbd5fff8c4dfff9a798affa28092ffaa8699ffaf8a9effb891a5ffc097adffca9fb6ffcda2b9ffd4a7bfffdeafc8ffae899cffae899cffaf8a9effac889bffae899cffae899cffaf8a9effac889bffac889bffae899cffc299aeffbb94a8ffb48ea2ffb38da1ffac889bffa78496ffa07e90ff9d7c8dff987889ff917383ffc89eb4ffc299aeffbe96abffbb94a8ffb690a4ffaf8a9effa98598ffa98598ffa28092ff9d7c8dffbe96abffbd95aaffbb94a8ffb891a5ffb891a5ffb690a4ffb48ea2ffb38da1ffaf8a9effae899cffc79db3ffc59bb1ffc59bb1ffc59bb1ffc59bb1ffc39ab0ffc39ab0ffc39ab0ffc39ab0ffc299aeffc59bb1ffc59bb1ffc79db3ffc79db3ffc89eb4ffca9fb6ffcca1b7ffcca1b7ffcda2b9ffcfa3baffb891a5ffbb94a8ffbe96abffc097adffc59bb1ffc89eb4ffcca1b7ffcda2b9ffd2a6bdffd6a9c0ffa58295ffac889bffb18c9fffb48ea2ffbb94a8ffc097adffc79db3ffca9fb6ffcfa3baffd6a9c0ff" },
        .{ .w = 10, .h = 10, .block = "c224a596bd90e69dc804dbb5e4533233", .want = "1b9b6fff1b9b6fff1b9b6fff1b9b6fff1b9b6fff1b9b6dff1b9b6aff1d9968ff25926aff2d8c6bff1b9b6fff1e986eff21956dff22956cff21966cff20976bff1e986aff1f976aff26916bff2d8c6bff1b9b6fff23946dff2c8d6aff2c8d69ff289068ff259269ff23946bff23946dff28906cff2d8c6bff1b9b6fff26916cff328768ff338766ff2f8a65ff2b8d67ff26916bff25926eff298f6dff2d8c6bff23946eff298e6cff2f896aff2d8b68ff298f65ff269166ff269169ff28906bff2c8d6aff308969ff2d8b6dff2b8d6dff298f6dff26916aff229565ff239465ff289066ff2b8d67ff2f8a67ff338766ff36846bff2e8b6dff26926eff21966bff1c9a66ff1f9764ff279064ff2e8b64ff328764ff368464ff308969ff2a8e6bff25926dff24936cff239468ff269166ff2c8c65ff308965ff318865ff338765ff298f66ff279169ff25926cff26926bff2c8d6aff2f8a68ff318867ff338766ff318866ff308966ff249464ff249467ff24946aff298f6bff32876bff36846aff368469ff348568ff318868ff2d8c68ff" },
        .{ .w = 10, .h = 10, .block = "2a495ab1863e5ab15327bba3973691b7", .want = "54545420696969317979793e8e8e8e4f9e9e9e5ba4fbafffa0f5abff9beda5ff96e5a0ff7f7f7f42a7a7a76392929252828282456d6d6d345e5e5e287ec186ff82c78bff87cf90ff8dd897ff7f7f7f422c2c2c00414141115050501d6666662e7575753b7575753b84ca8dff79b981ff6da875ff2c2c2c00a7a7a7639e9e9e5b969696558c8c8c4d848484477979793e7171713785cc8eff7fc287ff54545420545454206060602967676730717171377979793e7f7f7f427f7f7f4291df9bff91df9bff7f7f7f42a7a7a76392929252828282456d6d6d345e5e5e285454542054545420545454207bbc83ff545454202c2c2c004b4b4b186262622b81818144989898569e9e9e5b8e8e8e4f7979793e83c98cff54545420a7a7a76392929252828282456d6d6d345e5e5e285e5e5e286d6d6d348282824598989856a7a7a763659b6cff6aa371ff6ea976ff73b17bff78b780ff7ec186ff82c78bff87cf90ff8dd897ff91df9bffa7a7a763a2f8adff9ef1a8ff99eaa3ff95e39eff91df9bff91df9bff91df9bff91df9bff7f7f7f42" },
        .{ .w = 10, .h = 10, .block = "222dad68699325c9e0e55372301882ae", .want = "b1b1b1ffb9b9b1ffbdbdb1ffb5b5adffb0b0adffacacb0ffbebe83ffbebe69ffabab8bff9191beffb0b0b5ffb6b6b2ffb9b9b1ffb6b6b0ff94949affb4b491ffb8b883ffa7a769ffa5a57aff9c9c9cffafafb7ffb3b3b2ffb6b6b0ff78788bff8d8d89ffb4b491ffb4b483ff9c9c69ff9c9c71ffa5a583ffadadbaff9e9e85ff9494abff787874ff85856fffafaf89ffadad83ff858569ff969660ffafaf60ffb8b840ffb4b485ffa3a3a7ff7a7a67ff7e7e5effadad80ffa7a783ff7a7a69ff8d8d58ffb8b847ffadad40ffafaf83ffa7a7a3ff767660ff767656ffadad87ff9e9e8bff696974ff858558ffb8b83cff949451ff9c9c7cff9a9a9cff6b6b67ff6d6d67ffabab91ff9c9c96ff636383ff7c7c65ffafaf45ff717169ff80807cff838385ff5c5c71ff67677affa7a79eff9a9aa5ff58589aff717176ffa5a54fff4f4f80ff63637cff6d6d7aff4f4f7cff5e5e8fffa7a7abff9696b4ff4f4fadff676787ff9a9a5aff363691ff4f4f78ff5c5c69ff454583ff58589cffa5a5b6ff9494beff4747beff5e5e96ff919163ff" },
        .{ .w = 10, .h = 10, .block = "39d05b73e6f1b7eb7393a530935d7d47", .want = "fad0e2fff3d1deffeed1dbffe6d1d7ffe1d1d3ffddd1d1ffddd1d1ffddd1d1ffddd1d1ffddd1d1fff0d1dcfff0d1ddfff0d1ddfff1d1ddfff4d1dffff3d1defff3d1defff3d1defff3d1deffecececedecd1daffeed1dbffefd1dbfff0d1ddfff1d1ddfff3d1defff5d1dffff7d0e0fff9d0e1fffad0e2ffecececf0b1b1b1c5b1b1b1c5b1b1b1c5b1b1b1c5b2b2b2c6b2b2b2c7b2b2b2c9b3b3b3cab3b3b3cbededede9ededede9ededede9ededede9ededede9ededede9ededede9ededede9ededede9ededede9ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf2ebebebf3ebebebf1ecececf0ecececedecececececececedecececf0ebebebf4b0b0b0bfafafafbdecececeeecececeeecececedb2b2b2c7b2b2b2c8b2b2b2c6b1b1b1c3b0b0b0c0afafafbdaeaeaebab3b3b3cbb3b3b3cab2b2b2c9b2b2b2c7b2b2b2c6b1b1b1c3b0b0b0c2eaeaeaf9e9e9e9fce8e8e8ffb3b3b3cbb3b3b3cbb3b3b3cbb3b3b3cbb3b3b3cbedededeaecececefebebebf5e9e9e9fbe8e8e8ff" },
        .{ .w = 10, .h = 10, .block = "4f156c5bed9257fa784b68e99cf98da0", .want = "a4551dffa8561bffab561affad5719ffb05718ffb35816ffb75915ffb85914ffbc5a13ffbf5b12ffa9561affac561affaf5719ffb05719ffb35718ffb65818ffb95816ffb95817ffbd5915ffbf5915ffb05817ffb25817ffb35718ffb55818ffb65718ffb85718ffba5719ffbb5718ffbd5619ffbf5719ffb55915ffb65916ffb75817ffb85817ffb95718ffbb5719ffbc561affbd561bffbe551cffbf551dffb55816ffb65816ffb75817ffb75817ffb85818ffba5718ffbb5719ffbb5718ffbd5719ffbe5719ffb55818ffb65818ffb65817ffb75817ffb85816ffb95816ffb95916ffba5916ffbb5915ffbc5915ffb55719ffb65718ffb65817ffb65816ffb75916ffb85915ffb85a14ffb95a13ffb95a12ffba5b12ffb5561affb55719ffb65718ffb65817ffb65816ffb75915ffb85914ffff6c91cbff6c91d2ff6c91dbb5551bffb5561affff6c91a0ff6c91a4ff6c91b0ff6c91b9ff6c91c4ff6c91c7ff6c91d2ff6c91dbff6d9282ff6c928dff6c9299ff6c919eff6c91a9ff6c91b4ff6c91c0ff6c91c4ff6c91d0ff6c91db" },
        .{ .w = 10, .h = 10, .block = "ae5b5f8a39f1b40c9a97b902ec35e005", .want = "c5c5c5ffc1c1c1ff5d5d5d685d5d5d685d5d5d68c2c2c2aec3c3c3aec4c4c4aec5c5c5aec6c6c6aec5c5c5ff171717e8171717e8171717e8171717e8c1c1c1adc2c2c2aec3c3c3aec4c4c4aec5c5c5ae171717e8171717e8171717e8171717e8171717e8171717e8171717e8171717e8171717e8c4c4c4aed1d1d1aecdcdcdaec9c9c9aec5c5c5aec1c1c1aebfbfbfadc0c0c0adc1c1c1aec2c2c2aec3c3c3aed1d1d1aeccccccaec9c9c9aec4c4c4aec1c1c1adbebebeadbfbfbfadc0c0c0adc1c1c1aeb6b6b6ffd0d0d0aecdcdcdaec9c9c9aec4c4c4aec2c2c2aec0c0c0adc1c1c1adc2c2c2aeb7b7b7ffc3c3c3aecececeaecbcbcbaec9c9c9aec5c5c5aec3c3c3aec3c3c3aec4c4c4aec5c5c5ae5d5d5d685d5d5d68cbcbcbaec9c9c9aec9c9c9aec8c8c8aec7c7c7aec7c7c7aec8c8c8ae171717e8171717e8171717e8171717e8171717e8171717e8171717e8c9c9c9ae171717e8171717e8171717e8171717e8171717e8c6c6c6aec8c8c8aec9c9c9aecbcbcbae5d5d5d685d5d5d685d5d5d685d5d5d685d5d5d685d5d5d68" },
        .{ .w = 10, .h = 10, .block = "fc9d5944f47159878e557d2aadaead3f", .want = "552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f552aae3f" },
        .{ .w = 12, .h = 10, .block = "36c12482e2ed58337ba0bd7bbe29dc29", .want = "1241f1ff0d32bcff092387ff09217dff0b2898ff0d30b4ff113ee9ff0a2690ff0a2794ff0d2fb0ff0d32bcff1241f1ff103ad9ff0d32bcff0a2690ff09217dff0b2796ff0e34c5ff103ce1ff0b2aa0ff0b299cff0c2ca8ff0d2fb0ff103ad9ff0e35c7ff0e34c3ff0b2796ff09217fff0b2796ff0f38d1ff103ce1ff0c2daaff0b2a9eff0b2ba2ff0c2daaff0e35c7ff0c2eaeff0e34c3ff0b2a9eff09217fff0a2794ff103bdbff103ad9ff0d32baff0c2ca6ff0b289aff0b2a9eff0c2eaeff0b299cff0e33c1ff0c2ba4ff092281ff0a2794ff113ee7ff103ad9ff0f37cdff0c2ca8ff0a2794ff0a2794ff0b299cff0b299cff0e33c1ff0c2ba4ff09217fff0a258bff113ee7ff0f39d5ff0f39d5ff0c2eaeff0a2794ff0b2898ff0a258bff0c2eaeff0e34c3ff0b2a9eff08207bff0a258bff103bdbff0f38d1ff103ad9ff0d2fb0ff0b2898ff0b2a9eff092385ff0e35c7ff0e34c3ff0b2796ff081f77ff092387ff0f37cfff0f38d1ff103cdfff0d30b4ff0b299cff0c2ca8ff09217dff103cdfff0d32baff0a258eff081e73ff092283ff0e33beff0f37cdff113de5ff0d31b8ff0c2ba4ff0d31b8ff081e75ff1241f1ff0d32bcff092387ff081d6fff09217fff0d2fb2ff0f37cdff113ee9ff0d32baff0c2ca8ff0e33beff081d6fff" },
        .{ .w = 12, .h = 10, .block = "2d07569da9dbd4d5c7343510e749145d", .want = "bfafafffbeb1b1ffbbb5b5ffbab7b7ffb8bbbbffb6bdbdffb4c1c1ffb3c3c3ffb0c7c7ffafc8c8ffacccccffabceceffc3b2b2ffc2b4b4ffbfb6b6ffbeb8b8ffbcbbbbffbbbcbcffb9c0c0ffb8c1c1ffb6c4c4ffb5c6c6ffb2c8c8ffb1cacaffc6b4b4ffc4b6b6ffc2b8b8ffc2b8b8ffc0bbbbffbebdbdffbdbfbfffbcc1c1ffb9c3c3ffb9c3c3ffb7c6c6ffb6c8c8ffc9b7b7ffc9b7b7ffc7b9b9ffc6babaffc4bcbcffc3bcbcffc2bebeffc1bfbfffbfc1c1ffbec1c1ffbcc3c3ffbcc4c4ffcdb9b9ffccb9b9ffcababaffc9babaffc8bcbcffc7bdbdffc6bdbdffc4bdbdffc3bebeffc2c0c0ffc1c1c1ffc0c1c1ffceb9b9ffcdbabaffccbbbbffcababaffc8bbbbffc8bbbbffc6bcbcffc6bcbcffc3bcbcffc2bcbcffc1bdbdffc0bdbdffcdb8b8ffcdb8b8ffcab8b8ffc9b9b9ffc6b9b9ffc6b9b9ffc3b9b9ffc2b9b9ffbfb9b9ffbfb9b9ffbcb9b9ffbcbabaffccb6b6ffcab6b6ffc8b6b6ffc7b6b6ffc4b6b6ffc2b6b6ffbfb6b6ffbdb6b6ffbbb6b6ffbab6b6ffb7b6b6ffb6b6b6ffcbb5b5ffc9b4b4ffc7b4b4ffc4b4b4ffc1b3b3ffbfb3b3ffbcb3b3ffbab3b3ffb6b2b2ffb5b2b2ffb2b2b2ffb0b2b2ffcab3b3ffc8b3b3ffc4b2b2ffc3b2b2ffbfb1b1ffbdb1b1ffb9b1b1ffb7b1b1ffb3b0b0ffb1b0b0ffadafafffabafafff" },
        .{ .w = 12, .h = 10, .block = "0d6a2cabcbf022d44391164ff28e9534", .want = "989898309a9a9a2fa0a0a02fa2a2a22fd5aa05ffd5aa05ffb0b0b02db2b2b22db8b8b82dd1a706ffd0a607ffcfa607ff98989830989898309c9c9c2f9e9e9e2fd6ab05ffd6ab05ffa6a6a62ea8a8a82eacacac2ed4a905ffd3a906ffd3a906ff98989830989898309a9a9a2f9e9e9e2fd7ac05ffd7ac05ffa2a2a22fa4a4a42ed5aa05ffd5aa05ffd5aa05ffd4aa05ff989898309c9c9c2fa0a0a02fa4a4a42ed5aa05ffacacac2eb0b0b02dd2a806ffd2a706ffd1a706ffd0a607ffcfa607ff9090903094949430989898309a9a9a2fd7ac04ffa2a2a22fa8a8a82ed5aa05ffd3a906ffd2a806ffd2a806ffd1a706ff80808032808080328484843184848431ddb103ff84848431ddb003ffddb003ffddb003ffddb003ffdcb003ffdcb003ff6c6c6c336c6c6c337070703370707033e1b402ffe1b402ffe0b302ffe0b302ffdfb302ffdfb302ffdeb202ffdeb202ff5757573559595935616161346565653467676734e3b601ffe1b402ffe1b402ffdfb202ffdfb202ffddb103ffddb003ff7c7c7c3280808032808080327c7c7c32dfb202ffdeb202ffdeb202ffddb103ffddb103ffdeb202ffdeb202ff82828231b4b4b42db0b0b02daaaaaa2ed6ab05ffd7ac04ffd8ad04ffd9ae04ffdaaf04ffdcb003ffddb103ffdeb202ff7a7a7a32" },
        .{ .w = 12, .h = 10, .block = "250c20d5b13b17b9750dbbe529f414cc", .want = "a785b2ff996965ff966356ffa682aaff9a6c6dff905837ff905837ff9a5837ffa75837ffa75837ff9e5837ff905837ffa785b2ff9d717cff9a6965ffa6778cff9a665dff905837ff905837ff975d46ffa16356ffa16356ff9e5d46ff965837ffa785b2ff9e7484ff9d6c6dffa66e74ff9a6356ff905837ff905837ff96604eff9d6c6dff9d6c6dff9d6356ff9a5837ff6e4d9cff664791ff633f81ff6e3976ff563267ff432e5fff432e5fff483772ff504389ff504389ff563b7aff602e5fff6e4d9cff6b4b98ff694185ff6e346aff563063ff432e5fff432e5fff453976ff484994ff484994ff533f81ff692e5fff6e4d9cff6b4d9cff6b458dff6e3063ff582e5fff482e5fff433267ff453d7dff484d9cff434d9cff534389ff6e3267ff6e4d9cff664d9cff63458dff6e3063ff5e2e5fff4e3063ff45356eff484185ff504d9cff454d9cff53458dff6e3772ff6e4d9cff5e4d9cff5b458dff6b3063ff632e5fff563267ff483b7aff4e458dff584d9cff484d9cff534791ff6e3f81ff6e4d9cff584d9cff53458dff6b3063ff692e5fff603267ff484389ff534994ff634d9cff4b4d9cff534b98ff6e4791ff6e4d9cff534d9cff4e458dff6b3063ff6e2e5fff66346aff4b4791ff564d9cff6b4d9cff4e4d9cff534d9cff6e4d9cff" },
        .{ .w = 12, .h = 10, .block = "eff13261c8d45f192c145d3eeefe8b67", .want = "85a178ff85a078ff85a078ff85a078ffa43aa4ffa33aa3ffa43aa4ffa63ba6ff3232324585a178ff86a179ff86a179ff86a179ff86a179ff85a178ffa93ca9ffa73ba7ffa33aa3ffa43aa4ffa43aa4ff3030304a85a078ff85a178ff85a178ff86a179ff86a179ffb23fb2ffad3dadffa83ca8ffa43aa4ffa33aa3ff2d2d2d512e2e2e4f85a078ff85a078ff85a078ff86a179ffb741b7ffb340b3ffb03eb0ffac3dacffa93ca9ff85a078ff303030493030304985a078ff85a078ff85a078ffb741b7ffb540b5ffb440b4ffb23fb2ffb13fb1ff86a179ff86a179ff3636363a3636363a86a179ff86a179ff86a179ffb540b5ffb440b4ffb340b3ffb23fb2ff86a179ff86a179ff86a179ff393939343939393386a179ff86a179ff86a179ffb23fb2ffb23fb2ffb13fb1ff86a179ff86a179ff86a179ff86a179ff86a179ff3a3a3a3186a179ff86a179ff86a179ffae3eaeffae3eaeff86a179ff86a179ff86a179ff86a179ff86a179ff86a179ff3b3b3b2f86a179ff86a179ff86a179ffa53ba5ff85a178ff85a178ff86a178ff86a179ff86a179ff86a179ff86a179ff3b3b3b2e86a179ff86a179ffb33fb3ff85a078ff85a078ff85a078ff85a178ff86a179ff86a179ff86a179ff86a179ff3b3b3b2e86a179ffb13fb1ffb03eb0ff" },
        .{ .w = 12, .h = 10, .block = "83d457f5b90ea3b452121c9e10d78648", .want = "fbfbfbcffcfcf2cefefeebcdffffe6ccffffe7ccffffe9ccfbfbe9cef4f4e7d2ecece6d6e9e9e9d7e7e7efd8e5e5f5d8fbfbfbcffbfbf4cffbfbedcefcfce8cefdfdeacdfdfdeccdf9f9eccff3f3e9d2edede7d5ececead6e9e9f0d6e9e9f6d7fbfbfccff9f9f6cff9f9efcff9f9ebcffafaedcffbfbefcef9f9eecff3f3ecd2eeeee8d4ededecd5ededf1d5ececf7d5fbfbfccff9f9f6cff8f8f0d0f7f7ecd0f9f9eecffafaf0cff8f8efd0f4f4ecd2efefe9d4eeeeecd5eeeef2d5eeeef7d5fbfbfdcff7f7f8d0f6f6f2d1f4f4efd2f6f6f1d1f8f8f2d0f6f6f2d1f3f3eed2f0f0ead3f0f0edd4f0f0f2d3f1f1f8d3fbfbfdcff7f7f9d0f3f3f4d2f2f2f2d3f3f3f3d2f5f5f5d1f6f6f4d1f3f3f0d2f0f0ecd3f1f1eed3f3f3f3d2f4f4f8d2fbfbfecff6f6fad1f1f1f6d3eeeef4d4f1f1f6d3f3f3f8d2f4f4f7d2f3f3f2d2f2f2eed3f3f3f0d2f5f5f4d1f7f7f9d0fbfbfecff4f4fbd2f0f0f7d4ededf6d5efeff7d4f2f2f9d2f3f3f8d2f3f3f2d2f2f2eed3f4f4f0d2f7f7f4d0f9f9f9cffbfbffcff4f4fcd2ececfad5e9e9f8d6ececfad5f0f0fcd4f2f2fad2f3f3f4d2f4f4efd2f7f7f1d0f9f9f5cffcfcfacefbfbffcff2f2fdd2ebebfcd6e6e6fbd8eaeafdd6eeeeffd5f1f1fdd3f3f3f7d2f5f5f0d1f8f8f2d0fcfcf7cefffffbcc" },
        .{ .w = 12, .h = 10, .block = "031a508ac405248e7dcbb6a97580f840", .want = "090909ad090909ad0a0a0aad0a0a0aad090909ad080808ab6c6c6c33545454c3545454c2565656c1575757c00505050d090909ad090909ad090909ad090909ad090909ad6a6a6a35575757c0555555c2555555c1565656c16b6b6b346b6b6b35696969386969693869696938696969386a6a6a37080808ac585858bf565656c1565656c1565656c06b6b6b356a6a6a35696969386969693869696938090909ad090909ac080808ab575757c0565656c1565656c1575757c06b6b6b356a6a6a356969693869696938090909ad090909ac080808ac595959be585858bf575757c0575757c06b6b6b346b6b6b356a6a6a35696969390a0a0aad090909ad090909ac090909ac595959be595959be575757c0585858bf6b6b6b356b6b6b356a6a6a360a0a0aae0a0a0aad090909ad090909ac080808ac595959be595959be585858bf585858be6a6a6a356a6a6a366a6a6a360a0a0aae0a0a0aad090909ac090909ac080808ac595959be595959be595959be6a6a6a366a6a6a366a6a6a36080808ac0a0a0aae0a0a0aad090909ac080808ac595959be595959be595959bd595959bd6a6a6a366a6a6a36080808ac080808ac0b0b0bae0a0a0aad090909ac080808ac585858be595959be5a5a5abd5a5a5abd69696937090909ac080808ac080808ac" },
        .{ .w = 12, .h = 12, .block = "1721f925d9e2f5e372e1bca8b3d8fc2e", .want = "be967affbd987bffbd977bffbd987cffbd987cffbe9579ffbd987bffbd987cffbe9478ffbe9377ffbe967affbe9276ffbe967affbd977bffbe977bffbd987bffbd987bffbe9579ffbd977bffbd987cffbe9478ffbe9377ffbe967affbe9376ffbe967affbd977bffbe967affbe977bffbd977bffbe9679ffbe967affbd987cffbe9478ffbe9377ffbe967affbe9377ffbe977affbe977bffbe967affbe977affbd977bffbe967affbe967affbd987cffbe9478ffbe9377ffbe967affbe9478ffbe977bffbe967affbe9679ffbe967affbd977bffbe967affbe967affbd987cffbe9478ffbe9377ffbe9579ffbe9579ffbd977bffbe967affbe9579ffbe9679ffbe977bffbe977bffbe967affbd987bffbe9478ffbe9376ffbe9579ffbe9579ffbd987bffbe967affbe9579ffbe9579ffbe967affbe977affbe9579ffbd987cffbe9478ffbe9376ffbe9579ffbe967affbd987cffbe967affbe9478ffbe9579ffbe967affbe977bffbe9578ffbd987cffbe9478ffbe9276ffbe9579ffbe967affbd987cffbe9579ffbe9478ffbe9478ffbe9679ffbd977bffbe9478ffbd977bffbe9478ffbe9276ffbe9578ffbd977bffbd987cffbe9579ffbe9377ffbe9477ffbe9579ffbd987cffbe9478ffbd987bffbe9478ffbe9276ffbe9478ffbd987cffbd997dffbe9579ffbe9377ffbe9377ffbe9579ffbd987cffbe9377ffbd977bffbe9578ffbe9276ffbe9578ffbd997dffbd997dffbe9478ffbe9376ffbe9377ffbe9579ffbd997dffbe9377ffbd977bffbe9578ffbe9276ffbe9478ffbd997dff" },
        .{ .w = 12, .h = 12, .block = "1d06bdbcfb86ce8433a56d670fbf9d32", .want = "6774baff6d75baff7b77baff8178baff8e79baff957abaffa27cbaffa97dbaffb67fbaffbc80baffca82baffd083baff8e7cbaff957cbaff9c7cbaff9c7cbaffa07cbaffa77dbaffad7dbaffb47ebaffba7ebaffb87dbaffbf7dbaffc57ebaffbc84baffbc83baffba81baffba81baffb87fbaffb87ebaffbc7ebaffbc7dbaffba7cbaffba7bbaffb879baffb879baffbf85baffbc84baffba83baffb882baffb680baffb480baffb27ebaffaf7dbaffad7cbaffab7bbaffa97abaffa779baffb885baffb684baffb483baffaf82baffab81baffa980baffa77ebaffa27ebaff9e7dbaff9c7cbaff997abaff957abaffb484baffb283baffab82baffa781baffa080baff9e80baff997ebaff957ebaff917dbaff8e7cbaff887bbaff867abaffad82baffa982baffa281baff9e80baff957fbaff937ebaff8a7ebaff887dbaff7f7cbaff7d7cbaff747abaff727abaffaf81baffab81baffa081baff9c81baff9380baff917fbaff8680baff817fbaff787ebaff747ebaff697ebaff657dbaffba82baffb483baffa983baffa283baff9783baff9383baff8684baff8383baff7685baff7284baff6784baff6085baffc383baffbc83baffaf84baffa985baff9c86baff9586baff9386baff8c86baff7f87baff7888baff6b89baff658abaffc383baffc582baffc181baffba82baffb682baffb881baffb680baffb87fbaffb47fbaffad80baffa97fbaffab7ebaffc383baffc582baffca80baffcc7fbaffd07dbaffd27cbaffd97abaffdb79baffe078baffe277baffe675baffe874baff" },
        .{ .w = 12, .h = 12, .block = "0ae9cda707e224d73b2c007fcfb82729", .want = "8e1c381c565657005c5b5f015e5d61026462690366646c036c6974058e215b4a74707f07767281077c7889087e798c0976728107787484077e798c09827d920a8681970a8a849c0b8f88a20c8e298b8a978fac0e9b92b20fa198ba10a39abc116462690366646c036c6974056e6b770574707f07767281077c7889087e798c09847f940a8681970a8c869f0c8f88a20c8e246b5f7c7889088e26756e8e2678718e27807c8e28837f8e298b8a8e2a8e8e8e2b96988e2b989c8e2da0a68e2da3aa8e2c9ea3a39abc118e2eabb58e2faeb88e31b8c78e31bbca8e32c3d58e34cbdfc7baed198e36d6ee8e37e1fc8e38e3ff8e257066847f940a8f88a20c8e2a8e8e8e2c9b9f8e2da3aa8e2ea6ae8e2faeb8b7abd7158e32c3d58e35d1e78e36d9f18e2570667c788908767281078e2363558e2365588e2363558e215b4a8e21584666646c036c6974058e20503c8e1f4d388e33c6d8b7abd715ada3ca13a59bbf118e2a8e8e8e298b8a8e26756e8e246b5f6e6b770566646c038e1d422a8e1c381c8e38e3ffd5c6ff1ccdbff51ac5b8ea188e32c3d58e32c3d58e31b8c78e31b8c7ada3ca13a59bbf119d94b40f8e2b989c8e34cee3c5b8ea18c7baed19cbbdf219cbbdf2198e36d9f18e36d9f18e36dbf5d3c4fd1bd3c4fd1bd5c6ff1c8e38e3ff8e30b6c3b5aad515b9adda15bbafdd16c1b4e5178e34cbdf8e34cee38e35d1e7cdbff51acfc1f71ad3c4fd1bd5c6ff1c8e38e3ffd5c6ff1cd5c6ff1cd5c6ff1cd5c6ff1cd5c6ff1c8e38e3ff8e38e3ffd5c6ff1cd5c6ff1cd5c6ff1cd5c6ff1c" },
        .{ .w = 12, .h = 12, .block = "0dcf79744cae5b72c6aa5f285e609220", .want = "887178df887178df867076df846e74de826d73de826d73de806b71dd806b71dd7f6a70dd7d686edc7b676cdc7b676cdc43263b1d43263b1d42263b2041253a2041253a23402539263d23371d3d23361d3c2235203c2235233b2235263b223526472940334729403344273d2a44273c2d43263b3043263b303f24382a3f24382a3e23372d3e23372d3a2134263a213426a0858dd89e848bd8977e85d9957c83d98d767dda8c747bda8a7379da826d73db826d73db806b71db79656bdc776469dcab8f97d5a98d95d4a2878fd69a8188d7997f86d7917980d88f787ed8887178d9806b71db7f6a70db776469dc756267dcb1939cd2af929ad2a78c93d3a0858dd5997f86d7977e85d78f787ed88d767dd8867076d97f6a70db756267dc756267dcbc9ca5cfb4969fd0ad9098d2ab8f97d1a48890d39c828ad5937b82d68c747bd8846e74d9846e74d97b676cda736066dcc1a1aacdba9ba4ceb2959dd0ab8f97d1a2878fd3a2878fd3937b82d6937b82d6846e74d9826d73d97b676cda736066dcceacb6c9c7a6afcbbe9ea7ccb698a1cea78c93d1a78c93d1997f86d4917980d6887178d7806b71d979656bda725f64dcd4b0bbc8ccaab4c9c3a3accabc9ca5ccad9098cfa58a92d19e848bd2977e85d4887178d7806b71d9776469da705d63dcdfbac4c4d7b3bec5c9a7b1c9c1a1aacab2959dcdab8f97cfa2878fd09a8188d28c747bd5846e74d7756267da6e5c61dce4bec9c2ddb8c3c3ceacb6c7c7a6afc8b899a2ccb1939ccda2878fd09a8188d28c747bd5846e74d7756267da6e5c61dc" },
        .{ .w = 12, .h = 12, .block = "829127b44376238237a596baa894419b", .want = "0c0c00a20f0f00af111100b90e0e00ab0e0e00ab141400c5151500cc375d4ab6274334cb16251de3121f18e8121f18e80d0d00a30f0f00ae111100b70f0f00ad0f0f00ac3b644fb03f6b54ab355947b9253f31ce17281fe1122019e7122019e70d0d00a60f0f00ae101000b52a4839c72a4839c73b644fb03c6550af325442bd243d30d0192b21df15241ce415241ce40e0e00a92c4b3bc52e4f3ec12b493ac62b493ac63a634eb13b644fb0305140bf253f31ce1a2d23dd16251de316251de3294537c92c4b3bc52c4b3bc52b493ac62e4d3dc3385f4bb4385f4bb42b493ac621382cd4192b21df182920e0182920e02a4839c72b493ac62b493ac62a4839c72e4f3ec139604cb3375d4ab62a4738c822392dd31a2d23dd192b21df192b21df2c4b3bc52b493ac62b493ac62c4b3bc52e4f3ec1375d4ab6355947b9264133cc1e3328d81c3025da1b2f24db1b2f24db2e4d3dc32a4839c72a4839c72b493ac62f503fc0365c49b7335744bb243d30d01e3429d71e3328d81c3025da1c3025da305140bf2a4839c7284435ca2e4d3dc3325442bd365c49b7315341be1f352ad61e3328d81f352ad61e3429d71e3429d7315341be2b493ac6274334cb2c4b3bc5335744bb355947b9305140bf1e3328d81b2f24db1d3127d91f352ad61f352ad6335744bb2b493ac6253f31ce2c4b3bc5335744bb355947b92d4c3cc41a2d23dd1a2d23dd1f352ad622392dd322392dd3345845ba2a4839c7233c2fd12e4d3dc3345845ba345845ba2b493ac6182920e0182920e020372bd5223b2ed2223b2ed2" },
        .{ .w = 12, .h = 12, .block = "8a54a110bb5142ab62a248dba4ee6b66", .want = "e3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffeddaedffeddaedffeddaedffeddaedffeddaedffeddaedffe1dfe1ffe1dfe1ffe1dfe1ffe1e0e1ffe0e0e0ffe0e0e0ffe0e1e0ffe0e1e0ffe0e1e0ffe0e2e0ffdfe2dfffdfe2dffff5daf5fff4dcf4fff2def2fff2def2fff1e1f1fff1e3f1ffefe5efffeee8eeffedeaedffedeaedffebedebffeaefeafff8daf8fff8daf8fff9d9f9fff9d9f9fff9d9f9fff9d9f9fffbd7fbfffbd7fbfffbd7fbfffbd7fbfffcd6fcfffcd6fcffdcdadcffddd9ddffe0d6e0ffe1d5e1ffe3d3e3ffe4d2e4ffe6d1e6ffe7cfe7ffeacdeaffeacceaffedcaedffeec8eeffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3eae3ffe1eae1ffe3dfe3fff6e0f6fff2e2f2fff1e2f1ffede3edffebe3ebffe7e6e7ffe6e6e6ffe2e7e2ffe0e8e0ffdceadcffdaeadaffe1dce1ffe1dce1ffe1dce1ffe0dce0ffe0dce0ffe0dce0ffe0dce0ffdfdcdfffdfdcdfffdfdcdfffdfdcdfffd9c8d9ffdfdedfffdfdedfffdfdedfffdfdedfffdededeffdededeffdededeffdededeffdddeddffdddeddffdddeddffdddeddffe4dae4ffe3dae3ffdfdadfffdddaddffdadadaffd8dad8ffd4dad4ffd2dad2ffcedaceffcddacdffcadacaffc7dac7ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffe3e3e3ffdae1daffdae3daffdae8daffdaeadaffdaefdaffdaf1daffdaf6daffdaf8daffdafddaffdaffdaff" },
        .{ .w = 12, .h = 12, .block = "c139e63c5181cca986f8cb0bf1078db8", .want = "94949494575757c92e2e2eed5d5d5dff0d0d0dff0d0d0dff0d0d0dff0d0d0dff5d5d5dffc9c9c9ffe4e4e4ffe4e4e4ff434343ff575757c94a4a4ad5787878ff434343ff434343ff434343ff434343ff5d5d5dff939393ffaeaeaeffaeaeaeff868686ff787878ff5e5e5ec3868686ff868686ff868686ff868686ff868686ff868686ff6b6b6bff3939392f656565bdbcbcbcff787878ff797979ac868686ffbcbcbcffbcbcbcff4040402a4040402a3b3b3b2d373737312d2d2de4808080a6e4e4e4ff6b6b6bff8d8d8d9a979797e4f2f2f2e44343432843434328434343283c3c3c2d2d2d2de40f0f0fe40f0f0fe4f2f2f2e46a6a6ae48d8d8d9a979797e4f2f2f2e44343432843434328f2f2f2e4b6b6b6e46a6a6ae45b5b5be45b5b5be4f2f2f2e46a6a6ae48d8d8d9a979797e4f2f2f2e443434328f2f2f2e4f2f2f2e4d4d4d4e4a7a7a7e4979797e4979797e4f2f2f2e46a6a6ae40f0f0fe4979797e443434328f2f2f2e4f2f2f2e4f2f2f2e4f2f2f2e4e3e3e3e4e3e3e3e4e3e3e3e44040402a3838383033333334787878ffbcbcbcffbcbcbcff3c3c3ce13c3c3ce13c3c3ce13c3c3ce13c3c3ce13c3c3ce13b3b3b2d363636318d8d8d9a5d5d5dff868686ff868686ff868686ff575757c9575757c9575757c9575757c9575757c936363631878787a094949494282828ff434343ff434343ff434343ff434343ff797979ac797979ac797979ac797979ac9494949494949494949494940d0d0dff0d0d0dff0d0d0dff0d0d0dff0d0d0dff0d0d0dff949494949494949494949494" },
        .{ .w = 12, .h = 12, .block = "043f3408d18ef8d4a84d629e76067e86", .want = "ffffff338f8f8f33101010330000003300000033000000330000003300000033666666666c6c6c609f9f9f2ccccccc00999999996c6c6cc6393939f9333333ff333333ff464646ec6c6c6cc6bfbfbf33b3b3b319b3b3b319bfbfbf0ccccccc0099999999808080b3666666cc606060d3606060d3606060d36c6c6cc68f8f8f339f9f9f2c9f9f9f2c9f9f9f2c9f9f9f2c868686ac868686ac868686ac868686ac868686ac797979b9505050333030303379797953797979536c6c6c6066666666393939f9393939f9393939f9393939f9393939f950505033afafaf33efefef33c6c6c606bfbfbf0c9393933966666666333333ff4c4c4ce66c6c6cc6737373bf737373bfafafaf33dfdfdf33dfdfdf33b3b3b3338c8c8c339f9f9f2ca6a6a62680808033606060d36c6c6cc6808080b3f3f3f333dfdfdf33afafaf33808080336666663340404033a6a6a633ffffff33ffffff33a6a6a633404040f38c8c8c33d9d9d933cccccc3366666633000000333333333340404033a6a6a633ffffff33999999999393939f868686acdfdfdf33efefef33bfbfbf334040403300000033666666666c6c6c609f9f9f2ccccccc0099999999808080b38080803370707033707070335050503320202033202020338c8c8c40999999339999993393939339808080b38f8f8f33505050332020203310101033000000330000003330303033a6a6a626c6c6c6069f9f9f2c8080804c333333ff70707033efefef339f9f9f3330303033000000330000003330303033a6a6a626cccccc00cccccc00cccccc00" },
        .{ .w = 12, .h = 12, .block = "fce50823f7f518c80bd70a63903f8484", .want = "d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84d7633f84" },
    };

    for (vectors, 0..) |v, vi| {
        var block: [16]u8 = undefined;
        for (0..16) |i| {
            block[i] = try std.fmt.parseInt(u8, v.block[i * 2 ..][0..2], 16);
        }
        const size: BlockSize = .{ .width = v.w, .height = v.h };
        for (0..v.h) |y| {
            for (0..v.w) |x| {
                const got = texel(&block, size, @intCast(x), @intCast(y)) orelse {
                    std.debug.print("vector {d} ({d}x{d}) was refused at {d},{d}\n", .{ vi, v.w, v.h, x, y });
                    return error.TestUnexpectedResult;
                };
                const at = (y * v.w + x) * 8;
                var want: [4]u8 = undefined;
                for (0..4) |c| {
                    want[c] = try std.fmt.parseInt(u8, v.want[at + c * 2 ..][0..2], 16);
                }
                if (!std.mem.eql(u8, &got, &want)) {
                    std.debug.print(
                        "vector {d} ({d}x{d}) at {d},{d}: got {x:0>2}{x:0>2}{x:0>2}{x:0>2}, the reference says {x:0>2}{x:0>2}{x:0>2}{x:0>2}\n",
                        .{ vi, v.w, v.h, x, y, got[0], got[1], got[2], got[3], want[0], want[1], want[2], want[3] },
                    );
                    return error.TestUnexpectedResult;
                }
            }
        }
    }
}
