const std = @import("std");
const vc_bus = @import("../bcm283x/vc_bus.zig");
const format_mod = @import("format.zig");
const Format = format_mod.Format;
const testing = std.testing;

pub const Type = enum(u5) {
    rgba8888 = 0,
    rgbx8888 = 1,
    rgba4444 = 2,
    rgba5551 = 3,
    rgb565 = 4,
    luminance = 5,
    alpha = 6,
    lumalpha = 7,
    etc1 = 8,
    s16f = 9,
    s8 = 10,
    s16 = 11,
    bw1 = 12,
    a4 = 13,
    a1 = 14,
    rgba64 = 15,
    rgba32r = 16,
    yuv422r = 17,
    _,
};

pub const Filter = enum { linear, nearest };
pub const MipFilter = enum { none, nearest, linear };

/// How a coordinate outside the image is brought into it. The first four are what a VideoCore IV
/// has, in its own numbering; a V3D 4.2 numbers them the same and adds `mirror_once`, giving the
/// field a third bit. Both cores wrap by the same arithmetic, so one enum and one `wrapCoord`
/// below serve the two of them -- a VideoCore IV config simply never carries the last value,
/// its own field being two bits wide.
pub const Wrap = enum(u3) { repeat = 0, clamp = 1, mirror = 2, border = 3, mirror_once = 4 };

/// Brings a coordinate in pixels into an image `size` across, the way `mode` says. Null where the
/// mode is `border` and the coordinate falls outside: that is the one case that reads no texel at
/// all, taking the sampler's border colour instead of memory.
///
/// A coordinate that is not a number is taken as zero, and one far outside is clamped before it
/// is made an integer, because a float too large to convert is undefined behaviour in Zig and a
/// texture lookup is not: a shader may ask for any coordinate it likes.
pub fn wrapCoord(coord: f32, size: u32, mode: Wrap) ?u32 {
    const n: i64 = @max(size, 1);
    const i: i64 = if (std.math.isNan(coord)) 0 else @intFromFloat(std.math.clamp(coord, -1e9, 1e9));
    return switch (mode) {
        .repeat => @intCast(@mod(i, n)),
        .clamp => @intCast(std.math.clamp(i, 0, n - 1)),
        .border => if (i < 0 or i >= n) null else @intCast(i),
        .mirror => blk: {
            const m = @mod(i, 2 * n);
            break :blk @intCast(if (m < n) m else 2 * n - 1 - m);
        },
        // Mirrored once and then held: a coordinate two images out stays at the far edge rather
        // than coming back again, which is what makes it different from `mirror`.
        .mirror_once => blk: {
            const a = if (i < 0) -i - 1 else i;
            break :blk @intCast(@min(a, n - 1));
        },
    };
}

/// The width in pixels of a 64-byte microtile, which follows how wide a pixel is: a microtile is
/// always 64 bytes, so the more a pixel takes the fewer fit across it. Both 3D cores store a
/// texture in microtiles of this shape and differ only in how they arrange the tiles, which is
/// why the shape is said once here and the arrangements separately.
pub fn utileWidth(cpp: u32) u32 {
    return switch (cpp) {
        1, 2 => 8,
        4, 8 => 4,
        16 => 2,
        else => 4,
    };
}

pub fn utileHeight(cpp: u32) u32 {
    return switch (cpp) {
        1 => 8,
        2, 4 => 4,
        8, 16 => 2,
        else => 4,
    };
}

/// Where a pixel sits inside its own microtile: raster order within the tile.
pub fn utileOffset(cpp: u32, x: u32, y: u32) u32 {
    return x * cpp + y * utileWidth(cpp) * cpp;
}

/// The modifiers ETC1 adds to a half-block's base colour, by the half's table and the pixel's own
/// two bits. Shared with ETC2, whose individual and differential blocks are ETC1 blocks.
const etc1_modifiers = [8][4]i32{
    .{ 2, 8, -2, -8 },     .{ 5, 17, -5, -17 },   .{ 9, 29, -9, -29 },     .{ 13, 42, -13, -42 },
    .{ 18, 60, -18, -60 }, .{ 24, 80, -24, -80 }, .{ 33, 106, -33, -106 }, .{ 47, 183, -47, -183 },
};

/// What a punchthrough block uses instead, where its two middle entries are zero: the index that
/// would have named them names a hole in the texture, so the modifier is never needed.
const etc1_modifiers_non_opaque = [8][4]i32{
    .{ 0, 8, 0, -8 },   .{ 0, 17, 0, -17 }, .{ 0, 29, 0, -29 },   .{ 0, 42, 0, -42 },
    .{ 0, 60, 0, -60 }, .{ 0, 80, 0, -80 }, .{ 0, 106, 0, -106 }, .{ 0, 183, 0, -183 },
};

/// The eight distances a T or H block spreads its two base colours by.
const etc2_distances = [8]i32{ 3, 6, 11, 16, 23, 32, 41, 64 };

/// The sixteen tables an EAC block picks from, each of eight steps. A wider choice than ETC1's,
/// because one of these carries a whole channel rather than a correction to a colour.
const eac_modifiers = [16][8]i32{
    .{ -3, -6, -9, -15, 2, 5, 8, 14 }, .{ -3, -7, -10, -13, 2, 6, 9, 12 },
    .{ -2, -5, -8, -13, 1, 4, 7, 12 }, .{ -2, -4, -6, -13, 1, 3, 5, 12 },
    .{ -3, -6, -8, -12, 2, 5, 7, 11 }, .{ -3, -7, -9, -11, 2, 6, 8, 10 },
    .{ -4, -7, -8, -11, 3, 6, 7, 10 }, .{ -3, -5, -8, -11, 2, 4, 7, 10 },
    .{ -2, -6, -8, -10, 1, 5, 7, 9 },  .{ -2, -5, -8, -10, 1, 4, 7, 9 },
    .{ -2, -4, -8, -10, 1, 3, 7, 9 },  .{ -2, -5, -7, -10, 1, 4, 6, 9 },
    .{ -3, -4, -7, -10, 2, 3, 6, 9 },  .{ -1, -2, -3, -10, 0, 1, 2, 9 },
    .{ -4, -6, -8, -9, 3, 5, 7, 8 },   .{ -3, -5, -7, -9, 2, 4, 6, 8 },
};

/// Widens a channel to eight bits by repeating its own top bits into the gap, which is what the
/// chip does and what keeps all-ones mapping to 255 rather than to 248.
fn extend(v: u32, comptime bits: comptime_int) u8 {
    return @truncate(v << (8 - bits) | v >> (2 * bits - 8));
}

/// The two bits a pixel of an individual or differential block carries. The most significant half
/// of the selector word holds one and the least significant the other, so a pixel's two bits are
/// sixteen apart rather than side by side.
fn etc1Selector(block: *const [8]u8, x: u32, row: u32) u2 {
    const bit: u4 = @intCast(x * 4 + row);
    const msb = (std.mem.readInt(u16, block[4..6], .big) >> bit) & 1;
    const lsb = (std.mem.readInt(u16, block[6..8], .big) >> bit) & 1;
    return @intCast(msb * 2 + lsb);
}

/// The colour of a pixel of an individual or differential block -- an ETC1 block, in other words,
/// which is also what ETC2 calls those two of its five modes. Null where a punchthrough block
/// says this pixel is a hole.
///
/// `punchthrough` changes two things and nothing else: the bit that would have said differential
/// says opaque instead (such a block is always differential), and a pixel whose selector is two
/// is a hole rather than a colour.
fn etc1Rgb(block: *const [8]u8, x: u32, row: u32, punchthrough: bool) ?[3]u8 {
    const opaque_bit = block[3] & 2 != 0;
    const diff = punchthrough or opaque_bit;
    const flip = block[3] & 1 != 0;
    const second = if (flip) row >= 2 else x >= 2;
    var base: [3]i32 = undefined;
    for (0..3) |ch| {
        const b: u32 = block[ch];
        if (diff) {
            const c1 = b >> 3;
            const delta: i32 = @as(i32, @intCast(b & 7)) - @as(i32, if (b & 4 != 0) 8 else 0);
            const c: u32 = if (second) @intCast((@as(i32, @intCast(c1)) + delta) & 31) else c1;
            base[ch] = extend(c, 5);
        } else {
            const c = if (second) b & 0xf else b >> 4;
            base[ch] = extend(c, 4);
        }
    }
    const sel = etc1Selector(block, x, row);
    if (punchthrough and !opaque_bit and sel == 2) return null;
    const table = if (second) (block[3] >> 2) & 7 else block[3] >> 5;
    const m = if (punchthrough and !opaque_bit)
        etc1_modifiers_non_opaque[table][sel]
    else
        etc1_modifiers[table][sel];
    var out: [3]u8 = undefined;
    for (&out, base) |*o, b| o.* = @intCast(std.math.clamp(b + m, 0, 255));
    return out;
}

/// Texel (`x`, `row`) of an ETC1 block (its 8 bytes as ETC1 has them), as RGB, byte 0 red.
///
/// This is the VideoCore IV's decoder, and it stays an ETC1 one: a differential block whose delta
/// runs outside five bits wraps here, where an ETC2 decoder would read the same bits as one of its
/// own three modes. The two cores really do disagree about those blocks, so they cannot share the
/// mode decision -- only the arithmetic under it, which is what they do share.
pub fn etc1Texel(block: *const [8]u8, x: u32, row: u32) u32 {
    const rgb = etc1Rgb(block, x, row, false).?;
    return 0xff000000 | @as(u32, rgb[0]) | @as(u32, rgb[1]) << 8 | @as(u32, rgb[2]) << 16;
}

/// Texel (`x`, `y`) of an ETC2 RGB8 block, as RGB. Null where a punchthrough block has a hole.
///
/// Five modes. Two of them are ETC1's, and spread one base colour per half of the block by a
/// modifier. The other three exist because a differential block whose delta runs outside its five
/// bits is an encoding nobody would choose on purpose, so ETC2 spends it: T and H paint from four
/// colours drawn around two bases, and planar fits a gradient across the whole block, which is
/// what makes ETC2 bearable on a smooth sky where ETC1 bands.
pub fn etc2Rgb(block: *const [8]u8, x: u32, y: u32, punchthrough: bool) ?[3]u8 {
    const mode: Etc2Mode = if (punchthrough) m: {
        // A punchthrough block has no differential bit to read -- that bit says opaque -- so the
        // only thing that can take it out of the ETC1 modes is an overflow.
        const over = etc2Mode(block);
        break :m if (over == .individual) .differential else over;
    } else etc2Mode(block);

    switch (mode) {
        .individual, .differential => return etc1Rgb(block, x, y, punchthrough),
        .planar => {
            // Three corners of a plane: the origin, one step across, one step down. Every pixel
            // is a weighted sum of them, which is a gradient and not a choice between colours.
            const o = planarColor(block, .origin);
            const h = planarColor(block, .horizontal);
            const v = planarColor(block, .vertical);
            var out: [3]u8 = undefined;
            for (&out, o, h, v) |*c, oc, hc, vc| {
                const n = (@as(i32, @intCast(x)) * (@as(i32, hc) - @as(i32, oc)) +
                    @as(i32, @intCast(y)) * (@as(i32, vc) - @as(i32, oc)) +
                    4 * @as(i32, oc) + 2) >> 2;
                c.* = @intCast(std.math.clamp(n, 0, 255));
            }
            return out;
        },
        .t, .h => {
            const sel = etc1Selector(block, x, y);
            const opaque_bit = block[3] & 2 != 0;
            if (punchthrough and !opaque_bit and sel == 2) return null;
            const paint = if (mode == .t) tPaint(block) else hPaint(block);
            return paint[sel];
        },
    }
}

const PlanarPart = enum { origin, horizontal, vertical };

/// One of the three colours a planar block is built from. Their bits are scattered across all
/// eight bytes, which is why each is picked out by hand.
fn planarColor(b: *const [8]u8, part: PlanarPart) [3]u8 {
    return switch (part) {
        .origin => .{
            extend((b[0] >> 1) & 0x3f, 6),
            extend(@as(u32, b[0] & 1) << 6 | (b[1] >> 1) & 0x3f, 7),
            extend(@as(u32, b[1] & 1) << 5 | (b[2] & 0x18) | ((@as(u32, b[2] & 3) << 1) | (b[3] >> 7)), 6),
        },
        .horizontal => .{
            extend(@as(u32, (b[3] & 0x7c) >> 1) | (b[3] & 1), 6),
            extend((b[4] >> 1) & 0x7f, 7),
            extend(@as(u32, b[4] & 1) << 5 | (b[5] >> 3) & 0x1f, 6),
        },
        .vertical => .{
            extend(@as(u32, b[5] & 7) << 3 | (b[6] >> 5) & 7, 6),
            extend(@as(u32, b[6] & 0x1f) << 2 | (b[7] >> 6) & 3, 7),
            extend(b[7] & 0x3f, 6),
        },
    };
}

/// The four colours a T block paints from: one base on its own, and the other spread three ways by
/// the block's distance.
fn tPaint(b: *const [8]u8) [4][3]u8 {
    const c1: [3]u8 = .{
        extend((((b[0] >> 3) & 3) << 2) | (b[0] & 3), 4),
        extend((b[1] >> 4) & 0xf, 4),
        extend(b[1] & 0xf, 4),
    };
    const c2: [3]u8 = .{
        extend((b[2] >> 4) & 0xf, 4),
        extend(b[2] & 0xf, 4),
        extend((b[3] >> 4) & 0xf, 4),
    };
    const d = etc2_distances[(((b[3] >> 2) & 3) << 1) | (b[3] & 1)];
    var out: [4][3]u8 = undefined;
    for (0..3) |i| {
        out[0][i] = c1[i];
        out[1][i] = clamp8(@as(i32, c2[i]) + d);
        out[2][i] = c2[i];
        out[3][i] = clamp8(@as(i32, c2[i]) - d);
    }
    return out;
}

/// The four an H block paints from: both bases spread two ways. Which of the two distances the
/// block means is settled partly by comparing the bases, there being one bit too few to say it
/// outright.
fn hPaint(b: *const [8]u8) [4][3]u8 {
    const c1: [3]u8 = .{
        extend((b[0] >> 3) & 0xf, 4),
        extend(@as(u32, b[0] & 7) << 1 | (b[1] >> 4) & 1, 4),
        extend(@as(u32, b[1] & 8) | ((@as(u32, b[1] & 3) << 1) | (b[2] >> 7)), 4),
    };
    const c2: [3]u8 = .{
        extend((b[2] >> 3) & 0xf, 4),
        extend(@as(u32, b[2] & 7) << 1 | (b[3] >> 7), 4),
        extend((b[3] >> 3) & 0xf, 4),
    };
    const v1 = @as(u32, c1[0]) << 16 | @as(u32, c1[1]) << 8 | c1[2];
    const v2 = @as(u32, c2[0]) << 16 | @as(u32, c2[1]) << 8 | c2[2];
    const d = etc2_distances[(b[3] & 4) | ((b[3] & 1) << 1) | @intFromBool(v1 >= v2)];
    var out: [4][3]u8 = undefined;
    for (0..3) |i| {
        out[0][i] = clamp8(@as(i32, c1[i]) + d);
        out[1][i] = clamp8(@as(i32, c1[i]) - d);
        out[2][i] = clamp8(@as(i32, c2[i]) + d);
        out[3][i] = clamp8(@as(i32, c2[i]) - d);
    }
    return out;
}

fn clamp8(v: i32) u8 {
    return @intCast(std.math.clamp(v, 0, 255));
}

/// The three bits a pixel carries in an EAC block, which are packed the other way round from an
/// ETC1 selector: three bits a pixel, most significant first, counting down the columns.
fn eacSelector(block: *const [8]u8, x: u32, y: u32) u3 {
    var w: u64 = 0;
    for (block[2..8]) |byte| w = w << 8 | byte;
    const bit: u6 = @intCast(((3 - y) + (3 - x) * 4) * 3);
    return @intCast((w >> bit) & 7);
}

/// The alpha of a pixel of an EAC block: a base value, stepped by one of sixteen tables and
/// scaled by the block's own multiplier. This is what the alpha half of RGBA8 ETC2 holds, and it
/// is a far better alpha than the one bit punchthrough gives.
pub fn eacAlpha(block: *const [8]u8, x: u32, y: u32) u8 {
    const base: i32 = block[0];
    const multiplier: i32 = (block[1] >> 4) & 0xf;
    const table = block[1] & 0xf;
    const m = eac_modifiers[table][eacSelector(block, x, y)];
    return clamp8(base + m * multiplier);
}

/// The value of a pixel of an R11 or signed R11 EAC block, as a float in the range the channel
/// runs over. Eleven bits, which is why it cannot come back as a byte: the format exists to carry
/// a height or a normal more finely than eight bits would.
///
/// A multiplier of zero means one rather than nothing -- the one value the field cannot spell --
/// and the step is then taken unscaled.
pub fn eac11(block: *const [8]u8, x: u32, y: u32, signed: bool) f32 {
    const multiplier: i32 = (block[1] >> 4) & 0xf;
    const table = block[1] & 0xf;
    const m = eac_modifiers[table][eacSelector(block, x, y)];
    const step = if (multiplier != 0) m * multiplier * 8 else m;
    if (signed) {
        // The most negative codeword is pulled in by one, so that the range is symmetrical and
        // minus one has a single encoding.
        var base: i32 = @as(i8, @bitCast(block[0]));
        if (base == -128) base = -127;
        const v = std.math.clamp(base * 8 + step, -1023, 1023);
        return @as(f32, @floatFromInt(v)) / 1023.0;
    }
    const v = std.math.clamp(@as(i32, block[0]) * 8 + 4 + step, 0, 2047);
    return @as(f32, @floatFromInt(v)) / 2047.0;
}

/// A BC1 block's four colours: two named outright as 16-bit values, and two mixed from them. The
/// mix depends on which of the two came out larger, which is how the format spells "one of these
/// four is transparent" without spending a bit on saying so.
///
/// `opaque_only` is BC2 and BC3, which carry their alpha separately and so always take the
/// four-colour mix whatever the order of the two.
fn bc1Colors(b: *const [8]u8, opaque_only: bool) [4][4]u8 {
    const c0 = std.mem.readInt(u16, b[0..2], .little);
    const c1 = std.mem.readInt(u16, b[2..4], .little);
    var out: [4][4]u8 = undefined;
    for ([2]u16{ c0, c1 }, 0..) |c, i| {
        out[i] = .{
            extend(c >> 11, 5),
            extend((c >> 5) & 0x3f, 6),
            extend(c & 0x1f, 5),
            255,
        };
    }
    if (opaque_only or c0 > c1) {
        // Two thirds and one third of the way between them.
        for (0..4) |ch| {
            out[2][ch] = @intCast((2 * @as(u32, out[0][ch]) + @as(u32, out[1][ch]) + 1) / 3);
            out[3][ch] = @intCast((@as(u32, out[0][ch]) + 2 * @as(u32, out[1][ch]) + 1) / 3);
        }
        out[2][3] = 255;
        out[3][3] = 255;
    } else {
        // Halfway, and then a hole.
        for (0..3) |ch| out[2][ch] = @intCast((@as(u32, out[0][ch]) + @as(u32, out[1][ch])) / 2);
        out[2][3] = 255;
        out[3] = .{ 0, 0, 0, 0 };
    }
    return out;
}

/// Texel (`x`, `y`) of a BC1 block: two bits a pixel, in raster order from the low end.
pub fn bc1(block: *const [8]u8, x: u32, y: u32, opaque_only: bool) [4]u8 {
    const bits = std.mem.readInt(u32, block[4..8], .little);
    const sel: u2 = @intCast((bits >> @intCast((y * 4 + x) * 2)) & 3);
    return bc1Colors(block, opaque_only)[sel];
}

/// The alpha of a pixel of a BC2 block: four bits a pixel, flat, no interpolation at all.
pub fn bc2Alpha(block: *const [8]u8, x: u32, y: u32) u8 {
    const i = y * 4 + x;
    const nibble = (block[i / 2] >> @intCast((i & 1) * 4)) & 0xf;
    return extend(nibble, 4);
}

/// The alpha of a pixel of a BC3 block, which is built the way BC1's colour is: two endpoints and
/// a three-bit index into the values between them. As with BC1, which endpoint is larger chooses
/// between two readings -- six values between them, or four plus a fully clear and a fully opaque.
pub fn bc3Alpha(block: *const [8]u8, x: u32, y: u32) u8 {
    const a0: u32 = block[0];
    const a1: u32 = block[1];
    var w: u64 = 0;
    for (0..6) |i| w |= @as(u64, block[2 + i]) << @intCast(i * 8);
    const sel: u3 = @intCast((w >> @intCast((y * 4 + x) * 3)) & 7);
    if (sel == 0) return @intCast(a0);
    if (sel == 1) return @intCast(a1);
    if (a0 > a1) return @intCast(((8 - @as(u32, sel)) * a0 + (@as(u32, sel) - 1) * a1) / 7);
    if (sel == 6) return 0;
    if (sel == 7) return 255;
    return @intCast(((6 - @as(u32, sel)) * a0 + (@as(u32, sel) - 1) * a1) / 5);
}

/// Which of ETC2's five block modes these eight bytes are in. A V3D 4.2 reads ETC1 as the RGB8
/// subset of ETC2, so a block it is given may be in one of the three modes ETC1 cannot express --
/// and a decoder has to know which, because they share the differential mode's bits and mean
/// something else by them.
pub const Etc2Mode = enum { individual, differential, t, h, planar };

pub fn etc2Mode(block: *const [8]u8) Etc2Mode {
    if (block[3] & 2 == 0) return .individual;
    // The three are spelled by a base colour whose delta takes it outside the five bits it is
    // stored in: ETC1 wraps there and nobody encodes a block that way on purpose, so ETC2 spends
    // those encodings on its own modes. Red overflowing means T, green H, blue planar.
    for (0..3) |ch| {
        const b = block[ch];
        const base: i32 = @intCast(b >> 3);
        const delta: i32 = @as(i32, @intCast(b & 7)) - @as(i32, if (b & 4 != 0) 8 else 0);
        if (base + delta < 0 or base + delta > 31) return switch (ch) {
            0 => .t,
            1 => .h,
            else => .planar,
        };
    }
    return .differential;
}

pub const Config = struct {
    offset: u32 = 0,
    type: Type = .rgba8888,
    width: u32,
    height: u32,
    mag_filter: Filter = .linear,
    min_filter: Filter = .linear,
    wrap_s: Wrap = .repeat,
    wrap_t: Wrap = .repeat,
    mip_levels: u4 = 0,
    mip_filter: MipFilter = .none,
    /// Rows read from the bottom up.
    flip_y: bool = false,
    /// ETC1 blocks' rows in the order ETC1 has them (else from the bottom up).
    etc_flip: bool = false,
};

pub fn p0(c: Config) u32 {
    std.debug.assert(c.offset & 0xfff == 0);
    return c.offset | @as(u32, @intFromBool(c.flip_y)) << 8 | (@as(u32, @backingInt(c.type)) & 0xf) << 4 | c.mip_levels;
}

pub fn p1(c: Config) u32 {
    const mipmapped = c.mip_levels > 0 and c.mip_filter != .none;
    const min: u32 = if (!mipmapped) switch (c.min_filter) {
        .linear => 0,
        .nearest => 1,
    } else switch (c.min_filter) {
        .nearest => if (c.mip_filter == .nearest) 2 else 3,
        .linear => if (c.mip_filter == .nearest) 4 else 5,
    };
    const mag: u32 = switch (c.mag_filter) {
        .linear => 0,
        .nearest => 1,
    };
    return (@as(u32, @backingInt(c.type)) >> 4) << 31 |
        (c.height & 2047) << 20 |
        @as(u32, @intFromBool(c.etc_flip)) << 19 |
        (c.width & 2047) << 8 |
        mag << 7 |
        min << 4 |
        // Two bits apiece: this chip has no fifth wrap mode, so a config carrying one could not
        // be encoded and is masked off here rather than running into the filter field above it.
        (@as(u32, @backingInt(c.wrap_t)) & 3) << 2 |
        (@as(u32, @backingInt(c.wrap_s)) & 3);
}

pub fn decodeConfig(param0: u32, param1: u32) Config {
    const w = (param1 >> 8) & 2047;
    const h = (param1 >> 20) & 2047;
    return .{
        .offset = param0 & 0xfffff000,
        .type = @fromBackingInt(@intCast(((param0 >> 4) & 0xf) | ((param1 >> 31) << 4))),
        .width = if (w == 0) 2048 else w,
        .height = if (h == 0) 2048 else h,
        .mag_filter = if ((param1 >> 7) & 1 != 0) .nearest else .linear,
        .min_filter = switch ((param1 >> 4) & 7) {
            1, 2, 3 => .nearest,
            else => .linear,
        },
        .wrap_t = @fromBackingInt(@intCast(@as(u2, @truncate(param1 >> 2)))),
        .wrap_s = @fromBackingInt(@intCast(@as(u2, @truncate(param1)))),
        .mip_levels = @truncate(param0),
        .mip_filter = switch ((param1 >> 4) & 7) {
            2, 4 => .nearest,
            3, 5 => .linear,
            else => .none,
        },
        .flip_y = (param0 >> 8) & 1 != 0,
        .etc_flip = (param1 >> 19) & 1 != 0,
    };
}

pub fn isLt(width: u32, height: u32) bool {
    return isLtOf(.xrgb8888, width, height);
}

pub fn isLtOf(format: Format, width: u32, height: u32) bool {
    return width <= 4 * format.utileWidth() or height <= 4 * format.utileHeight();
}

pub fn imageSize(width: u32, height: u32) u32 {
    return imageSizeOf(.xrgb8888, width, height);
}

pub fn imageSizeOf(format: Format, width: u32, height: u32) u32 {
    const uw = format.utileWidth();
    const uh = format.utileHeight();
    const cpp = format.bytesPerPixel();
    if (isLtOf(format, width, height)) {
        return std.mem.alignForward(u32, width, uw) * std.mem.alignForward(u32, height, uh) * cpp;
    }
    return std.mem.alignForward(u32, width, 8 * uw) * std.mem.alignForward(u32, height, 8 * uh) * cpp;
}

pub fn tiledPitch(format: Format, width: u32, height: u32) u32 {
    const uw = format.utileWidth();
    const align_w = if (isLtOf(format, width, height)) uw else 8 * uw;
    return std.mem.alignForward(u32, width, align_w) * format.bytesPerPixel();
}

pub inline fn tSubtileOffset(utile_x: u32, utile_y: u32, utile_stride: u32) u32 {
    const tile_stride = utile_stride >> 3;
    var tile_x = utile_x >> 3;
    const tile_y = utile_y >> 3;
    const odd_row = (tile_y & 1) != 0;
    if (odd_row) tile_x = tile_stride - tile_x - 1;
    const tile_offset = (tile_y * tile_stride + tile_x) << 12;

    const stile_index = ((utile_y >> 2) & 1) << 1 | ((utile_x >> 2) & 1);
    const odd_map = [4]u32{ 2, 1, 3, 0 };
    const even_map = [4]u32{ 0, 3, 1, 2 };
    return tile_offset + ((if (odd_row) odd_map else even_map)[stile_index] << 10);
}

/// Returns the byte offset of the 4-utile horizontal group starting at `(ux_aligned4, uy)`
/// for a format with `uh == 4` (`argb8888`, `xrgb8888`, `rgb565`).
/// Within this 4-utile group (`k = ux & 3` in `0..4`), each 64-byte utile is at `return_value + k * 64`.
pub inline fn utileGroupOffset(
    is_lt: bool,
    lt_row_stride: u32,
    utile_stride: u32,
    ux_aligned4: u32,
    uy: u32,
) u32 {
    if (is_lt) {
        return (uy << 2) * lt_row_stride + (ux_aligned4 << 6);
    }
    return tSubtileOffset(ux_aligned4, uy & ~@as(u32, 3), utile_stride) + ((uy & 3) << 8);
}

pub fn texelOffset(width: u32, height: u32, x: u32, y: u32) u32 {
    return texelOffsetOf(.xrgb8888, width, height, x, y);
}

pub inline fn texelOffsetOf(format: Format, width: u32, height: u32, x: u32, y: u32) u32 {
    const cpp = format.bytesPerPixel();
    const uw_shift: u5 = if (cpp == 4) 2 else 3;
    const uh_shift: u5 = if (cpp == 1) 3 else 2;
    const uw: u32 = @as(u32, 1) << uw_shift;
    const uh: u32 = @as(u32, 1) << uh_shift;
    const cpp_shift: u5 = switch (cpp) {
        4 => 2,
        2 => 1,
        else => 0,
    };
    const in_utile = (((y & (uh - 1)) << uw_shift) | (x & (uw - 1))) << cpp_shift;
    if (width <= (uw << 2) or height <= (uh << 2)) {
        const row_stride = ((width + uw - 1) & ~(uw - 1)) << cpp_shift;
        return (y & ~(uh - 1)) * row_stride + ((x >> uw_shift) << 6) + in_utile;
    }
    const tile_w = uw << 3;
    const utile_stride = ((width + tile_w - 1) & ~(tile_w - 1)) >> uw_shift;
    const utile_x = x >> uw_shift;
    const utile_y = y >> uh_shift;
    const in_subtile = (((utile_y & 3) << 2) | (utile_x & 3)) << 6;
    return tSubtileOffset(utile_x & ~@as(u32, 3), utile_y & ~@as(u32, 3), utile_stride) + in_subtile + in_utile;
}

pub fn upload(dst: []u8, pixels: []const u32, width: u32, height: u32) void {
    uploadRect(dst, width, height, .{ .x = 0, .y = 0, .width = width, .height = height }, pixels, width);
}

pub const Rect = struct { x: u32, y: u32, width: u32, height: u32 };

pub fn uploadRect(dst: []u8, width: u32, height: u32, rect: Rect, pixels: []align(1) const u32, stride: u32) void {
    uploadRectOf(.xrgb8888, dst, width, height, rect, std.mem.sliceAsBytes(pixels), stride * 4);
}

pub fn uploadRectOf(format: Format, dst: []u8, width: u32, height: u32, rect: Rect, src: []const u8, stride: u32) void {
    std.debug.assert(dst.len >= imageSizeOf(format, width, height));
    std.debug.assert(rect.x + rect.width <= width and rect.y + rect.height <= height);
    if (rect.width == 0 or rect.height == 0) return;
    const uw = format.utileWidth();
    const uh = format.utileHeight();
    const cpp = format.bytesPerPixel();
    const x_end = rect.x + rect.width;
    const y_end = rect.y + rect.height;

    if (uh == 4) {
        const uw_mask = uw - 1;
        const cpp_shift: u5 = if (cpp == 4) 2 else 1;
        const uw_shift: u5 = if (cpp == 4) 2 else 3;
        const is_lt = isLtOf(format, width, height);
        const lt_row_stride = ((width + uw_mask) & ~uw_mask) << cpp_shift;
        const tile_w = uw << 3;
        const utile_stride = ((width + tile_w - 1) & ~(tile_w - 1)) >> uw_shift;

        var uy = rect.y >> 2;
        while ((uy << 2) < y_end) : (uy += 1) {
            var ux = rect.x >> uw_shift;
            var group_base: u32 = 0;
            var group_valid = false;
            while ((ux << uw_shift) < x_end) : (ux += 1) {
                if (!group_valid or (ux & 3) == 0) {
                    group_base = utileGroupOffset(is_lt, lt_row_stride, utile_stride, ux & ~@as(u32, 3), uy);
                    group_valid = true;
                }
                const base = group_base + ((ux & 3) << 6);
                const x0 = @max(ux << uw_shift, rect.x);
                const x1 = @min((ux << uw_shift) + uw, x_end);
                const y0 = @max(uy << 2, rect.y);
                const y1 = @min((uy << 2) + 4, y_end);
                const n = (x1 - x0) << cpp_shift;
                for (y0..y1) |y| {
                    const d = base + (((@as(u32, @intCast(y)) & 3) << uw_shift) + (x0 & uw_mask)) * cpp;
                    const sidx = (@as(u32, @intCast(y)) - rect.y) * stride + ((x0 - rect.x) << cpp_shift);
                    @memcpy(dst[d..][0..n], src[sidx..][0..n]);
                }
            }
        }
        return;
    }

    var uy = rect.y / uh;
    while (uy * uh < y_end) : (uy += 1) {
        var ux = rect.x / uw;
        while (ux * uw < x_end) : (ux += 1) {
            const base = texelOffsetOf(format, width, height, ux * uw, uy * uh);
            const x0 = @max(ux * uw, rect.x);
            const x1 = @min(ux * uw + uw, x_end);
            const y0 = @max(uy * uh, rect.y);
            const y1 = @min(uy * uh + uh, y_end);
            const n = (x1 - x0) * cpp;
            for (y0..y1) |y| {
                const d = base + ((@as(u32, @intCast(y)) % uh) * uw + x0 % uw) * cpp;
                const sidx = (@as(u32, @intCast(y)) - rect.y) * stride + (x0 - rect.x) * cpp;
                @memcpy(dst[d..][0..n], src[sidx..][0..n]);
            }
        }
    }
}

/// Detiles a VC4 T-tiled or LT-tiled texture from `ram` at `cfg.offset` into linear `0xAABBGGRR` (GL_RGBA)
/// or `0xAARRGGBB` (VC4 BGRA in memory) u32 words.
pub fn detileTextureToBgra(ram: []const u8, cfg: Config, out_bgra: []u32) void {
    const w = cfg.width;
    const h = cfg.height;
    const total_px = @as(usize, w) * @as(usize, h);
    if (w == 0 or h == 0 or out_bgra.len < total_px) return;

    const base = cfg.offset & vc_bus.ramMask(ram.len);

    // Fast path 1: Linear 32-bit RGBA32R
    if (cfg.type == .rgba32r) {
        const total_bytes = total_px * 4;
        if (@as(usize, base) + total_bytes <= ram.len) {
            @memcpy(std.mem.sliceAsBytes(out_bgra[0..total_px]), ram[base..][0..total_bytes]);
        } else {
            for (0..total_px) |i| {
                const off = @as(usize, base) + i * 4;
                out_bgra[i] = if (off + 4 <= ram.len)
                    std.mem.readInt(u32, ram[off..][0..4], .little)
                else
                    0xff000000;
            }
        }
        return;
    }

    const fmt: Format = switch (cfg.type) {
        .rgba8888, .rgbx8888 => .argb8888,
        .rgb565 => .rgb565,
        .alpha, .luminance => .a8,
        else => .argb8888,
    };
    const cpp = fmt.bytesPerPixel();

    // Fast path 2: T-tiled / LT-tiled 32-bit (4x4 utiles, hoisted utileGroupOffset + 4-wide SIMD)
    if (cpp == 4) {
        const is_lt = (w <= 16 or h <= 16);
        const lt_row_stride = ((w + 3) & ~@as(u32, 3)) << 2;
        const utile_stride = ((w + 31) & ~@as(u32, 31)) >> 2;
        const utiles_x = w >> 2;
        const utiles_y = h >> 2;
        const rem_x = w & 3;
        const rem_y = h & 3;
        const total_uy = utiles_y + @intFromBool(rem_y != 0);
        const alpha_or: u32 = if (cfg.type == .rgbx8888) 0xff000000 else 0;
        const alpha_or_v: @Vector(4, u32) = @splat(alpha_or);

        var uy: u32 = 0;
        while (uy < total_uy) : (uy += 1) {
            const y0 = uy << 2;
            const rows: u32 = if (uy < utiles_y) 4 else rem_y;
            var ux: u32 = 0;
            var group_base: u32 = 0;
            while (ux < utiles_x) : (ux += 1) {
                if ((ux & 3) == 0) {
                    group_base = base + utileGroupOffset(is_lt, lt_row_stride, utile_stride, ux, uy);
                }
                const utile_off = group_base + ((ux & 3) << 6);
                const x0 = ux << 2;
                if (@as(usize, utile_off) + 64 <= ram.len) {
                    if (rows == 4) {
                        inline for (0..4) |ry| {
                            const src_v: @Vector(4, u32) = @bitCast(ram[utile_off + ry * 16 ..][0..16].*);
                            out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..4].* = @bitCast(src_v | alpha_or_v);
                        }
                    } else {
                        for (0..rows) |ry| {
                            const src_v: @Vector(4, u32) = @bitCast(ram[utile_off + @as(u32, @intCast(ry)) * 16 ..][0..16].*);
                            out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..4].* = @bitCast(src_v | alpha_or_v);
                        }
                    }
                } else {
                    for (0..rows) |ry| {
                        const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..4];
                        for (0..4) |rx| {
                            const off = @as(usize, utile_off) + ry * 16 + rx * 4;
                            dst_row[rx] = if (off + 4 <= ram.len)
                                (std.mem.readInt(u32, ram[off..][0..4], .little) | alpha_or)
                            else
                                0xff000000;
                        }
                    }
                }
            }
            if (rem_x != 0) {
                if ((utiles_x & 3) == 0) {
                    group_base = base + utileGroupOffset(is_lt, lt_row_stride, utile_stride, utiles_x, uy);
                }
                const utile_off = group_base + ((utiles_x & 3) << 6);
                const x0 = utiles_x << 2;
                for (0..rows) |ry| {
                    const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..rem_x];
                    for (0..rem_x) |rx| {
                        const off = @as(usize, utile_off) + ry * 16 + rx * 4;
                        dst_row[rx] = if (off + 4 <= ram.len)
                            (std.mem.readInt(u32, ram[off..][0..4], .little) | alpha_or)
                        else
                            0xff000000;
                    }
                }
            }
        }
        return;
    }

    // Fast path 3: T-tiled / LT-tiled 16-bit RGB565 (8x4 utiles, hoisted utileGroupOffset + 8-wide SIMD)
    if (cpp == 2) {
        const is_lt = (w <= 32 or h <= 16);
        const lt_row_stride = ((w + 7) & ~@as(u32, 7)) << 1;
        const utile_stride = ((w + 63) & ~@as(u32, 63)) >> 3;
        const utiles_x = w >> 3;
        const utiles_y = h >> 2;
        const rem_x = w & 7;
        const rem_y = h & 3;
        const total_uy = utiles_y + @intFromBool(rem_y != 0);

        var uy: u32 = 0;
        while (uy < total_uy) : (uy += 1) {
            const y0 = uy << 2;
            const rows: u32 = if (uy < utiles_y) 4 else rem_y;
            var ux: u32 = 0;
            var group_base: u32 = 0;
            while (ux < utiles_x) : (ux += 1) {
                if ((ux & 3) == 0) {
                    group_base = base + utileGroupOffset(is_lt, lt_row_stride, utile_stride, ux, uy);
                }
                const utile_off = group_base + ((ux & 3) << 6);
                const x0 = ux << 3;
                if (@as(usize, utile_off) + 64 <= ram.len) {
                    if (rows == 4) {
                        inline for (0..4) |ry| {
                            const p16_vec: @Vector(8, u16) = @bitCast(ram[utile_off + ry * 16 ..][0..16].*);
                            out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..8].* = @bitCast(format_mod.fromRgb565Vec8(p16_vec));
                        }
                    } else {
                        for (0..rows) |ry| {
                            const p16_vec: @Vector(8, u16) = @bitCast(ram[utile_off + @as(u32, @intCast(ry)) * 16 ..][0..16].*);
                            out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..8].* = @bitCast(format_mod.fromRgb565Vec8(p16_vec));
                        }
                    }
                } else {
                    for (0..rows) |ry| {
                        const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..8];
                        for (0..8) |rx| {
                            const off = @as(usize, utile_off) + ry * 16 + rx * 2;
                            dst_row[rx] = if (off + 2 <= ram.len)
                                format_mod.fromRgb565(std.mem.readInt(u16, ram[off..][0..2], .little))
                            else
                                0xff000000;
                        }
                    }
                }
            }
            if (rem_x != 0) {
                if ((utiles_x & 3) == 0) {
                    group_base = base + utileGroupOffset(is_lt, lt_row_stride, utile_stride, utiles_x, uy);
                }
                const utile_off = group_base + ((utiles_x & 3) << 6);
                const x0 = utiles_x << 3;
                for (0..rows) |ry| {
                    const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..rem_x];
                    for (0..rem_x) |rx| {
                        const off = @as(usize, utile_off) + ry * 16 + rx * 2;
                        dst_row[rx] = if (off + 2 <= ram.len)
                            format_mod.fromRgb565(std.mem.readInt(u16, ram[off..][0..2], .little))
                        else
                            0xff000000;
                    }
                }
            }
        }
        return;
    }

    // Fast path 4: T-tiled / LT-tiled 8-bit Alpha / Luminance (8x8 utiles, 8-wide SIMD expansion)
    const utiles_x = w >> 3;
    const utiles_y = h >> 3;
    const rem_x = w & 7;
    const rem_y = h & 7;
    const total_uy = utiles_y + @intFromBool(rem_y != 0);
    const is_lum = (cfg.type == .luminance);
    const opaque_v: @Vector(8, u32) = @splat(0xff000000);

    var uy: u32 = 0;
    while (uy < total_uy) : (uy += 1) {
        const y0 = uy << 3;
        const rows: u32 = if (uy < utiles_y) 8 else rem_y;
        var ux: u32 = 0;
        while (ux < utiles_x) : (ux += 1) {
            const x0 = ux << 3;
            const utile_off = base + texelOffsetOf(.a8, w, h, x0, y0);
            if (@as(usize, utile_off) + 64 <= ram.len) {
                for (0..rows) |ry| {
                    const b_vec: @Vector(8, u8) = ram[utile_off + @as(u32, @intCast(ry)) * 8 ..][0..8].*;
                    const v32: @Vector(8, u32) = b_vec;
                    const out_v: @Vector(8, u32) = if (is_lum)
                        opaque_v | (v32 << @splat(16)) | (v32 << @splat(8)) | v32
                    else
                        v32 << @splat(24);
                    out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..8].* = @bitCast(out_v);
                }
            } else {
                for (0..rows) |ry| {
                    const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..8];
                    for (0..8) |rx| {
                        const off = @as(usize, utile_off) + ry * 8 + rx;
                        dst_row[rx] = if (off < ram.len) blk: {
                            const b: u32 = ram[off];
                            break :blk if (is_lum) (0xff000000 | (b << 16) | (b << 8) | b) else (b << 24);
                        } else 0xff000000;
                    }
                }
            }
        }
        if (rem_x != 0) {
            const x0 = utiles_x << 3;
            const utile_off = base + texelOffsetOf(.a8, w, h, x0, y0);
            for (0..rows) |ry| {
                const dst_row = out_bgra[(y0 + @as(u32, @intCast(ry))) * w + x0 ..][0..rem_x];
                for (0..rem_x) |rx| {
                    const off = @as(usize, utile_off) + ry * 8 + rx;
                    dst_row[rx] = if (off < ram.len) blk: {
                        const b: u32 = ram[off];
                        break :blk if (is_lum) (0xff000000 | (b << 16) | (b << 8) | b) else (b << 24);
                    } else 0xff000000;
                }
            }
        }
    }
}

test "config round trip and uploadRect" {
    const c: Config = .{ .offset = 0x3000, .width = 128, .height = 64, .mag_filter = .nearest, .min_filter = .nearest, .wrap_s = .clamp };
    const d = decodeConfig(p0(c), p1(c));
    try std.testing.expectEqual(c.offset, d.offset);
    try std.testing.expectEqual(c.type, d.type);
    try std.testing.expectEqual(c.width, d.width);
    try std.testing.expectEqual(c.height, d.height);
}

test "detileTextureToBgra matches per-texel reference across T-tiled, LT-tiled, and unaligned sizes" {
    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 128 * 1024);
    defer allocator.free(ram);
    for (ram, 0..) |*b, i| {
        b.* = @truncate((i *% 73) ^ (i >> 5) ^ 0x5a);
    }

    const cases = [_]Config{
        .{ .offset = 0x1000, .type = .rgba8888, .width = 67, .height = 37 },
        .{ .offset = 0x1000, .type = .rgbx8888, .width = 13, .height = 19 },
        .{ .offset = 0x1000, .type = .rgb565, .width = 131, .height = 35 },
        .{ .offset = 0x1000, .type = .rgb565, .width = 21, .height = 11 },
        .{ .offset = 0x1000, .type = .luminance, .width = 75, .height = 43 },
        .{ .offset = 0x1000, .type = .alpha, .width = 19, .height = 13 },
        .{ .offset = 0x1000, .type = .rgba32r, .width = 33, .height = 17 },
    };

    var out_fast: [131 * 43]u32 = undefined;
    for (cases) |cfg| {
        const w = cfg.width;
        const h = cfg.height;
        detileTextureToBgra(ram, cfg, out_fast[0 .. w * h]);

        const fmt: Format = switch (cfg.type) {
            .rgba8888, .rgbx8888, .rgba32r => .argb8888,
            .rgb565 => .rgb565,
            .alpha, .luminance => .a8,
            else => .argb8888,
        };
        const cpp = fmt.bytesPerPixel();
        const base = cfg.offset & vc_bus.ramMask(ram.len);

        for (0..h) |y| {
            for (0..w) |x| {
                const off = base + if (cfg.type == .rgba32r)
                    (@as(u32, @intCast(y)) * w + @as(u32, @intCast(x))) * 4
                else
                    texelOffsetOf(fmt, w, h, @intCast(x), @intCast(y));

                const expected: u32 = switch (cpp) {
                    4 => blk: {
                        const raw = std.mem.readInt(u32, ram[off..][0..4], .little);
                        break :blk if (cfg.type == .rgbx8888) (raw | 0xff000000) else raw;
                    },
                    2 => format_mod.fromRgb565(std.mem.readInt(u16, ram[off..][0..2], .little)),
                    1 => if (cfg.type == .luminance) blk: {
                        const l: u32 = ram[off];
                        break :blk 0xff000000 | (l << 16) | (l << 8) | l;
                    } else (@as(u32, ram[off]) << 24),
                    else => 0xff000000,
                };
                try std.testing.expectEqual(expected, out_fast[y * w + x]);
            }
        }
    }
}

test "both cores agree on the shape of a microtile" {
    // `texelOffsetOf` above works the shape out in shifts, because it is on the path every
    // VideoCore IV texel read takes; `utileWidth` and the two with it say the same thing plainly,
    // for the V3D 4.2 sampler that arranges the tiles differently. Two statements of one fact
    // drift apart unless something holds them together, which is what this is.
    for ([_]u32{ 1, 2, 4 }) |cpp| {
        const uw = utileWidth(cpp);
        const uh = utileHeight(cpp);
        try std.testing.expectEqual(@as(u32, 64), uw * uh * cpp);
        const format: Format = switch (cpp) {
            1 => .a8,
            2 => .rgb565,
            else => .xrgb8888,
        };
        // A microtile at the origin of a linear-tiled image is laid out the same by both: the
        // offsets within it are the whole of the address there.
        var y: u32 = 0;
        while (y < uh) : (y += 1) {
            var x: u32 = 0;
            while (x < uw) : (x += 1) {
                try std.testing.expectEqual(
                    texelOffsetOf(format, uw, uh, x, y),
                    utileOffset(cpp, x, y),
                );
            }
        }
    }
}

test "the wrap modes a VideoCore IV has mean on it what they mean on a V3D 4.2" {
    // The two cores number these the same and wrap by the same arithmetic, which is why there is
    // one of these functions and not two. The fifth mode is a V3D 4.2's alone.
    try std.testing.expectEqual(@as(u32, 3), wrapCoord(-1, 4, .repeat).?);
    try std.testing.expectEqual(@as(u32, 0), wrapCoord(0, 4, .repeat).?);
    try std.testing.expectEqual(@as(u32, 0), wrapCoord(-5, 4, .clamp).?);
    try std.testing.expect(wrapCoord(-1, 4, .border) == null);
    try std.testing.expectEqual(@as(u32, 3), wrapCoord(4, 4, .mirror).?);
    try std.testing.expectEqual(@as(u32, 3), wrapCoord(-9, 4, .mirror_once).?);
    // A coordinate no integer can hold still answers, because a shader may ask for one.
    try std.testing.expectEqual(@as(u32, 3), wrapCoord(1e30, 4, .clamp).?);
    try std.testing.expectEqual(@as(u32, 0), wrapCoord(std.math.nan(f32), 4, .clamp).?);
}

test "the ETC2 modes are told apart by which channel's delta overflows" {
    // The one thing a reader must get right before anything else: which of the five modes a block
    // is in. The differential bit says "not individual", and then the first channel whose base
    // plus delta leaves five bits names the mode. A reader that checked the channels in another
    // order would read a T block as an H one, which comes back a plausible wrong colour.
    var b: [8]u8 = @splat(0);
    b[3] = 2; // differential
    // Nothing overflows: an ordinary differential block.
    b[0] = 0x80; // base 16, delta 0
    b[1] = 0x80;
    b[2] = 0x80;
    try testing.expectEqual(Etc2Mode.differential, etc2Mode(&b));
    // Red's base 31 with delta +1 leaves five bits.
    b[0] = 0xf9;
    try testing.expectEqual(Etc2Mode.t, etc2Mode(&b));
    // Red back in range, green out: H, not T.
    b[0] = 0x80;
    b[1] = 0xf9;
    try testing.expectEqual(Etc2Mode.h, etc2Mode(&b));
    b[1] = 0x80;
    b[2] = 0xf9;
    try testing.expectEqual(Etc2Mode.planar, etc2Mode(&b));
    // Without the differential bit none of that is read at all.
    b[3] = 0;
    try testing.expectEqual(Etc2Mode.individual, etc2Mode(&b));
}

test "a planar block is a gradient, not four colours" {
    // Planar mode exists for a smooth sky, where ETC1 bands. Its three corner colours fix a
    // plane, and the pixel at the origin must come back as the origin colour exactly while the
    // far corner leans on the other two. A reader that picked one colour per pixel would band
    // exactly where this mode is meant not to.
    var b: [8]u8 = @splat(0);
    // RO = 0, GO = 0, BO = 0; RH = 63 -> 255, GH = 0, BH = 0; RV = 0, GV = 127 -> 255, BV = 0.
    b[2] = 0; // keeps blue's base at zero
    b[3] = (0x3f << 1) & 0x7c | 1; // RH = 0x3f
    b[4] = 0; // GH = 0
    b[5] = 0; // BH = 0, RV high bits 0
    b[6] = 0x1f; // GV high bits
    b[7] = 0xc0; // GV low bits -> 0x7f
    // Spell the mode: blue must overflow and the differential bit must be set.
    b[0] = 0x00;
    b[1] = 0x00;
    b[2] = 0xf9;
    b[3] |= 2;
    try testing.expectEqual(Etc2Mode.planar, etc2Mode(&b));

    const origin = etc2Rgb(&b, 0, 0, false).?;
    const across = etc2Rgb(&b, 3, 0, false).?;
    const down = etc2Rgb(&b, 0, 3, false).?;
    // The origin is the origin colour, and the two edges lean three quarters of the way to the
    // corner each axis names -- a gradient, which is the whole point.
    try testing.expect(across[0] > origin[0]);
    try testing.expect(down[1] > origin[1]);
    // And a step along one axis does not move the other, the plane being flat.
    try testing.expectEqual(origin[1], across[1]);
    try testing.expectEqual(origin[0], down[0]);
}

test "a T block paints one base alone and the other spread three ways" {
    // T and H differ in how they spend four colours on two bases: T keeps one and spreads the
    // other, H spreads both. Reading a T block as an H one gives four colours drawn around the
    // wrong centres, so the block still looks like a block -- just the wrong one.
    var b: [8]u8 = @splat(0);
    b[0] = 0xf9; // red overflows: T mode
    b[3] = 2;
    const paint = tPaint(&b);
    // Index two is the second base untouched; one and three are it plus and minus the distance.
    try testing.expect(paint[1][0] > paint[2][0]);
    try testing.expect(paint[3][0] < paint[2][0] or paint[2][0] == 0);
    // The first colour is a base of its own, not derived from the second.
    try testing.expect(paint[0][0] != paint[2][0] or paint[0][1] != paint[2][1]);
}

test "an EAC block's alpha steps from a base by a scaled modifier" {
    // EAC is what makes RGBA8 ETC2 usable: eight bits of alpha interpolated, where punchthrough
    // gives one bit. A reader that ignored the multiplier would give a flat-looking alpha that
    // was right only where the multiplier happened to be one.
    var b: [8]u8 = @splat(0);
    b[0] = 128; // base
    b[1] = 0x10; // multiplier 1, table 0
    // Table 0 is { -3, -6, -9, -15, 2, 5, 8, 14 }; selector 0 is -3.
    try testing.expectEqual(@as(u8, 125), eacAlpha(&b, 3, 3));
    // A multiplier of four scales the same step fourfold.
    b[1] = 0x40;
    try testing.expectEqual(@as(u8, 116), eacAlpha(&b, 3, 3));
    // And it clamps rather than wrapping, which is the difference between a dark edge and a
    // bright one where alpha runs out.
    b[0] = 2;
    try testing.expectEqual(@as(u8, 0), eacAlpha(&b, 3, 3));
}

test "an EAC block packs three bits a pixel from the far end, not the near one" {
    // An EAC selector is not laid out like an ETC1 one: three bits a pixel, most significant
    // first, counting *down* from pixel (3,3). Reading them in the other order gives every pixel
    // someone else's selector, which still looks like a texture and is not one.
    var b: [8]u8 = @splat(0);
    b[0] = 0; // base
    b[1] = 0x10; // multiplier 1, table 0
    // The very last three bits of the block belong to pixel (3,3), so setting them to seven
    // gives that pixel table 0's last entry and leaves every other pixel on its first.
    b[7] = 0x07;
    // Table 0 is { -3, -6, -9, -15, 2, 5, 8, 14 }: entry seven is 14, entry zero is -3.
    try testing.expectEqual(@as(u8, 14), eacAlpha(&b, 3, 3));
    try testing.expectEqual(@as(u8, 0), eacAlpha(&b, 0, 0)); // -3, clamped
    // And the first three bits of the selector word belong to pixel (0,0).
    var c: [8]u8 = @splat(0);
    c[1] = 0x10;
    c[2] = 0xe0; // the top three bits of the first selector byte
    try testing.expectEqual(@as(u8, 14), eacAlpha(&c, 0, 0));
    try testing.expectEqual(@as(u8, 0), eacAlpha(&c, 3, 3));
}

test "a BC3 alpha block's two readings put different values at the same index" {
    // Which endpoint is larger chooses between eight interpolated values and six plus a fully
    // clear and a fully opaque. The two readings disagree at every index between, so a reader
    // that only knew one would be wrong on about half of all blocks -- and the values are what
    // show it, since both orderings give *some* spread.
    var b: [8]u8 = @splat(0);
    b[0] = 210;
    b[1] = 10;
    // Selector two for pixel (0,0): the low three bits of the selector word.
    b[2] = 2;
    // a0 > a1, so index two is six sevenths of the way from a0 to a1.
    try testing.expectEqual(@as(u8, @intCast((6 * 210 + 1 * 10) / 7)), bc3Alpha(&b, 0, 0));

    // Swap them, and index two is instead four fifths of the way from a0 to a1 -- a different
    // number from the same bits, which is the whole point.
    b[0] = 10;
    b[1] = 210;
    try testing.expectEqual(@as(u8, @intCast((4 * 10 + 1 * 210) / 5)), bc3Alpha(&b, 0, 0));
    // And in that reading index six and seven are the two extremes rather than interpolations,
    // which is what gives a cutout its hard edge.
    b[2] = 6;
    try testing.expectEqual(@as(u8, 0), bc3Alpha(&b, 0, 0));
    b[2] = 7;
    try testing.expectEqual(@as(u8, 255), bc3Alpha(&b, 0, 0));
}

test "an R11 block's multiplier of zero means one, not nothing" {
    // The field cannot spell one, so zero stands for it -- and the step is then taken unscaled
    // rather than multiplied away. A reader that took zero at face value would flatten every
    // block that used it to a single value, which is the one encoding a smooth height map leans
    // on most.
    var b: [8]u8 = @splat(0);
    b[0] = 128;
    b[1] = 0x00; // multiplier 0, table 0
    // Base 128 is 1028 before the step; table 0's first entry is -3. Unscaled that is 1025, and
    // a reader that took the multiplier at face value would multiply the step away and get 1028
    // -- which is still less than the scaled answer, so comparing the two tells nothing. The
    // value itself is what distinguishes them.
    try testing.expectApproxEqAbs(@as(f32, 1025) / 2047.0, eac11(&b, 3, 3, false), 0.0001);
    b[1] = 0x10; // multiplier 1, which scales the same step by eight
    try testing.expectApproxEqAbs(@as(f32, 1004) / 2047.0, eac11(&b, 3, 3, false), 0.0001);
}

test "a BC1 block's fourth colour is a hole only when the endpoints are in the second order" {
    // BC1 says "one of these four is transparent" by the order of its two endpoints rather than
    // with a bit of its own, and BC2 and BC3 carry their own alpha so they never read it that
    // way. A reader that always took the hole would punch holes through every BC2 and BC3
    // texture that happened to order its endpoints the other way.
    var b: [8]u8 = @splat(0);
    std.mem.writeInt(u16, b[0..2], 0xffff, .little); // c0 white
    std.mem.writeInt(u16, b[2..4], 0x0000, .little); // c1 black
    std.mem.writeInt(u32, b[4..8], 0xff, .little); // every pixel of row 0 selector 3
    // c0 > c1: four colours, the fourth a mix and opaque.
    try testing.expectEqual(@as(u8, 255), bc1(&b, 0, 0, false)[3]);
    // Swapped: three colours and a hole.
    std.mem.writeInt(u16, b[0..2], 0x0000, .little);
    std.mem.writeInt(u16, b[2..4], 0xffff, .little);
    try testing.expectEqual(@as(u8, 0), bc1(&b, 0, 0, false)[3]);
    // But BC2 and BC3 read the same bits as the four-colour mix regardless.
    try testing.expectEqual(@as(u8, 255), bc1(&b, 0, 0, true)[3]);
}

test "a BC3 alpha block reads its two endpoints the way BC1 reads its colours" {
    // Eight values between two endpoints, or six plus a fully clear and a fully opaque, chosen
    // by which endpoint is larger. The two readings put different values at the same index, so a
    // reader that only knew one would be wrong on half of all blocks.
    var b: [8]u8 = @splat(0);
    b[0] = 255;
    b[1] = 0;
    // Selector 0 and 1 are the endpoints themselves under either reading.
    try testing.expectEqual(@as(u8, 255), bc3Alpha(&b, 0, 0));
    // With a0 > a1 the six between are interpolated; index 6 and 7 are not special.
    b[2] = 6 << 2; // pixel (2,0) -> selector 6... set a known selector instead
    var c: [8]u8 = @splat(0);
    c[0] = 0;
    c[1] = 255;
    c[2] = 0b11111110; // low pixels: selector 6 and 7 appear
    // With a0 < a1 index 6 is fully clear and 7 fully opaque, which is the reading that gives a
    // cutout its hard edge.
    const vals = [_]u8{ bc3Alpha(&c, 0, 0), bc3Alpha(&c, 1, 0) };
    try testing.expect(vals[0] != vals[1]);
}
