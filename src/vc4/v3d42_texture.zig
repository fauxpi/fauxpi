//! A V3D 4.2 texture: the state records the TMU reads, where a texel sits in memory, and what the
//! bits at that address mean.
//!
//! A texture lookup is not a memory read with arithmetic in front of it. The shader hands the TMU
//! two addresses -- a *texture shader state* record describing the image and a *sampler state*
//! record describing how to read it -- and a coordinate; the unit does the rest. Both records are
//! in the guest's memory, so both are read through the MMU like everything else a frame touches.
//!
//! **Where a texel is.** A texture is almost never a raster image. The chip stores one in 64-byte
//! *microtiles* of pixels, four by four for a 32-bit format, and groups those into *UIF blocks* of
//! two microtiles by two; which arrangement of blocks a level uses follows that level's own size,
//! and the driver and the hardware work it out from the same rule rather than writing it down. A
//! small level is a single line of microtiles; a narrow one is one or two columns of blocks; a
//! large one is blocks in groups of four by four in raster order, with the odd groups' rows
//! exchanged where the padding worked out such that they would otherwise share a page-cache set.
//! A sampler that assumed raster would read a recognisable image for exactly those textures a
//! driver happened to import linearly, and noise for every other.
//!
//! **A compressed texture** stores a block of pixels where an ordinary one stores a pixel, and
//! the chip addresses that block exactly as it would a texel of the block's size: a level is laid
//! out as an image of blocks, as many across and down as the level needs, through the same
//! arrangement rule and the same offset arithmetic. So the only new thing a compressed format
//! needs is the unpacking of a pixel out of its block. ETC1 is read here, and it has no format
//! number of its own -- GL's ETC1 arrives as ETC2's RGB8, the one being a subset of the other.
//! The decoding itself is shared with the VideoCore IV's texture unit, which reads the same
//! blocks; only the addressing differs between the two cores.
//!
//! **ASTC** is read too, in `astc.zig`, and it is the one format that does not fit the paragraph
//! above: a block says for itself how its own pixels are arranged, so there is nothing to unpack
//! until the mode at the bottom of it has been read. What is not here is YUV, and ASTC's HDR
//! profile, which a VideoCore VI does not expose. A lookup in one of those is refused rather than
//! guessed at, which `qpu42_sim.zig` turns into the shader failing.
//!
//! A level of detail the chip works out for itself is not decided here either, but it is no
//! longer missing: it comes from the rate a coordinate changes at across a quad, and a single
//! sample holds one lane of that with no neighbour to compare against. The texture unit has all
//! sixteen lanes, so it works the level out and sends it down as an explicit one.

const std = @import("std");
const mmu = @import("v3d42_mmu.zig");
const texture = @import("texture.zig");
const astc_mod = @import("astc.zig");

pub const Error = error{UnsupportedTexture};

/// How a level's pixels are arranged. The record does not say: both the driver and the chip work
/// it out from the level's own dimensions, which is why `tilingFor` below has to follow the same
/// rule the driver follows rather than reading a field.
pub const Tiling = enum {
    /// Rows of pixels, one after another, a stride apart. What an imported or scanned-out buffer
    /// is, and nothing else.
    raster,
    /// A single line of microtiles, across or down. What a level too small for anything else is.
    linear_tile,
    /// UIF blocks in one column, in raster order.
    ublinear_1,
    /// UIF blocks in two columns.
    ublinear_2,
    /// UIF blocks in four-by-four groups, those groups in raster order.
    uif,
    /// The same, with the odd groups' block rows exchanged.
    uif_xor,
};

/// The microtile a texture is stored in is the same 64 bytes on both of this chip family's 3D
/// cores, so its shape comes from `texture.zig` along with the wrap modes; what differs, and what
/// this file is for, is how the tiles are then arranged.
const utileWidth = texture.utileWidth;
const utileHeight = texture.utileHeight;
const utileOffset = texture.utileOffset;

/// Which arrangement a level of this size takes, by the rule the driver lays it out with. `top`
/// says this is level zero of an image that something outside the 3D core also reads -- a window
/// or a scanout buffer -- which is kept in full UIF so that the other reader knows where it is.
pub fn tilingFor(cpp: u32, width: u32, height: u32, tiled: bool, top: bool, xor: bool) Tiling {
    if (!tiled) return .raster;
    const uw = utileWidth(cpp);
    const uh = utileHeight(cpp);
    const bw = uw * 2;
    if (!top) {
        if (width <= uw or height <= uh) return .linear_tile;
        if (width <= bw) return .ublinear_1;
        if (width <= 2 * bw) return .ublinear_2;
    }
    return if (xor) .uif_xor else .uif;
}

/// How tall a UIF block is, in pixels: two microtiles. A store names its buffer's height in these
/// rather than in pixels, since a UIF image is padded up to whole blocks anyway.
pub fn uifBlockHeight(cpp: u32) u32 {
    return utileHeight(cpp) * 2;
}

/// The byte offset of a pixel from the start of its level. `image_h` is the level's height in
/// pixels as the record gives it, which the UIF arrangement needs because its groups run down the
/// image before they run across it.
pub fn pixelOffset(tiling: Tiling, cpp: u32, image_h: u32, stride: u32, x: u32, y: u32) u32 {
    const uw = utileWidth(cpp);
    const uh = utileHeight(cpp);
    return switch (tiling) {
        .raster => y * stride + x * cpp,
        .linear_tile => 64 * (x / uw + y / uh) + utileOffset(cpp, x & (uw - 1), y & (uh - 1)),
        .ublinear_1, .ublinear_2 => blk: {
            const columns: u32 = if (tiling == .ublinear_1) 1 else 2;
            const bx = x / (uw * 2);
            const by = y / (uh * 2);
            break :blk 256 * (by * columns + bx) +
                (if (x & uw != 0) @as(u32, 64) else 0) +
                (if (y & uh != 0) @as(u32, 128) else 0) +
                utileOffset(cpp, x & (uw - 1), y & (uh - 1));
        },
        .uif, .uif_xor => blk: {
            const bw = uw * 2;
            const bh = uh * 2;
            const bx = x / bw;
            var by = y / bh;
            const px = x - bx * bw;
            const py = y - by * bh;
            // The odd four-block groups have their rows exchanged, so that two columns the page
            // cache would otherwise map to the same set land in different ones.
            if (tiling == .uif_xor and (bx / 4) & 1 != 0) by ^= 0x10;
            const blocks_down = (image_h + bh - 1) / bh;
            const id = (bx / 4) * ((blocks_down -| 1) * 4) + bx + by * 4;
            const in_block = (if (py >= uh) @as(u32, 128) else 0) + (if (px >= uw) @as(u32, 64) else 0);
            break :blk id * 256 + in_block + utileOffset(cpp, px & (uw - 1), py & (uh - 1));
        },
    };
}

/// The arrangement of the whole mipmap tree, which is the part of a texture the record does not
/// describe. A record gives one address, and it is *level zero's* -- but the driver lays the
/// levels down smallest first, so every smaller level sits at a lower address than the one the
/// chip was given. To reach level three the chip has to know how big levels one, two and three
/// came out, which means working the sizes out by exactly the rule the driver used.
///
/// Two things make that rule more than a halving. The dimensions of level two and beyond are
/// minified from a *power-of-two padding* of level one rather than from the image, so a level of
/// nine is followed by levels of four and two rather than four and one. And each level is padded
/// out to whole microtiles or whole UIF blocks by its own arrangement, with a UIF level padded
/// further still to keep its rows out of one another's page-cache sets.
pub const Level = struct {
    /// The level's size in pixels, or in blocks for a compressed format: what the arrangement and
    /// the offset arithmetic are worked out against.
    width: u32,
    height: u32,
    tiling: Tiling,
    /// Whole UIF block rows of padding added below the level, to shift its columns out of one
    /// another's page-cache sets.
    ub_pad: u32,
    /// The level's height once padded, which the UIF arrangement needs.
    padded_height: u32,
    stride: u32,
    size: u32,
    /// How far *below* the record's base address this level begins. Level zero's is zero.
    below_base: u32,
};

pub const max_levels = 16;

const ublock_size = 64;
const uifblock_row_size = 4 * 4 * ublock_size;
const uif_page_size = 4096;
const page_cache_size = uif_page_size * 8;
const page_ub_rows = uif_page_size / uifblock_row_size;
const page_ub_rows_times_1_5 = (page_ub_rows * 3) >> 1;
const page_cache_ub_rows = page_cache_size / uifblock_row_size;
const page_cache_minus_1_5_ub_rows = page_cache_ub_rows - page_ub_rows_times_1_5;

fn minify(v: u32, level: u5) u32 {
    return @max(v >> level, 1);
}

fn alignUp(v: u32, to: u32) u32 {
    return (v + to - 1) / to * to;
}

/// The power-of-two padded dimension level `level` is minified from. Level one is minified from
/// the image itself; every level after it from level one rounded up to a power of two, which is
/// why a level of nine is followed by four and then two rather than four and then one.
fn dimensionMpad(dimension: u32, level: u5, block: u32) u32 {
    // Half the image, rounded up to whole blocks, rounded up to a power of two, back in pixels;
    // then minified the rest of the way. Level one is the one this is measured from, so level two
    // takes one halving of it, level three two, and so on.
    const in_blocks = @max((minify(dimension, 1) + block - 1) / block, 1);
    const pot = std.math.ceilPowerOfTwoAssert(u32, in_blocks);
    return minify(block * pot, level - 1);
}

/// How many whole UIF block rows of padding a level of this height wants. A level whose rows
/// land on a page-cache boundary would have two of its columns in the same set, so it is pushed
/// off that boundary -- unless it is small enough to fit in the cache entire, or already far
/// enough away, in which case nothing is added.
fn ubPadFor(cpp: u32, height: u32) u32 {
    const block_h = uifBlockHeight(cpp);
    const height_ub = height / block_h;
    const in_pc = height_ub % page_cache_ub_rows;
    if (in_pc == 0) return 0;
    if (in_pc < page_ub_rows_times_1_5) {
        return if (height_ub < page_cache_ub_rows) 0 else page_ub_rows_times_1_5 - in_pc;
    }
    // Close enough to the boundary that rounding up and letting the XOR bit do the work is
    // cheaper than padding away from it.
    if (in_pc > page_cache_minus_1_5_ub_rows) return page_cache_ub_rows - in_pc;
    return 0;
}

/// Works out where every level of a texture sits, by the rule the driver lays them out with.
/// `top` says level zero is kept in full UIF because something outside the 3D core reads it.
///
/// The levels are walked from the smallest up, which is the order they are stored in, and each
/// one's size is added to how far the next sits below the base. Level zero comes out at zero,
/// which is where the record's address points.
pub fn levelLayout(f: DataFormat, width: u32, height: u32, last_level: u4, tiled: bool, top: bool) ?[max_levels]Level {
    const b: Block = blockOf(f) orelse .{ .width = 1, .height = 1, .bytes = bytesPerPixel(f) orelse return null };
    const uw = utileWidth(b.bytes);
    const uh = utileHeight(b.bytes);
    const bw = uw * 2;
    const bh = uh * 2;

    var out: [max_levels]Level = undefined;
    var below: u32 = 0;
    var level: u5 = last_level;
    while (true) : (level -= 1) {
        // Level zero and level one are minified from the image; the rest from level one rounded
        // up to a power of two.
        var lw = if (level < 2) minify(width, level) else dimensionMpad(width, level, b.width);
        var lh = if (level < 2) minify(height, level) else dimensionMpad(height, level, b.height);
        lw = (lw + b.width - 1) / b.width;
        lh = (lh + b.height - 1) / b.height;

        var tiling: Tiling = .raster;
        var pad: u32 = 0;
        if (!tiled) {
            tiling = .raster;
        } else if ((level != 0 or !top) and (lw <= uw or lh <= uh)) {
            tiling = .linear_tile;
            lw = alignUp(lw, uw);
            lh = alignUp(lh, uh);
        } else if ((level != 0 or !top) and lw <= bw) {
            tiling = .ublinear_1;
            lw = alignUp(lw, bw);
            lh = alignUp(lh, bh);
        } else if ((level != 0 or !top) and lw <= 2 * bw) {
            tiling = .ublinear_2;
            lw = alignUp(lw, 2 * bw);
            lh = alignUp(lh, bh);
        } else {
            // The width goes up to a four-block column of UIF blocks; the height only to whole
            // blocks, and then by whatever padding keeps the columns apart.
            lw = alignUp(lw, 4 * bw);
            lh = alignUp(lh, bh);
            pad = ubPadFor(b.bytes, lh);
            lh += pad * bh;
            // Padding that lands the level exactly on the page-cache size is what the XOR bit is
            // for: the chip then misaligns the odd columns itself.
            tiling = if ((lh / bh) % page_cache_ub_rows == 0) .uif_xor else .uif;
        }

        const stride = lw * b.bytes;
        var size = lh * stride;
        // The chip aligns level one's base to a page when level one or anything below it could
        // be XOR'd; the smaller levels inherit that alignment by being powers of two.
        if (level == 1 and lw > 4 * bw and lh > page_cache_minus_1_5_ub_rows * bh) {
            size = alignUp(size, uif_page_size);
        }

        out[level] = .{
            .width = lw,
            .height = lh,
            .tiling = tiling,
            .ub_pad = pad,
            .padded_height = lh,
            .stride = stride,
            .size = size,
            .below_base = below,
        };
        // Level zero is the last one laid down, so nothing is added after it: everything else
        // sits below the address the record gives.
        if (level == 0) break;
        below += size;
    }

    // What was accumulated is each level's distance below the *start* of level zero's own run,
    // counted from the smallest up -- so turn it round: a level sits below the base by the
    // total minus its own accumulated figure.
    const total = below;
    for (out[0 .. @as(u5, last_level) + 1]) |*l| l.below_base = total - l.below_base;
    return out;
}

/// What the bits at a texel's address mean. The numbering is the chip's own, and the gaps in it
/// are the formats below that are not read here.
pub const DataFormat = enum(u7) {
    r8 = 0,
    r8_snorm = 1,
    rg8 = 2,
    rg8_snorm = 3,
    rgba8 = 4,
    rgba8_snorm = 5,
    rgb565 = 6,
    rgba4 = 7,
    rgb5_a1 = 8,
    rgb10_a2 = 9,
    r16 = 10,
    r16_snorm = 11,
    rg16 = 12,
    rg16_snorm = 13,
    rgba16 = 14,
    rgba16_snorm = 15,
    r16f = 16,
    rg16f = 17,
    rgba16f = 18,
    s8 = 27,
    s16 = 28,
    r32f = 29,
    rg32f = 30,
    rgba32f = 31,
    rgb8_etc2 = 32,
    rgb8_punchthrough_alpha1 = 33,
    r11_eac = 34,
    signed_r11_eac = 35,
    rg11_eac = 36,
    signed_rg11_eac = 37,
    rgba8_etc2_eac = 38,
    bc1 = 48,
    bc2 = 49,
    bc3 = 50,
    astc_4x4 = 64,
    astc_5x4 = 65,
    astc_5x5 = 66,
    astc_6x5 = 67,
    astc_6x6 = 68,
    astc_8x5 = 69,
    astc_8x6 = 70,
    astc_8x8 = 71,
    astc_10x5 = 72,
    astc_10x6 = 73,
    astc_10x8 = 74,
    astc_10x10 = 75,
    astc_12x10 = 76,
    astc_12x12 = 77,
    _,
};

/// The pixels one ASTC block covers, for a format that is one. Every shape is 128 bits, so a
/// wider block is a coarser one and not a bigger one: a 12x12 texture is a sixth the size of a
/// 4x4 one at the same dimensions.
pub fn astcBlock(f: DataFormat) ?astc_mod.BlockSize {
    return switch (f) {
        .astc_4x4 => .{ .width = 4, .height = 4 },
        .astc_5x4 => .{ .width = 5, .height = 4 },
        .astc_5x5 => .{ .width = 5, .height = 5 },
        .astc_6x5 => .{ .width = 6, .height = 5 },
        .astc_6x6 => .{ .width = 6, .height = 6 },
        .astc_8x5 => .{ .width = 8, .height = 5 },
        .astc_8x6 => .{ .width = 8, .height = 6 },
        .astc_8x8 => .{ .width = 8, .height = 8 },
        .astc_10x5 => .{ .width = 10, .height = 5 },
        .astc_10x6 => .{ .width = 10, .height = 6 },
        .astc_10x8 => .{ .width = 10, .height = 8 },
        .astc_10x10 => .{ .width = 10, .height = 10 },
        .astc_12x10 => .{ .width = 12, .height = 10 },
        .astc_12x12 => .{ .width = 12, .height = 12 },
        else => null,
    };
}

/// A compressed format stores a block of pixels where an ordinary one stores a pixel. The block's
/// shape and size is what the arrangement is worked out against: a level is laid out as an image
/// of blocks, each block sitting exactly where a texel of that many bytes would sit in an image
/// that many blocks across. Null for a format whose unit is a pixel.
pub const Block = struct { width: u32, height: u32, bytes: u32 };

pub fn blockOf(f: DataFormat) ?Block {
    return switch (f) {
        // GL's ETC1 arrives here as ETC2's RGB8, the one being a subset of the other, so there is
        // no ETC1 format number to read: a driver asking for ETC1 asks for this.
        .rgb8_etc2, .rgb8_punchthrough_alpha1, .r11_eac, .signed_r11_eac, .bc1 => .{ .width = 4, .height = 4, .bytes = 8 },
        // Sixteen bytes: two blocks, one for the colour and one for the second channel or the
        // alpha. Which of the two comes first differs between the families, which is the only
        // thing a reader has to keep straight about them.
        .rgba8_etc2_eac, .rg11_eac, .signed_rg11_eac, .bc2, .bc3 => .{ .width = 4, .height = 4, .bytes = 16 },
        else => if (astcBlock(f)) |a| .{ .width = a.width, .height = a.height, .bytes = 16 } else null,
    };
}

/// How many bytes one texel takes, which is also what decides how a microtile is shaped. Null for
/// a format this does not read: a compressed one, where a block and not a pixel is the unit.
pub fn bytesPerPixel(f: DataFormat) ?u32 {
    return switch (f) {
        .r8, .r8_snorm, .s8 => 1,
        .rg8, .rg8_snorm, .rgb565, .rgba4, .rgb5_a1, .r16, .r16_snorm, .r16f, .s16 => 2,
        .rgba8, .rgba8_snorm, .rgb10_a2, .rg16, .rg16_snorm, .rg16f, .r32f => 4,
        .rgba16, .rgba16_snorm, .rgba16f, .rg32f => 8,
        .rgba32f => 16,
        else => null,
    };
}

/// A texel as the shader sees it: four floats, in the order the chip returns them.
pub const Texel = [4]f32;

fn unorm(v: u32, comptime bits: comptime_int) f32 {
    const max: f32 = @floatFromInt((@as(u64, 1) << bits) - 1);
    return @as(f32, @floatFromInt(v)) / max;
}

/// A signed channel runs from minus one to one, but its most negative value is a step further
/// from zero than its most positive, so it is divided by the positive end and clamped: the chip
/// has two encodings that both mean minus one, and this is the one that does not overshoot.
fn snorm(v: u32, comptime bits: comptime_int) f32 {
    const shift: u5 = 32 - bits;
    const signed = @as(i32, @bitCast(v << shift)) >> shift;
    const max: f32 = @floatFromInt((@as(u64, 1) << (bits - 1)) - 1);
    return @max(-1.0, @as(f32, @floatFromInt(signed)) / max);
}

fn half(v: u32) f32 {
    return @floatCast(@as(f16, @bitCast(@as(u16, @truncate(v)))));
}

/// Turns the bytes at a texel's address into four floats. `raw` is as many bytes as the format
/// takes, read in memory order; the chip's own notes on which channel is in the low bits are
/// followed here rather than assumed, because three of these formats disagree with the rest.
pub fn decodeTexel(f: DataFormat, raw: []const u8) ?Texel {
    const n = bytesPerPixel(f) orelse return null;
    if (raw.len < n) return null;
    var w: u128 = 0;
    for (0..n) |i| w |= @as(u128, raw[i]) << @intCast(i * 8);
    const lo: u32 = @truncate(w);
    return switch (f) {
        .r8 => .{ unorm(lo & 0xff, 8), 0, 0, 1 },
        .r8_snorm => .{ snorm(lo & 0xff, 8), 0, 0, 1 },
        .rg8 => .{ unorm(lo & 0xff, 8), unorm((lo >> 8) & 0xff, 8), 0, 1 },
        .rg8_snorm => .{ snorm(lo & 0xff, 8), snorm((lo >> 8) & 0xff, 8), 0, 1 },
        .rgba8 => .{
            unorm(lo & 0xff, 8),
            unorm((lo >> 8) & 0xff, 8),
            unorm((lo >> 16) & 0xff, 8),
            unorm((lo >> 24) & 0xff, 8),
        },
        .rgba8_snorm => .{
            snorm(lo & 0xff, 8),
            snorm((lo >> 8) & 0xff, 8),
            snorm((lo >> 16) & 0xff, 8),
            snorm((lo >> 24) & 0xff, 8),
        },
        // Blue is in the low bits of this one, not red.
        .rgb565 => .{ unorm((lo >> 11) & 0x1f, 5), unorm((lo >> 5) & 0x3f, 6), unorm(lo & 0x1f, 5), 1 },
        // And alpha is in the low bits of these two, with red at the top.
        .rgba4 => .{
            unorm((lo >> 12) & 0xf, 4),
            unorm((lo >> 8) & 0xf, 4),
            unorm((lo >> 4) & 0xf, 4),
            unorm(lo & 0xf, 4),
        },
        .rgb5_a1 => .{
            unorm((lo >> 11) & 0x1f, 5),
            unorm((lo >> 6) & 0x1f, 5),
            unorm((lo >> 1) & 0x1f, 5),
            unorm(lo & 1, 1),
        },
        .rgb10_a2 => .{
            unorm(lo & 0x3ff, 10),
            unorm((lo >> 10) & 0x3ff, 10),
            unorm((lo >> 20) & 0x3ff, 10),
            unorm((lo >> 30) & 3, 2),
        },
        .r16 => .{ unorm(lo & 0xffff, 16), 0, 0, 1 },
        .r16_snorm => .{ snorm(lo & 0xffff, 16), 0, 0, 1 },
        .rg16 => .{ unorm(lo & 0xffff, 16), unorm((lo >> 16) & 0xffff, 16), 0, 1 },
        .rg16_snorm => .{ snorm(lo & 0xffff, 16), snorm((lo >> 16) & 0xffff, 16), 0, 1 },
        .rgba16 => .{
            unorm(@truncate(w & 0xffff), 16),
            unorm(@truncate((w >> 16) & 0xffff), 16),
            unorm(@truncate((w >> 32) & 0xffff), 16),
            unorm(@truncate((w >> 48) & 0xffff), 16),
        },
        .rgba16_snorm => .{
            snorm(@truncate(w & 0xffff), 16),
            snorm(@truncate((w >> 16) & 0xffff), 16),
            snorm(@truncate((w >> 32) & 0xffff), 16),
            snorm(@truncate((w >> 48) & 0xffff), 16),
        },
        .r16f => .{ half(lo), 0, 0, 1 },
        .rg16f => .{ half(lo & 0xffff), half(lo >> 16), 0, 1 },
        .rgba16f => .{
            half(@truncate(w & 0xffff)),
            half(@truncate((w >> 16) & 0xffff)),
            half(@truncate((w >> 32) & 0xffff)),
            half(@truncate((w >> 48) & 0xffff)),
        },
        // The unfiltered formats come back as they are: the shader asked for the bits, not for a
        // colour, which is what makes them the way to read an integer texture.
        .s8 => .{ @bitCast(lo & 0xff), 0, 0, 0 },
        .s16 => .{ @bitCast(lo & 0xffff), 0, 0, 0 },
        .r32f => .{ @bitCast(lo), 0, 0, 1 },
        .rg32f => .{ @bitCast(@as(u32, @truncate(w))), @bitCast(@as(u32, @truncate(w >> 32))), 0, 1 },
        .rgba32f => .{
            @bitCast(@as(u32, @truncate(w))),
            @bitCast(@as(u32, @truncate(w >> 32))),
            @bitCast(@as(u32, @truncate(w >> 64))),
            @bitCast(@as(u32, @truncate(w >> 96))),
        },
        else => null,
    };
}

/// What a swizzle field selects, which is how one image serves a format with fewer channels than
/// four: a one-channel texture read as a colour gets zero and one from here and not from memory.
pub const Swizzle = enum(u3) { zero = 0, one = 1, red = 2, green = 3, blue = 4, alpha = 5, _ };

/// The Texture Shader State record, as a GL shader state's uniform stream points at it. Twenty-four
/// bytes, and the low six bits of its base pointer carry flags rather than address: an image is
/// 64-byte aligned, so they were going spare.
pub const TextureState = struct {
    base: u32 = 0,
    flip_x: bool = false,
    flip_y: bool = false,
    flip_s_and_t: bool = false,
    srgb: bool = false,
    array_stride: u32 = 0,
    width: u32 = 1,
    height: u32 = 1,
    depth: u32 = 1,
    format: DataFormat = .rgba8,
    extended: bool = false,
    swizzle: [4]Swizzle = .{ .red, .green, .blue, .alpha },
    base_level: u4 = 0,
    max_level: u4 = 0,
    ub_pad: u4 = 0,
    level_0_xor: bool = false,
    level_0_strictly_uif: bool = false,
    uif_xor_disable: bool = false,
};

fn bitsOf(words: []const u32, start: u16, width: u16) u32 {
    const at = start / 32;
    const shift: u5 = @intCast(start % 32);
    var v: u64 = words[at];
    if (at + 1 < words.len) v |= @as(u64, words[at + 1]) << 32;
    const shifted = v >> shift;
    if (width >= 32) return @truncate(shifted);
    return @truncate(shifted & ((@as(u64, 1) << @intCast(width)) - 1));
}

pub fn readTextureState(m: *mmu.Mmu, addr: u32) TextureState {
    var w: [6]u32 = undefined;
    for (&w, 0..) |*word, i| word.* = m.read32(addr +% @as(u32, @intCast(i * 4)));
    return .{
        .base = w[0] & ~@as(u32, 0x3f),
        .flip_x = w[0] & (1 << 0) != 0,
        .flip_y = w[0] & (1 << 1) != 0,
        .flip_s_and_t = w[0] & (1 << 2) != 0,
        .srgb = w[0] & (1 << 3) != 0,
        .array_stride = bitsOf(&w, 32, 26),
        // The three dimensions are stored as they are, not less one.
        .width = bitsOf(&w, 58, 14),
        .height = bitsOf(&w, 72, 14),
        .depth = bitsOf(&w, 86, 14),
        .format = @fromBackingInt(@intCast(@as(u7, @truncate(bitsOf(&w, 100, 7))))),
        .extended = bitsOf(&w, 107, 1) != 0,
        .swizzle = .{
            @fromBackingInt(@intCast(@as(u3, @truncate(bitsOf(&w, 108, 3))))),
            @fromBackingInt(@intCast(@as(u3, @truncate(bitsOf(&w, 111, 3))))),
            @fromBackingInt(@intCast(@as(u3, @truncate(bitsOf(&w, 114, 3))))),
            @fromBackingInt(@intCast(@as(u3, @truncate(bitsOf(&w, 117, 3))))),
        },
        .max_level = @truncate(bitsOf(&w, 120, 4)),
        .base_level = @truncate(bitsOf(&w, 124, 4)),
        .ub_pad = @truncate(bitsOf(&w, 128, 4)),
        .level_0_xor = bitsOf(&w, 132, 1) != 0,
        .level_0_strictly_uif = bitsOf(&w, 134, 1) != 0,
        .uif_xor_disable = bitsOf(&w, 135, 1) != 0,
    };
}

pub const WrapMode = texture.Wrap;

/// The Sampler State record, which says how a coordinate becomes a texel rather than what the
/// image is. Twenty-four bytes as well, the border colour taking four words of it.
pub const SamplerState = struct {
    mag_nearest: bool = true,
    min_nearest: bool = true,
    mip_nearest: bool = true,
    wrap_s: WrapMode = .repeat,
    wrap_t: WrapMode = .repeat,
    wrap_r: WrapMode = .repeat,
    /// The range the level of detail is held inside, and a bias added to it before the clamp.
    /// These belong to the sampler rather than to the lookup, so they apply to a level of detail
    /// the shader gave as much as to one worked out from the derivatives.
    ///
    /// The clamp is not only about which level is read: the level of detail it leaves behind is
    /// also what decides whether the lookup is magnifying, and so which of the two filters is
    /// used. Mesa leans on exactly that -- for a texture it will not filter between levels it
    /// clamps to a two-hundred-and-fifty-sixth rather than to nought, so that the level stays
    /// fractionally above the base one and the chip still picks the minifying filter.
    ///
    /// Fifteen is as high as the field goes and is what the driver clamps to, so an unrestricted
    /// sampler built by hand says fifteen. A record that leaves the field clear says nought,
    /// which pins the lookup to the base level -- what a driver writes when there is only one.
    min_lod: f32 = 0,
    max_lod: f32 = 15,
    bias: f32 = 0,
    border: [4]u32 = .{ 0, 0, 0, 0 },
};

pub fn readSamplerState(m: *mmu.Mmu, addr: u32) SamplerState {
    const w0 = m.read32(addr);
    const w1 = m.read32(addr +% 4);
    return .{
        .mag_nearest = w0 & (1 << 0) != 0,
        .min_nearest = w0 & (1 << 1) != 0,
        .mip_nearest = w0 & (1 << 2) != 0,
        // Both unsigned, four bits of whole number and eight of fraction.
        .min_lod = @as(f32, @floatFromInt((w0 >> 8) & 0xfff)) / 256.0,
        .max_lod = @as(f32, @floatFromInt((w0 >> 20) & 0xfff)) / 256.0,
        // The bias is signed, eight bits each side of the point.
        .bias = @as(f32, @floatFromInt(@as(i16, @bitCast(@as(u16, @truncate(w1)))))) / 256.0,
        .wrap_s = @fromBackingInt(@intCast(@as(u3, @truncate(w1 >> 16)))),
        .wrap_t = @fromBackingInt(@intCast(@as(u3, @truncate(w1 >> 19)))),
        .wrap_r = @fromBackingInt(@intCast(@as(u3, @truncate(w1 >> 22)))),
        .border = .{
            m.read32(addr +% 8),
            m.read32(addr +% 12),
            m.read32(addr +% 16),
            m.read32(addr +% 20),
        },
    };
}

/// Reads one texel of level zero at a pixel coordinate already brought into the image. Level
/// zero's arrangement comes from the record's own flags rather than from the layout rule, which
/// is the one level where the two can disagree: a window or a scanout buffer is kept in full UIF
/// whatever its size would otherwise call for, and only the record says so.
pub fn texelAt(m: *mmu.Mmu, tex: TextureState, x: u32, y: u32) Error!Texel {
    const cpp = (blockOf(tex.format) orelse Block{
        .width = 1,
        .height = 1,
        .bytes = bytesPerPixel(tex.format) orelse return error.UnsupportedTexture,
    }).bytes;
    const b = blockOf(tex.format) orelse Block{ .width = 1, .height = 1, .bytes = cpp };
    const across = (tex.width + b.width - 1) / b.width;
    const down = (tex.height + b.height - 1) / b.height;
    const level: Level = .{
        .width = across,
        .height = down,
        .tiling = tilingFor(cpp, across, down, true, tex.level_0_strictly_uif, tex.level_0_xor),
        .ub_pad = tex.ub_pad,
        .padded_height = down + @as(u32, tex.ub_pad) * uifBlockHeight(cpp),
        .stride = across * cpp,
        .size = 0,
        .below_base = 0,
    };
    return texelAtLevel(m, tex, level, x, y);
}

/// Reads one texel of a given level. The level says where it is and how it is arranged; the
/// record says what the bits mean. A smaller level sits *below* the address the record carries,
/// the driver having laid the levels down smallest first.
pub fn texelAtLevel(m: *mmu.Mmu, tex: TextureState, level: Level, x: u32, y: u32) Error!Texel {
    const base = tex.base -% level.below_base;
    if (blockOf(tex.format)) |b| return blockTexelAt(m, tex, b, level, base, x, y);
    const cpp = bytesPerPixel(tex.format) orelse return error.UnsupportedTexture;
    const off = pixelOffset(level.tiling, cpp, level.padded_height, level.stride, x, y);
    var raw: [16]u8 = @splat(0);
    m.readBytes(base +% off, raw[0..cpp]);
    const t = decodeTexel(tex.format, raw[0..cpp]) orelse return error.UnsupportedTexture;
    return if (tex.srgb) srgbToLinear(t) else t;
}

/// Undoes the sRGB transfer curve on the colour channels, leaving alpha alone. A texture marked
/// sRGB holds values a display wants and a shader does not: everything a shader does with a
/// colour -- blending, lighting, a weighted average of four texels -- is only right in a linear
/// space, which is why the unit converts on the way in rather than leaving it to the shader.
fn srgbToLinear(t: Texel) Texel {
    var out = t;
    for (out[0..3]) |*c| {
        c.* = if (c.* <= 0.04045)
            c.* / 12.92
        else
            std.math.pow(f32, (c.* + 0.055) / 1.055, 2.4);
    }
    return out;
}

/// Reads one texel out of a compressed level: finds the block it is in, then unpacks the pixel
/// from the block. The chip addresses the block exactly as it would a texel of the block's size,
/// so this goes through the same arrangement and the same offset arithmetic as an ordinary
/// format -- with the level's size in blocks rather than in pixels, and the block's bytes for a
/// pixel's. Mesa lays a level out that way for every compressed format it supports.
fn blockTexelAt(m: *mmu.Mmu, tex: TextureState, b: Block, level: Level, base: u32, x: u32, y: u32) Error!Texel {
    const off = pixelOffset(level.tiling, b.bytes, level.padded_height, level.stride, x / b.width, y / b.height);

    var raw: [16]u8 = @splat(0);
    m.readBytes(base +% off, raw[0..b.bytes]);
    const px = x % b.width;
    const py = y % b.height;

    const t: Texel = switch (tex.format) {
        .rgb8_etc2 => rgbTexel(texture.etc2Rgb(raw[0..8], px, py, false) orelse return error.UnsupportedTexture),
        // A punchthrough pixel is a hole: every channel zero, alpha included, rather than a
        // colour with its alpha cleared. A model that kept the colour would show it wherever
        // something blended rather than tested.
        .rgb8_punchthrough_alpha1 => if (texture.etc2Rgb(raw[0..8], px, py, true)) |rgb|
            rgbTexel(rgb)
        else
            .{ 0, 0, 0, 0 },
        // The alpha block comes first and the colour block second, which is the one thing to get
        // right here: reading them the other way round gives a plausible picture with nonsense
        // for an alpha.
        .rgba8_etc2_eac => blk: {
            const rgb = texture.etc2Rgb(raw[8..16], px, py, false) orelse return error.UnsupportedTexture;
            break :blk .{
                unorm(rgb[0], 8),
                unorm(rgb[1], 8),
                unorm(rgb[2], 8),
                unorm(texture.eacAlpha(raw[0..8], px, py), 8),
            };
        },
        .r11_eac, .signed_r11_eac => .{
            texture.eac11(raw[0..8], px, py, tex.format == .signed_r11_eac),
            0,
            0,
            1.0,
        },
        .rg11_eac, .signed_rg11_eac => .{
            texture.eac11(raw[0..8], px, py, tex.format == .signed_rg11_eac),
            texture.eac11(raw[8..16], px, py, tex.format == .signed_rg11_eac),
            0,
            1.0,
        },
        // BC1 on its own reads its fourth colour as a hole; BC2 and BC3 carry an alpha of their
        // own, so theirs is always the four-colour mix.
        .bc1 => rgbaTexel(texture.bc1(raw[0..8], px, py, false)),
        .bc2 => blk: {
            const c = texture.bc1(raw[8..16], px, py, true);
            break :blk .{ unorm(c[0], 8), unorm(c[1], 8), unorm(c[2], 8), unorm(texture.bc2Alpha(raw[0..8], px, py), 8) };
        },
        .bc3 => blk: {
            const c = texture.bc1(raw[8..16], px, py, true);
            break :blk .{ unorm(c[0], 8), unorm(c[1], 8), unorm(c[2], 8), unorm(texture.bc3Alpha(raw[0..8], px, py), 8) };
        },
        // ASTC decides for itself how its block is cut up and how finely its colours and weights
        // are quantised, so the unpacking needs the block's shape as well as its bytes.
        .astc_4x4, .astc_5x4, .astc_5x5, .astc_6x5, .astc_6x6, .astc_8x5, .astc_8x6, .astc_8x8, .astc_10x5, .astc_10x6, .astc_10x8, .astc_10x10, .astc_12x10, .astc_12x12 => rgbaTexel(
            astc_mod.texel(&raw, astcBlock(tex.format).?, px, py) orelse return error.UnsupportedTexture,
        ),
        else => return error.UnsupportedTexture,
    };
    return if (tex.srgb) srgbToLinear(t) else t;
}

fn rgbTexel(c: [3]u8) Texel {
    return .{ unorm(c[0], 8), unorm(c[1], 8), unorm(c[2], 8), 1.0 };
}

fn rgbaTexel(c: [4]u8) Texel {
    return .{ unorm(c[0], 8), unorm(c[1], 8), unorm(c[2], 8), unorm(c[3], 8) };
}

/// Samples a texture: the level the lookup asked for, filtered as the sampler asks.
///
/// Which face of a cube a direction points at, and where on it. The largest of the three
/// coordinates names the axis and its sign the face, in the order GL lays the six out: positive
/// X, negative X, positive Y, negative Y, positive Z, negative Z. The other two are divided by
/// the largest and shifted into the range a texture is read over, which is why the arithmetic is
/// the same for every face but the signs differ.
fn cubeFace(s: f32, t: f32, r: f32) struct { index: u32, s: f32, t: f32 } {
    const as = @abs(s);
    const at = @abs(t);
    const ar = @abs(r);
    var index: u32 = undefined;
    var sc: f32 = undefined;
    var tc: f32 = undefined;
    var ma: f32 = undefined;
    if (as >= at and as >= ar) {
        ma = as;
        if (s > 0) {
            index = 0;
            sc = -r;
            tc = -t;
        } else {
            index = 1;
            sc = r;
            tc = -t;
        }
    } else if (at >= ar) {
        ma = at;
        if (t > 0) {
            index = 2;
            sc = s;
            tc = r;
        } else {
            index = 3;
            sc = s;
            tc = -r;
        }
    } else {
        ma = ar;
        if (r > 0) {
            index = 4;
            sc = s;
            tc = -t;
        } else {
            index = 5;
            sc = -s;
            tc = -t;
        }
    }
    // A direction of nothing at all points nowhere; the centre of a face is as good an answer as
    // any and keeps the arithmetic from dividing by zero.
    if (ma == 0) return .{ .index = index, .s = 0.5, .t = 0.5 };
    return .{ .index = index, .s = (sc / ma + 1.0) * 0.5, .t = (tc / ma + 1.0) * 0.5 };
}

/// `lod` is the level of detail to read, and null where the caller has none to give. A minifying
/// lookup needs one: the level follows from the *rate* the coordinate is changing at, which comes
/// from the pixel next door, and one sample is a single lane with no neighbour in it. The texture
/// unit works that rate out from the whole quad and passes the answer in, so null here means
/// nobody did -- which is refused rather than answered with level zero, sharp where the hardware
/// blurs. `texelCoord` is the quantity to difference.
///
/// `unnormalized` says the coordinates are already in texels, which is how a texelFetch arrives
/// and what the flag in the lookup's own parameter asks for. Normalised is the usual case: the
/// coordinate is scaled by the image's size first, so the same shader reads the same picture
/// whatever size the texture turned out to be.
pub fn sample(
    m: *mmu.Mmu,
    tex: TextureState,
    samp: SamplerState,
    s: f32,
    t: f32,
    unnormalized: bool,
    lod: ?f32,
) Error!Texel {
    return sampleAt(m, tex, samp, .{ .s = s, .t = t, .unnormalized = unnormalized }, lod);
}

/// Where a lookup is reading. S and T are the usual two; R is the third, which names a layer of
/// an array, a slice of a 3D image, or -- for a cube lookup -- the third direction of the vector
/// the three of them make up.
pub const Coord = struct {
    s: f32,
    t: f32,
    r: f32 = 0,
    unnormalized: bool = false,
    /// A cube lookup, where the three coordinates are a direction rather than a position: the
    /// largest of them picks a face and the other two, divided by it, are the position on that
    /// face. This is what `tmuscm` asks for.
    cube: bool = false,
};

/// Where a lookup lands, counted in texels of the base level: the cube transform applied and the
/// normalised scaling undone. This is the quantity a level of detail is worked out from, and it
/// is public because the rate it changes at belongs to the lookup as a whole -- a single sample
/// has one lane of it and no neighbour to difference against, while the texture unit holds all
/// sixteen. The record's flips are left out on purpose: mirroring an axis negates a rate without
/// changing how fast it moves, and a level of detail is chosen from the magnitude.
pub fn texelCoord(tex: TextureState, coord: Coord) struct { s: f32, t: f32 } {
    var cs = coord.s;
    var ct = coord.t;
    if (coord.cube) {
        const face = cubeFace(coord.s, coord.t, coord.r);
        cs = face.s;
        ct = face.t;
    }
    // Unnormalised coordinates are already in texels; normalised ones are a fraction of the
    // picture, so the picture's size is what turns them into texels.
    if (coord.unnormalized and !coord.cube) return .{ .s = cs, .t = ct };
    return .{
        .s = cs * @as(f32, @floatFromInt(tex.width)),
        .t = ct * @as(f32, @floatFromInt(tex.height)),
    };
}

/// The same lookup, with the third coordinate and the cube flag a caller can reach.
pub fn sampleAt(
    m: *mmu.Mmu,
    tex: TextureState,
    samp: SamplerState,
    coord: Coord,
    lod: ?f32,
) Error!Texel {
    if (tex.extended) return error.UnsupportedTexture;

    // A cube lookup reduces to an ordinary one on a face: six faces laid out as six layers, in
    // the order GL names them. Dividing by the largest coordinate projects the direction onto
    // that face's plane, which is the whole of cube mapping.
    var s = coord.s;
    var t = coord.t;
    var layer: f32 = coord.r;
    var unnormalized = coord.unnormalized;
    if (coord.cube) {
        const face = cubeFace(coord.s, coord.t, coord.r);
        s = face.s;
        t = face.t;
        layer = @floatFromInt(face.index);
        // A face's coordinates come out of the projection already between zero and one, whatever
        // the direction was, so they are normalised whether or not the lookup said so.
        unnormalized = false;
    }

    const levels = levelLayout(
        tex.format,
        tex.width,
        tex.height,
        tex.max_level,
        true,
        tex.level_0_strictly_uif,
    ) orelse return error.UnsupportedTexture;

    var cs = s;
    var ct = t;
    if (tex.flip_s_and_t) std.mem.swap(f32, &cs, &ct);
    if (tex.flip_x) cs = 1.0 - cs;
    if (tex.flip_y) ct = 1.0 - ct;

    // Which level, and whether two of them are blended. A magnifying lookup is always on the base
    // level: there is nothing larger to go to.
    const base: u32 = tex.base_level;
    const top: u32 = @max(tex.max_level, tex.base_level);
    // The level the sampler asks for, which is not quite the one it was given: the fixed bias is
    // added and the result held inside the sampler's own range. An infinite level of detail would
    // otherwise be turned into a whole number further down, which is not a thing a `u32` can hold.
    const asked = (lod orelse 0.0) + samp.bias;
    const d = @min(@max(if (std.math.isNan(asked)) 0.0 else asked, samp.min_lod), samp.max_lod);
    const magnifying = d <= 0.0;
    if (lod == null and top != base and !samp.min_nearest) return error.UnsupportedTexture;

    // Which layer: a slice of a 3D image or a face or element of an array, whose levels are the
    // same shape and sit `array_stride` apart. A model that ignored it would read layer zero for
    // every lookup, so a cube map would show one face six times.
    const layers = @max(tex.depth, 1);
    const slice: u32 = if (layers <= 1) 0 else @min(
        @as(u32, @intFromFloat(@max(@round(if (coord.cube or unnormalized) layer else layer * @as(f32, @floatFromInt(layers))), 0.0))),
        layers - 1,
    );
    var layered = tex;
    layered.base = tex.base +% slice *% tex.array_stride;

    const filter_nearest = if (magnifying) samp.mag_nearest else samp.min_nearest;
    const chosen = @min(base + @as(u32, @intFromFloat(@max(@floor(d), 0.0))), top);
    const one = try sampleLevel(m, layered, samp, levels[chosen], chosen, cs, ct, unnormalized, filter_nearest);

    // Between two levels, where the sampler asked for it and there is a level to go to. The
    // fraction of the level of detail is the weight: that is the whole of trilinear filtering,
    // and without it a minified texture steps visibly as it crosses a level boundary.
    var raw = one;
    if (!samp.mip_nearest and !magnifying and chosen < top) {
        const next = try sampleLevel(m, layered, samp, levels[chosen + 1], chosen + 1, cs, ct, unnormalized, filter_nearest);
        const w = d - @floor(d);
        for (&raw, one, next) |*c, a, b| c.* = a + (b - a) * w;
    }

    var out: Texel = undefined;
    for (&out, tex.swizzle) |*c, sw| {
        c.* = switch (sw) {
            .zero => 0,
            .one => 1,
            .red => raw[0],
            .green => raw[1],
            .blue => raw[2],
            .alpha => raw[3],
            else => 0,
        };
    }
    return out;
}

/// One level, filtered. Nearest takes the texel the coordinate lands in; linear takes the four it
/// lands between and weighs each by how much of it the coordinate covers -- which is why the
/// coordinate is shifted half a texel first: a coordinate in the middle of a texel should be that
/// texel alone, and the centres are what the weights are measured between.
fn sampleLevel(
    m: *mmu.Mmu,
    tex: TextureState,
    samp: SamplerState,
    level: Level,
    index: u32,
    s: f32,
    t: f32,
    unnormalized: bool,
    nearest: bool,
) Error!Texel {
    // A level's own size in pixels, which is what a normalised coordinate is scaled by: the
    // padding a level carries is not part of the picture, and neither is the rounding up to whole
    // microtiles that `level.width` has already had.
    const w = minify(tex.width, @intCast(@min(index, 31)));
    const h = minify(tex.height, @intCast(@min(index, 31)));

    const fs = if (unnormalized) s else s * @as(f32, @floatFromInt(w));
    const ft = if (unnormalized) t else t * @as(f32, @floatFromInt(h));

    if (nearest) return wrappedTexel(m, tex, samp, level, @floor(fs), @floor(ft), w, h);

    const x0 = @floor(fs - 0.5);
    const y0 = @floor(ft - 0.5);
    const wx = fs - 0.5 - x0;
    const wy = ft - 0.5 - y0;
    const c00 = try wrappedTexel(m, tex, samp, level, x0, y0, w, h);
    const c10 = try wrappedTexel(m, tex, samp, level, x0 + 1, y0, w, h);
    const c01 = try wrappedTexel(m, tex, samp, level, x0, y0 + 1, w, h);
    const c11 = try wrappedTexel(m, tex, samp, level, x0 + 1, y0 + 1, w, h);
    var out: Texel = undefined;
    for (&out, c00, c10, c01, c11) |*c, a, bb, cc, dd| {
        c.* = (a * (1 - wx) + bb * wx) * (1 - wy) + (cc * (1 - wx) + dd * wx) * wy;
    }
    return out;
}

/// One texel, with the coordinate brought into the image the way the wrap modes say. A coordinate
/// the border mode puts outside reads no texel at all: the sampler's own border colour stands in.
fn wrappedTexel(
    m: *mmu.Mmu,
    tex: TextureState,
    samp: SamplerState,
    level: Level,
    fx: f32,
    fy: f32,
    w: u32,
    h: u32,
) Error!Texel {
    const ix = texture.wrapCoord(fx, w, samp.wrap_s);
    const iy = texture.wrapCoord(fy, h, samp.wrap_t);
    if (ix == null or iy == null) return .{
        @bitCast(samp.border[0]),
        @bitCast(samp.border[1]),
        @bitCast(samp.border[2]),
        @bitCast(samp.border[3]),
    };
    return texelAtLevel(m, tex, level, ix.?, iy.?);
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

test "a microtile is sixty-four bytes however wide a pixel is" {
    // A microtile is a fixed 64 bytes, so its shape follows the format: four by four for a
    // 32-bit pixel, eight by eight for a byte. A sampler with the shape wrong reads a texel from
    // the right tile and the wrong place in it, which looks like a texture shredded into squares.
    try testing.expectEqual(@as(u32, 64), utileWidth(4) * utileHeight(4) * 4);
    try testing.expectEqual(@as(u32, 64), utileWidth(1) * utileHeight(1) * 1);
    try testing.expectEqual(@as(u32, 64), utileWidth(2) * utileHeight(2) * 2);
    try testing.expectEqual(@as(u32, 64), utileWidth(8) * utileHeight(8) * 8);
    try testing.expectEqual(@as(u32, 64), utileWidth(16) * utileHeight(16) * 16);
}

test "which arrangement a level takes follows its own size" {
    // Neither record says how a level is laid out: the driver and the chip each work it out from
    // the level's dimensions. Getting the rule wrong gives a sampler the right address arithmetic
    // applied to the wrong arrangement, for some textures and not others.
    try testing.expectEqual(Tiling.raster, tilingFor(4, 64, 64, false, false, false));
    // Four pixels across is one microtile wide, so a line of microtiles
    try testing.expectEqual(Tiling.linear_tile, tilingFor(4, 4, 64, true, false, false));
    try testing.expectEqual(Tiling.linear_tile, tilingFor(4, 64, 4, true, false, false));
    // Eight is one UIF block, sixteen is two
    try testing.expectEqual(Tiling.ublinear_1, tilingFor(4, 8, 64, true, false, false));
    try testing.expectEqual(Tiling.ublinear_2, tilingFor(4, 16, 64, true, false, false));
    try testing.expectEqual(Tiling.uif, tilingFor(4, 64, 64, true, false, false));
    try testing.expectEqual(Tiling.uif_xor, tilingFor(4, 64, 64, true, false, true));
    // A level zero something outside the 3D core also reads stays full UIF whatever its size
    try testing.expectEqual(Tiling.uif, tilingFor(4, 4, 4, true, true, false));
}

test "a pixel's place in a UIF block is the chip's, not raster order" {
    // Within a UIF block the four microtiles are top-left, top-right, bottom-left, bottom-right
    // at 0, 64, 128 and 192 bytes. A sampler that walked them in raster order would exchange the
    // top-right and bottom-left quarters of every block.
    const cpp = 4;
    try testing.expectEqual(@as(u32, 0), pixelOffset(.ublinear_1, cpp, 64, 0, 0, 0));
    try testing.expectEqual(@as(u32, 64), pixelOffset(.ublinear_1, cpp, 64, 0, 4, 0));
    try testing.expectEqual(@as(u32, 128), pixelOffset(.ublinear_1, cpp, 64, 0, 0, 4));
    try testing.expectEqual(@as(u32, 192), pixelOffset(.ublinear_1, cpp, 64, 0, 4, 4));
    // And inside a microtile, raster order
    try testing.expectEqual(@as(u32, 4), pixelOffset(.ublinear_1, cpp, 64, 0, 1, 0));
    try testing.expectEqual(@as(u32, 16), pixelOffset(.ublinear_1, cpp, 64, 0, 0, 1));
}

test "UIF groups run down the image before they run across it" {
    // Four blocks across make a group, and the groups go down the image first. A sampler that
    // laid the groups out in plain raster order would read a 64-pixel-wide texture correctly and
    // a 128-pixel-wide one wrongly, which is the kind of bug that looks like a driver problem.
    const cpp = 4;
    const h = 64; // sixteen blocks down
    // Across within a group
    try testing.expectEqual(@as(u32, 256), pixelOffset(.uif, cpp, h, 0, 8, 0));
    // Down to the next block row, still in the first group
    try testing.expectEqual(@as(u32, 4 * 256), pixelOffset(.uif, cpp, h, 0, 0, 8));
    // Within a block the four microtiles are top-left, top-right, bottom-left and bottom-right at
    // 0, 64, 128 and 192 bytes, as they are in a UBLINEAR level -- what changes between the two
    // arrangements is where the blocks go, not what is inside one.
    try testing.expectEqual(@as(u32, 64), pixelOffset(.uif, cpp, h, 0, 4, 0));
    try testing.expectEqual(@as(u32, 128), pixelOffset(.uif, cpp, h, 0, 0, 4));
    try testing.expectEqual(@as(u32, 192), pixelOffset(.uif, cpp, h, 0, 4, 4));
    // And the first block of the second group of four columns, which is a whole group on: the
    // group holds four columns of all eight block rows this image has, so the block numbered
    // here is (h / 8 - 1) * 4 + 4 = 32, and not the 4 a plain raster order would give it.
    try testing.expectEqual(@as(u32, 32 * 256), pixelOffset(.uif, cpp, h, 0, 32, 0));
}

test "the XOR arrangement exchanges the odd groups' rows" {
    const cpp = 4;
    const h = 1024;
    // In the first group of columns the two agree
    try testing.expectEqual(
        pixelOffset(.uif, cpp, h, 0, 0, 0),
        pixelOffset(.uif_xor, cpp, h, 0, 0, 0),
    );
    // In the second they do not: that group's block rows are exchanged by sixteen
    try testing.expect(pixelOffset(.uif, cpp, h, 0, 32, 0) != pixelOffset(.uif_xor, cpp, h, 0, 32, 0));
    try testing.expectEqual(
        pixelOffset(.uif, cpp, h, 0, 32, 16 * 8),
        pixelOffset(.uif_xor, cpp, h, 0, 32, 0),
    );
}

test "three formats keep their channels the other way round" {
    // Most formats have red in the low bits. RGB565 has blue there, and RGBA4 and RGB5_A1 have
    // alpha there with red at the top. A decoder that treated all of them alike would swap red
    // and blue in exactly those three, which on a photograph is obvious and on a colour ramp is
    // not.
    const red565 = [_]u8{ 0x00, 0xf8 }; // red at the top five bits
    const t565 = decodeTexel(.rgb565, &red565).?;
    try testing.expectEqual(@as(f32, 1.0), t565[0]);
    try testing.expectEqual(@as(f32, 0.0), t565[2]);

    const red4 = [_]u8{ 0x00, 0xf0 }; // red in the top nibble
    const t4 = decodeTexel(.rgba4, &red4).?;
    try testing.expectEqual(@as(f32, 1.0), t4[0]);
    try testing.expectEqual(@as(f32, 0.0), t4[3]);

    const alpha5551 = [_]u8{ 0x01, 0x00 }; // alpha is the bottom bit
    const t5551 = decodeTexel(.rgb5_a1, &alpha5551).?;
    try testing.expectEqual(@as(f32, 1.0), t5551[3]);
    try testing.expectEqual(@as(f32, 0.0), t5551[0]);

    // And an ordinary one, for contrast: red really is in the low bits here
    const rgba = [_]u8{ 0xff, 0x00, 0x00, 0xff };
    const trgba = decodeTexel(.rgba8, &rgba).?;
    try testing.expectEqual(@as(f32, 1.0), trgba[0]);
    try testing.expectEqual(@as(f32, 0.0), trgba[2]);
    try testing.expectEqual(@as(f32, 1.0), trgba[3]);
}

test "a signed format reaches minus one and no further" {
    const minus = [_]u8{0x80}; // -128, which is minus one and a bit
    const t = decodeTexel(.r8_snorm, &minus).?;
    try testing.expectEqual(@as(f32, -1.0), t[0]);
    const one = [_]u8{0x7f};
    try testing.expectEqual(@as(f32, 1.0), decodeTexel(.r8_snorm, &one).?[0]);
}

test "a compressed format is refused rather than read as something else" {
    // ETC2 and the rest store a block of pixels, not a pixel, so there is no texel at a texel's
    // address at all. Reading four bytes there would give a colour, which is worse than nothing.
    try testing.expect(bytesPerPixel(@fromBackingInt(@intCast(32))) == null); // RGB8_ETC2
    try testing.expect(bytesPerPixel(@fromBackingInt(@intCast(48))) == null); // BC1
    var raw: [16]u8 = @splat(0xff);
    try testing.expect(decodeTexel(@fromBackingInt(@intCast(32)), &raw) == null);
}

/// A state record for a `w` by `h` ETC1 texture at `base`. Each test writes its own blocks, so
/// one of the decoding says nothing about the addressing and the other way round -- which is why
/// the two are tested apart.
fn etcTexture(base: u32, w: u32, h: u32) TextureState {
    return .{
        .base = base,
        .width = w,
        .height = h,
        .format = .rgb8_etc2,
        // What Mesa asks for: RGB8 carries no alpha, so the record supplies a one.
        .swizzle = .{ .red, .green, .blue, .one },
    };
}

test "a background-sized ETC1 texture is sampled, not only read texel by texel" {
    // What a real shell asks for and the tests above never did. The ETC1 tests reach the decoder
    // through `texelAt`, which builds a level of its own; a shader reaches it through `sampleAt`,
    // which goes by `levelLayout` and the sampler. Those are two descriptions of the same
    // arrangement, and nothing held them to each other -- a texture that reads perfectly one way
    // could be refused or misplaced the other, which on a screen is a picture that never arrives.
    //
    // A hundred and twenty-eight pixels square is the size a background is: thirty-two blocks
    // across, the first ETC size laid out in full UIF rather than ublinear, so the placement this
    // checks is the one a smaller texture never reaches.
    const ram = try testing.allocator.alloc(u8, 0x8000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;

    // Every block individual mode, table 0, all pixel bits zero, so every pixel takes the first
    // modifier of +2 and a half's channel is its nibble times seventeen plus two.
    //
    // Each block's number is spread over all three channels -- fifteen values apiece, so three
    // thousand blocks apart before two of them agree. A single channel would give only fifteen,
    // and a lookup landing on the wrong block would as often as not land on one wearing the same
    // colour: the test would pass through a misplacement rather than catch it.
    var by: u32 = 0;
    while (by < 32) : (by += 1) {
        var bx: u32 = 0;
        while (bx < 32) : (bx += 1) {
            const n = blockNibbles(bx, by);
            const off = uifBlockOffset(bx, by);
            ram[base + off] = n[0] << 4;
            ram[base + off + 1] = n[1] << 4;
            ram[base + off + 2] = n[2] << 4;
            @memset(ram[base + off + 3 ..][0..5], 0);
        }
    }

    const tex: TextureState = .{
        .base = base,
        .width = 128,
        .height = 128,
        .format = .rgb8_etc2,
        .swizzle = .{ .red, .green, .blue, .one },
        .level_0_strictly_uif = true,
    };
    // The filters a shell actually sets: linear both ways, which is every driver's default and not
    // the nearest the other tests use.
    const samp: SamplerState = .{ .mag_nearest = false, .min_nearest = false };

    // Pixels spread over the grid, each the top-left of its block so that a linear lookup landing
    // exactly on a texel centre takes that texel and no neighbour.
    //
    // Thirty-two blocks across is four UIF blocks across, so the whole image is a single
    // four-column group and the arithmetic that moves one group past another never engages at
    // this size -- the test above it covers that. What these reach is the placement inside a
    // group: which microtile of a UIF block, and which block of the column as it runs down.
    // Among them, two that pick the microtiles apart: the block at (5, 0) is in the right-hand
    // microtile of its UIF block and the top row of it, and the one at (0, 2) is in the left-hand
    // microtile and the bottom row. A point in neither half or in both cannot tell the two offsets
    // apart, because sixty-four and a hundred and twenty-eight add to the same thing either way.
    for ([_][2]u32{ .{ 0, 0 }, .{ 4, 0 }, .{ 20, 0 }, .{ 0, 8 }, .{ 32, 0 }, .{ 0, 4 }, .{ 0, 16 }, .{ 124, 124 } }) |at| {
        const x = at[0];
        const y = at[1];
        const s_norm = (@as(f32, @floatFromInt(x)) + 0.5) / 128.0;
        const t_norm = (@as(f32, @floatFromInt(y)) + 0.5) / 128.0;
        const got = try sample(&m, tex, samp, s_norm, t_norm, false, null);

        // What the block at that position says, worked out from where this test put it rather
        // than from either path under test. All three channels, because all three together are
        // what name the block.
        const n = blockNibbles(x / 4, y / 4);
        for (0..3) |c| {
            const want: f32 = @as(f32, @floatFromInt(@as(u32, n[c]) * 17 + 2)) / 255.0;
            try testing.expectEqual(want, got[c]);
        }

        // And the same pixel the way the other ETC tests read it, so the two paths are held to
        // each other and not each to itself.
        const direct = try texelAt(&m, tex, x, y);
        for (0..3) |c| try testing.expectEqual(direct[c], got[c]);
    }
}

/// A block's number as three nibbles, one a channel, so that every block of a thirty-two by
/// thirty-two grid wears a colour of its own.
fn blockNibbles(bx: u32, by: u32) [3]u8 {
    const i = by * 32 + bx;
    return .{
        @intCast(i % 15 + 1),
        @intCast(i / 15 % 15 + 1),
        @intCast(i / 225 % 15 + 1),
    };
}

/// Where block `bx`, `by` of a 128-by-128 ETC1 texture sits, worked out from the arrangement
/// rather than by calling the code that is under test: UIF blocks of eight by four blocks, in
/// groups of four columns that run the full height before the next group begins.
fn uifBlockOffset(bx: u32, by: u32) u32 {
    const ub_x = bx / 8;
    const ub_y = by / 4;
    const in_x = bx % 8;
    const in_y = by % 4;
    // Thirty-two block rows over four to a UIF block is eight of them down.
    const id = (ub_x / 4) * (8 * 4) + ub_y * 4 + ub_x % 4;
    // Inside a UIF block: four microtiles of four by two blocks, the right one 64 bytes on and
    // the lower one 128.
    const in_block = (if (in_y >= 2) @as(u32, 128) else 0) + (if (in_x >= 4) @as(u32, 64) else 0);
    return id * 256 + in_block + (in_x % 4) * 8 + (in_y % 2) * 32;
}

test "an ETC1 block's two halves get their own base colour" {
    // Worked through by hand from the block's own bits rather than from this decoder. Individual
    // mode, table 0, every pixel's two bits zero so every one takes the first modifier, +2:
    //   byte 0 = 0x80   red 8 in the first half, 0 in the second; a four-bit channel is times 17
    //   byte 1 = 0x00   no green anywhere
    //   byte 2 = 0x00   no blue
    //   byte 3 = 0x00   tables 0 and 0, not differential, not flipped -- so left half, right half
    // First half red is 8 * 17 + 2 = 138; second half 0 * 17 + 2 = 2.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..8], &[_]u8{ 0x80, 0x00, 0x00, 0x00, 0, 0, 0, 0 });

    const tex = etcTexture(base, 4, 4);
    const left = try texelAt(&m, tex, 0, 0);
    try testing.expectEqual(@as(f32, 138.0 / 255.0), left[0]);
    try testing.expectEqual(@as(f32, 2.0 / 255.0), left[1]);
    // The right half of the same block, which is the whole point of the mode: one block, two
    // colours. A decoder that read the first half's colour for all sixteen pixels would give a
    // picture that looks right until something put detail inside a block.
    const right = try texelAt(&m, tex, 2, 0);
    try testing.expectEqual(@as(f32, 2.0 / 255.0), right[0]);
    // And alpha is one: RGB8 carries none, and the record's swizzle is what supplies it.
    try testing.expectEqual(@as(f32, 1.0), left[3]);
}

test "a differential block's second half is the first plus a delta" {
    // The other ETC1 mode, again by hand. byte 0 = 0x81 is a five-bit red of 16 and a delta of
    // +1; byte 3 = 0x02 sets the differential bit. A five-bit channel is widened by repeating
    // its top bits: 16 -> (16 << 3) | (16 >> 2) = 132, and 17 -> 140. Both take the +2 modifier.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..8], &[_]u8{ 0x81, 0x00, 0x00, 0x02, 0, 0, 0, 0 });

    const tex = etcTexture(base, 4, 4);
    try testing.expectEqual(@as(f32, 134.0 / 255.0), (try texelAt(&m, tex, 0, 0))[0]);
    try testing.expectEqual(@as(f32, 142.0 / 255.0), (try texelAt(&m, tex, 2, 0))[0]);
}

test "the three block modes ETC1 cannot express are read, not taken for differential blocks" {
    // ETC2 spends the encodings where a differential base colour would run outside its five bits
    // on three modes of its own. An ETC1 encoder never emits one, but an ETC2 encoder may, and
    // reading one as a differential block gives a plausible wrong colour -- the hardest kind of
    // fault to find, because the texture still looks like a texture.
    //
    // byte 0 = 0x07 is a red of 0 with a delta of -1, which runs below zero: that is T mode.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    const tex = etcTexture(base, 4, 4);

    // T mode, with both bases black and a distance of three: the four paint colours are black,
    // black plus three, black, black minus three -- so pixel zero is not the red a differential
    // read would give it.
    //
    // Its first base colour is a red of three in four bits, which widens to 0x33; a differential
    // read of the same bytes would have given a red of zero, so this one value tells the two
    // readings apart.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x07, 0x00, 0x00, 0x02, 0, 0, 0, 0 });
    const t = try texelAt(&m, tex, 0, 0);
    try testing.expectApproxEqAbs(@as(f32, 0x33) / 255.0, t[0], 0.001);

    // Green overflowing means H, blue means planar, and each is read its own way. Planar's whole
    // point is that a step across the block changes the colour smoothly, which is something no
    // choice-of-four mode can do -- so a planar block with differing corners must differ across
    // it. These bytes put a bright red at the horizontal corner.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x00, 0x00, 0xf9, 0x7e, 0, 0, 0, 0 });
    try testing.expectEqual(texture.Etc2Mode.planar, texture.etc2Mode(ram[base..][0..8]));
    const left = try texelAt(&m, tex, 0, 0);
    const right = try texelAt(&m, tex, 3, 0);
    try testing.expect(right[0] > left[0]);

    // The same bits without the differential bit are an individual block, which is read as one.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x07, 0x00, 0x00, 0x00, 0, 0, 0, 0 });
    _ = try texelAt(&m, tex, 0, 0);
}

test "a punchthrough block's cleared pixel is a hole, not a colour with its alpha cleared" {
    // RGB8 punchthrough spends the differential bit on an opaque flag, and in a block that is
    // not opaque the selector that would have named the second modifier names a hole instead.
    // Every channel of a hole is zero: a model that kept the colour and only cleared the alpha
    // would show that colour wherever something blended rather than tested.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    var tex = etcTexture(base, 4, 4);
    tex.format = .rgb8_punchthrough_alpha1;
    tex.swizzle = .{ .red, .green, .blue, .alpha };

    // A bright base, the opaque bit clear, and pixel (0,0) given selector 2: msb set, lsb clear.
    var b: [8]u8 = @splat(0);
    b[0] = 0xf8; // red base 31
    b[1] = 0xf8;
    b[2] = 0xf8;
    b[3] = 0; // not opaque, table 0, not flipped
    std.mem.writeInt(u16, b[4..6], 1 << 0, .big); // msb of pixel (0, 0)
    @memcpy(ram[base..][0..8], &b);

    const hole = try texelAt(&m, tex, 0, 0);
    try testing.expectEqual(@as(f32, 0.0), hole[3]);
    try testing.expectEqual(@as(f32, 0.0), hole[0]);

    // With the opaque bit set the same selector is an ordinary colour.
    b[3] = 2;
    @memcpy(ram[base..][0..8], &b);
    const solid = try texelAt(&m, tex, 0, 0);
    try testing.expectEqual(@as(f32, 1.0), solid[3]);
    try testing.expect(solid[0] > 0.5);
}

test "an RGBA8 EAC texture reads its alpha from the first of its two blocks" {
    // Sixteen bytes a block: the EAC alpha first and the ETC2 colour second. Reading them the
    // other way round gives a plausible picture with nonsense for an alpha, so this checks that
    // a known alpha and a known colour each come from the half that holds them.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    var tex = etcTexture(base, 4, 4);
    tex.format = .rgba8_etc2_eac;
    tex.swizzle = .{ .red, .green, .blue, .alpha };

    var b: [16]u8 = @splat(0);
    // Alpha: base 255, multiplier 0, table 0 -- the modifier is then taken unscaled, so the
    // alpha stays near the top rather than dropping to nothing.
    b[0] = 255;
    b[1] = 0x10;
    // Colour: an individual block with a bright red in its first half.
    b[8] = 0xf0;
    @memcpy(ram[base..][0..16], &b);

    const texel = try texelAt(&m, tex, 0, 0);
    try testing.expect(texel[3] > 0.9);
    try testing.expect(texel[0] > 0.9);
    // Green is its base of zero plus the first table's first step, which is two -- the colour
    // half being read as a colour block and not as more alpha.
    try testing.expectApproxEqAbs(@as(f32, 2) / 255.0, texel[1], 0.001);
}

test "a compressed format's block size decides how far apart its blocks sit" {
    // Eight bytes a block or sixteen changes every offset in the level, so a format read with
    // the wrong block size gives the right picture only for its first block.
    try testing.expectEqual(@as(u32, 8), blockOf(.rgb8_etc2).?.bytes);
    try testing.expectEqual(@as(u32, 8), blockOf(.bc1).?.bytes);
    try testing.expectEqual(@as(u32, 16), blockOf(.rgba8_etc2_eac).?.bytes);
    try testing.expectEqual(@as(u32, 16), blockOf(.bc3).?.bytes);
    try testing.expectEqual(@as(u32, 16), blockOf(.rg11_eac).?.bytes);
    // And an uncompressed format has no blocks at all, so nothing takes that path.
    try testing.expectEqual(@as(?Block, null), blockOf(.rgba8));
}

test "a compressed level is arranged by its size in blocks, not in pixels" {
    // The thing that makes a compressed texture work at all. A 64 by 64 ETC1 image is 16 by 16
    // blocks of eight bytes, and eight-byte texels sit four across and two down in a microtile --
    // so sixteen blocks across is two UIF block columns, not the many a 64-pixel width would be.
    // A sampler that chose the arrangement from the pixel count would read a different block for
    // every coordinate past the first column and come back with noise.
    try testing.expectEqual(Tiling.ublinear_2, tilingFor(8, 16, 16, true, false, false));
    try testing.expectEqual(Tiling.uif, tilingFor(8, 64, 64, true, false, false));
}

test "a block sits where a texel of its own size would sit" {
    // The block is addressed exactly as an eight-byte texel: the block next door is eight bytes
    // on, and the ninth block across is a whole UIF block column on -- 256 bytes -- because that
    // is where an eight-byte texel at (8, 0) would be. Pixels (0,0), (4,0) and (32,0) are in
    // those three blocks, so each is written a red the others do not have.
    const ram = try testing.allocator.alloc(u8, 0x4000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    // Individual mode, table 0, all bits zero: the first half's red is the top nibble times 17,
    // plus the +2 modifier.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x10, 0, 0, 0, 0, 0, 0, 0 }); // red 1 * 17 + 2 = 19
    @memcpy(ram[base + 8 ..][0..8], &[_]u8{ 0x20, 0, 0, 0, 0, 0, 0, 0 }); // 2 * 17 + 2 = 36
    @memcpy(ram[base + 256 ..][0..8], &[_]u8{ 0x30, 0, 0, 0, 0, 0, 0, 0 }); // 3 * 17 + 2 = 53

    const tex = etcTexture(base, 64, 64);
    try testing.expectEqual(@as(f32, 19.0 / 255.0), (try texelAt(&m, tex, 0, 0))[0]);
    try testing.expectEqual(@as(f32, 36.0 / 255.0), (try texelAt(&m, tex, 4, 0))[0]);
    try testing.expectEqual(@as(f32, 53.0 / 255.0), (try texelAt(&m, tex, 32, 0))[0]);
}

/// A void extent block: one colour over the whole block, which is the simplest thing an ASTC
/// block can say and so what these tests use to check the wiring rather than the decoding. The
/// nine low bits are the void extent's own pattern, bit 9 clear says LDR, the four extent
/// coordinates are all ones ("no extent recorded"), and the colour sits in the top four words as
/// UNORM16 -- of which the chip keeps the high byte.
fn voidExtentBlock(r: u8, g: u8, b: u8, a: u8) [16]u8 {
    return .{
        0xfc, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0x00, r,    0x00, g,    0x00, b,    0x00, a,
    };
}

test "an ASTC texture is read through the texture unit, block shape and all" {
    // The decoding itself is checked against the reference decoder in astc.zig; what is checked
    // here is that a format number reaches it as the right block shape, that sixteen bytes are
    // read for a block, and that the alpha an ASTC block carries comes through rather than being
    // supplied by the record.
    const ram = try testing.allocator.alloc(u8, 0x4000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..16], &voidExtentBlock(0x40, 0x80, 0xc0, 0xff));

    const tex: TextureState = .{
        .base = base,
        .width = 8,
        .height = 8,
        .format = .astc_8x8,
        .swizzle = .{ .red, .green, .blue, .alpha },
    };
    const t = try texelAt(&m, tex, 3, 5);
    try testing.expectEqual(@as(f32, 0x40.0 / 255.0), t[0]);
    try testing.expectEqual(@as(f32, 0x80.0 / 255.0), t[1]);
    try testing.expectEqual(@as(f32, 0xc0.0 / 255.0), t[2]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
}

test "an ASTC block covers the pixels its format says it does" {
    // Every ASTC shape is 128 bits, so the block size is the only thing that says where one
    // block ends and the next begins. A 12x12 texture read as 8x8 would find its second block
    // four pixels early and the picture would shear.
    // All fourteen, because the format number is the only thing that says which shape it is and
    // one wrong entry would shear exactly one format's pictures.
    const shapes = [_]struct { f: DataFormat, w: u32, h: u32 }{
        .{ .f = .astc_4x4, .w = 4, .h = 4 },
        .{ .f = .astc_5x4, .w = 5, .h = 4 },
        .{ .f = .astc_5x5, .w = 5, .h = 5 },
        .{ .f = .astc_6x5, .w = 6, .h = 5 },
        .{ .f = .astc_6x6, .w = 6, .h = 6 },
        .{ .f = .astc_8x5, .w = 8, .h = 5 },
        .{ .f = .astc_8x6, .w = 8, .h = 6 },
        .{ .f = .astc_8x8, .w = 8, .h = 8 },
        .{ .f = .astc_10x5, .w = 10, .h = 5 },
        .{ .f = .astc_10x6, .w = 10, .h = 6 },
        .{ .f = .astc_10x8, .w = 10, .h = 8 },
        .{ .f = .astc_10x10, .w = 10, .h = 10 },
        .{ .f = .astc_12x10, .w = 12, .h = 10 },
        .{ .f = .astc_12x12, .w = 12, .h = 12 },
    };
    for (shapes) |sh| {
        try testing.expectEqual(sh.w, blockOf(sh.f).?.width);
        try testing.expectEqual(sh.h, blockOf(sh.f).?.height);
        // Sixteen bytes whichever shape it is: that is what makes a wide block a coarse one.
        try testing.expectEqual(@as(u32, 16), blockOf(sh.f).?.bytes);
        try testing.expectEqual(sh.w, astcBlock(sh.f).?.width);
        try testing.expectEqual(sh.h, astcBlock(sh.f).?.height);
    }
    // And a format that is not ASTC has no ASTC shape, so nothing takes that path by accident.
    try testing.expect(astcBlock(.rgba8) == null);
    try testing.expect(astcBlock(.rgb8_etc2) == null);

    // Two blocks side by side in memory, each a different colour, read through a texture that is
    // two blocks wide. The second has to be found sixteen bytes on, which is where a sixteen-byte
    // texel at (1, 0) sits.
    const ram = try testing.allocator.alloc(u8, 0x4000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..16], &voidExtentBlock(0x11, 0, 0, 0xff));
    @memcpy(ram[base + 16 ..][0..16], &voidExtentBlock(0x22, 0, 0, 0xff));

    const tex: TextureState = .{
        .base = base,
        .width = 8,
        .height = 4,
        .format = .astc_4x4,
        .swizzle = .{ .red, .green, .blue, .alpha },
    };
    try testing.expectEqual(@as(f32, 0x11.0 / 255.0), (try texelAt(&m, tex, 1, 1))[0]);
    try testing.expectEqual(@as(f32, 0x22.0 / 255.0), (try texelAt(&m, tex, 5, 1))[0]);
}

test "a pixel's row inside its block is read the way ETC1 orders them" {
    // ETC1 numbers a block's pixels down each column: the two bits for (x, y) are at x * 4 + y.
    // A VideoCore IV reads the rows bottom up unless told otherwise, which is that core's own
    // quirk and not this one's -- taking its order here would turn every block upside down.
    //
    // Individual mode again, but with the pixel at (0, 0) given the fourth modifier instead of
    // the first: bit 0 of both the most and least significant halves. Table 0's fourth entry is
    // -8, so red there is 8 * 17 - 8 = 128 where the rest of the column is 138.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..8], &[_]u8{ 0x80, 0, 0, 0x00, 0x00, 0x01, 0x00, 0x01 });

    const tex = etcTexture(base, 4, 4);
    try testing.expectEqual(@as(f32, 128.0 / 255.0), (try texelAt(&m, tex, 0, 0))[0]);
    try testing.expectEqual(@as(f32, 138.0 / 255.0), (try texelAt(&m, tex, 0, 1))[0]);
    // And bit 4, which is (1, 0): the next column along, not the next row down.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x80, 0, 0, 0x00, 0x00, 0x10, 0x00, 0x10 });
    try testing.expectEqual(@as(f32, 138.0 / 255.0), (try texelAt(&m, tex, 0, 0))[0]);
    try testing.expectEqual(@as(f32, 128.0 / 255.0), (try texelAt(&m, tex, 1, 0))[0]);
}

test "a sample of an ETC1 texture reaches the shader as a colour" {
    // End to end through the sampler, which is how a shader meets one: a normalised coordinate,
    // nearest texel, and the record's swizzle supplying the alpha that RGB8 does not carry. This
    // is the path a compositor's ETC1 probe takes, and it returned nothing at all before.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    @memcpy(ram[base..][0..8], &[_]u8{ 0x80, 0x00, 0x00, 0x00, 0, 0, 0, 0 });

    const tex = etcTexture(base, 4, 4);
    const t = try sample(&m, tex, .{}, 0.1, 0.1, false, null);
    try testing.expectEqual(@as(f32, 138.0 / 255.0), t[0]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
}

test "a texture state record is read field by field where the chip keeps them" {
    var ram: [256]u8 = @splat(0);
    var m: mmu.Mmu = .{ .ram = &ram };
    // The record is written field by field at the bit offsets the chip's own table gives, so that
    // the test states the layout rather than restating what the reader above believes.
    const set = struct {
        fn f(buf: []u8, start: u16, width: u16, value: u64) void {
            for (0..width) |i| {
                if (value >> @intCast(i) & 1 == 0) continue;
                const at = start + i;
                buf[at / 8] |= @as(u8, 1) << @intCast(at % 8);
            }
        }
    }.f;
    // A 64 by 32 RGBA8 image at 0x4000, flipped in Y, swizzled straight through.
    set(&ram, 0, 32, 0x4000 | 2);
    set(&ram, 58, 14, 64);
    set(&ram, 72, 14, 32);
    set(&ram, 100, 7, @backingInt(DataFormat.rgba8));
    set(&ram, 108, 3, @backingInt(Swizzle.red));
    set(&ram, 111, 3, @backingInt(Swizzle.green));
    set(&ram, 114, 3, @backingInt(Swizzle.blue));
    set(&ram, 117, 3, @backingInt(Swizzle.alpha));

    const t = readTextureState(&m, 0);
    try testing.expectEqual(@as(u32, 0x4000), t.base);
    try testing.expect(t.flip_y);
    try testing.expect(!t.flip_x);
    try testing.expectEqual(@as(u32, 64), t.width);
    try testing.expectEqual(@as(u32, 32), t.height);
    try testing.expectEqual(DataFormat.rgba8, t.format);
    try testing.expectEqual(Swizzle.red, t.swizzle[0]);
    try testing.expectEqual(Swizzle.alpha, t.swizzle[3]);
}

test "a coordinate outside the image is brought in the way the mode says" {
    // The arithmetic is `texture.wrapCoord`, shared with the VideoCore IV's TMU, which wraps the
    // same way and has every one of these modes but the last.
    // Each of these is a different picture at the edge of a texture, and three of them look
    // alike on a coordinate that was in range to begin with -- so the ones that matter are the
    // coordinates outside it.
    try testing.expectEqual(@as(u32, 3), texture.wrapCoord(-1, 4, .repeat).?);
    try testing.expectEqual(@as(u32, 0), texture.wrapCoord(4, 4, .repeat).?);
    try testing.expectEqual(@as(u32, 0), texture.wrapCoord(-1, 4, .clamp).?);
    try testing.expectEqual(@as(u32, 3), texture.wrapCoord(9, 4, .clamp).?);
    try testing.expect(texture.wrapCoord(-1, 4, .border) == null);
    try testing.expect(texture.wrapCoord(4, 4, .border) == null);
    try testing.expectEqual(@as(u32, 2), texture.wrapCoord(2, 4, .border).?);
    // Mirrored, the image runs 0 1 2 3 3 2 1 0 and then round again
    try testing.expectEqual(@as(u32, 3), texture.wrapCoord(4, 4, .mirror).?);
    try testing.expectEqual(@as(u32, 0), texture.wrapCoord(7, 4, .mirror).?);
    try testing.expectEqual(@as(u32, 0), texture.wrapCoord(-1, 4, .mirror).?);
    // Mirrored once, it runs out to the edge and stays there
    try testing.expectEqual(@as(u32, 0), texture.wrapCoord(-1, 4, .mirror_once).?);
    try testing.expectEqual(@as(u32, 3), texture.wrapCoord(-9, 4, .mirror_once).?);
}

test "a texel is read from where the arrangement puts it, not from a raster row" {
    // The proof that the layout matters: a 64 by 64 RGBA8 texture is UIF, so the texel at (8, 0)
    // is a whole UIF block along -- 256 bytes -- and not 32 bytes along as a raster row would
    // have it. A sampler reading raster gets a different texel and no error.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    std.mem.writeInt(u32, ram[base + 256 ..][0..4], 0x0000_00ff, .little); // red, at (8, 0)
    std.mem.writeInt(u32, ram[base + 32 ..][0..4], 0x0000_ff00, .little); // green, where raster would look

    const tex: TextureState = .{ .base = base, .width = 64, .height = 64, .format = .rgba8 };
    const t = try texelAt(&m, tex, 8, 0);
    try testing.expectEqual(@as(f32, 1.0), t[0]);
    try testing.expectEqual(@as(f32, 0.0), t[1]);
}

test "a sample takes the nearest texel and the swizzle the record asked for" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    // A four-wide image is a line of microtiles, so (0,0) is at the base and (1,0) four bytes on.
    std.mem.writeInt(u32, ram[base..][0..4], 0xff00_0000, .little); // alpha only
    const tex: TextureState = .{
        .base = base,
        .width = 4,
        .height = 4,
        .format = .rgba8,
        // Alpha broadcast into red, and one in alpha: a one-channel image read as a grey.
        .swizzle = .{ .alpha, .alpha, .alpha, .one },
    };
    const samp: SamplerState = .{};
    const t = try sample(&m, tex, samp, 0.1, 0.1, false, null);
    try testing.expectEqual(@as(f32, 1.0), t[0]);
    try testing.expectEqual(@as(f32, 1.0), t[1]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
    // And a coordinate in the next texel along reads a texel that was never written
    try testing.expectEqual(@as(f32, 0.0), (try sample(&m, tex, samp, 0.3, 0.1, false, null))[0]);
}

test "a lookup with no explicit level and a minifying filter is refused" {
    // Choosing a level needs the rate the coordinate changes at, which comes from the pixel next
    // door: a single sample is one lane and has no neighbour in it. The texture unit does hold
    // the whole quad and works the level out there, so reaching this function with no level at
    // all means nobody did -- and answering with level zero would be sharp where the hardware
    // blurs, which looks like a win until a minified texture shimmers.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    var mipped: TextureState = .{ .base = 0x1000, .width = 8, .height = 8, .format = .rgba8 };
    mipped.max_level = 3;
    try testing.expectError(error.UnsupportedTexture, sample(&m, mipped, .{ .min_nearest = false }, 0, 0, false, null));
    // With a level named outright there is nothing to work out, so the same texture is read.
    _ = try sample(&m, mipped, .{ .min_nearest = false }, 0, 0, false, 1.0);
}

test "a normalised coordinate reaches the texel its position across the picture names" {
    // Four texels in the top row, read by a coordinate scaled from the picture's own width. A
    // centre is half a texel in, so in a four-wide picture texel two's centre is five eighths of
    // the way across -- and reading the texel before or after it is what a model gets wrong when
    // it scales by the wrong width or rounds the wrong way.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    for (0..4) |i| {
        // Red carries the texel's own number, so the answer says which one was read.
        std.mem.writeInt(u32, ram[base + i * 4 ..][0..4], 0xff00_0000 | @as(u32, @intCast(i + 1)), .little);
    }
    const tex: TextureState = .{ .base = base, .width = 4, .height = 4, .format = .rgba8 };
    const samp: SamplerState = .{};
    for (0..4) |i| {
        const centre = (@as(f32, @floatFromInt(i)) + 0.5) / 4.0;
        const got = try sample(&m, tex, samp, centre, 0.125, false, null);
        const n: u32 = @intFromFloat(@round(got[0] * 255.0));
        try testing.expectEqual(@as(u32, @intCast(i + 1)), n);
    }
}

test "a linear filter blends the four texels the coordinate falls between" {
    // Four texels in a row, two of them bright. A coordinate halfway between a dark and a bright
    // one must come back halfway between the two: nearest would snap to one or the other, and a
    // model that filtered by reading the nearest and calling it linear would look right only
    // where the coordinate happened to land on a texel centre.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    // A four-wide image is a line of microtiles, so the row is four words from the base.
    std.mem.writeInt(u32, ram[base..][0..4], 0x0000_0000, .little); // (0,0) black
    std.mem.writeInt(u32, ram[base + 4 ..][0..4], 0x0000_00ff, .little); // (1,0) full red

    const tex: TextureState = .{ .base = base, .width = 4, .height = 4, .format = .rgba8 };
    const samp: SamplerState = .{ .mag_nearest = false, .wrap_s = .clamp, .wrap_t = .clamp };
    // Texel centres are at 0.5 and 1.5 in texels; 1.0 is exactly between them.
    const mid = try sample(&m, tex, samp, 1.0, 0.5, true, null);
    try testing.expectApproxEqAbs(@as(f32, 0.5), mid[0], 0.01);
    // And on a centre it is that texel alone, which is what the half-texel shift is for.
    const on = try sample(&m, tex, samp, 1.5, 0.5, true, null);
    try testing.expectApproxEqAbs(@as(f32, 1.0), on[0], 0.01);
}

test "an explicit level reads the level, which sits below the address the record carries" {
    // The levels are laid down smallest first and the record points at level zero, so level one
    // is *before* the base in memory. A model that read every level from the base would hand back
    // level zero's texels whatever level was asked for -- a mipmapped texture that never blurs.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    var tex: TextureState = .{ .base = 0x8000, .width = 32, .height = 32, .format = .rgba8 };
    tex.max_level = 2;
    const levels = levelLayout(tex.format, tex.width, tex.height, tex.max_level, true, false).?;
    try testing.expectEqual(@as(u32, 0), levels[0].below_base);
    try testing.expect(levels[1].below_base > 0);
    try testing.expect(levels[2].below_base > levels[1].below_base);

    // A red texel at the start of level zero and a green one at the start of level one.
    std.mem.writeInt(u32, ram[tex.base..][0..4], 0x0000_00ff, .little);
    std.mem.writeInt(u32, ram[tex.base - levels[1].below_base ..][0..4], 0x0000_ff00, .little);

    const samp: SamplerState = .{};
    const l0 = try sample(&m, tex, samp, 0, 0, true, 0.0);
    try testing.expectEqual(@as(f32, 1.0), l0[0]);
    try testing.expectEqual(@as(f32, 0.0), l0[1]);
    const l1 = try sample(&m, tex, samp, 0, 0, true, 1.0);
    try testing.expectEqual(@as(f32, 0.0), l1[0]);
    try testing.expectEqual(@as(f32, 1.0), l1[1]);
}

test "the sampler's own range holds the level of detail inside it" {
    // A driver that is not filtering between levels says so by pinning the range, not by leaving
    // the level out of the lookup: the range belongs to the sampler, so it applies to a level the
    // shader asked for as much as to one worked out from the derivatives. A model that read the
    // asked-for level as it came would read a level the driver had ruled out.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    var tex: TextureState = .{ .base = 0x8000, .width = 32, .height = 32, .format = .rgba8 };
    tex.max_level = 2;
    const levels = levelLayout(tex.format, tex.width, tex.height, tex.max_level, true, false).?;
    // Red at the start of level zero, green at level one, blue at level two.
    std.mem.writeInt(u32, ram[tex.base..][0..4], 0x0000_00ff, .little);
    std.mem.writeInt(u32, ram[tex.base - levels[1].below_base ..][0..4], 0x0000_ff00, .little);
    std.mem.writeInt(u32, ram[tex.base - levels[2].below_base ..][0..4], 0x00ff_0000, .little);

    // Asked for level two, held at one.
    const held: SamplerState = .{ .max_lod = 1 };
    const a = try sample(&m, tex, held, 0, 0, true, 2.0);
    try testing.expectEqual(@as(f32, 1.0), a[1]);

    // Asked for level zero, held at one from below, which is the other end of the same range.
    const floored: SamplerState = .{ .min_lod = 1 };
    const b = try sample(&m, tex, floored, 0, 0, true, 0.0);
    try testing.expectEqual(@as(f32, 1.0), b[1]);

    // And the bias, added before the range is applied: level zero asked for, level one read.
    const biased: SamplerState = .{ .bias = 1.0 };
    const c = try sample(&m, tex, biased, 0, 0, true, 0.0);
    try testing.expectEqual(@as(f32, 1.0), c[1]);
}

test "the level left after the clamp is what decides which filter is used" {
    // The subtle half of the range, and the reason a driver clamps to a two-hundred-and-fifty-
    // sixth rather than to nought: the level of detail that survives the clamp is also what says
    // whether the lookup is magnifying, and so which of the two filters the sampler uses. Clamped
    // to nought the lookup magnifies and takes the magnifying filter; clamped a fraction above it
    // the lookup still minifies, which is what a driver wants for a picture being shrunk even
    // though there is only one level to read.
    const ram = try testing.allocator.alloc(u8, 0x1000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    // Two texels side by side, black and white, so the nearest texel and the blend of the two
    // are plainly different answers.
    std.mem.writeInt(u32, ram[0x100..][0..4], 0x0000_0000, .little);
    std.mem.writeInt(u32, ram[0x104..][0..4], 0x00ff_ffff, .little);
    const tex: TextureState = .{ .base = 0x100, .width = 2, .height = 1, .format = .rgba8 };

    // Nearest when magnifying, blended when minifying, which is the pair that tells them apart.
    const samp: SamplerState = .{ .mag_nearest = true, .min_nearest = false, .max_lod = 0 };
    // Right on the boundary between the two texels, where the blend is half and the nearest texel
    // is the second one.
    const at_nought = try sample(&m, tex, samp, 1.0, 0.5, true, 4.0);
    try testing.expectEqual(@as(f32, 1.0), at_nought[0]);

    var fractional = samp;
    fractional.max_lod = 1.0 / 256.0;
    const above = try sample(&m, tex, fractional, 1.0, 0.5, true, 4.0);
    try testing.expectEqual(@as(f32, 0.5), above[0]);
}

test "the level of detail range and the bias are read from the sampler record" {
    const ram = try testing.allocator.alloc(u8, 0x100);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    // The smallest number each field can hold is a two-hundred-and-fifty-sixth, so a value is
    // written as its whole part times 256. One and a half, three, and a bias of minus one, each
    // a different number so that two fields read from one another's bits would say so.
    std.mem.writeInt(u32, ram[0..4], (0x180 << 8) | (0x300 << 20), .little);
    std.mem.writeInt(u32, ram[4..8], 0xff00, .little);
    const samp = readSamplerState(&m, 0);
    try testing.expectEqual(@as(f32, 1.5), samp.min_lod);
    try testing.expectEqual(@as(f32, 3.0), samp.max_lod);
    try testing.expectEqual(@as(f32, -1.0), samp.bias);
}

test "a level past the first is minified from a power-of-two padding, not from the image" {
    // The rule that catches a model out: a level of nine is followed by levels of four and two,
    // not four and one, because everything past level one is minified from level one rounded up
    // to a power of two. Getting this wrong puts every level after the second at the wrong
    // address, so a texture reads correctly until something samples far enough down it.
    // Asserted on the rule itself, because a level's recorded width is padded out to whole
    // microtiles afterwards and that padding swallows the difference at most sizes: halving nine
    // gives four, already a power of two, and halving ten gives five, which pads back up to the
    // same four. The rule is where the two readings actually part company.
    //
    // Ten halves to five, which rounds up to eight and halves again to four. A model that
    // skipped the rounding would get two.
    try testing.expectEqual(@as(u32, 4), dimensionMpad(10, 2, 1));
    try testing.expectEqual(@as(u32, 2), dimensionMpad(10, 3, 1));
    // And a size where the rounding survives the padding, so the laid-out level shows it too:
    // thirty-four halves to seventeen, which rounds up to thirty-two and halves to sixteen.
    const wide = levelLayout(.rgba8, 34, 34, 3, true, false).?;
    try testing.expectEqual(@as(u32, 16), wide[2].width);
    // A power of two needs no rounding, and comes out the same either way.
    const eight = levelLayout(.rgba8, 8, 8, 3, true, false).?;
    try testing.expectEqual(@as(u32, 4), eight[1].width);
}

test "a compressed level's padding is counted in blocks, not in pixels" {
    // The same rule again, where it is easiest to get wrong: the power-of-two padding applies to
    // the level's size *in blocks*. A sixty-four pixel ETC1 level is sixteen blocks across, so
    // level two is four blocks -- counting the padding in pixels would make it sixteen, and every
    // level past the first would then be read from the wrong place.
    const etc = levelLayout(.rgb8_etc2, 64, 64, 3, true, false).?;
    try testing.expectEqual(@as(u32, 16), etc[0].width);
    try testing.expectEqual(@as(u32, 8), etc[1].width);
    try testing.expectEqual(@as(u32, 4), etc[2].width);
    // And an uncompressed texture of the same pixel size counts the same levels in pixels.
    const plain = levelLayout(.rgba8, 64, 64, 3, true, false).?;
    try testing.expectEqual(@as(u32, 64), plain[0].width);
    try testing.expectEqual(@as(u32, 16), plain[2].width);
}

test "a level's arrangement follows that level's own size" {
    // Each level chooses its arrangement afresh: a big level is UIF and the small ones at the
    // bottom of the same tree are a single line of microtiles. A model that used level zero's
    // arrangement throughout would read the small levels as though they were tiled like the
    // large one.
    const levels = levelLayout(.rgba8, 256, 256, 7, true, false).?;
    try testing.expect(levels[0].tiling == .uif or levels[0].tiling == .uif_xor);
    try testing.expectEqual(Tiling.linear_tile, levels[7].tiling);
}

test "an sRGB texture is converted to linear on the way in" {
    // A texture marked sRGB holds what a display wants, and everything a shader does with a
    // colour is only right in a linear space. Half of full is a long way from half in sRGB: the
    // curve puts 0.5 at about 0.21, and a model that skipped the conversion would light and
    // blend every sRGB texture too brightly.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    std.mem.writeInt(u32, ram[base..][0..4], 0xff80_8080, .little);

    var tex: TextureState = .{ .base = base, .width = 4, .height = 4, .format = .rgba8 };
    const plain = try sample(&m, tex, .{}, 0, 0, true, null);
    try testing.expectApproxEqAbs(@as(f32, 128.0 / 255.0), plain[0], 0.001);

    tex.srgb = true;
    const converted = try sample(&m, tex, .{}, 0, 0, true, null);
    try testing.expectApproxEqAbs(@as(f32, 0.2158), converted[0], 0.001);
    // Alpha is not a colour and keeps its value.
    try testing.expectApproxEqAbs(@as(f32, 1.0), converted[3], 0.001);
}

test "a coordinate outside a bordered texture takes the border colour" {
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const tex: TextureState = .{ .base = 0x100, .width = 4, .height = 4, .format = .rgba8 };
    const samp: SamplerState = .{
        .wrap_s = .border,
        .wrap_t = .border,
        .border = .{ @bitCast(@as(f32, 0.5)), 0, 0, @bitCast(@as(f32, 1.0)) },
    };
    const t = try sample(&m, tex, samp, 1.5, 0.5, false, null);
    try testing.expectEqual(@as(f32, 0.5), t[0]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
}

test "a cube lookup picks its face from the largest of the three coordinates" {
    // A cube map is six faces laid out as six layers, and the direction a shader hands over picks
    // one: the largest coordinate names the axis and its sign the face. A model that ignored the
    // third coordinate would read one face six times, which on a skybox shows as the same wall in
    // every direction.
    try testing.expectEqual(@as(u32, 0), cubeFace(1, 0, 0).index);
    try testing.expectEqual(@as(u32, 1), cubeFace(-1, 0, 0).index);
    try testing.expectEqual(@as(u32, 2), cubeFace(0, 1, 0).index);
    try testing.expectEqual(@as(u32, 3), cubeFace(0, -1, 0).index);
    try testing.expectEqual(@as(u32, 4), cubeFace(0, 0, 1).index);
    try testing.expectEqual(@as(u32, 5), cubeFace(0, 0, -1).index);
    // A direction down the middle of a face reads its centre, whatever the vector's length.
    const centre = cubeFace(0, 0, 5);
    try testing.expectApproxEqAbs(@as(f32, 0.5), centre.s, 0.001);
    try testing.expectApproxEqAbs(@as(f32, 0.5), centre.t, 0.001);
    // And a direction leaning off it lands off centre, in the range a texture is read over.
    const off = cubeFace(0.5, 0, 1);
    try testing.expect(off.s > 0.5 and off.s <= 1.0);
}

test "a layered lookup reads the layer the third coordinate names" {
    // The layers of an array or a 3D image sit `array_stride` apart and the record points at the
    // first. A model that ignored the third coordinate would hand back layer zero for every
    // lookup -- a cube map showing one face six times, or a 3D texture flattened to one slice.
    const ram = try testing.allocator.alloc(u8, 0x8000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    const stride: u32 = 0x400;

    // Red in layer zero, green in layer two.
    std.mem.writeInt(u32, ram[base..][0..4], 0x0000_00ff, .little);
    std.mem.writeInt(u32, ram[base + 2 * stride ..][0..4], 0x0000_ff00, .little);

    var tex: TextureState = .{ .base = base, .width = 4, .height = 4, .format = .rgba8 };
    tex.depth = 4;
    tex.array_stride = stride;

    // Unnormalized, so the third coordinate is the layer outright.
    const l0 = try sampleAt(&m, tex, .{}, .{ .s = 0, .t = 0, .r = 0, .unnormalized = true }, null);
    try testing.expectEqual(@as(f32, 1.0), l0[0]);
    const l2 = try sampleAt(&m, tex, .{}, .{ .s = 0, .t = 0, .r = 2, .unnormalized = true }, null);
    try testing.expectEqual(@as(f32, 0.0), l2[0]);
    try testing.expectEqual(@as(f32, 1.0), l2[1]);
    // A layer past the last is clamped to the last, which is only observable if the last layer
    // holds something: reading past the end of a zeroed buffer gives zero, and so does a layer
    // that happens to be zero. Blue in the last of the four says which of the two happened.
    std.mem.writeInt(u32, ram[base + 3 * stride ..][0..4], 0x00ff_0000, .little);
    const far = try sampleAt(&m, tex, .{}, .{ .s = 0, .t = 0, .r = 99, .unnormalized = true }, null);
    try testing.expectEqual(@as(f32, 1.0), far[2]);
    // And a texture with one layer ignores the coordinate entirely, which is what keeps an
    // ordinary 2D lookup from reading off the end when a stale R is still latched.
    var flat = tex;
    flat.depth = 1;
    const only = try sampleAt(&m, flat, .{}, .{ .s = 0, .t = 0, .r = 3, .unnormalized = true }, null);
    try testing.expectEqual(@as(f32, 1.0), only[0]);
}

test "a compressed texture marked sRGB is converted too, not only an uncompressed one" {
    // The conversion sits on two paths -- the plain one and the block one -- and a texture that
    // is both compressed and sRGB is the common case for colour art, so the block path needs it
    // as much as the other. A model that converted only on one path would light every compressed
    // sRGB texture too brightly.
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const base: u32 = 0x1000;
    // An individual ETC1 block whose first half is a mid grey: 0x88 per channel gives a base of
    // eight in four bits, which widens to 0x88.
    @memcpy(ram[base..][0..8], &[_]u8{ 0x88, 0x88, 0x88, 0x00, 0, 0, 0, 0 });

    var tex = etcTexture(base, 4, 4);
    const plain = try texelAt(&m, tex, 0, 0);
    tex.srgb = true;
    const converted = try texelAt(&m, tex, 0, 0);
    // The curve pulls a mid grey a long way down; whatever the exact value, converted must be
    // well below the stored one rather than equal to it.
    try testing.expect(converted[0] < plain[0] - 0.1);
    try testing.expectApproxEqAbs(srgbToLinear(.{ plain[0], 0, 0, 1 })[0], converted[0], 0.001);
}

test "trilinear filtering blends the two levels, rather than keeping the nearer one" {
    // A fractional level of detail with mipmap filtering asks for a blend of the level below and
    // the level above. Without it a minified texture steps visibly as it crosses a level
    // boundary, which is exactly what mipmapping was supposed to hide.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    var tex: TextureState = .{ .base = 0x8000, .width = 32, .height = 32, .format = .rgba8 };
    tex.max_level = 2;
    const levels = levelLayout(tex.format, tex.width, tex.height, tex.max_level, true, false).?;
    // Level zero black, level one full red.
    std.mem.writeInt(u32, ram[tex.base..][0..4], 0x0000_0000, .little);
    std.mem.writeInt(u32, ram[tex.base - levels[1].below_base ..][0..4], 0x0000_00ff, .little);

    // Mipmap filtering on, and a level of detail exactly between the two.
    const samp: SamplerState = .{ .mip_nearest = false };
    const mid = try sample(&m, tex, samp, 0, 0, true, 0.5);
    try testing.expectApproxEqAbs(@as(f32, 0.5), mid[0], 0.01);
    // A quarter of the way, and the weight follows the fraction rather than snapping.
    const quarter = try sample(&m, tex, samp, 0, 0, true, 0.25);
    try testing.expectApproxEqAbs(@as(f32, 0.25), quarter[0], 0.01);
    // With mipmap filtering off the same level of detail keeps the nearer level alone.
    const snapped = try sample(&m, tex, .{ .mip_nearest = true }, 0, 0, true, 0.5);
    try testing.expectEqual(@as(f32, 0.0), snapped[0]);
}
