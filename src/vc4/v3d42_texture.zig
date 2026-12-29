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
//! What is not here: the compressed formats (ETC2, EAC, BC, ASTC), YUV, 3D and cube images, and
//! mipmap levels past the first. A lookup that needs one of those is refused rather than guessed
//! at, which `qpu42_sim.zig` turns into the shader failing.

const std = @import("std");
const mmu = @import("v3d42_mmu.zig");
const texture = @import("texture.zig");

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
    _,
};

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
    border: [4]u32 = .{ 0, 0, 0, 0 },
};

pub fn readSamplerState(m: *mmu.Mmu, addr: u32) SamplerState {
    const w0 = m.read32(addr);
    const w1 = m.read32(addr +% 4);
    return .{
        .mag_nearest = w0 & (1 << 0) != 0,
        .min_nearest = w0 & (1 << 1) != 0,
        .mip_nearest = w0 & (1 << 2) != 0,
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

/// Reads one texel of level zero at a pixel coordinate already brought into the image.
pub fn texelAt(m: *mmu.Mmu, tex: TextureState, x: u32, y: u32) Error!Texel {
    const cpp = bytesPerPixel(tex.format) orelse return error.UnsupportedTexture;
    const tiling = tilingFor(cpp, tex.width, tex.height, true, tex.level_0_strictly_uif, tex.level_0_xor);
    // The height the layout is worked out against includes whatever padding the driver added to
    // keep the UIF columns out of one another's page-cache sets.
    const padded_h = tex.height + @as(u32, tex.ub_pad) * utileHeight(cpp) * 2;
    const off = pixelOffset(tiling, cpp, padded_h, tex.width * cpp, x, y);
    var raw: [16]u8 = @splat(0);
    m.readBytes(tex.base +% off, raw[0..cpp]);
    return decodeTexel(tex.format, raw[0..cpp]) orelse error.UnsupportedTexture;
}

/// Samples a texture, nearest texel, level zero -- which is every lookup a shader can ask for
/// here. A filtered or mipmapped one is refused rather than answered with the nearest texel and
/// a straight face: a blurred edge that should be sharp is a thing somebody would spend a day
/// looking for.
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
) Error!Texel {
    if (!samp.mag_nearest or !samp.min_nearest) return error.UnsupportedTexture;
    if (tex.max_level != tex.base_level) return error.UnsupportedTexture;
    if (tex.extended or tex.srgb) return error.UnsupportedTexture;

    var cs = s;
    var ct = t;
    if (tex.flip_s_and_t) std.mem.swap(f32, &cs, &ct);
    if (tex.flip_x) cs = 1.0 - cs;
    if (tex.flip_y) ct = 1.0 - ct;

    // A coordinate that is not a number cannot be brought into the image at all; the hardware
    // reads somewhere, but nothing says where, so this reads the first texel rather than
    // pretending to know.
    const fx = if (unnormalized) @floor(cs) else @floor(cs * @as(f32, @floatFromInt(tex.width)));
    const fy = if (unnormalized) @floor(ct) else @floor(ct * @as(f32, @floatFromInt(tex.height)));
    const ix = texture.wrapCoord(fx, tex.width, samp.wrap_s);
    const iy = texture.wrapCoord(fy, tex.height, samp.wrap_t);
    const raw: Texel = if (ix != null and iy != null)
        try texelAt(m, tex, ix.?, iy.?)
    else
        .{
            @bitCast(samp.border[0]),
            @bitCast(samp.border[1]),
            @bitCast(samp.border[2]),
            @bitCast(samp.border[3]),
        };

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
    const t = try sample(&m, tex, samp, 0.1, 0.1, false);
    try testing.expectEqual(@as(f32, 1.0), t[0]);
    try testing.expectEqual(@as(f32, 1.0), t[1]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
    // And a coordinate in the next texel along reads a texel that was never written
    try testing.expectEqual(@as(f32, 0.0), (try sample(&m, tex, samp, 0.3, 0.1, false))[0]);
}

test "a filtered or mipmapped lookup is refused, not answered with the nearest texel" {
    const ram = try testing.allocator.alloc(u8, 0x2000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };
    const tex: TextureState = .{ .base = 0x100, .width = 4, .height = 4, .format = .rgba8 };
    try testing.expectError(error.UnsupportedTexture, sample(&m, tex, .{ .mag_nearest = false }, 0, 0, false));
    var mipped = tex;
    mipped.max_level = 3;
    try testing.expectError(error.UnsupportedTexture, sample(&m, mipped, .{}, 0, 0, false));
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
    const t = try sample(&m, tex, samp, 1.5, 0.5, false);
    try testing.expectEqual(@as(f32, 0.5), t[0]);
    try testing.expectEqual(@as(f32, 1.0), t[3]);
}
