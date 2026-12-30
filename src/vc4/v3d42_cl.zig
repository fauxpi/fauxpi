//! Reading a V3D 4.2 control list: the stream of packets a driver builds in memory and hands to
//! the binner or the renderer by writing its start and end addresses.
//!
//! A control list is a byte stream, not an array: each packet is one opcode byte and then as many
//! payload bytes as that opcode has, and the only way to find the next packet is to know how long
//! this one is. So the length table below is not a convenience -- it is the grammar, and a single
//! wrong entry does not produce a wrong packet, it desynchronises the whole list from that point
//! on and turns everything after it into noise.
//!
//! Which makes reading a V3D 4.2 list as a VideoCore IV's the trap worth naming. The two use the
//! same mechanism and overlapping opcodes, but only ten of the codes mean the same thing in both.
//! Code 29 is Load Tile Buffer General on a VideoCore IV and **Store** Tile Buffer General here.
//! A list read with the wrong table does not fail: it stores where it meant to load, walks on at
//! the wrong stride, and draws nothing in particular.
//!
//! The second new thing is that one opcode is six packets. Tile Rendering Mode Cfg, code 121,
//! carries a three-bit sub-id in its first payload byte, and the six forms configure quite
//! different things: the frame's size, its colour format, its clear values. A VideoCore IV had
//! no need of that -- it had opcodes to spare -- so a decoder grown from that one has nowhere to
//! put the distinction and silently takes all six for whichever it implemented.
//!
//! The lengths come from Mesa's `src/broadcom/cle/v3d_packet.xml`, taking the 4.2 variant where a
//! packet has more than one, and were checked against the encoder Dazzle carries in its own
//! `src/vc4/v3d_cl.zig`.

const std = @import("std");
const mmu = @import("v3d42_mmu.zig");

/// Every packet V3D 4.2 defines that a driver building a frame actually emits. The numbers are
/// the opcode bytes, and the gaps are real: the chip's opcode space is not dense.
pub const Packet = enum(u8) {
    halt = 0,
    nop = 1,
    flush = 4,
    flush_all_state = 5,
    start_tile_binning = 6,
    increment_semaphore = 7,
    wait_on_semaphore = 8,
    end_of_rendering = 13,
    branch_to_auto_chained_sub_list = 15,
    branch = 16,
    branch_to_sub_list = 17,
    return_from_sub_list = 18,
    flush_vcd_cache = 19,
    start_address_of_generic_tile_list = 20,
    branch_to_implicit_tile_list = 21,
    supertile_coordinates = 23,
    clear_tile_buffers = 25,
    end_of_loads = 26,
    end_of_tile_marker = 27,
    store_tile_buffer_general = 29,
    load_tile_buffer_general = 30,
    indexed_prim_list = 32,
    vertex_array_prims = 36,
    index_buffer_setup = 44,
    set_instance_id = 54,
    prim_list_format = 56,
    gl_shader_state = 64,
    vcm_cache_size = 71,
    transform_feedback_specs = 74,
    stencil_cfg = 80,
    blend_enables = 83,
    blend_cfg = 84,
    blend_constant_color = 86,
    color_write_masks = 87,
    zero_all_centroid_flags = 88,
    sample_state = 91,
    occlusion_query_counter = 92,
    cfg_bits = 96,
    zero_all_flat_shade_flags = 97,
    zero_all_non_perspective_flags = 99,
    point_size = 104,
    line_width = 105,
    depth_offset = 106,
    clip_window = 107,
    viewport_offset = 108,
    clipper_z_min_max_clipping_planes = 109,
    clipper_xy_scaling = 110,
    clipper_z_scale_and_offset = 111,
    number_of_layers = 119,
    tile_binning_mode_cfg = 120,
    tile_rendering_mode_cfg = 121,
    multicore_rendering_supertile_cfg = 122,
    multicore_rendering_tile_list_set_base = 123,
    tile_coordinates = 124,
    tile_coordinates_implicit = 125,
    tile_list_initial_block_size = 126,
    _,
};

/// The longest a packet gets, opcode byte included: the thirteen bytes a Tile Rendering Mode Cfg
/// or a Clip Window takes. A walker copies a packet out of memory into a buffer this size, so a
/// table below that grew a longer packet without this growing with it would truncate it.
pub const max_packet_length = 13;

/// How many bytes a packet occupies, opcode byte included. Returns null for an opcode V3D 4.2
/// does not define, which has to stop the walk: with no length there is no next packet, and
/// guessing one turns the rest of the list into whatever the guess made of it.
pub fn packetLength(code: u8) ?u8 {
    return switch (code) {
        0, 1, 4, 5, 6, 7, 8, 13, 18, 19, 26, 27, 88, 97, 99, 125 => 1,
        21, 25, 56, 71, 74, 83, 119, 126 => 2,
        23 => 3,
        96, 124 => 4,
        15, 16, 17, 54, 64, 84, 87, 91, 92, 104, 105, 123 => 5,
        80 => 6,
        20, 44, 86, 106, 107, 108, 109, 110, 111, 120, 121, 122 => 9,
        32, 36 => 10,
        29, 30 => 13,
        else => null,
    };
}

/// The six things Tile Rendering Mode Cfg can be, named by the three bits at the bottom of its
/// first payload byte.
pub const RenderModeCfg = enum(u3) {
    common = 0,
    color = 1,
    zs_clear_values = 2,
    clear_colors_part1 = 3,
    clear_colors_part2 = 4,
    clear_colors_part3 = 5,
    _,
};

/// How a tile's colour buffer is laid out in memory. A Pi 4's display wants raster, but the
/// chip's own preference is one of the UIF tilings, so a driver says which every frame.
pub const MemoryFormat = enum(u3) {
    raster = 0,
    lineartile = 1,
    ub_linear_1 = 2,
    ub_linear_2 = 3,
    uif_no_xor = 4,
    uif_xor = 5,
    _,
};

/// The frame's size and how it is divided, which the binner is told before it starts and the
/// renderer before it walks the tiles. Both have to agree or the tile lists the binner wrote
/// are read for tiles that are not where the renderer looks for them.
pub const TileBinningModeCfg = struct {
    width_in_pixels: u32,
    height_in_pixels: u32,
    /// Which of the chip's cores is to do the binning, for a chip that has more than one.
    /// A BCM2711 has one.
    tile_allocation_block_size: u2 = 0,
    tile_allocation_initial_block_size: u2 = 0,
    multisample: bool = false,
    double_buffer: bool = false,
    number_of_render_targets: u4 = 1,
};

/// What one render target holds, from Tile Rendering Mode Cfg (Colour).
///
/// `internal_bpp` is the tile buffer's own width for this target, not the memory format's: nought
/// is thirty-two bits a pixel, one sixty-four, two a hundred and twenty-eight. It is what decides
/// how much of the clear value means anything, the whole value being `4 << internal_bpp` bytes.
///
/// `internal_type` says what those bits are: see `InternalType`. A target's memory format is a
/// separate matter, named by the store -- the same eight-bit internal type serves every eight-bit
/// format from `rgba8` down to `r8`.
pub const RenderTarget = struct {
    internal_bpp: u2 = 0,
    internal_type: u4 = 2,
    clamp: u2 = 0,
};

pub const RenderColor = struct {
    targets: [4]RenderTarget = @splat(.{}),
};

/// What a render target's bits are, which says how to read the colour a frame clears it to. The
/// integer forms are the ones a shader writes with an integer tile-buffer write, which this model
/// refuses, so nothing can fill one correctly and the clear is left alone to match.
pub const InternalType = enum(u4) {
    i8 = 0,
    u8 = 1,
    unorm8 = 2,
    i16 = 4,
    u16 = 5,
    f16 = 6,
    i32 = 8,
    u32 = 9,
    f32 = 10,
    _,
};

/// The common form of Tile Rendering Mode Cfg: the frame the renderer is to walk.
pub const RenderCommon = struct {
    number_of_render_targets: u4,
    width_in_pixels: u32,
    height_in_pixels: u32,
    multisample: bool,
    double_buffer: bool,
    early_z_disable: bool,
};

/// Where in memory a tile's colour goes, and in what shape. `address` is zero for a store whose
/// buffer the packet does not name, which is how a frame throws a tile away.
/// How a store turns a multisampled tile into the pixels it writes. A frame that resolves its
/// samples says `four_x`; one writing a multisampled texture for something else to read says
/// `all_samples` and writes four times as much.
pub const DecimateMode = enum(u2) {
    sample_zero = 0,
    four_x = 1,
    all_samples = 3,
    _,
};

pub const TileBufferGeneral = struct {
    buffer_to_store: u4,
    /// How the pixels are to be written: which of the chip's sixty-odd formats.
    output_image_format: u6,
    memory_format: MemoryFormat,
    /// How many bytes a row of the destination takes, which for raster is the only way the chip
    /// knows where the next row begins.
    height_in_ub_or_stride: u20,
    address: u32,
    clear_buffer_being_stored: bool,
    /// How the samples of a multisampled tile become the pixels written. Meaningless for a
    /// single-sampled tile, whose pixels are its samples.
    decimate_mode: DecimateMode,
    /// Whether the buffer in memory has blue where the tile buffer has red, which is what a
    /// driver sets for a BGRA surface -- and most of what a Pi puts on its display is one. A
    /// model that ignored it would draw every frame with red and blue the wrong way round.
    r_b_swap: bool,
    /// Whether the buffer names its channels in the opposite order throughout, which is what an
    /// ABGR surface is.
    channel_reverse: bool,
    /// Whether the rows go to memory bottom-up, counted from `height`, which is what a buffer
    /// scanned out the other way up asks for.
    flip_y: bool,
    /// How tall the buffer is in memory. The chip reads it only to flip, which is why a list
    /// that does not flip may leave it at zero.
    height: u32,
};

/// Where the shader records are, which is how one packet stands for three shaders, their
/// uniforms and their attributes: the address points at a record in memory rather than carrying
/// any of it.
pub const GlShaderState = struct {
    /// The record's address, with the low five bits used as a count of attribute arrays -- the
    /// record being 32-byte aligned, those bits are free.
    address: u32,
    number_of_attribute_arrays: u5,
};

/// A draw: which primitive, how many vertices, and where in the vertex arrays to start.
pub const VertexArrayPrims = struct {
    mode: u8,
    length: u32,
    index_of_first_vertex: u32,
};

/// What a draw is made of. The values above fifteen are the same shapes again with transform
/// feedback turned on -- bit four is the switch, not part of the shape -- so `primitiveOf` takes
/// it off and `transformFeedback` reads it.
pub const Primitive = enum(u3) {
    points = 0,
    lines = 1,
    line_loop = 2,
    line_strip = 3,
    triangles = 4,
    triangle_strip = 5,
    triangle_fan = 6,
    _,
};

pub fn primitiveOf(mode: u8) Primitive {
    return @fromBackingInt(@as(u3, @truncate(mode & 7)));
}

pub fn transformFeedback(mode: u8) bool {
    return mode & 0x10 != 0;
}

/// How many vertices one primitive of a shape is drawn from: a point one, a line two, a triangle
/// three. Zero for a mode V3D 4.2 does not define, which draws nothing rather than reading three
/// vertices and making a triangle of whatever they were.
pub fn verticesPerPrimitive(p: Primitive) u8 {
    return switch (p) {
        .points => 1,
        .lines, .line_loop, .line_strip => 2,
        .triangles, .triangle_strip, .triangle_fan => 3,
        _ => 0,
    };
}

/// How wide one index is. The field holds the width's position rather than the width, so that
/// three sizes fit in two bits.
pub const IndexType = enum(u2) {
    eight = 0,
    sixteen = 1,
    thirty_two = 2,
    _,
};

/// A *f187*: the top sixteen bits of an ordinary 32-bit float, so a sign, all eight bits of
/// exponent and seven of mantissa. Putting the bits back where they came from is the whole of
/// reading one -- what it cost was the low sixteen bits of the mantissa, which is why a driver
/// packs a scale factor this way and never a coordinate.
pub fn f187(raw: u16) f32 {
    return @bitCast(@as(u32, raw) << 16);
}

pub fn indexSize(t: IndexType) u32 {
    return switch (t) {
        .eight => 1,
        .sixteen => 2,
        .thirty_two => 4,
        _ => 0,
    };
}

/// How a fragment's depth is compared with the depth already in the tile. There is no separate
/// switch for the test: a frame that does not want one sends `always` and turns the depth writes
/// off, which is what the driver does.
pub const CompareFunc = enum(u3) {
    never = 0,
    less = 1,
    equal = 2,
    lequal = 3,
    greater = 4,
    notequal = 5,
    gequal = 6,
    always = 7,
};

/// How a line's ends are shaped: cut where the line leaves the pixel's diamond, or square across
/// the direction it runs. The second is what a driver asks for when it smooths lines.
pub const LineRasterization = enum(u2) {
    diamond_exit = 0,
    perp_end_caps = 1,
    _,
};

/// The state a Cfg Bits packet sets: which facings are drawn, how depth is tested and whether it
/// is written, and the switches for blending, stencil and multisampling.
///
/// Every field of it is one draw's business, so like the blending packets it belongs to the draw
/// recorded under it rather than to the list.
/// What a stencil test does to the value it found. The chip's own order (Mesa's `v3d_packet.xml`),
/// which is not the order a GL application names them in.
pub const StencilOp = enum(u3) {
    zero = 0,
    keep = 1,
    replace = 2,
    incr = 3,
    decr = 4,
    invert = 5,
    incwrap = 6,
    decwrap = 7,
};

/// Everything the stencil test does for one facing: packet 80, which a driver sends once when the
/// two facings agree and twice when they do not.
pub const StencilCfg = struct {
    /// What the buffer's value is compared against, masked by `test_mask`, and what `replace`
    /// writes.
    ref: u8,
    /// Which bits of the reference and of the buffer the comparison looks at.
    test_mask: u8,
    test_function: CompareFunc,
    /// What to do when the stencil test fails, when it passes but the depth test fails, and when
    /// both pass. Three separate operations is what makes a shadow volume countable in one pass.
    test_fail_op: StencilOp,
    depth_fail_op: StencilOp,
    pass_op: StencilOp,
    /// Which facings this packet configures. A driver whose two facings agree sends one packet
    /// with both set, so a model that took the first as front-only would leave back faces
    /// untested.
    front: bool,
    back: bool,
    /// Which bits of the buffer an operation may change.
    write_mask: u8,

    /// What the stencil does to a value it found, before the write mask narrows it.
    pub fn apply(self: StencilCfg, op: StencilOp, old: u8) u8 {
        return switch (op) {
            .zero => 0,
            .keep => old,
            .replace => self.ref,
            // Saturating, where the wrapping pair below are not: a depth-fail counter that
            // saturates cannot be undone, and one that wraps can, which is the difference
            // between the two shadow-volume methods.
            .incr => if (old == 0xff) 0xff else old + 1,
            .decr => if (old == 0) 0 else old - 1,
            .invert => ~old,
            .incwrap => old +% 1,
            .decwrap => old -% 1,
        };
    }

    /// The value to store: the operation's result, but only in the bits the write mask allows.
    pub fn write(self: StencilCfg, op: StencilOp, old: u8) u8 {
        return (old & ~self.write_mask) | (self.apply(op, old) & self.write_mask);
    }

    /// Whether the value found passes the test. Both sides are masked, so a test against bits
    /// the mask hides always compares equal.
    pub fn passes(self: StencilCfg, old: u8) bool {
        const a = self.ref & self.test_mask;
        const b = old & self.test_mask;
        return switch (self.test_function) {
            .never => false,
            .less => a < b,
            .equal => a == b,
            .lequal => a <= b,
            .greater => a > b,
            .notequal => a != b,
            .gequal => a >= b,
            .always => true,
        };
    }
};

pub const CfgBits = struct {
    /// Whether a primitive facing the front is drawn, and whether one facing away is. Both off
    /// is how a driver discards the rasteriser's output altogether. A point or a line is always
    /// taken as forward facing, whichever way its widened quad happens to wind.
    forward_facing: bool,
    reverse_facing: bool,
    /// Which winding is the front: clockwise on screen when this is set.
    clockwise: bool,
    depth_offset: bool,
    line_rasterization: LineRasterization,
    /// Zero for one sample a pixel; anything else asks for four.
    oversample: u2,
    wireframe: bool,
    depth_test_function: CompareFunc,
    /// Whether a fragment that passes the test writes its depth back. A frame that tests against
    /// a depth buffer it is not building turns this off.
    z_updates: bool,
    early_z: bool,
    early_z_updates: bool,
    stencil: bool,
    /// The master switch for blending, which the per-target mask in Blend Enables is under: the
    /// driver sets both together, and a target blends only when both say so.
    blend: bool,
    point_fill: bool,
    provoking_vertex: bool,

    /// What the fields mean before a list has sent the packet: everything drawn, depth tested
    /// and written the way the rest of this model did before it read the packet at all. The
    /// chip's own reset state is not documented in Mesa's tables, and a guess of all-zero would
    /// draw neither facing -- a frame that came out empty for want of a packet rather than for
    /// want of a draw.
    pub const default: CfgBits = .{
        .forward_facing = true,
        .reverse_facing = true,
        .clockwise = true,
        .depth_offset = false,
        .line_rasterization = .diamond_exit,
        .oversample = 0,
        .wireframe = false,
        .depth_test_function = .less,
        .z_updates = true,
        .early_z = false,
        .early_z_updates = false,
        .stencil = false,
        .blend = true,
        .point_fill = false,
        .provoking_vertex = false,
    };
};

/// A draw whose vertex numbers are read out of a buffer rather than counted up from a first one.
/// `index_offset` is a count of bytes into that buffer, not of indices: a draw that starts part
/// way through a shared index buffer says so here, and the driver has already multiplied.
pub const IndexedPrimList = struct {
    mode: u8,
    index_type: IndexType,
    length: u32,
    primitive_restarts: bool,
    index_offset: u32,
};

/// What each of the two colours being blended is multiplied by first. The pairs are a value and
/// one minus it, which is why they sit next to each other: a blend almost always wants both ends
/// of the same quantity, one for the colour arriving and one for the colour already there.
pub const BlendFactor = enum(u4) {
    zero = 0,
    one = 1,
    src_color = 2,
    inv_src_color = 3,
    dst_color = 4,
    inv_dst_color = 5,
    src_alpha = 6,
    inv_src_alpha = 7,
    dst_alpha = 8,
    inv_dst_alpha = 9,
    const_color = 10,
    inv_const_color = 11,
    const_alpha = 12,
    inv_const_alpha = 13,
    src_alpha_saturate = 14,
    _,
};

/// What is then done with the two. The first five are arithmetic on the pair; the four after them
/// are the advanced equations, which ignore the factors entirely and combine the colours by a
/// formula of their own.
pub const BlendMode = enum(u4) {
    add = 0,
    sub = 1,
    rsub = 2,
    min = 3,
    max = 4,
    mul = 5,
    screen = 6,
    darken = 7,
    lighten = 8,
    _,
};

/// How one render target blends. Colour and alpha are blended apart, with their own factors and
/// their own mode, which is what lets a target keep its alpha while its colour is mixed.
pub const BlendCfg = struct {
    render_target_mask: u4,
    color_mode: BlendMode,
    color_src: BlendFactor,
    color_dst: BlendFactor,
    alpha_mode: BlendMode,
    alpha_src: BlendFactor,
    alpha_dst: BlendFactor,
};

/// Where the indices are, and how far they go. The size is the whole buffer's, so it is a bound
/// on what a draw may read rather than a count of what it will: the chip faults on a read past
/// it, which is the only thing standing between a draw with a wrong length and the memory after
/// the buffer.
/// How much a primitive's depth is shifted before it is tested and written, which is what stops
/// two surfaces drawn in the same place from fighting over which is in front: a decal on a wall,
/// or the shadow map that is compared against the geometry it was drawn from.
///
/// The offset is `factor` times the primitive's steepest depth slope plus `units` times the
/// smallest depth the buffer can tell apart. On this chip that smallest depth is fixed, not taken
/// from the buffer's own format -- Mesa scales the units it sends by 256 for a 16-bit buffer and
/// leaves them alone otherwise, which only works out if the chip's own step is the 24-bit one, a
/// two-to-the-minus-24th of the range.
///
/// `limit` caps the offset: positive clamps it from above, negative from below, and nought or a
/// NaN means no cap at all. It is a whole 32-bit float, where the other two are the top half of
/// one each -- a format with eight bits of exponent and seven of mantissa, which is coarse but
/// covers the range, these being numbers a driver scales rather than accumulates.
pub const DepthOffset = struct {
    factor: f32,
    units: f32,
    limit: f32,
};

pub const IndexBufferSetup = struct {
    address: u32,
    size: u32,
};

/// One packet, read. Only the packets that carry state a renderer needs are given fields; the
/// rest are recognised by their opcode and their length, which is all a walk needs of them.
pub const Decoded = union(enum) {
    tile_binning_mode_cfg: TileBinningModeCfg,
    render_common: RenderCommon,
    render_color: RenderColor,
    render_clear_colors: struct { which: RenderModeCfg, target: u4, value: u64 },
    render_zs_clear: struct { z: f32, stencil: u8 },
    store_tile_buffer_general: TileBufferGeneral,
    load_tile_buffer_general: TileBufferGeneral,
    gl_shader_state: GlShaderState,
    vertex_array_prims: VertexArrayPrims,
    indexed_prim_list: IndexedPrimList,
    index_buffer_setup: IndexBufferSetup,
    depth_offset: DepthOffset,
    blend_enables: struct { mask: u8 },
    blend_cfg: BlendCfg,
    /// The four channels of the constant colour a blend may ask for, as half floats.
    blend_constant_color: struct { rgba: [4]f32 },
    /// Which channels NOT to write, four bits a render target. The sense is backwards: the
    /// driver sends the complement of the mask the application gave it, so a set bit here keeps
    /// a channel as it was.
    color_write_masks: struct { mask: u32 },
    /// Which samples a multisampled frame writes at all. The sixteen bits of coverage that
    /// travel with it are not read: they scale a fragment's alpha for a smoothed line, which
    /// this model does not draw, and a field nobody reads is worse than one that is not there.
    sample_state: struct { mask: u4 },
    stencil_cfg: StencilCfg,
    cfg_bits: CfgBits,
    /// How wide a point is drawn, in pixels, for the draws that follow -- unless the shader
    /// record says each vertex carries its own size, in which case this is not consulted.
    point_size: struct { size: f32 },
    /// How wide a line is drawn, in pixels, for the draws that follow.
    line_width: struct { width: f32 },
    clip_window: struct { x: u16, y: u16, width: u16, height: u16 },
    /// Where the middle of the viewport sits, in 256ths of a pixel. The packet keeps each
    /// coordinate in two pieces -- a signed count of 64-pixel blocks and an unsigned fraction
    /// within one -- because the fraction alone cannot go negative, and a viewport may begin left
    /// of the frame. They are added up here, nothing downstream having any use for the halves.
    viewport_offset: struct { x: i32, y: i32 },
    /// The near and far planes, in window depth rather than clip depth: the clipper works these
    /// out for itself from the clip-space Z, but what they are compared against is the same depth
    /// the shader writes, so a model that has the shader's depth already needs nothing else.
    clipper_z_min_max_clipping_planes: struct { min: f32, max: f32 },
    clipper_xy_scaling: struct { x: f32, y: f32 },
    clipper_z_scale_and_offset: struct { scale: f32, offset: f32 },
    tile_coordinates: struct { column: u12, row: u12 },
    supertile_coordinates: struct { column: u8, row: u8 },
    /// How big a supertile is, which the frame chooses rather than the chip fixing: a driver
    /// starts at one tile and only grows it when the frame would need more supertiles than the
    /// chip walks.
    supertile_cfg: struct { width: u32, height: u32, frame_w: u32, frame_h: u32 },
    branch_to_sub_list: struct { address: u32 },
    start_address_of_generic_tile_list: struct { start: u32, end: u32 },
    multicore_tile_list_set_base: struct { address: u32 },
    /// A packet with no fields this model reads, or none at all.
    other: Packet,
};

pub const Error = error{
    /// An opcode V3D 4.2 does not define, which stops the walk because there is no way past it.
    UnknownPacket,
    /// A packet whose payload runs off the end of the list.
    Truncated,
    /// Sub-lists nested deeper than the chip's own return stack goes, which is a list that could
    /// not run on the metal either.
    SubListTooDeep,
};

/// How many sub-lists a walk may be inside at once. The chip's return stack is finite, and a
/// driver's lists nest one deep -- a render list into its generic tile list -- so this is roomier
/// than anything real. What the chip's own limit is, this model does not know; what it does know
/// is that a list nesting without end is malformed, and saying so beats walking forever.
const sub_list_depth = 4;

/// Steps through a control list a packet at a time.
pub const Walker = struct {
    /// The core's view of memory, because a list is read through the MMU like everything else a
    /// frame touches: the addresses in it are the core's, and two of its pages need not be next
    /// to each other in memory, so it cannot be sliced out once and walked.
    m: *mmu.Mmu,
    /// Where the cursor is and where the list ends, both in the core's address space.
    pos: u32,
    end: u32,
    /// Set once a Halt is read: a list ends at its halt, not at its last byte, because a driver
    /// may leave room after it for a list it has not written yet.
    halted: bool = false,
    /// Where each sub-list the walk is inside should return to. A branch is followed here rather
    /// than handed to the caller, so that every walk of a list follows one the same way.
    ///
    /// Following a branch gives up the bound on the walk, because a sub-list has no declared end:
    /// the chip is told where one starts and nothing more, and what brings the walk back is the
    /// return at the end of it. What stops a runaway walk instead is that a halt is opcode nought,
    /// so a list that runs off into memory a driver has not written ends at the first zero byte.
    returns: [sub_list_depth]Return = undefined,
    depth: usize = 0,

    const Return = struct { pos: u32, end: u32 };

    /// The end of a walk that has followed a branch and so has none of its own.
    const no_bound: u32 = std.math.maxInt(u32);

    pub fn init(m: *mmu.Mmu, start: u32, end: u32) Walker {
        return .{ .m = m, .pos = start, .end = end };
    }

    /// The opcode of the packet at the cursor, without moving it.
    pub fn peek(self: *Walker) ?u8 {
        if (self.halted or self.pos >= self.end) return null;
        return self.m.read8(self.pos);
    }

    /// Reads the next packet and moves on. Returns null at the end of the list or at its halt.
    ///
    /// A branch is taken here and not returned: the caller sees the packets of whatever list the
    /// walk ends up in, which is what a list that branches means. A return the walk did not
    /// branch into is handed over instead, because then it belongs to whoever started this walk
    /// -- a generic tile list is entered by the renderer rather than by a branch, and its return
    /// is how that list says it is finished.
    pub fn next(self: *Walker) Error!?Decoded {
        while (true) {
            const code = self.peek() orelse return null;
            const len = packetLength(code) orelse return error.UnknownPacket;
            if (self.pos + len > self.end) return error.Truncated;
            // A packet's payload is twelve bytes at the most, so it is copied out whole rather
            // than read field by field: the decoder below wants the bytes together, and gathering
            // them here is the one place that has to know they may not be together in memory.
            var body: [max_packet_length - 1]u8 = @splat(0);
            self.m.readBytes(self.pos + 1, body[0 .. len - 1]);
            self.pos += len;
            if (code == @backingInt(Packet.halt)) {
                self.halted = true;
                return .{ .other = .halt };
            }
            const packet = try decodePacket(code, body[0 .. len - 1]);
            switch (@as(Packet, @fromBackingInt(@intCast(code)))) {
                // A plain branch replaces the rest of the list rather than nesting, so there is
                // nothing to come back to and nothing pushed.
                .branch => {
                    self.pos = packet.branch_to_sub_list.address;
                    self.end = no_bound;
                },
                .branch_to_sub_list, .branch_to_auto_chained_sub_list => {
                    if (self.depth == sub_list_depth) return error.SubListTooDeep;
                    self.returns[self.depth] = .{ .pos = self.pos, .end = self.end };
                    self.depth += 1;
                    self.pos = packet.branch_to_sub_list.address;
                    self.end = no_bound;
                },
                .return_from_sub_list => {
                    if (self.depth == 0) return packet;
                    self.depth -= 1;
                    self.pos = self.returns[self.depth].pos;
                    self.end = self.returns[self.depth].end;
                },
                else => return packet,
            }
        }
    }
};

fn u16At(b: []const u8, off: usize) u16 {
    return std.mem.readInt(u16, b[off..][0..2], .little);
}

fn u32At(b: []const u8, off: usize) u32 {
    return std.mem.readInt(u32, b[off..][0..4], .little);
}

fn f32At(b: []const u8, off: usize) f32 {
    return @bitCast(u32At(b, off));
}

fn u64At(b: []const u8) u64 {
    var v: u64 = 0;
    for (0..@min(8, b.len)) |i| v |= @as(u64, b[i]) << @intCast(i * 8);
    return v;
}

/// Pulls a field out of a packet's payload by the bit offsets Mesa's XML gives, which is how the
/// chip's own documentation describes them. A field is read from where it is rather than from a
/// byte that happens to contain it: several of these straddle byte boundaries, and the ones that
/// do not are still easier to check against the table this way.
fn bits(body: []const u8, start: u8, width: u8) u64 {
    const v = u64At(body[@min(start / 8, body.len)..]);
    const shifted = v >> @intCast(start % 8);
    if (width >= 64) return shifted;
    return shifted & ((@as(u64, 1) << @intCast(width)) - 1);
}

fn decodePacket(code: u8, body: []const u8) Error!Decoded {
    const p: Packet = @fromBackingInt(@intCast(code));
    switch (p) {
        .tile_binning_mode_cfg => {
            // The width, the height and the render-target count are all stored one less than
            // they are, so that a frame may be the full 4096 pixels across in twelve bits and a
            // frame with no render targets cannot be asked for.
            return .{ .tile_binning_mode_cfg = .{
                .tile_allocation_initial_block_size = @truncate(bits(body, 2, 2)),
                .tile_allocation_block_size = @truncate(bits(body, 4, 2)),
                .number_of_render_targets = @truncate(bits(body, 8, 4) + 1),
                .multisample = bits(body, 14, 1) != 0,
                .double_buffer = bits(body, 15, 1) != 0,
                .width_in_pixels = @as(u32, @truncate(bits(body, 32, 16))) + 1,
                .height_in_pixels = @as(u32, @truncate(bits(body, 48, 16))) + 1,
            } };
        },
        .tile_rendering_mode_cfg => {
            // One opcode, six packets. The sub-id is the bottom four bits of the payload -- not
            // of its last byte: the forms that carry a clear colour fill everything above it, so
            // a decoder looking at the top would read a piece of the colour as the form.
            const which: RenderModeCfg = @fromBackingInt(@intCast(@as(u3, @truncate(bits(body, 0, 3)))));
            return switch (which) {
                .common => .{ .render_common = .{
                    .number_of_render_targets = @truncate(bits(body, 4, 4)),
                    .width_in_pixels = @truncate(bits(body, 8, 16)),
                    .height_in_pixels = @truncate(bits(body, 24, 16)),
                    .multisample = bits(body, 42, 1) != 0,
                    .double_buffer = bits(body, 43, 1) != 0,
                    .early_z_disable = bits(body, 46, 1) != 0,
                } },
                .color => blk: {
                    // Four targets, eight bits of description each, starting at bit 4.
                    var rts: [4]RenderTarget = undefined;
                    for (&rts, 0..) |*rt, i| {
                        const at = 4 + i * 8;
                        rt.* = .{
                            .internal_bpp = @truncate(bits(body, @intCast(at), 2)),
                            .internal_type = @truncate(bits(body, @intCast(at + 2), 4)),
                            .clamp = @truncate(bits(body, @intCast(at + 6), 2)),
                        };
                    }
                    break :blk .{ .render_color = .{ .targets = rts } };
                },
                .zs_clear_values => .{ .render_zs_clear = .{
                    .stencil = @truncate(bits(body, 8, 8)),
                    .z = @bitCast(@as(u32, @truncate(bits(body, 16, 32)))),
                } },
                // The clear colour arrives in three pieces because a 128-bit target has one that
                // wide: fifty-six bits in each of the first two and sixteen in the third, which
                // is one bit more than a hundred and twenty-eight so that the pieces can be the
                // same shape. Each piece names the target it belongs to.
                //
                // Part three carries the buffer's stride as well, which is why its colour is
                // sixteen bits where the others hold fifty-six.
                else => .{ .render_clear_colors = .{
                    .which = which,
                    .target = @truncate(bits(body, 4, 4)),
                    .value = if (which == .clear_colors_part3) bits(body, 8, 16) else bits(body, 8, 56),
                } },
            };
        },
        .store_tile_buffer_general, .load_tile_buffer_general => {
            const g: TileBufferGeneral = .{
                .buffer_to_store = @truncate(bits(body, 0, 4)),
                .memory_format = @fromBackingInt(@intCast(@as(u3, @truncate(bits(body, 4, 3))))),
                .output_image_format = @truncate(bits(body, 12, 6)),
                .clear_buffer_being_stored = bits(body, 18, 1) != 0,
                .decimate_mode = @fromBackingInt(@as(u2, @truncate(bits(body, 10, 2)))),
                .channel_reverse = bits(body, 19, 1) != 0,
                .r_b_swap = bits(body, 20, 1) != 0,
                .flip_y = bits(body, 7, 1) != 0,
                .height = @truncate(bits(body, 48, 16)),
                // Twenty bits that straddle three bytes, and the only thing that says where the
                // next row of a raster buffer begins.
                .height_in_ub_or_stride = @truncate(bits(body, 28, 20)),
                .address = @truncate(bits(body, 64, 32)),
            };
            return if (p == .store_tile_buffer_general)
                .{ .store_tile_buffer_general = g }
            else
                .{ .load_tile_buffer_general = g };
        },
        .gl_shader_state => return .{
            .gl_shader_state = .{
                // The record is 32-byte aligned, so the low five bits are free for the count.
                .address = @truncate(bits(body, 5, 27) << 5),
                .number_of_attribute_arrays = @truncate(bits(body, 0, 5)),
            },
        },
        .vertex_array_prims => return .{ .vertex_array_prims = .{
            .mode = @truncate(bits(body, 0, 8)),
            .length = @truncate(bits(body, 8, 32)),
            .index_of_first_vertex = @truncate(bits(body, 40, 32)),
        } },
        .indexed_prim_list => return .{
            .indexed_prim_list = .{
                // The mode has only six bits here: the index's width takes the two above it, which a
                // draw counting its own vertices has no need of.
                .mode = @truncate(bits(body, 0, 6)),
                .index_type = @fromBackingInt(@as(u2, @truncate(bits(body, 6, 2)))),
                .length = @truncate(bits(body, 8, 31)),
                .primitive_restarts = bits(body, 39, 1) != 0,
                .index_offset = @truncate(bits(body, 40, 32)),
            },
        },
        .depth_offset => return .{ .depth_offset = .{
            .factor = f187(@truncate(bits(body, 0, 16))),
            .units = f187(@truncate(bits(body, 16, 16))),
            .limit = @bitCast(@as(u32, @truncate(bits(body, 32, 32)))),
        } },
        .index_buffer_setup => return .{ .index_buffer_setup = .{
            .address = @truncate(bits(body, 0, 32)),
            .size = @truncate(bits(body, 32, 32)),
        } },
        .blend_enables => return .{ .blend_enables = .{ .mask = @truncate(bits(body, 0, 8)) } },
        .blend_cfg => return .{ .blend_cfg = .{
            .render_target_mask = @truncate(bits(body, 24, 4)),
            .color_dst = @fromBackingInt(@as(u4, @truncate(bits(body, 20, 4)))),
            .color_src = @fromBackingInt(@as(u4, @truncate(bits(body, 16, 4)))),
            .color_mode = @fromBackingInt(@as(u4, @truncate(bits(body, 12, 4)))),
            .alpha_dst = @fromBackingInt(@as(u4, @truncate(bits(body, 8, 4)))),
            .alpha_src = @fromBackingInt(@as(u4, @truncate(bits(body, 4, 4)))),
            .alpha_mode = @fromBackingInt(@as(u4, @truncate(bits(body, 0, 4)))),
        } },
        .blend_constant_color => {
            var rgba: [4]f32 = undefined;
            for (&rgba, 0..) |*c, i| {
                const half: u16 = @truncate(bits(body, @intCast(i * 16), 16));
                c.* = @floatCast(@as(f16, @bitCast(half)));
            }
            return .{ .blend_constant_color = .{ .rgba = rgba } };
        },
        .color_write_masks => return .{ .color_write_masks = .{ .mask = @truncate(bits(body, 0, 32)) } },
        .sample_state => return .{ .sample_state = .{ .mask = @truncate(bits(body, 0, 4)) } },
        .stencil_cfg => return .{ .stencil_cfg = .{
            .ref = @truncate(bits(body, 0, 8)),
            .test_mask = @truncate(bits(body, 8, 8)),
            .test_function = @fromBackingInt(@as(u3, @truncate(bits(body, 16, 3)))),
            .test_fail_op = @fromBackingInt(@as(u3, @truncate(bits(body, 19, 3)))),
            .depth_fail_op = @fromBackingInt(@as(u3, @truncate(bits(body, 22, 3)))),
            .pass_op = @fromBackingInt(@as(u3, @truncate(bits(body, 25, 3)))),
            .front = bits(body, 28, 1) != 0,
            .back = bits(body, 29, 1) != 0,
            .write_mask = @truncate(bits(body, 32, 8)),
        } },
        .cfg_bits => return .{ .cfg_bits = .{
            .forward_facing = bits(body, 0, 1) != 0,
            .reverse_facing = bits(body, 1, 1) != 0,
            .clockwise = bits(body, 2, 1) != 0,
            .depth_offset = bits(body, 3, 1) != 0,
            .line_rasterization = @fromBackingInt(@as(u2, @truncate(bits(body, 4, 2)))),
            .oversample = @truncate(bits(body, 6, 2)),
            .wireframe = bits(body, 11, 1) != 0,
            .depth_test_function = @fromBackingInt(@as(u3, @truncate(bits(body, 12, 3)))),
            .z_updates = bits(body, 15, 1) != 0,
            .early_z = bits(body, 16, 1) != 0,
            .early_z_updates = bits(body, 17, 1) != 0,
            .stencil = bits(body, 18, 1) != 0,
            .blend = bits(body, 19, 1) != 0,
            .point_fill = bits(body, 20, 1) != 0,
            .provoking_vertex = bits(body, 21, 1) != 0,
        } },
        .point_size => return .{
            .point_size = .{ .size = @bitCast(@as(u32, @truncate(bits(body, 0, 32)))) },
        },
        .line_width => return .{
            .line_width = .{ .width = @bitCast(@as(u32, @truncate(bits(body, 0, 32)))) },
        },
        .clip_window => return .{ .clip_window = .{
            .x = @truncate(bits(body, 0, 16)),
            .y = @truncate(bits(body, 16, 16)),
            .width = @truncate(bits(body, 32, 16)),
            .height = @truncate(bits(body, 48, 16)),
        } },
        .viewport_offset => {
            // The fine part is 22 bits with eight of them a fraction, so it is already in 256ths;
            // the coarse part counts blocks of 64 pixels, which is 16384 of them.
            const coarse_x: i32 = @as(i10, @bitCast(@as(u10, @truncate(bits(body, 22, 10)))));
            const coarse_y: i32 = @as(i10, @bitCast(@as(u10, @truncate(bits(body, 54, 10)))));
            return .{ .viewport_offset = .{
                .x = coarse_x * 16384 + @as(i32, @intCast(bits(body, 0, 22))),
                .y = coarse_y * 16384 + @as(i32, @intCast(bits(body, 32, 22))),
            } };
        },
        .clipper_z_min_max_clipping_planes => return .{ .clipper_z_min_max_clipping_planes = .{
            .min = @bitCast(@as(u32, @truncate(bits(body, 0, 32)))),
            .max = @bitCast(@as(u32, @truncate(bits(body, 32, 32)))),
        } },
        .clipper_xy_scaling => return .{ .clipper_xy_scaling = .{
            .x = @bitCast(@as(u32, @truncate(bits(body, 0, 32)))),
            .y = @bitCast(@as(u32, @truncate(bits(body, 32, 32)))),
        } },
        .clipper_z_scale_and_offset => return .{ .clipper_z_scale_and_offset = .{
            .scale = @bitCast(@as(u32, @truncate(bits(body, 0, 32)))),
            .offset = @bitCast(@as(u32, @truncate(bits(body, 32, 32)))),
        } },
        .tile_coordinates => return .{ .tile_coordinates = .{
            .column = @truncate(bits(body, 0, 12)),
            .row = @truncate(bits(body, 12, 12)),
        } },
        .supertile_coordinates => return .{ .supertile_coordinates = .{
            .column = @truncate(bits(body, 0, 8)),
            .row = @truncate(bits(body, 8, 8)),
        } },
        .multicore_rendering_supertile_cfg => return .{
            .supertile_cfg = .{
                // Both sizes are written one less than they are, so the one-tile supertile a frame
                // this size asks for is a zero on the wire
                .width = @as(u32, @truncate(bits(body, 0, 8))) + 1,
                .height = @as(u32, @truncate(bits(body, 8, 8))) + 1,
                .frame_w = @truncate(bits(body, 16, 8)),
                .frame_h = @truncate(bits(body, 24, 8)),
            },
        },
        .branch_to_sub_list, .branch, .branch_to_auto_chained_sub_list => return .{
            .branch_to_sub_list = .{ .address = @truncate(bits(body, 0, 32)) },
        },
        .start_address_of_generic_tile_list => return .{ .start_address_of_generic_tile_list = .{
            .start = @truncate(bits(body, 0, 32)),
            .end = @truncate(bits(body, 32, 32)),
        } },
        .multicore_rendering_tile_list_set_base => return .{
            .multicore_tile_list_set_base = .{ .address = @truncate(bits(body, 0, 32)) },
        },
        else => return .{ .other = p },
    }
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Writes a packet into a buffer, for the tests to read back. A control list in a test wants to
/// be built the way the chip's own table describes one -- a field at a bit offset -- rather than
/// as a column of hex, which would only repeat whatever the decoder already believes.
const Builder = struct {
    buf: [1024]u8 = @splat(0),
    len: usize = 0,
    start: usize = 0,

    /// Begins a packet: writes its opcode and reserves its payload.
    fn op(self: *Builder, p: Packet) void {
        self.buf[self.len] = @backingInt(p);
        self.start = self.len + 1;
        self.len += packetLength(@backingInt(p)).?;
    }

    /// Sets a field of the packet being built, at the bit offset and width the chip gives it.
    fn field(self: *Builder, bit: usize, width: u8, value: u64) void {
        for (0..width) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const at = bit + i;
            self.buf[self.start + at / 8] |= @as(u8, 1) << @intCast(at % 8);
        }
    }

    /// Moves the cursor, so that a second list can be built in the same buffer at an address the
    /// first one branches to.
    fn seek(self: *Builder, pos: usize) void {
        self.len = pos;
    }

    /// A walk of what has been built, with the MMU off: a test's own offsets into the buffer are
    /// the addresses the walk reads. What a page table does with an address is
    /// `v3d42_mmu.zig`'s business and not this file's.
    fn walk(self: *Builder, m: *mmu.Mmu) Walker {
        m.* = .{ .ram = &self.buf };
        return Walker.init(m, 0, @intCast(self.len));
    }
};

test "a packet's length is what moves the cursor to the next one" {
    // The length table is the grammar of a control list: get one entry wrong and the walk does
    // not produce a wrong packet, it loses its place and reads the rest as noise. So every
    // length is checked against a list built packet by packet, each with a distinct opcode
    // after it, and the walk has to find them all in order.
    var b: Builder = .{};
    // Every opcode but the three branches, which the walk follows rather than hands over: one
    // here would send it to whatever address its empty payload named. Their lengths are held
    // down by the branch tests below instead, and held down harder -- a branch whose length is
    // wrong reads its address from the wrong bytes and lands somewhere else entirely.
    const codes = [_]u8{ 0, 1, 4, 5, 6, 7, 8, 13, 18, 19, 26, 27, 88, 97, 99, 125, 21, 25, 56, 71, 74, 83, 119, 126, 23, 96, 124, 54, 64, 84, 87, 91, 92, 104, 105, 123, 20, 44, 86, 106, 107, 108, 109, 110, 111, 120, 121, 122, 32, 36, 29, 30 };
    var expected: [codes.len]u8 = undefined;
    var n: usize = 0;
    for (codes) |c| {
        if (c == 0) continue; // a halt would end the walk
        b.op(@fromBackingInt(@intCast(c)));
        expected[n] = c;
        n += 1;
    }

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    var seen: usize = 0;
    while (try w.next()) |_| {
        try testing.expect(seen < n);
        seen += 1;
    }
    try testing.expectEqual(n, seen);
    try testing.expectEqual(b.len, w.pos);
}

test "a branch to a sub-list is followed, and the return comes back to the packet after it" {
    // A sub-list is not a packet the caller sees: the walk goes into it and the packets it
    // yields are the sub-list's, in among the ones around the branch. That is what a list
    // branching means, and doing it here rather than in each walk is what makes a load inside a
    // tile list and a load in the render list the same thing to whoever reads them.
    const sub = 512;
    var b: Builder = .{};
    b.op(.nop);
    b.op(.branch_to_sub_list);
    b.field(0, 32, sub);
    b.op(.flush);
    b.op(.halt);
    const main_end = b.len;

    b.seek(sub);
    b.op(.flush_all_state);
    b.op(.return_from_sub_list);

    var m: mmu.Mmu = undefined;
    m = .{ .ram = &b.buf };
    var w = Walker.init(&m, 0, @intCast(main_end));

    // Nop, then the sub-list's one packet, then the packet after the branch, then the halt.
    try testing.expectEqual(Packet.nop, (try w.next()).?.other);
    try testing.expectEqual(Packet.flush_all_state, (try w.next()).?.other);
    try testing.expectEqual(Packet.flush, (try w.next()).?.other);
    try testing.expectEqual(Packet.halt, (try w.next()).?.other);
    try testing.expect((try w.next()) == null);
    // And the walk is back inside its own list, not left wherever the sub-list ended.
    try testing.expectEqual(@as(usize, 0), w.depth);
}

test "a plain branch replaces the rest of a list rather than nesting inside it" {
    // The difference between the two branches is the whole of why there are two: one comes back
    // and one does not. A model that pushed a return for both would run the rest of a list a
    // driver had finished with.
    const sub = 512;
    var b: Builder = .{};
    b.op(.nop);
    b.op(.branch);
    b.field(0, 32, sub);
    b.op(.flush); // after a plain branch, never read
    b.op(.halt);
    const main_end = b.len;

    b.seek(sub);
    b.op(.flush_all_state);
    b.op(.halt);

    var m: mmu.Mmu = undefined;
    m = .{ .ram = &b.buf };
    var w = Walker.init(&m, 0, @intCast(main_end));

    try testing.expectEqual(Packet.nop, (try w.next()).?.other);
    try testing.expectEqual(Packet.flush_all_state, (try w.next()).?.other);
    try testing.expectEqual(Packet.halt, (try w.next()).?.other);
    try testing.expect((try w.next()) == null);
}

test "a return the walk did not branch into belongs to whoever started the walk" {
    // A generic tile list is entered by the renderer, not by a branch, and its return is how it
    // says the tile is done. So a return with nothing on the stack is handed over rather than
    // acted on -- a walker that swallowed it would run a tile list into whatever follows it.
    var b: Builder = .{};
    b.op(.nop);
    b.op(.return_from_sub_list);
    b.op(.flush);

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    try testing.expectEqual(Packet.nop, (try w.next()).?.other);
    try testing.expectEqual(Packet.return_from_sub_list, (try w.next()).?.other);
}

test "sub-lists nested past the chip's own stack are refused rather than followed for ever" {
    // A list that branches into itself is malformed, and the fault worth catching: walking it
    // would never finish and would say nothing about why.
    var b: Builder = .{};
    b.op(.branch_to_sub_list);
    b.field(0, 32, 0); // its own first packet
    const main_end = b.len;

    var m: mmu.Mmu = undefined;
    m = .{ .ram = &b.buf };
    var w = Walker.init(&m, 0, @intCast(main_end));
    try testing.expectError(error.SubListTooDeep, w.next());
}

test "a depth offset is the top half of a float, and its limit a whole one" {
    // The factor and the units are f187: a float with its low sixteen mantissa bits thrown away.
    // Reading one as a whole float, or forgetting to shift it up, gives a number too small to
    // see rather than an obvious wrong answer, so the exact bits matter here.
    var b: Builder = .{};
    b.op(.depth_offset);
    b.field(0, 16, @as(u32, @bitCast(@as(f32, 2.5))) >> 16);
    b.field(16, 16, @as(u32, @bitCast(@as(f32, -4.0))) >> 16);
    b.field(32, 32, @as(u32, @bitCast(@as(f32, 0.125))));

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const o = (try w.next()).?.depth_offset;
    try testing.expectEqual(@as(f32, 2.5), o.factor);
    try testing.expectEqual(@as(f32, -4.0), o.units);
    try testing.expectEqual(@as(f32, 0.125), o.limit);

    // Both halves of the format, so that a reader built the wrong way round is caught: 1.0 is
    // 0x3f800000, whose top half is 0x3f80.
    try testing.expectEqual(@as(f32, 1.0), f187(0x3f80));
    try testing.expectEqual(@as(f32, 0.0), f187(0));
}

test "one opcode is six packets, told apart by four bits at the bottom" {
    // Tile Rendering Mode Cfg carries a sub-id, which a VideoCore IV had no need of -- and it is
    // at the bottom of the payload, below a clear colour that fills everything above it. Read
    // from the top, a clear colour's own bits decide which form the packet is.
    var b: Builder = .{};
    b.op(.tile_rendering_mode_cfg);
    b.field(0, 4, @backingInt(RenderModeCfg.common));
    b.field(4, 4, 1); // one render target
    b.field(8, 16, 1920);
    b.field(24, 16, 1080);

    b.op(.tile_rendering_mode_cfg);
    b.field(0, 4, @backingInt(RenderModeCfg.clear_colors_part1));
    b.field(8, 32, 0xff00_3366); // the clear colour's low thirty-two bits

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const common = (try w.next()).?.render_common;
    try testing.expectEqual(@as(u32, 1920), common.width_in_pixels);
    try testing.expectEqual(@as(u32, 1080), common.height_in_pixels);
    const clear = (try w.next()).?.render_clear_colors;
    try testing.expectEqual(RenderModeCfg.clear_colors_part1, clear.which);
    try testing.expectEqual(@as(u64, 0xff00_3366), clear.value);
    try testing.expectEqual(@as(?Decoded, null), try w.next());
}

test "a store is not a load, though a VideoCore IV used that opcode for one" {
    // Code 29 is Load Tile Buffer General on a VideoCore IV and Store here. Read with the wrong
    // table, a frame stores where it meant to load and nothing says so.
    var b: Builder = .{};
    b.op(.store_tile_buffer_general);
    b.field(0, 4, 0); // colour buffer zero
    b.field(4, 3, @backingInt(MemoryFormat.raster));
    // Twenty bits of stride, straddling three bytes. The field is that wide because it doubles
    // as a height in UIF blocks, and a decoder that read only the sixteen bits a 1920-pixel row
    // needs would agree on every ordinary frame and be short on any other.
    b.field(28, 20, 0x8_7654);
    b.field(64, 32, 0x3e00_0000);

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const d = (try w.next()).?;
    try testing.expect(d == .store_tile_buffer_general);
    try testing.expectEqual(@as(u32, 0x3e00_0000), d.store_tile_buffer_general.address);
    try testing.expectEqual(@as(u20, 0x8_7654), d.store_tile_buffer_general.height_in_ub_or_stride);
    try testing.expectEqual(MemoryFormat.raster, d.store_tile_buffer_general.memory_format);
}

test "an opcode the chip does not define stops the walk" {
    // There is no way past an unknown packet: without its length there is no next packet, and a
    // guess turns everything after it into whatever the guess made of it. Better to stop.
    var bad = [_]u8{ 1, 2, 1 }; // a NOP, then opcode 2, which V3D 4.2 does not define
    var m: mmu.Mmu = .{ .ram = &bad };
    var w = Walker.init(&m, 0, bad.len);
    try testing.expect((try w.next()).? == .other);
    try testing.expectError(error.UnknownPacket, w.next());
}

test "a packet whose payload runs off the end is not read" {
    var cut = [_]u8{ 107, 0, 0, 0 }; // a clip window wants nine bytes and has four
    var m: mmu.Mmu = .{ .ram = &cut };
    var w = Walker.init(&m, 0, cut.len);
    try testing.expectError(error.Truncated, w.next());
}

test "a list ends at its halt, not at its last byte" {
    // A driver leaves room after the halt for a list it has not written yet, so the bytes past
    // it are whatever was there before -- and reading them would be reading someone else's list.
    var b: Builder = .{};
    b.op(.nop);
    b.op(.halt);
    // And a clip window full of ones after it, which a walk that read past the halt would take
    // for a packet of its own
    b.op(.clip_window);
    b.field(0, 64, 0xffff_ffff_ffff_ffff);

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    try testing.expect((try w.next()).? == .other);
    try testing.expect((try w.next()).?.other == .halt);
    try testing.expectEqual(@as(?Decoded, null), try w.next());
    try testing.expect(w.halted);
}

test "the packets a frame is made of read back as what was written" {
    // The shape of a frame: tell the binner the size, set the viewport, point at the shader
    // record, draw, and in the render list walk the tiles.
    var b: Builder = .{};
    b.op(.tile_binning_mode_cfg);
    b.field(8, 4, 0); // one render target, stored as zero
    b.field(32, 16, 639);
    b.field(48, 16, 479);

    b.op(.clip_window);
    b.field(32, 16, 640);
    b.field(48, 16, 480);

    b.op(.clipper_z_min_max_clipping_planes);
    b.field(0, 32, @as(u32, @bitCast(@as(f32, 0.25))));
    b.field(32, 32, @as(u32, @bitCast(@as(f32, 0.75))));

    b.op(.clipper_xy_scaling);
    b.field(0, 32, @as(u32, @bitCast(@as(f32, 640.0 * 8.0))));
    b.field(32, 32, @as(u32, @bitCast(@as(f32, -480.0 * 8.0))));

    b.op(.gl_shader_state);
    b.field(0, 5, 1); // one attribute array
    b.field(5, 27, 0x1000_0000 >> 5); // a record at 0x10000000

    b.op(.vertex_array_prims);
    b.field(0, 8, 4); // triangles
    b.field(8, 32, 3);

    b.op(.tile_coordinates);
    b.field(0, 12, 2);
    b.field(12, 12, 3);

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const bin = (try w.next()).?.tile_binning_mode_cfg;
    try testing.expectEqual(@as(u32, 640), bin.width_in_pixels);
    try testing.expectEqual(@as(u32, 480), bin.height_in_pixels);
    try testing.expectEqual(@as(u4, 1), bin.number_of_render_targets);

    const clip = (try w.next()).?.clip_window;
    try testing.expectEqual(@as(u16, 640), clip.width);
    try testing.expectEqual(@as(u16, 480), clip.height);

    const planes = (try w.next()).?.clipper_z_min_max_clipping_planes;
    try testing.expectEqual(@as(f32, 0.25), planes.min);
    try testing.expectEqual(@as(f32, 0.75), planes.max);

    const scale = (try w.next()).?.clipper_xy_scaling;
    try testing.expectEqual(@as(f32, 5120.0), scale.x);
    try testing.expectEqual(@as(f32, -3840.0), scale.y);

    // The record's address and the attribute count share a word, the record being aligned
    const shader = (try w.next()).?.gl_shader_state;
    try testing.expectEqual(@as(u32, 0x1000_0000), shader.address);
    try testing.expectEqual(@as(u5, 1), shader.number_of_attribute_arrays);

    const draw = (try w.next()).?.vertex_array_prims;
    try testing.expectEqual(@as(u8, 4), draw.mode);
    try testing.expectEqual(@as(u32, 3), draw.length);

    const tile = (try w.next()).?.tile_coordinates;
    try testing.expectEqual(@as(u12, 2), tile.column);
    try testing.expectEqual(@as(u12, 3), tile.row);
}

test "configuration bits come out of the one word they are packed into" {
    // Fifteen switches in three payload bytes, each at an offset the chip's table gives it. Read
    // one a bit out and a frame culls when it meant to blend, or tests depth the other way.
    var b: Builder = .{};
    b.op(.cfg_bits);
    b.field(0, 1, 1); // forward facing drawn
    b.field(2, 1, 1); // clockwise primitives are the front
    b.field(4, 2, @backingInt(LineRasterization.perp_end_caps));
    b.field(6, 2, 1); // oversampled
    b.field(12, 3, @backingInt(CompareFunc.gequal));
    b.field(15, 1, 1); // depth written
    b.field(18, 1, 1); // stencil
    b.field(19, 1, 1); // blending

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const c = (try w.next()).?.cfg_bits;
    try testing.expect(c.forward_facing);
    try testing.expect(!c.reverse_facing);
    try testing.expect(c.clockwise);
    try testing.expect(!c.depth_offset);
    try testing.expectEqual(LineRasterization.perp_end_caps, c.line_rasterization);
    try testing.expectEqual(@as(u2, 1), c.oversample);
    try testing.expect(!c.wireframe);
    try testing.expectEqual(CompareFunc.gequal, c.depth_test_function);
    try testing.expect(c.z_updates);
    try testing.expect(!c.early_z);
    try testing.expect(c.stencil);
    try testing.expect(c.blend);
    try testing.expect(!c.provoking_vertex);
}

test "a viewport offset is a count of blocks and a fraction of one" {
    // The chip splits each coordinate because the fractional part is unsigned and a viewport may
    // start left of the frame: the blocks carry the sign. Read as one number -- as a VideoCore
    // IV's packet would be -- a viewport anywhere but the origin puts the whole picture in the
    // wrong place.
    var b: Builder = .{};
    b.op(.viewport_offset);
    b.field(0, 22, 640 * 256); // the middle of a 1280-wide frame
    b.field(32, 22, 360 * 256); // and of a 720-tall one

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const v = (try w.next()).?.viewport_offset;
    try testing.expectEqual(@as(i32, 640 * 256), v.x);
    try testing.expectEqual(@as(i32, 360 * 256), v.y);
}

test "a viewport offset left of the frame counts backwards in blocks" {
    // A negative offset arrives as a negative block count with a positive fraction inside it,
    // which is how the driver writes one: two blocks back and sixteen pixels on is -112 pixels.
    var b: Builder = .{};
    b.op(.viewport_offset);
    b.field(0, 22, 16 * 256);
    b.field(22, 10, @as(u10, @bitCast(@as(i10, -2))));
    b.field(32, 22, 0);
    b.field(54, 10, @as(u10, @bitCast(@as(i10, -1))));

    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const v = (try w.next()).?.viewport_offset;
    try testing.expectEqual(@as(i32, (-2 * 64 + 16) * 256), v.x);
    try testing.expectEqual(@as(i32, -64 * 256), v.y);
}

test "a configuration of nothing draws neither facing" {
    // All zero is how a driver throws the rasteriser's output away, so it must read back as
    // both facings off rather than as a packet that was not there.
    var b: Builder = .{};
    b.op(.cfg_bits);
    var m: mmu.Mmu = undefined;
    var w = b.walk(&m);
    const c = (try w.next()).?.cfg_bits;
    try testing.expect(!c.forward_facing);
    try testing.expect(!c.reverse_facing);
    try testing.expectEqual(CompareFunc.never, c.depth_test_function);
    // And that is not what a list which never sent the packet gets.
    try testing.expect(CfgBits.default.forward_facing and CfgBits.default.reverse_facing);
}
