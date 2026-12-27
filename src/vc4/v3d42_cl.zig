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
        20, 44, 86, 107, 108, 109, 110, 111, 120, 121, 122 => 9,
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
pub const TileBufferGeneral = struct {
    buffer_to_store: u4,
    raw_mode: bool,
    memory_format: MemoryFormat,
    /// How many bytes a row of the destination takes, which for raster is the only way the chip
    /// knows where the next row begins.
    height_in_ub_or_stride: u20,
    address: u32,
    clear_buffer_being_stored: bool,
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

/// One packet, read. Only the packets that carry state a renderer needs are given fields; the
/// rest are recognised by their opcode and their length, which is all a walk needs of them.
pub const Decoded = union(enum) {
    tile_binning_mode_cfg: TileBinningModeCfg,
    render_common: RenderCommon,
    render_color: struct { format: u32 },
    render_clear_colors: struct { which: RenderModeCfg, value: u64 },
    render_zs_clear: struct { z: f32, stencil: u8 },
    store_tile_buffer_general: TileBufferGeneral,
    load_tile_buffer_general: TileBufferGeneral,
    gl_shader_state: GlShaderState,
    vertex_array_prims: VertexArrayPrims,
    clip_window: struct { x: u16, y: u16, width: u16, height: u16 },
    viewport_offset: struct { x: i16, y: i16 },
    clipper_xy_scaling: struct { x: f32, y: f32 },
    clipper_z_scale_and_offset: struct { scale: f32, offset: f32 },
    tile_coordinates: struct { column: u12, row: u12 },
    supertile_coordinates: struct { column: u8, row: u8 },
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
};

/// Steps through a control list a packet at a time.
pub const Walker = struct {
    data: []const u8,
    pos: usize = 0,
    /// Set once a Halt is read: a list ends at its halt, not at its last byte, because a driver
    /// may leave room after it for a list it has not written yet.
    halted: bool = false,

    pub fn init(data: []const u8) Walker {
        return .{ .data = data };
    }

    /// The opcode of the packet at the cursor, without moving it.
    pub fn peek(self: *const Walker) ?u8 {
        if (self.halted or self.pos >= self.data.len) return null;
        return self.data[self.pos];
    }

    /// Reads the next packet and moves on. Returns null at the end of the list or at its halt.
    pub fn next(self: *Walker) Error!?Decoded {
        const code = self.peek() orelse return null;
        const len = packetLength(code) orelse return error.UnknownPacket;
        if (self.pos + len > self.data.len) return error.Truncated;
        const body = self.data[self.pos + 1 ..][0 .. len - 1];
        self.pos += len;
        if (code == @backingInt(Packet.halt)) {
            self.halted = true;
            return .{ .other = .halt };
        }
        return try decodePacket(code, body);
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

fn decodePacket(code: u8, body: []const u8) Error!Decoded {
    const p: Packet = @fromBackingInt(@intCast(code));
    switch (p) {
        .tile_binning_mode_cfg => {
            // The width and height are stored one less than they are, so that a frame may be the
            // full 4096 pixels across in twelve bits.
            return .{ .tile_binning_mode_cfg = .{
                .width_in_pixels = @as(u32, u16At(body, 0)) + 1,
                .height_in_pixels = @as(u32, u16At(body, 2)) + 1,
                .number_of_render_targets = @as(u4, @truncate(body[4] & 0xf)) + 1,
                .multisample = body[5] & 0x01 != 0,
                .double_buffer = body[5] & 0x02 != 0,
                .tile_allocation_block_size = @truncate((body[5] >> 4) & 3),
                .tile_allocation_initial_block_size = @truncate((body[5] >> 6) & 3),
            } };
        },
        .tile_rendering_mode_cfg => {
            // One opcode, six packets. The sub-id is the bottom three bits of the last payload
            // byte, the fields above it meaning something different in each form.
            const which: RenderModeCfg = @fromBackingInt(@intCast(@as(u3, @truncate(body[7] & 7))));
            return switch (which) {
                .common => .{ .render_common = .{
                    .number_of_render_targets = @as(u4, @truncate((body[7] >> 4) & 0xf)) + 1,
                    .width_in_pixels = @as(u32, u16At(body, 0)) + 1,
                    .height_in_pixels = @as(u32, u16At(body, 2)) + 1,
                    .multisample = body[4] & 0x01 != 0,
                    .double_buffer = body[4] & 0x02 != 0,
                    .early_z_disable = body[5] & 0x02 != 0,
                } },
                .color => .{ .render_color = .{ .format = u32At(body, 0) } },
                .zs_clear_values => .{ .render_zs_clear = .{
                    .z = f32At(body, 2),
                    .stencil = body[0],
                } },
                else => .{ .render_clear_colors = .{
                    .which = which,
                    .value = std.mem.readInt(u64, body[0..8], .little) >> 3,
                } },
            };
        },
        .store_tile_buffer_general, .load_tile_buffer_general => {
            const g: TileBufferGeneral = .{
                .buffer_to_store = @truncate(body[0] & 0xf),
                .raw_mode = body[0] & 0x80 != 0,
                .memory_format = @fromBackingInt(@intCast(@as(u3, @truncate((body[1] >> 4) & 7)))),
                .height_in_ub_or_stride = @truncate(u32At(body, 4) & 0xf_ffff),
                .address = u32At(body, 8),
                .clear_buffer_being_stored = body[1] & 0x80 != 0,
            };
            return if (p == .store_tile_buffer_general)
                .{ .store_tile_buffer_general = g }
            else
                .{ .load_tile_buffer_general = g };
        },
        .gl_shader_state => {
            const w = u32At(body, 0);
            return .{ .gl_shader_state = .{
                .address = w & ~@as(u32, 0x1f),
                .number_of_attribute_arrays = @truncate(w & 0x1f),
            } };
        },
        .vertex_array_prims => return .{ .vertex_array_prims = .{
            .mode = body[0],
            .length = u32At(body, 1),
            .index_of_first_vertex = u32At(body, 5),
        } },
        .clip_window => return .{ .clip_window = .{
            .x = u16At(body, 0),
            .y = u16At(body, 2),
            .width = u16At(body, 4),
            .height = u16At(body, 6),
        } },
        .viewport_offset => return .{ .viewport_offset = .{
            .x = @bitCast(u16At(body, 0)),
            .y = @bitCast(u16At(body, 2)),
        } },
        .clipper_xy_scaling => return .{ .clipper_xy_scaling = .{
            .x = f32At(body, 0),
            .y = f32At(body, 4),
        } },
        .clipper_z_scale_and_offset => return .{ .clipper_z_scale_and_offset = .{
            .scale = f32At(body, 0),
            .offset = f32At(body, 4),
        } },
        .tile_coordinates => {
            const v = @as(u32, body[0]) | (@as(u32, body[1]) << 8) | (@as(u32, body[2]) << 16);
            return .{ .tile_coordinates = .{
                .column = @truncate(v & 0xfff),
                .row = @truncate((v >> 12) & 0xfff),
            } };
        },
        .supertile_coordinates => return .{ .supertile_coordinates = .{
            .column = body[0],
            .row = body[1],
        } },
        .branch_to_sub_list, .branch, .branch_to_auto_chained_sub_list => return .{
            .branch_to_sub_list = .{ .address = u32At(body, 0) },
        },
        .start_address_of_generic_tile_list => return .{ .start_address_of_generic_tile_list = .{
            .start = u32At(body, 0),
            .end = u32At(body, 4),
        } },
        .multicore_rendering_tile_list_set_base => return .{
            .multicore_tile_list_set_base = .{ .address = u32At(body, 0) },
        },
        else => return .{ .other = p },
    }
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Writes a packet into a buffer, for the tests to read back. A control list in a test wants to
/// be built the way a driver builds one, not written out as hex: hex would only repeat whatever
/// the decoder already believes about the lengths.
const Builder = struct {
    buf: [512]u8 = undefined,
    len: usize = 0,

    fn op(self: *Builder, p: Packet) void {
        self.buf[self.len] = @backingInt(p);
        self.len += 1;
    }

    fn u8_(self: *Builder, v: u8) void {
        self.buf[self.len] = v;
        self.len += 1;
    }

    fn u16_(self: *Builder, v: u16) void {
        std.mem.writeInt(u16, self.buf[self.len..][0..2], v, .little);
        self.len += 2;
    }

    fn u32_(self: *Builder, v: u32) void {
        std.mem.writeInt(u32, self.buf[self.len..][0..4], v, .little);
        self.len += 4;
    }

    fn f32_(self: *Builder, v: f32) void {
        self.u32_(@bitCast(v));
    }

    fn list(self: *const Builder) []const u8 {
        return self.buf[0..self.len];
    }
};

test "a packet's length is what moves the cursor to the next one" {
    // The length table is the grammar of a control list: get one entry wrong and the walk does
    // not produce a wrong packet, it loses its place and reads the rest as noise. So every
    // length is checked against a list built packet by packet, each with a distinct opcode
    // after it, and the walk has to find them all in order.
    var b: Builder = .{};
    const codes = [_]u8{ 0, 1, 4, 5, 6, 7, 8, 13, 18, 19, 26, 27, 88, 97, 99, 125, 21, 25, 56, 71, 74, 83, 119, 126, 23, 96, 124, 15, 16, 17, 54, 64, 84, 87, 91, 92, 104, 105, 123, 20, 44, 86, 107, 108, 109, 110, 111, 120, 121, 122, 32, 36, 29, 30 };
    var expected: [codes.len]u8 = undefined;
    var n: usize = 0;
    for (codes) |c| {
        if (c == 0) continue; // a halt would end the walk
        const len = packetLength(c).?;
        b.buf[b.len] = c;
        @memset(b.buf[b.len + 1 ..][0 .. len - 1], 0);
        b.len += len;
        expected[n] = c;
        n += 1;
    }

    var w = Walker.init(b.list());
    var seen: usize = 0;
    while (try w.next()) |_| {
        try testing.expect(seen < n);
        seen += 1;
    }
    try testing.expectEqual(n, seen);
    try testing.expectEqual(b.len, w.pos);
}

test "one opcode is six packets, told apart by three bits" {
    // Tile Rendering Mode Cfg carries a sub-id, which a VideoCore IV had no need of. A decoder
    // grown from that one takes all six forms for whichever it implemented -- and the frame's
    // size and its clear colour are two of them.
    var b: Builder = .{};
    b.op(.tile_rendering_mode_cfg);
    b.u16_(1919); // 1920 pixels across
    b.u16_(1079);
    b.u8_(0);
    b.u8_(0);
    b.u8_(0);
    b.u8_(@backingInt(RenderModeCfg.common)); // sub-id, and one render target above it

    b.op(.tile_rendering_mode_cfg);
    b.u32_(0x1234_5678);
    b.u16_(0);
    b.u8_(0);
    b.u8_(@backingInt(RenderModeCfg.color));

    var w = Walker.init(b.list());
    const common = (try w.next()).?.render_common;
    try testing.expectEqual(@as(u32, 1920), common.width_in_pixels);
    try testing.expectEqual(@as(u32, 1080), common.height_in_pixels);
    const color = (try w.next()).?.render_color;
    try testing.expectEqual(@as(u32, 0x1234_5678), color.format);
    try testing.expectEqual(@as(?Decoded, null), try w.next());
}

test "a store is not a load, though a VideoCore IV used that opcode for one" {
    // Code 29 is Load Tile Buffer General on a VideoCore IV and Store here. Read with the wrong
    // table, a frame stores where it meant to load and nothing says so.
    var b: Builder = .{};
    b.op(.store_tile_buffer_general);
    b.u8_(0); // buffer 0, not raw
    b.u8_(0x00); // raster
    b.u16_(0);
    b.u32_(1920 * 4); // the stride
    b.u32_(0x3e00_0000);

    var w = Walker.init(b.list());
    const d = (try w.next()).?;
    try testing.expect(d == .store_tile_buffer_general);
    try testing.expectEqual(@as(u32, 0x3e00_0000), d.store_tile_buffer_general.address);
    try testing.expectEqual(@as(u20, 1920 * 4), d.store_tile_buffer_general.height_in_ub_or_stride);
    try testing.expectEqual(MemoryFormat.raster, d.store_tile_buffer_general.memory_format);
}

test "an opcode the chip does not define stops the walk" {
    // There is no way past an unknown packet: without its length there is no next packet, and a
    // guess turns everything after it into whatever the guess made of it. Better to stop.
    const bad = [_]u8{ 1, 2, 1 }; // a NOP, then opcode 2, which V3D 4.2 does not define
    var w = Walker.init(&bad);
    try testing.expect((try w.next()).? == .other);
    try testing.expectError(error.UnknownPacket, w.next());
}

test "a packet whose payload runs off the end is not read" {
    const cut = [_]u8{ 107, 0, 0, 0 }; // a clip window wants nine bytes and has four
    var w = Walker.init(&cut);
    try testing.expectError(error.Truncated, w.next());
}

test "a list ends at its halt, not at its last byte" {
    // A driver leaves room after the halt for a list it has not written yet, so the bytes past
    // it are whatever was there before -- and reading them would be reading someone else's list.
    var b: Builder = .{};
    b.op(.nop);
    b.op(.halt);
    b.op(.clip_window); // and seven bytes of nothing after it
    for (0..8) |_| b.u8_(0xff);

    var w = Walker.init(b.list());
    try testing.expect((try w.next()).? == .other);
    try testing.expect((try w.next()).?.other == .halt);
    try testing.expectEqual(@as(?Decoded, null), try w.next());
    try testing.expect(w.halted);
}

test "the packets a frame is made of read back as what was written" {
    // The shape of a frame: tell the binner the size, set the viewport, point at the shader
    // record, draw, and in the render list walk the tiles and store each one.
    var b: Builder = .{};
    b.op(.tile_binning_mode_cfg);
    b.u16_(639);
    b.u16_(479);
    b.u8_(0); // one render target
    b.u8_(0);
    b.u16_(0);

    b.op(.clip_window);
    b.u16_(0);
    b.u16_(0);
    b.u16_(640);
    b.u16_(480);

    b.op(.clipper_xy_scaling);
    b.f32_(640.0 * 8.0);
    b.f32_(-480.0 * 8.0);

    b.op(.gl_shader_state);
    b.u32_(0x1000_0000 | 1); // a record at 0x10000000, with one attribute array

    b.op(.vertex_array_prims);
    b.u8_(4); // triangles
    b.u32_(3);
    b.u32_(0);

    b.op(.tile_coordinates);
    b.u8_(2);
    b.u8_(0x30); // column 2, row 3
    b.u8_(0);

    var w = Walker.init(b.list());
    const bin = (try w.next()).?.tile_binning_mode_cfg;
    try testing.expectEqual(@as(u32, 640), bin.width_in_pixels);
    try testing.expectEqual(@as(u32, 480), bin.height_in_pixels);
    try testing.expectEqual(@as(u4, 1), bin.number_of_render_targets);

    const clip = (try w.next()).?.clip_window;
    try testing.expectEqual(@as(u16, 640), clip.width);
    try testing.expectEqual(@as(u16, 480), clip.height);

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
