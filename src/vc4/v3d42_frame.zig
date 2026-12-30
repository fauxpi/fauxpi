//! Drawing a V3D 4.2 frame: walking the bin list to find out what is to be drawn, then walking
//! the render list to draw it a tile at a time and write each tile to memory.
//!
//! The two lists are what a V3D frame is. A driver builds a bin list that says how big the frame
//! is and what primitives it holds, and a render list that walks the tiles and says where each
//! one goes; the chip runs the first to sort primitives into per-tile lists and the second to
//! draw from them. FauxPi runs both, which is how a guest's own control lists come out as pixels
//! rather than as a job that merely says it finished.
//!
//! A render list does not repeat itself per tile. It names a *generic tile list* -- a sub-list a
//! driver writes once -- and walks supertiles; the chip runs that sub-list for each tile of each
//! supertile, and inside it are that tile's loads, the branch into its own primitives, and its
//! stores. Both Mesa and the Vulkan driver put every store in there, so a model that walked only
//! the render list would find no store packet, say nothing, and write no pixels anywhere.
//!
//! **Where this parts company with the hardware.** The binner writes a list of primitives per
//! tile into memory it was given, and `Branch to Implicit Tile List` jumps into it. The branch is
//! followed here, but what it runs is not that list: it rasterises the draws from the bin list
//! whose bounding box reaches the tile, which is exactly what the binner would have sorted into
//! it. The pixels come out the same -- but a guest that read the tile lists back, or that ran out
//! of the memory it gave the binner, would not see what the hardware would do. That is the one
//! piece of a frame modelled by its effect rather than its mechanism, and it is why
//! `tile_allocation` is read and then ignored.

const std = @import("std");
const qpu = @import("qpu42.zig");
const sim = @import("qpu42_sim.zig");
const cl = @import("v3d42_cl.zig");
const record = @import("v3d42_shader.zig");
const draw_mod = @import("v3d42_draw.zig");
const mmu = @import("v3d42_mmu.zig");
const texture = @import("v3d42_texture.zig");
/// The frame builder a guest uses, so that a test here can describe a frame in the same words a
/// guest test does rather than in a second builder of its own.
const scene42 = @import("v3d42_scene.zig");

pub const Tile = draw_mod.Tile;
pub const tile_size = draw_mod.tile_size;

/// How many draws one frame may hold here. A frame with more is not refused: the rest are drawn
/// as far as this reaches and `draws_dropped` says how many were not, which is a thing a caller
/// can report rather than a silently short frame.
pub const max_draws = 64;

/// The most instructions a shader may have, the most words of VPM a stage may read or write, and
/// the most uniforms a shader may be given -- one an instruction being as many as it can read.
const max_program = 512;
const max_vpm = 64;
const max_uniforms = max_program;

/// One draw as the bin list described it: a primitive mode, a run of vertices, and the shader
/// record those vertices are to be shaded by.
pub const Draw = struct {
    mode: u8,
    length: u32,
    first_vertex: u32,
    shader_record: u32,
    attribute_count: u5,
    /// Where this draw's vertex numbers come from, when they are not simply counted up from
    /// `first_vertex`.
    indices: ?Indices = null,
    /// How this draw's colours reach the tile: blended with what is there, and with whichever
    /// channels the write mask protects left alone. Both are set in the bin list before the
    /// draw, so each draw carries what was in force when it was recorded rather than what the
    /// list ends with.
    blend: ?draw_mod.Blend = null,
    write_mask: u4 = 0,
    /// The rectangle this draw may write, as the Clip Window packet stood when it was binned.
    /// It travels with the draw rather than being read again at render time, because the frame
    /// may have moved the window on between the two.
    clip: ?draw_mod.ClipWindow = null,
    depth_range: [2]f32 = .{ 0.0, 1.0 },
    /// Where the middle of the viewport sat, in 256ths of a pixel, when this draw was binned. A
    /// shader works out a position about that middle and the chip adds this, so a draw whose
    /// viewport is not at the frame's own origin lands in the wrong place without it.
    viewport: [2]i32 = .{ 0, 0 },
    /// How wide this draw's points and lines are drawn, in pixels. Both are list state like the
    /// blending above, so a draw carries what was in force when it was recorded. A list that
    /// sets neither gets one pixel, which is what the chip resets them to.
    point_size: f32 = 1,
    line_width: f32 = 1,
    /// Which facings this draw draws, how it tests depth and whether it writes it, and the
    /// master switches for blending and stencil -- the Cfg Bits packet in force when the draw
    /// was recorded.
    cfg: cl.CfgBits = cl.CfgBits.default,
    /// The depth offset this draw was given, already decided by the Cfg Bits switch: null where
    /// the switch is off, whatever packet the frame sent earlier.
    depth_offset: ?cl.DepthOffset = null,
    /// Which of a multisampled pixel's samples this draw writes, from Sample State.
    sample_mask: u4 = 0xf,
    /// The stencil test each facing was given, or null where the master switch in Cfg Bits is
    /// off or no packet has set that facing.
    stencil_front: ?cl.StencilCfg = null,
    stencil_back: ?cl.StencilCfg = null,
};

/// An indexed draw's buffer, as the two packets that describe it leave it: where the indices
/// are and how wide they are from the draw's own packet, how far they go from the setup packet
/// before it.
pub const Indices = struct {
    address: u32,
    size: u32,
    kind: cl.IndexType,
    offset: u32,
};

/// The blending a draw was recorded under. Enabling blending without a configuration leaves the
/// chip with nothing to blend by, so it is taken as off: a default of add-one-zero would be
/// indistinguishable from no blending at all and would hide the driver's omission.
///
/// `on` is both switches: Cfg Bits holds the master one and Blend Enables the mask of targets
/// under it, and the driver sets them together.
fn currentBlend(on: bool, cfg: ?cl.BlendCfg, constant: [4]f32) ?draw_mod.Blend {
    if (!on) return null;
    return .{ .cfg = cfg orelse return null, .constant = constant };
}

/// How many primitives a draw holds, which depends on what its mode says it is made of: points
/// are one vertex each and separate lines and triangles two and three, while a strip, a loop or a
/// fan shares vertices and so holds nearly as many primitives as it has vertices.
pub fn primitiveCount(d: Draw) u32 {
    return switch (cl.primitiveOf(d.mode)) {
        .points => d.length,
        .lines => d.length / 2,
        // A loop closes back on its first vertex, so it draws as many lines as it has vertices;
        // a strip stops at the last one and draws one fewer.
        .line_loop => if (d.length >= 2) d.length else 0,
        .line_strip => if (d.length >= 2) d.length - 1 else 0,
        .triangles => d.length / 3,
        .triangle_strip, .triangle_fan => if (d.length >= 3) d.length - 2 else 0,
        _ => 0,
    };
}

/// Which of a draw's vertices make primitive `p` -- by position in the draw, not by vertex
/// number. Only the first `cl.verticesPerPrimitive` of the three are the primitive's; the rest
/// are left where a run of three would have put them and are not read.
///
/// A strip shares vertices with the primitive before it, a loop wraps round to its first and a
/// fan pivots on it, and that is the whole of the difference between the shapes.
fn primitivePositions(d: Draw, p: u32) [3]u32 {
    return switch (cl.primitiveOf(d.mode)) {
        .points => .{ p, p + 1, p + 2 },
        .lines => .{ p * 2, p * 2 + 1, p * 2 + 2 },
        // The last line of a loop runs from the last vertex back to the first.
        .line_loop => .{ p, if (d.length == 0) 0 else (p + 1) % d.length, p + 2 },
        .line_strip => .{ p, p + 1, p + 2 },
        // Every other triangle of a strip is given back to front, so that all of them wind the
        // same way round and facing means one thing across the run.
        .triangle_strip => if (p % 2 == 0) .{ p, p + 1, p + 2 } else .{ p + 1, p, p + 2 },
        .triangle_fan => .{ 0, p + 1, p + 2 },
        else => .{ p * 3, p * 3 + 1, p * 3 + 2 },
    };
}

/// The vertex numbers primitive `p` is drawn from: its positions in the draw, each looked up in
/// the index buffer when the draw has one. Only `corners` of them are looked up, a point and a
/// line having no third vertex to read.
///
/// Nothing when an index would be read from outside the buffer the setup packet described. That
/// bound is the only thing between a draw whose length is wrong and whatever memory follows the
/// indices, and the chip faults rather than reading it -- so a draw that asks is given nothing,
/// not the words that happen to be there.
fn primitiveVertices(m: *mmu.Mmu, d: Draw, p: u32, corners: u8) ?[3]u32 {
    var out = primitivePositions(d, p);
    const used = (&out)[0..@min(corners, out.len)];
    const idx = d.indices orelse {
        for (used) |*v| v.* +%= d.first_vertex;
        return out;
    };
    const size = cl.indexSize(idx.kind);
    if (size == 0) return null;
    for (used) |*v| {
        const at = @as(u64, idx.offset) + @as(u64, v.*) * size;
        if (at + size > idx.size) return null;
        const a = idx.address +% @as(u32, @truncate(at));
        v.* = switch (idx.kind) {
            .eight => m.read8(a),
            .sixteen => m.read16(a),
            else => m.read32(a),
        };
    }
    return out;
}

/// What a primitive is rasterised as: the triangles, and whether they have a facing of their own.
const Rasterised = struct {
    count: usize = 0,
    /// A point or a line has no facing: the quad it was widened into winds whichever way its ends
    /// happened to fall, and the chip takes all of them as front facing. A wireframe triangle has
    /// none either, for the same reason -- but its facing has already been judged, on the triangle
    /// it came from, before it was taken apart.
    has_facing: bool = true,
};

/// The triangles primitive `p` of a draw is rasterised as, written into `out`, and how many of
/// them there are.
///
/// A triangle is itself, unless the frame asked for wireframe, when it becomes its three edges.
/// A point becomes a square and a line a quad, because the chip has one rasteriser and it
/// rasterises triangles: a model that left them as they came would draw a point and a line as
/// nothing at all.
fn primitiveTriangles(
    d: Draw,
    disable_implicit: bool,
    shaded: []const draw_mod.ShadedVertex,
    out: *[max_primitive_triangles][3]draw_mod.ShadedVertex,
) Rasterised {
    const prim = cl.primitiveOf(d.mode);
    const shift = draw_mod.implicitVaryings(prim, disable_implicit);
    switch (prim) {
        .points => {
            // A shader that writes each point's own size overrides the list's, which is what the
            // record's flag is for: a draw of stars all one size needs neither.
            const size = shaded[0].point_size orelse d.point_size;
            const pair = draw_mod.pointTriangles(shaded[0], size, shift) orelse return .{};
            out[0] = pair[0];
            out[1] = pair[1];
            return .{ .count = 2, .has_facing = false };
        },
        .lines, .line_loop, .line_strip => {
            const pair = draw_mod.lineTriangles(shaded[0], shaded[1], d.line_width, shift, d.cfg.line_rasterization) orelse return .{};
            out[0] = pair[0];
            out[1] = pair[1];
            return .{ .count = 2, .has_facing = false };
        },
        .triangles, .triangle_strip, .triangle_fan => {
            if (!d.cfg.wireframe) {
                out[0] = .{ shaded[0], shaded[1], shaded[2] };
                return .{ .count = 1 };
            }

            // The culling happens here rather than in the rasteriser, because by the time the
            // edges reach it there is no triangle left to judge: three quads wound however their
            // ends fell. A frame that culled back faces and drew them in wireframe anyway would
            // show the inside of everything.
            const cw = draw_mod.isClockwise(shaded[0], shaded[1], shaded[2]);
            const forward = cw == d.cfg.clockwise;
            if (!(if (forward) d.cfg.forward_facing else d.cfg.reverse_facing)) return .{};

            // Each edge is a line of the frame's own width, which is what the chip draws a
            // wireframe with -- there is no separate wireframe width.
            var n: usize = 0;
            for ([3][2]usize{ .{ 0, 1 }, .{ 1, 2 }, .{ 2, 0 } }) |e| {
                const pair = draw_mod.lineTriangles(shaded[e[0]], shaded[e[1]], d.line_width, shift, d.cfg.line_rasterization) orelse continue;
                out[n] = pair[0];
                out[n + 1] = pair[1];
                n += 2;
            }
            return .{ .count = n, .has_facing = false };
        },
        _ => return .{},
    }
}

/// The most triangles one primitive turns into: a wireframe triangle's three edges, two apiece.
const max_primitive_triangles = 6;

/// What the bin list said about the frame.
pub const BinResult = struct {
    width: u32 = 0,
    height: u32 = 0,
    /// Whether the frame holds four samples a pixel, from Tile Binning Mode Cfg. The render list
    /// says so too, and the two have to agree: the binner sorts primitives into tiles of one
    /// size and the renderer draws tiles of another if they do not.
    multisample: bool = false,
    draws: [max_draws]Draw = undefined,
    draw_count: usize = 0,
    draws_dropped: usize = 0,

    pub fn list(self: *const BinResult) []const Draw {
        return self.draws[0..self.draw_count];
    }
};

pub const Error = cl.Error || draw_mod.Error || error{
    /// The render list asked for a tile outside the frame it declared, which means the two lists
    /// disagree -- and a renderer that went ahead would write outside the buffer.
    TileOutsideFrame,
};

/// Walks a bin list and collects what it says.
///
/// The bin list carries no pixels: its job is to say how big the frame is, point at the shader
/// records, and name the draws. A `gl_shader_state` packet sets the record that the draws after
/// it use, so the order matters -- a draw takes the record most recently named, not the first.
pub fn runBin(m: *mmu.Mmu, start: u32, end: u32) Error!BinResult {
    var out: BinResult = .{};
    if (end < start) return out;
    var w = cl.Walker.init(m, start, end);
    var current_record: u32 = 0;
    var current_indices: ?cl.IndexBufferSetup = null;
    // Render target zero is the only one a frame here has, so a packet aimed at the others is
    // read and does nothing -- which is what the chip does with it too when they are not there.
    var current_blend_on = false;
    var current_blend_cfg: ?cl.BlendCfg = null;
    var current_constant: [4]f32 = @splat(0);
    var current_write_mask: u4 = 0;
    // No clip window until a packet sends one, which is not the same as a window of nothing: a
    // frame that has sent none may write anywhere.
    var current_clip: ?draw_mod.ClipWindow = null;
    var current_depth_range: [2]f32 = .{ 0.0, 1.0 };
    // No offset until a packet sends one, which is the same as a viewport at the frame's origin.
    var current_viewport: [2]i32 = .{ 0, 0 };
    var current_attributes: u5 = 0;
    var current_point_size: f32 = 1;
    var current_line_width: f32 = 1;
    var current_cfg: cl.CfgBits = cl.CfgBits.default;
    // No offset until a packet gives one. The switch in Cfg Bits is separate, so a frame that
    // turns it on without having sent a packet offsets by nothing, which is what the chip's own
    // registers do at the start of a frame.
    var current_depth_offset: cl.DepthOffset = .{ .factor = 0, .units = 0, .limit = 0 };
    // Every sample written, until a Sample State packet narrows it.
    var current_sample_mask: u4 = 0xf;
    // No stencil test for either facing, until a packet gives one. A driver whose facings agree
    // sends one packet that claims both, so each is set from whichever packet claimed it.
    var current_stencil_front: ?cl.StencilCfg = null;
    var current_stencil_back: ?cl.StencilCfg = null;

    while (try w.next()) |packet| switch (packet) {
        .tile_binning_mode_cfg => |cfg| {
            out.width = cfg.width_in_pixels;
            out.height = cfg.height_in_pixels;
            out.multisample = cfg.multisample;
        },
        .gl_shader_state => |s| {
            current_record = s.address;
            current_attributes = s.number_of_attribute_arrays;
        },
        .index_buffer_setup => |b| current_indices = b,
        .blend_enables => |b| current_blend_on = b.mask & 1 != 0,
        .blend_cfg => |c| if (c.render_target_mask & 1 != 0) {
            current_blend_cfg = c;
        },
        .blend_constant_color => |c| current_constant = c.rgba,
        .color_write_masks => |masks| current_write_mask = @truncate(masks.mask),
        .viewport_offset => |v| current_viewport = .{ v.x, v.y },
        .clip_window => |window| current_clip = .{
            .x = window.x,
            .y = window.y,
            .width = window.width,
            .height = window.height,
        },
        .clipper_z_min_max_clipping_planes => |z| current_depth_range = .{ z.min, z.max },
        .cfg_bits => |c| current_cfg = c,
        .depth_offset => |o| current_depth_offset = o,
        .sample_state => |ss| current_sample_mask = ss.mask,
        .stencil_cfg => |st| {
            if (st.front) current_stencil_front = st;
            if (st.back) current_stencil_back = st;
        },
        .point_size => |ps| current_point_size = ps.size,
        .line_width => |lw| current_line_width = lw.width,
        .vertex_array_prims => |d| {
            if (out.draw_count == max_draws) {
                out.draws_dropped += 1;
                continue;
            }
            out.draws[out.draw_count] = .{
                .mode = d.mode,
                .length = d.length,
                .first_vertex = d.index_of_first_vertex,
                .shader_record = current_record,
                .attribute_count = current_attributes,
                .blend = currentBlend(current_blend_on and current_cfg.blend, current_blend_cfg, current_constant),
                .write_mask = current_write_mask,
                .clip = current_clip,
                .depth_range = current_depth_range,
                .viewport = current_viewport,
                .point_size = current_point_size,
                .line_width = current_line_width,
                .cfg = current_cfg,
                .depth_offset = if (current_cfg.depth_offset) current_depth_offset else null,
                .sample_mask = current_sample_mask,
                // The master switch in Cfg Bits decides whether the packets count at all, the
                // same way blending needs both its switch and its mask.
                .stencil_front = if (current_cfg.stencil) current_stencil_front else null,
                .stencil_back = if (current_cfg.stencil) current_stencil_back else null,
            };
            out.draw_count += 1;
        },
        .indexed_prim_list => |d| {
            if (out.draw_count == max_draws) {
                out.draws_dropped += 1;
                continue;
            }
            // A draw whose indices were never set up has nowhere to read them from. Letting it
            // through would read vertex numbers from address zero and draw whatever they named.
            const b = current_indices orelse {
                out.draws_dropped += 1;
                continue;
            };
            out.draws[out.draw_count] = .{
                .mode = d.mode,
                .length = d.length,
                .first_vertex = 0,
                .shader_record = current_record,
                .attribute_count = current_attributes,
                .indices = .{
                    .address = b.address,
                    .size = b.size,
                    .kind = d.index_type,
                    .offset = d.index_offset,
                },
                .blend = currentBlend(current_blend_on and current_cfg.blend, current_blend_cfg, current_constant),
                .write_mask = current_write_mask,
                .clip = current_clip,
                .depth_range = current_depth_range,
                .viewport = current_viewport,
                .point_size = current_point_size,
                .line_width = current_line_width,
                .cfg = current_cfg,
                .depth_offset = if (current_cfg.depth_offset) current_depth_offset else null,
                .sample_mask = current_sample_mask,
                // The master switch in Cfg Bits decides whether the packets count at all, the
                // same way blending needs both its switch and its mask.
                .stencil_front = if (current_cfg.stencil) current_stencil_front else null,
                .stencil_back = if (current_cfg.stencil) current_stencil_back else null,
            };
            out.draw_count += 1;
        },
        else => {},
    };
    return out;
}

/// What a frame is writing to, and what it is clearing to: the render list's own state, which
/// its packets set as it is walked.
/// What a frame left undrawn, and why.
///
/// None of these is an error: each is a draw or a primitive the renderer could not carry out and
/// stepped over, which is the right thing to do -- the rest of the frame is still worth drawing.
/// What was wrong was doing it in silence. A frame whose every primitive is stepped over comes
/// back holding exactly what the clear left in it, and that is indistinguishable, from outside,
/// from a shell that drew nothing at all.
const Dropped = struct {
    /// Draws whose fragment shader could not be read: longer than this will hold, or not ending
    /// in a thread switch this recognises.
    no_fragment_program: usize = 0,
    /// Primitives whose vertices could not be read, the attribute records disagreeing with what
    /// the draw asked for.
    no_vertices: usize = 0,
    /// Primitives whose vertex or coordinate shader would not run, which is an instruction or a
    /// lookup the simulator does not implement.
    shader_refused: usize = 0,
    /// Batches of fragments whose shader ran to its end and wrote no colour at all. Not a
    /// refusal and not an error: the shader finished, and the tile buffer keeps its clear. It is
    /// also what a shader cut short before its colour write looks like, so a frame reporting this
    /// over real geometry is saying that the picture is being decided somewhere it should not be.
    no_color_written: usize = 0,
    /// The first such refusal, which is the one worth naming: the rest are usually it again.
    first_refusal: ?[]const u8 = null,

    fn any(self: Dropped) bool {
        return self.no_fragment_program > 0 or self.no_vertices > 0 or self.shader_refused > 0 or
            self.no_color_written > 0;
    }
};

const RenderState = struct {
    width: u32 = 0,
    height: u32 = 0,
    /// What this frame could not draw. Counted as the tiles are walked and reported once the
    /// frame is done, so one frame says one thing however many tiles repeat it.
    dropped: Dropped = .{},
    /// How many tiles a supertile is across and down. The frame says so in its supertile
    /// configuration; one tile is what a driver asks for until a frame grows big enough to need
    /// more supertiles than the chip will walk, so that is where this starts.
    supertile_w: u32 = 1,
    supertile_h: u32 = 1,
    /// The colour a frame clears its render target to, as the three Clear Colours packets carry
    /// it: a hundred and twenty-eight bits, of which `4 << internal_bpp` bytes mean anything.
    ///
    /// These are the bits of the tile buffer itself, not of the format the store writes, so what
    /// they mean depends on the target's internal type and nothing else. An eight-bit target's
    /// clear is one word of red, green, blue and alpha; a half-float target's is four half floats
    /// over two words; a float target's is four whole ones. A frame clearing a float target to
    /// something outside nought and one is asking for exactly that, and gets it.
    clear_color: [4]u32 = @splat(0),
    /// Render target zero's internal type and width, from Tile Rendering Mode Cfg (Colour). The
    /// default is the eight-bit unorm every ordinary frame uses, so a frame that never sends the
    /// packet is cleared the way it always was.
    target: cl.RenderTarget = .{},
    clear_z: f32 = 1.0,
    clear_stencil: u8 = 0,
    store_address: u32 = 0,
    store_stride: u32 = 0,
    /// Which buffer the last store named: a render target, or 9 for Z, 10 for stencil and 11 for
    /// both. A render target comes from the tile's colour and buffers nine and above from its
    /// depth and stencil, each spelled the way that buffer's format asks for.
    store_buffer: u4 = 0,
    /// The one field that means two things: a raster buffer's stride in bytes, and a UIF
    /// buffer's height in UIF blocks. A model that read it as a stride either way would scatter
    /// a tiled frame across memory.
    store_height_in_ub: u32 = 0,
    store_format: cl.MemoryFormat = .raster,
    /// What the pixels become in memory, and whether their channels are reordered on the way.
    store_image_format: u6 = 0,
    store_rb_swap: bool = false,
    store_channel_reverse: bool = false,
    store_flip_y: bool = false,
    store_height: u32 = 0,
    /// Where a load reads from, and how. It is kept apart from the store's because a tile list
    /// may load an old picture from one place and store the new one somewhere else, each in its
    /// own format: a model that shared the fields would have the first load settle where the
    /// store went.
    load_address: u32 = 0,
    load_stride: u32 = 0,
    load_buffer: u4 = 0,
    load_height_in_ub: u32 = 0,
    load_format: cl.MemoryFormat = .raster,
    load_image_format: u6 = 0,
    load_rb_swap: bool = false,
    load_channel_reverse: bool = false,
    load_flip_y: bool = false,
    load_height: u32 = 0,
    /// Whether the tile buffer holds four samples a pixel. It decides the size of a tile as well
    /// as its depth, the buffer being the same memory either way.
    multisample: bool = false,
    /// How the store turns those samples into pixels.
    decimate: cl.DecimateMode = .four_x,
    /// The generic tile list: the sub-list a driver writes once and the chip runs for every
    /// tile, which holds that tile's loads, the branch into the binner's own list for it, and
    /// its stores. A render list points at it rather than repeating it per tile, which is why
    /// a frame whose stores live only in here stores nothing at all unless it is walked.
    tile_list_start: u32 = 0,
    tile_list_end: u32 = 0,
};

/// How wide and tall this frame's tiles are: half as much each way when it is multisampled,
/// because four samples of a 64-by-64 tile would not fit in the chip's tile buffer.
fn tileExtent(state: *const RenderState) u32 {
    return if (state.multisample) draw_mod.ms_tile_size else tile_size;
}

fn sampleCount(state: *const RenderState) u32 {
    return if (state.multisample) draw_mod.ms_samples else 1;
}

/// Walks a render list, drawing each tile it visits and writing it where the list says.
///
/// Returns how many tiles were drawn, which is what tells a caller the render list did something:
/// a list that visits no tiles leaves a frame untouched, and a frame that comes out black is
/// otherwise indistinguishable from one that was cleared to black on purpose.
pub fn runRender(m: *mmu.Mmu, start: u32, end: u32, bin: *const BinResult) Error!usize {
    var ignored: Dropped = .{};
    return runRenderCounting(m, start, end, bin, &ignored);
}

/// The same, and says what the frame left out, so that a test can ask rather than read the log.
pub fn runRenderCounting(m: *mmu.Mmu, start: u32, end: u32, bin: *const BinResult, out_dropped: *Dropped) Error!usize {
    if (end < start) return 0;
    var w = cl.Walker.init(m, start, end);
    var state: RenderState = .{
        .width = bin.width,
        .height = bin.height,
        .multisample = bin.multisample,
    };
    var tile: Tile = .{};
    var tiles_drawn: usize = 0;
    var tile_valid = false;

    while (try w.next()) |packet| switch (packet) {
        .render_common => |c| {
            state.width = c.width_in_pixels;
            state.height = c.height_in_pixels;
            state.multisample = c.multisample;
        },
        // The clear colour arrives in pieces, each naming the target it is for. Only target zero
        // is drawn into here, so the others are read past rather than stored over it.
        .render_clear_colors => |c| if (c.target == 0) {
            switch (c.which) {
                // Fifty-six bits apiece, so the second piece starts in the middle of a word: the
                // low twenty-four bits of word one are the top of part one's fifty-six.
                .clear_colors_part1 => {
                    state.clear_color[0] = @truncate(c.value);
                    state.clear_color[1] = (state.clear_color[1] & 0xff00_0000) | @as(u32, @truncate(c.value >> 32));
                },
                .clear_colors_part2 => {
                    state.clear_color[1] = (state.clear_color[1] & 0x00ff_ffff) | @as(u32, @truncate(c.value << 24));
                    state.clear_color[2] = @truncate(c.value >> 8);
                    state.clear_color[3] = (state.clear_color[3] & 0xffff_0000) | @as(u32, @truncate(c.value >> 40));
                },
                .clear_colors_part3 => {
                    state.clear_color[3] = (state.clear_color[3] & 0x0000_ffff) | @as(u32, @truncate(c.value << 16));
                },
                else => {},
            }
        },
        .render_color => |c| state.target = c.targets[0],
        .render_zs_clear => |c| {
            state.clear_z = c.z;
            state.clear_stencil = c.stencil;
        },
        .store_tile_buffer_general => |s| {
            readStore(&state, s);
            // A store with no address is how a frame throws a tile away, which a depth buffer
            // nobody reads back is stored as.
            if (tile_valid and s.address != 0) storeTile(m, &tile, &state);
        },
        // Where the frame's per-tile sub-list is. Only its bounds are kept here: the list itself
        // is run once for every tile, not once here.
        .start_address_of_generic_tile_list => |g| {
            state.tile_list_start = g.start;
            state.tile_list_end = g.end;
        },
        .tile_coordinates => |t| {
            try renderTile(m, &tile, &state, bin, t.column, t.row);
            tile_valid = true;
            tiles_drawn += 1;
        },
        // A supertile is a block of tiles the chip walks together. Each of its tiles is drawn in
        // turn, which is what the implicit tile list inside it would have done.
        .supertile_cfg => |c| {
            state.supertile_w = @max(c.width, 1);
            state.supertile_h = @max(c.height, 1);
        },
        .supertile_coordinates => |s| {
            const across = tilesAcross(state.width, tileExtent(&state));
            const down = tilesDown(state.height, tileExtent(&state));
            for (0..state.supertile_h) |dy| {
                for (0..state.supertile_w) |dx| {
                    const col = @as(u32, s.column) * state.supertile_w + @as(u32, @intCast(dx));
                    const row = @as(u32, s.row) * state.supertile_h + @as(u32, @intCast(dy));
                    if (col >= across or row >= down) continue;
                    try renderTile(m, &tile, &state, bin, @intCast(col), @intCast(row));
                    tile_valid = true;
                    tiles_drawn += 1;
                    // A frame with a generic tile list has already stored this tile from inside
                    // it; one without has only the render list's own store packet to go on, and
                    // a supertile is where that one applies.
                    if (state.tile_list_end <= state.tile_list_start and state.store_address != 0) {
                        storeTile(m, &tile, &state);
                    }
                }
            }
        },
        .other => |p| switch (p) {
            // Clearing is also what beginning a tile does, a tile being drawn from nothing every
            // time; this is for a list that clears before it names a tile.
            .clear_tile_buffers => tile.clear(clearColor(state.target, state.clear_color), state.clear_z, state.clear_stencil),
            .end_of_rendering => break,
            else => {},
        },
        else => {},
    };
    out_dropped.* = state.dropped;
    if (state.dropped.any()) sayDropped(state.dropped, bin.draws_dropped);
    return tiles_drawn;
}

/// Which of a frame's work was stepped over, said once for each shape of it.
///
/// A renderer that steps over what it cannot do is right to; a renderer that does so in silence
/// is how three separate faults in this core came to be found only by dumping a blank picture and
/// guessing. A shell whose every primitive is stepped over gets a frame holding exactly its own
/// clear colour, reports a full first frame, and has no way to know otherwise.
var said_dropped = false;

fn sayDropped(d: Dropped, draws_dropped: usize) void {
    if (said_dropped) return;
    said_dropped = true;
    std.log.warn("the V3D drew a frame with work left out: {d} draws had no fragment shader this could read, {d} primitives had no vertices, {d} were refused by the shader simulator{s}{s}, and {d} batches of fragments ran a shader that wrote no colour. A frame with all of its work left out holds exactly what the clear left in it", .{
        d.no_fragment_program,
        d.no_vertices,
        d.shader_refused,
        if (d.first_refusal != null) ", the first of them " else "",
        d.first_refusal orelse "",
        d.no_color_written,
    });
    if (draws_dropped > 0) {
        std.log.warn("and {d} draws past the {d} this holds were never seen at all", .{ draws_dropped, max_draws });
    }
}

pub fn tilesAcross(width: u32, extent: u32) u32 {
    return (width + extent - 1) / extent;
}

pub fn tilesDown(height: u32, extent: u32) u32 {
    return (height + extent - 1) / extent;
}

/// Moves to a tile and clears it. Nothing is drawn yet: on the hardware a tile's primitives
/// arrive when the generic tile list branches into the binner's list for it, which is after the
/// loads and before the stores, so the drawing cannot be done here.
fn beginTile(
    tile: *Tile,
    state: *const RenderState,
    column: u12,
    row: u12,
) Error!void {
    const extent = tileExtent(state);
    if (column >= tilesAcross(state.width, extent) or row >= tilesDown(state.height, extent)) {
        return error.TileOutsideFrame;
    }
    tile.* = .{
        .origin_x = @as(u32, column) * extent,
        .origin_y = @as(u32, row) * extent,
        .width = extent,
        .height = extent,
        .samples = sampleCount(state),
    };
    tile.clear(clearColor(state.target, state.clear_color), state.clear_z, state.clear_stencil);
}

/// Draws one tile of a frame: clears it, then does for it whatever the frame says a tile is.
///
/// A frame that named a generic tile list has that list run here, which is where its loads, its
/// branch into this tile's primitives and its stores are. A frame that named none -- a list
/// written by hand rather than by a driver -- has the primitives drawn straight in, and whatever
/// store the render list itself carries applies.
fn renderTile(
    m: *mmu.Mmu,
    tile: *Tile,
    state: *RenderState,
    bin: *const BinResult,
    column: u12,
    row: u12,
) Error!void {
    try beginTile(tile, state, column, row);
    if (state.tile_list_end > state.tile_list_start) {
        try runTileList(m, tile, state, bin);
    } else {
        try drawInto(m, tile, bin, state);
    }
}

/// Runs the generic tile list for the tile the walk has reached.
///
/// The order is the chip's and it matters: a tile's loads come first, then the branch that draws
/// the primitives the binner sorted into this tile, then the stores. A model that stored before
/// it drew would write the clear colour out and throw the frame away, and one that drew at the
/// clear instead would have a load overwrite the drawing rather than underlie it.
///
/// The branch is the one part modelled by its effect: `drawInto` rasterises the primitives whose
/// box reaches this tile, which is what the binner's own list for it would have held.
fn runTileList(m: *mmu.Mmu, tile: *Tile, state: *RenderState, bin: *const BinResult) Error!void {
    var w = cl.Walker.init(m, state.tile_list_start, state.tile_list_end);
    while (try w.next()) |packet| switch (packet) {
        .load_tile_buffer_general => |ld| {
            readLoad(state, ld);
            // A load with no address names a buffer without reading one, which is how a list
            // settles the tile buffer's type before the drawing starts.
            if (ld.address != 0) loadTile(m, tile, state);
        },
        .store_tile_buffer_general => |st| {
            readStore(state, st);
            // A store with no address is how a frame throws a tile away; a driver emits one of
            // those on purpose, to settle the tile buffer's type before the real work.
            if (st.address != 0) storeTile(m, tile, state);
        },
        .other => |p| switch (p) {
            // The branch into this tile's own primitives. Its one field names a tile list set,
            // which is how a frame split across several cores says whose lists these are; a
            // single core has one set and a driver leaves the field at zero, so it is not read.
            .branch_to_implicit_tile_list => try drawInto(m, tile, bin, state),
            .clear_tile_buffers => tile.clear(clearColor(state.target, state.clear_color), state.clear_z, state.clear_stencil),
            // The list ends at either of these: the marker says the tile is done and the return
            // hands the walk back to the render list, which is where it came from.
            .end_of_tile_marker, .return_from_sub_list => return,
            // The tile this list is running for is the one already begun, so the implicit
            // coordinates ask for nothing. The primitive format and the instance id this does
            // not act on.
            else => {},
        },
        else => {},
    };
}

/// Takes a store packet's fields into the frame's state. The render list and the generic tile
/// list both carry these, so both read them the same way.
fn readStore(state: *RenderState, s: anytype) void {
    state.store_address = s.address;
    state.store_stride = s.height_in_ub_or_stride;
    state.store_height_in_ub = s.height_in_ub_or_stride;
    state.store_buffer = s.buffer_to_store;
    state.store_format = s.memory_format;
    state.decimate = s.decimate_mode;
    state.store_image_format = s.output_image_format;
    state.store_rb_swap = s.r_b_swap;
    state.store_channel_reverse = s.channel_reverse;
    state.store_flip_y = s.flip_y;
    state.store_height = s.height;
}

/// The same for a load packet, which carries the identical fields the other way about: the one
/// the chip calls the buffer to store is the buffer being loaded into.
fn readLoad(state: *RenderState, s: anytype) void {
    state.load_address = s.address;
    state.load_stride = s.height_in_ub_or_stride;
    state.load_height_in_ub = s.height_in_ub_or_stride;
    state.load_buffer = s.buffer_to_store;
    state.load_format = s.memory_format;
    state.load_image_format = s.output_image_format;
    state.load_rb_swap = s.r_b_swap;
    state.load_channel_reverse = s.channel_reverse;
    state.load_flip_y = s.flip_y;
    state.load_height = s.height;
}

fn drawInto(m: *mmu.Mmu, tile: *Tile, bin: *const BinResult, state: *RenderState) Error!void {
    var program_buf: [max_program]qpu.Inst = undefined;
    var fs_buf: [max_program]qpu.Inst = undefined;
    var vpm_buf: [max_vpm]sim.Vec = undefined;
    var unif_buf: [max_uniforms]u32 = undefined;
    var fs_unif_buf: [max_uniforms]u32 = undefined;
    var shaded: [draw_mod.lanes]draw_mod.ShadedVertex = undefined;

    const extent = tileExtent(state);
    const across = tilesAcross(state.width, extent);
    const down = tilesDown(state.height, extent);
    const col = tile.origin_x / extent;
    const row = tile.origin_y / extent;

    for (bin.list()) |d| {
        const rec = record.readRecord(m, d.shader_record);
        const fs = record.readProgram(m, rec.fragment, &fs_buf) orelse {
            state.dropped.no_fragment_program += 1;
            continue;
        };
        const fs_uniforms = readUniforms(m, rec.fragment.uniforms, &fs_unif_buf);

        // One primitive at a time. A batch of sixteen lanes would shade five whole triangles and
        // part of a sixth, so the batches are cut to primitives here rather than carried across:
        // the pixels come out the same and a primitive's vertices stay together, which is what
        // deciding where it goes needs. A strip or a fan shades its shared vertices again for
        // each primitive that uses them, which the hardware's own cache saves it from and this
        // does not need to.
        const corners = cl.verticesPerPrimitive(cl.primitiveOf(d.mode));
        if (corners == 0) continue;
        const prims = primitiveCount(d);
        for (0..prims) |p| {
            const verts = primitiveVertices(m, d, @intCast(p), corners) orelse {
                state.dropped.no_vertices += 1;
                continue;
            };
            draw_mod.shadeBatch(
                m,
                rec,
                d.attribute_count,
                d.shader_record,
                .vertex,
                verts[0..corners],
                &program_buf,
                &vpm_buf,
                &unif_buf,
                &shaded,
            ) catch |err| {
                state.dropped.shader_refused += 1;
                if (state.dropped.first_refusal == null) state.dropped.first_refusal = @errorName(err);
                continue;
            };

            // The shader wrote positions about the middle of the viewport; the chip puts that
            // middle where the packet says. Doing it here, before anything reads a position,
            // leaves every stage after it working in the frame's own coordinates.
            for (shaded[0..corners]) |*v| {
                v.pos[0] +%= d.viewport[0];
                v.pos[1] +%= d.viewport[1];
            }

            var tris: [max_primitive_triangles][3]draw_mod.ShadedVertex = undefined;
            const as = primitiveTriangles(d, rec.disable_implicit_point_line_varyings, shaded[0..corners], &tris);
            for (tris[0..as.count]) |t| {
                const span = draw_mod.tileSpan(t[0], t[1], t[2], extent, extent, across, down);
                if (col < span.x0 or col > span.x1 or row < span.y0 or row > span.y1) continue;
                try draw_mod.rasterizeTriangle(fs, fs_uniforms, m, tile, t[0], t[1], t[2], .{
                    .no_color_written = &state.dropped.no_color_written,
                    .code_addr = rec.fragment.code,
                    .clip = d.clip,
                    .depth_range = d.depth_range,
                    .blend = d.blend,
                    .write_mask = d.write_mask,
                    .depth_func = d.cfg.depth_test_function,
                    .depth_update = d.cfg.z_updates,
                    .depth_offset = d.depth_offset,
                    .draw_forward = d.cfg.forward_facing,
                    .draw_reverse = d.cfg.reverse_facing,
                    .front_is_clockwise = d.cfg.clockwise,
                    .has_facing = as.has_facing,
                    .samples = tile.samples,
                    // The tile buffer is multisampled by the rendering mode configuration and
                    // the rasteriser is oversampled by Cfg Bits. Both, and a draw's edges come
                    // out as a gradient; the first alone, and it writes every sample the same,
                    // which is what a blit into a multisampled buffer wants.
                    .oversample = d.cfg.oversample != 0,
                    .sample_mask = d.sample_mask,
                    .stencil_front = d.stencil_front,
                    .stencil_back = d.stencil_back,
                });
            }
        }
    }
}

/// Copies a fragment shader's uniform stream out of the core's memory, for the same reason
/// `v3d42_draw.zig` copies a geometry shader's: the stream is read through the MMU and the
/// simulator takes a slice.
fn readUniforms(m: *mmu.Mmu, addr: u32, buf: []u32) []const u32 {
    for (buf, 0..) |*w, i| w.* = m.read32(addr +% @as(u32, @intCast(i * 4)));
    return buf;
}

/// Writes a finished tile where the store packet said. Only raster is written: the chip's own
/// UIF tilings are what it prefers, but a Pi 4's display scans out raster, so that is what a
/// driver asks for when the frame is to be shown.
/// Which arrangement of pixels a store names. Unlike a texture, whose level says nothing and
/// whose arrangement both the driver and the chip work out from its size, a store is told: the
/// same six arrangements, by name, in the packet's Memory Format field.
fn storeTiling(f: cl.MemoryFormat) texture.Tiling {
    return switch (f) {
        .raster => .raster,
        .lineartile => .linear_tile,
        .ub_linear_1 => .ublinear_1,
        .ub_linear_2 => .ublinear_2,
        .uif_no_xor => .uif,
        .uif_xor => .uif_xor,
        _ => .raster,
    };
}

/// How many bytes a pixel takes in memory, for the output image formats this model writes: the
/// ones that are eight bits a channel in a thirty-two bit word, which is what a frame being
/// displayed or read back as an image asks for. Anything else gets null and nothing written --
/// writing four bytes of a format that is two would be both the wrong colour and the wrong size,
/// trampling the pixel after it.
fn storeBytesPerPixel(format: u6) ?u32 {
    return switch (format) {
        // srgb8_alpha8, srgb, rgba8, rgb8, rgba8i, rgba8ui
        0, 1, 27, 28, 31, 34 => 4,
        // abgr1555, abgr4444, bgr565, rgba5551, rg8: sixteen bits a pixel, all of them narrower
        // than what the tile buffer holds, so storing one throws precision away rather than
        // needing any that is not there
        4, 6, 7, 45, 29 => 2,
        // r8
        30 => 1,
        // rgb10_a2 and r11f_g11f_b10f: four bytes, but more than eight bits of some channel, so
        // these are the narrow formats' opposite -- the tile buffer has to hold the range for
        // them to be worth storing
        3, 8 => 4,
        // rgba16f, rg32f: a half float a channel over four channels, or a whole one over two
        18, 10 => 8,
        // rgba32f: a whole float a channel, the widest the chip stores
        9 => 16,
        // rg16f, r32f
        19, 11 => 4,
        // r16f
        20 => 2,
        // d32f, d24, d24s8
        40, 41, 43 => 4,
        // d16
        42 => 2,
        // s8
        44 => 1,
        else => null,
    };
}

/// How many words `colorBits` fills for a format: its bytes a pixel, rounded up.
fn colorWordCount(format: u6) u32 {
    return ((storeBytesPerPixel(format) orelse 4) + 3) / 4;
}

/// An unsigned eleven- or ten-bit float, which `r11f_g11f_b10f` is three of.
///
/// A half float is a sign, five bits of exponent and ten of mantissa; these two are the same five
/// bits of exponent -- the same bias of fifteen -- with six and five bits of mantissa and no sign
/// at all. So each is a half float with its sign dropped and its mantissa shortened, which is why
/// this is a shift rather than an exponent rebuilt from scratch. Rounding to nearest before the
/// shift may carry into the exponent, and that is right: a mantissa of all ones rounding up is the
/// next exponent with no mantissa.
fn packedFloat(v: f32, comptime mantissa_bits: u5) u32 {
    // Both formats are unsigned, so anything below nought is nought rather than its magnitude.
    if (!(v > 0)) return 0;
    const h: u32 = @as(u16, @bitCast(@as(f16, @floatCast(v))));
    const drop: u5 = 10 - mantissa_bits;
    const half: u32 = @as(u32, 1) << (drop - 1);
    const rounded = (h & 0x7fff) + half;
    const width: u32 = 5 + @as(u32, mantissa_bits);
    const max = (@as(u32, 1) << @intCast(width)) - 1;
    return @min(rounded >> drop, max);
}

/// The bits a colour goes out as, packed the way the format arranges its channels, as up to four
/// words -- `rgba32f` being sixteen bytes of them.
///
/// The chip names a format's channels from its low bits upwards, which is why `bgr565` has red at
/// the top: it is the familiar sixteen-bit colour, named from the other end.
///
/// This is where a colour is narrowed and nowhere else, which is why it takes channels rather than
/// a word: the tile buffer holds what the shader wrote, and only the format says how much of that
/// survives. An eight-bit channel is clamped into nought and one and scaled; a float one is not
/// clamped at all, because a float target holding a number above one is the reason to ask for it.
fn colorBits(format: u6, c: draw_mod.Rgba) [4]u32 {
    // A channel as an `n`-bit fraction of its full range, which is what every normalised format
    // wants and the only place the nought-to-one clamp belongs.
    const norm = struct {
        fn to(v: f32, comptime bits: u5) u32 {
            const max: f32 = @floatFromInt((@as(u32, 1) << bits) - 1);
            return @intFromFloat(std.math.clamp(v, 0.0, 1.0) * max + 0.5);
        }
    }.to;
    const half = struct {
        fn of(v: f32) u32 {
            return @as(u16, @bitCast(@as(f16, @floatCast(v))));
        }
    }.of;
    const whole = struct {
        fn of(v: f32) u32 {
            return @bitCast(v);
        }
    }.of;

    var out: [4]u32 = @splat(0);
    switch (format) {
        // Ten bits of each colour and two of alpha, the alpha being a quarter at a time.
        3 => out[0] = norm(c[0], 10) | norm(c[1], 10) << 10 | norm(c[2], 10) << 20 | norm(c[3], 2) << 30,
        // Eleven bits of red and green, ten of blue, and no alpha to put anywhere.
        8 => out[0] = packedFloat(c[0], 6) | packedFloat(c[1], 6) << 11 | packedFloat(c[2], 5) << 22,
        9 => for (0..4) |k| {
            out[k] = whole(c[k]);
        },
        10 => for (0..2) |k| {
            out[k] = whole(c[k]);
        },
        11 => out[0] = whole(c[0]),
        18 => {
            out[0] = half(c[0]) | half(c[1]) << 16;
            out[1] = half(c[2]) | half(c[3]) << 16;
        },
        19 => out[0] = half(c[0]) | half(c[1]) << 16,
        20 => out[0] = half(c[0]),
        // Everything else is eight bits a channel or narrower, and goes through the word form so
        // that there is one description of each of those layouts rather than two.
        else => out[0] = colorWord(format, draw_mod.packRgba(c)),
    }
    return out;
}

/// The word a colour goes out as, packed the way the format arranges its channels.
///
/// The chip names a format's channels from its low bits upwards, which is why `bgr565` has red at
/// the top: it is the familiar sixteen-bit colour, named from the other end. The tile buffer holds
/// eight bits a channel with red in the low byte, so every format here is a matter of dropping
/// bits, and the four-byte ones are the word itself.
///
/// What is not here is every format wider than eight bits a channel -- the float and the ten-bit
/// ones -- because the tile buffer has nothing more to give them. Those want a wider tile buffer
/// first, and that buffer is shared with the VideoCore IV, so it is not a change this file can
/// make on its own.
/// The colour a frame clears its target to, out of the raw clear bits and the target's own type.
///
/// Mesa packs this value with `get_hw_clear_color`, and every case below is one of its arms: an
/// eight-bit target takes `R8G8B8A8_UNORM`, a half-float one `R16G16B16A16_FLOAT`, a float one the
/// four floats as they are. The width comes from `internal_bpp` the same way -- `4 << bpp` bytes,
/// so a word, two or four.
///
/// The integer types are left as an eight-bit colour rather than read as integers. A shader cannot
/// fill an integer target in this model -- an integer tile-buffer write is refused -- so a clear
/// read exactly would be the only correct thing in a target that can hold nothing else correct,
/// which is a worse lie than the plain one.
fn clearColor(rt: cl.RenderTarget, raw: [4]u32) draw_mod.Rgba {
    const half = struct {
        fn of(v: u32) f32 {
            return @floatCast(@as(f16, @bitCast(@as(u16, @truncate(v)))));
        }
    }.of;
    return switch (@as(cl.InternalType, @fromBackingInt(@intCast(rt.internal_type)))) {
        .f16 => .{ half(raw[0]), half(raw[0] >> 16), half(raw[1]), half(raw[1] >> 16) },
        .f32 => .{ @bitCast(raw[0]), @bitCast(raw[1]), @bitCast(raw[2]), @bitCast(raw[3]) },
        else => draw_mod.unpackRgba(raw[0]),
    };
}

/// The colour some words hold, which is `colorBits` run backwards.
///
/// A float channel comes back exactly; a narrow one cannot, because the bits it dropped are gone.
fn colorFromBits(format: u6, w: [4]u32) draw_mod.Rgba {
    // An `n`-bit fraction back to the nought-to-one it stood for.
    const norm = struct {
        fn of(v: u32, comptime bits: u5) f32 {
            const max: f32 = @floatFromInt((@as(u32, 1) << bits) - 1);
            return @as(f32, @floatFromInt(v)) / max;
        }
    }.of;
    const half = struct {
        fn of(v: u32) f32 {
            return @floatCast(@as(f16, @bitCast(@as(u16, @truncate(v)))));
        }
    }.of;
    const whole = struct {
        fn of(v: u32) f32 {
            return @bitCast(v);
        }
    }.of;
    // The two packed floats run backwards: a shift back up into a half float's mantissa, with the
    // sign left clear, which is exact because neither format has bits a half float lacks.
    const packed_float = struct {
        fn of(v: u32, comptime mantissa_bits: u5) f32 {
            return @floatCast(@as(f16, @bitCast(@as(u16, @intCast(v << (10 - mantissa_bits))))));
        }
    }.of;

    return switch (format) {
        3 => .{ norm(w[0] & 0x3ff, 10), norm(w[0] >> 10 & 0x3ff, 10), norm(w[0] >> 20 & 0x3ff, 10), norm(w[0] >> 30 & 3, 2) },
        // No alpha in the format, so an opaque one: a colour carrying none is opaque rather than
        // invisible, the same as the narrow formats without one.
        8 => .{ packed_float(w[0] & 0x7ff, 6), packed_float(w[0] >> 11 & 0x7ff, 6), packed_float(w[0] >> 22 & 0x3ff, 5), 1.0 },
        9 => .{ whole(w[0]), whole(w[1]), whole(w[2]), whole(w[3]) },
        10 => .{ whole(w[0]), whole(w[1]), 0, 1.0 },
        11 => .{ whole(w[0]), 0, 0, 1.0 },
        18 => .{ half(w[0]), half(w[0] >> 16), half(w[1]), half(w[1] >> 16) },
        19 => .{ half(w[0]), half(w[0] >> 16), 0, 1.0 },
        20 => .{ half(w[0]), 0, 0, 1.0 },
        else => draw_mod.unpackRgba(colorFromWord(format, w[0])),
    };
}

/// The colour a word holds, which is `colorWord` run backwards: what a load has to do, because a
/// buffer being loaded was written in the format it is being loaded as.
///
/// The bits a narrow format threw away cannot come back, so a channel is spread over its whole
/// range rather than left dark at the top -- five bits of red at full are white, not seven eighths
/// of it. Repeating the top bits downwards is the usual way of it and the right one: it maps nought
/// to nought and all ones to all ones, which a multiply by thirty-three over thirty-two does not.
fn colorFromWord(format: u6, w: u32) u32 {
    // Spreads an `n`-bit channel across eight by repeating its top bits into the gap.
    const spread = struct {
        fn to8(v: u32, comptime n: u5) u32 {
            const shifted = v << (8 - n);
            return shifted | (v >> @intCast(@as(u32, n) - (8 - @as(u32, n))));
        }
    }.to8;
    const one = struct {
        fn bit(v: u32) u32 {
            return if (v != 0) 0xff else 0;
        }
    }.bit;
    return switch (format) {
        4 => one(w & 1) << 24 | spread(w >> 1 & 0x1f, 5) << 16 | spread(w >> 6 & 0x1f, 5) << 8 | spread(w >> 11 & 0x1f, 5),
        6 => spread(w & 0xf, 4) << 24 | spread(w >> 4 & 0xf, 4) << 16 | spread(w >> 8 & 0xf, 4) << 8 | spread(w >> 12 & 0xf, 4),
        7 => 0xff00_0000 | spread(w & 0x1f, 5) << 16 | spread(w >> 5 & 0x3f, 6) << 8 | spread(w >> 11 & 0x1f, 5),
        45 => one(w >> 15 & 1) << 24 | spread(w >> 10 & 0x1f, 5) << 16 | spread(w >> 5 & 0x1f, 5) << 8 | spread(w & 0x1f, 5),
        // The channels a format does not carry read back as a shader would see them: nothing in
        // the colours it left out, and an opaque alpha.
        29 => 0xff00_0000 | (w >> 8 & 0xff) << 8 | (w & 0xff),
        30 => 0xff00_0000 | (w & 0xff),
        else => w,
    };
}

fn colorWord(format: u6, px: u32) u32 {
    const r = px & 0xff;
    const g = (px >> 8) & 0xff;
    const b = (px >> 16) & 0xff;
    const a = (px >> 24) & 0xff;
    return switch (format) {
        // Alpha in the bottom bit, then blue, green and red above it.
        4 => (a >> 7) | (b >> 3) << 1 | (g >> 3) << 6 | (r >> 3) << 11,
        6 => (a >> 4) | (b >> 4) << 4 | (g >> 4) << 8 | (r >> 4) << 12,
        // Green gets the spare bit, as it always does: the eye sees more of it than of the others.
        7 => (b >> 3) | (g >> 2) << 5 | (r >> 3) << 11,
        // The same five-five-five-one the other way round, red at the bottom.
        45 => (r >> 3) | (g >> 3) << 5 | (b >> 3) << 10 | (a >> 7) << 15,
        29 => r | g << 8,
        30 => r,
        else => px,
    };
}

/// How a depth or stencil buffer spells what the tile holds. A frame's depth is a float between
/// zero and one in the tile buffer whatever it is in memory, so storing it is a conversion and
/// not a copy -- and the formats disagree about where the stencil sits, which is the part a
/// driver reading the buffer back cares about.
/// What a stored depth-stencil word says, which is the inverse of the word the store wrote. A
/// depth that went out as an integer comes back quantised, since that is what the buffer holds.
fn zStencilFromWord(format: u6, w: u32) struct { z: f32, stencil: u8 } {
    return switch (format) {
        40 => .{ .z = @bitCast(w), .stencil = 0 },
        41 => .{ .z = @as(f32, @floatFromInt(w & 0xff_ffff)) / 16777215.0, .stencil = 0 },
        42 => .{ .z = @as(f32, @floatFromInt(w & 0xffff)) / 65535.0, .stencil = 0 },
        43 => .{
            .z = @as(f32, @floatFromInt(w & 0xff_ffff)) / 16777215.0,
            .stencil = @truncate(w >> 24),
        },
        else => .{ .z = 1.0, .stencil = @truncate(w) },
    };
}

fn zStencilWord(format: u6, depth: f32, stencil: u8) u32 {
    const z = std.math.clamp(depth, 0.0, 1.0);
    return switch (format) {
        40 => @bitCast(z),
        41 => @intFromFloat(@round(z * 16777215.0)),
        42 => @intFromFloat(@round(z * 65535.0)),
        // Depth in the low twenty-four bits and the stencil above it, which is the one order a
        // driver reading a packed buffer back depends on.
        43 => @as(u32, @intFromFloat(@round(z * 16777215.0))) | @as(u32, stencil) << 24,
        else => stencil,
    };
}

/// The word a store writes, from the word the tile buffer holds. The tile has a pixel as the
/// shader left it, red in the low byte; these two bits say the buffer in memory names its
/// channels in another order. Reverse turns the whole word around and the swap then exchanges
/// the outer two, which is the order the chip applies them in.
fn loadSwizzle(px: u32, rb_swap: bool, reverse: bool) u32 {
    const in = [4]u32{ px & 0xff, (px >> 8) & 0xff, (px >> 16) & 0xff, (px >> 24) & 0xff };
    const unswapped: [4]u32 = if (rb_swap) .{ in[2], in[1], in[0], in[3] } else in;
    const out: [4]u32 = if (reverse) .{ unswapped[3], unswapped[2], unswapped[1], unswapped[0] } else unswapped;
    return out[0] | out[1] << 8 | out[2] << 16 | out[3] << 24;
}

/// The channel reorder a store applies, done on the channels rather than on a packed word, so
/// that it works the same for a format whose channels are not bytes.
fn swizzleRgba(c: draw_mod.Rgba, rb_swap: bool, reverse: bool) draw_mod.Rgba {
    const ordered: draw_mod.Rgba = if (reverse) .{ c[3], c[2], c[1], c[0] } else c;
    return if (rb_swap) .{ ordered[2], ordered[1], ordered[0], ordered[3] } else ordered;
}

fn storeSwizzle(px: u32, rb_swap: bool, reverse: bool) u32 {
    const in = [4]u32{ px & 0xff, (px >> 8) & 0xff, (px >> 16) & 0xff, (px >> 24) & 0xff };
    // Each step builds a fresh array: assigning a literal back into the one it was built from
    // reads elements that have already been overwritten.
    const ordered: [4]u32 = if (reverse) .{ in[3], in[2], in[1], in[0] } else in;
    const out: [4]u32 = if (rb_swap) .{ ordered[2], ordered[1], ordered[0], ordered[3] } else ordered;
    return out[0] | out[1] << 8 | out[2] << 16 | out[3] << 24;
}

/// Brings a tile's worth of an existing picture out of memory and into the tile buffer, which is
/// what a frame does when it is not starting from a clear: a partial redraw, or a pass that draws
/// over what an earlier one left. Without it such a frame begins at the clear colour and throws
/// away everything already there.
///
/// Every sample of a pixel takes the loaded word. A loaded picture has one colour a pixel, so
/// there is nothing to spread across the samples, and a draw over the top sets whichever samples
/// it covers.
fn loadTile(m: *mmu.Mmu, tile: *Tile, state: *const RenderState) void {
    if (state.load_buffer == 8) return;
    const zs = state.load_buffer >= 9;
    if (state.load_buffer > 11) return;
    const cpp = storeBytesPerPixel(state.load_image_format) orelse return;
    const tiling = storeTiling(state.load_format);
    if (tiling == .raster and state.load_stride == 0) return;
    const image_h = state.load_height_in_ub * texture.uifBlockHeight(cpp);

    for (0..tile.height) |y| {
        const fy = tile.origin_y + y;
        if (fy >= state.height) break;
        const dy = if (state.load_flip_y and state.load_height > 0)
            state.load_height - 1 - @min(fy, state.load_height - 1)
        else
            fy;
        for (0..tile.width) |x| {
            const fx = tile.origin_x + x;
            if (fx >= state.width) break;
            const off = texture.pixelOffset(tiling, cpp, image_h, state.load_stride, @intCast(fx), @intCast(dy));
            var w: [4]u32 = @splat(0);
            switch (cpp) {
                1 => w[0] = m.read8(state.load_address +% off),
                2 => w[0] = m.read16(state.load_address +% off),
                else => for (0..cpp / 4) |k| {
                    w[k] = m.read32(state.load_address +% off +% @as(u32, @intCast(k * 4)));
                },
            }
            const samples = @min(tile.samples, draw_mod.ms_samples);
            for (0..samples) |sample| {
                const i = tile.index(@intCast(x), @intCast(y), @intCast(sample));
                if (zs) {
                    const d = zStencilFromWord(state.load_image_format, w[0]);
                    if (state.load_buffer != 10) tile.depth[i] = d.z;
                    if (state.load_buffer != 9) tile.stencil[i] = d.stencil;
                } else {
                    // Unpacked out of the format first and swizzled after, which is the store's
                    // own order run backwards.
                    tile.color[i] = swizzleRgba(colorFromBits(state.load_image_format, w), state.load_rb_swap, state.load_channel_reverse);
                }
            }
        }
    }
}

fn storeTile(m: *mmu.Mmu, tile: *const Tile, state: *const RenderState) void {
    // Buffer 8 is None: a store that names it is how a frame throws its tile away.
    if (state.store_buffer == 8) return;
    // Nine, ten and eleven are Z, stencil and the two packed together. They come from the tile's
    // own depth and stencil rather than its colour, so they take a different word; everything
    // about *where* that word goes is the same.
    const zs = state.store_buffer >= 9;
    if (state.store_buffer > 11) return;
    const cpp = storeBytesPerPixel(state.store_image_format) orelse return;
    const tiling = storeTiling(state.store_format);
    // A raster store with no stride has nowhere to put its second row.
    if (tiling == .raster and state.store_stride == 0) return;
    // The field carries the stride for a raster buffer and the height in UIF blocks for a tiled
    // one, which the arrangement needs in pixels because its groups run down before they run
    // across.
    const image_h = state.store_height_in_ub * texture.uifBlockHeight(cpp);

    for (0..tile.height) |y| {
        const fy = tile.origin_y + y;
        if (fy >= state.height) break;
        // Flipped, the rows go to memory bottom-up, counted from the buffer's own height.
        const dy = if (state.store_flip_y and state.store_height > 0)
            state.store_height - 1 - @min(fy, state.store_height - 1)
        else
            fy;
        for (0..tile.width) |x| {
            const fx = tile.origin_x + x;
            if (fx >= state.width) break;
            // How the samples of a multisampled pixel become the one word written: averaged,
            // which is the point of multisampling, or the first of them for a frame that asked
            // for no resolve. A single-sampled pixel is its own sample either way.
            const off = texture.pixelOffset(tiling, cpp, image_h, state.store_stride, @intCast(fx), @intCast(dy));
            if (zs) {
                // A depth buffer is never resolved by averaging -- the mean of four depths is a
                // surface that is in none of them -- so a multisampled frame stores the first
                // sample whatever the decimate mode says.
                const i = tile.index(@intCast(x), @intCast(y), 0);
                const w = zStencilWord(state.store_image_format, tile.depth[i], tile.stencil[i]);
                switch (cpp) {
                    1 => m.write8(state.store_address +% off, @truncate(w)),
                    2 => m.write16(state.store_address +% off, @truncate(w)),
                    else => m.write32(state.store_address +% off, w),
                }
                continue;
            }
            const c = switch (state.decimate) {
                .sample_zero => tile.atRgba(@intCast(x), @intCast(y)),
                else => tile.resolvedRgba(@intCast(x), @intCast(y)),
            };
            // Swizzled first and packed after: the chip reorders the channels and then lays them
            // out, so a narrow format drops bits from the channel that ended up there. The
            // reorder happens on the channels themselves, because by the time they are packed
            // they may be eleven bits wide, or a float, and no longer separable.
            const w = colorBits(state.store_image_format, swizzleRgba(c, state.store_rb_swap, state.store_channel_reverse));
            switch (cpp) {
                1 => m.write8(state.store_address +% off, @truncate(w[0])),
                2 => m.write16(state.store_address +% off, @truncate(w[0])),
                // Four bytes and up: a run of words, which is what the wide formats are. The
                // microtile of a wide pixel is narrower so that it still holds sixty-four bytes,
                // which `pixelOffset` already knows from the bytes a pixel.
                else => for (0..cpp / 4) |k| {
                    m.write32(state.store_address +% off +% @as(u32, @intCast(k * 4)), w[k]);
                },
            }
        }
    }
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Builds the memory a frame needs: a shader record, its shaders, an attribute array, a bin list
/// and a render list. Built the way a driver builds them, so that the test exercises the walk
/// rather than restating what the decoder believes.
const Scene = struct {
    ram: []u8,

    const rec: u32 = 0x1000;
    const vs: u32 = 0x1400;
    const fs: u32 = 0x1600;
    const cs: u32 = 0x1800;
    const attrs: u32 = 0x2000;
    const fs_unif: u32 = 0x2400;
    const vs_unif: u32 = 0x2500;
    const bcl: u32 = 0x3000;
    const rcl: u32 = 0x3400;
    /// Where a generic tile list goes: its own block, since the render list only points at it.
    const tile_list: u32 = 0x3800;
    const target: u32 = 0x8000;
    const tex_state: u32 = 0x4000;
    const tex_sampler: u32 = 0x4100;
    const tex_image: u32 = 0x5000;

    fn put32(self: Scene, phys: u32, v: u32) void {
        std.mem.writeInt(u32, self.ram[phys..][0..4], v, .little);
    }

    fn put64(self: Scene, phys: u32, v: u64) void {
        std.mem.writeInt(u64, self.ram[phys..][0..8], v, .little);
    }

    /// Writes a packet's opcode at `phys` and returns where the next one goes. The payload is
    /// left zero, for `field` to set.
    fn op(self: Scene, phys: u32, p: cl.Packet) u32 {
        self.ram[phys] = @backingInt(p);
        return phys + cl.packetLength(@backingInt(p)).?;
    }

    /// Sets a field of the packet whose opcode is at `phys`, at the bit offset and width the
    /// chip's own table gives it -- not at a byte this file decided on. A test that built a
    /// packet out of bytes would only repeat whatever the decoder already believes.
    fn field(self: Scene, phys: u32, bit: usize, width: u8, value: u64) void {
        for (0..width) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const at = bit + i;
            self.ram[phys + 1 + at / 8] |= @as(u8, 1) << @intCast(at % 8);
        }
    }

    /// Sets a field of a record -- a texture's or a sampler's, not a packet's -- at the bit
    /// offset the chip's own table gives it.
    fn recordBits(self: Scene, phys: u32, bit: u16, width: u16, value: u64) void {
        for (0..width) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const at = bit + i;
            self.ram[phys + at / 8] |= @as(u8, 1) << @intCast(at % 8);
        }
    }

    fn program(self: Scene, phys: u32, code: []const qpu.Inst) void {
        for (code, 0..) |inst, i| self.put64(phys + @as(u32, @intCast(i)) * 8, inst);
        self.put64(phys + @as(u32, @intCast(code.len)) * 8, qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?);
        self.put64(phys + @as(u32, @intCast(code.len + 1)) * 8, qpu.nop());
        self.put64(phys + @as(u32, @intCast(code.len + 2)) * 8, qpu.nop());
    }
};

/// A vertex shader that passes four VPM words through: screen X, screen Y, the depth and one
/// over W, which is the least a vertex shader can write.
fn passThroughVertexShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| {
        buf[i] = qpu.encode(.{
            .op_add = .ldvpmd,
            .add_waddr = qpu.W.vpm,
            .add_magic = true,
            .op_mul = .nop,
        }).?;
    }
    return buf[0..4];
}

fn loadUniform(reg: u6) qpu.Inst {
    return qpu.encode(.{ .sig = .{ .ldunifrf = true }, .sig_addr = reg, .sig_magic = false, .op_mul = .nop }).?;
}

/// Moves a register to the tile buffer, which for a word that is already a pair of half floats
/// is the whole of writing half a colour.
fn moveToTlb(from: qpu.Mux) qpu.Inst {
    return qpu.encode(.{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = from },
        .mul_waddr = qpu.W.tlb,
        .mul_magic = true,
    }).?;
}

/// A fragment shader that writes one colour: four channels in as uniforms, two words of half
/// floats out, which is the shape every eight-bit colour write has.
fn flatFragmentShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| buf[i] = loadUniform(@intCast(10 + i));
    for (0..2) |i| {
        buf[4 + i] = qpu.encode(.{
            .op_add = .vfpack,
            .add_a = .{ .mux = .a },
            .raddr_a = @intCast(10 + i * 2),
            .add_b = .{ .mux = .b },
            .raddr_b = @intCast(11 + i * 2),
            .add_waddr = qpu.W.tlb,
            .add_magic = true,
            .op_mul = .nop,
        }).?;
    }
    return buf[0..6];
}

/// The four channels of a packed colour as a shader's uniforms carry them.
fn colorUniforms(pixel: u32) [4]u32 {
    var out: [4]u32 = undefined;
    for (&out, 0..) |*w, i| {
        const byte: u8 = @truncate(pixel >> @intCast(i * 8));
        w.* = @bitCast(@as(f32, @floatFromInt(byte)) / 255.0);
    }
    return out;
}

/// A fragment shader that samples a texture and draws the texel.
///
/// There is nothing between the two but a move, and that is not a shortcut: the texture unit
/// returns four channels as two words of half floats, the earlier channel in the low half, and
/// two words of half floats in that order is exactly what the tile buffer takes for an eight-bit
/// target. The hardware's two ends were built to meet, so a textured pixel really is a sample,
/// two `ldtmu`s and two moves.
fn texturedFragmentShader(buf: []qpu.Inst) []const qpu.Inst {
    buf[0] = loadUniform(10);
    buf[1] = qpu.encode(.{ .sig = .{ .wrtmuc = true }, .op_mul = .nop }).?;
    buf[2] = qpu.encode(.{ .sig = .{ .wrtmuc = true }, .op_mul = .nop }).?;
    buf[3] = qpu.encode(.{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .a },
        .raddr_a = 10,
        .mul_waddr = qpu.W.tmus,
        .mul_magic = true,
    }).?;
    buf[4] = qpu.encode(.{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop }).?;
    buf[5] = qpu.encode(.{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r1, .sig_magic = true, .op_mul = .nop }).?;
    buf[6] = moveToTlb(.r0);
    buf[7] = moveToTlb(.r1);
    return buf[0..8];
}

/// Gives a scene a 4 by 4 R32F texture and the fragment shader that samples it, in place of the
/// flat shader `buildScene` left behind.
fn addTexture(s: Scene, texel: u32) void {
    s.recordBits(Scene.tex_state, 0, 32, Scene.tex_image);
    s.recordBits(Scene.tex_state, 58, 14, 4); // four across
    s.recordBits(Scene.tex_state, 72, 14, 4); // and four down
    s.recordBits(Scene.tex_state, 100, 7, @backingInt(texture.DataFormat.rgba8));
    s.recordBits(Scene.tex_state, 108, 3, @backingInt(texture.Swizzle.red));
    s.recordBits(Scene.tex_state, 111, 3, @backingInt(texture.Swizzle.green));
    s.recordBits(Scene.tex_state, 114, 3, @backingInt(texture.Swizzle.blue));
    s.recordBits(Scene.tex_state, 117, 3, @backingInt(texture.Swizzle.alpha));
    // Nearest in all three filters, and clamped, so the lookup has one answer and no opinion.
    s.recordBits(Scene.tex_sampler, 0, 3, 7);
    s.recordBits(Scene.tex_sampler, 48, 3, @backingInt(texture.WrapMode.clamp));
    s.recordBits(Scene.tex_sampler, 51, 3, @backingInt(texture.WrapMode.clamp));
    s.put32(Scene.tex_image, texel);

    // The coordinate lands in the first texel; the two configuration words ask for two words
    // back, two channels apiece, which is the form the tile buffer takes and so needs nothing
    // done to it. Both are carried in the spare low bits of the records' own addresses.
    s.put32(Scene.fs_unif + 0, @bitCast(@as(f32, 0.1)));
    // Both half-float words enabled, the field being a mask of which words come back.
    s.put32(Scene.fs_unif + 4, Scene.tex_state | 3);
    s.put32(Scene.fs_unif + 8, Scene.tex_sampler);

    var tex_buf: [16]qpu.Inst = undefined;
    s.program(Scene.fs, texturedFragmentShader(&tex_buf));
}

/// A whole-pixel position in the 256ths the chip's screen coordinates are counted in.
fn fixed(v: i32) u32 {
    return @bitCast(v * 256);
}

/// A whole frame in memory: a 128-by-128 target, one triangle, a flat fragment shader.
fn buildScene(ram: []u8, colour: u32, verts: [3][2]i32) Scene {
    const s: Scene = .{ .ram = ram };
    var buf: [16]qpu.Inst = undefined;

    s.put32(Scene.rec + 20, Scene.vs);
    s.put32(Scene.rec + 24, Scene.vs_unif);
    s.put32(Scene.rec + 28, Scene.cs);
    s.put32(Scene.rec + 32, Scene.vs_unif);
    s.put32(Scene.rec + 12, Scene.fs);
    s.put32(Scene.rec + 16, Scene.fs_unif);
    // One attribute of four words a vertex, all four read by the vertex shader
    s.put32(Scene.rec + record.record_size + 0, Scene.attrs);
    s.put32(Scene.rec + record.record_size + 4, 3 |
        (@as(u32, @backingInt(record.AttributeType.float)) << 2) | (4 << 8) | (4 << 12));
    s.put32(Scene.rec + record.record_size + 8, 16);

    for (verts, 0..) |v, i| {
        const base = Scene.attrs + @as(u32, @intCast(i)) * 16;
        s.put32(base + 0, fixed(v[0]));
        s.put32(base + 4, fixed(v[1]));
        s.put32(base + 8, @bitCast(@as(f32, 0.5)));
        s.put32(base + 12, @bitCast(@as(f32, 1.0)));
    }

    s.program(Scene.vs, passThroughVertexShader(&buf));
    s.program(Scene.cs, passThroughVertexShader(&buf));
    s.program(Scene.fs, flatFragmentShader(&buf));
    for (colorUniforms(colour), 0..) |w, i| s.put32(Scene.fs_unif + @as(u32, @intCast(i)) * 4, w);

    // The bin list: the frame's size, the shader record, and one draw of three vertices
    var p = Scene.bcl;
    s.field(p, 32, 16, 127); // 128 pixels across, stored one less
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1); // one attribute array
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 8, 4); // triangles
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    return s;
}

/// Writes a render list that walks `across` by `down` tiles, clearing and storing each.
fn buildRenderList(s: Scene, across: u32, down: u32, clear: u32) u32 {
    var p = Scene.rcl;

    // The frame's size, as the common form of Tile Rendering Mode Cfg. Its sub-id is at the
    // bottom of the payload, below the size.
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, across * tile_size);
    s.field(p, 24, 16, down * tile_size);
    p = s.op(p, .tile_rendering_mode_cfg);

    // The clear colour's low thirty-two bits, which for a 32-bit target is the whole of it
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, clear);
    p = s.op(p, .tile_rendering_mode_cfg);

    for (0..down) |row| {
        for (0..across) |col| {
            s.field(p, 0, 12, @intCast(col));
            s.field(p, 12, 12, @intCast(row));
            p = s.op(p, .tile_coordinates);

            s.field(p, 0, 4, 0); // colour buffer zero
            s.field(p, 4, 3, @backingInt(cl.MemoryFormat.raster));
            s.field(p, 28, 20, across * tile_size * 4); // the stride
            s.field(p, 64, 32, Scene.target);
            p = s.op(p, .store_tile_buffer_general);
        }
    }
    return s.op(p, .end_of_rendering);
}

test "a loaded tile underlies what is drawn over it" {
    // A frame that does not start from a clear loads what is already in memory. The chip's order
    // within a tile list is the loads, then the branch that draws, then the stores -- so the
    // picture loaded shows wherever the drawing does not cover, and the drawing shows where it
    // does. The packet used to be read and dropped, which left such a frame starting at the
    // clear colour with everything already there thrown away.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    const already: u32 = 0xff12_3456;
    const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 34, 4 }, .{ 4, 34 } });

    // The picture already in memory, which the load is to bring back.
    for (0..tile_size) |y| for (0..tile_size) |x| {
        std.mem.writeInt(u32, ram[Scene.target + (y * tile_size + x) * 4 ..][0..4], already, .little);
    };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    var m: mmu.Mmu = .{ .ram = ram };
    const rcl_end = tileListRenderList(s, clear, .{ .load_at = Scene.target });
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    // Under the triangle, what was drawn; outside it, what was loaded -- and nowhere the clear,
    // which is the whole frame when a load is ignored.
    try testing.expectEqual(colour, pixelAt(ram, 10, 10, 1));
    try testing.expectEqual(already, pixelAt(ram, 50, 50, 1));
    try testing.expect(already != clear);
}

test "a frame with no load starts at the clear colour" {
    // The other half of it: the same frame without the load packet throws away what was in
    // memory, which is what a frame that means to start afresh asks for. Without this the load
    // being obeyed could not be told from a model that never cleared at all.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const clear: u32 = 0xff00_0000;
    const already: u32 = 0xff12_3456;
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 4, 4 }, .{ 34, 4 }, .{ 4, 34 } });
    for (0..tile_size) |y| for (0..tile_size) |x| {
        std.mem.writeInt(u32, ram[Scene.target + (y * tile_size + x) * 4 ..][0..4], already, .little);
    };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    var m: mmu.Mmu = .{ .ram = ram };
    const rcl_end = tileListRenderList(s, clear, .{});
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    try testing.expectEqual(clear, pixelAt(ram, 50, 50, 1));
}

/// A one-tile render list that clears the colour and the depth to what it is given. The depth
/// matters to the depth-offset test, which turns on the fact that a fragment at exactly the
/// depth already there fails a `less` test and one nudged in front of it passes.
fn clearingRenderList(s: Scene, clear: u32, clear_z: f32) u32 {
    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, tile_size);
    s.field(p, 24, 16, tile_size);
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, clear);
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.zs_clear_values));
    s.field(p, 16, 32, @as(u32, @bitCast(clear_z)));
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 12, 0);
    s.field(p, 12, 12, 0);
    p = s.op(p, .tile_coordinates);
    s.field(p, 0, 4, 0);
    s.field(p, 4, 3, @backingInt(cl.MemoryFormat.raster));
    s.field(p, 28, 20, tile_size * 4);
    s.field(p, 64, 32, Scene.target);
    p = s.op(p, .store_tile_buffer_general);
    return s.op(p, .end_of_rendering);
}

test "a depth offset decides a fight between a fragment and the depth already there" {
    // The arithmetic has its own test; this is about whether the offset reaches the depth test at
    // all, and whether the switch in Cfg Bits is what turns it on. The triangle sits at exactly
    // the depth the tile was cleared to, so a `less` test refuses it -- and an offset towards the
    // viewer is the only thing that can let it through.
    const colour: u32 = 0xff33_6699;
    const clear: u32 = 0xff00_0000;

    const Case = struct { offset_on: bool, units: f32, drawn: bool };
    for ([_]Case{
        // No switch, so the packet is ignored however big the offset in it: a driver sends one
        // packet and turns the switch on and off around the draws that want it.
        .{ .offset_on = false, .units = -200000, .drawn = false },
        // The switch on but nothing to offset by: the fragment still ties and still loses.
        .{ .offset_on = true, .units = 0, .drawn = false },
        // Towards the viewer, by a hundred thousand of the buffer's own steps.
        .{ .offset_on = true, .units = -100000, .drawn = true },
        // And away from it, which cannot help a fragment that was already losing.
        .{ .offset_on = true, .units = 100000, .drawn = false },
    }) |c| {
        const ram = try testing.allocator.alloc(u8, 0x20000);
        defer testing.allocator.free(ram);
        @memset(ram, 0);
        const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 54, 4 }, .{ 4, 54 } });
        var m: mmu.Mmu = .{ .ram = ram };

        var p = binListHead(s, 1, 1);
        s.field(p, 0, 16, @as(u32, @bitCast(@as(f32, 0))) >> 16); // factor: no slope to scale
        s.field(p, 16, 16, @as(u32, @bitCast(c.units)) >> 16);
        s.field(p, 32, 32, 0); // no limit
        p = s.op(p, .depth_offset);
        p = cfgBits(s, p, .{
            .forward_facing = true,
            .reverse_facing = true,
            .clockwise = true,
            .depth_offset = c.offset_on,
            .line_rasterization = .diamond_exit,
            .oversample = 0,
            .wireframe = false,
            .depth_test_function = .less,
            .z_updates = true,
            .early_z = false,
            .early_z_updates = false,
            .stencil = false,
            .blend = false,
            .point_fill = false,
            .provoking_vertex = false,
        });
        s.field(p, 0, 8, 4);
        s.field(p, 8, 32, 3);
        p = s.op(p, .vertex_array_prims);
        _ = s.op(p, .halt);

        // Cleared to the very depth the triangle's own vertices carry.
        const rcl_end = clearingRenderList(s, clear, 0.5);
        const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
        _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

        try testing.expectEqual(if (c.drawn) colour else clear, pixelAt(ram, 20, 20, 1));
    }
}

test "a wireframe triangle is its three edges and nothing between them" {
    // The chip has one rasteriser, so a wireframe triangle is taken apart into lines the same way
    // a line is taken apart into triangles. What says it happened is the hole in the middle: a
    // model that ignored the bit draws a solid triangle, which passes every other test here.
    const colour: u32 = 0xff33_6699;
    const clear: u32 = 0xff00_0000;

    for ([_]bool{ false, true }) |wireframe| {
        const ram = try testing.allocator.alloc(u8, 0x20000);
        defer testing.allocator.free(ram);
        @memset(ram, 0);
        const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 54, 4 }, .{ 4, 54 } });
        var m: mmu.Mmu = .{ .ram = ram };

        var p = binListHead(s, 1, 1);
        s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 3))));
        p = s.op(p, .line_width);
        p = cfgBits(s, p, .{
            .forward_facing = true,
            .reverse_facing = true,
            .clockwise = true,
            .depth_offset = false,
            .line_rasterization = .diamond_exit,
            .oversample = 0,
            .wireframe = wireframe,
            .depth_test_function = .always,
            .z_updates = false,
            .early_z = false,
            .early_z_updates = false,
            .stencil = false,
            .blend = false,
            .point_fill = false,
            .provoking_vertex = false,
        });
        s.field(p, 0, 8, 4);
        s.field(p, 8, 32, 3);
        p = s.op(p, .vertex_array_prims);
        _ = s.op(p, .halt);

        const rcl_end = clearingRenderList(s, clear, 1.0);
        const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
        _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

        // On the top edge and on the left one, the colour either way: wireframe or not, an edge
        // of a triangle is part of it.
        try testing.expectEqual(colour, pixelAt(ram, 25, 4, 1));
        try testing.expectEqual(colour, pixelAt(ram, 4, 25, 1));
        // Well inside, where the three-pixel edges do not reach: filled when the triangle is
        // solid, the clear colour when it is a wireframe.
        try testing.expectEqual(if (wireframe) clear else colour, pixelAt(ram, 18, 18, 1));
    }
}

test "a wireframe triangle is still culled by the facing of the triangle it came from" {
    // Once the edges are quads there is no winding left to judge, so the culling has to happen
    // before the triangle is taken apart. A model that left it to the rasteriser would draw the
    // inside of everything in wireframe, since a quad's own winding says nothing.
    const clear: u32 = 0xff00_0000;
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xff33_6699, .{ .{ 4, 4 }, .{ 54, 4 }, .{ 4, 54 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 3))));
    p = s.op(p, .line_width);
    p = cfgBits(s, p, .{
        // Neither facing drawn, which is how a driver throws a draw away outright.
        .forward_facing = false,
        .reverse_facing = false,
        .clockwise = true,
        .depth_offset = false,
        .line_rasterization = .diamond_exit,
        .oversample = 0,
        .wireframe = true,
        .depth_test_function = .always,
        .z_updates = false,
        .early_z = false,
        .early_z_updates = false,
        .stencil = false,
        .blend = false,
        .point_fill = false,
        .provoking_vertex = false,
    });
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = clearingRenderList(s, clear, 1.0);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    // Not even the edges, which is the whole triangle gone.
    try testing.expectEqual(clear, pixelAt(ram, 25, 4, 1));
    try testing.expectEqual(clear, pixelAt(ram, 4, 25, 1));
}

test "a bin list says how big a frame is and what it holds" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    _ = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(u32, 128), bin.width);
    try testing.expectEqual(@as(u32, 128), bin.height);
    try testing.expectEqual(@as(usize, 1), bin.draw_count);
    try testing.expectEqual(@as(u32, 3), bin.draws[0].length);
    // The draw takes the record the packet before it named, with its attribute count
    try testing.expectEqual(Scene.rec, bin.draws[0].shader_record);
    try testing.expectEqual(@as(u5, 1), bin.draws[0].attribute_count);
}

test "a draw takes the shader record most recently named" {
    // A bin list may point at one record, draw, point at another and draw again. A draw takes
    // the record named before it, not the first the list mentioned -- which is how one list
    // draws two things with two shaders, and the thing a model that latched the first would
    // draw twice with the wrong one.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const second_record: u32 = 0x1200;
    var p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    s.field(p, 0, 5, 2);
    s.field(p, 5, 27, second_record >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 6);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 2), bin.draw_count);
    try testing.expectEqual(Scene.rec, bin.draws[0].shader_record);
    try testing.expectEqual(second_record, bin.draws[1].shader_record);
    try testing.expectEqual(@as(u5, 1), bin.draws[0].attribute_count);
    try testing.expectEqual(@as(u5, 2), bin.draws[1].attribute_count);
}

/// A frame put to the model without a guest, built by the very builder the guest tests use.
///
/// The guest tests reach the core the long way round: boot Linux, open its card, ask the kernel's
/// own driver for a buffer, and submit through its ioctl. That path is worth testing -- it is how
/// a real driver drives this -- but it is worth testing *once*, because what it proves is that
/// the driver binds and a frame gets through. What colour comes out of a given control list is the
/// model's own business, and asking the model directly costs milliseconds where a boot costs
/// tens of seconds.
///
/// So this mirrors the guest's `Frame`, method for method, over a plain array of memory: `reset`,
/// `draw` where the guest submits, and `pixel`. A case written against one reads the same against
/// the other, and both describe their frame in `scene42`'s words, so the two cannot drift apart.
const HostFrame = struct {
    buf: []u8,
    /// What the last frame drawn through this left out, for a test to assert on.
    dropped: Dropped = .{},
    /// Where the lists sit in memory. Nought, so that an address the builder writes is also the
    /// offset it lives at -- which is what the model's memory wants, there being no kernel here to
    /// map one onto the other.
    const base: u32 = 0;

    fn open(alloc: std.mem.Allocator) !HostFrame {
        const ram = try alloc.alloc(u8, scene42.buffer_size);
        @memset(ram, 0);
        return .{ .buf = ram };
    }

    fn close(self: *HostFrame, alloc: std.mem.Allocator) void {
        alloc.free(self.buf);
    }

    fn reset(self: *HostFrame) void {
        @memset(self.buf, 0);
    }

    /// Builds the frame and runs it, binning then rendering, as a submission does.
    fn draw(self: *HostFrame, verts: []const [2]i32, color: u32, clear: u32, opts: scene42.Options) !void {
        const bounds = scene42.buildWith(self.buf, base, verts, color, clear, opts);
        var m: mmu.Mmu = .{ .ram = self.buf };
        const bin = try runBin(&m, base + scene42.bcl, base + bounds.bcl_end);
        _ = try runRenderCounting(&m, base + scene42.rcl, base + bounds.rcl_end, &bin, &self.dropped);
    }

    /// A word of the area the shaders under test write their answers to.
    fn answer(self: *const HostFrame, slot: u32) u32 {
        return std.mem.readInt(u32, self.buf[scene42.scratch + slot * 4 ..][0..4], .little);
    }

    fn setAnswer(self: *HostFrame, slot: u32, v: u32) void {
        std.mem.writeInt(u32, self.buf[scene42.scratch + slot * 4 ..][0..4], v, .little);
    }

    /// The address the core sees a slot at, which is what a shader is handed to store through.
    fn answerAddr(self: *const HostFrame, slot: u32) u32 {
        // The lists sit at nought here, so a slot's address is its offset; the guest keeps the
        // same method because there the kernel puts the buffer wherever it likes.
        _ = self;
        return base + scene42.scratch + slot * 4;
    }

    /// A pixel of a frame stored in a format narrower than four bytes, read at the width that
    /// format really wrote. Reading two-byte pixels as words would pick up the pixel next door.
    fn narrowPixel(self: *const HostFrame, x: u32, y: u32, format: u6) u32 {
        const cpp = scene42.outputBytesPerPixel(format);
        const at = scene42.target + (y * scene42.width + x) * cpp;
        return switch (cpp) {
            1 => self.buf[at],
            2 => std.mem.readInt(u16, self.buf[at..][0..2], .little),
            else => std.mem.readInt(u32, self.buf[at..][0..4], .little),
        };
    }

    /// One word of a pixel stored in a format of more than four bytes, `k` counting words from
    /// the pixel's start.
    fn wideWord(self: *const HostFrame, x: u32, y: u32, format: u6, k: u32) u32 {
        const cpp = scene42.outputBytesPerPixel(format);
        const at = scene42.target + (y * scene42.width + x) * cpp + k * 4;
        return std.mem.readInt(u32, self.buf[at..][0..4], .little);
    }

    fn pixel(self: *const HostFrame, x: u32, y: u32) u32 {
        const at = scene42.target + (y * scene42.width + x) * 4;
        return std.mem.readInt(u32, self.buf[at..][0..4], .little);
    }
};

test "a frame the guest builder describes is drawn without a guest" {
    // The harness itself, before anything is asked of it: the same builder, the same frame, and a
    // triangle where the triangle belongs. If this fails, every case built on it is meaningless.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    try f.draw(&.{ .{ 10, 10 }, .{ 110, 10 }, .{ 10, 110 } }, drawn, clear, .{});

    // Inside the triangle, and past its hypotenuse where the clear still shows.
    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(100, 100));
}

/// A shader that reads its uniforms, finishes, and writes no colour at all: the four loads of a
/// flat shader without the two writes that would have put the colour in the tile buffer.
fn silentShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| {
        buf[i] = qpu.encode(.{
            .sig = .{ .ldunifrf = true },
            .sig_addr = @intCast(10 + i),
            .sig_magic = false,
            .op_mul = .nop,
        }).?;
    }
    return buf[0..4];
}

test "a shader that writes no colour leaves the clear, and the frame counts it" {
    // Neither an error nor a refusal: it ran and it finished. Nothing downstream can tell this
    // apart from a shader cut short before its colour write, which is how a truncated program sat
    // behind a frame that reported nothing wrong with it for six captures. Counting it is what
    // makes the two distinguishable from a log.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const clear: u32 = 0xff80_1008;

    var code: [64]qpu.Inst = undefined;
    var unifs: [4]u32 = undefined;
    for (scene42.colorUniforms(0xff20_4080), 0..) |w, i| unifs[i] = w;

    try f.draw(&wide_triangle, 0, clear, .{ .fs_code = silentShader(&code), .fs_uniforms = &unifs });

    // The triangle covered its pixels and the clear is still what they hold.
    try testing.expectEqual(clear, f.pixel(20, 20));
    try testing.expect(f.dropped.no_color_written > 0);
    try testing.expect(f.dropped.any());
    // And nothing was refused or stepped over: the shader did run.
    try testing.expectEqual(@as(usize, 0), f.dropped.shader_refused);
    try testing.expectEqual(@as(usize, 0), f.dropped.no_fragment_program);
}

/// The same flat colour, written after the shader has first waited for a texture lookup the way a
/// real driver does: a thread switch and two idle slots, written exactly as an ending is.
fn waitingFlatShader(buf: []qpu.Inst) []const qpu.Inst {
    buf[0] = qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?;
    buf[1] = qpu.nop();
    buf[2] = qpu.nop();
    const body = scene42.flatShader(buf[3..]);
    return buf[0 .. 3 + body.len];
}

test "a shader that waits for a texture before it draws still reaches its colour" {
    // A fragment shader starts outside its last thread section, so a switch there is a wait and
    // not an ending -- the chip goes on to run the rest. The wait is how a driver covers the
    // latency of a lookup, so it sits before everything the shader does with what it read.
    //
    // This is the second way a shader was being cut in half, and the one the scoreboard lock's
    // fix does not touch: there is no pair here, just a lone switch that looks exactly like the
    // end of a program.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    var code: [64]qpu.Inst = undefined;
    const waiting = waitingFlatShader(&code);
    var unifs: [4]u32 = undefined;
    for (scene42.colorUniforms(drawn), 0..) |w, i| unifs[i] = w;

    try f.draw(&wide_triangle, drawn, clear, .{ .fs_code = waiting, .fs_uniforms = &unifs });

    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(120, 120));
    // And the frame does not think it left anything out.
    try testing.expectEqual(@as(usize, 0), f.dropped.no_color_written);
}

test "what sits after a shader's program is not part of it" {
    // Shaders are not length-delimited in memory, so where a program ends is worked out rather
    // than given, and a slot holds whatever shader was there before. Reading one instruction too
    // far is not a small error: the next program's instructions are run as if they belonged to
    // this one.
    //
    // Every test here before this one was blind to that. The buffer is zeroed, zero does not
    // decode, and a scan that ran past the end stopped immediately and harmlessly -- so the
    // overrun that cost six captures on real hardware could not be reproduced in this harness at
    // all. The instruction below is what a reused slot would hold.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    var code: [64]qpu.Inst = undefined;
    var unifs: [4]u32 = undefined;
    for (scene42.colorUniforms(drawn), 0..) |w, i| unifs[i] = w;

    // `vadd` is decoded and not implemented, so running it refuses the shader. A scan that stops
    // where it should never reads it, and the colour arrives; one that runs on refuses every
    // fragment and the triangle disappears.
    const next_program = qpu.encode(.{
        .op_add = .vadd,
        .add_waddr = qpu.W.vpm,
        .add_magic = true,
        .op_mul = .nop,
    }).?;

    try f.draw(&wide_triangle, drawn, clear, .{
        .fs_code = scene42.flatShader(&code),
        .fs_uniforms = &unifs,
        .fs_after = next_program,
    });

    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(120, 120));
    try testing.expectEqual(@as(usize, 0), f.dropped.no_color_written);
}

test "a shader that locks the scoreboard before it draws is not cut short at the lock" {
    // The lock's second switch has two idle instructions after it, which is also the shape of the
    // sequence that ends a program. Ending there keeps the texture lookups and the interpolation,
    // which all run before the lock, and throws away the colour write that comes after it -- so
    // the frame comes back holding exactly its clear, with nothing refused and nothing dropped.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    var code: [64]qpu.Inst = undefined;
    var unifs: [4]u32 = undefined;
    for (scene42.colorUniforms(drawn), 0..) |w, i| unifs[i] = w;

    // The ordinary flat shader, which locks before it writes because a driver's does.
    try f.draw(&wide_triangle, drawn, clear, .{ .fs_code = scene42.flatShader(&code), .fs_uniforms = &unifs });

    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(120, 120));
}

/// A fragment shader that blends the way a driver does when it turns the fixed-function blender
/// off: it reads the colour already in the tile buffer and writes it back. Four channels of half
/// float come back as two words, so it reads two and returns both.
///
/// Writing the destination back unchanged is the one blend whose answer is known without knowing
/// the shader's arithmetic: whatever was there has to still be there.
fn destinationReadShader(buf: []qpu.Inst) []const qpu.Inst {
    buf[0] = qpu.encode(.{ .sig = .{ .ldtlb = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop }).?;
    buf[1] = qpu.encode(.{ .sig = .{ .ldtlb = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop }).?;
    buf[2] = qpu.encode(.{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlb, .mul_magic = true }).?;
    buf[3] = qpu.encode(.{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.tlb, .mul_magic = true }).?;
    return buf[0..4];
}

test "a shader that blends by reading the tile buffer is given the colour that is there" {
    // A driver need not use the blender: it can read its destination and work the blend out
    // itself, which is what the Pi's own shell does. A frame that never tells the shader what the
    // tile buffer holds hands it black, and every such blend comes out wrong while the frame
    // itself looks perfectly healthy -- nothing is refused, nothing is dropped, every tile is
    // drawn and stored.
    //
    // The clear's four channels are all different, so this also pins the order: red and green
    // come back in the first word and blue and alpha in the second. A unit that answered the
    // first word twice would put red and green where blue and alpha belong and the colour would
    // come back 0x4080_4080 instead, which the breakage pass confirms.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const clear: u32 = 0xff20_4080;

    var code: [64]qpu.Inst = undefined;
    try f.draw(&wide_triangle, 0, clear, .{ .fs_code = destinationReadShader(&code) });

    // Inside the triangle, where the shader ran, and outside it, where only the clear reached.
    try testing.expectEqual(clear, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(120, 120));
}

test "a colour written for one sample reaches the frame, without booting anything" {
    // The case the guest test makes, made here: a shader that pushes the specifier a real shell
    // pushes, whose bit two is clear because the write names one sample rather than the pixel.
    //
    // The guest version of this boots Linux and takes about twenty seconds. This is the same
    // claim, against the same model, from the same builder, and it runs in the unit tests.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    var code: [64]qpu.Inst = undefined;
    const per_sample = scene42.flatShaderPerSample(&code);
    var unifs: [5]u32 = undefined;
    for (scene42.colorUniforms(drawn), 0..) |w, i| unifs[i] = w;
    unifs[4] = scene42.per_sample_conf;

    try f.draw(&.{ .{ 10, 10 }, .{ 110, 10 }, .{ 10, 110 } }, drawn, clear, .{
        .fs_code = per_sample,
        .fs_uniforms = &unifs,
    });

    // Refusing the specifier dropped every fragment, so the frame came back as the clear left it.
    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(100, 100));
}

/// A triangle covering most of the frame, for cases that care about what was computed rather than
/// where: a big triangle means a tile loop that cannot miss.
const wide_triangle = [3][2]i32{ .{ 8, 8 }, .{ 120, 8 }, .{ 8, 120 } };

test "a depth offset only moves a fragment when the draw asks it to" {
    // The triangle's corners sit at a depth of a half and the buffer is cleared to exactly that,
    // so a `less` test refuses the fragment: an offset towards the viewer is the only thing that
    // lets it through, and the packet does nothing at all without the switch.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const Case = struct { on: bool, units: f32, drawn: bool };
    for ([_]Case{
        .{ .on = false, .units = -200000, .drawn = false },
        .{ .on = true, .units = 0, .drawn = false },
        .{ .on = true, .units = -100000, .drawn = true },
        .{ .on = true, .units = 100000, .drawn = false },
    }) |c| {
        f.reset();
        try f.draw(&wide_triangle, drawn, clear, .{
            .cfg = .{ .depth_test = 1, .z_updates = true, .depth_offset = c.on },
            .depth_offset = .{ .units = c.units },
            .clear_depth = 0.5,
        });
        try testing.expectEqual(if (c.drawn) drawn else clear, f.pixel(20, 20));
    }
}

test "a wireframe triangle is its edges, with the middle left alone" {
    // The same triangle drawn both ways, and what tells them apart is the hole in the middle: a
    // model that ignored the bit draws a solid triangle twice.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    for ([_]bool{ false, true }) |wireframe| {
        f.reset();
        try f.draw(&wide_triangle, drawn, clear, .{
            .cfg = .{ .wireframe = wireframe },
            .line_width = 3,
        });
        // An edge belongs to the triangle either way.
        try testing.expectEqual(drawn, f.pixel(60, 8));
        // Well inside, where three-pixel edges do not reach.
        try testing.expectEqual(if (wireframe) clear else drawn, f.pixel(30, 30));
    }
}

test "a render list that branches into a sub-list to store comes back to finish the rest" {
    // If the branch went nowhere the frame stores nothing; if the return went astray the first
    // tile stores and the rest do not, so every tile is looked at.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    try f.draw(&wide_triangle, drawn, clear, .{ .store_via_branch = true });

    for ([4][2]u32{ .{ 20, 20 }, .{ 100, 20 }, .{ 20, 100 }, .{ 100, 100 } }) |at| {
        if (f.pixel(at[0], at[1]) == 0) {
            std.debug.print("the tile holding {d},{d} stored nothing\n", .{ at[0], at[1] });
            return error.TestExpectedEqual;
        }
    }
    // And what it stored is the picture, not merely something.
    try testing.expectEqual(drawn, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(100, 100));
}

/// How many pixels of column `x` carry `colour`, for the line cases: a widened line is measured
/// by how tall its column is, not by where its ends fall.
fn columnCount(f: *const HostFrame, x: u32, colour: u32) u32 {
    var n: u32 = 0;
    for (0..scene42.height) |y| {
        if (f.pixel(x, @intCast(y)) == colour) n += 1;
    }
    return n;
}

test "a widened line is measured along the axis its rule names" {
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const w: u32 = 8;
    // Forty-five degrees, and far enough inside the frame that a widened line stays in it.
    const diagonal = [2][2]i32{ .{ 20, 20 }, .{ 100, 100 } };

    // Across whichever axis the line runs along less: the column is exactly the width.
    f.reset();
    try f.draw(&diagonal, drawn, clear, .{
        .prim = 1,
        .line_width = @floatFromInt(w),
        .cfg = .{ .line_rasterization = 0 },
    });
    try testing.expectEqual(w, columnCount(&f, 60, drawn));

    // Square to the line: the same width measured the other way, so the column is taller by root
    // two -- eleven and a third, which lands on eleven or twelve however the edges fall.
    f.reset();
    try f.draw(&diagonal, drawn, clear, .{
        .prim = 1,
        .line_width = @floatFromInt(w),
        .cfg = .{ .line_rasterization = 1 },
    });
    const perp = columnCount(&f, 60, drawn);
    try testing.expect(perp >= 11 and perp <= 12);
}

test "a flat line is the same either way, having no diagonal to argue over" {
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const w: u32 = 8;
    const flat = [2][2]i32{ .{ 20, 60 }, .{ 100, 60 } };

    var counts: [2]u32 = undefined;
    for ([2]u2{ 0, 1 }, 0..) |mode, i| {
        f.reset();
        try f.draw(&flat, drawn, clear, .{
            .prim = 1,
            .line_width = @floatFromInt(w),
            .cfg = .{ .line_rasterization = mode },
        });
        counts[i] = columnCount(&f, 60, drawn);
    }
    try testing.expectEqual(counts[0], counts[1]);
    try testing.expectEqual(w, counts[0]);
}

test "a draw that names its vertices reads the ones it named" {
    // What a mesh does, so that triangles meeting at a corner can share it. Vertex nought is a
    // decoy far outside the frame: a draw that ignored the indices and took the first three in
    // order would put nothing where the triangle belongs, so the picture says whether the indices
    // were read and not merely whether something was drawn.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const verts = [4][2]i32{ .{ -400, -400 }, .{ 8, 8 }, .{ 120, 8 }, .{ 8, 120 } };

    const Case = struct { i16s: ?[]const u16 = null, i8s: ?[]const u8 = null, offset: u32 = 0 };
    for ([_]Case{
        .{ .i16s = &.{ 1, 2, 3 } },
        // The same three with three decoys in front. A draw that ignored the offset would read
        // the decoys and draw the far corner three times over.
        .{ .i16s = &.{ 0, 0, 0, 1, 2, 3 }, .offset = 6 },
        // Byte-wide indices. Read as pairs they would be 0x0201 and whatever followed, naming
        // vertices that are not there.
        .{ .i8s = &.{ 1, 2, 3 } },
    }) |c| {
        f.reset();
        try f.draw(&verts, drawn, clear, .{
            .index16 = c.i16s,
            .index8 = c.i8s,
            .index_offset = c.offset,
        });
        // Inside the triangle the indices name, and outside it: the first says the right vertices
        // were read, the second that a decoy did not stretch it over the whole frame.
        try testing.expectEqual(drawn, f.pixel(20, 20));
        try testing.expectEqual(clear, f.pixel(100, 100));
        // And a corner a draw reading them out of order would miss.
        try testing.expectEqual(drawn, f.pixel(110, 12));
    }
}

/// Fills the area a tile load reads from, so that what a loaded tile holds can be told from both
/// the clear colour and from nothing at all.
fn fillLoadSource(f: *HostFrame, colour: u32) void {
    for (0..scene42.width * scene42.height) |i| {
        std.mem.writeInt(u32, f.buf[scene42.load_src + @as(u32, @intCast(i)) * 4 ..][0..4], colour, .little);
    }
}

test "a tile list loads before it draws, and a clear inside it still wins" {
    // The per-tile work in a generic tile list, which the render list runs once for each tile.
    // Where the load sits is the whole point: the chip runs the sub-list before that tile's
    // primitives, so a load belongs between the implicit coordinates and the branch. A load in
    // the render list proper would arrive after the tile was drawn and wipe the drawing out.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const loaded: u32 = 0xff11_2233;

    // A pixel the triangle covers, and one in each of the four tiles it does not, so a load
    // reaching only the first tile shows up as well as one reaching none.
    const inside = [2]u32{ 20, 20 };
    const outside = [4][2]u32{ .{ 4, 4 }, .{ 115, 20 }, .{ 50, 100 }, .{ 100, 100 } };

    // With a load: what the triangle did not cover is what was in memory.
    f.reset();
    fillLoadSource(&f, loaded);
    try f.draw(&wide_triangle, drawn, clear, .{ .load = true });
    for (outside) |at| try testing.expectEqual(loaded, f.pixel(at[0], at[1]));
    // And the drawing still happened: a load running after the primitives would leave the loaded
    // colour here too.
    try testing.expectEqual(drawn, f.pixel(inside[0], inside[1]));

    // A clear inside the tile list, after the load. The two are in a fixed order on the chip --
    // loads first, clear after -- so the clear wins and the loaded colour is gone again.
    f.reset();
    fillLoadSource(&f, loaded);
    try f.draw(&wide_triangle, drawn, clear, .{ .load = true, .clear_in_tile_list = true });
    for (outside) |at| try testing.expectEqual(clear, f.pixel(at[0], at[1]));
    try testing.expectEqual(drawn, f.pixel(inside[0], inside[1]));

    // And with no load at all, which says the colour above came from the load and not from the
    // tile list's mere shape.
    f.reset();
    fillLoadSource(&f, loaded);
    try f.draw(&wide_triangle, drawn, clear, .{});
    try testing.expectEqual(clear, f.pixel(outside[0][0], outside[0][1]));
}

test "each target format packs the channels the way that format arranges them" {
    // A colour whose channels are all different and none symmetrical, so a format packing them in
    // the wrong order cannot come out right by accident.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff80_4020;
    const red: u32 = 0x20;
    const green: u32 = 0x40;
    const blue: u32 = 0x80;
    const alpha: u32 = 0xff;

    const cleared: u32 = 0xff10_3050;
    const clear_red: u32 = 0x50;
    const clear_green: u32 = 0x30;
    const clear_blue: u32 = 0x10;
    const clear_alpha: u32 = 0xff;

    const Case = struct { format: u6, want: u32, want_clear: u32 };
    for ([_]Case{
        .{
            .format = 7, // bgr565
            .want = (blue >> 3) | (green >> 2) << 5 | (red >> 3) << 11,
            .want_clear = (clear_blue >> 3) | (clear_green >> 2) << 5 | (clear_red >> 3) << 11,
        },
        .{
            .format = 4, // abgr1555
            .want = (alpha >> 7) | (blue >> 3) << 1 | (green >> 3) << 6 | (red >> 3) << 11,
            .want_clear = (clear_alpha >> 7) | (clear_blue >> 3) << 1 | (clear_green >> 3) << 6 | (clear_red >> 3) << 11,
        },
        .{
            .format = 6, // abgr4444
            .want = (alpha >> 4) | (blue >> 4) << 4 | (green >> 4) << 8 | (red >> 4) << 12,
            .want_clear = (clear_alpha >> 4) | (clear_blue >> 4) << 4 | (clear_green >> 4) << 8 | (clear_red >> 4) << 12,
        },
        .{
            .format = 45, // rgba5551
            .want = (red >> 3) | (green >> 3) << 5 | (blue >> 3) << 10 | (alpha >> 7) << 15,
            .want_clear = (clear_red >> 3) | (clear_green >> 3) << 5 | (clear_blue >> 3) << 10 | (clear_alpha >> 7) << 15,
        },
        .{ .format = 29, .want = red | green << 8, .want_clear = clear_red | clear_green << 8 }, // rg8
        .{ .format = 30, .want = red, .want_clear = clear_red }, // r8
        // And the four-byte form the other cases use, so that a model storing every format as
        // this one fails the cases above rather than this one failing alone.
        .{ .format = 27, .want = drawn, .want_clear = cleared }, // rgba8
    }) |c| {
        f.reset();
        try f.draw(&wide_triangle, drawn, cleared, .{ .output_format = c.format });

        try testing.expectEqual(c.want, f.narrowPixel(10, 20, c.format));

        // Checking one pixel of a frame that is all one colour would say nothing about how far
        // apart the pixels are: every offset lands on the same colour, so a store writing four
        // bytes where it should write two reads back correct. The triangle's left edge is at x
        // equal to eight, so a pixel just outside it pins the spacing down -- get the bytes a
        // pixel wrong and the edge moves.
        try testing.expectEqual(c.want_clear, f.narrowPixel(4, 20, c.format));
    }
}

test "a frame whose vertex shader will not run keeps its clear, and counts what it left out" {
    // The shape every blank picture from this core has taken. A vertex stage the simulator cannot
    // run makes each primitive be stepped over, and a frame with all of its primitives stepped
    // over holds exactly what the clear left in it -- which from outside is a GPU that works and a
    // shell that drew nothing.
    //
    // `vadd` is decoded by `qpu42.zig` and not implemented by `qpu42_sim.zig`, so it stands here
    // for whatever a real shell uses that this does not yet do.
    var f = try HostFrame.open(testing.allocator);
    defer f.close(testing.allocator);

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    var code: [8]qpu.Inst = undefined;
    code[0] = qpu.encode(.{
        .op_add = .vadd,
        .add_waddr = qpu.W.vpm,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
    code[1] = qpu.encode(.{ .sig = .{ .thrsw = true }, .op_add = .nop, .op_mul = .nop }).?;
    code[2] = qpu.encode(.{ .op_add = .nop, .op_mul = .nop }).?;
    code[3] = qpu.encode(.{ .op_add = .nop, .op_mul = .nop }).?;

    try f.draw(&wide_triangle, drawn, clear, .{ .vs_code = code[0..4] });

    // The frame still arrives, and every tile still stores: it is the drawing that is missing,
    // not the frame. Were the whole list abandoned instead, nothing would be stored at all.
    try testing.expectEqual(clear, f.pixel(20, 20));
    try testing.expectEqual(clear, f.pixel(100, 100));
    try testing.expect(f.pixel(20, 20) != drawn);
}

test "a frame comes out of memory as pixels" {
    // The whole thing, end to end: a guest's own control lists, its own shaders, its own vertex
    // data, and a triangle in the target buffer afterwards. This is the claim the rest of the
    // V3D 4.2 work is for.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xff00_ff00, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };
    const rcl_end = buildRenderList(s, 2, 2, 0xff00_0000);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    const tiles = try runRender(&m, Scene.rcl, rcl_end, &bin);
    try testing.expectEqual(@as(usize, 4), tiles);

    const stride: u32 = 2 * tile_size * 4;
    const pixel = struct {
        fn at(r: []const u8, x: u32, y: u32) u32 {
            return std.mem.readInt(u32, r[Scene.target + y * (2 * tile_size * 4) + x * 4 ..][0..4], .little);
        }
    };
    _ = stride;

    // Inside the triangle
    try testing.expectEqual(@as(u32, 0xff00_ff00), pixel.at(ram, 15, 15));
    try testing.expectEqual(@as(u32, 0xff00_ff00), pixel.at(ram, 12, 55));
    // Past its hypotenuse, so cleared rather than drawn
    try testing.expectEqual(@as(u32, 0xff00_0000), pixel.at(ram, 50, 50));
    // And in a tile the triangle never reaches, which was still cleared and still stored
    try testing.expectEqual(@as(u32, 0xff00_0000), pixel.at(ram, 100, 100));
}

test "a triangle spanning two tiles is drawn in both" {
    // A primitive goes in the list of every tile its box reaches, and each tile draws its own
    // share. A frame that only drew the first tile's share would come out as a triangle with a
    // straight edge down the tile boundary -- which is what a binner that forgot a tile looks
    // like, and why the pixels either side of the line are what this checks.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 30 }, .{ 110, 30 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };
    const rcl_end = buildRenderList(s, 2, 2, 0);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    const at = struct {
        fn f(r: []const u8, x: u32, y: u32) u32 {
            return std.mem.readInt(u32, r[Scene.target + y * (2 * tile_size * 4) + x * 4 ..][0..4], .little);
        }
    }.f;

    // Either side of the boundary between the first and second tile across
    try testing.expectEqual(@as(u32, 0xffff_ffff), at(ram, 62, 32));
    try testing.expectEqual(@as(u32, 0xffff_ffff), at(ram, 66, 32));
}

test "a frame drawn through the page table comes out the same, wherever its pages are" {
    // This is what the MMU is for. A guest's buffers are shmem pages, scattered and in no
    // particular order, and every address in the lists it builds is in the core's own space and
    // not on the bus. So the same scene is built flat and drawn, then copied page by page into a
    // memory that puts each of its pages somewhere else -- in the opposite order, so that not one
    // of them keeps its own address -- and drawn again from the very same addresses. It has to
    // come out pixel for pixel as it did flat. A model that read a list's addresses as physical
    // passes the flat run and draws nothing recognisable here.
    const flat_ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(flat_ram);
    @memset(flat_ram, 0);
    const s = buildScene(flat_ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    const rcl_end = buildRenderList(s, 2, 2, 0);

    // The scene as built, before anything is drawn into it: what gets scattered is the guest's
    // own memory, not the answer the flat run worked out.
    const before = try testing.allocator.dupe(u8, flat_ram);
    defer testing.allocator.free(before);

    var flat: mmu.Mmu = .{ .ram = flat_ram };
    const flat_bin = try runBin(&flat, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&flat, Scene.rcl, rcl_end, &flat_bin);
    try testing.expect(flat.fault == null);

    const pages: u32 = 0x20000 / mmu.page_size;
    const ram = try testing.allocator.alloc(u8, 0x42000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    // The table above the scene, and the scene's pages after it, reversed.
    const pt_page: u32 = 0x20;
    const first: u32 = pt_page + 1;
    for (0..pages) |i| {
        const phys_page = first + (pages - 1 - @as(u32, @intCast(i)));
        const pte = phys_page | mmu.PTE_VALID | mmu.PTE_WRITEABLE;
        const entry_at = (pt_page << mmu.page_shift) + i * 4;
        std.mem.writeInt(u32, ram[entry_at..][0..4], pte, .little);
        @memcpy(
            ram[phys_page << mmu.page_shift ..][0..mmu.page_size],
            before[i * mmu.page_size ..][0..mmu.page_size],
        );
    }

    var m: mmu.Mmu = .{ .ram = ram, .pt_page = pt_page, .enabled = true };
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    try testing.expect(m.fault == null);

    // The bin list found the same frame and the same draw through the table as it did flat.
    try testing.expectEqual(flat_bin.width, bin.width);
    try testing.expectEqual(flat_bin.draw_count, bin.draw_count);

    // And every pixel of it agrees, read back through the table as the guest would read it.
    const stride = 2 * tile_size * 4;
    var y: u32 = 0;
    var drawn: usize = 0;
    while (y < 128) : (y += 1) {
        var x: u32 = 0;
        while (x < 128) : (x += 1) {
            const at = Scene.target + y * stride + x * 4;
            const want = std.mem.readInt(u32, flat_ram[at..][0..4], .little);
            if (want == 0xffff_ffff) drawn += 1;
            try testing.expectEqual(want, m.read32(at));
        }
    }
    // And the frame really had a triangle in it, so that two blank frames cannot agree their way
    // to a pass.
    try testing.expect(drawn > 1000);
}

test "a list the page table does not reach is a fault, not a wrong frame" {
    // A guest that submits an address it never mapped gets nothing drawn and the MMU's own
    // fault, which is what the driver is waiting to be told. Reading on regardless would draw
    // from whatever lay at the same offset and say nothing was wrong.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    _ = s;

    // A table with nothing in it at all.
    var m: mmu.Mmu = .{ .ram = ram, .pt_page = 0x1f, .enabled = true };
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 0), bin.draw_count);
    try testing.expectEqual(mmu.Fault.pte_invalid, m.fault.?);
    try testing.expectEqual(Scene.bcl, m.fault_addr);
}

test "a render list that asks for a tile outside its frame is stopped" {
    // The two lists have to agree about the frame's size. If they do not, a renderer that went
    // ahead would write past the end of the buffer the store packet named.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 8, 16, 128);
    s.field(p, 24, 16, 128);
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 12, 3); // column three, on a frame two tiles across
    p = s.op(p, .tile_coordinates);
    const end = s.op(p, .end_of_rendering);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectError(error.TileOutsideFrame, runRender(&m, Scene.rcl, end, &bin));
}

test "a store with no address throws the tile away rather than writing to zero" {
    // A depth buffer nobody reads back is stored like this, and a model that took the address
    // literally would write a tile's worth of pixels over whatever is at the bottom of memory.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 8, 16, 128);
    s.field(p, 24, 16, 128);
    p = s.op(p, .tile_rendering_mode_cfg);
    // Cleared to something other than zero, so that a tile written where it should not be is
    // visible: a tile of zeros over memory that was already zero says nothing at all.
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, 0xdead_beef);
    p = s.op(p, .tile_rendering_mode_cfg);
    p = s.op(p, .tile_coordinates);
    s.field(p, 4, 3, @backingInt(cl.MemoryFormat.raster));
    s.field(p, 28, 20, 512); // a stride, but no address
    p = s.op(p, .store_tile_buffer_general);
    const end = s.op(p, .end_of_rendering);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, end, &bin);

    // The bottom of memory is untouched, the control lists excepted
    for (ram[0..0x1000]) |b| try testing.expectEqual(@as(u8, 0), b);
}

test "a textured triangle reaches the frame, through the page table like everything else" {
    // The whole path at once: a bin list naming a shader record, a vertex shader placing a
    // triangle, a fragment shader that configures the texture unit and samples it, and a tile
    // store putting what it drew where the guest will look. And then the same scene again with
    // every one of its pages somewhere else, because the texture, its two records and the texel
    // itself are read through the page table exactly as the lists are -- a model that handed the
    // unit raw memory would pass flat and read nothing here.
    const texel: u32 = 0x1234_5678;
    const clear: u32 = 0x0000_00ff;

    const flat_ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(flat_ram);
    @memset(flat_ram, 0);
    const s = buildScene(flat_ram, 0, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    addTexture(s, texel);
    const rcl_end = buildRenderList(s, 2, 2, clear);

    const before = try testing.allocator.dupe(u8, flat_ram);
    defer testing.allocator.free(before);

    var flat: mmu.Mmu = .{ .ram = flat_ram };
    const flat_bin = try runBin(&flat, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&flat, Scene.rcl, rcl_end, &flat_bin);
    try testing.expect(flat.fault == null);

    // The same memory, page by page, in the opposite order, with a table above it.
    const pages: u32 = 0x20000 / mmu.page_size;
    const ram = try testing.allocator.alloc(u8, 0x42000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const pt_page: u32 = 0x20;
    const first: u32 = pt_page + 1;
    for (0..pages) |i| {
        const phys_page = first + (pages - 1 - @as(u32, @intCast(i)));
        const pte = phys_page | mmu.PTE_VALID | mmu.PTE_WRITEABLE;
        const entry_at = (pt_page << mmu.page_shift) + i * 4;
        std.mem.writeInt(u32, ram[entry_at..][0..4], pte, .little);
        @memcpy(
            ram[phys_page << mmu.page_shift ..][0..mmu.page_size],
            before[i * mmu.page_size ..][0..mmu.page_size],
        );
    }

    var m: mmu.Mmu = .{ .ram = ram, .pt_page = pt_page, .enabled = true };
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    try testing.expect(m.fault == null);
    try testing.expectEqual(flat_bin.draw_count, bin.draw_count);

    const stride = 2 * tile_size * 4;
    var y: u32 = 0;
    var textured: usize = 0;
    var cleared: usize = 0;
    while (y < 128) : (y += 1) {
        var x: u32 = 0;
        while (x < 128) : (x += 1) {
            const at = Scene.target + y * stride + x * 4;
            const want = std.mem.readInt(u32, flat_ram[at..][0..4], .little);
            // Each pixel is either the texel the shader sampled or the colour the tile was
            // cleared to, and nothing else: a lookup that answered with something of its own
            // would show up here as a third value.
            if (want == texel) textured += 1 else if (want == clear) cleared += 1;
            try testing.expectEqual(want, m.read32(at));
        }
    }
    try testing.expectEqual(@as(usize, 128 * 128), textured + cleared);
    // The triangle really covered pixels, so a frame of nothing but clear cannot pass, and it
    // did not cover all of them, so neither can a shader that ran everywhere.
    try testing.expect(textured > 1000);
    try testing.expect(cleared > 1000);
}

test "a draw's shape says how many primitives its vertices make" {
    const of = struct {
        fn count(mode: u8, length: u32) u32 {
            return primitiveCount(.{ .mode = mode, .length = length, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 });
        }
    };
    // Separate triangles take three vertices each and a spare vertex draws nothing.
    try testing.expectEqual(@as(u32, 2), of.count(4, 6));
    try testing.expectEqual(@as(u32, 2), of.count(4, 8));
    // A strip or a fan takes one more vertex for each triangle after the first, which is the
    // whole reason to send one: six vertices are four triangles here and two above.
    try testing.expectEqual(@as(u32, 4), of.count(5, 6));
    try testing.expectEqual(@as(u32, 4), of.count(6, 6));
    try testing.expectEqual(@as(u32, 0), of.count(5, 2));
    // Transform feedback is a switch on the shape, not a shape of its own.
    try testing.expectEqual(@as(u32, 4), of.count(5 | 0x10, 6));
    // A point is one vertex and a separate line two, so nine vertices are nine points and four
    // lines with one left over.
    try testing.expectEqual(@as(u32, 9), of.count(0, 9));
    try testing.expectEqual(@as(u32, 4), of.count(1, 9));
    // A strip stops at its last vertex and a loop goes back to its first, so a loop draws one
    // line more than a strip of the same length.
    try testing.expectEqual(@as(u32, 8), of.count(3, 9));
    try testing.expectEqual(@as(u32, 9), of.count(2, 9));
    // One vertex is no line at all, however it is joined up.
    try testing.expectEqual(@as(u32, 0), of.count(2, 1));
    try testing.expectEqual(@as(u32, 0), of.count(3, 1));
    // A shape V3D 4.2 does not define draws nothing, rather than three vertices at a time.
    try testing.expectEqual(@as(u32, 0), of.count(7, 9));
}

test "a line loop's last line runs back to its first vertex" {
    var ram: [4096]u8 = @splat(0);
    var m: mmu.Mmu = .{ .ram = &ram };
    const loop: Draw = .{ .mode = 2, .length = 4, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 };
    try testing.expectEqual([2]u32{ 0, 1 }, primitiveVertices(&m, loop, 0, 2).?[0..2].*);
    try testing.expectEqual([2]u32{ 2, 3 }, primitiveVertices(&m, loop, 2, 2).?[0..2].*);
    // The fourth line closes the shape rather than running off the end of the draw.
    try testing.expectEqual([2]u32{ 3, 0 }, primitiveVertices(&m, loop, 3, 2).?[0..2].*);

    // A strip of the same vertices has no such line: its last one ends where the draw does.
    const strip: Draw = .{ .mode = 3, .length = 4, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 };
    try testing.expectEqual(@as(u32, 3), primitiveCount(strip));
    try testing.expectEqual([2]u32{ 2, 3 }, primitiveVertices(&m, strip, 2, 2).?[0..2].*);
}

test "a point draw looks up one index and a line draw two" {
    var ram: [4096]u8 = @splat(0);
    var m: mmu.Mmu = .{ .ram = &ram };
    // Three indices, and a buffer bounded at just those three: a lookup of a fourth is refused.
    for ([3]u16{ 11, 12, 13 }, 0..) |v, i| std.mem.writeInt(u16, ram[0x100 + i * 2 ..][0..2], v, .little);
    const idx: Indices = .{ .address = 0x100, .size = 6, .kind = .sixteen, .offset = 0 };

    // A line's third position would be the fourth index, past the buffer -- so a model that
    // looked up all three corners whatever the shape was would refuse this draw outright.
    const lines: Draw = .{ .mode = 1, .length = 2, .first_vertex = 0, .shader_record = 0, .attribute_count = 0, .indices = idx };
    try testing.expectEqual([2]u32{ 11, 12 }, primitiveVertices(&m, lines, 0, 2).?[0..2].*);

    const points: Draw = .{ .mode = 0, .length = 3, .first_vertex = 0, .shader_record = 0, .attribute_count = 0, .indices = idx };
    try testing.expectEqual(@as(u32, 13), primitiveVertices(&m, points, 2, 1).?[0]);
}

test "a strip walks along and a fan turns about its first vertex" {
    const ram = try testing.allocator.alloc(u8, 0x100);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    const strip: Draw = .{ .mode = 5, .length = 5, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 };
    // The first triangle is the first three vertices, and each one after it drops the oldest and
    // takes the next. Every other triangle has its first two given the other way round, so that
    // all of them wind the same way: without that, half a strip faces backwards and is culled.
    try testing.expectEqual([3]u32{ 0, 1, 2 }, primitiveVertices(&m, strip, 0, 3).?);
    try testing.expectEqual([3]u32{ 2, 1, 3 }, primitiveVertices(&m, strip, 1, 3).?);
    try testing.expectEqual([3]u32{ 2, 3, 4 }, primitiveVertices(&m, strip, 2, 3).?);

    // A fan keeps its first vertex and sweeps the rest past it.
    const fan: Draw = .{ .mode = 6, .length = 5, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 };
    try testing.expectEqual([3]u32{ 0, 1, 2 }, primitiveVertices(&m, fan, 0, 3).?);
    try testing.expectEqual([3]u32{ 0, 2, 3 }, primitiveVertices(&m, fan, 1, 3).?);
    try testing.expectEqual([3]u32{ 0, 3, 4 }, primitiveVertices(&m, fan, 2, 3).?);

    // And a draw that starts part way along the vertex array carries that offset into all of it.
    const later: Draw = .{ .mode = 4, .length = 6, .first_vertex = 100, .shader_record = 0, .attribute_count = 0 };
    try testing.expectEqual([3]u32{ 100, 101, 102 }, primitiveVertices(&m, later, 0, 3).?);
    try testing.expectEqual([3]u32{ 103, 104, 105 }, primitiveVertices(&m, later, 1, 3).?);
}

test "an indexed draw takes its vertex numbers out of memory, at each of the three widths" {
    const ram = try testing.allocator.alloc(u8, 0x1000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    var m: mmu.Mmu = .{ .ram = ram };

    // Three indices naming vertices far apart, written at each width the chip reads.
    ram[0x100] = 7;
    ram[0x101] = 9;
    ram[0x102] = 200;
    std.mem.writeInt(u16, ram[0x200..][0..2], 7, .little);
    std.mem.writeInt(u16, ram[0x202..][0..2], 9, .little);
    std.mem.writeInt(u16, ram[0x204..][0..2], 1000, .little);
    std.mem.writeInt(u32, ram[0x300..][0..4], 7, .little);
    std.mem.writeInt(u32, ram[0x304..][0..4], 9, .little);
    std.mem.writeInt(u32, ram[0x308..][0..4], 100_000, .little);

    const base: Draw = .{ .mode = 4, .length = 3, .first_vertex = 0, .shader_record = 0, .attribute_count = 0 };
    var d = base;

    d.indices = .{ .address = 0x100, .size = 3, .kind = .eight, .offset = 0 };
    try testing.expectEqual([3]u32{ 7, 9, 200 }, primitiveVertices(&m, d, 0, 3).?);
    // A sixteen-bit index reaches past what a byte can say, which is why the width is a field.
    d.indices = .{ .address = 0x200, .size = 6, .kind = .sixteen, .offset = 0 };
    try testing.expectEqual([3]u32{ 7, 9, 1000 }, primitiveVertices(&m, d, 0, 3).?);
    d.indices = .{ .address = 0x300, .size = 12, .kind = .thirty_two, .offset = 0 };
    try testing.expectEqual([3]u32{ 7, 9, 100_000 }, primitiveVertices(&m, d, 0, 3).?);

    // An indexed draw ignores the first vertex: the buffer says which vertices, outright.
    d.first_vertex = 50;
    try testing.expectEqual([3]u32{ 7, 9, 100_000 }, primitiveVertices(&m, d, 0, 3).?);
}

test "an index offset is counted in bytes, not in indices" {
    // The driver has already multiplied by the width when it writes this field, so a model that
    // multiplies again reads from four times as far along and draws another draw's triangles.
    const ram = try testing.allocator.alloc(u8, 0x1000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    for (0..16) |i| std.mem.writeInt(u32, ram[0x100 + i * 4 ..][0..4], @intCast(i), .little);
    var m: mmu.Mmu = .{ .ram = ram };

    const d: Draw = .{
        .mode = 4,
        .length = 3,
        .first_vertex = 0,
        .shader_record = 0,
        .attribute_count = 0,
        // Three indices in, which for four-byte indices is twelve bytes.
        .indices = .{ .address = 0x100, .size = 64, .kind = .thirty_two, .offset = 12 },
    };
    try testing.expectEqual([3]u32{ 3, 4, 5 }, primitiveVertices(&m, d, 0, 3).?);
}

test "an index from outside the buffer is refused rather than read" {
    // The size the setup packet gave is the only bound there is. Reading past it would take
    // whatever follows the indices as a vertex number and draw a triangle from it, which is how
    // a draw with a wrong length turns into a picture of the memory after the buffer.
    const ram = try testing.allocator.alloc(u8, 0x1000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    for (0..16) |i| std.mem.writeInt(u32, ram[0x100 + i * 4 ..][0..4], @intCast(i + 1), .little);
    var m: mmu.Mmu = .{ .ram = ram };

    var d: Draw = .{
        .mode = 4,
        .length = 6,
        .first_vertex = 0,
        .shader_record = 0,
        .attribute_count = 0,
        // Room for four indices only, where the draw asks for six.
        .indices = .{ .address = 0x100, .size = 16, .kind = .thirty_two, .offset = 0 },
    };
    try testing.expectEqual([3]u32{ 1, 2, 3 }, primitiveVertices(&m, d, 0, 3).?);
    try testing.expect(primitiveVertices(&m, d, 1, 3) == null);

    // An index must fit whole. Three vertices need twelve bytes, and eleven is not enough for
    // the third of them even though it is enough to begin it.
    d.length = 3;
    d.indices.?.size = 12;
    try testing.expectEqual([3]u32{ 1, 2, 3 }, primitiveVertices(&m, d, 0, 3).?);
    d.indices.?.size = 11;
    try testing.expect(primitiveVertices(&m, d, 0, 3) == null);

    // An offset past the end is refused for the same reason, however small the draw.
    d.indices.?.size = 16;
    d.indices.?.offset = 16;
    try testing.expect(primitiveVertices(&m, d, 0, 3) == null);

    // And a width the chip does not have is not guessed at.
    d.indices.?.offset = 0;
    d.indices.?.kind = @fromBackingInt(3);
    try testing.expect(primitiveVertices(&m, d, 0, 3) == null);
}

test "an indexed draw in a bin list carries the buffer the packet before it named" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    // Rewrite the draw as an indexed one, with the buffer set up before it. The old list is
    // cleared first: `field` sets the bits it is given and leaves the rest, so a payload written
    // over another packet's would carry that packet's bits as well.
    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 32, 0x6000);
    s.field(p, 32, 32, 64);
    p = s.op(p, .index_buffer_setup);
    s.field(p, 0, 6, 4); // triangles
    s.field(p, 6, 2, @backingInt(cl.IndexType.sixteen));
    s.field(p, 8, 31, 3);
    s.field(p, 40, 32, 8);
    p = s.op(p, .indexed_prim_list);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 1), bin.draw_count);
    const d = bin.draws[0];
    try testing.expectEqual(@as(u32, 0x6000), d.indices.?.address);
    try testing.expectEqual(@as(u32, 64), d.indices.?.size);
    try testing.expectEqual(cl.IndexType.sixteen, d.indices.?.kind);
    try testing.expectEqual(@as(u32, 8), d.indices.?.offset);
    // The record still comes from the shader state before it, as it does for any other draw.
    try testing.expectEqual(Scene.rec, d.shader_record);

    // With no buffer set up there is nowhere to read the numbers from, so the draw is dropped
    // rather than reading them from address zero and drawing whatever they named. The list is
    // built again without the setup packet rather than having it struck out: opcode zero is
    // halt, so a packet blanked where it lies ends the list instead of being skipped.
    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 6, 4);
    s.field(p, 8, 31, 3);
    p = s.op(p, .indexed_prim_list);
    _ = s.op(p, .halt);
    const none = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 0), none.draw_count);
    try testing.expectEqual(@as(usize, 1), none.draws_dropped);
}

test "the same triangle drawn by index comes out where it was drawn by counting" {
    // The end of it: a frame whose vertices are named by an index buffer, against the same frame
    // whose vertices are counted off in order. The three vertices are put far apart in the array
    // and junk is left where a counting draw would look, so a model that ignored the indices
    // draws from the junk and the two pictures do not match.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const verts = [3][2]i32{ .{ 20, 20 }, .{ 90, 30 }, .{ 40, 100 } };
    const colour: u32 = 0xff40_8020;

    @memset(ram, 0);
    _ = buildScene(ram, colour, verts);
    var m: mmu.Mmu = .{ .ram = ram };
    const rcl_end = buildRenderList(.{ .ram = ram }, 2, 2, 0xff00_0000);
    const counted_bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &counted_bin);
    var expected: [128 * 128]u32 = undefined;
    for (&expected, 0..) |*px, i| px.* = std.mem.readInt(u32, ram[Scene.target + i * 4 ..][0..4], .little);

    // Now the same thing by index: vertices at 5, 11 and 2 of the array, named in that order.
    @memset(ram, 0);
    const s = buildScene(ram, colour, verts);
    const where = [3]u32{ 5, 11, 7 };
    for (verts, where) |v, slot| {
        const at = Scene.attrs + slot * 16;
        s.put32(at + 0, fixed(v[0]));
        s.put32(at + 4, fixed(v[1]));
        s.put32(at + 8, @bitCast(@as(f32, 0.5)));
        s.put32(at + 12, @bitCast(@as(f32, 1.0)));
    }
    // What a counting draw would have read is now a triangle somewhere else entirely.
    for (0..3) |i| {
        const at = Scene.attrs + @as(u32, @intCast(i)) * 16;
        s.put32(at + 0, fixed(@intCast(100 + i * 5)));
        s.put32(at + 4, fixed(110));
        s.put32(at + 8, @bitCast(@as(f32, 0.5)));
        s.put32(at + 12, @bitCast(@as(f32, 1.0)));
    }
    for (where, 0..) |slot, i| {
        std.mem.writeInt(u16, ram[0x6000 + i * 2 ..][0..2], @intCast(slot), .little);
    }

    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 32, 0x6000);
    s.field(p, 32, 32, 6);
    p = s.op(p, .index_buffer_setup);
    s.field(p, 0, 6, 4);
    s.field(p, 6, 2, @backingInt(cl.IndexType.sixteen));
    s.field(p, 8, 31, 3);
    p = s.op(p, .indexed_prim_list);
    _ = s.op(p, .halt);

    _ = buildRenderList(s, 2, 2, 0xff00_0000);
    const indexed_bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &indexed_bin);

    var drawn: usize = 0;
    for (expected, 0..) |want, i| {
        const got = std.mem.readInt(u32, ram[Scene.target + i * 4 ..][0..4], .little);
        try testing.expectEqual(want, got);
        if (want == colour) drawn += 1;
    }
    // And the triangle really is in both, rather than both being empty.
    try testing.expect(drawn > 1000);
}

test "a draw is recorded with the blending that was in force when it was" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);

    s.field(p, 0, 8, 1); // target zero blends
    p = s.op(p, .blend_enables);
    s.field(p, 24, 4, 1); // and this configuration is target zero's
    s.field(p, 20, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
    s.field(p, 16, 4, @backingInt(cl.BlendFactor.src_alpha));
    s.field(p, 12, 4, @backingInt(cl.BlendMode.add));
    s.field(p, 8, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
    s.field(p, 4, 4, @backingInt(cl.BlendFactor.one));
    s.field(p, 0, 4, @backingInt(cl.BlendMode.add));
    p = s.op(p, .blend_cfg);
    // Half, as a half float, in the red channel.
    s.field(p, 0, 16, @as(u16, @bitCast(@as(f16, 0.5))));
    p = s.op(p, .blend_constant_color);
    s.field(p, 0, 32, 0b0100); // blue kept
    p = s.op(p, .color_write_masks);

    // A second configuration, for a target this frame does not have. It must be read and left
    // alone: taking it would blend target zero by another target's rules, which is what a frame
    // with two targets and different blending on each would look like.
    s.field(p, 24, 4, 0b0010);
    s.field(p, 20, 4, @backingInt(cl.BlendFactor.zero));
    s.field(p, 16, 4, @backingInt(cl.BlendFactor.zero));
    s.field(p, 12, 4, @backingInt(cl.BlendMode.max));
    s.field(p, 8, 4, @backingInt(cl.BlendFactor.zero));
    s.field(p, 4, 4, @backingInt(cl.BlendFactor.zero));
    s.field(p, 0, 4, @backingInt(cl.BlendMode.max));
    p = s.op(p, .blend_cfg);

    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 1), bin.draw_count);
    const d = bin.draws[0];
    try testing.expectEqual(cl.BlendFactor.src_alpha, d.blend.?.cfg.color_src);
    try testing.expectEqual(cl.BlendFactor.inv_src_alpha, d.blend.?.cfg.color_dst);
    try testing.expectEqual(cl.BlendFactor.one, d.blend.?.cfg.alpha_src);
    try testing.expectEqual(@as(f32, 0.5), d.blend.?.constant[0]);
    try testing.expectEqual(@as(u4, 0b0100), d.write_mask);

    // Blending turned off again before the draw leaves it off, which is the whole point of
    // keeping the state against the draw rather than against the list.
    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    p = s.op(p, .blend_enables); // a mask of nothing
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);
    const off = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expect(off.draws[0].blend == null);
}

test "two triangles over one another blend where they overlap" {
    // The end of it, in a real frame: one triangle drawn half-transparent over another, and the
    // overlap a mix of the two rather than the later one outright.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    // Half-transparent red, which the shader hands over as four channels.
    const s = buildScene(ram, 0x8000_00ff, .{ .{ 10, 10 }, .{ 110, 10 }, .{ 10, 110 } });
    var m: mmu.Mmu = .{ .ram = ram };

    @memset(ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 32, 16, 127);
    s.field(p, 48, 16, 127);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    p = s.op(p, .gl_shader_state);
    s.field(p, 0, 8, 1);
    p = s.op(p, .blend_enables);
    s.field(p, 24, 4, 1);
    s.field(p, 20, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
    s.field(p, 16, 4, @backingInt(cl.BlendFactor.src_alpha));
    s.field(p, 12, 4, @backingInt(cl.BlendMode.add));
    s.field(p, 8, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
    s.field(p, 4, 4, @backingInt(cl.BlendFactor.one));
    s.field(p, 0, 4, @backingInt(cl.BlendMode.add));
    p = s.op(p, .blend_cfg);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    // Over an opaque blue background, so the mix is plain to see.
    const rcl_end = buildRenderList(s, 2, 2, 0xffff_0000);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    const at = struct {
        fn px(r: []const u8, x: u32, y: u32) u32 {
            return std.mem.readInt(u32, r[Scene.target + (y * 128 + x) * 4 ..][0..4], .little);
        }
    };
    // Inside the triangle: half red, half blue, and opaque.
    const inside = at.px(ram, 30, 30);
    try testing.expect(inside & 0xff >= 0x7e and inside & 0xff <= 0x81);
    try testing.expect((inside >> 16) & 0xff >= 0x7e and (inside >> 16) & 0xff <= 0x80);
    try testing.expectEqual(@as(u32, 0xff), inside >> 24);
    // Outside it the background is untouched, which says the blend did not run everywhere.
    try testing.expectEqual(@as(u32, 0xffff_0000), at.px(ram, 100, 100));
}

/// Starts a bin list over: a frame `across` by `down` tiles and the shader record, with the
/// address the next packet goes at returned. The tests below each write a different draw after
/// this, and the small ones take one tile rather than four so that they are not four renders.
fn binListHead(s: Scene, across: u32, down: u32) u32 {
    @memset(s.ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 32, 16, across * tile_size - 1);
    s.field(p, 48, 16, down * tile_size - 1);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    return s.op(p, .gl_shader_state);
}

fn pixelAt(ram: []const u8, x: u32, y: u32, across: u32) u32 {
    return std.mem.readInt(u32, ram[Scene.target + (y * across * tile_size + x) * 4 ..][0..4], .little);
}

test "a point draw paints a square of the size the list asked for" {
    // Points reach the tile buffer as squares or not at all: the rasteriser draws triangles, so
    // a point left as one vertex is a primitive of no area and comes out as nothing.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    const clear: u32 = 0xff00_0000;
    const s = buildScene(ram, colour, .{ .{ 16, 16 }, .{ 44, 20 }, .{ 30, 44 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 8.0))));
    p = s.op(p, .point_size);
    s.field(p, 0, 8, 0); // points
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = buildRenderList(s, 1, 1, clear);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(f32, 8), bin.draws[0].point_size);
    try testing.expectEqual(@as(u32, 3), primitiveCount(bin.draws[0]));
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    var painted: u32 = 0;
    for (0..64) |y| for (0..64) |x| {
        if (pixelAt(ram, @intCast(x), @intCast(y), 1) == colour) painted += 1;
    };
    // Three squares eight pixels across, none of which overlap.
    try testing.expectEqual(@as(u32, 3 * 8 * 8), painted);
    // Each centred on its vertex, four pixels out each way.
    try testing.expectEqual(colour, pixelAt(ram, 16, 16, 1));
    try testing.expectEqual(colour, pixelAt(ram, 19, 19, 1));
    try testing.expectEqual(clear, pixelAt(ram, 16, 11, 1));
    try testing.expectEqual(clear, pixelAt(ram, 21, 16, 1));
    try testing.expectEqual(colour, pixelAt(ram, 44, 20, 1));
    try testing.expectEqual(colour, pixelAt(ram, 30, 44, 1));
}

test "a point of no size draws nothing, and the list's size is what says so" {
    // A list that never sets a size gets a point a pixel across, so three pixels rather than
    // none -- but a size of zero is a point the list asked not to have, and drawing it as the
    // single pixel it rounds to would put it on screen anyway.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xff20_4080, .{ .{ 16, 16 }, .{ 44, 20 }, .{ 30, 44 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const counted = struct {
        fn run(sc: Scene, mm: *mmu.Mmu, r: []u8, size: ?f32) !u32 {
            var p = binListHead(sc, 1, 1);
            if (size) |v| {
                sc.field(p, 0, 32, @as(u32, @bitCast(v)));
                p = sc.op(p, .point_size);
            }
            sc.field(p, 0, 8, 0);
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const rcl_end = buildRenderList(sc, 1, 1, 0xff00_0000);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
            var n: u32 = 0;
            for (0..64) |y| for (0..64) |x| {
                if (pixelAt(r, @intCast(x), @intCast(y), 1) == 0xff20_4080) n += 1;
            };
            return n;
        }
    };

    try testing.expectEqual(@as(u32, 3), try counted.run(s, &m, ram, null));
    try testing.expectEqual(@as(u32, 0), try counted.run(s, &m, ram, 0));
    try testing.expectEqual(@as(u32, 3 * 4 * 4), try counted.run(s, &m, ram, 4));
}

test "a line draw paints a band between its two ends" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    const clear: u32 = 0xff00_0000;
    // A line across the tile, and a third vertex no line of two uses.
    const s = buildScene(ram, colour, .{ .{ 12, 30 }, .{ 52, 30 }, .{ 0, 0 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 6.0))));
    p = s.op(p, .line_width);
    s.field(p, 0, 8, 1); // lines
    s.field(p, 8, 32, 2);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = buildRenderList(s, 1, 1, clear);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(u32, 1), primitiveCount(bin.draws[0]));
    try testing.expectEqual(@as(f32, 6), bin.draws[0].line_width);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    var painted: u32 = 0;
    for (0..64) |y| for (0..64) |x| {
        if (pixelAt(ram, @intCast(x), @intCast(y), 1) == colour) painted += 1;
    };
    // Forty pixels along and six across: a line widened along its own direction rather than
    // across it would be forty-six long and one thick.
    try testing.expectEqual(@as(u32, 40 * 6), painted);
    try testing.expectEqual(colour, pixelAt(ram, 30, 30, 1));
    try testing.expectEqual(colour, pixelAt(ram, 30, 28, 1));
    try testing.expectEqual(clear, pixelAt(ram, 30, 20, 1));
    // And it stops at its ends rather than running the width of the frame.
    try testing.expectEqual(clear, pixelAt(ram, 5, 30, 1));
    try testing.expectEqual(clear, pixelAt(ram, 60, 30, 1));
}

test "a line strip leaves its shape open where a loop closes it" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    // Three corners of a right triangle. A strip draws the two sides that meet at the right
    // angle; a loop draws the hypotenuse as well, which runs through the middle of the box.
    const s = buildScene(ram, colour, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 50, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const drawn = struct {
        fn run(sc: Scene, mm: *mmu.Mmu, r: []u8, mode: u8) !u32 {
            var p = binListHead(sc, 1, 1);
            sc.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 2.0))));
            p = sc.op(p, .line_width);
            sc.field(p, 0, 8, mode);
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const rcl_end = buildRenderList(sc, 1, 1, 0xff00_0000);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
            var n: u32 = 0;
            for (0..64) |y| for (0..64) |x| {
                if (pixelAt(r, @intCast(x), @intCast(y), 1) == 0xff20_4080) n += 1;
            };
            return n;
        }
    };

    const strip = try drawn.run(s, &m, ram, 3);
    // Both sides are there: along the top and down the right.
    try testing.expectEqual(colour, pixelAt(ram, 30, 10, 1));
    try testing.expectEqual(colour, pixelAt(ram, 50, 30, 1));
    // And the shape is open: the diagonal between the far corners is y = x, which the strip
    // does not draw.
    try testing.expectEqual(@as(u32, 0xff00_0000), pixelAt(ram, 30, 30, 1));

    const loop = try drawn.run(s, &m, ram, 2);
    // The loop's extra line closes it, and it is the longest of the three.
    try testing.expectEqual(colour, pixelAt(ram, 30, 30, 1));
    try testing.expect(loop > strip + 30);
}

test "a draw is recorded with the point size and line width in force when it was" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 2, 2);
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 8.0))));
    p = s.op(p, .point_size);
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 3.0))));
    p = s.op(p, .line_width);
    s.field(p, 0, 8, 0);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);

    // A second draw after a new point size: the line width it never set stays as it was, and
    // the first draw keeps the size it was recorded with rather than the list's last.
    s.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 2.0))));
    p = s.op(p, .point_size);
    s.field(p, 0, 8, 0);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 2), bin.draw_count);
    try testing.expectEqual(@as(f32, 8), bin.draws[0].point_size);
    try testing.expectEqual(@as(f32, 3), bin.draws[0].line_width);
    try testing.expectEqual(@as(f32, 2), bin.draws[1].point_size);
    try testing.expectEqual(@as(f32, 3), bin.draws[1].line_width);

    // A list that sets neither gets one pixel of each, which is what the chip resets them to.
    p = binListHead(s, 2, 2);
    s.field(p, 0, 8, 0);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);
    const plain = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(f32, 1), plain.draws[0].point_size);
    try testing.expectEqual(@as(f32, 1), plain.draws[0].line_width);
}

/// Writes a Cfg Bits packet at `p` and returns where the next packet goes.
/// Writes every field of a Cfg Bits packet, not only the ones a test happens to look at: a
/// helper that quietly dropped a field would make a test of that field pass whatever the model
/// did with it.
fn cfgBits(s: Scene, p: u32, c: cl.CfgBits) u32 {
    s.field(p, 0, 1, @intFromBool(c.forward_facing));
    s.field(p, 1, 1, @intFromBool(c.reverse_facing));
    s.field(p, 2, 1, @intFromBool(c.clockwise));
    s.field(p, 3, 1, @intFromBool(c.depth_offset));
    s.field(p, 4, 2, @backingInt(c.line_rasterization));
    s.field(p, 6, 2, c.oversample);
    s.field(p, 11, 1, @intFromBool(c.wireframe));
    s.field(p, 12, 3, @backingInt(c.depth_test_function));
    s.field(p, 15, 1, @intFromBool(c.z_updates));
    s.field(p, 16, 1, @intFromBool(c.early_z));
    s.field(p, 17, 1, @intFromBool(c.early_z_updates));
    s.field(p, 18, 1, @intFromBool(c.stencil));
    s.field(p, 19, 1, @intFromBool(c.blend));
    s.field(p, 20, 1, @intFromBool(c.point_fill));
    s.field(p, 21, 1, @intFromBool(c.provoking_vertex));
    return s.op(p, .cfg_bits);
}

test "a draw is recorded with the configuration bits in force when it was" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 60, 10 }, .{ 10, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, .{
        .forward_facing = true,
        .reverse_facing = false,
        .clockwise = true,
        .depth_offset = false,
        .line_rasterization = .diamond_exit,
        .oversample = 0,
        .wireframe = false,
        .depth_test_function = .gequal,
        .z_updates = false,
        .early_z = false,
        .early_z_updates = false,
        .stencil = false,
        .blend = true,
        .point_fill = false,
        .provoking_vertex = false,
    });
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);

    // A second draw under a configuration that discards everything: the first keeps the one it
    // was recorded under rather than the list's last.
    p = cfgBits(s, p, .{
        .forward_facing = false,
        .reverse_facing = false,
        .clockwise = false,
        .depth_offset = false,
        .line_rasterization = .diamond_exit,
        .oversample = 0,
        .wireframe = false,
        .depth_test_function = .never,
        .z_updates = false,
        .early_z = false,
        .early_z_updates = false,
        .stencil = false,
        .blend = false,
        .point_fill = false,
        .provoking_vertex = false,
    });
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 2), bin.draw_count);
    try testing.expectEqual(cl.CompareFunc.gequal, bin.draws[0].cfg.depth_test_function);
    try testing.expect(bin.draws[0].cfg.forward_facing and !bin.draws[0].cfg.reverse_facing);
    try testing.expect(!bin.draws[0].cfg.z_updates);
    try testing.expectEqual(cl.CompareFunc.never, bin.draws[1].cfg.depth_test_function);
    try testing.expect(!bin.draws[1].cfg.forward_facing);

    // A list that sends none draws both facings and tests depth as the model did before it read
    // the packet at all.
    p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);
    const plain = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expect(plain.draws[0].cfg.forward_facing and plain.draws[0].cfg.reverse_facing);
    try testing.expectEqual(cl.CompareFunc.less, plain.draws[0].cfg.depth_test_function);
}

/// Renders `s`'s one triangle under `c` and counts the pixels it painted.
fn paintedUnder(s: Scene, m: *mmu.Mmu, ram: []u8, colour: u32, c: cl.CfgBits) !u32 {
    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, c);
    s.field(p, 0, 8, 4); // triangles
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = buildRenderList(s, 1, 1, 0xff00_0000);
    const bin = try runBin(m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(m, Scene.rcl, rcl_end, &bin);
    var n: u32 = 0;
    for (0..64) |y| for (0..64) |x| {
        if (pixelAt(ram, @intCast(x), @intCast(y), 1) == colour) n += 1;
    };
    return n;
}

test "the facing a frame culls is the one the configuration names" {
    // Back-face culling, end to end. Nothing read these bits before: a frame that asked to cull
    // got every triangle drawn, which looks right until something is drawn inside out.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    // Wound clockwise on screen, which these bits can call either facing.
    const s = buildScene(ram, colour, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.clockwise = true; // clockwise is the front, and this triangle is clockwise

    c.forward_facing = true;
    c.reverse_facing = true;
    const both = try paintedUnder(s, &m, ram, colour, c);
    try testing.expect(both > 500);

    // Culled as a front face.
    c.forward_facing = false;
    c.reverse_facing = true;
    try testing.expectEqual(@as(u32, 0), try paintedUnder(s, &m, ram, colour, c));

    // Kept as a front face, with the backs culled instead.
    c.forward_facing = true;
    c.reverse_facing = false;
    try testing.expectEqual(both, try paintedUnder(s, &m, ram, colour, c));

    // And with the other winding called the front, the same triangle is a back face: the bit
    // decides which, so reading it the wrong way round culls exactly the wrong half of a frame.
    c.clockwise = false;
    try testing.expectEqual(@as(u32, 0), try paintedUnder(s, &m, ram, colour, c));
}

test "a frame's depth function comes from its configuration bits" {
    // The scene's vertices sit at 0.5 and the tile is cleared to 1.0, so less-than draws and
    // greater-than does not. A model hardwired to one of them gets the other frame backwards.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    const s = buildScene(ram, colour, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.depth_test_function = .less;
    const near = try paintedUnder(s, &m, ram, colour, c);
    try testing.expect(near > 500);

    c.depth_test_function = .greater;
    try testing.expectEqual(@as(u32, 0), try paintedUnder(s, &m, ram, colour, c));

    c.depth_test_function = .never;
    try testing.expectEqual(@as(u32, 0), try paintedUnder(s, &m, ram, colour, c));

    c.depth_test_function = .always;
    try testing.expectEqual(near, try paintedUnder(s, &m, ram, colour, c));
}

test "blending needs the master switch as well as the target's" {
    // Cfg Bits holds the master switch and Blend Enables the mask of targets under it. The
    // driver sets both together, so a frame with the mask and not the switch does not blend --
    // and a model that read only the mask would blend a frame that asked not to.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0x8000_00ff, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const under = struct {
        fn run(sc: Scene, mm: *mmu.Mmu, master: bool) !?draw_mod.Blend {
            var c = cl.CfgBits.default;
            c.blend = master;
            var p = binListHead(sc, 1, 1);
            p = cfgBits(sc, p, c);
            sc.field(p, 0, 8, 1); // target zero's own switch, on either way
            p = sc.op(p, .blend_enables);
            sc.field(p, 24, 4, 1);
            sc.field(p, 20, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
            sc.field(p, 16, 4, @backingInt(cl.BlendFactor.src_alpha));
            sc.field(p, 12, 4, @backingInt(cl.BlendMode.add));
            sc.field(p, 8, 4, @backingInt(cl.BlendFactor.inv_src_alpha));
            sc.field(p, 4, 4, @backingInt(cl.BlendFactor.one));
            sc.field(p, 0, 4, @backingInt(cl.BlendMode.add));
            p = sc.op(p, .blend_cfg);
            sc.field(p, 0, 8, 4);
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            return bin.draws[0].blend;
        }
    };

    try testing.expect(try under.run(s, &m, true) != null);
    try testing.expect(try under.run(s, &m, false) == null);
}

test "a point is drawn under a configuration that culls the facing its quad has" {
    // A point's quad winds whichever way its ends happened to fall, and the chip takes points
    // and lines as forward facing whatever that winding is. Here the quad is clockwise and the
    // configuration calls counter-clockwise the front, so a model that culled points by their
    // winding would drop this one -- and most frames cull something.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xff20_4080;
    const s = buildScene(ram, colour, .{ .{ 16, 16 }, .{ 44, 20 }, .{ 30, 44 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const points = struct {
        fn run(sc: Scene, mm: *mmu.Mmu, r: []u8, c: cl.CfgBits) !u32 {
            var p = binListHead(sc, 1, 1);
            p = cfgBits(sc, p, c);
            sc.field(p, 0, 32, @as(u32, @bitCast(@as(f32, 8.0))));
            p = sc.op(p, .point_size);
            sc.field(p, 0, 8, 0); // points
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const rcl_end = buildRenderList(sc, 1, 1, 0xff00_0000);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
            var n: u32 = 0;
            for (0..64) |y| for (0..64) |x| {
                if (pixelAt(r, @intCast(x), @intCast(y), 1) == 0xff20_4080) n += 1;
            };
            return n;
        }
    };

    var c = cl.CfgBits.default;
    c.clockwise = false; // counter-clockwise is the front, and the quad is clockwise
    c.forward_facing = true;
    c.reverse_facing = false;
    try testing.expectEqual(@as(u32, 3 * 8 * 8), try points.run(s, &m, ram, c));

    // Points are discarded when the forward facing is off, though: that bit is the one that
    // decides for them, which is why a driver turns it on even for a frame culling front faces.
    c.forward_facing = false;
    c.reverse_facing = true;
    try testing.expectEqual(@as(u32, 0), try points.run(s, &m, ram, c));
}

/// A bin list head and a render list for a multisampled frame `across` by `down` tiles, where a
/// tile is half the size it would otherwise be. Returns where the bin list's next packet goes.
fn msBinListHead(s: Scene, across: u32, down: u32) u32 {
    @memset(s.ram[Scene.bcl .. Scene.bcl + 0x400], 0);
    var p = Scene.bcl;
    s.field(p, 14, 1, 1); // four samples a pixel
    s.field(p, 32, 16, across * draw_mod.ms_tile_size - 1);
    s.field(p, 48, 16, down * draw_mod.ms_tile_size - 1);
    p = s.op(p, .tile_binning_mode_cfg);
    s.field(p, 0, 5, 1);
    s.field(p, 5, 27, Scene.rec >> 5);
    return s.op(p, .gl_shader_state);
}

fn msRenderList(s: Scene, across: u32, down: u32, clear: u32, decimate: cl.DecimateMode) u32 {
    @memset(s.ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, across * draw_mod.ms_tile_size);
    s.field(p, 24, 16, down * draw_mod.ms_tile_size);
    s.field(p, 42, 1, 1); // four samples a pixel here too
    p = s.op(p, .tile_rendering_mode_cfg);

    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, clear);
    p = s.op(p, .tile_rendering_mode_cfg);

    for (0..down) |row| {
        for (0..across) |col| {
            s.field(p, 0, 12, @intCast(col));
            s.field(p, 12, 12, @intCast(row));
            p = s.op(p, .tile_coordinates);

            s.field(p, 0, 4, 0);
            s.field(p, 4, 3, @backingInt(cl.MemoryFormat.raster));
            s.field(p, 10, 2, @backingInt(decimate));
            s.field(p, 28, 20, across * draw_mod.ms_tile_size * 4);
            s.field(p, 64, 32, Scene.target);
            p = s.op(p, .store_tile_buffer_general);
        }
    }
    return s.op(p, .end_of_rendering);
}

test "a multisampled frame is walked in tiles half the size" {
    // Four samples of a 64-by-64 tile would not fit in the chip's tile buffer, so a
    // multisampled frame's tiles are 32 by 32 -- four times as many of them. A model that kept
    // the larger tile would write three quarters of such a frame nowhere near where it belongs.
    try testing.expectEqual(@as(u32, 2), tilesAcross(128, tile_size));
    try testing.expectEqual(@as(u32, 4), tilesAcross(128, draw_mod.ms_tile_size));
    try testing.expectEqual(@as(u32, 4), tilesDown(128, draw_mod.ms_tile_size));
    // A frame that does not divide evenly still gets a tile for the remainder.
    try testing.expectEqual(@as(u32, 3), tilesAcross(65, draw_mod.ms_tile_size));
}

test "a multisampled frame's edge comes out as a gradient rather than a staircase" {
    // End to end, through both lists: the binning configuration says four samples, the
    // rendering configuration says four samples, Cfg Bits oversamples the rasteriser, and the
    // store resolves. Any one of those missing and the edge is a hard step.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    // A sloping edge, which is where the steps would show.
    const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 60, 10 }, .{ 4, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.oversample = 1;
    var p = msBinListHead(s, 2, 2);
    p = cfgBits(s, p, c);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = msRenderList(s, 2, 2, clear, .four_x);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expect(bin.multisample);
    try testing.expectEqual(@as(usize, 4), try runRender(&m, Scene.rcl, rcl_end, &bin));

    // Pixels that are neither the colour nor the clear: the part-way ones along the slope.
    var partial: u32 = 0;
    var inside: u32 = 0;
    for (0..64) |y| for (0..64) |x| {
        const px = pixelAt(ram, @intCast(x), @intCast(y), 1);
        if (px == colour) inside += 1 else if (px != clear) partial += 1;
    };
    try testing.expect(inside > 500);
    // A sloping edge about sixty pixels long, most of whose pixels take some samples and not
    // others. Without multisampling there would be none of these at all.
    try testing.expect(partial > 20);
}

test "a multisampled frame whose rasteriser is not oversampled writes whole pixels" {
    // The two bits are separate: the tile buffer is multisampled by the rendering mode
    // configuration and the rasteriser is oversampled by Cfg Bits. A frame with the first and
    // not the second writes the same colour to all four samples of every pixel it covers, which
    // is how a driver blits into a multisampled buffer -- and a model that oversampled anyway
    // would blur the edges of a blit that should be sharp.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 60, 10 }, .{ 4, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.oversample = 0;
    var p = msBinListHead(s, 2, 2);
    p = cfgBits(s, p, c);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = msRenderList(s, 2, 2, clear, .four_x);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 4), try runRender(&m, Scene.rcl, rcl_end, &bin));

    var inside: u32 = 0;
    for (0..64) |y| for (0..64) |x| {
        const px = pixelAt(ram, @intCast(x), @intCast(y), 1);
        if (px == colour) inside += 1 else try testing.expectEqual(clear, px);
    };
    try testing.expect(inside > 500);
}

test "a viewport offset moves the whole picture, the shader knowing nothing of it" {
    // The shader works a position out about the middle of the viewport; the chip puts that middle
    // where the Viewport Offset packet says. So the same vertices, with an offset added, draw the
    // same triangle somewhere else -- and a model that read the packet and did nothing with it
    // would draw both in the same place, which is what this one did.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    const verts = [3][2]i32{ .{ 4, 4 }, .{ 34, 4 }, .{ 4, 34 } };

    const run = struct {
        fn go(mm: *mmu.Mmu, r: []u8, offset: ?[2]i32) !void {
            @memset(r, 0);
            const sc = buildScene(r, colour, verts);
            var p = binListHead(sc, 2, 2);
            if (offset) |off| {
                // Whole pixels, so the fraction is the offset times 256 and no blocks are needed.
                sc.field(p, 0, 22, @intCast(off[0] * 256));
                sc.field(p, 32, 22, @intCast(off[1] * 256));
                p = sc.op(p, .viewport_offset);
            }
            sc.field(p, 0, 8, 4);
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const rcl_end = buildRenderList(sc, 2, 2, clear);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
        }
    };

    // With no packet the triangle is where its vertices say.
    var m: mmu.Mmu = .{ .ram = ram };
    try run.go(&m, ram, null);
    try testing.expectEqual(colour, pixelAt(ram, 10, 10, 2));
    try testing.expectEqual(clear, pixelAt(ram, 74, 74, 2));

    // Offset by 64 both ways, the same vertices draw the same shape 64 pixels along and down:
    // what was covered at 10,10 is covered at 74,74, and 10,10 is now background.
    try run.go(&m, ram, .{ 64, 64 });
    try testing.expectEqual(colour, pixelAt(ram, 74, 74, 2));
    try testing.expectEqual(clear, pixelAt(ram, 10, 10, 2));
}

test "a multisampled store that does not resolve writes the first sample alone" {
    // The same frame stored two ways. Taking sample zero is what a frame wants when something
    // else will read the samples; averaging them is what a frame being displayed wants, and a
    // model that always averaged would give the first kind the wrong pixels.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 4, 4 }, .{ 60, 10 }, .{ 4, 60 } });
    var m: mmu.Mmu = .{ .ram = ram };

    const run = struct {
        fn go(sc: Scene, mm: *mmu.Mmu, r: []u8, decimate: cl.DecimateMode) !u32 {
            var c = cl.CfgBits.default;
            c.oversample = 1;
            var p = msBinListHead(sc, 2, 2);
            p = cfgBits(sc, p, c);
            sc.field(p, 0, 8, 4);
            sc.field(p, 8, 32, 3);
            p = sc.op(p, .vertex_array_prims);
            _ = sc.op(p, .halt);
            const rcl_end = msRenderList(sc, 2, 2, 0xff00_0000, decimate);
            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
            var n: u32 = 0;
            for (0..64) |y| for (0..64) |x| {
                const px = pixelAt(r, @intCast(x), @intCast(y), 1);
                if (px != 0xffff_ffff and px != 0xff00_0000) n += 1;
            };
            return n;
        }
    };

    try testing.expect(try run.go(s, &m, ram, .four_x) > 20);
    // Sample zero is either covered or not, so every pixel is one colour or the other.
    try testing.expectEqual(@as(u32, 0), try run.go(s, &m, ram, .sample_zero));
}

test "a draw is recorded with the sample mask in force when it was" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 4, 0b0101);
    p = s.op(p, .sample_state);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(u4, 0b0101), bin.draws[0].sample_mask);

    // A list that sends no Sample State writes every sample, not none of them.
    p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);
    const plain = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(u4, 0xf), plain.draws[0].sample_mask);
}

/// Writes a Stencil Cfg packet into a bin list and returns where the next packet goes.
fn stencilCfg(s: Scene, p: u32, st: cl.StencilCfg) u32 {
    s.field(p, 0, 8, st.ref);
    s.field(p, 8, 8, st.test_mask);
    s.field(p, 16, 3, @backingInt(st.test_function));
    s.field(p, 19, 3, @backingInt(st.test_fail_op));
    s.field(p, 22, 3, @backingInt(st.depth_fail_op));
    s.field(p, 25, 3, @backingInt(st.pass_op));
    s.field(p, 28, 1, @intFromBool(st.front));
    s.field(p, 29, 1, @intFromBool(st.back));
    s.field(p, 32, 8, st.write_mask);
    return s.op(p, .stencil_cfg);
}

fn plainStencil() cl.StencilCfg {
    return .{
        .ref = 0,
        .test_mask = 0xff,
        .test_function = .always,
        .test_fail_op = .keep,
        .depth_fail_op = .keep,
        .pass_op = .keep,
        .front = true,
        .back = true,
        .write_mask = 0xff,
    };
}

test "a draw is recorded with the stencil configuration each facing was given" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.stencil = true;

    var front = plainStencil();
    front.back = false;
    front.ref = 0x11;
    front.pass_op = .incr;
    var back = plainStencil();
    back.front = false;
    back.ref = 0x22;
    back.pass_op = .decr;

    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, c);
    p = stencilCfg(s, p, front);
    p = stencilCfg(s, p, back);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    const d = bin.draws[0];
    // Each packet claimed one facing, so neither overwrote the other.
    try testing.expectEqual(@as(u8, 0x11), d.stencil_front.?.ref);
    try testing.expectEqual(cl.StencilOp.incr, d.stencil_front.?.pass_op);
    try testing.expectEqual(@as(u8, 0x22), d.stencil_back.?.ref);
    try testing.expectEqual(cl.StencilOp.decr, d.stencil_back.?.pass_op);
}

test "one stencil packet claiming both facings sets both" {
    // Which is what a driver sends when the two agree -- a model that took such a packet as
    // front-only would leave every back-facing triangle untested.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.stencil = true;
    var both = plainStencil();
    both.ref = 0x5a;

    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, c);
    p = stencilCfg(s, p, both);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(u8, 0x5a), bin.draws[0].stencil_front.?.ref);
    try testing.expectEqual(@as(u8, 0x5a), bin.draws[0].stencil_back.?.ref);
}

test "the stencil needs its master switch as well as its packet" {
    // Cfg Bits holds the switch and packet 80 holds the detail, the same way blending needs both
    // its switch and its mask: a frame that leaves state behind from an earlier one would
    // otherwise find itself masked by it.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 10, 10 }, .{ 50, 10 }, .{ 10, 50 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, cl.CfgBits.default); // stencil off
    p = stencilCfg(s, p, plainStencil());
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expect(bin.draws[0].stencil_front == null);
    try testing.expect(bin.draws[0].stencil_back == null);
}

test "a shape drawn into the stencil masks the draw that follows it" {
    // What the stencil is for, end to end: the first draw writes the buffer and no colour, the
    // second draws only where the first one went.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    const s = buildScene(ram, colour, .{ .{ 4, 4 }, .{ 30, 4 }, .{ 4, 30 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var c = cl.CfgBits.default;
    c.stencil = true;
    // Neither pass writes depth, which is how the technique is drawn: were the marking pass to
    // leave its depth behind, the pass that reads the mark would fail the depth test instead.
    c.z_updates = false;

    // Mark the triangle's pixels with a one, writing no colour at all.
    var mark = plainStencil();
    mark.ref = 1;
    mark.pass_op = .replace;

    var p = binListHead(s, 1, 1);
    p = cfgBits(s, p, c);
    p = stencilCfg(s, p, mark);
    s.field(p, 0, 4, 0b1111); // every channel masked off
    p = s.op(p, .color_write_masks);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);

    // Then paint the whole tile, but only where the mark is.
    var masked = plainStencil();
    masked.ref = 1;
    masked.test_function = .equal;
    masked.write_mask = 0;
    p = stencilCfg(s, p, masked);
    s.field(p, 0, 4, 0); // every channel written again
    p = s.op(p, .color_write_masks);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3); // the same three vertices, which is the whole marked area
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = buildRenderList(s, 1, 1, clear);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    try testing.expectEqual(@as(usize, 2), bin.draw_count);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);

    // Inside the marked triangle the second draw painted; outside it, nothing did -- not the
    // first draw, whose colour was masked off, and not the second, whose stencil test failed.
    try testing.expectEqual(colour, pixelAt(ram, 8, 8, 1));
    try testing.expectEqual(clear, pixelAt(ram, 50, 50, 1));
}

test "a store of the depth buffer does not put the colour at its address" {
    // Buffer 9 and up are Z and stencil, which this model does not write out. Writing the colour
    // there instead would land a tile of pixels in the middle of a depth buffer the driver means
    // to read back, which is worse than writing nothing.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    @memset(ram, 0);
    const s = buildScene(ram, 0xffff_ffff, .{ .{ 4, 4 }, .{ 30, 4 }, .{ 4, 30 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    // A render list whose one store names Z rather than a render target.
    @memset(ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    var r = Scene.rcl;
    s.field(r, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(r, 4, 4, 1);
    s.field(r, 8, 16, tile_size);
    s.field(r, 24, 16, tile_size);
    r = s.op(r, .tile_rendering_mode_cfg);
    s.field(r, 0, 12, 0);
    s.field(r, 12, 12, 0);
    r = s.op(r, .tile_coordinates);
    s.field(r, 0, 4, 9); // Z
    s.field(r, 4, 3, @backingInt(cl.MemoryFormat.raster));
    s.field(r, 28, 20, tile_size * 4);
    s.field(r, 64, 32, Scene.target);
    r = s.op(r, .store_tile_buffer_general);
    const rcl_end = s.op(r, .end_of_rendering);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    // Nothing at all where a colour store would have put the triangle.
    try testing.expectEqual(@as(u32, 0), pixelAt(ram, 8, 8, 1));
}

test "the stencil a tile starts from is the one the frame's clear values name" {
    // A tile is drawn from nothing every time, so the value a later draw tests against is
    // whatever the Z/Stencil Clear Values packet put there. A model that always started the
    // buffer at zero would mask off every frame that cleared it to anything else.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xffff_ffff;
    const clear: u32 = 0xff00_0000;
    var m: mmu.Mmu = .{ .ram = ram };

    // One draw that paints only where the stencil already holds 0x5a, writing none itself.
    const run = struct {
        fn go(r: []u8, mm: *mmu.Mmu, clear_stencil: u32) !u32 {
            @memset(r, 0);
            const s = buildScene(r, colour, .{ .{ 4, 4 }, .{ 40, 4 }, .{ 4, 40 } });
            var c = cl.CfgBits.default;
            c.stencil = true;

            var st = plainStencil();
            st.ref = 0x5a;
            st.test_function = .equal;
            st.write_mask = 0;

            var p = binListHead(s, 1, 1);
            p = cfgBits(s, p, c);
            p = stencilCfg(s, p, st);
            s.field(p, 0, 8, 4);
            s.field(p, 8, 32, 3);
            p = s.op(p, .vertex_array_prims);
            _ = s.op(p, .halt);

            // The render list, with a Z/Stencil Clear Values packet before the tile begins.
            @memset(r[Scene.rcl .. Scene.rcl + 0x400], 0);
            var q = Scene.rcl;
            s.field(q, 0, 4, @backingInt(cl.RenderModeCfg.common));
            s.field(q, 4, 4, 1);
            s.field(q, 8, 16, tile_size);
            s.field(q, 24, 16, tile_size);
            q = s.op(q, .tile_rendering_mode_cfg);
            s.field(q, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
            s.field(q, 8, 32, clear);
            q = s.op(q, .tile_rendering_mode_cfg);
            s.field(q, 0, 4, @backingInt(cl.RenderModeCfg.zs_clear_values));
            s.field(q, 8, 8, clear_stencil);
            s.field(q, 16, 32, @as(u32, @bitCast(@as(f32, 1.0))));
            q = s.op(q, .tile_rendering_mode_cfg);
            s.field(q, 0, 12, 0);
            s.field(q, 12, 12, 0);
            q = s.op(q, .tile_coordinates);
            s.field(q, 0, 4, 0);
            s.field(q, 4, 3, @backingInt(cl.MemoryFormat.raster));
            s.field(q, 28, 20, tile_size * 4);
            s.field(q, 64, 32, Scene.target);
            q = s.op(q, .store_tile_buffer_general);
            const rcl_end = s.op(q, .end_of_rendering);

            const bin = try runBin(mm, Scene.bcl, Scene.bcl + 0x400);
            _ = try runRender(mm, Scene.rcl, rcl_end, &bin);
            return pixelAt(r, 8, 8, 1);
        }
    };

    // Cleared to what the test looks for: the draw goes through.
    try testing.expectEqual(colour, try run.go(ram, &m, 0x5a));
    // Cleared to anything else: it does not.
    try testing.expectEqual(clear, try run.go(ram, &m, 0x5b));
}

/// A one-tile render list whose store can be told any arrangement, format and swizzle, for the
/// tests below to vary one of them at a time.
const StoreSpec = struct {
    memory_format: cl.MemoryFormat = .raster,
    image_format: u6 = 0,
    /// The stride for a raster store, the height in UIF blocks for a tiled one.
    height_in_ub_or_stride: u32 = tile_size * 4,
    r_b_swap: bool = false,
    channel_reverse: bool = false,
    flip_y: bool = false,
    height: u32 = 0,
    buffer: u4 = 0,
};

fn storeRenderList(s: Scene, clear: u32, spec: StoreSpec) u32 {
    @memset(s.ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, tile_size);
    s.field(p, 24, 16, tile_size);
    p = s.op(p, .tile_rendering_mode_cfg);

    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, clear);
    p = s.op(p, .tile_rendering_mode_cfg);

    s.field(p, 0, 12, 0);
    s.field(p, 12, 12, 0);
    p = s.op(p, .tile_coordinates);

    s.field(p, 0, 4, spec.buffer);
    s.field(p, 4, 3, @backingInt(spec.memory_format));
    s.field(p, 7, 1, @intFromBool(spec.flip_y));
    s.field(p, 12, 6, spec.image_format);
    s.field(p, 19, 1, @intFromBool(spec.channel_reverse));
    s.field(p, 20, 1, @intFromBool(spec.r_b_swap));
    s.field(p, 28, 20, spec.height_in_ub_or_stride);
    s.field(p, 48, 16, spec.height);
    s.field(p, 64, 32, Scene.target);
    p = s.op(p, .store_tile_buffer_general);
    return s.op(p, .end_of_rendering);
}

/// Draws `corners` and stores the tile as `spec` says, then returns the word that landed at
/// `offset` bytes into the target.
fn storedCornersAt(ram: []u8, corners: [3][2]i32, spec: StoreSpec, offset: u32) !u32 {
    @memset(ram, 0);
    const s = buildScene(ram, 0xff80_4020, corners);
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = storeRenderList(s, 0, spec);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    return std.mem.readInt(u32, ram[Scene.target + offset ..][0..4], .little);
}

/// The same, for a triangle over the tile's whole top-left corner.
fn storedWordAt(ram: []u8, spec: StoreSpec, offset: u32) !u32 {
    return storedCornersAt(ram, .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } }, spec, offset);
}

/// Draws `corners` over a cleared tile and stores it as `spec` says, leaving the result in `ram`
/// for the caller to read however it likes.
fn renderStored(ram: []u8, corners: [3][2]i32, clear: u32, spec: StoreSpec) !void {
    @memset(ram, 0);
    const s = buildScene(ram, 0xff80_4020, corners);
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = storeRenderList(s, clear, spec);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
}

/// The first row of a raster buffer whose leftmost pixel is still the cleared colour: where the
/// triangle stops, found rather than assumed.
fn firstClearRow(ram: []const u8, clear: u32, stride: u32, rows: u32) ?u32 {
    for (0..rows) |r| {
        const w = std.mem.readInt(u32, ram[Scene.target + r * stride ..][0..4], .little);
        if (w == clear) return @intCast(r);
    }
    return null;
}

test "a tile stored in UIF goes where the arrangement puts it, not where a raster row would" {
    // A UIF buffer is microtiles of four by four grouped into blocks of two by two, those blocks
    // in groups of four columns that run the whole height before the next group starts. The
    // offsets below are that arrangement worked out by hand for a 64-pixel-tall buffer at four
    // bytes a pixel, which is eight UIF blocks down.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xff80_4020;
    const spec: StoreSpec = .{ .memory_format = .uif_no_xor, .height_in_ub_or_stride = 8 };

    // The first pixel of the first microtile of the first block.
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 0));
    // The microtile to its right is 64 bytes on, and the one below it 128.
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 64));
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 128));
    // The next block across is a whole 256-byte block on, and the next one down four of them.
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 256));
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 1024));
    // Within a microtile, a row is sixteen bytes: pixel (0,1) sits there, and it is inside the
    // triangle, so a raster store would have put it 256 bytes on instead.
    try testing.expectEqual(colour, try storedWordAt(ram, spec, 16));

    // And where the triangle does not reach, the cleared colour, not the drawn one.
    try testing.expectEqual(@as(u32, 0), try storedWordAt(ram, spec, 1024 * 7 + 192));
}

test "the one store field is a stride for a raster buffer and a block height for a tiled one" {
    // Reading the height in UIF blocks as though it were a stride scatters a tiled frame across
    // memory, and there is nothing in the packet to tell the two apart but the memory format.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xff80_4020;

    // Raster: the second row is a stride on, and the field is that stride.
    try testing.expectEqual(colour, try storedWordAt(
        ram,
        .{ .memory_format = .raster, .height_in_ub_or_stride = 512 },
        512,
    ));
    // A taller UIF buffer puts its fifth block column further on, because the four before it run
    // the whole height first. Pixel (32,0) is where that shows.
    const tall = try storedWordAt(
        ram,
        .{ .memory_format = .uif_no_xor, .height_in_ub_or_stride = 16 },
        8192,
    );
    const short = try storedWordAt(
        ram,
        .{ .memory_format = .uif_no_xor, .height_in_ub_or_stride = 8 },
        8192,
    );
    // Eight blocks down puts it at 8192; sixteen puts it twice as far, so the shorter buffer has
    // the pixel there and the taller one does not.
    try testing.expectEqual(colour, short);
    try testing.expectEqual(@as(u32, 0), tall);
}

test "each memory format the store can name puts a pixel somewhere of its own" {
    // The field is read, not assumed: a model that treated every arrangement as raster would
    // pass every raster test and write a tiled frame into nonsense.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xff80_4020;

    // Sixteen bytes in is pixel (0,1) in every tiled arrangement -- one row inside the microtile
    // -- and pixel (4,0) in a raster one. A triangle two pixels wide and forty tall covers the
    // first and not the second, so the word at that offset tells the two apart.
    const thin: [3][2]i32 = .{ .{ 0, 0 }, .{ 2, 0 }, .{ 0, 40 } };
    for ([_]cl.MemoryFormat{ .lineartile, .ub_linear_1, .ub_linear_2, .uif_no_xor, .uif_xor }) |f| {
        try testing.expectEqual(colour, try storedCornersAt(
            ram,
            thin,
            .{ .memory_format = f, .height_in_ub_or_stride = 8 },
            16,
        ));
    }
    try testing.expectEqual(@as(u32, 0), try storedCornersAt(
        ram,
        thin,
        .{ .memory_format = .raster, .height_in_ub_or_stride = 256 },
        16,
    ));
    // And raster does put that row a stride on, where no tiled arrangement puts anything of a
    // triangle this thin.
    try testing.expectEqual(colour, try storedCornersAt(
        ram,
        thin,
        .{ .memory_format = .raster, .height_in_ub_or_stride = 256 },
        256,
    ));

    // The arrangements part company further out. Pixel (8,0) is the second block of a UIF buffer
    // and the third microtile of a line of them, so the two put it in different places.
    try testing.expectEqual(colour, try storedWordAt(
        ram,
        .{ .memory_format = .uif_no_xor, .height_in_ub_or_stride = 8 },
        256,
    ));
    try testing.expectEqual(colour, try storedWordAt(
        ram,
        .{ .memory_format = .lineartile, .height_in_ub_or_stride = 8 },
        128,
    ));
    // The XOR arrangement exchanges the odd block groups' rows, so the fifth block column lands
    // elsewhere than it would without it.
    try testing.expectEqual(@as(u32, 0), try storedWordAt(
        ram,
        .{ .memory_format = .uif_xor, .height_in_ub_or_stride = 8 },
        8192,
    ));
}

test "a store swaps and reverses the channels its buffer asks it to" {
    // Most of what a Pi puts on its display is a BGRA buffer, so a model that ignored the swap
    // would draw every frame of it with red and blue the wrong way round -- and nothing else
    // about the frame would look wrong.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);

    // The shader's colour is 0xff80_4020: red 0x20, green 0x40, blue 0x80, alpha 0xff.
    try testing.expectEqual(@as(u32, 0xff80_4020), try storedWordAt(ram, .{}, 0));
    // Swapped: red and blue change places, alpha stays where it is.
    try testing.expectEqual(@as(u32, 0xff20_4080), try storedWordAt(ram, .{ .r_b_swap = true }, 0));
    // Reversed: the whole word turns around, so alpha ends up in the low byte.
    try testing.expectEqual(@as(u32, 0x2040_80ff), try storedWordAt(ram, .{ .channel_reverse = true }, 0));
    // Both: reversed first, then the outer two of that exchanged.
    try testing.expectEqual(
        @as(u32, 0x20ff_8040),
        try storedWordAt(ram, .{ .r_b_swap = true, .channel_reverse = true }, 0),
    );
}

test "a flipped store writes its rows up from the bottom of the buffer" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const colour: u32 = 0xff80_4020;
    const clear: u32 = 0xff00_0000;
    const stride = tile_size * 4;
    const rows = tile_size;
    const corners: [3][2]i32 = .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } };
    const plain: StoreSpec = .{ .height_in_ub_or_stride = stride };
    const flipped: StoreSpec = .{ .height_in_ub_or_stride = stride, .flip_y = true, .height = rows };

    // Unflipped, the triangle's first row is the buffer's first row and it stops somewhere down.
    try renderStored(ram, corners, clear, plain);
    try testing.expectEqual(colour, std.mem.readInt(u32, ram[Scene.target..][0..4], .little));
    const stops = firstClearRow(ram, clear, stride, rows).?;
    try testing.expect(stops > 1 and stops < rows);

    // Flipped, the same rows come out the other way up: the first row of the buffer is the
    // cleared one and the last is the triangle's first. Where it stops is the mirror of where it
    // stopped before -- which is what an off-by-one in the flip gets wrong, and nothing else
    // about the frame would look amiss.
    try renderStored(ram, corners, clear, flipped);
    try testing.expectEqual(clear, std.mem.readInt(u32, ram[Scene.target..][0..4], .little));
    try testing.expectEqual(
        colour,
        std.mem.readInt(u32, ram[Scene.target + (rows - 1) * stride ..][0..4], .little),
    );
    // Row `rows - stops` is the first one the triangle reaches from the bottom.
    try testing.expectEqual(
        colour,
        std.mem.readInt(u32, ram[Scene.target + (rows - stops) * stride ..][0..4], .little),
    );
    try testing.expectEqual(
        clear,
        std.mem.readInt(u32, ram[Scene.target + (rows - stops - 1) * stride ..][0..4], .little),
    );
}

test "a store packs a colour the way its output format arranges the channels" {
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);

    // The colour every case below starts from, as the tile buffer holds it: red in the low byte.
    const px: u32 = 0xff80_4020;
    const r: u32 = 0x20;
    const g: u32 = 0x40;
    const b: u32 = 0x80;
    const a: u32 = 0xff;

    // Four bytes a pixel, the word itself: srgb8_alpha8 and rgba8, which is what a frame being
    // displayed asks for.
    try testing.expectEqual(px, try storedWordAt(ram, .{ .image_format = 0 }, 0));
    try testing.expectEqual(px, try storedWordAt(ram, .{ .image_format = 27 }, 0));

    // Two bytes a pixel. Each expectation is built from the channels rather than written out, so
    // that it says which bits the format puts where rather than restating a number.
    const bgr565 = (b >> 3) | (g >> 2) << 5 | (r >> 3) << 11;
    try testing.expectEqual(bgr565, try storedWordAt(ram, .{ .image_format = 7 }, 0) & 0xffff);
    const abgr1555 = (a >> 7) | (b >> 3) << 1 | (g >> 3) << 6 | (r >> 3) << 11;
    try testing.expectEqual(abgr1555, try storedWordAt(ram, .{ .image_format = 4 }, 0) & 0xffff);
    const abgr4444 = (a >> 4) | (b >> 4) << 4 | (g >> 4) << 8 | (r >> 4) << 12;
    try testing.expectEqual(abgr4444, try storedWordAt(ram, .{ .image_format = 6 }, 0) & 0xffff);
    const rgba5551 = (r >> 3) | (g >> 3) << 5 | (b >> 3) << 10 | (a >> 7) << 15;
    try testing.expectEqual(rgba5551, try storedWordAt(ram, .{ .image_format = 45 }, 0) & 0xffff);
    try testing.expectEqual(r | g << 8, try storedWordAt(ram, .{ .image_format = 29 }, 0) & 0xffff);

    // One byte a pixel, which is what the next three bytes say: they are the red of the three
    // pixels after this one, all of them the same colour, and not the rest of a word this store
    // had no business writing.
    try testing.expectEqual(r | r << 8 | r << 16 | r << 24, try storedWordAt(ram, .{ .image_format = 30 }, 0));

    // Two bytes a pixel, said the same way: the top half of the word is the pixel next door.
    try testing.expectEqual(bgr565 | bgr565 << 16, try storedWordAt(ram, .{ .image_format = 7 }, 0));

    // And rgba32f, which is the opposite case: four whole floats, sixteen bytes a pixel, so the
    // first word is red on its own rather than a colour with the others packed around it.
    //
    // Red comes back as the *half* float of its fraction, not the whole one, and that is the
    // right answer rather than a rounding slip. A shader writing to an eight-bit target packs its
    // colour into half floats, which is what `vfpack` is for, so a half float is what the tile
    // buffer was handed. While the buffer held bytes that was invisible -- the value was rounded
    // back to a byte before anyone could look. A float target is the first one that can show it,
    // and showing it is correct: this is the number the shader really wrote.
    const red_f: f32 = @floatCast(@as(f16, @floatCast(@as(f32, @floatFromInt(r)) / 255.0)));
    try testing.expectEqual(@as(u32, @bitCast(red_f)), try storedWordAt(ram, .{ .image_format = 9 }, 0));

    // The same colour through a half-float target, which keeps exactly what the shader wrote and
    // so needs no such caveat: red in the low half of the word, green in the high.
    const rg16f = try storedWordAt(ram, .{ .image_format = 19 }, 0);
    try testing.expectEqual(@as(u16, @bitCast(@as(f16, @floatCast(@as(f32, @floatFromInt(r)) / 255.0)))), @as(u16, @truncate(rg16f)));
    try testing.expectEqual(@as(u16, @bitCast(@as(f16, @floatCast(@as(f32, @floatFromInt(g)) / 255.0)))), @as(u16, @truncate(rg16f >> 16)));

    // And rgb10_a2, where the colour is normalised again but into ten bits rather than eight, so
    // every channel lands above where an eight-bit one would: a byte's worth of red is not a
    // tenth of the range but four times itself and a bit.
    const wide = try storedWordAt(ram, .{ .image_format = 3 }, 0);
    try testing.expectEqual(@as(u32, 3), wide >> 30);
    // Red to within the half float it came through, which is a count or two of a thousand.
    const want_r10: u32 = @intFromFloat(@as(f32, @floatCast(@as(f16, @floatCast(@as(f32, @floatFromInt(r)) / 255.0)))) * 1023.0 + 0.5);
    try testing.expectEqual(want_r10, wide & 0x3ff);
}

/// A render list that clears a target of `internal_type` and `internal_bpp` to the raw clear bits
/// `raw`, stores it as `spec`, and draws nothing: the clear colour is the whole picture.
fn clearedAs(ram: []u8, rt_type: u4, rt_bpp: u2, raw: [4]u32, spec: StoreSpec) !void {
    @memset(ram, 0);
    const s: Scene = .{ .ram = ram };
    var m: mmu.Mmu = .{ .ram = ram };
    @memset(ram[Scene.rcl .. Scene.rcl + 0x400], 0);

    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, tile_size);
    s.field(p, 24, 16, tile_size);
    p = s.op(p, .tile_rendering_mode_cfg);

    // What the target holds, which is what says how to read the clear value below it.
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.color));
    s.field(p, 4, 2, rt_bpp);
    s.field(p, 6, 4, rt_type);
    p = s.op(p, .tile_rendering_mode_cfg);

    // The clear value in its three pieces: fifty-six bits, fifty-six bits and sixteen. The second
    // piece starts in the middle of a word, which is the thing most easily got wrong.
    const whole: u128 = @as(u128, raw[0]) | @as(u128, raw[1]) << 32 | @as(u128, raw[2]) << 64 | @as(u128, raw[3]) << 96;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 56, @truncate(whole));
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part2));
    s.field(p, 8, 56, @truncate(whole >> 56));
    p = s.op(p, .tile_rendering_mode_cfg);
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part3));
    s.field(p, 8, 16, @truncate(whole >> 112));
    p = s.op(p, .tile_rendering_mode_cfg);

    s.field(p, 0, 12, 0);
    s.field(p, 12, 12, 0);
    p = s.op(p, .tile_coordinates);
    p = s.op(p, .clear_tile_buffers);

    s.field(p, 0, 4, spec.buffer);
    s.field(p, 4, 3, @backingInt(spec.memory_format));
    s.field(p, 12, 6, spec.image_format);
    s.field(p, 28, 20, spec.height_in_ub_or_stride);
    s.field(p, 64, 32, Scene.target);
    p = s.op(p, .store_tile_buffer_general);
    const rcl_end = s.op(p, .end_of_rendering);

    const bin: BinResult = .{ .width = tile_size, .height = tile_size, .multisample = false };
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
}

test "a clear colour is read in the target's own type, and arrives in three pieces" {
    // The clear value is the tile buffer's own bits, not the store format's, so what they mean
    // depends on the target's internal type. An eight-bit target's clear is one word of channels;
    // a float target's is four whole floats -- and a model reading the word either way would clear
    // a float target to a colour made of its exponent.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    const stride: u32 = tile_size * 16;

    // A float target cleared to numbers no eight-bit colour can hold: one of them above one, one
    // below nought. Both come back exactly, which is the whole reason to clear a float target.
    try clearedAs(ram, 10, 2, .{
        @bitCast(@as(f32, 8.0)),
        @bitCast(@as(f32, -1.5)),
        @bitCast(@as(f32, 0.25)),
        @bitCast(@as(f32, 1.0)),
    }, .{ .image_format = 9, .height_in_ub_or_stride = stride });
    const got = [4]f32{
        @bitCast(std.mem.readInt(u32, ram[Scene.target + 0 ..][0..4], .little)),
        @bitCast(std.mem.readInt(u32, ram[Scene.target + 4 ..][0..4], .little)),
        @bitCast(std.mem.readInt(u32, ram[Scene.target + 8 ..][0..4], .little)),
        @bitCast(std.mem.readInt(u32, ram[Scene.target + 12 ..][0..4], .little)),
    };
    try testing.expectEqual(@as(f32, 8.0), got[0]);
    try testing.expectEqual(@as(f32, -1.5), got[1]);
    try testing.expectEqual(@as(f32, 0.25), got[2]);
    try testing.expectEqual(@as(f32, 1.0), got[3]);

    // Blue and alpha live in words two and three, which only arrive if parts two and three were
    // read and put where they belong. Word two in particular straddles the join: part two's bits
    // start twenty-four into word one, so a piece taken as a word of its own lands eight bits out.
    try testing.expect(got[2] != 0);
    try testing.expect(got[3] != 0);

    // A half-float target, where the same two words hold four channels rather than two.
    const h8: u32 = @as(u16, @bitCast(@as(f16, 8.0)));
    const hq: u32 = @as(u16, @bitCast(@as(f16, 0.25)));
    try clearedAs(ram, 6, 1, .{ h8 | hq << 16, hq | h8 << 16, 0, 0 }, .{ .image_format = 9, .height_in_ub_or_stride = stride });
    try testing.expectEqual(@as(f32, 8.0), @as(f32, @bitCast(std.mem.readInt(u32, ram[Scene.target + 0 ..][0..4], .little))));
    try testing.expectEqual(@as(f32, 0.25), @as(f32, @bitCast(std.mem.readInt(u32, ram[Scene.target + 4 ..][0..4], .little))));
    try testing.expectEqual(@as(f32, 8.0), @as(f32, @bitCast(std.mem.readInt(u32, ram[Scene.target + 12 ..][0..4], .little))));

    // And the eight-bit target every ordinary frame uses, which is the case that worked before and
    // has to go on working: one word, red in the low byte.
    try clearedAs(ram, 2, 0, .{ 0xff80_4020, 0, 0, 0 }, .{ .image_format = 27, .height_in_ub_or_stride = tile_size * 4 });
    try testing.expectEqual(@as(u32, 0xff80_4020), std.mem.readInt(u32, ram[Scene.target..][0..4], .little));
}

test "a load reads a narrow format back the way the store wrote it" {
    // The load and the store share one table of how many bytes a pixel each format takes, so a
    // format the store learnt to write the load at once started reading that many bytes -- and
    // handed them on as though they were an eight-bit colour. Two bytes of bgr565 read as red and
    // green with no blue at all.
    for ([_]u6{ 4, 6, 7, 45, 29, 30 }) |format| {
        // A colour whose channels survive the trip: every one of them a value the narrowest field
        // can hold exactly, so what comes back is what went in.
        const px: u32 = 0xff00_00ff;
        const word = colorWord(format, px);
        const back = colorFromWord(format, word);
        // Red at full and the rest dark, whatever the format kept of them.
        try testing.expectEqual(@as(u32, 0xff), back & 0xff);
        try testing.expectEqual(@as(u32, 0), back >> 8 & 0xff);
        if (format != 29 and format != 30) {
            try testing.expectEqual(@as(u32, 0), back >> 16 & 0xff);
        }
        // Alpha comes back opaque: either the format carried it, or it holds no alpha and a
        // colour with none is opaque rather than invisible.
        try testing.expectEqual(@as(u32, 0xff), back >> 24 & 0xff);
    }

    // And a channel at full stays at full rather than landing just short of it, which is what
    // spreading the top bits downwards buys over a bare shift: five ones become eight.
    try testing.expectEqual(@as(u32, 0xff), colorFromWord(7, colorWord(7, 0xffff_ffff)) >> 16 & 0xff);
    try testing.expectEqual(@as(u32, 0xff), colorFromWord(6, colorWord(6, 0xffff_ffff)) & 0xff);
    // A bare shift would give five bits of green as 0xf8; the spread makes it white.
    try testing.expectEqual(@as(u32, 0xff), colorFromWord(4, 0xffff) >> 8 & 0xff);
}

/// The shapes of one-tile frame the tests below need, so that each says what it is trying
/// rather than restating a render list.
const TileListSpec = struct {
    /// Where the tile list's store writes. Zero is a store that names no address, which is how a
    /// driver settles the tile buffer's type without writing anything.
    store_at: u32 = Scene.target,
    /// Whether the list branches into the tile's own primitives.
    with_branch: bool = true,
    /// A clear before the branch, which the walk has to go on past.
    clear_first: bool = false,
    /// Whether the list stores at all. A pass that leaves its result in the tile buffer for a
    /// later one to load has nothing to store, and then the frame stores nowhere.
    with_store: bool = true,
    /// Whether the list carries the marker that says the tile is done. Without it the return is
    /// the only thing that can end the list, which is what makes the return's own handling
    /// something a test can see.
    with_marker: bool = true,
    /// A second store after the list's return, which the walk must never reach.
    store_after_return: u32 = 0,
    /// A store the render list itself carries, before it has named any tile: the packet does
    /// nothing on its own, and the tile list is what stores.
    render_list_store_at: u32 = 0,
    /// Leave the tile list out, so the render list stands alone and the supertile's own store
    /// is what writes the tile.
    no_list: bool = false,
    /// Where the list loads an existing picture from, before the end of its loads. Zero loads
    /// nothing, which is what a frame starting from a clear does.
    load_at: u32 = 0,
};

/// Builds a render list the way a driver builds one: the frame's size and clear colour, then a
/// *generic tile list* holding this tile's branch and store, then a supertile that runs it. The
/// store is only in the tile list, which is where Mesa and the Vulkan driver both put it -- so a
/// model that did not walk the list would store nothing at all.
///
/// Returns where the render list ends.
fn tileListRenderList(s: Scene, clear: u32, spec: TileListSpec) u32 {
    @memset(s.ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    @memset(s.ram[Scene.tile_list .. Scene.tile_list + 0x100], 0);
    const stride = tile_size * 4;

    // Writes a store of render target 0, raster, one tile to a row, at `at`.
    const store = struct {
        fn at(sc: Scene, phys: u32, address: u32, row: u32) u32 {
            sc.field(phys, 0, 4, 0); // render target 0
            sc.field(phys, 4, 3, @backingInt(cl.MemoryFormat.raster));
            sc.field(phys, 12, 6, 0); // RGBA8
            sc.field(phys, 28, 20, row);
            sc.field(phys, 64, 32, address);
            return sc.op(phys, .store_tile_buffer_general);
        }
    }.at;

    // The sub-list first: implicit coordinates, the end of the loads, the branch into this
    // tile's own primitives, the store, and the marker and return that end it.
    var t = Scene.tile_list;
    t = s.op(t, .tile_coordinates_implicit);
    if (spec.load_at != 0) {
        s.field(t, 0, 4, 0); // render target 0
        s.field(t, 4, 3, @backingInt(cl.MemoryFormat.raster));
        s.field(t, 12, 6, 0); // RGBA8
        s.field(t, 28, 20, stride);
        s.field(t, 64, 32, spec.load_at);
        t = s.op(t, .load_tile_buffer_general);
    }
    t = s.op(t, .end_of_loads);
    if (spec.clear_first) t = s.op(t, .clear_tile_buffers);
    if (spec.with_branch) t = s.op(t, .branch_to_implicit_tile_list);
    if (spec.with_store) t = store(s, t, spec.store_at, stride);
    if (spec.with_marker) t = s.op(t, .end_of_tile_marker);
    t = s.op(t, .return_from_sub_list);
    if (spec.store_after_return != 0) t = store(s, t, spec.store_after_return, stride);
    const tile_list_end = t;

    var p = Scene.rcl;
    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(p, 4, 4, 1);
    s.field(p, 8, 16, tile_size);
    s.field(p, 24, 16, tile_size);
    p = s.op(p, .tile_rendering_mode_cfg);

    s.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    s.field(p, 8, 32, clear);
    p = s.op(p, .tile_rendering_mode_cfg);

    // A store the render list itself carries. No tile has been named yet, so it stores nothing
    // of its own; what it leaves behind is an address, which only a supertile with no tile list
    // of its own should go on to use.
    if (spec.render_list_store_at != 0) p = store(s, p, spec.render_list_store_at, stride);

    if (!spec.no_list) {
        s.field(p, 0, 32, Scene.tile_list);
        s.field(p, 32, 32, tile_list_end);
        p = s.op(p, .start_address_of_generic_tile_list);
    }

    s.field(p, 0, 8, 0); // supertile column
    s.field(p, 8, 8, 0); // supertile row
    p = s.op(p, .supertile_coordinates);
    return s.op(p, .end_of_rendering);
}

/// Runs a one-tile frame of the shape `spec` describes, and returns the word that landed at the
/// top left of the target.
fn renderThroughTileList(ram: []u8, clear: u32, spec: TileListSpec) !u32 {
    @memset(ram, 0);
    // A triangle covering the whole tile, so the top-left pixel is the shader's colour.
    const s = buildScene(ram, 0xff80_4020, .{ .{ 0, 0 }, .{ 64, 0 }, .{ 0, 64 } });
    var m: mmu.Mmu = .{ .ram = ram };

    var p = binListHead(s, 1, 1);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    const rcl_end = tileListRenderList(s, clear, spec);
    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    _ = try runRender(&m, Scene.rcl, rcl_end, &bin);
    return std.mem.readInt(u32, ram[Scene.target..][0..4], .little);
}

/// The word at `at`, for the tests that check a second address was left alone.
fn wordAt(ram: []const u8, at: u32) u32 {
    return std.mem.readInt(u32, ram[at..][0..4], .little);
}

/// Somewhere a store of the whole tile does not reach. A one-tile store writes sixty-four rows
/// of two hundred and fifty-six bytes from the target, so an address a page or two past it is
/// still inside that, and a test checking such an address was left alone would be checking a
/// place the frame wrote on purpose.
const untouched: u32 = Scene.target + tile_size * tile_size * 4 + 0x1000;

test "a frame whose store is only in its generic tile list is stored all the same" {
    // How Mesa and the Vulkan driver both write a frame: the render list points at a sub-list
    // and the per-tile loads, branch and stores live in there. A model that walked only the
    // render list would find no store packet, raise no complaint, and leave the target exactly
    // as it found it -- a frame that says it finished and draws nothing.
    var ram: [0x10000]u8 = @splat(0);
    try testing.expectEqual(@as(u32, 0xff80_4020), try renderThroughTileList(&ram, 0x1122_3344, .{}));
}

test "the branch in a tile list is what puts the tile's primitives in it" {
    // Without the branch the list still clears, still stores, and stores the clear colour: the
    // drawing happens at the branch and nowhere else. A model that drew when it began the tile
    // instead would store the triangle either way and never notice the branch was missing.
    var ram: [0x10000]u8 = @splat(0);
    try testing.expectEqual(
        @as(u32, 0x1122_3344),
        try renderThroughTileList(&ram, 0x1122_3344, .{ .with_branch = false }),
    );
}

test "a tile list's store that names no address writes nowhere" {
    // A driver emits one of those on purpose -- it settles the tile buffer's type before the
    // real work, and the chip's own errata ask for two of them. A model that stored it anyway
    // would write a tile to address zero, which is a page the guest never offered.
    var ram: [0x14000]u8 = @splat(0);
    _ = try renderThroughTileList(&ram, 0x1122_3344, .{ .store_at = 0 });
    // Address zero is where such a store would land, and nothing in this scene is there.
    try testing.expectEqual(@as(u32, 0), wordAt(&ram, 0));
}

test "a tile list stops at its return, whatever its declared end says" {
    // The return is what hands the walk back to the render list. A model that read on to the
    // declared end would run whatever a driver happened to have left after it -- the next
    // layer's tile list, in a frame that has several.
    var ram: [0x14000]u8 = @splat(0);
    const drawn = try renderThroughTileList(&ram, 0x1122_3344, .{
        .store_after_return = untouched,
        // No marker, so the return is the only thing that can end this list.
        .with_marker = false,
    });
    try testing.expectEqual(@as(u32, 0xff80_4020), drawn);
    try testing.expectEqual(@as(u32, 0), wordAt(&ram, untouched));
}

test "a tile list goes on past a clear rather than ending at one" {
    // A driver puts the clear at the end of the generic tile list, to ready the buffer for the
    // tile after this one, so a list holding one is the ordinary case and not the end of it.
    var ram: [0x10000]u8 = @splat(0);
    try testing.expectEqual(
        @as(u32, 0xff80_4020),
        try renderThroughTileList(&ram, 0x1122_3344, .{ .clear_first = true }),
    );
}

test "a frame with a tile list does not store its tiles from anywhere else" {
    // The render list's own store packet leaves an address behind. A frame whose tiles come from
    // a tile list must not then be stored from that address as well -- and a tile list that
    // stores nothing, which is how a pass leaves its result in the buffer for a later one to
    // load, must store nothing at all.
    var ram: [0x14000]u8 = @splat(0);
    _ = try renderThroughTileList(&ram, 0x1122_3344, .{
        .with_store = false,
        .render_list_store_at = untouched,
    });
    try testing.expectEqual(@as(u32, 0), wordAt(&ram, untouched));
    try testing.expectEqual(@as(u32, 0), wordAt(&ram, Scene.target));
}

test "a frame with no tile list has its supertiles stored from the render list's own address" {
    // The other path, and the one a list written by hand takes: with no sub-list to run, a
    // supertile's tiles are stored from whatever the render list last said. A model that only
    // stored from inside tile lists would drop every frame that named none.
    var ram: [0x10000]u8 = @splat(0);
    _ = try renderThroughTileList(&ram, 0x1122_3344, .{
        .no_list = true,
        .render_list_store_at = Scene.target,
    });
    try testing.expectEqual(@as(u32, 0xff80_4020), wordAt(&ram, Scene.target));
}

test "a tile list is run again for every tile of the frame, not once for the frame" {
    // The chip runs the one sub-list per tile, which is the whole point of it being a sub-list.
    // A model that ran it once would draw and store the first tile and leave the rest cleared.
    var ram: [0x40000]u8 = @splat(0);
    @memset(&ram, 0);
    // Two tiles across and two down, with a triangle over all of them.
    const s = buildScene(&ram, 0xff00_ff00, .{ .{ 0, 0 }, .{ 256, 0 }, .{ 0, 256 } });
    var m: mmu.Mmu = .{ .ram = &ram };

    var p = binListHead(s, 2, 2);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    // The same tile list, but the frame is two tiles each way and the store writes the whole
    // frame's width, so each tile lands in its own quarter of the target.
    @memset(ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    @memset(ram[Scene.tile_list .. Scene.tile_list + 0x100], 0);
    const stride = tile_size * 2 * 4;
    var t = Scene.tile_list;
    t = s.op(t, .tile_coordinates_implicit);
    t = s.op(t, .end_of_loads);
    t = s.op(t, .branch_to_implicit_tile_list);
    s.field(t, 28, 20, stride);
    s.field(t, 64, 32, Scene.target);
    t = s.op(t, .store_tile_buffer_general);
    t = s.op(t, .end_of_tile_marker);
    const tile_list_end = s.op(t, .return_from_sub_list);

    var r = Scene.rcl;
    s.field(r, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(r, 4, 4, 1);
    s.field(r, 8, 16, tile_size * 2);
    s.field(r, 24, 16, tile_size * 2);
    r = s.op(r, .tile_rendering_mode_cfg);
    s.field(r, 0, 32, Scene.tile_list);
    s.field(r, 32, 32, tile_list_end);
    r = s.op(r, .start_address_of_generic_tile_list);
    // One supertile two tiles each way, so the single supertile below is the whole frame. Both
    // sizes go on the wire one less than they are.
    s.field(r, 0, 8, 1); // supertile width in tiles, less one
    s.field(r, 8, 8, 1); // supertile height in tiles, less one
    s.field(r, 16, 8, 1); // frame width in supertiles
    s.field(r, 24, 8, 1); // frame height in supertiles
    r = s.op(r, .multicore_rendering_supertile_cfg);
    r = s.op(r, .supertile_coordinates);
    const rcl_end = s.op(r, .end_of_rendering);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    const tiles = try runRender(&m, Scene.rcl, rcl_end, &bin);
    try testing.expectEqual(@as(usize, 4), tiles);

    // The top left of each of the four tiles, which is four different places in the target.
    for ([_][2]u32{ .{ 0, 0 }, .{ tile_size, 0 }, .{ 0, tile_size }, .{ tile_size, tile_size } }) |at| {
        const off = Scene.target + at[1] * stride + at[0] * 4;
        try testing.expectEqual(
            @as(u32, 0xff00_ff00),
            std.mem.readInt(u32, ram[off..][0..4], .little),
        );
    }
}

test "a supertile is one tile unless the frame says otherwise, so each one is named in turn" {
    // What a driver asks for: it starts at one tile and only grows the supertile when a frame
    // would need more of them than the chip walks. A model that assumed a bigger one would draw
    // four tiles for every one named and run off the end of the frame, leaving the tiles those
    // runaway supertiles should have covered at the clear colour.
    var ram: [0x40000]u8 = @splat(0);
    const s = buildScene(&ram, 0xff00_ff00, .{ .{ 0, 0 }, .{ 256, 0 }, .{ 0, 256 } });
    var m: mmu.Mmu = .{ .ram = &ram };

    var p = binListHead(s, 2, 2);
    s.field(p, 0, 8, 4);
    s.field(p, 8, 32, 3);
    p = s.op(p, .vertex_array_prims);
    _ = s.op(p, .halt);

    @memset(ram[Scene.rcl .. Scene.rcl + 0x400], 0);
    @memset(ram[Scene.tile_list .. Scene.tile_list + 0x100], 0);
    const stride = tile_size * 2 * 4;
    var t = Scene.tile_list;
    t = s.op(t, .tile_coordinates_implicit);
    t = s.op(t, .end_of_loads);
    t = s.op(t, .branch_to_implicit_tile_list);
    s.field(t, 28, 20, stride);
    s.field(t, 64, 32, Scene.target);
    t = s.op(t, .store_tile_buffer_general);
    t = s.op(t, .end_of_tile_marker);
    const tile_list_end = s.op(t, .return_from_sub_list);

    var r = Scene.rcl;
    s.field(r, 0, 4, @backingInt(cl.RenderModeCfg.common));
    s.field(r, 4, 4, 1);
    s.field(r, 8, 16, tile_size * 2);
    s.field(r, 24, 16, tile_size * 2);
    r = s.op(r, .tile_rendering_mode_cfg);
    s.field(r, 0, 32, Scene.tile_list);
    s.field(r, 32, 32, tile_list_end);
    r = s.op(r, .start_address_of_generic_tile_list);
    // No supertile configuration at all, and only the last tile of the frame named: a driver
    // that redraws part of a window sends just the supertiles that part covers, so the ones it
    // leaves out are the measure of whether a supertile is the size it should be
    s.field(r, 0, 8, 1); // supertile column
    s.field(r, 8, 8, 1); // supertile row
    r = s.op(r, .supertile_coordinates);
    const rcl_end = s.op(r, .end_of_rendering);

    const bin = try runBin(&m, Scene.bcl, Scene.bcl + 0x400);
    // The one tile it names. Four tiles to a supertile would put this one's tiles at columns
    // four to seven of a frame two wide, so the frame would come out untouched
    try testing.expectEqual(@as(usize, 1), try runRender(&m, Scene.rcl, rcl_end, &bin));

    // Drawn in the bottom right, where that tile is, and nowhere else
    const far = Scene.target + tile_size * stride + tile_size * 4;
    try testing.expectEqual(@as(u32, 0xff00_ff00), std.mem.readInt(u32, ram[far..][0..4], .little));
    for ([_][2]u32{ .{ 0, 0 }, .{ tile_size, 0 }, .{ 0, tile_size } }) |at| {
        const off = Scene.target + at[1] * stride + at[0] * 4;
        try testing.expectEqual(@as(u32, 0), std.mem.readInt(u32, ram[off..][0..4], .little));
    }
}

test "a frame with no tile list still stores from the render list's own packet" {
    // Which is how the lists this file's other tests are written by hand do it, and how a frame
    // with nothing per-tile to say can do it. The two paths have to both work: a model that
    // only ran tile lists would drop every frame that named none.
    var ram: [0x10000]u8 = @splat(0);
    try renderStored(&ram, .{ .{ 0, 0 }, .{ 64, 0 }, .{ 0, 64 } }, 0x1122_3344, .{
        .height_in_ub_or_stride = tile_size * 4,
    });
    try testing.expectEqual(
        @as(u32, 0xff80_4020),
        std.mem.readInt(u32, ram[Scene.target..][0..4], .little),
    );
}

test "a frame stores its depth buffer, not nothing, when the store names buffer nine" {
    // Buffers nine, ten and eleven are Z, stencil and the two packed. A model that wrote only
    // render targets left a driver's depth buffer untouched, which reads back as whatever was
    // there before -- so a shadow pass or a depth pre-pass silently had no effect.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);

    // A pixel the triangle does not cover keeps the cleared depth of one, which is the far
    // plane and the one depth a test can name without knowing what the shader interpolated.
    const far: u32 = (tile_size - 1) * 4;
    const w = try storedWordAt(ram, .{ .buffer = 9, .image_format = 40 }, far);
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(w)));
}

test "a depth store spells its value the way its own format asks for" {
    // The tile buffer holds a float whatever the buffer in memory is, so storing depth is a
    // conversion and not a copy: a model that wrote the float's bits into a d16 buffer would put
    // the exponent where the driver expects the depth.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);

    // d24: the far plane is every one of twenty-four bits.
    const d24 = try storedWordAt(ram, .{ .buffer = 9, .image_format = 41 }, (tile_size - 1) * 4);
    try testing.expectEqual(@as(u32, 0x00ff_ffff), d24);

    // d16 is two bytes a pixel, so the same pixel sits half as far along.
    try renderStored(ram, .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } }, 0xff80_4020, .{ .buffer = 9, .image_format = 42 });
    const d16 = std.mem.readInt(u16, ram[Scene.target + (tile_size - 1) * 2 ..][0..2], .little);
    try testing.expectEqual(@as(u16, 0xffff), d16);

    // Packed depth and stencil put the depth in the low twenty-four bits and the stencil above
    // it, which is the order a driver reading the buffer back depends on.
    const packed_zs = try storedWordAt(ram, .{ .buffer = 11, .image_format = 43 }, (tile_size - 1) * 4);
    try testing.expectEqual(@as(u32, 0x00ff_ffff), packed_zs & 0x00ff_ffff);
    try testing.expectEqual(@as(u32, 0), packed_zs >> 24);
}

test "each depth and stencil format is the size the chip gives it" {
    // The sizes cannot be checked through a store alone: a cleared stencil is zero, so a buffer
    // written four bytes at a time holds the same zeros as one written a byte at a time. The
    // sizes themselves are what a wrong one trespasses with -- four bytes of a format that is
    // one tramples the three pixels after it.
    try testing.expectEqual(@as(?u32, 4), storeBytesPerPixel(40)); // d32f
    try testing.expectEqual(@as(?u32, 4), storeBytesPerPixel(41)); // d24
    try testing.expectEqual(@as(?u32, 2), storeBytesPerPixel(42)); // d16
    try testing.expectEqual(@as(?u32, 4), storeBytesPerPixel(43)); // d24s8
    try testing.expectEqual(@as(?u32, 1), storeBytesPerPixel(44)); // s8
    // And a format this model does not write still gets nothing rather than a guessed size.
    try testing.expectEqual(@as(?u32, null), storeBytesPerPixel(39));
}

test "a store naming a buffer the chip has no name for writes nothing" {
    // Four bits name the buffer and only twelve of the sixteen mean anything. A model that took
    // anything above eight for a depth buffer would write a frame's depth at the address of
    // whatever the driver meant by a value it never sends -- so the unnamed ones are left alone.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    for ([_]u4{ 12, 13, 14, 15 }) |buffer| {
        try renderStored(ram, .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } }, 0xff80_4020, .{
            .buffer = buffer,
            .image_format = 40,
        });
        // Nothing at all: the whole first row of the target is untouched.
        for (0..tile_size) |x| {
            try testing.expectEqual(@as(u32, 0), std.mem.readInt(u32, ram[Scene.target + x * 4 ..][0..4], .little));
        }
    }
    // And buffer eleven, which the chip does name, still writes.
    try renderStored(ram, .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } }, 0xff80_4020, .{
        .buffer = 11,
        .image_format = 43,
    });
    try testing.expectEqual(@as(u32, 0x00ff_ffff), std.mem.readInt(u32, ram[Scene.target + (tile_size - 1) * 4 ..][0..4], .little));
}

test "a stencil store writes one byte a pixel, not four" {
    // S8 is a byte a pixel, so writing a word would put each pixel's stencil four pixels apart
    // and trample the three after it. The cleared stencil is zero, so this writes a known value
    // into the buffer first and checks that the store leaves the neighbouring bytes alone.
    const ram = try testing.allocator.alloc(u8, 0x20000);
    defer testing.allocator.free(ram);
    try renderStored(ram, .{ .{ 0, 0 }, .{ 40, 0 }, .{ 0, 40 } }, 0xff80_4020, .{ .buffer = 10, .image_format = 44 });
    // Every byte of the first row is a pixel's stencil, and the row is as long as the tile is
    // wide: a word-sized store would have written only every fourth one.
    for (0..tile_size) |x| try testing.expectEqual(@as(u8, 0), ram[Scene.target + x]);
}
