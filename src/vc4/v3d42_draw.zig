//! Shading the vertices of a V3D 4.2 draw: reading the attributes into the VPM, running the
//! shader the frame asked for, and reading back what it wrote.
//!
//! A VideoCore IV ran one vertex shader and the binner used its output directly. A V3D 4.2 frame
//! runs two different programs over the same vertices. The coordinate shader computes only where
//! each vertex lands, which is all the binner needs to sort primitives into tiles; the vertex
//! shader computes that and the varyings besides, and runs only for the tiles that are drawn.
//! They read different amounts of each attribute -- the record says how much, separately for
//! each -- so the VPM a coordinate shader reads is not the VPM a vertex shader reads, and the
//! two write different numbers of words.
//!
//! The QPU shades sixteen vertices at once, a lane apiece, so a draw of three vertices costs the
//! same as a draw of sixteen and a draw of seventeen costs twice that. Which is why this reads
//! the attributes into a batch of sixteen lanes and runs the shader once over the lot, rather
//! than once a vertex: a model that ran it per vertex would get the same answers and would be
//! wrong about everything a shader can do across lanes.

const std = @import("std");
const qpu = @import("qpu42.zig");
const sim = @import("qpu42_sim.zig");
const cl = @import("v3d42_cl.zig");
const record = @import("v3d42_shader.zig");
const mmu = @import("v3d42_mmu.zig");

pub const lanes = sim.lanes;

/// Which of the two geometry shaders a pass runs. They are separate programs over the same
/// vertices, not two settings of one.
pub const Stage = enum {
    /// Positions only, for the binner.
    coordinate,
    /// Positions and varyings, for the tiles that are drawn.
    vertex,
};

/// One shaded vertex, as the shader left it in the VPM.
pub const ShadedVertex = struct {
    /// The screen position in 256ths of a pixel, X then Y. The chip gives each of them a whole
    /// word, not two halves of one: a shader writes `f2i32` of the position it worked out, so
    /// these are the shader's own arithmetic read back rather than anything computed here.
    ///
    /// 256ths, and not the sixteenths a VideoCore IV uses, because that is the unit the shader
    /// is told to scale into -- the viewport scale reaches it already multiplied by 256. The
    /// offset is not in the shader's hands at all: the chip adds the Viewport Offset packet, so
    /// a position that is here has had it added.
    pos: [2]i32 = .{ 0, 0 },
    /// The depth, as the shader wrote it.
    z: f32 = 0,
    /// One over the clip-space W, which is what makes a varying's interpolation perspective
    /// correct: the rasteriser multiplies by it rather than dividing.
    recip_w: f32 = 1,
    /// How wide a point drawn at this vertex is, in pixels, when the shader wrote it -- which it
    /// does only when the shader record says it will. Null when it did not, and the control
    /// list's own point size stands for every point in the draw.
    point_size: ?f32 = null,
    /// What a vertex shader wrote after the position, which the fragment shader reads back as
    /// its varyings. Empty after a coordinate shader, which computes none.
    varyings: [max_varyings]f32 = @splat(0),
    varying_count: u8 = 0,

    /// The screen X in pixels, which is what the rasteriser wants: the shader wrote 256ths.
    pub fn x(self: ShadedVertex) f32 {
        return @as(f32, @floatFromInt(self.pos[0])) / 256.0;
    }

    pub fn y(self: ShadedVertex) f32 {
        return @as(f32, @floatFromInt(self.pos[1])) / 256.0;
    }
};

/// As many varyings as a fragment shader may read, which is the field's own width.
pub const max_varyings = 16;

pub const Error = sim.Error || error{
    /// The shader wrote fewer words than its stage has to write, so there is no position to
    /// rasterise -- which means the program was not the shader the record said it was.
    ShaderWroteTooLittle,
    /// The program is longer than the buffer given for it.
    ShaderTooLong,
};

/// How many words a stage's shader writes a vertex before its varyings.
///
/// A coordinate shader writes the clip-space position as well, because the clipper needs it: so
/// seven words where a vertex shader writes three. Count them wrong and every vertex's position
/// is read from the middle of the one before it.
///
/// A point size, when the shader record says the shader writes one, goes between 1/Wc and the
/// varyings -- so it costs a word here as well as being a word to read. Leave it out of the count
/// and the first varying is read from the size, and every varying after it one place early.
pub fn fixedOutputWords(stage: Stage, point_size: bool) usize {
    const fixed: usize = switch (stage) {
        // Xc, Yc, Zc, Wc, then Xs and Ys. A coordinate shader writes no Zs and no 1/Wc: what the
        // binner does with a primitive needs neither.
        .coordinate => 6,
        // Xs, Ys, Zs, 1/Wc -- the first two a whole word each, not a packed pair.
        .vertex => 4,
    };
    return fixed + @intFromBool(point_size);
}

/// Where in a stage's output the screen position begins.
fn screenPositionOffset(stage: Stage) usize {
    return switch (stage) {
        .coordinate => 4,
        .vertex => 0,
    };
}

/// Reads the attributes of up to sixteen vertices into the VPM the shader will read, one word an
/// entry and the lanes side by side.
///
/// The words are packed in attribute order, each attribute contributing as many as *this stage*
/// reads of it -- which is not the same as how many it holds. A vertex shader may read all four
/// components of a position while the coordinate shader reads two, and the VPM is packed tight
/// either way, so a shader reading the wrong number of words reads the next attribute's data as
/// its own.
pub fn loadVpm(
    m: *mmu.Mmu,
    shader_record_addr: u32,
    attribute_count: u5,
    stage: Stage,
    vertices: []const u32,
    out: []sim.Vec,
) usize {
    const count = vertices.len;
    var words: usize = 0;
    for (0..attribute_count) |i| {
        const a = record.readAttribute(m, shader_record_addr, @intCast(i));
        const reads = switch (stage) {
            .coordinate => a.values_read_by_coordinate_shader,
            .vertex => a.values_read_by_vertex_shader,
        };
        for (0..reads) |c| {
            if (words >= out.len) return words;
            var v: sim.Vec = @splat(0);
            for (0..@min(count, lanes)) |lane| {
                v[lane] = record.attributeComponent(m, a, vertices[lane], @intCast(c));
            }
            out[words] = v;
            words += 1;
        }
    }
    return words;
}

/// Runs one stage's shader over a batch of at most sixteen vertices and reads back what it
/// wrote. `out` takes one entry a vertex.
pub fn shadeBatch(
    m: *mmu.Mmu,
    rec: record.ShaderRecord,
    attribute_count: u5,
    shader_record_addr: u32,
    stage: Stage,
    /// The vertex numbers to shade, one a lane. An ordinary draw hands over a run of them and an
    /// indexed one whatever its index buffer named, which is the only difference between the two
    /// by the time it gets here.
    vertices: []const u32,
    program_buf: []qpu.Inst,
    vpm_buf: []sim.Vec,
    uniform_buf: []u32,
    out: []ShadedVertex,
) Error!void {
    const addr = switch (stage) {
        .coordinate => rec.coordinate,
        .vertex => rec.vertex,
    };
    const program = record.readProgram(m, addr.code, program_buf) orelse return error.ShaderTooLong;

    const count = vertices.len;
    const vpm_words = loadVpm(m, shader_record_addr, attribute_count, stage, vertices, vpm_buf);

    var env: sim.Env = .{
        .uniforms = readUniforms(m, addr.uniforms, uniform_buf),
        .vpm_in = vpm_buf[0..vpm_words],
        .code_addr = addr.code,
        // A vertex shader may sample as readily as a fragment one, and reads through the same
        // page table the rest of the job does.
        .memory = m,
    };
    const result = try sim.run(program, &env);

    const sized = rec.point_size_in_shaded_vertex_data;
    const fixed = fixedOutputWords(stage, sized);
    if (result.vpm_out_len < fixed) return error.ShaderWroteTooLittle;
    const pos = screenPositionOffset(stage);
    const varyings = result.vpm_out_len - fixed;

    for (out[0..@min(count, lanes)], 0..) |*v, lane| {
        // Screen X and Y are a word each. After them a vertex shader writes the depth and one
        // over W; a coordinate shader writes neither, so the W comes from the clip-space W it
        // wrote four words earlier and the depth stands at nothing, there being no stage after
        // the binner that would read it.
        const clip_w: f32 = if (stage == .coordinate) @bitCast(result.vpm_out[3][lane]) else 0;
        v.* = .{
            .pos = .{
                @bitCast(result.vpm_out[pos][lane]),
                @bitCast(result.vpm_out[pos + 1][lane]),
            },
            .z = if (stage == .coordinate) 0 else @bitCast(result.vpm_out[pos + 2][lane]),
            .recip_w = if (stage == .coordinate)
                (if (clip_w == 0) 1 else 1.0 / clip_w)
            else
                @bitCast(result.vpm_out[pos + 3][lane]),
            .point_size = if (sized) @as(f32, @bitCast(result.vpm_out[fixed - 1][lane])) else null,
            .varying_count = @intCast(@min(varyings, max_varyings)),
        };
        for (0..v.varying_count) |k| {
            v.varyings[k] = @bitCast(result.vpm_out[fixed + k][lane]);
        }
    }
}

/// Copies a shader's uniform stream into `buf`. The stream is read out rather than pointed at
/// because the core reads it through the MMU, where one word and the next need not be next to
/// each other in memory; and it is read whole rather than a word at a time because the simulator
/// takes a slice, knowing nothing of page tables. A shader cannot read more uniforms than it has
/// instructions, each `ldunif` taking one, so a buffer as long as the longest program allowed is
/// as much as any shader can ask for.
fn readUniforms(m: *mmu.Mmu, addr: u32, buf: []u32) []const u32 {
    for (buf, 0..) |*w, i| w.* = m.read32(addr +% @as(u32, @intCast(i * 4)));
    return buf;
}

/// The edge function of a triangle at a point: positive on one side and negative on the other,
/// and zero on the edge itself. Three of these decide whether a pixel is inside, which is how
/// the chip rasterises and how this does.
pub fn edge(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) f32 {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

/// Whether a triangle's vertices wind clockwise on screen, which decides which way its edge
/// functions point and so which side of them counts as inside.
pub fn isClockwise(v0: ShadedVertex, v1: ShadedVertex, v2: ShadedVertex) bool {
    return edge(v0.x(), v0.y(), v1.x(), v1.y(), v2.x(), v2.y()) < 0;
}

/// Whether a pixel whose centre falls exactly on the edge from `a` to `b` belongs to this
/// triangle: the top-left rule, which gives it to the triangle the edge is a top or a left edge
/// of and to no other.
///
/// Without a rule of some kind a pixel on a shared edge belongs to both triangles. A quad drawn
/// as two of them then blends its diagonal twice, and -- what shows first -- a point or a line
/// whose edges land on pixel corners comes out twice the size it asked for: a one-pixel point at
/// a whole coordinate sits on the corner of four pixels and would paint all four.
///
/// The edge function is `A * (x - ax) + B * (y - ay)`, so `A` and `B` are the inward normal: a
/// left edge has the interior to its right and a top edge, with y downwards, below it.
pub fn edgeIncludesItsOwn(sign: f32, ax: f32, ay: f32, bx: f32, by: f32) bool {
    const a_coef = sign * (by - ay);
    if (a_coef > 0) return true; // a left edge
    if (a_coef < 0) return false; // a right one
    return -sign * (bx - ax) > 0; // horizontal: a top edge, or a bottom one
}

/// Which tiles of a frame a triangle touches, as a rectangle of tile coordinates. The binner's
/// whole job is this: a primitive goes in the tile list of every tile its bounding box reaches,
/// and the renderer then draws each tile from its own list.
pub fn tileSpan(
    v0: ShadedVertex,
    v1: ShadedVertex,
    v2: ShadedVertex,
    tile_width: u32,
    tile_height: u32,
    tiles_across: u32,
    tiles_down: u32,
) struct { x0: u32, y0: u32, x1: u32, y1: u32 } {
    const min_x = @min(v0.x(), @min(v1.x(), v2.x()));
    const max_x = @max(v0.x(), @max(v1.x(), v2.x()));
    const min_y = @min(v0.y(), @min(v1.y(), v2.y()));
    const max_y = @max(v0.y(), @max(v1.y(), v2.y()));
    return .{
        .x0 = clampTile(min_x, tile_width, tiles_across),
        .y0 = clampTile(min_y, tile_height, tiles_down),
        .x1 = clampTile(max_x, tile_width, tiles_across),
        .y1 = clampTile(max_y, tile_height, tiles_down),
    };
}

fn clampTile(coord: f32, size: u32, tiles: u32) u32 {
    if (coord < 0) return 0;
    const t = @as(u32, @intFromFloat(coord)) / size;
    return @min(t, tiles -| 1);
}

/// Packs a screen position back into the word a shader wrote it in: X and Y as two 12.4
/// fixed-point numbers, X in the low half.
///
/// Nothing in a frame does this except the widening of a point or a line, whose corners are
/// positions no shader ever wrote. Everything downstream reads a position out of this word, so a
/// corner that is not put back into it is not a corner the rasteriser can see.
pub fn packXy(px: f32, py: f32) [2]i32 {
    return .{ toFixed(px), toFixed(py) };
}

/// One coordinate in 256ths of a pixel, which is the unit the chip's screen coordinates are in,
/// clamped to what the word holds so that a point far outside the frame does not wrap around and
/// come back inside it.
fn toFixed(v: f32) i32 {
    const units = @round(v * 256.0);
    if (!(units > -2_147_483_648.0)) return std.math.minInt(i32);
    if (!(units < 2_147_483_647.0)) return std.math.maxInt(i32);
    return @intFromFloat(units);
}

/// How many varyings the rasteriser puts in front of the ones the vertex shader wrote: two for a
/// point, which is given its coordinates across the sprite, and one for a line, which is given
/// how far along it the fragment lies.
///
/// They come first because Mesa's compiler allocates them first, and the shader record's count of
/// varyings does not include them. A record may turn them off, and a shader compiled without them
/// needs that: it would otherwise read its own first varying out of the coordinate's place.
pub fn implicitVaryings(prim: cl.Primitive, disabled: bool) u8 {
    if (disabled) return 0;
    return switch (prim) {
        .points => 2,
        .lines, .line_loop, .line_strip => 1,
        else => 0,
    };
}

/// Moves a vertex's varyings up by `shift` places, to leave room at the front for the ones the
/// rasteriser supplies itself. The ones pushed past the last slot are lost, as they are in the
/// chip, which has the same number of them.
fn shiftVaryings(v: *ShadedVertex, shift: u8) void {
    if (shift == 0) return;
    var k: usize = @min(v.varying_count, max_varyings);
    while (k > 0) {
        k -= 1;
        if (k + shift < max_varyings) v.varyings[k + shift] = v.varyings[k];
    }
    for (0..@min(shift, max_varyings)) |i| v.varyings[i] = 0;
    v.varying_count = @intCast(@min(@as(usize, v.varying_count) + shift, max_varyings));
}

/// The two triangles a point is drawn as: a square `size` pixels across, centred on the vertex,
/// with the coordinates across it running from zero at the left and top to one at the right and
/// bottom in the first two varyings.
///
/// The chip has one rasteriser and it rasterises triangles, so a point reaches the tile buffer
/// this way or not at all. None when the point has no size, which covers nothing: a square of no
/// width is not a pixel, it is nothing.
pub fn pointTriangles(v: ShadedVertex, size: f32, shift: u8) ?[2][3]ShadedVertex {
    if (!(size > 0)) return null;
    const half = size * 0.5;
    const cx = v.x();
    const cy = v.y();
    var corners: [4]ShadedVertex = @splat(v);
    for (&corners, [4][2]f32{ .{ 0, 0 }, .{ 1, 0 }, .{ 1, 1 }, .{ 0, 1 } }) |*c, st| {
        shiftVaryings(c, shift);
        c.pos = packXy(cx + (st[0] * 2 - 1) * half, cy + (st[1] * 2 - 1) * half);
        if (shift >= 2) {
            c.varyings[0] = st[0];
            c.varyings[1] = st[1];
        }
    }
    return .{
        .{ corners[0], corners[1], corners[2] },
        .{ corners[0], corners[2], corners[3] },
    };
}

/// The two triangles a line from `a` to `b` is drawn as: a quad `width` pixels wide, widened the
/// way `mode` says. The first varying runs from zero at `a` to one at `b`.
///
/// The two modes differ in which direction the width is measured along, and a diagonal line is
/// where that shows. **Diamond exit** widens across whichever axis the line runs along less, so
/// its quad has one pair of sides upright and the other flat, and its ends square up with the
/// pixel grid rather than with the line. That is the rule for a line drawn without antialiasing,
/// and it is what an OpenGL driver asks for unless line smoothing is on. **Perpendicular end
/// caps** measures the width square to the line itself, so a diagonal line of a given width is
/// genuinely that wide rather than that tall -- which costs more to rasterise and is what a
/// driver asks for when the line is to be smoothed, or what Vulkan asks for by default.
///
/// One thing this does not model: a frame may not oversample the rasteriser and ask for diamond
/// exit at once. Mesa makes sure of it on the way in rather than the chip refusing it, so there
/// is nothing here for a model to act on, but a frame that did both would be asking for something
/// the hardware does not do.
///
/// None when the two ends are the same point, which has no direction to be widened across.
pub fn lineTriangles(
    a: ShadedVertex,
    b: ShadedVertex,
    width: f32,
    shift: u8,
    mode: cl.LineRasterization,
) ?[2][3]ShadedVertex {
    const ax = a.x();
    const ay = a.y();
    const bx = b.x();
    const by = b.y();
    if (ax == bx and ay == by) return null;

    // A line is at least a pixel wide however thin the list asked for: a width of zero would
    // round to no pixels at all, and the chip draws the thinnest line it can instead.
    const half = @max(width, 1) * 0.5;
    var ox: f32 = undefined;
    var oy: f32 = undefined;
    switch (mode) {
        .perp_end_caps => {
            // Square to the line, which needs the length to divide by -- the other mode needs no
            // such thing, the axis it widens across being a whole pixel either way.
            const dx = bx - ax;
            const dy = by - ay;
            const len = @sqrt(dx * dx + dy * dy);
            ox = -dy / len * half;
            oy = dx / len * half;
        },
        // Anything the chip does not define is the mode it starts a frame in.
        .diamond_exit, _ => {
            const steep = @abs(bx - ax) < @abs(by - ay);
            ox = if (steep) half else 0;
            oy = if (steep) 0 else half;
        },
    }

    var ends: [4]ShadedVertex = .{ a, b, b, a };
    const along = [4]f32{ 0, 1, 1, 0 };
    const side = [4]f32{ -1, -1, 1, 1 };
    for (&ends, along, side) |*e, t, sgn| {
        const px = (if (t == 0) ax else bx) + sgn * ox;
        const py = (if (t == 0) ay else by) + sgn * oy;
        shiftVaryings(e, shift);
        e.pos = packXy(px, py);
        if (shift >= 1) e.varyings[0] = t;
    }
    return .{
        .{ ends[0], ends[1], ends[2] },
        .{ ends[0], ends[2], ends[3] },
    };
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Builds a shader record and a program in a scratch RAM, the way a driver would.
const Scene = struct {
    ram: [4096]u8 = @splat(0),

    const rec_addr: u32 = 0x100;
    const cs_addr: u32 = 0x400;
    const vs_addr: u32 = 0x600;
    const attr_addr: u32 = 0x800;
    const unif_addr: u32 = 0xa00;

    /// The scene as the core sees it, with the MMU off: an address this file writes is the
    /// address a reader gets back.
    fn mem(self: *Scene) mmu.Mmu {
        return .{ .ram = &self.ram };
    }

    fn put32(self: *Scene, at: u32, v: u32) void {
        std.mem.writeInt(u32, self.ram[at..][0..4], v, .little);
    }

    fn program(self: *Scene, at: u32, code: []const qpu.Inst) void {
        for (code, 0..) |inst, i| std.mem.writeInt(u64, self.ram[at + i * 8 ..][0..8], inst, .little);
        const tail = [_]qpu.Inst{ qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?, qpu.nop(), qpu.nop() };
        for (tail, 0..) |inst, i| {
            std.mem.writeInt(u64, self.ram[at + (code.len + i) * 8 ..][0..8], inst, .little);
        }
    }

    /// A record with both geometry shaders and one attribute of `components` floats, of which
    /// the coordinate shader reads `cs_reads` and the vertex shader reads `vs_reads`.
    fn record1(self: *Scene, components: u2, cs_reads: u4, vs_reads: u4) void {
        self.put32(rec_addr + 20, vs_addr);
        self.put32(rec_addr + 24, unif_addr);
        self.put32(rec_addr + 28, cs_addr);
        self.put32(rec_addr + 32, unif_addr);
        self.put32(rec_addr + record.record_size + 0, attr_addr);
        self.put32(rec_addr + record.record_size + 4, @as(u32, components) |
            (@as(u32, @backingInt(record.AttributeType.float)) << 2) |
            (@as(u32, cs_reads) << 8) | (@as(u32, vs_reads) << 12));
        self.put32(rec_addr + record.record_size + 8, (@as(u32, components) + 1) * 4);
    }
};

/// Moves the next VPM word straight back out, which is the smallest shader that reads anything.
fn passThrough(n: usize, buf: []qpu.Inst) []const qpu.Inst {
    for (0..n) |i| {
        buf[i] = qpu.encode(.{
            .op_add = .ldvpmd,
            .add_waddr = qpu.W.vpm,
            .add_magic = true,
            .op_mul = .nop,
        }).?;
    }
    return buf[0..n];
}

test "the two shaders read different amounts of the same attribute" {
    // The record says separately how much of an attribute each shader reads, and the VPM is
    // packed tight to that. A coordinate shader given the vertex shader's count reads the next
    // attribute's data as its own position -- a wrong triangle, with nothing to say so.
    var s: Scene = .{};
    var m = s.mem();
    s.record1(3, 2, 4); // four components; the coordinate shader reads two, the vertex shader four
    for (0..lanes) |lane| {
        for (0..4) |c| {
            s.put32(Scene.attr_addr + @as(u32, @intCast(lane)) * 16 + @as(u32, @intCast(c)) * 4, @bitCast(@as(f32, @floatFromInt(lane * 10 + c))));
        }
    }

    var vpm: [32]sim.Vec = undefined;
    const all: [lanes]u32 = blk: {
        var v: [lanes]u32 = undefined;
        for (&v, 0..) |*n, i| n.* = @intCast(i);
        break :blk v;
    };
    const cs_words = loadVpm(&m, Scene.rec_addr, 1, .coordinate, &all, &vpm);
    try testing.expectEqual(@as(usize, 2), cs_words);
    try testing.expectEqual(@as(f32, 0.0), @as(f32, @bitCast(vpm[0][0])));
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(vpm[1][0])));
    try testing.expectEqual(@as(f32, 10.0), @as(f32, @bitCast(vpm[0][1])));

    const vs_words = loadVpm(&m, Scene.rec_addr, 1, .vertex, &all, &vpm);
    try testing.expectEqual(@as(usize, 4), vs_words);
    try testing.expectEqual(@as(f32, 3.0), @as(f32, @bitCast(vpm[3][0])));

    // And a draw that starts part way along the array reads from there
    _ = loadVpm(&m, Scene.rec_addr, 1, .vertex, &.{ 2, 3, 4, 5 }, &vpm);
    try testing.expectEqual(@as(f32, 20.0), @as(f32, @bitCast(vpm[0][0])));
}

test "a coordinate shader writes the clip position and a vertex shader the depth" {
    // A coordinate shader writes Xc, Yc, Zc and Wc for the clipper and then the screen position,
    // six words; a vertex shader writes the screen position, the depth and one over W, four. So
    // the screen position sits at word four of one and word zero of the other, and it takes two
    // words either way. Reading it from the wrong word gives every vertex a position taken from
    // the middle of the one before it.
    try testing.expectEqual(@as(usize, 6), fixedOutputWords(.coordinate, false));
    try testing.expectEqual(@as(usize, 4), fixedOutputWords(.vertex, false));
    try testing.expectEqual(@as(usize, 7), fixedOutputWords(.coordinate, true));
    try testing.expectEqual(@as(usize, 5), fixedOutputWords(.vertex, true));
    try testing.expectEqual(@as(usize, 4), screenPositionOffset(.coordinate));
    try testing.expectEqual(@as(usize, 0), screenPositionOffset(.vertex));

    var s: Scene = .{};
    var m = s.mem();
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_addr, passThrough(4, &code));
    s.program(Scene.cs_addr, passThrough(6, &code));
    for (0..6) |w| {
        s.put32(Scene.attr_addr + @as(u32, @intCast(w)) * 4, 0);
    }

    var vpm: [32]sim.Vec = @splat(@as(sim.Vec, @splat(0)));
    vpm[4] = @splat(@bitCast(@as(i32, 1 * 256))); // X = 1.0 px, in 256ths
    vpm[5] = @splat(@bitCast(@as(i32, 2 * 256))); // Y = 2.0 px

    // Run the coordinate shader on that VPM directly, so the position really is read from word
    // four and not from word zero
    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [16]qpu.Inst = undefined;
    const program = record.readProgram(&m, rec.coordinate.code, &buf).?;
    var env: sim.Env = .{ .vpm_in = vpm[0..6] };
    const result = try sim.run(program, &env);
    try testing.expectEqual(@as(usize, 6), result.vpm_out_len);
    try testing.expectEqual(@as(u32, 1 * 256), result.vpm_out[4][0]);
    try testing.expectEqual(@as(u32, 2 * 256), result.vpm_out[5][0]);
}

test "a shaded vertex's position is read from where its stage writes it" {
    // A coordinate shader's screen position is at word four of its output, after the clip-space
    // position the clipper wants; a vertex shader's is at word zero. Read from the wrong word and
    // every vertex takes its position from the middle of the words before it -- a triangle
    // somewhere else entirely, drawn without complaint.
    //
    // A coordinate shader writes no depth and no one-over-W: the binner needs neither, so the W
    // is worked out from the clip-space W it did write, and the depth stands at nothing.
    var s: Scene = .{};
    var m = s.mem();
    s.record1(0, 1, 1);
    const words = [6]u32{
        0, // Xc
        0, // Yc
        0, // Zc
        @bitCast(@as(f32, 4.0)), // Wc, so one over it is a quarter
        @bitCast(@as(i32, 10 * 256)), // Xs, in 256ths of a pixel
        @bitCast(@as(i32, 20 * 256)), // Ys
    };
    for (words, 0..) |w, i| s.put32(Scene.unif_addr + @as(u32, @intCast(i)) * 4, w);

    // Six words, each read from a uniform and written to the VPM
    var code: [32]qpu.Inst = undefined;
    var n: usize = 0;
    for (0..words.len) |_| {
        code[n] = qpu.encode(.{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop }).?;
        code[n + 1] = qpu.encode(.{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .a },
            .raddr_a = 1,
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
        }).?;
        n += 2;
    }
    s.program(Scene.cs_addr, code[0..n]);

    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [32]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var unifs: [16]u32 = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try shadeBatch(&m, rec, 1, Scene.rec_addr, .coordinate, &.{ 0, 1, 2 }, &buf, &vpm, &unifs, &out);
    try testing.expectEqual(@as(f32, 10.0), out[0].x());
    try testing.expectEqual(@as(f32, 20.0), out[0].y());
    try testing.expectEqual(@as(f32, 0.0), out[0].z);
    try testing.expectEqual(@as(f32, 0.25), out[0].recip_w);
    // Six words written and six fixed, so a coordinate shader leaves no varyings
    try testing.expectEqual(@as(u8, 0), out[0].varying_count);
}

test "a shaded vertex's position is in 256ths of a pixel" {
    // A shader works the position out itself and writes it as whole words, so what comes back is
    // the shader's own arithmetic. Reading it in the sixteenths a VideoCore IV uses puts every
    // triangle sixteen times too far from the origin -- which is what this model did before, and
    // what made it draw nothing a real driver sent in the right place.
    const v: ShadedVertex = .{ .pos = .{ 2560, 5120 } };
    try testing.expectEqual(@as(f32, 10.0), v.x());
    try testing.expectEqual(@as(f32, 20.0), v.y());

    // A position between two pixels, which is the whole reason for the fraction: a quarter of a
    // pixel is 64 of these, and no sixteenth can say it.
    const part: ShadedVertex = .{ .pos = .{ 2560 + 64, 0 } };
    try testing.expectEqual(@as(f32, 10.25), part.x());

    // And a negative coordinate, which a triangle that runs off the left of the screen has
    const off: ShadedVertex = .{ .pos = .{ -256, 0 } };
    try testing.expectEqual(@as(f32, -1.0), off.x());
}

test "a shader that writes too little is not read as a vertex" {
    // A record that points at the wrong program is the failure this catches: a fragment shader
    // read as a vertex shader writes to the tile buffer and nothing to the VPM, and a model that
    // read a position out of an empty VPM would rasterise a triangle at the origin.
    var s: Scene = .{};
    var m = s.mem();
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_addr, passThrough(1, &code)); // one word, where three are needed

    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [16]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var unifs: [16]u32 = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try testing.expectError(error.ShaderWroteTooLittle, shadeBatch(&m, rec, 1, Scene.rec_addr, .vertex, &.{ 0, 1, 2 }, &buf, &vpm, &unifs, &out));
}

test "a triangle goes in the list of every tile its box reaches" {
    // The binner's whole job. A triangle listed in too few tiles is drawn with pieces missing,
    // and the pieces are whole tiles, so the failure looks like a grid.
    const v0: ShadedVertex = .{ .pos = pack(10, 10) };
    const v1: ShadedVertex = .{ .pos = pack(200, 20) };
    const v2: ShadedVertex = .{ .pos = pack(100, 150) };
    const span = tileSpan(v0, v1, v2, 64, 64, 30, 17);
    try testing.expectEqual(@as(u32, 0), span.x0);
    try testing.expectEqual(@as(u32, 0), span.y0);
    try testing.expectEqual(@as(u32, 3), span.x1); // 200 / 64
    try testing.expectEqual(@as(u32, 2), span.y1); // 150 / 64

    // A triangle off the top left is clamped to the frame rather than wrapping round it
    const off = tileSpan(
        .{ .pos = pack(-100, -100) },
        .{ .pos = pack(-50, -50) },
        .{ .pos = pack(10, 10) },
        64,
        64,
        30,
        17,
    );
    try testing.expectEqual(@as(u32, 0), off.x0);
    try testing.expectEqual(@as(u32, 0), off.x1);

    // And one off the bottom right is clamped to the last tile, not past it. A screen position
    // is 12.4 fixed point, so 2047 pixels is as far as one reaches -- well past a 1920-pixel
    // frame, and the reason a clipper runs before the binner does.
    const far = tileSpan(
        .{ .pos = pack(2000, 2000) },
        .{ .pos = pack(2000, 2000) },
        .{ .pos = pack(2000, 2000) },
        64,
        64,
        30,
        17,
    );
    try testing.expectEqual(@as(u32, 29), far.x1);
    try testing.expectEqual(@as(u32, 16), far.y1);
}

fn pack(x: i32, y: i32) [2]i32 {
    return .{ x * 256, y * 256 };
}

test "which side of an edge is inside depends on the winding" {
    // Y grows downwards on a screen, so a triangle wound anticlockwise in the usual sense is
    // clockwise there. A rasteriser that took the sign for granted would draw every
    // front-facing triangle as a back-facing one and cull exactly the wrong half of a scene.
    const v0: ShadedVertex = .{ .pos = pack(0, 0) };
    const v1: ShadedVertex = .{ .pos = pack(10, 0) };
    const v2: ShadedVertex = .{ .pos = pack(0, 10) };
    try testing.expect(isClockwise(v0, v1, v2));
    try testing.expect(!isClockwise(v0, v2, v1));

    // A point inside gets the same sign from all three edges, whichever way round they are
    // taken; a point outside does not. That is what makes three edge functions a triangle.
    try testing.expect(sameSide(v0, v1, v2, 2, 2));
    try testing.expect(!sameSide(v0, v1, v2, 20, 20));
    try testing.expect(sameSide(v0, v2, v1, 2, 2));
    try testing.expect(!sameSide(v0, v2, v1, 20, 20));

    // A point just outside one edge and inside the other two, which is the case a sign error
    // turns into a triangle with a side missing
    try testing.expect(!sameSide(v0, v1, v2, 6, 6));
}

fn sameSide(v0: ShadedVertex, v1: ShadedVertex, v2: ShadedVertex, px: f32, py: f32) bool {
    const e0 = edge(v0.x(), v0.y(), v1.x(), v1.y(), px, py);
    const e1 = edge(v1.x(), v1.y(), v2.x(), v2.y(), px, py);
    const e2 = edge(v2.x(), v2.y(), v0.x(), v0.y(), px, py);
    return (e0 >= 0 and e1 >= 0 and e2 >= 0) or (e0 <= 0 and e1 <= 0 and e2 <= 0);
}

// --- Rasterising -----------------------------------------------------------------------------

/// A tile's buffers. The chip draws a frame a tile at a time into memory of its own and writes
/// the result out when the tile is done, which is the whole reason a frame is binned first: a
/// 64-by-64 tile of colour and depth fits in the chip, and a 1920-by-1080 frame does not.
/// The rectangle of the frame a draw may write, from the Clip Window packet. It is a scissor:
/// the clipping proper happens to whole primitives before this, and what reaches here is the
/// promise that nothing outside the rectangle is touched whatever the primitive covered.
pub const ClipWindow = struct {
    x: u32 = 0,
    y: u32 = 0,
    width: u32 = 0,
    height: u32 = 0,

    /// Whether a pixel of the frame is inside. A window is a rectangle of pixels, so every
    /// sample of a pixel inside it is kept and every sample of one outside is dropped: the
    /// window does not cut between the samples of a pixel.
    pub fn holds(self: ClipWindow, x: u32, y: u32) bool {
        return x >= self.x and y >= self.y and
            x < self.x +| self.width and y < self.y +| self.height;
    }
};

pub const Tile = struct {
    /// Where the tile sits in the frame, in pixels.
    origin_x: u32 = 0,
    origin_y: u32 = 0,
    width: u32 = tile_size,
    height: u32 = tile_size,
    /// How many samples a pixel of this tile holds: one, or four when the frame is
    /// multisampled. The buffers below are the same memory either way, which is the reason a
    /// multisampled frame's tiles are half as wide and half as tall -- the chip has one tile
    /// buffer and four samples of a 64-by-64 tile would not fit in it.
    samples: u32 = 1,
    /// A colour a channel at a time, and not as eight-bit words, because the chip's tile buffer
    /// is not eight bits a channel unless the target is. A float target holds what a shader wrote
    /// -- outside nought to one as readily as inside it, which is the whole point of drawing into
    /// one -- so quantising here would throw the range away before the store could keep it. The
    /// narrowing happens once, where the colour meets memory in the format that memory holds.
    color: [tile_size * tile_size]Rgba = @splat(@as(Rgba, @splat(0))),
    depth: [tile_size * tile_size]f32 = @splat(1.0),
    /// Eight bits a sample that no draw interpolates: whatever a draw leaves here, a later draw
    /// reads back, which is how a shape drawn once becomes a mask for the next.
    stencil: [tile_size * tile_size]u8 = @splat(0),

    /// Fills the tile with one colour, as `clear_tile_buffers` does. The colour comes in as
    /// channels because the clear value a frame sends is in the target's own type, which may be
    /// half floats or whole ones and need not sit inside nought and one.
    pub fn clear(self: *Tile, color: Rgba, depth: f32, stencil: u8) void {
        @memset(&self.color, color);
        @memset(&self.depth, depth);
        @memset(&self.stencil, stencil);
    }

    /// `clear` for a caller holding an eight-bit word, which is what an ordinary target's clear
    /// value is and what every test here means by a colour.
    pub fn clearWord(self: *Tile, px: u32, depth: f32, stencil: u8) void {
        self.clear(unpackRgba(px), depth, stencil);
    }

    /// Where a pixel's sample `s` sits in the buffers: the samples of one pixel are together,
    /// so that a resolve reads four words in a row.
    pub fn index(self: *const Tile, x: u32, y: u32, s: u32) usize {
        return (@as(usize, y) * self.width + x) * self.samples + s;
    }

    /// A pixel's first sample, which for a single-sampled tile is the pixel.
    pub fn at(self: *const Tile, x: u32, y: u32) u32 {
        return packRgba(self.atRgba(x, y));
    }

    /// The same pixel with nothing taken off it, for a store whose format can hold more than
    /// eight bits of a channel.
    pub fn atRgba(self: *const Tile, x: u32, y: u32) Rgba {
        return self.color[self.index(x, y, 0)];
    }

    /// The colour at a buffer index as an eight-bit word, and the same set the other way. The
    /// buffer holds channels now, but a caller with an index in hand and a word to compare is
    /// speaking about an eight-bit target, where a word is the whole truth.
    pub fn wordAt(self: *const Tile, i: usize) u32 {
        return packRgba(self.color[i]);
    }

    pub fn setWordAt(self: *Tile, i: usize, px: u32) void {
        self.color[i] = unpackRgba(px);
    }

    /// A pixel's colour as a store resolves it: the mean of its samples, which is what makes a
    /// multisampled edge a gradient rather than a staircase.
    pub fn resolved(self: *const Tile, x: u32, y: u32) u32 {
        return packRgba(self.resolvedRgba(x, y));
    }

    /// The resolve a store reads, averaged channel by channel. Averaging the floats rather than
    /// the bytes is both simpler and closer: no channel is rounded until the store rounds it.
    pub fn resolvedRgba(self: *const Tile, x: u32, y: u32) Rgba {
        if (self.samples == 1) return self.atRgba(x, y);
        var sum: Rgba = @splat(0);
        for (0..self.samples) |s| {
            const px = self.color[self.index(x, y, @intCast(s))];
            for (&sum, px) |*c, v| c.* += v;
        }
        const n: f32 = @floatFromInt(self.samples);
        for (&sum) |*c| c.* /= n;
        return sum;
    }
};

/// How wide and tall a tile is, single-sampled: the most colour and depth the chip's tile buffer
/// holds at thirty-two bits a pixel.
pub const tile_size = 64;

/// How wide and tall a multisampled tile is. Four samples a pixel take four times the memory and
/// the buffer does not grow, so the tile shrinks by half each way -- which means a multisampled
/// frame is walked in four times as many tiles, and a model that kept the larger tile would
/// write every tile of such a frame to the wrong place.
pub const ms_tile_size = 32;

/// How many samples a pixel holds when a frame is multisampled.
pub const ms_samples = 4;

/// Where sample `s` of a pixel sits inside it, in pixels from its top left corner.
///
/// Four samples are a rotated grid rather than the corners of a square: no two share a row or a
/// column, so an edge at any angle crosses them one at a time and a long thin triangle still
/// covers some of them. The offsets are the chip's own (Mesa's `v3d_get_sample_position`).
/// A single-sampled pixel has one sample, at its centre.
pub fn samplePosition(samples: u32, s: u32) [2]f32 {
    if (samples <= 1) return .{ 0.5, 0.5 };
    const x_eighths = [4]f32{ -1, 3, -3, 1 };
    return .{ 0.5 + x_eighths[s & 3] * 0.125, 0.125 + @as(f32, @floatFromInt(s & 3)) * 0.25 };
}

/// What a triangle needs besides its vertices to be drawn.
pub const RasterOptions = struct {
    /// Counted up each time a fragment shader runs to its end without writing a colour at all.
    ///
    /// Such a shader is not an error and not a refusal: it ran, it finished, and the tile buffer
    /// keeps whatever the clear left there. That is also exactly what a shader cut short before
    /// its colour write looks like from out here, which is how a truncated program hid behind a
    /// frame that reported nothing wrong with it.
    no_color_written: ?*usize = null,

    /// How a fragment's depth is compared with the depth already there. There is no separate
    /// switch: a frame that wants no test sends `always`, which is what the driver does, so a
    /// model that only ever tested one way would draw such a frame back to front.
    depth_func: cl.CompareFunc = .less,
    /// Whether a fragment that passes writes its depth back.
    depth_update: bool = true,
    /// How far to shift this primitive's depth before testing and writing it, or null to shift it
    /// not at all. Both the Cfg Bits switch and the Depth Offset packet have to have arrived: a
    /// driver sends the packet once and turns the switch on and off around the draws that want
    /// it, so a model that went by the packet alone would offset every later draw in the frame.
    depth_offset: ?cl.DepthOffset = null,
    /// Which facings are drawn, and which winding is the front. Neither drawn is how a driver
    /// discards the rasteriser's output; both is no culling at all.
    draw_forward: bool = true,
    draw_reverse: bool = true,
    front_is_clockwise: bool = true,
    /// Whether this primitive has a facing to be culled by. A point or a line does not: the chip
    /// takes both as forward facing however the quad they were widened into happens to wind, so
    /// a frame that culls back faces still draws its points.
    has_facing: bool = true,
    /// How the colour arriving is mixed with the colour already there, when it is at all.
    blend: ?Blend = null,
    /// Which channels to leave as they were, one bit each in the order red, green, blue, alpha.
    /// Written the way the packet carries it, which is the opposite way round from the mask an
    /// application asks for.
    write_mask: u4 = 0,
    /// How many samples a pixel of the tile holds, which the rendering mode configuration sets
    /// for the whole frame.
    samples: u32 = 1,
    /// Whether coverage is worked out at each sample's own position rather than at the pixel's
    /// centre. The two are separate: the tile buffer is multisampled by the rendering mode
    /// configuration and the rasteriser is oversampled by Cfg Bits, and a frame that has the
    /// first without the second writes the same colour to all four samples of every pixel it
    /// covers -- which is how a driver blits into a multisampled buffer.
    oversample: bool = false,
    /// Which samples this frame writes at all, from Sample State. A mask of nothing draws
    /// nothing, which is how a frame turns a draw off without removing it.
    sample_mask: u4 = 0xf,
    /// The rectangle the draw may write, or null where the frame has sent no Clip Window packet
    /// and the whole frame is fair game. A packet naming the whole frame and no packet at all
    /// come to the same thing, but a frame that has never sent one is the state a core starts
    /// in, which is not something this has to invent a rectangle for.
    clip: ?ClipWindow = null,
    /// The near and far planes, as window depth. The chip clips a primitive against these before
    /// it is rasterised; a sample whose depth falls outside them is exactly a sample the clipped
    /// primitive would not have covered, and the depth is interpolated the same way whether the
    /// primitive was cut or not, so discarding the sample here leaves the same picture as cutting
    /// the triangle would. What it does not model is the clip in X and Y: the guardband is wider
    /// than the clip window, so a primitive cut against it loses nothing that would have shown.
    ///
    /// A frame that never sends the packet gets the range the driver would have asked for.
    depth_range: [2]f32 = .{ 0.0, 1.0 },
    /// Where the fragment shader's own program sits in the core's address space. A branch that
    /// names an absolute target is naming an address there, so without this a shader that takes
    /// one goes nowhere: the vertex stages have always passed it, and this stage had not.
    code_addr: u32 = 0,
    /// The stencil test for each facing, or null for a draw with the master switch off. The two
    /// are separate because a driver whose facings differ sends a packet for each, which is what
    /// counts a shadow volume's front and back faces in opposite directions in one pass.
    stencil_front: ?cl.StencilCfg = null,
    stencil_back: ?cl.StencilCfg = null,
};

/// What blending a target takes: the two modes, their four factors, and the constant colour any
/// of them may name.
pub const Blend = struct {
    cfg: cl.BlendCfg,
    constant: [4]f32 = @splat(0),
};

/// A colour as the blender works on it: four channels from nought to one, red first.
pub const Rgba = [4]f32;

pub fn unpackRgba(px: u32) Rgba {
    var out: Rgba = undefined;
    for (&out, 0..) |*c, i| {
        c.* = @as(f32, @floatFromInt(@as(u8, @truncate(px >> @intCast(i * 8))))) / 255.0;
    }
    return out;
}

pub fn packRgba(c: Rgba) u32 {
    var px: u32 = 0;
    for (c, 0..) |v, i| {
        const scaled = std.math.clamp(v, 0.0, 1.0) * 255.0 + 0.5;
        px |= @as(u32, @intFromFloat(scaled)) << @intCast(i * 8);
    }
    return px;
}

/// What one factor comes to for one channel. `channel` is which of the four is being worked out,
/// because the colour factors multiply a channel by its own counterpart while the alpha ones
/// multiply by alpha whichever channel they are applied to.
fn blendFactor(f: cl.BlendFactor, channel: usize, src: Rgba, dst: Rgba, con: Rgba) sim.Error!f32 {
    return switch (f) {
        .zero => 0,
        .one => 1,
        .src_color => src[channel],
        .inv_src_color => 1 - src[channel],
        .dst_color => dst[channel],
        .inv_dst_color => 1 - dst[channel],
        .src_alpha => src[3],
        .inv_src_alpha => 1 - src[3],
        .dst_alpha => dst[3],
        .inv_dst_alpha => 1 - dst[3],
        .const_color => con[channel],
        .inv_const_color => 1 - con[channel],
        .const_alpha => con[3],
        .inv_const_alpha => 1 - con[3],
        // The one factor that is not a plain quantity: it fades out as the destination fills up,
        // so that drawing over an opaque pixel adds nothing. Alpha itself is not faded.
        .src_alpha_saturate => if (channel == 3) 1 else @min(src[3], 1 - dst[3]),
        _ => error.Unimplemented,
    };
}

/// Mixes the colour a shader wrote with the colour already in the tile.
///
/// Colour and alpha are blended apart, each with its own mode and its own pair of factors, which
/// is what lets a target keep its alpha while its colour is mixed. The five arithmetic modes
/// multiply each colour by its factor first; `min` and `max` do not, and take the two colours as
/// they are -- a factor applied before a minimum would change which of them won.
fn blendPixel(b: Blend, src: Rgba, dst: Rgba) sim.Error!Rgba {
    var out: Rgba = undefined;
    for (&out, 0..) |*c, i| {
        const mode = if (i == 3) b.cfg.alpha_mode else b.cfg.color_mode;
        if (mode == .min or mode == .max) {
            c.* = if (mode == .min) @min(src[i], dst[i]) else @max(src[i], dst[i]);
            continue;
        }
        const sf = try blendFactor(if (i == 3) b.cfg.alpha_src else b.cfg.color_src, i, src, dst, b.constant);
        const df = try blendFactor(if (i == 3) b.cfg.alpha_dst else b.cfg.color_dst, i, src, dst, b.constant);
        const sv = src[i] * sf;
        const dv = dst[i] * df;
        c.* = switch (mode) {
            .add => sv + dv,
            .sub => sv - dv,
            .rsub => dv - sv,
            // The advanced equations are a different thing wearing the same field: they ignore
            // the factors and combine the colours by a formula of their own. Nothing here has
            // ever seen one, so they are refused rather than approximated with an add.
            else => return error.Unimplemented,
        };
    }
    return out;
}

/// The colour to leave in a pixel: blended if the target blends, then with the channels the
/// write mask protects taken back from what was there.
fn colorToWrite(opts: RasterOptions, src: Rgba, dst: Rgba) sim.Error!Rgba {
    if (opts.blend == null and opts.write_mask == 0) return src;
    const mixed = if (opts.blend) |b| try blendPixel(b, src, dst) else src;
    var out = mixed;
    for (&out, 0..) |*c, i| {
        if (opts.write_mask >> @intCast(i) & 1 != 0) c.* = dst[i];
    }
    return out;
}

/// `colorToWrite` as a test asks it: a word in each hand and a word back. An eight-bit target is
/// the one where a word says everything about a colour, so these read the same as they always did.
fn colorToWriteWord(opts: RasterOptions, src: u32, dst: u32) sim.Error!u32 {
    return packRgba(try colorToWrite(opts, unpackRgba(src), unpackRgba(dst)));
}

/// Draws one triangle into a tile, running the fragment shader over the pixels it covers.
///
/// The eight-bit specifier a shader attaches to its tile-buffer writes. Bits 7 and 6 say what
/// kind of thing the words are, 5 to 3 which render target (counted backwards, so 7 is target
/// zero), bit 2 whether the shader runs per sample or per pixel, and the bottom two bits how many
/// channels there are -- which is read differently for each type, the half-float form having
/// only two sizes to choose between.
const TlbConf = struct {
    const type_mask: u8 = 3 << 6;
    const type_f32: u8 = 0 << 6;
    const type_i32: u8 = 1 << 6;
    const type_depth_or_stencil: u8 = 2 << 6;
    const type_f16: u8 = 3 << 6;
    /// Set to write the pixel's colour once, clear to write one sample's. A driver that is not
    /// shading each sample of a multisampled frame separately sets it; one that is clears it.
    const per_pixel: u8 = 1 << 2;
    const f16_swap_hi_lo: u8 = 1 << 1;
    const f16_four_channels: u8 = 1 << 0;
};

/// Turns what a shader wrote to the tile buffer into the pixel the target holds.
///
/// A colour leaves a shader as floats and reaches memory in whatever the target's format holds,
/// and the step between is the tile buffer's, not the shader's. For an eight-bit target a shader
/// packs its four channels into two words of half floats -- which is the whole reason `vfpack`
/// exists -- and says so in the specifier; for a float target it writes a word a channel.
///
/// The channels are passed on as the shader wrote them, clamped nowhere. A shader may write any
/// number it likes, and for a float target any number it likes is the answer: clamping to nought
/// and one here would throw away the range before the store could keep it, which is the whole
/// reason to draw into a float target. The store clamps, once, into what its own format holds.
///
/// What is refused rather than guessed: an integer target, a depth or stencil write, the
/// per-sample form, and the unswapped half-float order. Mesa emits none of them for an ordinary
/// colour, so none has ever been seen, and a channel order guessed wrong is a picture whose
/// red and blue have traded places.
fn tlbPixel(r: *const sim.Result, samples: u32) sim.Error![lanes]Rgba {
    const conf = r.tlb_conf;
    if (r.tlb_len == 0) return error.Unimplemented;
    // A write that names one sample rather than the pixel. Where a pixel holds one sample the two
    // say the same thing, and the colour is taken as written; where it holds more, the shader
    // would have to be run once a sample for the writes to be told apart, and this runs it once a
    // pixel, so that is still refused rather than answered wrongly.
    //
    // Refusing it outright is what a frame cannot survive: the fragment is dropped, and a draw
    // whose every fragment is dropped leaves the frame exactly as the clear left it.
    if (conf & TlbConf.per_pixel == 0 and samples > 1) return error.Unimplemented;

    var channels: [4]sim.Vec = @splat(@as(sim.Vec, @splat(0)));
    var count: usize = 0;
    switch (conf & TlbConf.type_mask) {
        TlbConf.type_f16 => {
            if (conf & TlbConf.f16_swap_hi_lo == 0) return error.Unimplemented;
            count = if (conf & TlbConf.f16_four_channels != 0) 4 else 2;
            if (r.tlb_len * 2 < count) return error.Unimplemented;
            for (0..count) |c| {
                const word = r.tlb[c / 2];
                for (0..lanes) |i| {
                    const half: u16 = @truncate(if (c % 2 == 0) word[i] else word[i] >> 16);
                    channels[c][i] = @bitCast(@as(f32, @floatCast(@as(f16, @bitCast(half)))));
                }
            }
        },
        TlbConf.type_f32 => {
            count = @as(usize, conf & 3) + 1;
            if (r.tlb_len < count) return error.Unimplemented;
            for (0..count) |c| channels[c] = r.tlb[c];
        },
        else => return error.Unimplemented,
    }

    // A channel the shader did not write is zero, except alpha, which is one: a shader writing
    // three channels means an opaque colour, not an invisible one.
    var out: [lanes]Rgba = @splat(@as(Rgba, @splat(0)));
    for (0..lanes) |i| {
        for (0..4) |c| {
            out[i][c] = if (c < count) @bitCast(channels[c][i]) else if (c == 3) 1.0 else 0.0;
        }
    }
    return out;
}

/// The fragment shader runs sixteen pixels at a time, a lane apiece, as the hardware does -- not
/// a pixel at a time. Each lane gets its own interpolated varyings and its own W, and the shader
/// writes a colour per lane to the tile buffer, which is read back here and put where the lanes
/// came from. A model that ran the shader a pixel at a time would agree on every pixel of a
/// simple shader and disagree on anything that looks across lanes.
/// Whether a fragment at depth `z` passes the test against the `stored` depth already there.
///
/// The chip holds eight comparisons and a frame picks one. Equality is an exact comparison, as it
/// is in the chip: the depth buffer holds what a shader wrote, and two fragments that wrote the
/// same number are equal whatever rounding went before.
fn depthPasses(f: cl.CompareFunc, z: f32, stored: f32) bool {
    return switch (f) {
        .never => false,
        .less => z < stored,
        .equal => z == stored,
        .lequal => z <= stored,
        .greater => z > stored,
        .notequal => z != stored,
        .gequal => z >= stored,
        .always => true,
    };
}

pub fn rasterizeTriangle(
    fs_program: []const qpu.Inst,
    fs_uniforms: []align(1) const u32,
    /// What the fragment shader's texture unit reads through. Null where there is none, which a
    /// shader that never samples does not notice and one that does stops on.
    memory: ?*mmu.Mmu,
    tile: *Tile,
    v0: ShadedVertex,
    v1: ShadedVertex,
    v2: ShadedVertex,
    opts: RasterOptions,
) sim.Error!void {
    const cw = isClockwise(v0, v1, v2);
    const forward = !opts.has_facing or cw == opts.front_is_clockwise;
    if (!(if (forward) opts.draw_forward else opts.draw_reverse)) return;

    // Which way the edge functions point follows the winding, so the test is against the
    // triangle's own sign rather than against a fixed one.
    const sign: f32 = if (cw) -1.0 else 1.0;
    const area = edge(v0.x(), v0.y(), v1.x(), v1.y(), v2.x(), v2.y()) * sign;
    if (area == 0) return; // a degenerate triangle covers nothing, however it is wound

    const x0: u32 = clampToTile(@min(v0.x(), @min(v1.x(), v2.x())) - @as(f32, @floatFromInt(tile.origin_x)), tile.width);
    const x1: u32 = clampToTile(@max(v0.x(), @max(v1.x(), v2.x())) - @as(f32, @floatFromInt(tile.origin_x)), tile.width);
    const y0: u32 = clampToTile(@min(v0.y(), @min(v1.y(), v2.y())) - @as(f32, @floatFromInt(tile.origin_y)), tile.height);
    const y1: u32 = clampToTile(@max(v0.y(), @max(v1.y(), v2.y())) - @as(f32, @floatFromInt(tile.origin_y)), tile.height);

    var batch: Batch = .{
        .tile = tile,
        .v = .{ v0, v1, v2 },
        .sign = sign,
        .area = area,
        .depth_offset = if (opts.depth_offset) |o| depthOffsetOf(o, v0, v1, v2) else 0,
        .opts = opts,
        .memory = memory,
        // The stencil follows the primitive's own facing, which is settled here once for the
        // whole triangle rather than looked up a sample at a time.
        .stencil = if (forward) opts.stencil_front else opts.stencil_back,
        .shares = .{
            edgeIncludesItsOwn(sign, v1.x(), v1.y(), v2.x(), v2.y()),
            edgeIncludesItsOwn(sign, v2.x(), v2.y(), v0.x(), v0.y()),
            edgeIncludesItsOwn(sign, v0.x(), v0.y(), v1.x(), v1.y()),
        },
    };
    // In quads of two by two, aligned to even coordinates, because a fragment shader can ask
    // what the pixel next door interpolated -- that is what `fdx` and `fdy` are, and what a
    // texture lookup needs to pick a mipmap level. A quad with any covered pixel goes to the
    // shader whole: the uncovered ones are *helper* invocations, which run and interpolate so
    // that their neighbours have something to difference against, and write nothing.
    var qy = y0 & ~@as(u32, 1);
    while (qy <= y1) : (qy += 2) {
        var qx = x0 & ~@as(u32, 1);
        while (qx <= x1) : (qx += 2) {
            if (batch.count + 4 > lanes) try batch.flush(fs_program, fs_uniforms);
            batch.coverQuad(qx, qy);
        }
    }
    try batch.flush(fs_program, fs_uniforms);
}

/// How far a triangle's depth is shifted, by the rule the chip and OpenGL share: the factor
/// multiplies the steepest the depth changes across a pixel, and the units multiply the smallest
/// step the depth buffer has.
///
/// The slope is the larger of the two partial derivatives rather than their length. That is the
/// approximation the specification allows and the hardware takes, and it is the generous one: a
/// surface seen almost edge on is pushed further than its true gradient asks for, which is what a
/// decal on a steep wall needs if it is not to sink into it.
///
/// A degenerate triangle has no plane and so no slope. Its offset is the units alone, which costs
/// nothing to work out and keeps the arithmetic away from a division by nought.
fn depthOffsetOf(o: cl.DepthOffset, v0: ShadedVertex, v1: ShadedVertex, v2: ShadedVertex) f32 {
    // Two to the minus twenty-fourth: the step of a 24-bit depth buffer, which is the step this
    // chip counts the units in whatever the buffer it is drawing into really holds.
    const step: f32 = 1.0 / @as(f32, 1 << 24);

    const twice_area = (v1.x() - v0.x()) * (v2.y() - v0.y()) - (v2.x() - v0.x()) * (v1.y() - v0.y());
    var slope: f32 = 0;
    if (twice_area != 0) {
        const dzdx = ((v1.z - v0.z) * (v2.y() - v0.y()) - (v2.z - v0.z) * (v1.y() - v0.y())) / twice_area;
        const dzdy = ((v2.z - v0.z) * (v1.x() - v0.x()) - (v1.z - v0.z) * (v2.x() - v0.x())) / twice_area;
        slope = @max(@abs(dzdx), @abs(dzdy));
    }

    const offset = o.factor * slope + o.units * step;
    // The limit caps the offset on whichever side it is itself: a driver that wants no cap sends
    // nought, and one that has not thought about it may send a NaN, which compares false against
    // both of these and so caps nothing either.
    if (o.limit > 0) return @min(offset, o.limit);
    if (o.limit < 0) return @max(offset, o.limit);
    return offset;
}

fn clampToTile(coord: f32, size: u32) u32 {
    if (coord <= 0) return 0;
    const c: u32 = @intFromFloat(coord);
    return @min(c, size - 1);
}

/// Sixteen pixels on their way to the fragment shader, with what each of them interpolated.
const Batch = struct {
    tile: *Tile,
    v: [3]ShadedVertex,
    sign: f32,
    area: f32,
    opts: RasterOptions,
    /// For each edge, whether a pixel exactly on it is this triangle's -- the top-left rule,
    /// worked out once for the triangle rather than once a pixel.
    shares: [3]bool = @splat(true),
    /// The stencil test this triangle's facing asked for, if any.
    stencil: ?cl.StencilCfg = null,
    /// What this triangle's depth offset works out to. It is one number for the whole triangle
    /// because the steepest slope it is built from is a property of the plane, not of a pixel.
    depth_offset: f32 = 0,

    memory: ?*mmu.Mmu = null,

    count: usize = 0,
    px: [lanes]u32 = @splat(0),
    py: [lanes]u32 = @splat(0),
    z: [lanes]f32 = @splat(0),
    /// Which of each pixel's samples this triangle covered and the depth test let through, and
    /// the depth interpolated at each of them. A single-sampled pixel has one, which is the
    /// pixel: the same arithmetic, with the sample at the centre.
    cover_mask: [lanes]u4 = @splat(0),
    sample_z: [lanes][ms_samples]f32 = @splat(@splat(0)),
    w: [lanes]f32 = @splat(1),
    vary: [max_varyings]sim.Vec = @splat(@as(sim.Vec, @splat(0))),
    vary_const: [max_varyings]sim.Vec = @splat(@as(sim.Vec, @splat(0))),
    frag_w: sim.Vec = @splat(0),
    frag_z: sim.Vec = @splat(0),

    /// The three edge functions at a point, signed so that all three are positive inside the
    /// triangle whichever way it winds.
    fn edgesAt(self: *const Batch, cx: f32, cy: f32) [3]f32 {
        return .{
            edge(self.v[1].x(), self.v[1].y(), self.v[2].x(), self.v[2].y(), cx, cy) * self.sign,
            edge(self.v[2].x(), self.v[2].y(), self.v[0].x(), self.v[0].y(), cx, cy) * self.sign,
            edge(self.v[0].x(), self.v[0].y(), self.v[1].x(), self.v[1].y(), cx, cy) * self.sign,
        };
    }

    /// The barycentric weights of a point, whether or not the triangle covers it: the edge
    /// functions divided by the area, which is why an edge function is what the chip computes.
    /// Outside the triangle one of them is negative, and what they give is an extrapolation.
    fn weightsOf(self: *const Batch, e: [3]f32) [3]f32 {
        return .{ e[0] / self.area, e[1] / self.area, e[2] / self.area };
    }

    /// The weights of a point the triangle covers, or null when it does not.
    fn weightsAt(self: *const Batch, cx: f32, cy: f32) ?[3]f32 {
        const e = self.edgesAt(cx, cy);
        if (e[0] < 0 or e[1] < 0 or e[2] < 0) return null;
        // A point exactly on an edge goes to one triangle of the pair that share it, not both.
        if ((e[0] == 0 and !self.shares[0]) or (e[1] == 0 and !self.shares[1]) or
            (e[2] == 0 and !self.shares[2])) return null;
        return self.weightsOf(e);
    }

    fn depthAt(self: *const Batch, b: [3]f32) f32 {
        const z = b[0] * self.v[0].z + b[1] * self.v[1].z + b[2] * self.v[2].z;
        if (self.depth_offset == 0) return z;
        // Clamped back into the range, because a depth outside it is not a depth: the buffer
        // holds what is between the near and far planes and nothing else, and an offset pushed
        // far enough would otherwise send a fragment behind everything or in front of it. The
        // planes are the frame's own, not nought and one, since a driver may hand the viewport a
        // shallower range than the whole of it.
        const lo = @min(self.opts.depth_range[0], self.opts.depth_range[1]);
        const hi = @max(self.opts.depth_range[0], self.opts.depth_range[1]);
        return @min(hi, @max(lo, z + self.depth_offset));
    }

    /// Whether a sample at depth `z` is inside the near and far planes. The offset has already
    /// been applied and clamped by then, so this catches the primitive the clipper would have
    /// cut rather than one an offset pushed out.
    fn insidePlanes(self: *const Batch, z: f32) bool {
        const lo = @min(self.opts.depth_range[0], self.opts.depth_range[1]);
        const hi = @max(self.opts.depth_range[0], self.opts.depth_range[1]);
        return z >= lo and z <= hi;
    }

    /// Adds a two-by-two quad of pixels, if the triangle covers any of them. All four go in,
    /// in the order a shader differences them: lane 0 and 1 side by side, lane 2 below lane 0.
    ///
    /// Three things here no test holds down, because none of them changes what this model draws:
    /// aligning the quads to even coordinates, rolling back a quad of nothing but helpers, and
    /// reporting a helper's coverage to `msf`. A helper writes nothing either way, so output is
    /// the same whichever pixels are grouped together, and a shader cannot see another lane's
    /// coverage without the lane rotation this model does not run. They are right because the
    /// chip does them -- the alignment matters for a shader differencing something that is not
    /// linear across the quad, and the rollback is work saved -- but a test would need either
    /// cross-lane operations or a count of shader passes to tell the difference. Anyone changing
    /// them should know that the suite will not notice.
    /// `fdx` is then the difference between a lane and the one whose number differs in bit zero,
    /// and `fdy` between it and the one differing in bit one.
    ///
    /// A pixel the triangle misses is still shaded, as a helper: it interpolates and runs but
    /// writes nothing, which is how the covered pixel beside it has a neighbour to ask. Nothing
    /// is added at all when the quad is entirely outside, since then there is nothing to help.
    fn coverQuad(self: *Batch, qx: u32, qy: u32) void {
        const base = self.count;
        var any = false;
        for (0..4) |i| {
            const x = qx + @as(u32, @intCast(i & 1));
            const y = qy + @as(u32, @intCast(i >> 1));
            // Off the tile entirely -- which happens only where a tile's own width or height is
            // odd: the lane is filled from the quad's origin, which is inside, but purely as a
            // helper. Testing it for coverage again would apply the origin's stencil operations
            // a second time, and leaving the lane unwritten would have it difference against
            // whatever the batch before it left there.
            const in_tile = x < self.tile.width and y < self.tile.height;
            if (in_tile) {
                if (self.cover(x, y, false)) any = true;
            } else {
                _ = self.cover(qx, qy, true);
            }
        }
        // Every lane of an untouched quad is a helper, and a quad of nothing but helpers has no
        // reason to run: roll the batch back rather than spending a shader pass on it.
        if (!any) self.count = base;
    }

    /// Adds a pixel to the batch. Returns whether the triangle covers any of its samples and
    /// they pass the depth and stencil tests -- a pixel that fails is still added, as a helper
    /// with nothing covered, so that the quad it belongs to stays whole.
    ///
    /// `as_helper` adds it as a helper without testing it at all, for a lane that stands in for
    /// a pixel outside the tile: the tests have side effects on the stencil buffer, and a pixel
    /// already in the quad must not have them applied twice.
    fn cover(self: *Batch, x: u32, y: u32, as_helper: bool) bool {
        const fx = @as(f32, @floatFromInt(self.tile.origin_x + x));
        const fy = @as(f32, @floatFromInt(self.tile.origin_y + y));

        // Coverage, sample by sample. A sample of a pixel the rasteriser is not oversampling
        // sits at the pixel's centre like every other, so the four stand or fall together --
        // which is the whole difference between a multisampled buffer written by a draw and one
        // written by a blit.
        var mask: u4 = 0;
        var zs: [ms_samples]f32 = @splat(0);
        // A pixel the clip window excludes covers nothing, but it still joins the quad as a
        // helper: its neighbours need it to work out how fast a coordinate is changing, and a
        // helper writes nothing anyway, so dropping it outright would spoil their derivatives.
        const clipped = if (self.opts.clip) |window|
            !window.holds(self.tile.origin_x + x, self.tile.origin_y + y)
        else
            false;
        for (0..if (as_helper or clipped) 0 else @min(self.tile.samples, ms_samples)) |s| {
            // The sample mask applies only to a multisampled frame, which is what GL says and
            // what the chip does: a single-sampled draw is not turned off by it.
            if (self.tile.samples > 1 and self.opts.sample_mask >> @intCast(s) & 1 == 0) continue;
            const off = samplePosition(if (self.opts.oversample) self.tile.samples else 1, @intCast(s));
            const b = self.weightsAt(fx + off[0], fy + off[1]) orelse continue;
            const i = self.tile.index(x, y, @intCast(s));
            const z = self.depthAt(b);
            // Outside the near or far plane the clipper would have cut this away, so there is
            // nothing here to test or to write -- not even a stencil operation, since the sample
            // was never part of the primitive.
            if (!self.insidePlanes(z)) continue;

            // Stencil first, then depth, and each failure has its own operation. A sample
            // settled here never reaches the shader, so its operation is applied now; the one
            // for a sample that passes both waits until the shader has had its say, since a
            // fragment the shader throws away writes nothing.
            if (self.stencil) |st| {
                if (!st.passes(self.tile.stencil[i])) {
                    self.tile.stencil[i] = st.write(st.test_fail_op, self.tile.stencil[i]);
                    continue;
                }
                if (!depthPasses(self.opts.depth_func, z, self.tile.depth[i])) {
                    self.tile.stencil[i] = st.write(st.depth_fail_op, self.tile.stencil[i]);
                    continue;
                }
            } else if (!depthPasses(self.opts.depth_func, z, self.tile.depth[i])) continue;
            zs[s] = z;
            mask |= @as(u4, 1) << @intCast(s);
        }
        // The varyings are interpolated at the pixel's centre whichever samples were covered,
        // which is what the chip does: a fragment shader runs once a pixel, not once a sample.
        // For a pixel the triangle covers only partly, the centre may lie outside it, and the
        // weights then extrapolate -- as they do in the chip.
        const centre = self.weightsAt(fx + 0.5, fy + 0.5) orelse
            self.weightsOf(self.edgesAt(fx + 0.5, fy + 0.5));
        const z = self.depthAt(centre);

        // Perspective-correct interpolation: the weights interpolate 1/W linearly, and the W a
        // shader is given is one over that. Interpolating W itself would be wrong by exactly
        // the amount that makes a texture on a sloping surface look like a cheap one.
        const recip_w = centre[0] * self.v[0].recip_w + centre[1] * self.v[1].recip_w +
            centre[2] * self.v[2].recip_w;
        const w: f32 = if (recip_w == 0) 0 else 1.0 / recip_w;

        const lane = self.count;
        const b0 = centre[0];
        const b1 = centre[1];
        const b2 = centre[2];
        self.px[lane] = x;
        self.py[lane] = y;
        self.z[lane] = z;
        self.cover_mask[lane] = mask;
        self.sample_z[lane] = zs;
        self.w[lane] = w;
        self.frag_w[lane] = @bitCast(w);
        self.frag_z[lane] = @bitCast(z);

        // What `ldvary` hands a shader is the part of a varying that still has to be multiplied
        // by W, with the constant term left in r5 -- so the shader's own multiply and add give
        // the interpolated value back. The constant term is the varying at the first vertex,
        // which is what makes the arithmetic come out.
        const n = @min(self.v[0].varying_count, max_varyings);
        for (0..n) |k| {
            const a0 = self.v[0].varyings[k];
            const a1 = if (k < self.v[1].varying_count) self.v[1].varyings[k] else 0;
            const a2 = if (k < self.v[2].varying_count) self.v[2].varyings[k] else 0;
            const value = (b0 * a0 * self.v[0].recip_w + b1 * a1 * self.v[1].recip_w +
                b2 * a2 * self.v[2].recip_w) * w;
            self.vary_const[k][lane] = @bitCast(a0);
            self.vary[k][lane] = @bitCast(if (w == 0) @as(f32, 0) else (value - a0) / w);
        }

        self.count += 1;
        return mask != 0;
    }

    /// Runs the fragment shader over the pixels gathered so far and writes what it drew.
    fn flush(self: *Batch, program: []const qpu.Inst, uniforms: []align(1) const u32) sim.Error!void {
        if (self.count == 0) return;
        const n = @min(self.v[0].varying_count, max_varyings);
        // What the tile buffer already holds at each lane's pixel, for a shader that blends by
        // reading its destination rather than leaving the fixed-function unit to do it. Two
        // words, because four channels of half float are read as two: red and green, then blue
        // and alpha, the earlier channel in the low half.
        //
        // The first sample is the one read. A shader blending a multisampled pixel reads each
        // sample in turn and this gives it the first every time, so that case is left refused
        // in `tlbPixel` rather than answered wrongly here.
        var tlb_in: [2]sim.Vec = .{ @splat(0), @splat(0) };
        for (0..self.count) |lane| {
            const d = self.tile.color[self.tile.index(self.px[lane], self.py[lane], 0)];
            tlb_in[0][lane] = halfPair(d[0], d[1]);
            tlb_in[1][lane] = halfPair(d[2], d[3]);
        }
        var env: sim.Env = .{
            .uniforms = uniforms,
            .varyings = self.vary[0..n],
            .varying_consts = self.vary_const[0..n],
            .fragment = true,
            .frag_w = self.frag_w,
            .frag_centroid_w = self.frag_w,
            .frag_z = self.frag_z,
            // Only the lanes that were filled cover anything, which is what `msf` reports and
            // what keeps a shader from drawing with the leftovers of the batch before.
            .ms_mask = self.coverageMask(),
            .code_addr = self.opts.code_addr,
            .memory = self.memory,
            .tlb_color_in = &tlb_in,
        };
        const result = try sim.run(program, &env);
        if (result.tlb_len == 0) {
            if (self.opts.no_color_written) |tally| tally.* += 1;
        }
        if (result.tlb_len > 0) {
            const color = try tlbPixel(&result, self.tile.samples);
            for (0..self.count) |lane| {
                // A lane the write's condition kept out leaves its pixel as it was, which is
                // what a discarded fragment needs: painting it black would be worse than not
                // drawing it at all.
                if (result.tlb_mask >> @intCast(lane) & 1 == 0) continue;
                // Only the samples the triangle covered. A multisampled edge is a gradient
                // because a pixel along it keeps some of its old samples and takes some new
                // ones, and the store averages the four.
                for (0..@min(self.tile.samples, ms_samples)) |s| {
                    if (self.cover_mask[lane] >> @intCast(s) & 1 == 0) continue;
                    const i = self.tile.index(self.px[lane], self.py[lane], @intCast(s));
                    self.tile.color[i] = try colorToWrite(self.opts, color[lane], self.tile.color[i]);
                    if (self.opts.depth_update) self.tile.depth[i] = self.sample_z[lane][s];
                    if (self.stencil) |st| {
                        self.tile.stencil[i] = st.write(st.pass_op, self.tile.stencil[i]);
                    }
                }
            }
        }
        self.count = 0;
    }

    /// What `msf` reports: the samples each lane covers. A helper lane covers nothing, which is
    /// how a shader tells one from a real fragment -- and is what keeps a helper from drawing
    /// with a `msf`-guarded write.
    fn coverageMask(self: *const Batch) sim.Vec {
        var m: sim.Vec = @splat(0);
        for (0..@min(self.count, lanes)) |i| {
            m[i] = if (self.tile.samples > 1) self.cover_mask[i] else (if (self.cover_mask[i] != 0) 0xf else 0);
        }
        return m;
    }
};

/// A fragment shader that paints every pixel the colour in its first uniform, which is the
/// smallest shader that draws anything.
/// The four channels of a packed colour, as a shader's uniforms carry them: floats from zero to
/// one, red first. A shader deals in channels, not in bytes -- the packing is the tile buffer's
/// job -- so a test that wants a particular pixel asks for it this way round.
fn colorUniforms(pixel: u32) [4]u32 {
    var out: [4]u32 = undefined;
    for (&out, 0..) |*w, i| {
        const byte: u8 = @truncate(pixel >> @intCast(i * 8));
        w.* = @bitCast(@as(f32, @floatFromInt(byte)) / 255.0);
    }
    return out;
}

/// Writes a half float pair to the tile buffer from two registers, which is how a colour reaches
/// an eight-bit target: two of these and the pixel is written.
fn packToTlb(a_reg: u6, b_reg: u6) qpu.Inst {
    return qpu.encode(.{
        .op_add = .vfpack,
        .add_a = .{ .mux = .a },
        .raddr_a = a_reg,
        .add_b = .{ .mux = .b },
        .raddr_b = b_reg,
        .add_waddr = qpu.W.tlb,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
}

fn loadUniform(reg: u6) qpu.Inst {
    return qpu.encode(.{ .sig = .{ .ldunifrf = true }, .sig_addr = reg, .sig_magic = false, .op_mul = .nop }).?;
}

/// A fragment shader that writes one colour, the way a real one does: its four channels come in
/// as uniforms and leave as two words of half floats. It says nothing about what those words
/// mean, because the specifier the hardware starts with already says it -- four channels of half
/// float to render target zero -- which is why Mesa leaves the configuration out too.
fn flatShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| buf[i] = loadUniform(@intCast(10 + i));
    buf[4] = packToTlb(10, 11);
    buf[5] = packToTlb(12, 13);
    return buf[0..6];
}

/// A fragment shader that interpolates one varying and writes it as the pixel: read the varying,
/// multiply it by the W the hardware left in register 0, add the constant term `ldvary` left in
/// r5. That multiply and add is what makes interpolation perspective correct, and it is the
/// shader's own arithmetic, not the rasteriser's.
fn varyingShader(buf: []qpu.Inst) []const qpu.Inst {
    buf[0] = qpu.encode(.{ .sig = .{ .ldvary = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop }).?;
    buf[1] = qpu.encode(.{
        .op_add = .nop,
        .op_mul = .fmul,
        .mul_a = .{ .mux = .r0 },
        .mul_b = .{ .mux = .a },
        .raddr_a = 0, // the W the hardware put there
        .mul_waddr = qpu.W.r1,
        .mul_magic = true,
    }).?;
    buf[2] = qpu.encode(.{
        .op_add = .fadd,
        .add_a = .{ .mux = .r1 },
        .add_b = .{ .mux = .r5 },
        .add_waddr = 20,
        .add_magic = false,
        .op_mul = .nop,
    }).?;
    // The interpolated value in all four channels, so the pixel is a grey of it.
    buf[3] = packToTlb(20, 20);
    buf[4] = packToTlb(20, 20);
    return buf[0..5];
}

/// The channel a pixel holds, back as the float a shader wrote. A colour is bytes by the time it
/// reaches a tile, so a test reading one back gets a byte's worth of what it asked for -- which
/// is plenty to tell a right answer from a wrong one.
fn channelOf(pixel: u32, c: u2) f32 {
    const byte: u8 = @truncate(pixel >> @as(u5, c) * 8);
    return @as(f32, @floatFromInt(byte)) / 255.0;
}

test "a triangle fills the pixels it covers and no others" {
    // The whole point of the thing: a fragment shader runs over the pixels inside a triangle and
    // the tile buffer holds what it wrote. A pixel outside keeps what the clear put there.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xff00_ff00);

    var tile: Tile = .{};
    tile.clearWord(0xff00_0000, 1.0, 0);

    // A right triangle over the tile's top left corner
    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .pos = pack(0, 0) }, .{ .pos = pack(20, 0) }, .{ .pos = pack(0, 20) }, .{});

    // Inside, well clear of the hypotenuse
    try testing.expectEqual(@as(u32, 0xff00_ff00), tile.at(2, 2));
    try testing.expectEqual(@as(u32, 0xff00_ff00), tile.at(1, 15));
    // Outside it, past the hypotenuse
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(15, 15));
    // And well outside the triangle's box altogether
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(40, 40));
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(2, 30));
}

test "a triangle larger than one batch is drawn whole" {
    // The shader runs sixteen pixels at a time, so a triangle covering more than sixteen takes
    // several runs. Dropping the last part-filled batch leaves a bite out of every triangle --
    // and a bite of at most fifteen pixels, which on a 64-pixel tile is easy to miss.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);

    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .pos = pack(0, 0) }, .{ .pos = pack(63, 0) }, .{ .pos = pack(0, 63) }, .{});

    var drawn: usize = 0;
    for (0..tile.height) |y| {
        for (0..tile.width) |x| {
            if (tile.at(@intCast(x), @intCast(y)) != 0) drawn += 1;
        }
    }
    // Half a 64-pixel square, give or take the pixels the edge passes through
    try testing.expect(drawn > 1900);
    try testing.expect(drawn < 2100);
    // And a triangle smaller than one batch is drawn at all. Its pixels never fill a batch, so
    // the only thing that ever runs the shader over them is the flush at the end -- which is the
    // one a rasteriser forgets, because every other batch flushed itself by being full.
    var small: Tile = .{};
    small.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &small, .{ .pos = pack(10, 10) }, .{ .pos = pack(14, 10) }, .{ .pos = pack(10, 14) }, .{});
    try testing.expect(small.at(11, 11) != 0);
}

test "a varying is interpolated against W, not across the screen" {
    // With the three vertices at different depths, interpolating a varying linearly in screen
    // space and interpolating it perspective-correctly give different answers -- and the second
    // is the one the hardware gives, because the shader multiplies by W.
    var buf: [8]qpu.Inst = undefined;
    const fs = varyingShader(&buf);

    var v0: ShadedVertex = .{ .pos = pack(0, 0), .recip_w = 1.0, .varying_count = 1 };
    var v1: ShadedVertex = .{ .pos = pack(32, 0), .recip_w = 1.0, .varying_count = 1 };
    var v2: ShadedVertex = .{ .pos = pack(0, 32), .recip_w = 1.0, .varying_count = 1 };
    // Not zero at the first vertex: the constant term `ldvary` leaves in r5 is the varying's
    // value there, and a value of zero would hide its loss entirely.
    v0.varyings[0] = 0.25;
    v1.varyings[0] = 1.0;
    v2.varyings[0] = 1.0;

    // All at the same depth: the varying is a plain average of the weights
    var flat_tile: Tile = .{};
    flat_tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &.{}, null, &flat_tile, v0, v1, v2, .{});
    const flat = channelOf(flat_tile.at(8, 8), 0);

    // Now put the far corners four times as far away. Perspective-correct interpolation leans
    // the value towards the near vertex, where linear interpolation would not move at all.
    v1.recip_w = 0.25;
    v2.recip_w = 0.25;
    var deep_tile: Tile = .{};
    deep_tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &.{}, null, &deep_tile, v0, v1, v2, .{});
    const deep = channelOf(deep_tile.at(8, 8), 0);

    try testing.expect(flat > 0.25 and flat < 1.0);
    try testing.expect(deep > 0.25 and deep < 1.0);
    // The depth changed the answer, which is the whole claim
    try testing.expect(@abs(flat - deep) > 0.05);
    // And towards 0.25, the near vertex's value
    try testing.expect(deep < flat);

    // At the first vertex itself the varying is exactly its value there, whatever the depths:
    // that is the constant term the shader adds, so it cannot drift
    try testing.expectApproxEqAbs(@as(f32, 0.25), channelOf(deep_tile.at(0, 0), 0), 0.05);
    try testing.expectApproxEqAbs(@as(f32, 0.25), channelOf(flat_tile.at(0, 0), 0), 0.05);
}

test "a primitive outside the near or far plane is not drawn at all" {
    // The clipper cuts a primitive against the two planes before anything is rasterised, so a
    // triangle wholly beyond one of them covers nothing -- not "fails the depth test", which is a
    // different thing a frame can turn off. A model that only ever tested against the buffer
    // would draw this one, since an empty buffer at one lets anything nearer through.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const red = colorUniforms(0xff00_0000);

    for ([_]f32{ 1.5, -0.5 }) |beyond| {
        var tile: Tile = .{};
        tile.clearWord(0, 1.0, 0);
        const a: ShadedVertex = .{ .pos = pack(0, 0), .z = beyond };
        const b: ShadedVertex = .{ .pos = pack(40, 0), .z = beyond };
        const c: ShadedVertex = .{ .pos = pack(0, 40), .z = beyond };
        // The test turned off as well, so that nothing but the planes can be keeping it out.
        try rasterizeTriangle(fs, &red, null, &tile, a, b, c, .{ .depth_func = .always });
        try testing.expectEqual(@as(u32, 0), tile.at(4, 4));
    }

    // And inside them the same triangle draws, so the check above is about where it sits and not
    // about the frame being unable to draw at all.
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);
    const a: ShadedVertex = .{ .pos = pack(0, 0), .z = 0.5 };
    const b: ShadedVertex = .{ .pos = pack(40, 0), .z = 0.5 };
    const c: ShadedVertex = .{ .pos = pack(0, 40), .z = 0.5 };
    try rasterizeTriangle(fs, &red, null, &tile, a, b, c, .{ .depth_func = .always });
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(4, 4));
}

test "a primitive crossing a plane is drawn on the near side of it and not the far" {
    // The half that matters: cutting a triangle against a plane leaves the part inside, so a
    // triangle that runs from inside to outside is drawn for part of its length. A model that
    // threw away a primitive with any vertex outside would lose the part that should show.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const red = colorUniforms(0xff00_0000);
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);

    // Depth runs from nought at the left edge to two at the right, so it passes the far plane
    // half way across.
    const a: ShadedVertex = .{ .pos = pack(0, 0), .z = 0.0 };
    const b: ShadedVertex = .{ .pos = pack(40, 0), .z = 2.0 };
    const c: ShadedVertex = .{ .pos = pack(0, 40), .z = 0.0 };
    try rasterizeTriangle(fs, &red, null, &tile, a, b, c, .{ .depth_func = .always });

    // Near the left edge, inside: drawn. Past half way, outside: not.
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(2, 2));
    try testing.expectEqual(@as(u32, 0), tile.at(30, 2));
}

test "the planes a frame sends are the ones the clipper uses" {
    // A driver may hand the viewport a shallower range than the whole of it, and then a depth
    // nought and one would have let through is outside the frame's own planes. A model with the
    // range written in would draw a primitive the chip clips away.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const red = colorUniforms(0xff00_0000);

    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);
    const a: ShadedVertex = .{ .pos = pack(0, 0), .z = 0.75 };
    const b: ShadedVertex = .{ .pos = pack(40, 0), .z = 0.75 };
    const c: ShadedVertex = .{ .pos = pack(0, 40), .z = 0.75 };
    try rasterizeTriangle(fs, &red, null, &tile, a, b, c, .{
        .depth_func = .always,
        .depth_range = .{ 0.0, 0.5 },
    });
    try testing.expectEqual(@as(u32, 0), tile.at(4, 4));

    // The planes the other way up, which is what a driver sends for a reversed depth range: the
    // same range, so the same primitive is still outside it.
    var flipped: Tile = .{};
    flipped.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &red, null, &flipped, a, b, c, .{
        .depth_func = .always,
        .depth_range = .{ 0.5, 0.0 },
    });
    try testing.expectEqual(@as(u32, 0), flipped.at(4, 4));
}

test "a fragment behind what is already drawn is thrown away" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);

    const near = colorUniforms(0xff00_0000);
    const far = colorUniforms(0xff00_00ff);
    const a: ShadedVertex = .{ .pos = pack(0, 0), .z = 0.2 };
    const b: ShadedVertex = .{ .pos = pack(40, 0), .z = 0.2 };
    const c: ShadedVertex = .{ .pos = pack(0, 40), .z = 0.2 };

    try rasterizeTriangle(fs, &near, null, &tile, a, b, c, .{});
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(4, 4));

    // The same triangle, farther away: thrown away
    var d = a;
    var e = b;
    var f_ = c;
    d.z = 0.8;
    e.z = 0.8;
    f_.z = 0.8;
    try rasterizeTriangle(fs, &far, null, &tile, d, e, f_, .{});
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(4, 4));

    // And with the test turned off it draws anyway, which is what a frame sorted back to front
    // relies on
    try rasterizeTriangle(fs, &far, null, &tile, d, e, f_, .{ .depth_func = .always });
    try testing.expectEqual(@as(u32, 0xff00_00ff), tile.at(4, 4));
}

test "a triangle facing away is culled only when the frame asks" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);

    const v0: ShadedVertex = .{ .pos = pack(0, 0) };
    const v1: ShadedVertex = .{ .pos = pack(30, 0) };
    const v2: ShadedVertex = .{ .pos = pack(0, 30) };

    // Wound the other way, so it faces away
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v2, v1, .{ .draw_reverse = false, .front_is_clockwise = true });
    try testing.expectEqual(@as(u32, 0), tile.at(4, 4));

    // The same triangle wound the other way round is drawn
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .draw_reverse = false, .front_is_clockwise = true });
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(4, 4));

    // And with culling off, either winding draws -- the sign of the edge functions following the
    // winding rather than being fixed
    var both: Tile = .{};
    both.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &both, v0, v2, v1, .{});
    try testing.expectEqual(@as(u32, 0xffff_ffff), both.at(4, 4));
}

test "a triangle is drawn where it is, not where the tile is" {
    // A tile knows where it sits in the frame, and a triangle's coordinates are the frame's. A
    // rasteriser that ignored the origin would draw every tile's share of a triangle at the
    // tile's top left, which on a frame of tiles looks like a grid of copies.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);

    var tile: Tile = .{ .origin_x = 64, .origin_y = 64 };
    tile.clearWord(0, 1.0, 0);
    // A triangle entirely inside the second tile across and down
    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .pos = pack(70, 70) }, .{ .pos = pack(100, 70) }, .{ .pos = pack(70, 100) }, .{});
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(10, 10));
    try testing.expectEqual(@as(u32, 0), tile.at(1, 1));

    // And a triangle in the first tile touches this one not at all
    var elsewhere: Tile = .{ .origin_x = 64, .origin_y = 64 };
    elsewhere.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &elsewhere, .{ .pos = pack(0, 0) }, .{ .pos = pack(30, 0) }, .{ .pos = pack(0, 30) }, .{});
    for (0..elsewhere.color.len) |i| try testing.expectEqual(@as(u32, 0), elsewhere.wordAt(i));
}

/// A result as if a shader had written these words under this specifier, for testing the
/// conversion without assembling a shader to produce each case.
fn wroteToTlb(conf: u8, words: []const u32) sim.Result {
    var r: sim.Result = .{ .tlb_conf = conf, .tlb_mask = 0xffff };
    for (words, 0..) |w, i| {
        r.tlb[i] = @splat(w);
        r.tlb_len = @intCast(i + 1);
    }
    return r;
}

fn halfPair(lo: f32, hi: f32) u32 {
    const l: u16 = @bitCast(@as(f16, @floatCast(lo)));
    const h: u16 = @bitCast(@as(f16, @floatCast(hi)));
    return @as(u32, l) | @as(u32, h) << 16;
}

test "four channels of half float become the pixel they describe" {
    // The specifier the hardware starts with: four channels of half float to render target zero,
    // the earlier channel in the low half of each word. Red ends up in the low byte of the
    // pixel, which is where the target keeps it.
    const words = [_]u32{ halfPair(1.0, 0.0), halfPair(0.0, 1.0) };
    const px = packRgba((try tlbPixel(&wroteToTlb(0xff, &words), 1))[0]);
    try testing.expectEqual(@as(u32, 0xff00_00ff), px);

    // A channel between the ends is scaled into the byte, not truncated to one end or the other.
    const half = [_]u32{ halfPair(0.5, 0.25), halfPair(0.0, 1.0) };
    const mid = packRgba((try tlbPixel(&wroteToTlb(0xff, &half), 1))[0]);
    try testing.expectEqual(@as(u32, 128), mid & 0xff);
    try testing.expectEqual(@as(u32, 64), (mid >> 8) & 0xff);

    // And one outside them is clamped rather than wrapping: a shader may write any number, and a
    // brightness of two is white, not black.
    const over = [_]u32{ halfPair(2.0, -1.0), halfPair(0.0, 1.0) };
    const clamped = packRgba((try tlbPixel(&wroteToTlb(0xff, &over), 1))[0]);
    try testing.expectEqual(@as(u32, 0xff), clamped & 0xff);
    try testing.expectEqual(@as(u32, 0), (clamped >> 8) & 0xff);
}

test "a write naming one sample is answered where a pixel holds one sample" {
    // The specifier a real shell sends, and the one the model turned away. Bit two set says the
    // write is the pixel's colour; clear says it is one sample's, which is what a driver that is
    // not shading each sample separately sends -- and where a pixel holds a single sample the two
    // describe the same write.
    //
    // Refusing it is the worst way to be wrong about it. The fragment is dropped, every fragment
    // of the draw with it, and the frame comes out exactly as the clear left it: a picture that
    // never arrives, with nothing to say why.
    const words = [_]u32{ halfPair(1.0, 0.0), halfPair(0.0, 1.0) };
    const per_sample = 0xff & ~@as(u8, 1 << 2);
    const px = packRgba((try tlbPixel(&wroteToTlb(per_sample, &words), 1))[0]);
    try testing.expectEqual(@as(u32, 0xff00_00ff), px);

    // The same write, said the other way, is the same colour: nothing about the specifier's other
    // bits changes with it.
    const whole = packRgba((try tlbPixel(&wroteToTlb(0xff, &words), 1))[0]);
    try testing.expectEqual(whole, px);

    // Where a pixel holds more than one sample the two part company, and running the shader once a
    // pixel cannot tell the writes apart -- so that is refused rather than answered wrongly.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(per_sample, &words), 4));
    // While a write naming the pixel is answered whatever the frame holds.
    _ = try tlbPixel(&wroteToTlb(0xff, &words), 4);
}

test "a two-channel write leaves blue dark and alpha opaque" {
    // A shader writing fewer channels than the target has means the rest are absent, not black
    // all the way through: an absent alpha is one, or every such pixel would be invisible.
    const words = [_]u32{halfPair(1.0, 0.5)};
    const px = packRgba((try tlbPixel(&wroteToTlb(0xff & ~@as(u8, 1), &words), 1))[0]);
    try testing.expectEqual(@as(u32, 0xff), px & 0xff);
    try testing.expectEqual(@as(u32, 128), (px >> 8) & 0xff);
    try testing.expectEqual(@as(u32, 0), (px >> 16) & 0xff);
    try testing.expectEqual(@as(u32, 0xff), px >> 24);
}

test "a float colour is a word a channel, as many as the specifier says" {
    // The other form a colour comes in: one 32-bit float per channel, and the bottom two bits of
    // the specifier count them rather than choosing between two sizes.
    const conf: u8 = 0x38 | 0x04 | 3; // float, render target zero, per pixel, four channels
    const words = [_]u32{ @bitCast(@as(f32, 1.0)), @bitCast(@as(f32, 0.0)), @bitCast(@as(f32, 0.5)), @bitCast(@as(f32, 1.0)) };
    const px = packRgba((try tlbPixel(&wroteToTlb(conf, &words), 1))[0]);
    try testing.expectEqual(@as(u32, 0xff), px & 0xff);
    try testing.expectEqual(@as(u32, 128), (px >> 16) & 0xff);
    try testing.expectEqual(@as(u32, 0xff), px >> 24);

    // Too few words for what it claimed is refused, not padded with whatever was there.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(conf, words[0..2]), 1));
}

test "the colour forms this does not convert are refused, not guessed" {
    const words = [_]u32{ 0, 0 };
    // An integer target, whose channels are not floats at all.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(0x38 | 0x04 | (1 << 6), &words), 1));
    // A depth or stencil write, which is not a colour.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(0x38 | 0x04 | (2 << 6), &words), 1));
    // The unswapped half-float order: Mesa never emits it, so which channel is in which half
    // has never been seen, and guessing trades red for blue.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(0xff & ~@as(u8, 2), &words), 1));
    // And a write naming one sample of a pixel that holds several, which would need the shader run
    // once a sample to tell the writes apart. Where a pixel holds one sample it is answered, that
    // being the same write said another way -- the test above has it.
    try testing.expectError(error.Unimplemented, tlbPixel(&wroteToTlb(0xff & ~@as(u8, 4), &words), 4));
}

/// A fragment shader that writes its colour only in the first lane of each batch, by comparing
/// the lane index against zero and conditioning both halves of the write on the result. This is
/// the shape a discarded fragment has: the shader runs for every lane and only some of them draw.
fn discardingShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| buf[i] = loadUniform(@intCast(10 + i));
    buf[4] = qpu.encode(.{ .op_add = .eidx, .add_waddr = qpu.W.r0, .add_magic = true, .op_mul = .nop }).?;
    buf[5] = qpu.encode(.{
        .op_add = .sub,
        .add_a = .{ .mux = .r0 },
        .add_b = .{ .mux = .b },
        .raddr_b = 0, // the small immediate zero
        .sig = .{ .small_imm_b = true },
        .add_waddr = qpu.W.nop,
        .add_magic = true,
        .flags = .{ .apf = .pushz },
        .op_mul = .nop,
    }).?;
    for (0..2) |i| {
        buf[6 + i] = qpu.encode(.{
            .op_add = .vfpack,
            .add_a = .{ .mux = .a },
            .raddr_a = @intCast(10 + i * 2),
            .add_b = .{ .mux = .b },
            .raddr_b = @intCast(11 + i * 2),
            .add_waddr = qpu.W.tlb,
            .add_magic = true,
            .flags = .{ .ac = .ifa },
            .op_mul = .nop,
        }).?;
    }
    return buf[0..8];
}

test "a fragment whose write was conditioned out keeps the pixel it had" {
    // What a discarded fragment needs. The shader runs for all sixteen lanes, the colour is
    // worked out for all sixteen, and only the lanes the condition kept let it reach a pixel.
    // A model that painted the rest would fill a discarded fragment with the colour it would
    // have had, which is the opposite of discarding it.
    var buf: [12]qpu.Inst = undefined;
    const fs = discardingShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    const clear: u32 = 0x0000_00ff;

    var tile: Tile = .{};
    tile.clearWord(clear, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .pos = pack(0, 0) }, .{ .pos = pack(20, 0) }, .{ .pos = pack(0, 20) }, .{});

    var painted: usize = 0;
    var kept: usize = 0;
    for (0..24) |y| {
        for (0..24) |x| {
            const px = tile.at(@intCast(x), @intCast(y));
            if (px == 0xffff_ffff) painted += 1 else if (px == clear) kept += 1;
        }
    }
    // The triangle covers something over two hundred pixels and one lane in every sixteen drew,
    // so the answer is a dotted triangle of a dozen or so -- not a filled one. That gap is the
    // whole test: a model that ignored which lanes wrote would paint every covered pixel, and
    // every count below would still be positive.
    try testing.expect(painted > 5);
    try testing.expect(painted < 60);
    // Nothing is a third colour: a lane that did not draw kept the clear exactly, rather than
    // taking some part of what the shader worked out.
    try testing.expectEqual(@as(usize, 24 * 24), painted + kept);
}

/// The blend every ordinary transparency uses: the colour arriving scaled by its own alpha, over
/// the colour already there scaled by what is left.
fn overBlend() Blend {
    return .{ .cfg = .{
        .render_target_mask = 1,
        .color_mode = .add,
        .color_src = .src_alpha,
        .color_dst = .inv_src_alpha,
        .alpha_mode = .add,
        .alpha_src = .one,
        .alpha_dst = .inv_src_alpha,
    } };
}

test "a half-transparent colour over another lands halfway between them" {
    // What blending is for. Red at half alpha over blue gives a purple: half of each, and an
    // alpha that has gone up rather than being replaced.
    const src = 0x8000_00ff; // red, alpha 0x80
    const dst = 0xffff_0000; // opaque blue
    const got = try colorToWriteWord(.{ .blend = overBlend() }, src, dst);

    const r = got & 0xff;
    const b = (got >> 16) & 0xff;
    // 0x80 is a hair over a half, so red lands a hair over half of 0xff and blue a hair under.
    try testing.expect(r >= 0x80 and r <= 0x81);
    try testing.expect(b >= 0x7e and b <= 0x80);
    try testing.expectEqual(@as(u32, 0), (got >> 8) & 0xff);
    // One plus the rest of the way to one: an opaque thing under a half-transparent one stays
    // opaque, which is why the alpha factors are not the colour ones.
    try testing.expectEqual(@as(u32, 0xff), got >> 24);
}

test "a colour that is fully one way or the other is left alone by the blend" {
    // The two ends of the same blend, which is the cheapest check that the factors are not
    // swapped: an opaque colour replaces what is there, and a clear one changes nothing.
    const dst = 0xff00_8040;
    try testing.expectEqual(@as(u32, 0xff20_4080), try colorToWriteWord(.{ .blend = overBlend() }, 0xff20_4080, dst));
    const clear = try colorToWriteWord(.{ .blend = overBlend() }, 0x0020_4080, dst);
    try testing.expectEqual(@as(u32, 0x8040), clear & 0xffff);
}

test "the modes that are arithmetic on the pair each do their own arithmetic" {
    const with = struct {
        fn mode(m: cl.BlendMode) !u32 {
            var b = overBlend();
            b.cfg.color_mode = m;
            b.cfg.alpha_mode = m;
            b.cfg.color_src = .one;
            b.cfg.color_dst = .one;
            b.cfg.alpha_src = .one;
            b.cfg.alpha_dst = .one;
            return colorToWriteWord(.{ .blend = b }, 0xff40_4040, 0xff80_8080);
        }
    };
    // Both factors one, so each mode shows itself plainly: 0x40 and 0x80 added, subtracted each
    // way round, and the smaller and larger of the two.
    try testing.expectEqual(@as(u32, 0xc0), try with.mode(.add) & 0xff);
    try testing.expectEqual(@as(u32, 0), try with.mode(.sub) & 0xff); // 0x40 - 0x80, clamped up
    try testing.expectEqual(@as(u32, 0x40), try with.mode(.rsub) & 0xff);
    try testing.expectEqual(@as(u32, 0x40), try with.mode(.min) & 0xff);
    try testing.expectEqual(@as(u32, 0x80), try with.mode(.max) & 0xff);

    // The advanced equations are a different thing in the same field. Approximating one with an
    // add would draw something plausible and wrong, so they are refused.
    try testing.expectError(error.Unimplemented, with.mode(.mul));
    try testing.expectError(error.Unimplemented, with.mode(.screen));
    try testing.expectError(error.Unimplemented, with.mode(.darken));
    try testing.expectError(error.Unimplemented, with.mode(.lighten));
}

test "min and max ignore the factors rather than applying them first" {
    // A factor applied before a minimum would decide which of the two won, which is not what a
    // minimum means. Zero on both sides would make every pixel black if the factors were used.
    var b = overBlend();
    b.cfg.color_mode = .min;
    b.cfg.alpha_mode = .min;
    b.cfg.color_src = .zero;
    b.cfg.color_dst = .zero;
    b.cfg.alpha_src = .zero;
    b.cfg.alpha_dst = .zero;
    try testing.expectEqual(@as(u32, 0x40), try colorToWriteWord(.{ .blend = b }, 0xff40_4040, 0xff80_8080) & 0xff);
}

test "a factor that names the constant colour reads the constant colour" {
    var b = overBlend();
    b.cfg.color_src = .const_color;
    b.cfg.color_dst = .zero;
    b.constant = .{ 0.5, 0.0, 0.0, 1.0 };
    // Red times a half; green times nothing, because the constant's green is nothing.
    const got = try colorToWriteWord(.{ .blend = b }, 0xffff_ffff, 0);
    try testing.expectEqual(@as(u32, 0x80), got & 0xff);
    try testing.expectEqual(@as(u32, 0), (got >> 8) & 0xff);

    // And its alpha separately, which is a different channel of the same packet.
    b.cfg.color_src = .const_alpha;
    b.constant = .{ 0.0, 0.0, 0.0, 0.5 };
    try testing.expectEqual(@as(u32, 0x80), try colorToWriteWord(.{ .blend = b }, 0xffff_ffff, 0) & 0xff);
}

test "saturating alpha fades as the pixel underneath fills up" {
    // The one factor that is not a plain quantity. Over an empty pixel it is the whole of the
    // source's alpha; over a full one it is nothing, so drawing again adds nothing.
    var b = overBlend();
    b.cfg.color_src = .src_alpha_saturate;
    b.cfg.color_dst = .one;
    try testing.expectEqual(@as(u32, 0xff), try colorToWriteWord(.{ .blend = b }, 0xffff_ffff, 0) & 0xff);
    // Half full underneath leaves a hair under half, since 0x80 of 0xff is a hair over a half.
    const half = try colorToWriteWord(.{ .blend = b }, 0xffff_ffff, 0x8000_0000) & 0xff;
    try testing.expect(half >= 0x7e and half <= 0x80);
    try testing.expectEqual(@as(u32, 0), try colorToWriteWord(.{ .blend = b }, 0xffff_ffff, 0xff00_0000) & 0xff);
}

test "the write mask keeps the channels it names, and it is the opposite way round" {
    // The driver sends the complement of what the application asked for, so a set bit means do
    // not write. A model that took it straight would write exactly the channels it must not.
    const src = 0xffff_ffff;
    const dst = 0x1020_3040;
    // Blue and alpha kept, red and green written.
    const got = try colorToWriteWord(.{ .write_mask = 0b1100 }, src, dst);
    try testing.expectEqual(@as(u32, 0xff), got & 0xff);
    try testing.expectEqual(@as(u32, 0xff), (got >> 8) & 0xff);
    try testing.expectEqual(@as(u32, 0x20), (got >> 16) & 0xff);
    try testing.expectEqual(@as(u32, 0x10), got >> 24);

    // All four kept leaves the pixel exactly as it was: a draw with nothing to write writes
    // nothing, rather than a rounded version of what was there.
    try testing.expectEqual(dst, try colorToWriteWord(.{ .write_mask = 0b1111 }, src, dst));
    // And none kept is the ordinary case, which must not go through the rounding either.
    try testing.expectEqual(src, try colorToWriteWord(.{ .write_mask = 0 }, src, dst));
}

test "a masked channel is taken back after the blend, not before it" {
    // The order matters: the blend reads the destination it is mixing with, and the mask then
    // decides which of the results are kept. Masking first would blend against a colour that is
    // not there.
    var b = overBlend();
    b.cfg.color_src = .dst_color;
    b.cfg.color_dst = .zero;
    // Red is masked off, so the pixel keeps its own red -- but green is blended against the
    // destination's green, which the mask has nothing to do with.
    const got = try colorToWriteWord(.{ .blend = b, .write_mask = 0b0001 }, 0xffff_ffff, 0xff00_8040);
    try testing.expectEqual(@as(u32, 0x40), got & 0xff);
    try testing.expectEqual(@as(u32, 0x80), (got >> 8) & 0xff);
}

test "alpha is blended by its own mode, not the colour's" {
    // Colour and alpha have a mode each, and a target that mixes its colours while keeping the
    // greater of the two alphas is an ordinary thing to ask for. Every other test here happens
    // to set both modes the same, which would let one stand in for the other unnoticed.
    var b = overBlend();
    b.cfg.color_mode = .add;
    b.cfg.color_src = .one;
    b.cfg.color_dst = .one;
    b.cfg.alpha_mode = .max;
    // Factors a maximum pays no attention to, so using the colour's mode here would give black.
    b.cfg.alpha_src = .zero;
    b.cfg.alpha_dst = .zero;

    const got = try colorToWriteWord(.{ .blend = b }, 0x4040_4040, 0x8080_8080);
    try testing.expectEqual(@as(u32, 0xc0), got & 0xff);
    try testing.expectEqual(@as(u32, 0x80), got >> 24);
}

/// A vertex at a pixel position, for the widening tests: they care where a corner lands, which is
/// read back out of the packed word, so the position has to go in through the same packing.
fn vertexAt(px: f32, py: f32) ShadedVertex {
    return .{ .pos = packXy(px, py) };
}

test "a depth offset is the slope times a factor plus the buffer's own step times the units" {
    // A vertex at a depth, so that a triangle has a plane to take a slope from.
    const at = struct {
        fn v(px: f32, py: f32, z: f32) ShadedVertex {
            var out = vertexAt(px, py);
            out.z = z;
            return out;
        }
    }.v;

    // Two to the minus twenty-fourth is the step the units are counted in: the 24-bit buffer's,
    // whatever the buffer being drawn into really holds. Mesa is what settles that -- it scales
    // the units it sends by 256 for a 16-bit buffer, which only works out against this step.
    //
    // Written out rather than taken from the source, so that this holds the constant down: a test
    // that said `1.0 / (1 << 24)` as well would agree with the model however the model was wrong.
    const step: f32 = 0.000000059604644775390625;
    try testing.expectEqual(step, 1.0 / @as(f32, 1 << 24));

    // Flat: no slope at all, so the factor buys nothing and the units are the whole of it.
    const flat = [3]ShadedVertex{ at(0, 0, 0.5), at(10, 0, 0.5), at(0, 10, 0.5) };
    try testing.expectEqual(@as(f32, 0), depthOffsetOf(.{ .factor = 100, .units = 0, .limit = 0 }, flat[0], flat[1], flat[2]));
    try testing.expectEqual(2 * step, depthOffsetOf(.{ .factor = 100, .units = 2, .limit = 0 }, flat[0], flat[1], flat[2]));

    // Sloped: the depth climbs by a tenth over ten pixels of x and not at all over y, so the
    // steepest slope is a hundredth and a factor of one buys exactly that.
    const sloped = [3]ShadedVertex{ at(0, 0, 0.5), at(10, 0, 0.6), at(0, 10, 0.5) };
    const slope = depthOffsetOf(.{ .factor = 1, .units = 0, .limit = 0 }, sloped[0], sloped[1], sloped[2]);
    try testing.expectApproxEqAbs(@as(f32, 0.01), slope, 1e-6);
    // And the two halves add rather than one replacing the other.
    const both = depthOffsetOf(.{ .factor = 1, .units = 1, .limit = 0 }, sloped[0], sloped[1], sloped[2]);
    try testing.expectApproxEqAbs(0.01 + step, both, 1e-6);

    // The steeper of the two directions is what counts, not their length: a slope in y alone
    // reads the same as the same slope in x.
    const steep_y = [3]ShadedVertex{ at(0, 0, 0.5), at(10, 0, 0.5), at(0, 10, 0.6) };
    try testing.expectApproxEqAbs(@as(f32, 0.01), depthOffsetOf(.{ .factor = 1, .units = 0, .limit = 0 }, steep_y[0], steep_y[1], steep_y[2]), 1e-6);

    // A positive limit caps from above and a negative one from below; nought caps nothing, which
    // is what a driver that does not use the limit sends.
    try testing.expectApproxEqAbs(@as(f32, 0.005), depthOffsetOf(.{ .factor = 1, .units = 0, .limit = 0.005 }, sloped[0], sloped[1], sloped[2]), 1e-6);
    try testing.expectApproxEqAbs(@as(f32, 0.01), depthOffsetOf(.{ .factor = 1, .units = 0, .limit = 0.02 }, sloped[0], sloped[1], sloped[2]), 1e-6);
    const pushed_back = depthOffsetOf(.{ .factor = -1, .units = 0, .limit = -0.005 }, sloped[0], sloped[1], sloped[2]);
    try testing.expectApproxEqAbs(@as(f32, -0.005), pushed_back, 1e-6);

    // A degenerate triangle has no plane, so no slope to scale -- and no division by nought.
    const degenerate = [3]ShadedVertex{ at(5, 5, 0.5), at(5, 5, 0.5), at(5, 5, 0.5) };
    try testing.expectEqual(step, depthOffsetOf(.{ .factor = 1000, .units = 1, .limit = 0 }, degenerate[0], degenerate[1], degenerate[2]));
}

test "the two line modes measure a diagonal line's width in different directions" {
    // A line at forty-five degrees is where the modes part company. Diamond exit widens straight
    // down, so the quad is as tall as the width asked for; perpendicular end caps widens square
    // to the line, so the quad is that wide and correspondingly taller -- by a factor of root
    // two, this line's own slope. A model with one mode for both draws every smoothed line too
    // thin, or every plain one too thick, and nothing says which.
    const w: f32 = 8;
    const a = vertexAt(10, 10);
    const b = vertexAt(70, 70);

    const diamond = lineTriangles(a, b, w, 0, .diamond_exit).?;
    const perp = lineTriangles(a, b, w, 0, .perp_end_caps).?;

    // The corners of each quad, as the two triangles share them.
    const d_corners = [4]ShadedVertex{ diamond[0][0], diamond[0][1], diamond[0][2], diamond[1][2] };
    const p_corners = [4]ShadedVertex{ perp[0][0], perp[0][1], perp[0][2], perp[1][2] };

    // Diamond exit offsets each end straight down by half the width and no further, so its
    // corners sit at the ends' own x.
    for (d_corners) |c| {
        try testing.expect(c.x() == 10 or c.x() == 70);
    }
    try testing.expectApproxEqAbs(@as(f32, w), boundsOf(&d_corners).y1 - boundsOf(&d_corners).y0 - 60, 0.01);

    // Perpendicular end caps offsets square to the line, so no corner is at an end's x and the
    // offset itself is root two over two of the half width in each direction.
    const half_diag: f32 = 8 * 0.5 * 0.70710678;
    try testing.expectApproxEqAbs(10 - half_diag, boundsOf(&p_corners).x0, 0.01);
    try testing.expectApproxEqAbs(70 + half_diag, boundsOf(&p_corners).x1, 0.01);

    // Both quads are centred on the same line, however they are widened.
    for ([2][4]ShadedVertex{ d_corners, p_corners }) |corners| {
        var cx: f32 = 0;
        var cy: f32 = 0;
        for (corners) |c| {
            cx += c.x() / 4;
            cy += c.y() / 4;
        }
        try testing.expectApproxEqAbs(@as(f32, 40), cx, 0.01);
        try testing.expectApproxEqAbs(@as(f32, 40), cy, 0.01);
    }

    // An upright or a flat line has no diagonal to argue about, so the modes agree on it.
    const flat_d = lineTriangles(vertexAt(10, 50), vertexAt(70, 50), w, 0, .diamond_exit).?;
    const flat_p = lineTriangles(vertexAt(10, 50), vertexAt(70, 50), w, 0, .perp_end_caps).?;
    for (flat_d, flat_p) |td, tp| {
        for (td, tp) |vd, vp| {
            try testing.expectApproxEqAbs(vd.x(), vp.x(), 0.01);
            try testing.expectApproxEqAbs(vd.y(), vp.y(), 0.01);
        }
    }
}

const Bounds = struct { x0: f32, y0: f32, x1: f32, y1: f32 };

/// The rectangle a set of corners spans, in pixels.
fn boundsOf(corners: []const ShadedVertex) Bounds {
    var out: Bounds = .{ .x0 = corners[0].x(), .y0 = corners[0].y(), .x1 = corners[0].x(), .y1 = corners[0].y() };
    for (corners[1..]) |c| {
        out.x0 = @min(out.x0, c.x());
        out.y0 = @min(out.y0, c.y());
        out.x1 = @max(out.x1, c.x());
        out.y1 = @max(out.y1, c.y());
    }
    return out;
}

test "a position put back into the packed word comes out where it went in" {
    // Sixteenths of a pixel are what the word holds, so these are the positions widening makes.
    for ([_][2]f32{ .{ 0, 0 }, .{ 10.5, 20.25 }, .{ -3.5, 7.0 }, .{ 100.0625, 0.9375 } }) |p| {
        const v: ShadedVertex = .{ .pos = packXy(p[0], p[1]) };
        try testing.expectEqual(p[0], v.x());
        try testing.expectEqual(p[1], v.y());
    }
    // Far outside the frame the word runs out of bits, and a coordinate is held at the end of
    // its range rather than wrapping round to the other side of the screen.
    const far: ShadedVertex = .{ .pos = packXy(10_000, -10_000) };
    try testing.expect(far.x() > 2000);
    try testing.expect(far.y() < -2000);
}

test "a point is drawn as a square of its own size about the vertex" {
    const quad = pointTriangles(vertexAt(40, 24), 6, 0).?;
    // Both triangles are corners of one square, three pixels out from the vertex each way.
    const all = [_]ShadedVertex{ quad[0][0], quad[0][1], quad[0][2], quad[1][0], quad[1][1], quad[1][2] };
    const b = boundsOf(&all);
    try testing.expectEqual(@as(f32, 37), b.x0);
    try testing.expectEqual(@as(f32, 43), b.x1);
    try testing.expectEqual(@as(f32, 21), b.y0);
    try testing.expectEqual(@as(f32, 27), b.y1);
    // And the pair is a square rather than two triangles of the same one: between them they
    // cover both of the corners the first triangle leaves out.
    try testing.expect(sameSide(quad[0][0], quad[0][1], quad[0][2], 42.5, 21.5) or
        sameSide(quad[1][0], quad[1][1], quad[1][2], 42.5, 21.5));
    try testing.expect(sameSide(quad[0][0], quad[0][1], quad[0][2], 37.5, 26.5) or
        sameSide(quad[1][0], quad[1][1], quad[1][2], 37.5, 26.5));
}

test "a point with no size is not drawn at all" {
    // A square of no width covers nothing, and drawing it as the single pixel it rounds to would
    // put a point on screen that the list asked not to have.
    try testing.expect(pointTriangles(vertexAt(40, 24), 0, 0) == null);
    try testing.expect(pointTriangles(vertexAt(40, 24), -2, 0) == null);
    try testing.expect(pointTriangles(vertexAt(40, 24), 1, 0) != null);
}

test "a point's own coordinates run across it, and push the shader's varyings up" {
    var v = vertexAt(40, 24);
    v.varyings[0] = 0.75;
    v.varying_count = 1;

    const quad = pointTriangles(v, 8, 2).?;
    const all = [_]ShadedVertex{ quad[0][0], quad[0][1], quad[0][2], quad[1][2] };
    for (all) |c| {
        // The coordinates say where in the square the corner is: zero at the left and top.
        try testing.expectEqual(@as(f32, if (c.x() < 40) 0 else 1), c.varyings[0]);
        try testing.expectEqual(@as(f32, if (c.y() < 24) 0 else 1), c.varyings[1]);
        // What the vertex shader wrote is still there, two places along -- the rasteriser's own
        // varyings come first, and a shader compiled for a point expects them there.
        try testing.expectEqual(@as(f32, 0.75), c.varyings[2]);
        try testing.expectEqual(@as(u8, 3), c.varying_count);
    }

    // With them turned off the shader's varying stays where it was written.
    const plain = pointTriangles(v, 8, 0).?;
    try testing.expectEqual(@as(f32, 0.75), plain[0][0].varyings[0]);
    try testing.expectEqual(@as(u8, 1), plain[0][0].varying_count);
}

test "a line is widened across whichever way it runs along less" {
    // A line that runs mostly sideways is made taller, not wider: widening it along its own
    // direction would lengthen it instead of thickening it.
    const flat = lineTriangles(vertexAt(10, 50), vertexAt(70, 54), 4, 0, .diamond_exit).?;
    const fb = boundsOf(&[_]ShadedVertex{ flat[0][0], flat[0][1], flat[0][2], flat[1][2] });
    try testing.expectEqual(@as(f32, 10), fb.x0);
    try testing.expectEqual(@as(f32, 70), fb.x1);
    try testing.expectEqual(@as(f32, 48), fb.y0);
    try testing.expectEqual(@as(f32, 56), fb.y1);

    const steep = lineTriangles(vertexAt(50, 10), vertexAt(54, 70), 4, 0, .diamond_exit).?;
    const sb = boundsOf(&[_]ShadedVertex{ steep[0][0], steep[0][1], steep[0][2], steep[1][2] });
    try testing.expectEqual(@as(f32, 48), sb.x0);
    try testing.expectEqual(@as(f32, 56), sb.x1);
    try testing.expectEqual(@as(f32, 10), sb.y0);
    try testing.expectEqual(@as(f32, 70), sb.y1);
}

test "a line is a pixel wide however thin the list asked for, and none with no length" {
    const thin = lineTriangles(vertexAt(10, 50), vertexAt(70, 50), 0, 0, .diamond_exit).?;
    const b = boundsOf(&[_]ShadedVertex{ thin[0][0], thin[0][1], thin[0][2], thin[1][2] });
    try testing.expectEqual(@as(f32, 49.5), b.y0);
    try testing.expectEqual(@as(f32, 50.5), b.y1);

    // Two ends in the same place have no direction to be widened across, so there is no quad to
    // make of them -- a zero-length line is not a point.
    try testing.expect(lineTriangles(vertexAt(10, 50), vertexAt(10, 50), 4, 0, .diamond_exit) == null);
}

test "a line's own varying runs from one end to the other" {
    const quad = lineTriangles(vertexAt(10, 50), vertexAt(70, 50), 4, 1, .diamond_exit).?;
    for ([_]ShadedVertex{ quad[0][0], quad[0][1], quad[0][2], quad[1][2] }) |c| {
        try testing.expectEqual(@as(f32, if (c.x() == 10) 0 else 1), c.varyings[0]);
        try testing.expectEqual(@as(u8, 1), c.varying_count);
    }
}

test "the rasteriser's own varyings are two for a point, one for a line, none for a triangle" {
    try testing.expectEqual(@as(u8, 2), implicitVaryings(.points, false));
    try testing.expectEqual(@as(u8, 1), implicitVaryings(.lines, false));
    try testing.expectEqual(@as(u8, 1), implicitVaryings(.line_loop, false));
    try testing.expectEqual(@as(u8, 1), implicitVaryings(.line_strip, false));
    try testing.expectEqual(@as(u8, 0), implicitVaryings(.triangles, false));
    // The record's bit says *disable*, and a shader compiled without them needs that: it reads
    // its own first varying from where the coordinate would otherwise be.
    try testing.expectEqual(@as(u8, 0), implicitVaryings(.points, true));
    try testing.expectEqual(@as(u8, 0), implicitVaryings(.lines, true));
}

/// A program that copies `n` uniforms straight to the VPM, which is how these tests put a known
/// set of words in a stage's output.
fn uniformsToVpm(n: usize, buf: []qpu.Inst) []const qpu.Inst {
    var k: usize = 0;
    for (0..n) |_| {
        buf[k] = qpu.encode(.{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop }).?;
        buf[k + 1] = qpu.encode(.{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .a },
            .raddr_a = 1,
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
        }).?;
        k += 2;
    }
    return buf[0..k];
}

test "a point's size is read from the vertex, between the position and the varyings" {
    // The shader record says whether a shader writes each point's own size, and the word goes
    // after 1/Wc. A model that did not expect it would read the size as the first varying, and
    // every varying after it one place early -- a point shaded with the wrong colours entirely.
    var s: Scene = .{};
    var m = s.mem();
    s.record1(0, 1, 1);
    s.put32(Scene.rec_addr, 1 << 0); // point size in shaded vertex data
    s.put32(Scene.unif_addr + 0, @bitCast(@as(i32, 10 * 256))); // Xs, in 256ths of a pixel
    s.put32(Scene.unif_addr + 4, @bitCast(@as(i32, 20 * 256))); // Ys
    s.put32(Scene.unif_addr + 8, @bitCast(@as(f32, 0.5)));
    s.put32(Scene.unif_addr + 12, @bitCast(@as(f32, 0.25)));
    s.put32(Scene.unif_addr + 16, @bitCast(@as(f32, 7.0))); // the size
    s.put32(Scene.unif_addr + 20, @bitCast(@as(f32, 0.75))); // and one varying after it

    var code: [32]qpu.Inst = undefined;
    s.program(Scene.vs_addr, uniformsToVpm(6, &code));

    var buf: [32]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var unifs: [16]u32 = undefined;
    var out: [lanes]ShadedVertex = undefined;
    const rec = record.readRecord(&m, Scene.rec_addr);
    try testing.expect(rec.point_size_in_shaded_vertex_data);
    try shadeBatch(&m, rec, 1, Scene.rec_addr, .vertex, &.{0}, &buf, &vpm, &unifs, &out);
    try testing.expectEqual(@as(f32, 10.0), out[0].x());
    try testing.expectEqual(@as(?f32, 7.0), out[0].point_size);
    // One varying, and it is the word after the size rather than the size itself.
    try testing.expectEqual(@as(u8, 1), out[0].varying_count);
    try testing.expectEqual(@as(f32, 0.75), out[0].varyings[0]);

    // With the flag clear the same six words are a position and two varyings: the size is not
    // the shader's to give, and the control list's own point size stands instead.
    s.put32(Scene.rec_addr, 0);
    const plain = record.readRecord(&m, Scene.rec_addr);
    try shadeBatch(&m, plain, 1, Scene.rec_addr, .vertex, &.{0}, &buf, &vpm, &unifs, &out);
    try testing.expectEqual(@as(?f32, null), out[0].point_size);
    try testing.expectEqual(@as(u8, 2), out[0].varying_count);
    try testing.expectEqual(@as(f32, 7.0), out[0].varyings[0]);
}

test "a pixel exactly on a shared edge belongs to one of the two triangles" {
    // Two triangles of one quad, over the pixel at the middle of their shared diagonal. Without
    // a fill rule both of them claim it; the rule gives it to the one the diagonal is a left
    // edge of, and a quad drawn as a pair then has no seam that is drawn twice.
    const a = vertexAt(10, 10);
    const b = vertexAt(20, 10);
    const c = vertexAt(20, 20);
    const d = vertexAt(10, 20);

    var tile: Tile = .{ .origin_x = 0, .origin_y = 0 };
    tile.clearWord(0, 1.0, 0);
    var fs_buf: [16]qpu.Inst = undefined;
    const fs = flatShader(&fs_buf);
    const unifs = colorUniforms(0xffff_ffff);

    // The quad, as the widening of a point or a line makes it: a, b, c then a, c, d.
    try rasterizeTriangle(fs, &unifs, null, &tile, a, b, c, .{});
    const after_first = countPainted(&tile);
    try rasterizeTriangle(fs, &unifs, null, &tile, a, c, d, .{});
    const after_both = countPainted(&tile);

    // Between them they cover the square once each way: ten by ten pixels, which only comes out
    // if the diagonal belongs to exactly one of the two.
    try testing.expectEqual(@as(u32, 100), after_both);
    // And the diagonal itself is in the first triangle, not the second.
    try testing.expect(after_first > 50 and after_first < 60);
}

test "a one-pixel point at a whole coordinate paints one pixel" {
    // The size the rule shows up at. A square half a pixel out from a whole coordinate has every
    // one of its edges on a pixel corner, so without a rule all four neighbours are covered.
    var tile: Tile = .{ .origin_x = 0, .origin_y = 0 };
    tile.clearWord(0, 1.0, 0);
    var fs_buf: [16]qpu.Inst = undefined;
    const fs = flatShader(&fs_buf);
    const unifs = colorUniforms(0xffff_ffff);

    const quad = pointTriangles(vertexAt(16, 16), 1, 0).?;
    for (quad) |t| try rasterizeTriangle(fs, &unifs, null, &tile, t[0], t[1], t[2], .{});
    try testing.expectEqual(@as(u32, 1), countPainted(&tile));

    // Two pixels across is four pixels, which needs no rule at all: its edges fall between them.
    tile.clearWord(0, 1.0, 0);
    const wider = pointTriangles(vertexAt(16, 16), 2, 0).?;
    for (wider) |t| try rasterizeTriangle(fs, &unifs, null, &tile, t[0], t[1], t[2], .{});
    try testing.expectEqual(@as(u32, 4), countPainted(&tile));
}

fn countPainted(tile: *const Tile) u32 {
    var n: u32 = 0;
    for (0..tile.width * tile.height) |pi| {
        const px = tile.wordAt(pi);
        if (px != 0) n += 1;
    }
    return n;
}

test "each of the eight depth comparisons keeps the fragments it names" {
    // The chip holds eight and a frame picks one. A model that only ever tested less-than draws
    // a frame asking for greater-or-equal back to front and loses one asking for equal outright.
    const cases = [_]struct { f: cl.CompareFunc, near: bool, same: bool, far: bool }{
        .{ .f = .never, .near = false, .same = false, .far = false },
        .{ .f = .less, .near = true, .same = false, .far = false },
        .{ .f = .equal, .near = false, .same = true, .far = false },
        .{ .f = .lequal, .near = true, .same = true, .far = false },
        .{ .f = .greater, .near = false, .same = false, .far = true },
        .{ .f = .notequal, .near = true, .same = false, .far = true },
        .{ .f = .gequal, .near = false, .same = true, .far = true },
        .{ .f = .always, .near = true, .same = true, .far = true },
    };
    for (cases) |c| {
        try testing.expectEqual(c.near, depthPasses(c.f, 0.25, 0.5));
        try testing.expectEqual(c.same, depthPasses(c.f, 0.5, 0.5));
        try testing.expectEqual(c.far, depthPasses(c.f, 0.75, 0.5));
    }
}

test "a frame that does not write depth leaves it for the next triangle to test against" {
    // Testing against a depth buffer the frame is not building: the colour lands, the depth does
    // not move, so a triangle behind the first still passes the test the first one passed.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);

    const near = colorUniforms(0xff00_0000);
    const far = colorUniforms(0xff00_00ff);
    const a: ShadedVertex = .{ .pos = pack(0, 0), .z = 0.2 };
    const b: ShadedVertex = .{ .pos = pack(40, 0), .z = 0.2 };
    const c: ShadedVertex = .{ .pos = pack(0, 40), .z = 0.2 };
    var d = a;
    var e = b;
    var f_ = c;
    d.z = 0.8;
    e.z = 0.8;
    f_.z = 0.8;

    try rasterizeTriangle(fs, &near, null, &tile, a, b, c, .{ .depth_update = false });
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(4, 4));
    try testing.expectEqual(@as(f32, 1.0), tile.depth[4 * tile.width + 4]);
    // The far triangle is still in front of the cleared depth, so it draws over the near one.
    try rasterizeTriangle(fs, &far, null, &tile, d, e, f_, .{ .depth_update = false });
    try testing.expectEqual(@as(u32, 0xff00_00ff), tile.at(4, 4));

    // With the writes on, the first triangle's depth stands and the second is thrown away.
    tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &near, null, &tile, a, b, c, .{});
    // Interpolated across the triangle, so near enough 0.2 rather than exactly it.
    try testing.expectApproxEqAbs(@as(f32, 0.2), tile.depth[4 * tile.width + 4], 1e-5);
    try rasterizeTriangle(fs, &far, null, &tile, d, e, f_, .{});
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(4, 4));
}

test "which facings are drawn is two switches, not one" {
    // Both off is how a driver discards the rasteriser's output: a frame that wants nothing
    // drawn says so here rather than by sending no draws.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    const v0: ShadedVertex = .{ .pos = pack(0, 0) };
    const v1: ShadedVertex = .{ .pos = pack(40, 0) };
    const v2: ShadedVertex = .{ .pos = pack(0, 40) };

    var tile: Tile = .{};
    tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .draw_forward = false, .draw_reverse = false });
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v2, v1, .{ .draw_forward = false, .draw_reverse = false });
    try testing.expectEqual(@as(u32, 0), tile.at(4, 4));

    // Only the facing away: the triangle wound the other way is the one that lands.
    tile.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .draw_forward = false });
    try testing.expectEqual(@as(u32, 0), tile.at(4, 4));
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v2, v1, .{ .draw_forward = false });
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(4, 4));
}

test "a point is drawn whichever way the quad it was widened into winds" {
    // A point and a line have no facing: the chip takes both as forward facing. A model that
    // culled them by the winding of the quad would drop half of a frame's points, and which
    // half would depend on nothing the frame said.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};

    for ([2]bool{ true, false }) |front_cw| {
        tile.clearWord(0, 1.0, 0);
        const quad = pointTriangles(vertexAt(20, 20), 6, 0).?;
        for (quad) |t| try rasterizeTriangle(fs, &unifs, null, &tile, t[0], t[1], t[2], .{
            .draw_reverse = false,
            .front_is_clockwise = front_cw,
            .has_facing = false,
        });
        try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(20, 20));
    }

    // Taken as a triangle instead, one of the two windings is culled -- which is the thing the
    // flag turns off.
    tile.clearWord(0, 1.0, 0);
    const quad = pointTriangles(vertexAt(20, 20), 6, 0).?;
    for (quad) |t| try rasterizeTriangle(fs, &unifs, null, &tile, t[0], t[1], t[2], .{
        .draw_forward = false,
        .front_is_clockwise = true,
    });
    try testing.expectEqual(@as(u32, 0), tile.at(20, 20));
}

test "the four samples of a pixel are a rotated grid, no two sharing a row or a column" {
    // A square of four would leave a near-horizontal edge crossing two at once, and the
    // gradient along it would have two steps rather than four.
    var xs: [4]f32 = undefined;
    var ys: [4]f32 = undefined;
    for (0..4) |s| {
        const p = samplePosition(4, @intCast(s));
        xs[s] = p[0];
        ys[s] = p[1];
        // Inside the pixel, which is where a sample of it has to be.
        try testing.expect(p[0] > 0 and p[0] < 1 and p[1] > 0 and p[1] < 1);
    }
    for (0..4) |a| for (a + 1..4) |b| {
        try testing.expect(xs[a] != xs[b]);
        try testing.expect(ys[a] != ys[b]);
    };
    // A pixel with one sample has it at the centre, which is what makes the single-sampled path
    // the same arithmetic rather than a second one.
    try testing.expectEqual([2]f32{ 0.5, 0.5 }, samplePosition(1, 0));
}

test "a store resolves a pixel's samples to their mean" {
    var tile: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    tile.clearWord(0xff00_0000, 1.0, 0);
    // Three samples white and one left black: three quarters of the way to white, which is the
    // gradient a multisampled edge is made of.
    for (0..3) |s| tile.setWordAt(tile.index(5, 5, @intCast(s)), 0xffff_ffff);
    const px = tile.resolved(5, 5);
    try testing.expectEqual(@as(u32, 0xbf), px & 0xff);
    try testing.expectEqual(@as(u32, 0xbf), (px >> 8) & 0xff);
    try testing.expectEqual(@as(u32, 0xff), px >> 24);
    // The first sample on its own is the other thing a store can write, and it is not the mean.
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(5, 5));

    // A single-sampled pixel resolves to itself, with no arithmetic to get wrong.
    var plain: Tile = .{};
    plain.clearWord(0xff12_3456, 1.0, 0);
    try testing.expectEqual(@as(u32, 0xff12_3456), plain.resolved(5, 5));
}

test "a multisampled edge covers some of a pixel's samples and not others" {
    // The whole of multisampling: a pixel the edge runs through keeps some of its old samples
    // and takes some new ones, so the resolve gives a part-way colour rather than one or other.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    tile.clearWord(0xff00_0000, 1.0, 0);

    // A triangle whose right edge is vertical, falling halfway through column ten: two of that
    // column's samples are to its left and two to its right.
    const v0: ShadedVertex = .{ .pos = packXy(0, 0) };
    const v1: ShadedVertex = .{ .pos = packXy(10.5, 0) };
    const v2: ShadedVertex = .{ .pos = packXy(10.5, 30) };
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{
        .samples = ms_samples,
        .oversample = true,
    });

    // Well inside: every sample covered, so the resolve is the colour itself.
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.resolved(2, 2));
    // Along the edge: part way between the two, which is neither of them.
    const mixed = tile.resolved(10, 2);
    try testing.expect(mixed & 0xff > 0 and mixed & 0xff < 0xff);
    // Beyond it: nothing.
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.resolved(12, 2));

    // Without the oversampling the same triangle writes all four samples of every pixel its
    // centre falls in, so no pixel comes out part way: that is the difference the bit makes.
    var flat: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    flat.clearWord(0xff00_0000, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &flat, v0, v1, v2, .{
        .samples = ms_samples,
        .oversample = false,
    });
    for (0..ms_tile_size) |x| {
        const px = flat.resolved(@intCast(x), 2);
        try testing.expect(px == 0xffff_ffff or px == 0xff00_0000);
    }
}

test "the sample mask keeps a multisampled draw out of the samples it names" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    tile.clearWord(0xff00_0000, 1.0, 0);

    const v0: ShadedVertex = .{ .pos = packXy(0, 0) };
    const v1: ShadedVertex = .{ .pos = packXy(20, 0) };
    const v2: ShadedVertex = .{ .pos = packXy(0, 20) };
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{
        .samples = ms_samples,
        .oversample = true,
        .sample_mask = 0b0011,
    });
    // Two samples of four, so halfway to white even well inside the triangle.
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.wordAt(tile.index(2, 2, 0)));
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.wordAt(tile.index(2, 2, 2)));
    try testing.expect(tile.resolved(2, 2) & 0xff > 0x7d and tile.resolved(2, 2) & 0xff < 0x82);

    // A mask of nothing draws nothing, which is how a frame turns a draw off.
    tile.clearWord(0xff00_0000, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{
        .samples = ms_samples,
        .oversample = true,
        .sample_mask = 0,
    });
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.resolved(2, 2));

    // And it is ignored for a single-sampled frame, which is what GL says and what the chip
    // does -- a model that applied it anyway would lose the draw altogether.
    var plain: Tile = .{};
    plain.clearWord(0xff00_0000, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &plain, v0, v1, v2, .{ .sample_mask = 0b1110 });
    try testing.expectEqual(@as(u32, 0xffff_ffff), plain.at(2, 2));
}

test "each sample of a multisampled pixel has its own depth" {
    // A triangle passing through another at an angle hides part of a pixel and not the rest,
    // which only comes out if the depth buffer has a value a sample rather than a value a pixel.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    var tile: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    tile.clearWord(0xff00_0000, 1.0, 0);

    // A flat triangle at 0.5 over the whole corner.
    const far = colorUniforms(0xff00_00ff);
    // At 0.52 rather than 0.5, so that where the sloping triangle crosses it falls in the middle
    // of a pixel rather than exactly on the boundary between two.
    const a: ShadedVertex = .{ .pos = packXy(0, 0), .z = 0.52 };
    const b: ShadedVertex = .{ .pos = packXy(20, 0), .z = 0.52 };
    const c: ShadedVertex = .{ .pos = packXy(0, 20), .z = 0.52 };
    try rasterizeTriangle(fs, &far, null, &tile, a, b, c, .{ .samples = ms_samples, .oversample = true });
    for (0..ms_samples) |s| {
        try testing.expectApproxEqAbs(@as(f32, 0.52), tile.depth[tile.index(2, 2, @intCast(s))], 1e-5);
    }

    // A second triangle sloping from in front of it to behind it across the same pixels: at the
    // pixel where they cross, some samples are nearer and some are farther.
    const near = colorUniforms(0xffff_0000);
    var d = a;
    var e = b;
    var f_ = c;
    d.z = 0.1;
    e.z = 0.9;
    f_.z = 0.1;
    try rasterizeTriangle(fs, &near, null, &tile, d, e, f_, .{ .samples = ms_samples, .oversample = true });

    // Somewhere along the crossing, a pixel with both colours in it.
    var mixed: u32 = 0;
    for (0..20) |x| {
        var seen_near = false;
        var seen_far = false;
        for (0..ms_samples) |s| {
            const px = tile.wordAt(tile.index(@intCast(x), 1, @intCast(s)));
            if (px == 0xffff_0000) seen_near = true;
            if (px == 0xff00_00ff) seen_far = true;
        }
        if (seen_near and seen_far) mixed += 1;
    }
    try testing.expect(mixed > 0);

    // And each sample keeps the depth interpolated at its own position, not the pixel's: a
    // sloping triangle leaves four different values in one pixel. Writing the centre's depth to
    // all four would leave nothing for the next draw's per-sample test to tell apart.
    var sloped: Tile = .{ .width = ms_tile_size, .height = ms_tile_size, .samples = ms_samples };
    sloped.clearWord(0xff00_0000, 1.0, 0);
    try rasterizeTriangle(fs, &near, null, &sloped, d, e, f_, .{
        .samples = ms_samples,
        .oversample = true,
    });
    var depths: [ms_samples]f32 = undefined;
    for (0..ms_samples) |s| depths[s] = sloped.depth[sloped.index(8, 1, @intCast(s))];
    for (0..ms_samples) |p| for (p + 1..ms_samples) |q| {
        try testing.expect(depths[p] != depths[q]);
    };
}

/// A stencil configuration that lets everything through and changes nothing, for a test to vary
/// one field of.
fn stencilNoop() cl.StencilCfg {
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

test "each stencil operation does what its name says to the value it found" {
    var st = stencilNoop();
    st.ref = 0x42;
    try testing.expectEqual(@as(u8, 0), st.apply(.zero, 0x37));
    try testing.expectEqual(@as(u8, 0x37), st.apply(.keep, 0x37));
    try testing.expectEqual(@as(u8, 0x42), st.apply(.replace, 0x37));
    try testing.expectEqual(@as(u8, 0x38), st.apply(.incr, 0x37));
    try testing.expectEqual(@as(u8, 0x36), st.apply(.decr, 0x37));
    try testing.expectEqual(@as(u8, 0xc8), st.apply(.invert, 0x37));

    // Saturating and wrapping are two different pairs, and the difference is the whole reason
    // there are four: a count that saturates cannot be undone and one that wraps can.
    try testing.expectEqual(@as(u8, 0xff), st.apply(.incr, 0xff));
    try testing.expectEqual(@as(u8, 0), st.apply(.decr, 0));
    try testing.expectEqual(@as(u8, 0), st.apply(.incwrap, 0xff));
    try testing.expectEqual(@as(u8, 0xff), st.apply(.decwrap, 0));
}

test "the stencil write mask keeps an operation out of the bits it covers" {
    var st = stencilNoop();
    st.ref = 0xff;
    st.write_mask = 0x0f;
    // The operation itself replaces the whole value; the mask is what narrows it, so the low
    // nibble takes the reference and the high nibble keeps what was there.
    try testing.expectEqual(@as(u8, 0xff), st.apply(.replace, 0xa5));
    try testing.expectEqual(@as(u8, 0xaf), st.write(.replace, 0xa5));
    // A mask of nothing makes every operation a keep, which is how a frame reads the stencil
    // without changing it.
    st.write_mask = 0;
    try testing.expectEqual(@as(u8, 0xa5), st.write(.zero, 0xa5));
    try testing.expectEqual(@as(u8, 0xa5), st.write(.invert, 0xa5));
}

test "the stencil test masks both sides, so the bits it hides compare equal" {
    var st = stencilNoop();
    st.test_function = .equal;
    st.ref = 0x81;
    st.test_mask = 0x0f;
    // Only the low nibble is looked at, so a value whose high nibble differs still matches.
    try testing.expect(st.passes(0x71));
    try testing.expect(!st.passes(0x72));
    // A mask of nothing compares zero with zero, which passes whatever is in the buffer.
    st.test_mask = 0;
    try testing.expect(st.passes(0xff));

    // The comparison is the reference against the buffer, in that order: a model with the two
    // the wrong way round passes every test but equal and not-equal backwards.
    st.test_mask = 0xff;
    st.test_function = .less;
    st.ref = 1;
    try testing.expect(st.passes(2));
    try testing.expect(!st.passes(0));
}

test "a fragment the stencil test rejects is not drawn, and the buffer still changes" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};
    tile.clearWord(0xff00_0000, 1.0, 7);

    var st = stencilNoop();
    st.test_function = .never;
    st.test_fail_op = .incr;

    const v0: ShadedVertex = .{ .pos = packXy(0, 0) };
    const v1: ShadedVertex = .{ .pos = packXy(20, 0) };
    const v2: ShadedVertex = .{ .pos = packXy(0, 20) };
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .stencil_front = st });

    // Nothing drawn, but the pixels the triangle covered were counted: that a rejected fragment
    // still writes is what makes the stencil useful for counting rather than only for masking.
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(2, 2));
    try testing.expectEqual(@as(u8, 8), tile.stencil[tile.index(2, 2, 0)]);
    // And a pixel the triangle never reached was left alone.
    try testing.expectEqual(@as(u8, 7), tile.stencil[tile.index(40, 40, 0)]);
}

test "a fragment that passes the stencil and fails the depth gets the depth-fail operation" {
    // Three outcomes and three operations: a model with one operation for every failure cannot
    // tell a shadow volume's near surface from its far one.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};
    tile.clearWord(0xff00_0000, 0.5, 10);

    var st = stencilNoop();
    st.test_function = .always;
    st.test_fail_op = .zero;
    st.depth_fail_op = .decr;
    st.pass_op = .incr;

    // Behind what is already there: the stencil passes and the depth fails.
    const far = [3]ShadedVertex{
        .{ .pos = packXy(0, 0), .z = 0.9 },
        .{ .pos = packXy(20, 0), .z = 0.9 },
        .{ .pos = packXy(0, 20), .z = 0.9 },
    };
    try rasterizeTriangle(fs, &unifs, null, &tile, far[0], far[1], far[2], .{ .stencil_front = st });
    try testing.expectEqual(@as(u8, 9), tile.stencil[tile.index(2, 2, 0)]);
    try testing.expectEqual(@as(u32, 0xff00_0000), tile.at(2, 2));

    // In front of it: both pass, so the third operation runs and the pixel is drawn.
    const near = [3]ShadedVertex{
        .{ .pos = packXy(0, 0), .z = 0.1 },
        .{ .pos = packXy(20, 0), .z = 0.1 },
        .{ .pos = packXy(0, 20), .z = 0.1 },
    };
    try rasterizeTriangle(fs, &unifs, null, &tile, near[0], near[1], near[2], .{ .stencil_front = st });
    try testing.expectEqual(@as(u8, 10), tile.stencil[tile.index(2, 2, 0)]);
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(2, 2));
}

test "a fragment the shader throws away leaves the stencil as it was" {
    // The pass operation waits until the shader has had its say. A fragment that discards itself
    // writes no colour, no depth and no stencil -- a model that counted it would see a shape the
    // frame never drew.
    var buf: [64]qpu.Inst = undefined;
    const fs = discardingShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};
    tile.clearWord(0xff00_0000, 1.0, 3);

    var st = stencilNoop();
    st.pass_op = .incr;

    const v0: ShadedVertex = .{ .pos = packXy(0, 0) };
    const v1: ShadedVertex = .{ .pos = packXy(20, 0) };
    const v2: ShadedVertex = .{ .pos = packXy(0, 20) };
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .stencil_front = st });

    // Wherever the shader drew, the stencil moved; wherever it discarded, neither did.
    var drawn: u32 = 0;
    var counted: u32 = 0;
    for (0..20) |y| for (0..20) |x| {
        const i = tile.index(@intCast(x), @intCast(y), 0);
        if (tile.wordAt(i) != 0xff00_0000) drawn += 1;
        if (tile.stencil[i] != 3) counted += 1;
    };
    try testing.expect(drawn > 0);
    try testing.expectEqual(drawn, counted);
    // Some fragments really were thrown away, or this proves nothing.
    try testing.expect(drawn < 20 * 20 / 2);
}

test "the stencil a triangle uses is the one its own facing was given" {
    // A shadow volume counts its front faces up and its back faces down in one pass, which only
    // works if each triangle takes the configuration for the facing it turned out to have.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    var tile: Tile = .{};
    tile.clearWord(0xff00_0000, 1.0, 100);

    var front = stencilNoop();
    front.pass_op = .incr;
    var back = stencilNoop();
    back.pass_op = .decr;

    const a: ShadedVertex = .{ .pos = packXy(0, 0) };
    const b: ShadedVertex = .{ .pos = packXy(20, 0) };
    const c: ShadedVertex = .{ .pos = packXy(0, 20) };
    // Writing no depth, which is how a shadow volume's counting pass is drawn: were the first
    // triangle to leave its depth behind, the second would fail the depth test rather than reach
    // the pass operation at all.
    const opts: RasterOptions = .{
        .stencil_front = front,
        .stencil_back = back,
        .depth_update = false,
    };

    // The same three vertices either way round: one winding counts up, the other down.
    try rasterizeTriangle(fs, &unifs, null, &tile, a, b, c, opts);
    const after_one = tile.stencil[tile.index(2, 2, 0)];
    try rasterizeTriangle(fs, &unifs, null, &tile, a, c, b, opts);
    const after_both = tile.stencil[tile.index(2, 2, 0)];

    try testing.expect(after_one != 100);
    // Back where it started: the two facings moved it in opposite directions.
    try testing.expectEqual(@as(u8, 100), after_both);
}

test "a fragment shader is told where its own program sits, for a branch that names an address" {
    // An absolute branch's target is an address in the core's address space, so the simulator
    // turns it into an instruction by subtracting where the program was loaded. The vertex
    // stages passed that address along from the start; this stage did not, so every absolute
    // branch in a fragment shader was measured from zero and went nowhere. Nothing in the unit
    // tests noticed, the whole of this file's rasterising being driven by programs handed over
    // directly rather than read from a record at an address.
    var tile: Tile = .{};
    var unifs = [_]u32{};
    const at: u32 = 0x4000;
    var code: [8]qpu.Inst = undefined;
    // A branch to instruction four of a program loaded at `at`, which is this program's own
    // last instruction: the two before it are skipped.
    code[0] = qpu.encodeBranch(.{ .cond = .always, .bdi = 0, .offset = at + 4 * 8 }).?;
    code[1] = qpu.nop();
    code[2] = qpu.nop();
    code[3] = qpu.nop();
    code[4] = qpu.nop();
    try rasterizeTriangle(code[0..5], &unifs, null, &tile, .{ .pos = pack(0, 0) }, .{ .pos = pack(8, 0) }, .{ .pos = pack(0, 8) }, .{ .code_addr = at });

    // Told the wrong place, the same branch is out of the program altogether, which the
    // simulator refuses rather than running whatever happens to be there.
    var other: Tile = .{};
    try testing.expectError(
        error.BadInstruction,
        rasterizeTriangle(code[0..5], &unifs, null, &other, .{ .pos = pack(0, 0) }, .{ .pos = pack(8, 0) }, .{ .pos = pack(0, 8) }, .{ .code_addr = at + 0x1000 }),
    );
}

test "a clip window keeps a draw inside its rectangle" {
    // The window is a scissor: the triangle still covers what it covers, and the window decides
    // which of that reaches the buffer. Before this was modelled the packet was read and then
    // ignored, so a driver's scissor did nothing and the frame it got back was simply wrong.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    const v0: ShadedVertex = .{ .pos = pack(0, 0) };
    const v1: ShadedVertex = .{ .pos = pack(40, 0) };
    const v2: ShadedVertex = .{ .pos = pack(0, 40) };

    // A window over the top-left corner of what the triangle covers.
    var clipped: Tile = .{};
    clipped.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &clipped, v0, v1, v2, .{
        .clip = .{ .x = 0, .y = 0, .width = 10, .height = 10 },
    });
    try testing.expectEqual(@as(u32, 0xffff_ffff), clipped.at(4, 4));
    // Both of these the triangle covers and the window does not.
    try testing.expectEqual(@as(u32, 0), clipped.at(20, 5));
    try testing.expectEqual(@as(u32, 0), clipped.at(5, 20));

    // A window naming the whole tile draws what no window at all draws, so that a window being
    // obeyed is not confused with a window throwing the draw away.
    var whole: Tile = .{};
    whole.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &whole, v0, v1, v2, .{
        .clip = .{ .x = 0, .y = 0, .width = tile_size, .height = tile_size },
    });
    var none: Tile = .{};
    none.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &none, v0, v1, v2, .{});
    for (0..none.color.len) |i| try testing.expectEqual(none.wordAt(i), whole.wordAt(i));
}

test "a clip window is measured in the frame, not in the tile" {
    // A tile away from the origin holds pixels whose numbers in the frame are its own plus the
    // tile's. A window compared against the wrong pair clips the wrong part of the picture, and
    // the mistake is invisible in the first tile, where the two agree.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);
    const v0: ShadedVertex = .{ .pos = pack(70, 70) };
    const v1: ShadedVertex = .{ .pos = pack(100, 70) };
    const v2: ShadedVertex = .{ .pos = pack(70, 100) };

    // The window covers the whole of the tile at 64,64, so a draw there is untouched by it.
    var inside: Tile = .{ .origin_x = 64, .origin_y = 64 };
    inside.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &inside, v0, v1, v2, .{
        .clip = .{ .x = 64, .y = 64, .width = 64, .height = 64 },
    });
    try testing.expectEqual(@as(u32, 0xffff_ffff), inside.at(10, 10));

    // The same window written as if the tile began at the frame's origin excludes all of it.
    var outside: Tile = .{ .origin_x = 64, .origin_y = 64 };
    outside.clearWord(0, 1.0, 0);
    try rasterizeTriangle(fs, &unifs, null, &outside, v0, v1, v2, .{
        .clip = .{ .x = 0, .y = 0, .width = 64, .height = 64 },
    });
    try testing.expectEqual(@as(u32, 0), outside.at(10, 10));
}

test "a clip window holds the pixels its edges name and no others" {
    const window: ClipWindow = .{ .x = 10, .y = 20, .width = 4, .height = 2 };
    try testing.expect(window.holds(10, 20));
    try testing.expect(window.holds(13, 21));
    try testing.expect(!window.holds(14, 21));
    try testing.expect(!window.holds(13, 22));
    try testing.expect(!window.holds(9, 20));
    try testing.expect(!window.holds(10, 19));
    // A window of nothing holds nothing, which is a frame that draws nothing rather than one
    // that draws everywhere.
    const empty: ClipWindow = .{};
    try testing.expect(!empty.holds(0, 0));
}

test "a lane standing in for a pixel off the tile does not count that pixel twice" {
    // A tile whose width or height is odd has a quad hanging off its edge, and the lane for the
    // pixel that is not there is filled from the quad's own origin so the quad keeps its shape.
    // That lane must be a helper and nothing more: testing it again would apply the origin
    // pixel's stencil operation a second time, so a pixel counted once would be counted twice --
    // which for a shadow volume is the difference between lit and shadowed.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = colorUniforms(0xffff_ffff);

    // Five by five: the quads at x=4 and y=4 each hang halfway off.
    var tile: Tile = .{ .width = 5, .height = 5 };
    tile.clearWord(0xff00_0000, 1.0, 0);

    var st = stencilNoop();
    st.pass_op = .incr;

    // A triangle covering the whole tile, so every pixel passes and is counted exactly once.
    const v0: ShadedVertex = .{ .pos = packXy(0, 0) };
    const v1: ShadedVertex = .{ .pos = packXy(16, 0) };
    const v2: ShadedVertex = .{ .pos = packXy(0, 16) };
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .stencil_front = st });

    // The pixel at the origin of the hanging quads is the one a second test would reach.
    try testing.expectEqual(@as(u8, 1), tile.stencil[tile.index(4, 0, 0)]);
    try testing.expectEqual(@as(u8, 1), tile.stencil[tile.index(0, 4, 0)]);
    try testing.expectEqual(@as(u8, 1), tile.stencil[tile.index(4, 4, 0)]);
    // And an ordinary pixel well inside the tile, for comparison.
    try testing.expectEqual(@as(u8, 1), tile.stencil[tile.index(1, 1, 0)]);
}
