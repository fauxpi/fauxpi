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
const record = @import("v3d42_shader.zig");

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
    /// The screen position, packed as two 12.4 fixed-point numbers in one word -- X in the low
    /// half and Y in the high half. A shader packs them itself, so this is the shader's own
    /// arithmetic read back rather than anything computed here.
    xy: u32 = 0,
    /// The depth, as the shader wrote it.
    z: f32 = 0,
    /// One over the clip-space W, which is what makes a varying's interpolation perspective
    /// correct: the rasteriser multiplies by it rather than dividing.
    recip_w: f32 = 1,
    /// What a vertex shader wrote after the position, which the fragment shader reads back as
    /// its varyings. Empty after a coordinate shader, which computes none.
    varyings: [max_varyings]f32 = @splat(0),
    varying_count: u8 = 0,

    /// The screen X in pixels, which is what the rasteriser wants: the shader wrote sixteenths.
    pub fn x(self: ShadedVertex) f32 {
        return @as(f32, @floatFromInt(@as(i16, @bitCast(@as(u16, @truncate(self.xy)))))) / 16.0;
    }

    pub fn y(self: ShadedVertex) f32 {
        return @as(f32, @floatFromInt(@as(i16, @bitCast(@as(u16, @truncate(self.xy >> 16)))))) / 16.0;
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
pub fn fixedOutputWords(stage: Stage) usize {
    return switch (stage) {
        // Xc, Yc, Zc, Wc, then Xs|Ys, Zs, 1/Wc
        .coordinate => 7,
        // Xs|Ys, Zs, 1/Wc
        .vertex => 3,
    };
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
    ram: []const u8,
    shader_record_phys: u32,
    attribute_count: u5,
    stage: Stage,
    first_vertex: u32,
    count: usize,
    out: []sim.Vec,
) usize {
    var words: usize = 0;
    for (0..attribute_count) |i| {
        const a = record.readAttribute(ram, shader_record_phys, @intCast(i));
        const reads = switch (stage) {
            .coordinate => a.values_read_by_coordinate_shader,
            .vertex => a.values_read_by_vertex_shader,
        };
        for (0..reads) |c| {
            if (words >= out.len) return words;
            var v: sim.Vec = @splat(0);
            for (0..@min(count, lanes)) |lane| {
                v[lane] = record.attributeComponent(ram, a, first_vertex + @as(u32, @intCast(lane)), @intCast(c));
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
    ram: []const u8,
    rec: record.ShaderRecord,
    attribute_count: u5,
    shader_record_phys: u32,
    stage: Stage,
    first_vertex: u32,
    count: usize,
    program_buf: []qpu.Inst,
    vpm_buf: []sim.Vec,
    out: []ShadedVertex,
) Error!void {
    const addr = switch (stage) {
        .coordinate => rec.coordinate,
        .vertex => rec.vertex,
    };
    const program = record.readProgram(ram, addr.code, program_buf) orelse return error.ShaderTooLong;

    const vpm_words = loadVpm(ram, shader_record_phys, attribute_count, stage, first_vertex, count, vpm_buf);

    var env: sim.Env = .{
        .uniforms = uniformsAt(ram, addr.uniforms),
        .vpm_in = vpm_buf[0..vpm_words],
        .code_addr = addr.code,
    };
    const result = try sim.run(program, &env);

    const fixed = fixedOutputWords(stage);
    if (result.vpm_out_len < fixed) return error.ShaderWroteTooLittle;
    const pos = screenPositionOffset(stage);
    const varyings = result.vpm_out_len - fixed;

    for (out[0..@min(count, lanes)], 0..) |*v, lane| {
        v.* = .{
            .xy = result.vpm_out[pos][lane],
            .z = @bitCast(result.vpm_out[pos + 1][lane]),
            .recip_w = @bitCast(result.vpm_out[pos + 2][lane]),
            .varying_count = @intCast(@min(varyings, max_varyings)),
        };
        for (0..v.varying_count) |k| {
            v.varyings[k] = @bitCast(result.vpm_out[fixed + k][lane]);
        }
    }
}

fn uniformsAt(ram: []const u8, phys: u32) []align(1) const u32 {
    if (phys >= ram.len) return &.{};
    const aligned = (ram.len - phys) / 4 * 4;
    return std.mem.bytesAsSlice(u32, ram[phys..][0..aligned]);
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

fn clampTile(coord: f32, tile_size: u32, tiles: u32) u32 {
    if (coord < 0) return 0;
    const t = @as(u32, @intFromFloat(coord)) / tile_size;
    return @min(t, tiles -| 1);
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Builds a shader record and a program in a scratch RAM, the way a driver would.
const Scene = struct {
    ram: [4096]u8 = @splat(0),

    const rec_phys: u32 = 0x100;
    const cs_phys: u32 = 0x400;
    const vs_phys: u32 = 0x600;
    const attr_phys: u32 = 0x800;
    const unif_phys: u32 = 0xa00;

    fn put32(self: *Scene, phys: u32, v: u32) void {
        std.mem.writeInt(u32, self.ram[phys..][0..4], v, .little);
    }

    fn program(self: *Scene, phys: u32, code: []const qpu.Inst) void {
        for (code, 0..) |inst, i| std.mem.writeInt(u64, self.ram[phys + i * 8 ..][0..8], inst, .little);
        const tail = [_]qpu.Inst{ qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?, qpu.nop(), qpu.nop() };
        for (tail, 0..) |inst, i| {
            std.mem.writeInt(u64, self.ram[phys + (code.len + i) * 8 ..][0..8], inst, .little);
        }
    }

    /// A record with both geometry shaders and one attribute of `components` floats, of which
    /// the coordinate shader reads `cs_reads` and the vertex shader reads `vs_reads`.
    fn record1(self: *Scene, components: u2, cs_reads: u4, vs_reads: u4) void {
        self.put32(rec_phys + 20, vs_phys);
        self.put32(rec_phys + 24, unif_phys);
        self.put32(rec_phys + 28, cs_phys);
        self.put32(rec_phys + 32, unif_phys);
        self.put32(rec_phys + record.record_size + 0, attr_phys);
        self.put32(rec_phys + record.record_size + 4, @as(u32, components) |
            (@as(u32, @backingInt(record.AttributeType.float)) << 2) |
            (@as(u32, cs_reads) << 8) | (@as(u32, vs_reads) << 12));
        self.put32(rec_phys + record.record_size + 8, (@as(u32, components) + 1) * 4);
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
    s.record1(3, 2, 4); // four components; the coordinate shader reads two, the vertex shader four
    for (0..lanes) |lane| {
        for (0..4) |c| {
            s.put32(Scene.attr_phys + @as(u32, @intCast(lane)) * 16 + @as(u32, @intCast(c)) * 4, @bitCast(@as(f32, @floatFromInt(lane * 10 + c))));
        }
    }

    var vpm: [32]sim.Vec = undefined;
    const cs_words = loadVpm(&s.ram, Scene.rec_phys, 1, .coordinate, 0, lanes, &vpm);
    try testing.expectEqual(@as(usize, 2), cs_words);
    try testing.expectEqual(@as(f32, 0.0), @as(f32, @bitCast(vpm[0][0])));
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(vpm[1][0])));
    try testing.expectEqual(@as(f32, 10.0), @as(f32, @bitCast(vpm[0][1])));

    const vs_words = loadVpm(&s.ram, Scene.rec_phys, 1, .vertex, 0, lanes, &vpm);
    try testing.expectEqual(@as(usize, 4), vs_words);
    try testing.expectEqual(@as(f32, 3.0), @as(f32, @bitCast(vpm[3][0])));

    // And a draw that starts part way along the array reads from there
    _ = loadVpm(&s.ram, Scene.rec_phys, 1, .vertex, 2, 4, &vpm);
    try testing.expectEqual(@as(f32, 20.0), @as(f32, @bitCast(vpm[0][0])));
}

test "a coordinate shader writes four more words than a vertex shader" {
    // The clipper needs the clip-space position as well, so a coordinate shader writes Xc, Yc,
    // Zc and Wc before the screen position -- and the screen position is therefore at word four
    // of its output and word zero of a vertex shader's. Reading it from the wrong word gives
    // every vertex a position taken from the middle of the one before it.
    try testing.expectEqual(@as(usize, 7), fixedOutputWords(.coordinate));
    try testing.expectEqual(@as(usize, 3), fixedOutputWords(.vertex));

    var s: Scene = .{};
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_phys, passThrough(3, &code));
    s.program(Scene.cs_phys, passThrough(7, &code));
    // Seven words of VPM for the coordinate shader to pass through, the last three of which are
    // the screen position it is read for
    for (0..7) |w| {
        s.put32(Scene.attr_phys + @as(u32, @intCast(w)) * 4, 0);
    }

    var vpm: [32]sim.Vec = @splat(@as(sim.Vec, @splat(0)));
    vpm[4] = @splat(0x0020_0010); // X = 1.0 px, Y = 2.0 px in sixteenths
    vpm[5] = @splat(@bitCast(@as(f32, 0.5)));
    vpm[6] = @splat(@bitCast(@as(f32, 0.25)));

    // Run the coordinate shader on that VPM directly, so the position really is read from word
    // four and not from word zero
    const rec = record.readRecord(&s.ram, Scene.rec_phys);
    var buf: [16]qpu.Inst = undefined;
    const program = record.readProgram(&s.ram, rec.coordinate.code, &buf).?;
    var env: sim.Env = .{ .vpm_in = vpm[0..7] };
    const result = try sim.run(program, &env);
    try testing.expectEqual(@as(usize, 7), result.vpm_out_len);
    try testing.expectEqual(@as(u32, 0x0020_0010), result.vpm_out[4][0]);
}

test "a shaded vertex's position is read from where its stage writes it" {
    // The same batch, read as each stage: a coordinate shader's screen position is at word four
    // of its output and a vertex shader's at word zero. Read from the wrong word and every
    // vertex takes its position from the middle of the words before it -- a triangle somewhere
    // else entirely, drawn without complaint.
    var s: Scene = .{};
    s.record1(0, 1, 1);
    s.put32(Scene.unif_phys + 0, 0x0140_00a0); // X = 10, Y = 20 in sixteenths
    s.put32(Scene.unif_phys + 4, @bitCast(@as(f32, 0.5)));
    s.put32(Scene.unif_phys + 8, @bitCast(@as(f32, 0.25)));

    // Four words of filler, then the three the stage is read for
    var code: [32]qpu.Inst = undefined;
    var n: usize = 0;
    for (0..4) |_| {
        code[n] = qpu.encode(.{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .b },
            .raddr_b = 0,
            .sig = .{ .small_imm_b = true },
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
        }).?;
        n += 1;
    }
    for (0..3) |_| {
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
    s.program(Scene.cs_phys, code[0..n]);

    const rec = record.readRecord(&s.ram, Scene.rec_phys);
    var buf: [32]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try shadeBatch(&s.ram, rec, 1, Scene.rec_phys, .coordinate, 0, 3, &buf, &vpm, &out);
    try testing.expectEqual(@as(f32, 10.0), out[0].x());
    try testing.expectEqual(@as(f32, 20.0), out[0].y());
    try testing.expectEqual(@as(f32, 0.5), out[0].z);
    try testing.expectEqual(@as(f32, 0.25), out[0].recip_w);
    // Seven words written and seven fixed, so a coordinate shader leaves no varyings
    try testing.expectEqual(@as(u8, 0), out[0].varying_count);
}

test "a shaded vertex's position is in sixteenths of a pixel" {
    // A shader packs X and Y itself, as 12.4 fixed point in one word, so what comes back is the
    // shader's own arithmetic. Reading it as whole pixels puts every triangle sixteen times too
    // far from the origin.
    const v: ShadedVertex = .{ .xy = 0x0140_00a0 }; // X = 160/16, Y = 320/16
    try testing.expectEqual(@as(f32, 10.0), v.x());
    try testing.expectEqual(@as(f32, 20.0), v.y());

    // And a negative coordinate, which a triangle that runs off the left of the screen has
    const off: ShadedVertex = .{ .xy = @bitCast(@as(u32, 0x0000_fff0)) }; // X = -1.0
    try testing.expectEqual(@as(f32, -1.0), off.x());
}

test "a shader that writes too little is not read as a vertex" {
    // A record that points at the wrong program is the failure this catches: a fragment shader
    // read as a vertex shader writes to the tile buffer and nothing to the VPM, and a model that
    // read a position out of an empty VPM would rasterise a triangle at the origin.
    var s: Scene = .{};
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_phys, passThrough(1, &code)); // one word, where three are needed

    const rec = record.readRecord(&s.ram, Scene.rec_phys);
    var buf: [16]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try testing.expectError(error.ShaderWroteTooLittle, shadeBatch(&s.ram, rec, 1, Scene.rec_phys, .vertex, 0, 3, &buf, &vpm, &out));
}

test "a triangle goes in the list of every tile its box reaches" {
    // The binner's whole job. A triangle listed in too few tiles is drawn with pieces missing,
    // and the pieces are whole tiles, so the failure looks like a grid.
    const v0: ShadedVertex = .{ .xy = pack(10, 10) };
    const v1: ShadedVertex = .{ .xy = pack(200, 20) };
    const v2: ShadedVertex = .{ .xy = pack(100, 150) };
    const span = tileSpan(v0, v1, v2, 64, 64, 30, 17);
    try testing.expectEqual(@as(u32, 0), span.x0);
    try testing.expectEqual(@as(u32, 0), span.y0);
    try testing.expectEqual(@as(u32, 3), span.x1); // 200 / 64
    try testing.expectEqual(@as(u32, 2), span.y1); // 150 / 64

    // A triangle off the top left is clamped to the frame rather than wrapping round it
    const off = tileSpan(
        .{ .xy = pack(-100, -100) },
        .{ .xy = pack(-50, -50) },
        .{ .xy = pack(10, 10) },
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
        .{ .xy = pack(2000, 2000) },
        .{ .xy = pack(2000, 2000) },
        .{ .xy = pack(2000, 2000) },
        64,
        64,
        30,
        17,
    );
    try testing.expectEqual(@as(u32, 29), far.x1);
    try testing.expectEqual(@as(u32, 16), far.y1);
}

fn pack(x: i32, y: i32) u32 {
    const xf: u16 = @bitCast(@as(i16, @intCast(x * 16)));
    const yf: u16 = @bitCast(@as(i16, @intCast(y * 16)));
    return @as(u32, xf) | (@as(u32, yf) << 16);
}

test "which side of an edge is inside depends on the winding" {
    // Y grows downwards on a screen, so a triangle wound anticlockwise in the usual sense is
    // clockwise there. A rasteriser that took the sign for granted would draw every
    // front-facing triangle as a back-facing one and cull exactly the wrong half of a scene.
    const v0: ShadedVertex = .{ .xy = pack(0, 0) };
    const v1: ShadedVertex = .{ .xy = pack(10, 0) };
    const v2: ShadedVertex = .{ .xy = pack(0, 10) };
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
