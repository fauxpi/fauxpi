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
    m: *mmu.Mmu,
    shader_record_addr: u32,
    attribute_count: u5,
    stage: Stage,
    first_vertex: u32,
    count: usize,
    out: []sim.Vec,
) usize {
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
                v[lane] = record.attributeComponent(m, a, first_vertex + @as(u32, @intCast(lane)), @intCast(c));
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
    first_vertex: u32,
    count: usize,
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

    const vpm_words = loadVpm(m, shader_record_addr, attribute_count, stage, first_vertex, count, vpm_buf);

    var env: sim.Env = .{
        .uniforms = readUniforms(m, addr.uniforms, uniform_buf),
        .vpm_in = vpm_buf[0..vpm_words],
        .code_addr = addr.code,
        // A vertex shader may sample as readily as a fragment one, and reads through the same
        // page table the rest of the job does.
        .memory = m,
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
    const cs_words = loadVpm(&m, Scene.rec_addr, 1, .coordinate, 0, lanes, &vpm);
    try testing.expectEqual(@as(usize, 2), cs_words);
    try testing.expectEqual(@as(f32, 0.0), @as(f32, @bitCast(vpm[0][0])));
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(vpm[1][0])));
    try testing.expectEqual(@as(f32, 10.0), @as(f32, @bitCast(vpm[0][1])));

    const vs_words = loadVpm(&m, Scene.rec_addr, 1, .vertex, 0, lanes, &vpm);
    try testing.expectEqual(@as(usize, 4), vs_words);
    try testing.expectEqual(@as(f32, 3.0), @as(f32, @bitCast(vpm[3][0])));

    // And a draw that starts part way along the array reads from there
    _ = loadVpm(&m, Scene.rec_addr, 1, .vertex, 2, 4, &vpm);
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
    var m = s.mem();
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_addr, passThrough(3, &code));
    s.program(Scene.cs_addr, passThrough(7, &code));
    // Seven words of VPM for the coordinate shader to pass through, the last three of which are
    // the screen position it is read for
    for (0..7) |w| {
        s.put32(Scene.attr_addr + @as(u32, @intCast(w)) * 4, 0);
    }

    var vpm: [32]sim.Vec = @splat(@as(sim.Vec, @splat(0)));
    vpm[4] = @splat(0x0020_0010); // X = 1.0 px, Y = 2.0 px in sixteenths
    vpm[5] = @splat(@bitCast(@as(f32, 0.5)));
    vpm[6] = @splat(@bitCast(@as(f32, 0.25)));

    // Run the coordinate shader on that VPM directly, so the position really is read from word
    // four and not from word zero
    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [16]qpu.Inst = undefined;
    const program = record.readProgram(&m, rec.coordinate.code, &buf).?;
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
    var m = s.mem();
    s.record1(0, 1, 1);
    s.put32(Scene.unif_addr + 0, 0x0140_00a0); // X = 10, Y = 20 in sixteenths
    s.put32(Scene.unif_addr + 4, @bitCast(@as(f32, 0.5)));
    s.put32(Scene.unif_addr + 8, @bitCast(@as(f32, 0.25)));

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
    s.program(Scene.cs_addr, code[0..n]);

    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [32]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var unifs: [16]u32 = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try shadeBatch(&m, rec, 1, Scene.rec_addr, .coordinate, 0, 3, &buf, &vpm, &unifs, &out);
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
    var m = s.mem();
    s.record1(1, 2, 2);
    var code: [16]qpu.Inst = undefined;
    s.program(Scene.vs_addr, passThrough(1, &code)); // one word, where three are needed

    const rec = record.readRecord(&m, Scene.rec_addr);
    var buf: [16]qpu.Inst = undefined;
    var vpm: [32]sim.Vec = undefined;
    var unifs: [16]u32 = undefined;
    var out: [lanes]ShadedVertex = undefined;
    try testing.expectError(error.ShaderWroteTooLittle, shadeBatch(&m, rec, 1, Scene.rec_addr, .vertex, 0, 3, &buf, &vpm, &unifs, &out));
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

// --- Rasterising -----------------------------------------------------------------------------

/// A tile's buffers. The chip draws a frame a tile at a time into memory of its own and writes
/// the result out when the tile is done, which is the whole reason a frame is binned first: a
/// 64-by-64 tile of colour and depth fits in the chip, and a 1920-by-1080 frame does not.
pub const Tile = struct {
    /// Where the tile sits in the frame, in pixels.
    origin_x: u32 = 0,
    origin_y: u32 = 0,
    width: u32 = tile_size,
    height: u32 = tile_size,
    color: [tile_size * tile_size]u32 = @splat(0),
    depth: [tile_size * tile_size]f32 = @splat(1.0),

    pub fn clear(self: *Tile, color: u32, depth: f32) void {
        @memset(&self.color, color);
        @memset(&self.depth, depth);
    }

    pub fn at(self: *const Tile, x: u32, y: u32) u32 {
        return self.color[y * self.width + x];
    }
};

/// How wide and tall a tile is. The chip supports smaller ones for multisampled frames, but a
/// single-sampled frame on a BCM2711 uses this.
pub const tile_size = 64;

/// What a triangle needs besides its vertices to be drawn.
pub const RasterOptions = struct {
    /// Whether a fragment behind what is already there is thrown away. A frame that draws back
    /// to front turns this off and relies on the order instead.
    depth_test: bool = true,
    /// Which winding counts as the front, and whether the other is thrown away.
    cull_backfaces: bool = false,
    front_is_clockwise: bool = true,
};

/// Draws one triangle into a tile, running the fragment shader over the pixels it covers.
///
/// The fragment shader runs sixteen pixels at a time, a lane apiece, as the hardware does -- not
/// a pixel at a time. Each lane gets its own interpolated varyings and its own W, and the shader
/// writes a colour per lane to the tile buffer, which is read back here and put where the lanes
/// came from. A model that ran the shader a pixel at a time would agree on every pixel of a
/// simple shader and disagree on anything that looks across lanes.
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
    if (opts.cull_backfaces and cw != opts.front_is_clockwise) return;

    // Which way the edge functions point follows the winding, so the test is against the
    // triangle's own sign rather than against a fixed one.
    const sign: f32 = if (cw) -1.0 else 1.0;
    const area = edge(v0.x(), v0.y(), v1.x(), v1.y(), v2.x(), v2.y()) * sign;
    if (area == 0) return; // a degenerate triangle covers nothing, however it is wound

    const x0: u32 = clampToTile(@min(v0.x(), @min(v1.x(), v2.x())) - @as(f32, @floatFromInt(tile.origin_x)), tile.width);
    const x1: u32 = clampToTile(@max(v0.x(), @max(v1.x(), v2.x())) - @as(f32, @floatFromInt(tile.origin_x)), tile.width);
    const y0: u32 = clampToTile(@min(v0.y(), @min(v1.y(), v2.y())) - @as(f32, @floatFromInt(tile.origin_y)), tile.height);
    const y1: u32 = clampToTile(@max(v0.y(), @max(v1.y(), v2.y())) - @as(f32, @floatFromInt(tile.origin_y)), tile.height);

    var batch: Batch = .{ .tile = tile, .v = .{ v0, v1, v2 }, .sign = sign, .area = area, .opts = opts, .memory = memory };
    var y = y0;
    while (y <= y1) : (y += 1) {
        var x = x0;
        while (x <= x1) : (x += 1) {
            if (batch.cover(x, y)) {
                if (batch.count == lanes) try batch.flush(fs_program, fs_uniforms);
            }
        }
    }
    try batch.flush(fs_program, fs_uniforms);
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

    memory: ?*mmu.Mmu = null,

    count: usize = 0,
    px: [lanes]u32 = @splat(0),
    py: [lanes]u32 = @splat(0),
    z: [lanes]f32 = @splat(0),
    w: [lanes]f32 = @splat(1),
    vary: [max_varyings]sim.Vec = @splat(@as(sim.Vec, @splat(0))),
    vary_const: [max_varyings]sim.Vec = @splat(@as(sim.Vec, @splat(0))),
    frag_w: sim.Vec = @splat(0),
    frag_z: sim.Vec = @splat(0),

    /// Adds a pixel to the batch if the triangle covers it and it passes the depth test.
    /// Returns whether it was added.
    fn cover(self: *Batch, x: u32, y: u32) bool {
        const cx = @as(f32, @floatFromInt(self.tile.origin_x + x)) + 0.5;
        const cy = @as(f32, @floatFromInt(self.tile.origin_y + y)) + 0.5;
        const e0 = edge(self.v[1].x(), self.v[1].y(), self.v[2].x(), self.v[2].y(), cx, cy) * self.sign;
        const e1 = edge(self.v[2].x(), self.v[2].y(), self.v[0].x(), self.v[0].y(), cx, cy) * self.sign;
        const e2 = edge(self.v[0].x(), self.v[0].y(), self.v[1].x(), self.v[1].y(), cx, cy) * self.sign;
        if (e0 < 0 or e1 < 0 or e2 < 0) return false;

        // The three edge functions, divided by the triangle's area, are the barycentric weights:
        // the chip computes them this way too, which is why an edge function is what it has.
        const b0 = e0 / self.area;
        const b1 = e1 / self.area;
        const b2 = e2 / self.area;

        const z = b0 * self.v[0].z + b1 * self.v[1].z + b2 * self.v[2].z;
        const i = y * self.tile.width + x;
        if (self.opts.depth_test and z >= self.tile.depth[i]) return false;

        // Perspective-correct interpolation: the weights interpolate 1/W linearly, and the W a
        // shader is given is one over that. Interpolating W itself would be wrong by exactly
        // the amount that makes a texture on a sloping surface look like a cheap one.
        const recip_w = b0 * self.v[0].recip_w + b1 * self.v[1].recip_w + b2 * self.v[2].recip_w;
        const w: f32 = if (recip_w == 0) 0 else 1.0 / recip_w;

        const lane = self.count;
        self.px[lane] = x;
        self.py[lane] = y;
        self.z[lane] = z;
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
        return true;
    }

    /// Runs the fragment shader over the pixels gathered so far and writes what it drew.
    fn flush(self: *Batch, program: []const qpu.Inst, uniforms: []align(1) const u32) sim.Error!void {
        if (self.count == 0) return;
        const n = @min(self.v[0].varying_count, max_varyings);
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
            .ms_mask = laneMask(self.count),
            .memory = self.memory,
        };
        const result = try sim.run(program, &env);
        if (result.tlb_color) |color| {
            for (0..self.count) |lane| {
                const i = self.py[lane] * self.tile.width + self.px[lane];
                self.tile.color[i] = color[lane];
                self.tile.depth[i] = self.z[lane];
            }
        }
        self.count = 0;
    }
};

fn laneMask(count: usize) sim.Vec {
    var m: sim.Vec = @splat(0);
    for (0..@min(count, lanes)) |i| m[i] = 0xf;
    return m;
}

/// A fragment shader that paints every pixel the colour in its first uniform, which is the
/// smallest shader that draws anything.
fn flatShader(buf: []qpu.Inst) []const qpu.Inst {
    buf[0] = qpu.encode(.{ .sig = .{ .ldunifrf = true }, .sig_addr = 10, .sig_magic = false, .op_mul = .nop }).?;
    buf[1] = qpu.encode(.{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .a },
        .raddr_a = 10,
        .mul_waddr = qpu.W.tlb,
        .mul_magic = true,
    }).?;
    return buf[0..2];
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
        .add_waddr = qpu.W.tlb,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
    return buf[0..3];
}

test "a triangle fills the pixels it covers and no others" {
    // The whole point of the thing: a fragment shader runs over the pixels inside a triangle and
    // the tile buffer holds what it wrote. A pixel outside keeps what the clear put there.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = [_]u32{0xff00_ff00};

    var tile: Tile = .{};
    tile.clear(0xff00_0000, 1.0);

    // A right triangle over the tile's top left corner
    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .xy = pack(0, 0) }, .{ .xy = pack(20, 0) }, .{ .xy = pack(0, 20) }, .{});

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
    const unifs = [_]u32{0xffff_ffff};
    var tile: Tile = .{};
    tile.clear(0, 1.0);

    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .xy = pack(0, 0) }, .{ .xy = pack(63, 0) }, .{ .xy = pack(0, 63) }, .{});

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
    small.clear(0, 1.0);
    try rasterizeTriangle(fs, &unifs, null, &small, .{ .xy = pack(10, 10) }, .{ .xy = pack(14, 10) }, .{ .xy = pack(10, 14) }, .{});
    try testing.expect(small.at(11, 11) != 0);
}

test "a varying is interpolated against W, not across the screen" {
    // With the three vertices at different depths, interpolating a varying linearly in screen
    // space and interpolating it perspective-correctly give different answers -- and the second
    // is the one the hardware gives, because the shader multiplies by W.
    var buf: [8]qpu.Inst = undefined;
    const fs = varyingShader(&buf);

    var v0: ShadedVertex = .{ .xy = pack(0, 0), .recip_w = 1.0, .varying_count = 1 };
    var v1: ShadedVertex = .{ .xy = pack(32, 0), .recip_w = 1.0, .varying_count = 1 };
    var v2: ShadedVertex = .{ .xy = pack(0, 32), .recip_w = 1.0, .varying_count = 1 };
    // Not zero at the first vertex: the constant term `ldvary` leaves in r5 is the varying's
    // value there, and a value of zero would hide its loss entirely.
    v0.varyings[0] = 0.25;
    v1.varyings[0] = 1.0;
    v2.varyings[0] = 1.0;

    // All at the same depth: the varying is a plain average of the weights
    var flat_tile: Tile = .{};
    flat_tile.clear(0, 1.0);
    try rasterizeTriangle(fs, &.{}, null, &flat_tile, v0, v1, v2, .{});
    const flat: f32 = @bitCast(flat_tile.at(8, 8));

    // Now put the far corners four times as far away. Perspective-correct interpolation leans
    // the value towards the near vertex, where linear interpolation would not move at all.
    v1.recip_w = 0.25;
    v2.recip_w = 0.25;
    var deep_tile: Tile = .{};
    deep_tile.clear(0, 1.0);
    try rasterizeTriangle(fs, &.{}, null, &deep_tile, v0, v1, v2, .{});
    const deep: f32 = @bitCast(deep_tile.at(8, 8));

    try testing.expect(flat > 0.25 and flat < 1.0);
    try testing.expect(deep > 0.25 and deep < 1.0);
    // The depth changed the answer, which is the whole claim
    try testing.expect(@abs(flat - deep) > 0.05);
    // And towards 0.25, the near vertex's value
    try testing.expect(deep < flat);

    // At the first vertex itself the varying is exactly its value there, whatever the depths:
    // that is the constant term the shader adds, so it cannot drift
    try testing.expectApproxEqAbs(@as(f32, 0.25), @as(f32, @bitCast(deep_tile.at(0, 0))), 0.05);
    try testing.expectApproxEqAbs(@as(f32, 0.25), @as(f32, @bitCast(flat_tile.at(0, 0))), 0.05);
}

test "a fragment behind what is already drawn is thrown away" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    var tile: Tile = .{};
    tile.clear(0, 1.0);

    const near = [_]u32{0xff00_0000};
    const far = [_]u32{0xff00_00ff};
    const a: ShadedVertex = .{ .xy = pack(0, 0), .z = 0.2 };
    const b: ShadedVertex = .{ .xy = pack(40, 0), .z = 0.2 };
    const c: ShadedVertex = .{ .xy = pack(0, 40), .z = 0.2 };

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
    try rasterizeTriangle(fs, &far, null, &tile, d, e, f_, .{ .depth_test = false });
    try testing.expectEqual(@as(u32, 0xff00_00ff), tile.at(4, 4));
}

test "a triangle facing away is culled only when the frame asks" {
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = [_]u32{0xffff_ffff};

    const v0: ShadedVertex = .{ .xy = pack(0, 0) };
    const v1: ShadedVertex = .{ .xy = pack(30, 0) };
    const v2: ShadedVertex = .{ .xy = pack(0, 30) };

    // Wound the other way, so it faces away
    var tile: Tile = .{};
    tile.clear(0, 1.0);
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v2, v1, .{ .cull_backfaces = true, .front_is_clockwise = true });
    try testing.expectEqual(@as(u32, 0), tile.at(4, 4));

    // The same triangle wound the other way round is drawn
    try rasterizeTriangle(fs, &unifs, null, &tile, v0, v1, v2, .{ .cull_backfaces = true, .front_is_clockwise = true });
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(4, 4));

    // And with culling off, either winding draws -- the sign of the edge functions following the
    // winding rather than being fixed
    var both: Tile = .{};
    both.clear(0, 1.0);
    try rasterizeTriangle(fs, &unifs, null, &both, v0, v2, v1, .{});
    try testing.expectEqual(@as(u32, 0xffff_ffff), both.at(4, 4));
}

test "a triangle is drawn where it is, not where the tile is" {
    // A tile knows where it sits in the frame, and a triangle's coordinates are the frame's. A
    // rasteriser that ignored the origin would draw every tile's share of a triangle at the
    // tile's top left, which on a frame of tiles looks like a grid of copies.
    var buf: [8]qpu.Inst = undefined;
    const fs = flatShader(&buf);
    const unifs = [_]u32{0xffff_ffff};

    var tile: Tile = .{ .origin_x = 64, .origin_y = 64 };
    tile.clear(0, 1.0);
    // A triangle entirely inside the second tile across and down
    try rasterizeTriangle(fs, &unifs, null, &tile, .{ .xy = pack(70, 70) }, .{ .xy = pack(100, 70) }, .{ .xy = pack(70, 100) }, .{});
    try testing.expectEqual(@as(u32, 0xffff_ffff), tile.at(10, 10));
    try testing.expectEqual(@as(u32, 0), tile.at(1, 1));

    // And a triangle in the first tile touches this one not at all
    var elsewhere: Tile = .{ .origin_x = 64, .origin_y = 64 };
    elsewhere.clear(0, 1.0);
    try rasterizeTriangle(fs, &unifs, null, &elsewhere, .{ .xy = pack(0, 0) }, .{ .xy = pack(30, 0) }, .{ .xy = pack(0, 30) }, .{});
    for (elsewhere.color) |c| try testing.expectEqual(@as(u32, 0), c);
}
