//! Drawing a V3D 4.2 frame: walking the bin list to find out what is to be drawn, then walking
//! the render list to draw it a tile at a time and write each tile to memory.
//!
//! The two lists are what a V3D frame is. A driver builds a bin list that says how big the frame
//! is and what primitives it holds, and a render list that walks the tiles and says where each
//! one goes; the chip runs the first to sort primitives into per-tile lists and the second to
//! draw from them. FauxPi runs both, which is how a guest's own control lists come out as pixels
//! rather than as a job that merely says it finished.
//!
//! **Where this parts company with the hardware.** The binner writes a list of primitives per
//! tile into memory it was given, and the render list branches into those lists. This keeps the
//! draws it found in the bin list and, for each tile the render list visits, rasterises the ones
//! whose bounding box reaches that tile. The pixels come out the same, because a per-tile list
//! holds exactly the primitives whose box reached the tile -- but a guest that read back the
//! tile lists, or that ran out of the memory it gave the binner, would not see what the hardware
//! would do. That is the one piece of a frame modelled by its effect rather than its mechanism,
//! and it is why `tile_allocation` is read and then ignored.

const std = @import("std");
const qpu = @import("qpu42.zig");
const sim = @import("qpu42_sim.zig");
const cl = @import("v3d42_cl.zig");
const record = @import("v3d42_shader.zig");
const draw_mod = @import("v3d42_draw.zig");
const mmu = @import("v3d42_mmu.zig");
const texture = @import("v3d42_texture.zig");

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
};

/// What the bin list said about the frame.
pub const BinResult = struct {
    width: u32 = 0,
    height: u32 = 0,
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
    var current_attributes: u5 = 0;

    while (try w.next()) |packet| switch (packet) {
        .tile_binning_mode_cfg => |cfg| {
            out.width = cfg.width_in_pixels;
            out.height = cfg.height_in_pixels;
        },
        .gl_shader_state => |s| {
            current_record = s.address;
            current_attributes = s.number_of_attribute_arrays;
        },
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
            };
            out.draw_count += 1;
        },
        else => {},
    };
    return out;
}

/// What a frame is writing to, and what it is clearing to: the render list's own state, which
/// its packets set as it is walked.
const RenderState = struct {
    width: u32 = 0,
    height: u32 = 0,
    clear_color: u32 = 0,
    clear_z: f32 = 1.0,
    store_address: u32 = 0,
    store_stride: u32 = 0,
    store_format: cl.MemoryFormat = .raster,
};

/// Walks a render list, drawing each tile it visits and writing it where the list says.
///
/// Returns how many tiles were drawn, which is what tells a caller the render list did something:
/// a list that visits no tiles leaves a frame untouched, and a frame that comes out black is
/// otherwise indistinguishable from one that was cleared to black on purpose.
pub fn runRender(m: *mmu.Mmu, start: u32, end: u32, bin: *const BinResult) Error!usize {
    if (end < start) return 0;
    var w = cl.Walker.init(m, start, end);
    var state: RenderState = .{ .width = bin.width, .height = bin.height };
    var tile: Tile = .{};
    var tiles_drawn: usize = 0;
    var tile_valid = false;

    while (try w.next()) |packet| switch (packet) {
        .render_common => |c| {
            state.width = c.width_in_pixels;
            state.height = c.height_in_pixels;
        },
        // The clear colour arrives in pieces, the first of which holds the colour a
        // single-sampled 32-bit target is cleared to.
        .render_clear_colors => |c| {
            if (c.which == .clear_colors_part1) state.clear_color = @truncate(c.value);
        },
        .render_zs_clear => |c| state.clear_z = c.z,
        .store_tile_buffer_general => |s| {
            state.store_address = s.address;
            state.store_stride = s.height_in_ub_or_stride;
            state.store_format = s.memory_format;
            // A store with no address is how a frame throws a tile away, which a depth buffer
            // nobody reads back is stored as.
            if (tile_valid and s.address != 0) storeTile(m, &tile, &state);
        },
        .tile_coordinates => |t| {
            try beginTile(m, &tile, &state, bin, t.column, t.row);
            tile_valid = true;
            tiles_drawn += 1;
        },
        // A supertile is a block of tiles the chip walks together. Each of its tiles is drawn in
        // turn, which is what the implicit tile list inside it would have done.
        .supertile_coordinates => |s| {
            const across = tilesAcross(state.width);
            const down = tilesDown(state.height);
            for (0..supertile_tiles) |dy| {
                for (0..supertile_tiles) |dx| {
                    const col = @as(u32, s.column) * supertile_tiles + @as(u32, @intCast(dx));
                    const row = @as(u32, s.row) * supertile_tiles + @as(u32, @intCast(dy));
                    if (col >= across or row >= down) continue;
                    try beginTile(m, &tile, &state, bin, @intCast(col), @intCast(row));
                    tile_valid = true;
                    tiles_drawn += 1;
                    if (state.store_address != 0) storeTile(m, &tile, &state);
                }
            }
        },
        .other => |p| switch (p) {
            // Clearing is also what beginning a tile does, a tile being drawn from nothing every
            // time; this is for a list that clears before it names a tile.
            .clear_tile_buffers => tile.clear(state.clear_color, state.clear_z),
            .end_of_rendering => break,
            else => {},
        },
        else => {},
    };
    return tiles_drawn;
}

/// How many tiles a supertile is across and down. The chip lets a frame choose, but one of this
/// size is what a driver picks for a single-sampled frame on a BCM2711.
const supertile_tiles = 4;

pub fn tilesAcross(width: u32) u32 {
    return (width + tile_size - 1) / tile_size;
}

pub fn tilesDown(height: u32) u32 {
    return (height + tile_size - 1) / tile_size;
}

/// Clears a tile and draws into it every primitive whose box reaches it.
fn beginTile(
    m: *mmu.Mmu,
    tile: *Tile,
    state: *const RenderState,
    bin: *const BinResult,
    column: u12,
    row: u12,
) Error!void {
    if (column >= tilesAcross(state.width) or row >= tilesDown(state.height)) {
        return error.TileOutsideFrame;
    }
    tile.* = .{
        .origin_x = @as(u32, column) * tile_size,
        .origin_y = @as(u32, row) * tile_size,
    };
    tile.clear(state.clear_color, state.clear_z);
    try drawInto(m, tile, bin, state);
}

fn drawInto(m: *mmu.Mmu, tile: *Tile, bin: *const BinResult, state: *const RenderState) Error!void {
    var program_buf: [max_program]qpu.Inst = undefined;
    var fs_buf: [max_program]qpu.Inst = undefined;
    var vpm_buf: [max_vpm]sim.Vec = undefined;
    var unif_buf: [max_uniforms]u32 = undefined;
    var fs_unif_buf: [max_uniforms]u32 = undefined;
    var shaded: [draw_mod.lanes]draw_mod.ShadedVertex = undefined;

    const across = tilesAcross(state.width);
    const down = tilesDown(state.height);
    const col = tile.origin_x / tile_size;
    const row = tile.origin_y / tile_size;

    for (bin.list()) |d| {
        const rec = record.readRecord(m, d.shader_record);
        const fs = record.readProgram(m, rec.fragment.code, &fs_buf) orelse continue;
        const fs_uniforms = readUniforms(m, rec.fragment.uniforms, &fs_unif_buf);

        // Three vertices at a time. A batch of sixteen shades five whole triangles and part of a
        // sixth, so the batches are cut to triangles here rather than carried across: the pixels
        // come out the same and a triangle's three vertices stay together, which is what the
        // binner needs to know where it goes.
        var base: u32 = 0;
        while (base + 3 <= d.length) : (base += 3) {
            draw_mod.shadeBatch(
                m,
                rec,
                d.attribute_count,
                d.shader_record,
                .vertex,
                d.first_vertex + base,
                3,
                &program_buf,
                &vpm_buf,
                &unif_buf,
                &shaded,
            ) catch continue;

            const span = draw_mod.tileSpan(shaded[0], shaded[1], shaded[2], tile_size, tile_size, across, down);
            if (col < span.x0 or col > span.x1 or row < span.y0 or row > span.y1) continue;
            try draw_mod.rasterizeTriangle(fs, fs_uniforms, m, tile, shaded[0], shaded[1], shaded[2], .{});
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
fn storeTile(m: *mmu.Mmu, tile: *const Tile, state: *const RenderState) void {
    if (state.store_format != .raster or state.store_stride == 0) return;
    for (0..tile.height) |y| {
        const fy = tile.origin_y + y;
        if (fy >= state.height) break;
        for (0..tile.width) |x| {
            const fx = tile.origin_x + x;
            if (fx >= state.width) break;
            const dst = state.store_address +% @as(u32, @intCast(fy * state.store_stride + fx * 4));
            m.write32(dst, tile.color[y * tile.width + x]);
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

/// A vertex shader that passes three VPM words through: the packed screen position, the depth
/// and one over W, which is the least a vertex shader can write.
fn passThroughVertexShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..3) |i| {
        buf[i] = qpu.encode(.{
            .op_add = .ldvpmd,
            .add_waddr = qpu.W.vpm,
            .add_magic = true,
            .op_mul = .nop,
        }).?;
    }
    return buf[0..3];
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
    s.put32(Scene.fs_unif + 4, Scene.tex_state | 2);
    s.put32(Scene.fs_unif + 8, Scene.tex_sampler);

    var tex_buf: [16]qpu.Inst = undefined;
    s.program(Scene.fs, texturedFragmentShader(&tex_buf));
}

fn pack16(x: i32, y: i32) u32 {
    const xf: u16 = @bitCast(@as(i16, @intCast(x * 16)));
    const yf: u16 = @bitCast(@as(i16, @intCast(y * 16)));
    return @as(u32, xf) | (@as(u32, yf) << 16);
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
    // One attribute of three floats a vertex, all three read by the vertex shader
    s.put32(Scene.rec + record.record_size + 0, Scene.attrs);
    s.put32(Scene.rec + record.record_size + 4, 2 |
        (@as(u32, @backingInt(record.AttributeType.float)) << 2) | (3 << 8) | (3 << 12));
    s.put32(Scene.rec + record.record_size + 8, 12);

    for (verts, 0..) |v, i| {
        const base = Scene.attrs + @as(u32, @intCast(i)) * 12;
        s.put32(base + 0, pack16(v[0], v[1]));
        s.put32(base + 4, @bitCast(@as(f32, 0.5)));
        s.put32(base + 8, @bitCast(@as(f32, 1.0)));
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
