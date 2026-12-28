//! What a Pi 4's GPU tests draw: a V3D 4.2 frame, built in the guest's own memory the way a
//! driver builds one.
//!
//! Everything under `src/vc4` is tested against scenes this repository wrote and read back
//! itself, which proves the pieces agree with each other and nothing about whether they agree
//! with a kernel. This builds the same frame on the other side of the boundary -- in a process
//! running on the simulated board, out of buffers the kernel's own `v3d` driver allocated and
//! mapped, at the addresses that driver handed back -- and submits it through the driver's
//! ioctl. A model that got an address space, a record layout or a packet's fields wrong passes
//! every test in `src/vc4` and draws nothing here.
//!
//! The packet opcodes, their lengths and the records' field offsets come from the same
//! declarations the model decodes with, so the two cannot drift apart on what a packet is called.
//! What they do not share is the *contents*: every field here is written at the bit offset the
//! chip's own table gives it, so a field in the wrong place is a field in the wrong place in both
//! directions and the frame comes out wrong.

const std = @import("std");
const fmt = @import("v3d42_format");
const qpu = fmt.qpu;
const cl = fmt.cl;
const record = fmt.shader;

/// A tile is sixty-four pixels square on this core, and a frame is laid out in whole tiles.
pub const tile_size: u32 = 64;
pub const across: u32 = 2;
pub const down: u32 = 2;
pub const width: u32 = across * tile_size;
pub const height: u32 = down * tile_size;

/// Where each piece of the frame sits inside the one buffer a test allocates for it. One buffer
/// rather than several because the driver maps each separately and the offsets it returns are
/// its own business: with one, every address in the lists is this buffer's base plus a constant,
/// and the test can say what it expects.
pub const bcl: u32 = 0x0000;
pub const rcl: u32 = 0x0400;
pub const rec: u32 = 0x0c00;
pub const vs: u32 = 0x0e00;
pub const cs: u32 = 0x1000;
pub const fs: u32 = 0x1200;
pub const vs_unif: u32 = 0x1400;
pub const fs_unif: u32 = 0x1500;
pub const attrs: u32 = 0x1600;
/// The binner writes its per-tile lists here, and the core keeps its tile state beside them.
pub const tile_alloc: u32 = 0x2000;
pub const tile_alloc_size: u32 = 0x4000;
pub const tile_state: u32 = 0x8000;
/// The frame itself, which the tile store writes and the test reads back.
pub const target: u32 = 0x10000;
pub const buffer_size: u32 = target + width * height * 4;

/// A frame being written into a buffer. `base` is the address the core sees that buffer at, which
/// the driver chose and which nothing here may assume anything about.
pub const Builder = struct {
    buf: []u8,
    base: u32,

    fn put32(self: Builder, at: u32, v: u32) void {
        std.mem.writeInt(u32, self.buf[at..][0..4], v, .little);
    }

    /// Writes a packet's opcode and returns where the next one goes. The payload is left zero for
    /// `field` to fill, so that a field nobody set is nought rather than whatever was there.
    fn op(self: Builder, at: u32, p: cl.Packet) u32 {
        self.buf[at] = @backingInt(p);
        return at + cl.packetLength(@backingInt(p)).?;
    }

    /// Sets a field of the packet whose opcode is at `at`, at the bit offset and width the chip's
    /// own table gives it.
    fn field(self: Builder, at: u32, bit: u16, bits: u16, value: u64) void {
        for (0..bits) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const b = bit + i;
            self.buf[at + 1 + b / 8] |= @as(u8, 1) << @intCast(b % 8);
        }
    }

    /// Writes a shader program, then the thread switch and the two instructions after it that
    /// every shader ends with: the pipeline has already read those two by the time the switch
    /// takes effect, so they are part of the program whether a compiler meant them or not.
    fn program(self: Builder, at: u32, code: []const qpu.Inst) void {
        for (code, 0..) |inst, i| {
            std.mem.writeInt(u64, self.buf[at + @as(u32, @intCast(i)) * 8 ..][0..8], inst, .little);
        }
        const end = at + @as(u32, @intCast(code.len)) * 8;
        const thrsw = qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?;
        std.mem.writeInt(u64, self.buf[end..][0..8], thrsw, .little);
        std.mem.writeInt(u64, self.buf[end + 8 ..][0..8], qpu.nop(), .little);
        std.mem.writeInt(u64, self.buf[end + 16 ..][0..8], qpu.nop(), .little);
    }
};

/// A coordinate or vertex shader that passes its three VPM words through: the packed screen
/// position, the depth, and one over W. That is the least a shader at this stage can write, and
/// the hardware reads those three from fixed places in what it wrote.
pub fn passThroughShader(buf: []qpu.Inst) []const qpu.Inst {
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

/// A fragment shader that writes one colour, the way a real one does: its four channels arrive as
/// uniforms and leave as two words of half floats. It says nothing about what those words mean
/// because the specifier the hardware starts with already says it -- four channels of half float
/// to render target zero -- which is why a compiler leaves the configuration out too.
pub fn flatShader(buf: []qpu.Inst) []const qpu.Inst {
    for (0..4) |i| {
        buf[i] = qpu.encode(.{
            .sig = .{ .ldunifrf = true },
            .sig_addr = @intCast(10 + i),
            .sig_magic = false,
            .op_mul = .nop,
        }).?;
    }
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

/// A screen position as the hardware wants it: pixels in sixteenths, x and y packed into a word.
fn pack16(x: i32, y: i32) u32 {
    const xf: u16 = @bitCast(@as(i16, @intCast(x * 16)));
    const yf: u16 = @bitCast(@as(i16, @intCast(y * 16)));
    return @as(u32, xf) | (@as(u32, yf) << 16);
}

/// The four channels of a packed colour, as a shader's uniforms carry them.
fn colorUniforms(pixel: u32) [4]u32 {
    var out: [4]u32 = undefined;
    for (&out, 0..) |*w, i| {
        const byte: u8 = @truncate(pixel >> @intCast(i * 8));
        w.* = @bitCast(@as(f32, @floatFromInt(byte)) / 255.0);
    }
    return out;
}

/// Where the lists end, which the submit ioctl needs: the core stops at the halt and the end of
/// rendering, but the driver is told the bounds as well.
pub const Bounds = struct {
    bcl_end: u32,
    rcl_end: u32,
};

/// Builds the whole frame: one triangle in `color` over a background of `clear`.
pub fn build(buf: []u8, base: u32, verts: [3][2]i32, color: u32, clear: u32) Bounds {
    const b: Builder = .{ .buf = buf, .base = base };
    var code: [16]qpu.Inst = undefined;

    // The shader record: where each stage's program and uniforms are. A vertex and a coordinate
    // shader that do the same thing is what a driver emits when there is nothing to transform.
    b.put32(rec + 12, base + fs);
    b.put32(rec + 16, base + fs_unif);
    b.put32(rec + 20, base + vs);
    b.put32(rec + 24, base + vs_unif);
    b.put32(rec + 28, base + cs);
    b.put32(rec + 32, base + vs_unif);

    // One attribute of three floats a vertex, all three read by both stages.
    b.put32(rec + record.record_size + 0, base + attrs);
    b.put32(rec + record.record_size + 4, 2 |
        (@as(u32, @backingInt(record.AttributeType.float)) << 2) | (3 << 8) | (3 << 12));
    b.put32(rec + record.record_size + 8, 12);

    for (verts, 0..) |v, i| {
        const at = attrs + @as(u32, @intCast(i)) * 12;
        b.put32(at + 0, pack16(v[0], v[1]));
        b.put32(at + 4, @bitCast(@as(f32, 0.5)));
        b.put32(at + 8, @bitCast(@as(f32, 1.0)));
    }

    b.program(vs, passThroughShader(&code));
    b.program(cs, passThroughShader(&code));
    b.program(fs, flatShader(&code));
    for (colorUniforms(color), 0..) |w, i| b.put32(fs_unif + @as(u32, @intCast(i)) * 4, w);

    // The bin list: how big the frame is, which record to shade with, and one draw of three
    // vertices.
    var p = bcl;
    b.field(p, 0, 32, base + tile_alloc);
    b.field(p, 32, 16, width - 1); // stored one less than it is
    b.field(p, 48, 16, height - 1);
    p = b.op(p, .tile_binning_mode_cfg);
    b.field(p, 0, 5, 1); // one attribute array
    b.field(p, 5, 27, (base + rec) >> 5);
    p = b.op(p, .gl_shader_state);
    b.field(p, 0, 8, 4); // triangles
    b.field(p, 8, 32, 3);
    p = b.op(p, .vertex_array_prims);
    const bcl_end = b.op(p, .halt);

    // The render list: the frame's size again, the colour to clear to, and then every tile in
    // turn, each stored where the guest will read it.
    p = rcl;
    b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    b.field(p, 4, 4, 1);
    b.field(p, 8, 16, width);
    b.field(p, 24, 16, height);
    p = b.op(p, .tile_rendering_mode_cfg);

    b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    b.field(p, 8, 32, clear);
    p = b.op(p, .tile_rendering_mode_cfg);

    for (0..down) |row| {
        for (0..across) |col| {
            b.field(p, 0, 12, @intCast(col));
            b.field(p, 12, 12, @intCast(row));
            p = b.op(p, .tile_coordinates);

            b.field(p, 0, 4, 0); // colour buffer zero
            b.field(p, 4, 3, @backingInt(cl.MemoryFormat.raster));
            b.field(p, 28, 20, width * 4); // the stride, in bytes a row
            b.field(p, 64, 32, base + target);
            p = b.op(p, .store_tile_buffer_general);
        }
    }
    const rcl_end = b.op(p, .end_of_rendering);

    return .{ .bcl_end = bcl_end, .rcl_end = rcl_end };
}

/// Whether a pixel of the frame should have been drawn, worked out from the triangle's own
/// corners rather than from anything the core did -- so that the check is against what was asked
/// for and not against what came back.
pub fn covers(verts: [3][2]i32, x: u32, y: u32) bool {
    const px = @as(f32, @floatFromInt(x)) + 0.5;
    const py = @as(f32, @floatFromInt(y)) + 0.5;
    var sign: f32 = 0;
    for (0..3) |i| {
        const a = verts[i];
        const c = verts[(i + 1) % 3];
        const ax: f32 = @floatFromInt(a[0]);
        const ay: f32 = @floatFromInt(a[1]);
        const cx: f32 = @floatFromInt(c[0]);
        const cy: f32 = @floatFromInt(c[1]);
        const e = (cx - ax) * (py - ay) - (cy - ay) * (px - ax);
        if (e == 0) return false;
        const s: f32 = if (e > 0) 1 else -1;
        if (sign == 0) sign = s else if (sign != s) return false;
    }
    return true;
}
