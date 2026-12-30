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
const fmt = @import("v3d42_format.zig");
/// The instruction encoding, handed on so that a test can build a shader without importing the
/// model's own modules: what a guest needs is the format, not the core.
pub const qpu = fmt.qpu;
const cl = fmt.cl;
const record = fmt.shader;

/// A tile is sixty-four pixels square on this core, and a frame is laid out in whole tiles.
pub const tile_size: u32 = 64;
/// How wide and tall a tile is when the frame is multisampled: half as much each way, because
/// the chip has one tile buffer and four samples of a 64-by-64 tile would not fit in it.
pub const ms_tile_size: u32 = 32;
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
/// The *generic tile list*: the sub-list the core runs once for each tile of each supertile. A
/// frame that loads the tile buffer has to be built this way, because a load belongs inside that
/// sub-list -- between the implicit coordinates and the branch into the tile's own primitives --
/// and a load in the render list proper would arrive after the tile had already been drawn.
pub const tile_list: u32 = rcl + 0x200;
/// A block the render list branches into and returns from, for a frame that puts its stores in a
/// sub-list rather than writing them out tile by tile.
pub const sub_list: u32 = rcl + 0x300;
pub const rec: u32 = 0x0c00;
pub const vs: u32 = 0x0e00;
pub const cs: u32 = 0x1000;
pub const fs: u32 = 0x1200;
pub const vs_unif: u32 = 0x1400;
pub const fs_unif: u32 = 0x1500;
pub const attrs: u32 = 0x1600;
/// The index buffer, for a draw that names its vertices rather than counting through them.
pub const indices: u32 = attrs + 0x400;
/// The binner writes its per-tile lists here, and the core keeps its tile state beside them.
pub const tile_alloc: u32 = 0x2000;
pub const tile_alloc_size: u32 = 0x4000;
pub const tile_state: u32 = 0x8000;
/// The frame itself, which the tile store writes and the test reads back.
pub const target: u32 = 0x10000;
/// How much room the frame is given: sixteen bytes a pixel, which is what `rgba32f` takes, rather
/// than the four a displayed frame takes. A store writes as many bytes a pixel as its format says,
/// so a target sized for four would have the widest formats writing over whatever came next.
pub const target_size: u32 = width * height * 16;
/// Where a shader under test writes its answers. A fragment shader can reach memory through the
/// texture unit, so a test of the instruction set has somewhere exact to put a result: a colour
/// is four bytes of half float by the time it reaches the frame, which is no use for checking
/// what an integer operation worked out, and a word written here comes back bit for bit.
pub const scratch: u32 = target + target_size;
pub const scratch_size: u32 = 0x1000;
pub const scratch_words: u32 = scratch_size / 4;
/// Room for a texture a test builds and the unit's two records, which have to be aligned: the
/// texture record on a sixteen-byte boundary and the sampler on an eight.
pub const tex_state: u32 = scratch + scratch_size;
pub const sampler_state: u32 = tex_state + 0x40;
pub const texels: u32 = tex_state + 0x100;
pub const texels_size: u32 = 0x4000;
/// A whole frame's worth of pixels for a test that loads the tile buffer from memory. It is the
/// same shape as the target, since the load reads each tile out of its own place in a raster
/// image exactly as the store writes one into it.
pub const load_src: u32 = texels + texels_size;
pub const buffer_size: u32 = load_src + width * height * 4;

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
    fn field(self: Builder, at: u32, bit: u16, n: u16, value: u64) void {
        for (0..n) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const b = bit + i;
            self.buf[at + 1 + b / 8] |= @as(u8, 1) << @intCast(b % 8);
        }
    }

    /// Sets a run of bits of a record, which unlike a packet has no opcode in front of it. The
    /// records the texture unit reads are described as one long row of bits, so a field is
    /// written where that row says and not at a byte the writer chose.
    pub fn bits(self: Builder, at: u32, bit: u16, n: u16, value: u64) void {
        for (0..n) |i| {
            if ((value >> @intCast(i)) & 1 == 0) continue;
            const b = bit + i;
            self.buf[at + b / 8] |= @as(u8, 1) << @intCast(b % 8);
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

/// Four-way threadable and propagating NaNs, and starting in the final thread section: the vertex
/// and coordinate shaders, whose only thread switch is the one that ends them.
pub const shader_mode: u32 = 1 | 2 | 4;

/// The same without the final-section bit: a fragment shader, which switches threads before it
/// writes the tile buffer and so starts outside that section.
pub const fs_mode: u32 = 1 | 4;

/// A shader being written instruction by instruction. The tests build programs rather than
/// quoting them as hexadecimal, so that what an instruction is meant to do is legible beside what
/// it is being checked for.
pub const Shader = struct {
    code: []qpu.Inst,
    len: usize = 0,

    pub fn add(self: *Shader, a: qpu.Alu) void {
        self.code[self.len] = qpu.encode(a).?;
        self.len += 1;
    }

    /// A whole instruction word, for the forms `encode` does not build: a branch is its own form
    /// and reuses the add slot's bits for a target.
    pub fn raw(self: *Shader, inst: qpu.Inst) void {
        self.code[self.len] = inst;
        self.len += 1;
    }

    pub fn nop(self: *Shader) void {
        self.add(.{ .op_mul = .nop });
    }

    /// Takes the next word of the uniform stream into a register of the file.
    pub fn uniform(self: *Shader, rf: u6) void {
        self.add(.{ .sig = .{ .ldunifrf = true }, .sig_addr = rf, .sig_magic = false, .op_mul = .nop });
    }

    /// Moves a register of the file to one of the addresses the magic space reaches, through the
    /// mul slot so that the add slot is free for whatever the test is really doing.
    pub fn toUnit(self: *Shader, waddr: u6, rf: u6) void {
        self.add(.{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .a },
            .raddr_a = rf,
            .mul_waddr = waddr,
            .mul_magic = true,
        });
    }

    /// An operation on two registers of the file, its answer going to a third.
    pub fn op2(self: *Shader, o: qpu.AddOp, dst: u6, a: u6, b: u6) void {
        self.add(.{
            .op_add = o,
            .add_a = .{ .mux = .a },
            .raddr_a = a,
            .add_b = .{ .mux = .b },
            .raddr_b = b,
            .add_waddr = dst,
            .add_magic = false,
            .op_mul = .nop,
        });
    }

    /// Writes the word in `val` to the address in `addr`, through the texture unit's general
    /// access. The data is queued first: the address is what retires it, which is the one piece
    /// of the unit's order a shader cannot get wrong twice.
    pub fn store(self: *Shader, addr: u6, val: u6) void {
        self.toUnit(qpu.W.tmud, val);
        self.toUnit(qpu.W.tmua, addr);
    }

    pub fn done(self: *const Shader) []const qpu.Inst {
        return self.code[0..self.len];
    }
};

/// A coordinate or vertex shader that passes its three VPM words through: the packed screen
/// position, the depth, and one over W. That is the least a shader at this stage can write, and
/// the hardware reads those three from fixed places in what it wrote.
pub fn passThroughShader(buf: []qpu.Inst) []const qpu.Inst {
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
    // A fragment shader starts outside its last thread section and has to enter it before it
    // touches the tile buffer, which is what locks the scoreboard: two thread switches in a row
    // and their two delay slots. Every driver's fragment shader does this, and one that wrote the
    // tile buffer without it would be asking the chip for a shape it is not meant to be given --
    // its ending would not be an ending, and the chip would read on past the program.
    const thrsw = qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?;
    buf[4] = thrsw;
    buf[5] = thrsw;
    buf[6] = qpu.nop();
    buf[7] = qpu.nop();
    for (0..2) |i| {
        buf[8 + i] = qpu.encode(.{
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
    return buf[0..10];
}

/// The same colour, written the way a driver that shades each sample writes it: to `tlbu` rather
/// than `tlb`, with the specifier pushed from the uniform stream instead of left at the one the
/// hardware starts with.
///
/// The specifier is the word a real shell sends, `0xfffffffb`. Its low byte is where the meaning
/// is: four channels of half float, the earlier channel in the low half, render target zero -- and
/// bit two clear, which says the write is one sample's colour rather than the whole pixel's. Where
/// a pixel holds a single sample the two describe the same write.
///
/// Nothing else about the shader changes, so a frame drawn with this and one drawn with
/// `flatShader` have to come out the same colour. The uniforms run colour first and the specifier
/// last, because the specifier is read when the write happens and the colour before it.
pub fn flatShaderPerSample(buf: []qpu.Inst) []const qpu.Inst {
    const base = flatShader(buf);
    // The last two instructions are the pair that writes the colour; the first of them takes the
    // specifier with it, which is what sending it to `tlbu` means.
    buf[base.len - 2] = qpu.encode(.{
        .op_add = .vfpack,
        .add_a = .{ .mux = .a },
        .raddr_a = 10,
        .add_b = .{ .mux = .b },
        .raddr_b = 11,
        .add_waddr = qpu.W.tlbu,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
    return buf[0..base.len];
}

/// The specifier `flatShaderPerSample` pushes, to go last in the uniforms.
pub const per_sample_conf: u32 = 0xfffffffb;

/// How a texture is described to the unit. The offsets are the chip's own, from the table for
/// the Texture Shader State record: a field written anywhere else is a field the model reads as
/// something other than what this meant, which is the point of writing them out here rather than
/// calling the model's own writer.
pub const Texture = struct {
    /// Where the texels are. The low six bits of the word are flags, so this has to be aligned
    /// to sixty-four bytes -- which is also a microtile, and no coincidence.
    base: u32,
    width: u32,
    height: u32,
    depth: u32 = 0,
    /// The format's own number, from the chip's list, where four is eight bits a channel across
    /// four channels. The numbers do not run in any order a reader would guess -- nought is a
    /// single eight-bit channel, not the four-channel one -- so a test that wants a particular
    /// layout has to say which number it means rather than leaving the field clear.
    format: u32 = 4,
    /// Which channel of the texel each channel of the answer comes from: red, green, blue, alpha
    /// in order, which is what a driver writes when the shader wants the texture as it is.
    swizzle: [4]u32 = .{ 2, 3, 4, 5 },
    base_level: u32 = 0,
    max_level: u32 = 0,
    /// Set when something outside the 3D core reads level zero, which obliges the driver to keep
    /// it in full UIF rather than the ublinear arrangement a narrow level would otherwise get.
    /// A driver that shares its textures with the display sets this, so it is the arrangement a
    /// real shell's pictures arrive in.
    level_0_strictly_uif: bool = false,
};

pub fn textureRecord(b: Builder, at: u32, t: Texture) void {
    b.bits(at, 0, 32, t.base);
    b.bits(at, 58, 14, t.width);
    b.bits(at, 72, 14, t.height);
    b.bits(at, 86, 14, t.depth);
    b.bits(at, 100, 7, t.format);
    b.bits(at, 108, 3, t.swizzle[0]);
    b.bits(at, 111, 3, t.swizzle[1]);
    b.bits(at, 114, 3, t.swizzle[2]);
    b.bits(at, 117, 3, t.swizzle[3]);
    b.bits(at, 120, 4, t.max_level);
    b.bits(at, 124, 4, t.base_level);
    b.bits(at, 134, 1, @intFromBool(t.level_0_strictly_uif));
}

/// How a coordinate becomes a texel, which is the other record and a separate thing: the same
/// picture read with a different sampler is a different answer.
pub const Sampler = struct {
    /// Set for the nearest texel, clear to blend the four the coordinate falls between. The
    /// hardware keeps one bit for a lookup that is magnifying the picture and another for one
    /// minifying it, since a driver may want them to differ.
    mag_nearest: bool = true,
    min_nearest: bool = true,
    mip_nearest: bool = true,
    /// 0 repeat, 1 clamp, 2 mirror, 3 the border colour, 4 mirror once.
    wrap_s: u32 = 0,
    wrap_t: u32 = 0,
    border: [4]u32 = .{ 0, 0, 0, 0 },
};

pub fn samplerRecord(b: Builder, at: u32, s: Sampler) void {
    var w0: u32 = 0;
    if (s.mag_nearest) w0 |= 1 << 0;
    if (s.min_nearest) w0 |= 1 << 1;
    if (s.mip_nearest) w0 |= 1 << 2;
    b.put32(at, w0);
    b.put32(at + 4, (s.wrap_s << 16) | (s.wrap_t << 19));
    for (s.border, 0..) |c, i| b.put32(at + 8 + @as(u32, @intCast(i)) * 4, c);
}

/// A fragment shader that reads one texel and stores the two words it comes back as. The unit
/// answers a four-channel lookup in two words, two channels a word as half floats, which is why
/// a test of it checks two words and not four.
///
/// The uniform stream it wants, in the order the instructions take it: the S coordinate, the T
/// coordinate, the two configuration words, and then an address for each of the two answers.
pub fn samplingShader(code: []qpu.Inst) []const qpu.Inst {
    var sh: Shader = .{ .code = code };
    sh.uniform(0); // S
    sh.uniform(1); // T
    // Two `wrtmuc` signals push the configuration from the stream: where the texture record is
    // and how many words come back, then where the sampler record is.
    sh.add(.{ .sig = .{ .wrtmuc = true }, .op_mul = .nop });
    sh.add(.{ .sig = .{ .wrtmuc = true }, .op_mul = .nop });
    // T is latched and S retires the lookup, so the order of these two is the hardware's and not
    // a choice: writing S first asks for a lookup the shader has not finished describing.
    sh.toUnit(qpu.W.tmut, 1);
    sh.toUnit(qpu.W.tmus, 0);
    // Each `ldtmu` takes the next word of the answer rather than the same one twice.
    sh.add(.{ .sig = .{ .ldtmu = true }, .sig_addr = 5, .sig_magic = false, .op_mul = .nop });
    sh.add(.{ .sig = .{ .ldtmu = true }, .sig_addr = 6, .sig_magic = false, .op_mul = .nop });
    sh.uniform(2);
    sh.store(2, 5);
    sh.uniform(3);
    sh.store(3, 6);
    return sh.done();
}

/// A screen position as the hardware wants it: pixels in sixteenths, x and y packed into a word.
/// A whole-pixel position in the 256ths the chip's screen coordinates are counted in. The chip
/// gives screen X and screen Y a word each, so there is nothing to pack them into.
fn fixed(v: i32) u32 {
    return @bitCast(v * 256);
}

/// The four channels of a packed colour, as a shader's uniforms carry them.
pub fn colorUniforms(pixel: u32) [4]u32 {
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

/// What a frame is to be made of, past the triangle and the two colours. The defaults are the
/// plain frame: a flat shader writing one colour, and nothing else going on.
/// What a `cfg_bits` packet says, which is most of the fixed-function state that is not a
/// separate packet of its own. The defaults are a draw that keeps both facings and tests no
/// depth, so a test sets only the bit it is about.
pub const Cfg = struct {
    forward_facing: bool = true,
    reverse_facing: bool = true,
    clockwise: bool = false,
    /// Never nought, less one, and so on up to always at seven.
    depth_test: u3 = 7,
    z_updates: bool = false,
    /// The master switch for the stencil, which the stencil's own packet does not carry.
    stencil: bool = false,
    /// The master switch for blending, likewise: a `blend_cfg` without this does nothing.
    blend: bool = false,
    point_fill: bool = false,
    /// How many samples the rasteriser spreads across a pixel: nought for one at its centre, one
    /// for four. A multisampled frame needs this as well as the two configurations that say it
    /// is multisampled -- without it the four samples all sit at the centre and stand or fall
    /// together, which gives back the hard edges the samples were meant to soften.
    oversample: u2 = 0,
    /// The switch for the depth offset. The amount comes from its own packet, so a frame needs
    /// both: this is what a driver turns on and off around the draws that want it.
    depth_offset: bool = false,
    /// Draw a triangle as its three edges rather than filled.
    wireframe: bool = false,
    /// Which direction a line's width is measured along: nought across whichever axis the line
    /// runs along less, which is a line drawn plainly, and one square to the line itself, which
    /// is what a driver asks for when the line is to be smoothed.
    line_rasterization: u2 = 0,
};

/// What a `blend_cfg` packet says. Zero and one are the first two factors, and add is the first
/// mode, so these defaults are the plain replacement a draw does when blending is off anyway.
pub const Blend = struct {
    color_src: u4 = 1,
    color_dst: u4 = 0,
    color_mode: u4 = 0,
    alpha_src: u4 = 1,
    alpha_dst: u4 = 0,
    alpha_mode: u4 = 0,
    targets: u4 = 1,
};

/// What a `stencil_cfg` packet says. Seven is always, and one is keep, so these defaults pass
/// every fragment and change nothing.
pub const Stencil = struct {
    ref: u8 = 0,
    test_mask: u8 = 0xff,
    func: u3 = 7,
    test_fail: u3 = 1,
    depth_fail: u3 = 1,
    pass: u3 = 1,
    front: bool = true,
    back: bool = true,
    write_mask: u8 = 0xff,
};

pub const Options = struct {
    /// The fragment shader to run, or null for the flat one that writes `color`.
    fs_code: ?[]const qpu.Inst = null,
    /// An instruction to write just past the fragment shader's program, where the next shader's
    /// code sits on a real machine. Shaders are not length-delimited: the chip runs until the
    /// thread ends, so what follows a program is harmless only while the program ends where it
    /// says it does. A test buffer is zeroed and zero does not decode, which hides a scan that
    /// runs on; this puts something decodable there, as a reused slot would hold.
    fs_after: ?qpu.Inst = null,
    /// The vertex and coordinate shaders to run, or null for the pass-through pair. A frame whose
    /// vertex stage will not run is the shape every blank picture from this core has taken, so
    /// being able to build one is worth the field.
    vs_code: ?[]const qpu.Inst = null,
    /// Its uniform stream. The flat shader's four colour channels are written for it, so this is
    /// for a shader of the test's own: addresses to store answers at, values to compute with.
    fs_uniforms: []const u32 = &.{},
    /// What the vertices are to be read as: points nought, lines one, the loop and the strip
    /// after it, then triangles at four with their strip and fan.
    prim: u8 = 4,
    /// Each of these adds its packet to the bin list, and left out adds nothing at all -- which
    /// is not the same as adding one with every field clear, the core's own state at the start of
    /// a frame being neither.
    cfg: ?Cfg = null,
    blend: ?Blend = null,
    /// A set bit keeps what the buffer already held rather than writing the channel, so this is
    /// the mask the other way round from the one a reader expects.
    write_mask: ?u32 = null,
    stencil: ?Stencil = null,
    point_size: ?f32 = null,
    line_width: ?f32 = null,
    /// The rectangle the frame may write, as x, y, width and height in pixels. A draw outside it
    /// is thrown away, which is what a scissor is.
    clip: ?[4]u32 = null,
    /// Whether every pixel holds four samples. It changes three things at once, all of which the
    /// core needs to agree about: the binning configuration says so, the rendering configuration
    /// says so, and the store is told to turn the four samples back into one pixel. The tiles
    /// are half as wide and half as tall as well, so the frame takes four times as many of them.
    multisample: bool = false,
    /// The indices of the vertices to draw, or null to count through the array in order. A draw
    /// given these reads the vertex at each index rather than the vertex at each position, which
    /// is how a mesh shares a vertex between the triangles that meet at it.
    index16: ?[]const u16 = null,
    index8: ?[]const u8 = null,
    /// Bytes into the index buffer that the first index sits at. A driver packs several draws'
    /// indices into one buffer and tells each where its own begin.
    index_offset: u32 = 0,
    /// Load each tile from `load_src` before drawing into it. This changes the render list's
    /// whole shape: the per-tile work moves into a generic tile list, which is where the chip
    /// expects a load, and the render list walks supertiles instead of naming tiles itself.
    load: bool = false,
    /// Clear the tile buffer inside the tile list, after the loads are over. A frame that does
    /// both says which of the two the chip ends up with: the clear comes second and wins.
    clear_in_tile_list: bool = false,
    /// How much to shift a primitive's depth by, as the factor on its steepest slope and the
    /// units of the depth buffer's own smallest step. The switch in `cfg` has to be on as well.
    depth_offset: ?struct { factor: f32 = 0, units: f32 = 0, limit: f32 = 0 } = null,
    /// What the depth buffer is cleared to, where that is not the far plane. A frame that means
    /// to test against a depth has to put one there first.
    clear_depth: ?f32 = null,
    /// Put each tile's store in a sub-list the render list branches into, rather than in the
    /// render list itself. What this exercises is the branch and the return that undoes it: a
    /// frame whose return went astray stores its first tile and loses the rest.
    store_via_branch: bool = false,
    /// What the store writes, as the chip numbers its output formats. Nought is srgb8_alpha8 and
    /// twenty-seven rgba8, both four bytes a pixel; the narrower ones pack the same colour into
    /// two bytes or one, and the stride goes with them.
    output_format: u6 = 0,
    /// What the render target holds, as Tile Rendering Mode Cfg (Colour) says: the internal type
    /// and the internal width, nought being thirty-two bits a pixel. These decide how the clear
    /// value below is read, so a float target wants type ten and width two.
    target_type: ?struct { internal_type: u4, internal_bpp: u2 } = null,
    /// The clear value as the chip's own bits, for a target whose clear is wider than a word or
    /// is not an eight-bit colour at all. Given, it replaces the `clear` argument.
    clear_raw: ?[4]u32 = null,
};

/// How many bytes a pixel the store writes for `output_format`, which a test reading the frame
/// back needs as much as the store does.
pub fn outputBytesPerPixel(format: u6) u32 {
    return switch (format) {
        4, 6, 7, 45, 29 => 2,
        30 => 1,
        else => 4,
    };
}

/// Builds the whole frame: one triangle in `color` over a background of `clear`.
pub fn build(buf: []u8, base: u32, verts: [3][2]i32, color: u32, clear: u32) Bounds {
    return buildWith(buf, base, &verts, color, clear, .{});
}

/// The same, with the shader and the record under the test's control. Everything else -- the
/// lists, the record's addresses, the attribute array, the tile loop -- is the frame `build`
/// draws, because a test of one feature should differ from the plain frame in one thing.
pub fn buildWith(buf: []u8, base: u32, verts: []const [2]i32, color: u32, clear: u32, opts: Options) Bounds {
    const b: Builder = .{ .buf = buf, .base = base };
    var code: [16]qpu.Inst = undefined;

    // The shader record: where each stage's program and uniforms are. A vertex and a coordinate
    // shader that do the same thing is what a driver emits when there is nothing to transform.
    // The low three bits of a shader's address are its mode bits, and bit one says which thread
    // section it starts in -- which is what decides whether a thread switch inside it ends the
    // program or waits. A driver marks its vertex and coordinate shaders as starting in the final
    // section, having no switch but their end, and its fragment shader as starting outside it,
    // because that one switches threads before it writes the tile buffer. Writing none of them
    // would describe every shader here as a fragment shader, which is not a shape a driver emits.
    b.put32(rec + 12, (base + fs) | fs_mode);
    b.put32(rec + 16, base + fs_unif);
    b.put32(rec + 20, (base + vs) | shader_mode);
    b.put32(rec + 24, base + vs_unif);
    b.put32(rec + 28, (base + cs) | shader_mode);
    b.put32(rec + 32, base + vs_unif);

    // One attribute of three floats a vertex, all three read by both stages.
    b.put32(rec + record.record_size + 0, base + attrs);
    b.put32(rec + record.record_size + 4, 3 |
        (@as(u32, @backingInt(record.AttributeType.float)) << 2) | (4 << 8) | (4 << 12));
    b.put32(rec + record.record_size + 8, 16);

    for (verts, 0..) |v, i| {
        const at = attrs + @as(u32, @intCast(i)) * 16;
        b.put32(at + 0, fixed(v[0]));
        b.put32(at + 4, fixed(v[1]));
        b.put32(at + 8, @bitCast(@as(f32, 0.5)));
        b.put32(at + 12, @bitCast(@as(f32, 1.0)));
    }

    if (opts.vs_code) |given| {
        b.program(vs, given);
        b.program(cs, given);
    } else {
        b.program(vs, passThroughShader(&code));
        b.program(cs, passThroughShader(&code));
    }
    var fs_len: usize = 0;
    if (opts.fs_code) |given| {
        b.program(fs, given);
        fs_len = given.len;
        for (opts.fs_uniforms, 0..) |w, i| b.put32(fs_unif + @as(u32, @intCast(i)) * 4, w);
    } else {
        const flat = flatShader(&code);
        b.program(fs, flat);
        fs_len = flat.len;
        for (colorUniforms(color), 0..) |w, i| b.put32(fs_unif + @as(u32, @intCast(i)) * 4, w);
    }
    // Past the program and its three terminating instructions, which is where the next one would
    // begin.
    if (opts.fs_after) |inst| {
        const at = fs + (@as(u32, @intCast(fs_len)) + 3) * 8;
        std.mem.writeInt(u64, b.buf[at..][0..8], inst, .little);
    }

    // The bin list: how big the frame is, which record to shade with, and one draw of three
    // vertices.
    var p = bcl;
    b.field(p, 0, 32, base + tile_alloc);
    b.field(p, 32, 16, width - 1); // stored one less than it is
    b.field(p, 48, 16, height - 1);
    if (opts.multisample) b.field(p, 14, 1, 1);
    p = b.op(p, .tile_binning_mode_cfg);
    b.field(p, 0, 5, 1); // one attribute array
    b.field(p, 5, 27, (base + rec) >> 5);
    p = b.op(p, .gl_shader_state);

    if (opts.depth_offset) |o| {
        // Both halves are f187: the top sixteen bits of an ordinary float, which is what the
        // chip reads a scale factor as.
        b.field(p, 0, 16, @as(u32, @bitCast(o.factor)) >> 16);
        b.field(p, 16, 16, @as(u32, @bitCast(o.units)) >> 16);
        b.field(p, 32, 32, @as(u32, @bitCast(o.limit)));
        p = b.op(p, .depth_offset);
    }
    if (opts.cfg) |c| {
        if (c.forward_facing) b.field(p, 0, 1, 1);
        if (c.reverse_facing) b.field(p, 1, 1, 1);
        if (c.clockwise) b.field(p, 2, 1, 1);
        b.field(p, 12, 3, c.depth_test);
        if (c.z_updates) b.field(p, 15, 1, 1);
        if (c.stencil) b.field(p, 18, 1, 1);
        if (c.blend) b.field(p, 19, 1, 1);
        if (c.point_fill) b.field(p, 20, 1, 1);
        if (c.oversample != 0) b.field(p, 6, 2, c.oversample);
        if (c.depth_offset) b.field(p, 3, 1, 1);
        if (c.wireframe) b.field(p, 11, 1, 1);
        if (c.line_rasterization != 0) b.field(p, 4, 2, c.line_rasterization);
        p = b.op(p, .cfg_bits);
    }
    if (opts.blend) |bl| {
        // The enables packet is separate from the configuration, and a frame needs both: one
        // says which targets blend at all, the other how.
        b.field(p, 0, 8, 1);
        p = b.op(p, .blend_enables);
        b.field(p, 0, 4, bl.alpha_mode);
        b.field(p, 4, 4, bl.alpha_src);
        b.field(p, 8, 4, bl.alpha_dst);
        b.field(p, 12, 4, bl.color_mode);
        b.field(p, 16, 4, bl.color_src);
        b.field(p, 20, 4, bl.color_dst);
        b.field(p, 24, 4, bl.targets);
        p = b.op(p, .blend_cfg);
    }
    if (opts.write_mask) |mask| {
        b.field(p, 0, 32, mask);
        p = b.op(p, .color_write_masks);
    }
    if (opts.stencil) |st| {
        b.field(p, 0, 8, st.ref);
        b.field(p, 8, 8, st.test_mask);
        b.field(p, 16, 3, st.func);
        b.field(p, 19, 3, st.test_fail);
        b.field(p, 22, 3, st.depth_fail);
        b.field(p, 25, 3, st.pass);
        if (st.front) b.field(p, 28, 1, 1);
        if (st.back) b.field(p, 29, 1, 1);
        b.field(p, 32, 8, st.write_mask);
        p = b.op(p, .stencil_cfg);
    }
    if (opts.clip) |window| {
        b.field(p, 0, 16, window[0]);
        b.field(p, 16, 16, window[1]);
        b.field(p, 32, 16, window[2]);
        b.field(p, 48, 16, window[3]);
        p = b.op(p, .clip_window);
    }
    if (opts.point_size) |size| {
        b.field(p, 0, 32, @as(u32, @bitCast(size)));
        p = b.op(p, .point_size);
    }
    if (opts.line_width) |w| {
        b.field(p, 0, 32, @as(u32, @bitCast(w)));
        p = b.op(p, .line_width);
    }

    if (opts.index16 != null or opts.index8 != null) {
        var count: u32 = 0;
        if (opts.index16) |list| {
            for (list, 0..) |ix, i| {
                std.mem.writeInt(u16, buf[indices + @as(u32, @intCast(i)) * 2 ..][0..2], ix, .little);
            }
            count = @intCast(list.len);
        } else if (opts.index8) |list| {
            for (list, 0..) |ix, i| buf[indices + i] = ix;
            count = @intCast(list.len);
        }
        b.field(p, 0, 32, base + indices);
        b.field(p, 32, 32, 0x400);
        p = b.op(p, .index_buffer_setup);

        // The mode has only six bits in this packet: the index's width takes the two above it,
        // which a draw counting its own vertices has no need of. The length is the number of
        // indices read, not of vertices in the array.
        const stride: u32 = if (opts.index16 != null) 2 else 1;
        b.field(p, 0, 6, opts.prim);
        b.field(p, 6, 2, if (opts.index16 != null)
            @backingInt(cl.IndexType.sixteen)
        else
            @backingInt(cl.IndexType.eight));
        b.field(p, 8, 31, count - opts.index_offset / stride);
        b.field(p, 40, 32, opts.index_offset);
        p = b.op(p, .indexed_prim_list);
    } else {
        b.field(p, 0, 8, opts.prim);
        b.field(p, 8, 32, verts.len);
        p = b.op(p, .vertex_array_prims);
    }
    const bcl_end = b.op(p, .halt);

    // The render list: the frame's size again, the colour to clear to, and then every tile in
    // turn, each stored where the guest will read it.
    p = rcl;
    b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.common));
    b.field(p, 4, 4, 1);
    b.field(p, 8, 16, width);
    b.field(p, 24, 16, height);
    if (opts.multisample) b.field(p, 42, 1, 1);
    p = b.op(p, .tile_rendering_mode_cfg);

    if (opts.target_type) |t| {
        b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.color));
        b.field(p, 4, 2, t.internal_bpp);
        b.field(p, 6, 4, t.internal_type);
        p = b.op(p, .tile_rendering_mode_cfg);
    }

    // The clear value in its three pieces: fifty-six bits, fifty-six bits and sixteen, so the
    // second begins in the middle of a word rather than at one.
    const raw: u128 = if (opts.clear_raw) |r|
        @as(u128, r[0]) | @as(u128, r[1]) << 32 | @as(u128, r[2]) << 64 | @as(u128, r[3]) << 96
    else
        clear;
    b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part1));
    b.field(p, 8, 56, @truncate(raw));
    p = b.op(p, .tile_rendering_mode_cfg);
    if (opts.clear_raw != null) {
        b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part2));
        b.field(p, 8, 56, @truncate(raw >> 56));
        p = b.op(p, .tile_rendering_mode_cfg);
        b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.clear_colors_part3));
        b.field(p, 8, 16, @truncate(raw >> 112));
        p = b.op(p, .tile_rendering_mode_cfg);
    }

    if (opts.clear_depth) |z| {
        b.field(p, 0, 4, @backingInt(cl.RenderModeCfg.zs_clear_values));
        b.field(p, 16, 32, @as(u32, @bitCast(z)));
        p = b.op(p, .tile_rendering_mode_cfg);
    }

    const store = struct {
        fn emit(bb: Builder, at: u32, ms: bool, out_format: u6) u32 {
            bb.field(at, 0, 4, 0); // colour buffer zero
            bb.field(at, 4, 3, @backingInt(cl.MemoryFormat.raster));
            // Four samples a pixel are folded back into one on the way out, which is what a
            // frame that multisampled only to smooth its edges asks for.
            if (ms) bb.field(at, 10, 2, @backingInt(cl.DecimateMode.four_x));
            bb.field(at, 12, 6, out_format);
            bb.field(at, 28, 20, width * outputBytesPerPixel(out_format)); // the stride, in bytes a row
            bb.field(at, 64, 32, bb.base + target);
            return bb.op(at, .store_tile_buffer_general);
        }
    }.emit;

    if (opts.load) {
        // The sub-list the core runs for each tile: the implicit coordinates it was given, this
        // tile's load, the branch into its own primitives, and the store that ends it. The order
        // is the chip's, not a choice -- the load has to be over before the drawing starts.
        var t = tile_list;
        t = b.op(t, .tile_coordinates_implicit);
        b.field(t, 0, 4, 0); // colour buffer zero
        b.field(t, 4, 3, @backingInt(cl.MemoryFormat.raster));
        b.field(t, 12, 6, 0); // RGBA8
        b.field(t, 28, 20, width * 4);
        b.field(t, 64, 32, base + load_src);
        t = b.op(t, .load_tile_buffer_general);
        t = b.op(t, .end_of_loads);
        if (opts.clear_in_tile_list) t = b.op(t, .clear_tile_buffers);
        t = b.op(t, .branch_to_implicit_tile_list);
        t = store(b, t, opts.multisample, opts.output_format);
        t = b.op(t, .end_of_tile_marker);
        const tile_list_end = b.op(t, .return_from_sub_list);

        b.field(p, 0, 32, base + tile_list);
        b.field(p, 32, 32, base + tile_list_end);
        p = b.op(p, .start_address_of_generic_tile_list);

        // How big a supertile is, which the frame chooses: one the size of the whole frame, so
        // that the single supertile below covers every tile. Both sizes go on the wire one less
        // than they are, and a frame that says nothing gets a supertile of one tile -- which
        // would draw the first tile of this frame and leave the other three untouched.
        b.field(p, 0, 8, across - 1);
        b.field(p, 8, 8, down - 1);
        b.field(p, 16, 8, 1); // the frame is one supertile across
        b.field(p, 24, 8, 1); // and one down
        p = b.op(p, .multicore_rendering_supertile_cfg);

        b.field(p, 0, 8, 0);
        b.field(p, 8, 8, 0);
        p = b.op(p, .supertile_coordinates);
    } else {
        // The store, either written out for each tile or written once in a sub-list that each
        // tile branches into. The chip stores whichever tile was named last, so one shared store
        // serves them all: what the branch has to get right is coming back for the next one.
        if (opts.store_via_branch) {
            const after = store(b, sub_list, opts.multisample, opts.output_format);
            _ = b.op(after, .return_from_sub_list);
        }
        const rows = if (opts.multisample) height / ms_tile_size else down;
        const cols = if (opts.multisample) width / ms_tile_size else across;
        for (0..rows) |row| {
            for (0..cols) |col| {
                b.field(p, 0, 12, @intCast(col));
                b.field(p, 12, 12, @intCast(row));
                p = b.op(p, .tile_coordinates);
                if (opts.store_via_branch) {
                    b.field(p, 0, 32, base + sub_list);
                    p = b.op(p, .branch_to_sub_list);
                } else {
                    p = store(b, p, opts.multisample, opts.output_format);
                }
            }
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
