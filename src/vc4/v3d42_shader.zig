//! The records a V3D 4.2 draw points at: where its three shaders are, where their uniforms are,
//! and where the vertex data they read lives.
//!
//! A VideoCore IV's control list carried this much the same way, but the records themselves are
//! different and in places mean the opposite. The clearest is that a V3D 4.2 shader record names
//! three shaders rather than two: a coordinate shader, which computes only the positions the
//! binner needs, and a vertex shader, which computes the positions *and* the varyings, are
//! separate programs here. A frame runs the cheap one to sort primitives into tiles and the
//! expensive one only for the tiles that are actually drawn, so a model that ran the wrong one
//! would get an answer -- the right positions, and no colours.
//!
//! The second is that a shader has no length. The record gives the code's address and nothing
//! else, so the end of a program has to be recognised rather than read: a V3D 4.2 shader ends
//! with a thread switch and two delay slots, which is what `programLength` looks for. Get that
//! wrong and a shader either stops early, missing the writes that were its whole point, or runs
//! on into whatever memory follows it.
//!
//! The layouts come from Mesa's `src/broadcom/cle/v3d_packet.xml` -- the `max_ver="42"` variant
//! of GL Shader State Record, V3D 7.1 having rearranged it.

const std = @import("std");
const qpu = @import("qpu42.zig");
const mmu = @import("v3d42_mmu.zig");

/// How long the record is. A driver allocates attribute records straight after it, so this is
/// also where the first of those begins.
pub const record_size = 36;

/// How long one attribute record is.
pub const attribute_record_size = 16;

/// One shader's address and the three flags that travel in the low bits of the same word -- the
/// code being eight-byte aligned, those bits are free, and the chip uses them rather than spend
/// another word.
pub const ShaderAddr = struct {
    code: u32,
    uniforms: u32,
    /// Whether four threads of it may run at once, which a shader with no thread switch cannot.
    four_way_threadable: bool,
    start_in_final_thread_section: bool,
    propagate_nans: bool,
};

/// What a draw says about itself, besides where its shaders are.
pub const ShaderRecord = struct {
    point_size_in_shaded_vertex_data: bool,
    enable_clipping: bool,
    fragment_shader_does_z_writes: bool,
    turn_off_early_z: bool,
    /// Whether to stop the rasteriser supplying a point's or a line's own coordinates as the
    /// first varyings a fragment shader reads. The bit says *disable*, so a record that sets
    /// nothing gets them -- and a shader compiled without them would read its own first varying
    /// out of the coordinate's place.
    disable_implicit_point_line_varyings: bool,
    /// How many varyings the fragment shader reads, which has to match what the vertex shader
    /// wrote: the two meet in a stream with nothing in it to say where one varying ends.
    number_of_varyings: u8,
    /// Where an attribute array that a draw does not supply reads from instead.
    default_attribute_values: u32,
    fragment: ShaderAddr,
    vertex: ShaderAddr,
    /// The cheap shader, run for every primitive so the binner can sort them into tiles. A
    /// VideoCore IV had no such thing.
    coordinate: ShaderAddr,
};

/// What a vertex attribute is and where to find it.
pub const AttributeRecord = struct {
    address: u32,
    /// One to four components, stored one less than it is.
    vec_size: u3,
    kind: AttributeType,
    signed: bool,
    normalized: bool,
    read_as_int: bool,
    /// How many of the components the coordinate shader reads, and how many the vertex shader
    /// does. They differ: a coordinate shader reads the position and nothing else, so an
    /// attribute may be read by one and not the other, and the VPM is packed accordingly.
    values_read_by_coordinate_shader: u4,
    values_read_by_vertex_shader: u4,
    instance_divisor: u16,
    stride: u32,
    maximum_index: u32,
};

pub const AttributeType = enum(u3) {
    half_float = 1,
    float = 2,
    fixed = 3,
    byte = 4,
    short = 5,
    int = 6,
    int2_10_10_10 = 7,
    _,
};

/// Takes apart the word a shader's address travels in. The compute dispatcher is given the same
/// word in a register rather than in a record, which is why this is separate from the read.
pub fn shaderAddrOf(w: u32, uniforms: u32) ShaderAddr {
    return .{
        // The address is the word with its three flag bits taken off, the code being aligned.
        .code = w & ~@as(u32, 7),
        .uniforms = uniforms,
        .four_way_threadable = w & 1 != 0,
        .start_in_final_thread_section = w & 2 != 0,
        .propagate_nans = w & 4 != 0,
    };
}

fn shaderAddrAt(m: *mmu.Mmu, code_word: u32, uniforms_word: u32) ShaderAddr {
    return shaderAddrOf(m.read32(code_word), m.read32(uniforms_word));
}

/// Reads the shader record a GL Shader State packet pointed at.
pub fn readRecord(m: *mmu.Mmu, addr: u32) ShaderRecord {
    const flags = m.read32(addr);
    return .{
        .point_size_in_shaded_vertex_data = flags & (1 << 0) != 0,
        .enable_clipping = flags & (1 << 1) != 0,
        .fragment_shader_does_z_writes = flags & (1 << 8) != 0,
        .turn_off_early_z = flags & (1 << 9) != 0,
        .disable_implicit_point_line_varyings = flags & (1 << 18) != 0,
        .number_of_varyings = @truncate(flags >> 24),
        .default_attribute_values = m.read32(addr + 8),
        .fragment = shaderAddrAt(m, addr + 12, addr + 16),
        .vertex = shaderAddrAt(m, addr + 20, addr + 24),
        .coordinate = shaderAddrAt(m, addr + 28, addr + 32),
    };
}

/// Reads the attribute record `index` of a draw, the records following the shader record.
pub fn readAttribute(m: *mmu.Mmu, record_addr: u32, index: u5) AttributeRecord {
    const p = record_addr + record_size + @as(u32, index) * attribute_record_size;
    const w = m.read32(p + 4);
    return .{
        .address = m.read32(p),
        .vec_size = @truncate(w & 3),
        .kind = @fromBackingInt(@intCast(@as(u3, @truncate((w >> 2) & 7)))),
        .signed = w & (1 << 5) != 0,
        .normalized = w & (1 << 6) != 0,
        .read_as_int = w & (1 << 7) != 0,
        .values_read_by_coordinate_shader = @truncate((w >> 8) & 0xf),
        .values_read_by_vertex_shader = @truncate((w >> 12) & 0xf),
        .instance_divisor = m.read16(p + 6),
        .stride = m.read32(p + 8),
        .maximum_index = m.read32(p + 12),
    };
}

/// How many components an attribute holds: the field is stored one less than it is, so that a
/// four-component attribute -- the commonest there is -- fits in two bits.
pub fn componentCount(a: AttributeRecord) u3 {
    return @as(u3, a.vec_size) + 1;
}

/// How many bytes one component of an attribute takes.
pub fn componentSize(k: AttributeType) u32 {
    return switch (k) {
        .byte => 1,
        .half_float, .short => 2,
        .float, .fixed, .int, .int2_10_10_10 => 4,
        _ => 4,
    };
}

/// Reads one component of one vertex of an attribute array, as a float in the register the
/// shader will see. The chip converts on the way into the VPM, so a shader reading a byte
/// attribute sees a float and never knows how it was stored.
pub fn attributeComponent(m: *mmu.Mmu, a: AttributeRecord, vertex: u32, component: u3) u32 {
    const size = componentSize(a.kind);
    const p = a.address +% vertex *% a.stride +% @as(u32, component) *% size;
    const raw = m.read32(p);
    return switch (a.kind) {
        .float => raw,
        .half_float => @bitCast(@as(f32, @floatCast(@as(f16, @bitCast(@as(u16, @truncate(raw))))))),
        // A fixed-point attribute is 16.16, so dividing by 65536 is the conversion.
        .fixed => @bitCast(@as(f32, @floatFromInt(@as(i32, @bitCast(raw)))) / 65536.0),
        .byte => byteOrShort(a, raw, 8),
        .short => byteOrShort(a, raw, 16),
        // An integer attribute read as an integer arrives unchanged; read as a float it is
        // converted, which is what a shader expecting a coordinate wants.
        .int => if (a.read_as_int)
            raw
        else if (a.signed)
            @bitCast(@as(f32, @floatFromInt(@as(i32, @bitCast(raw)))))
        else
            @bitCast(@as(f32, @floatFromInt(raw))),
        else => raw,
    };
}

/// Converts a byte or a short attribute component the way the chip does on its way into the
/// VPM: sign-extended if the record says it is signed, then made a float, then divided by its
/// own range if it is normalised -- which is how a colour stored as a byte reaches a shader as a
/// number between zero and one without the shader doing anything.
fn byteOrShort(a: AttributeRecord, raw: u32, comptime bits: u5) u32 {
    const mask: u32 = (@as(u32, 1) << bits) - 1;
    const bits_only = raw & mask;
    // Read as an integer, a byte is a byte: the word around it in memory is the next vertex's,
    // so the component's own bits are all the shader is given.
    if (a.read_as_int) return bits_only;
    const v: f32 = if (a.signed) blk: {
        const sign_bit = @as(u32, 1) << (bits - 1);
        const extended: i32 = if (bits_only & sign_bit != 0)
            @as(i32, @bitCast(bits_only | ~mask))
        else
            @intCast(bits_only);
        break :blk @floatFromInt(extended);
    } else @floatFromInt(bits_only);
    if (!a.normalized) return @bitCast(v);
    const scale: f32 = @floatFromInt(if (a.signed) (@as(u32, 1) << (bits - 1)) - 1 else mask);
    return @bitCast(v / scale);
}

/// How long the shader program at `addr` is, in instructions.
///
/// The record does not say, so the end has to be recognised: a V3D 4.2 shader finishes with a
/// thread switch and the two delay slots the switch takes to arrive, and a compiler fills those
/// with nothing. Stop at the thread switch itself and the writes in its delay slots are lost --
/// which for a fragment shader is the pixel.
pub fn programLength(m: *mmu.Mmu, addr: u32, limit: usize, start_in_final_section: bool) usize {
    // Whether the thread is in its last section, which is the whole of what decides a switch's
    // meaning: inside it a switch ends the program, outside it a switch yields and the shader
    // carries on. The record says which a shader starts in, and it is not a detail the driver can
    // leave out -- a vertex or coordinate shader has no switch but its end and so starts inside,
    // while a fragment shader switches threads before it writes the tile buffer and so starts
    // outside. Dazzle's own record comment records what happens to a fragment shader marked the
    // other way: it drew nothing, or hung the GPU.
    var in_final = start_in_final_section;
    var i: usize = 0;
    while (i < limit) : (i += 1) {
        const word = m.read64(addr +% @as(u32, @intCast(i * 8)));
        // Unmapped memory reads as zero, and zero is not an instruction, so a program that runs
        // off the end of what the table maps ends here rather than reading on into nothing.
        const d = qpu.decode(word) orelse return i;
        if (d != .alu or !d.alu.sig.thrsw) continue;
        // Two switches in a row are how a shader asks to enter its last thread section, which is
        // what locks the scoreboard on this chip. The pair is not an ending and the two
        // instructions after it are its delay slots.
        if (isThrsw(m, addr, i + 1)) {
            in_final = true;
            i += 3;
            continue;
        }
        // Outside the last section a switch yields, which is how a shader covers the latency of a
        // texture lookup it has asked for. It is written exactly as an ending is -- a switch and
        // two idle delay slots -- so nothing about the instructions themselves tells the two
        // apart, and reading this one as an ending stops the shader at its first texture read,
        // before it has worked out any colour to write.
        if (!in_final) {
            i += 2;
            continue;
        }
        if (i + 2 >= limit) return limit;
        return i + 3;
    }
    return limit;
}

fn isThrsw(m: *mmu.Mmu, addr: u32, index: usize) bool {
    const word = m.read64(addr +% @as(u32, @intCast(index * 8)));
    const d = qpu.decode(word) orelse return false;
    return d == .alu and d.alu.sig.thrsw;
}

/// Reads the program at `addr` into `out`, returning the part of it that is the program; null if
/// `out` is too small for it.
pub fn readProgram(m: *mmu.Mmu, addr: ShaderAddr, out: []qpu.Inst) ?[]const qpu.Inst {
    const len = programLength(m, addr.code, out.len + 1, addr.start_in_final_thread_section);
    if (len > out.len) return null;
    for (out[0..len], 0..) |*inst, i| {
        inst.* = m.read64(addr.code +% @as(u32, @intCast(i * 8)));
    }
    return out[0..len];
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

fn put32(ram: []u8, at: u32, v: u32) void {
    std.mem.writeInt(u32, ram[at..][0..4], v, .little);
}

/// A view of memory with the MMU off, where an address a record carries is the address the test
/// wrote it at. What the table does with one is `v3d42_mmu.zig`'s business, not these tests'.
fn flat(ram: []u8) mmu.Mmu {
    return .{ .ram = ram };
}

test "a record names three shaders, not two" {
    // The coordinate shader is the thing a VideoCore IV did not have: a cheap program that
    // computes only the positions the binner needs. Reading the vertex shader's address where
    // the coordinate shader's belongs gives a frame the right positions and no colours, which
    // is a far quieter failure than a crash.
    var ram: [256]u8 = @splat(0);
    var m = flat(&ram);
    put32(&ram, 0, 0x0100_0002); // 1 varying... no: the count is the top byte
    put32(&ram, 0, (3 << 24) | (1 << 1)); // three varyings, clipping on
    put32(&ram, 8, 0x0000_2000); // default attribute values
    put32(&ram, 12, 0x0000_3000 | 1); // fragment code, four-way threadable
    put32(&ram, 16, 0x0000_3100); // fragment uniforms
    put32(&ram, 20, 0x0000_3200); // vertex code
    put32(&ram, 24, 0x0000_3300);
    put32(&ram, 28, 0x0000_3400 | 2); // coordinate code, final thread section
    put32(&ram, 32, 0x0000_3500);

    const r = readRecord(&m, 0);
    try testing.expectEqual(@as(u8, 3), r.number_of_varyings);
    try testing.expect(r.enable_clipping);
    try testing.expectEqual(@as(u32, 0x3000), r.fragment.code);
    try testing.expect(r.fragment.four_way_threadable);
    try testing.expectEqual(@as(u32, 0x3100), r.fragment.uniforms);
    try testing.expectEqual(@as(u32, 0x3200), r.vertex.code);
    // The three that matter are all different addresses, and the coordinate shader is its own
    try testing.expectEqual(@as(u32, 0x3400), r.coordinate.code);
    try testing.expect(r.coordinate.start_in_final_thread_section);
    try testing.expect(!r.coordinate.four_way_threadable);
    try testing.expectEqual(@as(u32, 0x3500), r.coordinate.uniforms);
}

test "an attribute says separately what each shader reads of it" {
    // A coordinate shader reads the position and nothing else, so an attribute may be read by
    // the vertex shader alone. The two counts are what pack the VPM, and swapping them hands a
    // coordinate shader a colour and a vertex shader nothing.
    var ram: [256]u8 = @splat(0);
    var m = flat(&ram);
    put32(&ram, record_size + 0, 0x0000_8000);
    put32(&ram, record_size + 4, 3 | // four components
        (@as(u32, @backingInt(AttributeType.float)) << 2) |
        (2 << 8) | // two read by the coordinate shader
        (4 << 12)); // four by the vertex shader
    put32(&ram, record_size + 8, 16); // the stride
    put32(&ram, record_size + 12, 99);

    const a = readAttribute(&m, 0, 0);
    try testing.expectEqual(@as(u32, 0x8000), a.address);
    try testing.expectEqual(@as(u3, 4), componentCount(a));
    try testing.expectEqual(AttributeType.float, a.kind);
    try testing.expectEqual(@as(u4, 2), a.values_read_by_coordinate_shader);
    try testing.expectEqual(@as(u4, 4), a.values_read_by_vertex_shader);
    try testing.expectEqual(@as(u32, 16), a.stride);
    try testing.expectEqual(@as(u32, 99), a.maximum_index);
}

test "a vertex is read at its stride, and converted on the way in" {
    // The chip converts an attribute into a float as it loads it, so a shader reading a colour
    // stored as a normalised byte sees a number between zero and one and never knows.
    var ram: [512]u8 = @splat(0);
    var m = flat(&ram);
    put32(&ram, record_size + 0, 128); // the array
    put32(&ram, record_size + 4, 1 | (@as(u32, @backingInt(AttributeType.float)) << 2));
    put32(&ram, record_size + 8, 8); // two floats a vertex
    put32(&ram, 128 + 0, @bitCast(@as(f32, 1.0)));
    put32(&ram, 128 + 4, @bitCast(@as(f32, 2.0)));
    put32(&ram, 128 + 8, @bitCast(@as(f32, 3.0))); // the second vertex
    put32(&ram, 128 + 12, @bitCast(@as(f32, 4.0)));

    const a = readAttribute(&m, 0, 0);
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(attributeComponent(&m, a, 0, 0))));
    try testing.expectEqual(@as(f32, 2.0), @as(f32, @bitCast(attributeComponent(&m, a, 0, 1))));
    try testing.expectEqual(@as(f32, 3.0), @as(f32, @bitCast(attributeComponent(&m, a, 1, 0))));

    // The same array read as normalised bytes: 255 becomes 1.0, not 255.0
    var b = a;
    b.kind = .byte;
    b.normalized = true;
    b.stride = 1;
    ram[200] = 255;
    ram[201] = 128;
    b.address = 200;
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(attributeComponent(&m, b, 0, 0))));
    try testing.expectApproxEqAbs(@as(f32, 128.0 / 255.0), @as(f32, @bitCast(attributeComponent(&m, b, 1, 0))), 1e-6);

    // And read as an integer instead, which a shader asks for when it wants the bits
    b.read_as_int = true;
    try testing.expectEqual(@as(u32, 255), attributeComponent(&m, b, 0, 0));
}

test "a shader ends at its thread switch's delay slots, not at the switch" {
    // The record gives a shader's address and not its length, so the end has to be recognised.
    // Stopping at the thread switch itself drops the two instructions after it -- and a
    // compiler puts the shader's last writes there as often as not.
    var ram: [512]u8 = @splat(0);
    var m = flat(&ram);
    const code = [_]qpu.Inst{
        qpu.encode(.{ .op_add = .eidx, .add_waddr = qpu.W.r0, .add_magic = true, .op_mul = .nop }).?,
        qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?,
        qpu.nop(),
        qpu.nop(),
        // What follows the program, which is not part of it
        qpu.encode(.{ .op_add = .add, .add_waddr = 3, .add_magic = false, .op_mul = .nop }).?,
    };
    for (code, 0..) |inst, i| std.mem.writeInt(u64, ram[64 + i * 8 ..][0..8], inst, .little);

    try testing.expectEqual(@as(usize, 4), programLength(&m, 64, 64, true));

    var buf: [8]qpu.Inst = undefined;
    const read = readProgram(&m, .{
        .code = 64,
        .uniforms = 0,
        .four_way_threadable = false,
        .start_in_final_thread_section = true,
        .propagate_nans = false,
    }, &buf).?;
    try testing.expectEqual(@as(usize, 4), read.len);
    try testing.expectEqual(code[3], read[3]);
}

test "a fragment shader waits for its texture, locks, then ends, and all of it is the program" {
    // The shape a real driver emits, and the reason the end cannot be recognised from the
    // instructions alone: the wait and the ending are written identically, a switch and two idle
    // slots. What tells them apart is which thread section the shader is in, and a fragment
    // shader starts outside it. Reading the wait as the ending stops the shader at its first
    // texture read, with no colour worked out and none written.
    var ram: [512]u8 = @splat(0);
    var m = flat(&ram);
    const thrsw = qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?;
    const code = [_]qpu.Inst{
        qpu.encode(.{ .sig = .{ .ldtmu = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop }).?,
        thrsw, // waiting for that lookup, outside the last section
        qpu.nop(),
        qpu.nop(),
        thrsw, // and the pair that enters the last section, locking the scoreboard
        thrsw,
        qpu.nop(),
        qpu.nop(),
        // the colour, which everything above exists to get to
        qpu.encode(.{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlb, .mul_magic = true }).?,
        thrsw, // and now an ending, being inside the last section
        qpu.nop(),
        qpu.nop(),
        // What follows the program, which is not part of it
        qpu.encode(.{ .op_add = .add, .add_waddr = 3, .add_magic = false, .op_mul = .nop }).?,
    };
    for (code, 0..) |inst, i| std.mem.writeInt(u64, ram[64 + i * 8 ..][0..8], inst, .little);

    try testing.expectEqual(@as(usize, 12), programLength(&m, 64, 64, false));
}

test "a thread switch in the middle of a shader is not its end" {
    // A threaded shader switches so that the other thread can run while this one waits for the
    // texture unit. That switch carries work after it, and a model that took it for the end
    // would run half a shader and write half a pixel.
    var ram: [512]u8 = @splat(0);
    var m = flat(&ram);
    const code = [_]qpu.Inst{
        qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?,
        qpu.encode(.{ .op_add = .eidx, .add_waddr = qpu.W.r0, .add_magic = true, .op_mul = .nop }).?,
        qpu.nop(),
        qpu.encode(.{ .op_add = .add, .add_a = .{ .mux = .r0 }, .add_b = .{ .mux = .r0 }, .add_waddr = qpu.W.vpm, .add_magic = true, .op_mul = .nop }).?,
        qpu.encode(.{ .sig = .{ .thrsw = true }, .op_mul = .nop }).?,
        qpu.nop(),
        qpu.nop(),
    };
    for (code, 0..) |inst, i| std.mem.writeInt(u64, ram[64 + i * 8 ..][0..8], inst, .little);
    try testing.expectEqual(@as(usize, 7), programLength(&m, 64, 64, false));
}
