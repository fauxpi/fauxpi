//! Running a V3D 4.2 shader: sixteen lanes of it, an instruction at a time.
//!
//! The machine is the one `qpu_sim.zig` already runs for a VideoCore IV -- sixteen lanes of
//! 32-bit SIMD, six accumulators, a register file, a stack of condition flags, a VPM on one side
//! and a tile buffer on the other -- so the lane masking, the float format and the
//! special-function approximations are imported from there rather than written twice. What is
//! different is everything the instruction set says, and that lives here.
//!
//! The clearest difference is how a shader gets its data. On a VideoCore IV a uniform arrived by
//! reading a register and a varying by reading another, each read quietly advancing a stream
//! behind it, so the streams moved whether the shader meant them to or not. Here the instruction
//! asks: `ldunif` takes the next uniform, `ldvary` the next varying, `ldtmu` the texture unit's
//! answer, and each names where the value lands. Nothing advances unasked.
//!
//! There are two uniform streams, not one. `ldunif` takes the next word of the stream the driver
//! wrote, whose order the compiler fixed; `ldunifa` takes the word at an address the shader put
//! in `unifa` and moves that address on four bytes. The second is how a shader reads a uniform
//! whose index it only works out as it runs -- an array, or a uniform block -- and it reaches
//! memory rather than the stream. The two keep their own places, so a shader can read from both.
//!
//! The second difference is the register file. A VideoCore IV had two files of thirty-two, and
//! which one an operand came from was part of the operand. Here there is one flat space of
//! sixty-four write addresses, and a flag on each slot chooses between the register file and the
//! hardware beyond it: the tile buffer, the texture unit, the VPM and the special-function unit.
//! A write to address 7 is a pixel or a register depending on one bit.
//!
//! **What is not here.** The operations a shader compiler actually emits are executed; the rest
//! of the instruction set decodes (see `qpu42.zig`) and then stops with `error.Unimplemented`
//! rather than computing something plausible. Left out: lane rotation, branching with a link,
//! barriers and semaphores, and the second thread. A shader that uses one says so rather than
//! drawing something wrong. The texture unit is here, but only the lookups `v3d42_texture.zig`
//! can answer, and of the things its third configuration word can ask for only the automatic
//! level of detail being switched off; a gather, a `textureGrad` or a level query is refused.
//!
//! Lane rotation is left out for a different reason from the rest. The chip has the signal and
//! this model decodes it, but how the instruction says *how far* to rotate is written down
//! nowhere available: Mesa carries the flag and never emits one, the add-slot rotate operations
//! belong to a later chip, and the kernel has no shader compiler in it. The VideoCore IV's
//! simulator does rotate -- `qpu_sim.zig` has the arithmetic, by r5 or by a small immediate --
//! so the shape of the answer is probably the same here. Probably is not enough to shuffle a
//! shader's lanes on, and a wrong rotation is silent, so this one waits for the encoding.
//!
//! `fdx` and `fdy` work only because `v3d42_draw.zig` shades in quads: they read the pixel next
//! door, so the sixteen lanes are four quads of four neighbouring pixels, helper invocations
//! included. Lane 0 and 1 are side by side and lane 2 is below lane 0. A fragment batch filled
//! in the order a rasteriser happened to find pixels would make them read a stranger.

const std = @import("std");
const qpu = @import("qpu42.zig");
const sim = @import("qpu_sim.zig");
const mmu = @import("v3d42_mmu.zig");
const tex = @import("v3d42_texture.zig");

pub const lanes = sim.lanes;
pub const Vec = sim.Vec;

pub fn splat(v: u32) Vec {
    return sim.splat(v);
}

pub fn splatF(v: f32) Vec {
    return sim.splatF(v);
}

/// The most words a shader may hand to the VPM in one run, which is more than any vertex needs:
/// a position, a depth, a reciprocal and a varying apiece.
pub const max_vpm_out = 64;

pub const Error = error{
    /// An instruction the chip defines that this model does not run (see the note above).
    Unimplemented,
    NoUnifaMemory,
    /// A word that is no instruction at all.
    BadInstruction,
    /// The program ran longer than it was allowed, which for a shader means it never ended.
    TooManySteps,
    /// It asked for more of a stream than it was given.
    OutOfUniforms,
    OutOfVaryings,
    OutOfVpm,
    /// It read the texture unit's answer without having asked a question, or asked for more
    /// words of one than the configuration said would come back.
    OutOfTextureData,
    /// It sampled a texture while the unit had no memory to read: a shader run on its own, with
    /// no page table behind it, cannot do the one thing that reaches outside itself.
    NoTextureMemory,
    /// The texture unit was told to look something up before it was told what, which on real
    /// hardware samples whatever the last job left in the configuration registers.
    TmuNotConfigured,
    /// It wrote more words of colour than any specifier can describe.
    TooManyTlbWords,
    /// It wrote more to the VPM than `max_vpm_out` holds.
    VpmOverflow,
};

/// Everything a shader reads that is not in its own registers. Plain data, as the VideoCore IV's
/// `Env` is, so that a caller assembles one and nothing calls back into it.
pub const Env = struct {
    /// The uniform stream, in the order the shader record points at it. A caller slices it out
    /// of the guest's own memory, where a word is four bytes but a byte slice promises nothing,
    /// so it is read a byte at a time rather than requiring an alignment the guest never gave.
    uniforms: []align(1) const u32 = &.{},
    /// One entry a varying, already interpolated for each lane: what `ldvary` hands over.
    varyings: []const Vec = &.{},
    /// The constant term of each varying, which `ldvary` leaves in r5 for the shader to add.
    varying_consts: []const Vec = &.{},
    /// Whether this is a fragment shader, whose thread starts with three values already in the
    /// register file rather than reading them: a VideoCore IV handed those over in accumulators,
    /// a VideoCore VI in registers 0, 1 and 2, and a shader that found them anywhere else would
    /// interpolate every varying against whatever happened to be there.
    fragment: bool = false,
    /// The fragment's W at the pixel's centre, which a shader multiplies a varying by. Register 0.
    frag_w: Vec = splatF(1.0),
    /// The same at the covered samples' centroid, which a multisampled frame interpolates
    /// against instead. Register 1.
    frag_centroid_w: Vec = splatF(1.0),
    /// The fragment's depth as the rasteriser interpolated it. Register 2.
    frag_z: Vec = splatF(0.0),
    /// The vertex data a coordinate or vertex shader reads, a word an entry.
    vpm_in: []const Vec = &.{},
    /// What the tile buffer already holds, which a blending shader reads: one entry a word, in
    /// the order the loads answer. A shader blending four channels of half float reads two, red
    /// and green in the first and blue and alpha in the second, the earlier channel in the low
    /// half -- the same arrangement a write uses, which is no coincidence.
    ///
    /// Empty means a frame that supplies nothing, and a load then answers nought: a driver that
    /// blends in the shader rather than in the fixed-function unit would read its destination as
    /// black, which is why leaving this unset looks like a working GPU drawing the wrong picture.
    tlb_color_in: []const Vec = &.{},
    /// Which samples each lane covers, as `msf` reports it.
    ms_mask: Vec = splat(0xf),
    /// Whether this is a compute shader, whose thread starts with the dispatcher's payload in
    /// register-file words 0 and 2 -- the same place a fragment shader finds its own.
    compute: bool = false,
    /// That payload: the work group each lane is in, and where in it the lane lies. A compute
    /// shader reads these first thing, so a model that left them at zero would run every
    /// invocation of a thousand as invocation zero of work group zero.
    cs_payload: [2]Vec = @splat(@as(Vec, @splat(0))),
    /// Which lanes are really doing work. A batch at the end of a dispatch may be part empty,
    /// and the chip disables the lanes beyond the end rather than letting them run: a lane left
    /// live there would store a word for an invocation the application never asked for.
    active_lanes: u16 = 0xffff,
    /// The core's own address space, which the texture unit reads the texture and sampler
    /// records and the texels themselves out of. A texture lookup is the one thing a shader does
    /// that reaches past its registers and the streams it was handed, so a shader run without
    /// this fails on the lookup rather than sampling whatever lies at address zero.
    memory: ?*mmu.Mmu = null,
    /// Where the program sits, for a branch that names an absolute target.
    code_addr: u32 = 0,
    max_steps: usize = 1 << 20,
};

pub const Result = struct {
    vpm_out: [max_vpm_out]Vec = undefined,
    vpm_out_len: usize = 0,
    /// What the shader wrote to the tile buffer, word by word as it wrote them. A colour is
    /// rarely one word: a shader writing to an 8-bit target packs its four channels into two
    /// words of half floats, which is what `vfpack` is for.
    tlb: [4]Vec = @splat(@as(Vec, @splat(0))),
    tlb_len: u8 = 0,
    /// The eight-bit specifier saying what those words mean -- their type, how many channels,
    /// and which render target. The hardware keeps a register of four of these, preloaded with
    /// 0xffffffff, and shifts one off the bottom per write; 0xff is an ordinary four-channel
    /// half-float write to render target zero, so that is what a shader gets if it says nothing.
    tlb_conf: u8 = 0xff,
    /// Which lanes actually wrote. A condition on the write keeps a lane's pixel as it was
    /// rather than painting it, which is what a discarded fragment needs.
    tlb_mask: u16 = 0,
    uniforms_read: usize = 0,
    varyings_read: usize = 0,
    vpm_words_read: usize = 0,
    /// How many texture lookups the unit answered, and how many words of them the shader read.
    texture_lookups: usize = 0,
    texture_words_read: usize = 0,
    /// How many plain memory accesses the unit made, which is what says a compute shader did
    /// anything at all.
    memory_loads: usize = 0,
    /// How many words a shader read back out of the tile buffer.
    tlb_loads: usize = 0,
    memory_stores: usize = 0,
    /// How many words the shader took from the uniform-address stream.
    unifa_words_read: usize = 0,
    instructions: usize = 0,

    pub fn vpmOut(self: *const Result) []const Vec {
        return self.vpm_out[0..self.vpm_out_len];
    }
};

fn f(v: u32) f32 {
    return @bitCast(v);
}

fn u(v: f32) u32 {
    return @bitCast(v);
}

/// The texture unit as a shader drives it.
///
/// The order is the chip's, and it is not the order a reader expects. A `wrtmuc` signal pushes
/// the instruction's own uniform into the configuration queue, parameter 0 first; a write to
/// `tmut` or `tmur` only latches a coordinate; and the lookup itself happens on the write to
/// `tmus` or one of its variants, which is why that write is called retiring. A model that
/// sampled on the first write it saw would sample before it had been told what to sample, and a
/// shader whose coordinates arrive after its S would sample the wrong texel without complaint.
const Tmu = struct {
    /// Parameters 0, 1 and 2, in the order `wrtmuc` pushed them.
    cfg: [3]u32 = @splat(0),
    cfg_len: u8 = 0,
    /// The coordinates latched since the last lookup. S arrives with the retiring write itself.
    t: Vec = splat(0),
    r: Vec = splat(0),
    /// The level of detail a shader asked for, where it asked. A `textureLod` latches this and
    /// then retires through `tmuslod`, which is how an explicit level reaches the unit.
    l: Vec = splat(0),
    /// Words a shader pushed to `tmud`, waiting for the address that retires them. A general
    /// access with nothing here is a load and one with something here is a store: the unit is
    /// told which by what it was given, not by a bit.
    data: [4]Vec = @splat(@as(Vec, @splat(0))),
    data_len: u8 = 0,
    /// What the last lookup left for `ldtmu`, and how much of it has been taken.
    out: [4]Vec = @splat(@as(Vec, @splat(0))),
    out_len: u8 = 0,
    out_read: u8 = 0,
};

/// The machine's state for one run.
const State = struct {
    /// The sixty-four registers, each sixteen lanes wide.
    rf: [64]Vec = @splat(@as(Vec, @splat(0))),
    /// The six accumulators. r4 is where the special-function unit leaves its answers and r5
    /// where `ldunif` leaves a uniform, so neither is quite an ordinary register.
    acc: [6]Vec = @splat(@as(Vec, @splat(0))),
    /// The two condition flags, a bit a lane. A `push` moves A into B and computes a new A,
    /// which is what makes them a stack two deep rather than a pair.
    flag_a: u16 = 0,
    flag_b: u16 = 0,
    /// What the special-function unit was asked for, which arrives in r4 one instruction later.
    sfu_pending: ?Vec = null,

    tmu: Tmu = .{},
    /// How far into the uniform stream the shader has read. It lives here rather than in `run`
    /// because a tile-buffer write with configuration spends one, and that happens inside the
    /// write rather than at a signal.
    uniform_idx: usize = 0,
    /// Where the *other* uniform stream is reading. A shader puts an address in `unifa` and
    /// every `ldunifa` after it takes the word there and moves on four bytes, which is how a
    /// shader reads a uniform whose index it only works out as it runs -- an array, or a
    /// uniform block. Unlike `ldunif` this reaches memory, and the address is the same in every
    /// lane, the whole point being that the words come back in order rather than per lane.
    unifa: u32 = 0,

    env: *const Env,
    out: *Result,

    /// Reads one operand. A small immediate belongs to a register-file address, not to a slot:
    /// `small_imm_b` says that `raddr_b` holds a constant, so every operand reading through B
    /// gets that constant -- in either slot, and in both at once. A model that tied the flag to
    /// one operand instead would hand the other a register that was never written.
    fn read(self: *State, m: qpu.Mux, a: qpu.Alu) Vec {
        return switch (m) {
            .r0, .r1, .r2, .r3, .r4, .r5 => self.acc[@backingInt(m)],
            .a => if (a.sig.small_imm_a) splat(qpu.smallImm(a.raddr_a)) else self.rf[a.raddr_a],
            // One of the forty-eight constants the chip can name in six bits, which is how a
            // shader gets a small number without spending a uniform on it.
            .b => if (a.sig.small_imm_b) splat(qpu.smallImm(a.raddr_b)) else self.rf[a.raddr_b],
        };
    }
};

/// What an operation makes of the bits it is given, which decides what the unpack modes mean.
/// The same three-bit field says "take the low half" to a 32-bit operation and "put the low half
/// in both halves" to a vector one, so the operation has to be known before the field can be
/// read at all.
const OperandKind = enum {
    /// One 32-bit float.
    float,
    /// One 32-bit integer, which the float-only modes leave alone.
    integer,
    /// Two 16-bit floats in one register, which a vector operation works on as a pair.
    pair,
};

/// Rearranges a vector operation's operand. The result is still a pair of half floats, not a
/// widened one: these operations do their arithmetic 16 bits at a time, which is the whole point
/// of them, and a model that widened here would compute in single precision and round at the end.
fn unpackPair(v: Vec, how: qpu.InputUnpack) Error!Vec {
    return switch (how) {
        .none => v,
        // The register holds one 32-bit float, not a pair: narrow it and use it for both halves,
        // which is how a shader scales a pair by a single value.
        .replicate_32f_16 => blk: {
            var out: Vec = undefined;
            for (0..lanes) |i| {
                const h: u16 = @bitCast(@as(f16, @floatCast(f(v[i]))));
                out[i] = @as(u32, h) | @as(u32, h) << 16;
            }
            break :blk out;
        },
        .replicate_l_16, .replicate_h_16 => blk: {
            var out: Vec = undefined;
            for (0..lanes) |i| {
                const h: u16 = @truncate(if (how == .replicate_l_16) v[i] else v[i] >> 16);
                out[i] = @as(u32, h) | @as(u32, h) << 16;
            }
            break :blk out;
        },
        .swap_16 => blk: {
            var out: Vec = undefined;
            for (0..lanes) |i| out[i] = v[i] >> 16 | v[i] << 16;
            break :blk out;
        },
        // `abs`, `l` and `h` belong to the 32-bit operations and the encoding cannot put one here.
        else => error.Unimplemented,
    };
}

fn unpackOperand(v: Vec, how: qpu.InputUnpack, kind: OperandKind) Error!Vec {
    if (kind == .pair) return unpackPair(v, how);
    return switch (how) {
        .none => v,
        .abs => blk: {
            if (kind != .float) break :blk v;
            var out: Vec = undefined;
            for (0..lanes) |i| out[i] = v[i] & 0x7fff_ffff;
            break :blk out;
        },
        // Widen a 16-bit float from one half of the register. A compiler uses these to keep two
        // values in one register, which costs nothing until something has to read them.
        .l, .h => blk: {
            var out: Vec = undefined;
            for (0..lanes) |i| {
                const half: u16 = @truncate(if (how == .l) v[i] else v[i] >> 16);
                out[i] = u(@floatCast(@as(f16, @bitCast(half))));
            }
            break :blk out;
        },
        else => error.Unimplemented,
    };
}

fn packResult(old: Vec, new: Vec, how: qpu.OutputPack) Error!Vec {
    return switch (how) {
        .none => new,
        .l, .h => blk: {
            var out = old;
            for (0..lanes) |i| {
                const half: u16 = @bitCast(@as(f16, @floatCast(f(new[i]))));
                out[i] = if (how == .l)
                    (old[i] & 0xffff_0000) | half
                else
                    (old[i] & 0x0000_ffff) | (@as(u32, half) << 16);
            }
            break :blk out;
        },
        _ => error.Unimplemented,
    };
}

/// Whether an operation reads its operands as floats, which decides what `abs` means and whether
/// a zero operand is a zero or a positive zero.
fn halfLow(v: u32) f16 {
    return @bitCast(@as(u16, @truncate(v)));
}

fn halfHigh(v: u32) f16 {
    return @bitCast(@as(u16, @truncate(v >> 16)));
}

/// Puts two half floats back together, the first in the low bits. Every vector operation ends
/// here, and so does `vfpack`.
fn pairOf(lo: f16, hi: f16) u32 {
    const l: u16 = @bitCast(lo);
    const h: u16 = @bitCast(hi);
    return @as(u32, l) | @as(u32, h) << 16;
}

fn addOperandKind(op: qpu.AddOp) OperandKind {
    return switch (op) {
        // The vector operations, which work on two half floats at once.
        .vfmin, .vfmax => .pair,
        // `vfpack` is the one that crosses between: it reads two ordinary 32-bit floats and
        // writes the pair, which is how a pair gets made in the first place.
        .fadd, .faddnf, .fsub, .fmin, .fmax, .fcmp, .ffloor, .fceil, .fround, .ftrunc, .fdx, .fdy, .ftoin, .ftoiz, .ftouz, .ftoc, .recip, .rsqrt, .rsqrt2, .exp, .log, .sin, .vfpack => .float,
        else => .integer,
    };
}

fn mulOperandKind(op: qpu.MulOp) OperandKind {
    return switch (op) {
        // Only the A operand of a vector multiply is a pair as far as the encoding goes, but B is
        // one too: the multiply is halfwise, and B's unpack field is simply not there to use.
        .vfmul => .pair,
        .fmul, .fmov => .float,
        else => .integer,
    };
}

/// Which lanes a condition lets through.
fn condMask(c: qpu.Cond, s: *const State) u16 {
    const by_cond: u16 = switch (c) {
        .none => 0xffff,
        .ifa => s.flag_a,
        .ifna => ~s.flag_a,
        .ifb => s.flag_b,
        .ifnb => ~s.flag_b,
        _ => 0,
    };
    // A disabled lane writes nothing, whatever the condition says: the two are and-ed, not one
    // or the other, so an unconditional write in a part-empty batch still misses the dead lanes.
    return by_cond & s.env.active_lanes;
}

fn mergeLanes(old: Vec, new: Vec, mask: u16) Vec {
    var out = old;
    for (0..lanes) |i| {
        if (mask & (@as(u16, 1) << @intCast(i)) != 0) out[i] = new[i];
    }
    return out;
}

/// How an update combines the flags already there with what this result tests for.
///
/// A push replaces the flags and keeps the old ones as a second set; an update narrows the set
/// in place, which is how a compiler writes a condition inside a condition. The names say the
/// combination: `and` keeps the lanes the old flags had and this test also sets, `nor` keeps the
/// lanes neither had, and the `n` after either of those inverts the test first. So an `if` inside
/// an `if` is an `andz`, and the `else` of it an `andnz` -- a model that pushed instead would let
/// the inner condition run in lanes the outer one had already turned off.
fn updateMask(uf: qpu.Uf, old: u16, v: Vec, carry: u16) Error!u16 {
    const test_mask = switch (uf) {
        .none => return old,
        .andz, .andnz, .nornz, .norz => pushMask(.pushz, v, carry),
        .andn, .andnn, .nornn, .norn => pushMask(.pushn, v, carry),
        .andc, .andnc, .nornc, .norc => pushMask(.pushc, v, carry),
        _ => return error.Unimplemented,
    };
    // The `n` forms test the opposite of what they name, which is the one thing to get right
    // here: `andnz` keeps the live lanes whose result was *not* zero.
    const t = switch (uf) {
        .andnz, .nornz, .andnn, .nornn, .andnc, .nornc => ~test_mask,
        else => test_mask,
    };
    return switch (uf) {
        .andz, .andnz, .andn, .andnn, .andc, .andnc => old & t,
        else => ~(old | t),
    };
}

/// What a push tests for: the result's zero, its sign, or the carry the operation produced.
fn pushMask(p: qpu.Pf, v: Vec, carry: u16) u16 {
    var m: u16 = 0;
    for (0..lanes) |i| {
        const set = switch (p) {
            .none => false,
            .pushz => v[i] == 0,
            .pushn => v[i] & 0x8000_0000 != 0,
            .pushc => carry & (@as(u16, 1) << @intCast(i)) != 0,
        };
        if (set) m |= @as(u16, 1) << @intCast(i);
    }
    return m;
}

/// Runs the add slot, returning its result and the carry it produced. A carry is only ever
/// looked at by a `pushc` in the same instruction, so it is returned rather than kept.
fn runAdd(s: *State, a: qpu.Alu, va: Vec, vb: Vec) Error!struct { Vec, u16 } {
    var out: Vec = splat(0);
    var carry: u16 = 0;
    switch (a.op_add) {
        .nop => {},
        .add => for (0..lanes) |i| {
            const r = @as(u64, va[i]) + vb[i];
            out[i] = @truncate(r);
            if (r > 0xffff_ffff) carry |= @as(u16, 1) << @intCast(i);
        },
        .sub => for (0..lanes) |i| {
            out[i] = va[i] -% vb[i];
            if (va[i] < vb[i]) carry |= @as(u16, 1) << @intCast(i);
        },
        // Two 32-bit floats become one register's worth of halves, the A operand in the low
        // bits. This is how a fragment shader turns a colour into what the tile buffer takes,
        // and how any pair is made at all.
        .vfpack => for (0..lanes) |i| {
            out[i] = pairOf(@floatCast(f(va[i])), @floatCast(f(vb[i])));
        },
        // The same arithmetic as `fmin` and `fmax`, twice over and sixteen bits at a time: the
        // chip's way of doing twice the work for a shader that can spare the precision.
        .vfmin, .vfmax => for (0..lanes) |i| {
            const pick = struct {
                fn f(op: qpu.AddOp, x: f16, y: f16) f16 {
                    return if (op == .vfmin) @min(x, y) else @max(x, y);
                }
            }.f;
            out[i] = pairOf(
                pick(a.op_add, halfLow(va[i]), halfLow(vb[i])),
                pick(a.op_add, halfHigh(va[i]), halfHigh(vb[i])),
            );
        },
        .fadd, .faddnf => for (0..lanes) |i| {
            out[i] = u(f(va[i]) + f(vb[i]));
        },
        .fsub => for (0..lanes) |i| {
            out[i] = u(f(va[i]) - f(vb[i]));
        },
        .fmin => for (0..lanes) |i| {
            out[i] = if (f(va[i]) < f(vb[i])) va[i] else vb[i];
        },
        .fmax => for (0..lanes) |i| {
            out[i] = if (f(va[i]) > f(vb[i])) va[i] else vb[i];
        },
        .min => for (0..lanes) |i| {
            out[i] = @bitCast(@min(@as(i32, @bitCast(va[i])), @as(i32, @bitCast(vb[i]))));
        },
        .max => for (0..lanes) |i| {
            out[i] = @bitCast(@max(@as(i32, @bitCast(va[i])), @as(i32, @bitCast(vb[i]))));
        },
        .umin => for (0..lanes) |i| {
            out[i] = @min(va[i], vb[i]);
        },
        .umax => for (0..lanes) |i| {
            out[i] = @max(va[i], vb[i]);
        },
        // The shift amount is taken modulo 32, as the hardware does, so a shift by the register's
        // own width is a shift by nothing rather than undefined.
        .shl => for (0..lanes) |i| {
            out[i] = va[i] << @intCast(vb[i] & 31);
        },
        .shr => for (0..lanes) |i| {
            out[i] = va[i] >> @intCast(vb[i] & 31);
        },
        .asr => for (0..lanes) |i| {
            out[i] = @bitCast(@as(i32, @bitCast(va[i])) >> @intCast(vb[i] & 31));
        },
        .ror => for (0..lanes) |i| {
            out[i] = std.math.rotr(u32, va[i], vb[i] & 31);
        },
        .band => for (0..lanes) |i| {
            out[i] = va[i] & vb[i];
        },
        .bor => for (0..lanes) |i| {
            out[i] = va[i] | vb[i];
        },
        .bxor => for (0..lanes) |i| {
            out[i] = va[i] ^ vb[i];
        },
        .bnot => for (0..lanes) |i| {
            out[i] = ~va[i];
        },
        .neg => for (0..lanes) |i| {
            out[i] = 0 -% va[i];
        },
        .clz => for (0..lanes) |i| {
            out[i] = @clz(va[i]);
        },
        .itof => for (0..lanes) |i| {
            out[i] = u(@floatFromInt(@as(i32, @bitCast(va[i]))));
        },
        .utof => for (0..lanes) |i| {
            out[i] = u(@floatFromInt(va[i]));
        },
        // The four float-to-integer conversions differ only in how they round, and a compiler
        // picks between them deliberately: `ftoiz` truncates towards zero, as C does, and
        // `ftoin` rounds to nearest, which is what a coordinate wants.
        .ftoiz => for (0..lanes) |i| {
            out[i] = @bitCast(floatToInt(@trunc(f(va[i]))));
        },
        .ftoin => for (0..lanes) |i| {
            out[i] = @bitCast(floatToInt(@round(f(va[i]))));
        },
        .ftouz => for (0..lanes) |i| {
            const v = @trunc(f(va[i]));
            out[i] = if (v <= 0) 0 else if (v >= 4294967295.0) 0xffff_ffff else @intFromFloat(v);
        },
        .ffloor => for (0..lanes) |i| {
            out[i] = u(@floor(f(va[i])));
        },
        .fceil => for (0..lanes) |i| {
            out[i] = u(@ceil(f(va[i])));
        },
        .fround => for (0..lanes) |i| {
            out[i] = u(@round(f(va[i])));
        },
        // How fast a value changes across a pixel, which a shader needs to pick a mipmap level
        // or to shade an edge. There is no arithmetic for it: the answer is simply what the
        // pixel next door worked out, so the sixteen lanes have to be four quads of four
        // neighbouring pixels. Lane 0 and 1 are side by side and lane 2 is below lane 0, so a
        // lane's neighbour across is its number with bit zero flipped and its neighbour down is
        // bit one flipped -- and the difference is taken in the same direction for both lanes of
        // a pair, which is why the result is the same in each.
        .fdx, .fdy => for (0..lanes) |i| {
            const bit: usize = if (a.op_add == .fdx) 1 else 2;
            const lo = i & ~bit;
            out[i] = u(f(va[lo | bit]) - f(va[lo]));
        },
        .ftrunc => for (0..lanes) |i| {
            out[i] = u(@trunc(f(va[i])));
        },
        // The special functions as add-slot operations. A VideoCore IV had these only as writes
        // to the special-function unit, whose answer turned up in r4 two instructions later; a
        // VideoCore VI keeps that route and adds these, which give the answer at once. Both use
        // the same approximations, because it is the same unit underneath.
        .recip => for (0..lanes) |i| {
            out[i] = u(sfuRecip(f(va[i])));
        },
        .rsqrt, .rsqrt2 => for (0..lanes) |i| {
            out[i] = u(sim.sfuRsqrt(f(va[i])));
        },
        .exp => for (0..lanes) |i| {
            out[i] = u(sim.sfuExp2(f(va[i])));
        },
        .log => for (0..lanes) |i| {
            out[i] = u(sim.sfuLog2(f(va[i])));
        },
        // The hardware's own state, which a shader reads to find out which lane it is.
        .eidx => for (0..lanes) |i| {
            out[i] = @intCast(i);
        },
        .tidx => out = splat(0),
        .iid => out = splat(0),
        .sampid => out = splat(0),
        .msf => out = s.env.ms_mask,
        .revf => out = splat(0),
        // Waiting for the texture unit or the VPM is a no-op here: both answer at once, there
        // being nothing between the shader and the memory it reads.
        .tmuwt, .vpmwt => {},
        else => return error.Unimplemented,
    }
    return .{ out, carry };
}

fn floatToInt(v: f32) i32 {
    if (std.math.isNan(v)) return 0;
    if (v <= -2147483648.0) return std.math.minInt(i32);
    if (v >= 2147483647.0) return std.math.maxInt(i32);
    return @intFromFloat(v);
}

/// The reciprocal the special-function unit computes. `qpu_sim.zig` has the other three; this
/// one it computes inline, so it is written out here to the same shape.
fn sfuRecip(x: f32) f32 {
    if (std.math.isNan(x)) return x;
    if (std.math.isInf(x)) return if (x > 0) 0 else -0.0;
    if (x == 0) return if (std.math.signbit(x)) -std.math.inf(f32) else std.math.inf(f32);
    return 1.0 / x;
}

fn runMul(s: *State, a: qpu.Alu, va: Vec, vb: Vec) Error!Vec {
    _ = s;
    var out: Vec = splat(0);
    switch (a.op_mul) {
        .nop => {},
        .fmul => for (0..lanes) |i| {
            out[i] = u(f(va[i]) * f(vb[i]));
        },
        // A halfwise multiply, in 16-bit arithmetic rather than in 32-bit rounded afterwards:
        // the rounding is part of what the operation is, and a shader using it has already
        // decided it can live with the precision.
        .vfmul => for (0..lanes) |i| {
            out[i] = pairOf(
                halfLow(va[i]) * halfLow(vb[i]),
                halfHigh(va[i]) * halfHigh(vb[i]),
            );
        },
        .mov, .fmov => out = va,
        .add => for (0..lanes) |i| {
            out[i] = va[i] +% vb[i];
        },
        .sub => for (0..lanes) |i| {
            out[i] = va[i] -% vb[i];
        },
        // The two 24-bit multiplies, which are the only integer multiplies the chip has: a
        // full 32-bit one would need a wider multiplier than a lane is worth.
        .umul24 => for (0..lanes) |i| {
            out[i] = (va[i] & 0xff_ffff) *% (vb[i] & 0xff_ffff);
        },
        .smul24 => for (0..lanes) |i| {
            const sa: i32 = @as(i24, @truncate(@as(i32, @bitCast(va[i]))));
            const sb: i32 = @as(i24, @truncate(@as(i32, @bitCast(vb[i]))));
            out[i] = @bitCast(sa *% sb);
        },
        else => return error.Unimplemented,
    }
    return out;
}

/// Writes a slot's result where the instruction said, which is either the register file or one
/// of the things the magic address space reaches.
/// The coordinates a lookup is reading at, as the lanes hold them.
const LookupCoords = struct {
    coord_s: Vec,
    t: Vec,
    r: Vec,
    unnormalized: bool,
    cube: bool,
};

/// Works out a level of detail for each lane from the rate its coordinate changes at, which is
/// what the chip does when a lookup names no level. The rule is the one the GL specification
/// writes down: scale the coordinate into texels, measure how far it moves for a step across and
/// a step down, and take the logarithm of the longer of the two. A step of one texel a pixel is
/// level zero; doubling the distance climbs a level, which is exactly the point -- a level whose
/// texels are that much further apart is the one that samples the picture at the rate it is
/// being drawn, so a minified texture stops shimmering.
///
/// Lanes are four quads of four: lane 0 and 1 side by side and lane 2 below lane 0, so a lane's
/// neighbour across is its number with bit zero flipped and its neighbour down bit one. All four
/// lanes of a quad get the same answer, because all four differenced the same pair.
fn autoLod(state: tex.TextureState, c: LookupCoords) Vec {
    var out: Vec = @splat(0);
    var q: usize = 0;
    while (q < lanes) : (q += 4) {
        var qs: [4]f32 = undefined;
        var qt: [4]f32 = undefined;
        for (0..4) |j| {
            const i = q + j;
            const at = tex.texelCoord(state, .{
                .s = f(c.coord_s[i]),
                .t = f(c.t[i]),
                .r = f(c.r[i]),
                .unnormalized = c.unnormalized,
                .cube = c.cube,
            });
            qs[j] = at.s;
            qt[j] = at.t;
        }
        const dsdx = qs[1] - qs[0];
        const dtdx = qt[1] - qt[0];
        const dsdy = qs[2] - qs[0];
        const dtdy = qt[2] - qt[0];
        const across = @sqrt(dsdx * dsdx + dtdx * dtdx);
        const down = @sqrt(dsdy * dsdy + dtdy * dtdy);
        // A coordinate that does not move across the quad would give a logarithm of minus
        // infinity. The level is the base one either way, so say so rather than passing an
        // infinity down into arithmetic that has to round it.
        const rho = @max(across, down);
        const lod = if (rho > 0.0) std.math.log2(rho) else 0.0;
        for (0..4) |j| out[q + j] = u(lod);
    }
    return out;
}

/// Answers a texture lookup, on the write that retires it. `coord_s` is that write's own value,
/// which is the S coordinate: the chip takes the last coordinate and the question together.
fn tmuLookup(s: *State, waddr: u6, coord_s: Vec) Error!void {
    const memory = s.env.memory orelse return error.NoTextureMemory;
    if (s.tmu.cfg_len < 2) return error.TmuNotConfigured;
    const p0 = s.tmu.cfg[0];
    const p1 = s.tmu.cfg[1];
    // Both records are aligned, so the low bits of their addresses were free and the chip put
    // flags in them: which words come back, and whether a word is a channel or two.
    //
    // A mask of word enables, not a count of words. Four bits, one a word, and the words that
    // come back are the enabled ones in order -- so the count is how many bits are set, and a
    // mask with a gap in it packs down, the first word read being the lowest enabled one.
    //
    // Read as a count it is wrong in both directions. A four-channel lookup of a 32-bit texture
    // sets all four bits, which as a count is fifteen: more words than a lookup can return, so
    // the lookup is refused and the draw abandoned. A two-word lookup sets the low two bits,
    // which as a count is three: one word too many, and the third reads past the end of a texel.
    const word_enables: u4 = @truncate(p0 & 0xf);
    const wide = p1 & 1 != 0;
    // How many words a lookup of this output type has to give: four when each word is a channel,
    // two when a word holds a channel either side of its halfway mark. A driver never enables a
    // word that does not exist, so the ones above are ignored rather than refused -- refusing a
    // lookup the chip would answer is what abandons a draw.
    const word_count: u3 = if (wide) 4 else 2;
    const enabled: u4 = word_enables & @as(u4, @truncate((@as(u5, 1) << word_count) - 1));
    const words: usize = @popCount(enabled);
    // Two different things are easy to confuse here. A `tmusf` is a texelFetch: its coordinates
    // are *integers*, counted in texels, because that is what the shader language hands it. The
    // unnormalized bit in parameter 1 says the coordinates are floats that are *not* scaled by
    // the image's size, which is what a rectangle texture wants. Either way the coordinate ends
    // up in texels, but a model reading a texelFetch's integer as a float gets 1.4e-45 for one
    // and samples row zero for every row -- a texture squashed into its own top row.
    const fetch = waddr == qpu.W.tmusf;
    const unnormalized = fetch or p1 & 2 != 0;
    // An explicit level of detail, which `textureLod` and the mipmapped `texelFetch` both send:
    // the level was latched before the write that retires the lookup. A texelFetch names a level
    // outright, so its number is an integer; `textureLod` names a fractional one to blend across.
    const explicit = waddr == qpu.W.tmuslod or fetch;
    // A cube lookup: the three coordinates are a direction and not a position, so the unit picks
    // a face from the largest of them before it reads anything.
    const cube = waddr == qpu.W.tmuscm;
    const state = tex.readTextureState(memory, p0 & ~@as(u32, 0xf));
    const sampler = tex.readSamplerState(memory, p1 & ~@as(u32, 0x7));
    // No word enabled at all is a lookup that asked for nothing: the driver never emits one, and
    // reading it as a sample would hand the shader a word that was never fetched.
    if (enabled == 0) return error.Unimplemented;

    // The third configuration word, where a shader asks for the lookups that are not a plain
    // sample. It is optional -- two words are a complete configuration -- so a lookup that sent
    // only two must not have the third read, or a stale zero would be taken for a gather or an
    // atomic. Everything it can ask for beyond switching the automatic level off is refused
    // here rather than ignored: a gather read as an ordinary sample comes back with one texel
    // blended where the shader wanted four, which is a wrong picture and no complaint.
    var disable_autolod = false;
    if (s.tmu.cfg_len >= 3) {
        const p2 = s.tmu.cfg[2];
        // Fifteen is Regular. The others are the image atomics, which arrive by this path as
        // well as through a general access, and which this model does not run on an image.
        if (@as(u4, @truncate(p2 >> 20)) != 15) return error.Unimplemented;
        // A gather wants the four texels the coordinate falls between, one channel of each,
        // rather than the blend of them; `textureGather` is the shader's name for it.
        if (p2 & (1 << 7) != 0) return error.Unimplemented;
        // Coefficient mode is `textureGrad`: the shader worked the rate of change out itself and
        // sends it along, instead of letting the unit difference the quad.
        if (p2 & (1 << 4) != 0) return error.Unimplemented;
        // A level-of-detail query answers with the level the unit would have read, and reads
        // nothing. The arithmetic for it is here, but the result goes back a different way.
        if (p2 & (1 << 24) != 0) return error.Unimplemented;
        // Which sample of a multisampled texture, and the texel offsets a `textureOffset`
        // carries. Both change which texel is read, so neither can be passed over.
        if (p2 >> 2 & 3 != 0) return error.Unimplemented;
        if (p2 >> 8 & 0xfff != 0) return error.Unimplemented;
        disable_autolod = p2 & (1 << 1) != 0;
    }

    // The level of detail for a lookup that did not name one. The rate a coordinate changes at
    // across the quad is what picks the level, and only this unit can see it: the lookup is
    // issued for all sixteen lanes at once, and `v3d42_draw.zig` arranges them as four quads of
    // neighbouring pixels. This is also what helper lanes are for -- a pixel outside the triangle
    // is shaded and thrown away so that the lanes beside it have a coordinate to difference.
    const auto: ?Vec = if (explicit or disable_autolod) null else autoLod(state, .{
        .coord_s = coord_s,
        .t = s.tmu.t,
        .r = s.tmu.r,
        .unnormalized = unnormalized,
        .cube = cube,
    });

    for (0..lanes) |i| {
        const cs = if (fetch) @as(f32, @floatFromInt(coord_s[i])) else f(coord_s[i]);
        const ct = if (fetch) @as(f32, @floatFromInt(s.tmu.t[i])) else f(s.tmu.t[i]);
        const lod: ?f32 = if (!explicit)
            if (auto) |v| f(v[i]) else null
        else if (fetch)
            @floatFromInt(s.tmu.l[i])
        else
            f(s.tmu.l[i]);
        // The third coordinate names a layer of an array, a slice of a 3D image, or the third
        // direction of a cube lookup's vector.
        const cr = if (fetch) @as(f32, @floatFromInt(s.tmu.r[i])) else f(s.tmu.r[i]);
        const texel = tex.sampleAt(memory, state, sampler, .{
            .s = cs,
            .t = ct,
            .r = cr,
            .unnormalized = unnormalized,
            .cube = cube,
        }, lod) catch
            return error.Unimplemented;
        // The enabled words in order, packed down: an enabled word goes to the next place in the
        // queue rather than to the place its own bit sits, because the shader reads the queue a
        // word at a time and assigns them to the channels it asked for in the same order.
        var n: usize = 0;
        for (0..word_count) |w| {
            if (enabled >> @intCast(w) & 1 == 0) continue;
            s.tmu.out[n][i] = if (wide)
                // One channel a word, as a float: what a shader asked for when it set the output
                // type, and what an integer or 32-bit float texture has to come back as.
                u(texel[w])
            else blk: {
                // Two channels a word, the earlier one in the low half -- the unit's own packing,
                // and the reason a four-channel lookup costs two `ldtmu`s and not four.
                const lo: u16 = @bitCast(@as(f16, @floatCast(texel[w * 2])));
                const hi: u16 = @bitCast(@as(f16, @floatCast(texel[w * 2 + 1])));
                break :blk @as(u32, lo) | @as(u32, hi) << 16;
            };
            n += 1;
        }
    }
    s.tmu.out_len = @intCast(words);
    s.tmu.out_read = 0;
    // The queue is spent: the next lookup is configured afresh, which is why a shader sampling
    // twice writes the configuration twice.
    s.tmu.cfg_len = 0;
    s.out.texture_lookups += 1;
}

/// How a general access names what it is moving. All eight of these are sizes rather than
/// formats: the unit moves words about, and what they mean is the shader's business.
const LookupType = enum(u3) {
    i8 = 0,
    i16 = 1,
    vec2 = 2,
    vec3 = 3,
    vec4 = 4,
    u8 = 5,
    u16 = 6,
    u32 = 7,
};

/// How many words a general access of this kind moves, and how many bytes each of them is in
/// memory. A vector is always of words; the narrow kinds are one value, narrower than a word.
fn lookupShape(t: LookupType) struct { words: u8, bytes: u8 } {
    return switch (t) {
        .i8, .u8 => .{ .words = 1, .bytes = 1 },
        .i16, .u16 => .{ .words = 1, .bytes = 2 },
        .u32 => .{ .words = 1, .bytes = 4 },
        .vec2 => .{ .words = 2, .bytes = 4 },
        .vec3 => .{ .words = 3, .bytes = 4 },
        .vec4 => .{ .words = 4, .bytes = 4 },
    };
}

/// Moves memory for a general access through the texture unit, on the write that retires it.
///
/// This is not a texture lookup. The unit's second job is plain memory: a shader puts an address
/// in `tmua` and either reads words back with `ldtmu` or, having pushed words to `tmud` first,
/// writes them. It is how a buffer is read or written from a shader, and the only way a compute
/// shader produces anything at all.
///
/// `cfg` is the configuration the address came with: a plain `tmua` carries all ones, which is
/// exactly the defaults -- a regular, per-pixel, thirty-two bit access -- and `tmuau` takes a
/// word from the uniform stream instead. Each lane has its own address, and a lane the condition
/// masked out touches no memory, which is the whole point of the mask here.
fn tmuGeneral(s: *State, cfg: u32, addr: Vec, mask: u16) Error!void {
    const memory = s.env.memory orelse return error.NoTextureMemory;
    // Fifteen is Regular, a plain load or store. The rest are the atomics and the cache
    // operations: which of the two depends on whether the shader pushed data, since the field
    // names a pair -- "write ADD, read prefetch" is an atomic add when there is something to add
    // and a prefetch when there is not.
    const op: u4 = @truncate(cfg >> 3);
    if (op != 15) return tmuAtomic(s, memory, op, addr, mask);
    const shape = lookupShape(@fromBackingInt(@intCast(@as(u3, @truncate(cfg)))));

    if (s.tmu.data_len > 0) {
        // A store, of however many words the shader pushed -- not of however many the kind
        // names, since the kind of a multi-word store is the count and of a narrow one the size.
        const words = @min(s.tmu.data_len, shape.words);
        for (0..lanes) |i| {
            if (mask >> @intCast(i) & 1 == 0) continue;
            for (0..words) |w| {
                const at = addr[i] +% @as(u32, @intCast(w * shape.bytes));
                const d = s.tmu.data[w][i];
                switch (shape.bytes) {
                    1 => memory.write8(at, @truncate(d)),
                    2 => memory.write16(at, @truncate(d)),
                    else => memory.write32(at, d),
                }
            }
        }
        s.tmu.data_len = 0;
        s.out.memory_stores += 1;
        return;
    }

    // A load. The narrow kinds come back in the low bits of a word, signed ones extended so that
    // a negative byte read into a register is still negative.
    for (0..shape.words) |w| {
        for (0..lanes) |i| {
            if (mask >> @intCast(i) & 1 == 0) {
                s.tmu.out[w][i] = 0;
                continue;
            }
            const at = addr[i] +% @as(u32, @intCast(w * shape.bytes));
            s.tmu.out[w][i] = switch (shape.bytes) {
                1 => blk: {
                    const b = memory.read8(at);
                    break :blk if (cfg & 7 == @backingInt(LookupType.i8))
                        @bitCast(@as(i32, @as(i8, @bitCast(b))))
                    else
                        b;
                },
                2 => blk: {
                    const h = memory.read16(at);
                    break :blk if (cfg & 7 == @backingInt(LookupType.i16))
                        @bitCast(@as(i32, @as(i16, @bitCast(h))))
                    else
                        h;
                },
                else => memory.read32(at),
            };
        }
    }
    s.tmu.out_len = @intCast(shape.words);
    s.tmu.out_read = 0;
    s.out.memory_loads += 1;
}

/// A read-modify-write in memory, which is how a shader counts something that every other lane
/// is also counting. The unit does the whole of it where the data lives, so two lanes naming one
/// address cannot both read the same old value and write back over each other -- the reason an
/// atomic exists rather than a load, an add and a store.
///
/// Every one of them answers with the value that was there *before*: that is what GLSL's
/// `atomicAdd` and friends return. Mesa leans on it, turning an add of one into the increment
/// operation and an add of minus one into the decrement, with no adjustment afterwards -- so a
/// model answering with the new value would make every such shader read one too many.
///
/// The operations come in pairs, a write one and a read one, and which applies depends on
/// whether the shader pushed a data word. The read halves of the first five are cache
/// operations -- prefetch, clear, flush -- which a model with no cache has nothing to do about,
/// but they produce no result either, and a shader waiting on an `ldtmu` that never arrives is a
/// worse failure than a refusal.
fn tmuAtomic(s: *State, memory: *mmu.Mmu, op: u4, addr: Vec, mask: u16) Error!void {
    const wrote = s.tmu.data_len > 0;
    // The read halves that touch the cache and nothing else. There is no cache here, so there is
    // nothing to prefetch, clear or flush, and nothing comes back.
    if (!wrote and op <= 4) {
        s.tmu.data_len = 0;
        return;
    }
    // Unsigned max, signed min and signed max have no read half at all: the chip is being asked
    // for something it cannot do, which a compiler would not emit.
    if (!wrote and (op >= 5 and op <= 7)) return error.BadInstruction;
    // A compare-and-exchange takes two words, the value to compare against and the one to put
    // there. The rest take one.
    const want: usize = if (op == 3) 2 else 1;
    if (wrote and s.tmu.data_len < want) return error.Unimplemented;

    for (0..lanes) |i| {
        if (mask >> @intCast(i) & 1 == 0) {
            s.tmu.out[0][i] = 0;
            continue;
        }
        const at = addr[i];
        const old = memory.read32(at);
        const d = if (wrote) s.tmu.data[0][i] else 0;
        const new: u32 = switch (op) {
            0 => old +% d,
            1 => old -% d,
            2 => d,
            // Compare and exchange: the second word goes in only where the first matched what
            // was already there. Either way the answer is what was there.
            3 => if (old == s.tmu.data[0][i]) s.tmu.data[1][i] else old,
            4 => @min(old, d),
            5 => @max(old, d),
            6 => @bitCast(@min(@as(i32, @bitCast(old)), @as(i32, @bitCast(d)))),
            7 => @bitCast(@max(@as(i32, @bitCast(old)), @as(i32, @bitCast(d)))),
            // The three that mean one thing with data and another without: AND or a step up,
            // OR or a step down, XOR or every bit turned over.
            8 => if (wrote) old & d else old +% 1,
            9 => if (wrote) old | d else old -% 1,
            10 => if (wrote) old ^ d else ~old,
            else => return error.Unimplemented,
        };
        memory.write32(at, new);
        s.tmu.out[0][i] = old;
    }
    s.tmu.data_len = 0;
    s.tmu.out_len = 1;
    s.tmu.out_read = 0;
    s.out.memory_stores += 1;
    return;
}

fn writeResult(s: *State, waddr: u6, magic: bool, v: Vec, mask: u16) Error!void {
    if (!magic) {
        s.rf[waddr] = mergeLanes(s.rf[waddr], v, mask);
        return;
    }
    switch (waddr) {
        qpu.W.r0, qpu.W.r1, qpu.W.r2, qpu.W.r3, qpu.W.r4, qpu.W.r5 => {
            s.acc[waddr] = mergeLanes(s.acc[waddr], v, mask);
        },
        qpu.W.nop => {},
        // The tile buffer: this is a shader drawing a pixel, and the last thing a fragment
        // shader does. The `u` is for uniform -- that form takes the next uniform as the
        // specifier register for the writes that follow, which is how a shader says what its
        // words mean. A model that treated the two alike would leave the stream one uniform
        // short of where the shader thinks it is, and every `ldunif` after it would read its
        // neighbour's value.
        qpu.W.tlb, qpu.W.tlbu => {
            if (waddr == qpu.W.tlbu) {
                if (s.uniform_idx >= s.env.uniforms.len) return error.OutOfUniforms;
                s.out.tlb_conf = @truncate(s.env.uniforms[s.uniform_idx]);
                s.uniform_idx += 1;
                s.out.uniforms_read += 1;
            }
            if (s.out.tlb_len >= s.out.tlb.len) return error.TooManyTlbWords;
            s.out.tlb[s.out.tlb_len] = v;
            s.out.tlb_len += 1;
            // Every word of one colour is written under the same condition, so the lanes that
            // wrote are the lanes the first word wrote.
            s.out.tlb_mask = if (s.out.tlb_len == 1) mask else s.out.tlb_mask & mask;
        },
        // The VPM, which is how a vertex shader hands its result on. A write goes to the next
        // word of the stream rather than to an address, the stream having been set up before.
        qpu.W.vpm, qpu.W.vpmu => {
            if (s.out.vpm_out_len >= max_vpm_out) return error.VpmOverflow;
            // A condition masks the lanes, not the write: the word is taken either way, and the
            // lanes the condition kept out are left holding whatever the VPM held, which for a
            // word nothing has written yet is nothing.
            s.out.vpm_out[s.out.vpm_out_len] = mergeLanes(splat(0), v, mask);
            s.out.vpm_out_len += 1;
        },
        // Asking the special-function unit, whose answer turns up in r4 at the next instruction.
        qpu.W.recip, qpu.W.rsqrt, qpu.W.rsqrt2, qpu.W.exp, qpu.W.log, qpu.W.sin => {
            var r: Vec = undefined;
            for (0..lanes) |i| {
                r[i] = switch (waddr) {
                    qpu.W.recip => u(sfuRecip(f(v[i]))),
                    qpu.W.rsqrt, qpu.W.rsqrt2 => u(sim.sfuRsqrt(f(v[i]))),
                    qpu.W.exp => u(sim.sfuExp2(f(v[i]))),
                    qpu.W.log => u(sim.sfuLog2(f(v[i]))),
                    else => 0,
                };
            }
            s.sfu_pending = r;
        },
        // The texture unit. T and R are only latched; S retires the lookup, and so do the
        // variants of it that say what kind of lookup this is.
        qpu.W.tmut => s.tmu.t = mergeLanes(s.tmu.t, v, mask),
        qpu.W.tmur => s.tmu.r = mergeLanes(s.tmu.r, v, mask),
        qpu.W.tmul => s.tmu.l = mergeLanes(s.tmu.l, v, mask),
        qpu.W.tmus, qpu.W.tmusf, qpu.W.tmuslod, qpu.W.tmuscm => try tmuLookup(s, waddr, v),
        // Plain memory, the unit's other job. D only queues a word; A retires the access, and
        // the `u` form of it spends a uniform on the configuration first -- so a model that
        // treated the two alike would leave the uniform stream one short and every `ldunif`
        // after it reading its neighbour's value.
        qpu.W.tmud => {
            if (s.tmu.data_len >= s.tmu.data.len) return error.Unimplemented;
            s.tmu.data[s.tmu.data_len] = mergeLanes(splat(0), v, mask);
            s.tmu.data_len += 1;
        },
        qpu.W.tmua => try tmuGeneral(s, 0xffff_ffff, v, mask),
        qpu.W.tmuau => {
            if (s.uniform_idx >= s.env.uniforms.len) return error.OutOfUniforms;
            const cfg = s.env.uniforms[s.uniform_idx];
            s.uniform_idx += 1;
            s.out.uniforms_read += 1;
            try tmuGeneral(s, cfg, v, mask);
        },
        // Every lane of r5 takes the same value, which is what a shader wants when it is
        // broadcasting a constant rather than a per-lane one.
        qpu.W.r5rep => s.acc[5] = splat(v[0]),
        // Aiming the other uniform stream. The address is one value, not sixteen: the stream is
        // the shader's, not the lane's, so lane zero's word is the whole of it.
        qpu.W.unifa => s.unifa = v[0],
        else => return error.Unimplemented,
    }
}

/// Runs a program. Returns what it wrote to the VPM and the tile buffer, and how much of each
/// stream it took, which is what tells a caller whether the shader did what the control list
/// said it would.
pub fn run(program: []const qpu.Inst, env: *const Env) Error!Result {
    var out: Result = .{};
    var s: State = .{ .env = env, .out = &out };
    if (env.fragment) {
        // What the hardware has already put there when the thread starts.
        s.rf[0] = env.frag_w;
        s.rf[1] = env.frag_centroid_w;
        s.rf[2] = env.frag_z;
    }
    if (env.compute) {
        // The dispatcher's payload, in the two words the compiler reads it from. Word 1 is not
        // one of them: a 7.x core moved the pair to words 3 and 2, and a model writing all three
        // would have a 4.2 shader reading the wrong one of them without saying so.
        s.rf[0] = env.cs_payload[0];
        s.rf[2] = env.cs_payload[1];
    }
    var pc: usize = 0;
    var varying_idx: usize = 0;
    var vpm_idx: usize = 0;
    // A branch takes effect after the three instructions that follow it, the pipeline having
    // already read them. A compiler fills those slots deliberately, so they are run: Mesa's own
    // validator calls an instruction within four of a branch a delay slot, and its scheduler
    // asserts that the fall-through path resumes four instructions on.
    var branch_to: ?usize = null;
    var branch_delay: usize = 0;

    while (pc < program.len) {
        if (out.instructions >= env.max_steps) return error.TooManySteps;
        out.instructions += 1;

        const d = qpu.decode(program[pc]) orelse return error.BadInstruction;
        const next_sfu = s.sfu_pending;
        s.sfu_pending = null;

        switch (d) {
            .branch => |b| {
                if (b.ub) return error.Unimplemented;
                // How the target is arrived at. A relative branch counts from the instruction
                // after the delay slots, which is the form a shader compiler emits for ordinary
                // control flow; an absolute one carries the address outright. The other two take
                // it from the link register or from the register file, and neither is modelled:
                // a model that read them as relative would branch somewhere plausible-looking
                // and run the wrong code rather than saying it could not.
                const target = switch (b.bdi) {
                    // An absolute branch names an address in the core's own space, not a place in
                    // the program, so where the program was loaded is what turns one into the
                    // other. A target below that is not in this program at all.
                    0 => if (b.offset < env.code_addr)
                        return error.BadInstruction
                    else
                        b.offset - env.code_addr,
                    // Counted from the instruction after the delay slots, which is four on from
                    // the branch and not one: a compiler works the offset out from there, so a
                    // model measuring from the branch itself lands three instructions early.
                    1 => (pc + 4) * 8 + b.offset,
                    else => return error.Unimplemented,
                };
                if (target % 8 != 0) return error.BadInstruction;
                if (condMask(switch (b.cond) {
                    .always => .none,
                    .a0, .alla, .anya => .ifa,
                    .na0, .anyna, .allna => .ifna,
                    _ => .none,
                }, &s) != 0) {
                    branch_to = target / 8;
                    branch_delay = 3;
                }
            },
            .alu => |a| {
                // The loads come first: an instruction that loads also computes, and what it
                // loaded is readable by the instruction after, not by this one.
                if (a.sig.ldunif or a.sig.ldunifrf) {
                    if (s.uniform_idx >= env.uniforms.len) return error.OutOfUniforms;
                    const v = splat(env.uniforms[s.uniform_idx]);
                    s.uniform_idx += 1;
                    out.uniforms_read += 1;
                    if (a.sig.ldunifrf) {
                        try writeResult(&s, a.sig_addr, a.sig_magic, v, 0xffff);
                    } else {
                        s.acc[5] = v;
                    }
                }
                if (a.sig.ldvary) {
                    if (varying_idx >= env.varyings.len) return error.OutOfVaryings;
                    // A varying read hands over the term that still has to be scaled by W, and
                    // leaves the constant term in r5 -- so interpolating one is a multiply and
                    // an add, which is why a shader reads it and then does exactly that.
                    try writeResult(&s, a.sig_addr, a.sig_magic, env.varyings[varying_idx], 0xffff);
                    s.acc[5] = if (varying_idx < env.varying_consts.len)
                        env.varying_consts[varying_idx]
                    else
                        splat(0);
                    varying_idx += 1;
                    out.varyings_read += 1;
                }
                if (a.sig.ldtlb or a.sig.ldtlbu) {
                    // The unit answers the words in turn, so a shader reading red and green and
                    // then blue and alpha gets two different words rather than the first one
                    // twice. Past what the frame supplied the answer is nought.
                    const word = if (s.out.tlb_loads < env.tlb_color_in.len)
                        env.tlb_color_in[s.out.tlb_loads]
                    else
                        splat(0);
                    s.out.tlb_loads += 1;
                    // The `u` is the same `u` as in a write: the configuration comes from the
                    // uniform stream, and a model that did not spend it would leave every later
                    // uniform read one out of step.
                    if (a.sig.ldtlbu) {
                        if (s.uniform_idx >= env.uniforms.len) return error.OutOfUniforms;
                        s.uniform_idx += 1;
                        out.uniforms_read += 1;
                    }
                    try writeResult(&s, a.sig_addr, a.sig_magic, word, 0xffff);
                }
                if (a.sig.ldvpm) {
                    if (vpm_idx >= env.vpm_in.len) return error.OutOfVpm;
                    try writeResult(&s, a.sig_addr, a.sig_magic, env.vpm_in[vpm_idx], 0xffff);
                    vpm_idx += 1;
                    out.vpm_words_read += 1;
                }
                // A configuration word comes from the uniform stream, not from a register: the
                // signal spends the instruction's own uniform on the unit.
                if (a.sig.wrtmuc) {
                    if (s.uniform_idx >= env.uniforms.len) return error.OutOfUniforms;
                    if (s.tmu.cfg_len >= s.tmu.cfg.len) return error.Unimplemented;
                    s.tmu.cfg[s.tmu.cfg_len] = env.uniforms[s.uniform_idx];
                    s.tmu.cfg_len += 1;
                    s.uniform_idx += 1;
                    out.uniforms_read += 1;
                }
                if (a.sig.ldtmu) {
                    if (s.tmu.out_read >= s.tmu.out_len) return error.OutOfTextureData;
                    try writeResult(&s, a.sig_addr, a.sig_magic, s.tmu.out[s.tmu.out_read], 0xffff);
                    s.tmu.out_read += 1;
                    out.texture_words_read += 1;
                }
                // The other uniform stream: the word `unifa` points at, and the pointer moves
                // on. A shader reads a run of them to reach the one it wants, so a dummy load
                // whose result goes nowhere is a step rather than a waste.
                if (a.sig.ldunifa or a.sig.ldunifarf) {
                    const memory = env.memory orelse return error.NoUnifaMemory;
                    const v = splat(memory.read32(s.unifa));
                    s.unifa +%= 4;
                    out.unifa_words_read += 1;
                    if (a.sig.ldunifarf) {
                        try writeResult(&s, a.sig_addr, a.sig_magic, v, 0xffff);
                    } else {
                        s.acc[5] = v;
                    }
                }
                if (a.sig.ucb or a.sig.rotate) return error.Unimplemented;

                // A VPM load as an add-slot operation, which is the other way a vertex shader
                // reads its input: the stream, not an address.
                if (a.op_add == .ldvpmv or a.op_add == .ldvpmd or a.op_add == .ldvpmg) {
                    if (vpm_idx >= env.vpm_in.len) return error.OutOfVpm;
                    try writeResult(&s, a.add_waddr, a.add_magic, env.vpm_in[vpm_idx], 0xffff);
                    vpm_idx += 1;
                    out.vpm_words_read += 1;
                } else if (a.op_add == .stvpmv or a.op_add == .stvpmd) {
                    // A store to the VPM takes its value from the B operand; the A operand is
                    // the index, which this model does not need because it keeps the stream in
                    // the order the shader wrote it.
                    const vb = try unpackOperand(s.read(a.add_b.mux, a), a.add_b.unpack, .integer);
                    if (out.vpm_out_len >= max_vpm_out) return error.VpmOverflow;
                    out.vpm_out[out.vpm_out_len] = vb;
                    out.vpm_out_len += 1;
                } else if (a.op_add != .nop) {
                    const kind = addOperandKind(a.op_add);
                    const va = try unpackOperand(s.read(a.add_a.mux, a), a.add_a.unpack, kind);
                    const vb = try unpackOperand(s.read(a.add_b.mux, a), a.add_b.unpack, kind);
                    const r, const carry = try runAdd(&s, a, va, vb);

                    const old = if (a.add_magic) splat(0) else s.rf[a.add_waddr];
                    const packed_r = try packResult(old, r, a.add_pack);
                    try writeResult(&s, a.add_waddr, a.add_magic, packed_r, condMask(a.flags.ac, &s));

                    if (a.flags.apf != .none) {
                        s.flag_b = s.flag_a;
                        s.flag_a = pushMask(a.flags.apf, r, carry);
                    }
                    s.flag_a = try updateMask(a.flags.auf, s.flag_a, r, carry);
                }

                if (a.op_mul != .nop) {
                    const kind = mulOperandKind(a.op_mul);
                    const va = try unpackOperand(s.read(a.mul_a.mux, a), a.mul_a.unpack, kind);
                    const vb = try unpackOperand(s.read(a.mul_b.mux, a), a.mul_b.unpack, kind);
                    const r = try runMul(&s, a, va, vb);

                    const old = if (a.mul_magic) splat(0) else s.rf[a.mul_waddr];
                    const packed_r = try packResult(old, r, a.mul_pack);
                    try writeResult(&s, a.mul_waddr, a.mul_magic, packed_r, condMask(a.flags.mc, &s));

                    if (a.flags.mpf != .none) {
                        s.flag_b = s.flag_a;
                        s.flag_a = pushMask(a.flags.mpf, r, 0);
                    }
                    s.flag_a = try updateMask(a.flags.muf, s.flag_a, r, 0);
                }

                // A thread switch costs nothing here, there being no second thread to hand the
                // slot to: a shader yields, finds itself the only one running, and carries on.
                // The program ends by running out of instructions instead, which comes to the
                // same thing for the `thrsw` pair a shader finishes with.
            },
        }

        // The special-function unit's answer arrives now, after the instruction that asked.
        if (next_sfu) |r| s.acc[4] = r;

        pc += 1;
        if (branch_to) |t| {
            if (branch_delay == 0) {
                pc = t;
                branch_to = null;
            } else branch_delay -= 1;
        }
    }
    return out;
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Builds a program from a list of instruction descriptions, so that a test reads as what the
/// shader does rather than as a column of hex.
fn prog(comptime n: usize, descs: [n]qpu.Alu) [n]qpu.Inst {
    var out: [n]qpu.Inst = undefined;
    for (descs, 0..) |d, i| out[i] = qpu.encode(d).?;
    return out;
}

test "both slots run in one instruction, from the registers the instruction names" {
    // The add slot and the mul slot read from the same two register-file addresses, so an
    // instruction using all four operands reads at most two registers plus the accumulators.
    // Taking an operand from the wrong one of those two gives a shader someone else's data.
    var e: Env = .{ .uniforms = &.{ 7, 5 } };
    const code = prog(3, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{
            .op_add = .add,
            .add_a = .{ .mux = .a },
            .add_b = .{ .mux = .b },
            .add_waddr = qpu.W.vpm,
            .add_magic = true,
            .op_mul = .umul24,
            .mul_a = .{ .mux = .a },
            .mul_b = .{ .mux = .b },
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
            .raddr_a = 1,
            .raddr_b = 2,
        },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 2), r.uniforms_read);
    try testing.expectEqual(@as(usize, 3), r.instructions);
    // Both slots wrote, the add slot first: 7 + 5 and then 7 * 5
    try testing.expectEqual(@as(usize, 2), r.vpm_out_len);
    try testing.expectEqual(@as(u32, 12), r.vpm_out[0][0]);
    try testing.expectEqual(@as(u32, 35), r.vpm_out[1][0]);
}

test "a fragment shader interpolates its varyings and writes a pixel" {
    // The shape every fragment shader has: read a varying, multiply it by 1/W, add the constant
    // term r5 left behind, and when the channels are ready write them to the tile buffer. A
    // model that dropped the r5 half would still produce a colour, just the wrong one.
    var e: Env = .{
        .varyings = &.{splatF(0.25)},
        .varying_consts = &.{splatF(0.5)},
        .frag_w = splatF(2.0),
    };
    const code = prog(5, .{
        // r0 = the varying's scaled term, r5 = its constant
        .{ .sig = .{ .ldvary = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        // r1 = 1/W, from a uniform-free constant: move r0 and multiply by the small immediate 2
        .{
            .op_add = .nop,
            .op_mul = .fmul,
            .mul_a = .{ .mux = .r0 },
            .mul_b = .{ .mux = .b },
            .mul_waddr = qpu.W.r1,
            .mul_magic = true,
            .raddr_b = 41, // 2.0
            .sig = .{ .small_imm_b = true },
        },
        // r2 = r1 + r5, the interpolated value
        .{
            .op_add = .fadd,
            .add_a = .{ .mux = .r1 },
            .add_b = .{ .mux = .r5 },
            .add_waddr = qpu.W.r2,
            .add_magic = true,
            .op_mul = .nop,
        },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r2 }, .mul_waddr = qpu.W.tlb, .mul_magic = true },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 1), r.varyings_read);
    // 0.25 * 2.0 + 0.5
    try testing.expectEqual(@as(usize, 1), r.tlb_len);
    try testing.expectEqual(@as(f32, 1.0), f(r.tlb[0][0]));
    // Every lane got it, a varying being interpolated for all sixteen at once
    for (0..lanes) |i| try testing.expectEqual(@as(f32, 1.0), f(r.tlb[0][i]));
    // And with nothing said about what the word means, it is the specifier the hardware's own
    // register was preloaded with.
    try testing.expectEqual(@as(u8, 0xff), r.tlb_conf);
    try testing.expectEqual(@as(u16, 0xffff), r.tlb_mask);
}

test "a vertex shader hands its result to the VPM in the order it wrote it" {
    var e: Env = .{ .uniforms = &.{ 0x3f800000, 0x40000000, 0x40400000 } };
    const code = prog(6, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 3, .sig_magic = false, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 3, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 3), r.vpm_out_len);
    try testing.expectEqual(@as(f32, 1.0), f(r.vpm_out[0][0]));
    try testing.expectEqual(@as(f32, 2.0), f(r.vpm_out[1][0]));
    try testing.expectEqual(@as(f32, 3.0), f(r.vpm_out[2][0]));
}

test "the special-function unit answers in r4, an instruction late" {
    // Writing to one of the unit's addresses asks it; the answer is in r4 at the next
    // instruction and not before, which is why a compiler puts something useful in between. A
    // model that answered at once would let a shader read r4 a cycle early and still work,
    // hiding a scheduling bug in the guest.
    var e: Env = .{ .uniforms = &.{0x40800000} }; // 4.0
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        // Ask for 1/4
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.recip, .mul_magic = true },
        // Read r4 straight away: still the old value, which is zero
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r4 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        // And now
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r4 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 2), r.vpm_out_len);
    try testing.expectEqual(@as(u32, 0), r.vpm_out[0][0]);
    try testing.expectEqual(@as(f32, 0.25), f(r.vpm_out[1][0]));
}

test "a condition code keeps a slot from writing, lane by lane" {
    // `eidx` gives each lane its own number, so a push on its sign or zero makes a mask that
    // differs between lanes -- which is the whole point of the flags, and the thing a model that
    // kept one flag for all sixteen would get wrong.
    var e: Env = .{};
    const code = prog(4, .{
        // r0 = the lane number
        .{ .op_add = .eidx, .add_waddr = qpu.W.r0, .add_magic = true, .op_mul = .nop },
        // r1 = 1 everywhere
        .{
            .op_add = .add,
            .add_a = .{ .mux = .b },
            .add_b = .{ .mux = .b },
            .add_waddr = qpu.W.r1,
            .add_magic = true,
            .raddr_b = 1,
            .sig = .{ .small_imm_b = true },
            .op_mul = .nop,
        },
        // Push "is this lane zero?" onto the flags, computing r0 - 0 to do it
        .{
            .op_add = .add,
            .add_a = .{ .mux = .r0 },
            .add_b = .{ .mux = .b },
            .add_waddr = qpu.W.nop,
            .add_magic = true,
            .raddr_b = 0,
            .sig = .{ .small_imm_b = true },
            .flags = .{ .apf = .pushz },
            .op_mul = .nop,
        },
        // Write r1 to the VPM only where that held, which is lane zero alone
        .{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .r1 },
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
            .flags = .{ .mc = .ifa },
        },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 1), r.vpm_out_len);
    try testing.expectEqual(@as(u32, 2), r.vpm_out[0][0]);
    for (1..lanes) |i| try testing.expectEqual(@as(u32, 0), r.vpm_out[0][i]);
}

test "an operation this model does not run says so" {
    // The instruction set is four times the VideoCore IV's and a shader uses a fraction of it.
    // What matters is that the rest stops rather than computing something plausible: a wrong
    // pixel is far harder to find than a refusal.
    var e: Env = .{};
    // Lane rotation moves a value from one lane to another, which no operation in this model
    // does: every one of them works a lane at a time.
    const code = prog(1, .{.{
        .sig = .{ .rotate = true },
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .r0 },
        .mul_waddr = qpu.W.r2,
        .mul_magic = true,
    }});
    try testing.expectError(error.Unimplemented, run(&code, &e));

    // And a word that is no instruction is not run either
    const bad = [_]qpu.Inst{0};
    try testing.expectError(error.BadInstruction, run(&bad, &e));
}

test "a shader that asks for more of a stream than it was given stops" {
    var e: Env = .{ .uniforms = &.{1} };
    const code = prog(2, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
    });
    try testing.expectError(error.OutOfUniforms, run(&code, &e));
}

/// Lays a field into a record at the bit offset the chip's own table gives it, so that a test
/// states the layout rather than restating what the reader believes.
fn putBits(buf: []u8, start: u16, width: u16, value: u64) void {
    for (0..width) |i| {
        if (value >> @intCast(i) & 1 == 0) continue;
        const at = start + i;
        buf[at / 8] |= @as(u8, 1) << @intCast(at % 8);
    }
}

/// A 4 by 4 RGBA8 texture at 0x2000, its state record at 0x1000 and a nearest, clamping sampler
/// at 0x1100. Returns the memory; the caller points an `Env` at it.
const TexScene = struct {
    ram: [0x3000]u8 = @splat(0),

    const state_addr: u32 = 0x1000;
    const sampler_addr: u32 = 0x1100;
    const base: u32 = 0x2000;

    fn init() TexScene {
        var s: TexScene = .{};
        putBits(&s.ram, state_addr * 8 + 0, 32, base);
        putBits(&s.ram, state_addr * 8 + 58, 14, 4); // width
        putBits(&s.ram, state_addr * 8 + 72, 14, 4); // height
        putBits(&s.ram, state_addr * 8 + 100, 7, 4); // RGBA8
        putBits(&s.ram, state_addr * 8 + 108, 3, 2); // red into red
        putBits(&s.ram, state_addr * 8 + 111, 3, 3);
        putBits(&s.ram, state_addr * 8 + 114, 3, 4);
        putBits(&s.ram, state_addr * 8 + 117, 3, 5);
        // Nearest in all three, and clamped in S and T so a coordinate at an edge stays there.
        putBits(&s.ram, sampler_addr * 8 + 0, 3, 7);
        putBits(&s.ram, sampler_addr * 8 + 48, 3, 1);
        putBits(&s.ram, sampler_addr * 8 + 51, 3, 1);
        return s;
    }

    /// Writes one RGBA8 texel where this texture's own arrangement puts it. A 4-wide level is a
    /// line of microtiles, so (0,0) is at the base and (0,1) sixteen bytes on.
    fn texel(s: *TexScene, x: u32, y: u32, rgba: u32) void {
        const off = tex.pixelOffset(.linear_tile, 4, 4, 16, x, y);
        std.mem.writeInt(u32, s.ram[base + off ..][0..4], rgba, .little);
    }

    fn memory(s: *TexScene) mmu.Mmu {
        return .{ .ram = &s.ram };
    }
};

test "a shader configures the texture unit, samples, and reads the words back" {
    // The whole order the chip imposes, in one program: two configuration words from the uniform
    // stream, then a coordinate write that retires the lookup, then two `ldtmu`s to collect it.
    // A model that sampled on the first write, or read the configuration from registers, would
    // run this program and get nothing like this answer.
    var scene = TexScene.init();
    scene.texel(0, 0, 0xff00_00ff); // red, opaque
    var m = scene.memory();
    const p0 = TexScene.state_addr | 3; // both words enabled
    const p1 = TexScene.sampler_addr; // channels packed two to a word
    var e: Env = .{ .uniforms = &.{ u(0.1), p0, p1 }, .memory = &m };
    const code = prog(9, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmus, .mul_magic = true },
        // Each `ldtmu` takes the next word of the answer, not the same one twice.
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r1, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r1 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 1), r.texture_lookups);
    try testing.expectEqual(@as(usize, 2), r.texture_words_read);
    // Red and green in the first word, as half floats, the earlier channel in the low half: 1.0
    // and 0.0. Blue and alpha in the second, which is 0.0 and 1.0.
    try testing.expectEqual(@as(usize, 2), r.vpmOut().len);
    try testing.expectEqual(@as(u32, 0x0000_3c00), r.vpmOut()[0][0]);
    try testing.expectEqual(@as(u32, 0x3c00_0000), r.vpmOut()[1][0]);
    // Every lane sampled, the coordinate having been broadcast to all sixteen.
    for (0..lanes) |i| try testing.expectEqual(@as(u32, 0x0000_3c00), r.vpmOut()[0][i]);
}

test "the coordinate written to T is the one the lookup uses" {
    // T is latched by its own write and S arrives with the question, so a model that dropped the
    // latch would sample row zero whatever a shader asked for -- a texture squashed into its own
    // top row, which looks like a coordinate bug anywhere but here.
    var scene = TexScene.init();
    scene.texel(0, 0, 0x0000_00ff); // red at the top
    scene.texel(0, 1, 0x0000_ff00); // green one row down
    var m = scene.memory();
    // A texelFetch: its coordinates are texels, so row one is written as one.
    var e: Env = .{
        .uniforms = &.{ 0, 1, TexScene.state_addr | 3, TexScene.sampler_addr },
        .memory = &m,
    };
    const code = prog(8, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tmut, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmusf, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tlb, .mul_magic = true },
    });

    const r = try run(&code, &e);
    // Green: red zero in the low half, green one in the high half -- the row T named.
    try testing.expectEqual(@as(u32, 0x3c00_0000), r.tlb[0][0]);
}

test "a thirty-two bit lookup gives a channel a word" {
    // The output type is a bit in the spare low bits of the sampler address, and it changes how
    // many words a lookup costs as well as what is in them. A model that packed them either way
    // would hand an integer texture's words to a shader expecting floats.
    var scene = TexScene.init();
    scene.texel(0, 0, 0x0000_00ff);
    var m = scene.memory();
    var e: Env = .{
        .uniforms = &.{ u(0.1), TexScene.state_addr | 0xf, TexScene.sampler_addr | 1 },
        .memory = &m,
    };
    const code = prog(7, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmus, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tlb, .mul_magic = true },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(f32, 1.0), f(r.tlb[0][0]));
}

test "every word of a four-channel lookup comes back, rather than the lookup being refused" {
    // The lookup a shell makes for a background and the one no test made: a 32-bit output type
    // with all four channels wanted, which sets all four word enables. Read as a count of words
    // that is fifteen -- more than a lookup can return -- so the unit refused it and the draw was
    // abandoned, leaving the frame as the clear left it. Everything else rendered, because a
    // two-word lookup's enables read as a count of three and three is small enough to pass.
    var scene = TexScene.init();
    scene.texel(0, 0, 0xff80_40ff);
    var m = scene.memory();
    var e: Env = .{
        .uniforms = &.{ u(0.1), TexScene.state_addr | 0xf, TexScene.sampler_addr | 1 },
        .memory = &m,
    };
    const code = prog(12, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmus, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });

    const r = try run(&code, &e);
    // Four words answered, one a channel, in the order the channels sit in. The texel is written
    // as one word, so its bytes run red, green, blue, alpha from the low end: 0xff, 0x40, 0x80,
    // 0xff.
    try testing.expectEqual(@as(usize, 4), r.texture_words_read);
    try testing.expectEqual(@as(f32, 1.0), f(r.vpmOut()[0][0]));
    try testing.expectApproxEqAbs(@as(f32, 0x40) / 255.0, f(r.vpmOut()[1][0]), 0.004);
    try testing.expectApproxEqAbs(@as(f32, 0x80) / 255.0, f(r.vpmOut()[2][0]), 0.004);
    try testing.expectEqual(@as(f32, 1.0), f(r.vpmOut()[3][0]));
}

test "the words a lookup asks for are a mask, and an unasked-for one is skipped over" {
    // The half a count cannot express: the enables name *which* words come back, so a mask with a
    // gap in it answers fewer words, and the ones it answers pack down -- the first word read is
    // the lowest enabled channel, not the lowest channel. A model that took the field as a count
    // would answer the wrong channels here and the right number of them, which is the sort of
    // wrongness that survives a test of how many words came back.
    var scene = TexScene.init();
    scene.texel(0, 0, 0xff80_40ff);
    var m = scene.memory();
    // Red and blue only: bits nought and two.
    var e: Env = .{
        .uniforms = &.{ u(0.1), TexScene.state_addr | 0x5, TexScene.sampler_addr | 1 },
        .memory = &m,
    };
    const code = prog(8, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmus, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });

    const r = try run(&code, &e);
    // Two words, red then blue: green was not asked for, so blue arrives second and not third.
    // Blue is 0x80 in this texel and green is 0x40, so taking the field as a count -- which would
    // answer red then green -- gives a plainly different number here.
    try testing.expectEqual(@as(usize, 2), r.texture_words_read);
    try testing.expectEqual(@as(f32, 1.0), f(r.vpmOut()[0][0]));
    try testing.expectApproxEqAbs(@as(f32, 0x80) / 255.0, f(r.vpmOut()[1][0]), 0.004);
}

test "a lookup answers as many words as it enabled, and no more" {
    // What the queue's length has to be: one word an enabled bit. A shader reads the queue a word
    // at a time and knows how many to expect, so a queue left longer than the mask asked for
    // would hand it a word that was never fetched -- the stale contents of a place in the queue.
    var scene = TexScene.init();
    scene.texel(0, 0, 0xff80_40ff);
    var m = scene.memory();
    // Red and blue: two words, so a third read is a read of nothing.
    var e: Env = .{
        .uniforms = &.{ u(0.1), TexScene.state_addr | 0x5, TexScene.sampler_addr | 1 },
        .memory = &m,
    };
    const code = prog(7, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 0, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 0, .mul_waddr = qpu.W.tmus, .mul_magic = true },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
        .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
    });
    try testing.expectError(error.OutOfTextureData, run(&code, &e));
}

test "the unit refuses what it has not been told, and what it cannot read" {
    var scene = TexScene.init();
    var m = scene.memory();

    // A lookup with nothing in the configuration queue: on real hardware this samples whatever
    // the last job left behind, which is the sort of thing that works until it does not.
    {
        var e: Env = .{ .memory = &m };
        const code = prog(2, .{
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.TmuNotConfigured, run(&code, &e));
    }

    // Reading an answer to a question nobody asked.
    {
        var e: Env = .{ .memory = &m };
        const code = prog(2, .{
            .{ .sig = .{ .ldtmu = true }, .sig_addr = qpu.W.r0, .sig_magic = true, .op_mul = .nop },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.OutOfTextureData, run(&code, &e));
    }

    // Sampling with no memory behind the unit at all.
    {
        var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 3, TexScene.sampler_addr } };
        const code = prog(4, .{
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.NoTextureMemory, run(&code, &e));
    }

    // A second lookup on the first one's configuration: the queue is a FIFO the retiring write
    // consumes, which is why a shader that samples twice configures the unit twice.
    {
        var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 3, TexScene.sampler_addr }, .memory = &m };
        const code = prog(5, .{
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.TmuNotConfigured, run(&code, &e));
    }
}

test "a cube lookup retires through its own write address and is answered" {
    // `tmuscm` is how a shader asks for a cube lookup: the same two configuration words, but the
    // coordinates are a direction and the unit picks a face from the largest of them. It was
    // refused outright before, so a skybox or a reflection got a failed shader rather than a
    // picture.
    var scene = TexScene.init();
    var m = scene.memory();
    var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 3, TexScene.sampler_addr }, .memory = &m };
    const code = prog(4, .{
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmuscm, .mul_magic = true },
        .{ .op_mul = .nop },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(usize, 1), r.texture_lookups);
}

/// The half float a value becomes, as the test below wants to say it rather than as a number.
fn h16(v: f32) u32 {
    const bits: u16 = @bitCast(@as(f16, @floatCast(v)));
    return bits;
}

test "vfpack puts its first operand in the low half and its second in the high" {
    // Which way round this goes is the whole of it. A fragment shader packs red and green with
    // one of these and blue and alpha with the next, so a model that swapped the halves would
    // draw every colour with its channels in pairs the wrong way round -- a picture that looks
    // deliberate.
    var e: Env = .{ .uniforms = &.{ u(1.0), u(0.25) } };
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{
            .op_add = .vfpack,
            .add_a = .{ .mux = .a },
            .raddr_a = 1,
            .add_b = .{ .mux = .b },
            .raddr_b = 2,
            .add_waddr = qpu.W.vpm,
            .add_magic = true,
            .op_mul = .nop,
        },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(h16(1.0) | h16(0.25) << 16, r.vpmOut()[0][0]);
    // And the halves really are different values, so a model packing one of them twice cannot
    // pass by accident.
    try testing.expect(h16(1.0) != h16(0.25));
}

test "a vector multiply works on both halves at once, in sixteen-bit arithmetic" {
    // Two multiplies for the price of one, which is why a shader reaches for it. The arithmetic
    // is 16-bit throughout: computing in single precision and rounding at the end would agree on
    // these values and disagree on the ones a shader actually meets.
    const a_pair = h16(2.0) | h16(3.0) << 16;
    const b_pair = h16(0.5) | h16(4.0) << 16;
    var e: Env = .{ .uniforms = &.{ a_pair, b_pair } };
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{
            .op_add = .nop,
            .op_mul = .vfmul,
            .mul_a = .{ .mux = .a },
            .raddr_a = 1,
            .mul_b = .{ .mux = .b },
            .raddr_b = 2,
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
        },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    // 2 * 0.5 in the low half, 3 * 4 in the high -- not one multiply applied to both.
    try testing.expectEqual(h16(1.0) | h16(12.0) << 16, r.vpmOut()[0][0]);
}

test "a vector minimum and maximum pick a half at a time" {
    const a_pair = h16(1.0) | h16(8.0) << 16;
    const b_pair = h16(5.0) | h16(2.0) << 16;
    var e: Env = .{ .uniforms = &.{ a_pair, b_pair } };
    inline for (.{ qpu.AddOp.vfmin, qpu.AddOp.vfmax }) |op| {
        const code = prog(4, .{
            .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
            .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
            .{
                .op_add = op,
                .add_a = .{ .mux = .a },
                .raddr_a = 1,
                .add_b = .{ .mux = .b },
                .raddr_b = 2,
                .add_waddr = qpu.W.vpm,
                .add_magic = true,
                .op_mul = .nop,
            },
            .{ .op_mul = .nop },
        });
        const r = try run(&code, &e);
        // Each half answers for itself, so the two halves take their values from different
        // operands: a model that chose one operand for the whole register cannot do this.
        const want = if (op == .vfmin) h16(1.0) | h16(2.0) << 16 else h16(5.0) | h16(8.0) << 16;
        try testing.expectEqual(want, r.vpmOut()[0][0]);
    }
}

test "a vector operand's unpack rearranges the halves rather than widening one" {
    // The same three-bit field means different things to a 32-bit operation and a vector one:
    // `l` tells the first to widen the low half into a float, and `replicate_l_16` tells the
    // second to put the low half in both halves and stay 16-bit. A model that ran the one for
    // the other would hand a vector multiply a single-precision number to multiply halfwise.
    const a_pair = h16(3.0) | h16(7.0) << 16;
    const ones = h16(1.0) | h16(1.0) << 16;
    var e: Env = .{ .uniforms = &.{ a_pair, ones } };

    inline for (.{
        .{ qpu.InputUnpack.replicate_l_16, h16(3.0) | h16(3.0) << 16 },
        .{ qpu.InputUnpack.replicate_h_16, h16(7.0) | h16(7.0) << 16 },
        .{ qpu.InputUnpack.swap_16, h16(7.0) | h16(3.0) << 16 },
    }) |case| {
        const code = prog(4, .{
            .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
            .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
            .{
                .op_add = .nop,
                .op_mul = .vfmul,
                .mul_a = .{ .mux = .a, .unpack = case[0] },
                .raddr_a = 1,
                .mul_b = .{ .mux = .b },
                .raddr_b = 2,
                .mul_waddr = qpu.W.vpm,
                .mul_magic = true,
            },
            .{ .op_mul = .nop },
        });
        // Multiplying by one leaves the rearranged pair as it is, so what comes out is the
        // unpack and nothing else.
        const r = try run(&code, &e);
        try testing.expectEqual(@as(u32, case[1]), r.vpmOut()[0][0]);
    }
}

test "a thirty-two bit float replicated into both halves is narrowed first" {
    // This is the one that crosses between: the register holds a single 32-bit float, not a
    // pair, and a shader uses it to scale both halves of a pair by one value.
    var e: Env = .{ .uniforms = &.{ u(0.5), h16(4.0) | h16(6.0) << 16 } };
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{
            .op_add = .nop,
            .op_mul = .vfmul,
            .mul_a = .{ .mux = .a, .unpack = .replicate_32f_16 },
            .raddr_a = 1,
            .mul_b = .{ .mux = .b },
            .raddr_b = 2,
            .mul_waddr = qpu.W.vpm,
            .mul_magic = true,
        },
        .{ .op_mul = .nop },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(h16(2.0) | h16(3.0) << 16, r.vpmOut()[0][0]);
}

test "a tile-buffer write with configuration spends a uniform on it" {
    // The `u` form takes its specifier from the uniform stream, so the stream moves on by one.
    // A model that treated `tlbu` as `tlb` would leave every later `ldunif` reading its
    // neighbour's value -- a shader whose colours and coordinates are all one place out.
    var e: Env = .{ .uniforms = &.{ 0x1111_1111, 0x3f, 0x2222_2222 } };
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        // The colour word goes to the configured form, which takes 0x3f as the specifier.
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlbu, .mul_magic = true },
        // And the uniform after it is the third, not the second.
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(u8, 0x3f), r.tlb_conf);
    try testing.expectEqual(@as(u32, 0x1111_1111), r.tlb[0][0]);
    try testing.expectEqual(@as(u32, 0x2222_2222), r.vpmOut()[0][0]);
    // Three uniforms: the two the shader asked for and the one the write took.
    try testing.expectEqual(@as(usize, 3), r.uniforms_read);
}

test "a shader blending in its own code reads the colour the tile buffer already holds" {
    // A driver need not use the fixed-function blender at all: it can turn blending off, read the
    // destination into the shader and work out the result itself. Four channels of half float come
    // back as two words, red and green and then blue and alpha, so the two reads have to answer
    // two different words. Answering the first one twice puts red and green where blue and alpha
    // belong -- a picture whose channels are shuffled rather than one that is missing.
    var e: Env = .{ .tlb_color_in = &.{ splat(0xaaaa_bbbb), splat(0xcccc_dddd) } };
    const code = prog(4, .{
        .{ .sig = .{ .ldtlb = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldtlb = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlb, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.tlb, .mul_magic = true },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0xaaaa_bbbb), r.tlb[0][0]);
    try testing.expectEqual(@as(u32, 0xcccc_dddd), r.tlb[1][0]);
    try testing.expectEqual(@as(usize, 2), r.tlb_loads);
}

test "a frame that supplies no destination reads it as nought, rather than refusing the draw" {
    // Nothing in a frame has to supply one. A read that found no answer would have to refuse, and
    // a refused fragment is a primitive silently gone from the picture; answering nought keeps the
    // draw whole and leaves the wrongness where it can be seen.
    var e: Env = .{};
    const code = prog(2, .{
        .{ .sig = .{ .ldtlb = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlb, .mul_magic = true },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0), r.tlb[0][0]);
}

test "a tile-buffer read with configuration spends a uniform, as a write of one does" {
    // The `u` is the same `u`: the specifier comes from the uniform stream. A model that read the
    // colour without spending it would leave every later uniform one out of step -- the same fault
    // as treating `tlbu` as `tlb` on the way out, and as hard to see from the picture alone.
    var e: Env = .{ .uniforms = &.{ 0xffff_fffb, 0x2222_2222 }, .tlb_color_in = &.{splat(0x1111_1111)} };
    const code = prog(4, .{
        .{ .sig = .{ .ldtlbu = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        // The uniform after it is the second, the read having taken the first.
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 1, .mul_waddr = qpu.W.tlb, .mul_magic = true },
        .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.vpm, .mul_magic = true },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0x1111_1111), r.tlb[0][0]);
    try testing.expectEqual(@as(u32, 0x2222_2222), r.vpmOut()[0][0]);
    try testing.expectEqual(@as(usize, 2), r.uniforms_read);
}

test "a conditional colour write records which lanes drew" {
    // A fragment that fails its test writes nothing, and the pixel keeps what it had. Recording
    // the colour without the lanes would paint the rest of them whatever the register held,
    // which for a discarded fragment is a black pixel where there should be none.
    var e: Env = .{ .uniforms = &.{ 1, 7 } };
    const code = prog(4, .{
        .{ .sig = .{ .ldunifrf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        // Lane zero alone passes: compare the lane index against one.
        .{ .op_add = .eidx, .add_waddr = qpu.W.r0, .add_magic = true, .op_mul = .nop },
        .{
            .op_add = .sub,
            .add_a = .{ .mux = .r0 },
            .add_b = .{ .mux = .b },
            .raddr_b = 0, // the small immediate zero
            .sig = .{ .small_imm_b = true },
            .add_waddr = qpu.W.nop,
            .add_magic = true,
            .flags = .{ .apf = .pushz },
            .op_mul = .nop,
        },
        .{
            .op_add = .nop,
            .op_mul = .mov,
            .mul_a = .{ .mux = .a },
            .raddr_a = 1,
            .mul_waddr = qpu.W.tlb,
            .mul_magic = true,
            .flags = .{ .mc = .ifa },
        },
    });

    const r = try run(&code, &e);
    try testing.expectEqual(@as(u8, 1), r.tlb_len);
    try testing.expectEqual(@as(u16, 1), r.tlb_mask);
}

/// Plain memory for the general-access tests: no texture records in it, since a general access
/// reads none. Everything they write goes at or after 0x400.
const PlainScene = struct {
    ram: [0x1000]u8 = @splat(0),

    const at: u32 = 0x400;

    fn memory(s: *PlainScene) mmu.Mmu {
        return .{ .ram = &s.ram };
    }

    fn word(s: *const PlainScene, off: u32) u32 {
        return std.mem.readInt(u32, s.ram[at + off ..][0..4], .little);
    }
};

/// An add of a register-file word with itself, whose result the flags can then test. The flag
/// behaviour is the caller's, which is the whole of what these tests vary.
fn addSelf(rf: u6, flags: qpu.Flags) qpu.Alu {
    return .{
        .op_add = .add,
        .add_a = .{ .mux = .a },
        .add_b = .{ .mux = .a },
        .raddr_a = rf,
        .add_waddr = qpu.W.r1,
        .add_magic = true,
        .op_mul = .nop,
        .flags = flags,
    };
}

/// A multiply-slot move of a register-file word, whose result the flags can test. The slot
/// matters: the two update the same flags and a model can easily wire only one of them.
fn mulSelf(rf: u6, flags: qpu.Flags) qpu.Alu {
    return .{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .a },
        .raddr_a = rf,
        .mul_waddr = 60,
        .mul_magic = false,
        .flags = flags,
    };
}

/// Writes `v` to the VPM under condition `c`, which is how these tests read a flag back: the
/// word is taken either way and the lanes the condition kept out come through as zero, so what
/// the first lane holds says whether the flag kept it.
fn writeIf(v: u6, c: qpu.Cond) qpu.Alu {
    return .{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .b },
        .raddr_b = v,
        .sig = .{ .small_imm_b = true },
        .mul_waddr = qpu.W.vpm,
        .mul_magic = true,
        .flags = .{ .mc = c },
    };
}

test "an update narrows the flags already there rather than replacing them" {
    // The whole point of an update: a condition written inside a condition must not run in the
    // lanes the outer one turned off. A model that pushed instead would let it, and a shader
    // would draw in pixels its own `if` had already excluded.
    //
    // Push on a zero result, so flag A is every lane. Then update with `andnz` on a result that
    // is zero everywhere, which keeps the lanes whose result was *not* zero: none. A push there
    // would also leave none, so the telling pair is this against `andz` below -- what separates
    // them is that `andz`'s own test sets every lane, and only an and keeps them.
    var e: Env = .{ .uniforms = &.{0} };
    var code = prog(4, .{
        toRf(0),
        addSelf(0, .{ .apf = .pushz }),
        addSelf(0, .{ .auf = .andnz }),
        writeIf(7, .ifa),
    });
    var r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0), r.vpm_out[0][0]);

    // The same program with `andz`, whose test is also every lane, so the and leaves every lane.
    code[2] = qpu.encode(addSelf(0, .{ .auf = .andz })).?;
    e = .{ .uniforms = &.{0} };
    r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 7), r.vpm_out[0][0]);
}

test "an update tests the opposite of what its name says where the name says not" {
    // `andnz` keeps the live lanes whose result was not zero and `andz` the ones whose result
    // was. Reading the pair the wrong way round inverts every condition a compiler nests, which
    // is the kind of fault that draws a shape inside out rather than not at all.
    var e: Env = .{ .uniforms = &.{1} };
    // Flag A is every lane to begin with: push on a zero result, with rf0 holding one and the
    // push testing rf1, which is zero.
    var code = prog(4, .{
        toRf(0),
        addSelf(1, .{ .apf = .pushz }),
        // Now update on a result that is *not* zero anywhere. `andnz` keeps those lanes.
        addSelf(0, .{ .auf = .andnz }),
        writeIf(5, .ifa),
    });
    var r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 5), r.vpm_out[0][0]);

    // And `andz` on the same result keeps none of them.
    code[2] = qpu.encode(addSelf(0, .{ .auf = .andz })).?;
    e = .{ .uniforms = &.{1} };
    r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0), r.vpm_out[0][0]);
}

test "either slot can update the flags, not just the add slot" {
    // Both slots can narrow the same flags and a model that wired only one would leave a shader
    // that updates from the multiply slot running in lanes its condition had turned off --
    // which is the fault this whole mechanism exists to prevent, in the half that is easy to
    // forget because the add slot is the one a test reaches for first.
    var e: Env = .{ .uniforms = &.{0} };
    var code = prog(4, .{
        toRf(0),
        addSelf(0, .{ .apf = .pushz }), // flag A is every lane
        mulSelf(0, .{ .muf = .andnz }), // result zero, so `andnz` keeps none of them
        writeIf(7, .ifa),
    });
    var r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0), r.vpm_out[0][0]);

    // And `andz` from the same slot keeps every lane.
    code[2] = qpu.encode(mulSelf(0, .{ .muf = .andz })).?;
    e = .{ .uniforms = &.{0} };
    r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 7), r.vpm_out[0][0]);
}

test "an update leaves the second flag set where the last push put it" {
    // A push is a stack two deep and an update is not: an update rewrites A in place and leaves
    // B alone. A model that pushed instead would lose what the last push had set aside, and a
    // shader reading it back under `ifb` would act on the wrong lanes.
    var e: Env = .{ .uniforms = &.{ 0, 1 } };
    const code = prog(6, .{
        toRf(0), // zero
        toRf(1), // one
        // Push on a zero result: A is every lane.
        addSelf(0, .{ .apf = .pushz }),
        // Push again on a result that is not zero: A becomes none and the old A moves to B.
        addSelf(1, .{ .apf = .pushz }),
        // Update A. B must come through this untouched.
        addSelf(0, .{ .auf = .andz }),
        writeIf(9, .ifb),
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 9), r.vpm_out[0][0]);
}

test "the twelve ways of combining a flag with a test, and the refusal of the rest" {
    // Tested here rather than through a program because the encoder cannot build the refusal:
    // the three unnamed codes do not fit the field beside the bit that tells an add-slot update
    // from a multiply-slot one, so only a raw instruction word could carry one.
    //
    // `and` keeps what both had, `nor` what neither had, and an `n` inverts the test first.
    const all: u16 = 0xffff;
    const none: u16 = 0;
    const zero: Vec = @splat(0); // every lane zero, so `z` is every lane
    const one: Vec = @splat(1); // no lane zero, and none negative either

    try testing.expectEqual(all, try updateMask(.andz, all, zero, 0));
    try testing.expectEqual(none, try updateMask(.andz, all, one, 0));
    try testing.expectEqual(none, try updateMask(.andnz, all, zero, 0));
    try testing.expectEqual(all, try updateMask(.andnz, all, one, 0));

    // An update only ever narrows through an `and`: a lane the old flags did not have cannot
    // come back, however the test turns out.
    try testing.expectEqual(none, try updateMask(.andz, none, zero, 0));

    // `nor` is the one that can set a lane the old flags lacked -- neither had it.
    try testing.expectEqual(all, try updateMask(.norz, none, one, 0));
    try testing.expectEqual(none, try updateMask(.norz, none, zero, 0));
    try testing.expectEqual(all, try updateMask(.nornz, none, zero, 0));

    // The sign and the carry are the other two tests, read the same way.
    const negative: Vec = @splat(0x8000_0000);
    try testing.expectEqual(all, try updateMask(.andn, all, negative, 0));
    try testing.expectEqual(none, try updateMask(.andn, all, one, 0));
    try testing.expectEqual(all, try updateMask(.andc, all, zero, all));
    try testing.expectEqual(none, try updateMask(.andc, all, zero, none));

    // Nothing asked for leaves the flags exactly as they were.
    try testing.expectEqual(all, try updateMask(.none, all, one, 0));

    // And the three the hardware does not name are refused rather than read as a neighbour.
    try testing.expectError(error.Unimplemented, updateMask(@fromBackingInt(13), all, zero, 0));
}

test "the uniform address stream reads memory and walks forward a word at a time" {
    // The other uniform stream. A shader aims it with `unifa` and every load after takes the
    // word there and moves on four bytes, which is how it reads a uniform whose index it only
    // works out as it runs. A model that read the ordinary stream instead would hand back a
    // compile-time constant and the shader would index nothing.
    var scene: PlainScene = .{};
    var m = scene.memory();
    m.write32(PlainScene.at, 0x1111_1111);
    m.write32(PlainScene.at + 4, 0x2222_2222);
    m.write32(PlainScene.at + 8, 0x3333_3333);

    var e: Env = .{ .uniforms = &.{PlainScene.at}, .memory = &m };
    const code = prog(8, .{
        toRf(0),
        toUnit(0, qpu.W.unifa),
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 3, .sig_magic = false, .op_mul = .nop },
        toUnit(1, qpu.W.vpm),
        toUnit(2, qpu.W.vpm),
        toUnit(3, qpu.W.vpm),
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0x1111_1111), r.vpm_out[0][0]);
    try testing.expectEqual(@as(u32, 0x2222_2222), r.vpm_out[1][0]);
    try testing.expectEqual(@as(u32, 0x3333_3333), r.vpm_out[2][0]);
    try testing.expectEqual(@as(usize, 3), r.unifa_words_read);
    // One uniform, the address: the stream the loads read is memory, not that one.
    try testing.expectEqual(@as(usize, 1), r.uniforms_read);
}

test "reading the uniform address stream does not spend an ordinary uniform" {
    // Two streams, each with its own place in it. A model that moved the ordinary one along as
    // well would leave every `ldunif` after an array read holding its neighbour's value -- and
    // a shader that read a uniform before and after would see the two disagree, which is the
    // kind of fault that shows up as one wrong constant rather than as a failure.
    var scene: PlainScene = .{};
    var m = scene.memory();
    m.write32(PlainScene.at, 0x1111);
    m.write32(PlainScene.at + 4, 0x2222);

    // The address, then a uniform that must still be there when the shader asks for it.
    var e: Env = .{ .uniforms = &.{ PlainScene.at, 0xcafe }, .memory = &m };
    const code = prog(6, .{
        toRf(0),
        toUnit(0, qpu.W.unifa),
        .{ .sig = .{ .ldunifa = true }, .op_mul = .nop },
        .{ .sig = .{ .ldunifa = true }, .op_mul = .nop },
        toRf(1),
        toUnit(1, qpu.W.vpm),
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0xcafe), r.vpm_out[0][0]);
    try testing.expectEqual(@as(usize, 2), r.uniforms_read);
    try testing.expectEqual(@as(usize, 2), r.unifa_words_read);
}

test "a uniform address load whose result goes nowhere still moves the stream on" {
    // A compiler reaches a uniform it wants by loading the ones before it and throwing them
    // away, which is cheaper than writing the address again. So the step has to happen even
    // where nothing takes the word.
    var scene: PlainScene = .{};
    var m = scene.memory();
    m.write32(PlainScene.at, 0xdead);
    m.write32(PlainScene.at + 8, 0xfeed);

    var e: Env = .{ .uniforms = &.{PlainScene.at}, .memory = &m };
    const code = prog(6, .{
        toRf(0),
        toUnit(0, qpu.W.unifa),
        // Two into r5, which nothing reads, then the third into a register.
        .{ .sig = .{ .ldunifa = true }, .op_mul = .nop },
        .{ .sig = .{ .ldunifa = true }, .op_mul = .nop },
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        toUnit(1, qpu.W.vpm),
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0xfeed), r.vpm_out[0][0]);
    try testing.expectEqual(@as(usize, 3), r.unifa_words_read);
}

test "the uniform address is the shader's and not the lane's" {
    // Sixteen lanes, one stream: the words come back in the order the shader asked for them,
    // the same value in every lane. A model that kept an address a lane would hand each lane a
    // different word and an array read would come apart.
    var scene: PlainScene = .{};
    var m = scene.memory();
    m.write32(PlainScene.at, 0xabcd_1234);

    var e: Env = .{ .uniforms = &.{PlainScene.at}, .memory = &m };
    const code = prog(4, .{
        toRf(0),
        toUnit(0, qpu.W.unifa),
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
        toUnit(1, qpu.W.vpm),
    });
    const r = try run(&code, &e);
    for (0..lanes) |i| try testing.expectEqual(@as(u32, 0xabcd_1234), r.vpm_out[0][i]);
}

test "a uniform address load with no memory behind it is refused" {
    // The ordinary uniform stream needs no memory and this one does. A model that quietly read
    // zero would hand the shader an index of nothing and the array read would land at the base.
    var e: Env = .{ .uniforms = &.{0x400} };
    const code = prog(3, .{
        toRf(0),
        toUnit(0, qpu.W.unifa),
        .{ .sig = .{ .ldunifarf = true }, .sig_addr = 1, .sig_magic = false, .op_mul = .nop },
    });
    try testing.expectError(error.NoUnifaMemory, run(&code, &e));
}

/// Moves a register-file word to one of the unit's write addresses. Most of these tests are a
/// column of these, so saying it once keeps them readable.
fn toUnit(rf: u6, waddr: u6) qpu.Alu {
    return .{
        .op_add = .nop,
        .op_mul = .mov,
        .mul_a = .{ .mux = .a },
        .raddr_a = rf,
        .mul_waddr = waddr,
        .mul_magic = true,
    };
}

/// Takes the next uniform into register-file word `rf`.
fn toRf(rf: u6) qpu.Alu {
    return .{ .sig = .{ .ldunifrf = true }, .sig_addr = rf, .sig_magic = false, .op_mul = .nop };
}

/// An address in rf0 and a value in rf1 from the uniform stream, then the one stored at the
/// other. The data has to be queued before the address, since the address is what retires it.
fn storeProgram() [5]qpu.Inst {
    return prog(5, .{
        toRf(0),
        toRf(1),
        toUnit(1, qpu.W.tmud),
        toUnit(0, qpu.W.tmua),
        .{ .op_mul = .nop },
    });
}

test "a shader writes memory through the texture unit" {
    // The unit's second job, and the only way a compute shader produces anything. A model that
    // took `tmua` for a texture coordinate, or refused it, would run every compute shader to
    // completion and leave memory exactly as it found it.
    var scene: PlainScene = .{};
    var m = scene.memory();
    var e: Env = .{ .uniforms = &.{ PlainScene.at, 0xdead_beef }, .memory = &m };
    const code = storeProgram();
    const r = try run(&code, &e);

    try testing.expectEqual(@as(u32, 0xdead_beef), scene.word(0));
    try testing.expectEqual(@as(usize, 1), r.memory_stores);
    try testing.expectEqual(@as(usize, 0), r.memory_loads);
    // And nothing beyond the one word: a plain access is thirty-two bits, not a whole vector.
    try testing.expectEqual(@as(u32, 0), scene.word(4));
}

test "a shader reads memory back through the texture unit" {
    // No `tmud`, so the address alone is a load: what the unit was given is what tells it which
    // of the two this is. The word read is stored again further on, which is the only way a test
    // of this sees what the shader got.
    var scene: PlainScene = .{};
    std.mem.writeInt(u32, scene.ram[PlainScene.at..][0..4], 0x1234_5678, .little);
    var m = scene.memory();
    var e: Env = .{ .uniforms = &.{ PlainScene.at, PlainScene.at + 16 }, .memory = &m };
    const code = prog(7, .{
        toRf(0),
        toRf(1),
        toUnit(0, qpu.W.tmua),
        .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
        toUnit(2, qpu.W.tmud),
        toUnit(1, qpu.W.tmua),
        .{ .op_mul = .nop },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0x1234_5678), scene.word(16));
    try testing.expectEqual(@as(usize, 1), r.memory_loads);
    try testing.expectEqual(@as(usize, 1), r.memory_stores);
}

test "an atomic reads, changes and writes back in one go, answering with the old value" {
    // What a shader counting something every other lane is also counting depends on. The answer
    // is the value that was there *before*: Mesa turns an add of one into the increment
    // operation and an add of minus one into the decrement without adjusting the result
    // afterwards, so a model answering with the new value would make every such shader read one
    // too many.
    //
    // The operation is bits three to six of the access's configuration word, which a `tmuau`
    // takes from the uniform stream. Fifteen is a plain access; these are the rest.
    const atomic = struct {
        fn run32(op: u4, start: u32, data: u32, with_data: bool, reads: bool) !struct { mem: u32, got: Vec } {
            var scene: PlainScene = .{};
            std.mem.writeInt(u32, scene.ram[PlainScene.at..][0..4], start, .little);
            var m = scene.memory();
            // A thirty-two bit access, per-pixel, with the operation in place of Regular.
            const cfg: u32 = 0xffff_ff00 | @as(u32, op) << 3 | 7;
            if (with_data) {
                var e: Env = .{ .uniforms = &.{ PlainScene.at, data, cfg }, .memory = &m };
                const code = prog(6, .{
                    toRf(0),
                    toRf(1),
                    toUnit(1, qpu.W.tmud),
                    toUnit(0, qpu.W.tmuau),
                    .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
                    .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.vpm, .mul_magic = true },
                });
                const r = try run(&code, &e);
                return .{ .mem = scene.word(0), .got = r.vpm_out[0] };
            }
            var e: Env = .{ .uniforms = &.{ PlainScene.at, cfg }, .memory = &m };
            // A cache operation hands nothing back, so a program for one must not wait on an
            // `ldtmu`: there would be nothing to end the wait, which is the point of the last
            // case below.
            if (!reads) {
                const quiet = prog(3, .{
                    toRf(0),
                    toUnit(0, qpu.W.tmuau),
                    .{ .op_mul = .nop },
                });
                _ = try run(&quiet, &e);
                return .{ .mem = scene.word(0), .got = @splat(0) };
            }
            const code = prog(5, .{
                toRf(0),
                toUnit(0, qpu.W.tmuau),
                .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
                .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .a }, .raddr_a = 2, .mul_waddr = qpu.W.vpm, .mul_magic = true },
                .{ .op_mul = .nop },
            });
            const r = try run(&code, &e);
            return .{ .mem = scene.word(0), .got = r.vpm_out[0] };
        }
    }.run32;

    // Every lane names the same address here, so the operation happens sixteen times over, one
    // lane after another -- which is the guarantee an atomic exists to give. Each lane is handed
    // what was there when its own turn came, so lane one's answer is lane zero's work: a model
    // that read once, computed sixteen times and wrote once would give every lane the same old
    // value and leave a single step's worth behind in memory.
    {
        const a = try atomic(0, 100, 5, true, true);
        try testing.expectEqual(@as(u32, 100 + 16 * 5), a.mem);
        try testing.expectEqual(@as(u32, 100), a.got[0]);
        try testing.expectEqual(@as(u32, 105), a.got[1]);
    }
    {
        const a = try atomic(1, 1000, 5, true, true);
        try testing.expectEqual(@as(u32, 1000 - 16 * 5), a.mem);
        try testing.expectEqual(@as(u32, 1000), a.got[0]);
        try testing.expectEqual(@as(u32, 995), a.got[1]);
    }
    // Exchange puts the data there outright, so every lane after the first finds it already.
    {
        const a = try atomic(2, 100, 7, true, true);
        try testing.expectEqual(@as(u32, 7), a.mem);
        try testing.expectEqual(@as(u32, 100), a.got[0]);
        try testing.expectEqual(@as(u32, 7), a.got[1]);
    }
    // The unsigned and signed limits are four operations, not two, and reading a signed value as
    // unsigned is the mistake they exist to catch: minus one is the largest number there is
    // unsigned and almost the smallest signed. Each settles after the first lane.
    {
        try testing.expectEqual(@as(u32, 1), (try atomic(4, 0xffff_ffff, 1, true, true)).mem);
        try testing.expectEqual(@as(u32, 0xffff_ffff), (try atomic(5, 0xffff_ffff, 1, true, true)).mem);
        try testing.expectEqual(@as(u32, 0xffff_ffff), (try atomic(6, 0xffff_ffff, 1, true, true)).mem);
        try testing.expectEqual(@as(u32, 1), (try atomic(7, 0xffff_ffff, 1, true, true)).mem);
    }
    // And with data, the bitwise three. AND and OR settle after one lane; XOR does not, so its
    // sixteen turns land back where they started -- which is why the lane-by-lane answers are
    // what this checks and not just the word left in memory.
    {
        try testing.expectEqual(@as(u32, 0b1000), (try atomic(8, 0b1100, 0b1010, true, true)).mem);
        try testing.expectEqual(@as(u32, 0b1110), (try atomic(9, 0b1100, 0b1010, true, true)).mem);
        const x = try atomic(10, 0b1100, 0b1010, true, true);
        try testing.expectEqual(@as(u32, 0b1100), x.got[0]);
        try testing.expectEqual(@as(u32, 0b0110), x.got[1]);
        try testing.expectEqual(@as(u32, 0b1100), x.mem);
    }
    // The same three without data mean something else entirely: a step up, a step down, and
    // every bit turned over. This is the half a model is most likely to miss, the operation's
    // number saying "and", "or" and "xor" -- and the half Mesa reaches for most, since an
    // increment is how a shader counts and it needs no data word at all.
    {
        const inc = try atomic(8, 41, 0, false, true);
        try testing.expectEqual(@as(u32, 41 + 16), inc.mem);
        try testing.expectEqual(@as(u32, 41), inc.got[0]);
        try testing.expectEqual(@as(u32, 42), inc.got[1]);
        const dec = try atomic(9, 41, 0, false, true);
        try testing.expectEqual(@as(u32, 41 - 16), dec.mem);
        try testing.expectEqual(@as(u32, 41), dec.got[0]);
        const not = try atomic(10, 0, 0, false, true);
        try testing.expectEqual(@as(u32, 0), not.got[0]);
        try testing.expectEqual(@as(u32, 0xffff_ffff), not.got[1]);
    }
    // The read halves of the first five are cache operations. There is no cache here, so they
    // change nothing -- but they must not be taken for their write halves either, which with no
    // data would add a zero and hand back a result the shader is not waiting for.
    {
        const prefetch = try atomic(0, 77, 0, false, false);
        try testing.expectEqual(@as(u32, 77), prefetch.mem);
    }
}

test "a lane the condition masked out touches no memory" {
    // Which is the whole point of the mask here: a shader whose lanes are not all live must not
    // have the dead ones writing to whatever address their register happened to hold.
    var scene: PlainScene = .{};
    var m = scene.memory();
    var e: Env = .{ .uniforms = &.{ PlainScene.at, 0xdead_beef }, .memory = &m };
    var code = storeProgram();
    // The retiring write under a condition no lane satisfies, no flags having been pushed.
    var retire = toUnit(0, qpu.W.tmua);
    retire.flags.mc = .ifa;
    code[3] = qpu.encode(retire).?;
    _ = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0), scene.word(0));
}

test "the configuration says how many words move and how wide each of them is" {
    // A vector of two: two words of four bytes, from the two the shader queued. `tmuau` is the
    // form that takes a configuration, and it takes it from the uniform stream -- so a model
    // treating it as a plain `tmua` would leave the stream one short and every `ldunif` after it
    // reading its neighbour's value.
    {
        var scene: PlainScene = .{};
        var m = scene.memory();
        var e: Env = .{
            // The address and the two values, and then the configuration, which `tmuau` takes
            // from the stream where the shader's own loads have left it.
            .uniforms = &.{ PlainScene.at, 0x1111_1111, 0x2222_2222, 0xffff_ff7a },
            .memory = &m,
        };
        const code = prog(7, .{
            toRf(0),
            toRf(1),
            toRf(2),
            toUnit(1, qpu.W.tmud),
            toUnit(2, qpu.W.tmud),
            toUnit(0, qpu.W.tmuau),
            .{ .op_mul = .nop },
        });
        _ = try run(&code, &e);
        try testing.expectEqual(@as(u32, 0x1111_1111), scene.word(0));
        try testing.expectEqual(@as(u32, 0x2222_2222), scene.word(4));
    }

    // A byte: one byte, not four. Writing a word would trample the three after it, which belong
    // to whatever the shader put next to them.
    {
        var scene: PlainScene = .{};
        std.mem.writeInt(u32, scene.ram[PlainScene.at..][0..4], 0xffff_ffff, .little);
        var m = scene.memory();
        var e: Env = .{ .uniforms = &.{ PlainScene.at, 0x42, 0xffff_ff7d }, .memory = &m };
        const code = prog(5, .{
            toRf(0),
            toRf(1),
            toUnit(1, qpu.W.tmud),
            toUnit(0, qpu.W.tmuau),
            .{ .op_mul = .nop },
        });
        _ = try run(&code, &e);
        try testing.expectEqual(@as(u32, 0xffff_ff42), scene.word(0));
    }

    // And a byte read back signed, which a plain zero-extending read would get wrong by 256.
    {
        var scene: PlainScene = .{};
        scene.ram[PlainScene.at] = 0xf0;
        var m = scene.memory();
        var e: Env = .{
            .uniforms = &.{ PlainScene.at, PlainScene.at + 16, 0xffff_ff78 },
            .memory = &m,
        };
        const code = prog(7, .{
            toRf(0),
            toRf(1),
            toUnit(0, qpu.W.tmuau),
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
            toUnit(2, qpu.W.tmud),
            // A plain `tmua` for the store, which is a regular thirty-two bit access and so
            // writes the whole word a test can read back.
            toUnit(1, qpu.W.tmua),
            .{ .op_mul = .nop },
        });
        _ = try run(&code, &e);
        try testing.expectEqual(@as(u32, 0xffff_fff0), scene.word(16));
    }
}

test "an operation the field cannot mean is refused, not taken for a plain access" {
    // Eleven to fourteen name nothing: the chip defines zero to ten and fifteen. Reading one of
    // them as Regular would turn a shader's read-modify-write into a plain store and lose every
    // increment but the last, which looks like a race in the guest's own code rather than a gap
    // in the model -- so an operation with no meaning stops instead.
    for ([_]u4{ 11, 12, 13, 14 }) |op| {
        var scene: PlainScene = .{};
        var m = scene.memory();
        const cfg: u32 = 0xffff_ff00 | @as(u32, op) << 3 | 7;
        var e: Env = .{ .uniforms = &.{ PlainScene.at, 1, cfg }, .memory = &m };
        const code = prog(5, .{
            toRf(0),
            toRf(1),
            toUnit(1, qpu.W.tmud),
            toUnit(0, qpu.W.tmuau),
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.Unimplemented, run(&code, &e));
        try testing.expectEqual(@as(u32, 0), scene.word(0));
    }
}

test "a general access with no memory behind the unit is refused" {
    var e: Env = .{ .uniforms = &.{ PlainScene.at, 1 } };
    const code = storeProgram();
    try testing.expectError(error.NoTextureMemory, run(&code, &e));
}

test "a store spends the words it was queued, so the access after it is a load" {
    // The queue is a FIFO the retiring write empties. A model that left the words in it would
    // make every access after a store a store as well, writing the first one's data over
    // whatever the shader meant to read.
    var scene: PlainScene = .{};
    var m = scene.memory();
    var e: Env = .{
        .uniforms = &.{ PlainScene.at, 0xcafe_f00d, PlainScene.at + 32 },
        .memory = &m,
    };
    const code = prog(10, .{
        toRf(0), // where to store
        toRf(1), // what to store
        toRf(2), // where to copy it afterwards
        toUnit(1, qpu.W.tmud),
        toUnit(0, qpu.W.tmua),
        // Nothing queued this time, so the same address is a load.
        toUnit(0, qpu.W.tmua),
        .{ .sig = .{ .ldtmu = true }, .sig_addr = 3, .sig_magic = false, .op_mul = .nop },
        toUnit(3, qpu.W.tmud),
        toUnit(2, qpu.W.tmua),
        .{ .op_mul = .nop },
    });
    const r = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0xcafe_f00d), scene.word(0));
    try testing.expectEqual(@as(u32, 0xcafe_f00d), scene.word(32));
    try testing.expectEqual(@as(usize, 2), r.memory_stores);
    try testing.expectEqual(@as(usize, 1), r.memory_loads);
}

test "tmuau spends a uniform on its configuration and tmua does not" {
    // A model that treated the two alike would leave the stream one short, and every `ldunif`
    // after a general access would read its neighbour's value -- a shader that works right up
    // until the first time it touches memory.
    var scene: PlainScene = .{};
    var m = scene.memory();
    var e: Env = .{
        // An address, a value, a configuration, and then the address of a second copy, which
        // only lands where it should if the configuration came off the stream.
        .uniforms = &.{ PlainScene.at, 0x42, 0xffff_ff7d, PlainScene.at + 64 },
        .memory = &m,
    };
    const code = prog(8, .{
        toRf(0),
        toRf(1),
        toUnit(1, qpu.W.tmud),
        toUnit(0, qpu.W.tmuau),
        toRf(2),
        toUnit(1, qpu.W.tmud),
        toUnit(2, qpu.W.tmua),
        .{ .op_mul = .nop },
    });
    _ = try run(&code, &e);
    try testing.expectEqual(@as(u32, 0x42), scene.word(64));
}

test "a vector load brings back as many words as its kind names, and no more" {
    var scene: PlainScene = .{};
    std.mem.writeInt(u32, scene.ram[PlainScene.at..][0..4], 0xaaaa_aaaa, .little);
    std.mem.writeInt(u32, scene.ram[PlainScene.at + 4 ..][0..4], 0xbbbb_bbbb, .little);

    // Two words in, two words out, in the order memory holds them.
    {
        var m = scene.memory();
        var e: Env = .{
            .uniforms = &.{ PlainScene.at, PlainScene.at + 32, 0xffff_ff7a, 0xffff_ff7a },
            .memory = &m,
        };
        const code = prog(9, .{
            toRf(0),
            toRf(1),
            toUnit(0, qpu.W.tmuau),
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 3, .sig_magic = false, .op_mul = .nop },
            toUnit(2, qpu.W.tmud),
            toUnit(3, qpu.W.tmud),
            toUnit(1, qpu.W.tmuau),
            .{ .op_mul = .nop },
        });
        _ = try run(&code, &e);
        try testing.expectEqual(@as(u32, 0xaaaa_aaaa), scene.word(32));
        try testing.expectEqual(@as(u32, 0xbbbb_bbbb), scene.word(36));
    }

    // And nothing beyond them: a third `ldtmu` has nothing to take. A kind read as one word
    // wider would quietly hand the shader a third word, which is the one it did not ask for.
    {
        var m = scene.memory();
        var e: Env = .{ .uniforms = &.{ PlainScene.at, 0xffff_ff7a }, .memory = &m };
        const code = prog(7, .{
            toRf(0),
            toUnit(0, qpu.W.tmuau),
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 2, .sig_magic = false, .op_mul = .nop },
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 3, .sig_magic = false, .op_mul = .nop },
            .{ .sig = .{ .ldtmu = true }, .sig_addr = 4, .sig_magic = false, .op_mul = .nop },
            .{ .op_mul = .nop },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.OutOfTextureData, run(&code, &e));
    }
}

test "a branch lands four instructions on, after three delay slots have run" {
    // Where a relative branch counts from is not a detail: Mesa works the offset out as the
    // target minus the branch's own slot plus four, and its validator calls anything within
    // four of a branch a delay slot. So the three instructions after a branch run, and a zero
    // offset lands on the fourth. A model counting from the branch itself would jump three
    // instructions early -- into the middle of the block it was told to skip, which is how a
    // loop runs its body one time too many or an `if` executes the branch it should not.
    //
    // Each instruction writes the lane index to the VPM, so the number of writes says how many
    // of them ran: a marker is one word per lane and the count is what the test reads.
    const marker: qpu.Alu = .{
        .op_add = .eidx,
        .add_waddr = qpu.W.vpm,
        .add_magic = true,
        .op_mul = .nop,
    };
    const nop: qpu.Alu = .{ .op_mul = .nop };

    // A branch with a zero offset, then three markers in its delay slots, then a marker that
    // should be jumped over, then the one it lands on. Four markers run: the three delay slots
    // and the target. The fifth is the one the jump skips.
    {
        const code = [_]qpu.Inst{
            qpu.encodeBranch(.{ .bdi = 1, .offset = 8 }).?,
            qpu.encode(marker).?, // delay slot one
            qpu.encode(marker).?, // delay slot two
            qpu.encode(marker).?, // delay slot three
            qpu.encode(marker).?, // skipped: the branch lands past it
            qpu.encode(marker).?, // the target, at (0 + 4) * 8 + 8
            qpu.encode(nop).?,
        };
        var env: Env = .{};
        const r = try run(&code, &env);
        try testing.expectEqual(@as(usize, 4), r.vpm_out_len);
    }

    // The same program with the branch not taken runs every marker, which is what says the five
    // above were skipped by the jump and not by something else refusing to run them.
    {
        const code = [_]qpu.Inst{
            qpu.encode(nop).?,
            qpu.encode(marker).?,
            qpu.encode(marker).?,
            qpu.encode(marker).?,
            qpu.encode(marker).?,
            qpu.encode(marker).?,
            qpu.encode(nop).?,
        };
        var env: Env = .{};
        const r = try run(&code, &env);
        try testing.expectEqual(@as(usize, 5), r.vpm_out_len);
    }
}

test "an absolute branch is an address in memory, not a place in the program" {
    // An absolute target names somewhere in the core's own address space, and the program was
    // loaded at `code_addr`, so that is what turns the address into an instruction. A model
    // taking the target for an offset into the program would jump to the wrong instruction for
    // every shader not loaded at zero -- which is every real one.
    const marker: qpu.Alu = .{
        .op_add = .eidx,
        .add_waddr = qpu.W.vpm,
        .add_magic = true,
        .op_mul = .nop,
    };
    const nop: qpu.Alu = .{ .op_mul = .nop };
    const base: u32 = 0x1000;
    const code = [_]qpu.Inst{
        // Instruction five of a program loaded at 0x1000 sits at 0x1028.
        qpu.encodeBranch(.{ .bdi = 0, .offset = base + 5 * 8 }).?,
        qpu.encode(marker).?, // delay slot one
        qpu.encode(marker).?, // delay slot two
        qpu.encode(marker).?, // delay slot three
        qpu.encode(marker).?, // skipped
        qpu.encode(marker).?, // the target
        qpu.encode(nop).?,
    };
    var env: Env = .{ .code_addr = base };
    const r = try run(&code, &env);
    try testing.expectEqual(@as(usize, 4), r.vpm_out_len);

    // Told the program sits somewhere else, the same address is a different instruction -- so
    // the field is really being read, rather than the target happening to be right.
    var moved: Env = .{ .code_addr = base + 8 };
    const r2 = try run(&code, &moved);
    try testing.expectEqual(@as(usize, 5), r2.vpm_out_len);

    // A target below the program is not in it at all.
    var past: Env = .{ .code_addr = base + 0x100 };
    try testing.expectError(error.BadInstruction, run(&code, &past));
}

test "a branch that takes its target from a register says so rather than guessing" {
    // Two of the four destination modes read the link register or the register file, and this
    // core models neither. Read as relative they would branch somewhere plausible and run the
    // wrong code, which is worse than stopping: the shader would draw something subtly wrong
    // instead of saying it could not be run.
    const nop: qpu.Alu = .{ .op_mul = .nop };
    for ([_]u2{ 2, 3 }) |mode| {
        const code = [_]qpu.Inst{
            qpu.encodeBranch(.{ .bdi = mode, .offset = 8 }).?,
            qpu.encode(nop).?,
            qpu.encode(nop).?,
            qpu.encode(nop).?,
        };
        var env: Env = .{};
        try testing.expectError(error.Unimplemented, run(&code, &env));
    }
}

test "a quad derivative is the difference between neighbouring pixels, not zero" {
    // `fdx` and `fdy` read the pixel next door, which is why the rasteriser shades in quads.
    // Lane 0 and 1 are side by side and lane 2 is below lane 0, so a lane's neighbour across is
    // its number with bit zero flipped and its neighbour down is bit one flipped. A model that
    // answered zero -- the difference of a lane with itself -- would give every surface the
    // sharpest mipmap level and no edge any slope at all.
    const derivative = struct {
        fn of(op: qpu.AddOp) !Result {
            // `eidx` gives each lane its own number, which is the simplest ramp across a quad:
            // one step from lane to lane across and two from row to row.
            const code = prog(3, .{
                .{
                    .op_add = .eidx,
                    .add_waddr = qpu.W.r1,
                    .add_magic = true,
                    .op_mul = .nop,
                },
                .{
                    .op_add = .itof,
                    .add_a = .{ .mux = .r1 },
                    .add_waddr = qpu.W.r0,
                    .add_magic = true,
                    .op_mul = .nop,
                },
                .{
                    .op_add = op,
                    .add_a = .{ .mux = .r0 },
                    .add_b = .{ .mux = .r0 },
                    .add_waddr = qpu.W.vpm,
                    .add_magic = true,
                    .op_mul = .nop,
                },
            });
            var env: Env = .{};
            return run(&code, &env);
        }
    }.of;

    // Across is one lane away. Both lanes of a pair report the same difference: the chip gives a
    // quad one derivative, not one per lane.
    const rx = try derivative(.fdx);
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(rx.vpm_out[0][0])));
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(rx.vpm_out[0][1])));
    // Down is two lanes away, so the same ramp gives twice the step -- which is what tells the
    // two instructions apart at all.
    const ry = try derivative(.fdy);
    try testing.expectEqual(@as(f32, 2.0), @as(f32, @bitCast(ry.vpm_out[0][0])));
    try testing.expectEqual(@as(f32, 2.0), @as(f32, @bitCast(ry.vpm_out[0][2])));
    // And the second quad answers from its own four lanes, not from the first quad's.
    try testing.expectEqual(@as(f32, 1.0), @as(f32, @bitCast(rx.vpm_out[0][5])));
}

test "an automatic level of detail follows how fast the coordinate crosses the picture" {
    // The level is worked out from the rate the coordinate moves in *texels*, so the picture's
    // size is part of the sum. A model that differenced the normalised coordinate and forgot to
    // scale it would answer about minus six here instead of two, and read the sharpest level for
    // a texture being minified to a quarter of its size -- which is the shimmer mipmaps exist to
    // stop. One texel a pixel is level zero and every doubling climbs a level.
    const state: tex.TextureState = .{ .base = 0x1000, .width = 256, .height = 256, .format = .rgba8 };

    // Four texels of a 256-wide picture is 4/256 of the way across it.
    const step: f32 = 4.0 / 256.0;
    var sv: Vec = @splat(0);
    var tv: Vec = @splat(0);
    // Lane 1 is the pixel across from lane 0, so the step between them is the rate across.
    sv[1] = u(step);
    sv[3] = u(step);
    const across = autoLod(state, .{
        .coord_s = sv,
        .t = tv,
        .r = @splat(0),
        .unnormalized = false,
        .cube = false,
    });
    try testing.expectApproxEqAbs(@as(f32, 2.0), f(across[0]), 0.01);
    // Every lane of the quad gets the quad's answer, not one of its own.
    try testing.expectApproxEqAbs(@as(f32, 2.0), f(across[3]), 0.01);

    // The longer of the two steps is the one that counts, so the same distance travelled down
    // the picture instead of across it gives the same level. A model that only ever differenced
    // across would answer zero for this.
    sv = @splat(0);
    tv[2] = u(step); // lane 2 is the pixel below lane 0
    tv[3] = u(step);
    const down = autoLod(state, .{
        .coord_s = sv,
        .t = tv,
        .r = @splat(0),
        .unnormalized = false,
        .cube = false,
    });
    try testing.expectApproxEqAbs(@as(f32, 2.0), f(down[0]), 0.01);

    // A coordinate that does not move reads the base level rather than an infinity.
    const still = autoLod(state, .{
        .coord_s = @splat(0),
        .t = @splat(0),
        .r = @splat(0),
        .unnormalized = false,
        .cube = false,
    });
    try testing.expectEqual(@as(f32, 0.0), f(still[0]));
}
