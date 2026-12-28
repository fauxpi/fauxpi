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
//! The second difference is the register file. A VideoCore IV had two files of thirty-two, and
//! which one an operand came from was part of the operand. Here there is one flat space of
//! sixty-four write addresses, and a flag on each slot chooses between the register file and the
//! hardware beyond it: the tile buffer, the texture unit, the VPM and the special-function unit.
//! A write to address 7 is a pixel or a register depending on one bit.
//!
//! **What is not here.** The operations a shader compiler actually emits are executed; the rest
//! of the instruction set decodes (see `qpu42.zig`) and then stops with `error.Unimplemented`
//! rather than computing something plausible. Left out: the 16-bit vector operations (`vfmul`,
//! `vfmin`, `vfmax`, `vfpack`), the flag-stack manipulations beyond pushing and testing,
//! barriers and semaphores, and the quad-derivative instructions `fdx` and `fdy`. A shader that
//! uses one says so rather than drawing something wrong. The texture unit is here, but only the
//! lookups `v3d42_texture.zig` can answer: an unfiltered sample of one level, of a format it
//! reads.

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
    /// What the tile buffer already holds, which a blending shader reads.
    tlb_color_in: Vec = splat(0),
    /// Which samples each lane covers, as `msf` reports it.
    ms_mask: Vec = splat(0xf),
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
    return switch (c) {
        .none => 0xffff,
        .ifa => s.flag_a,
        .ifna => ~s.flag_a,
        .ifb => s.flag_b,
        .ifnb => ~s.flag_b,
        _ => 0,
    };
}

fn mergeLanes(old: Vec, new: Vec, mask: u16) Vec {
    var out = old;
    for (0..lanes) |i| {
        if (mask & (@as(u16, 1) << @intCast(i)) != 0) out[i] = new[i];
    }
    return out;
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
/// Answers a texture lookup, on the write that retires it. `coord_s` is that write's own value,
/// which is the S coordinate: the chip takes the last coordinate and the question together.
fn tmuLookup(s: *State, waddr: u6, coord_s: Vec) Error!void {
    const memory = s.env.memory orelse return error.NoTextureMemory;
    // A cube lookup picks a face from three coordinates and an explicit-LOD one reads a level
    // this does not build, so neither is answered with level zero and a straight face.
    if (waddr == qpu.W.tmuscm or waddr == qpu.W.tmuslod) return error.Unimplemented;
    if (s.tmu.cfg_len < 2) return error.TmuNotConfigured;
    const p0 = s.tmu.cfg[0];
    const p1 = s.tmu.cfg[1];
    // Both records are aligned, so the low bits of their addresses were free and the chip put
    // flags in them: how many words come back, and whether a word is a channel or two.
    const words: u8 = @truncate(p0 & 0xf);
    const wide = p1 & 1 != 0;
    // Two different things are easy to confuse here. A `tmusf` is a texelFetch: its coordinates
    // are *integers*, counted in texels, because that is what the shader language hands it. The
    // unnormalized bit in parameter 1 says the coordinates are floats that are *not* scaled by
    // the image's size, which is what a rectangle texture wants. Either way the coordinate ends
    // up in texels, but a model reading a texelFetch's integer as a float gets 1.4e-45 for one
    // and samples row zero for every row -- a texture squashed into its own top row.
    const fetch = waddr == qpu.W.tmusf;
    const unnormalized = fetch or p1 & 2 != 0;
    const state = tex.readTextureState(memory, p0 & ~@as(u32, 0xf));
    const sampler = tex.readSamplerState(memory, p1 & ~@as(u32, 0x7));
    if (words == 0 or words > s.tmu.out.len) return error.Unimplemented;

    for (0..lanes) |i| {
        const cs = if (fetch) @as(f32, @floatFromInt(coord_s[i])) else f(coord_s[i]);
        const ct = if (fetch) @as(f32, @floatFromInt(s.tmu.t[i])) else f(s.tmu.t[i]);
        const texel = tex.sample(memory, state, sampler, cs, ct, unnormalized) catch
            return error.Unimplemented;
        if (wide) {
            // One channel a word, as a float: what a shader asked for when it set the output
            // type, and what an integer or 32-bit float texture has to come back as.
            for (0..words) |w| s.tmu.out[w][i] = u(texel[w]);
        } else {
            // Two channels a word, the earlier one in the low half -- the unit's own packing,
            // and the reason a four-channel lookup costs two `ldtmu`s and not four.
            for (0..words) |w| {
                const lo: u16 = @bitCast(@as(f16, @floatCast(texel[w * 2])));
                const hi: u16 = @bitCast(@as(f16, @floatCast(texel[w * 2 + 1])));
                s.tmu.out[w][i] = @as(u32, lo) | @as(u32, hi) << 16;
            }
        }
    }
    s.tmu.out_len = words;
    s.tmu.out_read = 0;
    // The queue is spent: the next lookup is configured afresh, which is why a shader sampling
    // twice writes the configuration twice.
    s.tmu.cfg_len = 0;
    s.out.texture_lookups += 1;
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
        qpu.W.tmus, qpu.W.tmusf, qpu.W.tmuslod, qpu.W.tmuscm => try tmuLookup(s, waddr, v),
        // Every lane of r5 takes the same value, which is what a shader wants when it is
        // broadcasting a constant rather than a per-lane one.
        qpu.W.r5rep => s.acc[5] = splat(v[0]),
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
    var pc: usize = 0;
    var varying_idx: usize = 0;
    var vpm_idx: usize = 0;
    // A branch takes effect after the two instructions that follow it, the pipeline having
    // already read them. A compiler fills those slots deliberately, so they are run.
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
                const target = (pc + 1) * 8 + b.offset;
                if (target % 8 != 0) return error.BadInstruction;
                if (condMask(switch (b.cond) {
                    .always => .none,
                    .a0, .alla, .anya => .ifa,
                    .na0, .anyna, .allna => .ifna,
                    _ => .none,
                }, &s) != 0) {
                    branch_to = target / 8;
                    branch_delay = 2;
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
                    try writeResult(&s, a.sig_addr, a.sig_magic, env.tlb_color_in, 0xffff);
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
                if (a.sig.ldunifa or a.sig.ldunifarf or a.sig.ucb or a.sig.rotate) {
                    return error.Unimplemented;
                }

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
                    if (a.flags.auf != .none) return error.Unimplemented;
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
                    if (a.flags.muf != .none) return error.Unimplemented;
                }

                // A thread switch ends the program here: the other thread's turn is not
                // modelled, and a shader's last `thrsw` is how it says it has finished.
                if (a.sig.thrsw and a.op_add == .nop and a.op_mul == .nop) {
                    // Only the final pair of switches ends it; one in the middle is a yield,
                    // which costs nothing when there is no other thread to yield to.
                }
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
    // `fdx` compares a pixel with its neighbour in the quad, which needs the quad: a model with
    // sixteen independent lanes has nowhere to read the neighbour from.
    const code = prog(1, .{.{
        .op_add = .fdx,
        .add_a = .{ .mux = .r0 },
        .add_b = .{ .mux = .r1 },
        .add_waddr = qpu.W.r2,
        .add_magic = true,
        .op_mul = .nop,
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
    const p0 = TexScene.state_addr | 2; // two words come back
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
        .uniforms = &.{ 0, 1, TexScene.state_addr | 2, TexScene.sampler_addr },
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
        .uniforms = &.{ u(0.1), TexScene.state_addr | 4, TexScene.sampler_addr | 1 },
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
        var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 2, TexScene.sampler_addr } };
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
        var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 2, TexScene.sampler_addr }, .memory = &m };
        const code = prog(5, .{
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmus, .mul_magic = true },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.TmuNotConfigured, run(&code, &e));
    }

    // And a cube lookup, which picks a face this model does not build.
    {
        var e: Env = .{ .uniforms = &.{ TexScene.state_addr | 2, TexScene.sampler_addr }, .memory = &m };
        const code = prog(4, .{
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .sig = .{ .wrtmuc = true }, .op_mul = .nop },
            .{ .op_add = .nop, .op_mul = .mov, .mul_a = .{ .mux = .r0 }, .mul_waddr = qpu.W.tmuscm, .mul_magic = true },
            .{ .op_mul = .nop },
        });
        try testing.expectError(error.Unimplemented, run(&code, &e));
    }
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
