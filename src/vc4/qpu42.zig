//! Instruction encoding and decoding for the V3D 4.2 QPU (the shader processor in the BCM2711's
//! VideoCore VI).
//!
//! The VideoCore IV's QPU in `qpu.zig` is the same shape of machine -- 16 lanes of 32-bit SIMD,
//! an add slot and a mul slot in one 64-bit instruction, the same float format -- but this is a
//! different instruction set, not a revision of that one. Every field moved. Where the older
//! chip had one four-bit signal field naming one of sixteen things, this has five bits standing
//! for a combination of seventeen independent signals. Where the older chip chose an operation
//! from twenty-four add opcodes, this chooses from a space of 256, in which a single opcode may
//! stand for a whole family told apart by its operand selectors. And where the older chip wrote
//! its result to one of two register files or to a handful of special registers, this writes to
//! a flat space of sixty-four addresses, half of them the register file and half of them the
//! tile buffer, the texture unit, the VPM and the special-function unit, chosen by one flag.
//!
//! So nothing here is shared with `qpu.zig`, and that is the point: a V3D 4.2 program read as a
//! VideoCore IV's would not fault, it would quietly mean something else.
//!
//! The bit positions come from Mesa's `src/broadcom/qpu/qpu_pack.c`, which is the only written
//! description of this encoding there is, and were checked against the assembler Dazzle carries
//! in its own `src/vc4/v3d_qpu.zig`. Only version 4.2 is modelled: V3D 7.1 moved the operand
//! selectors, added two small-immediate signals and reassigned several opcodes, so a 7.1 table
//! read as a 4.2 one is wrong in exactly the way this file exists to avoid.

const std = @import("std");

/// One instruction. Both slots, every selector and every signal are in these 64 bits; there is
/// no second word and no prefix, so a program is an array of these and nothing else.
pub const Inst = u64;

// --- The instruction's fields, by bit position ---------------------------------------------
// An ALU instruction uses all of these. A branch reuses the space the add slot's opcode, write
// address and operand selectors occupy for its own target address and condition, which is why
// the two are told apart before anything else is read.

const SIG_SHIFT = 53; // 5 bits
const COND_SHIFT = 46; // 7 bits
const MM_BIT: u64 = 1 << 45; // the mul slot writes to the magic address space
const MA_BIT: u64 = 1 << 44; // the add slot does
const WADDR_M_SHIFT = 38; // 6 bits
const WADDR_A_SHIFT = 32; // 6 bits
const OP_ADD_SHIFT = 24; // 8 bits
const OP_MUL_SHIFT = 58; // 6 bits
const MUL_B_SHIFT = 21; // 3 bits
const MUL_A_SHIFT = 18; // 3 bits
const ADD_B_SHIFT = 15; // 3 bits
const ADD_A_SHIFT = 12; // 3 bits
const RADDR_A_SHIFT = 6; // 6 bits
const RADDR_B_SHIFT = 0; // 6 bits

const BRANCH_ADDR_LOW_SHIFT = 35; // 21 bits, the target's bits 3..23
const BRANCH_COND_SHIFT = 32; // 3 bits
const BRANCH_ADDR_HIGH_SHIFT = 24; // 8 bits, the target's bits 24..31
const BRANCH_MSFIGN_SHIFT = 21; // 2 bits
const BRANCH_BDI_SHIFT = 12; // 2 bits
const BRANCH_BDU_SHIFT = 15; // 3 bits
const BRANCH_UB_BIT: u64 = 1 << 14;

/// The seventeen things an instruction can ask for besides its two operations. They are not a
/// field of their own: five bits name one of a few dozen combinations, because the hardware
/// only allows the combinations that are useful together, and `sig_table` is that list.
///
/// Three of them are how a V3D 4.2 shader gets its data at all, and are the clearest break from
/// the VideoCore IV. There, a uniform arrived by reading a register and a varying by reading
/// another, each read advancing a hidden stream. Here the instruction says `ldunif`, `ldvary`
/// or `ldtmu` and names where the value lands, so the stream advances only when asked.
pub const Sig = packed struct(u17) {
    /// End this thread's turn: a QPU runs two fragment shader threads and swaps on this.
    thrsw: bool = false,
    /// Take the next uniform into r5.
    ldunif: bool = false,
    ldunifa: bool = false,
    /// Take the next uniform into the register this instruction names.
    ldunifrf: bool = false,
    ldunifarf: bool = false,
    /// Take the texture unit's answer.
    ldtmu: bool = false,
    /// Take the next varying, interpolated for this quad.
    ldvary: bool = false,
    ldvpm: bool = false,
    /// Read the tile buffer, which is how a shader blends against what is already there.
    ldtlb: bool = false,
    ldtlbu: bool = false,
    ucb: bool = false,
    rotate: bool = false,
    /// Write the texture unit's configuration rather than its coordinates.
    wrtmuc: bool = false,
    /// Operand B of the add slot is a small immediate rather than a register.
    small_imm_a: bool = false,
    small_imm_b: bool = false,
    small_imm_c: bool = false,
    small_imm_d: bool = false,

    /// Whether the signal needs somewhere to put what it loaded, which is what makes the seven
    /// bits at 46 the destination rather than the condition flags: an instruction that loads
    /// cannot also be conditional, because the two share the space.
    pub fn writesAddress(self: Sig) bool {
        return self.ldunifrf or self.ldunifarf or self.ldtmu or self.ldvary or
            self.ldvpm or self.ldtlb or self.ldtlbu;
    }
};

/// The combinations of signals the five-bit field can name, as V3D 4.2 assigns them. A gap is a
/// value the chip does not define, and a program holding one is not a program.
const sig_table = [32]?Sig{
    .{},
    .{ .thrsw = true },
    .{ .ldunif = true },
    .{ .thrsw = true, .ldunif = true },
    .{ .ldtmu = true },
    .{ .thrsw = true, .ldtmu = true },
    .{ .ldtmu = true, .ldunif = true },
    .{ .thrsw = true, .ldtmu = true, .ldunif = true },
    .{ .ldvary = true },
    .{ .thrsw = true, .ldvary = true },
    .{ .ldvary = true, .ldunif = true },
    .{ .thrsw = true, .ldvary = true, .ldunif = true },
    .{ .ldunifrf = true },
    .{ .thrsw = true, .ldunifrf = true },
    .{ .small_imm_b = true, .ldvary = true },
    .{ .small_imm_b = true },
    .{ .ldtlb = true },
    .{ .ldtlbu = true },
    .{ .wrtmuc = true },
    .{ .thrsw = true, .wrtmuc = true },
    .{ .ldvary = true, .wrtmuc = true },
    .{ .thrsw = true, .ldvary = true, .wrtmuc = true },
    .{ .ucb = true },
    .{ .rotate = true },
    .{ .ldunifa = true },
    .{ .ldunifarf = true },
    null,
    null,
    null,
    null,
    null,
    .{ .small_imm_b = true, .ldtmu = true },
};

/// When a slot's result is written at all. The flags it tests are the ones a previous
/// instruction pushed; `none` writes unconditionally.
pub const Cond = enum(u3) {
    none = 0,
    ifa = 1,
    ifb = 2,
    ifna = 3,
    ifnb = 4,
    _,
};

/// What a slot pushes onto the flag stack: the sign, the zero or the carry of its result.
pub const Pf = enum(u2) {
    none = 0,
    pushz = 1,
    pushn = 2,
    pushc = 3,
};

/// How a slot updates the flags already there, rather than pushing new ones.
pub const Uf = enum(u4) {
    none = 0,
    andz = 1,
    andnz = 2,
    nornz = 3,
    norz = 4,
    andn = 5,
    andnn = 6,
    nornn = 7,
    norn = 8,
    andc = 9,
    andnc = 10,
    nornc = 11,
    norc = 12,
    _,
};

/// The condition and flag behaviour of both slots, which share seven bits between them. Not
/// every combination fits, so the hardware allows a fixed list: at most one slot may be
/// conditional, or push, or update, at a time.
pub const Flags = struct {
    ac: Cond = .none,
    mc: Cond = .none,
    apf: Pf = .none,
    mpf: Pf = .none,
    auf: Uf = .none,
    muf: Uf = .none,
};

/// Where a slot reads an operand. The six accumulators are named directly; `a` and `b` stand
/// for the two register-file addresses the instruction carries, which both slots share -- so
/// four operands are chosen from at most two register reads plus the accumulators, and a
/// compiler that wants more has to spill.
pub const Mux = enum(u3) {
    r0 = 0,
    r1 = 1,
    r2 = 2,
    r3 = 3,
    r4 = 4,
    r5 = 5,
    a = 6,
    b = 7,
};

/// What a slot does to its result before writing it: nothing, or pack it into half of the
/// destination as a 16-bit float.
pub const OutputPack = enum(u2) {
    none = 0,
    l = 1,
    h = 2,
    _,
};

/// What a slot does to an operand before using it. A 32-bit float operation can take the
/// absolute value or widen one half of the register from a 16-bit float; a 16-bit vector
/// operation chooses which halves to pair up.
pub const InputUnpack = enum {
    none,
    abs,
    l,
    h,
    replicate_32f_16,
    replicate_l_16,
    replicate_h_16,
    swap_16,
};

fn float32Unpack(bits: u2) InputUnpack {
    return switch (bits) {
        0 => .abs,
        1 => .none,
        2 => .l,
        3 => .h,
    };
}

fn float16Unpack(bits: u3) ?InputUnpack {
    return switch (bits) {
        0 => .none,
        1 => .replicate_32f_16,
        2 => .replicate_l_16,
        3 => .replicate_h_16,
        4 => .swap_16,
        else => null,
    };
}

/// The write addresses that are not the register file. `magic` on a slot chooses this space
/// instead, and it is how a shader reaches everything outside itself: the accumulators, the
/// tile buffer it draws into, the texture unit it samples through, the VPM it hands vertices
/// to, and the special-function unit, whose results arrive in r4 an instruction later.
pub const W = struct {
    pub const r0: u6 = 0;
    pub const r1: u6 = 1;
    pub const r2: u6 = 2;
    pub const r3: u6 = 3;
    pub const r4: u6 = 4;
    pub const r5: u6 = 5;
    pub const nop: u6 = 6;
    pub const tlb: u6 = 7;
    pub const tlbu: u6 = 8;
    pub const unifa: u6 = 9;
    pub const tmul: u6 = 10;
    pub const tmud: u6 = 11;
    pub const tmua: u6 = 12;
    pub const tmuau: u6 = 13;
    pub const vpm: u6 = 14;
    pub const vpmu: u6 = 15;
    pub const sync: u6 = 16;
    pub const syncu: u6 = 17;
    pub const syncb: u6 = 18;
    pub const recip: u6 = 19;
    pub const rsqrt: u6 = 20;
    pub const exp: u6 = 21;
    pub const log: u6 = 22;
    pub const sin: u6 = 23;
    pub const rsqrt2: u6 = 24;
    pub const tmuc: u6 = 32;
    pub const tmus: u6 = 33;
    pub const tmut: u6 = 34;
    pub const tmur: u6 = 35;
    pub const tmui: u6 = 36;
    pub const tmub: u6 = 37;
    pub const tmudref: u6 = 38;
    pub const tmuoff: u6 = 39;
    pub const tmuscm: u6 = 40;
    pub const tmusf: u6 = 41;
    pub const tmuslod: u6 = 42;
    pub const r5rep: u6 = 55;
};

/// What the add slot can do. The slot is misnamed: it holds the integer and float arithmetic,
/// the bitwise operations, the conversions, the special-function requests and the instructions
/// that read the hardware's own state, and only the multiplies are elsewhere.
pub const AddOp = enum {
    fadd,
    faddnf,
    vfpack,
    add,
    sub,
    fsub,
    min,
    max,
    umin,
    umax,
    shl,
    shr,
    asr,
    ror,
    fmin,
    fmax,
    vfmin,
    band,
    bor,
    bxor,
    vadd,
    vsub,
    bnot,
    neg,
    flapush,
    flbpush,
    flpop,
    recip,
    setmsf,
    setrevf,
    nop,
    tidx,
    eidx,
    lr,
    vfla,
    vflna,
    vflb,
    vflnb,
    fxcd,
    xcd,
    fycd,
    ycd,
    msf,
    revf,
    iid,
    sampid,
    barrierid,
    tmuwt,
    vpmwt,
    flafirst,
    flnafirst,
    ldvpmv,
    ldvpmd,
    ldvpmp,
    ldvpmg,
    rsqrt,
    exp,
    log,
    sin,
    rsqrt2,
    fcmp,
    vfmax,
    fround,
    ftoin,
    ftrunc,
    ftoiz,
    ffloor,
    ftouz,
    fceil,
    ftoc,
    fdx,
    fdy,
    stvpmv,
    stvpmd,
    stvpmp,
    itof,
    clz,
    utof,
};

/// What the mul slot can do: the multiplies, and a move, and -- because the slot would
/// otherwise idle -- an add and a subtract as well.
pub const MulOp = enum {
    add,
    sub,
    umul24,
    vfmul,
    smul24,
    multop,
    fmov,
    mov,
    nop,
    fmul,
};

/// One operand as the instruction chose it.
pub const Operand = struct {
    mux: Mux = .r0,
    unpack: InputUnpack = .none,
};

/// One slot, decoded.
pub const Alu = struct {
    op_add: AddOp = .nop,
    add_a: Operand = .{},
    add_b: Operand = .{},
    add_waddr: u6 = W.nop,
    add_magic: bool = true,
    add_pack: OutputPack = .none,

    op_mul: MulOp = .nop,
    mul_a: Operand = .{},
    mul_b: Operand = .{},
    mul_waddr: u6 = W.nop,
    mul_magic: bool = true,
    mul_pack: OutputPack = .none,

    sig: Sig = .{},
    /// Where a loading signal puts what it loaded, when `sig.writesAddress()`.
    sig_addr: u6 = 0,
    sig_magic: bool = false,
    flags: Flags = .{},
    /// The two register-file addresses both slots read from.
    raddr_a: u6 = 0,
    raddr_b: u6 = 0,
};

/// Which lanes a branch consults before it is taken.
pub const BranchCond = enum(u3) {
    always = 0,
    a0 = 1,
    na0 = 2,
    alla = 3,
    anyna = 4,
    anya = 5,
    allna = 6,
    _,
};

/// A branch, which the VideoCore IV's QPU did not have as an instruction of its own: there, a
/// jump was a signal on an ordinary instruction. Here it is a form that reuses most of the add
/// slot's bits for a target, so a branch can carry neither arithmetic nor a condition code.
pub const Branch = struct {
    cond: BranchCond = .always,
    /// The target. For a relative branch (`bdi` 1) this is bytes from the instruction after the
    /// branch's delay slots; for an absolute one (`bdi` 0) it is the address itself.
    offset: u32 = 0,
    /// Whether to add the register file's `raddr_a` to the target.
    ub: bool = false,
    raddr_a: u6 = 0,
    msfign: u2 = 0,
    /// How the branch arrives at its target: 0 absolute, 1 relative, 2 the link register, 3 a
    /// register of the file.
    bdi: u2 = 0,
    /// The same, for the uniform stream's pointer, which only moves when `ub` is set.
    bdu: u3 = 0,
};

pub const Decoded = union(enum) {
    alu: Alu,
    branch: Branch,
};

fn field(inst: Inst, shift: u6, bits: u6) u32 {
    return @truncate((inst >> shift) & ((@as(u64, 1) << bits) - 1));
}

/// Reads one instruction. Returns null for a word the chip does not define, which is worth
/// distinguishing from an instruction that does nothing: a decoder that silently took an
/// undefined word for a `nop` would run past the end of a program it had misread.
pub fn decode(inst: Inst) ?Decoded {
    const sig_bits: u5 = @truncate(field(inst, SIG_SHIFT, 5));

    // The mul slot's opcode is what tells the two forms apart. Zero is not a mul operation, so
    // a word with no mul opcode is a branch -- if its signal field says so, and nothing else.
    if (field(inst, OP_MUL_SHIFT, 6) == 0) {
        if (sig_bits & 24 != 16) return null;
        return .{ .branch = .{
            .cond = @fromBackingInt(@intCast(field(inst, BRANCH_COND_SHIFT, 3))),
            .offset = (field(inst, BRANCH_ADDR_LOW_SHIFT, 21) << 3) |
                (field(inst, BRANCH_ADDR_HIGH_SHIFT, 8) << 24),
            .ub = inst & BRANCH_UB_BIT != 0,
            .raddr_a = @truncate(field(inst, RADDR_A_SHIFT, 6)),
            .msfign = @truncate(field(inst, BRANCH_MSFIGN_SHIFT, 2)),
            .bdi = @truncate(field(inst, BRANCH_BDI_SHIFT, 2)),
            .bdu = @truncate(field(inst, BRANCH_BDU_SHIFT, 3)),
        } };
    }

    const sig = sig_table[sig_bits] orelse return null;
    var a: Alu = .{
        .sig = sig,
        .raddr_a = @truncate(field(inst, RADDR_A_SHIFT, 6)),
        .raddr_b = @truncate(field(inst, RADDR_B_SHIFT, 6)),
        .add_waddr = @truncate(field(inst, WADDR_A_SHIFT, 6)),
        .add_magic = inst & MA_BIT != 0,
        .mul_waddr = @truncate(field(inst, WADDR_M_SHIFT, 6)),
        .mul_magic = inst & MM_BIT != 0,
    };

    const cond_bits: u7 = @truncate(field(inst, COND_SHIFT, 7));
    if (sig.writesAddress()) {
        a.sig_addr = @truncate(cond_bits & 0x3f);
        a.sig_magic = cond_bits & (1 << 6) != 0;
    } else {
        a.flags = unpackFlags(cond_bits) orelse return null;
    }

    if (!decodeAdd(inst, &a)) return null;
    if (!decodeMul(inst, &a)) return null;
    return .{ .alu = a };
}

/// Reads the seven bits both slots' conditions share. The hardware allows a fixed list of
/// combinations rather than any pairing, so a value outside it is not an instruction.
fn unpackFlags(bits: u7) ?Flags {
    var f: Flags = .{};
    if (bits & (1 << 6) != 0) {
        // Both slots are conditional; neither pushes or updates.
        const ac = (bits >> 0) & 3;
        const mc = (bits >> 4) & 3;
        if (ac == 3 or mc == 3) return null;
        f.ac = @fromBackingInt(@intCast(ac + @backingInt(Cond.ifa)));
        f.mc = @fromBackingInt(@intCast(mc + @backingInt(Cond.ifa)));
        return f;
    }
    if (bits & (1 << 5) != 0) {
        const c = (bits >> 2) & 3;
        if (c == 3) return null;
        if (bits & (1 << 4) != 0) {
            f.mc = @fromBackingInt(@intCast(c + @backingInt(Cond.ifa)));
            if (bits & 3 != 0) f.apf = @fromBackingInt(@intCast(@as(u2, @truncate(bits & 3))));
        } else {
            f.ac = @fromBackingInt(@intCast(c + @backingInt(Cond.ifa)));
            if (bits & 3 != 0) f.mpf = @fromBackingInt(@intCast(@as(u2, @truncate(bits & 3))));
        }
        return f;
    }
    // Neither slot is conditional: the low bits are a push or an update, for one slot or the
    // other as bit 4 says. Values below four are pushes and the rest updates.
    const low = bits & 0xf;
    const mul_slot = bits & (1 << 4) != 0;
    if (low < 4) {
        const pf: Pf = @fromBackingInt(@intCast(@as(u2, @truncate(low))));
        if (mul_slot) f.mpf = pf else f.apf = pf;
    } else {
        const uf: Uf = @fromBackingInt(@intCast(low - 4 + @backingInt(Uf.andz)));
        if (mul_slot) f.muf = uf else f.auf = uf;
    }
    return f;
}

fn decodeAdd(inst: Inst, a: *Alu) bool {
    const op: u8 = @truncate(field(inst, OP_ADD_SHIFT, 8));
    var mux_a: u3 = @truncate(field(inst, ADD_A_SHIFT, 3));
    var mux_b: u3 = @truncate(field(inst, ADD_B_SHIFT, 3));

    // The commutative float operations share an opcode range with their opposite, and are told
    // apart by which operand the assembler put first. The packer swaps the two when the order
    // would otherwise be ambiguous, so the order itself carries the last bit of the opcode.
    const ordered = blk: {
        const a_unp: u16 = (op >> 2) & 3;
        const b_unp: u16 = op & 3;
        break :blk a_unp * 8 + mux_a > b_unp * 8 + mux_b;
    };

    a.op_add = switch (op) {
        0...47 => if (ordered) .faddnf else .fadd,
        53...55, 57...59, 61...63 => .vfpack,
        56 => .add,
        60 => .sub,
        64...111 => .fsub,
        120 => .min,
        121 => .max,
        122 => .umin,
        123 => .umax,
        124 => .shl,
        125 => .shr,
        126 => .asr,
        127 => .ror,
        128...175 => if (ordered) .fmax else .fmin,
        176...180 => .vfmin,
        181 => .band,
        182 => .bor,
        183 => .bxor,
        184 => .vadd,
        185 => .vsub,
        186 => switch (mux_b) {
            0 => .bnot,
            1 => .neg,
            2 => .flapush,
            3 => .flbpush,
            4 => .flpop,
            5 => .recip,
            6 => .setmsf,
            7 => .setrevf,
        },
        187 => switch (mux_b) {
            0 => switch (mux_a) {
                0 => AddOp.nop,
                1 => .tidx,
                2 => .eidx,
                3 => .lr,
                4 => .vfla,
                5 => .vflna,
                6 => .vflb,
                7 => .vflnb,
            },
            1 => switch (mux_a) {
                0...2 => AddOp.fxcd,
                3 => .xcd,
                4...6 => .fycd,
                7 => .ycd,
            },
            2 => switch (mux_a) {
                0 => AddOp.msf,
                1 => .revf,
                2 => .iid,
                3 => .sampid,
                4 => .barrierid,
                5 => .tmuwt,
                6 => .vpmwt,
                7 => .flafirst,
            },
            3 => if (mux_a == 0) AddOp.flnafirst else return false,
            else => return false,
        },
        // A VPM load reads the input segment. The chip's manual names an output form of each
        // of these as well, but the encoding carries no bit to tell the two apart -- Mesa lists
        // them with identical masks and reads the input form -- and V3D 7.1 dropped the output
        // forms altogether. So there is one of each here rather than a pair guessed at.
        188 => switch (mux_b) {
            0 => AddOp.ldvpmv,
            1 => .ldvpmd,
            2 => .ldvpmp,
            3 => .rsqrt,
            4 => .exp,
            5 => .log,
            6 => .sin,
            7 => .rsqrt2,
        },
        189 => .ldvpmg,
        192...239 => .fcmp,
        240...244 => .vfmax,
        245 => switch (mux_b) {
            0...2 => AddOp.fround,
            3 => .ftoin,
            4...6 => .ftrunc,
            7 => .ftoiz,
        },
        246 => switch (mux_b) {
            0...2 => AddOp.ffloor,
            3 => .ftouz,
            4...6 => .fceil,
            7 => .ftoc,
        },
        247 => switch (mux_b) {
            0...2 => AddOp.fdx,
            4...6 => .fdy,
            else => return false,
        },
        // The three stores to the VPM are told apart by the write address, which they use as a
        // selector rather than as a destination -- so they write nothing and the field is free.
        248 => switch (a.add_waddr) {
            0 => AddOp.stvpmv,
            1 => .stvpmd,
            2 => .stvpmp,
            else => return false,
        },
        252 => switch (mux_b) {
            0...2 => AddOp.itof,
            3 => .clz,
            4...6 => .utof,
            else => return false,
        },
        else => return false,
    };

    // Where the opcode's low bits hold the operand and result packing, and where the operand
    // selectors hold it instead, both of which depend on the operation.
    switch (a.op_add) {
        .fadd, .faddnf, .fsub, .fmin, .fmax, .fcmp, .vfpack => {
            if (a.op_add != .vfpack and a.op_add != .fcmp) {
                a.add_pack = @fromBackingInt(@intCast(@as(u2, @truncate((op >> 4) & 3))));
            }
            var a_unp: u2 = @truncate((op >> 2) & 3);
            var b_unp: u2 = @truncate(op & 3);
            // Only the four operations whose operands commute are told apart by the order their
            // operands come in, so only those have an order to undo -- and within their ranges
            // `ordered` being true is exactly what named them. The other three share this field
            // layout and nothing else: `fsub` and `fcmp` have ranges of their own and `vfpack`
            // another, and swapping for them would decode a - b as b - a, and exchange the halves
            // of every pair a shader packs.
            const commutes = switch (a.op_add) {
                .fadd, .faddnf, .fmin, .fmax => true,
                else => false,
            };
            if (ordered and commutes) {
                std.mem.swap(u2, &a_unp, &b_unp);
                std.mem.swap(u3, &mux_a, &mux_b);
            }
            a.add_a.unpack = float32Unpack(a_unp);
            a.add_b.unpack = float32Unpack(b_unp);
        },
        .ffloor, .fround, .ftrunc, .fceil, .fdx, .fdy => {
            a.add_pack = @fromBackingInt(@intCast(@as(u2, @truncate(mux_b & 3))));
            a.add_a.unpack = float32Unpack(@truncate((op >> 2) & 3));
        },
        .ftoin, .ftoiz, .ftouz, .ftoc => {
            a.add_a.unpack = float32Unpack(@truncate((op >> 2) & 3));
        },
        .itof, .utof => {
            a.add_pack = @fromBackingInt(@intCast(@as(u2, @truncate(mux_b & 3))));
        },
        .vfmin, .vfmax => {
            a.add_a.unpack = float16Unpack(@truncate(op & 7)) orelse return false;
        },
        else => {},
    }

    a.add_a.mux = @fromBackingInt(@intCast(mux_a));
    a.add_b.mux = @fromBackingInt(@intCast(mux_b));
    return true;
}

fn decodeMul(inst: Inst, a: *Alu) bool {
    const op: u6 = @truncate(field(inst, OP_MUL_SHIFT, 6));
    const mux_a: u3 = @truncate(field(inst, MUL_A_SHIFT, 3));
    var mux_b: u3 = @truncate(field(inst, MUL_B_SHIFT, 3));

    a.op_mul = switch (op) {
        1 => .add,
        2 => .sub,
        3 => .umul24,
        4...8 => .vfmul,
        9 => .smul24,
        10 => .multop,
        14 => .fmov,
        15 => switch (mux_b) {
            0...3 => MulOp.fmov,
            4 => if (mux_a == 0) MulOp.nop else return false,
            7 => .mov,
            else => return false,
        },
        16...63 => .fmul,
        else => return false,
    };

    switch (a.op_mul) {
        .fmul => {
            // The multiply's opcodes start at 16, so the high nibble of its opcode counts from
            // one rather than from zero: a multiply with no packing at all is opcode 16. A
            // decoder that forgot to take the one back off would pack every result into half a
            // register, halving a shader's precision without failing anywhere.
            a.mul_pack = @fromBackingInt(@intCast(@as(u2, @truncate((((op >> 4) & 3) -% 1) & 3))));
            a.mul_a.unpack = float32Unpack(@truncate((op >> 2) & 3));
            a.mul_b.unpack = float32Unpack(@truncate(op & 3));
        },
        .fmov => {
            // A move's packing is spread across the opcode's low bit and the B selector, the
            // operation needing no second operand and the space being there.
            a.mul_pack = @fromBackingInt(@intCast(@as(u2, @truncate(((op & 1) << 1) | ((mux_b >> 2) & 1)))));
            a.mul_a.unpack = float32Unpack(@truncate(mux_b & 3));
            mux_b = 0;
        },
        .vfmul => {
            a.mul_a.unpack = if (op == 8) .swap_16 else float16Unpack(@truncate((op -% 4) & 7)) orelse return false;
        },
        else => {},
    }

    a.mul_a.mux = @fromBackingInt(@intCast(mux_a));
    a.mul_b.mux = @fromBackingInt(@intCast(mux_b));
    return true;
}

/// The forty-eight values a small immediate can stand for: the integers from -16 to 15, and the
/// powers of two from 2^-8 to 2^7 as floats. A compiler reaches for these so that a constant
/// costs no uniform, which is why nearly every shader uses them.
pub const small_immediates = [48]u32{
    0,
    1,
    2,
    3,
    4,
    5,
    6,
    7,
    8,
    9,
    10,
    11,
    12,
    13,
    14,
    15,
    @bitCast(@as(i32, -16)),
    @bitCast(@as(i32, -15)),
    @bitCast(@as(i32, -14)),
    @bitCast(@as(i32, -13)),
    @bitCast(@as(i32, -12)),
    @bitCast(@as(i32, -11)),
    @bitCast(@as(i32, -10)),
    @bitCast(@as(i32, -9)),
    @bitCast(@as(i32, -8)),
    @bitCast(@as(i32, -7)),
    @bitCast(@as(i32, -6)),
    @bitCast(@as(i32, -5)),
    @bitCast(@as(i32, -4)),
    @bitCast(@as(i32, -3)),
    @bitCast(@as(i32, -2)),
    @bitCast(@as(i32, -1)),
    0x3b800000,
    0x3c000000,
    0x3c800000,
    0x3d000000,
    0x3d800000,
    0x3e000000,
    0x3e800000,
    0x3f000000,
    0x3f800000,
    0x40000000,
    0x40800000,
    0x41000000,
    0x41800000,
    0x42000000,
    0x42800000,
    0x43000000,
};

/// What a small immediate's index stands for. An index past the table is not one the chip
/// defines, and reads as zero rather than as a wrong number.
pub fn smallImm(index: u6) u32 {
    return if (index < small_immediates.len) small_immediates[index] else 0;
}

// --- Encoding, which exists for the tests ---------------------------------------------------
// FauxPi never has to produce a V3D 4.2 program: the guest's own compiler does that. But a
// decoder is only as good as the words it is tried against, and writing those out by hand in
// hex proves nothing about the bit positions -- it repeats them. So the tests build
// instructions from a description and read them back, and this is what builds them.

/// An add-slot operation's opcode and, where the operation is one of a family sharing one, the
/// operand selectors that pick it out.
fn addDesc(op: AddOp) struct { opcode: u8, mux_a: u3 = 0, mux_b: u3 = 0 } {
    return switch (op) {
        .fadd, .faddnf => .{ .opcode = 0 },
        .vfpack => .{ .opcode = 53 },
        .add => .{ .opcode = 56 },
        .sub => .{ .opcode = 60 },
        .fsub => .{ .opcode = 64 },
        .min => .{ .opcode = 120 },
        .max => .{ .opcode = 121 },
        .umin => .{ .opcode = 122 },
        .umax => .{ .opcode = 123 },
        .shl => .{ .opcode = 124 },
        .shr => .{ .opcode = 125 },
        .asr => .{ .opcode = 126 },
        .ror => .{ .opcode = 127 },
        .fmin, .fmax => .{ .opcode = 128 },
        .vfmin => .{ .opcode = 176 },
        .band => .{ .opcode = 181 },
        .bor => .{ .opcode = 182 },
        .bxor => .{ .opcode = 183 },
        .vadd => .{ .opcode = 184 },
        .vsub => .{ .opcode = 185 },
        .bnot => .{ .opcode = 186, .mux_b = 0 },
        .neg => .{ .opcode = 186, .mux_b = 1 },
        .flapush => .{ .opcode = 186, .mux_b = 2 },
        .flbpush => .{ .opcode = 186, .mux_b = 3 },
        .flpop => .{ .opcode = 186, .mux_b = 4 },
        .recip => .{ .opcode = 186, .mux_b = 5 },
        .setmsf => .{ .opcode = 186, .mux_b = 6 },
        .setrevf => .{ .opcode = 186, .mux_b = 7 },
        .nop => .{ .opcode = 187, .mux_a = 0, .mux_b = 0 },
        .tidx => .{ .opcode = 187, .mux_a = 1, .mux_b = 0 },
        .eidx => .{ .opcode = 187, .mux_a = 2, .mux_b = 0 },
        .lr => .{ .opcode = 187, .mux_a = 3, .mux_b = 0 },
        .vfla => .{ .opcode = 187, .mux_a = 4, .mux_b = 0 },
        .vflna => .{ .opcode = 187, .mux_a = 5, .mux_b = 0 },
        .vflb => .{ .opcode = 187, .mux_a = 6, .mux_b = 0 },
        .vflnb => .{ .opcode = 187, .mux_a = 7, .mux_b = 0 },
        .fxcd => .{ .opcode = 187, .mux_a = 0, .mux_b = 1 },
        .xcd => .{ .opcode = 187, .mux_a = 3, .mux_b = 1 },
        .fycd => .{ .opcode = 187, .mux_a = 4, .mux_b = 1 },
        .ycd => .{ .opcode = 187, .mux_a = 7, .mux_b = 1 },
        .msf => .{ .opcode = 187, .mux_a = 0, .mux_b = 2 },
        .revf => .{ .opcode = 187, .mux_a = 1, .mux_b = 2 },
        .iid => .{ .opcode = 187, .mux_a = 2, .mux_b = 2 },
        .sampid => .{ .opcode = 187, .mux_a = 3, .mux_b = 2 },
        .barrierid => .{ .opcode = 187, .mux_a = 4, .mux_b = 2 },
        .tmuwt => .{ .opcode = 187, .mux_a = 5, .mux_b = 2 },
        .vpmwt => .{ .opcode = 187, .mux_a = 6, .mux_b = 2 },
        .flafirst => .{ .opcode = 187, .mux_a = 7, .mux_b = 2 },
        .flnafirst => .{ .opcode = 187, .mux_a = 0, .mux_b = 3 },
        .ldvpmv => .{ .opcode = 188, .mux_b = 0 },
        .ldvpmd => .{ .opcode = 188, .mux_b = 1 },
        .ldvpmp => .{ .opcode = 188, .mux_b = 2 },
        .rsqrt => .{ .opcode = 188, .mux_b = 3 },
        .exp => .{ .opcode = 188, .mux_b = 4 },
        .log => .{ .opcode = 188, .mux_b = 5 },
        .sin => .{ .opcode = 188, .mux_b = 6 },
        .rsqrt2 => .{ .opcode = 188, .mux_b = 7 },
        .ldvpmg => .{ .opcode = 189 },
        .fcmp => .{ .opcode = 192 },
        .vfmax => .{ .opcode = 240 },
        .fround => .{ .opcode = 245, .mux_b = 0 },
        .ftoin => .{ .opcode = 245, .mux_b = 3 },
        .ftrunc => .{ .opcode = 245, .mux_b = 4 },
        .ftoiz => .{ .opcode = 245, .mux_b = 7 },
        .ffloor => .{ .opcode = 246, .mux_b = 0 },
        .ftouz => .{ .opcode = 246, .mux_b = 3 },
        .fceil => .{ .opcode = 246, .mux_b = 4 },
        .ftoc => .{ .opcode = 246, .mux_b = 7 },
        .fdx => .{ .opcode = 247, .mux_b = 0 },
        .fdy => .{ .opcode = 247, .mux_b = 4 },
        .stvpmv, .stvpmd, .stvpmp => .{ .opcode = 248 },
        .itof => .{ .opcode = 252, .mux_b = 0 },
        .clz => .{ .opcode = 252, .mux_b = 3 },
        .utof => .{ .opcode = 252, .mux_b = 4 },
    };
}

fn mulDesc(op: MulOp) struct { opcode: u6, mux_a: u3 = 0, mux_b: u3 = 0 } {
    return switch (op) {
        .add => .{ .opcode = 1 },
        .sub => .{ .opcode = 2 },
        .umul24 => .{ .opcode = 3 },
        .vfmul => .{ .opcode = 4 },
        .smul24 => .{ .opcode = 9 },
        .multop => .{ .opcode = 10 },
        .fmov => .{ .opcode = 14 },
        .nop => .{ .opcode = 15, .mux_a = 0, .mux_b = 4 },
        .mov => .{ .opcode = 15, .mux_b = 7 },
        .fmul => .{ .opcode = 16 },
    };
}

/// How many operands an add-slot operation reads, which decides whether its selectors are a
/// choice or part of its opcode.
fn addSrcCount(op: AddOp) u2 {
    return switch (op) {
        .nop, .tidx, .eidx, .lr, .vfla, .vflna, .vflb, .vflnb, .fxcd, .xcd, .fycd, .ycd, .msf, .revf, .iid, .sampid, .barrierid, .tmuwt, .vpmwt, .flafirst, .flnafirst, .flpop, .setmsf, .setrevf => 0,
        .bnot, .neg, .recip, .rsqrt, .rsqrt2, .exp, .log, .sin, .itof, .utof, .clz, .fround, .ftoin, .ftrunc, .ftoiz, .ffloor, .ftouz, .fceil, .ftoc, .fdx, .fdy, .flapush, .flbpush, .ldvpmv, .ldvpmd, .ldvpmp => 1,
        else => 2,
    };
}

fn mulSrcCount(op: MulOp) u2 {
    return switch (op) {
        .nop => 0,
        .fmov, .mov => 1,
        else => 2,
    };
}

/// Builds an instruction from a decoded one, for the tests to read back. Only the forms the
/// tests use are handled faithfully; it is not a compiler's packer and makes no attempt at the
/// operand reordering the real one does to save a bit.
/// Builds a branch, the counterpart to `encode` for the other form. Returns null for a target
/// the form cannot carry: the low three bits of the address are not stored, instructions being
/// eight bytes, so a target that is not a multiple of eight cannot be said at all.
pub fn encodeBranch(b: Branch) ?Inst {
    if (b.offset % 8 != 0) return null;
    // The signal field is what marks the form, and only its top two bits are read: the decoder
    // checks `sig_bits & 24 == 16`, so sixteen is the value that says branch and nothing else.
    var inst: Inst = @as(u64, 16) << SIG_SHIFT;
    // The target is split in two, its low three bits dropped. Bits 3..23 sit in one field and
    // bits 24..31 in another, which is why a branch's address arrives in two pieces.
    inst |= @as(u64, (b.offset >> 3) & 0x1f_ffff) << BRANCH_ADDR_LOW_SHIFT;
    inst |= @as(u64, (b.offset >> 24) & 0xff) << BRANCH_ADDR_HIGH_SHIFT;
    inst |= @as(u64, @backingInt(b.cond)) << BRANCH_COND_SHIFT;
    inst |= @as(u64, b.raddr_a) << RADDR_A_SHIFT;
    inst |= @as(u64, b.msfign) << BRANCH_MSFIGN_SHIFT;
    inst |= @as(u64, b.bdi) << BRANCH_BDI_SHIFT;
    inst |= @as(u64, b.bdu) << BRANCH_BDU_SHIFT;
    if (b.ub) inst |= BRANCH_UB_BIT;
    return inst;
}

pub fn encode(a: Alu) ?Inst {
    var sig_bits: ?u5 = null;
    for (sig_table, 0..) |e, i| {
        if (e) |s| if (std.meta.eql(s, a.sig)) {
            sig_bits = @intCast(i);
            break;
        };
    }
    var inst: Inst = @as(u64, sig_bits orelse return null) << SIG_SHIFT;
    inst |= @as(u64, a.raddr_a) << RADDR_A_SHIFT;
    inst |= @as(u64, a.raddr_b) << RADDR_B_SHIFT;

    if (a.sig.writesAddress()) {
        var c: u7 = a.sig_addr;
        if (a.sig_magic) c |= 1 << 6;
        inst |= @as(u64, c) << COND_SHIFT;
    } else {
        inst |= @as(u64, packFlags(a.flags) orelse return null) << COND_SHIFT;
    }

    const ad = addDesc(a.op_add);
    var add_op: u8 = ad.opcode;
    var add_mux_a: u3 = if (addSrcCount(a.op_add) >= 1) @backingInt(a.add_a.mux) else ad.mux_a;
    var add_mux_b: u3 = if (addSrcCount(a.op_add) >= 2) @backingInt(a.add_b.mux) else ad.mux_b;
    var add_waddr = a.add_waddr;
    var add_magic = a.add_magic;
    switch (a.op_add) {
        .fadd, .faddnf, .fsub, .fmin, .fmax, .fcmp => {
            if (a.op_add != .fcmp) add_op |= @as(u8, @backingInt(a.add_pack)) << 4;
            var a_unp = packFloat32(a.add_a.unpack) orelse return null;
            var b_unp = packFloat32(a.add_b.unpack) orelse return null;
            const ordering = (@as(u16, a_unp) * 8 + add_mux_a) > (@as(u16, b_unp) * 8 + add_mux_b);
            if (((a.op_add == .fmin or a.op_add == .fadd) and ordering) or
                ((a.op_add == .fmax or a.op_add == .faddnf) and !ordering))
            {
                std.mem.swap(u2, &a_unp, &b_unp);
                std.mem.swap(u3, &add_mux_a, &add_mux_b);
            }
            add_op |= (@as(u8, a_unp) << 2) | b_unp;
        },
        // `vfpack` reads two ordinary floats, so its operand modes are the 32-bit ones -- but it
        // has no result packing of its own, the result being a pair already, and neither operand
        // may ask for an absolute value. Its opcode's low four bits are the two modes.
        .vfpack => {
            if (a.add_pack != .none) return null;
            const a_unp = packFloat32(a.add_a.unpack) orelse return null;
            const b_unp = packFloat32(a.add_b.unpack) orelse return null;
            if (a_unp == 0 or b_unp == 0) return null;
            add_op = (add_op & ~@as(u8, 0xf)) | (@as(u8, a_unp) << 2) | b_unp;
        },
        // A vector minimum or maximum takes its one operand mode in the opcode's low three bits.
        .vfmin, .vfmax => {
            const a_unp = packFloat16(a.add_a.unpack) orelse return null;
            if (a.add_b.unpack != .none) return null;
            add_op = (add_op & ~@as(u8, 7)) | a_unp;
        },
        .ffloor, .fround, .ftrunc, .fceil, .fdx, .fdy => {
            add_mux_b |= @backingInt(a.add_pack);
            const a_unp = packFloat32(a.add_a.unpack) orelse return null;
            if (a_unp == 0) return null;
            add_op = (add_op & ~@as(u8, 3 << 2)) | (@as(u8, a_unp) << 2);
        },
        .ftoin, .ftoiz, .ftouz, .ftoc => {
            const a_unp = packFloat32(a.add_a.unpack) orelse return null;
            if (a_unp == 0) return null;
            add_op |= @as(u8, a_unp) << 2;
        },
        .itof, .utof => add_mux_b |= @backingInt(a.add_pack),
        .stvpmv => {
            add_waddr = 0;
            add_magic = false;
        },
        .stvpmd => {
            add_waddr = 1;
            add_magic = false;
        },
        .stvpmp => {
            add_waddr = 2;
            add_magic = false;
        },
        else => {},
    }
    inst |= @as(u64, add_mux_a) << ADD_A_SHIFT;
    inst |= @as(u64, add_mux_b) << ADD_B_SHIFT;
    inst |= @as(u64, add_op) << OP_ADD_SHIFT;
    inst |= @as(u64, add_waddr) << WADDR_A_SHIFT;
    if (add_magic) inst |= MA_BIT;

    const md = mulDesc(a.op_mul);
    var mul_op: u6 = md.opcode;
    const mul_mux_a: u3 = if (mulSrcCount(a.op_mul) >= 1) @backingInt(a.mul_a.mux) else md.mux_a;
    var mul_mux_b: u3 = if (mulSrcCount(a.op_mul) >= 2) @backingInt(a.mul_b.mux) else md.mux_b;
    switch (a.op_mul) {
        .fmul => {
            mul_op += @as(u6, @backingInt(a.mul_pack)) << 4;
            const a_unp = packFloat32(a.mul_a.unpack) orelse return null;
            const b_unp = packFloat32(a.mul_b.unpack) orelse return null;
            mul_op |= (@as(u6, a_unp) << 2) | b_unp;
        },
        // The vector multiply's one operand mode counts up from its base opcode; its B operand
        // has no mode field at all, the five values having used the room up.
        .vfmul => {
            const a_unp = packFloat16(a.mul_a.unpack) orelse return null;
            if (a.mul_b.unpack != .none or a.mul_pack != .none) return null;
            mul_op += a_unp;
        },
        .fmov => {
            const pack: u3 = @backingInt(a.mul_pack);
            mul_op |= (pack >> 1) & 1;
            mul_mux_b = (pack & 1) << 2;
            mul_mux_b |= packFloat32(a.mul_a.unpack) orelse return null;
        },
        else => {},
    }
    inst |= @as(u64, mul_mux_a) << MUL_A_SHIFT;
    inst |= @as(u64, mul_mux_b) << MUL_B_SHIFT;
    inst |= @as(u64, mul_op) << OP_MUL_SHIFT;
    inst |= @as(u64, a.mul_waddr) << WADDR_M_SHIFT;
    if (a.mul_magic) inst |= MM_BIT;
    return inst;
}

/// The three bits a vector operation's operand mode encodes to. There is no `abs` here and no
/// widening: these are the rearrangements of a pair, and the four 32-bit modes cannot be said.
fn packFloat16(u: InputUnpack) ?u3 {
    return switch (u) {
        .none => 0,
        .replicate_32f_16 => 1,
        .replicate_l_16 => 2,
        .replicate_h_16 => 3,
        .swap_16 => 4,
        else => null,
    };
}

fn packFloat32(u: InputUnpack) ?u2 {
    return switch (u) {
        .abs => 0,
        .none => 1,
        .l => 2,
        .h => 3,
        else => null,
    };
}

fn packFlags(f: Flags) ?u7 {
    if (std.meta.eql(f, Flags{})) return 0;
    if (f.ac != .none and f.mc != .none) {
        if (f.apf != .none or f.mpf != .none or f.auf != .none or f.muf != .none) return null;
        var out: u7 = 1 << 6;
        out |= @as(u7, @backingInt(f.ac)) - @backingInt(Cond.ifa);
        out |= (@as(u7, @backingInt(f.mc)) - @backingInt(Cond.ifa)) << 4;
        return out;
    }
    if (f.ac != .none) {
        if (f.mc != .none or f.apf != .none or f.auf != .none or f.muf != .none) return null;
        var out: u7 = 1 << 5;
        out |= (@as(u7, @backingInt(f.ac)) - @backingInt(Cond.ifa)) << 2;
        out |= @backingInt(f.mpf);
        return out;
    }
    if (f.mc != .none) {
        if (f.mpf != .none or f.auf != .none or f.muf != .none) return null;
        var out: u7 = (1 << 5) | (1 << 4);
        out |= (@as(u7, @backingInt(f.mc)) - @backingInt(Cond.ifa)) << 2;
        out |= @backingInt(f.apf);
        return out;
    }
    if (f.apf != .none) return @backingInt(f.apf);
    if (f.mpf != .none) return (1 << 4) | @as(u7, @backingInt(f.mpf));
    if (f.auf != .none) return @as(u7, @backingInt(f.auf)) - @backingInt(Uf.andz) + 4;
    if (f.muf != .none) return (1 << 4) | (@as(u7, @backingInt(f.muf)) - @backingInt(Uf.andz) + 4);
    return null;
}

/// A `nop`, which is the instruction a program is padded with.
pub fn nop() Inst {
    return encode(.{}).?;
}

// --- Tests -----------------------------------------------------------------------------------

test "an instruction's fields are where the chip keeps them" {
    // Something in every field at once, so that a field read from the wrong place shows up as a
    // wrong value somewhere rather than as a plausible instruction.
    const inst = encode(.{
        .op_add = .add,
        .add_a = .{ .mux = .r3 },
        .add_b = .{ .mux = .a },
        .add_waddr = 37,
        .add_magic = false,
        .op_mul = .fmul,
        .mul_a = .{ .mux = .r1 },
        .mul_b = .{ .mux = .b },
        .mul_waddr = W.tlb,
        .mul_magic = true,
        .raddr_a = 11,
        .raddr_b = 29,
        .flags = .{ .ac = .ifa },
    }).?;

    const d = decode(inst).?.alu;
    try std.testing.expectEqual(AddOp.add, d.op_add);
    try std.testing.expectEqual(Mux.r3, d.add_a.mux);
    try std.testing.expectEqual(Mux.a, d.add_b.mux);
    try std.testing.expectEqual(@as(u6, 37), d.add_waddr);
    try std.testing.expect(!d.add_magic);
    try std.testing.expectEqual(MulOp.fmul, d.op_mul);
    try std.testing.expectEqual(Mux.r1, d.mul_a.mux);
    try std.testing.expectEqual(Mux.b, d.mul_b.mux);
    try std.testing.expectEqual(W.tlb, d.mul_waddr);
    try std.testing.expect(d.mul_magic);
    try std.testing.expectEqual(@as(u6, 11), d.raddr_a);
    try std.testing.expectEqual(@as(u6, 29), d.raddr_b);
    try std.testing.expectEqual(Cond.ifa, d.flags.ac);

    // And the fields really are at the bit positions Mesa's packing code gives, not merely
    // consistent between this file's own two halves
    try std.testing.expectEqual(@as(u64, 56), (inst >> 24) & 0xff); // the add opcode
    try std.testing.expectEqual(@as(u64, 37), (inst >> 32) & 0x3f); // the add write address
    try std.testing.expectEqual(@as(u64, 0), (inst >> 44) & 1); // which is not magic
    try std.testing.expectEqual(@as(u64, W.tlb), (inst >> 38) & 0x3f); // the mul write address
    try std.testing.expectEqual(@as(u64, 1), (inst >> 45) & 1); // which is
    try std.testing.expectEqual(@as(u64, 11), (inst >> 6) & 0x3f);
    try std.testing.expectEqual(@as(u64, 29), inst & 0x3f);
}

test "the commutative float operations are told apart by their operand order" {
    // `fmin` and `fmax` share an opcode range, as `fadd` and `faddnf` do: which one an
    // instruction means is carried by which operand the packer put first, there being no bit
    // left to say it. Read the order wrongly and a shader computes the opposite.
    for ([_]AddOp{ .fmin, .fmax, .fadd, .faddnf }) |op| {
        const inst = encode(.{
            .op_add = op,
            .add_a = .{ .mux = .r1 },
            .add_b = .{ .mux = .r2 },
            .add_waddr = 5,
            .add_magic = false,
            .op_mul = .nop,
        }).?;
        try std.testing.expectEqual(op, decode(inst).?.alu.op_add);
    }
}

test "a signal that loads names where the value goes, in place of the flags" {
    // The seven bits at 46 are the two slots' conditions, or the destination of whatever the
    // signal loaded -- never both. A shader reads a varying by asking for one of these.
    const inst = encode(.{
        .sig = .{ .ldvary = true },
        .sig_addr = 7,
        .sig_magic = false,
        .op_mul = .nop,
    }).?;
    const d = decode(inst).?.alu;
    try std.testing.expect(d.sig.ldvary);
    try std.testing.expectEqual(@as(u6, 7), d.sig_addr);
    try std.testing.expect(!d.sig_magic);
    try std.testing.expectEqual(Cond.none, d.flags.ac);

    // A uniform into a named register, with a thread switch alongside it: one five-bit value
    // stands for the pair, which is the whole reason the signals are a table and not a field
    const both = encode(.{
        .sig = .{ .ldunifrf = true, .thrsw = true },
        .sig_addr = 3,
        .sig_magic = true,
        .op_mul = .nop,
    }).?;
    const e = decode(both).?.alu;
    try std.testing.expect(e.sig.ldunifrf and e.sig.thrsw);
    try std.testing.expectEqual(@as(u6, 3), e.sig_addr);
    try std.testing.expect(e.sig_magic);
}

test "a small immediate stands in for a register read" {
    const inst = encode(.{
        .sig = .{ .small_imm_b = true },
        .op_add = .add,
        .add_a = .{ .mux = .r0 },
        .add_b = .{ .mux = .b },
        .raddr_b = 40, // 1.0
        .add_waddr = 1,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
    const d = decode(inst).?.alu;
    try std.testing.expect(d.sig.small_imm_b);
    try std.testing.expectEqual(Mux.b, d.add_b.mux);
    try std.testing.expectEqual(@as(u32, 0x3f800000), smallImm(d.raddr_b));
    // The integers run -16 to 15 before the powers of two begin
    try std.testing.expectEqual(@as(u32, 3), smallImm(3));
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -1))), smallImm(31));
    try std.testing.expectEqual(@as(u32, 0x43000000), smallImm(47));
}

test "a branch survives being encoded and read back" {
    // The target is stored in two pieces with its low three bits dropped, so a round trip is
    // what catches a field packed at the wrong shift or a piece of the address left behind.
    // A target above sixteen megabytes exercises the high piece, which a program small enough
    // to fit in the low one would never reach.
    const b: Branch = .{
        .cond = .anyna,
        .offset = (3 << 24) | (0x1234 << 3),
        .raddr_a = 21,
        .msfign = 2,
        .bdi = 3,
        .bdu = 5,
        .ub = true,
    };
    const back = decode(encodeBranch(b).?).?.branch;
    try std.testing.expectEqual(b.cond, back.cond);
    try std.testing.expectEqual(b.offset, back.offset);
    try std.testing.expectEqual(b.raddr_a, back.raddr_a);
    try std.testing.expectEqual(b.msfign, back.msfign);
    try std.testing.expectEqual(b.bdi, back.bdi);
    try std.testing.expectEqual(b.bdu, back.bdu);
    try std.testing.expectEqual(b.ub, back.ub);

    // An instruction is eight bytes, so the form has nowhere to put a target that is not a
    // multiple of eight rather than quietly rounding one.
    try std.testing.expect(encodeBranch(.{ .offset = 4 }) == null);
}

test "a branch is a form of its own, not an instruction with a signal" {
    // A VideoCore IV jumped by setting a signal on an ordinary instruction. Here the add slot's
    // bits are the target instead, and the two forms are told apart by the mul opcode being
    // zero -- which is why a decoder must check that before reading anything else.
    const inst: Inst = (@as(u64, 16) << SIG_SHIFT) |
        (@as(u64, 0x1234) << BRANCH_ADDR_LOW_SHIFT) |
        (@as(u64, @backingInt(BranchCond.anya)) << BRANCH_COND_SHIFT) |
        (@as(u64, 2) << BRANCH_ADDR_HIGH_SHIFT);
    const b = decode(inst).?.branch;
    try std.testing.expectEqual(BranchCond.anya, b.cond);
    try std.testing.expectEqual(@as(u32, (0x1234 << 3) | (2 << 24)), b.offset);

    // The same word with a mul operation in it is an ALU instruction and nothing to do with
    // branching, so the one bit pattern must not decode both ways
    try std.testing.expect(decode(inst | (@as(u64, 16) << OP_MUL_SHIFT)).? == .alu);
}

test "a word the chip does not define is not read as a nop" {
    // Signal 26 is a gap in V3D 4.2's table. Taking it for an instruction that does nothing
    // would let a decoder walk on through whatever follows a program it had misread.
    try std.testing.expectEqual(@as(?Decoded, null), decode((@as(u64, 26) << SIG_SHIFT) | (@as(u64, 16) << OP_MUL_SHIFT)));
    // Mul opcode 0 with a signal that is not a branch's is no instruction either
    try std.testing.expectEqual(@as(?Decoded, null), decode(0));
    // And an add opcode in one of the ranges the chip leaves out
    try std.testing.expectEqual(@as(?Decoded, null), decode((@as(u64, 16) << OP_MUL_SHIFT) | (@as(u64, 250) << OP_ADD_SHIFT)));
}

test "the operations a shader is built from all read back as themselves" {
    // Every operation Dazzle's shader compiler emits, through the encoder and back. The point
    // is the families that share an opcode: `recip` and `neg` are both opcode 186, `ftoiz` and
    // `fround` both 245, and `eidx` and `tmuwt` both 187, each picked out by a selector that a
    // decoder could read from the wrong place and still produce something that looks sensible.
    const ops = [_]AddOp{
        .add,   .sub,    .fadd,  .fsub,   .fmin,   .fmax,  .min,   .max,  .umin, .umax,
        .shl,   .shr,    .asr,   .bxor,   .bnot,   .neg,   .itof,  .utof, .clz,  .ftoiz,
        .ftoin, .ffloor, .fceil, .ftrunc, .fround, .recip, .rsqrt, .exp,  .log,  .eidx,
        .tidx,  .msf,    .iid,   .tmuwt,  .vpmwt,  .nop,
    };
    for (ops) |op| {
        const inst = encode(.{
            .op_add = op,
            .add_a = .{ .mux = .r1, .unpack = if (op == .ftoiz or op == .ftoin or op == .ffloor or
                op == .fceil or op == .ftrunc or op == .fround) .none else .none },
            .add_b = .{ .mux = .r2 },
            .add_waddr = 9,
            .add_magic = false,
            .op_mul = .nop,
        }) orelse {
            std.debug.print("could not encode {t}\n", .{op});
            return error.EncodeFailed;
        };
        const got = decode(inst) orelse {
            std.debug.print("could not decode {t}\n", .{op});
            return error.DecodeFailed;
        };
        try std.testing.expectEqual(op, got.alu.op_add);
    }

    for ([_]MulOp{ .fmul, .umul24, .smul24, .add, .sub, .mov, .fmov, .nop }) |op| {
        const inst = encode(.{
            .op_add = .nop,
            .op_mul = op,
            .mul_a = .{ .mux = .r1 },
            .mul_b = .{ .mux = .r2 },
            .mul_waddr = 4,
            .mul_magic = false,
        }).?;
        try std.testing.expectEqual(op, decode(inst).?.alu.op_mul);
    }
}

test "a multiply's output packing counts from its opcode's base, not from zero" {
    // `fmul` occupies opcodes 16 to 63, so the bits that say how to pack its result read one
    // higher than they mean. An ordinary multiply -- no packing -- is opcode 16, not opcode 0.
    for ([_]OutputPack{ .none, .l, .h }) |pack| {
        const inst = encode(.{
            .op_add = .nop,
            .op_mul = .fmul,
            .mul_a = .{ .mux = .r0 },
            .mul_b = .{ .mux = .r1 },
            .mul_pack = pack,
            .mul_waddr = 1,
            .mul_magic = true,
        }).?;
        try std.testing.expectEqual(pack, decode(inst).?.alu.mul_pack);
    }
    // And the plainest multiply there is really does sit at 16
    const plain = encode(.{
        .op_add = .nop,
        .op_mul = .fmul,
        .mul_a = .{ .mux = .r0 },
        .mul_b = .{ .mux = .r1 },
        .mul_waddr = 1,
        .mul_magic = true,
    }).?;
    try std.testing.expectEqual(@as(u64, 16 | (1 << 2) | 1), (plain >> OP_MUL_SHIFT) & 0x3f);
}

test "the special-function unit is reached by writing to it, not by an opcode" {
    // A VideoCore IV computed a reciprocal by writing the operand to one of four special
    // registers and reading r4 two instructions later. A VideoCore VI keeps that route -- these
    // write addresses -- and adds `recip`, `rsqrt`, `exp` and `log` as add-slot operations as
    // well, so a shader may use either and a model has to answer for both.
    const inst = encode(.{
        .op_add = .add,
        .add_a = .{ .mux = .r0 },
        .add_b = .{ .mux = .r1 },
        .add_waddr = W.recip,
        .add_magic = true,
        .op_mul = .nop,
    }).?;
    const d = decode(inst).?.alu;
    try std.testing.expectEqual(W.recip, d.add_waddr);
    try std.testing.expect(d.add_magic);
}

test "a store to the VPM uses its write address as a selector" {
    // The three forms share opcode 248 and are told apart by the write-address field, which
    // they therefore cannot use to say where the result goes -- they have no result.
    for ([_]AddOp{ .stvpmv, .stvpmd, .stvpmp }) |op| {
        const inst = encode(.{
            .op_add = op,
            .add_a = .{ .mux = .r0 },
            .add_b = .{ .mux = .r1 },
            .op_mul = .nop,
        }).?;
        const d = decode(inst).?.alu;
        try std.testing.expectEqual(op, d.op_add);
        try std.testing.expect(!d.add_magic);
    }
    // The fourth value of that field is not an operation
    try std.testing.expectEqual(@as(?Decoded, null), decode((@as(u64, 15) << OP_MUL_SHIFT) |
        (@as(u64, 4) << MUL_B_SHIFT) | (@as(u64, 248) << OP_ADD_SHIFT) | (@as(u64, 3) << WADDR_A_SHIFT)));
}

test "a vector operation's operand mode survives the round trip" {
    // The decoder understood these modes before the encoder could write one, so every program
    // built here asked for the default and got it, and nothing noticed. A mode that encodes to
    // the base opcode reads back as `none` whatever was asked for, which is the quiet kind of
    // wrong: the instruction assembles, runs, and uses the wrong halves.
    const modes = [_]InputUnpack{ .none, .replicate_32f_16, .replicate_l_16, .replicate_h_16, .swap_16 };
    for (modes) |mode| {
        for ([_]AddOp{ .vfmin, .vfmax }) |op| {
            const inst = encode(.{
                .op_add = op,
                .add_a = .{ .mux = .r0, .unpack = mode },
                .add_b = .{ .mux = .r1 },
                .add_waddr = 3,
                .add_magic = false,
                .op_mul = .nop,
            }).?;
            const back = decode(inst).?.alu;
            try std.testing.expectEqual(op, back.op_add);
            try std.testing.expectEqual(mode, back.add_a.unpack);
        }

        const mul = encode(.{
            .op_add = .nop,
            .op_mul = .vfmul,
            .mul_a = .{ .mux = .r0, .unpack = mode },
            .mul_b = .{ .mux = .r1 },
            .mul_waddr = 4,
            .mul_magic = false,
        }).?;
        const back = decode(mul).?.alu;
        try std.testing.expectEqual(MulOp.vfmul, back.op_mul);
        try std.testing.expectEqual(mode, back.mul_a.unpack);
    }

    // `vfpack` reads two ordinary floats, so it takes the 32-bit modes on both operands -- and
    // neither may be `abs`, there being no room in its opcode for the fourth value.
    for ([_]InputUnpack{ .none, .l, .h }) |am| {
        for ([_]InputUnpack{ .none, .l, .h }) |bm| {
            const inst = encode(.{
                .op_add = .vfpack,
                .add_a = .{ .mux = .r0, .unpack = am },
                .add_b = .{ .mux = .r1, .unpack = bm },
                .add_waddr = 5,
                .add_magic = false,
                .op_mul = .nop,
            }).?;
            const back = decode(inst).?.alu;
            try std.testing.expectEqual(AddOp.vfpack, back.op_add);
            try std.testing.expectEqual(am, back.add_a.unpack);
            try std.testing.expectEqual(bm, back.add_b.unpack);
        }
    }
    try std.testing.expect(encode(.{
        .op_add = .vfpack,
        .add_a = .{ .mux = .r0, .unpack = .abs },
        .add_b = .{ .mux = .r1 },
        .add_waddr = 5,
        .add_magic = false,
        .op_mul = .nop,
    }) == null);
}

test "only the commutative operations have their operand order undone" {
    // Four of the float operations are told apart by which order their operands come in, so the
    // packer swaps them and the decoder swaps back. Three more share that field layout and are
    // named by ranges of their own -- and swapping those would be a silent disaster: `a - b`
    // read back as `b - a`, and every packed pair with its halves exchanged.
    const cases = [_]struct { op: AddOp, keeps_order: bool }{
        .{ .op = .fsub, .keeps_order = true },
        .{ .op = .fcmp, .keeps_order = true },
        .{ .op = .vfpack, .keeps_order = true },
        // These two the packer really does reorder, and it says so by the opcode it chose.
        .{ .op = .fadd, .keeps_order = false },
        .{ .op = .fmin, .keeps_order = false },
    };
    for (cases) |c| {
        // Operands chosen so the ordering test is true: the A selector sorts above the B one.
        const inst = encode(.{
            .op_add = c.op,
            .add_a = .{ .mux = .r1 },
            .add_b = .{ .mux = .r0 },
            .add_waddr = 3,
            .add_magic = false,
            .op_mul = .nop,
        }).?;
        const back = decode(inst).?.alu;
        if (c.keeps_order) {
            try std.testing.expectEqual(c.op, back.op_add);
            try std.testing.expectEqual(Mux.r1, back.add_a.mux);
            try std.testing.expectEqual(Mux.r0, back.add_b.mux);
        } else {
            // A commutative one comes back as itself and not as its mirror -- `fadd` and not
            // `faddnf` -- which is the whole purpose of the ordering. Its two operands may have
            // been exchanged on the way, and for these operations that changes no answer.
            try std.testing.expectEqual(c.op, back.op_add);
            const pair = [_]Mux{ back.add_a.mux, back.add_b.mux };
            try std.testing.expect(
                (pair[0] == .r1 and pair[1] == .r0) or (pair[0] == .r0 and pair[1] == .r1),
            );
        }
    }
}
