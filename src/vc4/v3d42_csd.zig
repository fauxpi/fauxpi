//! The compute shader dispatcher of the V3D 4.2 core: the CSD.
//!
//! A compute job does not go through a control list at all. The driver writes seven registers --
//! how many work groups in each dimension, how they are grouped, where the shader is and where
//! its uniforms are -- and the write to the first of them is what starts the job, which is why
//! the driver writes it last. There is no binning, no tile, and nothing to rasterise: the only
//! thing a compute shader produces is what it writes to memory through the texture unit.
//!
//! Shared memory is worth a word, because it looks like a gap and is not one. There is no
//! register for it anywhere in the CSD: the driver allocates a buffer of its own, big enough for
//! every work group's slice, and passes its address to the shader as an ordinary uniform. A
//! shared variable is then reached through the texture unit's general memory access like any
//! other address, which this model already answers. Nothing here has to know.
//!
//! Barriers are a real gap. A batch runs to completion here before the next one starts, so an
//! invocation that waits at a barrier for one in a later batch would wait for something that has
//! not happened -- and cannot, without running the batches interleaved. `barrierid` is refused
//! rather than answered, so a shader that uses one says so.
//!
//! The grouping is the part worth explaining. The chip runs sixteen invocations at a time, one
//! to a lane, and calls that a batch. Work groups are gathered into supergroups of `wgs_per_sg`,
//! and a supergroup's invocations are cut into batches in order, so a work group smaller than
//! sixteen shares a batch with its neighbours and one larger than sixteen spans several. What a
//! lane is told about itself therefore has to be worked out from where it falls in all of that,
//! and a model that handed every lane work group zero would run a thousand invocations of the
//! same one.

const std = @import("std");
const qpu = @import("qpu42.zig");
const sim = @import("qpu42_sim.zig");
const mmu = @import("v3d42_mmu.zig");
const record = @import("v3d42_shader.zig");

/// The most instructions a compute shader may have and the most uniforms it may be given, as
/// the rest of this model bounds a shader.
const max_program = 512;
const max_uniforms = max_program;

/// A batch is sixteen invocations, one to a lane, which is the width of the QPU.
pub const batch_invocations = 16;

/// The seven configuration registers, read out as what they mean.
pub const Config = struct {
    /// How many work groups the dispatch is, in each dimension, and what to add to the index of
    /// each -- the latter for a dispatch that is a part of a larger grid, which is how a
    /// partial re-run of a job names the part it is.
    num_wgs: [3]u32 = @splat(0),
    wg_offset: [3]u32 = @splat(0),
    /// Invocations in a work group. The field is eight bits, so a work group of the largest
    /// size the chip allows, 256, is written as zero and read back as one here.
    wg_size: u32 = 0,
    /// Work groups in a supergroup. Four bits, so sixteen is written as zero in the same way.
    wgs_per_sg: u32 = 0,
    /// Batches in a supergroup, and batches in the whole dispatch. The driver computes both and
    /// the chip is told rather than working them out, which is why a model has to agree with the
    /// driver's arithmetic exactly: run one batch too few and the last invocations never happen,
    /// one too many and a work group is done twice.
    batches_per_sg: u32 = 0,
    num_batches: u32 = 0,
    /// The highest supergroup identifier the dispatch uses, which the chip needs for its own
    /// bookkeeping and a model does not: the supergroups are walked in order here.
    max_sg_id: u32 = 0,
    /// Whether this job may run at the same time as the one before it. Read and then ignored,
    /// and that is not a gap: overlapping is an optimisation the chip may take, and running the
    /// jobs one after another is a valid way to run them either way. A driver that needed them
    /// separated clears the bit, and separated is what it gets.
    overlap_with_prev: bool = false,
    /// Where the shader is, with the same flags in the low bits as a shader record carries, and
    /// where its uniform stream starts.
    shader: record.ShaderAddr = .{
        .code = 0,
        .uniforms = 0,
        .four_way_threadable = false,
        .start_in_final_thread_section = false,
        .propagate_nans = false,
    },
};

/// Reads the configuration out of the seven registers, which are `CSD_QUEUED_CFG0` on.
pub fn readConfig(cfg: [7]u32) Config {
    return .{
        .num_wgs = .{ cfg[0] >> 16, cfg[1] >> 16, cfg[2] >> 16 },
        .wg_offset = .{ cfg[0] & 0xffff, cfg[1] & 0xffff, cfg[2] & 0xffff },
        .wg_size = if (cfg[3] & 0xff == 0) 256 else cfg[3] & 0xff,
        .wgs_per_sg = if (cfg[3] >> 8 & 0xf == 0) 16 else cfg[3] >> 8 & 0xf,
        .batches_per_sg = (cfg[3] >> 12 & 0xff) + 1,
        .max_sg_id = cfg[3] >> 20 & 0x3f,
        .overlap_with_prev = cfg[3] >> 26 & 1 != 0,
        .num_batches = cfg[4] +% 1,
        .shader = record.shaderAddrOf(cfg[5], cfg[6]),
    };
}

/// How many of the payload's top bits hold the invocation's index within its work group. The
/// field shares sixteen bits with the work group's own index in the supergroup, and where the
/// two meet depends on the work group's size: the driver's compiler computes this and the
/// shader's own shifts are built from it, so a model reading the pair any other way hands a
/// shader someone else's numbers.
pub fn localInvocationIndexBits(wg_size: u32) u5 {
    const n = @max(wg_size, 64);
    const pow2 = std.math.ceilPowerOfTwoAssert(u32, n);
    return @intCast(@ctz(pow2));
}

/// Which work group the `linear`th of a dispatch is, the dispatch's own offset added. They are
/// counted off with x moving fastest, which is the order the grid is cut into supergroups in:
/// a model picking the other order would put a different set of work groups in each supergroup,
/// which is what they share their memory with.
pub fn workGroupOf(c: Config, linear: u32) [3]u32 {
    const x = linear % c.num_wgs[0];
    const y = linear / c.num_wgs[0] % c.num_wgs[1];
    const z = linear / (c.num_wgs[0] *% c.num_wgs[1]);
    return .{ x +% c.wg_offset[0], y +% c.wg_offset[1], z +% c.wg_offset[2] };
}

/// What a dispatch did, which is what says whether it did anything at all.
pub const Result = struct {
    batches: u32 = 0,
    /// Invocations whose lane was live. A batch at the end of a supergroup may be part empty,
    /// and so may the last supergroup, so this is not simply sixteen times the batches.
    invocations: u32 = 0,
    stores: usize = 0,
    /// The first batch whose shader could not be run, if one could not be. A compute job whose
    /// shader reaches for something this model does not have stops there rather than running
    /// nine hundred more batches that will each fail the same way, and what stopped it.
    failed_at: ?u32 = null,
    failed_with: ?sim.Error = null,
};

/// Runs a dispatch: every batch of it, with each lane told which invocation it is.
pub fn dispatch(m: *mmu.Mmu, c: Config) Result {
    var out: Result = .{};
    const total_wgs = c.num_wgs[0] *% c.num_wgs[1] *% c.num_wgs[2];
    // A dimension of zero is no work at all, which is what a driver writes when an application
    // dispatches an empty grid. The chip runs nothing and raises the done interrupt anyway.
    if (total_wgs == 0 or c.num_batches == 0) return out;

    var code_buf: [max_program]qpu.Inst = undefined;
    const code = record.readProgram(m, c.shader.code, &code_buf) orelse return out;
    var unif_buf: [max_uniforms]u32 = undefined;
    for (&unif_buf, 0..) |*w, i| w.* = m.read32(c.shader.uniforms +% @as(u32, @intCast(i * 4)));

    // Where the invocation's own index starts in the second payload word. Never more than
    // twenty-six, the index being at least six bits wide, so the shift always fits.
    const lii_shift: u5 = @intCast(32 - @as(u6, localInvocationIndexBits(c.wg_size)));
    const sg_invocations = c.wgs_per_sg *% c.wg_size;

    for (0..c.num_batches) |b| {
        const batch: u32 = @intCast(b);
        const sg = batch / c.batches_per_sg;
        const in_sg = batch % c.batches_per_sg;

        var payload: [2]sim.Vec = @splat(@as(sim.Vec, @splat(0)));
        var active: u16 = 0;
        for (0..batch_invocations) |lane| {
            const inv = in_sg * batch_invocations + @as(u32, @intCast(lane));
            // Past the end of the supergroup's own invocations: the chip rounds a supergroup up
            // to whole batches, so the last batch of one may be part empty.
            if (inv >= sg_invocations) continue;
            const wg_in_sg = inv / c.wg_size;
            const lii = inv % c.wg_size;
            const wg = sg *% c.wgs_per_sg +% wg_in_sg;
            // And past the end of the dispatch: the last supergroup may be a part one.
            if (wg >= total_wgs) continue;

            const at = workGroupOf(c, wg);
            payload[0][lane] = at[0] & 0xffff | (at[1] & 0xffff) << 16;
            payload[1][lane] = at[2] & 0xffff |
                (wg_in_sg & 0xffff) << 16 |
                lii << lii_shift;
            active |= @as(u16, 1) << @intCast(lane);
            out.invocations += 1;
        }
        out.batches += 1;
        if (active == 0) continue;

        var env: sim.Env = .{
            .uniforms = &unif_buf,
            .memory = m,
            .compute = true,
            .cs_payload = payload,
            .active_lanes = active,
        };
        const r = sim.run(code, &env) catch |err| {
            out.failed_at = batch;
            out.failed_with = err;
            return out;
        };
        out.stores += r.memory_stores;
    }
    return out;
}

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Memory for a dispatch: a shader at 0x1000, its uniforms at 0x2000 and its output at 0x3000.
const Job = struct {
    ram: [0x8000]u8 = @splat(0),

    const code_addr: u32 = 0x1000;
    const uniform_addr: u32 = 0x2000;
    const out_addr: u32 = 0x3000;

    fn memory(j: *Job) mmu.Mmu {
        return .{ .ram = &j.ram };
    }

    fn put(j: *Job, at: u32, v: u32) void {
        std.mem.writeInt(u32, j.ram[at..][0..4], v, .little);
    }

    fn word(j: *const Job, off: u32) u32 {
        return std.mem.readInt(u32, j.ram[out_addr + off ..][0..4], .little);
    }

    /// Writes a program where the dispatcher will look for it.
    fn program(j: *Job, code: []const qpu.Inst) void {
        for (code, 0..) |inst, i| {
            std.mem.writeInt(u64, j.ram[code_addr + i * 8 ..][0..8], inst, .little);
        }
    }

    /// Writes the uniform stream.
    fn uniforms(j: *Job, words: []const u32) void {
        for (words, 0..) |w, i| j.put(uniform_addr + @as(u32, @intCast(i * 4)), w);
    }
};

/// Builds a program from instruction descriptions, as the simulator's own tests do.
fn prog(comptime n: usize, descs: [n]qpu.Alu) [n]qpu.Inst {
    var out: [n]qpu.Inst = undefined;
    for (descs, 0..) |d, i| out[i] = qpu.encode(d).?;
    return out;
}

/// Takes the next uniform into register-file word `rf`.
fn toRf(rf: u6) qpu.Alu {
    return .{ .sig = .{ .ldunifrf = true }, .sig_addr = rf, .sig_magic = false, .op_mul = .nop };
}

/// Moves a register-file word to one of the texture unit's write addresses.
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

/// A shader that writes payload word `store_rf` at `out_addr + 4 * x`, x being the work group's
/// index in the first dimension -- word 0 for the indices themselves, word 2 for the second of
/// the pair. The smallest compute shader that shows whether each invocation
/// was told anything different from its neighbours.
///
/// Register-file words 0 and 2 are the payload, so the three constants it needs go above them:
/// where to write, how far to shift, and the mask that takes the y index off the top of the
/// word. The uniform stream holds the three in that order.
fn payloadShader(store_rf: u6) [9]qpu.Inst {
    return prog(9, .{
        toRf(1),
        toRf(5),
        toRf(6),
        // rf3 = rf0 & 0xffff, the x index on its own.
        .{
            .op_add = .band,
            .add_a = .{ .mux = .a },
            .raddr_a = 0,
            .add_b = .{ .mux = .b },
            .raddr_b = 6,
            .add_waddr = 3,
            .add_magic = false,
            .op_mul = .nop,
        },
        // rf3 <<= 2, as a byte offset.
        .{
            .op_add = .shl,
            .add_a = .{ .mux = .a },
            .raddr_a = 3,
            .add_b = .{ .mux = .b },
            .raddr_b = 5,
            .add_waddr = 3,
            .add_magic = false,
            .op_mul = .nop,
        },
        // rf4 = rf1 + rf3.
        .{
            .op_add = .add,
            .add_a = .{ .mux = .a },
            .raddr_a = 1,
            .add_b = .{ .mux = .b },
            .raddr_b = 3,
            .add_waddr = 4,
            .add_magic = false,
            .op_mul = .nop,
        },
        // Whichever payload word the caller asked for is what gets written.
        toUnit(store_rf, qpu.W.tmud),
        toUnit(4, qpu.W.tmua),
        .{ .op_mul = .nop },
    });
}

/// The seven configuration words for a dispatch of `wgs` work groups of `wg_size` invocations,
/// grouped `wgs_per_sg` to a supergroup -- the driver's own arithmetic, which the chip is told
/// rather than working out.
fn configWords(wgs: [3]u32, wg_size: u32, wgs_per_sg: u32) [7]u32 {
    const num_wgs = wgs[0] * wgs[1] * wgs[2];
    const batches_per_sg = (wgs_per_sg * wg_size + 15) / 16;
    const whole_sgs = num_wgs / wgs_per_sg;
    const rem_wgs = num_wgs - whole_sgs * wgs_per_sg;
    const num_batches = batches_per_sg * whole_sgs + (rem_wgs * wg_size + 15) / 16;
    return .{
        wgs[0] << 16,
        wgs[1] << 16,
        wgs[2] << 16,
        (wg_size & 0xff) | (wgs_per_sg & 0xf) << 8 | (batches_per_sg - 1) << 12,
        num_batches - 1,
        Job.code_addr,
        Job.uniform_addr,
    };
}

test "a dispatch runs every work group it was given, each told which one it is" {
    // The point of the whole thing. A model that handed every lane the same payload would run
    // the right number of invocations and have them all write to the same place, which looks
    // like a shader bug and is not one.
    var job: Job = .{};
    job.program(&payloadShader(0));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();

    // Sixteen work groups of one invocation each, four to a supergroup: one batch a supergroup.
    const c = readConfig(configWords(.{ 16, 1, 1 }, 1, 4));
    const r = dispatch(&m, c);

    try testing.expectEqual(@as(?sim.Error, null), r.failed_with);
    try testing.expectEqual(@as(u32, 16), r.invocations);
    // Four batches, and one store apiece: a store is one retiring write of the texture unit,
    // which writes every live lane of the batch at once.
    try testing.expectEqual(@as(usize, 4), r.stores);
    // Each work group wrote its own index where its own index said to.
    for (0..16) |i| try testing.expectEqual(@as(u32, @intCast(i)), job.word(@intCast(i * 4)));
}

test "a dispatch of no work groups in any dimension runs nothing" {
    // Which is what a driver writes when an application dispatches an empty grid. The chip
    // raises the done interrupt and runs nothing, and a model multiplying the other two
    // dimensions together and running that many would run a whole grid that was asked for.
    var job: Job = .{};
    job.program(&payloadShader(0));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();

    var cfg = configWords(.{ 4, 4, 1 }, 1, 4);
    cfg[2] = 0; // no work groups in z
    const r = dispatch(&m, readConfig(cfg));
    try testing.expectEqual(@as(u32, 0), r.invocations);
    try testing.expectEqual(@as(u32, 0), r.batches);
    try testing.expectEqual(@as(u32, 0), job.word(0));
}

test "the work groups are counted off with x moving fastest" {
    // Which of them is the fifth depends on the order: (1,1) if x moves fastest and (0,1) with
    // a count of three if y does. It decides which work groups share a supergroup, and so which
    // of them share memory -- and a shader indexing an array by its own work group gets a
    // transposed answer from a model that picks the other order, which looks right until the
    // grid is not square.
    const c = readConfig(configWords(.{ 4, 3, 2 }, 1, 4));
    try testing.expectEqual([3]u32{ 0, 0, 0 }, workGroupOf(c, 0));
    try testing.expectEqual([3]u32{ 1, 0, 0 }, workGroupOf(c, 1));
    try testing.expectEqual([3]u32{ 3, 0, 0 }, workGroupOf(c, 3));
    try testing.expectEqual([3]u32{ 0, 1, 0 }, workGroupOf(c, 4));
    try testing.expectEqual([3]u32{ 1, 1, 0 }, workGroupOf(c, 5));
    try testing.expectEqual([3]u32{ 3, 2, 0 }, workGroupOf(c, 11));
    // And z only once both the others have been round.
    try testing.expectEqual([3]u32{ 0, 0, 1 }, workGroupOf(c, 12));
    try testing.expectEqual([3]u32{ 3, 2, 1 }, workGroupOf(c, 23));
}

test "a grid of more than one dimension is run whole, each work group told both its indices" {
    var job: Job = .{};
    job.program(&payloadShader(0));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();
    const r = dispatch(&m, readConfig(configWords(.{ 4, 3, 1 }, 1, 4)));
    try testing.expectEqual(@as(?sim.Error, null), r.failed_with);
    try testing.expectEqual(@as(u32, 12), r.invocations);

    // The shader indexes by x alone, so each of the four slots was written three times and holds
    // the last of them -- which is the row y = 2, and says the y index reached it.
    for (0..4) |x| {
        try testing.expectEqual(
            @as(u32, @intCast(x)) | 2 << 16,
            job.word(@intCast(x * 4)),
        );
    }
}

test "a work group's index has the dispatch's offset added to it" {
    // A dispatch that is part of a larger grid names the part it is, and the chip adds it. A
    // model that ignored the offset would have every partial re-run of a job redo the first part
    // of the grid instead of the part it was asked for.
    var job: Job = .{};
    job.program(&payloadShader(0));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();
    var cfg = configWords(.{ 4, 1, 1 }, 1, 4);
    cfg[0] |= 8; // start at work group 8 in x
    const r = dispatch(&m, readConfig(cfg));
    try testing.expectEqual(@as(u32, 4), r.invocations);
    // Four work groups, 8 through 11, each writing its index where its index says.
    for (8..12) |i| try testing.expectEqual(@as(u32, @intCast(i)), job.word(@intCast(i * 4)));
    // And nothing at 0 through 7, which is where an ignored offset would have put them.
    for (0..8) |i| try testing.expectEqual(@as(u32, 0), job.word(@intCast(i * 4)));
}

test "the invocations of one work group are told where in it they each are" {
    // A work group of sixteen is one batch, and the sixteen lanes of it are invocations 0
    // through 15 of the same work group. The index lives in the top bits of the second payload
    // word, above the work group's own index in the supergroup.
    var job: Job = .{};
    // A shader that writes its second payload word, shifted down to just the invocation index,
    // at `out_addr + index * 4`. Which needs the index twice: once as data and once as an
    // address, so it goes to two registers.
    const shift: u6 = 32 - 6; // a work group of 16 gives the index six bits
    job.program(&prog(9, .{
        toRf(1), // where the output goes
        toRf(5), // how far to shift the index down
        toRf(6), // and the two the address arithmetic needs
        // rf3 = rf2 >> shift, the invocation index on its own.
        .{
            .op_add = .shr,
            .add_a = .{ .mux = .a },
            .raddr_a = 2,
            .add_b = .{ .mux = .b },
            .raddr_b = 5,
            .add_waddr = 3,
            .add_magic = false,
            .op_mul = .nop,
        },
        // rf4 = rf3 << 2, as a byte offset.
        .{
            .op_add = .shl,
            .add_a = .{ .mux = .a },
            .raddr_a = 3,
            .add_b = .{ .mux = .b },
            .raddr_b = 6,
            .add_waddr = 4,
            .add_magic = false,
            .op_mul = .nop,
        },
        // rf4 += rf1.
        .{
            .op_add = .add,
            .add_a = .{ .mux = .a },
            .raddr_a = 4,
            .add_b = .{ .mux = .b },
            .raddr_b = 1,
            .add_waddr = 4,
            .add_magic = false,
            .op_mul = .nop,
        },
        toUnit(3, qpu.W.tmud),
        toUnit(4, qpu.W.tmua),
        .{ .op_mul = .nop },
    }));
    job.uniforms(&.{ Job.out_addr, shift, 2 });
    var m = job.memory();

    const r = dispatch(&m, readConfig(configWords(.{ 1, 1, 1 }, 16, 1)));
    try testing.expectEqual(@as(u32, 16), r.invocations);
    try testing.expectEqual(@as(u32, 1), r.batches);
    for (0..16) |i| try testing.expectEqual(@as(u32, @intCast(i)), job.word(@intCast(i * 4)));
}

test "a work group larger than a batch is run as several, its invocations numbered across them" {
    // Thirty-two invocations are two batches of one work group, and the second batch's lanes are
    // invocations 16 through 31 -- not 0 through 15 again. A model that started each batch's
    // numbering afresh would run the first half of every work group twice.
    var job: Job = .{};
    const shift: u6 = 32 - 6;
    job.program(&prog(9, .{
        toRf(1),
        toRf(5),
        toRf(6),
        .{ .op_add = .shr, .add_a = .{ .mux = .a }, .raddr_a = 2, .add_b = .{ .mux = .b }, .raddr_b = 5, .add_waddr = 3, .add_magic = false, .op_mul = .nop },
        .{ .op_add = .shl, .add_a = .{ .mux = .a }, .raddr_a = 3, .add_b = .{ .mux = .b }, .raddr_b = 6, .add_waddr = 4, .add_magic = false, .op_mul = .nop },
        .{ .op_add = .add, .add_a = .{ .mux = .a }, .raddr_a = 4, .add_b = .{ .mux = .b }, .raddr_b = 1, .add_waddr = 4, .add_magic = false, .op_mul = .nop },
        toUnit(3, qpu.W.tmud),
        toUnit(4, qpu.W.tmua),
        .{ .op_mul = .nop },
    }));
    job.uniforms(&.{ Job.out_addr, shift, 2 });
    var m = job.memory();

    const c = readConfig(configWords(.{ 1, 1, 1 }, 32, 1));
    try testing.expectEqual(@as(u32, 2), c.batches_per_sg);
    const r = dispatch(&m, c);
    try testing.expectEqual(@as(u32, 32), r.invocations);
    try testing.expectEqual(@as(u32, 2), r.batches);
    for (0..32) |i| try testing.expectEqual(@as(u32, @intCast(i)), job.word(@intCast(i * 4)));
}

test "a dispatch whose last batch is part empty leaves the dead lanes alone" {
    // Six work groups of one, four to a supergroup: the second supergroup holds two of them, and
    // the batch it is cut into has fourteen dead lanes. A lane left live there would store a
    // word for an invocation the application never asked for -- past the end of whatever array
    // the shader was writing.
    var job: Job = .{};
    job.program(&payloadShader(0));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();

    // Fill the output with a marker, so a stray write shows as a change rather than as a zero.
    for (0..32) |i| job.put(Job.out_addr + @as(u32, @intCast(i * 4)), 0xffff_ffff);
    const r = dispatch(&m, readConfig(configWords(.{ 6, 1, 1 }, 1, 4)));
    try testing.expectEqual(@as(u32, 6), r.invocations);
    try testing.expectEqual(@as(u32, 2), r.batches);
    try testing.expectEqual(@as(usize, 2), r.stores);
    for (0..6) |i| try testing.expectEqual(@as(u32, @intCast(i)), job.word(@intCast(i * 4)));
    // And nothing past them.
    for (6..32) |i| try testing.expectEqual(@as(u32, 0xffff_ffff), job.word(@intCast(i * 4)));
}

test "a shader this model cannot run stops the dispatch rather than failing every batch" {
    var job: Job = .{};
    // Lane rotation, which this model refuses: the chip has the signal, but how it says *how far*
    // to rotate is not written down anywhere available, and a rotation by a guessed amount would
    // shuffle a shader's data without saying it had.
    job.program(&prog(5, .{
        toRf(0),
        toRf(1),
        .{ .sig = .{ .rotate = true }, .op_mul = .nop },
        toUnit(1, qpu.W.tmud),
        toUnit(0, qpu.W.tmua),
    }));
    job.uniforms(&.{ Job.out_addr, 1 });
    var m = job.memory();
    const r = dispatch(&m, readConfig(configWords(.{ 16, 1, 1 }, 1, 4)));
    try testing.expectEqual(@as(?u32, 0), r.failed_at);
    try testing.expectEqual(@as(u32, 1), r.batches);
    try testing.expectEqual(@as(u32, 0), job.word(0));
}

test "the sizes the configuration cannot spell are the largest of each, not none" {
    // A work group of 256 does not fit the field's eight bits and a supergroup of sixteen does
    // not fit its four, so each is written as zero. A model reading those as nothing would run
    // the biggest dispatches there are as empty ones.
    const c = readConfig(.{ 1 << 16, 1 << 16, 1 << 16, 0, 0, 0, 0 });
    try testing.expectEqual(@as(u32, 256), c.wg_size);
    try testing.expectEqual(@as(u32, 16), c.wgs_per_sg);
}

test "the invocation index is six bits wide for any work group of sixty-four or fewer" {
    // The field shares sixteen bits with the work group's index in the supergroup, and where the
    // two meet is worked out from the work group's size -- the same way the driver's compiler
    // works it out, since the shader's own shifts are built from it.
    try testing.expectEqual(@as(u5, 6), localInvocationIndexBits(1));
    try testing.expectEqual(@as(u5, 6), localInvocationIndexBits(64));
    try testing.expectEqual(@as(u5, 7), localInvocationIndexBits(65));
    try testing.expectEqual(@as(u5, 7), localInvocationIndexBits(128));
    try testing.expectEqual(@as(u5, 8), localInvocationIndexBits(256));
}

test "each invocation is told which work group of its supergroup it is in" {
    // The second half of the payload's first sixteen bits. A shader uses it to find the slice of
    // shared memory its work group was given, so a model that dropped it would have every work
    // group of a supergroup reading and writing the first one's slice -- four shaders quietly
    // sharing one array.
    var job: Job = .{};
    job.program(&payloadShader(2));
    job.uniforms(&.{ Job.out_addr, 2, 0xffff });
    var m = job.memory();

    // Six work groups of one invocation, four to a supergroup: the first four are the whole of
    // supergroup zero and the last two are supergroup one, which starts counting again.
    const r = dispatch(&m, readConfig(configWords(.{ 6, 1, 1 }, 1, 4)));
    try testing.expectEqual(@as(?sim.Error, null), r.failed_with);
    try testing.expectEqual(@as(u32, 6), r.invocations);
    for ([_]u32{ 0, 1, 2, 3, 0, 1 }, 0..) |in_sg, x| {
        try testing.expectEqual(in_sg << 16, job.word(@intCast(x * 4)));
    }
}

test "the configuration's remaining two fields are read, not left at zero" {
    // The supergroup identifier and the overlap bit share the third register with the sizes, so
    // a model that masked them off would also be masking the fields beside them. Reading them
    // proves where the three fields that matter end.
    var words = configWords(.{ 1, 1, 1 }, 1, 1);
    words[3] |= 1 << 26; // overlap with the previous job
    words[3] |= 5 << 20; // supergroups up to five
    const cfg = readConfig(words);
    try testing.expect(cfg.overlap_with_prev);
    try testing.expectEqual(@as(u32, 5), cfg.max_sg_id);
    // And the fields below them are untouched by either.
    try testing.expectEqual(@as(u32, 1), cfg.wg_size);
    try testing.expectEqual(@as(u32, 1), cfg.wgs_per_sg);
    try testing.expectEqual(@as(u32, 1), cfg.batches_per_sg);
}
