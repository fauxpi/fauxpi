//! The RP2350's double-precision coprocessor (DCP, coprocessor 4), as the SDK's pico_double
//! drives it (hardware_dcp's canned sequences).
//!
//! Its instructions are the steps of a calculation: operands are written (X and Y), some
//! steps are run, and the result is read. The SDK does part of multiplication, division and
//! square root in software, between the steps, from the mantissas it reads. This computes
//! each result from the operands, correctly rounded, when it is read; except a double
//! multiplication's, which is rounded from the product the software writes back (as the
//! hardware does, so fused multiply-add, which writes its own sum there, works). Denormals
//! are flushed to zero, in and out, as the SDK expects of the DCP.
//!
//! Reads come in two kinds: R (MRC, MRRC), which ends the calculation, and P (MRC2, MRRC2),
//! which leaves it under way. The SDK saves and restores the state (X, Y, and EFD: the
//! operands' classes and whether a calculation is under way, `engaged`) when it finds one
//! under way, as an interrupt handler using doubles in the middle of another's would.

const std = @import("std");
const m33 = @import("../cpu/cortex_m33.zig");

pub const Dcp = struct {
    /// The operands, as written: doubles, floats (in the low word of each), or integers.
    x: u64 = 0,
    y: u64 = 0,
    kind: Kind = .double,
    /// Converting to an integer: round to nearest (NRDC), rather than toward zero (NTDC).
    round_nearest: bool = false,
    engaged: bool = false,
    /// A multiplication's product, as the software writes it: its top 64 bits (Q124 overall,
    /// so 1 ≤ product < 4 is Q60 here) and whether any below are set.
    product: u64 = 0,
    product_sticky: bool = false,

    pub const Kind = enum(u3) {
        double,
        float,
        int,
        uint,
        /// A double, or float, to convert to an integer.
        double_to_int,
        float_to_int,
    };

    pub fn execute(self: *Dcp, op: m33.CoprocessorOp) error{Undefined}!u64 {
        return switch (op.kind) {
            .mcrr => self.write(op.opc1, op.crm, op.value),
            .cdp => self.step(op),
            .mrc => self.read32(op),
            .mrrc => self.read64(op),
            .mcr => error.Undefined,
        };
    }

    fn write(self: *Dcp, opc1: u4, crm: u4, v: u64) error{Undefined}!u64 {
        const lo: u32 = @truncate(v);
        switch (crm) {
            0 => switch (opc1) {
                0 => self.x = v, // WXMD (restoring a saved state)
                1 => self.operands(v, self.y, .double), // WXUP
                2 => self.product_sticky = v != 0, // WXMS: the product's low bits
                3 => self.product = v, // WXMO: its high bits
                4, 5, 10, 11, 12 => {}, // WXDD, WXDQ, WXFM, WXFD, WXFQ: the software's partial results
                6 => self.operands(lo, 0, .uint), // WXUC
                7 => self.operands(lo, 0, .int), // WXIC
                8 => self.operands(v, 0, .double_to_int), // WXDC
                else => return error.Undefined,
            },
            1 => switch (opc1) {
                0 => self.y = v, // WYMD
                1 => { // WYUP
                    self.y = v;
                    self.engaged = true;
                },
                else => return error.Undefined,
            },
            2 => switch (opc1) {
                0 => self.restoreEfd(v), // WEFD
                1 => self.operands(lo, v >> 32, .float), // WXYU
                9 => self.operands(lo, 0, .float_to_int), // WXFC
                else => return error.Undefined,
            },
            else => return error.Undefined,
        }
        if (opc1 != 0) self.engaged = true;
        return 0;
    }

    fn operands(self: *Dcp, x: u64, y: u64, kind: Kind) void {
        self.x = x;
        self.y = y;
        self.kind = kind;
        self.product = 0;
        self.product_sticky = false;
    }

    fn step(self: *Dcp, op: m33.CoprocessorOp) error{Undefined}!u64 {
        switch (op.opc1) {
            0 => if (op.crm == 0) { // INIT
                self.* = .{};
                return 0;
            },
            8 => switch (op.opc2) {
                2 => self.round_nearest = false, // NTDC
                3 => self.round_nearest = true, // NRDC
                else => {},
            },
            1, 2 => {},
            else => return error.Undefined,
        }
        self.engaged = true;
        return 0;
    }

    /// A 32-bit read: a result, or the compare or classify flags.
    fn read32(self: *Dcp, op: m33.CoprocessorOp) error{Undefined}!u64 {
        const peek = op.two;
        if (op.opc1 != 0 or op.crn != 0) return error.Undefined;
        const v: u32 = switch (op.crm) {
            0 => switch (op.opc2) {
                0 => xFlags(self), // RXVD: X's class
                // RCMP: the comparison's flags; PCMP: whether a calculation is under way (N)
                1 => if (peek) @as(u32, @intFromBool(self.engaged)) << 31 else self.compare(),
                else => return error.Undefined,
            },
            2 => switch (op.opc2) {
                0...5 => self.floatResult(op.opc2), // RDFA, RDFS, RDFM, RDFD, RDFQ, RDFG
                else => return error.Undefined,
            },
            3 => switch (op.opc2) {
                0 => self.toInt(true), // RDIC
                1 => self.toInt(false), // RDUC
                else => return error.Undefined,
            },
            else => return error.Undefined,
        };
        if (!peek) self.engaged = false;
        return v;
    }

    /// A 64-bit read: a result, the state (to save it), or a mantissa for the software's part.
    fn read64(self: *Dcp, op: m33.CoprocessorOp) error{Undefined}!u64 {
        const peek = op.two;
        var ends = true;
        const v: u64 = switch (op.crm) {
            0 => switch (op.opc1) {
                1, 3, 5, 7, 9, 11 => self.doubleResult(op.opc1), // RDDA, RDDS, RDDM, RDDD, RDDQ, RDDG
                else => return error.Undefined,
            },
            1 => blk: {
                ends = false;
                break :blk switch (op.opc1) {
                    // RXYH: the operands' mantissas' high words
                    1 => (@as(u64, mantissa(self.y) >> 32) << 32) | (mantissa(self.x) >> 32),
                    // RYMR: an estimate of Y's mantissa's reciprocal, and that mantissa's high word
                    2 => (@as(u64, @truncate(mantissa(self.y) >> 32)) << 32) | reciprocalEstimate(mantissa(self.y)),
                    4 => mantissa(self.x), // RXMQ
                    else => return error.Undefined,
                };
            },
            4, 5 => blk: { // RXMS, RYMS: a mantissa, Q62 shifted down
                ends = false;
                const m = mantissa(if (op.crm == 4) self.x else self.y);
                break :blk m >> op.opc1;
            },
            8 => blk: { // RXMD
                ends = false;
                break :blk self.x;
            },
            9 => self.y, // RYMD: the last of the state saved, so it ends the calculation
            10 => blk: { // REFD: the state, to save
                ends = false;
                break :blk self.efd();
            },
            else => return error.Undefined,
        };
        if (ends and !peek) self.engaged = false;
        return v;
    }

    // ---- State --------------------------------------------------------------------------------

    /// EFD: X's class (and what the calculation is) in the low word, Y's class in the high.
    fn efd(self: *const Dcp) u64 {
        const lo = xFlags(self) | @as(u32, @backingInt(self.kind)) | (@as(u32, @intFromBool(self.round_nearest)) << 3) |
            (@as(u32, @intFromBool(self.engaged)) << 4);
        return (@as(u64, classFlags(self.y, self.kind)) << 32) | lo;
    }

    fn restoreEfd(self: *Dcp, v: u64) void {
        const lo: u32 = @truncate(v);
        const k: u3 = @truncate(lo);
        self.kind = if (k <= @backingInt(Kind.float_to_int)) @fromBackingInt(k) else .double;
        self.round_nearest = lo & (1 << 3) != 0;
        self.engaged = lo & (1 << 4) != 0;
    }

    fn xFlags(self: *const Dcp) u32 {
        return classFlags(self.x, self.kind);
    }

    /// An operand's class, in the flags' places: negative (N), zero (Z), infinite (C), NaN (V).
    fn classFlags(v: u64, kind: Kind) u32 {
        const d = asDouble(v, kind);
        var f: u32 = 0;
        if (std.math.signbit(d)) f |= 1 << 31;
        if (d == 0) f |= 1 << 30;
        if (std.math.isInf(d)) f |= 1 << 29;
        if (std.math.isNan(d)) f |= 1 << 28;
        return f;
    }

    // ---- Results ------------------------------------------------------------------------------

    /// An operand as a double (a float, or an integer, exactly), denormals flushed to zero.
    fn asDouble(v: u64, kind: Kind) f64 {
        return switch (kind) {
            .double, .double_to_int => flush64(@bitCast(v)),
            .float, .float_to_int => flush32(@bitCast(@as(u32, @truncate(v)))),
            .int => @floatFromInt(@as(i32, @bitCast(@as(u32, @truncate(v))))),
            .uint => @floatFromInt(@as(u32, @truncate(v))),
        };
    }

    fn compare(self: *const Dcp) u32 {
        const a = asDouble(self.x, self.kind);
        const b = asDouble(self.y, self.kind);
        // Less N, equal ZC, greater C (as VCMP sets them), but unordered only V (so that, as the
        // SDK's comparisons expect, neither HS nor HI is true)
        if (std.math.isNan(a) or std.math.isNan(b)) return 0x1000_0000;
        if (a == b) return 0x6000_0000;
        if (a < b) return 0x8000_0000;
        return 0x2000_0000;
    }

    /// RDDA, RDDS, RDDM, RDDD, RDDQ or RDDG (`opc1` 1, 3, 5, 7, 9, 11).
    fn doubleResult(self: *Dcp, opc1: u4) u64 {
        const a = asDouble(self.x, self.kind);
        const b = asDouble(self.y, self.kind);
        const r: f64 = switch (self.kind) {
            // An integer converted (written WXIC or WXUC, and read as a difference)
            .int, .uint => a,
            .float => switch (opc1) {
                5 => a * b, // a float product, exactly
                11 => a, // RDDG: a float, as a double
                else => doubleOp(opc1, a, b),
            },
            .double, .double_to_int => switch (opc1) {
                5 => return self.product64(a, b),
                else => doubleOp(opc1, a, b),
            },
            .float_to_int => a,
        };
        return @bitCast(quiet64(r, a, b));
    }

    fn doubleOp(opc1: u4, a: f64, b: f64) f64 {
        return switch (opc1) {
            1 => a + b,
            3 => a - b,
            5 => a * b,
            7 => a / b,
            9 => @sqrt(a),
            else => a,
        };
    }

    /// A double multiplication's result: the product the software wrote, rounded, with the
    /// operands' exponents and signs (or, if either is zero, infinite or NaN, their product).
    fn product64(self: *const Dcp, a: f64, b: f64) u64 {
        if (a == 0 or b == 0 or !std.math.isFinite(a) or !std.math.isFinite(b)) return @bitCast(quiet64(a * b, a, b));
        const negative = std.math.signbit(a) != std.math.signbit(b);
        const e = std.math.frexp(a).exponent + std.math.frexp(b).exponent - 2; // 1 ≤ mantissas < 2
        return round53(negative, self.product, self.product_sticky, e - 60);
    }

    /// RDFA, RDFS, RDFM, RDFD, RDFQ or RDFG (`opc2` 0 to 5): a float.
    fn floatResult(self: *const Dcp, opc2: u3) u32 {
        const r: f32 = switch (self.kind) {
            .float => blk: {
                const a = flush32(@bitCast(@as(u32, @truncate(self.x))));
                const b = flush32(@bitCast(@as(u32, @truncate(self.y))));
                const v: f32 = switch (opc2) {
                    0 => a + b,
                    1 => a - b,
                    2 => a * b,
                    3 => a / b,
                    4 => @sqrt(a),
                    else => a,
                };
                break :blk quiet32(v, a, b);
            },
            .int => @floatFromInt(@as(i32, @bitCast(@as(u32, @truncate(self.x))))),
            .uint => @floatFromInt(@as(u32, @truncate(self.x))),
            // RDFG: a double, as a float
            else => blk: {
                const d = asDouble(self.x, self.kind);
                break :blk if (std.math.isNan(d)) @bitCast(@as(u32, 0x7fc0_0000) | @as(u32, @truncate(@as(u64, @bitCast(d)) >> 29)) | (@as(u32, @intFromBool(std.math.signbit(d))) << 31)) else @floatCast(d);
            },
        };
        return @bitCast(flush32(r));
    }

    /// RDIC or RDUC: the operand as an integer, saturated (NaN: 0).
    fn toInt(self: *const Dcp, signed: bool) u32 {
        var d = asDouble(self.x, self.kind);
        if (std.math.isNan(d)) return 0;
        d = if (self.round_nearest) @round(d) - (if (@abs(d - @trunc(d)) == 0.5 and @mod(@round(d), 2) != 0) std.math.sign(d) else 0) else @trunc(d);
        if (signed) {
            const v: i32 = if (d >= 2147483647.0) std.math.maxInt(i32) else if (d <= -2147483648.0) std.math.minInt(i32) else @intFromFloat(d);
            return @bitCast(v);
        }
        return if (d >= 4294967295.0) std.math.maxInt(u32) else if (d <= 0) 0 else @intFromFloat(d);
    }
};

/// A double's (or a float's) mantissa, with its leading 1, Q62 (as RXMS gives it).
fn mantissa(v: u64) u64 {
    const bits = v & 0x000f_ffff_ffff_ffff;
    return ((bits | (1 << 52)) << 10);
}

fn reciprocalEstimate(m: u64) u32 {
    const top = m >> 32;
    if (top == 0) return 0xffff_ffff;
    return @truncate((@as(u64, 1) << 62) / top);
}

fn flush64(d: f64) f64 {
    return if (d != 0 and @abs(d) < std.math.floatMin(f64)) std.math.copysign(@as(f64, 0), d) else d;
}

fn flush32(f: f32) f32 {
    return if (f != 0 and @abs(f) < std.math.floatMin(f32)) std.math.copysign(@as(f32, 0), f) else f;
}

/// A result, flushed if denormal; if NaN, the first NaN operand's (quieted), or the default.
fn quiet64(r: f64, a: f64, b: f64) f64 {
    if (!std.math.isNan(r)) return flush64(r);
    if (std.math.isNan(a)) return @bitCast(@as(u64, @bitCast(a)) | (1 << 51));
    if (std.math.isNan(b)) return @bitCast(@as(u64, @bitCast(b)) | (1 << 51));
    return @bitCast(@as(u64, 0x7ff8_0000_0000_0000));
}

fn quiet32(r: f32, a: f32, b: f32) f32 {
    if (!std.math.isNan(r)) return flush32(r);
    if (std.math.isNan(a)) return @bitCast(@as(u32, @bitCast(a)) | (1 << 22));
    if (std.math.isNan(b)) return @bitCast(@as(u32, @bitCast(b)) | (1 << 22));
    return @bitCast(@as(u32, 0x7fc0_0000));
}

/// `m` (and anything below it, `sticky`) × 2^`e`, as a double rounded to nearest even: zero if
/// too small to be normal, infinite if too big.
fn round53(negative: bool, m: u64, sticky: bool, e: i32) u64 {
    const sign: u64 = @as(u64, @intFromBool(negative)) << 63;
    if (m == 0) return sign;
    const top: i32 = 63 - @as(i32, @clz(m)); // m's leading 1
    var q: u64 = undefined;
    if (top <= 52) {
        // Short of 53 bits: exact (but for what is below, which is less than half)
        q = m << @intCast(52 - top);
    } else {
        const shift: u6 = @intCast(top - 52); // to 53 bits
        q = m >> shift;
        const rest = m & ((@as(u64, 1) << shift) - 1);
        const half = @as(u64, 1) << (shift - 1);
        if (rest > half or (rest == half and (sticky or q & 1 != 0))) q += 1;
    }
    var exp = e + top + 1023;
    if (q == (1 << 53)) {
        q >>= 1;
        exp += 1;
    }
    if (exp <= 0) return sign;
    if (exp >= 0x7ff) return sign | 0x7ff0_0000_0000_0000;
    return sign | (@as(u64, @intCast(exp)) << 52) | (q & 0x000f_ffff_ffff_ffff);
}

test "a multiplication's product is rounded as the software leaves it" {
    var d: Dcp = .{};
    // 3 × 5, as dcp_dmul_m does it
    _ = try d.write(1, 0, @bitCast(@as(f64, 3)));
    _ = try d.write(1, 1, @bitCast(@as(f64, 5)));
    const p: u128 = @as(u128, mantissa(@bitCast(@as(f64, 3)))) * mantissa(@bitCast(@as(f64, 5)));
    _ = try d.write(2, 0, @truncate(p));
    _ = try d.write(3, 0, @truncate(p >> 64));
    try std.testing.expectEqual(@as(f64, 15), @as(f64, @bitCast(d.doubleResult(5))));
    // Rounding to nearest even, with what is below
    try std.testing.expectEqual(@as(u64, 0x3ff0_0000_0000_0000), round53(false, 1 << 60, false, -60));
    try std.testing.expectEqual(@as(u64, 0x3ff0_0000_0000_0001), round53(false, (1 << 60) | (1 << 7), true, -60));
    try std.testing.expectEqual(@as(u64, 0x3ff0_0000_0000_0000), round53(false, (1 << 60) | (1 << 7), false, -60));
}

test "saving the state with R reads ends the calculation; with P reads it does not" {
    var d: Dcp = .{};
    _ = try d.write(1, 0, @bitCast(@as(f64, 3)));
    _ = try d.read64(.{ .kind = .mrrc, .cp = 4, .opc1 = 0, .crm = 9, .two = true }); // PYMD
    try std.testing.expect(d.engaged);
    _ = try d.read64(.{ .kind = .mrrc, .cp = 4, .opc1 = 0, .crm = 8 }); // RXMD, the same as PXMD
    try std.testing.expect(d.engaged);
    _ = try d.read64(.{ .kind = .mrrc, .cp = 4, .opc1 = 0, .crm = 9 }); // RYMD
    try std.testing.expect(!d.engaged);
}

test "conversions to integers truncate or round, and saturate" {
    var d: Dcp = .{};
    _ = try d.write(8, 0, @bitCast(@as(f64, -2.5)));
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -2))), d.toInt(true));
    d.round_nearest = true;
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -2))), d.toInt(true)); // to even
    _ = try d.write(8, 0, @bitCast(@as(f64, 1e20)));
    try std.testing.expectEqual(@as(u32, 0x7fff_ffff), d.toInt(true));
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), d.toInt(false));
    _ = try d.write(8, 0, @bitCast(@as(f64, -3)));
    try std.testing.expectEqual(@as(u32, 0), d.toInt(false));
}
