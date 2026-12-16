//! The RP2040 boot ROM's floating point library, which the Pico SDK's single and double
//! precision maths calls through two tables of functions (`rom_data_lookup('SF')` and
//! `('SD')`, the version 3 ROM's): run here with the host's floating point. Both tables have
//! the same entries, in the same order (`pico/bootrom/sf_table.h`); a double takes two
//! registers (low word first), as does a 64-bit integer.
//!
//! As the ROM's do, conversions to integers round towards minus infinity and saturate, and
//! the scientific functions are correctly rounded only as far as the host's are.

const std = @import("std");

/// The tables' entries.
pub const Entry = enum(u5) {
    add,
    sub,
    mul,
    div,
    cmp_fast,
    cmp_fast_flags,
    sqrt,
    to_int,
    to_fix,
    to_uint,
    to_ufix,
    from_int,
    from_fix,
    from_uint,
    from_ufix,
    cos,
    sin,
    tan,
    sincos,
    exp,
    ln,
    cmp_basic,
    atan2,
    from_int64,
    from_fix64,
    from_uint64,
    from_ufix64,
    to_int64,
    to_fix64,
    to_uint64,
    to_ufix64,
    /// float to double (in the float table), double to float (in the double table).
    convert,
};

pub const num_entries = 32;

/// The flags N, Z, C and V that `cmp a, b` would set (`cmp_fast_flags`), at bits 31 to 28.
pub fn cmpFlags(lt: bool, eq: bool) u32 {
    if (eq) return 0x6000_0000; // Z, C
    if (lt) return 0x8000_0000; // N
    return 0x2000_0000; // C
}

/// Runs `entry` of the float table (`double` false) or the double table on the registers `r`
/// (r0 to r3 its arguments, its results in r0 and r1). Returns the flags to set, for
/// `cmp_fast_flags`.
pub fn call(comptime double: bool, entry: Entry, r: *[16]u32) ?u32 {
    const F = if (double) f64 else f32;
    const a = arg(F, r, 0);
    // The second operand: in r1 after a float, in r2:r3 after a double
    const b = arg(F, r, if (double) 2 else 1);
    // A shift (fix) or 64-bit argument after the first
    const n: i32 = @bitCast(if (double) r[2] else r[1]);
    switch (entry) {
        .add => ret(F, r, a + b),
        .sub => ret(F, r, a - b),
        .mul => ret(F, r, a * b),
        .div => ret(F, r, a / b),
        .cmp_fast, .cmp_basic => r[0] = @bitCast(@as(i32, if (a < b) -1 else if (a == b) 0 else 1)),
        .cmp_fast_flags => return cmpFlags(a < b, a == b),
        .sqrt => ret(F, r, @sqrt(a)),
        .to_int => r[0] = @bitCast(toInt(i32, F, a, 0)),
        .to_fix => r[0] = @bitCast(toInt(i32, F, a, n)),
        .to_uint => r[0] = toInt(u32, F, a, 0),
        .to_ufix => r[0] = toInt(u32, F, a, n),
        .from_int => ret(F, r, @floatFromInt(@as(i32, @bitCast(r[0])))),
        .from_fix => ret(F, r, scale(F, @floatFromInt(@as(i32, @bitCast(r[0]))), -@as(i32, @bitCast(r[1])))),
        .from_uint => ret(F, r, @floatFromInt(r[0])),
        .from_ufix => ret(F, r, scale(F, @floatFromInt(r[0]), -@as(i32, @bitCast(r[1])))),
        .cos => ret(F, r, @cos(a)),
        // sin, and (as the SDK's sincosf and sincos take it) cos in r1, or r2:r3
        .sin, .sincos => {
            const c = @cos(a);
            ret(F, r, @sin(a));
            if (double) {
                const cb: u64 = @bitCast(c);
                r[2] = @truncate(cb);
                r[3] = @truncate(cb >> 32);
            } else r[1] = @bitCast(c);
        },
        .tan => ret(F, r, @tan(a)),
        .exp => ret(F, r, @exp(a)),
        .ln => ret(F, r, @log(a)),
        .atan2 => ret(F, r, std.math.atan2(a, b)),
        .from_int64 => ret(F, r, @floatFromInt(@as(i64, @bitCast(wide(r, 0))))),
        .from_fix64 => ret(F, r, scale(F, @floatFromInt(@as(i64, @bitCast(wide(r, 0)))), -@as(i32, @bitCast(r[2])))),
        .from_uint64 => ret(F, r, @floatFromInt(wide(r, 0))),
        .from_ufix64 => ret(F, r, scale(F, @floatFromInt(wide(r, 0)), -@as(i32, @bitCast(r[2])))),
        .to_int64 => setWide(r, @bitCast(toInt(i64, F, a, 0))),
        .to_fix64 => setWide(r, @bitCast(toInt(i64, F, a, n))),
        .to_uint64 => setWide(r, toInt(u64, F, a, 0)),
        .to_ufix64 => setWide(r, toInt(u64, F, a, n)),
        .convert => if (double) {
            r[0] = @bitCast(@as(f32, @floatCast(a)));
        } else {
            setWide(r, @bitCast(@as(f64, a)));
        },
    }
    return null;
}

fn arg(comptime F: type, r: *const [16]u32, i: usize) F {
    return if (F == f64) @bitCast(wide(r, i)) else @bitCast(r[i]);
}

fn ret(comptime F: type, r: *[16]u32, v: F) void {
    if (F == f64) setWide(r, @bitCast(v)) else r[0] = @bitCast(v);
}

fn wide(r: *const [16]u32, i: usize) u64 {
    return @as(u64, r[i + 1]) << 32 | r[i];
}

fn setWide(r: *[16]u32, v: u64) void {
    r[0] = @truncate(v);
    r[1] = @truncate(v >> 32);
}

/// `v` times 2 to the `e`.
fn scale(comptime F: type, v: F, e: i32) F {
    return std.math.ldexp(v, e);
}

/// `v` times 2 to the `shift`, as an integer of type `I`: rounded towards minus infinity, and
/// saturated (NaN as zero).
fn toInt(comptime I: type, comptime F: type, v: F, shift: i32) I {
    if (std.math.isNan(v)) return 0;
    const x = @floor(scale(F, v, shift));
    if (x <= @as(F, @floatFromInt(std.math.minInt(I)))) return std.math.minInt(I);
    if (x >= @as(F, @floatFromInt(std.math.maxInt(I)))) return std.math.maxInt(I);
    return @intFromFloat(x);
}

test "the float table adds, compares and converts as the ROM does" {
    var r: [16]u32 = @splat(0);
    r[0] = @bitCast(@as(f32, 1.5));
    r[1] = @bitCast(@as(f32, 2.25));
    _ = call(false, .add, &r);
    try std.testing.expectEqual(@as(f32, 3.75), @as(f32, @bitCast(r[0])));

    // Towards minus infinity, and saturating
    r[0] = @bitCast(@as(f32, -2.5));
    _ = call(false, .to_int, &r);
    try std.testing.expectEqual(@as(i32, -3), @as(i32, @bitCast(r[0])));
    r[0] = @bitCast(@as(f32, -2.5));
    _ = call(false, .to_uint, &r);
    try std.testing.expectEqual(@as(u32, 0), r[0]);
    r[0] = @bitCast(@as(f32, 1e20));
    _ = call(false, .to_int, &r);
    try std.testing.expectEqual(@as(i32, std.math.maxInt(i32)), @as(i32, @bitCast(r[0])));
    // 0.75 in 16.16 fixed point
    r[0] = @bitCast(@as(f32, 0.75));
    r[1] = 16;
    _ = call(false, .to_fix, &r);
    try std.testing.expectEqual(@as(u32, 0xc000), r[0]);

    r[0] = @bitCast(@as(f32, 1));
    r[1] = @bitCast(@as(f32, 2));
    try std.testing.expectEqual(cmpFlags(true, false), call(false, .cmp_fast_flags, &r).?);
}

test "the double table takes its doubles in pairs of registers" {
    var r: [16]u32 = @splat(0);
    const a: u64 = @bitCast(@as(f64, 10.0));
    const b: u64 = @bitCast(@as(f64, 4.0));
    r[0] = @truncate(a);
    r[1] = @truncate(a >> 32);
    r[2] = @truncate(b);
    r[3] = @truncate(b >> 32);
    _ = call(true, .div, &r);
    try std.testing.expectEqual(@as(f64, 2.5), @as(f64, @bitCast(@as(u64, r[1]) << 32 | r[0])));
    _ = call(true, .convert, &r);
    try std.testing.expectEqual(@as(f32, 2.5), @as(f32, @bitCast(r[0])));
}
