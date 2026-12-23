//! ARM1176JZF-S VFPv2 & Cortex-A53 VFPv4 Floating-Point Coprocessor (CP10 & CP11).
//!
//! Implements the VFPv2/VFPv3/VFPv4 register file (`s0..s31` and `d0..d31`),
//! system registers (`FPSID`, `FPSCR`, `FPEXC`, `FPINST`, `FPINST2`, `MVFR0`, `MVFR1`),
//! lazy context switch trap semantics (`FPEXC.EN` & `CPACR`), single/double-precision
//! arithmetic, VFPv3 `VMOV (immediate)`, VFPv4 fused multiply-accumulate (`VFMA`/`VFMS`/
//! `VFNMA`/`VFNMS`), conversions, comparisons, and load/store multiple operations.

const std = @import("std");

/// How a conversion to or from half precision treats its operands (from FPSCR).
pub const HalfMode = struct {
    /// Alternative Half-Precision format: no infinities or NaNs, exponent 31 holds normal numbers
    ahp: bool = false,
    /// Default NaN
    dn: bool = false,
    /// Flush single/double-precision denormal inputs to zero
    fz: bool = false,
    /// Rounding mode: 0 nearest even, 1 towards +infinity, 2 towards -infinity, 3 towards zero
    rmode: u2 = 0,

    pub fn fromFpscr(fpscr: u32) HalfMode {
        return .{
            .ahp = (fpscr & (1 << 26)) != 0,
            .dn = (fpscr & (1 << 25)) != 0,
            .fz = (fpscr & (1 << 24)) != 0,
            .rmode = @truncate(fpscr >> 22),
        };
    }
};

/// Rounds a finite, non-negative `a` to a half-precision magnitude (exponent and fraction bits).
fn roundToHalf(a: f64, negative: bool, m: HalfMode) u16 {
    if (a == 0) return 0;
    const emax: i32 = if (m.ahp) 16 else 15;
    const fr = std.math.frexp(a);
    var e: i32 = fr.exponent - 1;
    const subnormal = e < -14;
    // The value in units of the result's last place
    const q: f64 = if (subnormal) a * 16777216.0 else std.math.ldexp(a, 10 - e);
    const fl = @floor(q);
    const away = switch (m.rmode) {
        0 => (q - fl > 0.5) or (q - fl == 0.5 and @mod(fl, 2) != 0),
        1 => q != fl and !negative,
        2 => q != fl and negative,
        3 => false,
    };
    var qi: u32 = @intFromFloat(if (away) fl + 1 else fl);
    if (subnormal) return @intCast(qi); // rounding up to 1024 gives the smallest normal
    if (qi == 2048) {
        e += 1;
        qi = 1024;
    }
    if (e > emax) {
        if (m.ahp) return 0x7fff;
        // Overflow: infinity, unless rounding towards zero (or away from this sign) gives the largest finite
        const to_inf = switch (m.rmode) {
            0 => true,
            1 => !negative,
            2 => negative,
            3 => false,
        };
        return if (to_inf) 0x7c00 else 0x7bff;
    }
    return @as(u16, @intCast(e + 15)) << 10 | @as(u16, @intCast(qi - 1024));
}

pub fn singleToHalf(bits_in: u32, m: HalfMode) u16 {
    var bits = bits_in;
    if (m.fz and (bits & 0x7f80_0000) == 0) bits &= 0x8000_0000;
    const sign: u16 = @truncate((bits >> 16) & 0x8000);
    if ((bits & 0x7f80_0000) == 0x7f80_0000) {
        if ((bits & 0x007f_ffff) != 0) { // NaN
            if (m.ahp) return 0;
            if (m.dn) return 0x7e00;
            return sign | 0x7e00 | @as(u16, @truncate((bits >> 13) & 0x3ff));
        }
        return sign | @as(u16, if (m.ahp) 0x7fff else 0x7c00);
    }
    return sign | roundToHalf(@abs(@as(f64, @as(f32, @bitCast(bits)))), sign != 0, m);
}

pub fn doubleToHalf(bits_in: u64, m: HalfMode) u16 {
    var bits = bits_in;
    if (m.fz and (bits & 0x7ff0_0000_0000_0000) == 0) bits &= 0x8000_0000_0000_0000;
    const sign: u16 = @truncate((bits >> 48) & 0x8000);
    if ((bits & 0x7ff0_0000_0000_0000) == 0x7ff0_0000_0000_0000) {
        if ((bits & 0x000f_ffff_ffff_ffff) != 0) {
            if (m.ahp) return 0;
            if (m.dn) return 0x7e00;
            return sign | 0x7e00 | @as(u16, @truncate((bits >> 42) & 0x3ff));
        }
        return sign | @as(u16, if (m.ahp) 0x7fff else 0x7c00);
    }
    return sign | roundToHalf(@abs(@as(f64, @bitCast(bits))), sign != 0, m);
}

/// The value of half-precision `h`, or null for a NaN (in IEEE format).
fn halfValue(h: u16, ahp: bool) ?f64 {
    const exp: u16 = (h >> 10) & 0x1f;
    const frac: f64 = @floatFromInt(h & 0x3ff);
    const mag: f64 = if (exp == 0)
        std.math.ldexp(frac, -24)
    else if (exp == 31 and !ahp)
        (if ((h & 0x3ff) != 0) return null else std.math.inf(f64))
    else
        std.math.ldexp(1024 + frac, @as(i32, exp) - 25);
    return if ((h & 0x8000) != 0) -mag else mag;
}

pub fn halfToSingle(h: u16, m: HalfMode) u32 {
    if (halfValue(h, m.ahp)) |x| return @bitCast(@as(f32, @floatCast(x)));
    if (m.dn) return 0x7fc0_0000;
    return (@as(u32, h & 0x8000) << 16) | 0x7fc0_0000 | (@as(u32, h & 0x3ff) << 13);
}

pub fn halfToDouble(h: u16, m: HalfMode) u64 {
    if (halfValue(h, m.ahp)) |x| return @bitCast(x);
    if (m.dn) return 0x7ff8_0000_0000_0000;
    return (@as(u64, h & 0x8000) << 48) | 0x7ff8_0000_0000_0000 | (@as(u64, h & 0x3ff) << 42);
}

pub const Vfp = struct {
    /// 64 32-bit words backing `s0..s31` (first 32 words) and `d0..d31` (all 64 words)
    s: [64]u32 = @splat(0),
    /// 32 128-bit SIMD/FP registers `V0..V31` (`Q0..Q31` / `D0..D31` / `S0..S31`) for AArch64
    v: [32]u128 = @splat(0),

    /// True when emulating Cortex-A53 VFPv4-D32 (with Armv8's additions) instead of ARM1176
    /// VFPv2-D16
    is_vfpv4: bool = false,

    /// Floating-Point System ID Register
    fpsid: u32 = 0x410120b5,
    /// Floating-Point Status and Control Register
    fpscr: u32 = 0,
    /// AArch64 Floating-Point Control Register & Status Register
    fpcr64: u64 = 0,
    fpsr64: u64 = 0,
    /// Floating-Point Exception Control Register (bit 30 = EN)
    fpexc: u32 = 0,
    fpinst: u32 = 0,
    fpinst2: u32 = 0,

    pub inline fn isEnabled(self: *const Vfp) bool {
        return (self.fpexc & (1 << 30)) != 0;
    }

    pub inline fn getS(self: *const Vfp, idx: u5) f32 {
        return @bitCast(self.s[idx]);
    }

    pub inline fn setS(self: *Vfp, idx: u5, val: f32) void {
        self.s[idx] = @bitCast(val);
    }

    pub inline fn getD(self: *const Vfp, idx: u5) f64 {
        const base: usize = @as(usize, idx) * 2;
        const lo: u64 = self.s[base];
        const hi: u64 = self.s[base + 1];
        return @bitCast((hi << 32) | lo);
    }

    pub inline fn setD(self: *Vfp, idx: u5, val: f64) void {
        const base: usize = @as(usize, idx) * 2;
        const bits: u64 = @bitCast(val);
        self.s[base] = @truncate(bits);
        self.s[base + 1] = @truncate(bits >> 32);
    }

    pub inline fn getDU64(self: *const Vfp, idx: u5) u64 {
        const base: usize = @as(usize, idx) * 2;
        const lo: u64 = self.s[base];
        const hi: u64 = self.s[base + 1];
        return (hi << 32) | lo;
    }

    pub inline fn setDU64(self: *Vfp, idx: u5, bits: u64) void {
        const base: usize = @as(usize, idx) * 2;
        self.s[base] = @truncate(bits);
        self.s[base + 1] = @truncate(bits >> 32);
    }

    pub fn readSysReg(self: *const Vfp, reg: u4) u32 {
        return switch (reg) {
            0 => if (self.is_vfpv4) 0x410340f4 else self.fpsid,
            1 => self.fpscr,
            6 => if (self.is_vfpv4) 0x12111111 else 0x00000000, // MVFR1: Cortex-A53 (VFPv4, half-precision, Advanced SIMD)
            7 => if (self.is_vfpv4) 0x10110222 else 0x11110222, // MVFR0 (A_SIMD=2 -> 32 D regs)
            8 => self.fpexc,
            9 => self.fpinst,
            10 => self.fpinst2,
            else => 0,
        };
    }

    pub fn writeSysReg(self: *Vfp, reg: u4, val: u32) void {
        switch (reg) {
            1 => self.fpscr = val,
            8 => self.fpexc = val,
            9 => self.fpinst = val,
            10 => self.fpinst2 = val,
            else => {},
        }
    }

    pub inline fn updateCmpFlags(self: *Vfp, comptime T: type, a: T, b: T) void {
        var nzcv: u32 = 0;
        if (std.math.isNan(a) or std.math.isNan(b)) {
            // Unordered: N=0, Z=0, C=1, V=1
            nzcv = 0b0011;
        } else if (a == b) {
            // Equal: N=0, Z=1, C=1, V=0
            nzcv = 0b0110;
        } else if (a < b) {
            // Less than: N=1, Z=0, C=0, V=0
            nzcv = 0b1000;
        } else {
            // Greater than: N=0, Z=0, C=1, V=0
            nzcv = 0b0010;
        }
        self.fpscr = (self.fpscr & 0x0fff_ffff) | (nzcv << 28);
    }

    fn floatToSignedInt(comptime T: type, val: T, round_zero: bool, fpscr: u32) i32 {
        if (std.math.isNan(val)) return 0;
        const r = if (round_zero) @trunc(val) else switch ((fpscr >> 22) & 3) {
            0 => @round(val), // RN (nearest)
            1 => @ceil(val), // RP (+inf)
            2 => @floor(val), // RM (-inf)
            3 => @trunc(val), // RZ (zero)
            else => unreachable,
        };
        if (r >= 2147483647.0) return std.math.maxInt(i32);
        if (r <= -2147483648.0) return std.math.minInt(i32);
        return @intFromFloat(r);
    }

    fn floatToUnsignedInt(comptime T: type, val: T, round_zero: bool, fpscr: u32) u32 {
        if (std.math.isNan(val) or val <= 0.0) return 0;
        const r = if (round_zero) @trunc(val) else switch ((fpscr >> 22) & 3) {
            0 => @round(val),
            1 => @ceil(val),
            2 => @floor(val),
            3 => @trunc(val),
            else => unreachable,
        };
        if (r >= 4294967295.0) return std.math.maxInt(u32);
        return @intFromFloat(r);
    }

    pub fn expandImmF32(imm8: u8) f32 {
        const sign: u32 = (imm8 >> 7) & 1;
        const not_b6: u32 = ((imm8 >> 6) & 1) ^ 1;
        const exp: u32 = (not_b6 << 7) | (if (not_b6 == 0) @as(u32, 0x1f << 2) else 0) | ((imm8 >> 4) & 3);
        const frac: u32 = (@as(u32, imm8 & 0xf)) << 19;
        return @bitCast((sign << 31) | (exp << 23) | frac);
    }

    pub fn expandImmF64(imm8: u8) f64 {
        const sign: u64 = (imm8 >> 7) & 1;
        const not_b6: u64 = ((imm8 >> 6) & 1) ^ 1;
        const exp: u64 = (not_b6 << 10) | (if (not_b6 == 0) @as(u64, 0xff << 2) else 0) | ((imm8 >> 4) & 3);
        const frac: u64 = (@as(u64, imm8 & 0xf)) << 48;
        return @bitCast((sign << 63) | (exp << 52) | frac);
    }

    /// Executes a VFP data processing instruction (`(inst & 0x0f00_0010) == 0x0e00_0000`).
    pub fn executeDataProc(self: *Vfp, inst: u32) void {
        const is_double = ((inst >> 8) & 0xf) == 11;
        const p: u4 = @truncate((inst >> 23) & 1);
        const q: u4 = @truncate((inst >> 21) & 1);
        const r: u4 = @truncate((inst >> 20) & 1);
        const s: u4 = @truncate((inst >> 6) & 1);
        const op4: u4 = (p << 3) | (q << 2) | (r << 1) | s;

        const sd: u5 = @truncate((((inst >> 12) & 0xf) << 1) | ((inst >> 22) & 1));
        const sn: u5 = @truncate((((inst >> 16) & 0xf) << 1) | ((inst >> 7) & 1));
        const sm: u5 = @truncate(((inst & 0xf) << 1) | ((inst >> 5) & 1));

        const dd: u5 = @truncate((((inst >> 22) & 1) << 4) | ((inst >> 12) & 0xf));
        const dn: u5 = @truncate((((inst >> 7) & 1) << 4) | ((inst >> 16) & 0xf));
        const dm: u5 = @truncate((((inst >> 5) & 1) << 4) | (inst & 0xf));

        if (op4 == 0b1110) {
            // VFPv3 VMOV (immediate)
            const imm8: u8 = @truncate((((inst >> 16) & 0xf) << 4) | (inst & 0xf));
            if (!is_double) {
                self.setS(sd, expandImmF32(imm8));
            } else {
                self.setD(dd, expandImmF64(imm8));
            }
            return;
        }

        if (op4 != 0b1111) {
            // Binary operations
            if (!is_double) {
                const a = self.getS(sn);
                const b = self.getS(sm);
                const d = self.getS(sd);
                const res: f32 = switch (op4) {
                    0b0000 => d + (a * b), // VMLA
                    0b0001 => d - (a * b), // VMLS
                    0b0010 => -d + (a * b), // VNMLS
                    0b0011 => -(d + (a * b)), // VNMLA
                    0b0100 => a * b, // VMUL
                    0b0101 => -(a * b), // VNMUL
                    0b0110 => a + b, // VADD
                    0b0111 => a - b, // VSUB
                    0b1000 => a / b, // VDIV
                    0b1010 => @mulAdd(f32, a, b, -d), // VFNMS
                    0b1011 => @mulAdd(f32, -a, b, -d), // VFNMA
                    0b1100 => @mulAdd(f32, a, b, d), // VFMA
                    0b1101 => @mulAdd(f32, -a, b, d), // VFMS
                    else => d,
                };
                self.setS(sd, res);
            } else {
                const a = self.getD(dn);
                const b = self.getD(dm);
                const d = self.getD(dd);
                const res: f64 = switch (op4) {
                    0b0000 => d + (a * b),
                    0b0001 => d - (a * b),
                    0b0010 => -d + (a * b),
                    0b0011 => -(d + (a * b)),
                    0b0100 => a * b,
                    0b0101 => -(a * b),
                    0b0110 => a + b,
                    0b0111 => a - b,
                    0b1000 => a / b,
                    0b1010 => @mulAdd(f64, a, b, -d), // VFNMS
                    0b1011 => @mulAdd(f64, -a, b, -d), // VFNMA
                    0b1100 => @mulAdd(f64, a, b, d), // VFMA
                    0b1101 => @mulAdd(f64, -a, b, d), // VFMS
                    else => d,
                };
                self.setD(dd, res);
            }
            return;
        }

        // Extension operations (op4 == 0b1111), sub-opcode in Sn (5 bits)
        switch (sn) {
            0b00000 => {
                // VMOV (register)
                if (!is_double) self.s[sd] = self.s[sm] else self.setDU64(dd, self.getDU64(dm));
            },
            0b00001 => {
                // VABS
                if (!is_double) self.setS(sd, @abs(self.getS(sm))) else self.setD(dd, @abs(self.getD(dm)));
            },
            0b00010 => {
                // VNEG
                if (!is_double) self.setS(sd, -self.getS(sm)) else self.setD(dd, -self.getD(dm));
            },
            0b00011 => {
                // VSQRT
                if (!is_double) self.setS(sd, @sqrt(self.getS(sm))) else self.setD(dd, @sqrt(self.getD(dm)));
            },
            0b01000, 0b01001 => {
                // VCMP / VCMPE (register)
                if (!is_double) {
                    self.updateCmpFlags(f32, self.getS(sd), self.getS(sm));
                } else {
                    self.updateCmpFlags(f64, self.getD(dd), self.getD(dm));
                }
            },
            0b01010, 0b01011 => {
                // VCMP / VCMPE (#0.0)
                if (!is_double) {
                    self.updateCmpFlags(f32, self.getS(sd), 0.0);
                } else {
                    self.updateCmpFlags(f64, self.getD(dd), 0.0);
                }
            },
            0b00100, 0b00101 => {
                // VCVTB / VCVTT from half precision (bottom or top half of Sm) to single or double
                const shift: u5 = if ((sn & 1) != 0) 16 else 0;
                const h: u16 = @truncate(self.s[sm] >> shift);
                const m = HalfMode.fromFpscr(self.fpscr);
                if (!is_double) self.s[sd] = halfToSingle(h, m) else self.setDU64(dd, halfToDouble(h, m));
            },
            0b00110, 0b00111 => {
                // VCVTB / VCVTT from single or double to half precision (bottom or top half of Sd)
                const shift: u5 = if ((sn & 1) != 0) 16 else 0;
                const m = HalfMode.fromFpscr(self.fpscr);
                const h: u32 = if (!is_double) singleToHalf(self.s[sm], m) else doubleToHalf(self.getDU64(dm), m);
                self.s[sd] = (self.s[sd] & ~(@as(u32, 0xffff) << shift)) | (h << shift);
            },
            0b01100, 0b01101, 0b01110 => {
                // VRINTR (as FPSCR rounds), VRINTZ (towards zero), VRINTX (as FPSCR, inexact):
                // Armv8's, not the ARM1176's
                if (!self.is_vfpv4) return;
                const mode: RoundMode = if (sn == 0b01101) .zero else RoundMode.fromFpscr(self.fpscr);
                if (!is_double) self.setS(sd, roundToIntegral(f32, self.getS(sm), mode)) else self.setD(dd, roundToIntegral(f64, self.getD(dm), mode));
            },
            0b01111 => {
                // VCVT.F64.F32 / VCVT.F32.F64
                if (!is_double) {
                    // Single -> Double: VCVT.F64.F32 Dd, Sm
                    const val: f64 = @floatCast(self.getS(sm));
                    self.setD(dd, val);
                } else {
                    // Double -> Single: VCVT.F32.F64 Sd, Dm
                    const val: f32 = @floatCast(self.getD(dm));
                    self.setS(sd, val);
                }
            },
            0b10000 => {
                // VCVT.F32.U32 / VCVT.F64.U32 (unsigned int in Sm -> float/double)
                const uval: u32 = self.s[sm];
                if (!is_double) {
                    self.setS(sd, @floatFromInt(uval));
                } else {
                    self.setD(dd, @floatFromInt(uval));
                }
            },
            0b10001 => {
                // VCVT.F32.S32 / VCVT.F64.S32 (signed int in Sm -> float/double)
                const ival: i32 = @bitCast(self.s[sm]);
                if (!is_double) {
                    self.setS(sd, @floatFromInt(ival));
                } else {
                    self.setD(dd, @floatFromInt(ival));
                }
            },
            0b11000, 0b11001 => {
                // VCVT.U32.F32 / VCVT.U32.F64 (sn == 0b11000 rounds per FPSCR, sn == 0b11001 rounds towards zero)
                const round_zero = (sn & 1) != 0;
                const ures = if (!is_double)
                    floatToUnsignedInt(f32, self.getS(sm), round_zero, self.fpscr)
                else
                    floatToUnsignedInt(f64, self.getD(dm), round_zero, self.fpscr);
                self.s[sd] = ures;
            },
            0b11010, 0b11011 => {
                // VCVT.S32.F32 / VCVT.S32.F64
                const round_zero = (sn & 1) != 0;
                const ires = if (!is_double)
                    floatToSignedInt(f32, self.getS(sm), round_zero, self.fpscr)
                else
                    floatToSignedInt(f64, self.getD(dm), round_zero, self.fpscr);
                self.s[sd] = @bitCast(ires);
            },
            // VCVT between floating-point and fixed-point. The fixed-point value is in the
            // destination register itself, with as many fraction bits below the point as the
            // instruction carries: a compiler reaches for these to scale an integer by a power
            // of two as it converts, rather than convert and then multiply.
            0b10100, 0b10101, 0b10110, 0b10111 => {
                // Fixed-point to floating-point
                const wide = (sn & 1) != 0; // 32 bits of it, rather than 16
                const is_unsigned = (sn & 0b10) != 0;
                const frac = fractionBits(wide, sm);
                const raw: u32 = if (is_double) @truncate(self.getDU64(dd)) else self.s[sd];
                const whole: f64 = if (is_unsigned)
                    @floatFromInt(if (wide) raw else @as(u16, @truncate(raw)))
                else if (wide)
                    @floatFromInt(@as(i32, @bitCast(raw)))
                else
                    @floatFromInt(@as(i16, @bitCast(@as(u16, @truncate(raw)))));
                const val = std.math.ldexp(whole, -@as(i32, frac));
                if (is_double) self.setD(dd, val) else self.setS(sd, @floatCast(val));
            },
            0b11100, 0b11101, 0b11110, 0b11111 => {
                // Floating-point to fixed-point, always rounding towards zero
                const wide = (sn & 1) != 0;
                const is_unsigned = (sn & 0b10) != 0;
                const frac = fractionBits(wide, sm);
                const val = if (is_double) self.getD(dd) else @as(f64, self.getS(sd));
                const raw = floatToFixed(val, frac, wide, is_unsigned);
                if (is_double) self.setDU64(dd, raw) else self.s[sd] = raw;
            },
            else => {},
        }
    }

    /// How far below the point a fixed-point conversion's value sits: the immediate the
    /// instruction carries, taken from the width of the whole thing.
    fn fractionBits(wide: bool, imm: u5) u6 {
        const width: u6 = if (wide) 32 else 16;
        const amount: u6 = imm;
        return if (amount > width) 0 else width - amount;
    }

    /// A floating-point value as the fixed-point one it converts to, in the low bits of the
    /// register and nothing above them, saturated at what its width can hold.
    fn floatToFixed(val: f64, frac: u6, wide: bool, is_unsigned: bool) u32 {
        if (std.math.isNan(val)) return 0;
        const scaled = @trunc(std.math.ldexp(val, @as(i32, frac)));
        if (is_unsigned) {
            const max: f64 = if (wide) 4294967295 else 65535;
            const v: u32 = @intFromFloat(std.math.clamp(scaled, 0, max));
            return if (wide) v else v & 0xffff;
        }
        const max: f64 = if (wide) 2147483647 else 32767;
        const min: f64 = if (wide) -2147483648 else -32768;
        const v: i32 = @intFromFloat(std.math.clamp(scaled, min, max));
        const bits: u32 = @bitCast(v);
        return if (wide) bits else bits & 0xffff;
    }
};

/// How a value rounds to an integer.
pub const RoundMode = enum {
    nearest_even,
    plus_inf,
    minus_inf,
    zero,
    nearest_away,

    pub fn fromFpscr(fpscr: u32) RoundMode {
        return switch ((fpscr >> 22) & 3) {
            0 => .nearest_even,
            1 => .plus_inf,
            2 => .minus_inf,
            else => .zero,
        };
    }

    /// The RM field of VRINT{A,N,P,M} and VCVT{A,N,P,M}.
    fn fromRm(rm: u2) RoundMode {
        return switch (rm) {
            0 => .nearest_away,
            1 => .nearest_even,
            2 => .plus_inf,
            3 => .minus_inf,
        };
    }
};

/// `v` rounded to an integral value (still a float) as `mode` says.
pub fn roundToIntegral(comptime T: type, v: T, mode: RoundMode) T {
    return switch (mode) {
        // A tie rounds to the even neighbour
        .nearest_even => @round(v) - (if (@abs(v - @trunc(v)) == 0.5 and @mod(@round(v), 2) != 0) std.math.sign(v) else 0),
        .plus_inf => @ceil(v),
        .minus_inf => @floor(v),
        .zero => @trunc(v),
        .nearest_away => @round(v),
    };
}

/// `v` converted to a 32-bit integer, rounding as `mode` says and saturating; NaN converts to 0.
pub fn toInt32(comptime T: type, v: T, signed: bool, mode: RoundMode) u32 {
    if (std.math.isNan(v)) return 0;
    const r: f64 = roundToIntegral(f64, v, mode);
    if (signed) {
        if (r >= 2147483647.0) return 0x7fff_ffff;
        if (r <= -2147483648.0) return 0x8000_0000;
        return @bitCast(@as(i32, @intFromFloat(r)));
    }
    if (r <= 0) return 0;
    if (r >= 4294967295.0) return 0xffff_ffff;
    return @intFromFloat(r);
}

/// `FPMaxNum` / `FPMinNum`: the larger (or smaller) of `a` and `b`, where a quiet NaN loses to a
/// number; any other NaN gives a NaN. +0 is larger than -0.
pub fn maxNum(comptime T: type, a: T, b: T, is_max: bool) T {
    const Bits = @Int(.unsigned, @bitSizeOf(T));
    const quiet_bit: Bits = @as(Bits, 1) << (std.math.floatMantissaBits(T) - 1);
    const a_nan = std.math.isNan(a);
    const b_nan = std.math.isNan(b);
    const a_quiet = a_nan and @as(Bits, @bitCast(a)) & quiet_bit != 0;
    const b_quiet = b_nan and @as(Bits, @bitCast(b)) & quiet_bit != 0;
    if (a_quiet and !b_nan) return b;
    if (b_quiet and !a_nan) return a;
    if (a_nan or b_nan) return std.math.nan(T);
    if (a == 0 and b == 0) {
        const neg = if (is_max) std.math.signbit(a) and std.math.signbit(b) else std.math.signbit(a) or std.math.signbit(b);
        return if (neg) -@as(T, 0) else 0;
    }
    return if (is_max) @max(a, b) else @min(a, b);
}

/// The Armv8 floating point additions that have no condition (`0xfe......`, the same in A32 and
/// T32): VSEL (on the flags `apsr`), VMAXNM, VMINNM, VRINT{A,N,P,M} and VCVT{A,N,P,M}. Whether
/// `inst` was one.
pub fn executeArmv8(self: *Vfp, inst: u32, apsr: u32) bool {
    if (inst >> 24 != 0xfe or (inst >> 9) & 7 != 0b101 or inst & (1 << 4) != 0) return false;
    const is_double = (inst >> 8) & 1 != 0;
    const vd: u5 = if (is_double) @truncate((((inst >> 22) & 1) << 4) | ((inst >> 12) & 0xf)) else @truncate((((inst >> 12) & 0xf) << 1) | ((inst >> 22) & 1));
    const vn: u5 = if (is_double) @truncate((((inst >> 7) & 1) << 4) | ((inst >> 16) & 0xf)) else @truncate((((inst >> 16) & 0xf) << 1) | ((inst >> 7) & 1));
    const vm: u5 = if (is_double) @truncate((((inst >> 5) & 1) << 4) | (inst & 0xf)) else @truncate(((inst & 0xf) << 1) | ((inst >> 5) & 1));
    const sd_int: u5 = @truncate((((inst >> 12) & 0xf) << 1) | ((inst >> 22) & 1));
    if (inst & (1 << 23) == 0) {
        // VSEL: EQ, VS, GE, GT
        const cond: u4 = switch (@as(u2, @truncate(inst >> 20))) {
            0 => 0x0,
            1 => 0x6,
            2 => 0xa,
            3 => 0xc,
        };
        const take_n = @import("decoder.zig").checkCond(cond, apsr);
        if (is_double) self.setDU64(vd, self.getDU64(if (take_n) vn else vm)) else self.s[vd] = self.s[if (take_n) vn else vm];
        return true;
    }
    switch ((inst >> 20) & 3) {
        0 => {
            // VMAXNM, VMINNM
            const is_max = inst & (1 << 6) == 0;
            if (is_double) {
                self.setD(vd, maxNum(f64, self.getD(vn), self.getD(vm), is_max));
            } else {
                self.setS(vd, maxNum(f32, self.getS(vn), self.getS(vm), is_max));
            }
            return true;
        },
        3 => {
            const mode = RoundMode.fromRm(@truncate(inst >> 16));
            if ((inst >> 18) & 3 == 0b10 and inst & (1 << 6) != 0) {
                // VRINT{A,N,P,M}
                if (is_double) self.setD(vd, roundToIntegral(f64, self.getD(vm), mode)) else self.setS(vd, roundToIntegral(f32, self.getS(vm), mode));
                return true;
            }
            if ((inst >> 18) & 3 == 0b11 and inst & (1 << 6) != 0) {
                // VCVT{A,N,P,M} to a 32-bit integer in Sd
                const signed = inst & (1 << 7) != 0;
                self.s[sd_int] = if (is_double) toInt32(f64, self.getD(vm), signed, mode) else toInt32(f32, self.getS(vm), signed, mode);
                return true;
            }
            return false;
        },
        else => return false,
    }
}

test "the Armv8 floating point additions: VSEL, VMAXNM, VRINT and VCVT with their own rounding" {
    var v: Vfp = .{};
    v.setS(0, 2.5);
    v.setS(1, -1.5);
    // VSEL.F32 GE s2, s0, s1 (vselge: 0xfe201a00 | Vn s0 | Vm s1 (M=1))
    try std.testing.expect(executeArmv8(&v, 0xfe20_1a20, 0)); // N == V: GE holds
    try std.testing.expectEqual(@as(f32, 2.5), v.getS(2));
    try std.testing.expect(executeArmv8(&v, 0xfe20_1a20, 1 << 31)); // N != V
    try std.testing.expectEqual(@as(f32, -1.5), v.getS(2));
    // VMINNM.F32 s2, s0, s1, and with a quiet NaN, which loses to the number
    try std.testing.expect(executeArmv8(&v, 0xfe80_1a60, 0));
    try std.testing.expectEqual(@as(f32, -1.5), v.getS(2));
    v.s[0] = 0x7fc0_0000;
    try std.testing.expect(executeArmv8(&v, 0xfe80_1a60, 0));
    try std.testing.expectEqual(@as(f32, -1.5), v.getS(2));
    v.setS(0, 2.5);
    // VRINTN.F32 s2, s0 (2.5 to even: 2), VRINTA (away: 3)
    try std.testing.expect(executeArmv8(&v, 0xfeb9_1a40, 0));
    try std.testing.expectEqual(@as(f32, 2.0), v.getS(2));
    try std.testing.expect(executeArmv8(&v, 0xfeb8_1a40, 0));
    try std.testing.expectEqual(@as(f32, 3.0), v.getS(2));
    // VCVTM.S32.F32 s2, s1 (-1.5 down: -2)
    try std.testing.expect(executeArmv8(&v, 0xfebf_1ae0, 0));
    try std.testing.expectEqual(@as(u32, 0xffff_fffe), v.s[2]);
}

test "VFPv2/VFPv4 single and double precision operations, D16..D31, and VMOV immediate" {
    var vfp: Vfp = .{ .is_vfpv4 = true };
    vfp.fpexc = 1 << 30;
    vfp.setS(0, 3.5);
    vfp.setS(1, 2.0);
    // VADD.F32 s2, s0, s1: 0xee301a20 -> sd=2 (Vd=1, D=0), sn=0 (Vn=0, N=0), sm=1 (Vm=0, M=1)
    const vadd_s2_s0_s1: u32 = 0xee30_1a20;
    vfp.executeDataProc(vadd_s2_s0_s1);
    try std.testing.expectEqual(@as(f32, 5.5), vfp.getS(2));

    // VCVT.F64.F32 d3, s2: 0xeeb73ac1 (op4=1111, sn=01111 -> Vn=7, N=1, dd=3, sm=2 -> Vm=1, M=0)
    const vcvt_d3_s2: u32 = 0xeeb7_3ac1;
    vfp.executeDataProc(vcvt_d3_s2);
    try std.testing.expectEqual(@as(f64, 5.5), vfp.getD(3));

    // VMOV.F64 d16, #1.0 (imm8 = 0x70 -> Vn=7, Vm=0, D=1, Vd=0 -> 0xeef70b00)
    vfp.executeDataProc(0xeef7_0b00);
    try std.testing.expectEqual(@as(f64, 1.0), vfp.getD(16));
}

test "VCVTB and VCVTT convert between half precision and single or double precision" {
    var vfp: Vfp = .{ .is_vfpv4 = true };
    vfp.fpexc = 1 << 30;
    vfp.s[0] = 0xdead_beef;
    vfp.setS(1, 1.0);
    vfp.setS(2, 65520.0); // halfway between the largest half (65504) and the next binade
    vfp.executeDataProc(0xeeb30a60); // vcvtb.f16.f32 s0, s1
    vfp.executeDataProc(0xeeb30ac1); // vcvtt.f16.f32 s0, s2
    try std.testing.expectEqual(@as(u32, 0x7c00_3c00), vfp.s[0]); // 65520 rounds to infinity
    vfp.executeDataProc(0xeef21a40); // vcvtb.f32.f16 s3, s0
    try std.testing.expectEqual(@as(f32, 1.0), vfp.getS(3));

    // Rounding towards zero gives the largest finite half instead
    vfp.fpscr = 3 << 22;
    vfp.executeDataProc(0xeeb30ac1);
    try std.testing.expectEqual(@as(u32, 0x7bff), vfp.s[0] >> 16);

    // Alternative half precision: no infinities, so 65520 rounds up to 65536
    vfp.fpscr = 1 << 26;
    vfp.executeDataProc(0xeeb30ac1);
    try std.testing.expectEqual(@as(u32, 0x7c00), vfp.s[0] >> 16);
    vfp.executeDataProc(0xeeb22ac0); // vcvtt.f32.f16 s4, s0
    try std.testing.expectEqual(@as(f32, 65536.0), vfp.getS(4));

    // NaNs keep their payload unless FPSCR.DN is set
    vfp.fpscr = 0;
    vfp.s[2] = 0xffc0_2000;
    vfp.executeDataProc(0xeeb30ac1);
    try std.testing.expectEqual(@as(u32, 0xfe01), vfp.s[0] >> 16);
    vfp.fpscr = 1 << 25;
    vfp.executeDataProc(0xeeb30ac1);
    try std.testing.expectEqual(@as(u32, 0x7e00), vfp.s[0] >> 16);

    // From double precision, into the top half of s5
    vfp.fpscr = 0;
    vfp.s[5] = 0x0000_1234;
    vfp.setD(4, -0.5);
    vfp.executeDataProc(0xeef32bc4); // vcvtt.f16.f64 s5, d4
    try std.testing.expectEqual(@as(u32, 0xb800_1234), vfp.s[5]);
}

test "VCVT scales as it converts between floating-point and fixed-point" {
    var vfp: Vfp = .{};

    // vcvt.f32.s32 s0, s0, #3: 200 counted in eighths is 25
    vfp.s[0] = 200;
    vfp.executeDataProc(0xeeba0aee);
    try std.testing.expectEqual(@as(f32, 25.0), vfp.getS(0));

    // vcvt.s32.f32 s0, s0, #3: and back again, rounding towards zero
    vfp.setS(0, 25.9);
    vfp.executeDataProc(0xeebe0aee);
    try std.testing.expectEqual(@as(u32, 207), vfp.s[0]);

    // vcvt.f32.s16 s0, s0, #8: only the low half of the register, as a signed value
    vfp.s[0] = 0xdead_ff00;
    vfp.executeDataProc(0xeeba0a44);
    try std.testing.expectEqual(@as(f32, -1.0), vfp.getS(0));

    // vcvt.u16.f32 s0, s0, #4: saturated at what 16 bits hold, and nothing above them
    vfp.setS(0, 5000.5);
    vfp.executeDataProc(0xeebf0a46);
    try std.testing.expectEqual(@as(u32, 65535), vfp.s[0]);
    vfp.setS(0, -1.0);
    vfp.executeDataProc(0xeebf0a46);
    try std.testing.expectEqual(@as(u32, 0), vfp.s[0]);
    vfp.setS(0, 100.25);
    vfp.executeDataProc(0xeebf0a46);
    try std.testing.expectEqual(@as(u32, 1604), vfp.s[0]);

    // vcvt.f64.s32 d0, d0, #17: double precision takes the value from the register as well
    vfp.setDU64(0, 13107);
    vfp.executeDataProc(0xeeba0be7);
    try std.testing.expect(@abs(vfp.getD(0) - 0.09999847) < 1e-6);
}
