//! SIO's interpolators (INTERP0 and INTERP1; each core has its own pair), which the RP2040 and
//! the RP2350 have alike: each has two accumulators, which its two lanes shift, mask and add a
//! base to, and a third result that adds both lanes to a third base. INTERP0 can blend between
//! its bases, and INTERP1 can clamp.

const std = @import("std");

pub const Interp = struct {
    accum: [2]u32 = @splat(0),
    base: [3]u32 = @splat(0),
    ctrl: [2]u32 = @splat(0),
    /// Which: INTERP0 (which blends) or INTERP1 (which clamps).
    index: u1 = 0,

    const blend_bit = 1 << 21;
    const clamp_bit = 1 << 22;
    const signed_bit = 1 << 15;
    /// CTRL_LANE0's bits that can be written: INTERP0's lane 0 has BLEND, INTERP1's CLAMP.
    fn ctrlMask(self: *const Interp, lane: u1) u32 {
        if (lane == 1) return 0x1f_ffff;
        return 0x1f_ffff | @as(u32, if (self.index == 0) blend_bit else clamp_bit);
    }

    const Results = struct {
        lane: [2]u32,
        full: u32,
        /// Each lane's shift and mask, without its base.
        sm: [2]u32,
        /// Whether a lane has masked off any set bits above its MSB.
        overf: [2]bool,
    };

    fn compute(self: *const Interp) Results {
        var r: Results = undefined;
        var input: [2]u32 = undefined;
        for (0..2) |i| {
            const c = self.ctrl[i];
            input[i] = if (c & (1 << 16) != 0) self.accum[i ^ 1] else self.accum[i]; // CROSS_INPUT
            const shift: u5 = @truncate(c);
            const lsb: u5 = @truncate(c >> 5);
            const msb: u5 = @truncate(c >> 10);
            const shifted = input[i] >> shift;
            const mask = bitsTo(msb) & ~(bitsTo(lsb) >> 1);
            var sm = shifted & mask;
            if (c & signed_bit != 0 and sm & (@as(u32, 1) << msb) != 0) sm |= ~bitsTo(msb);
            r.sm[i] = sm;
            r.overf[i] = msb != 31 and shifted >> msb >> 1 != 0;
        }
        const c0 = self.ctrl[0];
        for (0..2) |i| {
            const raw = self.ctrl[i] & (1 << 18) != 0; // ADD_RAW
            r.lane[i] = self.base[i] +% if (raw) input[i] else r.sm[i];
        }
        r.full = self.base[2] +% r.sm[0] +% r.sm[1];
        if (self.index == 0 and c0 & blend_bit != 0) {
            // Lane 1 blends from BASE0 to BASE1, by its 8 LSBs (a fraction of 256)
            const alpha: i64 = r.sm[1] & 0xff;
            r.lane[1] = if (self.ctrl[1] & signed_bit != 0) blk: {
                const b0: i64 = @as(i32, @bitCast(self.base[0]));
                const b1: i64 = @as(i32, @bitCast(self.base[1]));
                break :blk @truncate(@as(u64, @bitCast(b0 + ((alpha * (b1 - b0)) >> 8))));
            } else blk: {
                const b0: i64 = self.base[0];
                const b1: i64 = self.base[1];
                break :blk @truncate(@as(u64, @bitCast(b0 + ((alpha * (b1 - b0)) >> 8))));
            };
            r.lane[0] = r.sm[0];
            r.full = self.base[2] +% r.sm[0];
        } else if (self.index == 1 and c0 & clamp_bit != 0) {
            // Lane 0 is clamped to BASE0 to BASE1
            r.lane[0] = if (c0 & signed_bit != 0) blk: {
                const v: i32 = @bitCast(r.sm[0]);
                break :blk @bitCast(std.math.clamp(v, @as(i32, @bitCast(self.base[0])), @max(@as(i32, @bitCast(self.base[0])), @as(i32, @bitCast(self.base[1])))));
            } else std.math.clamp(r.sm[0], self.base[0], @max(self.base[0], self.base[1]));
        }
        return r;
    }

    fn bitsTo(msb: u5) u32 {
        return @as(u32, 0xffff_ffff) >> (31 - msb);
    }

    /// A lane's result as the bus shows it: with FORCE_MSB in bits 29:28.
    fn shown(self: *const Interp, i: usize, v: u32) u32 {
        return v | ((self.ctrl[i] >> 19) & 3) << 28;
    }

    /// POP: both accumulators take their lane's result (or, with CROSS_RESULT, the other's).
    fn pop(self: *Interp, r: Results) void {
        for (0..2) |i| self.accum[i] = if (self.ctrl[i] & (1 << 17) != 0) r.lane[i ^ 1] else r.lane[i];
    }

    pub fn read(self: *Interp, off: u32) u32 {
        return switch (off) {
            0x00, 0x04 => self.accum[off / 4],
            0x08, 0x0c, 0x10 => self.base[(off - 0x08) / 4],
            0x14, 0x18, 0x1c, 0x20, 0x24, 0x28 => blk: {
                const r = self.compute();
                const which = (off - 0x14) / 4 % 3;
                const v = if (which == 2) r.full else self.shown(which, r.lane[which]);
                if (off < 0x20) self.pop(r);
                break :blk v;
            },
            0x2c => blk: {
                const r = self.compute();
                const o0: u32 = @intFromBool(r.overf[0]);
                const o1: u32 = @intFromBool(r.overf[1]);
                break :blk self.ctrl[0] | o0 << 23 | o1 << 24 | (o0 | o1) << 25;
            },
            0x30 => self.ctrl[1],
            0x34, 0x38 => self.compute().sm[(off - 0x34) / 4],
            else => 0,
        };
    }

    pub fn write(self: *Interp, off: u32, v: u32) void {
        switch (off) {
            0x00, 0x04 => self.accum[off / 4] = v,
            0x08, 0x0c, 0x10 => self.base[(off - 0x08) / 4] = v,
            0x2c => self.ctrl[0] = v & self.ctrlMask(0),
            0x30 => self.ctrl[1] = v & self.ctrlMask(1),
            0x34, 0x38 => self.accum[(off - 0x34) / 4] +%= v,
            0x3c => {
                // BASE_1AND0: each half to its base, sign-extended if its lane is signed
                for (0..2) |i| {
                    const half: u16 = @truncate(v >> @intCast(i * 16));
                    self.base[i] = if (self.ctrl[i] & signed_bit != 0) @bitCast(@as(i32, @as(i16, @bitCast(half)))) else half;
                }
            },
            else => {},
        }
    }
};

test "an interpolator steps through a table, as the SDK's interp example does" {
    var it: Interp = .{};
    // Lane 0: (accum0 >> 0) & 0xff, plus BASE0 (the table); accum0 steps by 4 each POP
    it.write(0x2c, 0 | 2 << 5 | 7 << 10); // shift 0, mask 2..7
    it.write(0x08, 0x2000_0000);
    it.write(0x00, 0);
    it.write(0x10, 0); // BASE2
    it.write(0x0c, 4); // BASE1 (lane 1 adds 4)
    it.write(0x30, 0); // lane 1: shift 0, mask 0..0 of accum1
    try std.testing.expectEqual(@as(u32, 0x2000_0000), it.read(0x20)); // PEEK
    // POP: accum0 takes lane 0's result
    _ = it.read(0x14);
    try std.testing.expectEqual(@as(u32, 0x2000_0000), it.accum[0]);

    // A signed lane sign-extends from its MSB, and ACCUM0_ADD reads its shift and mask
    var s: Interp = .{};
    s.write(0x2c, 4 | 0 << 5 | 7 << 10 | 1 << 15); // shift 4, bits 0..7, signed
    s.write(0x00, 0xf80); // 0xf8 after the shift: -8
    try std.testing.expectEqual(@as(u32, 0xffff_fff8), s.read(0x34));
}

test "INTERP0 blends between its bases, and INTERP1 clamps" {
    var b: Interp = .{ .index = 0 };
    b.write(0x2c, Interp.blend_bit);
    b.write(0x30, 0 | 0 << 5 | 7 << 10); // lane 1: alpha from accum1's low byte
    b.write(0x08, 100);
    b.write(0x0c, 200);
    b.write(0x04, 128); // halfway
    try std.testing.expectEqual(@as(u32, 150), b.read(0x24));

    var c: Interp = .{ .index = 1 };
    c.write(0x2c, Interp.clamp_bit | 0 << 5 | 31 << 10 | Interp.signed_bit);
    c.write(0x08, @bitCast(@as(i32, -10)));
    c.write(0x0c, 10);
    c.write(0x00, 50);
    try std.testing.expectEqual(@as(u32, 10), c.read(0x20));
    c.write(0x00, @bitCast(@as(i32, -50)));
    try std.testing.expectEqual(@as(u32, @bitCast(@as(i32, -10))), c.read(0x20));
}
