//! The RP2350's true random number generator: once its source is enabled (RND_SOURCE_ENABLE),
//! it collects 192 bits from its ring oscillator into EHR_DATA0 to 5, and says so in
//! TRNG_VALID and RNG_ISR's EHR_VALID (an interrupt, unless masked in RNG_IMR). Reading
//! EHR_DATA5 clears them all, and it collects again.
//!
//! Its bits are the host's random bytes. A bit takes SAMPLE_CNT1 + 1 system clock cycles to
//! sample, and four times as many while the von Neumann decorrelator (which keeps about one
//! sampled bit in four) is not bypassed. Its entropy checks always pass.

const std = @import("std");
const host_posix = @import("../host/posix.zig");

pub const base: u32 = 0x400f_0000;
pub const irq = 39;

pub const Trng = struct {
    imr: u32 = 0xf,
    isr: u32 = 0,
    config: u32 = 0,
    ehr: [6]u32 = @splat(0),
    /// Whether EHR_DATA holds bits (TRNG_VALID): apart from RNG_ISR's EHR_VALID, which
    /// RNG_ICR clears.
    valid: bool = false,
    enabled: bool = false,
    sample_cnt1: u32 = 0xffff,
    autocorr_statistic: u32 = 0,
    debug_control: u32 = 0,
    debug_en: bool = false,
    /// When the bits it is collecting are all in (system clock cycles), while it collects.
    ready_at: ?u64 = null,

    const ehr_valid: u32 = 1 << 0;
    const vnc_bypass: u32 = 1 << 1;

    pub fn read(self: *Trng, off: u32, cycle: u64) u32 {
        self.collect(cycle);
        return switch (off) {
            0x100 => self.imr,
            0x104 => self.isr,
            0x10c => self.config,
            0x110 => @intFromBool(self.valid),
            0x114...0x128 => blk: {
                const i = (off - 0x114) / 4;
                const v = self.ehr[i];
                // Reading the last word clears them all, and it collects again
                if (i == 5 and self.valid) {
                    self.ehr = @splat(0);
                    self.valid = false;
                    self.start(cycle);
                }
                break :blk v;
            },
            0x12c => @intFromBool(self.enabled),
            0x130 => self.sample_cnt1,
            0x134 => self.autocorr_statistic,
            0x138 => self.debug_control,
            0x1b4 => @intFromBool(self.debug_en),
            0x1b8 => @intFromBool(self.ready_at != null),
            else => 0,
        };
    }

    pub fn write(self: *Trng, off: u32, v: u32, cycle: u64) void {
        self.collect(cycle);
        switch (off) {
            0x100 => self.imr = v & 0xf,
            // (AUTOCORR_ERR is only cleared by a reset)
            0x108 => self.isr &= ~(v & 0xd),
            0x10c => self.config = v & 3,
            0x12c => {
                self.enabled = v & 1 != 0;
                if (self.enabled) self.start(cycle) else self.ready_at = null;
            },
            0x130 => self.sample_cnt1 = v,
            0x134 => self.autocorr_statistic = 0,
            0x138 => self.debug_control = v & 0xe,
            0x140 => if (v & 1 != 0) {
                self.* = .{};
            },
            0x1b4 => self.debug_en = v & 1 != 0,
            // The bits collected so far, and the last ones, are forgotten (while it is off)
            0x1bc => if (!self.enabled) {
                self.ehr = @splat(0);
                self.valid = false;
            },
            else => {},
        }
    }

    /// Starts collecting (if it is on, and has not already got its bits).
    fn start(self: *Trng, cycle: u64) void {
        if (!self.enabled or self.valid or self.ready_at != null) return;
        const per_bit: u64 = (@as(u64, self.sample_cnt1) + 1) * @as(u64, if (self.debug_control & vnc_bypass != 0) 1 else 4);
        self.ready_at = cycle + 192 * per_bit;
    }

    /// Its bits are in, if their time has come.
    fn collect(self: *Trng, cycle: u64) void {
        const at = self.ready_at orelse return;
        if (cycle < at) return;
        self.ready_at = null;
        var bytes: [24]u8 = undefined;
        host_posix.getRandomBytes(&bytes);
        for (&self.ehr, 0..) |*w, i| w.* = std.mem.readInt(u32, bytes[i * 4 ..][0..4], .little);
        self.valid = true;
        self.isr |= ehr_valid;
    }

    /// Whether it raises its interrupt (at `cycle`).
    pub fn irqPending(self: *Trng, cycle: u64) bool {
        self.collect(cycle);
        return self.isr & ~self.imr & 0xf != 0;
    }

    /// When its bits are in, if it is collecting and would then raise its interrupt.
    pub fn nextIrqCycle(self: *const Trng) ?u64 {
        if (self.imr & ehr_valid != 0) return null;
        return self.ready_at;
    }
};

test "TRNG: 192 bits after their sampling time, cleared by reading the last word" {
    var t: Trng = .{};
    try std.testing.expectEqual(@as(u32, 0), t.read(0x1b8, 0)); // not busy
    t.write(0x138, 0xe, 0); // the checks and decorrelator bypassed
    t.write(0x130, 0, 0); // a bit every cycle
    t.write(0x12c, 1, 0);
    try std.testing.expectEqual(@as(u32, 1), t.read(0x1b8, 100)); // busy
    try std.testing.expectEqual(@as(u32, 0), t.read(0x114, 100)); // nothing yet
    try std.testing.expectEqual(@as(u32, 0), t.read(0x1b8, 192));
    try std.testing.expectEqual(@as(u32, 1), t.read(0x110, 192));
    var words: [6]u32 = undefined;
    for (&words, 0..) |*w, i| w.* = t.read(0x114 + @as(u32, @intCast(i)) * 4, 192);
    try std.testing.expect(words[0] != 0 or words[1] != 0 or words[2] != 0);
    // Read, they are cleared, and it collects again
    try std.testing.expectEqual(@as(u32, 0), t.read(0x110, 192));
    try std.testing.expectEqual(@as(u32, 0), t.read(0x114, 192));
    try std.testing.expectEqual(@as(u32, 1), t.read(0x1b8, 193));
    var again: [6]u32 = undefined;
    for (&again, 0..) |*w, i| w.* = t.read(0x114 + @as(u32, @intCast(i)) * 4, 400);
    try std.testing.expect(!std.mem.eql(u32, &words, &again));

    // Its interrupt, unmasked, until cleared
    try std.testing.expect(!t.irqPending(1000));
    t.write(0x100, 0xe, 1000);
    try std.testing.expect(t.irqPending(1000));
    t.write(0x108, 1, 1000);
    try std.testing.expect(!t.irqPending(1000));

    // Cleared, its bits are still there until read
    try std.testing.expectEqual(@as(u32, 1), t.read(0x110, 1000));

    // With the decorrelator, four sampled bits a kept bit (after its bits are forgotten)
    t.write(0x138, 0, 1000);
    t.write(0x12c, 0, 1000);
    t.write(0x1bc, 1, 1000);
    t.write(0x12c, 1, 1000);
    try std.testing.expectEqual(@as(u32, 1), t.read(0x1b8, 1000 + 4 * 192 - 1));
    try std.testing.expectEqual(@as(u32, 0), t.read(0x1b8, 1000 + 4 * 192));
}
