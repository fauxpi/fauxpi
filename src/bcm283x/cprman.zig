const std = @import("std");

/// BCM2835 Clock Manager (`brcm,bcm2835-cprman`) at `0x20101000` (size `0x2000`).
pub const Cprman = struct {
    pub const BASE_ADDR: u32 = 0x20101000;
    pub const SIZE: u32 = 0x2000;

    pub const CM_LOCK: u32 = 0x0114;
    pub const CM_BUSY: u32 = 1 << 7;
    pub const CM_ENAB: u32 = 1 << 4;
    pub const CM_SRC_MASK: u32 = 0xf;
    /// The PWM clock generator (`clk-bcm2835`), whose rate the PWM channels count at.
    pub const CM_PWMCTL: u32 = 0x00a0;
    pub const CM_PWMDIV: u32 = 0x00a4;
    /// A clock generator's divider: 12 integer bits above 12 fractional ones.
    pub const CM_DIV_FRAC_BITS: u5 = 12;

    /// The crystal every clock on the board is derived from.
    pub const OSC_HZ: u64 = 19_200_000;

    /// `A2W_PLLx_CTRL`: `NDIV` in bits 9:0 over `PDIV` in bits 14:12, multiplying the crystal.
    const a2w_plla_ctrl: u32 = 0x1100;
    const a2w_pllc_ctrl: u32 = 0x1120;
    const a2w_plld_ctrl: u32 = 0x1140;
    const a2w_pllh_ctrl: u32 = 0x1160;
    /// `A2W_PLLx_PER`: each PLL's peripheral channel, dividing it again (bits 7:0), off with
    /// bit 8 set.
    const a2w_plla_per: u32 = 0x1500;
    const a2w_pllc_per: u32 = 0x1520;
    const a2w_plld_per: u32 = 0x1540;
    const a2w_pllh_aux: u32 = 0x1360;
    const a2w_channel_off: u32 = 1 << 8;

    regs: [SIZE / 4]u32 = initDefaultRegs(),

    fn initDefaultRegs() [SIZE / 4]u32 {
        var r: [SIZE / 4]u32 = @splat(0);

        // CM_LOCK: all PLLs locked
        r[CM_LOCK / 4] = 0x0000FFFF;

        // Initialize A2W PLL control words (PDIV=1 [14:12], NDIV [9:0])
        r[0x1100 / 4] = (1 << 12) | 100; // A2W_PLLA_CTRL (~1920 MHz)
        r[0x1120 / 4] = (1 << 12) | 104; // A2W_PLLC_CTRL (~1996.8 MHz)
        r[0x1140 / 4] = (1 << 12) | 104; // A2W_PLLD_CTRL (~1996.8 MHz)
        r[0x1160 / 4] = (1 << 12) | 45; // A2W_PLLH_CTRL (~864 MHz)
        r[0x11e0 / 4] = (1 << 12) | 52; // A2W_PLLB_CTRL (~998.4 MHz)

        // Initialize A2W ANA1 registers (bit 14 = KI, etc.)
        r[0x1014 / 4] = 0x00140000;
        r[0x1034 / 4] = 0x00140000;
        r[0x1054 / 4] = 0x00140000;
        r[0x1074 / 4] = 0x00140000;
        r[0x10f4 / 4] = 0x00140000;

        // Initialize PLL channel dividers to 4 (enabled, non-zero divisor)
        const pll_div_offsets = [_]u32{
            0x1104, 0x1108, 0x110c, 0x1110, // PLLA_DSI0, CORE, PER, CCP2
            0x1124, 0x1128, 0x112c, 0x1130, // PLLC_CORE2, CORE1, PER, CORE0
            0x1144, 0x1148, 0x114c, 0x1150, // PLLD_DSI0, CORE, PER, DSI1
            0x1164, 0x1168, 0x116c, // PLLH_RCAL, AUX, PIX
            0x11e4, // PLLB_ARM
        };
        for (pll_div_offsets) |off| {
            r[off / 4] = 4;
        }

        // Initialize standard clock generator dividers (DIVI in bits [23:12])
        var off: u32 = 0x0000;
        while (off < 0x0100) : (off += 8) {
            r[off / 4] = (1 << 4) | 1; // CM_ENABLE | SRC=OSC
            r[(off + 4) / 4] = 4 << 12; // DIVI = 4
        }
        // VPU clock (0x0008): SRC=PLLC_CORE0 (5), DIVI=2
        r[0x0008 / 4] = (1 << 4) | 5;
        r[0x000c / 4] = 2 << 12;

        // EMMC clock (0x01c0): SRC=PLLC_PER (6), DIVI=2
        r[0x01c0 / 4] = (1 << 4) | 6;
        r[0x01c4 / 4] = 2 << 12;

        // The PLLs' peripheral channels, which a clock generator takes its source from: PLLD's
        // at 4 is the 499.2 MHz a Raspberry Pi runs its peripherals from.
        for ([_]u32{ a2w_plla_per, a2w_pllc_per, a2w_plld_per, a2w_pllh_aux }) |per_off| {
            r[per_off / 4] = 4;
        }

        return r;
    }

    /// The rate `A2W_PLLx_CTRL` at `ctrl` runs at, divided by its peripheral channel at `per`.
    fn pllPerHz(self: *const Cprman, ctrl: u32, per: u32) u64 {
        const ctl = self.regs[ctrl / 4];
        const ndiv: u64 = ctl & 0x3ff;
        const pdiv: u64 = @max((ctl >> 12) & 0x7, 1);
        const chan = self.regs[per / 4];
        if (chan & a2w_channel_off != 0) return 0;
        const div: u64 = chan & 0xff;
        if (div == 0 or ndiv == 0) return 0;
        return OSC_HZ * ndiv / pdiv / div;
    }

    /// What a clock generator with `SRC` of `src` counts at: the crystal, one of the PLLs'
    /// peripheral channels, or (ground, and the test sources, which the board does not bring
    /// out) nothing.
    fn sourceHz(self: *const Cprman, src: u4) u64 {
        return switch (src) {
            1 => OSC_HZ,
            4 => self.pllPerHz(a2w_plla_ctrl, a2w_plla_per),
            5 => self.pllPerHz(a2w_pllc_ctrl, a2w_pllc_per),
            6 => self.pllPerHz(a2w_plld_ctrl, a2w_plld_per),
            7 => self.pllPerHz(a2w_pllh_ctrl, a2w_pllh_aux),
            else => 0,
        };
    }

    /// The rate the PWM channels count at, in hertz: `CM_PWMCTL`'s source over `CM_PWMDIV`;
    /// nothing while the clock is gated, which holds the channels where they are. A divider of
    /// nothing passes the source straight through, as the hardware does.
    pub fn pwmClockHz(self: *const Cprman) u64 {
        const ctl = self.regs[CM_PWMCTL / 4];
        if (ctl & CM_ENAB == 0) return 0;
        const src = self.sourceHz(@truncate(ctl & CM_SRC_MASK));
        if (src == 0) return 0;
        const div = self.regs[CM_PWMDIV / 4] & 0xff_ffff;
        if (div == 0) return src;
        // (The divider is 12.12 fixed point, so the source is scaled by its whole part)
        return (src << CM_DIV_FRAC_BITS) / div;
    }

    pub fn read32(self: *const Cprman, offset: u32) u32 {
        if (offset >= SIZE) return 0;
        if (offset == CM_LOCK) return 0x0000FFFF;
        // Clear CM_BUSY on clock control reads so clk-bcm2835 never spins waiting for busy clear
        return self.regs[offset / 4] & ~CM_BUSY;
    }

    pub fn write32(self: *Cprman, offset: u32, val: u32) void {
        if (offset >= SIZE) return;
        // Strip password byte [31:24] (`0x5a000000`) and CM_BUSY bit
        self.regs[offset / 4] = (val & 0x00FFFFFF) & ~CM_BUSY;
        self.regs[CM_LOCK / 4] = 0x0000FFFF;
    }
};

test "the PWM clock's rate follows its source and divider" {
    var c: Cprman = .{};
    // At reset every clock generator is the crystal over 4
    try std.testing.expectEqual(@as(u64, 4_800_000), c.pwmClockHz());

    // The crystal straight through, which is how a 1 MHz servo clock is set up (19.2 / 19.2)
    c.write32(Cprman.CM_PWMDIV, 1 << 12);
    try std.testing.expectEqual(Cprman.OSC_HZ, c.pwmClockHz());
    c.write32(Cprman.CM_PWMDIV, 192 << 12);
    try std.testing.expectEqual(@as(u64, 100_000), c.pwmClockHz());

    // The fractional part counts too: 19.2 MHz over 19.2 is the 1 MHz pigpio asks for
    c.write32(Cprman.CM_PWMDIV, (19 << 12) | 819); // 0.2 x 4096
    try std.testing.expectApproxEqRel(@as(f64, 1_000_000), @as(f64, @floatFromInt(c.pwmClockHz())), 0.001);

    // PLLD's peripheral channel: 19.2 MHz x 104 over 4, which is a Pi's 499.2 MHz
    c.write32(Cprman.CM_PWMCTL, Cprman.CM_ENAB | 6);
    c.write32(Cprman.CM_PWMDIV, 1 << 12);
    try std.testing.expectEqual(@as(u64, 499_200_000), c.pwmClockHz());

    // Gated, and grounded: it stops
    c.write32(Cprman.CM_PWMCTL, 6);
    try std.testing.expectEqual(@as(u64, 0), c.pwmClockHz());
    c.write32(Cprman.CM_PWMCTL, Cprman.CM_ENAB | 0);
    try std.testing.expectEqual(@as(u64, 0), c.pwmClockHz());
}
