const std = @import("std");

/// BCM2835 Power Manager & Watchdog (`brcm,bcm2835-pm`, `brcm,bcm2835-pm-wdt`) at `0x20100000` (size `0x200`).
pub const PowerManager = struct {
    pub const BASE_ADDR: u32 = 0x20100000;
    pub const SIZE: u32 = 0x200;

    pub const PM_RSTC: u32 = 0x1c;
    pub const PM_RSTS: u32 = 0x20;
    pub const PM_WDOG: u32 = 0x24;
    pub const PM_IMAGE: u32 = 0x108;
    pub const PM_GRAFX: u32 = 0x10c;
    pub const PM_PROC: u32 = 0x110;

    pub const PM_RSTC_WRCFG_MASK: u32 = 0x0000_0030;
    pub const PM_RSTC_WRCFG_FULL_RESET: u32 = 0x0000_0020;
    pub const PM_RSTC_RESET: u32 = 0x0000_0102;
    pub const PM_RSTS_HADWRH_SET: u32 = 1 << 5;
    pub const PM_RSTS_RASPBERRYPI_HALT: u32 = 0x0000_0555; // Partition 63 (poweroff)
    pub const PM_WDOG_TIME_SET: u32 = 0x000f_ffff;
    pub const WDOG_HZ: u64 = 65536; // 2^16 ticks per second

    pub const PM_POWUP: u32 = 1 << 0;
    pub const PM_POWOK: u32 = 1 << 1;
    pub const PM_ISPOW: u32 = 1 << 2;
    pub const PM_MEMREP: u32 = 1 << 3;
    pub const PM_MRDONE: u32 = 1 << 4;
    pub const PM_ISFUNC: u32 = 1 << 5;
    pub const PM_V3DRSTN: u32 = 1 << 6;
    pub const PM_PERIRSTN: u32 = 1 << 7;
    /// Set in every domain register a Raspberry Pi 400 was read with, and in none of the values
    /// this used to start them at.
    pub const PM_ENAB: u32 = 1 << 12;

    /// What a Raspberry Pi 400's firmware leaves the three domain registers holding, read off a
    /// board over Ethernet before anything else had touched them.
    ///
    /// `PM_GRAFX` is `PM_ENAB` and nothing else: no `POWUP`, no `POWOK`, no `ISPOW`, no `MEMREP`,
    /// no `MRDONE`, no `ISFUNC`, and `V3DRSTN` clear. The 3D core comes up powered down and held
    /// in reset, and it is the driver's job to bring it out. `PM_PROC` beside it reads every bit
    /// it has, the VideoCore being the thing that is running, so this is not a register that
    /// reads low for want of being implemented.
    ///
    /// This file used to start all three at `0xf7` -- powered, repaired and out of reset, with
    /// `PM_ENAB` clear. That is not the board's value and not the board's meaning: it said the
    /// GPU was on before anybody asked for it, so a driver that never powers V3D up worked here
    /// and would hang on a board. Which is the whole reason the oracle exists.
    pub const PM_IMAGE_RESET: u32 = 0x0000_13c0;
    pub const PM_GRAFX_RESET: u32 = 0x0000_1000;
    pub const PM_PROC_RESET: u32 = 0x0000_1fff;

    regs: [SIZE / 4]u32 = initRegs(),
    wdog_rem_fp: u64 = 0,
    reboot_requested: bool = false,

    fn initRegs() [SIZE / 4]u32 {
        var r: [SIZE / 4]u32 = @splat(0);
        r[PM_RSTC / 4] = PM_RSTC_RESET;
        r[PM_IMAGE / 4] = PM_IMAGE_RESET;
        r[PM_GRAFX / 4] = PM_GRAFX_RESET;
        r[PM_PROC / 4] = PM_PROC_RESET;
        return r;
    }

    pub inline fn isWatchdogArmed(self: *const PowerManager) bool {
        return (self.regs[PM_RSTC / 4] & PM_RSTC_WRCFG_MASK) == PM_RSTC_WRCFG_FULL_RESET;
    }

    pub inline fn watchdogTicksRemaining(self: *const PowerManager) u32 {
        return self.regs[PM_WDOG / 4] & PM_WDOG_TIME_SET;
    }

    pub inline fn isPowerOffHalt(self: *const PowerManager) bool {
        return (self.regs[PM_RSTS / 4] & PM_RSTS_RASPBERRYPI_HALT) == PM_RSTS_RASPBERRYPI_HALT;
    }

    /// Advances the 65,536 Hz (`PM_WDOG`) countdown timer by `delta_us` microseconds when armed.
    /// Triggers `reboot_requested` and sets `PM_RSTS_HADWRH_SET` when the counter reaches 0.
    pub fn advance(self: *PowerManager, delta_us: u64) void {
        if (delta_us == 0 or !self.isWatchdogArmed() or self.reboot_requested) return;

        self.wdog_rem_fp +%= delta_us * WDOG_HZ;
        const ticks = self.wdog_rem_fp / 1_000_000;
        self.wdog_rem_fp %= 1_000_000;
        if (ticks == 0) return;

        const cur = self.watchdogTicksRemaining();
        if (ticks >= cur) {
            self.regs[PM_WDOG / 4] = 0;
            self.regs[PM_RSTC / 4] &= ~PM_RSTC_WRCFG_MASK;
            self.regs[PM_RSTS / 4] |= PM_RSTS_HADWRH_SET;
            self.reboot_requested = true;
        } else {
            self.regs[PM_WDOG / 4] = cur - @as(u32, @intCast(ticks));
        }
    }

    /// Returns the number of microseconds until the armed watchdog timer expires (capped at `max_us`).
    pub fn usUntilWatchdogExpire(self: *const PowerManager, max_us: u64) u64 {
        if (!self.isWatchdogArmed() or self.reboot_requested) return max_us;
        const cur: u64 = self.watchdogTicksRemaining();
        if (cur == 0) return 1;
        const fp_needed = (cur *| 1_000_000) -| self.wdog_rem_fp;
        const us_needed = @max((fp_needed + (WDOG_HZ - 1)) / WDOG_HZ, 1);
        return @min(us_needed, max_us);
    }

    pub fn read32(self: *const PowerManager, offset: u32) u32 {
        if (offset >= SIZE) return 0;
        return self.regs[offset / 4];
    }

    pub fn write32(self: *PowerManager, offset: u32, val: u32) void {
        if (offset >= SIZE) return;
        var v = val & 0x00FFFFFF; // strip 0x5a000000 password
        switch (offset) {
            PM_RSTC => {
                self.wdog_rem_fp = 0;
                if ((v & PM_RSTC_WRCFG_MASK) == PM_RSTC_WRCFG_FULL_RESET and self.watchdogTicksRemaining() == 0) {
                    self.regs[PM_RSTS / 4] |= PM_RSTS_HADWRH_SET;
                    self.reboot_requested = true;
                }
            },
            PM_WDOG => {
                v &= PM_WDOG_TIME_SET;
                self.wdog_rem_fp = 0;
            },
            PM_IMAGE, PM_GRAFX, PM_PROC => {
                if ((v & PM_POWUP) != 0) {
                    v |= PM_POWOK | PM_ISPOW;
                } else {
                    v &= ~(PM_POWOK | PM_ISPOW);
                }
                // Only once the repair has been asked for. This used to set `MRDONE` on every
                // write whatever was in it, which a board does not: a Pi 400 reads `MRDONE`
                // clear in all three domain registers.
                if ((v & PM_MEMREP) != 0) {
                    v |= PM_MRDONE;
                }
            },
            else => {},
        }
        self.regs[offset / 4] = v;
    }
};

/// BCM2835 AXI Async Bridge (`asb`) at `0x2000a000` (size `0x24`).
/// Used by `drivers/pmdomain/bcm/bcm2835-power.c` when powering up/down V3D, ISP, H264.
pub const AsbBridge = struct {
    pub const BASE_ADDR: u32 = 0x2000a000;
    /// A BCM2711 has a second bridge of the same shape, beside the V3D at `0x7ec11000`, which its
    /// device tree names `rpivid_asb`. V3D's own two bridge registers are taken from this one
    /// rather than the first, and the power driver refuses to probe at all unless both answer
    /// with the bridge identifier -- so a Pi 4 with only the first one gets no V3D.
    pub const RPIVID_BASE_ADDR: u32 = 0x20c11000;
    pub const SIZE: u32 = 0x24;

    pub const ASB_BRDG_VERSION: u32 = 0x00;
    pub const ASB_CPR_CTRL: u32 = 0x04;
    pub const ASB_V3D_S_CTRL: u32 = 0x08;
    pub const ASB_V3D_M_CTRL: u32 = 0x0c;
    pub const ASB_ISP_S_CTRL: u32 = 0x10;
    pub const ASB_ISP_M_CTRL: u32 = 0x14;
    pub const ASB_H264_S_CTRL: u32 = 0x18;
    pub const ASB_H264_M_CTRL: u32 = 0x1c;
    pub const ASB_AXI_BRDG_ID: u32 = 0x20;
    pub const BRDG_ID_VAL: u32 = 0x62726467; // "brdg"
    pub const ASB_REQ_STOP: u32 = 1 << 0;
    pub const ASB_ACK: u32 = 1 << 1;
    pub const ASB_EMPTY: u32 = 1 << 2;
    pub const ASB_FULL: u32 = 1 << 3;

    /// What each bridge holds at reset, read off a Raspberry Pi 400 over Ethernet.
    ///
    /// These used to be zero, which says a bridge that is running, has not been asked to stop and
    /// has something in it. A board says the opposite and says it differently for each bridge, in
    /// a pattern nobody would have guessed: on the second bridge only the V3D pair is stopped and
    /// everything else is idle and running, while on the first the V3D and ISP pairs are stopped
    /// without acknowledging it and the rest have acknowledged. The first bridge's V3D registers
    /// are not wired to anything on a BCM2711 -- the power driver takes V3D's from the second --
    /// which is why one pair answers a stop and the other does not.
    ///
    /// A BCM2835's single bridge has never been read; it is given the first bridge's values here
    /// because that is the one it is.
    const main_reset = [_]u32{ 0x0000_0000, 0x0000_0007, 0x0000_0005, 0x0000_0005, 0x0000_0005, 0x0000_0005, 0x0000_0007, 0x0000_0007, BRDG_ID_VAL };
    const rpivid_reset = [_]u32{ 0x0000_0000, 0x0000_0004, 0x0000_0007, 0x0000_0007, 0x0000_0004, 0x0000_0004, 0x0000_0004, 0x0000_0004, BRDG_ID_VAL };

    regs: [SIZE / 4]u32 = main_reset,

    /// The bridge in the main peripheral range, which every one of these chips has.
    pub fn main() AsbBridge {
        return .{ .regs = main_reset };
    }

    /// The BCM2711's second bridge, beside the V3D, which its device tree calls `rpivid_asb` and
    /// from which the power driver takes V3D's two control registers.
    pub fn rpivid() AsbBridge {
        return .{ .regs = rpivid_reset };
    }

    pub fn read32(self: *const AsbBridge, offset: u32) u32 {
        if (offset >= SIZE) return 0;
        if (offset == ASB_AXI_BRDG_ID) return BRDG_ID_VAL;
        return self.regs[offset / 4];
    }

    pub fn write32(self: *AsbBridge, offset: u32, val: u32) void {
        if (offset >= SIZE or offset == ASB_AXI_BRDG_ID) return;
        var v = val & 0x00FFFFFF;
        if ((v & ASB_REQ_STOP) != 0) {
            v |= ASB_ACK;
        } else {
            v &= ~ASB_ACK;
        }
        self.regs[offset / 4] = v;
    }
};

/// Hardware RNG at `0x20104000`. Two unrelated blocks have lived there, and they answer different
/// registers: a BCM2835's own (`brcm,bcm2835-rng`), three registers in `0x10` bytes, and the
/// BCM2711's RNG200 (`brcm,bcm2711-rng200`), whose device tree asks for `0x28`. `rng200` says
/// which of them this is.
pub const Rng = struct {
    pub const BASE_ADDR: u32 = 0x20104000;
    /// Enough for either, the RNG200's FIFO count at `0x24` included.
    pub const SIZE: u32 = 0x28;

    /// How many words the FIFO is reported to hold. The driver takes up to this many at a time.
    const FIFO_WORDS: u32 = 4;
    /// RNG200 control: the bits that turn the generator on. The driver sets them all.
    const CTRL_RBGEN_MASK: u32 = 0x1fff;
    /// RNG200 interrupt status: that the generator has finished starting up.
    const INT_STARTUP_TRANSITIONS_MET: u32 = 0x00020000;

    rng200: bool = false,
    ctrl: u32 = 0,
    state: u32 = 0x9e3779b9,
    /// RNG200: how many random bits the generator has made since it was turned on, which is what
    /// the driver waits on before it trusts the FIFO -- a real generator is still warming up. It
    /// waits for more than sixteen of them in a loop with no timeout at all, so a count that
    /// stays at zero hangs whichever core got there, for as long as the board runs.
    bits: u32 = 0,
    int_status: u32 = 0,
    bit_threshold: u32 = 0,
    fifo_threshold: u32 = 0,

    /// Whether the generator is running, which is all that the FIFO's having anything in it
    /// depends on here.
    fn enabled(self: *const Rng) bool {
        return self.ctrl & CTRL_RBGEN_MASK != 0;
    }

    fn next(self: *Rng) u32 {
        var x = self.state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.state = x;
        return x;
    }

    pub fn read32(self: *Rng, offset: u32) u32 {
        if (self.rng200) return switch (offset) {
            0x00 => self.ctrl,
            0x0c => self.bits,
            0x10 => self.bit_threshold,
            0x18 => self.int_status,
            0x20 => blk: {
                // A word taken is a word made again behind it.
                self.bits +%= 32;
                break :blk self.next();
            },
            0x24 => if (self.enabled()) (self.fifo_threshold << 8) | FIFO_WORDS else 0,
            else => 0,
        };
        return switch (offset) {
            0x00 => self.ctrl,
            0x04 => (FIFO_WORDS << 24) | 0x40000, // words available, warmup count reached
            0x08 => self.next(),
            else => 0,
        };
    }

    pub fn write32(self: *Rng, offset: u32, val: u32) void {
        if (!self.rng200) {
            if (offset == 0x00) self.ctrl = val;
            return;
        }
        switch (offset) {
            0x00 => {
                const was_on = self.enabled();
                self.ctrl = val;
                // Nothing here takes any time to warm up, so by the time the generator is on it
                // has already made what the driver is about to wait for.
                if (!was_on and self.enabled()) {
                    self.bits = FIFO_WORDS * 32;
                    self.int_status |= INT_STARTUP_TRANSITIONS_MET;
                }
            },
            // Either reset puts the generator back to having made nothing, as the driver's own
            // recovery expects; it turns it on again afterwards.
            0x04, 0x08 => if (val & 1 != 0) {
                self.bits = 0;
                self.int_status = 0;
                self.ctrl = 0;
            },
            0x10 => self.bit_threshold = val,
            // Writing the status clears whatever was written, which is how the driver acts on it.
            0x18 => self.int_status &= ~val,
            0x24 => self.fifo_threshold = (val >> 8) & 0xff,
            else => {},
        }
    }
};

/// BCM2711 AVS monitor (`brcm,bcm2711-avs-monitor`) at `0xfd5d2000`, on the SCB bus with GENET and
/// the PCI Express controller rather than among the peripherals. It watches the chip's voltage and
/// frequency as well, none of which is modelled; the temperature it reports is `Thermal`'s, so a
/// board has one temperature however it is asked for it.
pub const AvsMonitor = struct {
    pub const BASE_ADDR: u32 = 0xfd5d_2000;
    /// As the Pi 4's own device tree asks for it.
    pub const SIZE: u32 = 0xf00;
    /// `AVS_RO_TEMP_STATUS`: the only register of it Linux reads.
    pub const RO_TEMP_STATUS: u32 = 0x200;
};

/// BCM2835 Thermal Sensor (`brcm,bcm2835-thermal`) at `0x20212000` (size `0x08`).
pub const Thermal = struct {
    pub const BASE_ADDR: u32 = 0x20212000;
    pub const SIZE: u32 = 0x08;

    /// The thermal zone's coefficients from `bcm2711.dtsi`, for `avsRoTempStatus`.
    const AVS_SLOPE_MC: i32 = -487;
    const AVS_OFFSET_MC: i32 = 410_040;
    /// Both of the bits that say the reading is good. Linux takes either, and a real one sets both.
    const AVS_VALID: u32 = (1 << 16) | (1 << 10);

    /// How far down from its own offset a chip's code is counted, in millidegrees. Every chip
    /// here shares the slope.
    const SLOPE_MC: i32 = 538;

    ctl: u32 = 0,
    temperature_mc: i32 = 42_000,
    /// The offset its own thermal zone reads the code against, which is not the same on every
    /// chip: a BCM2835's device tree gives `<(-538) 407000>` and a BCM2837's `<(-538) 412000>`.
    /// A code worked out against the wrong one is read back five degrees out.
    offset_mc: i32 = 407_000,

    /// How a BCM2711 is asked for the same temperature: the AVS monitor's `AVS_RO_TEMP_STATUS`,
    /// a ten-bit code with two bits above it that say the reading can be believed. Linux answers
    /// every read with an error while neither is set, and the thermal zone gives up and disables
    /// itself -- so a register read as nothing costs a Pi 4 its temperature altogether.
    ///
    /// The code runs the other way from the BCM2835's. `bcm2711.dtsi` gives the zone the
    /// coefficients `<(-487) 410040>` and Linux works the temperature out as `slope * code +
    /// offset`, so the code is how far below that offset the chip is, in 487ths of a degree.
    pub fn avsRoTempStatus(self: *const Thermal) u32 {
        const code = std.math.clamp(@divTrunc(AVS_OFFSET_MC - self.temperature_mc, -AVS_SLOPE_MC), 0, 1023);
        return AVS_VALID | @as(u32, @intCast(code));
    }

    pub fn read32(self: *const Thermal, offset: u32) u32 {
        return switch (offset) {
            0x00 => self.ctl,
            0x04 => blk: {
                // Linux bcm2835_thermal formula: T(m°C) = offset - 538 * raw_adc
                const adc: u32 = @intCast(std.math.clamp(@divTrunc(self.offset_mc - self.temperature_mc, SLOPE_MC), 0, 1023));
                break :blk (1 << 10) | adc; // TS_TSENSSTAT_VALID | raw ADC
            },
            else => 0,
        };
    }

    pub fn write32(self: *Thermal, offset: u32, val: u32) void {
        if (offset == 0x00) self.ctl = val;
    }
};

test "BCM2835 PowerManager PM_WDOG 65536 Hz countdown, petting, disarming, and expiry" {
    var pm: PowerManager = .{};
    try std.testing.expect(!pm.isWatchdogArmed());
    try std.testing.expect(!pm.reboot_requested);

    // 1. Arm watchdog for 1 second (65536 ticks) with PM_PASSWORD (0x5a000000)
    pm.write32(PowerManager.PM_WDOG, 0x5a00_0000 | 65536);
    pm.write32(PowerManager.PM_RSTC, 0x5a00_0000 | PowerManager.PM_RSTC_WRCFG_FULL_RESET);
    try std.testing.expect(pm.isWatchdogArmed());
    try std.testing.expect(!pm.reboot_requested);
    try std.testing.expectEqual(@as(u32, 65536), pm.read32(PowerManager.PM_WDOG));
    try std.testing.expectEqual(@as(u64, 1_000_000), pm.usUntilWatchdogExpire(5_000_000));

    // 2. Advance 500 ms (500,000 us) -> 32768 ticks remaining, not expired yet
    pm.advance(500_000);
    try std.testing.expectEqual(@as(u32, 32768), pm.read32(PowerManager.PM_WDOG));
    try std.testing.expect(!pm.reboot_requested);

    // 3. Pet watchdog back to 65536 ticks and advance 500 ms -> 32768 ticks left
    pm.write32(PowerManager.PM_WDOG, 0x5a00_0000 | 65536);
    pm.advance(500_000);
    try std.testing.expectEqual(@as(u32, 32768), pm.read32(PowerManager.PM_WDOG));
    try std.testing.expect(!pm.reboot_requested);

    // 4. Disarm watchdog (PM_RSTC_RESET) and advance 1 second -> does not decrement or expire
    pm.write32(PowerManager.PM_RSTC, 0x5a00_0000 | PowerManager.PM_RSTC_RESET);
    try std.testing.expect(!pm.isWatchdogArmed());
    pm.advance(1_000_000);
    try std.testing.expectEqual(@as(u32, 32768), pm.read32(PowerManager.PM_WDOG));
    try std.testing.expect(!pm.reboot_requested);

    // 5. Re-arm and advance 500 ms -> countdown reaches 0, sets reboot_requested and PM_RSTS_HADWRH_SET
    pm.write32(PowerManager.PM_RSTC, 0x5a00_0000 | PowerManager.PM_RSTC_WRCFG_FULL_RESET);
    pm.advance(500_000);
    try std.testing.expectEqual(@as(u32, 0), pm.read32(PowerManager.PM_WDOG));
    try std.testing.expect(pm.reboot_requested);
    try std.testing.expect((pm.read32(PowerManager.PM_RSTS) & PowerManager.PM_RSTS_HADWRH_SET) != 0);
}

test "a Pi 4's RNG200 says it has warmed up and has words to give" {
    var rng: Rng = .{ .rng200 = true };

    // Nothing to give before the generator is turned on.
    try std.testing.expectEqual(@as(u32, 0), rng.read32(0x24) & 0xff);

    // What `bcm2711_rng200_init` writes: the bit-count threshold, the FIFO's, then the control
    // register that turns the generator on.
    rng.write32(0x10, 0x40000);
    rng.write32(0x24, 2 << 8);
    rng.write32(0x00, (0x3 << 13) | 0x1fff);

    // The driver then waits for the generator to have made more than sixteen bits, in a loop with
    // no timeout at all: a count left at zero spins a core for as long as the board runs, and the
    // boot gets no further. It is also the register a BCM2835's RNG does not have, so this is
    // only answered where the board's own is an RNG200.
    try std.testing.expect(rng.read32(0x0c) > 16);

    // And for a word to be there, which it reads from the FIFO.
    try std.testing.expect(rng.read32(0x24) & 0xff > 0);
    try std.testing.expectEqual(@as(u32, 2), (rng.read32(0x24) >> 8) & 0xff);
    const word = rng.read32(0x20);
    try std.testing.expect(word != 0);
    try std.testing.expect(rng.read32(0x20) != word);

    // Nothing says the generator has failed, which would have the driver reset it instead.
    try std.testing.expectEqual(@as(u32, 0), rng.read32(0x18) & 0x8000_0020);

    // A reset puts it back to having made nothing, as the driver's own recovery expects.
    rng.write32(0x04, 1);
    try std.testing.expectEqual(@as(u32, 0), rng.read32(0x0c));
    try std.testing.expectEqual(@as(u32, 0), rng.read32(0x24) & 0xff);

    // A board whose RNG is the BCM2835's own still answers that one's registers, where the status
    // is at 0x04 -- which is the RNG200's reset, and would read as nothing at all.
    var old: Rng = .{};
    try std.testing.expectEqual(@as(u32, (4 << 24) | 0x40000), old.read32(0x04));
    try std.testing.expect(old.read32(0x08) != 0);
}

test "a halt and a reboot are told apart by the partition the guest asks to come back in" {
    const PM = PowerManager;
    const pw: u32 = 0x5a00_0000;
    var pm: PowerManager = .{};

    // Linux reboots by arming the watchdog with the partition left at 0, which is where the
    // firmware is: the board comes back up
    pm.write32(PM.PM_RSTS, pw | (pm.read32(PM.PM_RSTS) & ~PM.PM_RSTS_RASPBERRYPI_HALT));
    pm.write32(PM.PM_WDOG, pw | 10);
    pm.write32(PM.PM_RSTC, pw | (pm.read32(PM.PM_RSTC) & ~PM.PM_RSTC_WRCFG_MASK) | PM.PM_RSTC_WRCFG_FULL_RESET);
    try std.testing.expect(!pm.isPowerOffHalt());
    pm.advance(1_000_000);
    try std.testing.expect(pm.reboot_requested);
    try std.testing.expect(!pm.isPowerOffHalt());

    // `poweroff` goes the same way but asks for partition 63, which does not exist: the board
    // stops instead, and stays stopped
    var off: PowerManager = .{};
    off.write32(PM.PM_RSTS, pw | (off.read32(PM.PM_RSTS) & ~PM.PM_RSTS_RASPBERRYPI_HALT) | PM.PM_RSTS_RASPBERRYPI_HALT);
    off.write32(PM.PM_WDOG, pw | 10);
    off.write32(PM.PM_RSTC, pw | (off.read32(PM.PM_RSTC) & ~PM.PM_RSTC_WRCFG_MASK) | PM.PM_RSTC_WRCFG_FULL_RESET);
    off.advance(1_000_000);
    try std.testing.expect(off.reboot_requested);
    try std.testing.expect(off.isPowerOffHalt());
}
