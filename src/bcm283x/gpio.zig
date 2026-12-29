const std = @import("std");
const SignalTrace = @import("../ui/signal_trace.zig").SignalTrace;

/// BCM2835 54-pin GPIO controller (`brcm,bcm2835-gpio`) at `0x20200000` (size `0xb4`).
pub const Gpio = struct {
    pub const BASE_ADDR: u32 = 0x20200000;
    pub const SIZE: u32 = 0xb4;

    pub const Function = enum(u3) {
        input = 0b000,
        output = 0b001,
        alt5 = 0b010,
        alt4 = 0b011,
        alt0 = 0b100,
        alt1 = 0b101,
        alt2 = 0b110,
        alt3 = 0b111,

        pub fn alt(f: Function) ?u4 {
            return switch (f) {
                .input, .output => null,
                .alt0 => 0,
                .alt1 => 1,
                .alt2 => 2,
                .alt3 => 3,
                .alt4 => 4,
                .alt5 => 5,
            };
        }
    };

    pub const Mode = enum {
        input,
        input_pull_up,
        input_pull_down,
        output_low,
        output_high,

        pub fn label(m: Mode) []const u8 {
            return switch (m) {
                .input => "Input",
                .input_pull_up => "Input, pulled up",
                .input_pull_down => "Input, pulled down",
                .output_low => "Output, low",
                .output_high => "Output, high",
            };
        }
    };

    /// Default pull-ups at reset: pins 0..8, 34..36, 46..53
    pub const DEFAULT_PULL_UP_MASK: u64 = 0x1ff | (0x7 << 34) | (0xff << 46);
    /// Default no-pull pins at reset: 28..29, 44..45
    pub const DEFAULT_NO_PULL_MASK: u64 = (0x3 << 28) | (0x3 << 44);
    /// Default pull-down pins at reset: all remaining pins 0..53
    pub const DEFAULT_PULL_DOWN_MASK: u64 = ((@as(u64, 1) << 54) - 1) & ~(DEFAULT_PULL_UP_MASK | DEFAULT_NO_PULL_MASK);

    /// Function select registers GPFSEL0..5
    gpfsel: [6]u32 = @splat(0),
    /// The pins `gpfsel` makes outputs, and those it leaves inputs, kept as it is written: a
    /// guest bit-banging a pin writes GPSET and GPCLR millions of times, and each needs them.
    out_mask: u64 = 0,
    in_mask: u64 = (@as(u64, 1) << 54) - 1,
    /// What each header pin's function makes it, and the header's UART TX lines (which idle
    /// high), kept the same way: both follow `gpfsel` alone.
    header_roles: [28]SignalTrace.Role = @splat(.{}),
    idle_high: u64 = 0,
    /// Output levels driven by GPSET / GPCLR
    out_level: u64 = 0,
    /// Pull-up and pull-down masks (initialized to BCM2835 power-on defaults)
    pull_up_mask: u64 = DEFAULT_PULL_UP_MASK,
    pull_down_mask: u64 = DEFAULT_PULL_DOWN_MASK,
    /// External hardware pin levels (GPIO 46 = HDMI_HPD_N = 0 = active/connected)
    ext_level: u64 = (1 << 2) | (1 << 3),
    /// Mask of pins driven by external hardware (GPIO 46 and BCM2837 GPIO 28 HDMI HPD)
    ext_mask: u64 = (1 << 46) | (1 << 28),
    /// Pins driven by devices on the header (as a display's BUSY pin), at `dev_level`: over
    /// anything else outside.
    dev_mask: u64 = 0,
    dev_level: u64 = 0,
    /// Pins the chip drives through an alt function rather than as plain outputs (a PWM
    /// channel's), at `alt_level`. Like an output, this is the chip's own end of the pin, so it
    /// is what the pin is at whatever is pulling it.
    alt_mask: u64 = 0,
    alt_level: u64 = 0,

    /// The edges detected and latched (GPEDS, less its level detects, which are not latched:
    /// `eventStatus`)
    gpeds: u64 = 0,
    gpren: u64 = 0,
    gpfen: u64 = 0,
    gphen: u64 = 0,
    gplen: u64 = 0,
    gparen: u64 = 0,
    gpafen: u64 = 0,
    gppud: u32 = 0,
    gppudclk: [2]u32 = [_]u32{ 0, 0 },
    act_pulse_latch: bool = false,
    ui_dirty_latch: bool = false,
    /// Where what the header's pins do is recorded (the window's), and the system timer's time
    /// (in microseconds) to record it at.
    trace: ?*SignalTrace = null,
    clock_us: ?*const u64 = null,

    pub const HEADER_PIN_MASK: u64 = 0x0fff_ffff;

    /// Recomputes what `gpfsel` makes of each pin: `out_mask`, `in_mask`, and the header's
    /// roles. Called wherever `gpfsel` is written, and nowhere else.
    fn refreshMasks(self: *Gpio) void {
        var out: u64 = 0;
        var in: u64 = 0;
        var idle: u64 = 0;
        for (0..54) |p| {
            const bit = @as(u64, 1) << @intCast(p);
            switch (self.getPinFunction(@intCast(p))) {
                .output => out |= bit,
                .input => in |= bit,
                else => {},
            }
            if (p < 28) {
                const role = self.roleOf(@intCast(p));
                self.header_roles[p] = role;
                // (A UART's TX idles high, which is where it sits unless its line is followed)
                if (role.bus == .uart and role.line == 0) idle |= bit;
            }
        }
        self.out_mask = out;
        self.in_mask = in;
        self.idle_high = idle;
    }

    /// The header's pins changed (or may have): the window shows them again, and they are
    /// recorded.
    fn changed(self: *Gpio) void {
        self.ui_dirty_latch = true;
        self.record();
    }

    /// What header pin `pin`'s function makes it: a bus's line (UART0's TX on GPIO14, I2C1's
    /// SDA on GPIO2...), or nothing.
    pub fn roleOf(self: *const Gpio, pin: u6) SignalTrace.Role {
        return switch (self.getPinFunction(pin)) {
            .alt0 => switch (pin) {
                0, 1 => .{ .bus = .i2c, .instance = 0, .line = @intCast(pin) },
                2, 3 => .{ .bus = .i2c, .instance = 1, .line = @intCast(pin - 2) },
                7, 8 => .{ .bus = .spi, .instance = 0, .line = 1 },
                12 => .{ .bus = .pwm, .instance = 0 },
                13 => .{ .bus = .pwm, .instance = 1 },
                9 => .{ .bus = .spi, .instance = 0, .line = 0 },
                10 => .{ .bus = .spi, .instance = 0, .line = 3 },
                11 => .{ .bus = .spi, .instance = 0, .line = 2 },
                14, 15 => .{ .bus = .uart, .instance = 0, .line = @intCast(pin - 14) },
                else => .{},
            },
            .alt4 => switch (pin) {
                16, 17, 18 => .{ .bus = .spi, .instance = 1, .line = 1 },
                19 => .{ .bus = .spi, .instance = 1, .line = 0 },
                20 => .{ .bus = .spi, .instance = 1, .line = 3 },
                21 => .{ .bus = .spi, .instance = 1, .line = 2 },
                else => .{},
            },
            .alt5 => switch (pin) {
                14, 15 => .{ .bus = .uart, .instance = 1, .line = @intCast(pin - 14) },
                18 => .{ .bus = .pwm, .instance = 0 },
                19 => .{ .bus = .pwm, .instance = 1 },
                else => .{},
            },
            else => .{},
        };
    }

    /// The header's pins with function `f`.
    pub fn pinsWith(self: *const Gpio, f: Function) u64 {
        var m: u64 = 0;
        for (0..28) |p| {
            if (self.getPinFunction(@intCast(p)) == f) m |= @as(u64, 1) << @intCast(p);
        }
        return m;
    }

    /// Records the header's pins as they are now in `trace`: their levels, which the chip
    /// drives (outputs, and its buses' lines), which are inputs (to drive), and what each is.
    pub fn record(self: *Gpio) void {
        const t = self.trace orelse return;
        const inputs = self.in_mask & HEADER_PIN_MASK;
        const outputs = HEADER_PIN_MASK & ~inputs;
        const idle_high = self.idle_high & HEADER_PIN_MASK;
        t.roles[0..28].* = self.header_roles;
        // (Inputs as at reset: neither watched for edges nor pulled otherwise)
        const watched = self.gpren | self.gpfen | self.gphen | self.gplen | self.gparen | self.gpafen;
        const pulled = (self.pull_up_mask ^ DEFAULT_PULL_UP_MASK) | (self.pull_down_mask ^ DEFAULT_PULL_DOWN_MASK);
        t.quiet_inputs = inputs & ~(watched | pulled);
        t.record(.{
            .at_us = if (self.clock_us) |c| c.* else 0,
            .levels = (self.effectiveLevels() | (idle_high & ~self.alt_mask)) & HEADER_PIN_MASK,
            .defined = outputs | ((self.pull_up_mask | self.pull_down_mask | self.ext_mask | self.dev_mask | self.alt_mask) & HEADER_PIN_MASK),
            .outputs = outputs,
            .inputs = inputs,
        });
    }

    /// Drives the header's input pins in `mask` to `levels` (from the window's timeline), and
    /// lets the others go.
    pub fn driveHeader(self: *Gpio, mask: u64, levels: u64) void {
        const m = mask & HEADER_PIN_MASK;
        const new_mask = (self.ext_mask & ~HEADER_PIN_MASK) | m;
        const new_level = (self.ext_level & ~HEADER_PIN_MASK) | (levels & m);
        if (new_mask == self.ext_mask and new_level & m == self.ext_level & m) return;
        const prev = self.effectiveLevels();
        self.ext_mask = new_mask;
        self.ext_level = (self.ext_level & ~m) | (levels & m);
        self.updateEdgeEvents(prev, self.effectiveLevels());
        self.changed();
    }

    pub fn takeUiDirty(self: *Gpio) bool {
        const d = self.ui_dirty_latch;
        self.ui_dirty_latch = false;
        return d;
    }

    /// Clears external user switch overrides on the 28 header GPIO pins (0..27),
    /// returning input pins to their configured pull-up / pull-down levels.
    pub fn clearHeaderExternalPins(self: *Gpio) void {
        const prev = self.effectiveLevels();
        self.ext_mask &= ~HEADER_PIN_MASK;
        self.updateEdgeEvents(prev, self.effectiveLevels());
        self.changed();
    }

    /// Resets volatile SoC GPIO register state (GPFSEL, GPSET/GPCLR, GPPUD/GPPUDCLK, event enables)
    /// to BCM283x power-on hardware defaults while preserving external hardware connections.
    pub fn resetSocState(self: *Gpio) void {
        self.gpfsel = @splat(0);
        self.alt_mask = 0;
        self.alt_level = 0;
        self.refreshMasks();
        self.out_level = 0;
        self.pull_up_mask = DEFAULT_PULL_UP_MASK;
        self.pull_down_mask = DEFAULT_PULL_DOWN_MASK;
        self.gpeds = 0;
        self.gpren = 0;
        self.gpfen = 0;
        self.gphen = 0;
        self.gplen = 0;
        self.gparen = 0;
        self.gpafen = 0;
        self.gppud = 0;
        self.gppudclk = [_]u32{ 0, 0 };
        self.act_pulse_latch = false;
        self.changed();
    }

    pub fn effectiveLevels(self: *const Gpio) u64 {
        const out_mask = self.out_mask;
        const alt = self.alt_mask & ~out_mask;
        const outside = self.ext_mask | self.dev_mask;
        const input_levels = (self.pull_up_mask & ~outside) | (self.ext_level & self.ext_mask & ~self.dev_mask) | (self.dev_level & self.dev_mask);
        return (self.out_level & out_mask) | (self.alt_level & alt) | (input_levels & ~out_mask & ~alt);
    }

    pub fn getPinFunction(self: *const Gpio, pin: u6) Function {
        if (pin >= 54) return .input;
        const reg_idx = pin / 10;
        const shift: u5 = @intCast((pin % 10) * 3);
        return @fromBackingInt(@intCast(@as(u3, @truncate(self.gpfsel[reg_idx] >> shift))));
    }

    pub fn setPinFunction(self: *Gpio, pin: u6, func: Function) void {
        if (pin >= 54) return;
        const reg_idx = pin / 10;
        const shift: u5 = @intCast((pin % 10) * 3);
        const old = self.getPinFunction(pin);
        self.gpfsel[reg_idx] = (self.gpfsel[reg_idx] & ~(@as(u32, 7) << shift)) | (@as(u32, @backingInt(func)) << shift);
        if (old != func) {
            self.refreshMasks();
            if (pin < 28) {
                self.ext_mask &= ~(@as(u64, 1) << pin);
            }
            self.changed();
        }
    }

    pub fn getPinLevel(self: *const Gpio, pin: u6) bool {
        if (pin >= 54) return false;
        return ((self.effectiveLevels() >> pin) & 1) != 0;
    }

    /// Returns true if GPIO 48..53 (`SD_CLK_R`, `SD_CMD_R`, `SD_DATA0..3_R`) are muxed to `ALT3` (`emmc_gpio48`),
    /// routing the primary SD card slot to the Arasan SDHCI controller (`0x20300000`) instead of SDHOST (`0x20202000`).
    pub fn isSdCardOnArasanAlt3(self: *const Gpio) bool {
        // Check CLK (48) and CMD (49)
        return self.getPinFunction(48) == .alt3 and self.getPinFunction(49) == .alt3;
    }

    /// Returns true if GPIO 34..39 (`emmc_gpio34`) are muxed to `ALT3` (or have not been reassigned to another alt function),
    /// routing the onboard CYW43430 Wi-Fi SDIO bus to the Arasan SDHCI controller (`0x20300000`).
    pub fn isWifiOnArasanAlt3(self: *const Gpio) bool {
        const f34 = self.getPinFunction(34);
        const f35 = self.getPinFunction(35);
        return (f34 == .alt3 and f35 == .alt3) or (f34 == .input and f35 == .input);
    }

    pub fn getPinMode(self: *const Gpio, pin: u6) ?Mode {
        if (pin >= 54) return null;
        return switch (self.getPinFunction(pin)) {
            .output => if (self.getPinLevel(pin)) .output_high else .output_low,
            .input => blk: {
                const bit = @as(u64, 1) << pin;
                if ((self.pull_up_mask & bit) != 0) break :blk .input_pull_up;
                if ((self.pull_down_mask & bit) != 0) break :blk .input_pull_down;
                break :blk .input;
            },
            else => null,
        };
    }

    pub fn setPinMode(self: *Gpio, pin: u6, mode: Mode) void {
        if (pin >= 54) return;
        const prev = self.effectiveLevels();
        const bit = @as(u64, 1) << pin;
        switch (mode) {
            .input => {
                self.setPinFunction(pin, .input);
                self.pull_up_mask &= ~bit;
                self.pull_down_mask &= ~bit;
                self.ext_mask &= ~bit;
            },
            .input_pull_up => {
                self.setPinFunction(pin, .input);
                self.pull_up_mask |= bit;
                self.pull_down_mask &= ~bit;
                self.ext_mask &= ~bit;
            },
            .input_pull_down => {
                self.setPinFunction(pin, .input);
                self.pull_up_mask &= ~bit;
                self.pull_down_mask |= bit;
                self.ext_mask &= ~bit;
            },
            .output_low => {
                self.setPinFunction(pin, .output);
                self.out_level &= ~bit;
            },
            .output_high => {
                self.setPinFunction(pin, .output);
                self.out_level |= bit;
            },
        }
        self.updateEdgeEvents(prev, self.effectiveLevels());
        self.changed();
    }

    /// The chip drives the pins in `mask` through an alt function to `levels` (a PWM channel's
    /// output on the pins `GPFSEL` has given it), and lets the others go. Whether the header's
    /// pins changed, for a device watching them.
    pub fn driveAlt(self: *Gpio, mask: u64, levels: u64) bool {
        const new_level = (self.alt_level & ~mask) | (levels & mask);
        if (mask == self.alt_mask and new_level == self.alt_level) return false;
        const prev = self.effectiveLevels();
        self.alt_mask = mask;
        self.alt_level = new_level;
        const now = self.effectiveLevels();
        if (now == prev) return false;
        self.updateEdgeEvents(prev, now);
        if (((prev ^ now) & HEADER_PIN_MASK) != 0) {
            self.changed();
            return true;
        }
        return false;
    }

    /// A device on the header drives GPIO `pin` high or low (or, null, lets it go).
    pub fn driveDevicePin(self: *Gpio, pin: u6, level: ?bool) void {
        if (pin >= 54) return;
        const prev = self.effectiveLevels();
        const bit = @as(u64, 1) << pin;
        if (level) |l| {
            self.dev_mask |= bit;
            self.dev_level = if (l) self.dev_level | bit else self.dev_level & ~bit;
        } else self.dev_mask &= ~bit;
        self.updateEdgeEvents(prev, self.effectiveLevels());
        self.changed();
    }

    pub fn setExternalPin(self: *Gpio, pin: u6, high: bool) void {
        if (pin >= 54) return;
        const prev = self.effectiveLevels();
        const bit = @as(u64, 1) << pin;
        self.ext_mask |= bit;
        if (high) {
            self.ext_level |= bit;
        } else {
            self.ext_level &= ~bit;
        }
        self.updateEdgeEvents(prev, self.effectiveLevels());
        if (pin < 28) self.changed();
    }

    fn applyPullClock(self: *Gpio, clk_mask: u64) void {
        if (clk_mask == 0) return;
        switch (self.gppud & 3) {
            0 => { // Off
                self.pull_up_mask &= ~clk_mask;
                self.pull_down_mask &= ~clk_mask;
                self.ext_mask &= ~(clk_mask & HEADER_PIN_MASK);
                if ((clk_mask & HEADER_PIN_MASK) != 0) self.changed();
            },
            1 => { // Pull-down
                self.pull_down_mask |= clk_mask;
                self.pull_up_mask &= ~clk_mask;
                self.ext_mask &= ~(clk_mask & HEADER_PIN_MASK);
                if ((clk_mask & HEADER_PIN_MASK) != 0) self.changed();
            },
            2 => { // Pull-up
                self.pull_up_mask |= clk_mask;
                self.pull_down_mask &= ~clk_mask;
                self.ext_mask &= ~(clk_mask & HEADER_PIN_MASK);
                if ((clk_mask & HEADER_PIN_MASK) != 0) self.changed();
            },
            else => {},
        }
    }

    fn updateEdgeEvents(self: *Gpio, prev: u64, curr: u64) void {
        const risen = ~prev & curr;
        const fallen = prev & ~curr;
        self.gpeds |= (risen & (self.gpren | self.gparen)) |
            (fallen & (self.gpfen | self.gpafen));
    }

    /// GPEDS as the hardware presents it: the edges latched, and the pins a level detect is
    /// enabled on whose level matches it now. A level detect is not latched, so it is set the
    /// moment it is enabled on a pin already at that level, and sets again after GPEDS is
    /// written to clear it while the level holds (BCM2835 ARM Peripherals section 6.3).
    pub fn eventStatus(self: *const Gpio) u64 {
        const levels = self.effectiveLevels();
        return self.gpeds | (levels & self.gphen) | (~levels & self.gplen);
    }

    pub fn irqPending(self: *const Gpio) bool {
        return self.eventStatus() != 0;
    }

    /// The GPIO controller's four interrupt lines, `gpio_int[0..3]`, as bits 0 to 3: one a bank
    /// of pins, then one for any of them. The block is built for three banks of 32, but a
    /// BCM2835 has 54 pins in two, and its second bank's line is mirrored onto the third's, so
    /// a bank 0 event shows on `gpio_int[0]` and `[3]`, and a bank 1 event on `[1]`, `[2]` and
    /// `[3]` (bcm283x.dtsi, which is what `pinctrl-bcm2835` is written against: it takes the
    /// first three lines and leaves the any-bank one alone).
    pub fn irqLines(self: *const Gpio) u4 {
        const events = self.eventStatus();
        const bank0: u32 = @truncate(events);
        const bank1: u32 = @truncate(events >> 32);
        var lines: u4 = 0;
        if (bank0 != 0) lines |= 1 << 0;
        if (bank1 != 0) lines |= (1 << 1) | (1 << 2);
        if (events != 0) lines |= 1 << 3;
        return lines;
    }

    pub fn read32(self: *const Gpio, offset: u32) u32 {
        const levels = self.effectiveLevels();
        return switch (offset) {
            0x00, 0x04, 0x08, 0x0c, 0x10, 0x14 => self.gpfsel[offset / 4],
            0x34 => @truncate(levels), // GPLEV0
            0x38 => @truncate(levels >> 32), // GPLEV1
            0x40 => @truncate(self.eventStatus()), // GPEDS0
            0x44 => @truncate(self.eventStatus() >> 32), // GPEDS1
            0x4c => @truncate(self.gpren), // GPREN0
            0x50 => @truncate(self.gpren >> 32), // GPREN1
            0x58 => @truncate(self.gpfen), // GPFEN0
            0x5c => @truncate(self.gpfen >> 32), // GPFEN1
            0x64 => @truncate(self.gphen), // GPHEN0
            0x68 => @truncate(self.gphen >> 32), // GPHEN1
            0x70 => @truncate(self.gplen), // GPLEN0
            0x74 => @truncate(self.gplen >> 32), // GPLEN1
            0x7c => @truncate(self.gparen), // GPAREN0
            0x80 => @truncate(self.gparen >> 32), // GPAREN1
            0x88 => @truncate(self.gpafen), // GPAFEN0
            0x8c => @truncate(self.gpafen >> 32), // GPAFEN1
            0x94 => self.gppud,
            0x98 => self.gppudclk[0],
            0x9c => self.gppudclk[1],
            else => 0,
        };
    }

    pub fn write32(self: *Gpio, offset: u32, val: u32) void {
        const prev = self.effectiveLevels();
        switch (offset) {
            0x00, 0x04, 0x08, 0x0c, 0x10, 0x14 => {
                const reg_idx = offset / 4;
                const old_reg = self.gpfsel[reg_idx];
                self.gpfsel[reg_idx] = val;
                if (old_reg != val) self.refreshMasks();
                if (old_reg != val and reg_idx < 3) {
                    const diff = old_reg ^ val;
                    for (0..10) |sub| {
                        const pin: u6 = @intCast(reg_idx * 10 + sub);
                        if (pin >= 28) break;
                        const shift: u5 = @intCast(sub * 3);
                        if (((diff >> shift) & 7) != 0) {
                            self.ext_mask &= ~(@as(u64, 1) << pin);
                            self.changed();
                        }
                    }
                }
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x1c => { // GPSET0
                if ((val & (1 << 29)) != 0) self.act_pulse_latch = true;
                const prev_out = self.out_level;
                self.out_level |= @as(u64, val);
                if (((self.out_level ^ prev_out) & HEADER_PIN_MASK) != 0) self.changed();
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x20 => { // GPSET1
                if ((val & (1 << (47 - 32))) != 0) self.act_pulse_latch = true;
                self.out_level |= (@as(u64, val & 0x3fffff) << 32);
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x28 => { // GPCLR0
                if ((val & (1 << 29)) != 0) self.act_pulse_latch = true;
                const prev_out = self.out_level;
                self.out_level &= ~@as(u64, val);
                if (((self.out_level ^ prev_out) & HEADER_PIN_MASK) != 0) self.changed();
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x2c => { // GPCLR1
                if ((val & (1 << (47 - 32))) != 0) self.act_pulse_latch = true;
                self.out_level &= ~(@as(u64, val & 0x3fffff) << 32);
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x40 => self.gpeds &= ~@as(u64, val), // GPEDS0 W1C
            0x44 => self.gpeds &= ~(@as(u64, val) << 32), // GPEDS1 W1C
            0x4c => {
                self.gpren = (self.gpren & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x50 => self.gpren = (self.gpren & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x58 => {
                self.gpfen = (self.gpfen & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x5c => self.gpfen = (self.gpfen & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x64 => {
                self.gphen = (self.gphen & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x68 => self.gphen = (self.gphen & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x70 => {
                self.gplen = (self.gplen & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x74 => self.gplen = (self.gplen & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x7c => {
                self.gparen = (self.gparen & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x80 => self.gparen = (self.gparen & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x88 => {
                self.gpafen = (self.gpafen & 0xFFFFFFFF00000000) | val;
                self.record();
            },
            0x8c => self.gpafen = (self.gpafen & 0x00000000FFFFFFFF) | (@as(u64, val & 0x3fffff) << 32),
            0x94 => self.gppud = val,
            0x98 => {
                self.gppudclk[0] = val;
                self.applyPullClock(@as(u64, val));
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            0x9c => {
                self.gppudclk[1] = val;
                self.applyPullClock(@as(u64, val & 0x3fffff) << 32);
                self.updateEdgeEvents(prev, self.effectiveLevels());
            },
            else => {},
        }
    }
};

test "GPIO pin set/clear and HDMI_HPD_N pin 46" {
    var gpio = Gpio{};
    // Pin 46 (HDMI_HPD_N) is active-low (0 = connected)
    try std.testing.expect(!gpio.getPinLevel(46));

    // Set GPIO 47 (ACT LED on Pi Zero) as output and drive high
    gpio.write32(0x10, 1 << 21); // GPFSEL4 pin 47 = output (001)
    try std.testing.expectEqual(Gpio.Function.output, gpio.getPinFunction(47));
    gpio.write32(0x20, 1 << (47 - 32)); // GPSET1
    try std.testing.expect(gpio.getPinLevel(47));
    gpio.write32(0x2c, 1 << (47 - 32)); // GPCLR1
    try std.testing.expect(!gpio.getPinLevel(47));
}

test "the header's pins are recorded as they change, each with what its function makes it" {
    var t: SignalTrace = .{};
    var now: u64 = 1000;
    var g: Gpio = .{ .trace = &t, .clock_us = &now };
    // GPIO17 an output, driven high; GPIO14 and 15 UART0's (ALT0); GPIO2 and 3 I2C1's
    g.write32(0x04, (1 << 21) | (4 << 12) | (4 << 15)); // GPFSEL1: 17 output, 14 and 15 ALT0
    g.write32(0x00, (4 << 6) | (4 << 9)); // GPFSEL0: 2 and 3 ALT0
    now = 2000;
    g.write32(0x1c, 1 << 17); // GPSET0
    const last = t.latest();
    try std.testing.expectEqual(@as(u64, 2000), last.at_us);
    try std.testing.expect(last.levels & (1 << 17) != 0);
    try std.testing.expect(last.outputs & (1 << 17) != 0);
    try std.testing.expect(last.inputs & (1 << 17) == 0);
    var buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("UART0 TX", t.roles[14].name(&buf));
    try std.testing.expectEqualStrings("UART0 RX", t.roles[15].name(&buf));
    try std.testing.expectEqualStrings("I2C1 SDA", t.roles[2].name(&buf));
    try std.testing.expectEqualStrings("", t.roles[17].name(&buf));
    // The mini UART (ALT5) is UART1
    g.write32(0x04, (1 << 21) | (2 << 12) | (2 << 15));
    try std.testing.expectEqualStrings("UART1 TX", t.roles[14].name(&buf));

    // An input driven from the timeline, and let go (to its pull-down)
    try std.testing.expect(t.latest().inputs & (1 << 22) != 0);
    now = 3000;
    g.driveHeader(1 << 22, 1 << 22);
    try std.testing.expect(g.getPinLevel(22));
    try std.testing.expect(t.latest().levels & (1 << 22) != 0);
    g.driveHeader(0, 0);
    try std.testing.expect(!g.getPinLevel(22));
}

test "a level detect is not latched: it is set while the level matches, however it is cleared" {
    var g: Gpio = .{};
    // GPIO20 held high by its pull-up, GPIO21 low by its pull-down
    g.setPinMode(20, .input_pull_up);
    g.setPinMode(21, .input_pull_down);

    // Enabling high-level detect on a pin already high sets GPEDS at once
    g.write32(0x64, 1 << 20); // GPHEN0
    try std.testing.expectEqual(@as(u32, 1 << 20), g.read32(0x40)); // GPEDS0
    try std.testing.expect(g.irqPending());

    // Writing it back clears nothing while the level holds
    g.write32(0x40, 1 << 20);
    try std.testing.expectEqual(@as(u32, 1 << 20), g.read32(0x40));

    // It goes once the pin does
    g.driveHeader(1 << 20, 0);
    try std.testing.expectEqual(@as(u32, 0), g.read32(0x40));

    // And low-level detect the same way round
    g.write32(0x70, 1 << 21); // GPLEN0
    try std.testing.expectEqual(@as(u32, 1 << 21), g.read32(0x40));
    g.driveHeader((1 << 20) | (1 << 21), 1 << 21);
    try std.testing.expectEqual(@as(u32, 0), g.read32(0x40));
}

test "an edge detect is latched until GPEDS is written" {
    var g: Gpio = .{};
    g.setPinMode(22, .input_pull_down);
    g.write32(0x4c, 1 << 22); // GPREN0
    g.driveHeader(1 << 22, 1 << 22);
    try std.testing.expectEqual(@as(u32, 1 << 22), g.read32(0x40));
    // It stays after the pin falls again, being an edge
    g.driveHeader(1 << 22, 0);
    try std.testing.expectEqual(@as(u32, 1 << 22), g.read32(0x40));
    g.write32(0x40, 1 << 22); // W1C
    try std.testing.expectEqual(@as(u32, 0), g.read32(0x40));
}

test "each bank of pins raises its own interrupt line, bank 1's mirrored onto the third" {
    var g: Gpio = .{};
    try std.testing.expectEqual(@as(u4, 0), g.irqLines());

    // A bank 0 event (GPIO22) shows on gpio_int[0] and the any-bank gpio_int[3]
    g.setPinMode(22, .input_pull_down);
    g.write32(0x4c, 1 << 22); // GPREN0
    g.driveHeader(1 << 22, 1 << 22);
    try std.testing.expectEqual(@as(u4, 0b1001), g.irqLines());
    g.write32(0x40, 1 << 22);
    try std.testing.expectEqual(@as(u4, 0), g.irqLines());

    // A bank 1 event (GPIO40) shows on gpio_int[1], [2] and [3]
    g.setPinMode(40, .input_pull_down);
    g.write32(0x50, 1 << (40 - 32)); // GPREN1
    g.setExternalPin(40, true);
    try std.testing.expectEqual(@as(u4, 0b1110), g.irqLines());
}

test "the pins GPFSEL makes outputs and inputs are kept as it is written" {
    var g: Gpio = .{};
    try std.testing.expectEqual(@as(u64, 0), g.out_mask);
    try std.testing.expectEqual((@as(u64, 1) << 54) - 1, g.in_mask);

    g.write32(0x04, (1 << 21) | (4 << 12)); // GPFSEL1: GPIO17 output, GPIO14 ALT0
    try std.testing.expectEqual(@as(u64, 1) << 17, g.out_mask);
    try std.testing.expect(g.in_mask & (1 << 17) == 0);
    try std.testing.expect(g.in_mask & (1 << 14) == 0); // an alt function is neither
    try std.testing.expect(g.in_mask & (1 << 16) != 0);

    g.setPinFunction(17, .input);
    try std.testing.expectEqual(@as(u64, 0), g.out_mask);
    try std.testing.expect(g.in_mask & (1 << 17) != 0);

    g.resetSocState();
    try std.testing.expectEqual(@as(u64, 0), g.out_mask);
    try std.testing.expectEqual((@as(u64, 1) << 54) - 1, g.in_mask);
}
