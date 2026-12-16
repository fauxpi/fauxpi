//! The RP2350: two Cortex-M33 cores (`cpu/cortex_m33.zig`) and the chip around them, the bus the
//! cores see. Its peripherals are modelled as far as the Pico SDK needs them; the others keep
//! what is written to them, as plain registers, so code that only sets them up still runs.
//!
//! The boot ROM is a stand-in: its table lookup gives functions that trap back into the chip
//! (`UDF`, see `hostCall`), which runs them here.

const std = @import("std");
const m33 = @import("../cpu/cortex_m33.zig");
const uart = @import("../soc/uart.zig");
const uf2 = @import("uf2.zig");
const usb_mod = @import("usb.zig");
const io_bank0 = @import("io_bank0.zig");
const Dcp = @import("dcp.zig").Dcp;
const pio_mod = @import("pio.zig");
const dma_mod = @import("dma.zig");
const pwm_mod = @import("pwm.zig");
const adc_mod = @import("adc.zig");
const i2c_mod = @import("i2c.zig");
const spi_mod = @import("spi.zig");
pub const i2c_bus = @import("../soc/i2c_bus.zig");
pub const spi_bus = @import("../soc/spi_bus.zig");
const host_posix = @import("../host/posix.zig");
const SignalTrace = @import("../soc/signal_trace.zig").SignalTrace;

/// The Pico 2's flash: 4 MB.
pub const pico2_flash_size = 4 * 1024 * 1024;
/// The Pico 2's VSYS on USB power (VBUS, less its Schottky diode's drop), which it divides by 3 on
/// to GPIO29 (ADC3).
pub const pico2_vsys_mv = 4700;

/// Writes a UF2 file's blocks for an RP2350's Arm cores into `flash` (as the boot ROM does with
/// a file copied to its USB drive). How many bytes it wrote.
pub fn writeUf2(flash: []u8, file: []const u8) uf2.Error!usize {
    var it: uf2.Iterator = .{ .file = file };
    var written: usize = 0;
    while (try it.next()) |b| {
        if (b.family) |f| switch (f) {
            .rp2350_arm_s, .rp2350_arm_ns, .data => {},
            else => continue,
        };
        if (b.address < flash_base or b.address - flash_base + b.data.len > flash.len) continue;
        @memcpy(flash[b.address - flash_base ..][0..b.data.len], b.data);
        written += b.data.len;
    }
    return written;
}

pub const Core = m33.CortexM33(Rp2350);

pub const rom_size = 32 * 1024;
pub const sram_base = 0x2000_0000;
pub const sram_size = 520 * 1024;
pub const flash_base = 0x1000_0000;
pub const xip_sram_base = 0x13ff_c000;
pub const num_gpios = 48;
const pin_mask: u64 = (1 << num_gpios) - 1;
/// clk_sys as the SDK sets it up: 150 MHz.
pub const cycles_per_us = 150;
/// A pin's pad as it starts: isolated, its input disabled, pulled down.
const pad_reset: u32 = 0x116;
const pad_iso: u32 = 0x100;
const pad_ie: u32 = 0x40;
const pad_pue: u32 = 0x8;
const pad_pde: u32 = 0x4;
/// The chip's unique ID (its USB serial number, and the board's ID, are made from it).
const chip_id_lo: u32 = 0x4b5e_e1c7;
const chip_id_hi: u32 = 0xfa0c_0001;

/// What a GPIO pin is connected to inside the chip (IO_BANK0 `GPIO_CTRL.FUNCSEL`).
pub const Function = enum(u5) {
    hstx = 0,
    spi = 1,
    uart = 2,
    i2c = 3,
    pwm = 4,
    sio = 5,
    pio0 = 6,
    pio1 = 7,
    pio2 = 8,
    gpck = 9,
    usb = 10,
    uart_aux = 11,
    null = 0x1f,
    _,
};

const Block = [1024]u32;

pub const Rp2350 = struct {
    gpa: std.mem.Allocator,
    cores: [2]Core = .{ .{ .core_id = 0, .cycles_per_us = cycles_per_us }, .{ .core_id = 1, .cycles_per_us = cycles_per_us } },
    rom: [rom_size]u8 = @splat(0),
    sram: []u8,
    xip_sram: [16 * 1024]u8 = @splat(0),
    flash: []u8,

    /// The peripherals that are only registers, a 4K block each, made as they are first used.
    plain: std.AutoHashMapUnmanaged(u32, *Block) = .empty,
    reported: std.AutoHashMapUnmanaged(u32, void) = .empty,

    usb: usb_mod.Usb = .{},
    /// When the USB host is next polled (core 0's cycles).
    usb_next_poll: u64 = 0,
    console: Console = .{},
    /// What the pins did, and what was printed, over time (once `startTrace` is called).
    trace: ?*SignalTrace = null,
    uart0: uart.Pl011Uart = .{},
    uart1: uart.Pl011Uart = .{},
    timers: [2]Timer = .{ .{}, .{} },
    resets: u32 = 0x1fff_ffff,
    clk_ctrl: [10]u32 = @splat(0),

    /// SIO: the GPIO outputs, output enables, spinlocks and the inter-core FIFOs.
    gpio_out: u64 = 0,
    gpio_oe: u64 = 0,
    /// Levels driven on the pins from outside (`gpio_ext_mask`'s pins), as `driveInputs` sets.
    gpio_ext: u64 = 0,
    gpio_ext_mask: u64 = 0,
    /// IO_BANK0's interrupts, from the pins' levels and edges.
    io_irqs: io_bank0.IoBank0Irqs = .{},
    /// PADS_BANK0's registers (the pins' pulls, and whether their inputs are enabled).
    pads: *Block = undefined,
    spinlocks: u32 = 0,
    /// BOOTRAM's boot locks: spinlocks for the boot ROM's own state.
    bootlocks: u8 = 0,
    fifo: [2]Fifo = .{ .{}, .{} },
    /// Each core's doorbells (DOORBELL_IN), as the other core rings them.
    doorbells: [2]u8 = @splat(0),
    /// Core 1 is held powered off (PSM's FRCE_OFF.PROC1).
    core1_off: bool = false,
    /// The ROM's launch of core 1: how far through the sequence 0, 0, 1, VTOR, SP, entry it is,
    /// and what it has been sent.
    core1_seq: u3 = 0,
    core1_launch: [3]u32 = @splat(0),
    /// Core 1's ROM is to tell core 0 it has drained its FIFO (once it is out of reset).
    core1_announce: bool = false,

    /// Where the chip's GPIO changes and messages go (stderr if unset).
    log: ?*std.Io.Writer = null,
    /// Whether the pins' changes are logged (a window shows them instead).
    log_pins: bool = true,
    /// IO_BANK0's registers (the pins' functions).
    io_bank0: *Block = undefined,
    /// Whether the pins may have changed since they were last reported.
    pins_dirty: bool = true,
    /// The pins' last reported levels.
    pins_reported: u64 = 0,
    pins_known: u64 = 0,
    /// Whether the firmware has erased or programmed its flash (which then wants saving).
    flash_written: bool = false,
    /// Pins wired together outside the chip (as a jumper wire would): each follows the other
    /// when the other is driven and it is not.
    wires: [8][2]u6 = undefined,
    wire_count: usize = 0,
    /// The three PIO blocks.
    pios: pio_mod.Pios = .{},
    dma: dma_mod.Dma = .{},
    pwm: pwm_mod.Pwm = .{},
    adc: adc_mod.Adc = .{},
    i2c: [2]i2c_mod.I2c = .{ .{ .instance = 0 }, .{ .instance = 1 } },
    spi: [2]spi_mod.Spi = .{ .{ .instance = 0 }, .{ .instance = 1 } },
    /// Devices on the pins: I2C ones by their SDA pin, SPI ones by their SCK and chip select pins.
    i2c_devices: [8]AttachedI2c = undefined,
    i2c_device_count: usize = 0,
    spi_devices: [8]AttachedSpi = undefined,
    spi_device_count: usize = 0,
    /// What the board connects to the ADC's inputs (GPIOs 26 to 29), in millivolts, where the
    /// pin is not driven: the Pico 2 has VSYS / 3 on GPIO29.
    analog_mv: [4]?u32 = .{ null, null, null, pico2_vsys_mv / 3 },
    /// The pins the board drives: the Pico 2's VBUS sense, GPIO24, high (it is on USB power).
    board_mask: u64 = 1 << 24,
    board_levels: u64 = 1 << 24,
    /// The pins' set up, as masks (worked out again when IO_BANK0 or PADS_BANK0 changes): the
    /// pins each function has, and the pads' pulls and inputs.
    pin_masks_stale: bool = true,
    sio_pins: u64 = 0,
    pio_pins: [pio_mod.num_blocks]u64 = @splat(0),
    pwm_pins: u64 = 0,
    /// I2C's SDA pins, and SPI's pins (RX, CSn, SCK, TX), for each instance.
    i2c_sda: [2]u64 = @splat(0),
    spi_lines: [2][4]u64 = @splat(@splat(0)),
    pulled_up: u64 = 0,
    pulled_down: u64 = 0,
    inputs_enabled: u64 = 0,
    /// GPIO_CTRL's overrides of the output (OUTOVER), its enable (OEOVER), and the input
    /// (INOVER): the pins each inverts, forces low, or forces high.
    out_over: Overrides = .{},
    oe_over: Overrides = .{},
    in_over: Overrides = .{},
    /// Each core's double-precision coprocessor.
    dcp: [2]Dcp = .{ .{}, .{} },
    rom_codes: [64]u16 = @splat(0),
    rom_code_count: usize = 0,

    pub fn init(gpa: std.mem.Allocator, flash_bytes: usize) !*Rp2350 {
        const self = try gpa.create(Rp2350);
        errdefer gpa.destroy(self);
        const sram = try gpa.alloc(u8, sram_size);
        errdefer gpa.free(sram);
        const flash = try gpa.alloc(u8, flash_bytes);
        @memset(sram, 0);
        @memset(flash, 0xff);
        self.* = .{ .gpa = gpa, .sram = sram, .flash = flash };
        // What the UARTs send goes to the console (as USB serial does)
        self.uart0.stdout_enabled = false;
        self.uart1.stdout_enabled = false;
        self.buildRom();
        self.io_bank0 = self.plainBlock(0x4002_8000);
        for (0..num_gpios) |pin| self.io_bank0[pin * 2 + 1] = @backingInt(Function.null);
        // The boot ROM leaves a function to set XIP up again at the start of BOOTRAM, which the
        // SDK calls after erasing or programming the flash; this flash needs no setting up
        self.plainBlock(0x400e_0000)[0] = 0x4770; // bx lr
        // And the flash's FLASH_DEVINFO: 4 MB on chip select 0, none on 1
        self.plainBlock(0x400e_0000)[flash_devinfo_addr / 4 & 0xff] = 0xa << 8;
        self.pads = self.plainBlock(0x4003_8000);
        for (0..num_gpios) |pin| self.pads[1 + pin] = pad_reset;
        return self;
    }

    pub fn deinit(self: *Rp2350) void {
        if (self.trace) |t| self.gpa.destroy(t);
        self.console.out.deinit(self.gpa);
        var it = self.plain.valueIterator();
        while (it.next()) |b| self.gpa.destroy(b.*);
        self.plain.deinit(self.gpa);
        self.reported.deinit(self.gpa);
        self.gpa.free(self.sram);
        self.gpa.free(self.flash);
        self.gpa.destroy(self);
    }

    /// Keeps what the Pico prints for a window to show (`console.take`), rather than printing it.
    pub fn captureConsole(self: *Rp2350) void {
        self.console.to_stdout = false;
    }

    /// Starts recording what the pins do, and what is printed, in `trace`.
    pub fn startTrace(self: *Rp2350) !void {
        if (self.trace != null) return;
        const t = try self.gpa.create(SignalTrace);
        t.* = .{};
        self.trace = t;
        self.pins_dirty = true;
    }

    /// What is typed: to the USB serial port if it is open, else to UART0.
    pub fn typeInput(self: *Rp2350, bytes: []const u8) void {
        if (self.usb.serialOpen()) return self.usb.queueInput(bytes);
        for (bytes) |b| if (self.uart0.rxSpace() > 0) self.uart0.pushRx(b);
    }

    /// From the USB host: what the device sent on its serial port.
    pub fn serialOut(self: *Rp2350, bytes: []const u8) void {
        self.consoleWrite(bytes);
    }

    fn consoleWrite(self: *Rp2350, bytes: []const u8) void {
        self.console.write(self.gpa, bytes);
        if (self.trace) |t| t.print(self.nowUs(), bytes);
    }

    /// Writes a UF2 file's blocks for the Arm cores into flash. How many bytes it wrote.
    pub fn loadUf2(self: *Rp2350, file: []const u8) !usize {
        return writeUf2(self.flash, file);
    }

    /// Starts core 0 in the image at the start of flash, as the boot ROM does once it has found
    /// it there; core 1 waits in the ROM.
    pub fn boot(self: *Rp2350) void {
        self.cores[0].reset(self, flash_base);
        self.resetCore1(false);
    }

    /// Puts core 1 in the ROM, waiting to be launched (and, if `announce`, to push a 0 to core 0
    /// first, as it does when it comes out of reset).
    fn resetCore1(self: *Rp2350, announce: bool) void {
        const c1 = &self.cores[1];
        const cycles = self.cores[0].cycles;
        c1.reset(self, 0);
        c1.cycles = cycles;
        c1.r[15] = core1_wait_addr;
        self.core1_seq = 0;
        self.core1_announce = announce;
    }

    /// Whether a core has nothing to do until something wakes it: it sleeps, or spins on a
    /// branch to itself (`while (true) tight_loop_contents();`), with no interrupt to take.
    fn coreIdle(self: *Rp2350, n: u1) bool {
        const core = &self.cores[n];
        if (n == 1 and self.core1_off) return true;
        if (core.halted != null) return true;
        if (core.wakePending()) return false;
        return core.sleep != .awake or self.spinsInPlace(core);
    }

    /// Whether a core is at a `B .` (outside an IT block), which goes nowhere until an
    /// interrupt is taken.
    fn spinsInPlace(self: *Rp2350, core: *const Core) bool {
        if (core.it != 0) return false;
        const m = self.memory(core.r[15], 2) orelse return false;
        return std.mem.readInt(u16, m[0..2], .little) == 0xe7fe;
    }

    /// Whether both cores have stopped (core 1 may run on after core 0 stops, as on the chip).
    pub fn stopped(self: *const Rp2350) bool {
        return self.cores[0].halted != null and (self.core1_off or self.cores[1].halted != null);
    }

    /// Whether both cores sleep, with nothing yet to wake them.
    pub fn idle(self: *Rp2350) bool {
        return self.coreIdle(0) and self.coreIdle(1);
    }

    /// Runs a core for an instruction (the one that is behind, of those awake), and the
    /// peripherals alongside it. A core that sleeps keeps up with the other.
    pub fn step(self: *Rp2350) void {
        const c0 = &self.cores[0];
        const c1 = &self.cores[1];
        const idle0 = self.coreIdle(0);
        const idle1 = self.coreIdle(1);
        if (idle0 and idle1) self.sleepAhead();
        if (!idle1 and (idle0 or c1.cycles < c0.cycles)) c1.step(self) else c0.step(self);
        if (idle1 and c1.cycles < c0.cycles) c1.tick(@intCast(c0.cycles - c1.cycles));
        if (idle0 and c0.cycles < c1.cycles) c0.tick(@intCast(c1.cycles - c0.cycles));
        self.update();
    }

    /// Both cores sleep: core 0 skips ahead to the next thing that could wake one.
    fn sleepAhead(self: *Rp2350) void {
        const core = &self.cores[0];
        // To the next thing that could wake a core (a little at a time while a PIO state
        // machine runs, as it may raise an interrupt)
        const now = self.nowUs();
        var until: ?u64 = if (self.nextTimerAlarmUs()) |at| @max(at, now) * cycles_per_us else null;
        if (self.dma.nextCycle(self)) |c| until = @min(until orelse c, c);
        if (self.pwmWake()) |c| until = @min(until orelse c, c);
        if (self.adcWake()) |c| until = @min(until orelse c, c);
        if (self.busWake()) |c| until = @min(until orelse c, c);
        if (self.pios.busy()) {
            // PIO runs on until it does something that could wake the core
            const reached = self.pios.runUntilEvent(self, @min(until orelse std.math.maxInt(u64), core.cycles + pio_sleep_most));
            if (reached > core.cycles) core.tick(@intCast(reached - core.cycles));
        } else if (until) |u| {
            if (u > core.cycles) core.tick(@intCast(@min(u - core.cycles, 1_000_000 * cycles_per_us)));
        }
    }

    /// The furthest a sleeping core moves on at a time while PIO runs (system clock cycles).
    const pio_sleep_most = 150_000;

    pub fn nowUs(self: *const Rp2350) u64 {
        return self.cores[0].cycles / cycles_per_us;
    }

    pub fn nextAlarmUs(self: *const Rp2350) ?u64 {
        // A PIO state machine is running
        if (self.pios.busy()) return self.nowUs();
        const timer = self.nextTimerAlarmUs();
        var at = timer;
        // A DMA channel can make a transfer, or a PWM slice wraps
        for ([_]?u64{ self.dma.nextCycle(self), self.pwmWake(), self.adcWake(), self.busWake() }) |c| {
            if (c) |cycle| at = @min(at orelse cycle / cycles_per_us, cycle / cycles_per_us);
        }
        return at;
    }

    /// When a sleeping core must look at PWM again: as a slice wraps that raises an interrupt or
    /// paces DMA, or (if a PIO state machine or a GPIO interrupt could see its pins) at any of
    /// its events.
    fn pwmWake(self: *const Rp2350) ?u64 {
        var see_pins = self.pios.busy();
        for (self.io_irqs.inte[0]) |e| see_pins = see_pins or e != 0;
        return self.pwm.nextEventOf(if (see_pins) 0xfff else self.pwm.wrapsWanted());
    }

    /// When a sleeping core must look at the ADC again: as it next converts, if that may raise
    /// its interrupt or let DMA go on.
    fn adcWake(self: *const Rp2350) ?u64 {
        if (!self.adc.inte and self.dma.dreqsWanted(adc_mod.dreq, 1) == 0) return null;
        return self.adc.nextEvent();
    }

    /// When the I2C and SPI controllers next finish something on their buses.
    fn busWake(self: *const Rp2350) ?u64 {
        var at: ?u64 = null;
        for (self.i2c) |c| {
            if (c.nextEvent()) |t| at = @min(at orelse t, t);
        }
        for (self.spi) |c| {
            if (c.nextEvent()) |t| at = @min(at orelse t, t);
        }
        return at;
    }

    /// For the ADC: the level on input `ch` (0 to 4095). A pin driven (by the chip, or from
    /// outside) reads as 0 or 3.3 V; else what the board connects to it, else its pull.
    pub fn adcInput(self: *Rp2350, ch: u4) u16 {
        if (ch == 4) return if (self.adc.cs & 2 != 0) adc_mod.fromMillivolts(706) else 0; // 27°C
        const bit = @as(u64, 1) << (26 + @as(u6, ch));
        const driven = self.drivenPins();
        const o = self.outside(driven, self.outputLevels() & driven);
        if ((driven | o.mask) & bit == 0) {
            if (self.analog_mv[ch]) |mv| return adc_mod.fromMillivolts(mv);
        }
        return if (self.pinLevels() & bit != 0) 4095 else 0;
    }

    /// When the timers' next alarm is due (or now, if the USB host has something to do).
    fn nextTimerAlarmUs(self: *const Rp2350) ?u64 {
        var best: ?u64 = null;
        const now = self.nowUs();
        // The USB host has something to do
        if (self.usb.busy()) return now;
        for (self.timers) |t| {
            for (0..4) |i| {
                if (t.armed & (@as(u32, 1) << @intCast(i)) == 0) continue;
                const delta: u32 = t.alarm[i] -% @as(u32, @truncate(now));
                const at = now + delta;
                if (best == null or at < best.?) best = at;
            }
        }
        return best;
    }

    /// Fires the alarms that are due, and sets the cores' interrupt lines.
    fn update(self: *Rp2350) void {
        const now = self.nowUs();
        // PIO catches up (its stalled state machines look again if the pins changed)
        if (self.pins_dirty) self.pios.wake();
        if (self.pins_dirty) self.pwm.inputsChanged(self, self.pwm.cycle);
        self.pwm.setDreqWanted(self.dma.dreqsWanted(pwm_mod.first_dreq, pwm_mod.num_slices));
        self.catchUp(self.cores[0].cycles);
        self.dma.run(self, self.cores[0].cycles);
        self.adc.run(self, self.cores[0].cycles);
        if (self.pins_dirty) self.spiSelects();
        for (&self.i2c) |*c| c.run(self, self.cores[0].cycles);
        for (&self.spi) |*c| c.run(self, self.cores[0].cycles);
        var levels: u64 = self.pios.irqLevels() | self.dma.irqLevels() | self.pwm.irqLevels();
        for (&self.timers, 0..) |*t, n| {
            t.fire(now);
            const ints = (t.intr | t.intf) & t.inte;
            levels |= @as(u64, ints & 0xf) << @intCast(n * 4);
        }
        if (self.cores[0].cycles >= self.usb_next_poll) {
            // The USB host looks at the bus every 4 us or so
            self.usb_next_poll = self.cores[0].cycles + 4 * cycles_per_us;
            self.usb.poll(now, self);
        }
        if (self.usb.irqPending()) levels |= 1 << usb_mod.irq;
        if (self.uart0.irqPending()) levels |= 1 << 33;
        if (self.uart1.irqPending()) levels |= 1 << 34;
        if (self.adc.irqPending()) levels |= 1 << adc_mod.irq;
        for (self.i2c, 0..) |c, i| {
            if (c.irqPending()) levels |= @as(u64, 1) << @intCast(i2c_mod.first_irq + i);
        }
        for (self.spi, 0..) |c, i| {
            if (c.irqPending()) levels |= @as(u64, 1) << @intCast(spi_mod.first_irq + i);
        }
        if (self.pins_dirty) {
            self.pins_dirty = false;
            self.samplePins(now);
            if (self.log_pins) self.reportPins(now);
        }
        // Each core has its own SIO interrupts (its FIFO's, and its doorbells), and its own
        // GPIO interrupt
        for (&self.cores, 0..) |*core, n| {
            var own = levels;
            const f = &self.fifo[n];
            if (f.count != 0 or f.underflow or self.fifo[n ^ 1].overflow) own |= 1 << sio_irq_fifo;
            if (self.doorbells[n] != 0) own |= 1 << sio_irq_bell;
            if (self.io_irqs.pending(n)) own |= 1 << io_bank0.irq;
            core.setIrqLevels(own);
        }
    }

    const sio_irq_fifo = 25;
    const sio_irq_bell = 26;

    /// Runs PIO and PWM up to system clock cycle `until`, in step: PIO up to each of PWM's events
    /// (so it sees PWM's outputs change when they do), then the event.
    fn catchUp(self: *Rp2350, until: u64) void {
        while (self.pwm.nextEvent()) |t| {
            if (t > until) break;
            self.pios.run(self, t);
            self.pwm.run(self, t);
        }
        self.pios.run(self, until);
        self.pwm.run(self, until);
    }

    // ---- Pins ---------------------------------------------------------------------------------

    fn function(self: *Rp2350, pin: usize) Function {
        const ctrl = self.io_bank0[pin * 2 + 1];
        return @fromBackingInt(@intCast(@as(u5, @truncate(ctrl))));
    }

    const Overrides = struct {
        invert: u64 = 0,
        low: u64 = 0,
        high: u64 = 0,

        fn add(self: *Overrides, field: u32, bit: u64) void {
            switch (@as(u2, @truncate(field))) {
                0 => {},
                1 => self.invert |= bit,
                2 => self.low |= bit,
                3 => self.high |= bit,
            }
        }

        fn apply(self: Overrides, v: u64) u64 {
            return ((v ^ self.invert) & ~self.low) | self.high;
        }
    };

    /// Works out the pins' masks again, if their set up has changed.
    fn pinMasks(self: *Rp2350) void {
        if (!self.pin_masks_stale) return;
        self.pin_masks_stale = false;
        self.sio_pins = 0;
        self.pio_pins = @splat(0);
        self.pwm_pins = 0;
        self.i2c_sda = @splat(0);
        self.spi_lines = @splat(@splat(0));
        self.pulled_up = 0;
        self.pulled_down = 0;
        self.inputs_enabled = 0;
        self.out_over = .{};
        self.oe_over = .{};
        self.in_over = .{};
        for (0..num_gpios) |pin| {
            const bit = @as(u64, 1) << @intCast(pin);
            const ctrl = self.io_bank0[pin * 2 + 1];
            self.out_over.add(ctrl >> 12, bit);
            self.oe_over.add(ctrl >> 14, bit);
            self.in_over.add(ctrl >> 16, bit);
            switch (self.function(pin)) {
                .sio => self.sio_pins |= bit,
                .pio0 => self.pio_pins[0] |= bit,
                .pio1 => self.pio_pins[1] |= bit,
                .pio2 => self.pio_pins[2] |= bit,
                .pwm => self.pwm_pins |= bit,
                .i2c => {
                    const l = i2c_mod.lineOf(pin);
                    if (!l.scl) self.i2c_sda[l.instance] |= bit;
                },
                .spi => {
                    const l = spi_mod.lineOf(pin);
                    self.spi_lines[l.instance][@backingInt(l.line)] |= bit;
                },
                else => {},
            }
            const pad = self.pads[1 + pin];
            if (pad & pad_pue != 0) self.pulled_up |= bit;
            if (pad & pad_pde != 0) self.pulled_down |= bit;
            if (pad & pad_ie != 0 and pad & pad_iso == 0) self.inputs_enabled |= bit;
        }
    }

    /// A PIO block's pins' output levels or enables (`oe`), as GPIOs.
    fn pioOutputs(self: *Rp2350, block: usize, oe: bool) u64 {
        const b = &self.pios.blocks[block];
        return (@as(u64, if (oe) b.pad_oe else b.pad_out) << b.gpiobase) & self.pio_pins[block];
    }

    /// The PWM's pins: their output levels, or (`oe`) the ones it drives (B pins are inputs
    /// unless their slice runs freely).
    fn pwmOutputs(self: *Rp2350, oe: bool) u64 {
        if (self.pwm_pins == 0) return 0;
        const outs = self.pwm.outputs();
        const b_out = self.pwm.bOutputs();
        var v: u64 = 0;
        var pins = self.pwm_pins;
        while (pins != 0) {
            const pin = @ctz(pins);
            pins &= pins - 1;
            const ch = pwm_mod.channelOf(pin);
            const on = if (oe)
                !ch.b or b_out & (@as(u16, 1) << ch.slice) != 0
            else
                outs >> (@as(u5, ch.slice) * 2 + @intFromBool(ch.b)) & 1 != 0;
            if (on) v |= @as(u64, 1) << @intCast(pin);
        }
        return v;
    }

    /// The SPI masters' pins: their levels, or (`oe`) the ones they drive (SCK at its idle level,
    /// TX low, CSn low while a transfer goes on).
    fn spiOutputs(self: *Rp2350, oe: bool) u64 {
        var v: u64 = 0;
        for (&self.spi, self.spi_lines) |*c, l| {
            if (c.cr1 & 6 != 2) continue; // enabled, as a master
            const sck = l[@backingInt(spi_mod.Line.sck)];
            const csn = l[@backingInt(spi_mod.Line.csn)];
            const tx = l[@backingInt(spi_mod.Line.tx)];
            if (oe) {
                v |= sck | csn | tx;
            } else {
                if (c.clockIdle()) v |= sck;
                if (!c.busy()) v |= csn;
            }
        }
        return v;
    }

    /// The level each pin's function drives it to (where it does).
    fn outputLevels(self: *Rp2350) u64 {
        self.pinMasks();
        var levels = self.gpio_out & self.sio_pins;
        for (0..pio_mod.num_blocks) |n| levels |= self.pioOutputs(n, false);
        levels |= self.pwmOutputs(false);
        levels |= self.spiOutputs(false);
        return self.out_over.apply(levels) & pin_mask;
    }

    /// Wires pins `a` and `b` together, outside the chip.
    pub fn addWire(self: *Rp2350, a: u6, b: u6) !void {
        if (self.wire_count == self.wires.len or a >= num_gpios or b >= num_gpios) return error.TooManyWires;
        self.wires[self.wire_count] = .{ a, b };
        self.wire_count += 1;
        self.pins_dirty = true;
    }

    const Outside = struct { mask: u64, levels: u64 };

    /// What drives the pins from outside the chip: the board, `driveInputs`, and wires from pins
    /// the chip drives (`driven`, at `levels`).
    fn outside(self: *Rp2350, driven: u64, levels: u64) Outside {
        var o: Outside = .{
            .mask = self.gpio_ext_mask | self.board_mask,
            .levels = (self.gpio_ext & self.gpio_ext_mask) | (self.board_levels & self.board_mask & ~self.gpio_ext_mask),
        };
        for (self.wires[0..self.wire_count]) |w| {
            for ([2][2]u6{ w, .{ w[1], w[0] } }) |ends| {
                const from = @as(u64, 1) << ends[0];
                const to = @as(u64, 1) << ends[1];
                if (driven & from == 0 or driven & to != 0) continue;
                o.mask |= to;
                o.levels = if (levels & from != 0) o.levels | to else o.levels & ~to;
            }
        }
        return o;
    }

    /// The level on each pin: what the chip drives, else what is driven on it from outside,
    /// else its pull (up, or down).
    pub fn pinLevels(self: *Rp2350) u64 {
        const driven = self.drivenPins();
        const out = self.outputLevels() & driven;
        const o = self.outside(driven, out);
        return out | (o.levels & ~driven) | (self.pulled_up & ~o.mask & ~driven);
    }

    /// The pins whose level is known: driven, by the chip or from outside, or pulled.
    pub fn definedPins(self: *Rp2350) u64 {
        const driven = self.drivenPins();
        return driven | self.outside(driven, self.outputLevels() & driven).mask | self.pulled_up | self.pulled_down;
    }

    /// The pins that are inputs of the SIO or a PIO block (that something outside may drive).
    pub fn inputPins(self: *Rp2350) u64 {
        self.pinMasks();
        var inputs = self.sio_pins & ~self.gpio_oe;
        for (0..pio_mod.num_blocks) |n| inputs |= self.pio_pins[n] & ~self.pioOutputs(n, true);
        inputs |= self.pwm_pins & ~self.pwmOutputs(true);
        for (self.spi_lines) |l| inputs |= l[@backingInt(spi_mod.Line.rx)];
        return inputs;
    }

    /// What the chip sees on its pins: their levels, where their pads' inputs are enabled (and
    /// as INOVER has them).
    fn chipInputs(self: *Rp2350) u64 {
        return self.in_over.apply(self.pinLevels() & self.inputs_enabled) & pin_mask;
    }

    /// The pins the chip drives (as outputs of the SIO, or a PIO block).
    fn drivenPins(self: *Rp2350) u64 {
        self.pinMasks();
        var driven = self.sio_pins & self.gpio_oe;
        for (0..pio_mod.num_blocks) |n| driven |= self.pioOutputs(n, true);
        driven |= self.pwmOutputs(true);
        driven |= self.spiOutputs(true);
        return self.oe_over.apply(driven) & pin_mask;
    }

    /// Notes what the pins are at `at_us`: for IO_BANK0's edge interrupts, and the trace.
    fn samplePins(self: *Rp2350, at_us: u64) void {
        self.io_irqs.sample(self.chipInputs());
        if (self.trace) |t| t.record(.{ .at_us = at_us, .levels = self.pinLevels(), .defined = self.definedPins(), .outputs = self.drivenPins(), .inputs = self.inputPins() });
    }

    /// For PIO: the GPIOs a block sees (from its GPIOBASE).
    pub fn pioInputs(self: *Rp2350, block: usize) u32 {
        return @truncate(self.chipInputs() >> self.pios.blocks[block].gpiobase);
    }

    /// For PIO: its pins changed, at system clock `cycle`.
    pub fn pioPinsChanged(self: *Rp2350, cycle: u64) void {
        self.samplePins(cycle / cycles_per_us);
        // (They may be a PWM slice's B input)
        self.pwm.inputsChanged(self, cycle);
    }

    /// For PWM: each slice's B input (the OR of the GPIOs it has).
    pub fn pwmInputs(self: *Rp2350) u16 {
        const ins = self.chipInputs() & self.pwm_pins;
        var v: u16 = 0;
        var pins = ins;
        while (pins != 0) {
            const pin = @ctz(pins);
            pins &= pins - 1;
            const ch = pwm_mod.channelOf(pin);
            if (ch.b) v |= @as(u16, 1) << ch.slice;
        }
        return v;
    }

    /// For PWM: its outputs changed, at system clock `cycle`.
    pub fn pwmPinsChanged(self: *Rp2350, cycle: u64) void {
        self.samplePins(cycle / cycles_per_us);
        // (PIO's state machines waiting on a pin look again)
        self.pios.wake();
    }

    /// Drives `mask`'s pins from outside to `levels` (as a button or switch on them would), and
    /// lets go of the others.
    pub fn driveInputs(self: *Rp2350, mask: u64, levels: u64) void {
        if (mask == self.gpio_ext_mask and levels & mask == self.gpio_ext & self.gpio_ext_mask) return;
        self.gpio_ext_mask = mask;
        self.gpio_ext = levels & mask;
        self.pins_dirty = true;
        self.update();
    }

    /// Logs the SIO's outputs' changes (not PIO's, which may change millions of times a second).
    fn reportPins(self: *Rp2350, now: u64) void {
        self.pinMasks();
        const driven = self.sio_pins & self.gpio_oe;
        const levels = self.gpio_out & driven;
        const changed = ((levels ^ self.pins_reported) & driven) | (driven & ~self.pins_known);
        if (changed == 0) return;
        for (0..num_gpios) |pin| {
            const bit = @as(u64, 1) << @intCast(pin);
            if (changed & bit == 0) continue;
            self.print("[{d}.{d:0>3} ms] GP{d} = {d}\n", .{ now / 1000, now % 1000, pin, @intFromBool(levels & bit != 0) });
        }
        self.pins_reported = levels;
        self.pins_known = driven;
    }

    fn print(self: *Rp2350, comptime fmt: []const u8, args: anytype) void {
        if (self.log) |w| {
            w.print(fmt, args) catch {};
            w.flush() catch {};
        } else std.debug.print(fmt, args);
    }

    // ---- I2C and SPI devices ------------------------------------------------------------------

    pub const AttachedI2c = struct { device: i2c_bus.Device, sda: u6 };
    pub const AttachedSpi = struct { device: spi_bus.Device, sck: u6, cs: u6, selected: bool = false };

    /// Puts an I2C device on the bus at pin `sda` (with SCL on the next pin).
    pub fn attachI2c(self: *Rp2350, device: i2c_bus.Device, sda: u6) !void {
        if (self.i2c_device_count == self.i2c_devices.len) return error.TooManyDevices;
        self.i2c_devices[self.i2c_device_count] = .{ .device = device, .sda = sda };
        self.i2c_device_count += 1;
    }

    /// Puts an SPI device on the bus at pin `sck`, selected by pin `cs` (low).
    pub fn attachSpi(self: *Rp2350, device: spi_bus.Device, sck: u6, cs: u6) !void {
        if (self.spi_device_count == self.spi_devices.len) return error.TooManyDevices;
        self.spi_devices[self.spi_device_count] = .{ .device = device, .sck = sck, .cs = cs };
        self.spi_device_count += 1;
    }

    /// Whether pins `a` and `b` are joined: the same pin, or wired together.
    fn joined(self: *const Rp2350, a: u6, b: u6) bool {
        if (a == b) return true;
        for (self.wires[0..self.wire_count]) |w| {
            if ((w[0] == a and w[1] == b) or (w[0] == b and w[1] == a)) return true;
        }
        return false;
    }

    /// Whether pin `pin` is joined to one of `pins`.
    fn joinedAny(self: *const Rp2350, pin: u6, pins: u64) bool {
        var m = pins;
        while (m != 0) {
            const p: u6 = @intCast(@ctz(m));
            m &= m - 1;
            if (self.joined(pin, p)) return true;
        }
        return false;
    }

    /// For I2C: the device on instance `instance`'s bus that ACKs `addr` (an attached device, or
    /// the other controller as a slave, wired to it).
    pub fn i2cFind(self: *Rp2350, instance: u1, addr: u7) ?i2c_bus.Device {
        self.pinMasks();
        const sda = self.i2c_sda[instance];
        if (sda == 0) return null;
        for (self.i2c_devices[0..self.i2c_device_count]) |d| {
            if (self.joinedAny(d.sda, sda) and d.device.acks(addr)) return d.device;
        }
        const other = &self.i2c[instance ^ 1];
        var m = self.i2c_sda[instance ^ 1];
        while (m != 0) {
            const p: u6 = @intCast(@ctz(m));
            m &= m - 1;
            if (self.joinedAny(p, sda) and other.i2cAcks(addr)) return i2c_bus.Device.of(i2c_mod.I2c, other);
        }
        return null;
    }

    /// Tells SPI devices their chip selects' levels, where they changed.
    fn spiSelects(self: *Rp2350) void {
        if (self.spi_device_count == 0) return;
        const levels = self.pinLevels();
        for (self.spi_devices[0..self.spi_device_count]) |*d| {
            const sel = levels & (@as(u64, 1) << d.cs) == 0;
            if (sel == d.selected) continue;
            d.selected = sel;
            d.device.select(sel);
        }
    }

    /// For SPI: a frame sent by instance `instance`: what comes back, from a selected device on
    /// its bus, else the RX pin (where a wire joins it to TX, what went out).
    pub fn spiTransfer(self: *Rp2350, instance: u1, out: u16, n: u5) u16 {
        self.pinMasks();
        self.spiSelects();
        const l = self.spi_lines[instance];
        for (self.spi_devices[0..self.spi_device_count]) |d| {
            if (d.selected and self.joinedAny(d.sck, l[@backingInt(spi_mod.Line.sck)])) return d.device.transfer(out, n);
        }
        var rx = l[@backingInt(spi_mod.Line.rx)];
        while (rx != 0) {
            const p: u6 = @intCast(@ctz(rx));
            rx &= rx - 1;
            if (self.joinedAny(p, l[@backingInt(spi_mod.Line.tx)])) return out;
            return if (self.pinLevels() & (@as(u64, 1) << p) != 0) 0xffff else 0;
        }
        return 0;
    }

    // ---- DMA ----------------------------------------------------------------------------------

    /// The DMA's reads and writes (`size`: log2 of the bytes). It is not connected to SIO.
    pub fn dmaRead(self: *Rp2350, addr: u32, size: u2) error{BusFault}!u32 {
        if (addr >= 0xd000_0000) return error.BusFault;
        return switch (size) {
            0 => try self.read8(0, addr),
            1 => try self.read16(0, addr),
            else => try self.read32(0, addr),
        };
    }

    pub fn dmaWrite(self: *Rp2350, addr: u32, size: u2, v: u32) error{BusFault}!void {
        if (addr >= 0xd000_0000) return error.BusFault;
        switch (size) {
            0 => try self.write8(0, addr, @truncate(v)),
            1 => try self.write16(0, addr, @truncate(v)),
            else => try self.write32(0, addr, v),
        }
    }

    /// DMA made a transfer that DREQ `n` paced.
    pub fn dmaTransferred(self: *Rp2350, n: u6) void {
        if (n >= pwm_mod.first_dreq and n < pwm_mod.first_dreq + pwm_mod.num_slices) self.pwm.dreqTaken(n - pwm_mod.first_dreq);
    }

    /// Whether DREQ `n`'s peripheral can take another transfer (or has data for one) now.
    pub fn dmaDreq(self: *const Rp2350, n: u6) bool {
        return switch (n) {
            0...23 => {
                const sm = &self.pios.blocks[n / 8].sms[n % 4];
                return if (n % 8 < 4) !sm.tx.full() else !sm.rx.empty();
            },
            28, 30 => true, // a UART's TX (which sends at once)
            pwm_mod.first_dreq...pwm_mod.first_dreq + pwm_mod.num_slices - 1 => self.pwm.dreq(n - pwm_mod.first_dreq),
            adc_mod.dreq => self.adc.dreqReady(),
            spi_mod.first_dreq...spi_mod.first_dreq + 3 => blk: {
                const c = &self.spi[(n - spi_mod.first_dreq) / 2];
                break :blk if (n % 2 == 0) c.txDreq() else c.rxDreq();
            },
            i2c_mod.first_dreq...i2c_mod.first_dreq + 3 => blk: {
                const c = &self.i2c[(n - i2c_mod.first_dreq) / 2];
                break :blk if (n % 2 == 0) c.txDreq() else c.rxDreq();
            },
            29 => self.uart0.rxSpace() < 64,
            31 => self.uart1.rxSpace() < 64,
            else => false,
        };
    }

    // ---- The bus ------------------------------------------------------------------------------

    pub fn read8(self: *Rp2350, core: u1, addr: u32) error{BusFault}!u8 {
        if (self.memory(addr, 1)) |m| return m[0];
        const w = try self.readReg(core, addr & ~@as(u32, 3));
        return @truncate(w >> @intCast((addr & 3) * 8));
    }

    pub fn read16(self: *Rp2350, core: u1, addr: u32) error{BusFault}!u16 {
        if (self.memory(addr, 2)) |m| return std.mem.readInt(u16, m[0..2], .little);
        const w = try self.readReg(core, addr & ~@as(u32, 3));
        return @truncate(w >> @intCast((addr & 2) * 8));
    }

    pub fn read32(self: *Rp2350, core: u1, addr: u32) error{BusFault}!u32 {
        if (self.memory(addr, 4)) |m| return std.mem.readInt(u32, m[0..4], .little);
        return self.readReg(core, addr);
    }

    /// A write by one core clears the other's exclusive monitor, if it marks the same place (as
    /// the bus's global monitor would, so that its store exclusive fails).
    inline fn breakExclusive(self: *Rp2350, core: u1, addr: u32) void {
        const other = &self.cores[core ^ 1];
        if (other.exclusive) |a| {
            if ((a ^ addr) & ~@as(u32, 3) == 0) other.exclusive = null;
        }
    }

    pub fn write8(self: *Rp2350, core: u1, addr: u32, v: u8) error{BusFault}!void {
        self.breakExclusive(core, addr);
        if (self.writableMemory(addr, 1)) |m| {
            m[0] = v;
            return;
        }
        // Narrow writes to registers are replicated across the word
        return self.writeReg(core, addr & ~@as(u32, 3), @as(u32, v) * 0x0101_0101);
    }

    pub fn write16(self: *Rp2350, core: u1, addr: u32, v: u16) error{BusFault}!void {
        self.breakExclusive(core, addr);
        if (self.writableMemory(addr, 2)) |m| {
            std.mem.writeInt(u16, m[0..2], v, .little);
            return;
        }
        return self.writeReg(core, addr & ~@as(u32, 3), @as(u32, v) * 0x0001_0001);
    }

    pub fn write32(self: *Rp2350, core: u1, addr: u32, v: u32) error{BusFault}!void {
        self.breakExclusive(core, addr);
        if (self.writableMemory(addr, 4)) |m| {
            std.mem.writeInt(u32, m[0..4], v, .little);
            return;
        }
        return self.writeReg(core, addr, v);
    }

    /// The bytes at `addr` if it is memory (ROM, flash, SRAM).
    fn memory(self: *Rp2350, addr: u32, n: u32) ?[]u8 {
        if (addr < rom_size) return self.rom[addr..][0..n];
        if (addr >= 0x1000_0000 and addr < 0x2000_0000) {
            if (addr >= xip_sram_base and addr < xip_sram_base + self.xip_sram.len) return self.xip_sram[addr - xip_sram_base ..][0..n];
            // The cached and uncached windows onto flash
            const off = addr & 0x03ff_ffff;
            if (addr >> 26 != 0x10 >> 2 and addr >> 26 != 0x14 >> 2 and addr >> 26 != 0x1c >> 2) return null;
            if (off + n <= self.flash.len) return self.flash[off..][0..n];
            return null;
        }
        return self.writableMemory(addr, n);
    }

    fn writableMemory(self: *Rp2350, addr: u32, n: u32) ?[]u8 {
        if (addr >= usb_mod.dpram_base and addr - usb_mod.dpram_base + n <= usb_mod.dpram_size) return self.usb.dpram[addr - usb_mod.dpram_base ..][0..n];
        if (addr >= sram_base and addr - sram_base + n <= self.sram.len) return self.sram[addr - sram_base ..][0..n];
        if (addr >= xip_sram_base and addr - xip_sram_base + n <= self.xip_sram.len) return self.xip_sram[addr - xip_sram_base ..][0..n];
        return null;
    }

    fn isPeripheral(addr: u32) bool {
        return (addr >= 0x4000_0000 and addr < 0x4018_0000) or (addr >= 0x5000_0000 and addr < 0x5100_0000);
    }

    fn plainBlock(self: *Rp2350, base: u32) *Block {
        const key = base >> 14;
        if (self.plain.get(key)) |b| return b;
        const b = self.gpa.create(Block) catch @panic("out of memory");
        b.* = @splat(0);
        self.plain.put(self.gpa, key, b) catch @panic("out of memory");
        return b;
    }

    fn readReg(self: *Rp2350, core: u1, addr: u32) error{BusFault}!u32 {
        if (addr >= 0xd000_0000 and addr < 0xd000_0200) return self.readSio(core, addr & 0x1ff);
        if (!isPeripheral(addr)) return error.BusFault;
        const base = addr & ~@as(u32, 0x3fff);
        const off = addr & 0xfff;
        return switch (base) {
            0x4000_0000 => switch (off) { // SYSINFO
                0x0 => 0x2000_4927, // RP2350, revision A2
                0x4 => 1, // QFN60: the RP2350A
                0x8 => 2, // an ASIC
                else => 0,
            },
            0x4001_0000 => self.readClocks(off),
            0x4002_0000 => switch (off) { // RESETS
                0x0 => self.resets,
                0x8 => ~self.resets & 0x1fff_ffff, // RESET_DONE
                else => self.plainBlock(base)[off / 4],
            },
            0x4004_8000 => if (off == 0x4) (1 << 31) | (1 << 12) | self.plainBlock(base)[1] else self.plainBlock(base)[off / 4], // XOSC STATUS: stable
            0x4005_0000, 0x4005_8000 => if (off == 0) self.plainBlock(base)[0] | (1 << 31) else self.plainBlock(base)[off / 4], // PLL CS: locked
            0x400e_8000 => if (off == 0x18) (1 << 31) | (1 << 12) else self.plainBlock(base)[off / 4], // ROSC STATUS: stable
            0x400e_0000 => switch (off) {
                0x808 => self.bootlocks,
                0x80c...0x828 => blk: {
                    // Reading a boot lock claims it, as a spinlock does
                    const bit = @as(u8, 1) << @intCast((off - 0x80c) / 4);
                    if (self.bootlocks & bit != 0) break :blk 0;
                    self.bootlocks |= bit;
                    break :blk bit;
                },
                else => self.plainBlock(base)[off / 4],
            },
            0x4002_8000 => self.io_irqs.read(off) orelse self.io_bank0[off / 4],
            pio_mod.bases[0], pio_mod.bases[1], pio_mod.bases[2] => self.pios.read(pioBlock(base), off),
            dma_mod.base => self.dma.read(off),
            adc_mod.base => self.adc.read(off),
            i2c_mod.bases[0] => self.i2c[0].read(off),
            i2c_mod.bases[1] => self.i2c[1].read(off),
            spi_mod.bases[0] => self.spi[0].read(off),
            spi_mod.bases[1] => self.spi[1].read(off),
            pwm_mod.base => self.pwm.read(self.cores[0].cycles, off),
            0x4007_0000 => self.uart0.read32(off),
            0x4007_8000 => self.uart1.read32(off),
            usb_mod.regs_base => self.usb.read32(off),
            0x400b_0000 => self.timers[0].read(off, self.nowUs()),
            0x400b_8000 => self.timers[1].read(off, self.nowUs()),
            else => blk: {
                self.reportOnce(base);
                break :blk self.plainBlock(base)[off / 4];
            },
        };
    }

    fn writeReg(self: *Rp2350, core: u1, addr: u32, v: u32) error{BusFault}!void {
        // Writes to the ROM are ignored (TinyUSB writes EP0's endpoint control, which it has as
        // a null pointer)
        if (addr < rom_size) return;
        // The XIP cache's maintenance operations: there is no cache to maintain
        if (addr >= 0x1800_0000 and addr < 0x1c00_0000) return;
        if (addr >= 0xd000_0000 and addr < 0xd000_0200) return self.writeSio(core, addr & 0x1ff, v);
        if (!isPeripheral(addr)) return error.BusFault;
        const base = addr & ~@as(u32, 0x3fff);
        const off = addr & 0xfff;
        // The atomic aliases: XOR at +0x1000, set at +0x2000, clear at +0x3000
        const alias: u2 = @truncate(addr >> 12);
        const old = if (alias == 0)
            0
        else if (pioBlockOf(base)) |n|
            self.pios.peek(n, off) // (without popping a FIFO)
        else if (base == adc_mod.base)
            self.adc.peek(off)
        else if (base == i2c_mod.bases[0] or base == i2c_mod.bases[1])
            self.i2c[@intFromBool(base == i2c_mod.bases[1])].peek(off)
        else if (base == spi_mod.bases[0] or base == spi_mod.bases[1])
            self.spi[@intFromBool(base == spi_mod.bases[1])].peek(off)
        else
            try self.readReg(core, base | off);
        const val = switch (alias) {
            0 => v,
            1 => old ^ v,
            2 => old | v,
            3 => old & ~v,
        };
        switch (base) {
            0x4001_0000 => self.writeClocks(off, val),
            0x4002_0000 => if (off == 0) {
                self.resets = val & 0x1fff_ffff;
                // Held in reset: I2C0, I2C1, SPI0 and SPI1 are cleared
                for (0..2) |i| {
                    if (self.resets & (@as(u32, 1) << @intCast(4 + i)) != 0) self.i2c[i] = .{ .instance = @intCast(i), .cycle = self.cores[0].cycles };
                    if (self.resets & (@as(u32, 1) << @intCast(18 + i)) != 0) self.spi[i] = .{ .instance = @intCast(i), .cycle = self.cores[0].cycles };
                }
            } else {
                self.plainBlock(base)[off / 4] = val;
            },
            0x4007_0000 => self.writeUart(&self.uart0, off, v, alias),
            0x4007_8000 => self.writeUart(&self.uart1, off, v, alias),
            usb_mod.regs_base => self.usb.write32(off, val, v, alias),
            0x400b_0000 => self.timers[0].write(off, val, v, alias, self.nowUs()),
            0x400b_8000 => self.timers[1].write(off, val, v, alias, self.nowUs()),
            0x4000_0000 => {},
            0x4001_8000 => {
                self.plainBlock(base)[off / 4] = val;
                // FRCE_OFF.PROC1: core 1 is held off, then comes out of reset into the ROM
                if (off == 0x4) {
                    const off1 = val & (1 << 24) != 0;
                    if (self.core1_off and !off1) self.resetCore1(true);
                    self.core1_off = off1;
                }
            },
            0x4002_8000 => {
                if (!self.io_irqs.write(off, val, v, alias)) self.io_bank0[off / 4] = val;
                self.pins_dirty = true;
                self.pin_masks_stale = true;
            },
            0x4003_8000 => {
                self.pads[off / 4] = val;
                self.pins_dirty = true;
                self.pin_masks_stale = true;
            },
            pio_mod.bases[0], pio_mod.bases[1], pio_mod.bases[2] => {
                // Run PIO up to now first, so what is written takes effect from now
                self.catchUp(self.cores[0].cycles);
                self.pios.write(self, pioBlock(base), off, val, v, alias);
                self.pins_dirty = true;
            },
            dma_mod.base => self.dma.write(off, val, v, alias),
            adc_mod.base => self.adc.write(self, self.cores[0].cycles, off, val, v),
            i2c_mod.bases[0], i2c_mod.bases[1] => self.i2c[@intFromBool(base == i2c_mod.bases[1])].write(self, self.cores[0].cycles, off, val),
            spi_mod.bases[0], spi_mod.bases[1] => {
                self.spi[@intFromBool(base == spi_mod.bases[1])].write(self, self.cores[0].cycles, off, val);
                self.pins_dirty = true;
            },
            pwm_mod.base => {
                self.pwm.write(self, self.cores[0].cycles, off, val, v);
                self.pins_dirty = true;
            },
            0x400e_0000 => switch (off) {
                0x80c...0x828 => self.bootlocks &= ~(@as(u8, 1) << @intCast((off - 0x80c) / 4)),
                0x808 => {},
                else => self.plainBlock(base)[off / 4] = val,
            },
            else => {
                self.reportOnce(base);
                self.plainBlock(base)[off / 4] = val;
            },
        }
    }

    fn writeUart(self: *Rp2350, u: *uart.Pl011Uart, off: u32, v: u32, alias: u2) void {
        // What it prints on its UARTs goes to the console, unless its USB serial port is open (where
        // the SDK prints the same)
        if (off == 0 and !self.usb.serialOpen()) self.consoleWrite(&.{@truncate(v)});
        // DR and ICR act on what is written; the others take the alias's result
        if (alias == 0 or off == 0x00 or off == 0x44) {
            u.write32(off, v);
        } else {
            const old = u.read32(off);
            u.write32(off, switch (alias) {
                1 => old ^ v,
                2 => old | v,
                3 => old & ~v,
                0 => v,
            });
        }
    }

    fn pioBlockOf(base: u32) ?usize {
        for (pio_mod.bases, 0..) |b, n| if (b == base) return n;
        return null;
    }

    fn pioBlock(base: u32) usize {
        return pioBlockOf(base).?;
    }

    fn reportOnce(self: *Rp2350, base: u32) void {
        const known = [_]u32{
            0x4000_8000, 0x4001_8000, 0x4002_8000, 0x4003_0000, 0x4003_8000, 0x4004_0000, 0x4006_0000, 0x4006_8000,
            0x400c_8000, 0x400d_0000, 0x400d_8000, 0x400e_0000, 0x4010_0000, 0x4010_8000, 0x4012_0000, 0x4013_0000,
            0x4004_8000, 0x4005_0000, 0x4005_8000, 0x400e_8000,
        };
        for (known) |k| if (k == base) return;
        if (self.reported.contains(base)) return;
        self.reported.put(self.gpa, base, {}) catch {};
        self.print("rp2350: the peripheral at 0x{x:0>8} is not simulated; it keeps what is written\n", .{base});
    }

    fn readClocks(self: *Rp2350, off: u32) u32 {
        if (off < 0x78) {
            const clk = off / 12;
            return switch (off % 12) {
                0 => self.clk_ctrl[clk],
                // SELECTED: the glitchless muxes (clk_ref, clk_sys) say which source they are on
                8 => switch (clk) {
                    4 => @as(u32, 1) << @as(u5, @truncate(self.clk_ctrl[4] & 3)),
                    5 => @as(u32, 1) << @as(u5, @truncate(self.clk_ctrl[5] & 1)),
                    else => 1,
                },
                else => self.plainBlock(0x4001_0000)[off / 4],
            };
        }
        return switch (off) {
            0xa4 => 1 << 4, // FC0_STATUS: DONE
            0xa8 => 12_000 << 5, // FC0_RESULT: 12 MHz, in kHz
            else => self.plainBlock(0x4001_0000)[off / 4],
        };
    }

    fn writeClocks(self: *Rp2350, off: u32, v: u32) void {
        if (off < 0x78 and off % 12 == 0) self.clk_ctrl[off / 12] = v else self.plainBlock(0x4001_0000)[off / 4] = v;
    }

    // ---- SIO ----------------------------------------------------------------------------------

    fn readSio(self: *Rp2350, core: u1, off: u32) u32 {
        return switch (off) {
            0x000 => core, // CPUID
            0x004 => @truncate(self.chipInputs()), // GPIO_IN
            0x008 => @truncate(self.chipInputs() >> 32),
            0x010 => @truncate(self.gpio_out),
            0x014 => @truncate(self.gpio_out >> 32),
            0x030 => @truncate(self.gpio_oe),
            0x034 => @truncate(self.gpio_oe >> 32),
            0x050 => self.fifo[core].status(&self.fifo[core ^ 1]),
            0x058 => self.fifo[core].pop(),
            0x05c => self.spinlocks,
            0x180, 0x184 => self.doorbells[core ^ 1], // DOORBELL_OUT_SET, _CLR
            0x188, 0x18c => self.doorbells[core], // DOORBELL_IN_SET, _CLR
            0x100...0x17c => blk: {
                // Reading a spinlock claims it: its bit if it was free, 0 if not
                const bit = @as(u32, 1) << @intCast((off - 0x100) / 4);
                if (self.spinlocks & bit != 0) break :blk 0;
                self.spinlocks |= bit;
                break :blk bit;
            },
            else => 0,
        };
    }

    fn writeSio(self: *Rp2350, core: u1, off: u32, v: u32) void {
        self.pins_dirty = true;
        const lo = @as(u64, v);
        const hi = @as(u64, v) << 32;
        switch (off) {
            0x010 => self.gpio_out = (self.gpio_out & ~@as(u64, 0xffff_ffff)) | lo,
            0x014 => self.gpio_out = (self.gpio_out & 0xffff_ffff) | hi,
            0x018 => self.gpio_out |= lo,
            0x01c => self.gpio_out |= hi,
            0x020 => self.gpio_out &= ~lo,
            0x024 => self.gpio_out &= ~hi,
            0x028 => self.gpio_out ^= lo,
            0x02c => self.gpio_out ^= hi,
            0x030 => self.gpio_oe = (self.gpio_oe & ~@as(u64, 0xffff_ffff)) | lo,
            0x034 => self.gpio_oe = (self.gpio_oe & 0xffff_ffff) | hi,
            0x038 => self.gpio_oe |= lo,
            0x03c => self.gpio_oe |= hi,
            0x040 => self.gpio_oe &= ~lo,
            0x044 => self.gpio_oe &= ~hi,
            0x048 => self.gpio_oe ^= lo,
            0x04c => self.gpio_oe ^= hi,
            0x050 => self.fifo[core].clearErrors(),
            0x054 => self.fifo[core ^ 1].push(v),
            0x100...0x17c => self.spinlocks &= ~(@as(u32, 1) << @intCast((off - 0x100) / 4)),
            0x180 => self.doorbells[core ^ 1] |= @truncate(v),
            0x184 => self.doorbells[core ^ 1] &= ~@as(u8, @truncate(v)),
            0x188 => self.doorbells[core] |= @truncate(v),
            0x18c => self.doorbells[core] &= ~@as(u8, @truncate(v)),
            else => {},
        }
    }

    // ---- Coprocessors -------------------------------------------------------------------------

    pub fn coprocessor(self: *Rp2350, core: u1, op: m33.CoprocessorOp) error{Undefined}!u64 {
        switch (op.cp) {
            0 => return self.gpioCoprocessor(op),
            4 => return self.dcp[core].execute(op), // the double-precision coprocessor
            else => return error.Undefined,
        }
    }

    /// The GPIO coprocessor: SIO's GPIO registers, without the bus.
    fn gpioCoprocessor(self: *Rp2350, op: m33.CoprocessorOp) error{Undefined}!u64 {
        if (op.kind != .mrc and op.kind != .mrrc) self.pins_dirty = true;
        const oe = op.crm & 4 != 0;
        const reg = if (oe) &self.gpio_oe else &self.gpio_out;
        switch (op.kind) {
            .mrc, .mrrc => {
                const v: u64 = switch (op.crm & 0b1100) {
                    0 => self.gpio_out,
                    4 => self.gpio_oe,
                    8 => self.chipInputs(), // the inputs
                    else => return error.Undefined,
                };
                return if (op.kind == .mrrc) v else if (op.crm & 1 != 0) v >> 32 else v & 0xffff_ffff;
            },
            .mcr => {
                if (op.opc1 < 4) {
                    // A whole word: put, XOR, set, clear
                    const shift: u6 = if (op.crm & 1 != 0) 32 else 0;
                    const mask = @as(u64, 0xffff_ffff) << shift;
                    const v = (op.value & 0xffff_ffff) << shift;
                    apply(reg, op.opc1, mask, v);
                } else {
                    // A pin: XOR, set, clear
                    const bit = @as(u64, 1) << @intCast(op.value & 63);
                    apply(reg, op.opc1 - 4, bit, bit);
                }
            },
            .mcrr => {
                const lo: u32 = @truncate(op.value);
                const hi: u32 = @truncate(op.value >> 32);
                if (op.opc1 < 4) {
                    apply(reg, op.opc1, ~@as(u64, 0), op.value);
                } else if (op.opc1 < 8) {
                    // A pin, by a value: put it, or XOR, set or clear it if the value is set
                    const bit = @as(u64, 1) << @intCast(lo & 63);
                    if (op.opc1 == 4) {
                        apply(reg, 0, bit, if (hi != 0) bit else 0);
                    } else if (hi != 0) {
                        apply(reg, op.opc1 - 4, bit, bit);
                    }
                } else {
                    // An indexed word (a 32-pin bank): put, XOR, set, clear
                    const shift: u6 = if (hi & 1 != 0) 32 else 0;
                    apply(reg, op.opc1 - 8, @as(u64, 0xffff_ffff) << shift, @as(u64, lo) << shift);
                }
            },
            .cdp => return error.Undefined,
        }
        return 0;
    }

    fn apply(reg: *u64, how: u4, mask: u64, v: u64) void {
        reg.* = switch (how) {
            0 => (reg.* & ~mask) | (v & mask),
            1 => reg.* ^ (v & mask),
            2 => reg.* | (v & mask),
            else => reg.* & ~(v & mask),
        };
    }

    pub fn sendEvent(self: *Rp2350, core: u1) void {
        const other = &self.cores[core ^ 1];
        other.event = true;
        if (other.sleep == .wfe) other.sleep = .awake;
    }

    // ---- The boot ROM -------------------------------------------------------------------------

    const rom_lookup_addr = 0x100;
    const rom_stubs_addr = 0x200;
    /// Where the ROM keeps a pointer to the flash's FLASH_DEVINFO (in BOOTRAM, at `flash_devinfo_addr`).
    const rom_devinfo_ptr_addr = 0x180;
    const flash_devinfo_addr = 0x400e_0100;

    fn buildRom(self: *Rp2350) void {
        const rom = &self.rom;
        std.mem.writeInt(u32, rom[0..4], sram_base + sram_size, .little);
        rom[0x10] = 'M';
        rom[0x11] = 'u';
        rom[0x12] = 2; // RP2350
        rom[0x13] = 2; // ROM version (A2)
        std.mem.writeInt(u16, rom[0x16..0x18], rom_lookup_addr | 1, .little);
        // rom_table_lookup: UDF #0; BX LR
        std.mem.writeInt(u16, rom[rom_lookup_addr..][0..2], 0xde00, .little);
        std.mem.writeInt(u16, rom[rom_lookup_addr + 2 ..][0..2], 0x4770, .little);
        // A stub a function: UDF #(1 + n); BX LR
        for (0..self.rom_codes.len) |n| {
            const at = rom_stubs_addr + n * 4;
            std.mem.writeInt(u16, rom[at..][0..2], 0xde00 | @as(u16, @intCast(n + 1)), .little);
            std.mem.writeInt(u16, rom[at + 2 ..][0..2], 0x4770, .little);
        }
        std.mem.writeInt(u32, rom[rom_devinfo_ptr_addr..][0..4], flash_devinfo_addr, .little);
        // Core 1 waits here until it is launched: UDF #core1_wait_call (r0 is 0 until it is,
        // then its entry); CMP r0, #0; BEQ back; BX r0
        const wait = rom[core1_wait_addr..];
        std.mem.writeInt(u16, wait[0..2], 0xde00 | @as(u16, core1_wait_call), .little);
        std.mem.writeInt(u16, wait[2..4], 0x2800, .little);
        std.mem.writeInt(u16, wait[4..6], 0xd0fc, .little);
        std.mem.writeInt(u16, wait[6..8], 0x4700, .little);
    }

    const core1_wait_addr = 0x80;
    const core1_wait_call = 0xc1;

    /// Core 1's ROM, waiting to be launched: it echoes what core 0 sends it through the FIFO,
    /// until it has had 0, 0, 1, then the vector table, stack pointer and entry point. It
    /// leaves r0 with the entry point once it has them all (or sleeps until an event if it
    /// has nothing to do, with r0 0).
    fn core1Wait(self: *Rp2350, core: *Core) void {
        core.r[0] = 0;
        const in = &self.fifo[1];
        const out = &self.fifo[0];
        if (self.core1_announce) {
            // Out of reset: it drains its FIFO, and tells core 0 with a 0
            while (in.count != 0) _ = in.pop();
            if (out.count == 4) return self.core1Sleep(core);
            out.push(0);
            self.sendEvent(1);
            self.core1_announce = false;
            return;
        }
        if (in.count == 0 or out.count == 4) return self.core1Sleep(core);
        const cmd = in.pop();
        out.push(cmd);
        self.sendEvent(1);
        const expected = [3]u32{ 0, 0, 1 };
        if (self.core1_seq < 3) {
            if (cmd == expected[self.core1_seq]) {
                self.core1_seq += 1;
            } else {
                self.core1_seq = @intFromBool(cmd == 0);
            }
            return;
        }
        self.core1_launch[self.core1_seq - 3] = cmd;
        self.core1_seq += 1;
        if (self.core1_seq < 6) return;
        // Launched: its vector table and stack, and back to waiting if its entry returns
        self.core1_seq = 0;
        core.vtor = self.core1_launch[0] & 0xffff_ff80;
        core.msp = self.core1_launch[1];
        core.r[13] = core.msp;
        core.r[14] = core1_wait_addr | 1;
        core.r[0] = self.core1_launch[2] | 1;
    }

    /// WFE, for core 1's ROM.
    fn core1Sleep(_: *Rp2350, core: *Core) void {
        if (core.event) core.event = false else core.sleep = .wfe;
    }

    /// Runs a stand-in ROM function, from its `UDF`.
    pub fn hostCall(self: *Rp2350, core: *Core, imm: u8) bool {
        if (core.r[15] >= rom_size) return false;
        if (imm == core1_wait_call) {
            if (core.core_id != 1) return false;
            self.core1Wait(core);
            return true;
        }
        if (imm > self.rom_codes.len) return false;
        if (imm == 0) {
            // rom_table_lookup(code, mask): a stub for each function; no data
            const code: u16 = @truncate(core.r[0]);
            const mask = core.r[1];
            if (mask & 0x40 != 0) {
                if (code == 'F' | 'D' << 8) {
                    core.r[0] = rom_devinfo_ptr_addr; // FLASH_DEVINFO16_PTR
                    return true;
                }
                self.print("rp2350: ROM data '{c}{c}' is not simulated\n", .{ @as(u8, @truncate(code)), @as(u8, @truncate(code >> 8)) });
                core.r[0] = 0;
                return true;
            }
            const n = for (self.rom_codes[0..self.rom_code_count], 0..) |c, i| {
                if (c == code) break i;
            } else blk: {
                if (self.rom_code_count == self.rom_codes.len) {
                    core.r[0] = 0;
                    return true;
                }
                self.rom_codes[self.rom_code_count] = code;
                self.rom_code_count += 1;
                break :blk self.rom_code_count - 1;
            };
            core.r[0] = rom_stubs_addr + @as(u32, @intCast(n)) * 4 + 1;
            return true;
        }
        const code = self.rom_codes[imm - 1];
        core.r[0] = self.romFunction(core, code);
        return true;
    }

    /// The flash from `offset` for `count` bytes, if it is all there.
    fn flashRange(self: *Rp2350, offset: u32, count: u32) ?[]u8 {
        const off = offset & 0x00ff_ffff;
        if (off > self.flash.len or count > self.flash.len - off) return null;
        return self.flash[off..][0..count];
    }

    fn romFunction(self: *Rp2350, core: *Core, code: u16) u32 {
        const c1: u8 = @truncate(code);
        const c2: u8 = @truncate(code >> 8);
        switch (code) {
            'S' | 'R' << 8 => return 0, // bootrom_state_reset
            'F' | 'C' << 8, 'I' | 'F' << 8, 'E' | 'X' << 8, 'C' | 'X' << 8 => return 0, // flash XIP set up
            'R' | 'E' << 8 => {
                // flash_range_erase(offset, count, block size, command): erased flash is all 1s
                const range = self.flashRange(core.r[0], core.r[1]) orelse return 0;
                @memset(range, 0xff);
                self.flash_written = true;
                return 0;
            },
            'R' | 'P' << 8 => {
                // flash_range_program(offset, data, count): programming only clears bits
                const range = self.flashRange(core.r[0], core.r[2]) orelse return 0;
                for (range, 0..) |*b, i| b.* &= (self.read8(0, core.r[1] +% @as(u32, @intCast(i))) catch 0xff);
                self.flash_written = true;
                return 0;
            },
            'G' | 'S' << 8 => {
                // get_sys_info(out, words, flags): the chip's information (SYS_INFO_CHIP_INFO)
                const out = core.r[0];
                if (core.r[2] & 1 == 0 or core.r[1] < 4) return 0;
                const words = [4]u32{ 1, 1, chip_id_lo, chip_id_hi }; // what it gives, the package, the chip's ID
                for (words, 0..) |w, i| self.write32(0, out + @as(u32, @intCast(i)) * 4, w) catch return @bitCast(@as(i32, -4));
                return 4;
            },
            else => {
                self.print("rp2350: ROM function '{c}{c}' is not simulated\n", .{ c1, c2 });
                return @bitCast(@as(i32, -4)); // BOOTROM_ERROR_NOT_PERMITTED
            },
        }
    }
};

/// What the Pico prints, on its UARTs and its USB serial port: on stdout, or kept for a window
/// to show (`captureConsole`).
pub const Console = struct {
    to_stdout: bool = true,
    out: std.ArrayListUnmanaged(u8) = .empty,

    /// The most kept, before the oldest goes.
    const max_kept = 1024 * 1024;

    pub fn write(self: *Console, gpa: std.mem.Allocator, bytes: []const u8) void {
        if (self.to_stdout) return host_posix.writeStdout(bytes);
        if (self.out.items.len + bytes.len > max_kept) self.out.clearRetainingCapacity();
        self.out.appendSlice(gpa, bytes) catch {};
    }

    /// Takes what has been printed since it was last taken (to free, with `gpa`).
    pub fn take(self: *Console, gpa: std.mem.Allocator) []u8 {
        return self.out.toOwnedSlice(gpa) catch &.{};
    }
};

/// A 64-bit microsecond timer (TIMER0, TIMER1) with four alarms.
pub const Timer = struct {
    latched_high: u32 = 0,
    alarm: [4]u32 = @splat(0),
    armed: u32 = 0,
    intr: u32 = 0,
    inte: u32 = 0,
    intf: u32 = 0,
    paused: bool = false,

    fn read(self: *Timer, off: u32, now: u64) u32 {
        return switch (off) {
            0x08 => self.latched_high,
            0x0c => blk: {
                self.latched_high = @truncate(now >> 32);
                break :blk @truncate(now);
            },
            0x10, 0x14, 0x18, 0x1c => self.alarm[(off - 0x10) / 4],
            0x20 => self.armed,
            0x24 => @truncate(now >> 32),
            0x28 => @truncate(now),
            0x30 => @intFromBool(self.paused),
            0x3c => self.intr,
            0x40 => self.inte,
            0x44 => self.intf,
            0x48 => (self.intr | self.intf) & self.inte,
            else => 0,
        };
    }

    fn write(self: *Timer, off: u32, val: u32, raw: u32, alias: u2, now: u64) void {
        switch (off) {
            0x10, 0x14, 0x18, 0x1c => {
                const i = (off - 0x10) / 4;
                self.alarm[i] = val;
                self.armed |= @as(u32, 1) << @intCast(i);
                self.fire(now);
            },
            // ARMED and INTR clear the bits written (whatever the alias)
            0x20 => self.armed &= ~(if (alias == 3) raw else val),
            0x3c => self.intr &= ~(if (alias == 3) raw else val),
            0x30 => self.paused = val & 1 != 0,
            0x40 => self.inte = val & 0xf,
            0x44 => self.intf = val & 0xf,
            else => {},
        }
    }

    /// Fires the armed alarms whose time has come (an alarm compares the low 32 bits).
    fn fire(self: *Timer, now: u64) void {
        if (self.armed == 0) return;
        for (0..4) |i| {
            const bit = @as(u32, 1) << @intCast(i);
            if (self.armed & bit == 0) continue;
            if (@as(i32, @bitCast(@as(u32, @truncate(now)) -% self.alarm[i])) >= 0) {
                self.armed &= ~bit;
                self.intr |= bit;
            }
        }
    }
};

/// One direction of SIO's inter-core FIFO: words for a core.
pub const Fifo = struct {
    words: [4]u32 = @splat(0),
    head: u2 = 0,
    count: u3 = 0,
    overflow: bool = false,
    underflow: bool = false,

    fn push(self: *Fifo, v: u32) void {
        if (self.count == 4) {
            self.overflow = true;
            return;
        }
        self.words[self.head +% @as(u2, @truncate(self.count))] = v;
        self.count += 1;
    }

    fn pop(self: *Fifo) u32 {
        if (self.count == 0) {
            self.underflow = true;
            return 0;
        }
        const v = self.words[self.head];
        self.head +%= 1;
        self.count -= 1;
        return v;
    }

    /// FIFO_ST for the core that reads `self` and writes `out`.
    fn status(self: *const Fifo, out: *const Fifo) u32 {
        var v: u32 = 0;
        if (self.count != 0) v |= 1; // VLD
        if (out.count != 4) v |= 2; // RDY
        if (out.overflow) v |= 4; // WOF
        if (self.underflow) v |= 8; // ROE
        return v;
    }

    fn clearErrors(self: *Fifo) void {
        self.underflow = false;
        self.overflow = false;
    }
};

test "firmware in flash drives a pin through SIO, and reads it back" {
    // The vector table, then: GPIO25_CTRL = SIO; OE_SET, OUT_SET = 1 << 25; r1 = GPIO_IN; BKPT
    const hex = "0020082009000010054a052313604ff050400121490681638161416800be0000cc800240";
    var image: [hex.len / 2]u8 = undefined;
    _ = try std.fmt.hexToBytes(&image, hex);
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    var log_buf: [256]u8 = undefined;
    var log: std.Io.Writer = .fixed(&log_buf);
    chip.log = &log;
    @memcpy(chip.flash[0..image.len], &image);
    chip.pads[1 + 25] = pad_ie; // its input enabled, as gpio_init does
    chip.boot();
    for (0..100) |_| {
        chip.step();
        if (chip.cores[0].halted != null) break;
    }
    try std.testing.expectEqual(Core.Halt.breakpoint, chip.cores[0].halted.?);
    try std.testing.expectEqual(@as(u32, 1 << 25), chip.cores[0].r[1] & (1 << 25));
    try std.testing.expectEqualStrings("[0.000 ms] GP25 = 0\n[0.000 ms] GP25 = 1\n", log.buffered());
}

test "core 1 is launched through the FIFO, as the ROM does" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    // Core 0's vector table and code: WFI; B . (the test plays core 0, through SIO)
    std.mem.writeInt(u32, chip.flash[0..4], 0x2008_2000, .little);
    std.mem.writeInt(u32, chip.flash[4..8], flash_base + 9, .little);
    std.mem.writeInt(u32, chip.flash[8..12], 0xe7fd_bf30, .little);
    // Core 1's entry: BKPT
    std.mem.writeInt(u16, chip.sram[0x100..0x102], 0xbe00, .little);
    chip.boot();

    const fifo_st = 0xd000_0050;
    const fifo_wr = 0xd000_0054;
    const fifo_rd = 0xd000_0058;
    // Out of reset (PSM), core 1 tells core 0 with a 0
    try chip.write32(0, 0x4001_8004, 1 << 24);
    try chip.write32(0, 0x4001_8004, 0);
    for (0..20) |_| chip.step();
    try std.testing.expectEqual(@as(u32, 1), try chip.read32(0, fifo_st) & 1);
    try std.testing.expectEqual(@as(u32, 0), try chip.read32(0, fifo_rd));

    // The launch sequence: each word is echoed back
    const seq = [_]u32{ 0, 0, 1, sram_base + 0x200, sram_base + 0x1000, sram_base + 0x101 };
    for (seq) |cmd| {
        try chip.write32(0, fifo_wr, cmd);
        chip.sendEvent(0);
        for (0..20) |_| chip.step();
        try std.testing.expectEqual(cmd, try chip.read32(0, fifo_rd));
    }
    for (0..20) |_| chip.step();
    const c1 = &chip.cores[1];
    try std.testing.expectEqual(Core.Halt.breakpoint, c1.halted.?);
    try std.testing.expectEqual(sram_base + 0x100, c1.r[15]);
    try std.testing.expectEqual(sram_base + 0x1000, c1.r[13]);
    try std.testing.expectEqual(sram_base + 0x200, c1.vtor);
    try std.testing.expectEqual(@as(u32, 1), try chip.read32(1, 0xd000_0000)); // CPUID
}

test "a core spinning on a branch to itself is idle, until an interrupt is pending" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();
    std.mem.writeInt(u16, chip.sram[0..2], 0xe7fe, .little); // B .
    const core = &chip.cores[0];
    core.r[15] = sram_base;
    for (0..10) |_| chip.step(); // (core 1 goes to sleep in the ROM)
    try std.testing.expectEqual(sram_base, core.r[15]);
    try std.testing.expect(chip.idle());
    core.irq_enabled = 1;
    core.irq_level = 1;
    core.irq_pending = 1;
    try std.testing.expect(!chip.idle());
}

test "a doorbell rings the other core, and a store breaks its exclusive" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    try chip.write32(0, 0xd000_0180, 0x4); // DOORBELL_OUT_SET
    chip.update();
    try std.testing.expectEqual(@as(u32, 0x4), try chip.read32(1, 0xd000_018c));
    try std.testing.expect(chip.cores[1].irq_level & (1 << Rp2350.sio_irq_bell) != 0);
    try std.testing.expect(chip.cores[0].irq_level & (1 << Rp2350.sio_irq_bell) == 0);
    try chip.write32(1, 0xd000_018c, 0x4); // DOORBELL_IN_CLR
    chip.update();
    try std.testing.expect(chip.cores[1].irq_level & (1 << Rp2350.sio_irq_bell) == 0);

    chip.cores[1].exclusive = sram_base + 0x40;
    try chip.write8(1, sram_base + 0x40, 1); // its own store leaves it
    try std.testing.expect(chip.cores[1].exclusive != null);
    try chip.write8(0, sram_base + 0x41, 1);
    try std.testing.expect(chip.cores[1].exclusive == null);
}

test "a timer alarm fires its interrupt when its time comes" {
    var t: Timer = .{};
    t.write(0x40, 1, 1, 0, 0); // INTE: alarm 0
    t.write(0x10, 100, 100, 0, 0); // ALARM0 at 100 us
    t.fire(99);
    try std.testing.expectEqual(@as(u32, 0), t.intr);
    t.fire(100);
    try std.testing.expectEqual(@as(u32, 1), t.read(0x48, 100));
    try std.testing.expectEqual(@as(u32, 0), t.armed);
    t.write(0x3c, 1, 1, 0, 100); // clear it
    try std.testing.expectEqual(@as(u32, 0), t.intr);
}
