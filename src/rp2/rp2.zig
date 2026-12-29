//! The RP2350: two Cortex-M33 cores (`cpu/cortex_m.zig`) and the chip around them, the bus the
//! cores see. Its peripherals are modelled as far as the Pico SDK needs them; the others keep
//! what is written to them, as plain registers, so code that only sets them up still runs.
//!
//! The boot ROM is a stand-in: its table lookup gives functions that trap back into the chip
//! (`UDF`, see `hostCall`), which runs them here.

const std = @import("std");
const m33 = @import("../cpu/cortex_m.zig");
const h3 = @import("../cpu/hazard3.zig");
const uart_mod = @import("uart.zig");
const uart_bus = @import("../devices/uart_bus.zig");
const uf2 = @import("uf2.zig");
const usb_mod = @import("usb.zig");
const io_bank0 = @import("io_bank0.zig");
const Dcp = @import("dcp.zig").Dcp;
const pio_mod = @import("pio.zig");
const dma_mod = @import("dma.zig");
const pwm_mod = @import("pwm.zig");
const adc_mod = @import("adc.zig");
pub const sensorMillivolts = adc_mod.sensorMillivolts;
const i2c_mod = @import("i2c.zig");
const spi_mod = @import("spi.zig");
const bus_log = @import("../devices/bus_log.zig");
const Interp = @import("interp.zig").Interp;
const Rtc = @import("rtc.zig").Rtc;
const trng_mod = @import("trng.zig");
const hstx_mod = @import("hstx.zig");
pub const Gspi = @import("../devices/cyw43_gspi.zig").Gspi;
const rom_float = @import("rom_float.zig");
pub const i2c_bus = @import("../devices/i2c_bus.zig");
pub const spi_bus = @import("../devices/spi_bus.zig");
pub const analog_pin = @import("../devices/analog_pin.zig");
pub const pin_watch = @import("../devices/pin_watch.zig");
const host_posix = @import("../host/posix.zig");
const SignalTrace = @import("../ui/signal_trace.zig").SignalTrace;

/// The boards with these chips: the Pico and Pico W (an RP2040), and the Pico 2 and Pico 2 W
/// (an RP2350).
pub const Board = enum {
    pico,
    pico_w,
    pico_2,
    pico_2_w,

    pub fn model(self: Board) Model {
        return switch (self) {
            .pico, .pico_w => .rp2040,
            .pico_2, .pico_2_w => .rp2350,
        };
    }

    /// Its flash: 2 MB on the Pico and Pico W, 4 MB on the Pico 2 and Pico 2 W.
    pub fn flashSize(self: Board) usize {
        return switch (self) {
            .pico, .pico_w => 2 * 1024 * 1024,
            .pico_2, .pico_2_w => 4 * 1024 * 1024,
        };
    }

    pub fn name(self: Board) []const u8 {
        return switch (self) {
            .pico => "Pico",
            .pico_w => "Pico W",
            .pico_2 => "Pico 2",
            .pico_2_w => "Pico 2 W",
        };
    }

    /// The GPIOs on its header: GP0 to GP22 and GP26 to GP28, on all four. (GP23, 24, 25 and
    /// 29 are the board's own: its power supply's, the LED and VBUS and VSYS sense; or on the W
    /// boards, the CYW43439's.)
    pub const header_pins: u64 = 0x7f_ffff | 0x7 << 26;

    /// The header pin (1 to 40) a GPIO is on, if it is on the header (the same on all four).
    pub fn headerPin(gpio: u6) ?u8 {
        const pins = [_]u8{ 1, 2, 4, 5, 6, 7, 9, 10, 11, 12, 14, 15, 16, 17, 19, 20, 21, 22, 24, 25, 26, 27, 29, 0, 0, 0, 31, 32, 34 };
        if (gpio >= pins.len or pins[gpio] == 0) return null;
        return pins[gpio];
    }

    /// Where its LED is in the pins' trace: GP25's; or on the W boards, whose LED is the
    /// CYW43439's (on none of the RP2040's or RP2350's GPIOs), `wlan_led_signal`.
    pub fn ledSignal(self: Board) u6 {
        return if (self.hasWlan()) wlan_led_signal else 25;
    }

    /// The W boards' LED, in the pins' trace (past the GPIOs).
    pub const wlan_led_signal: u6 = 63;

    /// Whether it has a CYW43439 (Wi-Fi, and its LED), on gSPI (on the same pins on both).
    pub fn hasWlan(self: Board) bool {
        return self == .pico_w or self == .pico_2_w;
    }

    /// The Pico W's (and Pico 2 W's) Wi-Fi MAC address unless it is set (Raspberry Pi's 28:cd:c1,
    /// from the default chip ID).
    pub fn wlanMac() [6]u8 {
        return .{ 0x28, 0xcd, 0xc1, @truncate(default_unique_id >> 16), @truncate(default_unique_id >> 8), @truncate(default_unique_id) };
    }

    /// The board by its name (a `BoardModel`'s), if it is one of these.
    pub fn fromName(s: []const u8) ?Board {
        return std.meta.stringToEnum(Board, s);
    }
};

/// The Pico's and Pico 2's VSYS on USB power (VBUS, less its Schottky diode's drop), which it divides by 3 on
/// to GPIO29 (ADC3).
pub const pico_vsys_mv = 4700;
/// The Pico's 3.3 V supply (and the ADC's reference, ADC_VREF, from it).
const pico_3v3_mv = 3300;

/// Writes a UF2 file's blocks for an RP2350's Arm cores into `flash` (as the boot ROM does with
/// a file copied to its USB drive). How many bytes it wrote.
pub fn writeUf2(flash: []u8, file: []const u8, model: Model, arch: Arch) uf2.Error!usize {
    var it: uf2.Iterator = .{ .file = file };
    var written: usize = 0;
    while (try it.next()) |b| {
        if (b.family) |f| switch (f) {
            .rp2350_arm_s, .rp2350_arm_ns => if (model != .rp2350 or arch != .arm) continue,
            .rp2350_riscv => if (model != .rp2350 or arch != .riscv) continue,
            .data => if (model != .rp2350) continue,
            .rp2040 => if (model != .rp2040) continue,
            else => continue,
        };
        if (b.address < flash_base or b.address - flash_base + b.data.len > flash.len) continue;
        @memcpy(flash[b.address - flash_base ..][0..b.data.len], b.data);
        written += b.data.len;
    }
    return written;
}

/// Which pair of cores a UF2 file is for, from the families of the blocks it carries: a file
/// built for the RISC-V cores says so on every one of them. Null where it does not say.
pub fn uf2Arch(file: []const u8) ?Arch {
    var it: uf2.Iterator = .{ .file = file };
    var riscv = false;
    while (it.next() catch return null) |b| {
        const f = b.family orelse continue;
        switch (f) {
            .rp2350_arm_s, .rp2350_arm_ns => return .arm, // (an image for both is an Arm one)
            .rp2350_riscv => riscv = true,
            else => {},
        }
    }
    return if (riscv) .riscv else null;
}

/// An RP2350 image tells the boot ROM about itself in a block near its start, which says
/// among other things which of the chip's two pairs of cores it was built for and, where it
/// is not simply the first thing in the image, where it starts.
pub const ImageDef = struct {
    arch: Arch = .arm,
    /// The entry point, from the image's own block; null where it leaves it to the chip (an
    /// Arm image, whose vector table says where it begins).
    entry: ?u32 = null,
};

const picobin_marker_start: u32 = 0xffff_ded3;
const picobin_item_image_type: u8 = 0x42;
const picobin_item_entry_point: u8 = 0x44;
const picobin_item_last: u8 = 0xff;

/// Reads an image's block, which is somewhere in its first few kilobytes. Null where there is
/// none to read, which is every RP2040 image and a hand-written RP2350 one.
pub fn imageDef(flash: []const u8) ?ImageDef {
    const look = @min(flash.len, 4 * 1024);
    var at: usize = 0;
    const start = while (at + 4 <= look) : (at += 4) {
        if (std.mem.readInt(u32, flash[at..][0..4], .little) == picobin_marker_start) break at + 4;
    } else return null;

    var def: ImageDef = .{};
    var found = false;
    var item = start;
    while (item + 4 <= flash.len) {
        const kind = flash[item];
        if (kind == picobin_item_last) break;
        // A item's size is in words: one byte of it, or two where its type says so
        const words: u32 = if (kind & 0x80 != 0)
            std.mem.readInt(u16, flash[item + 1 ..][0..2], .little)
        else
            flash[item + 1];
        if (words == 0) return if (found) def else null;
        switch (kind) {
            picobin_item_image_type => {
                const flags = std.mem.readInt(u16, flash[item + 2 ..][0..2], .little);
                def.arch = if (flags >> 8 & 7 == 1) .riscv else .arm;
                found = true;
            },
            picobin_item_entry_point => if (item + 8 <= flash.len) {
                def.entry = std.mem.readInt(u32, flash[item + 4 ..][0..4], .little);
            },
            else => {},
        }
        item += words * 4;
    }
    return if (found) def else null;
}

/// Which pair of cores the image in `flash` was built for, as far as it says.
pub fn flashArch(flash: []const u8) ?Arch {
    const def = imageDef(flash) orelse return null;
    return def.arch;
}

pub const sram_base = 0x2000_0000;
pub const flash_base = 0x1000_0000;
/// A pin's pad's bits: isolated (the RP2350's), its input enabled, pulled up, pulled down.
const pad_iso: u32 = 0x100;
const pad_ie: u32 = 0x40;
const pad_pue: u32 = 0x8;
const pad_pde: u32 = 0x4;
/// A chip's unique ID, unless it is set (`Chip.setUniqueId`): the SDK's board ID, and its USB
/// serial number, are made from it.
pub const default_unique_id: u64 = 0xfa0c_0001_4b5e_e1c7;

/// The chips: the RP2040 (the Pico's) and the RP2350 (the Pico 2's).
pub const Model = enum { rp2040, rp2350 };

/// What differs between the chips: their cores, memories and pins, where their peripherals
/// are, how many of each they have, and their interrupts' numbers. (Where a peripheral's
/// registers are laid out differently, `Chip` translates them to the RP2350's.)
pub const Layout = struct {
    arch: m33.Arch,
    rom_size: u32,
    sram_size: u32,
    xip_sram_base: u32,
    /// The size of each window onto the flash (cached, uncached, ...), as a mask.
    flash_window_mask: u32,
    num_gpios: u6,
    /// clk_sys as the SDK sets it up.
    cycles_per_us: u32,
    num_pio: usize,
    num_pwm: usize,
    num_dma: usize,
    num_dma_irqs: usize,
    num_timers: usize,
    sysinfo_chip_id: u32,
    sysinfo_package: u32,
    clocks: u32,
    resets: u32,
    psm: u32,
    io_bank0: u32,
    io_qspi: u32,
    pads: u32,
    xosc: u32,
    pll_sys: u32,
    pll_usb: u32,
    rosc: u32,
    /// BOOTRAM (the RP2350's).
    bootram: u32,
    uart: [2]u32,
    spi: [2]u32,
    i2c: [2]u32,
    adc: u32,
    /// The RP2040's RTC (the RP2350 has none).
    rtc: u32,
    /// The RP2350's TRNG (the RP2040 has none), and its bit in RESETS.
    trng: u32,
    reset_trng: ?u5,
    /// The RP2350's HSTX: its registers, and the window its FIFO is written through (the
    /// RP2040 has none of it).
    hstx_ctrl: u32,
    hstx_fifo: u32,
    pwm: u32,
    timers: [2]u32,
    pio: [pio_mod.num_blocks]u32,
    /// The peripherals' address space: 0x4000_0000 up to this.
    apb_end: u32,
    /// The other blocks it has, which are only registers (not reported when used).
    known: []const u32,
    irq: struct {
        timer: u6,
        pwm: u6,
        usb: u6,
        pio: u6,
        dma: u6,
        io_bank0: u6,
        /// SIO's FIFO interrupt: the same number for each core (the RP2350's), or one each
        /// from this (the RP2040's SIO_IRQ_PROC0 and _PROC1).
        sio_fifo: u6,
        sio_fifo_per_core: bool,
        sio_bell: ?u6,
        /// SIO's interrupt for the RISC-V platform timer, which the RP2040 has not got.
        sio_mtimecmp: ?u6,
        spi: u6,
        uart: u6,
        adc: u6,
        i2c: u6,
        /// The RP2040's RTC.
        rtc: u6,
        /// The RP2350's TRNG.
        trng: u6,
    },
    /// RESETS's bits: all of them, and I2C0's, SPI0's and UART0's (the next is the other
    /// instance's).
    resets_mask: u32,
    reset_i2c0: u5,
    reset_spi0: u5,
    reset_uart0: u5,
    /// PSM's bit for core 1.
    psm_proc1: u5,
    /// A pin's pad as it starts.
    pad_reset: u32,
    /// Where GPIO_CTRL's OUTOVER and OEOVER are.
    out_over_shift: u5,
    oe_over_shift: u5,

    /// The DREQs, which come in the same order on both chips: PIO's, SPI's, UART's, PWM's,
    /// I2C's and the ADC's.
    pub fn dreqSpi(self: Layout) u6 {
        return @intCast(self.num_pio * 8);
    }
    pub fn dreqUart(self: Layout) u6 {
        return self.dreqSpi() + 4;
    }
    pub fn dreqPwm(self: Layout) u6 {
        return self.dreqUart() + 4;
    }
    pub fn dreqI2c(self: Layout) u6 {
        return self.dreqPwm() + @as(u6, @intCast(self.num_pwm));
    }
    pub fn dreqAdc(self: Layout) u6 {
        return self.dreqI2c() + 4;
    }
};

pub const layouts = struct {
    pub const rp2350: Layout = .{
        .arch = .v8m_main,
        .rom_size = 32 * 1024,
        .sram_size = 520 * 1024,
        .xip_sram_base = 0x13ff_c000,
        .flash_window_mask = 0x03ff_ffff,
        .num_gpios = 48,
        .cycles_per_us = 150,
        .num_pio = 3,
        .num_pwm = 12,
        .num_dma = 16,
        .num_dma_irqs = 4,
        .num_timers = 2,
        .sysinfo_chip_id = 0x2000_4927, // RP2350, revision A2
        .sysinfo_package = 1, // QFN60: the RP2350A
        .clocks = 0x4001_0000,
        .resets = 0x4002_0000,
        .psm = 0x4001_8000,
        .io_bank0 = 0x4002_8000,
        .io_qspi = 0x4003_0000,
        .pads = 0x4003_8000,
        .xosc = 0x4004_8000,
        .pll_sys = 0x4005_0000,
        .pll_usb = 0x4005_8000,
        .rosc = 0x400e_8000,
        .bootram = 0x400e_0000,
        .uart = .{ 0x4007_0000, 0x4007_8000 },
        .spi = spi_mod.bases,
        .i2c = i2c_mod.bases,
        .adc = adc_mod.base,
        .rtc = 0xffff_c000,
        .trng = trng_mod.base,
        .hstx_ctrl = 0x400c_0000,
        .hstx_fifo = 0x5060_0000,
        .reset_trng = 25,
        .pwm = pwm_mod.base,
        .timers = .{ 0x400b_0000, 0x400b_8000 },
        .pio = pio_mod.bases,
        .apb_end = 0x4018_0000,
        .known = &.{
            0x4000_8000, 0x4001_8000, 0x4002_8000, 0x4003_0000, 0x4003_8000, 0x4004_0000, 0x4006_0000, 0x4006_8000,
            0x400c_8000, 0x400d_0000, 0x400d_8000, 0x400e_0000, 0x4010_0000, 0x4010_8000, 0x4012_0000, 0x4013_0000,
            0x4004_8000, 0x4005_0000, 0x4005_8000, 0x400e_8000,
        },
        .irq = .{
            .timer = 0,
            .pwm = pwm_mod.first_irq,
            .usb = usb_mod.irq,
            .pio = pio_mod.first_irq,
            .dma = dma_mod.first_irq,
            .io_bank0 = io_bank0.irq,
            .sio_fifo = 25,
            .sio_fifo_per_core = false,
            .sio_bell = 26,
            .sio_mtimecmp = 29,
            .spi = spi_mod.first_irq,
            .uart = 33,
            .adc = adc_mod.irq,
            .i2c = i2c_mod.first_irq,
            .rtc = 0,
            .trng = trng_mod.irq,
        },
        .resets_mask = 0x1fff_ffff,
        .reset_i2c0 = 4,
        .reset_spi0 = 18,
        .reset_uart0 = 26,
        .psm_proc1 = 24,
        .pad_reset = 0x116, // isolated, its input disabled, pulled down
        .out_over_shift = 12,
        .oe_over_shift = 14,
    };

    pub const rp2040: Layout = .{
        .arch = .v6m,
        .rom_size = 16 * 1024,
        .sram_size = 264 * 1024,
        .xip_sram_base = 0x1500_0000,
        .flash_window_mask = 0x00ff_ffff,
        .num_gpios = 30,
        .cycles_per_us = 125,
        .num_pio = 2,
        .num_pwm = 8,
        .num_dma = 12,
        .num_dma_irqs = 2,
        .num_timers = 1,
        .sysinfo_chip_id = 0x2000_2927, // RP2040, revision B2
        .sysinfo_package = 2, // PLATFORM: an ASIC
        .clocks = 0x4000_8000,
        .resets = 0x4000_c000,
        .psm = 0x4001_0000,
        .io_bank0 = 0x4001_4000,
        .io_qspi = 0x4001_8000,
        .pads = 0x4001_c000,
        .xosc = 0x4002_4000,
        .pll_sys = 0x4002_8000,
        .pll_usb = 0x4002_c000,
        .rosc = 0x4006_0000,
        .bootram = 0xffff_0000, // (none)
        .uart = .{ 0x4003_4000, 0x4003_8000 },
        .spi = .{ 0x4003_c000, 0x4004_0000 },
        .i2c = .{ 0x4004_4000, 0x4004_8000 },
        .adc = 0x4004_c000,
        .rtc = 0x4005_c000,
        .trng = 0xffff_d000,
        .hstx_ctrl = 0xffff_e000,
        .hstx_fifo = 0xffff_f000,
        .reset_trng = null,
        .pwm = 0x4005_0000,
        .timers = .{ 0x4005_4000, 0xffff_4000 }, // (one)
        .pio = .{ 0x5020_0000, 0x5030_0000, 0xffff_8000 }, // (two)
        .apb_end = 0x4007_0000,
        .known = &.{
            0x4000_4000, 0x4001_0000, 0x4001_4000, 0x4001_8000, 0x4001_c000, 0x4002_0000, 0x4002_4000, 0x4002_8000,
            0x4002_c000, 0x4003_0000, 0x4005_8000, 0x4005_c000, 0x4006_0000, 0x4006_4000, 0x4006_c000, 0x1400_0000,
            0x1800_0000,
        },
        .irq = .{
            .timer = 0,
            .pwm = 4,
            .usb = 5,
            .pio = 7,
            .dma = 11,
            .io_bank0 = 13,
            .sio_fifo = 15,
            .sio_fifo_per_core = true,
            .sio_bell = null,
            .sio_mtimecmp = null,
            .spi = 18,
            .uart = 20,
            .adc = 22,
            .i2c = 23,
            .rtc = 25,
            .trng = 0,
        },
        .resets_mask = 0x01ff_ffff,
        .reset_i2c0 = 3,
        .reset_spi0 = 16,
        .reset_uart0 = 22,
        .psm_proc1 = 16,
        .pad_reset = 0x56, // its input enabled, pulled down, with a Schmitt trigger
        .out_over_shift = 8,
        .oe_over_shift = 12,
    };
};

pub const Rp2350 = Chip(.rp2350);
pub const Rp2040 = Chip(.rp2040);
/// The RP2350 running its other pair of cores, the RISC-V ones.
pub const Rp2350Riscv = ChipArch(.rp2350, .riscv);
/// The Pico 2's clk_sys (cycles a microsecond).
pub const cycles_per_us = layouts.rp2350.cycles_per_us;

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

/// Which of its two pairs of cores an RP2350 is running. Every chip before it had only the
/// one, so `arm` is what `Chip` gives.
pub const Arch = enum { arm, riscv };

/// An RP2040 or RP2350, with the cores it came with.
pub fn Chip(comptime model: Model) type {
    return ChipArch(model, .arm);
}

/// An RP2040 or RP2350: its cores, its memories and its peripherals. Everything but the cores
/// themselves is the same chip whichever pair is running, so only the handful of places that
/// touch a core's own registers tell the two apart.
pub fn ChipArch(comptime model: Model, comptime arch: Arch) type {
    return struct {
        const Self = @This();
        pub const cfg = @field(layouts, @tagName(model));
        /// Whether this is the RISC-V pair of cores (the RP2350's Hazard3s).
        pub const riscv = arch == .riscv;
        /// SIO's machine-mode timer, which the RP2350 has and either sort of core can use.
        const has_mtime = model == .rp2350;
        pub const Core = if (riscv) h3.Hazard3(Self) else m33.CortexM(Self, cfg.arch);

        comptime {
            if (riscv and model != .rp2350) @compileError("only the RP2350 has RISC-V cores");
        }
        const pin_mask: u64 = (@as(u64, 1) << cfg.num_gpios) - 1;

        gpa: std.mem.Allocator,
        cores: [2]Core = .{ .{ .core_id = 0, .cycles_per_us = cfg.cycles_per_us }, .{ .core_id = 1, .cycles_per_us = cfg.cycles_per_us } },
        rom: [cfg.rom_size]u8 = @splat(0),
        sram: []u8,
        xip_sram: [16 * 1024]u8 = @splat(0),
        flash: []u8,

        /// The peripherals that are only registers, a 4K block each, made as they are first used.
        plain: std.AutoHashMapUnmanaged(u32, *Block) = .empty,
        reported: std.AutoHashMapUnmanaged(u32, void) = .empty,

        /// SIO's RISC-V machine-mode timer: one count shared by both cores, and a compare
        /// value each, which raises that core's timer interrupt once the count reaches it.
        /// It runs off the same microsecond tick the timers do, unless it is set full speed.
        mtime: u64 = 0,
        mtime_ctrl: u32 = 1,
        mtimecmp: [2]u64 = @splat(std.math.maxInt(u64)),
        /// Where `mtime` was last brought up to (core 0's cycles).
        mtime_at: u64 = 0,

        usb: usb_mod.Usb = .{},
        /// When the USB host is next polled (core 0's cycles).
        usb_next_poll: u64 = 0,
        console: Console = .{},
        /// What the pins did, and what was printed, over time (once `startTrace` is called).
        trace: ?*SignalTrace = null,
        /// Whether `trace` is its own (from `startTrace`), not the window's (`useTrace`).
        owns_trace: bool = false,
        uart: [2]uart_mod.Uart = @splat(.{}),
        timers: [2]Timer = .{ .{}, .{} },
        resets: u32 = cfg.resets_mask,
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
        /// Each core's last read of a peripheral, to see it poll one (`Poll`); and whether DMA
        /// is reading (not a core).
        polls: [2]Poll = .{ .{}, .{} },
        dma_reading: bool = false,
        /// BOOTRAM's boot locks: spinlocks for the boot ROM's own state.
        bootlocks: u8 = 0,
        fifo: [2]Fifo = .{ .{}, .{} },
        /// Each core's doorbells (DOORBELL_IN), as the other core rings them.
        doorbells: [2]u8 = @splat(0),
        /// Each core's interpolators, and (on the RP2040) divider.
        interps: [2][2]Interp = @splat(.{ .{ .index = 0 }, .{ .index = 1 } }),
        dividers: [2]Divider = @splat(.{}),
        /// The RP2040's flash interface (which the SDK drives itself, to read the flash's ID).
        ssi: Ssi = .{},
        /// Its unique ID: the RP2350's, in its OTP; or the RP2040's flash's, which the SDK reads
        /// as the board's.
        unique_id: u64 = default_unique_id,
        /// Its temperature (°C), which its sensor (ADC channel 4) reads.
        temperature_c: f32 = 27,
        rtc: Rtc = .{},
        trng: trng_mod.Trng = .{},
        hstx: hstx_mod.Hstx = .{},
        /// The pins the HSTX drives (those its function is picked for).
        hstx_pins: u64 = 0,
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
        /// Devices on a UART, by the UART each is on.
        uart_devices: [4]AttachedUart = undefined,
        uart_device_count: usize = 0,
        /// Devices that put a voltage on an ADC input, by the pin each is on.
        analog_sources: [4]?analog_pin.Source = @splat(null),
        /// Devices that watch the pins change (and drive their own in answer), and whether any
        /// of them has asked to be looked at again.
        pin_watchers: [8]pin_watch.Watcher = undefined,
        pin_watcher_count: usize = 0,
        /// What the board connects to the ADC's inputs (GPIOs 26 to 29), in millivolts, where the
        /// pin is not driven: the Pico 2 has VSYS / 3 on GPIO29.
        analog_mv: [4]?u32 = .{ null, null, null, pico_vsys_mv / 3 },
        /// The pins the board drives: the Pico 2's VBUS sense, GPIO24, high (it is on USB power).
        board_mask: u64 = 1 << 24,
        board_levels: u64 = 1 << 24,
        /// Pins devices drive (as a display's BUSY pin), at `device_levels`: over anything else
        /// outside.
        device_mask: u64 = 0,
        device_levels: u64 = 0,
        /// The Pico W's CYW43439, on its gSPI pins (`attachWlan`), and what it drives its data
        /// pin to; when its network was last polled.
        wlan: ?*Gspi = null,
        wlan_drive: ?bool = null,
        wlan_next_poll: u64 = 0,
        led_reported: bool = false,
        /// The pins' set up, as masks (worked out again when IO_BANK0 or PADS_BANK0 changes): the
        /// pins each function has, and the pads' pulls and inputs.
        pin_masks_stale: bool = true,
        sio_pins: u64 = 0,
        pio_pins: [pio_mod.num_blocks]u64 = @splat(0),
        pwm_pins: u64 = 0,
        /// I2C's SDA pins, and SPI's pins (RX, CSn, SCK, TX), for each instance.
        i2c_sda: [2]u64 = @splat(0),
        i2c_scl: [2]u64 = @splat(0),
        spi_lines: [2][4]u64 = @splat(@splat(0)),
        /// An SPI's CSn the firmware drives itself (a SIO pin where CSn goes, by its SCK), as the
        /// SDK's examples do; for each instance.
        spi_soft_csn: [2]u64 = @splat(0),
        /// What each SPI sent and got back, for the window (`captureConsole`).
        spi_log: [2]SpiLog = @splat(.{}),
        i2c_log: [2]I2cLog = @splat(.{}),
        /// UART's pins: TX and RX, for each instance.
        uart_lines: [2][2]u64 = @splat(@splat(0)),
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

        pub fn init(gpa: std.mem.Allocator, flash_bytes: usize) !*Self {
            const self = try gpa.create(Self);
            errdefer gpa.destroy(self);
            const sram = try gpa.alloc(u8, cfg.sram_size);
            errdefer gpa.free(sram);
            const flash = try gpa.alloc(u8, flash_bytes);
            @memset(sram, 0);
            @memset(flash, 0xff);
            self.* = .{ .gpa = gpa, .sram = sram, .flash = flash };
            self.buildRom();
            self.io_bank0 = self.plainBlock(cfg.io_bank0);
            for (0..cfg.num_gpios) |pin| self.io_bank0[pin * 2 + 1] = @backingInt(Function.null);
            // The boot ROM leaves a function to set XIP up again at the start of BOOTRAM, which the
            // SDK calls after erasing or programming the flash; this flash needs no setting up
            if (model == .rp2040) {
                // BUSCTRL's performance counters count nothing (PERFSEL 31) until set
                const busctrl = self.plainBlock(0x4003_0000);
                for ([_]usize{ 3, 5, 7, 9 }) |i| busctrl[i] = 0x1f;
            }
            // (the SDK copies it into RAM and jumps there, so it has to be the right architecture's)
            if (model == .rp2350)
                self.plainBlock(cfg.bootram)[0] = if (riscv) h3.asm32.ret() else 0x4770; // ret / bx lr
            // And the flash's FLASH_DEVINFO: 4 MB on chip select 0, none on 1
            if (model == .rp2350) self.plainBlock(cfg.bootram)[flash_devinfo_addr / 4 & 0xff] = 0xa << 8;
            self.pads = self.plainBlock(cfg.pads);
            for (0..cfg.num_gpios) |pin| self.pads[1 + pin] = cfg.pad_reset;
            return self;
        }

        pub fn deinit(self: *Self) void {
            if (self.trace) |t| if (self.owns_trace) self.gpa.destroy(t);
            for (&self.console.out) |*o| o.deinit(self.gpa);
            var it = self.plain.valueIterator();
            while (it.next()) |b| self.gpa.destroy(b.*);
            self.plain.deinit(self.gpa);
            self.reported.deinit(self.gpa);
            self.gpa.free(self.sram);
            self.gpa.free(self.flash);
            self.gpa.destroy(self);
        }

        /// Keeps what the Pico prints for a window to show (`console.take`), rather than printing it.
        /// Sets its unique ID (the board's, as the SDK reads it: its USB serial number).
        pub fn setUniqueId(self: *Self, id: u64) void {
            self.unique_id = id;
            self.ssi.unique_id = id;
        }

        pub fn captureConsole(self: *Self) void {
            self.console.to_stdout = false;
        }

        /// Starts recording what the pins do, and what is printed, in `trace`.
        pub fn startTrace(self: *Self) !void {
            if (self.trace != null) return;
            const t = try self.gpa.create(SignalTrace);
            self.useTrace(t);
            self.owns_trace = true;
        }

        /// Starts recording what the pins do, and what is printed, in `t` (cleared), which is
        /// kept once the chip is gone (to show what it did).
        pub fn useTrace(self: *Self, t: *SignalTrace) void {
            t.* = .{};
            self.trace = t;
            self.owns_trace = false;
            self.pins_dirty = true;
            self.pin_masks_stale = true;
        }

        /// Whether `port` is there to use: a UART with a pin set up as its TX or RX, or the USB
        /// serial port, once a host has opened it.
        pub fn serialAvailable(self: *Self, port: SerialPort) bool {
            self.pinMasks();
            return switch (port) {
                .uart0 => self.uart_lines[0][0] | self.uart_lines[0][1] != 0,
                .uart1 => self.uart_lines[1][0] | self.uart_lines[1][1] != 0,
                .usb => self.usb.serialOpen(),
                .spi0 => self.spi_lines[0][@backingInt(spi_mod.Line.sck)] != 0,
                .spi1 => self.spi_lines[1][@backingInt(spi_mod.Line.sck)] != 0,
                .i2c0, .i2c1 => {
                    const instance: u1 = @intFromBool(port == .i2c1);
                    for (0..cfg.num_gpios) |pin| {
                        if (self.function(pin) == .i2c and i2c_mod.lineOf(pin).instance == instance) return true;
                    }
                    return false;
                },
            };
        }

        /// The pins the firmware has a bus on (an SPI's with its chip select, its CSn or the SDK's
        /// GPIO by its SCK), as a mask of GPIOs.
        pub fn busPins(self: *Self, bus: enum { uart, i2c, spi }, instance: u1) u64 {
            self.pinMasks();
            return switch (bus) {
                .uart => self.uart_lines[instance][0] | self.uart_lines[instance][1],
                .spi => blk: {
                    const l = self.spi_lines[instance];
                    break :blk l[0] | l[1] | l[2] | l[3] | self.spi_soft_csn[instance];
                },
                .i2c => blk: {
                    var m: u64 = 0;
                    for (0..cfg.num_gpios) |pin| {
                        if (self.function(pin) == .i2c and i2c_mod.lineOf(pin).instance == instance) m |= @as(u64, 1) << @intCast(pin);
                    }
                    break :blk m;
                },
            };
        }

        /// The pins UART `i`'s TX and RX are on (masks of GPIOs).
        pub fn uartPins(self: *Self, i: u1) struct { tx: u64, rx: u64 } {
            self.pinMasks();
            return .{ .tx = self.uart_lines[i][0], .rx = self.uart_lines[i][1] };
        }

        /// What is typed on `port` (the USB serial port's, if it is open).
        pub fn typeInput(self: *Self, port: SerialPort, bytes: []const u8) void {
            const i: usize = switch (port) {
                .usb => return self.usb.queueInput(bytes),
                .uart0 => 0,
                .uart1 => 1,
                .spi0, .spi1, .i2c0, .i2c1 => return,
            };
            _ = self.uart[i].receive(self.cores[0].cycles, bytes);
            self.pins_dirty = true;
        }

        /// From the USB host: what the device sent on its serial port.
        pub fn serialOut(self: *Self, bytes: []const u8) void {
            self.consoleWrite(.usb, bytes);
        }

        /// What it sent on `port`: kept for a window, each port's apart; or on stdout, where what
        /// it prints on its UARTs is left out once its USB serial port is open (where the SDK's
        /// stdio prints the same).
        fn consoleWrite(self: *Self, port: SerialPort, bytes: []const u8) void {
            if (self.console.to_stdout) {
                if (port == .usb or !self.usb.serialOpen()) host_posix.writeStdout(bytes);
                return;
            }
            self.console.keep(self.gpa, port, bytes);
        }

        /// Writes a UF2 file's blocks for the Arm cores into flash. How many bytes it wrote.
        pub fn loadUf2(self: *Self, file: []const u8) !usize {
            return writeUf2(self.flash, file, model, arch);
        }

        /// Starts core 0 in the image at the start of flash, as the boot ROM does once it has found
        /// it there; core 1 waits in the ROM.
        pub fn boot(self: *Self) void {
            // (The RP2040's has its second stage boot loader first, which sets up the flash; it
            // is not run)
            var entry: u32 = if (model == .rp2040) flash_base + 0x100 else flash_base;
            // A RISC-V image has no vector table to start through, so where it begins is
            // whatever its own block says, if it says
            if (riscv) if (imageDef(self.flash)) |def| {
                if (def.entry) |e| entry = e;
            };
            self.cores[0].reset(self, entry);
            self.resetCore1(false);
        }

        /// Puts core 1 in the ROM, waiting to be launched (and, if `announce`, to push a 0 to core 0
        /// first, as it does when it comes out of reset).
        fn resetCore1(self: *Self, announce: bool) void {
            const c1 = &self.cores[1];
            const cycles = self.cores[0].cycles;
            // The RISC-V core simply starts where it waits; the Arm one is reset through a
            // vector table, and then put there
            if (riscv) {
                c1.reset(self, core1_wait_addr);
            } else {
                c1.reset(self, 0);
                c1.r[15] = core1_wait_addr;
            }
            c1.cycles = cycles;
            self.core1_seq = 0;
            self.core1_announce = announce;
        }

        /// Whether a core has nothing to do until something wakes it: it sleeps, or spins on a
        /// branch to itself (`while (true) tight_loop_contents();`), with no interrupt to take.
        fn coreIdle(self: *Self, n: u1) bool {
            const core = &self.cores[n];
            if (n == 1 and self.core1_off) return true;
            if (core.halted != null) return true;
            if (core.wakePending()) return false;
            return core.sleep != .awake or self.spinsInPlace(core) or self.polls[n].polling;
        }

        /// A core's last read of a peripheral register: where it read it (the instruction's
        /// address), what it read, and the core's registers then. When it reads it again from
        /// there, the same, having stored nothing and with its registers as they were, it is
        /// polling it (`while (uart_get_hw(uart)->fr & UART_UARTFR_TXFF_BITS) {}`): it goes
        /// round and round, the same, until the peripheral changes, which it does only at its
        /// next event. So it is idle until then, and skips ahead to it, rather than running
        /// round its loop all the while.
        pub const Poll = struct {
            armed: bool = false,
            polling: bool = false,
            pc: u32 = 0,
            addr: u32 = 0,
            value: u32 = 0,
            /// What the core's registers and flags were then, as one number.
            state: u64 = 0,
        };

        /// Core `n` read `value` from the peripheral register at `addr`.
        fn watchPoll(self: *Self, n: u1, addr: u32, value: u32) void {
            if (self.dma_reading) return;
            const core = &self.cores[n];
            const w = &self.polls[n];
            const state = core.stateHash();
            const same = w.armed and w.pc == core.programCounter() and w.addr == addr and
                w.value == value and w.state == state;
            if (same) {
                w.polling = true;
                return;
            }
            w.* = .{ .armed = true, .pc = core.programCounter(), .addr = addr, .value = value, .state = state };
        }

        /// Core `n` stored something: it is not just polling.
        inline fn unwatchPoll(self: *Self, n: u1) void {
            self.polls[n].armed = false;
            self.polls[n].polling = false;
        }

        /// Whether a core is at a `B .` (outside an IT block), which goes nowhere until an
        /// interrupt is taken.
        fn spinsInPlace(self: *Self, core: *const Core) bool {
            if (!riscv and core.it != 0) return false;
            const m = self.memory(core.programCounter(), 2) orelse return false;
            const hw = std.mem.readInt(u16, m[0..2], .little);
            // `b .` on the Arm side; `c.j .` on the RISC-V one, and the long `jal x0, .`
            if (!riscv) return hw == 0xe7fe;
            if (hw == 0xa001) return true;
            const w = self.memory(core.programCounter(), 4) orelse return false;
            return std.mem.readInt(u32, w[0..4], .little) == 0x0000_006f;
        }

        /// Whether both cores have stopped (core 1 may run on after core 0 stops, as on the chip).
        pub fn stopped(self: *const Self) bool {
            return self.cores[0].halted != null and (self.core1_off or self.cores[1].halted != null);
        }

        /// Whether both cores sleep, with nothing yet to wake them.
        pub fn idle(self: *Self) bool {
            return self.coreIdle(0) and self.coreIdle(1);
        }

        /// Runs a core for an instruction (the one that is behind, of those awake), and the
        /// peripherals alongside it. A core that sleeps keeps up with the other.
        pub fn step(self: *Self) void {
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
        fn sleepAhead(self: *Self) void {
            const core = &self.cores[0];
            // To the next thing that could wake a core (a little at a time while a PIO state
            // machine runs, as it may raise an interrupt)
            const now = self.nowUs();
            var until: ?u64 = if (self.nextTimerAlarmUs()) |at| @max(at, now) * cfg.cycles_per_us else null;
            if (self.dma.nextCycle(self)) |c| until = @min(until orelse c, c);
            if (self.pwmWake()) |c| until = @min(until orelse c, c);
            if (self.adcWake()) |c| until = @min(until orelse c, c);
            if (self.busWake()) |c| until = @min(until orelse c, c);
            if (self.deviceWake()) |c| until = @min(until orelse c, c);
            if (model == .rp2040) if (self.rtc.nextTickUs(now)) |us| {
                const c = us * cfg.cycles_per_us;
                until = @min(until orelse c, c);
            };
            if (self.trng.nextIrqCycle()) |c| until = @min(until orelse c, c);
            if (self.machineTimerWake()) |c| until = @min(until orelse c, c);
            // A core polling goes round its loop once more after this, to see what changed
            // (before it could skip ahead again)
            for (&self.polls) |*w| w.polling = false;
            if (self.pios.busy()) {
                // PIO runs on until it does something that could wake the core
                const reached = self.pios.runUntilEvent(self, @min(until orelse std.math.maxInt(u64), core.cycles + pio_sleep_most));
                if (reached > core.cycles) core.tick(@intCast(reached - core.cycles));
            } else if (until) |u| {
                if (u > core.cycles) core.tick(@intCast(@min(u - core.cycles, 1_000_000 * cfg.cycles_per_us)));
            }
        }

        /// The furthest a sleeping core moves on at a time while PIO runs (system clock cycles).
        const pio_sleep_most = 150_000;

        pub fn nowUs(self: *const Self) u64 {
            return self.cores[0].cycles / cfg.cycles_per_us;
        }

        pub fn nextAlarmUs(self: *const Self) ?u64 {
            // A PIO state machine is running
            if (self.pios.busy()) return self.nowUs();
            const timer = self.nextTimerAlarmUs();
            var at = timer;
            // A DMA channel can make a transfer, or a PWM slice wraps
            for ([_]?u64{ self.dma.nextCycle(self), self.pwmWake(), self.adcWake(), self.busWake() }) |c| {
                if (c) |cycle| at = @min(at orelse cycle / cfg.cycles_per_us, cycle / cfg.cycles_per_us);
            }
            if (model == .rp2040) if (self.rtc.nextTickUs(self.nowUs())) |us| {
                at = @min(at orelse us, us);
            };
            if (self.trng.nextIrqCycle()) |c| at = @min(at orelse c / cfg.cycles_per_us, c / cfg.cycles_per_us);
            // The Pico W's CYW43439 looks at its network now and then
            if (self.wlan) |g| if (g.powered) {
                const us = self.wlan_next_poll / cfg.cycles_per_us;
                at = @min(at orelse us, us);
            };
            return at;
        }

        /// When a sleeping core must look at PWM again: as a slice wraps that raises an interrupt or
        /// paces DMA, or (if a PIO state machine or a GPIO interrupt could see its pins) at any of
        /// its events.
        fn pwmWake(self: *const Self) ?u64 {
            var see_pins = self.pios.busy() or (self.pin_watcher_count != 0 and self.pwm_pins != 0);
            for (self.io_irqs.inte[0]) |e| see_pins = see_pins or e != 0;
            return self.pwm.nextEventOf(if (see_pins) 0xfff else self.pwm.wrapsWanted());
        }

        /// When a sleeping core must look at the ADC again: as it next converts, if that may raise
        /// its interrupt or let DMA go on.
        fn adcWake(self: *const Self) ?u64 {
            if (!self.adc.inte and self.dma.dreqsWanted(dreq_adc, 1) == 0) return null;
            return self.adc.nextEvent();
        }

        /// When the I2C, SPI and UART controllers next finish something on their buses (or a UART's
        /// pin changes).
        fn busWake(self: *const Self) ?u64 {
            var at: ?u64 = null;
            // (Each bit, if the pins are watched)
            const edges = self.trace != null or self.log_pins;
            // (The pins' log shows only the SIO's: I2C's edges are for the trace)
            for (self.i2c) |c| {
                if (c.nextEvent(self.trace != null)) |t| at = @min(at orelse t, t);
            }
            for (self.spi) |c| {
                if (c.nextEvent()) |t| at = @min(at orelse t, t);
            }
            for (self.uart) |u| {
                if (u.nextEvent(edges)) |t| at = @min(at orelse t, t);
            }
            return at;
        }

        /// Whether the firmware has turned on the temperature sensor (the ADC's input 4).
        pub fn temperatureSensorOn(self: *const Self) bool {
            return self.adc.cs & 2 != 0;
        }

        /// For the ADC: the level on input `ch` (0 to 4095). A pin driven (by the chip, or from
        /// outside) reads as 0 or 3.3 V; else what the board connects to it, else its pull.
        pub fn adcInput(self: *Self, ch: u4) u16 {
            if (ch == 4) return if (self.temperatureSensorOn()) adc_mod.fromMillivolts(adc_mod.sensorMillivolts(self.temperature_c)) else 0;
            return adc_mod.fromMillivolts(self.inputMv(@intCast(ch)) orelse 0);
        }

        /// The first of the ADC's input pins (its channel 0's): GP26, in the package the Picos
        /// have (QFN-60).
        const adc_first_pin: u6 = 26;

        /// The voltage on the ADC's input `ch`: what the board (or the timeline) sets there if
        /// the pin is not driven, else its level; none if it floats.
        fn inputMv(self: *Self, ch: u2) ?u32 {
            const bit = @as(u64, 1) << (adc_first_pin + ch);
            const driven = self.drivenPins();
            const o = self.outside(driven, self.outputLevels() & driven);
            if ((driven | o.mask) & bit == 0) {
                if (self.analog_sources[ch]) |src| return src.millivolts(adc_first_pin + ch, self.nowUs());
                if (self.analog_mv[ch]) |mv| return mv;
            }
            if (self.definedPins() & bit == 0) return null;
            return if (self.pinLevels() & bit != 0) pico_3v3_mv else 0;
        }

        /// The ADC's input `pin` is, if it is set up for it (as `adc_gpio_init` does): no
        /// function, no pulls, and its input off (its digital side, which would draw current
        /// between levels).
        fn adcChannel(self: *Self, pin: usize) ?u2 {
            if (pin < adc_first_pin or pin >= adc_first_pin + 4) return null;
            const pad = self.pads[1 + pin];
            if (pad & (pad_pue | pad_pde | pad_ie) != 0) return null;
            if (self.function(pin) != .null) return null;
            return @intCast(pin - adc_first_pin);
        }

        /// Sets the voltages on the ADC's inputs 0 to 2 (the Pico's header's: GP26 to GP28), in
        /// millivolts, as a potentiometer on them would.
        pub fn setAnalogInputs(self: *Self, mv: [3]u16) void {
            var changed = false;
            for (mv, 0..) |v, ch| {
                const now: ?u32 = v;
                if (now != self.analog_mv[ch]) {
                    self.analog_mv[ch] = now;
                    changed = true;
                }
            }
            if (!changed) return;
            self.pins_dirty = true;
            self.update();
        }

        /// The voltages on the ADC's input pins, for the trace (where they are its).
        fn analogMv(self: *Self) [4]u16 {
            var out: [4]u16 = @splat(SignalTrace.Change.no_mv);
            for (0..4) |ch| {
                if (self.adcChannel(adc_first_pin + ch) == null) continue;
                if (self.inputMv(@intCast(ch))) |mv| out[ch] = @intCast(@min(mv, 0xfffe));
            }
            return out;
        }

        /// When the timers' next alarm is due (or now, if the USB host has something to do).
        fn nextTimerAlarmUs(self: *const Self) ?u64 {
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
        fn update(self: *Self) void {
            const now = self.nowUs();
            self.machineTimerIrq();
            // PIO catches up (its stalled state machines look again if the pins changed)
            self.wlanUpdate();
            if (self.pins_dirty) self.wlanPins();
            if (self.pins_dirty) self.pios.wake();
            if (self.pins_dirty) self.pwm.inputsChanged(self, self.pwm.cycle);
            self.pwm.setDreqWanted(self.dma.dreqsWanted(dreq_pwm, cfg.num_pwm));
            self.catchUp(self.cores[0].cycles);
            self.dma.run(self, self.cores[0].cycles);
            self.adc.run(self, self.cores[0].cycles);
            if (model == .rp2350) self.hstx.run(self, self.cores[0].cycles);
            if (self.pins_dirty) self.spiSelects();
            if (self.pins_dirty and !self.console.to_stdout) self.spiLogSelects();
            for (&self.i2c) |*c| if (c.run(self, self.cores[0].cycles)) {
                self.pins_dirty = true;
            };
            for (&self.spi) |*c| c.run(self, self.cores[0].cycles);
            if (self.uart_device_count != 0) self.pollUartDevices(self.nowNs());
            for (&self.uart) |*u| if (u.active() and u.run(self.cores[0].cycles)) {
                self.pins_dirty = true;
            };
            // (The peripherals give their lines as the RP2350 numbers them: they go where this
            // chip has them)
            var levels: u64 = lines(self.pios.irqLevels() >> pio_mod.first_irq, cfg.num_pio * 2, cfg.irq.pio);
            levels |= lines(self.dma.irqLevels() >> dma_mod.first_irq, cfg.num_dma_irqs, cfg.irq.dma);
            levels |= lines(self.pwm.irqLevels() >> pwm_mod.first_irq, if (model == .rp2040) 1 else 2, cfg.irq.pwm);
            for (self.timers[0..cfg.num_timers], 0..) |*t, n| {
                t.fire(now);
                const ints = (t.intr | t.intf) & t.inte;
                levels |= @as(u64, ints & 0xf) << @intCast(cfg.irq.timer + n * 4);
            }
            if (self.cores[0].cycles >= self.usb_next_poll) {
                // The USB host looks at the bus every 4 us or so
                self.usb_next_poll = self.cores[0].cycles + 4 * cfg.cycles_per_us;
                self.usb.poll(now, self);
            }
            if (self.usb.irqPending()) levels |= 1 << cfg.irq.usb;
            if (self.uart[0].irqPending()) levels |= 1 << cfg.irq.uart;
            if (self.uart[1].irqPending()) levels |= 1 << (cfg.irq.uart + 1);
            if (self.adc.irqPending()) levels |= 1 << cfg.irq.adc;
            if (model == .rp2040 and self.rtc.irqPending(now)) levels |= 1 << cfg.irq.rtc;
            if (model == .rp2350 and self.trng.irqPending(self.cores[0].cycles)) levels |= 1 << cfg.irq.trng;
            for (self.i2c, 0..) |c, i| {
                if (c.irqPending()) levels |= @as(u64, 1) << @intCast(cfg.irq.i2c + i);
            }
            for (self.spi, 0..) |c, i| {
                if (c.irqPending()) levels |= @as(u64, 1) << @intCast(cfg.irq.spi + i);
            }
            if (self.pins_dirty) {
                self.pins_dirty = false;
                self.samplePins(self.nowNs());
                if (self.log_pins) self.reportPins(now);
            } else self.pollPinWatchers(self.nowNs(), false);
            // Each core has its own SIO interrupts (its FIFO's, and its doorbells), and its own
            // GPIO interrupt
            // The platform timer's interrupt reaches a core two ways: as the standard timer
            // interrupt, and as one of SIO's, which is the one the SDK would rather a program
            // took, as it gives way to a higher priority handler
            const mtime_now: u64 = if (has_mtime) self.machineTime() else 0;
            for (&self.cores, 0..) |*core, n| {
                var own = levels;
                const f = &self.fifo[n];
                if (cfg.irq.sio_mtimecmp) |m| {
                    if (mtime_now >= self.mtimecmp[n]) own |= @as(u64, 1) << m;
                }
                if (f.count != 0 or f.underflow or self.fifo[n ^ 1].overflow) own |= @as(u64, 1) << (sio_irq_fifo + if (cfg.irq.sio_fifo_per_core) @as(u6, @intCast(n)) else 0);
                if (cfg.irq.sio_bell) |b| {
                    if (self.doorbells[n] != 0) own |= @as(u64, 1) << b;
                }
                if (self.io_irqs.pending(n)) own |= @as(u64, 1) << cfg.irq.io_bank0;
                core.setIrqLevels(own);
            }
        }

        const sio_irq_fifo = cfg.irq.sio_fifo;
        const sio_irq_bell = cfg.irq.sio_bell orelse 0;

        /// A peripheral's `count` interrupt lines (from bit 0 of `v`), at `first`.
        fn lines(v: u64, count: usize, first: u6) u64 {
            return (v & ((@as(u64, 1) << @intCast(count)) - 1)) << first;
        }

        /// The DREQs' numbers.
        const dreq_spi = cfg.dreqSpi();
        const dreq_uart = cfg.dreqUart();
        const dreq_pwm = cfg.dreqPwm();
        const dreq_i2c = cfg.dreqI2c();
        const dreq_adc = cfg.dreqAdc();

        /// Runs PIO and PWM up to system clock cycle `until`, in step: PIO up to each of PWM's events
        /// (so it sees PWM's outputs change when they do), then the event.
        fn catchUp(self: *Self, until: u64) void {
            // A device on a PWM pin (an LED, a servo) is shown each edge where it falls, rather
            // than wherever the core next stops: what it is being told is in the timing
            const watching = self.pin_watcher_count != 0 and self.pwm_pins != 0;
            while (self.pwm.nextEvent()) |t| {
                if (t > until) break;
                self.pios.run(self, t);
                self.pwm.run(self, t);
                if (watching) self.pollPinWatchers(t * 1000 / cfg.cycles_per_us, true);
            }
            self.pios.run(self, until);
            self.pwm.run(self, until);
        }

        // ---- Pins ---------------------------------------------------------------------------------

        fn function(self: *Self, pin: usize) Function {
            const ctrl = self.io_bank0[pin * 2 + 1];
            const sel: u5 = @truncate(ctrl);
            // The RP2040's has no HSTX, UART_AUX or PIO2: its clocks are at 8, and USB at 9
            if (model == .rp2040) return switch (sel) {
                8 => .gpck,
                9 => .usb,
                0, 10, 11 => .null,
                else => @fromBackingInt(sel),
            };
            return @fromBackingInt(sel);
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
        fn pinMasks(self: *Self) void {
            if (!self.pin_masks_stale) return;
            self.pin_masks_stale = false;
            self.sio_pins = 0;
            self.hstx_pins = 0;
            self.pio_pins = @splat(0);
            self.pwm_pins = 0;
            self.i2c_sda = @splat(0);
            self.i2c_scl = @splat(0);
            self.spi_lines = @splat(@splat(0));
            self.spi_soft_csn = @splat(0);
            self.uart_lines = @splat(@splat(0));
            self.pulled_up = 0;
            self.pulled_down = 0;
            self.inputs_enabled = 0;
            self.out_over = .{};
            self.oe_over = .{};
            self.in_over = .{};
            for (0..cfg.num_gpios) |pin| {
                const bit = @as(u64, 1) << @intCast(pin);
                const ctrl = self.io_bank0[pin * 2 + 1];
                self.out_over.add(ctrl >> cfg.out_over_shift, bit);
                self.oe_over.add(ctrl >> cfg.oe_over_shift, bit);
                self.in_over.add(ctrl >> 16, bit);
                // (For the trace: the bus it is set up for)
                if (self.trace) |t| t.roles[pin] = switch (self.function(pin)) {
                    // (UART_AUX has TX and RX where CTS and RTS are)
                    .uart => .{ .bus = .uart, .instance = uart_mod.instanceOf(pin), .line = @intCast(pin % 4) },
                    .uart_aux => .{ .bus = .uart, .instance = uart_mod.instanceOf(pin), .line = @intCast((pin + 2) % 4) },
                    .spi => .{ .bus = .spi, .instance = spi_mod.lineOf(pin).instance, .line = @intCast(pin % 4) },
                    .i2c => .{ .bus = .i2c, .instance = i2c_mod.lineOf(pin).instance, .line = @intCast(pin % 2) },
                    else => if (self.adcChannel(pin)) |ch| .{ .bus = .adc, .line = ch } else .{},
                };
                switch (self.function(pin)) {
                    .hstx => if (model == .rp2350 and pin >= hstx_mod.first_pin and pin < hstx_mod.first_pin + hstx_mod.num_pins) {
                        self.hstx_pins |= bit;
                    },
                    .sio => self.sio_pins |= bit,
                    .pio0 => self.pio_pins[0] |= bit,
                    .pio1 => self.pio_pins[1] |= bit,
                    .pio2 => self.pio_pins[2] |= bit,
                    .pwm => self.pwm_pins |= bit,
                    .i2c => {
                        const l = i2c_mod.lineOf(pin);
                        if (l.scl) self.i2c_scl[l.instance] |= bit else self.i2c_sda[l.instance] |= bit;
                    },
                    .spi => {
                        const l = spi_mod.lineOf(pin);
                        self.spi_lines[l.instance][@backingInt(l.line)] |= bit;
                    },
                    .uart, .uart_aux => |f| if (uart_mod.lineOf(pin, f == .uart_aux)) |l| {
                        self.uart_lines[l.instance][@intFromBool(l.rx)] |= bit;
                    },
                    else => {},
                }
                const pad = self.pads[1 + pin];
                if (pad & pad_pue != 0) self.pulled_up |= bit;
                if (pad & pad_pde != 0) self.pulled_down |= bit;
                if (pad & pad_ie != 0 and pad & pad_iso == 0) self.inputs_enabled |= bit;
            }
            // An SPI's CSn the firmware drives itself, as the SDK's examples do, by the SPI's SCK
            for (0..cfg.num_gpios) |pin| {
                if (pin % 4 != 1 or pin + 1 >= cfg.num_gpios or self.function(pin) != .sio or self.function(pin + 1) != .spi) continue;
                const instance = spi_mod.lineOf(pin).instance;
                self.spi_soft_csn[instance] |= @as(u64, 1) << @intCast(pin);
                if (self.trace) |t| t.roles[pin] = .{ .bus = .spi, .instance = instance, .line = @backingInt(spi_mod.Line.csn) };
            }
        }

        /// A PIO block's pins' output levels or enables (`oe`), as GPIOs.
        fn pioOutputs(self: *Self, block: usize, oe: bool) u64 {
            const b = &self.pios.blocks[block];
            return (@as(u64, if (oe) b.pad_oe else b.pad_out) << b.gpiobase) & self.pio_pins[block];
        }

        /// The PWM's pins: their output levels, or (`oe`) the ones it drives (B pins are inputs
        /// unless their slice runs freely).
        fn pwmOutputs(self: *Self, oe: bool) u64 {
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
        fn spiOutputs(self: *Self, oe: bool) u64 {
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

        /// The pins a master I2C drives (`oe`), or those it drives high: its SCL and SDA, as its
        /// bus is.
        /// What the HSTX drives on the eight pins it has, where they are set to it.
        fn hstxOutputs(self: *Self, oe: bool) u64 {
            if (model != .rp2350 or self.hstx_pins == 0) return 0;
            if (oe) return self.hstx_pins;
            return (@as(u64, self.hstx.out) << hstx_mod.first_pin) & self.hstx_pins;
        }

        /// For the HSTX: a pin it drives changed, at system clock `cycle`.
        pub fn hstxPinsChanged(self: *Self, cycle: u64) void {
            self.samplePins(cycle * 1000 / cfg.cycles_per_us);
        }

        fn i2cOutputs(self: *Self, oe: bool) u64 {
            var v: u64 = 0;
            for (&self.i2c, self.i2c_scl, self.i2c_sda) |*c, scl, sda| {
                if (!c.driving()) continue;
                if (oe) {
                    v |= scl | sda;
                } else {
                    const l = c.lineLevels(c.cycle);
                    if (l.scl) v |= scl;
                    if (l.sda) v |= sda;
                }
            }
            return v;
        }

        /// The level each pin's function drives it to (where it does).
        fn outputLevels(self: *Self) u64 {
            self.pinMasks();
            var levels = self.gpio_out & self.sio_pins;
            for (0..cfg.num_pio) |n| levels |= self.pioOutputs(n, false);
            levels |= self.pwmOutputs(false);
            levels |= self.spiOutputs(false);
            levels |= self.i2cOutputs(false);
            levels |= self.hstxOutputs(false);
            for (self.uart, self.uart_lines) |u, l| if (u.txLevel()) {
                levels |= l[0];
            };
            return self.out_over.apply(levels) & pin_mask;
        }

        /// Wires pins `a` and `b` together, outside the chip.
        pub fn addWire(self: *Self, a: u6, b: u6) !void {
            if (self.wire_count == self.wires.len or a >= cfg.num_gpios or b >= cfg.num_gpios) return error.TooManyWires;
            self.wires[self.wire_count] = .{ a, b };
            self.wire_count += 1;
            self.pins_dirty = true;
        }

        const Outside = struct { mask: u64, levels: u64 };

        /// What drives the pins from outside the chip: the board, `driveInputs`, the serial
        /// console's terminal, and wires from pins the chip drives (`driven`, at `levels`).
        fn outside(self: *Self, driven: u64, levels: u64) Outside {
            var o: Outside = .{
                .mask = self.gpio_ext_mask | self.board_mask,
                .levels = (self.gpio_ext & self.gpio_ext_mask) | (self.board_levels & self.board_mask & ~self.gpio_ext_mask),
            };
            o.mask |= self.device_mask;
            o.levels = (o.levels & ~self.device_mask) | (self.device_levels & self.device_mask);
            if (self.wlan_drive) |d| {
                o.mask |= 1 << wl_data;
                o.levels = if (d) o.levels | 1 << wl_data else o.levels & ~@as(u64, 1 << wl_data);
            }
            // The serial console's terminal, on the UARTs' RX pins (idle high)
            for (self.uart, self.uart_lines) |u, l| {
                const rx = l[1] & ~o.mask & ~driven;
                o.mask |= rx;
                if (u.rxLevel()) o.levels |= rx;
            }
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
        pub fn pinLevels(self: *Self) u64 {
            const driven = self.drivenPins();
            const out = self.outputLevels() & driven;
            const o = self.outside(driven, out);
            return out | (o.levels & ~driven) | (self.pulled_up & ~o.mask & ~driven);
        }

        /// The pins whose level is known: driven, by the chip or from outside, or pulled.
        pub fn definedPins(self: *Self) u64 {
            const driven = self.drivenPins();
            return driven | self.outside(driven, self.outputLevels() & driven).mask | self.pulled_up | self.pulled_down;
        }

        /// The pins that are inputs of the SIO, a PIO block, PWM or SPI (that something outside may
        /// drive). (A UART's RX is not: the serial console's terminal drives it.)
        pub fn inputPins(self: *Self) u64 {
            self.pinMasks();
            var inputs = self.sio_pins & ~self.gpio_oe;
            for (0..cfg.num_pio) |n| inputs |= self.pio_pins[n] & ~self.pioOutputs(n, true);
            inputs |= self.pwm_pins & ~self.pwmOutputs(true);
            return inputs;
        }

        /// What the chip sees on its pins: their levels, where their pads' inputs are enabled (and
        /// as INOVER has them).
        fn chipInputs(self: *Self) u64 {
            return self.in_over.apply(self.pinLevels() & self.inputs_enabled) & pin_mask;
        }

        /// The pins the chip drives (as outputs of the SIO, a PIO block, PWM or its buses).
        pub fn drivenPins(self: *Self) u64 {
            self.pinMasks();
            var driven = self.sio_pins & self.gpio_oe;
            for (0..cfg.num_pio) |n| driven |= self.pioOutputs(n, true);
            driven |= self.pwmOutputs(true);
            driven |= self.spiOutputs(true);
            driven |= self.i2cOutputs(true);
            driven |= self.hstxOutputs(true);
            for (self.uart_lines) |l| driven |= l[0];
            return self.oe_over.apply(driven) & pin_mask;
        }

        /// Notes what the pins are at `at_us`: for IO_BANK0's edge interrupts, and the trace.
        fn samplePins(self: *Self, at_ns: u64) void {
            const at_us = at_ns / 1000;
            self.pollPinWatchers(at_ns, true);
            self.io_irqs.sample(self.chipInputs());
            if (self.trace) |t| {
                // (And the W boards' LED, which the CYW43439 drives once it has power)
                const led: u64 = 1 << Board.wlan_led_signal;
                const wlan_led: u64 = if (self.wlan) |g| (if (g.powered) led else 0) else 0;
                const led_level: u64 = if (self.wlan != null and self.ledOn()) led else 0;
                t.record(.{ .at_us = at_us, .levels = self.pinLevels() | led_level, .defined = self.definedPins() | wlan_led, .outputs = self.drivenPins() | wlan_led, .inputs = self.inputPins(), .analog_mv = self.analogMv() });
            }
        }

        /// For PIO: the GPIOs a block sees (from its GPIOBASE).
        pub fn pioInputs(self: *Self, block: usize) u32 {
            return @truncate(self.chipInputs() >> self.pios.blocks[block].gpiobase);
        }

        /// For PIO: its pins changed, at system clock `cycle`.
        pub fn pioPinsChanged(self: *Self, cycle: u64) void {
            self.wlanPins();
            self.samplePins(cycle * 1000 / cfg.cycles_per_us);
            // (They may be a PWM slice's B input)
            self.pwm.inputsChanged(self, cycle);
        }

        /// For PWM: each slice's B input (the OR of the GPIOs it has).
        pub fn pwmInputs(self: *Self) u16 {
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
        pub fn pwmPinsChanged(self: *Self, cycle: u64) void {
            self.samplePins(cycle * 1000 / cfg.cycles_per_us);
            // (PIO's state machines waiting on a pin look again)
            self.pios.wake();
        }

        // The Pico W's CYW43439: WL_ON, and its gSPI's data (and interrupt), chip select and clock
        const wl_on = 23;
        const wl_data = 24;
        const wl_cs = 25;
        const wl_clk = 29;

        /// Whether the board's LED is on: GP25's, or the Pico W's (on its CYW43439's GPIO 0).
        pub fn ledOn(self: *Self) bool {
            if (self.wlan) |g| return g.wifi.gpio_out & 1 != 0;
            return self.pinLevels() & (1 << 25) != 0;
        }

        /// Puts a CYW43439 on the Pico W's pins (which then has nothing of its own on GPIO24).
        pub fn attachWlan(self: *Self, g: *Gspi) void {
            self.wlan = g;
            self.board_mask = 0;
            self.board_levels = 0;
            self.pins_dirty = true;
        }

        /// The CYW43439 sees its pins: what it drives its data pin to follows.
        fn wlanPins(self: *Self) void {
            const g = self.wlan orelse return;
            self.wlan_drive = null;
            const levels = self.pinLevels();
            const pin = struct {
                fn at(v: u64, n: u6) bool {
                    return v & (@as(u64, 1) << n) != 0;
                }
            }.at;
            // Without power (WL_ON low), it is held in reset
            if (!pin(levels, wl_on)) return g.powerOff();
            self.wlan_drive = g.pins(pin(levels, wl_cs), pin(levels, wl_clk), pin(levels, wl_data));
        }

        /// The CYW43439's interrupt may have changed (a frame came from its network), and its
        /// network is polled now and then.
        fn wlanUpdate(self: *Self) void {
            const g = self.wlan orelse return;
            if (self.cores[0].cycles >= self.wlan_next_poll) {
                self.wlan_next_poll = self.cores[0].cycles + 1000 * cfg.cycles_per_us;
                if (g.powered) g.wifi.pollNetwork();
            }
            if (g.powered and !g.selected and self.wlan_drive != g.interrupt()) self.pins_dirty = true;
        }

        /// Drives `mask`'s pins from outside to `levels` (as a button or switch on them would), and
        /// lets go of the others.
        /// For a device: whether GPIO `pin` is high.
        pub fn devicePinLevel(self: *Self, pin: u6) bool {
            return self.pinLevels() >> pin & 1 != 0;
        }

        /// For a device: drives GPIO `pin` high or low (or, null, lets it go).
        pub fn driveDevicePin(self: *Self, pin: u6, level: ?bool) void {
            const bit = @as(u64, 1) << pin;
            if (level) |l| {
                self.device_mask |= bit;
                self.device_levels = if (l) self.device_levels | bit else self.device_levels & ~bit;
            } else self.device_mask &= ~bit;
            self.pins_dirty = true;
        }

        /// The GPIOs, for a device's own pins.
        pub fn devicePins(self: *Self) spi_bus.Pins {
            return .of(Self, self);
        }

        pub fn driveInputs(self: *Self, mask: u64, levels: u64) void {
            if (mask == self.gpio_ext_mask and levels & mask == self.gpio_ext & self.gpio_ext_mask) return;
            self.gpio_ext_mask = mask;
            self.gpio_ext = levels & mask;
            self.pins_dirty = true;
            self.update();
        }

        /// Logs the SIO's outputs' changes (not PIO's, which may change millions of times a second).
        fn reportPins(self: *Self, now: u64) void {
            self.pinMasks();
            // (The Pico W's CYW43439's: its LED is reported, not its pins)
            if (self.wlan != null) {
                const led = self.ledOn();
                if (led != self.led_reported) {
                    self.led_reported = led;
                    self.print("[{d}.{d:0>3} ms] LED = {d}\n", .{ now / 1000, now % 1000, @intFromBool(led) });
                }
            }
            const wl_pins: u64 = if (self.wlan != null) 1 << wl_on | 1 << wl_data | 1 << wl_cs | 1 << wl_clk else 0;
            const driven = self.sio_pins & self.gpio_oe & ~wl_pins;
            const levels = self.gpio_out & driven;
            const changed = ((levels ^ self.pins_reported) & driven) | (driven & ~self.pins_known);
            if (changed == 0) return;
            for (0..cfg.num_gpios) |pin| {
                const bit = @as(u64, 1) << @intCast(pin);
                if (changed & bit == 0) continue;
                self.print("[{d}.{d:0>3} ms] GP{d} = {d}\n", .{ now / 1000, now % 1000, pin, @intFromBool(levels & bit != 0) });
            }
            self.pins_reported = levels;
            self.pins_known = driven;
        }

        fn print(self: *Self, comptime fmt: []const u8, args: anytype) void {
            if (self.log) |w| {
                w.print(fmt, args) catch {};
                w.flush() catch {};
            } else std.debug.print(fmt, args);
        }

        // ---- I2C and SPI devices ------------------------------------------------------------------

        pub const AttachedI2c = struct { device: i2c_bus.Device, instance: u1 };
        pub const AttachedSpi = struct { device: spi_bus.Device, instance: u1, cs: ?u6, selected: bool = false };
        pub const AttachedUart = struct {
            device: uart_bus.Device,
            instance: u1,
            /// When it next wants looking at (nanoseconds on the board's clock), as its last
            /// look left it.
            due: ?u64 = null,
        };

        /// Puts an I2C device on I2C `instance`'s bus, on whichever pins the firmware has it.
        /// Puts a device that holds GPIO `pin` at a voltage of its own on it: one of the ADC's
        /// inputs, GPIO 26 to 29.
        pub fn attachAnalog(self: *Self, pin: u6, source: analog_pin.Source) !void {
            if (pin < adc_first_pin or pin >= adc_first_pin + 4) return error.NotAnAnalogPin;
            self.analog_sources[pin - adc_first_pin] = source;
        }

        /// Puts a device that watches the pins on them; `chip` keeps a pointer to it. It is shown
        /// them at once, so that it starts from how they are.
        pub fn attachPins(self: *Self, watcher: pin_watch.Watcher) !void {
            if (self.pin_watcher_count == self.pin_watchers.len) return error.TooManyDevices;
            self.pin_watchers[self.pin_watcher_count] = watcher;
            self.pin_watcher_count += 1;
            self.pin_watchers[self.pin_watcher_count - 1].poll(self.pinLevels(), self.nowNs());
            self.pins_dirty = true;
        }

        /// How long the board has been running, in nanoseconds: finer than its timer counts, which
        /// a device on its pins needs to tell a pulse from the next.
        pub fn nowNs(self: *const Self) u64 {
            return self.cores[0].cycles * 1000 / cfg.cycles_per_us;
        }

        /// Shows every watcher the pins: those that asked to be looked at again by `now_ns`, or
        /// (`changed`) all of them, the pins having moved.
        fn pollPinWatchers(self: *Self, now_ns: u64, changed: bool) void {
            if (self.pin_watcher_count == 0) return;
            var levels: ?u64 = null;
            for (self.pin_watchers[0..self.pin_watcher_count]) |*w| {
                if (!changed and !(w.due != null and now_ns >= w.due.?)) continue;
                if (levels == null) levels = self.pinLevels();
                w.poll(levels.?, now_ns);
            }
        }

        /// When a watcher next wants looking at (a system clock cycle), for a sleeping core.
        fn deviceWake(self: *const Self) ?u64 {
            var at: ?u64 = null;
            for (self.pin_watchers[0..self.pin_watcher_count]) |w| {
                const due = w.due orelse continue;
                const cycle = (due * cfg.cycles_per_us + 999) / 1000;
                at = @min(at orelse cycle, cycle);
            }
            for (self.uart_devices[0..self.uart_device_count]) |d| {
                const due = d.due orelse continue;
                const cycle = (due * cfg.cycles_per_us + 999) / 1000;
                at = @min(at orelse cycle, cycle);
            }
            return at;
        }

        pub fn attachI2c(self: *Self, device: i2c_bus.Device, instance: u1) !void {
            if (self.i2c_device_count == self.i2c_devices.len) return error.TooManyDevices;
            self.i2c_devices[self.i2c_device_count] = .{ .device = device, .instance = instance };
            self.i2c_device_count += 1;
        }

        /// Puts an SPI device on SPI `instance`'s bus, on whichever pins the firmware has it:
        /// selected by GPIO `cs` held low; or (null) by the bus's chip select as the firmware drives
        /// it (its CSn, or the SDK's GPIO by its SCK), or always, with neither.
        pub fn attachSpi(self: *Self, device: spi_bus.Device, instance: u1, cs: ?u6) !void {
            if (self.spi_device_count == self.spi_devices.len) return error.TooManyDevices;
            self.spi_devices[self.spi_device_count] = .{ .device = device, .instance = instance, .cs = cs };
            self.spi_device_count += 1;
        }

        /// Puts a device on UART `instance`'s line, on whichever pins the firmware has it.
        pub fn attachUart(self: *Self, device: uart_bus.Device, instance: u1) !void {
            if (self.uart_device_count == self.uart_devices.len) return error.TooManyDevices;
            self.uart_devices[self.uart_device_count] = .{ .device = device, .instance = instance };
            self.uart_device_count += 1;
        }

        /// Lets every device on a UART say whatever the time has brought: those that asked to be
        /// looked at again by `now_ns`, and any that has not been looked at yet.
        fn pollUartDevices(self: *Self, now_ns: u64) void {
            for (self.uart_devices[0..self.uart_device_count]) |*d| {
                if (d.due) |at| if (now_ns < at) continue;
                d.due = d.device.poll(now_ns);
            }
        }

        /// The line a device on UART `instance` answers on.
        pub fn uartLine(self: *Self, instance: u1) uart_bus.Line {
            return .of(Self, self, instance);
        }

        /// What a device on UART `instance` has said, which comes in on its RX.
        pub fn uartSend(self: *Self, instance: u1, bytes: []const u8) void {
            _ = self.uart[instance].receive(self.cores[0].cycles, bytes);
            self.pins_dirty = true;
        }

        /// Whether pins `a` and `b` are joined: the same pin, or wired together.
        fn joined(self: *const Self, a: u6, b: u6) bool {
            if (a == b) return true;
            for (self.wires[0..self.wire_count]) |w| {
                if ((w[0] == a and w[1] == b) or (w[0] == b and w[1] == a)) return true;
            }
            return false;
        }

        /// Whether pin `pin` is joined to one of `pins`.
        fn joinedAny(self: *const Self, pin: u6, pins: u64) bool {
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
        pub fn i2cFind(self: *Self, instance: u1, addr: u7) ?i2c_bus.Device {
            self.pinMasks();
            const sda = self.i2c_sda[instance];
            if (sda == 0) return null;
            for (self.i2c_devices[0..self.i2c_device_count]) |d| {
                if (d.instance == instance and d.device.acks(addr)) return d.device;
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

        /// The GPIOs that select devices on SPI `instance` (those given one).
        fn spiDeviceSelects(self: *const Self, instance: u1) u64 {
            var m: u64 = 0;
            for (self.spi_devices[0..self.spi_device_count]) |d| {
                if (d.instance == instance) if (d.cs) |cs| {
                    m |= @as(u64, 1) << cs;
                };
            }
            return m;
        }

        /// Tells SPI devices their chip selects' levels, where they changed.
        fn spiSelects(self: *Self) void {
            if (self.spi_device_count == 0) return;
            const levels = self.pinLevels();
            const defined = self.definedPins();
            for (self.spi_devices[0..self.spi_device_count]) |*d| {
                const sel = if (d.cs) |cs| blk: {
                    // (A pin left floating selects nothing)
                    const bit = @as(u64, 1) << cs;
                    break :blk defined & bit != 0 and levels & bit == 0;
                } else blk: {
                    // (Not by a GPIO that selects another device on the bus)
                    const all = self.spi_lines[d.instance][@backingInt(spi_mod.Line.csn)] | self.spi_soft_csn[d.instance];
                    const csn = all & ~self.spiDeviceSelects(d.instance);
                    break :blk all == 0 or (csn != 0 and levels & csn != csn);
                };
                if (sel == d.selected) continue;
                d.selected = sel;
                d.device.select(sel);
            }
        }

        /// Where a bus's log goes: its tab's console.
        const LogSink = struct {
            chip: *Self,
            port: SerialPort,
            pub fn write(sink: LogSink, bytes: []const u8) void {
                sink.chip.consoleWrite(sink.port, bytes);
            }
        };

        /// For the window: a frame an SPI sent, and what came back; `last`, if no more are queued.
        pub fn spiFrame(self: *Self, instance: u1, out: u16, in: u16, bits: u5, last: bool) void {
            if (self.console.to_stdout) return;
            self.spi_log[instance].frame(out, in, bits, last, LogSink{ .chip = self, .port = if (instance == 0) .spi0 else .spi1 });
        }

        /// For the window: what an I2C did on its bus.
        pub fn i2cLog(self: *Self, instance: u1, ev: i2c_mod.LogEvent) void {
            if (self.console.to_stdout) return;
            self.i2c_log[instance].add(ev, LogSink{ .chip = self, .port = if (instance == 0) .i2c0 else .i2c1 });
        }

        /// A blank line where an SPI's CSn went high (its transfer ended), if it sent anything.
        fn spiLogSelects(self: *Self) void {
            const levels = self.pinLevels();
            for (&self.spi_log, 0..) |*log, i| {
                const csn = self.spi_lines[i][@backingInt(spi_mod.Line.csn)] | self.spi_soft_csn[i];
                if (csn == 0 or levels & csn != csn) continue;
                log.deselected(LogSink{ .chip = self, .port = if (i == 0) .spi0 else .spi1 });
            }
        }

        /// For SPI: a frame sent by instance `instance`: what comes back, from a selected device on
        /// its bus, else the RX pin (where a wire joins it to TX, what went out).
        pub fn spiTransfer(self: *Self, instance: u1, out: u16, n: u5) u16 {
            self.pinMasks();
            self.spiSelects();
            const l = self.spi_lines[instance];
            for (self.spi_devices[0..self.spi_device_count]) |d| {
                if (d.selected and d.instance == instance and l[@backingInt(spi_mod.Line.sck)] != 0) return d.device.transfer(out, n);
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
        pub fn dmaRead(self: *Self, addr: u32, size: u2) error{BusFault}!u32 {
            if (addr >= 0xd000_0000) return error.BusFault;
            self.dma_reading = true;
            defer self.dma_reading = false;
            return switch (size) {
                0 => try self.read8(0, addr),
                1 => try self.read16(0, addr),
                else => try self.read32(0, addr),
            };
        }

        pub fn dmaWrite(self: *Self, addr: u32, size: u2, v: u32) error{BusFault}!void {
            if (addr >= 0xd000_0000) return error.BusFault;
            switch (size) {
                0 => try self.write8(0, addr, @truncate(v)),
                1 => try self.write16(0, addr, @truncate(v)),
                else => try self.write32(0, addr, v),
            }
        }

        /// DMA made a transfer that DREQ `n` paced.
        pub fn dmaTransferred(self: *Self, n: u6) void {
            if (n >= dreq_pwm and n < dreq_pwm + cfg.num_pwm) self.pwm.dreqTaken(n - dreq_pwm);
        }

        /// Whether DREQ `n`'s peripheral can take another transfer (or has data for one) now.
        pub fn dmaDreq(self: *const Self, n: u6) bool {
            return switch (n) {
                0...dreq_spi - 1 => {
                    const sm = &self.pios.blocks[n / 8].sms[n % 4];
                    return if (n % 8 < 4) !sm.tx.full() else !sm.rx.empty();
                },
                dreq_uart, dreq_uart + 2 => self.uart[(n - dreq_uart) / 2].txDreq(),
                dreq_pwm...dreq_pwm + cfg.num_pwm - 1 => self.pwm.dreq(n - dreq_pwm),
                dreq_adc => self.adc.dreqReady(),
                hstx_mod.dreq => model == .rp2350 and !self.hstx.full(),
                dreq_spi...dreq_spi + 3 => blk: {
                    const c = &self.spi[(n - dreq_spi) / 2];
                    break :blk if (n % 2 == 0) c.txDreq() else c.rxDreq();
                },
                dreq_i2c...dreq_i2c + 3 => blk: {
                    const c = &self.i2c[(n - dreq_i2c) / 2];
                    break :blk if (n % 2 == 0) c.txDreq() else c.rxDreq();
                },
                dreq_uart + 1, dreq_uart + 3 => self.uart[(n - dreq_uart) / 2].rxDreq(),
                else => false,
            };
        }

        // ---- The bus ------------------------------------------------------------------------------

        pub fn read8(self: *Self, core: u1, addr: u32) error{BusFault}!u8 {
            if (self.memory(addr, 1)) |m| return m[0];
            const w = try self.readReg(core, addr & ~@as(u32, 3));
            return @truncate(w >> @intCast((addr & 3) * 8));
        }

        pub fn read16(self: *Self, core: u1, addr: u32) error{BusFault}!u16 {
            if (self.memory(addr, 2)) |m| return std.mem.readInt(u16, m[0..2], .little);
            const w = try self.readReg(core, addr & ~@as(u32, 3));
            return @truncate(w >> @intCast((addr & 2) * 8));
        }

        pub fn read32(self: *Self, core: u1, addr: u32) error{BusFault}!u32 {
            if (self.memory(addr, 4)) |m| return std.mem.readInt(u32, m[0..4], .little);
            return self.readReg(core, addr);
        }

        /// A write by one core clears the other's exclusive monitor, if it marks the same place (as
        /// the bus's global monitor would, so that its store exclusive fails).
        inline fn breakExclusive(self: *Self, core: u1, addr: u32) void {
            const other = &self.cores[core ^ 1];
            if (other.exclusive) |a| {
                if ((a ^ addr) & ~@as(u32, 3) == 0) {
                    other.exclusive = null;
                    // (Its monitor goes back to open: an event, which wakes it from WFE)
                    other.event = true;
                    other.wakeOnEvent();
                }
            }
        }

        pub fn write8(self: *Self, core: u1, addr: u32, v: u8) error{BusFault}!void {
            self.unwatchPoll(core);
            self.breakExclusive(core, addr);
            if (self.writableMemory(addr, 1)) |m| {
                m[0] = v;
                return;
            }
            // Narrow writes to registers are replicated across the word
            return self.writeReg(core, addr & ~@as(u32, 3), @as(u32, v) * 0x0101_0101);
        }

        pub fn write16(self: *Self, core: u1, addr: u32, v: u16) error{BusFault}!void {
            self.unwatchPoll(core);
            self.breakExclusive(core, addr);
            if (self.writableMemory(addr, 2)) |m| {
                std.mem.writeInt(u16, m[0..2], v, .little);
                return;
            }
            return self.writeReg(core, addr & ~@as(u32, 3), @as(u32, v) * 0x0001_0001);
        }

        pub fn write32(self: *Self, core: u1, addr: u32, v: u32) error{BusFault}!void {
            self.unwatchPoll(core);
            self.breakExclusive(core, addr);
            if (self.writableMemory(addr, 4)) |m| {
                std.mem.writeInt(u32, m[0..4], v, .little);
                return;
            }
            return self.writeReg(core, addr, v);
        }

        /// The bytes at `addr` if it is memory (ROM, flash, SRAM).
        fn memory(self: *Self, addr: u32, n: u32) ?[]u8 {
            if (addr < cfg.rom_size) return if (n <= cfg.rom_size - addr) self.rom[addr..][0..n] else null;
            if (addr >= 0x1000_0000 and addr < 0x2000_0000) {
                if (addr >= cfg.xip_sram_base and addr < cfg.xip_sram_base + self.xip_sram.len) return self.xip_sram[addr - cfg.xip_sram_base ..][0..n];
                // The cached and uncached windows onto flash
                const off = addr & cfg.flash_window_mask;
                if (model == .rp2040) {
                    if (addr >= 0x1400_0000) return null;
                } else if (addr >> 26 != 0x10 >> 2 and addr >> 26 != 0x14 >> 2 and addr >> 26 != 0x1c >> 2) return null;
                if (off + n <= self.flash.len) return self.flash[off..][0..n];
                return null;
            }
            return self.writableMemory(addr, n);
        }

        fn writableMemory(self: *Self, addr: u32, n: u32) ?[]u8 {
            if (addr >= usb_mod.dpram_base and addr - usb_mod.dpram_base + n <= usb_mod.dpram_size) return self.usb.dpram[addr - usb_mod.dpram_base ..][0..n];
            if (addr >= sram_base and addr - sram_base + n <= self.sram.len) return self.sram[addr - sram_base ..][0..n];
            if (addr >= cfg.xip_sram_base and addr - cfg.xip_sram_base + n <= self.xip_sram.len) return self.xip_sram[addr - cfg.xip_sram_base ..][0..n];
            return null;
        }

        fn isPeripheral(addr: u32) bool {
            if (model == .rp2040 and (addr >> 14 == 0x1400_0000 >> 14 or addr >> 14 == 0x1800_0000 >> 14)) return true; // XIP_CTRL, XIP_SSI
            return (addr >= 0x4000_0000 and addr < cfg.apb_end) or (addr >= 0x5000_0000 and addr < 0x5100_0000);
        }

        fn plainBlock(self: *Self, base: u32) *Block {
            const key = base >> 14;
            if (self.plain.get(key)) |b| return b;
            const b = self.gpa.create(Block) catch @panic("out of memory");
            b.* = @splat(0);
            self.plain.put(self.gpa, key, b) catch @panic("out of memory");
            return b;
        }

        fn readReg(self: *Self, core: u1, addr: u32) error{BusFault}!u32 {
            const v = try self.readRegNow(core, addr);
            self.watchPoll(core, addr, v);
            return v;
        }

        fn readRegNow(self: *Self, core: u1, addr: u32) error{BusFault}!u32 {
            if (addr >= 0xd000_0000 and addr < 0xd000_0200) return self.readSio(core, addr & 0x1ff);
            if (!isPeripheral(addr)) return error.BusFault;
            const base = addr & ~@as(u32, 0x3fff);
            const off = regOffset(base, addr & 0xfff);
            return switch (base) {
                0x4000_0000 => switch (off) { // SYSINFO
                    0x0 => cfg.sysinfo_chip_id,
                    0x4 => cfg.sysinfo_package,
                    0x8 => if (model == .rp2350) 2 else 0, // an ASIC
                    else => 0,
                },
                cfg.clocks => self.readClocks(off),
                cfg.resets => switch (off) {
                    0x0 => self.resets,
                    0x8 => ~self.resets & cfg.resets_mask, // RESET_DONE
                    else => self.plainBlock(base)[off / 4],
                },
                cfg.xosc => if (off == 0x4) (1 << 31) | (1 << 12) | self.plainBlock(base)[1] else self.plainBlock(base)[off / 4], // XOSC STATUS: stable
                cfg.pll_sys, cfg.pll_usb => if (off == 0) self.plainBlock(base)[0] | (1 << 31) else self.plainBlock(base)[off / 4], // PLL CS: locked
                cfg.rosc => if (off == 0x18) (1 << 31) | (1 << 12) else self.plainBlock(base)[off / 4], // ROSC STATUS: stable
                cfg.bootram => switch (off) {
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
                cfg.io_bank0 => self.io_irqs.read(off) orelse self.io_bank0[off / 4],
                cfg.pio[0], cfg.pio[1], cfg.pio[2] => self.pios.read(pioBlock(base), off),
                dma_mod.base => self.readDma(off),
                cfg.adc => self.adc.read(off),
                cfg.i2c[0] => self.i2c[0].read(off),
                cfg.i2c[1] => self.i2c[1].read(off),
                cfg.spi[0] => self.spi[0].read(off),
                cfg.spi[1] => self.spi[1].read(off),
                cfg.pwm => self.pwm.read(self.cores[0].cycles, off),
                cfg.uart[0] => self.uart[0].read(self.cores[0].cycles, off),
                cfg.uart[1] => self.uart[1].read(self.cores[0].cycles, off),
                usb_mod.regs_base => self.usb.read32(off),
                cfg.timers[0] => self.timers[0].read(off, self.nowUs()),
                cfg.timers[1] => self.timers[1].read(off, self.nowUs()),
                0x1800_0000 => self.ssi.read(off),
                cfg.rtc => self.rtc.read(off, self.nowUs()),
                cfg.trng => self.trng.read(off, self.cores[0].cycles),
                cfg.hstx_ctrl => self.hstx.readCtrl(off),
                cfg.hstx_fifo => self.hstx.readFifo(off),
                else => blk: {
                    self.reportOnce(base);
                    break :blk self.plainBlock(base)[off / 4];
                },
            };
        }

        fn writeReg(self: *Self, core: u1, addr: u32, v: u32) error{BusFault}!void {
            // Writes to the ROM are ignored (TinyUSB writes EP0's endpoint control, which it has as
            // a null pointer)
            if (addr < cfg.rom_size) return;
            // The XIP cache's maintenance operations: there is no cache to maintain
            if (model == .rp2350 and addr >= 0x1800_0000 and addr < 0x1c00_0000) return;
            if (addr >= 0xd000_0000 and addr < 0xd000_0200) return self.writeSio(core, addr & 0x1ff, v);
            if (!isPeripheral(addr)) return error.BusFault;
            const base = addr & ~@as(u32, 0x3fff);
            const off = regOffset(base, addr & 0xfff);
            // The atomic aliases: XOR at +0x1000, set at +0x2000, clear at +0x3000
            const alias: u2 = @truncate(addr >> 12);
            const old = if (alias == 0)
                0
            else if (pioBlockOf(base)) |n|
                self.pios.peek(n, off) // (without popping a FIFO)
            else if (base == cfg.adc)
                self.adc.peek(off)
            else if (base == cfg.i2c[0] or base == cfg.i2c[1])
                self.i2c[@intFromBool(base == cfg.i2c[1])].peek(off)
            else if (base == cfg.spi[0] or base == cfg.spi[1])
                self.spi[@intFromBool(base == cfg.spi[1])].peek(off)
            else
                try self.readReg(core, base | (addr & 0xfff));
            const val = switch (alias) {
                0 => v,
                1 => old ^ v,
                2 => old | v,
                3 => old & ~v,
            };
            switch (base) {
                cfg.clocks => self.writeClocks(off, val),
                cfg.resets => if (off == 0) {
                    self.resets = val & cfg.resets_mask;
                    if (model == .rp2350 and self.resets & (@as(u32, 1) << hstx_mod.reset_bit) != 0) {
                        self.hstx.reset();
                        self.pins_dirty = true;
                    }
                    if (cfg.reset_trng) |bit| if (self.resets & (@as(u32, 1) << bit) != 0) {
                        self.trng = .{};
                    };
                    // Held in reset: I2C0, I2C1, SPI0, SPI1, UART0 and UART1 are cleared
                    for (0..2) |i| {
                        if (self.resets & (@as(u32, 1) << @intCast(cfg.reset_uart0 + i)) != 0) self.uart[i] = .{ .cycle = self.cores[0].cycles };
                        if (self.resets & (@as(u32, 1) << @intCast(cfg.reset_i2c0 + i)) != 0) self.i2c[i] = .{ .instance = @intCast(i), .cycle = self.cores[0].cycles };
                        if (self.resets & (@as(u32, 1) << @intCast(cfg.reset_spi0 + i)) != 0) self.spi[i] = .{ .instance = @intCast(i), .cycle = self.cores[0].cycles };
                    }
                } else {
                    self.plainBlock(base)[off / 4] = val;
                },
                cfg.uart[0] => self.writeUart(0, off, v, alias),
                cfg.uart[1] => self.writeUart(1, off, v, alias),
                usb_mod.regs_base => self.usb.write32(off, val, v, alias),
                cfg.timers[0] => self.timers[0].write(off, val, v, alias, self.nowUs()),
                cfg.timers[1] => self.timers[1].write(off, val, v, alias, self.nowUs()),
                0x4000_0000 => {},
                0x1800_0000 => self.ssi.write(off, v),
                cfg.rtc => self.rtc.write(off, val, self.nowUs()),
                cfg.trng => self.trng.write(off, val, self.cores[0].cycles),
                cfg.hstx_ctrl => self.hstx.writeCtrl(off, val),
                cfg.hstx_fifo => self.hstx.writeFifo(off, val),
                // IO_QSPI: GPIO_QSPI_SS_CTRL's OUTOVER drives the flash's chip select
                cfg.io_qspi => {
                    self.plainBlock(base)[off / 4] = val;
                    if (model == .rp2040 and off == 0x0c) self.ssi.select((val >> 8) & 3 == 2);
                },
                cfg.psm => {
                    self.plainBlock(base)[off / 4] = val;
                    // FRCE_OFF.PROC1: core 1 is held off, then comes out of reset into the ROM
                    if (off == 0x4) {
                        const off1 = val & (@as(u32, 1) << cfg.psm_proc1) != 0;
                        if (self.core1_off and !off1) self.resetCore1(true);
                        self.core1_off = off1;
                    }
                },
                cfg.io_bank0 => {
                    if (!self.io_irqs.write(off, val, v, alias)) self.io_bank0[off / 4] = val;
                    self.pins_dirty = true;
                    self.pin_masks_stale = true;
                },
                cfg.pads => {
                    self.pads[off / 4] = val;
                    self.pins_dirty = true;
                    self.pin_masks_stale = true;
                },
                cfg.pio[0], cfg.pio[1], cfg.pio[2] => {
                    // Run PIO up to now first, so what is written takes effect from now
                    self.catchUp(self.cores[0].cycles);
                    self.pios.write(self, pioBlock(base), off, val, v, alias);
                    self.pins_dirty = true;
                },
                dma_mod.base => self.writeDma(off, val, v, alias),
                cfg.adc => self.adc.write(self, self.cores[0].cycles, off, val, v),
                cfg.i2c[0], cfg.i2c[1] => self.i2c[@intFromBool(base == cfg.i2c[1])].write(self, self.cores[0].cycles, off, val),
                cfg.spi[0], cfg.spi[1] => {
                    self.spi[@intFromBool(base == cfg.spi[1])].write(self, self.cores[0].cycles, off, val);
                    self.pins_dirty = true;
                },
                cfg.pwm => {
                    self.pwm.write(self, self.cores[0].cycles, off, val, v);
                    self.pins_dirty = true;
                },
                cfg.bootram => switch (off) {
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

        /// Where a register of the block at `base` is, as the RP2350 has it: the RP2040's
        /// IO_BANK0, PIO, PWM, timer, clocks and DMA have some of theirs elsewhere.
        fn regOffset(base: u32, off: u32) u32 {
            if (model != .rp2040) return off;
            return switch (base) {
                // INTR, then PROC0, PROC1 and DORMANT_WAKE's INTE, INTF and INTS: four registers
                // each (the RP2350's have six)
                cfg.io_bank0 => if (off >= 0xf0 and off < 0x190) 0x230 + ((off - 0xf0) / 0x10) * 0x18 + (off & 0xf) else off,
                cfg.pio[0], cfg.pio[1] => if (off >= 0x128 and off < 0x144) off + 0x44 else off, // INTR, IRQn_INTE/F/S
                cfg.pwm => if (off >= 0xa0 and off < 0xb4) off + 0x50 else off, // EN, INTR, INTE/F/S
                cfg.timers[0] => if (off >= 0x34 and off < 0x44) off + 8 else off, // INTR, INTE/F/S
                cfg.clocks => if (off == 0x98 or off == 0x9c) off + 0xc else off, // FC0_STATUS, _RESULT
                dma_mod.base => if (off >= 0x420 and off < 0x450) off + 0x20 else off, // TIMERn on
                else => off,
            };
        }

        /// A DMA register: on the RP2040, a channel's CTRL has its fields packed closer.
        fn readDma(self: *Self, off: u32) u32 {
            if (model == .rp2040) {
                if (isDmaCtrl(off)) return ctrlFrom2350(self.dma.read(off));
                if (off == 0x468) return cfg.num_dma; // N_CHANNELS
            }
            return self.dma.read(off);
        }

        fn writeDma(self: *Self, off: u32, val: u32, raw: u32, alias: u2) void {
            if (model == .rp2040 and isDmaCtrl(off)) return self.dma.write(off, ctrlTo2350(val), ctrlTo2350(raw), alias);
            self.dma.write(off, val, raw, alias);
        }

        fn isDmaCtrl(off: u32) bool {
            return off < 0x400 and switch ((off & 0x3f) / 4) {
                3, 4, 8, 12 => true,
                else => false,
            };
        }

        /// The RP2040's CTRL as the RP2350 has it: INCR_WRITE (5) to 6, RING_SIZE and RING_SEL
        /// (10:6) to 12:8, and CHAIN_TO up to BUSY (24:11) to 26:13.
        fn ctrlTo2350(v: u32) u32 {
            return (v & 0x1f) | ((v >> 5) & 1) << 6 | ((v >> 6) & 0x1f) << 8 | ((v >> 11) & 0x3fff) << 13 | (v & 0xe000_0000);
        }

        fn ctrlFrom2350(v: u32) u32 {
            return (v & 0x1f) | ((v >> 6) & 1) << 5 | ((v >> 8) & 0x1f) << 6 | ((v >> 13) & 0x3fff) << 11 | (v & 0xe000_0000);
        }

        fn writeUart(self: *Self, i: u1, off: u32, v: u32, alias: u2) void {
            const u = &self.uart[i];
            const now = self.cores[0].cycles;
            // DR and ICR act on what is written; the others take the alias's result
            const val = if (alias == 0 or off == 0x00 or off == 0x44) v else switch (alias) {
                1 => u.peek(off) ^ v,
                2 => u.peek(off) | v,
                3 => u.peek(off) & ~v,
                0 => v,
            };
            // What it takes to send goes to the console, and to whatever is on the other end
            if (u.write(now, off, val)) {
                const byte: u8 = @truncate(val);
                self.consoleWrite(if (i == 0) .uart0 else .uart1, &.{byte});
                for (self.uart_devices[0..self.uart_device_count]) |d| if (d.instance == i) d.device.receive(byte);
            }
            self.pins_dirty = true;
        }

        fn pioBlockOf(base: u32) ?usize {
            for (cfg.pio[0..cfg.num_pio], 0..) |b, n| if (b == base) return n;
            return null;
        }

        fn pioBlock(base: u32) usize {
            return pioBlockOf(base).?;
        }

        fn reportOnce(self: *Self, base: u32) void {
            for (cfg.known) |k| if (k == base) return;
            if (self.reported.contains(base)) return;
            self.reported.put(self.gpa, base, {}) catch {};
            self.print(@tagName(model) ++ ": the peripheral at 0x{x:0>8} is not simulated; it keeps what is written\n", .{base});
        }

        fn readClocks(self: *Self, off: u32) u32 {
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
                    else => self.plainBlock(cfg.clocks)[off / 4],
                };
            }
            return switch (off) {
                0xa4 => 1 << 4, // FC0_STATUS: DONE
                0xa8 => 12_000 << 5, // FC0_RESULT: 12 MHz, in kHz
                else => self.plainBlock(cfg.clocks)[off / 4],
            };
        }

        fn writeClocks(self: *Self, off: u32, v: u32) void {
            if (off < 0x78 and off % 12 == 0) self.clk_ctrl[off / 12] = v else self.plainBlock(cfg.clocks)[off / 4] = v;
        }

        // ---- SIO ----------------------------------------------------------------------------------

        /// Where the RP2040's SIO registers are, as the RP2350 has them (GPIO_OUT, OE and their
        /// SET, CLR and XOR are 4 apart, not 8; there are no high GPIOs but the QSPI pins').
        fn sioOffset(off: u32) ?u32 {
            if (model != .rp2040) return off;
            return switch (off) {
                0x10...0x2f => 0x10 + (off - 0x10) / 0x10 * 0x20 + (off & 0xc) * 2,
                0x30...0x4f => null, // the QSPI pins
                else => off,
            };
        }

        /// What SIO's machine-mode timer counts to by now, and what that does to each core's
        /// timer interrupt.
        fn machineTime(self: *Self) u64 {
            const now = self.cores[0].cycles;
            if (self.mtime_ctrl & 1 != 0 and now > self.mtime_at) {
                const per = if (self.mtime_ctrl & 2 != 0) 1 else cfg.cycles_per_us;
                const ticks = (now - self.mtime_at) / per;
                self.mtime +%= ticks;
                self.mtime_at += ticks * per;
            } else if (now < self.mtime_at) {
                self.mtime_at = now;
            }
            return self.mtime;
        }

        /// The cycle a core's platform timer is next due at, to sleep no further than.
        fn machineTimerWake(self: *Self) ?u64 {
            if (!has_mtime or self.mtime_ctrl & 1 == 0) return null;
            const now = self.machineTime();
            const per: u64 = if (self.mtime_ctrl & 2 != 0) 1 else cfg.cycles_per_us;
            var at: ?u64 = null;
            for (self.mtimecmp) |cmp| {
                if (cmp == std.math.maxInt(u64)) continue; // nothing waiting on it
                const c = if (cmp <= now) self.mtime_at else self.mtime_at +| (cmp - now) *| per;
                at = @min(at orelse c, c);
            }
            return at;
        }

        /// Raises or lowers each core's timer interrupt, which it takes where its handler is
        /// ready for it.
        fn machineTimerIrq(self: *Self) void {
            if (!has_mtime) return;
            _ = self.machineTime();
            // A RISC-V core takes it as the standard timer interrupt as well. An Arm one
            // has only SIO's, which goes out with the chip's other interrupts.
            if (riscv) {
                for (&self.cores, 0..) |*core, n| {
                    const bit = @as(u32, 1) << 7; // mip.MTIP
                    if (self.mtime >= self.mtimecmp[n]) core.mip |= bit else core.mip &= ~bit;
                }
            }
        }

        fn writeMachineTimer(self: *Self, core: u1, off: u32, v: u32) void {
            _ = self.machineTime();
            switch (off) {
                0x1a0 => self.mtime_ctrl = v & 7,
                0x1b0 => self.mtime = (self.mtime & ~@as(u64, 0xffff_ffff)) | v,
                0x1b4 => self.mtime = (self.mtime & 0xffff_ffff) | @as(u64, v) << 32,
                0x1b8 => self.mtimecmp[core] = (self.mtimecmp[core] & ~@as(u64, 0xffff_ffff)) | v,
                else => self.mtimecmp[core] = (self.mtimecmp[core] & 0xffff_ffff) | @as(u64, v) << 32,
            }
            self.machineTimerIrq();
        }

        fn readSio(self: *Self, core: u1, sio_off: u32) u32 {
            if (sio_off >= 0x80 and sio_off < 0x100) return self.interps[core][(sio_off - 0x80) / 0x40].read(sio_off & 0x3f);
            if (model == .rp2040 and sio_off >= 0x60 and sio_off < 0x80) return self.dividers[core].read(sio_off);
            const off = sioOffset(sio_off) orelse return 0;
            return switch (off) {
                0x000 => core, // CPUID
                0x004 => @truncate(self.chipInputs()), // GPIO_IN
                0x008 => @truncate(self.chipInputs() >> 32),
                0x010 => @truncate(self.gpio_out),
                0x014 => @truncate(self.gpio_out >> 32),
                0x030 => @truncate(self.gpio_oe),
                0x034 => @truncate(self.gpio_oe >> 32),
                0x1a0 => if (has_mtime) self.mtime_ctrl else 0,
                0x1b0 => if (has_mtime) @truncate(self.machineTime()) else 0,
                0x1b4 => if (has_mtime) @truncate(self.machineTime() >> 32) else 0,
                0x1b8 => if (has_mtime) @truncate(self.mtimecmp[core]) else 0,
                0x1bc => if (has_mtime) @truncate(self.mtimecmp[core] >> 32) else 0,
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

        fn writeSio(self: *Self, core: u1, sio_off: u32, v: u32) void {
            if (sio_off >= 0x80 and sio_off < 0x100) return self.interps[core][(sio_off - 0x80) / 0x40].write(sio_off & 0x3f, v);
            if (model == .rp2040 and sio_off >= 0x60 and sio_off < 0x80) return self.dividers[core].write(sio_off, v);
            const off = sioOffset(sio_off) orelse return;
            self.pins_dirty = true;
            const lo = @as(u64, v);
            const hi = @as(u64, v) << 32;
            switch (off) {
                0x1a0, 0x1b0, 0x1b4, 0x1b8, 0x1bc => if (has_mtime) self.writeMachineTimer(core, off, v),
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

        pub fn coprocessor(self: *Self, core: u1, op: m33.CoprocessorOp) error{Undefined}!u64 {
            switch (op.cp) {
                0 => return self.gpioCoprocessor(op),
                4 => return self.dcp[core].execute(op), // the double-precision coprocessor
                else => return error.Undefined,
            }
        }

        /// The GPIO coprocessor: SIO's GPIO registers, without the bus.
        fn gpioCoprocessor(self: *Self, op: m33.CoprocessorOp) error{Undefined}!u64 {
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

        pub fn sendEvent(self: *Self, core: u1) void {
            const other = &self.cores[core ^ 1];
            other.event = true;
            other.wakeOnEvent();
        }

        // ---- The boot ROM -------------------------------------------------------------------------

        const rom_lookup_addr: u16 = 0x100;
        /// Where the RP2350 keeps rom_table_lookup for the RISC-V cores: a halfword for the data
        /// lookup and, right after it, one for the function lookup.
        const rom_riscv_lookup_addr = 0x7df8;
        const rom_stubs_addr = 0x200;
        /// Where the ROM keeps a pointer to the flash's FLASH_DEVINFO (in BOOTRAM, at `flash_devinfo_addr`).
        const rom_devinfo_ptr_addr = 0x180;
        const flash_devinfo_addr = 0x400e_0100;

        fn buildRom(self: *Self) void {
            const rom = &self.rom;
            std.mem.writeInt(u32, rom[0..4], sram_base + cfg.sram_size, .little);
            rom[0x10] = 'M';
            rom[0x11] = 'u';
            if (model == .rp2040) {
                rom[0x12] = 1; // RP2040
                rom[0x13] = 3; // ROM version (B2)
                self.buildRp2040Tables();
            } else {
                rom[0x12] = 2; // RP2350
                rom[0x13] = 2; // ROM version (A2)
            }
            if (riscv) {
                // The RISC-V side looks rom_table_lookup up at the far end of the ROM, where the
                // chip keeps a jump to it rather than a pointer to one: the same entry serves
                // both the function and the data lookups, which differ only in the mask passed
                std.mem.writeInt(u16, rom[rom_riscv_lookup_addr..][0..2], rom_lookup_addr, .little);
                std.mem.writeInt(u16, rom[rom_riscv_lookup_addr + 2 ..][0..2], rom_lookup_addr, .little);
            } else {
                // The Arm side's pointer, with the bit that says it is Thumb code
                std.mem.writeInt(u16, rom[if (model == .rp2040) 0x18 else 0x16..][0..2], rom_lookup_addr | 1, .little);
            }
            // rom_table_lookup, and a stub a function, each of them the made-up instruction
            // the chip runs itself and a return
            self.writeStub(rom_lookup_addr, 0);
            for (0..self.rom_codes.len) |n| self.writeStub(stubAddr(@intCast(n)) & ~@as(u32, 1), @intCast(n + 1));
            std.mem.writeInt(u32, rom[rom_devinfo_ptr_addr..][0..4], flash_devinfo_addr, .little);
            // Core 1 waits here until it is launched. The answer is 0 until it is, and then
            // where to start, so it asks again until it has one and jumps to it.
            const wait = rom[core1_wait_addr..];
            if (riscv) {
                // (the ROM call; beqz a0, back; jr a0)
                std.mem.writeInt(u32, wait[0..4], h3.asm32.hostCall(core1_wait_call), .little);
                std.mem.writeInt(u32, wait[4..8], h3.asm32.beq(10, 0, -4), .little);
                std.mem.writeInt(u32, wait[8..12], h3.asm32.jalr(0, 10, 0), .little);
            } else {
                // (UDF #core1_wait_call; CMP r0, #0; BEQ back; BX r0)
                std.mem.writeInt(u16, wait[0..2], 0xde00 | @as(u16, core1_wait_call), .little);
                std.mem.writeInt(u16, wait[2..4], 0x2800, .little);
                std.mem.writeInt(u16, wait[4..6], 0xd0fc, .little);
                std.mem.writeInt(u16, wait[6..8], 0x4700, .little);
            }
        }

        /// Writes the stub that stands in for a ROM function: the made-up instruction that has
        /// the chip run it, and a return to the caller.
        fn writeStub(self: *Self, at: u32, imm: u8) void {
            const rom = &self.rom;
            if (riscv) {
                std.mem.writeInt(u32, rom[at..][0..4], h3.asm32.hostCall(imm), .little);
                std.mem.writeInt(u32, rom[at + 4 ..][0..4], h3.asm32.ret(), .little);
            } else {
                std.mem.writeInt(u16, rom[at..][0..2], 0xde00 | @as(u16, imm), .little);
                std.mem.writeInt(u16, rom[at + 2 ..][0..2], 0x4770, .little);
            }
        }

        const core1_wait_addr = 0x80;
        const core1_wait_call = 0xc1;

        /// The RP2040's ROM functions (each with a stub), and its float and double tables'.
        const rp2040_functions = [_]*const [2]u8{
            "P3", "R3", "L3", "T3", "MS", "S4", "MC", "C4", "IF", "EX", "RE", "RP", "FC", "CX", "UB",
        };
        const rom_float_stubs_addr = 0x300;
        const rom_float_call = 0x80;
        const rom_func_table_addr = 0x400;
        const rom_data_table_addr = 0x480;
        const rom_sf_table_addr = 0x500;
        const rom_sd_table_addr = 0x600;

        /// The RP2040's tables, which `rom_table_lookup(table, code)` searches: a code and an
        /// address each, to a 0. The float tables' sizes (in words) are two bytes before them.
        fn buildRp2040Tables(self: *Self) void {
            const rom = &self.rom;
            std.mem.writeInt(u16, rom[0x14..0x16], rom_func_table_addr, .little);
            std.mem.writeInt(u16, rom[0x16..0x18], rom_data_table_addr, .little);
            for (rp2040_functions, 0..) |name, n| {
                const code = @as(u16, name[0]) | @as(u16, name[1]) << 8;
                self.rom_codes[n] = code;
                const at = rom_func_table_addr + n * 4;
                std.mem.writeInt(u16, rom[at..][0..2], code, .little);
                std.mem.writeInt(u16, rom[at + 2 ..][0..2], @intCast(stubAddr(@intCast(n))), .little);
            }
            self.rom_code_count = rp2040_functions.len;
            const data = [_]struct { u16, u16 }{ .{ 'S' | 'F' << 8, rom_sf_table_addr }, .{ 'S' | 'D' << 8, rom_sd_table_addr } };
            for (data, 0..) |d, n| {
                std.mem.writeInt(u16, rom[rom_data_table_addr + n * 4 ..][0..2], d[0], .little);
                std.mem.writeInt(u16, rom[rom_data_table_addr + n * 4 + 2 ..][0..2], d[1], .little);
            }
            // A stub for each float and double function: UDF #(rom_float_call + n); BX LR
            for (0..2 * rom_float.num_entries) |n| {
                const at = rom_float_stubs_addr + n * 4;
                std.mem.writeInt(u16, rom[at..][0..2], 0xde00 | @as(u16, @intCast(rom_float_call + n)), .little);
                std.mem.writeInt(u16, rom[at + 2 ..][0..2], 0x4770, .little);
            }
            for ([2]u32{ rom_sf_table_addr, rom_sd_table_addr }, 0..) |table, t| {
                rom[table - 2] = rom_float.num_entries;
                for (0..rom_float.num_entries) |n| {
                    const stub: u32 = @intCast(rom_float_stubs_addr + (t * rom_float.num_entries + n) * 4 + 1);
                    std.mem.writeInt(u32, rom[table + n * 4 ..][0..4], stub, .little);
                }
            }
        }

        /// `rom_table_lookup(table, code)`, on the RP2040: what `table` has for `code`, or 0.
        fn rp2040Lookup(self: *Self, table: u32, code: u32) u32 {
            var at = table;
            while (at + 4 <= cfg.rom_size) : (at += 4) {
                const c = std.mem.readInt(u16, self.rom[at..][0..2], .little);
                if (c == 0) return 0;
                if (c == code) return std.mem.readInt(u16, self.rom[at + 2 ..][0..2], .little);
            }
            return 0;
        }

        /// Core 1's ROM, waiting to be launched: it echoes what core 0 sends it through the FIFO,
        /// until it has had 0, 0, 1, then the vector table, stack pointer and entry point. It
        /// leaves r0 with the entry point once it has them all (or sleeps until an event if it
        /// has nothing to do, with r0 0).
        fn core1Wait(self: *Self, core: *Core) void {
            setAnswer(core, 0);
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
            if (riscv) {
                // The first word is where its traps go, then its stack and where it starts
                core.mtvec = self.core1_launch[0];
                core.x[2] = self.core1_launch[1];
                core.x[1] = core1_wait_addr;
                core.x[10] = self.core1_launch[2];
            } else {
                core.vtor = self.core1_launch[0] & 0xffff_ff80;
                core.msp = self.core1_launch[1];
                core.r[13] = core.msp;
                core.r[14] = core1_wait_addr | 1;
                core.r[0] = self.core1_launch[2] | 1;
            }
        }

        /// Waiting for an event, for core 1's ROM.
        fn core1Sleep(_: *Self, core: *Core) void {
            if (core.event) core.event = false else core.sleep = if (riscv) .block else .wfe;
        }

        /// Runs a stand-in ROM function, from its `UDF`.
        /// A function's `n`th argument: r0 upwards on the Arm side, a0 upwards on the RISC-V
        /// one. What it answers with goes in the first of them either way.
        inline fn argOf(core: *const Core, n: u32) u32 {
            return if (riscv) core.x[10 + n] else core.r[n];
        }

        inline fn setAnswer(core: *Core, v: u32) void {
            if (riscv) core.x[10] = v else core.r[0] = v;
        }

        /// Where the stub for the `n`th ROM function sits. The Arm side's stubs are two
        /// sixteen-bit instructions and are called with the Thumb bit set; the RISC-V side's
        /// are two of thirty-two bits.
        fn stubAddr(n: u32) u32 {
            return rom_stubs_addr + n * (if (riscv) 8 else 4) + (if (riscv) 0 else 1);
        }

        pub fn hostCall(self: *Self, core: *Core, imm: u8) bool {
            if (core.programCounter() >= cfg.rom_size) return false;
            if (imm == core1_wait_call) {
                if (core.core_id != 1) return false;
                self.core1Wait(core);
                return true;
            }
            if (model == .rp2040 and imm >= rom_float_call and imm < rom_float_call + 2 * rom_float.num_entries) {
                const n = imm - rom_float_call;
                const entry: rom_float.Entry = @fromBackingInt(@intCast(n % rom_float.num_entries));
                const flags = if (n < rom_float.num_entries) rom_float.call(false, entry, &core.r) else rom_float.call(true, entry, &core.r);
                if (flags) |f| core.apsr = (core.apsr & 0x0fff_ffff) | f;
                return true;
            }
            if (imm > self.rom_codes.len) return false;
            if (model == .rp2040 and imm == 0) {
                setAnswer(core, self.rp2040Lookup(argOf(core, 0), argOf(core, 1)));
                return true;
            }
            if (imm == 0) {
                // rom_table_lookup(code, mask): a stub for each function; no data
                const code: u16 = @truncate(argOf(core, 0));
                const mask = argOf(core, 1);
                if (mask & 0x40 != 0) {
                    if (code == 'F' | 'D' << 8) {
                        setAnswer(core, rom_devinfo_ptr_addr); // FLASH_DEVINFO16_PTR
                        return true;
                    }
                    self.print("rp2350: ROM data '{c}{c}' is not simulated\n", .{ @as(u8, @truncate(code)), @as(u8, @truncate(code >> 8)) });
                    setAnswer(core, 0);
                    return true;
                }
                const n = for (self.rom_codes[0..self.rom_code_count], 0..) |c, i| {
                    if (c == code) break i;
                } else blk: {
                    if (self.rom_code_count == self.rom_codes.len) {
                        setAnswer(core, 0);
                        return true;
                    }
                    self.rom_codes[self.rom_code_count] = code;
                    self.rom_code_count += 1;
                    break :blk self.rom_code_count - 1;
                };
                setAnswer(core, stubAddr(@intCast(n)));
                return true;
            }
            const code = self.rom_codes[imm - 1];
            const args = [4]u32{ argOf(core, 0), argOf(core, 1), argOf(core, 2), argOf(core, 3) };
            setAnswer(core, self.romFunction(&args, code));
            return true;
        }

        /// The flash from `offset` for `count` bytes, if it is all there.
        fn flashRange(self: *Self, offset: u32, count: u32) ?[]u8 {
            const off = offset & 0x00ff_ffff;
            if (off > self.flash.len or count > self.flash.len - off) return null;
            return self.flash[off..][0..count];
        }

        /// Runs a ROM function, given its first four arguments: r0 to r3 on the Arm side, a0 to
        /// a3 on the RISC-V one, which is the only difference between the two in calling one.
        fn romFunction(self: *Self, args: *const [4]u32, code: u16) u32 {
            const c1: u8 = @truncate(code);
            const c2: u8 = @truncate(code >> 8);
            switch (code) {
                'S' | 'R' << 8 => return 0, // bootrom_state_reset
                'P' | '3' << 8 => return @popCount(args[0]),
                'R' | '3' << 8 => return @bitReverse(args[0]),
                'L' | '3' << 8 => return @clz(args[0]),
                'T' | '3' << 8 => return @ctz(args[0]),
                'M' | 'S' << 8, 'S' | '4' << 8 => {
                    // memset(ptr, c, n), memset4: returns ptr
                    const ptr = args[0];
                    if (self.writableMemory(ptr, args[2])) |m| {
                        @memset(m, @truncate(args[1]));
                    } else for (0..args[2]) |i| self.write8(0, ptr +% @as(u32, @intCast(i)), @truncate(args[1])) catch break;
                    return ptr;
                },
                'M' | 'C' << 8, 'C' | '4' << 8 => {
                    // memcpy(dest, src, n), memcpy44: returns dest
                    const dest = args[0];
                    const src = args[1];
                    const n = args[2];
                    if (self.writableMemory(dest, n)) |d| if (self.memory(src, n)) |sm| {
                        @memmove(d, sm);
                        return dest;
                    };
                    for (0..n) |i| {
                        const at: u32 = @intCast(i);
                        self.write8(0, dest +% at, self.read8(0, src +% at) catch 0) catch break;
                    }
                    return dest;
                },
                'F' | 'C' << 8, 'I' | 'F' << 8, 'E' | 'X' << 8, 'C' | 'X' << 8 => return 0, // flash XIP set up
                'R' | 'E' << 8 => {
                    // flash_range_erase(offset, count, block size, command): erased flash is all 1s
                    const range = self.flashRange(args[0], args[1]) orelse return 0;
                    @memset(range, 0xff);
                    self.flash_written = true;
                    return 0;
                },
                'R' | 'P' << 8 => {
                    // flash_range_program(offset, data, count): programming only clears bits
                    const range = self.flashRange(args[0], args[2]) orelse return 0;
                    for (range, 0..) |*b, i| b.* &= (self.read8(0, args[1] +% @as(u32, @intCast(i))) catch 0xff);
                    self.flash_written = true;
                    return 0;
                },
                'G' | 'S' << 8 => {
                    // get_sys_info(out, words, flags): the chip's information (SYS_INFO_CHIP_INFO)
                    const out = args[0];
                    if (args[2] & 1 == 0 or args[1] < 4) return 0;
                    const words = [4]u32{ 1, 1, @truncate(self.unique_id), @truncate(self.unique_id >> 32) }; // what it gives, the package, the chip's ID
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
}

/// The Pico's serial ports.
/// Where the window's console reads: the UARTs, the USB serial port, and (what they sent and got
/// back) the SPIs.
pub const SerialPort = enum {
    uart0,
    uart1,
    usb,
    spi0,
    spi1,
    i2c0,
    i2c1,

    /// Whether it is a port the board talks out of rather than a bus it drives devices over. The
    /// boot log comes out of one of these, which is why a window puts their tabs first.
    pub fn isConsole(self: SerialPort) bool {
        return switch (self) {
            .uart0, .uart1, .usb => true,
            .spi0, .spi1, .i2c0, .i2c1 => false,
        };
    }
};

const I2cLog = bus_log.I2cLog;
const SpiLog = bus_log.SpiLog;

/// What the Pico prints, on its UARTs and its USB serial port: on stdout, or kept for a window
/// to show (`captureConsole`), each port's apart.
pub const Console = struct {
    to_stdout: bool = true,
    out: [std.enums.values(SerialPort).len]std.ArrayListUnmanaged(u8) = @splat(.empty),

    /// The most kept, before the oldest goes.
    const max_kept = 1024 * 1024;

    fn keep(self: *Console, gpa: std.mem.Allocator, port: SerialPort, bytes: []const u8) void {
        const out = &self.out[@backingInt(port)];
        if (out.items.len + bytes.len > max_kept) out.clearRetainingCapacity();
        out.appendSlice(gpa, bytes) catch {};
    }

    /// Takes what has been printed on `port` since it was last taken (to free, with `gpa`).
    pub fn take(self: *Console, gpa: std.mem.Allocator, port: SerialPort) []u8 {
        return self.out[@backingInt(port)].toOwnedSlice(gpa) catch &.{};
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

/// The RP2040's SSI, with the flash on it: what the SDK sends it directly (not through XIP),
/// byte by byte. The flash answers its unique ID command (RUID, 0x4b); everything else reads 0
/// (its status registers: idle, nothing to wait for).
pub const Ssi = struct {
    /// The flash's unique ID (most significant byte first).
    unique_id: u64 = default_unique_id,
    rx: [16]u8 = @splat(0),
    rx_count: u5 = 0,
    rx_head: u4 = 0,
    /// The byte of the command the flash is on, and the command.
    index: u32 = 0,
    command: u8 = 0,

    fn read(self: *Ssi, off: u32) u32 {
        return switch (off) {
            0x24 => self.rx_count, // RXFLR
            0x28 => 0x6 | @as(u32, @intFromBool(self.rx_count != 0)) << 3, // SR: TFNF, TFE, RFNE
            0x60 => blk: {
                if (self.rx_count == 0) break :blk 0;
                const v = self.rx[self.rx_head];
                self.rx_head +%= 1;
                self.rx_count -= 1;
                break :blk v;
            },
            else => 0,
        };
    }

    fn write(self: *Ssi, off: u32, v: u32) void {
        switch (off) {
            0x08 => self.index = 0, // SSIENR: (re)configured, between commands
            0x60 => {
                const b: u8 = @truncate(v);
                if (self.index == 0) self.command = b;
                const reply: u8 = if (self.command == 0x4b and self.index >= 5 and self.index < 13) @truncate(self.unique_id >> @intCast(8 * (12 - self.index))) else 0;
                self.index += 1;
                if (self.rx_count == 16) return;
                self.rx[self.rx_head +% @as(u4, @truncate(self.rx_count))] = reply;
                self.rx_count += 1;
            },
            else => {},
        }
    }

    /// Its chip select, forced low (`true`) or released: a new command starts.
    fn select(self: *Ssi, low: bool) void {
        _ = low;
        self.index = 0;
    }
};

/// The RP2040's SIO divider (each core has one): its result is ready at once (the SDK waits
/// the eight cycles it takes before reading it).
pub const Divider = struct {
    dividend: u32 = 0,
    divisor: u32 = 0,
    quotient: u32 = 0,
    remainder: u32 = 0,
    /// Written since the quotient was last read (as an interrupt handler saving it checks).
    dirty: bool = false,

    fn read(self: *Divider, off: u32) u32 {
        return switch (off) {
            0x60, 0x68 => self.dividend,
            0x64, 0x6c => self.divisor,
            0x70 => blk: {
                self.dirty = false;
                break :blk self.quotient;
            },
            0x74 => self.remainder,
            0x78 => 1 | @as(u32, @intFromBool(self.dirty)) << 1, // CSR: READY, DIRTY
            else => 0,
        };
    }

    fn write(self: *Divider, off: u32, v: u32) void {
        self.dirty = true;
        switch (off) {
            0x60, 0x68 => self.dividend = v,
            0x64, 0x6c => self.divisor = v,
            0x70 => {
                self.quotient = v;
                return;
            },
            0x74 => {
                self.remainder = v;
                return;
            },
            else => return,
        }
        if (off >= 0x68) self.divideSigned() else self.divideUnsigned();
    }

    fn divideUnsigned(self: *Divider) void {
        if (self.divisor == 0) {
            self.quotient = 0xffff_ffff;
            self.remainder = self.dividend;
            return;
        }
        self.quotient = self.dividend / self.divisor;
        self.remainder = self.dividend % self.divisor;
    }

    fn divideSigned(self: *Divider) void {
        const n: i32 = @bitCast(self.dividend);
        const d: i32 = @bitCast(self.divisor);
        if (d == 0) {
            self.quotient = if (n < 0) 1 else 0xffff_ffff;
            self.remainder = self.dividend;
            return;
        }
        if (n == std.math.minInt(i32) and d == -1) {
            self.quotient = self.dividend;
            self.remainder = 0;
            return;
        }
        self.quotient = @bitCast(@divTrunc(n, d));
        self.remainder = @bitCast(@rem(n, d));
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
    try std.testing.expectEqual(Rp2350.Core.Halt.breakpoint, chip.cores[0].halted.?);
    try std.testing.expectEqual(@as(u32, 1 << 25), chip.cores[0].r[1] & (1 << 25));
    try std.testing.expectEqualStrings("[0.000 ms] GP25 = 0\n[0.000 ms] GP25 = 1\n", log.buffered());
}

test "the RP2040 boots past its boot2, and has its divider, interpolators and ROM" {
    // At 0x10000100: 100 / 7 on the divider into r0, r1; INTERP0 lane 0 masking 0x123 to
    // bits 4..7 plus 0x1000 into r2; popcount(0xf0f0) and 1.5 + 2.25 through the ROM's
    // tables into r4, r5; BKPT
    const hex = "0020042009010010144f6420b8660720f866386f796f124e124bf362124b3360124bb360326a07b41423188818231b880f49984705460f48a847044607bc07b41623188818231b880b49984703680b480b499847054607bc00be0000000000d0800000d0801c0000230100000010000050330000f0f00000534600000000c03f00001040";
    var image: [hex.len / 2]u8 = undefined;
    _ = try std.fmt.hexToBytes(&image, hex);
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    @memcpy(chip.flash[0x100..][0..image.len], &image);
    chip.boot();
    for (0..200) |_| {
        chip.step();
        if (chip.cores[0].halted != null) break;
    }
    const r = &chip.cores[0].r;
    try std.testing.expectEqual(Rp2040.Core.Halt.breakpoint, chip.cores[0].halted.?);
    try std.testing.expectEqual(@as(u32, 14), r[0]);
    try std.testing.expectEqual(@as(u32, 2), r[1]);
    try std.testing.expectEqual(@as(u32, 0x1020), r[2]);
    try std.testing.expectEqual(@as(u32, 8), r[4]);
    try std.testing.expectEqual(@as(f32, 3.75), @as(f32, @bitCast(r[5])));
}

test {
    _ = @import("interp.zig");
    _ = @import("rom_float.zig");
    _ = @import("rtc.zig");
    _ = @import("trng.zig");
    _ = @import("../devices/cyw43_gspi.zig");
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
    try std.testing.expectEqual(Rp2350.Core.Halt.breakpoint, c1.halted.?);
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

test "a UART sends a frame on its TX pin, bit by bit, and what is typed comes in on RX" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.captureConsole();
    try chip.startTrace();
    chip.boot();
    std.mem.writeInt(u16, chip.sram[0..2], 0xe7fe, .little); // B .
    chip.cores[0].r[15] = sram_base;
    const uart0 = Rp2350.cfg.uart[0];
    try chip.write32(0, Rp2350.cfg.io_bank0 + 0x04, 2); // GPIO0: UART0's TX
    try chip.write32(0, Rp2350.cfg.io_bank0 + 0x0c, 2); // GPIO1: its RX
    try chip.write32(0, uart0 + 0x24, 1); // IBRD 1: 16 cycles a bit
    try chip.write32(0, uart0 + 0x2c, 0x70); // 8N1, its FIFOs on
    try chip.write32(0, uart0 + 0x30, 0x301); // UARTEN, TXE, RXE
    chip.update();
    try std.testing.expect(chip.pinLevels() & 0b11 == 0b11); // both idle high
    var role_buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("UART0 TX", chip.trace.?.roles[0].name(&role_buf));
    try std.testing.expectEqualStrings("UART0 RX", chip.trace.?.roles[1].name(&role_buf));
    try std.testing.expectEqualStrings("", chip.trace.?.roles[2].name(&role_buf));
    // GP1 is the terminal's (not an input its buttons drive)
    try std.testing.expect(chip.inputPins() & 0b10 == 0);
    try chip.write32(0, uart0, 'A');
    const out = chip.console.take(std.testing.allocator, .uart0);
    defer std.testing.allocator.free(out);
    try std.testing.expectEqualStrings("A", out);
    try std.testing.expect(try chip.read32(0, uart0 + 0x18) & (1 << 3) != 0); // BUSY
    for (0..400) |_| chip.step();
    try std.testing.expect(try chip.read32(0, uart0 + 0x18) & (1 << 3) == 0);
    // 'A' (0x41): start, 1, 0, 0, 0, 0, 0, 1, 0, stop: six edges on GP0
    const t = chip.trace.?;
    var edges: usize = 0;
    var level = true;
    for (0..t.changes.len) |i| {
        const ch = t.changes.get(i);
        if (ch.defined & 1 == 0) continue;
        const now = ch.levels & 1 != 0;
        if (now != level) edges += 1;
        level = now;
    }
    try std.testing.expectEqual(@as(usize, 6), edges);
    try std.testing.expect(t.at(t.changes.get(t.changes.len - 1).at_us).outputs & 1 != 0);

    // Typed, it comes in on GP1 (its start bit first), and then from DR
    chip.typeInput(.uart0, "z");
    chip.update();
    try std.testing.expect(chip.pinLevels() & 0b10 == 0);
    for (0..400) |_| chip.step();
    try std.testing.expect(chip.pinLevels() & 0b10 != 0);
    try std.testing.expectEqual(@as(u32, 'z'), try chip.read32(0, uart0) & 0xff);
}

test "what an SPI sends and gets back is written for the window, a line a transfer, and its pins are labelled" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.captureConsole();
    try chip.startTrace();
    chip.boot();
    std.mem.writeInt(u16, chip.sram[0..2], 0xe7fe, .little); // B .
    chip.cores[0].r[15] = sram_base;
    const spi0 = Rp2350.cfg.spi[0];
    // As the SDK's spi_flash example has it: GP16, GP18 and GP19 SPI0's, and GP17 (CSn) the SIO's
    for ([_]u32{ 16, 18, 19 }) |pin| try chip.write32(0, Rp2350.cfg.io_bank0 + pin * 8 + 4, 1);
    try chip.write32(0, Rp2350.cfg.io_bank0 + 17 * 8 + 4, 5);
    try chip.write32(0, 0xd000_0018, 1 << 17); // GPIO_OUT_SET: CSn high
    try chip.write32(0, 0xd000_0038, 1 << 17); // GPIO_OE_SET
    try chip.write32(0, spi0 + 0x00, 7); // CR0: 8 bits
    try chip.write32(0, spi0 + 0x10, 2); // CPSR: 2
    try chip.write32(0, spi0 + 0x04, 2); // CR1: SSE
    chip.update();
    try std.testing.expect(chip.serialAvailable(.spi0));
    try std.testing.expect(!chip.serialAvailable(.spi1));
    var role_buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("SPI0 RX", chip.trace.?.roles[16].name(&role_buf));
    try std.testing.expectEqualStrings("SPI0 CSn", chip.trace.?.roles[17].name(&role_buf));
    try std.testing.expectEqualStrings("SPI0 SCK", chip.trace.?.roles[18].name(&role_buf));
    // RX is a device's to drive (not its buttons')
    try std.testing.expect(chip.inputPins() & (1 << 16) == 0);

    try chip.write32(0, 0xd000_0020, 1 << 17); // GPIO_OUT_CLR: CSn low
    try chip.write32(0, spi0 + 0x08, 0x9f);
    try chip.write32(0, spi0 + 0x08, 0x00);
    for (0..400) |_| chip.step();
    try chip.write32(0, 0xd000_0018, 1 << 17); // CSn high: the transfer ends
    chip.step();
    const out = chip.console.take(std.testing.allocator, .spi0);
    defer std.testing.allocator.free(out);
    try std.testing.expectEqualStrings("TX 9F 00  RX 00 00\n\n", out);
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

test "the RP2040's flash answers its unique ID command with the chip's ID, as it is set" {
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.setUniqueId(0x0123_4567_89ab_cdef);
    // RUID (0x4b), four dummy bytes, then the ID's eight bytes, most significant first
    chip.ssi.select(true);
    for (0..13) |i| chip.ssi.write(0x60, if (i == 0) 0x4b else 0);
    var id: [13]u8 = undefined;
    for (&id) |*b| b.* = @truncate(chip.ssi.read(0x60));
    try std.testing.expectEqualSlices(u8, &.{ 0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef }, id[5..]);
    try std.testing.expectEqual(@as(u64, 0x0123_4567_89ab_cdef), chip.unique_id);
}

test "the temperature sensor reads the chip's temperature" {
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.adc.cs |= 2; // TS_EN
    const at27 = chip.adcInput(4);
    try std.testing.expectEqual(adc_mod.fromMillivolts(706), at27);
    chip.temperature_c = 60;
    // 60°C: 706 - 33 * 1.721 = 649 mV
    try std.testing.expectEqual(adc_mod.fromMillivolts(649), chip.adcInput(4));
}

test "a core polling a UART until its FIFO has room skips ahead to when it has, at the baud rate" {
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.captureConsole();
    chip.boot();
    const uart0 = Rp2040.cfg.uart[0];
    try chip.write32(0, uart0 + 0x24, 67); // IBRD 67, FBRD 52: 115200 baud at 125 MHz
    try chip.write32(0, uart0 + 0x28, 52);
    try chip.write32(0, uart0 + 0x2c, 0x70); // 8N1, its FIFOs on
    try chip.write32(0, uart0 + 0x30, 0x101); // UARTEN, TXE
    // uart_putc, for ever: wait for room (TXFF clear), then send
    const code = [_]u16{
        0x6982, // loop: LDR r2, [r0, #0x18] (FR)
        0x0692, // LSLS r2, r2, #26 (TXFF into N)
        0xd4fc, // BMI loop
        0x6001, // STR r1, [r0]
        0xe7fa, // B loop
    };
    for (code, 0..) |hw, i| std.mem.writeInt(u16, chip.sram[i * 2 ..][0..2], hw, .little);
    const core = &chip.cores[0];
    core.r[0] = uart0;
    core.r[1] = 'x';
    core.r[15] = sram_base;
    const start = chip.nowUs();
    var sent: usize = 0;
    var steps: usize = 0;
    while (sent < 96) : (steps += 1) {
        chip.step();
        const out = chip.console.take(std.testing.allocator, .uart0);
        defer std.testing.allocator.free(out);
        sent += out.len;
    }
    // Round its loop a few times a character, not thousands (a frame is 10,720 cycles)
    try std.testing.expect(steps < 96 * 40);
    // And the 64 past the FIFO's 32 at the baud rate: a frame (86 us) each
    const us = chip.nowUs() - start;
    try std.testing.expect(us >= 63 * 85 and us <= 65 * 87);
}

test "a pin set up for the ADC is its input, named for it, and reads the voltage set on it" {
    inline for (.{ Rp2040, Rp2350 }) |Chip_| {
        const chip = try Chip_.init(std.testing.allocator, 64 * 1024);
        defer chip.deinit();
        try chip.startTrace();
        chip.boot();
        // As adc_gpio_init(26) has it: no function, no pulls, its input off
        const io = Chip_.cfg.io_bank0;
        try chip.write32(0, io + 26 * 8 + 4, 0x1f);
        try chip.write32(0, Chip_.cfg.pads + 4 * (1 + 26), 0);
        chip.update();
        var buf: [16]u8 = undefined;
        try std.testing.expectEqualStrings("ADC0", chip.trace.?.roles[26].name(&buf));
        try std.testing.expectEqualStrings("", chip.trace.?.roles[27].name(&buf)); // (as it was reset)
        // Floating, then 1.65 V: half the reference
        try std.testing.expectEqual(@as(u16, 0), chip.adcInput(0));
        try std.testing.expectEqual(SignalTrace.Change.no_mv, chip.trace.?.latest().analog_mv[0]);
        chip.setAnalogInputs(.{ 1650, 0, 0 });
        try std.testing.expectEqual(@as(u16, 2048), chip.adcInput(0));
        try std.testing.expectEqual(@as(u16, 1650), chip.trace.?.latest().analog_mv[0]);
        // Driven as an output, it reads its level
        try chip.write32(0, io + 26 * 8 + 4, 5); // SIO
        chip.gpio_oe |= 1 << 26;
        chip.pins_dirty = true;
        chip.update();
        try std.testing.expectEqual(@as(u16, 0), chip.adcInput(0));
        try std.testing.expectEqualStrings("", chip.trace.?.roles[26].name(&buf));
    }
}

test "what an I2C does on its bus is written for the window, a line a transfer" {
    const Mem = struct {
        i2c_addr: u7 = 0x50,
        i2c_first: bool = false,
        i2c_reg: u8 = 0,
        regs: [256]u8 = @splat(0),
        const R = i2c_bus.RegisterDevice(@This());
        pub const i2cAcks = R.i2cAcks;
        pub const i2cStart = R.i2cStart;
        pub const i2cWrite = R.i2cWrite;
        pub const i2cRead = R.i2cRead;
        pub const i2cStop = R.i2cStop;
        pub fn readReg(self: *@This(), reg: u8) u8 {
            return self.regs[reg];
        }
        pub fn writeReg(self: *@This(), reg: u8, v: u8) void {
            self.regs[reg] = v;
        }
    };
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.captureConsole();
    try chip.startTrace();
    chip.boot();
    std.mem.writeInt(u16, chip.sram[0..2], 0xe7fe, .little); // B .
    chip.cores[0].r[15] = sram_base;
    var mem: Mem = .{};
    mem.regs[1] = 0xab;
    mem.regs[2] = 0xcd;
    try chip.attachI2c(i2c_bus.Device.of(Mem, &mem), 0);
    // GP4 and GP5: I2C0's SDA and SCL
    for ([_]u32{ 4, 5 }) |pin| try chip.write32(0, Rp2040.cfg.io_bank0 + pin * 8 + 4, 3);
    chip.update();
    try std.testing.expect(chip.serialAvailable(.i2c0));
    try std.testing.expect(!chip.serialAvailable(.i2c1));
    const i2c0 = Rp2040.cfg.i2c[0];
    try chip.write32(0, i2c0 + 0x04, 0x50); // TAR
    try chip.write32(0, i2c0 + 0x6c, 1); // ENABLE
    // Register 1 written, then two read back (a RESTART between), and a STOP
    for ([_]u32{ 0x01, 0x100, 0x300 }) |cmd| try chip.write32(0, i2c0 + 0x10, cmd);
    for (0..20_000) |_| chip.step();
    // Its SDA and SCL went up and down for it, as the chip drove them, and are high again
    const t = chip.trace.?;
    var edges: [2]usize = @splat(0);
    var last = t.initial.levels;
    for (0..t.changes.len) |i| {
        const c = t.changes.get(i);
        for (&edges, [_]u6{ 4, 5 }) |*e, pin| if ((c.levels ^ last) >> pin & 1 != 0) {
            e.* += 1;
        };
        last = c.levels;
    }
    // (SCL: a rise and fall each bit of the 4 bytes, and the RESTART's and STOP's)
    try std.testing.expect(edges[1] >= 2 * 9 * 4);
    try std.testing.expect(edges[0] >= 8);
    try std.testing.expect(t.latest().outputs & 0x30 == 0x30);
    try std.testing.expect(t.latest().levels & 0x30 == 0x30);
    // And nothing at 0x51
    try chip.write32(0, i2c0 + 0x6c, 0);
    try chip.write32(0, i2c0 + 0x04, 0x51);
    try chip.write32(0, i2c0 + 0x6c, 1);
    try chip.write32(0, i2c0 + 0x10, 0x200);
    for (0..20_000) |_| chip.step();
    const out = chip.console.take(std.testing.allocator, .i2c0);
    defer std.testing.allocator.free(out);
    try std.testing.expectEqualStrings("50 W 01  50 R AB CD\n51 W NACK\n", out);
}

test "SPI devices on one bus are each selected by their own chip select" {
    const Dev = struct {
        answer: u16,
        selected: bool = false,
        pub fn spiSelect(self: *@This(), sel: bool) void {
            self.selected = sel;
        }
        pub fn spiTransfer(self: *@This(), _: u16, _: u5) u16 {
            return self.answer;
        }
    };
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();
    var a: Dev = .{ .answer = 0xaa };
    var b: Dev = .{ .answer = 0xbb };
    // One on the bus's chip select (the SDK's GPIO by SCK, GP17), one selected by GP20
    try chip.attachSpi(spi_bus.Device.of(Dev, &a), 0, null);
    try chip.attachSpi(spi_bus.Device.of(Dev, &b), 0, 20);
    for ([_]u32{ 16, 18, 19 }) |pin| try chip.write32(0, Rp2350.cfg.io_bank0 + pin * 8 + 4, 1);
    for ([_]u32{ 17, 20 }) |pin| try chip.write32(0, Rp2350.cfg.io_bank0 + pin * 8 + 4, 5);
    try chip.write32(0, 0xd000_0018, 1 << 17 | 1 << 20); // GPIO_OUT_SET: both high
    try chip.write32(0, 0xd000_0038, 1 << 17 | 1 << 20); // GPIO_OE_SET
    chip.update();
    try std.testing.expectEqual(@as(u16, 0), chip.spiTransfer(0, 0, 8));
    try chip.write32(0, 0xd000_0020, 1 << 17); // GPIO_OUT_CLR: GP17 low
    try std.testing.expectEqual(@as(u16, 0xaa), chip.spiTransfer(0, 0, 8));
    try std.testing.expect(a.selected and !b.selected);
    try chip.write32(0, 0xd000_0018, 1 << 17);
    try chip.write32(0, 0xd000_0020, 1 << 20); // GP20 low
    try std.testing.expectEqual(@as(u16, 0xbb), chip.spiTransfer(0, 0, 8));
    try std.testing.expect(!a.selected and b.selected);
    // (Not on SPI1)
    try std.testing.expectEqual(@as(u16, 0), chip.spiTransfer(1, 0, 8));
}

test "the pins the firmware has each bus on: a UART's, an I2C's, and an SPI's" {
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();
    // GP0 and GP1 UART0 (function 2), GP8 and GP9 I2C0 (3), GP16 to GP19 SPI0 (1)
    for ([_]u32{ 0, 1 }) |pin| try chip.write32(0, Rp2040.cfg.io_bank0 + pin * 8 + 4, 2);
    for ([_]u32{ 8, 9 }) |pin| try chip.write32(0, Rp2040.cfg.io_bank0 + pin * 8 + 4, 3);
    for ([_]u32{ 16, 17, 18, 19 }) |pin| try chip.write32(0, Rp2040.cfg.io_bank0 + pin * 8 + 4, 1);
    chip.update();
    try std.testing.expectEqual(@as(u64, 0x3), chip.busPins(.uart, 0));
    try std.testing.expectEqual(@as(u64, 0), chip.busPins(.uart, 1));
    try std.testing.expectEqual(@as(u64, 0x300), chip.busPins(.i2c, 0));
    try std.testing.expectEqual(@as(u64, 0xf0000), chip.busPins(.spi, 0));
    try std.testing.expectEqual(@as(u64, 0x3), chip.uartPins(0).tx | chip.uartPins(0).rx);
}

test "a display reads its D/C pin from a GPIO, and drives its BUSY pin" {
    const pin_devices = @import("../devices/pin_devices.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    var d: pin_devices.PinDevice = .init(.ssd1680, .spi1, .{ .cs = 9 });
    try d.attach(chip);
    chip.boot();
    std.mem.writeInt(u16, chip.sram[0..2], 0xe7fe, .little); // B .
    chip.cores[0].r[15] = sram_base;
    // As Waveshare's Pico e-paper board has it: GP10 and GP11 SPI1's; GP9 (CS), GP8 (D/C) and
    // GP13 (BUSY) the SIO's
    for ([_]u32{ 10, 11 }) |pin| try chip.write32(0, Rp2350.cfg.io_bank0 + pin * 8 + 4, 1);
    for ([_]u32{ 8, 9, 13 }) |pin| try chip.write32(0, Rp2350.cfg.io_bank0 + pin * 8 + 4, 5);
    try chip.write32(0, 0xd000_0018, 1 << 9); // GPIO_OUT_SET: CS high
    try chip.write32(0, 0xd000_0038, (1 << 8) | (1 << 9)); // GPIO_OE_SET
    // BUSY low, though pulled up
    try chip.write32(0, Rp2350.cfg.pads + 4 + 13 * 4, 0x48); // IE, PUE
    chip.update();
    try std.testing.expect(chip.pinLevels() & (1 << 13) == 0);
    const spi1 = Rp2350.cfg.spi[1];
    try chip.write32(0, spi1 + 0x00, 7); // CR0: 8 bits
    try chip.write32(0, spi1 + 0x10, 2); // CPSR: 2
    try chip.write32(0, spi1 + 0x04, 2); // CR1: SSE
    const send = struct {
        fn f(c: *Rp2350, is_data: bool, b: u8) !void {
            try c.write32(0, if (is_data) 0xd000_0018 else 0xd000_0020, 1 << 8);
            try c.write32(0, 0xd000_0020, 1 << 9);
            try c.write32(0, spi1 + 0x08, b);
            for (0..100) |_| c.step();
            try c.write32(0, 0xd000_0018, 1 << 9);
            c.step();
        }
    }.f;
    try send(chip, false, 0x24);
    try send(chip, true, 0x00);
    try send(chip, false, 0x20);
    try std.testing.expectEqual(@as(u32, 1), d.model.ssd1680.updates);
    try std.testing.expect(d.model.ssd1680.black(0, 121));
}

test "a device on a PWM pin is shown its edges: an LED is lit by the duty cycle, a servo turns to the pulse" {
    const led_dev = @import("../devices/led.zig");
    const servo_dev = @import("../devices/servo.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();

    // An LED on GP2 (slice 1, channel A) and a servo on GP4 (slice 2, channel A)
    var led: led_dev.Led = .{};
    led.channel_pins = .{ 2, 0, 0 };
    var servo: servo_dev.Servo = .{};
    servo.data_pin = 4;
    try chip.attachPins(led.pinWatcher());
    try chip.attachPins(servo.pinWatcher());

    const io = Rp2350.cfg.io_bank0;
    const pwm = Rp2350.cfg.pwm;
    const mhz = Rp2350.cfg.cycles_per_us;
    try chip.write32(0, io + 2 * 8 + 4, 4); // GP2 on PWM
    try chip.write32(0, io + 4 * 8 + 4, 4); // GP4 on PWM
    // The LED's slice: a kilohertz of 1000 counts, a quarter of them lit
    try chip.write32(0, pwm + 1 * 0x14 + 0x10, mhz - 1);
    try chip.write32(0, pwm + 1 * 0x14 + 0x0c, mhz / 4);
    try chip.write32(0, pwm + 1 * 0x14 + 0x00, 1);
    // The servo's: 20 ms between pulses, each 2 ms long, which is hard over one way. (The
    // divider takes the counter down to a megahertz, so a count is a microsecond.)
    try chip.write32(0, pwm + 2 * 0x14 + 0x04, mhz << 4);
    try chip.write32(0, pwm + 2 * 0x14 + 0x10, 20_000 - 1);
    try chip.write32(0, pwm + 2 * 0x14 + 0x0c, 2_000);
    try chip.write32(0, pwm + 2 * 0x14 + 0x00, 1);
    chip.pins_dirty = true;
    chip.update();

    // 60 ms of it, in steps a core would take between looks
    const step = 16 * mhz;
    while (chip.cores[0].cycles < 60_000 * mhz) {
        chip.cores[0].cycles += step;
        chip.update();
    }

    // The LED saw a quarter of the time high, whatever the core was doing meanwhile
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), led.brightness[0], 0.02);
    // And the servo was asked for hard over: 2 ms, 90° from the middle
    try std.testing.expect(servo.pulse_us != null);
    try std.testing.expectApproxEqAbs(@as(f32, 2000), servo.pulse_us.?, 2);
    try std.testing.expectApproxEqAbs(@as(f32, 90), servo.target_deg, 0.5);
}

test "a button on a pin holds it down, and the pin's pull-up has it up again when it is let go" {
    const button_dev = @import("../devices/button.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();

    // A button on GP15, as a board wires one: to ground, with the pin pulled up
    var button: button_dev.Button = .{};
    button.wire(chip.devicePins(), .{ .data = 15 });
    try chip.attachPins(button.pinWatcher());
    const io = Rp2350.cfg.io_bank0;
    try chip.write32(0, io + 15 * 8 + 4, 5); // GP15 on SIO
    try chip.write32(0, Rp2350.cfg.pads + 4 + 15 * 4, 0x5a); // Input enabled, pulled up
    chip.pins_dirty = true;
    chip.update();

    // Let go of, the pull has it high; pressed, the button holds it down
    try std.testing.expect(chip.pinLevels() >> 15 & 1 != 0);
    button.press(true);
    chip.pins_dirty = true;
    chip.update();
    try std.testing.expect(chip.pinLevels() >> 15 & 1 == 0);
    button.press(false);
    chip.pins_dirty = true;
    chip.update();
    try std.testing.expect(chip.pinLevels() >> 15 & 1 != 0);
    try std.testing.expectEqual(@as(u32, 1), button.presses);
}

test "the converter reads the knob on its pin where the knob is turned to" {
    const pot_dev = @import("../devices/potentiometer.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();

    // A knob on GP26, the converter's first input, turned a quarter of the way round
    var knob: pot_dev.Potentiometer = .{ .position = 250 };
    knob.wire(chip.devicePins(), .{ .data = 26 });
    try chip.attachAnalog(26, knob.analogSource());

    const adc = Rp2350.cfg.adc;
    const mhz = Rp2350.cfg.cycles_per_us;
    const convert = struct {
        fn f(c: anytype) !u32 {
            // Enabled, on input 0 (GP26), one conversion; it takes a couple of microseconds
            try c.write32(0, adc + 0x00, 1);
            try c.write32(0, adc + 0x00, 1 | 4);
            c.cores[0].cycles += 10 * mhz;
            c.update();
            return try c.read32(0, adc + 0x04) & 0xfff;
        }
    }.f;

    // A quarter of 3.3 V, as twelve bits of it
    try std.testing.expectApproxEqAbs(@as(f32, 4095.0) / 4, @as(f32, @floatFromInt(try convert(chip))), 8);
    knob.position = 1000;
    try std.testing.expectApproxEqAbs(@as(f32, 4095), @as(f32, @floatFromInt(try convert(chip))), 8);
    knob.position = 0;
    try std.testing.expectEqual(@as(u32, 0), try convert(chip));
}

test "a buzzer on a PWM pin sounds at the note the firmware set the slice to" {
    const buzzer_dev = @import("../devices/buzzer.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();

    // A buzzer on GP16 (slice 0, channel A on the RP2350's pins)
    var buzzer: buzzer_dev.Buzzer = .{};
    buzzer.data_pin = 16;
    try chip.attachPins(buzzer.pinWatcher());

    const io = Rp2350.cfg.io_bank0;
    const pwm = Rp2350.cfg.pwm;
    const mhz = Rp2350.cfg.cycles_per_us;
    const slice: u32 = @import("pwm.zig").channelOf(16).slice;
    try chip.write32(0, io + 16 * 8 + 4, 4); // GP16 on PWM
    // A megahertz of counts, 440 of them a cycle short of 2273: concert A
    try chip.write32(0, pwm + slice * 0x14 + 0x04, mhz << 4);
    try chip.write32(0, pwm + slice * 0x14 + 0x10, 2273 - 1);
    try chip.write32(0, pwm + slice * 0x14 + 0x0c, 2273 / 2);
    try chip.write32(0, pwm + slice * 0x14 + 0x00, 1);
    chip.pins_dirty = true;
    chip.update();

    const step = 16 * mhz;
    while (chip.cores[0].cycles < 100_000 * mhz) {
        chip.cores[0].cycles += step;
        chip.update();
    }

    try std.testing.expect(buzzer.sounding());
    try std.testing.expectApproxEqAbs(@as(f32, 440), buzzer.hz, 1);
    const n = buzzer.note().?;
    try std.testing.expectEqualStrings("A", n.name);
    try std.testing.expectEqual(@as(i32, 4), n.octave);

    // The firmware stops driving it, and it goes quiet
    try chip.write32(0, pwm + slice * 0x14 + 0x00, 0);
    chip.pins_dirty = true;
    while (chip.cores[0].cycles < 400_000 * mhz) {
        chip.cores[0].cycles += step;
        chip.update();
    }
    try std.testing.expect(!buzzer.sounding());
}

test "a stepper on four SIO pins follows the sequence the firmware drives them in" {
    const stepper_dev = @import("../devices/stepper.zig");
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    chip.boot();

    var motor: stepper_dev.Stepper = .{};
    motor.wire(chip.devicePins(), .{ .data = 10, .clk = 11, .a = 12, .b = 13 });
    try chip.attachPins(motor.pinWatcher());

    const io = Rp2350.cfg.io_bank0;
    const sio: u32 = 0xd000_0000;
    for ([_]u32{ 10, 11, 12, 13 }) |pin| try chip.write32(0, io + pin * 8 + 4, 5); // SIO
    try chip.write32(0, sio + 0x38, 0xf << 10); // Those four as outputs
    chip.pins_dirty = true;
    chip.update();

    // Wave drive forwards: a coil at a time. The first pattern is only where it is; the seven
    // after it are a step each.
    for ([_]u32{ 1, 2, 4, 8, 1, 2, 4, 8 }) |bits| {
        try chip.write32(0, sio + 0x10, @as(u32, bits) << 10); // GPIO_OUT
        chip.pins_dirty = true;
        chip.update();
    }
    try std.testing.expectEqual(@as(i64, 7), motor.steps());
    try std.testing.expect(motor.holding);

    // And back the other way, which takes it back where it started
    for ([_]u32{ 4, 2, 1, 8, 4, 2, 1 }) |bits| {
        try chip.write32(0, sio + 0x10, @as(u32, bits) << 10);
        chip.pins_dirty = true;
        chip.update();
    }
    try std.testing.expectEqual(@as(i64, 0), motor.steps());

    // The coils let go of: it holds nothing
    try chip.write32(0, sio + 0x10, 0);
    chip.pins_dirty = true;
    chip.update();
    try std.testing.expect(!motor.holding);
}

test "the RP2350's RISC-V cores boot, run a program and drive a pin" {
    const a = h3.asm32;
    const chip = try Rp2350Riscv.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();

    // A program at the start of flash, which is where the boot ROM starts a RISC-V image:
    // GP2 to SIO, then drive it high
    const io = Rp2350Riscv.cfg.io_bank0;
    const sio: u32 = 0xd000_0000;
    for ([_]u32{
        a.lui(1, io),
        a.addi(1, 1, 2 * 8 + 4), //    GP2's function select
        a.addi(2, 0, 5), //            SIO
        a.sw(1, 2, 0),
        a.lui(3, sio),
        a.addi(4, 0, 4), //            the bit for GP2
        a.sw(3, 4, 0x38), //           GPIO_OE_SET
        a.sw(3, 4, 0x10), //           GPIO_OUT
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, chip.flash[n * 4 ..][0..4], insn, .little);

    chip.boot();
    for (0..200) |_| {
        chip.step();
        if (chip.cores[0].halted != null) break;
    }
    try std.testing.expect(chip.cores[0].halted == .breakpoint);
    try std.testing.expect(chip.pinLevels() & (1 << 2) != 0);
}

test "the RISC-V cores' machine-mode timer counts and interrupts" {
    const a = h3.asm32;
    const chip = try Rp2350Riscv.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();

    const sio: u32 = 0xd000_0000;
    // Set a compare value a thousand microseconds out, turn the timer interrupt on, and spin
    for ([_]u32{
        a.lui(3, sio),
        a.addi(4, 0, 1000),
        a.sw(3, 4, 0x1b8), //          MTIMECMP
        a.sw(3, 0, 0x1bc), //          its high half
        a.addi(5, 0, 1 << 7),
        a.csrrs(0, 0x304, 5), //       mie: the timer
        a.jal(0, 0), //                and round for ever
    }, 0..) |insn, n| std.mem.writeInt(u32, chip.flash[n * 4 ..][0..4], insn, .little);

    chip.boot();
    const core = &chip.cores[0];
    // It comes through when it is due and not before (by the clock: the chip sleeps the
    // core right up to the compare value rather than running round the loop to it)
    while (core.mip & (1 << 7) == 0 and chip.nowUs() < 2000) chip.step();
    try std.testing.expect(core.mip & (1 << 7) != 0);
    try std.testing.expect(chip.nowUs() >= 1000);
    try std.testing.expect(chip.mtime >= 1000);
    try std.testing.expect(core.wakePending());
    // SIO raises it as well, which is the one the SDK would rather a program took
    try std.testing.expect(core.irq_level & (@as(u64, 1) << 29) != 0);
}

test "a RISC-V core waiting on the platform timer is slept right up to it" {
    const a = h3.asm32;
    const chip = try Rp2350Riscv.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();

    const sio: u32 = 0xd000_0000;
    for ([_]u32{
        a.lui(3, sio),
        a.addi(4, 0, 1000),
        a.sw(3, 4, 0x1b8), //          MTIMECMP, a thousand microseconds out
        a.sw(3, 0, 0x1bc),
        a.addi(5, 0, 1 << 7),
        a.csrrs(0, 0x304, 5), //       mie: the timer
        a.jal(0, 0), //                and round for ever
    }, 0..) |insn, n| std.mem.writeInt(u32, chip.flash[n * 4 ..][0..4], insn, .little);

    chip.boot();
    var steps: u32 = 0;
    while (chip.nowUs() < 1000 and steps < 2000) : (steps += 1) chip.step();

    // A thousand microseconds is a hundred and fifty thousand cycles: it got there by
    // sleeping to the deadline, not by retiring every instruction on the way
    try std.testing.expect(chip.nowUs() >= 1000);
    try std.testing.expect(steps < 2000);
}

test "an image says which of the RP2350's pairs of cores it is for, and is started there" {
    const a = h3.asm32;
    const chip = try Rp2350Riscv.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();

    // The image's own block, as the SDK puts near the start of one: its marker, an image type
    // item saying RISC-V, an entry point, and the end of the list
    const block = [_]u32{
        0xffff_ded3,
        @as(u32, 0x42) | 1 << 8 | (0x1 | 1 << 8) << 16, // image type: an executable, RISC-V
        @as(u32, 0x44) | 3 << 8, // entry point, three words
        flash_base + 0x40,
        0,
        @as(u32, 0xff) | 1 << 8, // the last item
    };
    for (block, 0..) |w, n| std.mem.writeInt(u32, chip.flash[n * 4 ..][0..4], w, .little);

    const def = imageDef(chip.flash).?;
    try std.testing.expectEqual(Arch.riscv, def.arch);
    try std.testing.expectEqual(@as(?u32, flash_base + 0x40), def.entry);

    // Started, it begins where the image said rather than at the front of flash
    for ([_]u32{ a.addi(5, 0, 7), a.ebreak() }, 0..) |insn, n| {
        std.mem.writeInt(u32, chip.flash[0x40 + n * 4 ..][0..4], insn, .little);
    }
    chip.boot();
    for (0..50) |_| {
        chip.step();
        if (chip.cores[0].halted != null) break;
    }
    try std.testing.expectEqual(@as(u32, 7), chip.cores[0].x[5]);
}

test "a RISC-V program looks a boot ROM function up and calls it" {
    const a = h3.asm32;
    const chip = try Rp2350Riscv.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();

    // These cores find rom_table_lookup in a halfword at 0x7dfa, at the far end of the ROM,
    // rather than at 0x16 where the Arm ones look. 'P3' is popcount, and the mask says a
    // function for these cores rather than a piece of data.
    const code: u32 = 'P' | @as(u32, '3') << 8;
    for ([_]u32{
        a.lui(5, 0x8000),
        a.lbu(6, 5, -518), //          the halfword at 0x7dfa, a byte at a time
        a.lbu(5, 5, -517),
        a.slli(5, 5, 8),
        a.bitOp(0x00, 6, 5, 5, 6), //  or: x5 = the lookup's address
        a.lui(10, (code + 0x800) & 0xffff_f000),
        a.addi(10, 10, @bitCast(code -% ((code + 0x800) & 0xffff_f000))),
        a.addi(11, 0, 1), //           a1 = the mask, for a RISC-V function
        a.jalr(1, 5, 0), //            a0 = the stub for it
        a.addi(6, 10, 0),
        a.addi(10, 0, 0xff), //        popcount(0xff)
        a.jalr(1, 6, 0),
        a.addi(7, 10, 0), //           x7 = what it answered
        a.ebreak(),
    }, 0..) |insn, n| std.mem.writeInt(u32, chip.flash[n * 4 ..][0..4], insn, .little);

    chip.boot();
    for (0..200) |_| {
        chip.step();
        if (chip.cores[0].halted != null) break;
    }
    const core = &chip.cores[0];
    try std.testing.expect(core.halted == .breakpoint);
    try std.testing.expect(core.x[6] != 0); // it found a stub
    try std.testing.expectEqual(@as(u32, 8), core.x[7]);
}

test "the RP2350's machine-mode timer serves its Arm cores as well" {
    // The vector table, then a branch to itself
    const hex = "0020082009000010fee7";
    var image: [hex.len / 2]u8 = undefined;
    _ = try std.fmt.hexToBytes(&image, hex);
    const chip = try Rp2350.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    @memcpy(chip.flash[0..image.len], &image);
    chip.boot();

    const sio: u32 = 0xd000_0000;
    try chip.write32(0, sio + 0x1b8, 1000); // MTIMECMP, a thousand microseconds out
    try chip.write32(0, sio + 0x1bc, 0);
    try std.testing.expectEqual(@as(u32, 1000), try chip.read32(0, sio + 0x1b8));

    const core = &chip.cores[0];
    const bit = @as(u64, 1) << 29; // SIO_IRQ_MTIMECMP
    while (core.irq_level & bit == 0 and chip.nowUs() < 2000) chip.step();

    // It comes through, when it is due and not before
    try std.testing.expect(core.irq_level & bit != 0);
    try std.testing.expect(chip.nowUs() >= 1000);
    try std.testing.expect(try chip.read32(0, sio + 0x1b0) >= 1000);
}

test "the RP2040 has no machine-mode timer to read" {
    const chip = try Rp2040.init(std.testing.allocator, 64 * 1024);
    defer chip.deinit();
    const sio: u32 = 0xd000_0000;

    try chip.write32(0, sio + 0x1b8, 1000);
    try std.testing.expectEqual(@as(u32, 0), try chip.read32(0, sio + 0x1b0));
    try std.testing.expectEqual(@as(u32, 0), try chip.read32(0, sio + 0x1b8));
}
