const std = @import("std");
const vc_bus = @import("vc_bus.zig");
const intc_mod = @import("intc.zig");
const timer_mod = @import("timer.zig");
const mailbox_mod = @import("mailbox.zig");
const cprman_mod = @import("cprman.zig");
const pm_mod = @import("pm.zig");
const gpio_mod = @import("gpio.zig");
const uart_mod = @import("uart.zig");
const pin_wave = @import("pin_wave.zig");
const bluetooth_mod = @import("../devices/bluetooth.zig");
const dma_mod = @import("dma.zig");
const sdhost_mod = @import("sdhost.zig");
const i2c_mod = @import("i2c.zig");
const dwc2_mod = @import("../usb/dwc2.zig");
const v3d_mod = @import("../vc4/v3d.zig");
const v3d42_mod = @import("../vc4/v3d42.zig");
const hdmi_pi4_mod = @import("../vc4/hdmi_pi4.zig");
const hvs_mod = @import("../vc4/hvs.zig");
const pv_mod = @import("../vc4/pixelvalve.zig");
const hdmi_mod = @import("../vc4/hdmi.zig");
const dsi_mod = @import("../vc4/dsi.zig");
const touch_display_mod = @import("../devices/touch_display.zig");
const bmp280_mod = @import("../devices/bmp280.zig");
const i2c_bus = @import("../devices/i2c_bus.zig");
const spi_bus = @import("../devices/spi_bus.zig");
const uart_bus = @import("../devices/uart_bus.zig");
const analog_pin = @import("../devices/analog_pin.zig");
const pin_watch = @import("../devices/pin_watch.zig");
const bus_log = @import("../devices/bus_log.zig");
const audio_mod = @import("audio.zig");
const pwm_mod = @import("pwm.zig");
const gic_mod = @import("gic400.zig");
const net_mod = @import("../usb/net.zig");
const genet_mod = @import("genet.zig");
const pcie_mod = @import("pcie.zig");
const xhci_mod = @import("../usb/xhci.zig");
const local_intc_mod = @import("local_intc.zig");
const spi_mod = @import("spi.zig");
const smi_mod = @import("smi.zig");
const mphi_mod = @import("mphi.zig");
const smp_mod = @import("smp.zig");

/// Complete BCM2835 / BCM2837 SoC Bus & Peripherals.
/// Directly satisfies the `Bus` concept required by `Arm1176(Bcm2835)`.
pub const Bcm2835 = struct {
    /// The most SDRAM the VideoCore bus can address: bits 31:30 of a bus address pick a cache alias,
    /// the rest address up to 1 GiB.
    pub const BUS_RAM_SIZE: usize = 1 << 30;
    /// Where the BCM2837's peripherals start in the ARM's physical address space, hiding the RAM there.
    pub const BCM2837_PERIPH_PHYS: u32 = 0x3f000000;
    /// And the BCM2711's, which `bcm2711.dtsi` maps the VideoCore's `0x7e000000` to.
    pub const BCM2711_PERIPH_PHYS: u32 = 0xfe000000;
    /// Where the BCM2711 puts the ARM-local bus (`0x40000000`), the GIC and the L1 controller on it.
    pub const BCM2711_LOCAL_PHYS: u32 = 0xff800000;
    /// The BCM2711's own SD controller (`brcm,bcm2711-emmc2`, `mmc@7e340000`), which is what a
    /// Pi 4 boots its card from: `bcm2711-rpi-4-b.dts` turns SDHOST off and this on.
    pub const EMMC2_BASE: u32 = 0x20340000;
    pub const PERIPH_BASE: u32 = 0x20000000;
    pub const PERIPH_END: u32 = 0x21000000;

    /// Which chip this is. They differ in where the ARM sees the peripherals, in whether there
    /// is more than one core, and on the BCM2711 in what collects the peripherals' interrupts.
    pub const SocKind = enum {
        /// Pi 1, Zero and Zero W: one ARM1176, peripherals at `0x20000000`.
        bcm2835,
        /// Pi 3 and Zero 2 W: four Cortex-A53s, peripherals at `0x3f000000`.
        bcm2837,
        /// Pi 4: four Cortex-A72s, peripherals at `0xfe000000`, interrupts through a GIC-400.
        bcm2711,

        /// Where the ARM sees the peripherals, which is also the first RAM they hide.
        pub fn periphPhys(self: SocKind) u32 {
            return switch (self) {
                .bcm2835 => PERIPH_BASE,
                .bcm2837 => BCM2837_PERIPH_PHYS,
                .bcm2711 => BCM2711_PERIPH_PHYS,
            };
        }

        /// Whether it has more than one core, and the ARM-local peripherals that go with them.
        pub fn isMulticore(self: SocKind) bool {
            return self != .bcm2835;
        }

        /// Whether the peripherals' interrupts go through a GIC rather than the `armctrl`
        /// controller.
        pub fn hasGic(self: SocKind) bool {
            return self == .bcm2711;
        }

        /// Whether it has the GENET Ethernet controller, which only a Pi 4's chip does: the
        /// earlier boards reach their socket through a USB chip instead, and the Zeros and the
        /// Pi 3 A+ have no socket at all.
        pub fn hasGenet(self: SocKind) bool {
            return self == .bcm2711;
        }

        /// Whether the chip has the PCI Express root complex, and so the USB controller behind
        /// it. Only a BCM2711 does: every earlier Pi reaches USB over its own DWC2 instead.
        pub fn hasPcie(self: SocKind) bool {
            return self == .bcm2711;
        }

        /// Whether the chip reports its temperature through the AVS monitor. A BCM2711 does; the
        /// earlier chips have a thermal sensor of their own among the peripherals instead.
        pub fn hasAvsMonitor(self: SocKind) bool {
            return self == .bcm2711;
        }
    };

    pub const TIMER_BASE: u32 = 0x20003000;
    pub const TIMER_SIZE: u32 = 0x100;
    pub const INTC_BASE: u32 = 0x2000b200;
    pub const INTC_SIZE: u32 = 0x200;

    /// RAM as the ARM sees it: the board's SDRAM below the peripherals.
    ram: []u8,
    /// RAM as the VideoCore's bus masters (DMA, USB, V3D, HVS, mailbox) see it: all of the board's
    /// SDRAM, indexed by a bus address wrapped at its size (`vc_bus.ramMask`); `ram` is its start.
    vc_ram: []u8,
    /// The host memory behind `vc_ram`, sized for the largest board.
    ram_backing: []u8,
    soc: SocKind = .bcm2835,

    intc: intc_mod.IntController = .{},
    local_intc: local_intc_mod.LocalIntc = .{},
    /// The BCM2711's interrupt controller; left alone on the earlier chips.
    gic: gic_mod.Gic400 = .{},
    genet: genet_mod.Genet = .{},
    pcie: pcie_mod.Pcie = .{},
    xhci: xhci_mod.Xhci = .{},

    /// Where the USB controller behind the PCIe link answers, as the driver's own windows and
    /// BAR put it. Kept here rather than worked out per access: it is checked on every load and
    /// store that is not plainly SDRAM, and walking the windows there would cost the guest.
    xhci_window: ?pcie_mod.Pcie.CpuRange = null,
    /// Which core is making the MMIO access in hand, for the GIC's CPU interface, whose
    /// registers are the same addresses for every core and banked behind them. Only ever set
    /// and read with the device lock held, or on a board running its cores one at a time.
    mmio_core: u2 = 0,
    timer: timer_mod.SystemTimer = .{},
    arm_timer: timer_mod.ArmTimer = .{},
    mailbox: mailbox_mod.Mailbox = .{},
    cprman: cprman_mod.Cprman = .{},
    pm: pm_mod.PowerManager = .{},
    asb: pm_mod.AsbBridge = pm_mod.AsbBridge.main(),
    /// The BCM2711's second bridge, beside the V3D; left alone on the earlier chips. It comes up
    /// holding different values from the first, which is measured rather than assumed.
    rpivid_asb: pm_mod.AsbBridge = pm_mod.AsbBridge.rpivid(),
    rng: pm_mod.Rng = .{},
    thermal: pm_mod.Thermal = .{},
    gpio: gpio_mod.Gpio = .{},
    uart0: uart_mod.Pl011Uart = .{},
    aux_uart: uart_mod.AuxMiniUart = .{},
    bt: bluetooth_mod.Controller = .{},
    /// UART whose TXD/RXD reach the Bluetooth controller through GPIO 32/33.
    bt_uart: enum { none, pl011, mini } = .none,
    dma: dma_mod.DmaController = .{},
    sdhost: sdhost_mod.SdHost = .{},
    sdhci: sdhost_mod.ArasanSdhci = .{},
    /// The BCM2711's EMMC2. The same kind of controller as `sdhci` at an address of its own,
    /// holding the card rather than the radio; left alone on the earlier chips.
    emmc2: sdhost_mod.ArasanSdhci = emmc2Reset(),
    bsc0: i2c_mod.BscController = i2c_mod.BscController.init(false, 1280, 720),
    bsc1: i2c_mod.BscController = i2c_mod.BscController.init(false, 1280, 720),
    bsc2: i2c_mod.BscController = i2c_mod.BscController.init(true, 1280, 720),
    usb: dwc2_mod.Dwc2Controller = .{},
    v3d: v3d_mod.V3d = .{},
    /// The BCM2711's 3D core, which answers in the same window as the earlier chips' V3D.
    v3d42: v3d42_mod.V3d42 = .{},
    /// The BCM2711's display video path: the clock gates and resets of its two HDMI sockets.
    dvp: hdmi_pi4_mod.Dvp = .{},
    /// The BCM2711's always-on interrupt controller, which gathers both sockets' CEC and
    /// hotplug interrupts.
    aon_intc: hdmi_pi4_mod.AonIntc = .{},
    /// The two sockets' DDC buses, which a monitor's EDID would be read over.
    /// Socket 0's bus, whose EDID `initInPlace` fills in for the display the board has.
    ddc0: hdmi_pi4_mod.HdmiI2c = .{},
    ddc1: hdmi_pi4_mod.HdmiI2c = .{},
    /// The two HDMI transmitters a BCM2711 has, and the one window they share.
    hdmi_tx0: hdmi_pi4_mod.HdmiTx = .{ .socket = 0 },
    hdmi_tx1: hdmi_pi4_mod.HdmiTx = .{ .socket = 1 },
    hdmi_hd: hdmi_pi4_mod.HdmiHd = .{},
    hvs: hvs_mod.Hvs = .{},
    pv0: pv_mod.PixelValve = .{},
    pv1: pv_mod.PixelValve = .{},
    pv2: pv_mod.PixelValve = .{},
    /// The two extra pixelvalves a BCM2711 has; left alone on the earlier chips.
    pv3: pv_mod.PixelValve = .{},
    pv4: pv_mod.PixelValve = .{},
    hdmi: hdmi_mod.Hdmi = .{},
    txp: hdmi_mod.Txp = .{},
    dsi1: dsi_mod.Dsi1 = .{},
    /// The Touch Display on the DSI connector (when `dsi_connected`).
    touch_display: touch_display_mod.TouchDisplay = .{},
    /// A BMP280 sensor on the I2C1 pins (GPIO2 and 3), if one is plugged in.
    bmp280: ?bmp280_mod.Bmp280 = null,
    /// The devices on SPI0 and SPI1 (on the header), each selected by a GPIO.
    spi_devices: [8]AttachedSpi = undefined,
    spi_device_count: usize = 0,
    /// The devices on the UARTs (on the header), by the UART each is on, and what each has said
    /// that its UART has not taken in yet.
    uart_devices: [4]AttachedUart = undefined,
    uart_device_count: usize = 0,
    uart_out: [2]UartQueue = @splat(.{}),
    /// What SPI0 and SPI1 send and get back, kept as text for the window (`logBuses`).
    spi_logging: bool = false,
    spi_log: [2]bus_log.SpiLog = @splat(.{}),
    spi_text: [2]bus_log.Text = @splat(.{}),
    /// Whether each SPI's chip select (a CE, or a device's GPIO) was held low.
    spi_was_selected: [2]bool = @splat(false),
    dsi_connected: bool = false,
    /// The output the firmware's framebuffer is on: the Touch Display when it is plugged in at
    /// boot (as `display_default_lcd=1`, the firmware's default, has it), else HDMI.
    fb_output: Output = .hdmi,
    /// The output last rendered by `renderDisplayFrameIfChanged`.
    last_output: Output = .hdmi,
    audio_fifo: audio_mod.AudioFifo = .{},
    vchiq: audio_mod.Vchiq = .{},
    pwm: pwm_mod.Pwm = .{},
    /// Devices watching the pins (an LED, a servo), which a PWM channel driving one of its pins
    /// is shown every edge of.
    pin_watchers: [8]pin_watch.Watcher = undefined,
    pin_watcher_count: usize = 0,
    /// What SPI0 has put on its pins, waiting for the board's clock to reach it.
    spi0_wave: pin_wave.PinWave = .{},
    /// The same for BSC0 and BSC1, the header's two I2C buses.
    i2c_wave: [2]pin_wave.PinWave = @splat(.{}),
    /// Whether the buses' lines are followed on the pins: set while the window is showing them,
    /// which is the only time anything can tell. Off, a UART's TX pin idles high as before and
    /// the frames are never laid out.
    follow_lines: bool = false,
    i2s: audio_mod.I2sPcm = .{},
    spi0: spi_mod.Spi0 = .{},
    smi: smi_mod.Smi = .{},
    mphi: mphi_mod.Mphi = .{},
    smp: smp_mod.Smp = .{},

    /// Unemulated peripheral pages the guest touched (each is logged once per boot)
    unmapped_pages: [32]u32 = @splat(0),
    unmapped_page_count: u8 = 0,
    unmapped_mmio_used: bool = false,

    display_width: u16 = 1280,
    display_height: u16 = 720,
    audio_connected: bool = true,
    act_led_hold_frames: u8 = 0,
    last_display_hash: u64 = 0,
    last_display_was_hvs: bool = false,

    pub fn initInPlace(self: *Bcm2835, ram: []u8, display_width: u16, display_height: u16) void {
        self.ram = ram;
        self.vc_ram = ram;
        self.ram_backing = ram;
        self.setSoc(.bcm2835);
        self.intc = .{};
        self.gic = .{};
        self.genet.init();
        self.pcie.init();
        self.xhci.init();
        self.xhci.attachDefaultDevices();
        self.xhci_window = null;
        self.emmc2 = emmc2Reset();
        self.local_intc = .{};
        self.timer = .{};
        self.arm_timer = .{};
        self.mailbox = .{};
        self.cprman = .{};
        self.pm = .{};
        self.asb = pm_mod.AsbBridge.main();
        self.rpivid_asb = pm_mod.AsbBridge.rpivid();
        self.rng = .{ .rng200 = self.rng.rng200 };
        self.thermal = .{ .offset_mc = self.thermal.offset_mc };
        self.gpio = .{};
        // (Where what the UARTs send goes is the host's, kept)
        self.uart0 = .{ .stdout_enabled = self.uart0.stdout_enabled, .console = .{ .enabled = self.uart0.console.enabled } };
        self.aux_uart = .{ .stdout_enabled = self.aux_uart.stdout_enabled, .console = .{ .enabled = self.aux_uart.console.enabled } };
        self.bt = .{};
        self.bt_uart = .none;
        self.dma = .{};
        self.sdhost = .{};
        self.sdhci = .{};
        self.bsc0 = i2c_mod.BscController.init(false, 1280, 720);
        self.bsc1 = i2c_mod.BscController.init(false, 1280, 720);
        self.bsc2 = i2c_mod.BscController.init(true, display_width, display_height);
        if (self.bmp280 != null) self.setBmp280(true);
        self.usb = .{};
        self.v3d.resetInPlace();
        self.v3d42.init();
        self.dvp = .{};
        self.aon_intc = .{};
        self.ddc0 = hdmi_pi4_mod.HdmiI2c.init(true, display_width, display_height);
        self.ddc1 = .{};
        self.hdmi_tx0 = .{ .socket = 0, .connected = true };
        self.hdmi_tx1 = .{ .socket = 1 };
        self.hdmi_hd = .{};
        self.hvs = .{};
        self.pv0 = .{};
        self.pv1 = .{};
        self.pv2 = .{};
        self.pv3 = .{};
        self.pv4 = .{};
        self.hdmi = .{};
        self.txp = .{};
        self.dsi1 = .{};
        self.touch_display = .{ .model = self.touch_display.model };
        self.audio_fifo = .{};
        self.vchiq = .{};
        self.pwm = .{};
        self.i2s = .{};
        self.spi0 = .{};
        self.spi_device_count = 0;
        self.pin_watcher_count = 0;
        self.spi_logging = false;
        self.smi = .{};
        self.mphi = .{};
        self.smp = .{};
        self.unmapped_pages = @splat(0);
        self.unmapped_page_count = 0;
        self.unmapped_mmio_used = false;
        self.display_width = display_width;
        self.display_height = display_height;
        self.audio_connected = true;
        self.act_led_hold_frames = 0;
        self.last_display_hash = 0;
        self.last_display_was_hvs = false;

        self.mailbox.fb_width = display_width;
        self.mailbox.fb_height = display_height;
        self.mailbox.fb_virt_width = display_width;
        self.mailbox.fb_virt_height = display_height;
        self.usb.hid.guest_x = @divTrunc(@as(i32, display_width), 2);
        self.usb.hid.guest_y = @divTrunc(@as(i32, display_height), 2);
        self.usb.hid.target_x = self.usb.hid.guest_x;
        self.usb.hid.target_y = self.usb.hid.guest_y;
    }

    /// Fits the memory map to a board with `ram_bytes` of SDRAM (after `soc` is set), of which
    /// the firmware gives the top `gpu_mem_bytes` to the VideoCore. Bus masters see all of it; the ARM
    /// sees the RAM below the peripherals, so the top 16 MiB of a 1 GiB BCM2837 board, in the
    /// VideoCore's share, lies under them.
    pub fn setBoardRam(self: *Bcm2835, ram_bytes: u32, gpu_mem_bytes: u32) void {
        const arm_visible: u32 = @min(ram_bytes, self.soc.periphPhys());
        self.vc_ram = self.ram_backing[0..@min(ram_bytes, self.ram_backing.len)];
        self.ram = self.vc_ram[0..@min(arm_visible, self.vc_ram.len)];
        self.mailbox.setMemorySplit(ram_bytes - gpu_mem_bytes, gpu_mem_bytes);
    }

    pub fn init(ram: []u8, display_width: u16, display_height: u16) Bcm2835 {
        var soc = Bcm2835{
            .ram = ram,
            .vc_ram = ram,
            .ram_backing = ram,
            .display_width = display_width,
            .display_height = display_height,
            .bsc2 = i2c_mod.BscController.init(true, display_width, display_height),
            .ddc0 = hdmi_pi4_mod.HdmiI2c.init(true, display_width, display_height),
            .hdmi_tx0 = .{ .socket = 0, .connected = true },
        };
        soc.mailbox.fb_width = display_width;
        soc.mailbox.fb_height = display_height;
        soc.mailbox.fb_virt_width = display_width;
        soc.mailbox.fb_virt_height = display_height;
        soc.usb.hid.guest_x = @divTrunc(@as(i32, display_width), 2);
        soc.usb.hid.guest_y = @divTrunc(@as(i32, display_height), 2);
        soc.usb.hid.target_x = soc.usb.hid.guest_x;
        soc.usb.hid.target_y = soc.usb.hid.guest_y;
        return soc;
    }

    pub inline fn hasPendingIrqForCore(self: *const Bcm2835, core_id: u2) bool {
        if (self.smp.parallel) return ((self.smp.irq_summary.load(.monotonic) >> core_id) & 1) != 0;
        return self.computeIrqPendingForCore(core_id);
    }

    pub inline fn hasPendingFiqForCore(self: *const Bcm2835, core_id: u2) bool {
        if (self.smp.parallel) return ((self.smp.irq_summary.load(.monotonic) >> (@as(u5, core_id) + 4)) & 1) != 0;
        return self.computeFiqPendingForCore(core_id);
    }

    inline fn computeIrqPendingForCore(self: *const Bcm2835, core_id: u2) bool {
        // On a BCM2711 the peripherals and the generic timers reach a core through the GIC; the
        // L1 controller is still there for the mailboxes that bring the secondary cores up.
        if (self.soc.hasGic()) {
            return self.gic.pendingForCore(core_id) or
                self.local_intc.irqPendingForCore(core_id, false) != 0;
        }
        if (self.soc.isMulticore()) {
            return self.local_intc.irqPendingForCore(core_id, self.intc.hasPendingIrq()) != 0;
        }
        return core_id == 0 and self.intc.hasPendingIrq();
    }

    inline fn computeFiqPendingForCore(self: *const Bcm2835, core_id: u2) bool {
        if (self.soc.hasGic()) return false; // nothing is routed to FIQ on a Pi 4
        if (self.soc.isMulticore()) {
            return self.local_intc.fiqPendingForCore(core_id, self.intc.hasPendingFiq()) != 0;
        }
        return core_id == 0 and self.intc.hasPendingFiq();
    }

    pub inline fn hasPendingIrq(self: *const Bcm2835) bool {
        return self.hasPendingIrqForCore(0);
    }

    pub inline fn hasPendingFiq(self: *const Bcm2835) bool {
        return self.hasPendingFiqForCore(0);
    }

    fn reportUnmappedMmio(self: *Bcm2835, addr: u32) void {
        self.unmapped_mmio_used = true;
        const page = addr & ~@as(u32, 0xfff);
        for (self.unmapped_pages[0..self.unmapped_page_count]) |p| {
            if (p == page) return;
        }
        if (self.unmapped_page_count < self.unmapped_pages.len) {
            self.unmapped_pages[self.unmapped_page_count] = page;
            self.unmapped_page_count += 1;
        }
        std.debug.print("fauxpi: mmio: access to unemulated peripheral at bus address 0x{x:0>8}\n", .{page - PERIPH_BASE + 0x7e000000});
    }

    /// True once the guest has used a firmware property tag or peripheral fauxpi does not emulate.
    pub fn unsupportedHardwareUsed(self: *const Bcm2835) bool {
        return self.mailbox.unsupported_used or self.unmapped_mmio_used;
    }

    /// Recomputes `smp.irq_summary` from the interrupt controllers for every core.
    pub fn publishIrqSummary(self: *Bcm2835) void {
        var summary: u32 = 0;
        for (0..smp_mod.max_cores) |i| {
            const cid: u2 = @intCast(i);
            if (self.computeIrqPendingForCore(cid)) summary |= @as(u32, 1) << cid;
            if (self.computeFiqPendingForCore(cid)) summary |= @as(u32, 1) << (@as(u5, cid) + 4);
        }
        self.smp.irq_summary.store(summary, .release);
        const wfi_m = self.smp.wfi_mask.load(.monotonic);
        if (wfi_m != 0 and (((summary & 0x0f) | (summary >> 4)) & wfi_m) != 0) {
            self.smp.wake_wfi.store(1, .release);
        }
    }

    /// Updates the generic timer interrupt lines of `core_id` after a CPU writes its timer registers.
    pub fn setCoreTimerLines(self: *Bcm2835, core_id: u2, lines: u4) void {
        if (!self.smp.parallel) {
            self.local_intc.core_timer_lines[core_id] = lines;
            if (self.soc.hasGic()) self.gic.setCoreTimerLines(core_id, lines);
            if (self.smp.wfi_mask.load(.monotonic) != 0) self.publishIrqSummary();
            return;
        }
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        self.local_intc.core_timer_lines[core_id] = lines;
        if (self.soc.hasGic()) self.gic.setCoreTimerLines(core_id, lines);
        self.publishIrqSummary();
    }

    inline fn cpuReadMmio32(self: *Bcm2835, addr: u32) u32 {
        if (!self.smp.parallel) return self.readMmio32(addr);
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        const val = self.readMmio32(addr);
        self.publishIrqSummary();
        return val;
    }

    inline fn cpuWriteMmio32(self: *Bcm2835, addr: u32, val: u32) void {
        if (!self.smp.parallel) {
            self.writeMmio32(addr, val);
            if (self.smp.wfi_mask.load(.monotonic) != 0) self.publishIrqSummary();
            return;
        }
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        self.writeMmio32(addr, val);
        self.publishIrqSummary();
    }

    /// Says which core the next MMIO access is on behalf of. The GIC's CPU interface is the
    /// same addresses for every core, banked behind whichever is asking, so the core has to
    /// travel with the access rather than being read off the address. Set under the device lock
    /// where the cores run in parallel, so two of them cannot cross.
    inline fn setMmioCore(self: *Bcm2835, core_id: u2) void {
        if (self.soc.hasGic()) self.mmio_core = core_id;
    }

    /// `read32` and `write32` on behalf of a particular core: what an AArch64 core uses, so
    /// that the GIC knows whose interface is being driven. Single-core chips have one answer
    /// and go through the plain pair.
    pub fn read32Core(self: *Bcm2835, raw_addr: u32, core_id: u2) u32 {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) return self.read32(raw_addr);
        if (!self.smp.parallel) {
            self.setMmioCore(core_id);
            return self.cpuReadMmio32(addr & ~@as(u32, 3));
        }
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        self.setMmioCore(core_id);
        const val = self.readMmio32(addr & ~@as(u32, 3));
        self.publishIrqSummary();
        return val;
    }

    pub fn write32Core(self: *Bcm2835, raw_addr: u32, val: u32, core_id: u2) void {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            self.write32(raw_addr, val);
            return;
        }
        if (!self.smp.parallel) {
            self.setMmioCore(core_id);
            self.cpuWriteMmio32(addr & ~@as(u32, 3), val);
            return;
        }
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        self.setMmioCore(core_id);
        self.writeMmio32(addr & ~@as(u32, 3), val);
        self.publishIrqSummary();
    }

    fn dmaMmio(self: *Bcm2835) dma_mod.DmaController.MmioIo {
        return .{
            .ctx = self,
            .read32Fn = busRead32Opaque,
            .write32Fn = busWrite32Opaque,
            .dreqReadyFn = dmaDreqReady,
            .readFifoBulkFn = busReadFifoBulkOpaque,
            .writeFifoBulkFn = busWriteFifoBulkOpaque,
        };
    }

    fn dmaDreqReady(ctx: *anyopaque, permap: u5) bool {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        return switch (permap) {
            3 => self.i2s.rxDreqReady(), // PCM / I2S RX
            6 => self.spi0.txDreqReady(), // SPI0 TX
            7 => self.spi0.rxDreqReady(), // SPI0 RX
            11 => self.sdhci.dreqReady(), // EMMC / Arasan SDHCI
            13 => self.sdhost.dreqReady(), // SDHOST
            else => true,
        };
    }

    pub fn syncSdRoutingFromGpio(self: *Bcm2835) void {
        const sd_on_arasan = self.gpio.isSdCardOnArasanAlt3();
        self.sdhost.pins_routed = !sd_on_arasan;
        self.sdhci.routed_to_sd_card = sd_on_arasan;
        self.sdhci.routed_to_wifi = !sd_on_arasan and self.gpio.isWifiOnArasanAlt3();
    }

    /// Connects the Bluetooth controller to the UART muxed onto GPIO 32 (TXD): PL011 on ALT3
    /// (`uart0_pins`) or the mini UART on ALT5 (`uart1_bt_pins`, `dtoverlay=miniuart-bt`).
    pub fn syncBtRoutingFromGpio(self: *Bcm2835) void {
        self.bt_uart = if (!self.bt.enabled) .none else switch (self.gpio.getPinFunction(32)) {
            .alt3 => .pl011,
            .alt5 => .mini,
            else => .none,
        };
        self.uart0.tx_capture = self.bt_uart == .pl011;
        self.aux_uart.tx_capture = self.bt_uart == .mini;
    }

    /// Moves bytes between the Bluetooth controller and its UART, and between the UARTs and the
    /// devices on them.
    fn pumpBt(self: *Bcm2835) void {
        self.pumpUartDevices();
        switch (self.bt_uart) {
            .none => {},
            .pl011 => {
                for (self.uart0.tx_capture_buf[0..self.uart0.tx_capture_len]) |b| self.bt.hostWrite(b);
                self.uart0.tx_capture_len = 0;
                while (self.uart0.rxSpace() > 0) self.uart0.pushRx(self.bt.popOut() orelse break);
            },
            .mini => {
                for (self.aux_uart.tx_capture_buf[0..self.aux_uart.tx_capture_len]) |b| self.bt.hostWrite(b);
                self.aux_uart.tx_capture_len = 0;
                while (self.aux_uart.rxSpace() > 0) self.aux_uart.pushRx(self.bt.popOut() orelse break);
            },
        }
    }

    /// How long the board has been running, in microseconds: its system timer's count, which is
    /// what a device on its buses keeps time by.
    pub fn nowUs(self: *const Bcm2835) u64 {
        return self.timer.counter;
    }

    /// Hands the host whatever the Bluetooth controller has queued up, whether or not the
    /// host is talking to it: a reply longer than the UART's receive FIFO is left part-sent
    /// otherwise, and a guest waiting for the rest of it never touches the UART again.
    pub fn pollBt(self: *Bcm2835) void {
        if (self.uart_device_count == 0 and (self.bt_uart == .none or !self.bt.hasOutput())) return;
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        self.pumpBt();
    }

    fn busRead32Opaque(ctx: *anyopaque, raw_addr: u32) u32 {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        return self.read32(raw_addr);
    }

    fn busWrite32Opaque(ctx: *anyopaque, raw_addr: u32, val: u32) void {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        // DSI1 takes writes from the DMA engine only (see `Dsi1`)
        const addr = normalizeAddr(self.soc, raw_addr);
        if (addr -% dsi_mod.Dsi1.BASE_ADDR < dsi_mod.Dsi1.SIZE) {
            self.dsi1.dmaWrite32((addr - dsi_mod.Dsi1.BASE_ADDR) & ~@as(u32, 3), val);
            self.updateIrqsBank2();
            return;
        }
        self.write32(raw_addr, val);
    }

    /// Wires the Touch Display's chips to BSC0 when one is plugged in and BSC0 is muxed onto the
    /// display bus: GPIO 44/45 on ALT1 (BCM2837 boards) or GPIO 28/29 on ALT0 (BCM2835 boards).
    fn syncDisplayBus(self: *Bcm2835) void {
        const routed = (self.gpio.getPinFunction(44) == .alt1 and self.gpio.getPinFunction(45) == .alt1) or
            (self.gpio.getPinFunction(28) == .alt0 and self.gpio.getPinFunction(29) == .alt0);
        self.bsc0.display = if (self.dsi_connected and routed) &self.touch_display else null;
    }

    /// An SPI device, on SPI `instance` (SPI0, or the auxiliary SPI1), selected by GPIO `cs`
    /// held low.
    const AttachedSpi = struct {
        device: spi_bus.Device,
        instance: u1,
        cs: u6,
        selected: bool = false,
    };

    /// A device on a UART: the PL011 (UART0) or the mini UART (UART1).
    const AttachedUart = struct {
        device: uart_bus.Device,
        instance: u1,
    };

    /// What a device on a UART has said, until its receive FIFO has room for it.
    const UartQueue = struct {
        buf: [1024]u8 = undefined,
        head: usize = 0,
        len: usize = 0,

        fn push(self: *UartQueue, b: u8) void {
            if (self.len == self.buf.len) return;
            self.buf[(self.head + self.len) % self.buf.len] = b;
            self.len += 1;
        }
        fn pop(self: *UartQueue) ?u8 {
            if (self.len == 0) return null;
            const b = self.buf[self.head];
            self.head = (self.head + 1) % self.buf.len;
            self.len -= 1;
            return b;
        }
    };

    /// The GPIOs that are each SPI's first chip select (its CE0), on the header.
    pub const spi_ce0 = [2]u6{ 8, 18 };

    /// For a device on the header: whether GPIO `pin` is high.
    pub fn devicePinLevel(self: *Bcm2835, pin: u6) bool {
        return self.gpio.getPinLevel(pin);
    }

    /// For a device on the header: drives GPIO `pin` (or, null, lets it go).
    pub fn driveDevicePin(self: *Bcm2835, pin: u6, level: ?bool) void {
        self.gpio.driveDevicePin(pin, level);
    }

    /// The header's GPIOs, for a device's own pins.
    pub fn devicePins(self: *Bcm2835) spi_bus.Pins {
        return .of(Bcm2835, self);
    }

    /// Puts an I2C device on I2C `instance`'s bus (BSC0 or BSC1), on the header.
    /// A BCM283x has no analogue-to-digital converter, so a device that puts a voltage on a pin
    /// has nothing here to read it.
    pub fn attachAnalog(self: *Bcm2835, pin: u6, source: analog_pin.Source) !void {
        _ = .{ self, pin, source };
        return error.NoAnalogInputs;
    }

    /// Puts a device that watches the pins on them; `chip` keeps a pointer to it. It is shown
    /// them at once, so that it starts from how they are.
    ///
    /// It has no PIO to drive a pin to the nanosecond from software, so a device that needs
    /// that is kept off the board (`Kind.onChip`); what it does have is the PWM channels, whose
    /// edges follow from their registers rather than from where a slice of guest instructions
    /// happens to end, and so are exact however coarsely the board's own clock moves.
    pub fn attachPins(self: *Bcm2835, watcher: pin_watch.Watcher) !void {
        if (self.pin_watcher_count == self.pin_watchers.len) return error.TooManyDevices;
        self.pin_watchers[self.pin_watcher_count] = watcher;
        self.pin_watcher_count += 1;
        self.pin_watchers[self.pin_watcher_count - 1].poll(self.gpio.effectiveLevels(), self.nowNs());
    }

    /// How long the board has been running, in nanoseconds: its microseconds, which is as fine
    /// as its own clock goes. A PWM edge is placed between them, from the channel's own count.
    pub fn nowNs(self: *const Bcm2835) u64 {
        return self.timer.counter * 1000;
    }

    /// Shows every watcher the pins as they are at `at_ns`.
    fn pollPinWatchers(self: *Bcm2835, at_ns: u64) void {
        if (self.pin_watcher_count == 0) return;
        const levels = self.gpio.effectiveLevels();
        for (self.pin_watchers[0..self.pin_watcher_count]) |*w| w.poll(levels, at_ns);
    }

    /// What `Pwm.advance` calls as a channel moves: the pins it drives move with it, and a
    /// device watching one of them is shown that at the moment it happens.
    pub fn pwmEdge(self: *Bcm2835, at_ns: u64, out: [2]bool) void {
        self.applyAltPins(out);
        self.pollPinWatchers(at_ns);
    }

    /// The pins each UART's TX reaches the header on, and the function that selects it there
    /// (`bcm2835-common.dtsi`, as `Gpio.roleOf` names them).
    const uart_tx_pins = [_]struct { pin: u6, alt: gpio_mod.Gpio.Function, instance: u1 }{
        .{ .pin = 14, .alt = .alt0, .instance = 0 },
        .{ .pin = 14, .alt = .alt5, .instance = 1 },
    };

    /// The pins SPI0 reaches the header on, which ALT0 gives it (`Gpio.roleOf` names them the
    /// way the Pico's pinout does). The AUX controllers' pins are not laid out.
    const spi0_pins = struct {
        const miso: u6 = 9;
        const mosi: u6 = 10;
        const sck: u6 = 11;
        /// CE0 and CE1, which CS picks between.
        const ce = [2]u6{ 8, 7 };
        const alt = gpio_mod.Gpio.Function.alt0;
    };

    /// The pins each BSC reaches the header on, which ALT0 gives them.
    const i2c_pins = [2]struct { sda: u6, scl: u6 }{
        .{ .sda = 0, .scl = 1 },
        .{ .sda = 2, .scl = 3 },
    };

    /// The clock the BSCs divide. The reset divisor of 1500 is what makes the bus the 100 kHz
    /// the datasheet says it is, which is what fixes this at 150 MHz.
    const BSC_CLOCK_HZ: u64 = 150_000_000;

    fn i2cWireEvent(ctx: *anyopaque, instance: u1, ev: bus_log.I2cEvent) void {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        self.layOutI2cEvent(instance, ev);
    }

    /// Puts a byte on SDA bit by bit, most significant first, each one held across the clock's
    /// high half, and the ACK after it. Returns when the wire is free again.
    fn pushI2cByte(wave: *pin_wave.PinWave, start: u64, half_ns: u64, v: u8, scl: u64, sda: u64, ack: bool) u64 {
        var at = start;
        var k: u4 = 8;
        while (k > 0) {
            k -= 1;
            const bit: u64 = if ((v >> @intCast(k)) & 1 != 0) sda else 0;
            // The bit is put on SDA while the clock is low and read while it is high
            wave.push(at, bit);
            wave.push(at + half_ns, bit | scl);
            at += 2 * half_ns;
        }
        // The ninth bit is the ACK, which whoever is being talked to pulls low
        const a: u64 = if (ack) 0 else sda;
        wave.push(at, a);
        wave.push(at + half_ns, a | scl);
        return at + 2 * half_ns;
    }

    /// Puts a START on the wire and the address it went to behind it: SDA falls while SCL is
    /// high, the clock goes down for the first bit, and the address carries the direction it is
    /// going in its lowest bit.
    fn pushI2cStart(wave: *pin_wave.PinWave, start: u64, half_ns: u64, addr: u7, read: bool, acked: bool, scl: u64, sda: u64) u64 {
        var at = start;
        wave.push(at, scl | sda);
        wave.push(at + half_ns / 2, scl);
        at += half_ns;
        wave.push(at, 0);
        at += half_ns;
        return pushI2cByte(wave, at, half_ns, (@as(u8, addr) << 1) | @intFromBool(read), scl, sda, acked);
    }

    /// Lays out what a BSC put on its wire: a START and the address it went to, a byte and its
    /// ACK, or a STOP. The controller does a whole transfer the instant software asks for it;
    /// this is that transfer over the time the bus would have taken for it.
    ///
    /// Only while the lines are followed, and only while the bus is slow enough for the board's
    /// microseconds to tell its clock's halves apart. Standard and fast mode both are; a bus
    /// driven faster than 500 kHz is not, and shows nothing.
    fn layOutI2cEvent(self: *Bcm2835, instance: u1, ev: bus_log.I2cEvent) void {
        if (!self.follow_lines) return;
        const pins = i2c_pins[instance];
        if (self.gpio.getPinFunction(pins.scl) != .alt0 or self.gpio.getPinFunction(pins.sda) != .alt0) return;
        const scl = @as(u64, 1) << pins.scl;
        const sda = @as(u64, 1) << pins.sda;
        const wave = &self.i2c_wave[instance];
        wave.mask = scl | sda;

        const div: u64 = if (instance == 0) self.bsc0.div else self.bsc1.div;
        const half_ns = div * 1_000_000_000 / (2 * BSC_CLOCK_HZ);
        if (half_ns < 1000) return;

        var at = wave.startFor(self.nowNs());
        switch (ev) {
            // (Both carry the same fields, but as types of their own, so they are taken apart
            // one at a time)
            .start => |st| at = pushI2cStart(wave, at, half_ns, st.addr, st.read, true, scl, sda),
            .no_device => |st| at = pushI2cStart(wave, at, half_ns, st.addr, st.read, false, scl, sda),
            .byte => |b| at = pushI2cByte(wave, at, half_ns, b.value, scl, sda, b.ack),
            // And a STOP is SDA rising while SCL is high, which leaves the bus idle
            .stop => {
                wave.push(at, 0);
                wave.push(at + half_ns / 2, scl);
                wave.push(at + half_ns, scl | sda);
                at += 2 * half_ns;
            },
        }
        wave.free_ns = at;
    }

    /// Lays out an SPI0 frame on the pins: the clock its divisor asks for, the bit going out on
    /// MOSI and the bit coming back on MISO beside each of its edges.
    ///
    /// The controller exchanges a frame the instant software writes the FIFO. This is the same
    /// frame over the time the wire would have taken for it, which is what a Pi shows on these
    /// pins. Only while the lines are followed; nothing else can tell.
    fn layOutSpi0Frame(self: *Bcm2835, out: u16, in: u16, bits: u5) void {
        if (!self.follow_lines or bits == 0) return;
        if (self.gpio.getPinFunction(spi0_pins.sck) != spi0_pins.alt) return;
        const sck = @as(u64, 1) << spi0_pins.sck;
        const mosi = @as(u64, 1) << spi0_pins.mosi;
        const miso = @as(u64, 1) << spi0_pins.miso;
        var mask: u64 = sck;
        if (self.gpio.getPinFunction(spi0_pins.mosi) == spi0_pins.alt) mask |= mosi;
        if (self.gpio.getPinFunction(spi0_pins.miso) == spi0_pins.alt) mask |= miso;
        self.spi0_wave.mask = mask;

        // SCK is the core clock over CLK's divisor, which is even and reads zero for 65536
        const cdiv: u64 = if (self.spi0.clk == 0) 65536 else self.spi0.clk;
        const half_ns = @max(cdiv * 1_000_000_000 / (2 * uart_mod.AuxMiniUart.CORE_CLOCK_HZ), 1);
        const cpol = self.spi0.cs & spi_mod.Spi0.CS_CPOL != 0;
        // CPHA says which of the clock's edges the bit on the wire is sampled on: with it clear
        // the bit is there before the first edge, with it set the first edge is what puts it there
        const cpha = self.spi0.cs & spi_mod.Spi0.CS_CPHA != 0;
        const idle: u64 = if (cpol) sck else 0;

        // What the pins did is recorded against the board's clock, which counts whole
        // microseconds, so a clock whose half period is shorter than one cannot be drawn: every
        // edge would land on the same microsecond as the last and the picture would be a
        // waveform the wire never carried. Above that the chip select alone says a transfer is
        // going on, which is as much as this can honestly show. A display's SPI runs at tens of
        // megahertz and is always in this case; a sensor's, at tens of kilohertz, never is.
        if (half_ns < 1000) return;

        var at = self.spi0_wave.startFor(self.nowNs());
        var k: u5 = bits;
        while (k > 0) {
            k -= 1;
            // A frame goes out most significant bit first
            const b: u4 = @intCast(@min(k, 15));
            var lv: u64 = 0;
            if ((out >> b) & 1 != 0) lv |= mosi;
            if ((in >> b) & 1 != 0) lv |= miso;
            self.spi0_wave.push(at, lv | (if (cpha) (idle ^ sck) else idle) & mask);
            self.spi0_wave.push(at + half_ns, lv | (if (cpha) idle else (idle ^ sck)) & mask);
            at += 2 * half_ns;
        }
        self.spi0_wave.push(at, idle & mask);
        self.spi0_wave.free_ns = at;
    }

    /// Drives each pin `GPFSEL` has given to a PWM channel or a UART to what that function is
    /// putting out: the channel's level, or the frame on the wire bit by bit.
    ///
    /// A UART's TX is only driven while the lines are followed. Outside that the pin is left to
    /// idle high, which is where a wire with nothing going out on it sits, and the bytes reach
    /// the console the same either way.
    fn applyAltPins(self: *Bcm2835, out: [2]bool) void {
        var mask: u64 = 0;
        var levels: u64 = 0;
        for (pwm_mod.Pwm.pins) |p| {
            const want: gpio_mod.Gpio.Function = switch (p.alt) {
                .alt0 => .alt0,
                .alt5 => .alt5,
            };
            if (self.gpio.getPinFunction(p.pin) != want) continue;
            const bit = @as(u64, 1) << p.pin;
            mask |= bit;
            if (out[p.channel]) levels |= bit;
        }
        if (self.follow_lines) {
            const now_ns = self.nowNs();
            for (uart_tx_pins) |u| {
                if (self.gpio.getPinFunction(u.pin) != u.alt) continue;
                const bit = @as(u64, 1) << u.pin;
                mask |= bit;
                if (self.txLine(u.instance).level(now_ns)) levels |= bit;
            }
            // SPI0 holds its chip select for as long as a transfer is active, which is state
            // rather than a waveform; its clock and data are where the frames laid out on them
            // have got to.
            const ta = self.spi0.cs & spi_mod.Spi0.CS_TA != 0;
            const which = self.spi0.cs & spi_mod.Spi0.CS_CS_MASK;
            const pol = self.spi0.cs & spi_mod.Spi0.CS_CSPOL != 0;
            for (spi0_pins.ce, 0..) |pin, n| {
                if (self.gpio.getPinFunction(pin) != spi0_pins.alt) continue;
                const bit = @as(u64, 1) << pin;
                mask |= bit;
                if ((ta and which == n) == pol) levels |= bit;
            }
            mask |= self.spi0_wave.mask;
            levels = (levels & ~self.spi0_wave.mask) | (self.spi0_wave.levels & self.spi0_wave.mask);
            for (&self.i2c_wave) |*w| {
                mask |= w.mask;
                levels = (levels & ~w.mask) | (w.levels & w.mask);
            }
        }
        _ = self.gpio.driveAlt(mask, levels);
    }

    /// A UART's TX line: UART0 is the PL011, UART1 the mini UART in the AUX block.
    fn txLine(self: *Bcm2835, instance: u1) *uart_mod.TxLine {
        return switch (instance) {
            0 => &self.uart0.tx_line,
            1 => &self.aux_uart.tx_line,
        };
    }

    /// Whether a device is watching a pin a PWM channel is driving, which is what makes it worth
    /// following the channels edge by edge rather than simply taking them on.
    fn watchingPwmPins(self: *const Bcm2835) bool {
        if (self.pin_watcher_count == 0) return false;
        return self.gpio.alt_mask != 0;
    }

    /// Runs the PWM channels up to the board's time now, driving the pins they have been given
    /// and showing a device on one of them every edge as it falls.
    ///
    /// Every watcher is then shown the pins once more, whether a channel moved or not: software
    /// driving a pin itself is the other way a device is told anything, and what reaches it that
    /// way is only as fine as the board's clock, which moves a slice of guest instructions at a
    /// time. That is close enough for what these devices do with a pin — an LED cares about how
    /// much of the time it is high, not when — and far too coarse for a protocol timed to the
    /// nanosecond, which is why those devices are kept off the board (`Kind.onChip`).
    pub fn advancePins(self: *Bcm2835) void {
        // Where the buses tell what they put on their wires. Taken afresh every time: the chip
        // is moved after it is made, so a pointer to it kept from then would not be to where it
        // ended up.
        for ([2]*i2c_mod.BscController{ &self.bsc0, &self.bsc1 }, 0..) |bsc, n| {
            bsc.wire = if (self.follow_lines) .{ .ctx = self, .instance = @intCast(n), .f = i2cWireEvent } else null;
        }
        // (A pin only picked up its channel when GPFSEL was written, which the channels know
        // nothing of: settle the pins first, so that `watchingPwmPins` sees them)
        self.applyAltPins(self.pwm.outputs());
        self.pwm.advance(self.cprman.pwmClockHz(), self.nowNs(), self.watchingPwmPins(), self);
        if (self.follow_lines) {
            const now_ns = self.nowNs();
            self.uart0.tx_line.advance(now_ns);
            self.aux_uart.tx_line.advance(now_ns);
            self.spi0_wave.advance(now_ns);
            for (&self.i2c_wave) |*w| w.advance(now_ns);
        } else {
            // Nothing can tell: a byte written is not kept waiting to be laid out as a frame,
            // so opening the pins does not show a burst of what went out before it was open
            self.uart0.tx_line.clear();
            self.aux_uart.tx_line.clear();
            self.spi0_wave.clear();
            self.spi0_wave.mask = 0;
            for (&self.i2c_wave) |*w| {
                w.clear();
                w.mask = 0;
            }
        }
        self.applyAltPins(self.pwm.outputs());
        self.pollPinWatchers(self.nowNs());
    }

    /// When a PWM channel next moves a pin a device is watching, in microseconds on the board's
    /// clock: a core asleep must be woken for it.
    pub fn usUntilPinEdge(self: *const Bcm2835, max_us: u64) u64 {
        var at_ns: ?u64 = null;
        if (self.watchingPwmPins()) at_ns = self.pwm.nextEdgeNs(self.cprman.pwmClockHz());
        if (self.follow_lines) {
            const now_ns = self.nowNs();
            for (uart_tx_pins) |u| {
                if (self.gpio.getPinFunction(u.pin) != u.alt) continue;
                const line = switch (u.instance) {
                    0 => &self.uart0.tx_line,
                    1 => &self.aux_uart.tx_line,
                };
                const t = line.nextEdgeNs(now_ns) orelse continue;
                at_ns = @min(at_ns orelse t, t);
            }
            if (self.spi0_wave.nextEdgeNs(now_ns)) |t| at_ns = @min(at_ns orelse t, t);
            for (&self.i2c_wave) |*w| {
                if (w.nextEdgeNs(now_ns)) |t| at_ns = @min(at_ns orelse t, t);
            }
        }
        const at = at_ns orelse return max_us;
        const now_ns = self.nowNs();
        if (at <= now_ns) return 1;
        return @max(@min((at - now_ns) / 1000, max_us), 1);
    }

    /// Puts a device on UART `instance`'s line (UART0, the PL011, or UART1, the mini UART), on
    /// the header. What the SoC sends it is tapped off the line, which (unlike the Bluetooth
    /// controller's) leaves the console reading it too.
    pub fn attachUart(self: *Bcm2835, device: uart_bus.Device, instance: u1) !void {
        if (self.uart_device_count == self.uart_devices.len) return error.TooManyDevices;
        self.uart_devices[self.uart_device_count] = .{ .device = device, .instance = instance };
        self.uart_device_count += 1;
        if (instance == 0) self.uart0.tx_tap = true else self.aux_uart.tx_tap = true;
    }

    /// Whether a device is on UART `instance`.
    fn onUart(self: *const Bcm2835, instance: u1) bool {
        for (self.uart_devices[0..self.uart_device_count]) |d| if (d.instance == instance) return true;
        return false;
    }

    /// The line a device on UART `instance` answers on.
    pub fn uartLine(self: *Bcm2835, instance: u1) uart_bus.Line {
        return .of(Bcm2835, self, instance);
    }

    /// What a device on UART `instance` has said, to come in on its RX as the FIFO has room.
    pub fn uartSend(self: *Bcm2835, instance: u1, bytes: []const u8) void {
        self.smp.device_lock.lock();
        defer self.smp.device_lock.unlock();
        for (bytes) |b| self.uart_out[instance].push(b);
        self.fillUartRx();
        // (Whoever is running the board may be saying this while the cores are asleep: the
        // interrupt that has arrived with it is what wakes them)
        if (instance == 0) self.updateIrqsBank2() else self.updateIrqsBank1();
        self.publishIrqSummary();
    }

    /// Hands each UART whatever a device on it has said and it has room for.
    fn fillUartRx(self: *Bcm2835) void {
        while (self.uart_out[0].len > 0 and self.uart0.rxSpace() > 0) self.uart0.pushRx(self.uart_out[0].pop().?);
        while (self.uart_out[1].len > 0 and self.aux_uart.rxSpace() > 0) self.aux_uart.pushRx(self.uart_out[1].pop().?);
    }

    /// Moves bytes between the UARTs and the devices on them, and lets a device say whatever the
    /// time has brought.
    fn pumpUartDevices(self: *Bcm2835) void {
        if (self.uart_device_count == 0) return;
        for (self.uart_devices[0..self.uart_device_count]) |d| {
            const sent = if (d.instance == 0) self.uart0.tx_capture_buf[0..self.uart0.tx_capture_len] else self.aux_uart.tx_capture_buf[0..self.aux_uart.tx_capture_len];
            for (sent) |b| d.device.receive(b);
            _ = d.device.poll(self.nowUs() * 1000);
        }
        // (Only what is tapped for a device is dropped here; the Bluetooth controller's own
        // capture is its to take, and it has the UART to itself where it has one)
        if (self.uart0.tx_tap and !self.uart0.tx_capture) self.uart0.tx_capture_len = 0;
        if (self.aux_uart.tx_tap and !self.aux_uart.tx_capture) self.aux_uart.tx_capture_len = 0;
        self.fillUartRx();
    }

    pub fn attachI2c(self: *Bcm2835, device: i2c_bus.Device, instance: u1) !void {
        try (if (instance == 0) &self.bsc0 else &self.bsc1).attach(device);
    }

    /// Puts an SPI device on SPI `instance`'s bus (SPI0, or the auxiliary SPI1), on the header:
    /// selected by GPIO `cs` held low, or (null) by the bus's CE0.
    pub fn attachSpi(self: *Bcm2835, device: spi_bus.Device, instance: u1, cs: ?u6) !void {
        if (self.spi_device_count == self.spi_devices.len) return error.TooManyDevices;
        self.spi_devices[self.spi_device_count] = .{ .device = device, .instance = instance, .cs = cs orelse spi_ce0[instance] };
        self.spi_device_count += 1;
        const e: spi_mod.Exchange = .{ .ctx = self, .instance = instance, .f = spiExchange };
        if (instance == 0) self.spi0.exchange = e else self.aux_uart.spi1.exchange = e;
    }

    /// Whether GPIO `pin` is held low, selecting a device: as an output, by the SoC; as one of
    /// SPI `instance`'s chip selects (CE0, CE1...), by the SPI, while it selects that one; as an
    /// input, by its pull-down. (Otherwise, it is high, or floats, selecting nothing.)
    fn spiSelectLow(self: *const Bcm2835, instance: u1, pin: u6) bool {
        const f = self.gpio.getPinFunction(pin);
        const role = self.gpio.roleOf(pin);
        if (role.bus == .spi and role.instance == instance and role.line == 1) {
            // (Its CE number, by its pin)
            const ce: u2 = switch (pin) {
                8, 18 => 0,
                7, 17 => 1,
                else => 2,
            };
            return if (instance == 0)
                self.spi0.cs & spi_mod.Spi0.CS_TA != 0 and self.spi0.cs & spi_mod.Spi0.CS_CS_MASK == ce
            else
                self.aux_uart.spi1.cntl0 & spi_mod.AuxSpi.CNTL0_ENABLE != 0 and self.aux_uart.spi1.cntl0 & (@as(u32, 1) << (17 + @as(u5, ce))) == 0;
        }
        return switch (f) {
            .output => !self.gpio.getPinLevel(pin),
            .input => self.gpio.pull_down_mask & (@as(u64, 1) << pin) != 0 and !self.gpio.getPinLevel(pin),
            else => false,
        };
    }

    /// Tells SPI devices their chip selects' levels, where they changed (and the log, where
    /// an SPI's transfer ended).
    fn spiSelects(self: *Bcm2835) void {
        for (self.spi_devices[0..self.spi_device_count]) |*d| {
            const sel = self.spiSelectLow(d.instance, d.cs);
            if (sel == d.selected) continue;
            d.selected = sel;
            d.device.select(sel);
        }
        if (!self.spi_logging) return;
        for (0..2) |i| {
            const instance: u1 = @intCast(i);
            const sel = self.spiSelectDriven(instance);
            if (self.spi_was_selected[i] and !sel) self.spi_log[i].deselected(&self.spi_text[i]);
            self.spi_was_selected[i] = sel;
        }
    }

    /// Whether any of SPI `instance`'s chip selects (its CEs, or its devices' GPIOs) is driven
    /// low: by the SPI, or as an output.
    fn spiSelectDriven(self: *const Bcm2835, instance: u1) bool {
        const ces: []const u6 = if (instance == 0) &.{ 8, 7 } else &.{ 18, 17, 16 };
        for (ces) |pin| if (self.spiPinDrivenLow(instance, pin)) return true;
        for (self.spi_devices[0..self.spi_device_count]) |d| {
            if (d.instance == instance and self.spiPinDrivenLow(instance, d.cs)) return true;
        }
        return false;
    }

    fn spiPinDrivenLow(self: *const Bcm2835, instance: u1, pin: u6) bool {
        const role = self.gpio.roleOf(pin);
        if (role.bus == .spi and role.instance == instance and role.line == 1) return self.spiSelectLow(instance, pin);
        return self.gpio.getPinFunction(pin) == .output and !self.gpio.getPinLevel(pin);
    }

    /// Keeps what the header's I2C and SPI buses carry, as text for the window (until the next
    /// boot).
    pub fn logBuses(self: *Bcm2835) void {
        self.spi_logging = true;
        self.spi_log = @splat(.{});
        self.spi_text = @splat(.{});
        self.spi_was_selected = @splat(false);
        for ([_]*i2c_mod.BscController{ &self.bsc0, &self.bsc1 }) |b| {
            b.logging = true;
            b.log = .{};
            b.log_text = .{};
        }
        const e0: spi_mod.Exchange = .{ .ctx = self, .instance = 0, .f = spiExchange };
        const e1: spi_mod.Exchange = .{ .ctx = self, .instance = 1, .f = spiExchange };
        self.spi0.exchange = e0;
        self.aux_uart.spi1.exchange = e1;
    }

    /// A frame SPI `instance` sends: to the device it selects (if one is), which sends back what
    /// comes back (or, with none, the line is low).
    fn spiExchange(ctx: *anyopaque, instance: u1, out: u16, bits: u5) u16 {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        self.spiSelects();
        const in: u16 = for (self.spi_devices[0..self.spi_device_count]) |d| {
            if (d.selected and d.instance == instance) break d.device.transfer(out, bits);
        } else 0;
        if (self.spi_logging) self.spi_log[instance].frame(out, in, bits, false, &self.spi_text[instance]);
        if (instance == 0) self.layOutSpi0Frame(out, in, bits);
        return in;
    }

    /// Plugs a BMP280 sensor into the I2C1 pins (at 0x76), or takes it out.
    pub fn setBmp280(self: *Bcm2835, on: bool) void {
        self.bsc1.device_count = 0;
        self.bmp280 = if (on) .{} else null;
        if (self.bmp280) |*b| self.bsc1.attach(b.i2cDevice()) catch unreachable;
    }

    pub fn setDsiConnected(self: *Bcm2835, connected: bool) void {
        self.dsi_connected = connected;
        if (!connected) self.touch_display.setTouch(false, 0, 0);
    }

    fn busReadFifoBulkOpaque(ctx: *anyopaque, raw_addr: u32, dst: []u8) bool {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        return switch (normalizeAddr(self.soc, raw_addr)) {
            sdhost_mod.SdHost.BASE_ADDR + 0x40 => self.sdhost.tryReadDataBulk(dst),
            sdhost_mod.ArasanSdhci.BASE_ADDR + 0x20 => self.sdhci.tryReadDataBulk(&self.sdhost, dst),
            EMMC2_BASE + 0x20 => self.soc == .bcm2711 and self.emmc2.tryReadDataBulk(&self.sdhost, dst),
            else => false,
        };
    }

    fn busWriteFifoBulkOpaque(ctx: *anyopaque, raw_addr: u32, src: []const u8) bool {
        const self: *Bcm2835 = @ptrCast(@alignCast(ctx));
        return switch (normalizeAddr(self.soc, raw_addr)) {
            sdhost_mod.SdHost.BASE_ADDR + 0x40 => self.sdhost.tryWriteDataBulk(src),
            sdhost_mod.ArasanSdhci.BASE_ADDR + 0x20 => self.sdhci.tryWriteDataBulk(&self.sdhost, src),
            EMMC2_BASE + 0x20 => self.soc == .bcm2711 and self.emmc2.tryWriteDataBulk(&self.sdhost, src),
            hdmi_mod.Hdmi.HD_BASE + hdmi_mod.Hdmi.HD_MAI_DATA => self.hdmi.writeMaiDataBulk(src, &self.audio_fifo),
            pwm_mod.Pwm.BASE_ADDR + pwm_mod.Pwm.PWM_FIF1 => self.pwm.writeFif1Bulk(src, &self.audio_fifo, self.audio_connected),
            audio_mod.I2sPcm.BASE_ADDR + audio_mod.I2sPcm.REG_FIFO_A => self.i2s.writeFifoBulk(src, &self.audio_fifo, self.audio_connected),
            else => false,
        };
    }

    const MmioPage = enum(u8) {
        none = 0,
        timer,
        txp,
        dma,
        asb,
        rpivid_asb,
        page_00b,
        pm,
        cprman,
        rng,
        mphi,
        gpio,
        uart0,
        sdhost,
        i2s,
        spi0,
        smi,
        bsc0,
        pv0,
        pv1,
        dsi1,
        pwm,
        thermal,
        aux_uart,
        sdhci,
        emmc2,
        hvs,
        bsc1,
        bsc2,
        pv2,
        hdmi_hd,
        hdmi_core,
        usb,
        v3d,
        pi4_hdmi,
        pv2_2711,
        pv3,
        pv4,
    };

    const MMIO_PAGE_TABLE: [4096]MmioPage = blk: {
        var table: [4096]MmioPage = @splat(.none);
        const Entry = struct { base: u32, size: u32, tag: MmioPage };
        const entries = [_]Entry{
            .{ .base = TIMER_BASE, .size = TIMER_SIZE, .tag = .timer },
            .{ .base = hdmi_mod.Txp.BASE_ADDR, .size = hdmi_mod.Txp.SIZE, .tag = .txp },
            .{ .base = dma_mod.DmaController.BASE_ADDR, .size = dma_mod.DmaController.SIZE, .tag = .dma },
            .{ .base = pm_mod.AsbBridge.BASE_ADDR, .size = pm_mod.AsbBridge.SIZE, .tag = .asb },
            .{ .base = pm_mod.AsbBridge.RPIVID_BASE_ADDR, .size = pm_mod.AsbBridge.SIZE, .tag = .rpivid_asb },
            .{ .base = INTC_BASE, .size = INTC_SIZE, .tag = .page_00b },
            .{ .base = timer_mod.ArmTimer.BASE_ADDR, .size = timer_mod.ArmTimer.SIZE, .tag = .page_00b },
            .{ .base = audio_mod.Vchiq.BASE_ADDR, .size = audio_mod.Vchiq.SIZE, .tag = .page_00b },
            .{ .base = mailbox_mod.Mailbox.BASE_ADDR, .size = mailbox_mod.Mailbox.SIZE, .tag = .page_00b },
            .{ .base = pm_mod.PowerManager.BASE_ADDR, .size = pm_mod.PowerManager.SIZE, .tag = .pm },
            .{ .base = cprman_mod.Cprman.BASE_ADDR, .size = cprman_mod.Cprman.SIZE, .tag = .cprman },
            .{ .base = pm_mod.Rng.BASE_ADDR, .size = pm_mod.Rng.SIZE, .tag = .rng },
            .{ .base = mphi_mod.Mphi.BASE_ADDR, .size = mphi_mod.Mphi.SIZE, .tag = .mphi },
            .{ .base = gpio_mod.Gpio.BASE_ADDR, .size = gpio_mod.Gpio.SIZE, .tag = .gpio },
            .{ .base = uart_mod.Pl011Uart.BASE_ADDR, .size = uart_mod.Pl011Uart.SIZE, .tag = .uart0 },
            .{ .base = sdhost_mod.SdHost.BASE_ADDR, .size = sdhost_mod.SdHost.SIZE, .tag = .sdhost },
            .{ .base = audio_mod.I2sPcm.BASE_ADDR, .size = audio_mod.I2sPcm.SIZE, .tag = .i2s },
            .{ .base = spi_mod.Spi0.BASE_ADDR, .size = spi_mod.Spi0.SIZE, .tag = .spi0 },
            .{ .base = smi_mod.Smi.BASE_ADDR, .size = smi_mod.Smi.SIZE, .tag = .smi },
            .{ .base = i2c_mod.BscController.BSC0_BASE, .size = i2c_mod.BscController.SIZE, .tag = .bsc0 },
            .{ .base = pv_mod.PixelValve.PV0_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv0 },
            .{ .base = pv_mod.PixelValve.PV1_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv1 },
            .{ .base = dsi_mod.Dsi1.BASE_ADDR, .size = dsi_mod.Dsi1.SIZE, .tag = .dsi1 },
            .{ .base = pwm_mod.Pwm.BASE_ADDR, .size = pwm_mod.Pwm.SIZE, .tag = .pwm },
            .{ .base = pm_mod.Thermal.BASE_ADDR, .size = pm_mod.Thermal.SIZE, .tag = .thermal },
            .{ .base = uart_mod.AuxMiniUart.BASE_ADDR, .size = uart_mod.AuxMiniUart.SIZE, .tag = .aux_uart },
            .{ .base = sdhost_mod.ArasanSdhci.BASE_ADDR, .size = sdhost_mod.ArasanSdhci.SIZE, .tag = .sdhci },
            .{ .base = EMMC2_BASE, .size = sdhost_mod.ArasanSdhci.SIZE, .tag = .emmc2 },
            .{ .base = hvs_mod.Hvs.BASE_ADDR, .size = hvs_mod.Hvs.SIZE_2711, .tag = .hvs },
            .{ .base = i2c_mod.BscController.BSC1_BASE, .size = i2c_mod.BscController.SIZE, .tag = .bsc1 },
            .{ .base = i2c_mod.BscController.BSC2_BASE, .size = i2c_mod.BscController.SIZE, .tag = .bsc2 },
            .{ .base = pv_mod.PixelValve.PV2_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv2 },
            .{ .base = hdmi_mod.Hdmi.HD_BASE, .size = hdmi_mod.Hdmi.HD_SIZE, .tag = .hdmi_hd },
            .{ .base = hdmi_mod.Hdmi.HDMI_BASE, .size = hdmi_mod.Hdmi.HDMI_SIZE, .tag = .hdmi_core },
            .{ .base = dwc2_mod.Dwc2Controller.BASE_ADDR, .size = dwc2_mod.Dwc2Controller.SIZE, .tag = .usb },
            .{ .base = v3d_mod.V3d.BASE_ADDR, .size = v3d_mod.V3d.SIZE, .tag = .v3d },
            // The same window, a VideoCore VI being two blocks of registers where a
            // VideoCore IV is one page; which core answers there is the board's.
            .{ .base = v3d42_mod.V3d42.BASE_ADDR, .size = v3d42_mod.V3d42.SIZE, .tag = .v3d },
            // The four pages of a BCM2711's HDMI block that something answers in. Each holds
            // more than one of its devices, and plenty that nothing here models, so one tag
            // takes all four and the address decides inside.
            .{ .base = hdmi_pi4_mod.Dvp.BASE_ADDR, .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = hdmi_pi4_mod.HdmiI2c.DDC0_BSC_BASE & ~@as(u32, 0xfff), .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = hdmi_pi4_mod.HdmiI2c.DDC1_AUTO_BASE & ~@as(u32, 0xfff), .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = hdmi_pi4_mod.HdmiI2c.DDC1_BSC_BASE & ~@as(u32, 0xfff), .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = hdmi_pi4_mod.HdmiTx.PACKET_BASE & ~@as(u32, 0xfff), .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = (hdmi_pi4_mod.HdmiTx.PACKET_BASE + hdmi_pi4_mod.HdmiTx.SOCKET_STRIDE) & ~@as(u32, 0xfff), .size = 0x1000, .tag = .pi4_hdmi },
            .{ .base = hdmi_pi4_mod.HdmiHd.BASE_ADDR, .size = hdmi_pi4_mod.HdmiHd.SIZE, .tag = .pi4_hdmi },
            // A BCM2711's three moved pixelvalves, which answer only on that chip.
            .{ .base = pv_mod.PixelValve.PV2_2711_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv2_2711 },
            .{ .base = pv_mod.PixelValve.PV3_2711_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv3 },
            .{ .base = pv_mod.PixelValve.PV4_2711_BASE, .size = pv_mod.PixelValve.SIZE, .tag = .pv4 },
        };
        for (entries) |e| {
            const first_page = (e.base - PERIPH_BASE) >> 12;
            const last_page = (e.base + e.size - 1 - PERIPH_BASE) >> 12;
            var p = first_page;
            while (p <= last_page) : (p += 1) {
                std.debug.assert(table[p] == .none or table[p] == e.tag);
                table[p] = e.tag;
            }
        }
        break :blk table;
    };

    pub inline fn updateIrqsBank0(self: *Bcm2835) void {
        self.intc.raw_level[0] = (@as(u32, @intFromBool(self.arm_timer.irqPending())) << 0) |
            (@as(u32, @intFromBool(self.mailbox.irqPending())) << 1) |
            (@as(u32, @intFromBool(self.vchiq.irqPending())) << 2);
        if (self.soc.hasGic()) self.updateGicSpisBank(0);
    }

    pub inline fn updateIrqsBank1(self: *Bcm2835) void {
        self.intc.raw_level[1] = (self.timer.cs & 0xf) |
            (@as(u32, @intFromBool(self.usb.irqPending())) << 9) |
            (@as(u32, @intFromBool(self.v3dIrqPending())) << 10) |
            (self.dma.irqLines() << 16) |
            (@as(u32, @intFromBool(self.aux_uart.irqPending())) << 29);
        if (self.soc.hasGic()) self.updateGicSpisBank(1);
    }

    pub inline fn updateIrqsBank2(self: *Bcm2835) void {
        self.intc.raw_level[2] = @as(u32, @intFromBool(self.mphi.irqPending())) |
            (@as(u32, @intFromBool(self.hvs.irqPending())) << 1) |
            (@as(u32, @intFromBool(self.pv2.irqPending())) << 10) |
            (@as(u32, @intFromBool(self.dsi1.irqPending())) << 12) |
            (@as(u32, @intFromBool(self.pv0.irqPending())) << 13) |
            (@as(u32, @intFromBool(self.pv1.irqPending())) << 14) |
            (@as(u32, @intFromBool(self.smi.irqPending())) << 16) |
            (@as(u32, self.gpio.irqLines()) << 17) |
            (@as(u32, @intFromBool(self.bsc0.irqPending() or self.bsc1.irqPending() or self.bsc2.irqPending())) << 21) |
            (@as(u32, @intFromBool(self.spi0.irqPending())) << 22) |
            (@as(u32, @intFromBool(self.i2s.irqPending())) << 23) |
            (@as(u32, @intFromBool(self.sdhost.irqPending())) << 24) |
            (@as(u32, @intFromBool(self.uart0.irqPending())) << 25) |
            (@as(u32, @intFromBool(self.sdhci.irqPending() or (self.soc == .bcm2711 and self.emmc2.irqPending()))) << 30);
        if (self.soc.hasGic()) {
            self.updateGicSpisBank(2);
            self.updatePi4PixelValveIrqs();
        }
    }

    /// Hands the five pixelvalves' interrupt lines to a BCM2711's GIC. These are the one part of
    /// bank 2 that does not reach the GIC through the bank itself: the chip gives each pixelvalve
    /// its own shared interrupt, and two of the five have no bank bit at all because a VideoCore IV
    /// had no such pixelvalves. Without this a display driver that has asked for end-of-frame on a
    /// pixelvalve sits waiting for an interrupt the chip would have delivered.
    inline fn updatePi4PixelValveIrqs(self: *Bcm2835) void {
        const PV = pv_mod.PixelValve;
        self.gic.setSpi(PV.PV0_IRQ_ID, self.pv0.irqPending());
        self.gic.setSpi(PV.PV2_IRQ_ID, self.pv2.irqPending());
        self.gic.setSpi(PV.PV3_IRQ_ID, self.pv3.irqPending());
        // Pixelvalve 1 and pixelvalve 4 are wired to the same line, so either of them raises it.
        self.gic.setSpi(PV.PV1_IRQ_ID, self.pv1.irqPending() or self.pv4.irqPending());
    }

    /// Which bank bit each of the BCM2711's shared peripheral interrupts comes from, as
    /// `bcm2711.dtsi` assigns them. A device tree's `GIC_SPI n` is interrupt ID `n + 32`, so
    /// the PL011's `GIC_SPI 121` is the 153 here.
    const GicSpi = struct { bank: u2, bit: u5, id: u32 };
    const gic_spis = [_]GicSpi{
        .{ .bank = 0, .bit = 1, .id = 65 }, // mailbox: GIC_SPI 33
        .{ .bank = 0, .bit = 2, .id = 66 }, // the VideoCore doorbell, which VCHIQ rings: GIC_SPI 34
        .{ .bank = 1, .bit = 0, .id = 96 }, // system timer 0..3: GIC_SPI 64..67
        .{ .bank = 1, .bit = 1, .id = 97 },
        .{ .bank = 1, .bit = 2, .id = 98 },
        .{ .bank = 1, .bit = 3, .id = 99 },
        .{ .bank = 1, .bit = 9, .id = 105 }, // USB: GIC_SPI 73
        .{ .bank = 1, .bit = 10, .id = 106 }, // V3D: GIC_SPI 74
        .{ .bank = 1, .bit = 16, .id = 112 }, // DMA 0..6: GIC_SPI 80..86
        .{ .bank = 1, .bit = 17, .id = 113 },
        .{ .bank = 1, .bit = 18, .id = 114 },
        .{ .bank = 1, .bit = 19, .id = 115 },
        .{ .bank = 1, .bit = 20, .id = 116 },
        .{ .bank = 1, .bit = 21, .id = 117 },
        .{ .bank = 1, .bit = 22, .id = 118 },
        .{ .bank = 1, .bit = 29, .id = 125 }, // the AUX block (uart1, spi1, spi2): GIC_SPI 93
        .{ .bank = 2, .bit = 1, .id = 129 }, // HVS: GIC_SPI 97
        .{ .bank = 2, .bit = 17, .id = 145 }, // GPIO banks 0..3: GIC_SPI 113..116
        .{ .bank = 2, .bit = 18, .id = 146 },
        .{ .bank = 2, .bit = 19, .id = 147 },
        .{ .bank = 2, .bit = 20, .id = 148 },
        .{ .bank = 2, .bit = 21, .id = 149 }, // I2C: GIC_SPI 117
        .{ .bank = 2, .bit = 22, .id = 150 }, // SPI0: GIC_SPI 118
        .{ .bank = 2, .bit = 24, .id = 152 }, // SDHOST: GIC_SPI 120
        .{ .bank = 2, .bit = 25, .id = 153 }, // UART0 (the PL011): GIC_SPI 121
        .{ .bank = 2, .bit = 30, .id = 158 }, // EMMC2: GIC_SPI 126
    };

    /// Hands the peripherals' interrupt lines to the GIC, taking them from the same bank values
    /// the `armctrl` controller is given so that there is one place a peripheral is polled.
    /// The lines of one bank, picked out at compile time so that refreshing a bank walks only
    /// its own and not all three banks' worth.
    fn gicSpisOf(comptime bank: u2) []const GicSpi {
        comptime {
            @setEvalBranchQuota(4000);
            var out: [gic_spis.len]GicSpi = undefined;
            var n: usize = 0;
            for (gic_spis) |m| {
                if (m.bank == bank) {
                    out[n] = m;
                    n += 1;
                }
            }
            const final = out[0..n].*;
            return &final;
        }
    }

    /// Hands one bank's lines to the GIC. Every place that refreshes a bank calls this, because
    /// a chip with a GIC takes its shared interrupts from the controller and not from the bank
    /// summary: a bank refreshed without it leaves the GIC on the last thing it was told.
    inline fn updateGicSpisBank(self: *Bcm2835, comptime bank: u2) void {
        const level = self.intc.raw_level[bank];
        inline for (comptime gicSpisOf(bank)) |m| {
            self.gic.setSpi(m.id, (level >> m.bit) & 1 != 0);
        }
    }

    /// Says which chip this is. Nearly every block asks `soc` when it is used, but the scaler
    /// has to know its generation before a display list arrives -- the list's own memory is at a
    /// different offset -- so this is the one place the two are kept in step.
    pub fn setSoc(self: *Bcm2835, kind: SocKind) void {
        self.soc = kind;
        self.hvs.gen5 = kind == .bcm2711;
        self.rng.rng200 = kind == .bcm2711;
        self.thermal.offset_mc = if (kind == .bcm2835) 407_000 else 412_000;
    }

    /// Updates all interrupt lines on `IntController` from peripheral states.
    pub fn updateIrqs(self: *Bcm2835) void {
        self.updateIrqsBank0();
        self.updateIrqsBank1();
        self.updateIrqsBank2();
        self.updateGenetIrq();
    }

    /// Triggers 60 Hz vertical blanking on PixelValves and HVS.
    pub fn triggerVblank(self: *Bcm2835) void {
        self.pv0.triggerVblank();
        self.pv1.triggerVblank();
        self.pv2.triggerVblank();
        // Only a BCM2711 has these two. Elsewhere nothing can enable them, as nothing maps them,
        // and a pixelvalve that is not scanning out has no frame to end.
        self.pv3.triggerVblank();
        self.pv4.triggerVblank();
        self.smi.triggerVblank();
        self.hvs.notifyVblank();
        self.usb.hid.syncCursorFeedback(self.hvs.getCursorHotspot(self.vc_ram));
        self.usb.tickSof(self.vc_ram);
        self.pollXhci();
        self.updateIrqs();
    }

    /// Connects or disconnects the simulated HDMI monitor cable (updating HPD register, DDC EDID, and GPIO 46/28 HDMI_HPD_N).
    pub fn setHdmiConnected(self: *Bcm2835, connected: bool) void {
        if (self.hdmi.connected == connected) return;
        self.hdmi.connected = connected;
        self.bsc2.has_hdmi_edid = connected;
        // A BCM2711 reads the same monitor through its own socket's hotplug bit and DDC bus
        self.hdmi_tx0.connected = connected;
        self.ddc0.has_edid = connected;
        // GPIO 46 (BCM2835) and GPIO 28 (BCM2837) are HDMI_HPD_N (active-low: 0 = connected, 1 = disconnected)
        self.gpio.setExternalPin(46, !connected);
        self.gpio.setExternalPin(28, !connected);
        self.updateIrqsBank2();
    }

    /// Connects or disconnects the simulated 3.5 mm audio/video jack.
    /// Note: Physical Raspberry Pi boards do not wire a jack-detect switch to any SoC GPIO;
    /// this state controls whether analog/PWM audio output is played on the host.
    pub fn setAudioConnected(self: *Bcm2835, connected: bool) void {
        self.audio_connected = connected;
    }

    /// Sets the simulated SoC temperature in degrees Celsius (`0..100` °C) for both the
    /// VideoCore property mailbox (`0x00030006`) and the `bcm2835-thermal` MMIO sensor.
    pub fn setCpuTemperatureCelsius(self: *Bcm2835, temp_c: u8) void {
        const temp_mc: u32 = @as(u32, temp_c) * 1000;
        self.mailbox.temperature_mc = temp_mc;
        self.thermal.temperature_mc = @intCast(temp_mc);
    }

    /// Advances paced audio DMA channels (`vc4-hdmi` MAI and `bcm2835-pwm`) and VCHIQ `AUDS` completions.
    pub fn advanceAudio(self: *Bcm2835, elapsed_us: u64) void {
        if (elapsed_us == 0) return;
        self.dma.advanceAudio(elapsed_us, self.hdmi.maiSampleRate(), self.vc_ram, self.dmaMmio());
        self.vchiq.advanceAudio(elapsed_us, self.vc_ram);
    }

    /// Samples the board `ACT` (green) and `PWR` (red) LED states for the 60 Hz UI frame.
    pub fn sampleBoardLeds(self: *Bcm2835, power_connected: bool) struct { act_on: bool, pwr_on: bool } {
        if (!power_connected) {
            self.sdhost.activity_latch = false;
            self.gpio.act_pulse_latch = false;
            self.mailbox.exp_act_latch = false;
            self.act_led_hold_frames = 0;
            return .{ .act_on = false, .pwr_on = false };
        }

        const sd_active = self.sdhost.activity_latch;
        self.sdhost.activity_latch = false;

        const gpio47_pulse = self.gpio.act_pulse_latch;
        self.gpio.act_pulse_latch = false;

        const exp_pulse = self.mailbox.exp_act_latch;
        self.mailbox.exp_act_latch = false;

        if (sd_active or gpio47_pulse or exp_pulse) {
            self.act_led_hold_frames = 2;
        } else if (self.act_led_hold_frames > 0) {
            self.act_led_hold_frames -= 1;
        }

        const gpio47_steady = (self.gpio.getPinFunction(47) == .output) and !self.gpio.getPinLevel(47);
        const gpio29_steady = (self.gpio.getPinFunction(29) == .output) and self.gpio.getPinLevel(29);
        const exp_steady = self.mailbox.exp_gpio_state[0] != 0;
        const act_on = gpio47_steady or gpio29_steady or exp_steady or (self.act_led_hold_frames > 0);

        const gpio35_off = (self.gpio.getPinFunction(35) == .output) and !self.gpio.getPinLevel(35);
        const exp_pwr_off = (self.mailbox.exp_gpio_state[7] == 0) or (self.mailbox.exp_gpio_state[2] != 0);
        const pwr_on = !gpio35_off and !exp_pwr_off;

        return .{ .act_on = act_on, .pwr_on = pwr_on };
    }

    pub const Output = hvs_mod.Hvs.Output;

    /// The size of `output`'s picture.
    pub fn outputSize(self: *const Bcm2835, output: Output) struct { width: u16, height: u16 } {
        return switch (output) {
            .hdmi => .{ .width = self.display_width, .height = self.display_height },
            .dsi => .{ .width = self.touch_display.model.width(), .height = self.touch_display.model.height() },
        };
    }

    /// Whether a display is plugged into `output`.
    pub fn outputConnected(self: *const Bcm2835, output: Output) bool {
        return switch (output) {
            .hdmi => self.hdmi.connected,
            .dsi => self.dsi_connected,
        };
    }

    /// Puts the firmware's framebuffer on the Touch Display if one is plugged in (at boot).
    pub fn placeFirmwareFramebuffer(self: *Bcm2835) void {
        self.fb_output = if (self.dsi_connected) .dsi else .hdmi;
        const size = self.outputSize(self.fb_output);
        self.mailbox.fb_width = size.width;
        self.mailbox.fb_height = size.height;
        self.mailbox.fb_virt_width = size.width;
        self.mailbox.fb_virt_height = size.height;
    }

    /// Composites the current frame of `output` (`width * height` pixels of `0xFFRRGGBB`) from HVS or Mailbox FB.
    pub fn renderDisplayFrame(self: *const Bcm2835, output: Output, out_argb: []u32, width: u32, height: u32) bool {
        if (!self.outputConnected(output)) return false;
        if (self.hvs.compositeFrame(self.vc_ram, output, out_argb, width, height)) {
            return true;
        }
        return self.fb_output == output and self.renderMailboxFb(out_argb, width, height);
    }

    fn renderMailboxFb(self: *const Bcm2835, out_argb: []u32, width: u32, height: u32) bool {
        if (!self.mailbox.fb_allocated) return false;
        const fb_phys = self.mailbox.fb_bus_addr & vc_bus.ramMask(self.vc_ram.len);
        const fb_w = self.mailbox.fb_width;
        const fb_h = self.mailbox.fb_height;
        const bpp = self.mailbox.fb_depth / 8;
        const pitch = self.mailbox.rowBytes();
        if (bpp < 2 or fb_w == 0 or fb_h == 0 or out_argb.len < width * height) return false;

        const fmt_mod = @import("../vc4/format.zig");
        // 32bpp pixels are B, G, R in memory unless the guest set the RGB pixel order
        const rgb = self.mailbox.fb_pixel_order == 1;

        // Fast path: 1:1 unscaled, packed Mailbox framebuffer (8-wide SIMD)
        if (fb_w == width and fb_h == height and pitch == fb_w * bpp) {
            const total_px: usize = @as(usize, width) * @as(usize, height);
            const total_bytes: usize = total_px * bpp;
            if (@as(usize, fb_phys) + total_bytes <= self.vc_ram.len) {
                const src_bytes = self.vc_ram[fb_phys..][0..total_bytes];
                if (bpp == 2) {
                    var i: usize = 0;
                    while (i + 8 <= total_px) : (i += 8) {
                        const p16_vec: @Vector(8, u16) = @bitCast(src_bytes[i * 2 ..][0..16].*);
                        out_argb[i..][0..8].* = @bitCast(fmt_mod.fromRgb565Vec8(p16_vec));
                    }
                    while (i < total_px) : (i += 1) {
                        const p16 = std.mem.readInt(u16, src_bytes[i * 2 ..][0..2], .little);
                        out_argb[i] = fmt_mod.fromRgb565(p16);
                    }
                    return true;
                } else if (bpp == 4) {
                    const opaque_mask8: @Vector(8, u32) = @splat(0xFF000000);
                    var i: usize = 0;
                    while (i + 8 <= total_px) : (i += 8) {
                        var src_v: @Vector(8, u32) = @bitCast(src_bytes[i * 4 ..][0..32].*);
                        if (rgb) src_v = swapRedBlueVec8(src_v);
                        out_argb[i..][0..8].* = @bitCast(src_v | opaque_mask8);
                    }
                    while (i < total_px) : (i += 1) {
                        const p = std.mem.readInt(u32, src_bytes[i * 4 ..][0..4], .little);
                        out_argb[i] = (if (rgb) swapRedBlue(p) else p) | 0xFF000000;
                    }
                    return true;
                }
            }
        }

        for (0..height) |y| {
            const sy = (@as(u32, @intCast(y)) * fb_h) / height;
            for (0..width) |x| {
                const sx = (@as(u32, @intCast(x)) * fb_w) / width;
                const off = fb_phys + sy * pitch + sx * bpp;
                if (off + bpp <= self.vc_ram.len) {
                    out_argb[y * width + x] = if (bpp == 2)
                        fmt_mod.fromRgb565(std.mem.readInt(u16, self.vc_ram[off..][0..2], .little))
                    else blk: {
                        const p = std.mem.readInt(u32, self.vc_ram[off..][0..4], .little);
                        break :blk (if (rgb) swapRedBlue(p) else p) | 0xFF000000;
                    };
                }
            }
        }
        return true;
    }

    fn swapRedBlue(p: u32) u32 {
        return (p & 0xFF00FF00) | ((p & 0xFF) << 16) | ((p >> 16) & 0xFF);
    }

    fn swapRedBlueVec8(v: @Vector(8, u32)) @Vector(8, u32) {
        const ga: @Vector(8, u32) = @splat(0xFF00FF00);
        const lo: @Vector(8, u32) = @splat(0xFF);
        return (v & ga) | ((v & lo) << @splat(16)) | ((v >> @splat(16)) & lo);
    }

    /// Composites the current frame of `output` (`outputSize` pixels) only if the display list,
    /// V3D output, or scanout RAM changed.
    /// What rendering a frame came to: whether the output has a picture, and whether it moved.
    pub const DisplayFrame = struct { active: bool, changed: bool };

    pub fn renderDisplayFrameIfChanged(
        self: *Bcm2835,
        output: Output,
        out_argb: []u32,
        force_redraw: bool,
        cpu_was_active: bool,
    ) DisplayFrame {
        const size = self.outputSize(output);
        const width: u32 = size.width;
        const height: u32 = size.height;
        const force = force_redraw or output != self.last_output;
        self.last_output = output;
        if (!self.outputConnected(output)) {
            self.last_display_hash = 0;
            self.last_display_was_hvs = false;
            return .{ .active = false, .changed = false };
        }
        // The Touch Display's backlight is off: black, whatever is sent to it
        if (output == .dsi and !self.touch_display.lit()) {
            const was_dark = self.last_display_hash == dark_display_hash and !force;
            @memset(out_argb[0 .. width * height], 0xFF000000);
            self.last_display_hash = dark_display_hash;
            self.last_display_was_hvs = false;
            return .{ .active = true, .changed = !was_dark };
        }

        const dlist_dirty = self.hvs.dlist_updated;
        self.hvs.dlist_updated = false;
        const v3d_dirty = self.v3d.takeFrameDirty();

        if (self.hvs.isActive(output)) {
            if (!force and self.last_display_was_hvs and !dlist_dirty and !v3d_dirty) {
                if (!cpu_was_active) {
                    return .{ .active = true, .changed = false };
                }
                const h = self.hvs.computeActivePlanesHash(self.vc_ram, output, width, height);
                if (h != 0 and h == self.last_display_hash) {
                    return .{ .active = true, .changed = false };
                }
                if (self.hvs.compositeFrame(self.vc_ram, output, out_argb, width, height)) {
                    self.last_display_hash = h;
                    self.last_display_was_hvs = true;
                    return .{ .active = true, .changed = true };
                }
            } else if (self.hvs.compositeFrame(self.vc_ram, output, out_argb, width, height)) {
                self.last_display_hash = self.hvs.computeActivePlanesHash(self.vc_ram, output, width, height);
                self.last_display_was_hvs = true;
                return .{ .active = true, .changed = true };
            }
        }

        if (self.mailbox.fb_allocated and self.fb_output == output) {
            const fb_phys = self.mailbox.fb_bus_addr & vc_bus.ramMask(self.vc_ram.len);
            const fb_w = self.mailbox.fb_width;
            const fb_h = self.mailbox.fb_height;
            const bpp = self.mailbox.fb_depth / 8;
            if (bpp >= 2 and fb_w > 0 and fb_h > 0) {
                const fb_bytes: usize = @as(usize, self.mailbox.rowBytes()) * @as(usize, fb_h);
                var h: u64 = 0;
                if (@as(usize, fb_phys) + fb_bytes <= self.vc_ram.len) {
                    if (!force and !self.last_display_was_hvs and !v3d_dirty) {
                        if (!cpu_was_active and self.last_display_hash != 0) {
                            return .{ .active = true, .changed = false };
                        }
                        h = std.hash.Wyhash.hash(0x517CC1B727220A95 ^ @as(u64, self.mailbox.fb_pixel_order), self.vc_ram[fb_phys..][0..fb_bytes]);
                        if (h == self.last_display_hash) {
                            return .{ .active = true, .changed = false };
                        }
                    } else {
                        h = std.hash.Wyhash.hash(0x517CC1B727220A95 ^ @as(u64, self.mailbox.fb_pixel_order), self.vc_ram[fb_phys..][0..fb_bytes]);
                    }
                }
                if (self.renderMailboxFb(out_argb, width, height)) {
                    self.last_display_hash = h;
                    self.last_display_was_hvs = false;
                    return .{ .active = true, .changed = true };
                }
            }
        }

        self.last_display_hash = 0;
        self.last_display_was_hvs = false;
        return .{ .active = false, .changed = false };
    }

    /// `last_display_hash` for a frame left black by the Touch Display's backlight being off.
    const dark_display_hash: u64 = 1;

    /// EMMC2 as it comes up: the card is on it and no radio is, which is how a Pi 4 is wired.
    /// `bcm2711-rpi-4-b.dts` marks it `broken-cd`, there being no card-detect line to read.
    fn emmc2Reset() sdhost_mod.ArasanSdhci {
        return .{ .routed_to_sd_card = true, .routed_to_wifi = false };
    }

    /// Folds the addresses a peripheral answers at onto the one window the dispatch uses,
    /// `0x20000000..0x20ffffff`: the VideoCore's own `0x7e000000`, and whichever physical base
    /// this chip puts them at.
    ///
    /// Which base that is has to be the chip's own rather than all of them at once, because a
    /// BCM2711 has real SDRAM where a BCM2837's peripherals are: the top 16 MiB of a 1 GiB Pi 4
    /// is memory, and folding it would turn a load from it into a register read.
    fn normalizeAddr(kind: SocKind, addr: u32) u32 {
        const top = addr & 0xFF000000;
        if (top == 0x7E000000 or top == kind.periphPhys()) {
            return 0x20000000 | (addr & 0x00FFFFFF);
        }
        // The BCM2711's ARM-local bus: `bcm2711.dtsi` maps 0x40000000 there to 0xff800000, so
        // the L1 controller and the GIC answer at both.
        if (kind == .bcm2711 and addr -% BCM2711_LOCAL_PHYS < 0x00800000) {
            return 0x40000000 | (addr - BCM2711_LOCAL_PHYS);
        }
        return addr;
    }

    inline fn isMmioAddr(self: *const Bcm2835, addr: u32) bool {
        return (addr -% PERIPH_BASE < (PERIPH_END - PERIPH_BASE)) or
            (addr -% local_intc_mod.LocalIntc.BASE_ADDR < local_intc_mod.LocalIntc.SIZE) or
            (self.soc.hasGic() and isGicAddr(addr)) or
            (self.soc.hasGenet() and isGenetAddr(addr)) or
            (self.soc.hasAvsMonitor() and isAvsAddr(addr)) or
            (self.soc.hasPcie() and (isPcieAddr(addr) or self.isXhciAddr(addr)));
    }

    /// Whether `addr` is in the USB controller's BAR, as the cached window says.
    inline fn isXhciAddr(self: *const Bcm2835, addr: u32) bool {
        const w = self.xhci_window orelse return false;
        return addr -% w.base < w.end - w.base;
    }

    /// Whether `addr` is GENET's window. It is on the SCB bus rather than with the peripherals,
    /// at `0xfd580000` where `bcm2711.dtsi` maps the bus's `0x7d580000`, so `normalizeAddr` leaves
    /// it where it is and the dispatch has to pick it out the way it does the GIC's.
    inline fn isGenetAddr(addr: u32) bool {
        return addr -% genet_mod.Genet.BASE_ADDR < genet_mod.Genet.SIZE;
    }

    /// Whether `addr` is the AVS monitor's window, on the same SCB bus as GENET and picked out
    /// the same way.
    inline fn isAvsAddr(addr: u32) bool {
        return addr -% pm_mod.AvsMonitor.BASE_ADDR < pm_mod.AvsMonitor.SIZE;
    }

    /// Whether `addr` is the PCIe controller's own window, which is on the same SCB bus as GENET
    /// and picked out the same way.
    inline fn isPcieAddr(addr: u32) bool {
        return addr -% pcie_mod.Pcie.BASE_ADDR < pcie_mod.Pcie.SIZE;
    }

    /// Whether `addr` (normalized onto the ARM-local bus) is one of the GIC's two windows.
    inline fn isGicAddr(addr: u32) bool {
        return (addr -% gic_mod.Gic400.DIST_BASE < gic_mod.Gic400.DIST_SIZE) or
            (addr -% gic_mod.Gic400.CPU_BASE < gic_mod.Gic400.CPU_SIZE);
    }

    /// The 3D core's window at `0x7ec00000`, which holds whichever core the board has: a
    /// VideoCore IV's single page of registers, or a VideoCore VI's hub and core 0, which is four
    /// times as much. So a board with the earlier core answers only in that first page, and the
    /// rest of the window is as unemulated for it as any other address.
    /// Whether the 3D core is out of reset and joined to the bus, which on a BCM2711 is three
    /// things rather than one.
    ///
    /// `bcm2835_power_power_on` is not the sequence this chip uses -- the driver returns out of
    /// it immediately once it has found the second bridge -- so `POWUP` and the handshake that
    /// follows it never happen here. What happens instead is `bcm2835_asb_power_on`: set
    /// `V3DRSTN` in `PM_GRAFX` to let the core out of reset, then clear `REQ_STOP` in each of the
    /// second bridge's two V3D registers and wait for `ACK` to go with it. Until all three are
    /// done the core is not on the bus.
    ///
    /// What a board does when it is read anyway has not been measured, and may be worse than
    /// this: an access to an unpowered domain can stall the bus rather than answer. Zero is the
    /// kinder failure and still the right shape of one -- a driver reading for the V3D magic
    /// gets something that is not it, and stops.
    fn v3dAttached(self: *const Bcm2835) bool {
        if (self.soc != .bcm2711) return true;
        if (self.pm.regs[pm_mod.PowerManager.PM_GRAFX / 4] & pm_mod.PowerManager.PM_V3DRSTN == 0) {
            return false;
        }
        const stopped = pm_mod.AsbBridge.ASB_ACK | pm_mod.AsbBridge.ASB_REQ_STOP;
        if (self.rpivid_asb.read32(pm_mod.AsbBridge.ASB_V3D_S_CTRL) & stopped != 0) return false;
        return self.rpivid_asb.read32(pm_mod.AsbBridge.ASB_V3D_M_CTRL) & stopped == 0;
    }

    fn readV3d(self: *Bcm2835, addr: u32) u32 {
        if (self.soc == .bcm2711) {
            if (!self.v3dAttached()) return 0;
            return self.v3d42.read32(addr - v3d42_mod.V3d42.BASE_ADDR);
        }
        if (addr -% v3d_mod.V3d.BASE_ADDR >= v3d_mod.V3d.SIZE) {
            self.reportUnmappedMmio(addr);
            return 0;
        }
        return self.v3d.read32(addr - v3d_mod.V3d.BASE_ADDR);
    }

    fn writeV3d(self: *Bcm2835, addr: u32, val: u32) void {
        if (self.soc == .bcm2711) {
            if (!self.v3dAttached()) return;
            self.v3d42.write32(addr - v3d42_mod.V3d42.BASE_ADDR, val, self.vc_ram);
            return;
        }
        if (addr -% v3d_mod.V3d.BASE_ADDR >= v3d_mod.V3d.SIZE) {
            self.reportUnmappedMmio(addr);
            return;
        }
        self.v3d.write32(addr - v3d_mod.V3d.BASE_ADDR, val, self.vc_ram);
    }

    /// Whichever 3D core the board has, asking for the line the `armctrl` bank calls V3D's.
    inline fn v3dIrqPending(self: *const Bcm2835) bool {
        return if (self.soc == .bcm2711) self.v3d42.irqPending() else self.v3d.irqPending();
    }

    /// The second AXI async bridge, which only a BCM2711 has.
    fn readRpividAsb(self: *Bcm2835, addr: u32) u32 {
        if (self.soc != .bcm2711 or addr -% pm_mod.AsbBridge.RPIVID_BASE_ADDR >= pm_mod.AsbBridge.SIZE) {
            self.reportUnmappedMmio(addr);
            return 0;
        }
        return self.rpivid_asb.read32(addr - pm_mod.AsbBridge.RPIVID_BASE_ADDR);
    }

    fn writeRpividAsb(self: *Bcm2835, addr: u32, val: u32) void {
        if (self.soc != .bcm2711 or addr -% pm_mod.AsbBridge.RPIVID_BASE_ADDR >= pm_mod.AsbBridge.SIZE) {
            self.reportUnmappedMmio(addr);
            return;
        }
        self.rpivid_asb.write32(addr - pm_mod.AsbBridge.RPIVID_BASE_ADDR, val);
    }

    const Dvp = hdmi_pi4_mod.Dvp;
    const AonIntc = hdmi_pi4_mod.AonIntc;
    const HdmiI2c = hdmi_pi4_mod.HdmiI2c;
    const HdmiTx = hdmi_pi4_mod.HdmiTx;
    const HdmiHd = hdmi_pi4_mod.HdmiHd;

    /// One of the pixelvalves only a BCM2711 has at that address.
    fn readPi4PixelValve(self: *Bcm2835, pv: *pv_mod.PixelValve, base: u32, addr: u32) u32 {
        if (self.soc != .bcm2711 or addr -% base >= pv_mod.PixelValve.SIZE) {
            self.reportUnmappedMmio(addr);
            return 0;
        }
        return pv.read32(addr - base);
    }

    fn writePi4PixelValve(self: *Bcm2835, pv: *pv_mod.PixelValve, base: u32, addr: u32, val: u32) void {
        if (self.soc != .bcm2711 or addr -% base >= pv_mod.PixelValve.SIZE) {
            self.reportUnmappedMmio(addr);
            return;
        }
        pv.write32(addr - base, val);
        self.updateIrqsBank2();
    }

    /// The BCM2711's HDMI block, whose pages hold several devices apiece. Everything in them that
    /// is not one of the four modelled here is a transmitter register, and saying so is the point:
    /// a display driver poking at a phy that does not exist should hear about it.
    fn readPi4Hdmi(self: *Bcm2835, addr: u32) u32 {
        if (self.soc == .bcm2711) switch (addr) {
            Dvp.BASE_ADDR...Dvp.BASE_ADDR + Dvp.SIZE - 1 => return self.dvp.read32(addr - Dvp.BASE_ADDR),
            AonIntc.BASE_ADDR...AonIntc.BASE_ADDR + AonIntc.SIZE - 1 => return self.aon_intc.read32(addr - AonIntc.BASE_ADDR),
            HdmiI2c.DDC0_BSC_BASE...HdmiI2c.DDC0_BSC_BASE + HdmiI2c.BSC_SIZE - 1 => return self.ddc0.readBsc(addr - HdmiI2c.DDC0_BSC_BASE),
            HdmiI2c.DDC1_BSC_BASE...HdmiI2c.DDC1_BSC_BASE + HdmiI2c.BSC_SIZE - 1 => return self.ddc1.readBsc(addr - HdmiI2c.DDC1_BSC_BASE),
            HdmiI2c.DDC0_AUTO_BASE...HdmiI2c.DDC0_AUTO_BASE + HdmiI2c.AUTO_SIZE - 1 => return self.ddc0.readAuto(addr - HdmiI2c.DDC0_AUTO_BASE),
            HdmiI2c.DDC1_AUTO_BASE...HdmiI2c.DDC1_AUTO_BASE + HdmiI2c.AUTO_SIZE - 1 => return self.ddc1.readAuto(addr - HdmiI2c.DDC1_AUTO_BASE),
            HdmiHd.BASE_ADDR...HdmiHd.BASE_ADDR + HdmiHd.SIZE - 1 => return self.hdmi_hd.read32(addr - HdmiHd.BASE_ADDR),
            else => {
                if (self.hdmi_tx0.wordFor(addr)) |w| return self.hdmi_tx0.read32(w);
                if (self.hdmi_tx1.wordFor(addr)) |w| return self.hdmi_tx1.read32(w);
            },
        };
        self.reportUnmappedMmio(addr);
        return 0;
    }

    fn writePi4Hdmi(self: *Bcm2835, addr: u32, val: u32) void {
        if (self.soc == .bcm2711) switch (addr) {
            Dvp.BASE_ADDR...Dvp.BASE_ADDR + Dvp.SIZE - 1 => return self.dvp.write32(addr - Dvp.BASE_ADDR, val),
            AonIntc.BASE_ADDR...AonIntc.BASE_ADDR + AonIntc.SIZE - 1 => return self.aon_intc.write32(addr - AonIntc.BASE_ADDR, val),
            HdmiI2c.DDC0_BSC_BASE...HdmiI2c.DDC0_BSC_BASE + HdmiI2c.BSC_SIZE - 1 => return self.ddc0.writeBsc(addr - HdmiI2c.DDC0_BSC_BASE, val),
            HdmiI2c.DDC1_BSC_BASE...HdmiI2c.DDC1_BSC_BASE + HdmiI2c.BSC_SIZE - 1 => return self.ddc1.writeBsc(addr - HdmiI2c.DDC1_BSC_BASE, val),
            HdmiI2c.DDC0_AUTO_BASE...HdmiI2c.DDC0_AUTO_BASE + HdmiI2c.AUTO_SIZE - 1 => return self.ddc0.writeAuto(addr - HdmiI2c.DDC0_AUTO_BASE, val),
            HdmiI2c.DDC1_AUTO_BASE...HdmiI2c.DDC1_AUTO_BASE + HdmiI2c.AUTO_SIZE - 1 => return self.ddc1.writeAuto(addr - HdmiI2c.DDC1_AUTO_BASE, val),
            HdmiHd.BASE_ADDR...HdmiHd.BASE_ADDR + HdmiHd.SIZE - 1 => return self.hdmi_hd.write32(addr - HdmiHd.BASE_ADDR, val),
            else => {
                if (self.hdmi_tx0.wordFor(addr)) |w| return self.hdmi_tx0.write32(w, val);
                if (self.hdmi_tx1.wordFor(addr)) |w| return self.hdmi_tx1.write32(w, val);
            },
        };
        self.reportUnmappedMmio(addr);
    }

    pub fn read8(self: *Bcm2835, raw_addr: u32) u8 {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off < self.vc_ram.len) return self.vc_ram[ram_off];
            return 0;
        }
        const word = self.cpuReadMmio32(addr & ~@as(u32, 3));
        const shift: u5 = @intCast((addr & 3) * 8);
        return @truncate(word >> shift);
    }

    pub fn read16(self: *Bcm2835, raw_addr: u32) u16 {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off + 2 <= self.vc_ram.len) return std.mem.readInt(u16, self.vc_ram[ram_off..][0..2], .little);
            return 0;
        }
        const word = self.cpuReadMmio32(addr & ~@as(u32, 3));
        const shift: u5 = @intCast((addr & 2) * 8);
        return @truncate(word >> shift);
    }

    pub fn read32(self: *Bcm2835, raw_addr: u32) u32 {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off + 4 <= self.vc_ram.len) return std.mem.readInt(u32, self.vc_ram[ram_off..][0..4], .little);
            return 0;
        }
        return self.cpuReadMmio32(addr & ~@as(u32, 3));
    }

    pub fn write8(self: *Bcm2835, raw_addr: u32, val: u8) void {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off < self.vc_ram.len) self.vc_ram[ram_off] = val;
            return;
        }
        self.cpuWriteMmioNarrow(addr, val, 1);
    }

    pub fn write16(self: *Bcm2835, raw_addr: u32, val: u16) void {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off + 2 <= self.vc_ram.len) std.mem.writeInt(u16, self.vc_ram[ram_off..][0..2], val, .little);
            return;
        }
        self.cpuWriteMmioNarrow(addr, val, 2);
    }

    /// A write narrower than a word. The chip's registers are words and take such a write as a
    /// whole one, which is what a byte or halfword store to any of them has always come to here.
    /// The GIC's priority and target bytes are the exception: one byte to an interrupt, each
    /// writable on its own, so a store to one has to leave the three beside it alone. Linux sets
    /// an interrupt's affinity with exactly that store, and collapsed to a word it landed in the
    /// wrong lane and cleared the other three interrupts' targets, which stopped the GIC from
    /// delivering them to any core at all.
    /// `val`, as wide as `bytes`, put into the word `old` at the lane `addr` names. What a
    /// register that takes a narrow write makes of one: the rest of the word is left alone.
    inline fn narrowLaneInto(old: u32, addr: u32, val: u32, bytes: u5) u32 {
        const shift: u5 = @intCast((addr & 3) * 8);
        const width: u32 = switch (bytes) {
            1 => 0xff,
            2 => 0xffff,
            else => 0xffff_ffff,
        };
        return (old & ~(width << shift)) | ((val & width) << shift);
    }

    inline fn cpuWriteMmioNarrow(self: *Bcm2835, addr: u32, val: u32, bytes: u5) void {
        const word = addr & ~@as(u32, 3);
        if (self.soc.hasGic() and isGicAddr(addr)) {
            const dist = addr -% gic_mod.Gic400.DIST_BASE < gic_mod.Gic400.DIST_SIZE;
            const base = if (dist) gic_mod.Gic400.DIST_BASE else gic_mod.Gic400.CPU_BASE;
            if (gic_mod.Gic400.takesBytes(dist, addr - base)) {
                const old = self.gic.read32(self.mmio_core, dist, word - base);
                self.cpuWriteMmio32(word, narrowLaneInto(old, addr, val, bytes));
                return;
            }
        }
        if (self.soc.hasPcie() and isPcieAddr(addr)) {
            const off = word - pcie_mod.Pcie.BASE_ADDR;
            if (pcie_mod.Pcie.takesBytes(off)) {
                self.cpuWriteMmio32(word, narrowLaneInto(self.pcie.read32(off), addr, val, bytes));
                return;
            }
        }
        self.cpuWriteMmio32(word, val);
    }

    pub fn write32(self: *Bcm2835, raw_addr: u32, val: u32) void {
        const addr = normalizeAddr(self.soc, raw_addr);
        if (!self.isMmioAddr(addr)) {
            const ram_off = addr & vc_bus.ramMask(self.vc_ram.len);
            if (ram_off + 4 <= self.vc_ram.len) std.mem.writeInt(u32, self.vc_ram[ram_off..][0..4], val, .little);
            return;
        }
        self.cpuWriteMmio32(addr & ~@as(u32, 3), val);
    }

    pub fn readMmio32(self: *Bcm2835, addr: u32) u32 {
        const periph_off = addr -% PERIPH_BASE;
        if (periph_off < (PERIPH_END - PERIPH_BASE)) {
            return switch (MMIO_PAGE_TABLE[periph_off >> 12]) {
                .none => blk: {
                    self.reportUnmappedMmio(addr);
                    break :blk 0;
                },
                .timer => if (addr -% TIMER_BASE < TIMER_SIZE) self.timer.read32(addr - TIMER_BASE) else 0,
                .txp => if (addr -% hdmi_mod.Txp.BASE_ADDR < hdmi_mod.Txp.SIZE) self.txp.read32(addr - hdmi_mod.Txp.BASE_ADDR) else 0,
                .dma => self.dma.read32(addr - dma_mod.DmaController.BASE_ADDR),
                .asb => if (addr -% pm_mod.AsbBridge.BASE_ADDR < pm_mod.AsbBridge.SIZE) self.asb.read32(addr - pm_mod.AsbBridge.BASE_ADDR) else 0,
                .rpivid_asb => self.readRpividAsb(addr),
                .pi4_hdmi => self.readPi4Hdmi(addr),
                .pv2_2711 => self.readPi4PixelValve(&self.pv2, pv_mod.PixelValve.PV2_2711_BASE, addr),
                .pv3 => self.readPi4PixelValve(&self.pv3, pv_mod.PixelValve.PV3_2711_BASE, addr),
                .pv4 => self.readPi4PixelValve(&self.pv4, pv_mod.PixelValve.PV4_2711_BASE, addr),
                .page_00b => {
                    if (addr -% INTC_BASE < INTC_SIZE) {
                        self.updateIrqs();
                        return self.intc.read32(addr - INTC_BASE);
                    }
                    if (addr -% timer_mod.ArmTimer.BASE_ADDR < timer_mod.ArmTimer.SIZE) {
                        return self.arm_timer.read32(addr - timer_mod.ArmTimer.BASE_ADDR);
                    }
                    if (addr -% audio_mod.Vchiq.BASE_ADDR < audio_mod.Vchiq.SIZE) {
                        return self.vchiq.read32(addr - audio_mod.Vchiq.BASE_ADDR);
                    }
                    if (addr -% mailbox_mod.Mailbox.BASE_ADDR < mailbox_mod.Mailbox.SIZE) {
                        return self.mailbox.read32(addr - mailbox_mod.Mailbox.BASE_ADDR);
                    }
                    return 0;
                },
                .pm => if (addr -% pm_mod.PowerManager.BASE_ADDR < pm_mod.PowerManager.SIZE) self.pm.read32(addr - pm_mod.PowerManager.BASE_ADDR) else 0,
                .cprman => self.cprman.read32(addr - cprman_mod.Cprman.BASE_ADDR),
                .rng => if (addr -% pm_mod.Rng.BASE_ADDR < pm_mod.Rng.SIZE) self.rng.read32(addr - pm_mod.Rng.BASE_ADDR) else 0,
                .mphi => self.mphi.read32(addr - mphi_mod.Mphi.BASE_ADDR),
                .gpio => if (addr -% gpio_mod.Gpio.BASE_ADDR < gpio_mod.Gpio.SIZE) self.gpio.read32(addr - gpio_mod.Gpio.BASE_ADDR) else 0,
                .uart0 => blk: {
                    const v = self.uart0.read32(addr - uart_mod.Pl011Uart.BASE_ADDR);
                    if ((self.bt_uart == .pl011 or self.onUart(0)) and addr == uart_mod.Pl011Uart.BASE_ADDR) {
                        self.pumpBt();
                        self.updateIrqsBank2();
                    }
                    break :blk v;
                },
                .sdhost => if (addr -% sdhost_mod.SdHost.BASE_ADDR < sdhost_mod.SdHost.SIZE) self.sdhost.read32(addr - sdhost_mod.SdHost.BASE_ADDR) else 0,
                .i2s => if (addr -% audio_mod.I2sPcm.BASE_ADDR < audio_mod.I2sPcm.SIZE) self.i2s.read32(addr - audio_mod.I2sPcm.BASE_ADDR) else 0,
                .spi0 => if (addr -% spi_mod.Spi0.BASE_ADDR < spi_mod.Spi0.SIZE) self.spi0.read32(addr - spi_mod.Spi0.BASE_ADDR) else 0,
                .smi => if (addr -% smi_mod.Smi.BASE_ADDR < smi_mod.Smi.SIZE) self.smi.read32(addr - smi_mod.Smi.BASE_ADDR) else 0,
                .bsc0 => if (addr -% i2c_mod.BscController.BSC0_BASE < i2c_mod.BscController.SIZE) blk: {
                    self.syncDisplayBus();
                    break :blk self.bsc0.read32(addr - i2c_mod.BscController.BSC0_BASE);
                } else 0,
                .pv0 => if (addr -% pv_mod.PixelValve.PV0_BASE < pv_mod.PixelValve.SIZE) self.pv0.read32(addr - pv_mod.PixelValve.PV0_BASE) else 0,
                .pv1 => if (addr -% pv_mod.PixelValve.PV1_BASE < pv_mod.PixelValve.SIZE) self.pv1.read32(addr - pv_mod.PixelValve.PV1_BASE) else 0,
                .dsi1 => if (addr -% dsi_mod.Dsi1.BASE_ADDR < dsi_mod.Dsi1.SIZE) self.dsi1.read32(addr - dsi_mod.Dsi1.BASE_ADDR) else 0,
                .pwm => if (addr -% pwm_mod.Pwm.BASE_ADDR < pwm_mod.Pwm.SIZE) self.pwm.read32(addr - pwm_mod.Pwm.BASE_ADDR) else 0,
                .thermal => if (addr -% pm_mod.Thermal.BASE_ADDR < pm_mod.Thermal.SIZE) self.thermal.read32(addr - pm_mod.Thermal.BASE_ADDR) else 0,
                .aux_uart => if (addr -% uart_mod.AuxMiniUart.BASE_ADDR < uart_mod.AuxMiniUart.SIZE) blk: {
                    const v = self.aux_uart.read32(addr - uart_mod.AuxMiniUart.BASE_ADDR);
                    if ((self.bt_uart == .mini or self.onUart(1)) and addr == uart_mod.AuxMiniUart.BASE_ADDR + 0x40) {
                        self.pumpBt();
                        self.updateIrqsBank1();
                    }
                    break :blk v;
                } else 0,
                .sdhci => if (addr -% sdhost_mod.ArasanSdhci.BASE_ADDR < sdhost_mod.ArasanSdhci.SIZE) self.sdhci.read32WithSd(addr - sdhost_mod.ArasanSdhci.BASE_ADDR, &self.sdhost) else 0,
                .emmc2 => blk: {
                    if (self.soc != .bcm2711) {
                        self.reportUnmappedMmio(addr);
                        break :blk 0;
                    }
                    break :blk if (addr -% EMMC2_BASE < sdhost_mod.ArasanSdhci.SIZE) self.emmc2.read32WithSd(addr - EMMC2_BASE, &self.sdhost) else 0;
                },
                .hvs => if (addr -% hvs_mod.Hvs.BASE_ADDR < self.hvs.windowSize())
                    self.hvs.read32(addr - hvs_mod.Hvs.BASE_ADDR)
                else blk: {
                    self.reportUnmappedMmio(addr);
                    break :blk 0;
                },
                .bsc1 => if (addr -% i2c_mod.BscController.BSC1_BASE < i2c_mod.BscController.SIZE) self.bsc1.read32(addr - i2c_mod.BscController.BSC1_BASE) else 0,
                .bsc2 => if (addr -% i2c_mod.BscController.BSC2_BASE < i2c_mod.BscController.SIZE) self.bsc2.read32(addr - i2c_mod.BscController.BSC2_BASE) else 0,
                .pv2 => if (addr -% pv_mod.PixelValve.PV2_BASE < pv_mod.PixelValve.SIZE) self.pv2.read32(addr - pv_mod.PixelValve.PV2_BASE) else 0,
                .hdmi_hd => if (addr -% hdmi_mod.Hdmi.HD_BASE < hdmi_mod.Hdmi.HD_SIZE) self.hdmi.readHd32(addr - hdmi_mod.Hdmi.HD_BASE) else 0,
                .hdmi_core => if (addr -% hdmi_mod.Hdmi.HDMI_BASE < hdmi_mod.Hdmi.HDMI_SIZE) self.hdmi.readHdmi32(addr - hdmi_mod.Hdmi.HDMI_BASE) else 0,
                .usb => blk: {
                    const v = self.usb.read32(addr - dwc2_mod.Dwc2Controller.BASE_ADDR);
                    self.updateIrqsBank1();
                    break :blk v;
                },
                .v3d => self.readV3d(addr),
            };
        }
        if (self.soc.hasGic() and isGicAddr(addr)) {
            self.updateIrqs();
            const dist = addr -% gic_mod.Gic400.DIST_BASE < gic_mod.Gic400.DIST_SIZE;
            const base = if (dist) gic_mod.Gic400.DIST_BASE else gic_mod.Gic400.CPU_BASE;
            return self.gic.read32(self.mmio_core, dist, addr - base);
        }
        if (self.soc.hasGenet() and isGenetAddr(addr)) {
            return self.genet.read32(addr - genet_mod.Genet.BASE_ADDR);
        }
        if (self.soc.hasAvsMonitor() and isAvsAddr(addr)) {
            const off = addr - pm_mod.AvsMonitor.BASE_ADDR;
            return if (off == pm_mod.AvsMonitor.RO_TEMP_STATUS) self.thermal.avsRoTempStatus() else 0;
        }
        if (self.soc.hasPcie()) {
            if (isPcieAddr(addr)) return self.pcie.read32(addr - pcie_mod.Pcie.BASE_ADDR);
            if (self.xhci_window) |w| {
                if (addr -% w.base < w.end - w.base) return self.xhci.read32(addr - w.base, self.timer.counter);
            }
        }
        if (addr -% local_intc_mod.LocalIntc.BASE_ADDR < local_intc_mod.LocalIntc.SIZE) {
            self.updateIrqs();
            return self.local_intc.read32(
                addr - local_intc_mod.LocalIntc.BASE_ADDR,
                self.timer.counter,
                self.intc.hasPendingIrq(),
                self.intc.hasPendingFiq(),
            );
        }
        return 0;
    }

    pub fn writeMmio32(self: *Bcm2835, addr: u32, val: u32) void {
        const periph_off = addr -% PERIPH_BASE;
        if (periph_off < (PERIPH_END - PERIPH_BASE)) {
            switch (MMIO_PAGE_TABLE[periph_off >> 12]) {
                .none => self.reportUnmappedMmio(addr),
                .timer => if (addr -% TIMER_BASE < TIMER_SIZE) {
                    self.timer.write32(addr - TIMER_BASE, val, &self.intc);
                    self.updateIrqsBank1();
                },
                .txp => if (addr -% hdmi_mod.Txp.BASE_ADDR < hdmi_mod.Txp.SIZE) {
                    self.txp.write32(addr - hdmi_mod.Txp.BASE_ADDR, val);
                },
                .dma => {
                    self.dma.write32(addr - dma_mod.DmaController.BASE_ADDR, val, self.vc_ram, self.dmaMmio());
                    if (!self.dma.stepping) {
                        self.updateIrqsBank1();
                        self.updateIrqsBank2();
                    }
                },
                .asb => if (addr -% pm_mod.AsbBridge.BASE_ADDR < pm_mod.AsbBridge.SIZE) {
                    self.asb.write32(addr - pm_mod.AsbBridge.BASE_ADDR, val);
                },
                .rpivid_asb => self.writeRpividAsb(addr, val),
                .pi4_hdmi => self.writePi4Hdmi(addr, val),
                .pv2_2711 => self.writePi4PixelValve(&self.pv2, pv_mod.PixelValve.PV2_2711_BASE, addr, val),
                .pv3 => self.writePi4PixelValve(&self.pv3, pv_mod.PixelValve.PV3_2711_BASE, addr, val),
                .pv4 => self.writePi4PixelValve(&self.pv4, pv_mod.PixelValve.PV4_2711_BASE, addr, val),
                .page_00b => {
                    if (addr -% INTC_BASE < INTC_SIZE) {
                        self.intc.write32(addr - INTC_BASE, val);
                    } else if (addr -% timer_mod.ArmTimer.BASE_ADDR < timer_mod.ArmTimer.SIZE) {
                        self.arm_timer.write32(addr - timer_mod.ArmTimer.BASE_ADDR, val, &self.intc);
                        self.updateIrqsBank0();
                    } else if (addr -% audio_mod.Vchiq.BASE_ADDR < audio_mod.Vchiq.SIZE) {
                        self.vchiq.write32(
                            addr - audio_mod.Vchiq.BASE_ADDR,
                            val,
                            self.vc_ram,
                            &self.audio_fifo,
                            self.audio_connected,
                            self.hdmi.connected,
                        );
                        self.updateIrqsBank0();
                    } else if (addr -% mailbox_mod.Mailbox.BASE_ADDR < mailbox_mod.Mailbox.SIZE) {
                        self.mailbox.write32WithContext(addr - mailbox_mod.Mailbox.BASE_ADDR, val, self.vc_ram, .{
                            .vchiq = &self.vchiq,
                            .hdmi_connected = self.hdmi.connected,
                            .hdmi_edid = &self.bsc2.edid,
                        });
                        self.updateIrqsBank0();
                    }
                },
                .pm => if (addr -% pm_mod.PowerManager.BASE_ADDR < pm_mod.PowerManager.SIZE) {
                    self.pm.write32(addr - pm_mod.PowerManager.BASE_ADDR, val);
                },
                .cprman => self.cprman.write32(addr - cprman_mod.Cprman.BASE_ADDR, val),
                .rng => if (addr -% pm_mod.Rng.BASE_ADDR < pm_mod.Rng.SIZE) {
                    self.rng.write32(addr - pm_mod.Rng.BASE_ADDR, val);
                },
                .mphi => {
                    self.mphi.write32(addr - mphi_mod.Mphi.BASE_ADDR, val);
                    self.updateIrqsBank2();
                },
                .gpio => if (addr -% gpio_mod.Gpio.BASE_ADDR < gpio_mod.Gpio.SIZE) {
                    self.gpio.write32(addr - gpio_mod.Gpio.BASE_ADDR, val);
                    self.spiSelects();
                    self.syncSdRoutingFromGpio();
                    self.syncBtRoutingFromGpio();
                    self.updateIrqsBank2();
                },
                .uart0 => {
                    self.uart0.write32(addr - uart_mod.Pl011Uart.BASE_ADDR, val);
                    self.pumpBt();
                    self.updateIrqsBank2();
                },
                .sdhost => if (addr -% sdhost_mod.SdHost.BASE_ADDR < sdhost_mod.SdHost.SIZE) {
                    const offset = addr - sdhost_mod.SdHost.BASE_ADDR;
                    self.sdhost.write32(offset, val);
                    if (!self.dma.stepping) {
                        if (offset == 0x00 and self.sdhost.dreqReady()) {
                            self.dma.stepAllActive(self.vc_ram, self.dmaMmio());
                            self.updateIrqsBank1();
                        }
                        self.updateIrqsBank2();
                    }
                },
                .i2s => if (addr -% audio_mod.I2sPcm.BASE_ADDR < audio_mod.I2sPcm.SIZE) {
                    self.i2s.write32(addr - audio_mod.I2sPcm.BASE_ADDR, val, &self.audio_fifo, self.audio_connected);
                    if (!self.dma.stepping) {
                        if (self.i2s.rxDreqReady()) {
                            self.dma.stepAllActive(self.vc_ram, self.dmaMmio());
                            self.updateIrqsBank1();
                        }
                        self.updateIrqsBank2();
                    }
                },
                .spi0 => if (addr -% spi_mod.Spi0.BASE_ADDR < spi_mod.Spi0.SIZE) {
                    self.spi0.write32(addr - spi_mod.Spi0.BASE_ADDR, val);
                    if (addr - spi_mod.Spi0.BASE_ADDR == spi_mod.Spi0.REG_CS) self.spiSelects();
                    if (!self.dma.stepping) {
                        if (self.spi0.txDreqReady() or self.spi0.rxDreqReady()) {
                            self.dma.stepAllActive(self.vc_ram, self.dmaMmio());
                            self.updateIrqsBank1();
                        }
                        self.updateIrqsBank2();
                    }
                },
                .smi => if (addr -% smi_mod.Smi.BASE_ADDR < smi_mod.Smi.SIZE) {
                    self.smi.write32(addr - smi_mod.Smi.BASE_ADDR, val);
                    self.updateIrqsBank2();
                },
                .bsc0 => if (addr -% i2c_mod.BscController.BSC0_BASE < i2c_mod.BscController.SIZE) {
                    self.syncDisplayBus();
                    self.bsc0.on_header = self.gpio.getPinFunction(0) == .alt0 and self.gpio.getPinFunction(1) == .alt0;
                    self.bsc0.write32(addr - i2c_mod.BscController.BSC0_BASE, val);
                    self.updateIrqsBank2();
                },
                .pv0 => if (addr -% pv_mod.PixelValve.PV0_BASE < pv_mod.PixelValve.SIZE) {
                    self.pv0.write32(addr - pv_mod.PixelValve.PV0_BASE, val);
                    self.updateIrqsBank2();
                },
                .pv1 => if (addr -% pv_mod.PixelValve.PV1_BASE < pv_mod.PixelValve.SIZE) {
                    self.pv1.write32(addr - pv_mod.PixelValve.PV1_BASE, val);
                    self.updateIrqsBank2();
                },
                // DSI1 drops writes from the ARM (see `Dsi1`)
                .dsi1 => if (addr -% dsi_mod.Dsi1.BASE_ADDR < dsi_mod.Dsi1.SIZE) self.dsi1.armWrite32(addr - dsi_mod.Dsi1.BASE_ADDR, val),
                .pwm => if (addr -% pwm_mod.Pwm.BASE_ADDR < pwm_mod.Pwm.SIZE) {
                    self.pwm.write32(addr - pwm_mod.Pwm.BASE_ADDR, val, &self.audio_fifo, self.audio_connected);
                },
                .thermal => if (addr -% pm_mod.Thermal.BASE_ADDR < pm_mod.Thermal.SIZE) {
                    self.thermal.write32(addr - pm_mod.Thermal.BASE_ADDR, val);
                },
                .aux_uart => if (addr -% uart_mod.AuxMiniUart.BASE_ADDR < uart_mod.AuxMiniUart.SIZE) {
                    self.aux_uart.write32(addr - uart_mod.AuxMiniUart.BASE_ADDR, val);
                    self.spiSelects();
                    self.pumpBt();
                    self.updateIrqsBank1();
                },
                .emmc2 => if (self.soc != .bcm2711) {
                    self.reportUnmappedMmio(addr);
                } else if (addr -% EMMC2_BASE < sdhost_mod.ArasanSdhci.SIZE) {
                    // A write can start a transfer the controller moves itself, so it is given
                    // the memory it would reach to do that before the write goes in.
                    self.emmc2.ram = self.vc_ram;
                    self.emmc2.write32WithSd(addr - EMMC2_BASE, val, &self.sdhost);
                    self.updateIrqsBank2();
                },
                .sdhci => if (addr -% sdhost_mod.ArasanSdhci.BASE_ADDR < sdhost_mod.ArasanSdhci.SIZE) {
                    const offset = addr - sdhost_mod.ArasanSdhci.BASE_ADDR;
                    self.sdhci.ram = self.vc_ram;
                    self.sdhci.write32WithSd(offset, val, &self.sdhost);
                    if (!self.dma.stepping) {
                        if (offset == 0x0c and self.sdhci.dreqReady()) {
                            self.dma.stepAllActive(self.vc_ram, self.dmaMmio());
                            self.updateIrqsBank1();
                        }
                        self.updateIrqsBank2();
                    }
                },
                .hvs => if (addr -% hvs_mod.Hvs.BASE_ADDR < self.hvs.windowSize()) {
                    self.hvs.write32(addr - hvs_mod.Hvs.BASE_ADDR, val);
                    self.updateIrqsBank2();
                } else self.reportUnmappedMmio(addr),
                .bsc1 => if (addr -% i2c_mod.BscController.BSC1_BASE < i2c_mod.BscController.SIZE) {
                    self.bsc1.on_header = self.gpio.getPinFunction(2) == .alt0 and self.gpio.getPinFunction(3) == .alt0;
                    self.bsc1.write32(addr - i2c_mod.BscController.BSC1_BASE, val);
                    self.updateIrqsBank2();
                },
                .bsc2 => if (addr -% i2c_mod.BscController.BSC2_BASE < i2c_mod.BscController.SIZE) {
                    self.bsc2.write32(addr - i2c_mod.BscController.BSC2_BASE, val);
                    self.updateIrqsBank2();
                },
                .pv2 => if (addr -% pv_mod.PixelValve.PV2_BASE < pv_mod.PixelValve.SIZE) {
                    self.pv2.write32(addr - pv_mod.PixelValve.PV2_BASE, val);
                    self.updateIrqsBank2();
                },
                .hdmi_hd => if (addr -% hdmi_mod.Hdmi.HD_BASE < hdmi_mod.Hdmi.HD_SIZE) {
                    self.hdmi.writeHd32(addr - hdmi_mod.Hdmi.HD_BASE, val, &self.audio_fifo);
                },
                .hdmi_core => if (addr -% hdmi_mod.Hdmi.HDMI_BASE < hdmi_mod.Hdmi.HDMI_SIZE) {
                    self.hdmi.writeHdmi32(addr - hdmi_mod.Hdmi.HDMI_BASE, val);
                },
                .usb => {
                    self.usb.write32(addr - dwc2_mod.Dwc2Controller.BASE_ADDR, val, self.vc_ram);
                    self.updateIrqsBank1();
                },
                .v3d => {
                    self.writeV3d(addr, val);
                    self.updateIrqsBank1();
                },
            }
            return;
        }
        if (self.soc.hasGic() and isGicAddr(addr)) {
            const dist = addr -% gic_mod.Gic400.DIST_BASE < gic_mod.Gic400.DIST_SIZE;
            const base = if (dist) gic_mod.Gic400.DIST_BASE else gic_mod.Gic400.CPU_BASE;
            self.gic.write32(self.mmio_core, dist, addr - base, val);
            return;
        }
        // Nothing the AVS monitor is told changes what it reports: what FauxPi models of it is
        // the temperature, and that is the board's, not something a guest sets.
        if (self.soc.hasAvsMonitor() and isAvsAddr(addr)) return;
        if (self.soc.hasGenet() and isGenetAddr(addr)) {
            self.genet.write32(addr - genet_mod.Genet.BASE_ADDR, val, self.vc_ram);
            // The write may have sent a frame, or cleared what the chip was reporting
            self.updateGenetIrq();
            return;
        }
        if (self.soc.hasPcie()) {
            if (isPcieAddr(addr)) {
                self.pcie.write32(addr - pcie_mod.Pcie.BASE_ADDR, val);
                // A write may have moved a window, the BAR, or the link, any of which changes
                // where the controller answers.
                self.xhci_window = self.pcie.barCpuRange();
                self.updatePcieIrq();
                return;
            }
            if (self.xhci_window) |w| {
                if (addr -% w.base < w.end - w.base) {
                    self.xhci.write32(addr - w.base, val, self.vc_ram, &self.usb.hid, self.timer.counter);
                    self.updatePcieIrq();
                    return;
                }
            }
        }
        if (addr -% local_intc_mod.LocalIntc.BASE_ADDR < local_intc_mod.LocalIntc.SIZE) {
            self.local_intc.write32(addr - local_intc_mod.LocalIntc.BASE_ADDR, val);
        }
    }

    /// Hands GENET whatever the virtual network has for it, and tells the GIC whether it is
    /// asking for its line. The chip is not on the `armctrl` banks the other peripherals report
    /// through -- a Pi 4's device tree wires it straight to the GIC -- so its line is its own.
    /// The virtual network the guest's Ethernet is on, whichever Ethernet the board has: a Pi 4's
    /// is in the GENET and every earlier board's behind the USB hub. One accessor, so that a test
    /// which drives a guest over the wire does not have to know which board it booted.
    pub fn guestNetwork(self: *Bcm2835) *net_mod.VirtualNetwork {
        return if (self.soc.hasGenet()) &self.genet.net else &self.usb.hid.net;
    }

    pub fn pollGenet(self: *Bcm2835) void {
        if (!self.soc.hasGenet()) return;
        self.genet.poll(self.vc_ram);
        self.updateGenetIrq();
    }

    fn updateGenetIrq(self: *Bcm2835) void {
        if (!self.soc.hasGenet()) return;
        self.gic.setSpi(genet_mod.Genet.IRQ_ID_0, self.genet.irqPending());
        self.gic.setSpi(genet_mod.Genet.IRQ_ID_1, self.genet.irqPending1());
    }

    /// Tells the GIC whether the endpoint is asking for its legacy interrupt. Like GENET's, the
    /// line is the device tree's own rather than one of the `armctrl` banks. What the controller
    /// behind the BAR wants is what the endpoint reports, so the two are brought into step here.
    fn updatePcieIrq(self: *Bcm2835) void {
        if (!self.soc.hasPcie()) return;
        self.pcie.vl805.irq_asserted = self.xhci.irq;
        self.gic.setSpi(pcie_mod.Pcie.IRQ_ID_INTA, self.pcie.intaPending());
    }

    /// Hands the USB controller whatever the keyboard and the mouse have produced, and brings its
    /// root ports into step with what the window says is plugged in.
    pub fn pollXhci(self: *Bcm2835) void {
        if (!self.soc.hasPcie()) return;
        self.xhci.poll(self.vc_ram, &self.usb.hid);
        self.updatePcieIrq();
    }
};

test "Bcm2835 DMA block write to SDHOST (CMD24) completes without recursion" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var disk: [1024]u8 = @splat(0);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.sdhost.attachMutableSlice(&disk);

    // Prepare 512-byte source buffer in RAM at 0x1000
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0xCAFEBABE, .little);
    std.mem.writeInt(u32, ram[0x11fc..0x1200], 0xDEADBEEF, .little);

    // Prepare DMA Control Block at 0x200: PERMAP=13 (SDHOST), D_DREQ (bit 6), S_INC, INT_EN
    const cb: u32 = 0x200;
    const ti: u32 = dma_mod.DmaController.TI_S_INC | dma_mod.DmaController.TI_INT_EN | (1 << 6) | (13 << 16);
    std.mem.writeInt(u32, ram[cb + 0 ..][0..4], ti, .little);
    std.mem.writeInt(u32, ram[cb + 4 ..][0..4], 0xc0001000, .little); // source_ad in RAM
    std.mem.writeInt(u32, ram[cb + 8 ..][0..4], 0x7e202040, .little); // dest_ad = SDDATA
    std.mem.writeInt(u32, ram[cb + 12 ..][0..4], 512, .little); // txfr_len = 512 bytes
    std.mem.writeInt(u32, ram[cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[cb + 20 ..][0..4], 0, .little);

    // Arm DMA channel 0 before issuing SDCMD (matches Linux bcm2835-sdhost driver order)
    soc.write32(0x20007004, 0xc0000200); // CONBLK_AD
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE); // CS = ACTIVE (waits for SDHOST DREQ)

    // Issue CMD24 (WRITE_BLOCK) to sector 1 (offset 512)
    soc.write32(0x2020203c, 512); // SDHBCT
    soc.write32(0x20202050, 1); // SDHBLC
    soc.write32(0x20202004, 1); // SDARG = sector 1
    soc.write32(0x20202000, sdhost_mod.SdHost.SDCMD_NEW_FLAG | sdhost_mod.SdHost.SDCMD_WRITE_CMD | 24);

    try std.testing.expectEqual(@as(u32, 0xCAFEBABE), std.mem.readInt(u32, disk[512..516], .little));
    try std.testing.expectEqual(@as(u32, 0xDEADBEEF), std.mem.readInt(u32, disk[1020..1024], .little));
    try std.testing.expect(soc.dma.channelIrqPending(0));
}

test "Bcm2835 memory map follows the board's RAM" {
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);

    // 512 MiB BCM2835: the ARM sees it all, below the peripherals at 0x20000000
    soc.setBoardRam(512 * 1024 * 1024, 64 * 1024 * 1024);
    try std.testing.expectEqual(@as(usize, 0x2000_0000), soc.ram.len);
    try std.testing.expectEqual(@as(u32, 0x1c00_0000), soc.mailbox.vc_mem_base);
    try std.testing.expectEqual(@as(u32, 0x5c10_0000), soc.mailbox.fb_bus_addr);

    // Bus addresses wrap at the 512 MiB that is fitted
    std.mem.writeInt(u32, ram[0x10..][0..4], 0x8765_4321, .little);
    try std.testing.expectEqual(@as(u32, 0x8765_4321), soc.read32(0xe000_0010));

    // 1 GiB BCM2837: the peripherals at 0x3f000000 hide the top 16 MiB from the ARM
    soc.setSoc(.bcm2837);
    soc.setBoardRam(1024 * 1024 * 1024, 64 * 1024 * 1024);
    try std.testing.expectEqual(@as(usize, 0x3f00_0000), soc.ram.len);
    try std.testing.expectEqual(@as(u32, 0x3c00_0000), soc.mailbox.vc_mem_base);
    try std.testing.expectEqual(@as(u32, 0x0400_0000), soc.mailbox.vc_mem_size);
    try std.testing.expectEqual(@as(u32, 0x7c10_0000), soc.mailbox.fb_bus_addr);

    // 1 GiB BCM2711: its peripherals are at 0xfe000000, so none of the board is hidden
    soc.setSoc(.bcm2711);
    soc.setBoardRam(1024 * 1024 * 1024, 64 * 1024 * 1024);
    try std.testing.expectEqual(@as(usize, 0x4000_0000), soc.ram.len);
    try std.testing.expectEqual(soc.vc_ram.len, soc.ram.len);
    // The top of it reads back as the memory it is, rather than as a register
    std.mem.writeInt(u32, ram[0x3f20_0004..][0..4], 0xfeed_face, .little);
    try std.testing.expectEqual(@as(u32, 0xfeed_face), soc.read32(0x3f20_0004));

    // A bus master reaches RAM above 512 MiB through the 0xc0000000 alias
    std.mem.writeInt(u32, ram[0x3000_0010..][0..4], 0x1234_5678, .little);
    try std.testing.expectEqual(@as(u32, 0x1234_5678), soc.read32(0xf000_0010));
}

test "Bcm2835 cyclic vc4-hdmi audio DMA (PERMAP 17 -> HD_MAI_DATA) unpacks IEC958 stereo frames" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);

    // Configure HD_MAI_FMT (0x2080801c) for 48000 Hz (sr_enum = 9 in bits [15:8])
    soc.write32(0x2080801c, 9 << 8);
    soc.write32(0x20808014, hdmi_mod.Hdmi.HD_MAI_CTL_ENABLE | (2 << 4));

    // Write 2 stereo IEC958 frames (16 bytes = 4 subframes) at RAM 0x2000:
    // Frame 0: Left = 0x2345 (preamble 0x8), Right = -0x2345 (0xdcbb, preamble 0x4)
    // Frame 1: Left = 0x1111 (preamble 0x2), Right = -0x1111 (0xeeef, preamble 0x4)
    std.mem.writeInt(u32, ram[0x2000..0x2004], (@as(u32, 0x2345) << 12) | 0x8, .little);
    std.mem.writeInt(u32, ram[0x2004..0x2008], (@as(u32, @as(u16, @bitCast(@as(i16, -0x2345)))) << 12) | 0x4, .little);
    std.mem.writeInt(u32, ram[0x2008..0x200c], (@as(u32, 0x1111) << 12) | 0x2, .little);
    std.mem.writeInt(u32, ram[0x200c..0x2010], (@as(u32, @as(u16, @bitCast(@as(i16, -0x1111)))) << 12) | 0x4, .little);

    // Cyclic DMA CB at 0x400 pointing back to 0xc0000400, PERMAP=17 (HDMI MAI), D_DREQ, S_INC, INT_EN
    const cb: u32 = 0x400;
    const ti: u32 = dma_mod.DmaController.TI_S_INC | dma_mod.DmaController.TI_INT_EN | (1 << 6) | (17 << 16);
    std.mem.writeInt(u32, ram[cb + 0 ..][0..4], ti, .little);
    std.mem.writeInt(u32, ram[cb + 4 ..][0..4], 0xc0002000, .little);
    std.mem.writeInt(u32, ram[cb + 8 ..][0..4], 0x7e808020, .little); // HD_MAI_DATA
    std.mem.writeInt(u32, ram[cb + 12 ..][0..4], 16, .little); // 16 bytes = 2 stereo frames
    std.mem.writeInt(u32, ram[cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[cb + 20 ..][0..4], 0xc0000400, .little); // cyclic loop

    soc.write32(0x20007004, 0xc0000400); // Ch0 CONBLK_AD
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE); // Ch0 CS = ACTIVE

    // Immediately after arming, SOURCE_AD should point to start of CB0 (0xc0002000) without draining CBs synchronously
    try std.testing.expectEqual(@as(u32, 0xc0002000), soc.read32(0x2000700c));
    try std.testing.expectEqual(@as(u32, 0), soc.audio_fifo.availableFrames());

    // Advance 42 us (~2 frames at 48 kHz = 41.67 us) -> completes the 16-byte period CB and wraps back to 0xc0002000
    soc.advanceAudio(42);
    try std.testing.expect(soc.dma.channelIrqPending(0));
    try std.testing.expectEqual(@as(u32, 2), soc.audio_fifo.availableFrames());

    var samples: [4]i16 = undefined;
    try std.testing.expectEqual(@as(usize, 2), soc.audio_fifo.popFrames(&samples));
    try std.testing.expectEqual(@as(i16, 0x2345), samples[0]);
    try std.testing.expectEqual(@as(i16, -0x2345), samples[1]);
    try std.testing.expectEqual(@as(i16, 0x1111), samples[2]);
    try std.testing.expectEqual(@as(i16, -0x1111), samples[3]);
}

test "Bcm2835 GPIO 48..53 ALT3 routes SD card to Arasan SDHCI with DMA PERMAP 11 block read/write" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var disk: [1024]u8 = @splat(0);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.sdhost.attachMutableSlice(&disk);
    soc.sdhci.wireless_enabled = true;

    // Mux GPIO 48..53 to ALT3 (0b111 = 7) via GPFSEL4 (pins 48..49) and GPFSEL5 (pins 50..53)
    soc.write32(0x20200010, (7 << 24) | (7 << 27)); // GPFSEL4: GPIO 48, 49 = ALT3
    soc.write32(0x20200014, (7 << 0) | (7 << 3) | (7 << 6) | (7 << 9)); // GPFSEL5: GPIO 50..53 = ALT3
    try std.testing.expect(soc.sdhci.routed_to_sd_card);
    try std.testing.expect(!soc.sdhost.pins_routed);

    // When GPIO 48..53 are on ALT3, SDHOST commands time out
    soc.write32(0x20202004, 0x1aa);
    soc.write32(0x20202000, sdhost_mod.SdHost.SDCMD_NEW_FLAG | 8);
    try std.testing.expect((soc.read32(0x20202020) & sdhost_mod.SdHost.SDHSTS_CMD_TIME_OUT) != 0);

    // Prepare 512-byte source buffer in RAM at 0x1000 and DMA CB at 0x200 with PERMAP=11 (Arasan EMMC)
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0x11223344, .little);
    std.mem.writeInt(u32, ram[0x11fc..0x1200], 0x55667788, .little);

    const cb: u32 = 0x200;
    const ti: u32 = dma_mod.DmaController.TI_S_INC | dma_mod.DmaController.TI_INT_EN | (1 << 6) | (11 << 16);
    std.mem.writeInt(u32, ram[cb + 0 ..][0..4], ti, .little);
    std.mem.writeInt(u32, ram[cb + 4 ..][0..4], 0xc0001000, .little); // source_ad in RAM
    std.mem.writeInt(u32, ram[cb + 8 ..][0..4], 0x7e300020, .little); // dest_ad = Arasan SDHCI_BUFFER
    std.mem.writeInt(u32, ram[cb + 12 ..][0..4], 512, .little);
    std.mem.writeInt(u32, ram[cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[cb + 20 ..][0..4], 0, .little);

    // Issue CMD24 (WRITE_BLOCK) to sector 1 on Arasan SDHCI (0x20300000), then start DMA channel 0 (matches bcm2835-mmc order)
    soc.write32(0x20300034, 0xffffffff); // INT_ENABLE
    soc.write32(0x20300038, 0xffffffff); // SIGNAL_ENABLE
    soc.write32(0x20300004, (1 << 16) | 512); // BLOCK_SIZE=512, BLOCK_COUNT=1
    soc.write32(0x20300008, 1); // ARGUMENT = sector 1
    soc.write32(0x2030000c, (24 << 24) | (0x3a << 16) | 0x0001); // CMD24 + DATA + DMA

    soc.write32(0x20007004, 0xc0000200); // Ch0 CONBLK_AD
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE); // Ch0 CS = ACTIVE

    try std.testing.expectEqual(@as(u32, 0x11223344), std.mem.readInt(u32, disk[512..516], .little));
    try std.testing.expectEqual(@as(u32, 0x55667788), std.mem.readInt(u32, disk[1020..1024], .little));
    try std.testing.expect(soc.dma.channelIrqPending(0));
    try std.testing.expect((soc.read32(0x20300030) & sdhost_mod.ArasanSdhci.SDHCI_INT_DATA_END) != 0);
}

test "Bcm2835 SPI0 DMA bidirectional and TX-only clear_rx_desc transfers (PERMAP 6 TX / PERMAP 7 RX)" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.spi0.loopback = true;

    // 1. Bidirectional 16-byte DMA transfer (matches Linux spi-bcm2835 order: DLEN -> CS(TA|DMAEN) -> TX DMA -> RX DMA)
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0x11223344, .little);
    std.mem.writeInt(u32, ram[0x1004..0x1008], 0x55667788, .little);
    std.mem.writeInt(u32, ram[0x1008..0x100c], 0x99AABBCC, .little);
    std.mem.writeInt(u32, ram[0x100c..0x1010], 0xDDEEFF00, .little);

    // TX CB at 0x200 (Channel 0, PERMAP 6 = SPI TX, D_DREQ, S_INC)
    const tx_cb: u32 = 0x200;
    const tx_ti: u32 = dma_mod.DmaController.TI_S_INC | (1 << 6) | (6 << 16);
    std.mem.writeInt(u32, ram[tx_cb + 0 ..][0..4], tx_ti, .little);
    std.mem.writeInt(u32, ram[tx_cb + 4 ..][0..4], 0xc0001000, .little);
    std.mem.writeInt(u32, ram[tx_cb + 8 ..][0..4], 0x7e204004, .little); // SPI_FIFO
    std.mem.writeInt(u32, ram[tx_cb + 12 ..][0..4], 16, .little);
    std.mem.writeInt(u32, ram[tx_cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[tx_cb + 20 ..][0..4], 0, .little);

    // RX CB at 0x240 (Channel 1, PERMAP 7 = SPI RX, S_DREQ, D_INC, INT_EN)
    const rx_cb: u32 = 0x240;
    const rx_ti: u32 = dma_mod.DmaController.TI_D_INC | dma_mod.DmaController.TI_INT_EN | (1 << 10) | (7 << 16);
    std.mem.writeInt(u32, ram[rx_cb + 0 ..][0..4], rx_ti, .little);
    std.mem.writeInt(u32, ram[rx_cb + 4 ..][0..4], 0x7e204004, .little); // SPI_FIFO
    std.mem.writeInt(u32, ram[rx_cb + 8 ..][0..4], 0xc0002000, .little);
    std.mem.writeInt(u32, ram[rx_cb + 12 ..][0..4], 16, .little);
    std.mem.writeInt(u32, ram[rx_cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[rx_cb + 20 ..][0..4], 0, .little);

    soc.write32(0x2020400c, 16); // SPI_DLEN = 16
    soc.write32(0x20204000, spi_mod.Spi0.CS_TA | spi_mod.Spi0.CS_DMAEN); // SPI_CS = TA | DMAEN
    soc.write32(0x20007004, 0xc0000200); // Ch0 CONBLK_AD (TX)
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE);
    soc.write32(0x20007104, 0xc0000240); // Ch1 CONBLK_AD (RX)
    soc.write32(0x20007100, dma_mod.DmaController.CS_ACTIVE);

    try std.testing.expect(soc.dma.channelIrqPending(1));
    try std.testing.expectEqual(@as(u32, 0x11223344), std.mem.readInt(u32, ram[0x2000..0x2004], .little));
    try std.testing.expectEqual(@as(u32, 0x55667788), std.mem.readInt(u32, ram[0x2004..0x2008], .little));
    try std.testing.expectEqual(@as(u32, 0x99AABBCC), std.mem.readInt(u32, ram[0x2008..0x200c], .little));
    try std.testing.expectEqual(@as(u32, 0xDDEEFF00), std.mem.readInt(u32, ram[0x200c..0x2010], .little));
    try std.testing.expect((soc.read32(0x20204000) & spi_mod.Spi0.CS_DONE) != 0);

    // 2. TX-only DMA transfer with cyclic clear_rx_desc writing CLEAR_RX to SPI_CS (matches bcm2835_spi_setup_dma)
    const clear_rx_cs: u32 = spi_mod.Spi0.CS_TA | spi_mod.Spi0.CS_DMAEN | spi_mod.Spi0.CS_CLEAR_RX;
    std.mem.writeInt(u32, ram[0x3000..0x3004], clear_rx_cs, .little);
    const clr_cb: u32 = 0x280;
    const clr_ti: u32 = (1 << 6) | (7 << 16); // PERMAP 7 (SPI RX), D_DREQ
    std.mem.writeInt(u32, ram[clr_cb + 0 ..][0..4], clr_ti, .little);
    std.mem.writeInt(u32, ram[clr_cb + 4 ..][0..4], 0xc0003000, .little);
    std.mem.writeInt(u32, ram[clr_cb + 8 ..][0..4], 0x7e204000, .little); // SPI_CS
    std.mem.writeInt(u32, ram[clr_cb + 12 ..][0..4], 4, .little);
    std.mem.writeInt(u32, ram[clr_cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[clr_cb + 20 ..][0..4], 0xc0000280, .little); // cyclic

    soc.write32(0x2020400c, 16); // SPI_DLEN = 16
    soc.write32(0x20204000, spi_mod.Spi0.CS_TA | spi_mod.Spi0.CS_DMAEN);
    soc.write32(0x20007004, 0xc0000200);
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE);
    soc.write32(0x20007104, 0xc0000280);
    soc.write32(0x20007100, dma_mod.DmaController.CS_ACTIVE);

    try std.testing.expectEqual(@as(usize, 0), soc.spi0.rx_count);
    try std.testing.expect((soc.read32(0x20204000) & spi_mod.Spi0.CS_DONE) != 0);
}

test "Bcm2835 AUX SPI1/SPI2 and I2S PCM (PERMAP 2) audio streaming" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.aux_uart.spi1.loopback = true;

    // 1. Enable AUX SPI1 (bit 1 of AUX_ENABLES at 0x20215004) and verify AUX_IRQ (IRQ 29)
    soc.write32(0x20215004, uart_mod.AuxMiniUart.AUX_ENABLE_MU | uart_mod.AuxMiniUart.AUX_ENABLE_SPI1);
    soc.write32(0x20215080, spi_mod.AuxSpi.CNTL0_ENABLE | spi_mod.AuxSpi.CNTL0_VAR_WIDTH | spi_mod.AuxSpi.CNTL0_MSBF_OUT);
    soc.write32(0x20215084, spi_mod.AuxSpi.CNTL1_IDLE);
    try std.testing.expectEqual(@as(u32, uart_mod.AuxMiniUart.AUX_ENABLE_SPI1), soc.read32(0x20215000));
    try std.testing.expect((soc.intc.raw_level[1] & (1 << 29)) != 0);

    soc.write32(0x202150a0, (16 << 24) | (0xBE << 16) | (0xEF << 8));
    try std.testing.expectEqual(@as(u32, 0x0000BEEF), soc.read32(0x202150a0));

    // 2. Verify I2S CS_A_SYNC round-trip (used by bcm2835_i2s_clear_fifos)
    const sync0 = soc.read32(0x20203000) & audio_mod.I2sPcm.CS_SYNC;
    try std.testing.expectEqual(@as(u32, 0), sync0);
    soc.write32(0x20203000, audio_mod.I2sPcm.CS_EN | audio_mod.I2sPcm.CS_STBY | audio_mod.I2sPcm.CS_SYNC);
    try std.testing.expect((soc.read32(0x20203000) & audio_mod.I2sPcm.CS_SYNC) != 0);

    // 3. Configure I2S for Frame-Packed S16_LE stereo (MODE_FTXP) and stream 2 frames via cyclic DMA PERMAP 2
    soc.write32(0x20203008, audio_mod.I2sPcm.MODE_FTXP | (31 << 10) | 16);
    soc.write32(0x20203000, audio_mod.I2sPcm.CS_EN | audio_mod.I2sPcm.CS_STBY | audio_mod.I2sPcm.CS_DMAEN | audio_mod.I2sPcm.CS_TXON);

    // 2 packed stereo S16_LE frames (8 bytes) at RAM 0x4000:
    // Frame 0: L = 0x1357, R = -0x1357
    // Frame 1: L = 0x2468, R = -0x2468
    std.mem.writeInt(i16, ram[0x4000..0x4002], 0x1357, .little);
    std.mem.writeInt(i16, ram[0x4002..0x4004], -0x1357, .little);
    std.mem.writeInt(i16, ram[0x4004..0x4006], 0x2468, .little);
    std.mem.writeInt(i16, ram[0x4006..0x4008], -0x2468, .little);

    const i2s_cb: u32 = 0x500;
    const i2s_ti: u32 = dma_mod.DmaController.TI_S_INC | dma_mod.DmaController.TI_INT_EN | (1 << 6) | (2 << 16);
    std.mem.writeInt(u32, ram[i2s_cb + 0 ..][0..4], i2s_ti, .little);
    std.mem.writeInt(u32, ram[i2s_cb + 4 ..][0..4], 0xc0004000, .little);
    std.mem.writeInt(u32, ram[i2s_cb + 8 ..][0..4], 0x7e203004, .little); // BCM2835_I2S_FIFO_A_REG
    std.mem.writeInt(u32, ram[i2s_cb + 12 ..][0..4], 8, .little);
    std.mem.writeInt(u32, ram[i2s_cb + 16 ..][0..4], 0, .little);
    std.mem.writeInt(u32, ram[i2s_cb + 20 ..][0..4], 0xc0000500, .little); // cyclic

    soc.write32(0x20007004, 0xc0000500);
    soc.write32(0x20007000, dma_mod.DmaController.CS_ACTIVE);
    try std.testing.expectEqual(@as(u32, 0), soc.audio_fifo.availableFrames());

    soc.advanceAudio(22); // 8 bytes at 384 KB/s = 20.83 us
    try std.testing.expect(soc.dma.channelIrqPending(0));
    try std.testing.expectEqual(@as(u32, 2), soc.audio_fifo.availableFrames());

    var samples: [4]i16 = undefined;
    try std.testing.expectEqual(@as(usize, 2), soc.audio_fifo.popFrames(&samples));
    try std.testing.expectEqual(@as(i16, 0x1357), samples[0]);
    try std.testing.expectEqual(@as(i16, -0x1357), samples[1]);
    try std.testing.expectEqual(@as(i16, 0x2468), samples[2]);
    try std.testing.expectEqual(@as(i16, -0x2468), samples[3]);
    _ = pm_mod;
}

test "Bcm2835 renderDisplayFrameIfChanged dirty-frame detection and SIMD Mailbox FB scanout" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 16 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    const w: u16 = 16;
    const h: u16 = 8;
    var soc = Bcm2835.init(ram, w, h);
    var out: [16 * 8]u32 = @splat(0);

    // 1. Before FB allocation or HVS setup: inactive and unchanged
    const r0 = soc.renderDisplayFrameIfChanged(.hdmi, &out, true, true);
    try std.testing.expect(!r0.active);
    try std.testing.expect(!r0.changed);

    // 2. Allocate 16x8 32bpp Mailbox FB at 0x1000 and write a pixel
    soc.mailbox.fb_allocated = true;
    soc.mailbox.fb_bus_addr = 0x40001000;
    soc.mailbox.fb_width = w;
    soc.mailbox.fb_height = h;
    soc.mailbox.fb_depth = 32;
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0x00112233, .little);

    const r1 = soc.renderDisplayFrameIfChanged(.hdmi, &out, true, true);
    try std.testing.expect(r1.active);
    try std.testing.expect(r1.changed);
    try std.testing.expectEqual(@as(u32, 0xFF112233), out[0]);

    // 3. Subsequent frame with no RAM changes: skipped (changed == false) even if CPU was active
    const r2 = soc.renderDisplayFrameIfChanged(.hdmi, &out, false, true);
    try std.testing.expect(r2.active);
    try std.testing.expect(!r2.changed);

    // 4. Modify pixel in-place in RAM: detected and re-rendered
    std.mem.writeInt(u32, ram[0x1000 + 15 * 4 ..][0..4], 0x00AABBCC, .little);
    const r3 = soc.renderDisplayFrameIfChanged(.hdmi, &out, false, true);
    try std.testing.expect(r3.active);
    try std.testing.expect(r3.changed);
    try std.testing.expectEqual(@as(u32, 0xFFAABBCC), out[15]);
}

test "Bcm2835 Mailbox FB scanout follows the pixel order" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 16 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    const w: u16 = 16;
    const h: u16 = 8;
    var soc = Bcm2835.init(ram, w, h);
    var out: [16 * 8]u32 = @splat(0);

    soc.mailbox.fb_allocated = true;
    soc.mailbox.fb_bus_addr = 0x40001000;
    soc.mailbox.fb_width = w;
    soc.mailbox.fb_height = h;
    soc.mailbox.fb_depth = 32;
    // Pure red written as bytes R, G, B, X
    for ([_]usize{ 0, 9 }) |px| @memcpy(ram[0x1000 + px * 4 ..][0..4], &[_]u8{ 0xff, 0x00, 0x00, 0x00 });

    // Default BGR order: byte 0 is blue
    try std.testing.expectEqual(@as(u32, 0), soc.mailbox.fb_pixel_order);
    try std.testing.expect(soc.renderDisplayFrameIfChanged(.hdmi, &out, true, true).changed);
    try std.testing.expectEqual(@as(u32, 0xFF0000FF), out[0]);
    try std.testing.expectEqual(@as(u32, 0xFF0000FF), out[9]);

    // RGB order: byte 0 is red, and changing the order alone redraws the frame
    soc.mailbox.fb_pixel_order = 1;
    try std.testing.expect(soc.renderDisplayFrameIfChanged(.hdmi, &out, false, true).changed);
    try std.testing.expectEqual(@as(u32, 0xFFFF0000), out[0]);
    try std.testing.expectEqual(@as(u32, 0xFFFF0000), out[9]);

    // Scaled scanout path honours it too
    var big: [32 * 16]u32 = @splat(0);
    try std.testing.expect(soc.renderDisplayFrame(.hdmi, &big, 32, 16));
    try std.testing.expectEqual(@as(u32, 0xFFFF0000), big[0]);
}

test "Bcm2835 puts the firmware framebuffer on the Touch Display plugged in at boot, dark with the backlight off" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setDsiConnected(true);
    soc.placeFirmwareFramebuffer();
    try std.testing.expectEqual(@as(u32, 800), soc.mailbox.fb_width);
    try std.testing.expectEqual(@as(u32, 480), soc.mailbox.fb_height);
    soc.mailbox.fb_allocated = true;
    soc.mailbox.fb_bus_addr = 0x40001000;
    soc.mailbox.fb_depth = 32;
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0x00112233, .little);

    const out = try gpa.alloc(u32, 1280 * 720);
    defer gpa.free(out);
    const r = soc.renderDisplayFrameIfChanged(.dsi, out, true, true);
    try std.testing.expect(r.active and r.changed);
    try std.testing.expectEqual(@as(u32, 0xFF112233), out[0]);
    // Not on HDMI too
    try std.testing.expect(!soc.renderDisplayFrameIfChanged(.hdmi, out, true, true).active);

    // The guest's driver turns the backlight off: black, drawn once
    soc.touch_display.attiny_regs[0x86] = 0;
    const dark = soc.renderDisplayFrameIfChanged(.dsi, out, false, true);
    try std.testing.expect(dark.active and dark.changed);
    try std.testing.expectEqual(@as(u32, 0xFF000000), out[0]);
    try std.testing.expect(!soc.renderDisplayFrameIfChanged(.dsi, out, false, true).changed);

    // Unplugged, it shows nothing
    soc.setDsiConnected(false);
    try std.testing.expect(!soc.renderDisplayFrameIfChanged(.dsi, out, false, true).active);
}

test "Bcm2835 wires the Touch Display's chips to BSC0 only through the display bus pins" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setDsiConnected(true);
    const readId = struct {
        fn f(s: *Bcm2835) u32 {
            const C = i2c_mod.BscController;
            s.writeMmio32(C.BSC0_BASE + 0x0c, 0x45);
            s.writeMmio32(C.BSC0_BASE + 0x08, 1);
            s.writeMmio32(C.BSC0_BASE + 0x00, C.C_I2CEN | C.C_ST);
            s.writeMmio32(C.BSC0_BASE + 0x10, 0x80);
            s.writeMmio32(C.BSC0_BASE + 0x04, C.S_DONE);
            s.writeMmio32(C.BSC0_BASE + 0x00, C.C_I2CEN | C.C_ST | C.C_READ);
            if ((s.readMmio32(C.BSC0_BASE + 0x04) & C.S_ERR) != 0) return 0x100;
            return s.readMmio32(C.BSC0_BASE + 0x10);
        }
    }.f;
    // BSC0 on GPIO 0/1 (the header): no answer
    soc.gpio.setPinFunction(0, .alt0);
    soc.gpio.setPinFunction(1, .alt0);
    try std.testing.expectEqual(@as(u32, 0x100), readId(&soc));
    // On GPIO 44/45 (ALT1), the display bus: the ATtiny's id
    soc.gpio.setPinFunction(44, .alt1);
    soc.gpio.setPinFunction(45, .alt1);
    try std.testing.expectEqual(@as(u32, 0xde), readId(&soc));
    // Unplugged: no answer
    soc.setDsiConnected(false);
    try std.testing.expectEqual(@as(u32, 0x100), readId(&soc));
}

test "Bcm2835 DSI1 takes register writes from the DMA engine only" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    const ctrl = 0x7e700000;
    soc.write32(ctrl, 1);
    try std.testing.expect(!soc.dsi1.enabled());
    Bcm2835.busWrite32Opaque(&soc, ctrl, 1);
    try std.testing.expect(soc.dsi1.enabled());
    try std.testing.expectEqual(@as(u32, 0x00647369), soc.read32(0x7e70008c));
}

test "devices on the header: SPI by its chip select (a GPIO or the SPI's), I2C on its pins" {
    const ram = try std.testing.allocator.alloc(u8, 1 << 20);
    defer std.testing.allocator.free(ram);
    var soc_val = Bcm2835.init(ram, 1280, 720);
    const soc = &soc_val;
    var spi_dev = bmp280_mod.Bmp280{};
    var spi1_dev = bmp280_mod.Bmp280{};
    var i2c_dev = bmp280_mod.Bmp280{};
    try soc.attachSpi(spi_dev.spiDevice(), 0, null);
    try soc.attachSpi(spi1_dev.spiDevice(), 1, 16);
    try soc.attachI2c(i2c_dev.i2cDevice(), 1);
    const spi = spi_mod.Spi0.BASE_ADDR;
    const gpio = gpio_mod.Gpio.BASE_ADDR;

    // SPI0 on GPIO 9 to 11, and GPIO8 an output (Linux's chip select), high
    soc.write32(gpio + 0x1c, 1 << 8); // GPSET0
    soc.write32(gpio + 0x00, 1 << 24); // GPFSEL0: 8 output
    soc.write32(gpio + 0x04, (4 << 0) | (4 << 3)); // GPFSEL1: 10 and 11 ALT0
    soc.write32(gpio + 0x00, (1 << 24) | (4 << 27)); // GPFSEL0: 9 ALT0
    const readId = struct {
        fn f(s: *Bcm2835) u32 {
            s.write32(spi_mod.Spi0.BASE_ADDR, spi_mod.Spi0.CS_TA | spi_mod.Spi0.CS_CLEAR_RX);
            s.write32(spi_mod.Spi0.BASE_ADDR + 4, 0xd0);
            s.write32(spi_mod.Spi0.BASE_ADDR + 4, 0);
            _ = s.read32(spi_mod.Spi0.BASE_ADDR + 4);
            const id = s.read32(spi_mod.Spi0.BASE_ADDR + 4);
            s.write32(spi_mod.Spi0.BASE_ADDR, 0);
            return id;
        }
    }.f;
    // Not selected: nothing comes back
    try std.testing.expectEqual(@as(u32, 0), readId(soc));
    // GPIO8 low selects it; high again, a new transfer starts
    soc.write32(gpio + 0x28, 1 << 8); // GPCLR0
    try std.testing.expectEqual(@as(u32, bmp280_mod.chip_id), readId(soc));
    soc.write32(gpio + 0x1c, 1 << 8);
    soc.write32(gpio + 0x28, 1 << 8);
    try std.testing.expectEqual(@as(u32, bmp280_mod.chip_id), readId(soc));
    soc.write32(gpio + 0x1c, 1 << 8);
    // Or GPIO8 as the SPI's own CE0 (ALT0), selected while it transfers to CE0
    soc.write32(gpio + 0x00, (4 << 24) | (4 << 27));
    try std.testing.expectEqual(@as(u32, bmp280_mod.chip_id), readId(soc));
    try std.testing.expect(!soc.spi_devices[0].selected);
    _ = spi;

    // GPIO16 an input (pulled down, as it is at reset) selects the SPI1 device all the time
    try std.testing.expect(soc.spiSelectLow(1, 16));

    // I2C1's device answers only with GPIO2 and 3 as its SDA and SCL (ALT0)
    const bsc1 = i2c_mod.BscController.BSC1_BASE;
    const probe = struct {
        fn f(s: *Bcm2835, base: u32) bool {
            s.write32(base + 0x0c, 0x76);
            s.write32(base + 0x08, 1);
            s.write32(base + 0x00, i2c_mod.BscController.C_I2CEN | i2c_mod.BscController.C_ST | i2c_mod.BscController.C_READ);
            const ok = s.read32(base + 0x04) & i2c_mod.BscController.S_ERR == 0;
            s.write32(base + 0x04, i2c_mod.BscController.S_ERR | i2c_mod.BscController.S_DONE);
            return ok;
        }
    }.f;
    try std.testing.expect(!probe(soc, bsc1));
    soc.write32(gpio + 0x00, (4 << 24) | (4 << 27) | (4 << 6) | (4 << 9));
    try std.testing.expect(probe(soc, bsc1));
}

test "what the header's I2C and SPI carry is kept as text, a line a transfer" {
    const ram = try std.testing.allocator.alloc(u8, 1 << 20);
    defer std.testing.allocator.free(ram);
    var soc_val = Bcm2835.init(ram, 1280, 720);
    const soc = &soc_val;
    var spi_dev = bmp280_mod.Bmp280{};
    var i2c_dev = bmp280_mod.Bmp280{};
    try soc.attachSpi(spi_dev.spiDevice(), 0, null);
    try soc.attachI2c(i2c_dev.i2cDevice(), 1);
    soc.logBuses();
    const gpio = gpio_mod.Gpio.BASE_ADDR;
    const spi = spi_mod.Spi0.BASE_ADDR;

    // SPI0, its chip select GPIO8 (an output) held low for the transfer
    soc.write32(gpio + 0x1c, 1 << 8);
    soc.write32(gpio + 0x00, (1 << 24) | (4 << 27));
    soc.write32(gpio + 0x04, (4 << 0) | (4 << 3));
    soc.write32(gpio + 0x28, 1 << 8);
    soc.write32(spi, spi_mod.Spi0.CS_TA | spi_mod.Spi0.CS_CLEAR_RX);
    soc.write32(spi + 4, 0xd0);
    soc.write32(spi + 4, 0);
    soc.write32(spi, 0);
    try std.testing.expectEqualStrings("", soc.spi_text[0].take());
    soc.write32(gpio + 0x1c, 1 << 8);
    try std.testing.expectEqualStrings("TX D0 00  RX FF 58\n\n", soc.spi_text[0].take());

    // I2C1 on GPIO2 and 3: a register's address written, then read; and an address no device
    // answers
    soc.write32(gpio + 0x00, (1 << 24) | (4 << 27) | (4 << 6) | (4 << 9));
    const C = i2c_mod.BscController;
    const bsc1 = C.BSC1_BASE;
    soc.write32(bsc1 + 0x0c, 0x76);
    soc.write32(bsc1 + 0x08, 1);
    soc.write32(bsc1 + 0x00, C.C_I2CEN | C.C_ST);
    soc.write32(bsc1 + 0x10, 0xd0);
    soc.write32(bsc1 + 0x08, 1);
    soc.write32(bsc1 + 0x00, C.C_I2CEN | C.C_ST | C.C_READ);
    try std.testing.expectEqual(@as(u32, bmp280_mod.chip_id), soc.read32(bsc1 + 0x10));
    soc.write32(bsc1 + 0x0c, 0x3c);
    soc.write32(bsc1 + 0x00, C.C_I2CEN | C.C_ST);
    try std.testing.expectEqualStrings("76 W D0\n76 R 58\n3C W NACK\n", soc.bsc1.log_text.take());
}

test "a display on the header reads its D/C pin from a GPIO, and drives its BUSY pin" {
    const pin_devices = @import("../devices/pin_devices.zig");
    const ram = try std.testing.allocator.alloc(u8, 1 << 20);
    defer std.testing.allocator.free(ram);
    var soc_val = Bcm2835.init(ram, 1280, 720);
    const soc = &soc_val;
    var d: pin_devices.PinDevice = .init(.ssd1680, .spi0, .{});
    try d.attach(soc);
    const gpio = gpio_mod.Gpio.BASE_ADDR;
    const spi = spi_mod.Spi0.BASE_ADDR;
    // BUSY (GPIO24) low, though pulled up
    soc.write32(gpio + 0x94, 2);
    soc.write32(gpio + 0x98, 1 << 24);
    soc.write32(gpio + 0x98, 0);
    try std.testing.expect(soc.read32(gpio + 0x34) & (1 << 24) == 0);
    // SPI0 (CE0 its own), GPIO25 (D/C) an output
    soc.write32(gpio + 0x00, (4 << 24) | (4 << 27));
    soc.write32(gpio + 0x04, (4 << 0) | (4 << 3));
    soc.write32(gpio + 0x08, 1 << 15);
    const send = struct {
        fn f(s: *Bcm2835, is_data: bool, b: u8) void {
            s.write32(gpio + @as(u32, if (is_data) 0x1c else 0x28), 1 << 25);
            s.write32(spi, spi_mod.Spi0.CS_TA);
            s.write32(spi + 4, b);
            s.write32(spi, 0);
        }
    }.f;
    // A black byte at the RAM's start, then the display updated
    send(soc, false, 0x24);
    send(soc, true, 0x00);
    send(soc, false, 0x20);
    const e = &d.model.ssd1680;
    try std.testing.expectEqual(@as(u32, 1), e.updates);
    try std.testing.expect(e.black(0, 121));
}

test "Bcm2835 gets the Bluetooth controller's queued bytes to the host without the host asking" {
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setBoardRam(512 * 1024 * 1024, 64 * 1024 * 1024);

    // Bluetooth on the PL011, as a Pi 3 wires it
    soc.bt.enabled = true;
    soc.gpio.setPinFunction(32, .alt3);
    soc.syncBtRoutingFromGpio();

    // Read Local Name: the answer is far longer than the UART's receive FIFO
    for ([_]u8{ 0x01, 0x14, 0x0c, 0x00 }) |b| soc.bt.hostWrite(b);
    try std.testing.expect(soc.bt.out_len > 64);

    // The host is not touching the UART, so only the poll can move them
    soc.pollBt();
    try std.testing.expectEqual(@as(u8, 64), soc.uart0.rx_count);
    const left_over = soc.bt.out_len;
    try std.testing.expect(left_over > 0);

    // With the FIFO read, the rest follows without the host writing anything
    for (0..64) |_| _ = soc.uart0.read32(0x00);
    soc.pollBt();
    try std.testing.expect(soc.uart0.rx_count > 0);
    try std.testing.expect(soc.bt.out_len < left_over);
}

test "devices on the header's UARTs: what the SoC sends reaches them, and what they say comes in" {
    const gps_mod = @import("../devices/gps.zig");
    const lcd_mod = @import("../devices/lcd1602.zig");
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setBoardRam(512 * 1024 * 1024, 64 * 1024 * 1024);
    // (What its UARTs carry is the test's to look at, not the test runner's stdout to be written
    // over: that is the channel the runner itself talks on)
    soc.uart0.stdout_enabled = false;
    soc.aux_uart.stdout_enabled = false;
    soc.aux_uart.console.enabled = true;

    // A GPS on UART0 (the PL011) and a character LCD's backpack on UART1 (the mini UART)
    var receiver: gps_mod.Gps = .{ .talker = "GP" };
    receiver.wireUart(soc.uartLine(0));
    try soc.attachUart(receiver.uartDevice(), 0);
    var lcd: lcd_mod.Lcd1602 = .{};
    lcd.powerOnSerial();
    lcd.wireUart(soc.uartLine(1));
    try soc.attachUart(lcd.uartDevice(), 1);

    // Reading UART0 is enough to let the GPS say its first set of sentences, which is longer
    // than the receive FIFO: the rest follows as the FIFO is read
    const dr = uart_mod.Pl011Uart.BASE_ADDR;
    var said: [256]u8 = undefined;
    var len: usize = 0;
    for (0..4) |_| {
        _ = soc.read32(dr); // (The read itself moves them, as it does for the radio)
        while (soc.uart0.rx_count > 0 and len < said.len) {
            said[len] = @truncate(soc.read32(dr));
            len += 1;
        }
    }
    try std.testing.expect(len > 64);
    try std.testing.expect(std.mem.startsWith(u8, said[0..len], "$GPRMC,"));
    try std.testing.expect(std.mem.indexOf(u8, said[0..len], "5128.6740,N") != null);

    // And what the SoC sends on UART1 reaches the LCD, console and all
    const mu = uart_mod.AuxMiniUart.BASE_ADDR + 0x40;
    soc.write32(uart_mod.AuxMiniUart.BASE_ADDR + 0x04, uart_mod.AuxMiniUart.AUX_ENABLE_MU);
    for ([_]u8{ 0xfe, 0x58 }) |b| soc.write32(mu, b); // Clear
    for ("Hi") |b| soc.write32(mu, b);
    try std.testing.expectEqual(@as(u8, 'H'), lcd.charAt(0, 0));
    try std.testing.expectEqual(@as(u8, 'i'), lcd.charAt(0, 1));
    try std.testing.expectEqual(@as(u8, ' '), lcd.charAt(0, 2));
    // (The console still has it: a device on the line does not take it away)
    try std.testing.expect(std.mem.indexOf(u8, soc.aux_uart.console.buf[0..soc.aux_uart.console.len], "Hi") != null);
}

test "hardware PWM lights an LED at the duty cycle set and sends a servo where its pulse asks" {
    const led_mod = @import("../devices/led.zig");
    const servo_mod = @import("../devices/servo.zig");
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    // An LED on GPIO18 (PWM0 at ALT5) and a servo on GPIO19 (PWM1 at ALT5), as they would be
    // wired on the header
    var led: led_mod.Led = .{};
    led.channel_pins[0] = 18;
    var arm: servo_mod.Servo = .{};
    arm.data_pin = 19;
    try soc.attachPins(led.pinWatcher());
    try soc.attachPins(arm.pinWatcher());

    // The PWM clock at 1 MHz: the crystal over 19.2, which is how pigpio sets it up
    const cm = cprman_mod.Cprman.BASE_ADDR;
    soc.write32(cm + cprman_mod.Cprman.CM_PWMDIV, 0x5a000000 | (19 << 12) | 819);
    soc.write32(cm + cprman_mod.Cprman.CM_PWMCTL, 0x5a000000 | cprman_mod.Cprman.CM_ENAB | 1);
    try std.testing.expectApproxEqRel(@as(f64, 1_000_000), @as(f64, @floatFromInt(soc.cprman.pwmClockHz())), 0.001);

    // GPIO18 and GPIO19 to ALT5, which hands them to the two channels
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x04, (2 << 24) | (2 << 27)); // GPFSEL1
    try std.testing.expectEqual(gpio_mod.Gpio.Function.alt5, soc.gpio.getPinFunction(18));
    var buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("PWM0", soc.gpio.roleOf(18).name(&buf));
    try std.testing.expectEqualStrings("PWM1", soc.gpio.roleOf(19).name(&buf));

    // Channel 1 a 1 kHz carrier a quarter high; channel 2 a 50 Hz frame with a 1.5 ms pulse
    const pwm = pwm_mod.Pwm.BASE_ADDR;
    soc.write32(pwm + pwm_mod.Pwm.PWM_RNG1, 1000);
    soc.write32(pwm + pwm_mod.Pwm.PWM_DAT1, 250);
    soc.write32(pwm + pwm_mod.Pwm.PWM_RNG2, 20_000);
    soc.write32(pwm + pwm_mod.Pwm.PWM_DAT2, 1_500);
    soc.write32(pwm + pwm_mod.Pwm.PWM_CTL, 0x8181); // PWEN and MSEN, both channels

    const run = struct {
        fn forUs(s: *Bcm2835, us: u64) void {
            var left = us;
            while (left > 0) : (left -= @min(left, 200)) {
                s.timer.advance(@min(left, 200), &s.intc);
                s.advancePins();
            }
        }
    }.forUs;

    // A quarter of the way up, once the LED has a whole window of it to go on
    run(&soc, 60_000);
    try std.testing.expectApproxEqAbs(@as(f32, 0.25), led.lit(0), 0.03);
    // And the middle of the servo's travel, from its 1.5 ms pulse
    try std.testing.expectApproxEqAbs(@as(f32, 0), arm.target_deg, 1);
    try std.testing.expect(arm.pulse_us.? > 1480 and arm.pulse_us.? < 1520);

    // Three quarters, and hard over: the pin follows the registers
    soc.write32(pwm + pwm_mod.Pwm.PWM_DAT1, 750);
    soc.write32(pwm + pwm_mod.Pwm.PWM_DAT2, 2_000);
    run(&soc, 60_000);
    try std.testing.expectApproxEqAbs(@as(f32, 0.75), led.lit(0), 0.03);
    try std.testing.expectApproxEqAbs(@as(f32, 90), arm.target_deg, 1);

    // The arm takes its own time getting there, as a real one does
    try std.testing.expect(arm.angle_deg < 90);
    var t: u64 = 0;
    while (t < 400_000) : (t += 16_000) arm.tick(t);
    try std.testing.expectApproxEqAbs(@as(f32, 90), arm.angle_deg, 0.5);

    // GPIO18 taken back off the channel: the pin is an input again, and the LED goes out
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x04, 2 << 27); // GPFSEL1: 19 still ALT5, 18 an input
    run(&soc, 60_000);
    try std.testing.expectApproxEqAbs(@as(f32, 0), led.lit(0), 0.03);
    // While the servo, still on its channel, keeps being told where to go
    try std.testing.expectApproxEqAbs(@as(f32, 90), arm.target_deg, 1);
}

test "a PWM pin reads back on GPLEV and shows on the timeline as the chip's" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    const cm = cprman_mod.Cprman.BASE_ADDR;
    soc.write32(cm + cprman_mod.Cprman.CM_PWMDIV, 0x5a000000 | (19 << 12) | 819);
    soc.write32(cm + cprman_mod.Cprman.CM_PWMCTL, 0x5a000000 | cprman_mod.Cprman.CM_ENAB | 1);
    // GPIO12 is PWM0's at ALT0
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x04, 4 << 6); // GPFSEL1: GPIO12 ALT0
    const pwm = pwm_mod.Pwm.BASE_ADDR;
    soc.write32(pwm + pwm_mod.Pwm.PWM_RNG1, 1000);
    soc.write32(pwm + pwm_mod.Pwm.PWM_DAT1, 400);
    soc.write32(pwm + pwm_mod.Pwm.PWM_CTL, 0x81);

    const gplev0 = gpio_mod.Gpio.BASE_ADDR + 0x34;
    const bit: u32 = 1 << 12;

    // It starts the period high, and is low once the count passes DAT
    soc.timer.advance(100, &soc.intc);
    soc.advancePins();
    try std.testing.expect(soc.read32(gplev0) & bit != 0);
    soc.timer.advance(400, &soc.intc);
    soc.advancePins();
    try std.testing.expect(soc.read32(gplev0) & bit == 0);
    // And high again as it wraps
    soc.timer.advance(600, &soc.intc);
    soc.advancePins();
    try std.testing.expect(soc.read32(gplev0) & bit != 0);

    // Whatever is pulling it: a PWM channel is the chip's own end of the pin
    soc.gpio.setExternalPin(12, false);
    try std.testing.expect(soc.read32(gplev0) & bit != 0);

    // A reset takes the channel off it
    soc.gpio.resetSocState();
    try std.testing.expectEqual(@as(u64, 0), soc.gpio.alt_mask);
}

test "software driving a pin lights an LED too, as much as the board's clock can show" {
    const led_mod = @import("../devices/led.zig");
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    var led: led_mod.Led = .{};
    led.channel_pins[0] = 17;
    try soc.attachPins(led.pinWatcher());

    // GPIO17 a plain output, toggled by software at 100 Hz a third of the time high: what
    // gpiozero's PWMLED does without a hardware PWM pin under it
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x04, 1 << 21); // GPFSEL1: GPIO17 output
    const gpset0 = gpio_mod.Gpio.BASE_ADDR + 0x1c;
    const gpclr0 = gpio_mod.Gpio.BASE_ADDR + 0x28;

    var cycle: usize = 0;
    while (cycle < 12) : (cycle += 1) {
        soc.write32(gpset0, 1 << 17);
        // (A slice of guest instructions at a time, as the board's clock moves)
        for (0..33) |_| {
            soc.timer.advance(100, &soc.intc);
            soc.advancePins();
        }
        soc.write32(gpclr0, 1 << 17);
        for (0..67) |_| {
            soc.timer.advance(100, &soc.intc);
            soc.advancePins();
        }
    }
    try std.testing.expectApproxEqAbs(@as(f32, 0.33), led.lit(0), 0.03);
}

test "a BCM2711 answers for its peripherals where a Pi 4 has them" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);

    // The GPIOs answer at 0xfe200000, where `bcm2711.dtsi` maps the VideoCore's 0x7e200000,
    // and at the VideoCore address itself
    const gpfsel1_vc = 0x7e200004;
    const gpfsel1_pi4 = 0xfe200004;
    soc.write32(gpfsel1_pi4, 1 << 21); // GPIO17 an output
    try std.testing.expectEqual(gpio_mod.Gpio.Function.output, soc.gpio.getPinFunction(17));
    try std.testing.expectEqual(soc.read32(gpfsel1_vc), soc.read32(gpfsel1_pi4));
    // A BCM2837's window is RAM on a Pi 4, not a second way to the same register
    try std.testing.expect(!soc.isMmioAddr(Bcm2835.normalizeAddr(soc.soc, 0x3f200004)));
    try std.testing.expect(soc.isMmioAddr(Bcm2835.normalizeAddr(.bcm2837, 0x3f200004)));

    // The GIC's two windows, which the `soc` node's third range puts at 0xff84.000
    try std.testing.expectEqual(@as(u32, 0x0200_143b), soc.read32(0xff841008)); // GICD_IIDR
    try std.testing.expectEqual(@as(u32, 0x0202_143b), soc.read32(0xff8420fc)); // GICC_IIDR
    // The L1 controller is still there, at the bottom of the same range
    try std.testing.expectEqual(soc.read32(0x40000000), soc.read32(0xff800000));
}

test "a peripheral's interrupt reaches a Pi 4's core through the GIC" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);

    // System timer 0 is `GIC_SPI 64`, so interrupt ID 96
    const id: u32 = 96;
    const gicd = 0xff841000;
    const gicc = 0xff842000;

    // Brought up the way a kernel does: the distributor on, the core's interface on, the
    // priority mask wide open, the line enabled and pointed at core 0
    soc.write32(gicd + 0x000, 1);
    soc.write32(gicc + 0x000, 1);
    soc.write32(gicc + 0x004, 0xf0);
    soc.write32(gicd + 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    soc.write32(gicd + 0x800 + id, 0x01);

    soc.updateIrqs();
    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // Arm compare 0 a millisecond out and let the clock reach it
    soc.write32(0xfe00300c, 1000);
    soc.timer.advance(1001, &soc.intc);
    soc.updateIrqs();

    try std.testing.expect(soc.hasPendingIrqForCore(0));
    // Only the core it was pointed at
    try std.testing.expect(!soc.hasPendingIrqForCore(1));
    // Nothing goes to FIQ on a Pi 4
    try std.testing.expect(!soc.hasPendingFiqForCore(0));

    // The core takes it, and its acknowledge gives the ID the device tree promised
    try std.testing.expectEqual(id, soc.read32Core(gicc + 0x00c, 0));
    soc.updateIrqs();
    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // Clearing the match at the timer and finishing with it at the GIC leaves the core quiet
    soc.write32(0xfe003000, 1); // CS bit 0, write-1-to-clear
    soc.write32Core(gicc + 0x010, id, 0);
    soc.updateIrqs();
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
}

test "a Pi 4's generic timer reaches its own core and no other" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);
    const gicd = 0xff841000;
    const gicc = 0xff842000;

    // Core 2's interface, and the non-secure physical timer: `GIC_PPI 14`, so ID 30
    soc.write32(gicd + 0x000, 1);
    soc.write32Core(gicc + 0x000, 1, 2);
    soc.write32Core(gicc + 0x004, 0xf0, 2);
    soc.write32Core(gicd + 0x100, @as(u32, 1) << 30, 2);

    soc.setCoreTimerLines(2, 0b0010);
    soc.updateIrqs();
    try std.testing.expect(soc.hasPendingIrqForCore(2));
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
    try std.testing.expectEqual(@as(u32, 30), soc.read32Core(gicc + 0x00c, 2));

    // A banked register is the asking core's own: core 0 never enabled it
    try std.testing.expectEqual(@as(u32, 0), soc.read32Core(gicd + 0x100, 0));
}

test "each chip puts its peripherals and its interrupts where that chip has them" {
    // The peripherals sit at 0xfe000000 on a BCM2711 rather than hiding the top of a 1 GiB
    // board the way a BCM2837's at 0x3f000000 do (what that means for a whole gigabyte is
    // checked where one is allocated: "Bcm2835 memory map follows the board's RAM")
    try std.testing.expectEqual(@as(u32, 0xfe000000), Bcm2835.SocKind.bcm2711.periphPhys());
    try std.testing.expectEqual(@as(u32, 0x3f000000), Bcm2835.SocKind.bcm2837.periphPhys());
    try std.testing.expectEqual(@as(u32, 0x20000000), Bcm2835.SocKind.bcm2835.periphPhys());

    // Four cores and a GIC on a BCM2711; four cores and no GIC on a BCM2837
    try std.testing.expect(Bcm2835.SocKind.bcm2711.isMulticore() and Bcm2835.SocKind.bcm2711.hasGic());
    try std.testing.expect(Bcm2835.SocKind.bcm2837.isMulticore() and !Bcm2835.SocKind.bcm2837.hasGic());
    try std.testing.expect(!Bcm2835.SocKind.bcm2835.isMulticore() and !Bcm2835.SocKind.bcm2835.hasGic());
}

test "an earlier chip has no GIC in its map and routes as it always did" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2837);

    // Writing where a Pi 4's GIC would be does not bring one up on a Pi 3
    soc.write32(0xff841000, 1);
    soc.write32(0xff842000, 1);
    try std.testing.expect(!soc.gic.dist_enabled or !soc.soc.hasGic());

    // A system timer match still reaches core 0 through the `armctrl` controller and the L1 one
    soc.write32(0x3f00b210, 1 << 0); // enable GPU IRQ 0 (system timer 0)
    soc.write32(0x40000040, 1 << 8); // route the GPU's interrupts to core 0
    soc.local_intc.gpu_routing = 0;
    soc.write32(0x3f00300c, 1000);
    soc.timer.advance(1001, &soc.intc);
    soc.updateIrqs();
    try std.testing.expect(soc.hasPendingIrqForCore(0));
    // And nothing was handed to the GIC on the way
    try std.testing.expect(!soc.gic.pendingForCore(0));
}

test "a Pi 4 reads its card through EMMC2, where its device tree puts the controller" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var disk: [2048]u8 = @splat(0);
    // Something to find in sector 1
    std.mem.writeInt(u32, disk[512..516], 0xc0ffee01, .little);
    std.mem.writeInt(u32, disk[1020..1024], 0xc0ffee02, .little);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);
    soc.sdhost.attachMutableSlice(&disk);

    // The card is on EMMC2 and no radio is, which is how `bcm2711-rpi-4-b.dts` wires it
    try std.testing.expect(soc.emmc2.routed_to_sd_card);
    try std.testing.expect(!soc.emmc2.routed_to_wifi);

    // `mmc@7e340000`, which the ARM sees at 0xfe340000
    const emmc2 = 0xfe340000;
    soc.write32(emmc2 + 0x34, 0xffffffff); // INT_ENABLE
    soc.write32(emmc2 + 0x38, 0xffffffff); // SIGNAL_ENABLE
    soc.write32(emmc2 + 0x04, (1 << 16) | 512); // one block of 512
    soc.write32(emmc2 + 0x08, 1); // sector 1
    // CMD17, READ_SINGLE_BLOCK, reading into the buffer rather than over DMA
    soc.write32(emmc2 + 0x0c, (17 << 24) | (0x3a << 16) | 0x0010);

    // The card's sector comes back a word at a time from the buffer register
    try std.testing.expectEqual(@as(u32, 0xc0ffee01), soc.read32(emmc2 + 0x20));
    var i: usize = 1;
    var last: u32 = 0;
    while (i < 128) : (i += 1) last = soc.read32(emmc2 + 0x20);
    try std.testing.expectEqual(@as(u32, 0xc0ffee02), last);

    // And it answers at its VideoCore address too, as every peripheral does
    try std.testing.expectEqual(soc.read32(0x7e340004), soc.read32(emmc2 + 0x04));

    // The Arasan controller is still its own thing at 0x7e300000, untouched by any of that
    try std.testing.expect(soc.sdhci.routed_to_wifi);
}

test "a chip with no EMMC2 says so rather than answering for one" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2837);

    // A Pi 3 has nothing at 0x7e340000: reading it is an unemulated peripheral, as it was
    // before the BCM2711's controller was mapped there
    try std.testing.expect(!soc.unmapped_mmio_used);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0x3f340000 + 0x04));
    try std.testing.expect(soc.unmapped_mmio_used);

    // And writing it changes nothing in the controller the chip does not have
    soc.write32(0x3f340000 + 0x04, 0xffff);
    try std.testing.expectEqual(@as(u32, 0), soc.emmc2.regs[1]);
}

/// Brings a BCM2711's 3D core out of reset the way `bcm2835_asb_power_on` does, which anything
/// wanting to read V3D at all has to do first: a board's firmware hands the core over powered
/// down, and this simulator hands it over the same way.
fn powerUpV3d(soc: *Bcm2835) void {
    const password: u32 = 0x5a00_0000;
    // `PM_GRAFX`: out of reset, keeping the enable bit the firmware leaves set.
    soc.write32(0xfe10010c, password | 0x1000 | pm_mod.PowerManager.PM_V3DRSTN);
    // Both halves of the second bridge: no stop asked for, and the queue still reads empty.
    soc.write32(0xfec11008, password | pm_mod.AsbBridge.ASB_EMPTY);
    soc.write32(0xfec1100c, password | pm_mod.AsbBridge.ASB_EMPTY);
}

test "a Pi 4's 3D core answers nothing until each part of its power-up has been done" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    const password: u32 = 0x5a00_0000;
    const core = 0xfec04000;

    // A Raspberry Pi 400 reads `00001000` from `PM_GRAFX` before anything has touched it: the
    // enable bit and nothing else, which is to say powered down with `V3DRSTN` clear. Both halves
    // of the second bridge read `00000007` beside it -- stopped, and acknowledging the stop.
    try std.testing.expectEqual(@as(u32, 0x0000_1000), soc.read32(0xfe10010c));
    try std.testing.expectEqual(@as(u32, 0x0000_0007), soc.read32(0xfec11008));
    try std.testing.expectEqual(@as(u32, 0x0000_0007), soc.read32(0xfec1100c));
    try std.testing.expectEqual(@as(u32, 0), soc.read32(core));

    // Each of the three steps is needed and none is enough alone. Out of reset, and the core is
    // still off the bus
    soc.write32(0xfe10010c, password | 0x1000 | pm_mod.PowerManager.PM_V3DRSTN);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(core));

    // The slave half started, and still nothing
    soc.write32(0xfec11008, password | pm_mod.AsbBridge.ASB_EMPTY);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(core));

    // The master half as well, and the core is there
    soc.write32(0xfec1100c, password | pm_mod.AsbBridge.ASB_EMPTY);
    try std.testing.expectEqual(@as(u32, 0x0444_3356), soc.read32(core));

    // A stop asked for again takes it away, which is how the driver powers the thing down
    soc.write32(0xfec1100c, password | pm_mod.AsbBridge.ASB_REQ_STOP);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(core));

    // A board with the earlier core has none of this: V3D there is the firmware's to power rather
    // than the graphics domain's, and the core answers from the start
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0x0244_3356), older.read32(0x3fc00000));
}

test "a Pi 4's 3D core is the VideoCore VI, in the window the earlier boards' core has" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    // Powered up first, because a board hands the core over in reset and so does this
    powerUpV3d(&soc);

    // `v3d@7ec04000`, whose two blocks the ARM sees at 0xfec00000 and 0xfec04000. The hub says
    // which core this is, and the core's own identity says it again for userspace
    const hub = 0xfec00000;
    const ident1 = soc.read32(hub + 0x0c);
    try std.testing.expectEqual(@as(u32, 42), (ident1 & 0xf) * 10 + ((ident1 >> 4) & 0xf));
    try std.testing.expectEqual(@as(u32, 0x0444_3356), soc.read32(hub + 0x4000));

    // And at its VideoCore address too, as every peripheral does
    try std.testing.expectEqual(ident1, soc.read32(0x7ec0000c));

    // The earlier chips answer for a VideoCore IV in the same place: one page of registers, and
    // nothing in the three blocks past it
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0x0244_3356), older.read32(0x3fc00000));
    try std.testing.expect(!older.unmapped_mmio_used);
    try std.testing.expectEqual(@as(u32, 0), older.read32(0x3fc04000));
    try std.testing.expect(older.unmapped_mmio_used);
}

test "a Pi 4 has the second AXI bridge its power driver insists on" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    // `rpivid_asb` at 0x7ec11000. Both bridges have to name themselves or the power driver
    // refuses to probe, and with it goes the power domain the 3D core waits on
    try std.testing.expectEqual(@as(u32, 0x6272_6467), soc.read32(0xfec11020));
    try std.testing.expectEqual(@as(u32, 0x6272_6467), soc.read32(0xfe00a020));

    // Asked to stop, V3D's own bridge acknowledges, which is what the driver polls for
    soc.write32(0xfec11008, pm_mod.AsbBridge.ASB_REQ_STOP);
    try std.testing.expect(soc.read32(0xfec11008) & pm_mod.AsbBridge.ASB_ACK != 0);
    soc.write32(0xfec11008, 0);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfec11008) & pm_mod.AsbBridge.ASB_ACK);

    // The earlier chips have the one bridge and nothing beside the 3D core
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0), older.read32(0x3fc11020));
    try std.testing.expect(older.unmapped_mmio_used);
}

test "the 3D core's interrupt reaches a Pi 4's core as GIC_SPI 74" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 256 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);
    powerUpV3d(&soc);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;
    const id: u32 = 106; // V3D, `GIC_SPI 74`

    soc.write32(gicd + 0x000, 1);
    soc.write32(gicc + 0x000, 1);
    soc.write32(gicc + 0x004, 0xf0);
    soc.write32(gicd + 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    soc.write32(gicd + 0x800 + (id & ~@as(u32, 3)), @as(u32, 0x01) << @intCast((id % 4) * 8));

    // The driver unmasks the core interrupts it handles, as `v3d_irq_enable` does
    const core = 0xfec04000;
    soc.write32(core + 0x060, ~@as(u32, v3d42_mod.V3d42.INT_FLDONE));
    soc.write32(core + 0x064, v3d42_mod.V3d42.INT_FLDONE);
    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // A bin finishing asks for the line, and acknowledging it lets go. The hub and the core
    // share the one interrupt, which is why the driver's core handler checks the hub as well
    soc.write32(core + 0x054, v3d42_mod.V3d42.INT_FLDONE);
    try std.testing.expect(soc.hasPendingIrqForCore(0));
    try std.testing.expectEqual(id, soc.read32Core(gicc + 0x00c, 0));
    soc.write32(core + 0x058, v3d42_mod.V3d42.INT_FLDONE);
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
}

test "a Pi 4's HDMI sockets answer for their clocks, interrupts and DDC buses" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    // `clock@7ef00000`, the display video path. Out of reset it holds both transmitters and
    // stops both their clocks, and the kernel's reset controller reads its bits back
    const dvp = 0xfef00000;
    try std.testing.expectEqual(hdmi_pi4_mod.Dvp.SW_INIT_MASK, soc.read32(dvp + 0x04));
    soc.write32(dvp + 0x04, 0);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(dvp + 0x04));
    try std.testing.expect(!soc.dvp.socketClocked(0));
    soc.write32(dvp + 0x08, 0);
    try std.testing.expect(soc.dvp.socketClocked(0));

    // `interrupt-controller@7ef00100`. The kernel masks all 32 inputs on probe and expects to
    // read that back; nothing is asserted, so its chained handler is never asked for anything
    const aon = 0xfef00100;
    soc.write32(aon + 0x10, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), soc.read32(aon + 0x0c));
    try std.testing.expectEqual(@as(u32, 0), soc.read32(aon + 0x00));
    try std.testing.expect(!soc.aon_intc.irqPending());

    // Each socket's DDC bus is taken off the firmware's automatic reader first
    const I2c = hdmi_pi4_mod.HdmiI2c;
    for ([_]u32{ 0xfef00b00, 0xfef05b00 }) |auto| {
        soc.write32(auto + I2c.AUTO_CTRL0, I2c.AUTO_CTRL0_RELEASE_BSC);
        try std.testing.expectEqual(I2c.AUTO_CTRL0_RELEASE_BSC, soc.read32(auto + I2c.AUTO_CTRL0));
    }
    try std.testing.expect(soc.ddc0.bscReleased() and soc.ddc1.bscReleased());

    // A transfer on each: socket 0 has the board's monitor on it and answers, socket 1 is empty
    // and acknowledges nothing. Either way the controller has stopped by the time the driver
    // looks, rather than leaving it to poll until its hundred milliseconds run out
    for ([_]struct { bsc: u32, acked: bool }{
        .{ .bsc = 0xfef04500, .acked = true },
        .{ .bsc = 0xfef09500, .acked = false },
    }) |ddc| {
        soc.write32(ddc.bsc + I2c.CHIP_ADDRESS, 0x50 << 1);
        soc.write32(ddc.bsc + I2c.IIC_ENABLE, I2c.IIC_EN_ENABLE);
        const status = soc.read32(ddc.bsc + I2c.IIC_ENABLE);
        try std.testing.expect((status & I2c.IIC_EN_INTRP) != 0);
        try std.testing.expectEqual(ddc.acked, (status & I2c.IIC_EN_NOACK) == 0);
    }
    try std.testing.expect(!soc.unmapped_mmio_used);

    // Those pages hold a good deal that no node of the device tree claims, and reading one of
    // its gaps says so rather than handing a driver zeroes without a word
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef00e00));
    try std.testing.expect(soc.unmapped_mmio_used);

    // Nor has an earlier chip anything in that corner of its peripheral window
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0), older.read32(0x3ff00004));
    try std.testing.expect(older.unmapped_mmio_used);
}

test "a Pi 4's two HDMI transmitters and five pixelvalves answer where the driver maps them" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    // Each socket's hotplug bit lives in its own `hdmi` window. The board's monitor is in
    // socket 0; socket 1 is empty, as a Pi 4 with one screen plugged in
    const connected = hdmi_pi4_mod.HdmiTx.HOTPLUG_CONNECTED;
    try std.testing.expectEqual(connected, soc.read32(0xfef008a8));
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef058a8));

    // Pulling the cable out is felt in the socket the monitor was in, and nowhere else
    soc.setHdmiConnected(false);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef008a8));
    try std.testing.expect(!soc.ddc0.has_edid);
    soc.setHdmiConnected(true);
    try std.testing.expectEqual(connected, soc.read32(0xfef008a8));
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef058a8));

    // And the monitor answers for its EDID over that socket's DDC bus: a write of the offset
    // wanted, then a read from there, the first bytes of which are an EDID's own header
    const I2c = hdmi_pi4_mod.HdmiI2c;
    soc.write32(0xfef04500 + I2c.CHIP_ADDRESS, 0x50 << 1);
    soc.write32(0xfef04500 + I2c.CNT_REG, 1);
    soc.write32(0xfef04500 + I2c.DATA_IN, 0);
    soc.write32(0xfef04500 + I2c.IIC_ENABLE, I2c.IIC_EN_ENABLE);
    soc.write32(0xfef04500 + I2c.IIC_ENABLE, 0);
    soc.write32(0xfef04500 + I2c.CHIP_ADDRESS, (0x50 << 1) | 1);
    soc.write32(0xfef04500 + I2c.CNT_REG, 8);
    soc.write32(0xfef04500 + I2c.IIC_ENABLE, I2c.IIC_EN_ENABLE);
    try std.testing.expectEqual(@as(u32, 0xffff_ff00), soc.read32(0xfef04500 + I2c.DATA_OUT));
    try std.testing.expectEqual(@as(u32, 0x00ff_ffff), soc.read32(0xfef04500 + I2c.DATA_OUT + 4));

    // A phy register of socket 0's is not a phy register of socket 1's, though their two
    // colour-space converters are neighbours in the same page
    soc.write32(0xfef00f1c, 0xa5a5a5a5); // hdmi0 phy PLL_CTL_0
    try std.testing.expectEqual(@as(u32, 0xa5a5a5a5), soc.read32(0xfef00f1c));
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef05f1c));
    soc.write32(0xfef00200, 1); // hdmi0 CSC_CTL
    soc.write32(0xfef00280, 2); // hdmi1 CSC_CTL
    try std.testing.expectEqual(@as(u32, 1), soc.read32(0xfef00200));
    try std.testing.expectEqual(@as(u32, 2), soc.read32(0xfef00280));

    // The window the two share, where the driver looks on bind to see whether the firmware
    // left a picture running
    try std.testing.expectEqual(@as(u32, 0), soc.read32(0xfef20044));

    // The three pixelvalves a BCM2711 moves, each its own scanout generator
    soc.write32(0xfe20a010, 1920); // pixelvalve2 HORZB, driving HDMI socket 0
    soc.write32(0xfec12010, 720); // pixelvalve3, driving the composite output
    soc.write32(0xfe216010, 1280); // pixelvalve4, driving HDMI socket 1
    try std.testing.expectEqual(@as(u32, 1920), soc.pv2.horzb);
    try std.testing.expectEqual(@as(u32, 720), soc.pv3.horzb);
    try std.testing.expectEqual(@as(u32, 1280), soc.pv4.horzb);
    try std.testing.expect(!soc.unmapped_mmio_used);

    // The earlier chips have three pixelvalves, and none of them in those places
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0), older.read32(0x3f20a010));
    try std.testing.expect(older.unmapped_mmio_used);
}

test "a Pi 4's scaler answers for the whole window its display list needs" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    // This chip keeps its display list at `0x4000` in the block and gives it the same 16K, so
    // the last word of the list is at the far end of a window twice the older one's.
    soc.write32(0xfe407ffc, 0xa5a5a5a5);
    try std.testing.expectEqual(@as(u32, 0xa5a5a5a5), soc.read32(0xfe407ffc));
    try std.testing.expectEqual(@as(u32, 0xa5a5a5a5), soc.hvs.dlist[hvs_mod.Hvs.DLIST_WORDS - 1]);
    try std.testing.expect(!soc.unmapped_mmio_used);

    // An earlier chip's block stops at `0x6000`, that being where its own list ends
    var older = Bcm2835.init(ram, 1280, 720);
    older.setSoc(.bcm2837);
    try std.testing.expectEqual(@as(u32, 0), older.read32(0x3f407ffc));
    try std.testing.expect(older.unmapped_mmio_used);
}

test "a Pi 4's scanning pixelvalve ends a frame on the GIC line the driver listens to" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    const PV = pv_mod.PixelValve;
    const pv2 = 0xfe20a000; // the one that drives HDMI socket 0
    const pv4 = 0xfe216000; // the one that drives HDMI socket 1

    // A display driver starts a pixelvalve scanning and then asks it for end-of-frame. The
    // acknowledge comes first: a pixelvalve powers up with the bit already set, so that a driver
    // waiting for a frame to end before it has started one is not left waiting for ever.
    soc.write32(pv2 + 0x00, PV.PV_CONTROL_EN);
    soc.write32(pv2 + 0x04, PV.PV_VCONTROL_VIDEN);
    soc.write32(pv2 + 0x28, PV.PV_INT_VFP_START);
    soc.write32(pv2 + 0x24, PV.PV_INT_VFP_START);
    try std.testing.expect(!soc.gic.spiActive(PV.PV2_IRQ_ID));

    // Then each frame raises the line, and the handler's acknowledge lowers it again. The line is
    // level-sensitive, so one that stayed up would be a storm rather than a frame.
    soc.triggerVblank();
    try std.testing.expect(soc.gic.spiActive(PV.PV2_IRQ_ID));
    soc.write32(pv2 + 0x28, PV.PV_INT_VFP_START);
    try std.testing.expect(!soc.gic.spiActive(PV.PV2_IRQ_ID));

    // The other sockets' pixelvalves are quiet all the while, each on its own line
    try std.testing.expect(!soc.gic.spiActive(PV.PV0_IRQ_ID));
    try std.testing.expect(!soc.gic.spiActive(PV.PV1_IRQ_ID));
    try std.testing.expect(!soc.gic.spiActive(PV.PV3_IRQ_ID));

    // A pixelvalve nothing has started scans nothing, so no frame of its ever ends
    soc.write32(pv4 + 0x28, PV.PV_INT_VFP_START);
    soc.write32(pv4 + 0x24, PV.PV_INT_VFP_START);
    soc.triggerVblank();
    try std.testing.expect(!soc.gic.spiActive(PV.PV1_IRQ_ID));

    // Started, it reports on the line it shares with pixelvalve 1, which is itself still quiet
    soc.write32(pv4 + 0x00, PV.PV_CONTROL_EN);
    soc.write32(pv4 + 0x04, PV.PV_VCONTROL_VIDEN);
    soc.write32(pv4 + 0x28, PV.PV_INT_VFP_START);
    soc.triggerVblank();
    try std.testing.expect(soc.gic.spiActive(PV.PV1_IRQ_ID));
    try std.testing.expectEqual(@as(u32, 0), soc.pv1.inten);
}

test "a Pi 4 guest takes a GIC interrupt and acknowledges it on its own core" {
    const arm1176 = @import("../cpu/arm1176.zig");
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 256 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;
    const timer_ppi: u32 = 30; // CNTPNS, the one Linux ticks on

    // Where the handler leaves what it read, and the two addresses it is handed
    const result_addr: u32 = 0x8000;

    // A guest that unmasks IRQs and waits, with a handler that acknowledges through the GIC.
    // `msr daifclr, #2` then spin; the vector loads GICC_IAR, stores it, writes GICC_EOIR.
    const entry: u64 = 0x1000;
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0xd50342ff, .little); // msr daifclr, #2
    std.mem.writeInt(u32, ram[0x1004..0x1008], 0x14000000, .little); // b .

    // IRQ vector: EL2h with SPx puts it at vbar + 0x200 + 0x080
    const vbar: u64 = 0x2000;
    const vec: usize = @intCast(vbar + 0x280);
    std.mem.writeInt(u32, ram[vec..][0..4], 0xb9400001, .little); // ldr w1, [x0]  (GICC_IAR)
    std.mem.writeInt(u32, ram[vec + 4 ..][0..4], 0xb9000041, .little); // str w1, [x2] (result)
    std.mem.writeInt(u32, ram[vec + 8 ..][0..4], 0xb9000061, .little); // str w1, [x3] (GICC_EOIR)
    std.mem.writeInt(u32, ram[vec + 12 ..][0..4], 0x14000000, .little); // b .

    const Cpu = arm1176.Arm1176(Bcm2835);
    var cpu: Cpu = .{};
    cpu.initReset64(entry, 0);
    cpu.mmu.vbar_el2 = vbar;
    cpu.x[0] = gicc + 0x00c; // GICC_IAR
    cpu.x[2] = result_addr;
    cpu.x[3] = gicc + 0x010; // GICC_EOIR

    // Bring the GIC up the way a kernel does, and let the timer PPI through
    soc.write32(gicd + 0x000, 1); // GICD_CTLR enable
    soc.write32(gicc + 0x004, 0xf0); // GICC_PMR, priority low enough to pass
    soc.write32(gicc + 0x000, 1); // GICC_CTLR enable
    soc.write32(gicd + 0x100, @as(u32, 1) << @intCast(timer_ppi)); // GICD_ISENABLER0

    // Nothing is pending yet, so the guest should just be spinning with IRQs unmasked
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
    _ = cpu.runSteps(&soc, 8);
    try std.testing.expectEqual(@as(u64, 0x1004), cpu.pc64);
    try std.testing.expect((cpu.pstate & 0x80) == 0);

    // The generic timer fires: CNTPNS is line 1 of the four the MMU tracks
    soc.setCoreTimerLines(0, 0b0010);
    try std.testing.expect(soc.hasPendingIrqForCore(0));

    // Now the guest should vector, acknowledge, and find the timer's own ID
    _ = cpu.runSteps(&soc, 64);
    try std.testing.expectEqual(@as(u64, vbar + 0x28c), cpu.pc64); // reached the handler's spin
    try std.testing.expectEqual(@as(u32, timer_ppi), std.mem.readInt(u32, ram[result_addr..][0..4], .little));

    // The handler ended the interrupt but left the timer asserting, and a level interrupt
    // whose source is still high comes straight back — which is what a kernel clearing the
    // timer before its EOI is avoiding.
    try std.testing.expect(soc.hasPendingIrqForCore(0));

    // Once the timer stops asserting it goes quiet, and the next acknowledge is spurious
    soc.setCoreTimerLines(0, 0);
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
    try std.testing.expectEqual(gic_mod.Gic400.SPURIOUS, soc.read32(gicc + 0x00c));
}

test "a guest acknowledges on the core it is running on, not on core 0" {
    const arm1176 = @import("../cpu/arm1176.zig");
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;

    // Bring up core 1's interface and its timer PPI. Both are banked, so they are written
    // as core 1 rather than as whoever asked last.
    soc.write32(gicd + 0x000, 1);
    soc.write32Core(gicc + 0x004, 0xf0, 1);
    soc.write32Core(gicc + 0x000, 1, 1);
    soc.write32Core(gicd + 0x100, @as(u32, 1) << 30, 1);

    // Core 1's timer fires and core 0's does not
    soc.setCoreTimerLines(1, 0b0010);
    try std.testing.expect(soc.hasPendingIrqForCore(1));
    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // A guest on core 1 reads GICC_IAR with interrupts masked: one load, nothing else
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0xb9400001, .little); // ldr w1, [x0]
    std.mem.writeInt(u32, ram[0x1004..0x1008], 0x14000000, .little); // b .

    const Cpu = arm1176.Arm1176(Bcm2835);
    var cpu: Cpu = .{};
    cpu.initReset64(0x1000, 0);
    cpu.mmu.core_id = 1;
    cpu.x[0] = gicc + 0x00c;

    // Leave the chip pointed at core 0, so that reading core 1's interface is the guest's
    // own doing and not a leftover from the setting-up above
    _ = soc.read32Core(gicc + 0x004, 0);

    _ = cpu.runSteps(&soc, 4);

    // Core 1 gets its own timer, where reading core 0's interface would have found nothing.
    // Before the core travelled with the access every core drove core 0's.
    try std.testing.expectEqual(@as(u64, 30), cpu.x[1]);
    try std.testing.expect(!soc.hasPendingIrqForCore(1)); // active on core 1 now
}

test "a Pi 4 core rings another core through the GIC and that core takes it" {
    const arm1176 = @import("../cpu/arm1176.zig");
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 256 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;
    const sgi: u32 = 3; // one of the IDs Linux rings between cores with
    const result_addr: u32 = 0x8000;

    soc.write32(gicd + 0x000, 1); // GICD_CTLR

    // Core 1 is listening: its own interface up and that SGI enabled, both banked to it
    soc.write32Core(gicc + 0x004, 0xf0, 1);
    soc.write32Core(gicc + 0x000, 1, 1);
    soc.write32Core(gicd + 0x100, @as(u32, 1) << @intCast(sgi), 1);

    // Core 0's guest: one store to GICD_SGIR naming core 1, then spin
    std.mem.writeInt(u32, ram[0x1000..0x1004], 0xb9000001, .little); // str w1, [x0]
    std.mem.writeInt(u32, ram[0x1004..0x1008], 0x14000000, .little); // b .

    // Core 1's guest: spin with interrupts open; its vector acknowledges and records
    std.mem.writeInt(u32, ram[0x3000..0x3004], 0xd50342ff, .little); // msr daifclr, #2
    std.mem.writeInt(u32, ram[0x3004..0x3008], 0x14000000, .little); // b .
    const vbar1: u64 = 0x4000;
    const vec: usize = @intCast(vbar1 + 0x280);
    std.mem.writeInt(u32, ram[vec..][0..4], 0xb9400001, .little); // ldr w1, [x0]  (GICC_IAR)
    std.mem.writeInt(u32, ram[vec + 4 ..][0..4], 0xb9000041, .little); // str w1, [x2]
    std.mem.writeInt(u32, ram[vec + 8 ..][0..4], 0xb9000061, .little); // str w1, [x3]  (EOIR)
    std.mem.writeInt(u32, ram[vec + 12 ..][0..4], 0x14000000, .little); // b .

    const Cpu = arm1176.Arm1176(Bcm2835);
    var cpu0: Cpu = .{};
    cpu0.initReset64(0x1000, 0);
    cpu0.x[0] = gicd + 0xf00; // GICD_SGIR
    cpu0.x[1] = (@as(u64, 0b0010) << 16) | sgi; // target list: core 1 alone, filter 0

    var cpu1: Cpu = .{};
    cpu1.initReset64(0x3000, 0);
    cpu1.mmu.core_id = 1;
    cpu1.mmu.vbar_el2 = vbar1;
    cpu1.x[0] = gicc + 0x00c;
    cpu1.x[2] = result_addr;
    cpu1.x[3] = gicc + 0x010;

    // Core 1 is waiting and nothing has rung yet
    _ = cpu1.runSteps(&soc, 8);
    try std.testing.expect(!soc.hasPendingIrqForCore(1));
    try std.testing.expectEqual(@as(u64, 0x3004), cpu1.pc64);

    // Core 0 rings it
    _ = cpu0.runSteps(&soc, 4);
    try std.testing.expect(soc.hasPendingIrqForCore(1));
    try std.testing.expect(!soc.hasPendingIrqForCore(0)); // and not itself

    // Core 1 wakes into its handler and acknowledges its own doorbell
    _ = cpu1.runSteps(&soc, 64);
    try std.testing.expectEqual(sgi, std.mem.readInt(u32, ram[result_addr..][0..4], .little));

    // An SGI is edge-like: once taken and ended it does not come back on its own
    try std.testing.expect(!soc.hasPendingIrqForCore(1));
}

test "a peripheral's interrupt reaches the GIC off its own register write, with no help" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 256 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var disk: [2048]u8 = @splat(0);
    var soc = Bcm2835.init(ram, 1920, 1080);
    soc.setSoc(.bcm2711);
    soc.sdhost.attachMutableSlice(&disk);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;
    const id: u32 = 158; // EMMC2, `GIC_SPI 126`

    soc.write32(gicd + 0x000, 1);
    soc.write32(gicc + 0x000, 1);
    soc.write32(gicc + 0x004, 0xf0);
    soc.write32(gicd + 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    // ITARGETSR is a byte per ID, so ID 158 is the third byte of the word at 0x89c
    soc.write32(gicd + 0x800 + (id & ~@as(u32, 3)), @as(u32, 0x01) << @intCast((id % 4) * 8));

    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // A card command and nothing else. Deliberately no `updateIrqs` anywhere in this test:
    // a guest never calls it, it only writes registers, and the bank refresh that a write
    // does on its way through is the one chance the GIC gets to hear about the line.
    const emmc2 = Bcm2835.BCM2711_PERIPH_PHYS + 0x340000;
    soc.write32(emmc2 + 0x34, 0xffffffff); // INT_ENABLE
    soc.write32(emmc2 + 0x38, 0xffffffff); // SIGNAL_ENABLE
    soc.write32(emmc2 + 0x04, (1 << 16) | 512);
    soc.write32(emmc2 + 0x08, 1);
    soc.write32(emmc2 + 0x0c, (17 << 24) | (0x3a << 16) | 0x0010); // CMD17

    try std.testing.expect(soc.emmc2.irqPending());
    try std.testing.expect(soc.hasPendingIrqForCore(0));
    try std.testing.expect(!soc.hasPendingIrqForCore(1)); // only where it was pointed
    try std.testing.expectEqual(id, soc.read32Core(gicc + 0x00c, 0));
}

test "a byte written to an interrupt's target leaves the three beside it alone" {
    // Linux gives an interrupt its affinity with a single byte stored to its own target, and the
    // GIC's targets are a byte to an interrupt for that reason. Taken as a write of the whole
    // word, such a store cleared the other three interrupts in it, leaving the GIC nowhere to
    // deliver them: a Pi 4's firmware mailbox raised its line and was never answered.
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 2 * 1024 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    const dist = gic_mod.Gic400.DIST_BASE;
    const cpu = gic_mod.Gic400.CPU_BASE;
    soc.write32(dist + 0x000, 1); // the distributor
    soc.write32(cpu + 0x000, 1); // this core's interface
    soc.write32(cpu + 0x004, 0xf0); // and a mask that lets every priority through
    soc.write32(dist + 0x400 + 64, 0xa0a0a0a0); // 64..67 at a priority the mask passes
    soc.write32(dist + 0x100 + (65 / 32) * 4, @as(u32, 1) << (65 % 32)); // the mailbox's line, on

    // The kernel's own opening move: every interrupt in the word to core 0
    soc.write32(dist + 0x800 + 64, 0x0101_0101);
    try std.testing.expectEqual(@as(u8, 1), soc.gic.targets[65]);

    // Then one byte, to 65's target alone
    soc.write8(dist + 0x800 + 65, 1);
    for (64..68) |id| try std.testing.expectEqual(@as(u8, 1), soc.gic.targets[id]);

    // A byte goes to the interrupt it is addressed to and to no other
    soc.write8(dist + 0x800 + 66, 2);
    try std.testing.expectEqual(@as(u8, 2), soc.gic.targets[66]);
    try std.testing.expectEqual(@as(u8, 1), soc.gic.targets[65]);
    try std.testing.expectEqual(@as(u8, 1), soc.gic.targets[67]);

    // And with a core to deliver it to, the line reaches one
    soc.gic.setSpi(65, true);
    try std.testing.expect(soc.gic.pendingForCore(0));
}

test "a Pi 4's VideoCore doorbell reaches the GIC, so VCHIQ hears an answer" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);

    const gicd = Bcm2835.BCM2711_LOCAL_PHYS + 0x41000;
    const gicc = Bcm2835.BCM2711_LOCAL_PHYS + 0x42000;
    const id: u32 = 66; // the doorbell, `GIC_SPI 34`

    soc.write32(gicd + 0x000, 1);
    soc.write32(gicc + 0x000, 1);
    soc.write32(gicc + 0x004, 0xf0);
    soc.write32(gicd + 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    soc.write32(gicd + 0x800 + (id & ~@as(u32, 3)), @as(u32, 0x01) << @intCast((id % 4) * 8));
    try std.testing.expect(!soc.hasPendingIrqForCore(0));

    // The VideoCore rings the doorbell to say it has put a message in a slot. On a VideoCore IV
    // this is bit 2 of the legacy controller's basic bank; a BCM2711 gives it a line of the GIC
    // as well, and a driver that waits for the answer to its first message waits for this.
    soc.vchiq.bell0_active = true;
    soc.updateIrqsBank0();
    try std.testing.expect(soc.hasPendingIrqForCore(0));
    try std.testing.expectEqual(id, soc.read32Core(gicc + 0x00c, 0));

    // Reading BELL0 is what takes the message, and the line drops with it
    try std.testing.expectEqual(audio_mod.Vchiq.ARM_DS_ACTIVE, soc.read32(0xfe00b840));
    soc.updateIrqsBank0();
    try std.testing.expect(!soc.hasPendingIrqForCore(0));
}

test "Bcm2835 PCI configuration space takes a write narrower than a word" {
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);
    soc.setBoardRam(1024 * 1024 * 1024, 64 * 1024 * 1024);

    // The bridge's bus numbers: primary 0, secondary 1, subordinate 1, as Linux first writes them.
    const bus_numbers = pcie_mod.Pcie.BASE_ADDR + 0x18;
    soc.write32(bus_numbers, 0x0001_0100);

    // Linux then writes the subordinate bus on its own, a byte at a time, once it knows where the
    // bus ends. Taken as a whole word that would wipe the secondary bus, and every access to the
    // device behind the bridge would read back as nothing at all.
    soc.write8(bus_numbers + 2, 1);
    try std.testing.expectEqual(@as(u32, 0x0001_0100), soc.read32(bus_numbers));

    // A halfword lands in its own half, which is how a command register is written.
    soc.write16(bus_numbers + 2, 0x0002);
    try std.testing.expectEqual(@as(u32, 0x0002_0100), soc.read32(bus_numbers));

    // The chip's own registers around that space are words, as every other peripheral's are.
    const sw_init = pcie_mod.Pcie.BASE_ADDR + 0x9210;
    soc.write32(sw_init, 3);
    soc.write8(sw_init, 0);
    try std.testing.expectEqual(@as(u32, 0), soc.read32(sw_init));
}

test "Bcm2835 reports a Pi 4's temperature through the AVS monitor" {
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);
    var soc = Bcm2835.init(ram, 1280, 720);
    soc.setSoc(.bcm2711);
    soc.setBoardRam(1024 * 1024 * 1024, 64 * 1024 * 1024);

    const status = soc.read32(pm_mod.AvsMonitor.BASE_ADDR + pm_mod.AvsMonitor.RO_TEMP_STATUS);

    // Linux reads this one register, through a syscon, and answers every read with an error while
    // neither of these bits is set. The thermal zone then disables itself for the rest of the run.
    try std.testing.expect(status & ((1 << 16) | (1 << 10)) != 0);

    // The temperature it works out of the code, with the coefficients the Pi 4's own device tree
    // gives the zone. It has to be the board's own, the same one its earlier chips report.
    const temp_mc = -487 * @as(i32, @intCast(status & 0x3ff)) + 410_040;
    try std.testing.expect(@abs(temp_mc - 42_000) <= 500);

    // Nothing a guest writes at the monitor changes what it says: the temperature is the board's.
    const at = pm_mod.AvsMonitor.BASE_ADDR + pm_mod.AvsMonitor.RO_TEMP_STATUS;
    soc.write32(at, 0x1234_5678);
    try std.testing.expectEqual(status, soc.read32(at));

    // And it is a BCM2711's way of asking. An earlier board has a thermal sensor among its
    // peripherals instead and nothing of it out here on the SCB bus, so for one the address is
    // only memory, and what is written there is what comes back.
    var zero = Bcm2835.init(ram, 1280, 720);
    zero.setSoc(.bcm2835);
    zero.setBoardRam(512 * 1024 * 1024, 64 * 1024 * 1024);
    zero.write32(at, 0x1234_5678);
    try std.testing.expectEqual(@as(u32, 0x1234_5678), zero.read32(at));
}

test "Bcm2835 reports a temperature its own chip's coefficients read back" {
    const ram = try std.heap.page_allocator.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer std.heap.page_allocator.free(ram);

    // Each chip's thermal zone reads the sensor's code against the offset its own device tree
    // gives: `<(-538) 407000>` for a BCM2835 and `<(-538) 412000>` for a BCM2837. The code has to
    // be worked out against the same one, or the board is reported five degrees out.
    for ([_]struct { kind: Bcm2835.SocKind, offset: i32 }{
        .{ .kind = .bcm2835, .offset = 407_000 },
        .{ .kind = .bcm2837, .offset = 412_000 },
    }) |chip| {
        var soc = Bcm2835.init(ram, 1280, 720);
        soc.setSoc(chip.kind);
        soc.setBoardRam(512 * 1024 * 1024, 64 * 1024 * 1024);

        const status = soc.read32(pm_mod.Thermal.BASE_ADDR + 0x04);
        try std.testing.expect(status & (1 << 10) != 0);
        const temp_mc = chip.offset - 538 * @as(i32, @intCast(status & 0x3ff));
        try std.testing.expect(@abs(temp_mc - 42_000) <= 538);
    }
}

test "a UART's TX pin carries its frames while the lines are followed, and idles high otherwise" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.aux_uart.stdout_enabled = false;

    // What the window is shown, which is where a pin's idle level is filled in
    const trace = try gpa.create(@import("../ui/signal_trace.zig").SignalTrace);
    defer gpa.destroy(trace);
    trace.* = .{};
    soc.gpio.trace = trace;
    soc.gpio.clock_us = &soc.timer.counter;

    // GPIO14 to ALT5, which is where the mini UART's TX reaches the header
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x04, 2 << 12); // GPFSEL1
    try std.testing.expectEqual(gpio_mod.Gpio.Function.alt5, soc.gpio.getPinFunction(14));
    var buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("UART1 TX", soc.gpio.roleOf(14).name(&buf));
    const tx = @as(u64, 1) << 14;

    // Nothing is watching the pins: the chip does not drive it, and the window is shown the
    // idle line a wire with nothing going out on it sits at
    soc.aux_uart.write32(0x40, 'A');
    soc.advancePins();
    try std.testing.expectEqual(@as(u64, 0), soc.gpio.alt_mask & tx);
    try std.testing.expect(trace.at(0).levels & tx != 0);
    try std.testing.expect(trace.at(0).defined & tx != 0);

    // Watching them, the chip drives it, and the frame's start bit takes it low
    soc.follow_lines = true;
    soc.aux_uart.write32(0x40, 'A');
    soc.advancePins();
    try std.testing.expect(soc.gpio.alt_mask & tx != 0);
    try std.testing.expectEqual(@as(u64, 0), trace.at(0).levels & tx);

    // The byte's eight bits go by least first, and the pin is back at idle after the stop bit.
    // (A bit is 8.672 us and the board's clock counts whole microseconds, so each is sampled at
    // the microsecond nearest its middle, as a receiver samples it.)
    const bit_ns = soc.aux_uart.tx_line.bit_ns;
    const want = [_]bool{ false, true, false, false, false, false, false, true, false, true };
    for (want, 0..) |level, k| {
        soc.timer.counter = (k * bit_ns + bit_ns / 2) / 1000;
        soc.advancePins();
        try std.testing.expectEqual(level, trace.at(soc.timer.counter).levels & tx != 0);
    }
    soc.timer.counter = want.len * bit_ns / 1000 + 1;
    soc.advancePins();
    try std.testing.expect(trace.at(soc.timer.counter).levels & tx != 0);
    try std.testing.expect(!soc.aux_uart.tx_line.busy());

    // And a core asleep is woken for the next bit rather than sleeping through the frame
    soc.aux_uart.write32(0x40, 'B');
    soc.advancePins();
    try std.testing.expect(soc.usUntilPinEdge(1000) <= bit_ns / 1000 + 1);
}

/// A device on SPI0 that answers every frame with what it was sent, for the pin tests: a frame
/// only reaches the chip to be laid out when something is listening on the bus.
const SpiEcho = struct {
    pub fn spiSelect(_: *SpiEcho, _: bool) void {}
    pub fn spiTransfer(_: *SpiEcho, out: u16, _: u5) u16 {
        return out;
    }
};

test "SPI0 lays a frame on its pins, and holds its chip select for the transfer" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    const trace = try gpa.create(@import("../ui/signal_trace.zig").SignalTrace);
    defer gpa.destroy(trace);
    trace.* = .{};
    soc.gpio.trace = trace;
    soc.gpio.clock_us = &soc.timer.counter;
    soc.follow_lines = true;
    var echo: SpiEcho = .{};
    try soc.attachSpi(@import("../devices/spi_bus.zig").Device.of(SpiEcho, &echo), 0, null);

    // GPIO7 to GPIO11 to ALT0, which is where SPI0 reaches the header
    const g = gpio_mod.Gpio.BASE_ADDR;
    soc.write32(g + 0x00, (4 << 21) | (4 << 24) | (4 << 27)); // GPFSEL0: CE1, CE0, MISO
    soc.write32(g + 0x04, 4 | (4 << 3)); // GPFSEL1: MOSI, SCK
    var buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("SPI0 SCK", soc.gpio.roleOf(11).name(&buf));
    const sck = @as(u64, 1) << 11;
    const mosi = @as(u64, 1) << 10;
    const ce0 = @as(u64, 1) << 8;

    // A 61 kHz clock, whose half period the board's microseconds can tell apart
    const base = spi_mod.Spi0.BASE_ADDR;
    soc.write32(base + spi_mod.Spi0.REG_CLK, 4096);
    // Its half period in nanoseconds, which is not a whole number of microseconds: sampling by
    // microsecond alone would drift off the bits by the end of the frame
    const half_ns = 4096 * 1_000_000_000 / (2 * 250_000_000);

    // Idle, with no transfer active, the chip select sits high
    soc.advancePins();
    try std.testing.expect(trace.at(0).levels & ce0 != 0);

    // A transfer starts and 0xb2 goes out, most significant bit first. (Read the other way
    // about it would be 0x4d, so which end of the frame goes first is told apart here; 0xa5 and
    // the other palindromes could not tell.)
    soc.write32(base + spi_mod.Spi0.REG_CS, spi_mod.Spi0.CS_TA);
    soc.advancePins();
    try std.testing.expectEqual(@as(u64, 0), trace.at(0).levels & ce0);
    soc.write32(base + spi_mod.Spi0.REG_FIFO, 0xb2);

    const want = [8]bool{ true, false, true, true, false, false, true, false };
    for (want, 0..) |bit, k| {
        // The bit is on MOSI before the clock's edge, and held across it
        soc.timer.counter = (2 * k * half_ns + half_ns / 2) / 1000;
        soc.advancePins();
        try std.testing.expectEqual(@as(u64, 0), trace.at(soc.timer.counter).levels & sck);
        try std.testing.expectEqual(bit, trace.at(soc.timer.counter).levels & mosi != 0);
        soc.timer.counter = ((2 * k + 1) * half_ns + half_ns / 2) / 1000;
        soc.advancePins();
        try std.testing.expect(trace.at(soc.timer.counter).levels & sck != 0);
        try std.testing.expectEqual(bit, trace.at(soc.timer.counter).levels & mosi != 0);
    }

    // The clock is back at its idle level once the frame has gone by
    soc.timer.counter = 16 * half_ns / 1000 + 1;
    soc.advancePins();
    try std.testing.expectEqual(@as(u64, 0), trace.at(soc.timer.counter).levels & sck);

    // And the chip select goes back up when the transfer ends
    soc.write32(base + spi_mod.Spi0.REG_CS, 0);
    soc.advancePins();
    try std.testing.expect(trace.at(soc.timer.counter).levels & ce0 != 0);
}

test "SPI0 draws no waveform for a clock the board's microseconds cannot tell apart" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.follow_lines = true;
    var echo: SpiEcho = .{};
    try soc.attachSpi(@import("../devices/spi_bus.zig").Device.of(SpiEcho, &echo), 0, null);
    const g = gpio_mod.Gpio.BASE_ADDR;
    soc.write32(g + 0x00, (4 << 21) | (4 << 24) | (4 << 27));
    soc.write32(g + 0x04, 4 | (4 << 3));

    // 31 MHz, as a display is driven: a half period of 16 ns, far inside one microsecond
    const base = spi_mod.Spi0.BASE_ADDR;
    soc.write32(base + spi_mod.Spi0.REG_CLK, 8);
    soc.write32(base + spi_mod.Spi0.REG_CS, spi_mod.Spi0.CS_TA);
    soc.write32(base + spi_mod.Spi0.REG_FIFO, 0xb2);
    try std.testing.expect(!soc.spi0_wave.busy());

    // Slow it to 61 kHz and the same byte is laid out
    soc.write32(base + spi_mod.Spi0.REG_CLK, 4096);
    soc.write32(base + spi_mod.Spi0.REG_FIFO, 0xb2);
    try std.testing.expect(soc.spi0_wave.busy());
}

test "an I2C transfer is laid out on its pins: a START, the address, and the ACK" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    const trace = try gpa.create(@import("../ui/signal_trace.zig").SignalTrace);
    defer gpa.destroy(trace);
    trace.* = .{};
    soc.gpio.trace = trace;
    soc.gpio.clock_us = &soc.timer.counter;
    soc.follow_lines = true;
    soc.setBmp280(true); // a sensor at 0x76 on I2C1, as it is wired on the header

    // GPIO2 and GPIO3 to ALT0, which is where I2C1 reaches the header
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x00, (4 << 6) | (4 << 9)); // GPFSEL0
    var buf: [16]u8 = undefined;
    try std.testing.expectEqualStrings("I2C1 SDA", soc.gpio.roleOf(2).name(&buf));
    try std.testing.expectEqualStrings("I2C1 SCL", soc.gpio.roleOf(3).name(&buf));
    const sda = @as(u64, 1) << 2;
    const scl = @as(u64, 1) << 3;

    // The divisor it comes out of reset with, which makes the bus 100 kHz: a 5 us clock half
    const base = i2c_mod.BscController.BSC1_BASE;
    const half_ns: u64 = 5000;
    try std.testing.expectEqual(half_ns, @as(u64, 1500) * 1_000_000_000 / (2 * Bcm2835.BSC_CLOCK_HZ));

    // A one-byte write to the sensor
    soc.advancePins();
    soc.write32(base + 0x0c, 0x76);
    soc.write32(base + 0x08, 1);
    soc.write32(base + 0x00, i2c_mod.BscController.C_I2CEN | i2c_mod.BscController.C_ST);

    const at = struct {
        fn levels(s: *Bcm2835, t: *const @import("../ui/signal_trace.zig").SignalTrace, ns: u64) u64 {
            s.timer.counter = ns / 1000;
            s.advancePins();
            return t.at(s.timer.counter).levels;
        }
    }.levels;

    // The bus is idle with both lines high, then SDA falls under a high clock: the START
    // (SDA falls half a clock in, at 2.5 us, so the three quarter point is the microsecond
    // that first shows it down)
    try std.testing.expectEqual(scl | sda, at(&soc, trace, 0) & (scl | sda));
    try std.testing.expectEqual(scl, at(&soc, trace, 3 * half_ns / 4) & (scl | sda));
    try std.testing.expectEqual(@as(u64, 0), at(&soc, trace, half_ns) & (scl | sda));

    // Then 0xec: the address 0x76 with a low bit saying it is being written to, most
    // significant bit first, each bit held across the clock's high half
    const addr_at = 2 * half_ns;
    const want = [8]bool{ true, true, true, false, true, true, false, false };
    for (want, 0..) |bit, k| {
        const low = at(&soc, trace, addr_at + 2 * k * half_ns + half_ns / 2);
        try std.testing.expectEqual(@as(u64, 0), low & scl);
        try std.testing.expectEqual(bit, low & sda != 0);
        const high = at(&soc, trace, addr_at + (2 * k + 1) * half_ns + half_ns / 2);
        try std.testing.expect(high & scl != 0);
        try std.testing.expectEqual(bit, high & sda != 0);
    }

    // And the sensor pulls SDA down for the ninth bit to say it is there
    const ack_at = addr_at + 16 * half_ns;
    try std.testing.expectEqual(@as(u64, 0), at(&soc, trace, ack_at + half_ns / 2) & sda);
}

test "a bus too fast for the board's microseconds is left alone rather than drawn wrong" {
    const gpa = std.testing.allocator;
    const ram = try gpa.alloc(u8, 64 * 1024);
    defer gpa.free(ram);
    @memset(ram, 0);

    var soc = Bcm2835.init(ram, 1280, 720);
    soc.follow_lines = true;
    soc.setBmp280(true);
    soc.write32(gpio_mod.Gpio.BASE_ADDR + 0x00, (4 << 6) | (4 << 9));
    soc.advancePins(); // which is where a bus is given somewhere to tell what it puts on its wire
    const base = i2c_mod.BscController.BSC1_BASE;

    // 1 MHz, which is a 500 ns clock half: inside the microsecond the pins are recorded at
    soc.write32(base + 0x14, 150);
    soc.write32(base + 0x0c, 0x76);
    soc.write32(base + 0x08, 1);
    soc.write32(base + 0x00, i2c_mod.BscController.C_I2CEN | i2c_mod.BscController.C_ST);
    try std.testing.expect(!soc.i2c_wave[1].busy());

    // Back at 100 kHz the same transfer is laid out
    soc.write32(base + 0x14, 1500);
    soc.write32(base + 0x00, i2c_mod.BscController.C_I2CEN | i2c_mod.BscController.C_ST);
    try std.testing.expect(soc.i2c_wave[1].busy());
}
