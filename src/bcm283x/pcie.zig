//! Broadcom BCM2711 PCI Express root complex (`brcm,bcm2711-pcie`), the single-lane link a Pi 4
//! Model B reaches its USB controller over. It is the only PCIe on any Raspberry Pi FauxPi models,
//! and on that board the only thing behind it is the VL805 xHCI: every USB-A socket hangs off that
//! chip, so without this there is no path from a guest to a keyboard or a mouse at all.
//!
//! The window is one block of controller registers with the root port's own PCI configuration
//! space at the front of it. Three groups matter to the driver:
//!
//!   * `0x0000..0x0fff` is that configuration space, read and written as an ECAM region: the type 1
//!     header a bridge has, and above it the capability list ending in the PCI Express capability
//!     at `0x00ac` whose link status says what the link came up as. Broadcom also puts registers
//!     of its own in the same page -- the class code at `0x043c`, the link capability at `0x04dc`
//!     -- which the driver writes before it lets Linux enumerate anything.
//!   * `0x4000..0x45ff` is the `MISC` block: reset and status, the outbound windows that give a
//!     CPU address to each PCI one, the inbound windows that let the device reach SDRAM, and the
//!     two interrupt blocks.
//!   * `0x8000`, `0x9000` and `0x9210` are how everything downstream is reached: a configuration
//!     access to another bus writes the bus, device and function to the index register and then
//!     reads or writes the data window, and the register at `0x9210` holds the two resets -- the
//!     bridge's own, and `PERST#` on the link.
//!
//! What is modelled is what the driver touches on its way to a working link: the resets, the
//! MDIO bus it asks for spread spectrum over, the status register it polls for the link, the
//! windows, and configuration space for the root port and for the one endpoint. The link comes up
//! the moment `PERST#` is released, since there is no device to negotiate with and nothing here
//! takes time; a guest therefore never sees the retrain or the 100 ms wait a real one does.
//!
//! Not modelled: MSI (the endpoint advertises none, so Linux uses the legacy interrupt the device
//! tree's `interrupt-map` gives it), the statistics counters, the LTSSM history, and the
//! link-speed and width controls, which accept what is written and report the link as it always
//! was. A second device, a switch, or a hot-plug event are all outside what a Pi 4 can do: the
//! VL805 is soldered to the board.

const std = @import("std");

pub const Pcie = struct {
    /// `bcm2711.dtsi` maps the bus's `0x7d500000` here, and the `reg` is `0x9310` long, so the
    /// window runs to the end of the page that address falls in.
    pub const BASE_ADDR: u32 = 0xfd50_0000;
    pub const SIZE: u32 = 0xa000;

    /// `GIC_SPI 143`, the first of the four the device tree's `interrupt-map` hands out, which it
    /// gives to `INTA` -- the only one a single-function endpoint can raise.
    pub const IRQ_ID_INTA: u32 = 32 + 143;

    // The root port's configuration space, and the Broadcom registers that share its page.
    const RC_CFG_SIZE = 0x1000;
    const CFG_VENDOR_SPECIFIC_REG1 = 0x0188;
    const CFG_PRIV1_ID_VAL3 = 0x043c;
    const CFG_PRIV1_LINK_CAPABILITY = 0x04dc;
    const CFG_PRIV1_ROOT_CAP = 0x04f8;

    /// Where the PCI Express capability structure sits in that space, as `BRCM_PCIE_CAP_REGS`.
    const EXP_CAP = 0x00ac;

    // The MDIO bus to the SerDes: an address register that takes a packet, and a data register
    // for each direction. A read is done when bit 31 of the read data is set, a write when bit 31
    // of the write data is clear, so the two idle states are opposites of one another.
    const DL_MDIO_ADDR = 0x1100;
    const DL_MDIO_WR_DATA = 0x1104;
    const DL_MDIO_RD_DATA = 0x1108;
    const MDIO_DONE: u32 = 1 << 31;
    const MDIO_DATA_MASK: u32 = 0x7fff_ffff;
    /// The one MDIO register whose value the driver acts on: spread spectrum locked, PLL locked.
    const SSC_STATUS_OFFSET = 0x1;
    const SSC_STATUS_READY: u32 = 0x400 | 0x800;

    const PL_REG_PHY_CTL_1 = 0x1804;
    const PL_PHY_CTL_15 = 0x184c;

    const MISC_CTRL = 0x4008;
    const MEM_WIN_LO_0 = 0x400c; // LO and HI alternate, eight bytes to a window
    const RC_BAR1_CONFIG_LO = 0x402c;
    const MSI_BAR_CONFIG_LO = 0x4044;
    const MSI_DATA_CONFIG = 0x404c;
    const RC_CONFIG_RETRY_TIMEOUT = 0x405c;
    const PCIE_CTRL = 0x4064;
    const PCIE_STATUS = 0x4068;
    const REVISION = 0x406c;
    const MEM_WIN_BASE_LIMIT_0 = 0x4070; // one word to a window
    const MEM_WIN_BASE_HI_0 = 0x4080; // BASE_HI and LIMIT_HI alternate
    const MISC_CTRL_1 = 0x40a0;
    const UBUS_CTRL = 0x40a4;
    const UBUS_TIMEOUT = 0x40a8;
    const UBUS_BAR1_CONFIG_REMAP = 0x40ac;
    const RC_BAR4_CONFIG_LO = 0x40d4;
    const UBUS_BAR4_CONFIG_REMAP = 0x410c;
    const HARD_DEBUG = 0x4204;
    const INTR2_CPU_BASE = 0x4300;
    const MSI_INTR2_BASE = 0x4500;
    const EXT_CFG_DATA = 0x8000;
    const EXT_CFG_INDEX = 0x9000;
    const RGR1_SW_INIT_1 = 0x9210;

    /// The revision the driver compares against `BRCM_PCIE_HW_REV_33` to decide how it drives the
    /// chip. A Pi 4's is that revision.
    const HW_REVISION: u32 = 0x0303;

    // `PCIE_STATUS`. The driver wants the port bit, or it decides the controller was strapped as
    // an endpoint and gives up; the other two are the link, which it polls for.
    const STATUS_PHYLINKUP: u32 = 1 << 4;
    const STATUS_DL_ACTIVE: u32 = 1 << 5;
    const STATUS_LINK_IN_L23: u32 = 1 << 6;
    const STATUS_PCIE_PORT: u32 = 1 << 7;

    // `RGR1_SW_INIT_1`: the two resets, `PERST#` on the link and the bridge's own.
    const SW_INIT_PERST: u32 = 1 << 0;
    const SW_INIT_GENERIC: u32 = 1 << 1;

    pub const NUM_OUT_WINS = 4;

    /// A run of CPU addresses, as the dispatch caches one.
    pub const CpuRange = struct { base: u32, end: u32 };

    /// How many 4 KiB pages of configuration space a bus has: 256 functions, one page each.
    const ECAM_BUS_STRIDE: u32 = 1 << 20;
    const ECAM_DEVFN_STRIDE: u32 = 1 << 12;

    /// The root port's own configuration space and the registers Broadcom puts in the same page,
    /// as words. Everything the driver writes there reads back, and the few offsets the header
    /// itself defines are answered from this with their fixed fields mixed in.
    rc_cfg: [RC_CFG_SIZE / 4]u32 = @splat(0),

    /// The one endpoint behind the link.
    vl805: Vl805 = .{},

    /// Which function a configuration access through the data window goes to, as the index
    /// register was last written: bus in bits 20 and up, device and function in bits 12 to 19.
    ext_cfg_index: u32 = 0,

    misc_ctrl: u32 = 0,
    misc_ctrl_1: u32 = 0,
    hard_debug: u32 = 0,
    pcie_ctrl: u32 = 0,
    sw_init: u32 = SW_INIT_PERST | SW_INIT_GENERIC,
    ubus_ctrl: u32 = 0,
    ubus_timeout: u32 = 0,
    ubus_bar1_remap: u32 = 0,
    ubus_bar4_remap: u32 = 0,
    retry_timeout: u32 = 0,
    phy_ctl_1: u32 = 0,
    phy_ctl_15: u32 = 0,

    /// The outbound windows, which say what PCI address a CPU one reaches. A window is in use
    /// once its base and limit say anything, and `cpuToPci` walks them.
    out_win: [NUM_OUT_WINS]OutWin = @splat(.{}),

    /// The inbound windows and the MSI one. Nothing reads back differently for them, so they are
    /// stored only so that a read returns what was written.
    rc_bar: [8]u32 = @splat(0),
    msi_bar: [2]u32 = @splat(0),
    msi_data: u32 = 0,

    /// The MDIO registers. `mdio_addr` holds the last packet; a read of `mdio_rd` answers from
    /// `mdio_regs` for the register that packet named.
    mdio_addr: u32 = 0,
    mdio_wr: u32 = 0,
    mdio_regs: [32]u32 = @splat(0),

    /// The two interrupt blocks, each a status and a mask. Nothing here raises either: the
    /// endpoint's interrupt is the legacy one, which goes straight to the GIC.
    intr2: IntrBlock = .{},
    msi_intr2: IntrBlock = .{},

    /// Whether the link is up. It comes up when `PERST#` is released and goes down when it is
    /// asserted again, with no time in between.
    link_up: bool = false,

    pub const OutWin = struct {
        lo: u32 = 0,
        hi: u32 = 0,
        base_limit: u32 = 0,
        base_hi: u32 = 0,
        limit_hi: u32 = 0,

        /// The CPU addresses this window covers, as `PCIE_MISC_CPU_2_PCIE_MEM_WIN0_BASE_LIMIT`
        /// and the two high registers spell them: a base and a limit in megabytes, which the
        /// limit's own meaning makes inclusive of the megabyte it names.
        fn cpuRange(self: OutWin) ?struct { base: u64, end: u64 } {
            const base_mb = self.base_limit & 0xfff0;
            const limit_mb = (self.base_limit >> 16) & 0xfff0;
            if (base_mb == 0 and limit_mb == 0 and self.base_hi == 0 and self.limit_hi == 0) return null;
            const base = (@as(u64, self.base_hi & 0xff) << 32) | (@as(u64, base_mb) << 16);
            const limit = (@as(u64, self.limit_hi & 0xff) << 32) | (@as(u64, limit_mb) << 16);
            if (limit < base) return null;
            return .{ .base = base, .end = limit + (1 << 20) };
        }

        /// Where this window's PCI addresses start, as the LO and HI pair say.
        fn pciBase(self: OutWin) u64 {
            return (@as(u64, self.hi) << 32) | (self.lo & 0xffff_fff0);
        }
    };

    /// One of the chip's two level-2 interrupt blocks: a status, a register that clears it, and a
    /// mask with its own set and clear.
    pub const IntrBlock = struct {
        status: u32 = 0,
        mask: u32 = 0xffff_ffff,

        const STATUS = 0x0;
        const CLR = 0x8;
        const MASK_SET = 0x10;
        const MASK_CLR = 0x14;

        fn read32(self: *const IntrBlock, offset: u32) u32 {
            return switch (offset) {
                STATUS => self.status,
                MASK_SET, MASK_CLR => self.mask,
                else => 0,
            };
        }

        fn write32(self: *IntrBlock, offset: u32, val: u32) void {
            switch (offset) {
                CLR => self.status &= ~val,
                MASK_SET => self.mask |= val,
                MASK_CLR => self.mask &= ~val,
                else => {},
            }
        }
    };

    pub fn init(self: *Pcie) void {
        self.* = .{};
        self.resetRootConfig();
        self.vl805.reset();
    }

    /// Puts the root port's configuration space back to what a chip out of reset reads: a type 1
    /// header with Broadcom's own identity, and the link capability saying one lane.
    fn resetRootConfig(self: *Pcie) void {
        self.rc_cfg = @splat(0);
        // A single lane, which is what a Pi 4 has, in the field the driver reads to find out.
        self.rc_cfg[CFG_PRIV1_LINK_CAPABILITY / 4] = 1 << 4;
    }

    /// Asserting `PERST#` drops the link and takes the endpoint back to its reset state, which is
    /// what a driver that re-probes expects to find; releasing it brings the link straight up.
    fn setPerst(self: *Pcie, asserted: bool) void {
        if (asserted == !self.link_up) return;
        self.link_up = !asserted;
        if (asserted) self.vl805.reset();
    }

    pub fn read32(self: *Pcie, offset: u32) u32 {
        if (offset < RC_CFG_SIZE) return self.readRootConfig(offset);
        if (offset -% EXT_CFG_DATA < 0x1000) return self.readDownstreamConfig(offset - EXT_CFG_DATA);
        if (offset -% INTR2_CPU_BASE < 0x20) return self.intr2.read32(offset - INTR2_CPU_BASE);
        if (offset -% MSI_INTR2_BASE < 0x20) return self.msi_intr2.read32(offset - MSI_INTR2_BASE);
        if (offset -% MEM_WIN_LO_0 < NUM_OUT_WINS * 8) {
            const i = offset - MEM_WIN_LO_0;
            return if ((i & 4) == 0) self.out_win[i / 8].lo else self.out_win[i / 8].hi;
        }
        if (offset -% MEM_WIN_BASE_LIMIT_0 < NUM_OUT_WINS * 4) {
            return self.out_win[(offset - MEM_WIN_BASE_LIMIT_0) / 4].base_limit;
        }
        if (offset -% MEM_WIN_BASE_HI_0 < NUM_OUT_WINS * 8) {
            const i = offset - MEM_WIN_BASE_HI_0;
            return if ((i & 4) == 0) self.out_win[i / 8].base_hi else self.out_win[i / 8].limit_hi;
        }
        if (offset -% RC_BAR1_CONFIG_LO < 8) return self.rc_bar[(offset - RC_BAR1_CONFIG_LO) / 4];
        if (offset -% RC_BAR4_CONFIG_LO < 8) return self.rc_bar[4 + (offset - RC_BAR4_CONFIG_LO) / 4];
        if (offset -% MSI_BAR_CONFIG_LO < 8) return self.msi_bar[(offset - MSI_BAR_CONFIG_LO) / 4];
        return switch (offset) {
            DL_MDIO_ADDR => self.mdio_addr,
            // A write is done when bit 31 is clear, which it always is here.
            DL_MDIO_WR_DATA => self.mdio_wr & MDIO_DATA_MASK,
            DL_MDIO_RD_DATA => MDIO_DONE | (self.mdioRead() & MDIO_DATA_MASK),
            PL_REG_PHY_CTL_1 => self.phy_ctl_1,
            PL_PHY_CTL_15 => self.phy_ctl_15,
            MISC_CTRL => self.misc_ctrl,
            MISC_CTRL_1 => self.misc_ctrl_1,
            UBUS_CTRL => self.ubus_ctrl,
            UBUS_TIMEOUT => self.ubus_timeout,
            UBUS_BAR1_CONFIG_REMAP => self.ubus_bar1_remap,
            UBUS_BAR4_CONFIG_REMAP => self.ubus_bar4_remap,
            RC_CONFIG_RETRY_TIMEOUT => self.retry_timeout,
            MSI_DATA_CONFIG => self.msi_data,
            PCIE_CTRL => self.pcie_ctrl,
            PCIE_STATUS => self.status(),
            REVISION => HW_REVISION,
            HARD_DEBUG => self.hard_debug,
            EXT_CFG_INDEX => self.ext_cfg_index,
            RGR1_SW_INIT_1 => self.sw_init,
            // The statistics counters and the LTSSM history, which nothing here counts.
            else => 0,
        };
    }

    pub fn write32(self: *Pcie, offset: u32, val: u32) void {
        if (offset < RC_CFG_SIZE) return self.writeRootConfig(offset, val);
        if (offset -% EXT_CFG_DATA < 0x1000) return self.writeDownstreamConfig(offset - EXT_CFG_DATA, val);
        if (offset -% INTR2_CPU_BASE < 0x20) return self.intr2.write32(offset - INTR2_CPU_BASE, val);
        if (offset -% MSI_INTR2_BASE < 0x20) return self.msi_intr2.write32(offset - MSI_INTR2_BASE, val);
        if (offset -% MEM_WIN_LO_0 < NUM_OUT_WINS * 8) {
            const i = offset - MEM_WIN_LO_0;
            if ((i & 4) == 0) {
                self.out_win[i / 8].lo = val;
            } else {
                self.out_win[i / 8].hi = val;
            }
            return;
        }
        if (offset -% MEM_WIN_BASE_LIMIT_0 < NUM_OUT_WINS * 4) {
            self.out_win[(offset - MEM_WIN_BASE_LIMIT_0) / 4].base_limit = val;
            return;
        }
        if (offset -% MEM_WIN_BASE_HI_0 < NUM_OUT_WINS * 8) {
            const i = offset - MEM_WIN_BASE_HI_0;
            if ((i & 4) == 0) {
                self.out_win[i / 8].base_hi = val;
            } else {
                self.out_win[i / 8].limit_hi = val;
            }
            return;
        }
        if (offset -% RC_BAR1_CONFIG_LO < 8) {
            self.rc_bar[(offset - RC_BAR1_CONFIG_LO) / 4] = val;
            return;
        }
        if (offset -% RC_BAR4_CONFIG_LO < 8) {
            self.rc_bar[4 + (offset - RC_BAR4_CONFIG_LO) / 4] = val;
            return;
        }
        if (offset -% MSI_BAR_CONFIG_LO < 8) {
            self.msi_bar[(offset - MSI_BAR_CONFIG_LO) / 4] = val;
            return;
        }
        switch (offset) {
            DL_MDIO_ADDR => self.mdio_addr = val,
            DL_MDIO_WR_DATA => self.mdioWrite(val),
            PL_REG_PHY_CTL_1 => self.phy_ctl_1 = val,
            PL_PHY_CTL_15 => self.phy_ctl_15 = val,
            MISC_CTRL => self.misc_ctrl = val,
            MISC_CTRL_1 => self.misc_ctrl_1 = val,
            UBUS_CTRL => self.ubus_ctrl = val,
            UBUS_TIMEOUT => self.ubus_timeout = val,
            UBUS_BAR1_CONFIG_REMAP => self.ubus_bar1_remap = val,
            UBUS_BAR4_CONFIG_REMAP => self.ubus_bar4_remap = val,
            RC_CONFIG_RETRY_TIMEOUT => self.retry_timeout = val,
            MSI_DATA_CONFIG => self.msi_data = val,
            PCIE_CTRL => self.pcie_ctrl = val,
            HARD_DEBUG => self.hard_debug = val,
            EXT_CFG_INDEX => self.ext_cfg_index = val,
            RGR1_SW_INIT_1 => {
                self.sw_init = val;
                self.setPerst(val & SW_INIT_PERST != 0);
            },
            else => {},
        }
    }

    fn status(self: *const Pcie) u32 {
        var val: u32 = STATUS_PCIE_PORT;
        if (self.link_up) val |= STATUS_PHYLINKUP | STATUS_DL_ACTIVE;
        if (self.pcie_ctrl & 1 != 0) val |= STATUS_LINK_IN_L23;
        return val;
    }

    /// The register the last MDIO packet named, which is all `mdio_addr`'s low bits are needed
    /// for: the only port there is is port 0.
    fn mdioRegad(self: *const Pcie) usize {
        return (self.mdio_addr & 0xffff) % self.mdio_regs.len;
    }

    fn mdioRead(self: *const Pcie) u32 {
        const regad = self.mdioRegad();
        // Spread spectrum is asked for over this bus and its status read back. Nothing here has a
        // PLL to lock, so the answer is that both locked; a driver told otherwise only logs it.
        if (regad == SSC_STATUS_OFFSET) return SSC_STATUS_READY;
        return self.mdio_regs[regad];
    }

    fn mdioWrite(self: *Pcie, val: u32) void {
        self.mdio_wr = val;
        self.mdio_regs[self.mdioRegad()] = val & MDIO_DATA_MASK;
    }

    // ---- Configuration space ----

    /// A configuration access to the root port itself, which is the front of this very window.
    /// The header's fixed fields are mixed into what has been written there, so that the driver's
    /// own writes to Broadcom's registers show up in the places Linux looks for them.
    fn readRootConfig(self: *const Pcie, offset: u32) u32 {
        const word = offset / 4;
        return switch (offset & ~@as(u32, 3)) {
            // Broadcom's own vendor and device, which is what a Pi 4 reports for its root port.
            0x00 => 0x2711_14e4,
            // The class code the driver puts in `PRIV1_ID_VAL3`, over a revision of 0, and the
            // header type: 1, for the bridge this is, or Linux never looks past it for a bus.
            0x08 => (self.rc_cfg[CFG_PRIV1_ID_VAL3 / 4] & 0x00ff_ffff) << 8,
            0x0c => 0x0001_0000,
            // The capability list, which holds only the PCI Express capability.
            0x34 => EXP_CAP,
            // No expansion ROM: the bridge carries none, and a host that found one writable here
            // would set a window aside for firmware that does not exist.
            0x38 => 0,
            EXP_CAP => (@as(u32, expFlags()) << 16) | 0x0010,
            // Link capability: what Broadcom's register says, which the driver has by then set
            // the lane count in, over 5 GT/s.
            EXP_CAP + 0x0c => (self.rc_cfg[CFG_PRIV1_LINK_CAPABILITY / 4] & ~@as(u32, 0xf)) | 2,
            // Link status: up, 5 GT/s, one lane.
            EXP_CAP + 0x10 => (@as(u32, 0x1012) << 16) | (self.rc_cfg[(EXP_CAP + 0x10) / 4] & 0xffff),
            else => self.rc_cfg[word],
        };
    }

    /// The PCI Express capability's flags: version 2, and a root port of a root complex.
    fn expFlags() u16 {
        return 0x0002 | (0x4 << 4);
    }

    fn writeRootConfig(self: *Pcie, offset: u32, val: u32) void {
        self.rc_cfg[offset / 4] = val;
    }

    /// A configuration access to something past the root port. Only bus 1 device 0 function 0 is
    /// there; everything else reads as all ones, which is how a bus says nothing answered.
    /// Whether the register at `offset` takes a write narrower than a word. Configuration space
    /// does, and Linux depends on it: a bridge's bus numbers are written a byte at a time and a
    /// command register a halfword at a time. The chip's own registers around that space do not,
    /// which is how every other peripheral here behaves.
    pub fn takesBytes(offset: u32) bool {
        return offset < RC_CFG_SIZE or offset -% EXT_CFG_DATA < 0x1000;
    }

    fn readDownstreamConfig(self: *const Pcie, offset: u32) u32 {
        if (!self.link_up or !self.indexIsVl805()) return 0xffff_ffff;
        return self.vl805.readConfig(offset & ~@as(u32, 3));
    }

    fn writeDownstreamConfig(self: *Pcie, offset: u32, val: u32) void {
        if (!self.link_up or !self.indexIsVl805()) return;
        self.vl805.writeConfig(offset & ~@as(u32, 3), val);
    }

    /// Whether the index register names the endpoint. The root port's secondary bus is whatever
    /// Linux gave it, so the bus the endpoint answers on is read from the header rather than
    /// assumed to be 1.
    fn indexIsVl805(self: *const Pcie) bool {
        const bus = (self.ext_cfg_index / ECAM_BUS_STRIDE) & 0xff;
        const devfn = (self.ext_cfg_index / ECAM_DEVFN_STRIDE) & 0xff;
        const secondary = (self.rc_cfg[0x18 / 4] >> 8) & 0xff;
        return devfn == 0 and bus == secondary and bus != 0;
    }

    // ---- The outbound windows ----

    /// The PCI address a CPU one reaches through the outbound windows, or null if none covers it.
    /// A window maps a run of CPU addresses to the same length of PCI ones starting at its own
    /// base, so the offset into the window carries straight across.
    pub fn cpuToPci(self: *const Pcie, cpu_addr: u64) ?u64 {
        if (!self.link_up) return null;
        for (self.out_win) |w| {
            const range = w.cpuRange() orelse continue;
            if (cpu_addr >= range.base and cpu_addr < range.end) {
                return w.pciBase() + (cpu_addr - range.base);
            }
        }
        return null;
    }

    /// Whether `cpu_addr` is inside the endpoint's memory BAR, as the windows and the BAR between
    /// them place it, and what offset into that BAR it is.
    pub fn barOffset(self: *const Pcie, cpu_addr: u64) ?u32 {
        const pci_addr = self.cpuToPci(cpu_addr) orelse return null;
        return self.vl805.barOffset(pci_addr);
    }

    /// Where the endpoint's BAR answers in CPU addresses, or null if it is not reachable: the
    /// link is down, memory space is off, or no outbound window covers where the BAR was put.
    ///
    /// The dispatch caches this rather than walking the windows on every access, since where a
    /// PCI device answers is the one part of the memory map a guest decides and the check would
    /// otherwise sit on the path of every load and store the guest makes.
    pub fn barCpuRange(self: *const Pcie) ?CpuRange {
        if (!self.link_up or !self.vl805.memoryEnabled()) return null;
        const bar = self.vl805.barBase();
        if (bar == 0) return null;
        for (self.out_win) |w| {
            const range = w.cpuRange() orelse continue;
            const pci_base = w.pciBase();
            if (bar < pci_base or bar + Vl805.BAR_SIZE > pci_base + (range.end - range.base)) continue;
            const cpu = range.base + (bar - pci_base);
            // The bus is 32-bit, so a window the firmware put above 4 GiB is out of reach. A Pi 4
            // device tree says 0x6_00000000 for it, which is why FauxPi moves that window down.
            if (cpu + Vl805.BAR_SIZE > std.math.maxInt(u32)) continue;
            return .{ .base = @intCast(cpu), .end = @intCast(cpu + Vl805.BAR_SIZE) };
        }
        return null;
    }

    /// Whether the endpoint is asking for its legacy interrupt.
    pub fn intaPending(self: *const Pcie) bool {
        return self.link_up and self.vl805.intaPending();
    }
};

/// The VIA VL805, the four-port USB 3.0 host controller a Pi 4 has on its PCIe link, as far as
/// configuration space is concerned: its identity, the one memory BAR its xHCI registers are
/// behind, and the command register that lets the host reach them.
///
/// The registers themselves are not here -- they are the xHCI model's -- and neither is the
/// firmware the chip loads from the board's EEPROM, which on a real Pi 4 the bootloader puts there
/// before Linux ever sees the device.
pub const Vl805 = struct {
    pub const VENDOR_ID: u16 = 0x1106;
    pub const DEVICE_ID: u16 = 0x3483;
    /// Serial bus controller, USB controller, XHCI programming interface.
    pub const CLASS_CODE: u32 = 0x0c_03_30;
    /// The chip's registers are one 4 KiB BAR, 64-bit and not prefetchable.
    pub const BAR_SIZE: u32 = 0x1000;

    const CMD_MEMORY: u16 = 1 << 1;
    const CMD_INTX_DISABLE: u16 = 1 << 10;
    const STATUS_INTX: u16 = 1 << 3;

    /// The low and high halves of the one BAR. Linux sizes a BAR by writing all ones and reading
    /// back which bits stuck, so the low half keeps only the bits above the BAR's size, with the
    /// type bits below them.
    bar_lo: u32 = 0,
    bar_hi: u32 = 0,
    command: u16 = 0,
    /// Which interrupt pin the device says it uses, and the line Linux wrote there. The pin is
    /// `INTA`, the only one a function with no others beside it can have.
    irq_line: u8 = 0,
    /// Whether the controller behind the BAR is asking for an interrupt. The xHCI model sets it.
    irq_asserted: bool = false,

    pub fn reset(self: *Vl805) void {
        self.* = .{};
    }

    /// Whether the host has let the device answer in memory space, which is what decides whether
    /// its BAR is live.
    pub fn memoryEnabled(self: *const Vl805) bool {
        return self.command & CMD_MEMORY != 0;
    }

    pub fn barBase(self: *const Vl805) u64 {
        return (@as(u64, self.bar_hi) << 32) | (self.bar_lo & ~(BAR_SIZE - 1));
    }

    pub fn barOffset(self: *const Vl805, pci_addr: u64) ?u32 {
        if (!self.memoryEnabled()) return null;
        const base = self.barBase();
        if (base == 0 or pci_addr < base or pci_addr >= base + BAR_SIZE) return null;
        return @intCast(pci_addr - base);
    }

    pub fn intaPending(self: *const Vl805) bool {
        return self.irq_asserted and self.command & CMD_INTX_DISABLE == 0;
    }

    pub fn readConfig(self: *const Vl805, offset: u32) u32 {
        return switch (offset) {
            0x00 => (@as(u32, DEVICE_ID) << 16) | VENDOR_ID,
            0x04 => (@as(u32, self.statusWord()) << 16) | self.command,
            // The class code over a revision of 1, which is the VL805 stepping a Pi 4 carries.
            0x08 => (CLASS_CODE << 8) | 0x01,
            // Cache line size, latency timer, header type 0, no BIST.
            0x0c => 0,
            0x10 => self.bar_lo,
            0x14 => self.bar_hi,
            // A subsystem of the same identity, as the chip reports.
            0x2c => (@as(u32, DEVICE_ID) << 16) | VENDOR_ID,
            // No capability list: with neither MSI nor MSI-X advertised, Linux falls back to the
            // legacy interrupt the device tree's `interrupt-map` gives the slot.
            0x34 => 0,
            // `INTA`, and the line Linux assigned. Minimum grant and latency of zero.
            0x3c => (@as(u32, 1) << 8) | self.irq_line,
            else => 0,
        };
    }

    fn statusWord(self: *const Vl805) u16 {
        // Capabilities list absent, 66 MHz absent; the interrupt status bit follows the pin.
        return if (self.irq_asserted) STATUS_INTX else 0;
    }

    pub fn writeConfig(self: *Vl805, offset: u32, val: u32) void {
        switch (offset) {
            0x04 => self.command = @truncate(val),
            0x10 => {
                // Sizing writes all ones; what reads back is the size's complement with the type
                // bits kept. Otherwise this is the address the host assigned.
                const addr = val & ~(BAR_SIZE - 1);
                self.bar_lo = addr | 0b0100; // 64-bit memory, not prefetchable
            },
            0x14 => self.bar_hi = val,
            0x3c => self.irq_line = @truncate(val),
            else => {},
        }
    }
};

test "the link comes up only once PERST# is released" {
    var pcie: Pcie = undefined;
    pcie.init();

    // Out of reset both resets are asserted, so there is no link and nothing answers downstream.
    try std.testing.expect(!pcie.link_up);
    try std.testing.expectEqual(@as(u32, Pcie.STATUS_PCIE_PORT), pcie.read32(Pcie.PCIE_STATUS));

    // The driver takes the bridge out of reset first, then PERST#.
    pcie.write32(Pcie.RGR1_SW_INIT_1, Pcie.SW_INIT_PERST);
    try std.testing.expect(!pcie.link_up);
    pcie.write32(Pcie.RGR1_SW_INIT_1, 0);
    try std.testing.expect(pcie.link_up);

    const st = pcie.read32(Pcie.PCIE_STATUS);
    try std.testing.expect(st & Pcie.STATUS_PCIE_PORT != 0);
    try std.testing.expect(st & Pcie.STATUS_DL_ACTIVE != 0);
    try std.testing.expect(st & Pcie.STATUS_PHYLINKUP != 0);
}

test "the root port reads as a bridge with the class the driver gave it" {
    var pcie: Pcie = undefined;
    pcie.init();

    // Broadcom's identity, whatever else has been written.
    try std.testing.expectEqual(@as(u32, 0x2711_14e4), pcie.read32(0x00));

    // Out of reset the class is whatever `PRIV1_ID_VAL3` holds, which is nothing; the driver
    // writes the PCI-to-PCI bridge class there before Linux enumerates.
    pcie.write32(Pcie.CFG_PRIV1_ID_VAL3, 0x060400);
    try std.testing.expectEqual(@as(u32, 0x0604_0000), pcie.read32(0x08));

    // Header type 1, or Linux never scans the bus behind it.
    try std.testing.expectEqual(@as(u32, 1), (pcie.read32(0x0c) >> 16) & 0xff);

    // The capability list is the PCI Express capability and nothing else.
    try std.testing.expectEqual(@as(u32, Pcie.EXP_CAP), pcie.read32(0x34) & 0xff);
    try std.testing.expectEqual(@as(u32, 0x10), pcie.read32(Pcie.EXP_CAP) & 0xff);

    // One lane, which is what the driver reads to decide it need not override the width.
    const lnkcap = pcie.read32(Pcie.EXP_CAP + 0x0c);
    try std.testing.expectEqual(@as(u32, 1), (lnkcap >> 4) & 0x1f);
}

test "the MDIO bus reports spread spectrum locked" {
    var pcie: Pcie = undefined;
    pcie.init();

    // A write is done when bit 31 is clear.
    pcie.write32(Pcie.DL_MDIO_ADDR, 0x0010_001f); // port 0, register 0x1f, write
    pcie.write32(Pcie.DL_MDIO_WR_DATA, 0x1100);
    try std.testing.expectEqual(@as(u32, 0), pcie.read32(Pcie.DL_MDIO_WR_DATA) & Pcie.MDIO_DONE);

    // A read is done when bit 31 is set, and the status register says both locked.
    pcie.write32(Pcie.DL_MDIO_ADDR, 0x0011_0001); // port 0, register 1, read
    const rd = pcie.read32(Pcie.DL_MDIO_RD_DATA);
    try std.testing.expect(rd & Pcie.MDIO_DONE != 0);
    try std.testing.expectEqual(Pcie.SSC_STATUS_READY, rd & Pcie.MDIO_DATA_MASK);
}

test "only the one endpoint answers a configuration access" {
    var pcie: Pcie = undefined;
    pcie.init();
    pcie.write32(Pcie.RGR1_SW_INIT_1, 0);
    // Linux numbers the bus behind the root port 1.
    pcie.write32(0x18, 0x0001_0100);

    // Bus 1, device 0, function 0 is the VL805.
    pcie.write32(Pcie.EXT_CFG_INDEX, 1 << 20);
    const id = pcie.read32(Pcie.EXT_CFG_DATA);
    try std.testing.expectEqual(@as(u32, Vl805.VENDOR_ID), id & 0xffff);
    try std.testing.expectEqual(@as(u32, Vl805.DEVICE_ID), id >> 16);
    try std.testing.expectEqual(Vl805.CLASS_CODE, pcie.read32(Pcie.EXT_CFG_DATA + 0x08) >> 8);

    // Any other function on that bus, and any other bus, reads as all ones.
    pcie.write32(Pcie.EXT_CFG_INDEX, (1 << 20) | (1 << 12));
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), pcie.read32(Pcie.EXT_CFG_DATA));
    pcie.write32(Pcie.EXT_CFG_INDEX, 2 << 20);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), pcie.read32(Pcie.EXT_CFG_DATA));

    // With the link down nothing downstream answers at all.
    pcie.write32(Pcie.RGR1_SW_INIT_1, Pcie.SW_INIT_PERST);
    pcie.write32(Pcie.EXT_CFG_INDEX, 1 << 20);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), pcie.read32(Pcie.EXT_CFG_DATA));
}

test "a CPU address reaches the endpoint's registers through a window and a BAR" {
    var pcie: Pcie = undefined;
    pcie.init();
    pcie.write32(Pcie.RGR1_SW_INIT_1, 0);
    pcie.write32(0x18, 0x0001_0100);

    // The window a 32-bit guest gets: CPU 0xc0000000 for 1 GiB of PCI addresses at 0xc0000000.
    pcie.write32(Pcie.MEM_WIN_LO_0, 0xc000_0000);
    pcie.write32(Pcie.MEM_WIN_LO_0 + 4, 0);
    pcie.write32(Pcie.MEM_WIN_BASE_LIMIT_0, (0xcff0 << 16) | 0xc000);
    pcie.write32(Pcie.MEM_WIN_BASE_HI_0, 0);
    pcie.write32(Pcie.MEM_WIN_BASE_HI_0 + 4, 0);

    // Sizing the BAR: all ones in, and what reads back says 4 KiB of 64-bit memory.
    pcie.write32(Pcie.EXT_CFG_INDEX, 1 << 20);
    pcie.write32(Pcie.EXT_CFG_DATA + 0x10, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0xffff_f004), pcie.read32(Pcie.EXT_CFG_DATA + 0x10));

    // Linux puts it at the bottom of the window and turns memory space on.
    pcie.write32(Pcie.EXT_CFG_DATA + 0x10, 0xc000_0000);
    pcie.write32(Pcie.EXT_CFG_DATA + 0x14, 0);
    try std.testing.expect(pcie.barOffset(0xc000_0000) == null); // memory space still off
    pcie.write32(Pcie.EXT_CFG_DATA + 0x04, 0x0006);

    try std.testing.expectEqual(@as(?u32, 0), pcie.barOffset(0xc000_0000));
    try std.testing.expectEqual(@as(?u32, 0x20), pcie.barOffset(0xc000_0020));
    try std.testing.expect(pcie.barOffset(0xc000_1000) == null); // past the BAR
    try std.testing.expect(pcie.barOffset(0xb000_0000) == null); // before the window
}
