//! The xHCI host controller inside the VIA VL805, which is where every USB-A socket on a Pi 4
//! Model B ends up. The chip sits on that board's PCI Express link, so this answers in the one
//! memory BAR `src/bcm283x/pcie.zig` places, and nothing here is reachable on any earlier Pi:
//! those boards reach USB over their own DWC2 instead.
//!
//! A host controller of this kind is driven almost entirely through memory rather than registers.
//! The registers start a ring and say where it is; everything after that is rings of 16-byte
//! transfer request blocks in the guest's own RAM, which the controller walks:
//!
//!   * The *command ring*, whose address is in `CRCR`, carries what the driver asks of the
//!     controller itself -- give me a slot, address the device on this port, configure these
//!     endpoints -- and each command is answered on the event ring.
//!   * The *event ring*, whose segments the `ERST` lists, is the only way the controller talks
//!     back. Everything that completes, and every change on a port, is a block written there.
//!   * A *transfer ring* for each endpoint carries that endpoint's work. A control transfer is
//!     three blocks (setup, data, status); an interrupt endpoint's is one block per report.
//!
//! Which ring to look at is told by a write to the *doorbell* for a slot, so a guest that queues
//! work and rings nothing gets nothing, and a controller that is never rung does no work.
//!
//! The device behind each root port is FauxPi's own `UsbHidComposite`, the same keyboard and mouse
//! a DWC2 guest sees. A real Pi 4 has no hub chip -- the sockets come straight off the VL805 --
//! so this talks to those devices directly rather than through the hub model that board has none
//! of, and a control transfer goes to whichever device the slot's root port holds.
//!
//! What is modelled is what the driver needs to find a device and read from it: the capability,
//! operational and runtime registers, the root ports, the command ring and its completions, the
//! event ring, and control and interrupt-in transfers. Addressing a device sends the device model
//! the `SET_ADDRESS` the controller would put on the wire, since that request never appears on a
//! transfer ring.
//!
//! Not modelled: streams, isochronous and bulk endpoints (nothing a Pi 4 guest reaches here needs
//! them, there being no USB storage or USB Ethernet behind this controller), bandwidth checking,
//! the USB 3 ports' link training beyond reporting them empty, MSI (the device advertises none,
//! so the driver takes the legacy interrupt), and the chip's own firmware, which on a real board
//! the bootloader has loaded long before Linux looks.

const std = @import("std");
const vc_bus = @import("../bcm283x/vc_bus.zig");
const UsbHidComposite = @import("hid.zig").UsbHidComposite;

pub const Xhci = struct {
    /// The registers are one 4 KiB BAR, which is what the VL805 asks for.
    pub const BAR_SIZE: u32 = 0x1000;

    /// Where the operational registers start, as `CAPLENGTH` says, and the version after it.
    const CAPLENGTH: u32 = 0x20;
    const HCIVERSION: u32 = 0x0110;
    /// Where the runtime registers and the doorbells are, as `RTSOFF` and `DBOFF` say.
    const RTSOFF: u32 = 0x200;
    const DBOFF: u32 = 0x300;
    /// Where the extended capabilities are, as `HCCPARAMS1` says. It has to clear the port
    /// registers, which run to `0x4bf`.
    const XECP: u32 = 0x500;

    /// The VL805 has four sockets, each wired as both a USB 2 and a USB 3 port, which is eight
    /// ports to a driver. The USB 2 ones come first, as the supported-protocol capabilities say.
    pub const NUM_USB2_PORTS: u8 = 4;
    pub const NUM_USB3_PORTS: u8 = 4;
    pub const MAX_PORTS: u8 = NUM_USB2_PORTS + NUM_USB3_PORTS;
    /// How many devices can be addressed at once. A Pi 4 never needs many: the only devices are
    /// the keyboard and the mouse.
    pub const MAX_SLOTS: u8 = 16;

    // Operational registers, as offsets from `CAPLENGTH`.
    const OP_USBCMD = 0x00;
    const OP_USBSTS = 0x04;
    const OP_PAGESIZE = 0x08;
    const OP_DNCTRL = 0x14;
    const OP_CRCR_LO = 0x18;
    const OP_CRCR_HI = 0x1c;
    const OP_DCBAAP_LO = 0x30;
    const OP_DCBAAP_HI = 0x34;
    const OP_CONFIG = 0x38;
    const OP_PORT_BASE = 0x400;

    // `USBCMD`.
    const CMD_RUN: u32 = 1 << 0;
    const CMD_HCRST: u32 = 1 << 1;
    const CMD_INTE: u32 = 1 << 2;
    const CMD_HSEE: u32 = 1 << 3;

    // `USBSTS`. `HCH` is set while the controller is halted and `CNR` while it is not ready;
    // both are what the driver polls on reset.
    const STS_HCH: u32 = 1 << 0;
    const STS_HSE: u32 = 1 << 2;
    const STS_EINT: u32 = 1 << 3;
    const STS_PCD: u32 = 1 << 4;
    const STS_CNR: u32 = 1 << 11;

    // `CRCR`. The low bits are controls rather than address, and reading them back gives only
    // whether the ring is running.
    const CRCR_RCS: u32 = 1 << 0;
    const CRCR_CS: u32 = 1 << 1;
    const CRCR_CA: u32 = 1 << 2;
    const CRCR_CRR: u32 = 1 << 3;

    // Interrupter registers, as offsets from the interrupter's own base.
    const IR_IMAN = 0x00;
    const IR_IMOD = 0x04;
    const IR_ERSTSZ = 0x08;
    const IR_ERSTBA_LO = 0x10;
    const IR_ERSTBA_HI = 0x14;
    const IR_ERDP_LO = 0x18;
    const IR_ERDP_HI = 0x1c;

    const IMAN_IP: u32 = 1 << 0;
    const IMAN_IE: u32 = 1 << 1;
    /// Written to `ERDP` to say the handler is done with the event ring.
    const ERDP_EHB: u32 = 1 << 3;

    // Port status and control. The change bits are write-one-to-clear, and so is `PED`: a driver
    // that means to keep a port enabled has to write that bit as zero.
    const PORTSC_CCS: u32 = 1 << 0;
    const PORTSC_PED: u32 = 1 << 1;
    const PORTSC_OCA: u32 = 1 << 3;
    const PORTSC_PR: u32 = 1 << 4;
    const PORTSC_PLS_SHIFT: u5 = 5;
    const PORTSC_PP: u32 = 1 << 9;
    const PORTSC_SPEED_SHIFT: u5 = 10;
    const PORTSC_CSC: u32 = 1 << 17;
    const PORTSC_PEC: u32 = 1 << 18;
    const PORTSC_WRC: u32 = 1 << 19;
    const PORTSC_OCC: u32 = 1 << 20;
    const PORTSC_PRC: u32 = 1 << 21;
    const PORTSC_PLC: u32 = 1 << 22;
    const PORTSC_CEC: u32 = 1 << 23;
    const PORTSC_RW1C: u32 = PORTSC_PED | PORTSC_CSC | PORTSC_PEC | PORTSC_WRC |
        PORTSC_OCC | PORTSC_PRC | PORTSC_PLC | PORTSC_CEC;

    /// The speed a full-speed device reports, which is what the keyboard and the mouse are.
    const SPEED_FULL: u32 = 1;

    // Transfer request block types, as the block's own control word names them.
    const TRB_NORMAL = 1;
    const TRB_SETUP = 2;
    const TRB_DATA = 3;
    const TRB_STATUS = 4;
    const TRB_LINK = 6;
    const TRB_ENABLE_SLOT = 9;
    const TRB_DISABLE_SLOT = 10;
    const TRB_ADDRESS_DEVICE = 11;
    const TRB_CONFIGURE_ENDPOINT = 12;
    const TRB_EVALUATE_CONTEXT = 13;
    const TRB_RESET_ENDPOINT = 14;
    const TRB_STOP_ENDPOINT = 15;
    const TRB_SET_TR_DEQUEUE = 16;
    const TRB_RESET_DEVICE = 17;
    const TRB_NOOP_COMMAND = 23;
    const TRB_TRANSFER_EVENT = 32;
    const TRB_COMMAND_COMPLETION = 33;
    const TRB_PORT_STATUS_CHANGE = 34;

    // What a block's control word says about it.
    const TRB_CYCLE: u32 = 1 << 0;
    const TRB_TOGGLE_CYCLE: u32 = 1 << 1;
    const TRB_CHAIN: u32 = 1 << 4;
    const TRB_IOC: u32 = 1 << 5;
    const TRB_IDT: u32 = 1 << 6;
    const TRB_DIR_IN: u32 = 1 << 16;
    const TRB_TYPE_SHIFT: u5 = 10;

    // Completion codes an event carries.
    const COMP_SUCCESS: u32 = 1;
    const COMP_TRB_ERROR: u32 = 5;
    const COMP_STALL: u32 = 6;
    const COMP_SHORT_PACKET: u32 = 13;
    const COMP_PARAMETER_ERROR: u32 = 17;
    const COMP_SLOT_NOT_ENABLED: u32 = 11;

    // Endpoint types, as an endpoint context's second word gives them.
    const EP_TYPE_CONTROL = 4;
    const EP_TYPE_INTERRUPT_IN = 7;

    // Slot states, as the slot context's last word reports them.
    const SLOT_STATE_ENABLED = 0;
    const SLOT_STATE_DEFAULT = 1;
    const SLOT_STATE_ADDRESSED = 2;
    /// What an endpoint context's state field says of an endpoint the controller is driving. The
    /// driver reads it back before it queues anything, and will not queue to an endpoint that is
    /// anything else.
    const EP_STATE_RUNNING = 1;
    const SLOT_STATE_CONFIGURED = 3;

    /// How big a context is. The controller reports the smaller of the two sizes, which keeps a
    /// device context to 32 bytes an entry.
    const CONTEXT_SIZE = 32;

    usbcmd: u32 = 0,
    /// Halted, and ready: a real controller holds CNR up while it brings itself up after a reset,
    /// and the driver waits for it to drop before it touches anything but this register. Nothing
    /// here takes any time to be ready, so CNR is never raised and the wait ends at once.
    usbsts: u32 = STS_HCH,
    dnctrl: u32 = 0,
    config: u32 = 0,
    crcr_lo: u32 = 0,
    crcr_hi: u32 = 0,
    dcbaap_lo: u32 = 0,
    dcbaap_hi: u32 = 0,

    /// Where the command ring is up to, and which cycle bit marks a block the driver has placed
    /// there. Both come from the write to `CRCR` that handed the ring over.
    cmd_ptr: u64 = 0,
    cmd_cycle: bool = true,

    // The one interrupter. `MaxIntrs` says one, so a driver never looks for another.
    iman: u32 = 0,
    imod: u32 = 0,
    erstsz: u32 = 0,
    erstba_lo: u32 = 0,
    erstba_hi: u32 = 0,
    erdp_lo: u32 = 0,
    erdp_hi: u32 = 0,

    /// Where the next event goes: which segment of the event ring, how far into it, and the
    /// cycle bit that tells the driver the block is new.
    event_seg: u32 = 0,
    event_idx: u32 = 0,
    event_cycle: bool = true,

    port: [MAX_PORTS]Port = @splat(.{}),
    slot: [MAX_SLOTS + 1]Slot = @splat(.{}),

    /// Whether the controller is asking for its interrupt. `src/bcm283x/pcie.zig` reads this to
    /// drive the endpoint's legacy interrupt line.
    irq: bool = false,

    /// The RAM the controller reaches as a bus master. It is set each time the SoC hands work to
    /// the controller, so that nothing here holds a slice across a resize.
    ram: []u8 = &.{},

    /// The board's own microsecond count, as every access brings it in. The frame counter is read
    /// off it, which is the only thing here that cares what time it is.
    micros: u64 = 0,

    pub const Port = struct {
        /// Everything but the change bits and the speed, which are kept apart so that a write
        /// that clears a change cannot disturb the rest.
        portsc: u32 = 0,
        /// What the socket holds, as the window's own switches say. A port whose device is
        /// unplugged reports no connection.
        device: ?UsbHidComposite.TargetDevice = null,
    };

    pub const Endpoint = struct {
        /// Whether the driver has configured this endpoint, and so whether a doorbell for it
        /// means anything.
        running: bool = false,
        ep_type: u3 = 0,
        /// Where this endpoint's transfer ring is up to, and the cycle bit of a block the driver
        /// has placed there.
        ring: u64 = 0,
        cycle: bool = true,
        /// A block waiting for data the device has not produced yet. An interrupt endpoint's
        /// ring fills with these, and each is completed when a report arrives.
        waiting: bool = false,
    };

    pub const Slot = struct {
        enabled: bool = false,
        /// Where the controller writes this slot's device context, from the array at `DCBAAP`.
        context: u64 = 0,
        /// The root port the device is on, as the slot context the driver filled in says, and the
        /// address the controller gave it.
        root_port: u8 = 0,
        address: u8 = 0,
        /// What the device on that port is, resolved once when the slot is addressed so that the
        /// transfers afterwards all reach the same device.
        device: ?UsbHidComposite.TargetDevice = null,
        /// The endpoints, by device context index: 1 is the control endpoint, and an interrupt
        /// endpoint `n` IN is at `2n + 1`.
        ep: [32]Endpoint = @splat(.{}),
    };

    pub fn init(self: *Xhci) void {
        self.* = .{};
    }

    /// What a reset leaves behind: the registers at their defaults and every slot given up. The
    /// ports keep what is plugged into them, which no reset of the controller can change.
    fn resetController(self: *Xhci) void {
        const devices: [MAX_PORTS]?UsbHidComposite.TargetDevice = blk: {
            var d: [MAX_PORTS]?UsbHidComposite.TargetDevice = @splat(null);
            for (self.port, 0..) |p, i| d[i] = p.device;
            break :blk d;
        };
        self.* = .{};
        for (devices, 0..) |d, i| self.port[i].device = d;
    }

    // ---- Register access ----

    pub fn read32(self: *Xhci, offset: u32, micros: u64) u32 {
        self.micros = micros;
        if (offset < CAPLENGTH) return self.readCapability(offset);
        if (offset -% XECP < 0x100) return readExtendedCapability(offset - XECP);
        if (offset -% RTSOFF < 0x100) return self.readRuntime(offset - RTSOFF);
        if (offset -% DBOFF < 0x100) return 0; // the doorbells read as zero
        return self.readOperational(offset - CAPLENGTH);
    }

    pub fn write32(self: *Xhci, offset: u32, val: u32, ram: []u8, hid: *UsbHidComposite, micros: u64) void {
        self.ram = ram;
        self.micros = micros;
        if (offset < CAPLENGTH) return; // the capability registers are read-only
        if (offset -% XECP < 0x100) return;
        if (offset -% RTSOFF < 0x100) return self.writeRuntime(offset - RTSOFF, val);
        if (offset -% DBOFF < 0x100) return self.ringDoorbell((offset - DBOFF) / 4, val, hid);
        self.writeOperational(offset - CAPLENGTH, val, hid);
    }

    fn readCapability(self: *const Xhci, offset: u32) u32 {
        _ = self;
        return switch (offset) {
            0x00 => (HCIVERSION << 16) | CAPLENGTH,
            // How many slots, how many interrupters, how many ports.
            0x04 => (@as(u32, MAX_PORTS) << 24) | (1 << 8) | MAX_SLOTS,
            // No isochronous scheduling threshold worth reporting, one event ring segment table
            // entry's worth of room, and no scratchpad buffers to find.
            0x08 => 0,
            0x0c => 0,
            // 64-bit capable, 32-byte contexts, and where the extended capabilities are.
            0x10 => ((XECP / 4) << 16) | 1,
            0x14 => DBOFF,
            0x18 => RTSOFF,
            0x1c => 0,
            else => 0,
        };
    }

    /// The extended capabilities, which are how a driver learns which ports speak which version
    /// of USB. Without them it finds no ports at all and gives up on the controller.
    fn readExtendedCapability(offset: u32) u32 {
        return switch (offset) {
            // Supported protocol, USB 2.0, pointing at the next capability four words along.
            0x00 => (0x0200 << 16) | (0x04 << 8) | 0x02,
            0x04 => std.mem.readInt(u32, "USB ", .little),
            0x08 => (@as(u32, NUM_USB2_PORTS) << 8) | 1,
            0x0c => 0,
            // Supported protocol, USB 3.0, the last in the list.
            0x10 => (0x0300 << 16) | 0x02,
            0x14 => std.mem.readInt(u32, "USB ", .little),
            0x18 => (@as(u32, NUM_USB3_PORTS) << 8) | (NUM_USB2_PORTS + 1),
            0x1c => 0,
            else => 0,
        };
    }

    fn readOperational(self: *const Xhci, offset: u32) u32 {
        if (offset -% OP_PORT_BASE < @as(u32, MAX_PORTS) * 0x10) {
            const i = (offset - OP_PORT_BASE) / 0x10;
            return switch ((offset - OP_PORT_BASE) % 0x10) {
                0x0 => self.port[i].portsc,
                else => 0, // PORTPMSC, PORTLI and PORTHLPMC hold nothing here
            };
        }
        return switch (offset) {
            OP_USBCMD => self.usbcmd,
            OP_USBSTS => self.usbsts,
            // 4 KiB pages, which bit 0 stands for.
            OP_PAGESIZE => 1,
            OP_DNCTRL => self.dnctrl,
            // Only whether the ring is running reads back; the address does not.
            OP_CRCR_LO => self.crcr_lo & CRCR_CRR,
            OP_CRCR_HI => 0,
            OP_DCBAAP_LO => self.dcbaap_lo,
            OP_DCBAAP_HI => self.dcbaap_hi,
            OP_CONFIG => self.config,
            else => 0,
        };
    }

    fn writeOperational(self: *Xhci, offset: u32, val: u32, hid: *UsbHidComposite) void {
        if (offset -% OP_PORT_BASE < @as(u32, MAX_PORTS) * 0x10) {
            const i: u8 = @intCast((offset - OP_PORT_BASE) / 0x10);
            if ((offset - OP_PORT_BASE) % 0x10 == 0) self.writePortsc(i, val);
            return;
        }
        switch (offset) {
            OP_USBCMD => {
                if (val & CMD_HCRST != 0) {
                    self.resetController();
                    return;
                }
                const was_running = self.usbcmd & CMD_RUN != 0;
                self.usbcmd = val & (CMD_RUN | CMD_INTE | CMD_HSEE);
                if (val & CMD_RUN != 0) {
                    self.usbsts &= ~STS_HCH;
                    // Coming out of halt is when a driver expects to hear about whatever was
                    // already plugged in, which it has by now enabled the event ring for.
                    if (!was_running) self.syncPorts(hid);
                } else {
                    self.usbsts |= STS_HCH;
                }
                self.updateIrq();
            },
            // Write-one-to-clear, every bit of it.
            OP_USBSTS => {
                self.usbsts &= ~(val & (STS_HSE | STS_EINT | STS_PCD));
                self.updateIrq();
            },
            OP_DNCTRL => self.dnctrl = val,
            OP_CRCR_LO => {
                self.crcr_lo = val;
                self.cmd_cycle = val & CRCR_RCS != 0;
                self.cmd_ptr = (@as(u64, self.crcr_hi) << 32) | (val & ~@as(u32, 0x3f));
                if (val & (CRCR_CS | CRCR_CA) != 0) self.crcr_lo &= ~CRCR_CRR;
            },
            OP_CRCR_HI => {
                self.crcr_hi = val;
                self.cmd_ptr = (@as(u64, val) << 32) | (self.crcr_lo & ~@as(u32, 0x3f));
            },
            OP_DCBAAP_LO => self.dcbaap_lo = val,
            OP_DCBAAP_HI => self.dcbaap_hi = val,
            OP_CONFIG => self.config = val,
            else => {},
        }
    }

    fn readRuntime(self: *const Xhci, offset: u32) u32 {
        // The microframe the bus is in, counted off the board's own clock: one every 125 us,
        // wrapping at 14 bits. The driver spins on this before a control transfer on a VL805, and
        // gives up on it after 200 us if it has not moved, so a register stuck at zero costs that
        // wait on every transfer and says so in the log each time.
        if (offset == 0x00) return @truncate((self.micros / 125) & 0x3fff);
        if (offset < 0x20) return 0;
        return switch (offset - 0x20) {
            IR_IMAN => self.iman,
            IR_IMOD => self.imod,
            IR_ERSTSZ => self.erstsz,
            IR_ERSTBA_LO => self.erstba_lo,
            IR_ERSTBA_HI => self.erstba_hi,
            IR_ERDP_LO => self.erdp_lo,
            IR_ERDP_HI => self.erdp_hi,
            else => 0,
        };
    }

    fn writeRuntime(self: *Xhci, offset: u32, val: u32) void {
        if (offset < 0x20) return;
        switch (offset - 0x20) {
            // The pending bit is write-one-to-clear; the enable is ordinary.
            IR_IMAN => {
                if (val & IMAN_IP != 0) self.iman &= ~IMAN_IP;
                self.iman = (self.iman & IMAN_IP) | (val & IMAN_IE);
                self.updateIrq();
            },
            IR_IMOD => self.imod = val,
            IR_ERSTSZ => self.erstsz = val & 0xffff,
            IR_ERSTBA_LO => self.erstba_lo = val,
            IR_ERSTBA_HI => {
                self.erstba_hi = val;
                // The ring is handed over by the write that completes the address, and starts
                // again from the front of its first segment.
                self.event_seg = 0;
                self.event_idx = 0;
                self.event_cycle = true;
            },
            IR_ERDP_LO => {
                self.erdp_lo = val & ~ERDP_EHB;
                self.updateIrq();
            },
            IR_ERDP_HI => self.erdp_hi = val,
            else => {},
        }
    }

    // ---- The root ports ----

    /// Brings each port's connection into step with what is plugged into the board, raising a
    /// port status change for anything that altered. A port with nothing in it reports no
    /// connection, which is what every USB 3 port of a Pi 4 does here.
    pub fn syncPorts(self: *Xhci, hid: *UsbHidComposite) void {
        for (0..MAX_PORTS) |i| {
            const present = switch (self.port[i].device orelse continue) {
                .kbd => hid.keyboard_connected,
                .mouse => hid.mouse_connected,
                else => false,
            };
            const was = self.port[i].portsc & PORTSC_CCS != 0;
            if (present == was) continue;
            if (present) {
                self.port[i].portsc |= PORTSC_CCS | PORTSC_CSC;
            } else {
                self.port[i].portsc &= ~(PORTSC_CCS | PORTSC_PED);
                self.port[i].portsc |= PORTSC_CSC;
            }
            self.portStatusChange(@intCast(i));
        }
    }

    /// Says which device each socket holds. A Pi 4 has no hub chip, so the keyboard and the mouse
    /// are on root ports of their own.
    pub fn attachDefaultDevices(self: *Xhci) void {
        self.port[0].device = .kbd;
        self.port[1].device = .mouse;
    }

    fn writePortsc(self: *Xhci, i: u8, val: u32) void {
        if (i >= MAX_PORTS) return;
        const p = &self.port[i];
        // The change bits, and `PED`, are cleared by writing a one; everything else is kept.
        p.portsc &= ~(val & PORTSC_RW1C);
        p.portsc = (p.portsc & ~PORTSC_PP) | (val & PORTSC_PP);
        if (val & PORTSC_PR != 0 and p.portsc & PORTSC_CCS != 0) {
            // A reset finishes at once: there is no device to wait for. What the driver finds
            // afterwards is an enabled port in U0, which is what lets it address the device.
            p.portsc &= ~@as(u32, 0xf << PORTSC_PLS_SHIFT);
            p.portsc |= PORTSC_PED | PORTSC_PRC | (SPEED_FULL << PORTSC_SPEED_SHIFT);
            self.portStatusChange(i);
        }
    }

    fn portStatusChange(self: *Xhci, i: u8) void {
        self.usbsts |= STS_PCD;
        self.queueEvent(.{
            .parameter = @as(u64, i + 1) << 24,
            .status = COMP_SUCCESS << 24,
            .control = TRB_PORT_STATUS_CHANGE << TRB_TYPE_SHIFT,
        });
    }

    // ---- The event ring ----

    const Trb = struct {
        parameter: u64 = 0,
        status: u32 = 0,
        control: u32 = 0,

        fn trbType(self: Trb) u32 {
            return (self.control >> TRB_TYPE_SHIFT) & 0x3f;
        }

        fn cycle(self: Trb) bool {
            return self.control & TRB_CYCLE != 0;
        }
    };

    fn erstba(self: *const Xhci) u64 {
        return (@as(u64, self.erstba_hi) << 32) | (self.erstba_lo & ~@as(u32, 0x3f));
    }

    /// Writes one block to the event ring and tells the driver there is something there. A ring
    /// that has not been given segments takes nothing, which is how the controller behaves before
    /// the driver has set it up.
    fn queueEvent(self: *Xhci, trb: Trb) void {
        if (self.erstsz == 0 or self.erstba() == 0) return;
        const seg = self.eventSegment(self.event_seg) orelse return;
        if (seg.size == 0) return;
        var out = trb;
        out.control = (out.control & ~TRB_CYCLE) | @intFromBool(self.event_cycle);
        self.writeTrb(seg.base + @as(u64, self.event_idx) * 16, out);

        self.event_idx += 1;
        if (self.event_idx >= seg.size) {
            self.event_idx = 0;
            self.event_seg += 1;
            if (self.event_seg >= self.erstsz) {
                self.event_seg = 0;
                self.event_cycle = !self.event_cycle;
            }
        }

        self.usbsts |= STS_EINT;
        self.iman |= IMAN_IP;
        self.updateIrq();
    }

    /// One entry of the event ring segment table: where a segment is and how many blocks it holds.
    fn eventSegment(self: *const Xhci, index: u32) ?struct { base: u64, size: u32 } {
        if (index >= self.erstsz) return null;
        const entry = self.erstba() + @as(u64, index) * 16;
        const base = self.read64(entry);
        const size = self.read32Guest(entry + 8) & 0xffff;
        if (base == 0) return null;
        return .{ .base = base, .size = size };
    }

    fn updateIrq(self: *Xhci) void {
        self.irq = self.usbcmd & CMD_INTE != 0 and self.iman & IMAN_IE != 0 and self.iman & IMAN_IP != 0;
    }

    // ---- Guest memory ----
    //
    // The controller is a bus master. A Pi 4's device tree maps the bottom 3 GiB of PCI addresses
    // straight onto SDRAM, so an address out of a ring or a context is a physical one, wrapped at
    // the board's RAM the way every other master here wraps.

    fn read32Guest(self: *const Xhci, addr: u64) u32 {
        const off = @as(usize, @intCast(addr & vc_bus.ramMask(self.ram.len)));
        if (off + 4 > self.ram.len) return 0;
        return std.mem.readInt(u32, self.ram[off..][0..4], .little);
    }

    fn write32Guest(self: *Xhci, addr: u64, val: u32) void {
        const off = @as(usize, @intCast(addr & vc_bus.ramMask(self.ram.len)));
        if (off + 4 > self.ram.len) return;
        std.mem.writeInt(u32, self.ram[off..][0..4], val, .little);
    }

    fn read64(self: *const Xhci, addr: u64) u64 {
        return (@as(u64, self.read32Guest(addr + 4)) << 32) | self.read32Guest(addr);
    }

    fn write64(self: *Xhci, addr: u64, val: u64) void {
        self.write32Guest(addr, @truncate(val));
        self.write32Guest(addr + 4, @truncate(val >> 32));
    }

    fn readTrb(self: *const Xhci, addr: u64) Trb {
        return .{
            .parameter = self.read64(addr),
            .status = self.read32Guest(addr + 8),
            .control = self.read32Guest(addr + 12),
        };
    }

    fn writeTrb(self: *Xhci, addr: u64, trb: Trb) void {
        self.write64(addr, trb.parameter);
        self.write32Guest(addr + 8, trb.status);
        self.write32Guest(addr + 12, trb.control);
    }

    /// Copies out of guest memory into `dest`, as far as the RAM allows.
    fn readBytes(self: *const Xhci, addr: u64, dest: []u8) usize {
        const off = @as(usize, @intCast(addr & vc_bus.ramMask(self.ram.len)));
        if (off >= self.ram.len) return 0;
        const n = @min(dest.len, self.ram.len - off);
        @memcpy(dest[0..n], self.ram[off..][0..n]);
        return n;
    }

    /// The guest memory a transfer's buffer covers, as far as the RAM allows.
    fn bufferSlice(self: *Xhci, addr: u64, len: usize) []u8 {
        const off = @as(usize, @intCast(addr & vc_bus.ramMask(self.ram.len)));
        if (off >= self.ram.len) return &.{};
        return self.ram[off..@min(off + len, self.ram.len)];
    }

    // ---- Rings ----

    /// A doorbell write. Slot 0 is the command ring; every other slot names one of its endpoints
    /// by device context index in the low byte.
    fn ringDoorbell(self: *Xhci, slot_id: u32, val: u32, hid: *UsbHidComposite) void {
        if (self.usbcmd & CMD_RUN == 0) return;
        if (slot_id == 0) return self.runCommandRing(hid);
        if (slot_id > MAX_SLOTS) return;
        self.runTransferRing(@intCast(slot_id), @truncate(val & 0xff), hid);
    }

    /// Steps a ring pointer over one block, following a link to wherever it points and turning
    /// the cycle bit over where the link says to.
    fn advance(self: *const Xhci, ptr: *u64, cycle: *bool) void {
        ptr.* += 16;
        // A link at the end of a segment is followed at once, so that the caller always lands on
        // a block it can act on.
        var guard: usize = 0;
        while (guard < 8) : (guard += 1) {
            const trb = self.readTrb(ptr.*);
            if (trb.trbType() != TRB_LINK) return;
            ptr.* = trb.parameter & ~@as(u64, 0xf);
            if (trb.control & TRB_TOGGLE_CYCLE != 0) cycle.* = !cycle.*;
        }
    }

    fn runCommandRing(self: *Xhci, hid: *UsbHidComposite) void {
        self.crcr_lo |= CRCR_CRR;
        var guard: usize = 0;
        while (guard < 256) : (guard += 1) {
            const trb = self.readTrb(self.cmd_ptr);
            if (trb.cycle() != self.cmd_cycle) break; // the driver has queued nothing more
            const addr = self.cmd_ptr;
            const result = self.runCommand(trb, hid);
            self.queueEvent(.{
                .parameter = addr,
                .status = result.code << 24,
                .control = (TRB_COMMAND_COMPLETION << TRB_TYPE_SHIFT) | (@as(u32, result.slot_id) << 24),
            });
            self.advance(&self.cmd_ptr, &self.cmd_cycle);
        }
    }

    const CommandResult = struct { code: u32, slot_id: u8 = 0 };

    fn runCommand(self: *Xhci, trb: Trb, hid: *UsbHidComposite) CommandResult {
        const slot_id: u8 = @truncate((trb.control >> 24) & 0xff);
        return switch (trb.trbType()) {
            TRB_ENABLE_SLOT => self.enableSlot(),
            TRB_DISABLE_SLOT => blk: {
                if (slot_id == 0 or slot_id > MAX_SLOTS) break :blk .{ .code = COMP_TRB_ERROR };
                self.slot[slot_id] = .{};
                break :blk .{ .code = COMP_SUCCESS, .slot_id = slot_id };
            },
            TRB_ADDRESS_DEVICE => self.addressDevice(slot_id, trb, hid),
            TRB_CONFIGURE_ENDPOINT => self.configureEndpoint(slot_id, trb),
            TRB_EVALUATE_CONTEXT => .{ .code = COMP_SUCCESS, .slot_id = slot_id },
            TRB_RESET_ENDPOINT, TRB_STOP_ENDPOINT => .{ .code = COMP_SUCCESS, .slot_id = slot_id },
            TRB_SET_TR_DEQUEUE => self.setTrDequeue(slot_id, trb),
            TRB_RESET_DEVICE => blk: {
                if (slot_id == 0 or slot_id > MAX_SLOTS) break :blk .{ .code = COMP_TRB_ERROR };
                const keep = self.slot[slot_id];
                self.slot[slot_id] = .{
                    .enabled = keep.enabled,
                    .context = keep.context,
                    .root_port = keep.root_port,
                    .device = keep.device,
                };
                break :blk .{ .code = COMP_SUCCESS, .slot_id = slot_id };
            },
            TRB_NOOP_COMMAND => .{ .code = COMP_SUCCESS },
            else => .{ .code = COMP_TRB_ERROR },
        };
    }

    fn enableSlot(self: *Xhci) CommandResult {
        for (1..MAX_SLOTS + 1) |i| {
            if (self.slot[i].enabled) continue;
            self.slot[i] = .{ .enabled = true };
            return .{ .code = COMP_SUCCESS, .slot_id = @intCast(i) };
        }
        return .{ .code = COMP_TRB_ERROR };
    }

    fn dcbaap(self: *const Xhci) u64 {
        return (@as(u64, self.dcbaap_hi) << 32) | (self.dcbaap_lo & ~@as(u32, 0x3f));
    }

    /// Addresses the device on a slot's root port. The driver has filled in an input context
    /// saying which port that is and where the control endpoint's ring lives; what comes back is
    /// an output context with the address the controller chose.
    ///
    /// The `SET_ADDRESS` itself never reaches a transfer ring -- the controller puts it on the
    /// wire -- so it is handed to the device model here, or the device would never answer to the
    /// address the driver is about to use.
    fn addressDevice(self: *Xhci, slot_id: u8, trb: Trb, hid: *UsbHidComposite) CommandResult {
        if (slot_id == 0 or slot_id > MAX_SLOTS or !self.slot[slot_id].enabled) {
            return .{ .code = COMP_SLOT_NOT_ENABLED };
        }
        const input = trb.parameter & ~@as(u64, 0xf);
        if (input == 0) return .{ .code = COMP_PARAMETER_ERROR };
        const in_slot = input + CONTEXT_SIZE;
        const in_ep0 = in_slot + CONTEXT_SIZE;

        const root_port: u8 = @truncate((self.read32Guest(in_slot + 4) >> 16) & 0xff);
        if (root_port == 0 or root_port > MAX_PORTS) return .{ .code = COMP_PARAMETER_ERROR };

        const s = &self.slot[slot_id];
        s.root_port = root_port;
        s.device = self.port[root_port - 1].device;
        s.context = self.read64(self.dcbaap() + @as(u64, slot_id) * 8);

        // The control endpoint, whose ring the driver has just told us about.
        s.ep[1] = .{
            .running = true,
            .ep_type = EP_TYPE_CONTROL,
            .ring = self.read64(in_ep0 + 8) & ~@as(u64, 0xf),
            .cycle = self.read32Guest(in_ep0 + 8) & 1 != 0,
        };

        // A `BSR` of one asks for the device to be left at its default address rather than given
        // one, which is how the driver reads a descriptor before it knows the maximum packet size.
        const block_set_address = trb.control & (1 << 9) != 0;
        s.address = if (block_set_address) 0 else slot_id;
        if (!block_set_address) {
            if (s.device) |target| {
                _ = hid.handleTargetSetup(target, .{ 0x00, 0x05, s.address, 0, 0, 0, 0, 0 });
            }
        }

        // The output context the driver reads back: the port and speed it asked for, the address
        // given, and the state that address puts the slot in.
        self.write32Guest(s.context, (SPEED_FULL << 20) | (1 << 27));
        self.write32Guest(s.context + 4, @as(u32, root_port) << 16);
        self.write32Guest(s.context + 8, 0);
        const state: u32 = if (block_set_address) SLOT_STATE_DEFAULT else SLOT_STATE_ADDRESSED;
        self.write32Guest(s.context + 12, (state << 27) | s.address);
        // And the control endpoint, running, with the ring it was given.
        self.write32Guest(s.context + CONTEXT_SIZE, (self.read32Guest(in_ep0) & ~@as(u32, 0x7)) | EP_STATE_RUNNING);
        self.write32Guest(s.context + CONTEXT_SIZE + 4, self.read32Guest(in_ep0 + 4));
        self.write64(s.context + CONTEXT_SIZE + 8, self.read64(in_ep0 + 8));
        return .{ .code = COMP_SUCCESS, .slot_id = slot_id };
    }

    /// Turns on the endpoints an input context's add flags name, and turns off the ones its drop
    /// flags do. Each endpoint's ring comes from its own context.
    fn configureEndpoint(self: *Xhci, slot_id: u8, trb: Trb) CommandResult {
        if (slot_id == 0 or slot_id > MAX_SLOTS or !self.slot[slot_id].enabled) {
            return .{ .code = COMP_SLOT_NOT_ENABLED };
        }
        const s = &self.slot[slot_id];
        // A deconfigure asks for every endpoint but the control one to go.
        if (trb.control & (1 << 9) != 0) {
            for (2..s.ep.len) |dci| s.ep[dci] = .{};
            self.write32Guest(s.context + 12, (@as(u32, SLOT_STATE_ADDRESSED) << 27) | s.address);
            return .{ .code = COMP_SUCCESS, .slot_id = slot_id };
        }

        const input = trb.parameter & ~@as(u64, 0xf);
        if (input == 0) return .{ .code = COMP_PARAMETER_ERROR };
        const drop = self.read32Guest(input);
        const add = self.read32Guest(input + 4);

        for (2..s.ep.len) |dci| {
            const bit = @as(u32, 1) << @intCast(dci);
            if (drop & bit != 0) s.ep[dci] = .{};
            if (add & bit == 0) continue;
            const in_ep = input + CONTEXT_SIZE * (1 + dci);
            const info = self.read32Guest(in_ep + 4);
            s.ep[dci] = .{
                .running = true,
                .ep_type = @truncate((info >> 3) & 0x7),
                .ring = self.read64(in_ep + 8) & ~@as(u64, 0xf),
                .cycle = self.read32Guest(in_ep + 8) & 1 != 0,
            };
            // The output context says the endpoint is running, with what it was configured
            // with. The rest of that first word is kept as the driver wrote it, the polling
            // interval among it: the driver reads the interval back from here and puts it in
            // every transfer it queues, so a word of its own invention leaves it with none.
            const out_ep = s.context + CONTEXT_SIZE * dci;
            self.write32Guest(out_ep, (self.read32Guest(in_ep) & ~@as(u32, 0x7)) | EP_STATE_RUNNING);
            self.write32Guest(out_ep + 4, info);
            self.write64(out_ep + 8, self.read64(in_ep + 8));
        }
        self.write32Guest(s.context + 12, (@as(u32, SLOT_STATE_CONFIGURED) << 27) | s.address);
        return .{ .code = COMP_SUCCESS, .slot_id = slot_id };
    }

    fn setTrDequeue(self: *Xhci, slot_id: u8, trb: Trb) CommandResult {
        if (slot_id == 0 or slot_id > MAX_SLOTS) return .{ .code = COMP_TRB_ERROR };
        const dci = (trb.control >> 16) & 0x1f;
        if (dci == 0 or dci >= self.slot[slot_id].ep.len) return .{ .code = COMP_TRB_ERROR };
        const ep = &self.slot[slot_id].ep[dci];
        ep.ring = trb.parameter & ~@as(u64, 0xf);
        ep.cycle = trb.parameter & 1 != 0;
        ep.waiting = false;
        return .{ .code = COMP_SUCCESS, .slot_id = slot_id };
    }

    // ---- Transfers ----

    fn runTransferRing(self: *Xhci, slot_id: u8, dci: u8, hid: *UsbHidComposite) void {
        if (dci == 0 or dci >= self.slot[slot_id].ep.len) return;
        if (!self.slot[slot_id].enabled or !self.slot[slot_id].ep[dci].running) return;
        var guard: usize = 0;
        while (guard < 256) : (guard += 1) {
            const ep = &self.slot[slot_id].ep[dci];
            const trb = self.readTrb(ep.ring);
            if (trb.cycle() != ep.cycle) break;
            if (!self.runTransferTrb(slot_id, dci, trb, hid)) break;
            const ep2 = &self.slot[slot_id].ep[dci];
            self.advance(&ep2.ring, &ep2.cycle);
        }
    }

    /// Runs one block of a transfer ring. False means the block could not be finished yet -- an
    /// interrupt endpoint with no report to give -- and the ring stops there until something
    /// arrives for it.
    fn runTransferTrb(self: *Xhci, slot_id: u8, dci: u8, trb: Trb, hid: *UsbHidComposite) bool {
        const addr = self.slot[slot_id].ep[dci].ring;
        const target = self.slot[slot_id].device;
        switch (trb.trbType()) {
            TRB_SETUP => {
                // The eight bytes of the request are in the block itself rather than behind a
                // pointer, which is what the immediate-data bit says.
                var setup: [8]u8 = undefined;
                std.mem.writeInt(u64, &setup, trb.parameter, .little);
                var code = COMP_SUCCESS;
                if (target) |t| {
                    if (!hid.handleTargetSetup(t, setup)) code = COMP_STALL;
                } else {
                    code = COMP_STALL;
                }
                self.completeTransfer(slot_id, dci, addr, trb, 0, code);
                return true;
            },
            TRB_DATA, TRB_NORMAL => {
                const len: usize = trb.status & 0x1_ffff;
                var moved: usize = 0;
                var code = COMP_SUCCESS;
                if (target) |t| {
                    if (trb.control & TRB_DIR_IN != 0 or trb.trbType() == TRB_NORMAL) {
                        moved = self.deviceIn(t, dci, trb, len, hid) orelse {
                            // Nothing to report yet. The block stays where it is.
                            self.slot[slot_id].ep[dci].waiting = true;
                            return false;
                        };
                    } else {
                        const buf = self.bufferSlice(trb.parameter, len);
                        hid.writeTargetControlData(t, buf);
                        moved = buf.len;
                    }
                } else {
                    code = COMP_STALL;
                }
                if (code == COMP_SUCCESS and moved < len) code = COMP_SHORT_PACKET;
                self.completeTransfer(slot_id, dci, addr, trb, len - @min(moved, len), code);
                return true;
            },
            TRB_STATUS => {
                self.completeTransfer(slot_id, dci, addr, trb, 0, COMP_SUCCESS);
                return true;
            },
            TRB_LINK => return true,
            // A no-op on a transfer ring, and anything else, is simply completed.
            else => {
                self.completeTransfer(slot_id, dci, addr, trb, 0, COMP_SUCCESS);
                return true;
            },
        }
    }

    /// Fills a transfer's buffer from the device, giving the number of bytes moved, or null when
    /// the device has nothing to give. A control transfer's data comes from whatever the last
    /// request left ready; an interrupt endpoint's is the next report.
    fn deviceIn(
        self: *Xhci,
        target: UsbHidComposite.TargetDevice,
        dci: u8,
        trb: Trb,
        len: usize,
        hid: *UsbHidComposite,
    ) ?usize {
        if (dci == 1) {
            const buf = self.bufferSlice(trb.parameter, len);
            return hid.readTargetControlData(target, buf);
        }
        // An interrupt endpoint, which is where the reports come from.
        switch (target) {
            .kbd => {
                const report = hid.popKbdReport() orelse return null;
                const buf = self.bufferSlice(trb.parameter, @min(len, report.len));
                @memcpy(buf, report[0..buf.len]);
                return buf.len;
            },
            .mouse => {
                const report = hid.popMouseReport() orelse return null;
                const buf = self.bufferSlice(trb.parameter, @min(len, report.len));
                @memcpy(buf, report[0..buf.len]);
                return buf.len;
            },
            else => return null,
        }
    }

    /// Tells the driver a block finished, if it asked to hear about it. A short transfer is
    /// always reported, since the driver has to know how much arrived.
    fn completeTransfer(
        self: *Xhci,
        slot_id: u8,
        dci: u8,
        addr: u64,
        trb: Trb,
        residual: usize,
        code: u32,
    ) void {
        const wants_event = trb.control & TRB_IOC != 0 or code != COMP_SUCCESS;
        if (!wants_event) return;
        self.queueEvent(.{
            .parameter = addr,
            .status = (code << 24) | @as(u32, @intCast(residual & 0xff_ffff)),
            .control = (TRB_TRANSFER_EVENT << TRB_TYPE_SHIFT) |
                (@as(u32, slot_id) << 24) | (@as(u32, dci) << 16),
        });
    }

    /// Gives the endpoints that are waiting on a report whatever has arrived since, and brings
    /// the ports into step with what is plugged in. The SoC calls this on every frame, which is
    /// what turns a key press into a transfer the guest sees.
    pub fn poll(self: *Xhci, ram: []u8, hid: *UsbHidComposite) void {
        self.ram = ram;
        self.syncPorts(hid);
        if (self.usbcmd & CMD_RUN == 0) return;
        for (1..MAX_SLOTS + 1) |slot_id| {
            if (!self.slot[slot_id].enabled) continue;
            for (2..self.slot[slot_id].ep.len) |dci| {
                if (!self.slot[slot_id].ep[dci].waiting) continue;
                self.slot[slot_id].ep[dci].waiting = false;
                self.runTransferRing(@intCast(slot_id), @intCast(dci), hid);
            }
        }
    }
};

test "the capability registers describe a controller a driver can use" {
    var xhci: Xhci = undefined;
    xhci.init();

    const cap = xhci.read32(0x00, 0);
    try std.testing.expectEqual(Xhci.CAPLENGTH, cap & 0xff);
    try std.testing.expectEqual(Xhci.HCIVERSION, cap >> 16);

    const hcs1 = xhci.read32(0x04, 0);
    try std.testing.expectEqual(@as(u32, Xhci.MAX_SLOTS), hcs1 & 0xff);
    try std.testing.expectEqual(@as(u32, 1), (hcs1 >> 8) & 0x7ff); // one interrupter
    try std.testing.expectEqual(@as(u32, Xhci.MAX_PORTS), hcs1 >> 24);

    // 64-bit capable with 32-byte contexts, and the extended capabilities where we put them.
    const hcc1 = xhci.read32(0x10, 0);
    try std.testing.expectEqual(@as(u32, 1), hcc1 & 1);
    try std.testing.expectEqual(@as(u32, 0), (hcc1 >> 2) & 1);
    try std.testing.expectEqual(Xhci.XECP / 4, hcc1 >> 16);

    try std.testing.expectEqual(Xhci.DBOFF, xhci.read32(0x14, 0));
    try std.testing.expectEqual(Xhci.RTSOFF, xhci.read32(0x18, 0));

    // Halted and not yet ready, which is what the driver resets from.
    try std.testing.expect(xhci.read32(Xhci.CAPLENGTH + Xhci.OP_USBSTS, 0) & Xhci.STS_HCH != 0);
    // And ready: a driver waits for that bit to drop before it touches anything else.
    try std.testing.expect(xhci.read32(Xhci.CAPLENGTH + Xhci.OP_USBSTS, 0) & Xhci.STS_CNR == 0);

    // The frame counter follows the board's clock, a microframe every 125 us.
    try std.testing.expectEqual(@as(u32, 0), xhci.read32(Xhci.RTSOFF, 0));
    try std.testing.expectEqual(@as(u32, 8), xhci.read32(Xhci.RTSOFF, 1_000));
    try std.testing.expectEqual(@as(u32, 0x3fff), xhci.read32(Xhci.RTSOFF, 0x3fff * 125));
}

test "the extended capabilities split the ports between USB 2 and USB 3" {
    var xhci: Xhci = undefined;
    xhci.init();

    const first = xhci.read32(Xhci.XECP, 0);
    try std.testing.expectEqual(@as(u32, 0x02), first & 0xff); // supported protocol
    try std.testing.expectEqual(@as(u32, 0x0200), first >> 16); // USB 2.0
    const next = (first >> 8) & 0xff;
    try std.testing.expectEqual(@as(u32, 4), next); // four words along

    const ports2 = xhci.read32(Xhci.XECP + 0x08, 0);
    try std.testing.expectEqual(@as(u32, 1), ports2 & 0xff);
    try std.testing.expectEqual(@as(u32, Xhci.NUM_USB2_PORTS), (ports2 >> 8) & 0xff);

    const second = xhci.read32(Xhci.XECP + next * 4, 0);
    try std.testing.expectEqual(@as(u32, 0x02), second & 0xff);
    try std.testing.expectEqual(@as(u32, 0x0300), second >> 16); // USB 3.0
    try std.testing.expectEqual(@as(u32, 0), (second >> 8) & 0xff); // the last one

    const ports3 = xhci.read32(Xhci.XECP + next * 4 + 0x08, 0);
    try std.testing.expectEqual(@as(u32, Xhci.NUM_USB2_PORTS + 1), ports3 & 0xff);
    try std.testing.expectEqual(@as(u32, Xhci.NUM_USB3_PORTS), (ports3 >> 8) & 0xff);
}

/// Drives the controller the way a driver does, so that a test can get as far as reading from a
/// device without a kernel. The addresses are a tidy map of the test's own RAM: one page each for
/// the device context base address array, the command ring, the event ring segment table and its
/// one segment, and the contexts and rings below those.
const TestHarness = struct {
    const DCBAA = 0x1000;
    const CMD_RING = 0x2000;
    const ERST = 0x3000;
    const EVENT_RING = 0x4000;
    const EVENT_TRBS = 64;
    const DEV_CONTEXT = 0x5000;
    const IN_CONTEXT = 0x6000;
    const EP0_RING = 0x7000;
    const DATA_BUF = 0x8000;
    const INT_RING = 0x9000;
    const REPORT_BUF = 0xa000;

    ram: []u8,
    hid: UsbHidComposite,
    /// A clock of its own, moved on a microframe at each access, so the frame counter advances.
    micros: u64,
    xhci: Xhci,
    /// Where the test has read up to on the event ring, which is what the driver's own dequeue
    /// pointer would be.
    event_read: u32 = 0,
    cmd_next: u64 = CMD_RING,
    ep0_next: u64 = EP0_RING,
    int_next: u64 = INT_RING,

    fn init(ram: []u8) TestHarness {
        @memset(ram, 0);
        var h = TestHarness{ .ram = ram, .hid = .{}, .xhci = undefined, .micros = 0 };
        h.xhci.init();
        h.xhci.attachDefaultDevices();
        // A Pi 4's keyboard and mouse hang off the controller itself, with no hub chip.
        h.hid.direct_ports = true;
        h.hid.keyboard_connected = true;
        h.hid.mouse_connected = true;
        return h;
    }

    fn wr(self: *TestHarness, offset: u32, val: u32) void {
        self.micros += 125;
        self.xhci.write32(offset, val, self.ram, &self.hid, self.micros);
    }

    fn rd(self: *TestHarness, offset: u32) u32 {
        self.micros += 125;
        return self.xhci.read32(offset, self.micros);
    }

    fn op(offset: u32) u32 {
        return Xhci.CAPLENGTH + offset;
    }

    fn ir(offset: u32) u32 {
        return Xhci.RTSOFF + 0x20 + offset;
    }

    fn portsc(port: u8) u32 {
        return op(Xhci.OP_PORT_BASE + (@as(u32, port) - 1) * 0x10);
    }

    fn putTrb(self: *TestHarness, addr: u64, param: u64, status: u32, control: u32) void {
        const a: usize = @intCast(addr);
        std.mem.writeInt(u64, self.ram[a..][0..8], param, .little);
        std.mem.writeInt(u32, self.ram[a + 8 ..][0..4], status, .little);
        std.mem.writeInt(u32, self.ram[a + 12 ..][0..4], control, .little);
    }

    fn trbAt(self: *const TestHarness, addr: u64) Xhci.Trb {
        const a: usize = @intCast(addr);
        return .{
            .parameter = std.mem.readInt(u64, self.ram[a..][0..8], .little),
            .status = std.mem.readInt(u32, self.ram[a + 8 ..][0..4], .little),
            .control = std.mem.readInt(u32, self.ram[a + 12 ..][0..4], .little),
        };
    }

    fn put32(self: *TestHarness, addr: u64, val: u32) void {
        const a: usize = @intCast(addr);
        std.mem.writeInt(u32, self.ram[a..][0..4], val, .little);
    }

    fn get32(self: *const TestHarness, addr: u64) u32 {
        const a: usize = @intCast(addr);
        return std.mem.readInt(u32, self.ram[a..][0..4], .little);
    }

    /// Brings the controller up the way a driver does: reset it, tell it where its rings are,
    /// enable the interrupter, and start it.
    fn start(self: *TestHarness) void {
        self.wr(op(Xhci.OP_USBCMD), Xhci.CMD_HCRST);
        self.wr(op(Xhci.OP_CONFIG), Xhci.MAX_SLOTS);
        self.wr(op(Xhci.OP_DCBAAP_LO), DCBAA);
        self.wr(op(Xhci.OP_DCBAAP_HI), 0);
        self.put32(DCBAA + 8, DEV_CONTEXT); // slot 1's device context
        // One event ring segment, of `EVENT_TRBS` blocks.
        std.mem.writeInt(u64, self.ram[ERST..][0..8], EVENT_RING, .little);
        self.put32(ERST + 8, EVENT_TRBS);
        self.wr(ir(Xhci.IR_ERSTSZ), 1);
        self.wr(ir(Xhci.IR_ERDP_LO), EVENT_RING);
        self.wr(ir(Xhci.IR_ERDP_HI), 0);
        self.wr(ir(Xhci.IR_ERSTBA_LO), ERST);
        self.wr(ir(Xhci.IR_ERSTBA_HI), 0);
        self.wr(ir(Xhci.IR_IMAN), Xhci.IMAN_IE);
        // The command ring, with its cycle state matching the blocks the test will write.
        self.wr(op(Xhci.OP_CRCR_HI), 0);
        self.wr(op(Xhci.OP_CRCR_LO), CMD_RING | Xhci.CRCR_RCS);
        self.wr(op(Xhci.OP_USBCMD), Xhci.CMD_RUN | Xhci.CMD_INTE);
    }

    /// The next event the controller has written, or null if it has written none.
    fn nextEvent(self: *TestHarness) ?Xhci.Trb {
        const addr = EVENT_RING + @as(u64, self.event_read) * 16;
        const trb = self.trbAt(addr);
        if (!trb.cycle()) return null; // the controller has not reached here yet
        self.event_read = (self.event_read + 1) % EVENT_TRBS;
        return trb;
    }

    /// Puts a command on the command ring and rings the controller's doorbell for it.
    fn command(self: *TestHarness, param: u64, control: u32) void {
        self.putTrb(self.cmd_next, param, 0, control | Xhci.TRB_CYCLE);
        self.cmd_next += 16;
        self.wr(Xhci.DBOFF, 0);
    }

    /// Resets a port so that the device on it can be addressed, as a driver does once it sees a
    /// connection there.
    fn resetPort(self: *TestHarness, port: u8) void {
        self.wr(portsc(port), Xhci.PORTSC_PP | Xhci.PORTSC_PR);
    }

    /// Reads past whatever the controller has already reported, so that a test can go on to the
    /// thing it is about. Gives how many it read.
    fn drain(self: *TestHarness) usize {
        var n: usize = 0;
        while (self.nextEvent()) |_| n += 1;
        return n;
    }
};

test "a driver can bring the controller up and find the keyboard on a root port" {
    var ram: [64 * 1024]u8 = undefined;
    var h = TestHarness.init(&ram);
    h.start();

    // Starting the controller clears its halt, and the keyboard's port reports a connection that
    // has changed since the driver last looked.
    try std.testing.expect(h.rd(TestHarness.op(Xhci.OP_USBSTS)) & Xhci.STS_HCH == 0);
    const p1 = h.rd(TestHarness.portsc(1));
    try std.testing.expect(p1 & Xhci.PORTSC_CCS != 0);
    try std.testing.expect(p1 & Xhci.PORTSC_CSC != 0);

    // Both changes were reported on the event ring, each naming the port it happened on: the
    // keyboard is on port 1 and the mouse on port 2, each straight off the controller.
    const ev = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_PORT_STATUS_CHANGE), ev.trbType());
    try std.testing.expectEqual(@as(u64, 1), (ev.parameter >> 24) & 0xff);
    const ev_mouse = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_PORT_STATUS_CHANGE), ev_mouse.trbType());
    try std.testing.expectEqual(@as(u64, 2), (ev_mouse.parameter >> 24) & 0xff);
    try std.testing.expectEqual(@as(usize, 0), h.drain()); // and nothing else

    // And the controller asked for its interrupt, which is what the driver is waiting on.
    try std.testing.expect(h.xhci.irq);

    // The USB 3 ports have nothing in them.
    try std.testing.expectEqual(@as(u32, 0), h.rd(TestHarness.portsc(5)) & Xhci.PORTSC_CCS);
}

test "resetting a port enables it and reports the device's speed" {
    var ram: [64 * 1024]u8 = undefined;
    var h = TestHarness.init(&ram);
    h.start();
    _ = h.drain(); // the connections

    h.resetPort(1);
    const p1 = h.rd(TestHarness.portsc(1));
    try std.testing.expect(p1 & Xhci.PORTSC_PED != 0);
    try std.testing.expect(p1 & Xhci.PORTSC_PRC != 0);
    try std.testing.expect(p1 & Xhci.PORTSC_PR == 0); // the reset is over
    try std.testing.expectEqual(Xhci.SPEED_FULL, (p1 >> Xhci.PORTSC_SPEED_SHIFT) & 0xf);

    const ev = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_PORT_STATUS_CHANGE), ev.trbType());

    // Clearing the change bits leaves the port enabled and connected: `PED` is cleared by
    // writing a one, so a driver that means to keep it has to write that bit as zero.
    h.wr(TestHarness.portsc(1), Xhci.PORTSC_PP | Xhci.PORTSC_PRC | Xhci.PORTSC_CSC);
    const after = h.rd(TestHarness.portsc(1));
    try std.testing.expect(after & Xhci.PORTSC_PED != 0);
    try std.testing.expect(after & Xhci.PORTSC_CCS != 0);
    try std.testing.expect(after & (Xhci.PORTSC_PRC | Xhci.PORTSC_CSC) == 0);
}

test "a slot is enabled and the device on its port is addressed" {
    var ram: [64 * 1024]u8 = undefined;
    var h = TestHarness.init(&ram);
    h.start();
    _ = h.drain();
    h.resetPort(1);
    _ = h.drain();

    // Enable Slot, which comes back with the slot the controller gave out.
    h.command(0, Xhci.TRB_ENABLE_SLOT << Xhci.TRB_TYPE_SHIFT);
    const ev = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_COMMAND_COMPLETION), ev.trbType());
    try std.testing.expectEqual(Xhci.COMP_SUCCESS, ev.status >> 24);
    const slot: u8 = @truncate(ev.control >> 24);
    try std.testing.expectEqual(@as(u8, 1), slot);

    // Address Device: the input context says which root port the device is on and where the
    // control endpoint's ring is.
    const in_slot = TestHarness.IN_CONTEXT + Xhci.CONTEXT_SIZE;
    const in_ep0 = in_slot + Xhci.CONTEXT_SIZE;
    h.put32(TestHarness.IN_CONTEXT + 4, 0b11); // add the slot and the control endpoint
    h.put32(in_slot + 4, 1 << 16); // root hub port 1
    h.put32(in_ep0 + 4, (Xhci.EP_TYPE_CONTROL << 3) | (8 << 16));
    h.put32(in_ep0 + 8, TestHarness.EP0_RING | 1); // the ring, cycle state one
    h.command(
        TestHarness.IN_CONTEXT,
        (Xhci.TRB_ADDRESS_DEVICE << Xhci.TRB_TYPE_SHIFT) | (@as(u32, slot) << 24),
    );
    const ev2 = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(Xhci.COMP_SUCCESS, ev2.status >> 24);

    // The output context the driver reads back says the device is addressed, and with what.
    const state = h.get32(TestHarness.DEV_CONTEXT + 12);
    try std.testing.expectEqual(Xhci.SLOT_STATE_ADDRESSED, state >> 27);
    try std.testing.expectEqual(@as(u32, 1), state & 0xff);

    // The controller put the `SET_ADDRESS` on the wire, so the keyboard answers to it now. That
    // request never appears on a transfer ring, so nothing else could have told the device.
    try std.testing.expectEqual(@as(u7, 1), h.hid.kbd_addr);
}

test "a control transfer reads a descriptor from the device on the slot's port" {
    var ram: [64 * 1024]u8 = undefined;
    var h = TestHarness.init(&ram);
    h.start();
    _ = h.drain();
    h.resetPort(1);
    _ = h.drain();
    h.command(0, Xhci.TRB_ENABLE_SLOT << Xhci.TRB_TYPE_SHIFT);
    _ = h.drain();
    const in_slot = TestHarness.IN_CONTEXT + Xhci.CONTEXT_SIZE;
    const in_ep0 = in_slot + Xhci.CONTEXT_SIZE;
    h.put32(in_slot + 4, 1 << 16);
    h.put32(in_ep0 + 4, (Xhci.EP_TYPE_CONTROL << 3) | (8 << 16));
    h.put32(in_ep0 + 8, TestHarness.EP0_RING | 1);
    h.command(
        TestHarness.IN_CONTEXT,
        (Xhci.TRB_ADDRESS_DEVICE << Xhci.TRB_TYPE_SHIFT) | (1 << 24),
    );
    _ = h.drain();

    // GET_DESCRIPTOR for the device descriptor, as three blocks on the control endpoint's ring:
    // the request, where the answer goes, and the status that ends it.
    const setup = [8]u8{ 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00 };
    h.putTrb(
        TestHarness.EP0_RING,
        std.mem.readInt(u64, &setup, .little),
        8,
        (Xhci.TRB_SETUP << Xhci.TRB_TYPE_SHIFT) | Xhci.TRB_IDT | Xhci.TRB_CYCLE,
    );
    h.putTrb(
        TestHarness.EP0_RING + 16,
        TestHarness.DATA_BUF,
        18,
        (Xhci.TRB_DATA << Xhci.TRB_TYPE_SHIFT) | Xhci.TRB_DIR_IN | Xhci.TRB_CYCLE,
    );
    h.putTrb(
        TestHarness.EP0_RING + 32,
        0,
        0,
        (Xhci.TRB_STATUS << Xhci.TRB_TYPE_SHIFT) | Xhci.TRB_IOC | Xhci.TRB_CYCLE,
    );
    h.wr(Xhci.DBOFF + 4, 1); // slot 1, the control endpoint

    // The descriptor the keyboard answered with landed in the buffer: eighteen bytes of it, and
    // the first two say so.
    try std.testing.expectEqual(@as(u8, 18), ram[TestHarness.DATA_BUF]);
    try std.testing.expectEqual(@as(u8, 1), ram[TestHarness.DATA_BUF + 1]);

    // The status block asked to be reported, and was, against the slot and endpoint it ran on.
    const ev = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_TRANSFER_EVENT), ev.trbType());
    try std.testing.expectEqual(Xhci.COMP_SUCCESS, ev.status >> 24);
    try std.testing.expectEqual(@as(u32, 1), ev.control >> 24);
    try std.testing.expectEqual(@as(u32, 1), (ev.control >> 16) & 0x1f);
    try std.testing.expectEqual(TestHarness.EP0_RING + 32, ev.parameter);
}

test "an interrupt endpoint waits for a key and reports it when one is pressed" {
    var ram: [64 * 1024]u8 = undefined;
    var h = TestHarness.init(&ram);
    h.start();
    _ = h.drain();
    h.resetPort(1);
    _ = h.drain();
    h.command(0, Xhci.TRB_ENABLE_SLOT << Xhci.TRB_TYPE_SHIFT);
    _ = h.drain();
    const in_slot = TestHarness.IN_CONTEXT + Xhci.CONTEXT_SIZE;
    const in_ep0 = in_slot + Xhci.CONTEXT_SIZE;
    h.put32(in_slot + 4, 1 << 16);
    h.put32(in_ep0 + 4, (Xhci.EP_TYPE_CONTROL << 3) | (8 << 16));
    h.put32(in_ep0 + 8, TestHarness.EP0_RING | 1);
    h.command(TestHarness.IN_CONTEXT, (Xhci.TRB_ADDRESS_DEVICE << Xhci.TRB_TYPE_SHIFT) | (1 << 24));
    _ = h.drain();

    // Configure the keyboard's interrupt endpoint: endpoint 1 IN, which is device context index 3.
    const dci = 3;
    const in_ep = TestHarness.IN_CONTEXT + Xhci.CONTEXT_SIZE * (1 + dci);
    h.put32(TestHarness.IN_CONTEXT, 0); // drop nothing
    h.put32(TestHarness.IN_CONTEXT + 4, 1 << dci);
    // Polled every eighth microframe, which is every millisecond.
    h.put32(in_ep, 3 << 16);
    h.put32(in_ep + 4, (Xhci.EP_TYPE_INTERRUPT_IN << 3) | (8 << 16));
    h.put32(in_ep + 8, TestHarness.INT_RING | 1);
    h.command(
        TestHarness.IN_CONTEXT,
        (Xhci.TRB_CONFIGURE_ENDPOINT << Xhci.TRB_TYPE_SHIFT) | (1 << 24),
    );
    const cfg = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(Xhci.COMP_SUCCESS, cfg.status >> 24);
    // The driver reads back a configured slot with that endpoint running.
    try std.testing.expectEqual(
        Xhci.SLOT_STATE_CONFIGURED,
        h.get32(TestHarness.DEV_CONTEXT + 12) >> 27,
    );
    // Running, and still polled as often as it asked: the driver reads that interval back and
    // puts it in every transfer it queues, so the controller must not write over it.
    try std.testing.expectEqual(
        (3 << 16) | @as(u32, Xhci.EP_STATE_RUNNING),
        h.get32(TestHarness.DEV_CONTEXT + Xhci.CONTEXT_SIZE * dci),
    );

    // A block waiting for a report. Nothing has been typed, so nothing completes: the endpoint
    // holds the block rather than answering with an empty one.
    h.putTrb(
        TestHarness.INT_RING,
        TestHarness.REPORT_BUF,
        8,
        (Xhci.TRB_NORMAL << Xhci.TRB_TYPE_SHIFT) | Xhci.TRB_IOC | Xhci.TRB_CYCLE,
    );
    h.wr(Xhci.DBOFF + 4, dci);
    try std.testing.expectEqual(@as(usize, 0), h.drain());
    try std.testing.expect(h.xhci.slot[1].ep[dci].waiting);

    // Press a key. The next frame hands the report to the block that was waiting.
    h.hid.handleEvdevKey(30, true); // KEY_A
    h.xhci.poll(h.ram, &h.hid);

    const ev = h.nextEvent() orelse return error.NoEvent;
    try std.testing.expectEqual(@as(u32, Xhci.TRB_TRANSFER_EVENT), ev.trbType());
    try std.testing.expectEqual(Xhci.COMP_SUCCESS, ev.status >> 24);
    try std.testing.expectEqual(@as(u32, dci), (ev.control >> 16) & 0x1f);
    try std.testing.expectEqual(TestHarness.INT_RING, ev.parameter);
    // Eight bytes of report, so nothing was left over.
    try std.testing.expectEqual(@as(u32, 0), ev.status & 0xff_ffff);

    // And it is the keyboard's report for that key: no modifiers, 'a' in the first slot.
    try std.testing.expectEqual(@as(u8, 0), ram[TestHarness.REPORT_BUF]);
    try std.testing.expectEqual(@as(u8, 0x04), ram[TestHarness.REPORT_BUF + 2]);
}
