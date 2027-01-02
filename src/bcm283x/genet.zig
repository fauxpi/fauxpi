//! Broadcom GENET v5 gigabit Ethernet controller (`brcm,bcm2711-genet-v5`), the one a Pi 4 Model B
//! has its Ethernet socket on, with a BCM54213PE PHY at address 1 of its MDIO bus.
//!
//! The chip is one 64 KiB window of registers holding several blocks: the system block with the
//! revision the driver reads to tell which GENET it is, the UMAC with the MAC address and the
//! command register that starts it, two interrupt blocks, and the receive and transmit DMA. Each
//! DMA block begins with 256 descriptors of three words -- a length and status, and a 40-bit
//! address -- which is where it differs from a Pi's USB Ethernet chips: the descriptors live in
//! the controller, and only the frames themselves are in memory.
//!
//! Frames go to and come from the same `VirtualNetwork` those chips use, so an Ethernet Pi 4 is on
//! the same virtual network as a Pi 3 B+ and gets its address from the same DHCP server.

const std = @import("std");
const net_mod = @import("../usb/net.zig");
const vc_bus = @import("vc_bus.zig");

pub const Genet = struct {
    pub const BASE_ADDR: u32 = 0xfd58_0000;
    pub const SIZE: u32 = 0x1_0000;

    /// `GIC_SPI 157` and `GIC_SPI 158`, as the device tree gives them: one for each interrupt
    /// block. The first block reports the default ring and everything that is not a ring; the
    /// second reports the four priority transmit rings, a bit to a ring.
    pub const IRQ_ID_0: u32 = 32 + 157;
    pub const IRQ_ID_1: u32 = 32 + 158;

    // The blocks, as offsets into the window.
    const SYS_REV_CTRL = 0x000;
    const SYS_PORT_CTRL = 0x004;
    const SYS_RBUF_FLUSH_CTRL = 0x008;
    const INTRL2_0 = 0x200;
    const INTRL2_1 = 0x240;
    const UMAC = 0x800;
    const UMAC_CMD = UMAC + 0x008;
    const UMAC_MAC0 = UMAC + 0x00c;
    const UMAC_MAC1 = UMAC + 0x010;
    /// The MAC's own counters. Only the count of received frames is kept, because only that one
    /// answers a question the ring indices cannot: a driver that sees nothing arrive wants to
    /// know whether the wire was quiet or the engine refused what came off it. The rest of the
    /// block reads zero, which is what an invented number would be worth.
    const UMAC_MIB_RX_PKT = UMAC + 0x428;
    const UMAC_MIB_RX_END = UMAC + 0x570;
    const UMAC_MIB_CTRL = UMAC + 0x580;
    const UMAC_MDIO_CMD = UMAC + 0x614;
    /// The RGMII block, which is what joins the MAC to an external PHY, and the two buffer control
    /// registers that decide whether a status block is there at all.
    const EXT_RGMII_OOB_CTRL = 0x080 + 0x00c;
    const RBUF_CTRL = 0x300;
    const TBUF_CTRL = 0x600;

    // Each interrupt block: the status, two registers that set and clear it, and three more for
    // the mask. Reading either `set` register gives the status, as the driver's own reads expect.
    const L2_CPU_STAT = 0x00;
    const L2_CPU_SET = 0x04;
    const L2_CPU_CLEAR = 0x08;
    const L2_CPU_MASK_STATUS = 0x0c;
    const L2_CPU_MASK_SET = 0x10;
    const L2_CPU_MASK_CLEAR = 0x14;

    /// The first block reports that the link came up. The DMA is all in the second, which gives
    /// a transmit ring the bit of its own index and a receive ring that bit sixteen along.
    const IRQ_LINK_UP: u32 = 1 << 4;
    const IRQ1_RX_SHIFT: u5 = 16;

    /// 256 descriptors of three words each come before a DMA block's ring registers.
    const DESC_COUNT = 256;
    const DESC_WORDS = 3;
    const DESC_RAM = DESC_COUNT * DESC_WORDS * 4;
    const RDMA_DESC = 0x2000;
    const TDMA_DESC = 0x4000;
    const RDMA_RINGS = RDMA_DESC + DESC_RAM;
    const TDMA_RINGS = TDMA_DESC + DESC_RAM;
    /// The seventeen rings of 0x40 come before the block's own registers.
    const RING_SIZE = 0x40;
    const RING_COUNT = 17;
    const RINGS_SIZE = RING_SIZE * RING_COUNT;
    const RDMA_REGS = RDMA_RINGS + RINGS_SIZE;
    const TDMA_REGS = TDMA_RINGS + RINGS_SIZE;

    // A ring's own registers.
    /// The two index registers a ring has. The chip owns the first and the driver the second,
    /// whichever way the ring runs: on a transmit ring the chip's is the consumer index and the
    /// driver's the producer, and on a receive ring it is the other way about. The driver's own
    /// names say so -- `RDMA_PROD_INDEX` is spelled `TDMA_CONS_INDEX` -- and reading them the
    /// same way round for both directions leaves each side watching the other's index instead of
    /// its own, so a received frame is announced in the register the driver takes for its own and
    /// nothing is ever collected.
    const RING_CHIP_INDEX = 0x08;
    const RING_HOST_INDEX = 0x0c;
    const RING_BUF_SIZE = 0x10;
    const RING_START_ADDR = 0x14;
    const RING_END_ADDR = 0x1c;
    const RING_WRITE_PTR = 0x2c;

    /// The receive ring a driver gets if it enables none, which is only ever a fallback: every
    /// driver worth running enables one.
    const RX_RING = 0;

    // A DMA block's own registers, after its rings.
    const DMA_CTRL = 0x04;
    const DMA_STATUS = 0x08;

    // A descriptor's length and status word.
    const DESC_OWN: u32 = 0x8000;
    const DESC_EOP: u32 = 0x4000;
    const DESC_SOP: u32 = 0x2000;
    const DESC_LEN_SHIFT: u5 = 16;
    const DESC_LEN_MASK: u32 = 0x0fff;
    /// What asks the UniMAC to append the frame check sequence, and to pad a runt up to the
    /// minimum length while it is there. The driver sets it on every frame it sends.
    const DESC_TX_APPEND_CRC: u32 = 0x0040;

    // What `UMAC_CMD` has to say before anything moves. A direction enabled is not enough: the
    // UniMAC is clocked for the speed in this register and the RGMII block takes its transmit
    // clock from it, so a MAC left at the reset speed cannot talk to a PHY that negotiated a
    // gigabit. `CMD_SW_RESET` holds the whole thing still, and the kernel is careful to clear it
    // in a write of its own before enabling anything -- `bcmgenet_mii_setup` clears, waits two
    // microseconds, then enables -- which is why clearing and enabling together does not work.
    const CMD_TX_EN: u32 = 1 << 0;
    const CMD_RX_EN: u32 = 1 << 1;
    const CMD_SPEED_SHIFT: u5 = 2;
    const CMD_SPEED_MASK: u32 = 3;
    const CMD_SPEED_1000: u32 = 2;
    const CMD_SW_RESET: u32 = 1 << 13;

    /// The RGMII block as an external PHY needs it: the block switched on and the out-of-band
    /// signalling that would otherwise drive it switched off.
    const OOB_DISABLE: u32 = 1 << 5;
    const RGMII_MODE_EN: u32 = 1 << 6;

    /// The status blocks are not there until these say so, in each direction separately.
    const TBUF_64B_EN: u32 = 1 << 0;
    /// Ties the transmit side of the UniMAC to its own receive side, inside the chip. A driver
    /// with no cable, or no trust in the one it has, uses this to find out whether its rings work
    /// at all: the frame never reaches the PHY and arrives back as one received.
    const CMD_LCL_LOOP_EN: u32 = 1 << 15;
    const RBUF_64B_EN: u32 = 1 << 0;
    const RBUF_ALIGN_2B: u32 = 1 << 1;

    /// A DMA engine, and one of its rings. Both bits are needed: the engine arbitrates between
    /// rings and does not look at a ring that is not enabled.
    const DMA_EN: u32 = 1 << 0;
    const DMA_RING_BUF_EN_SHIFT: u5 = 1;

    /// GENET puts a 64-byte status block at the front of every buffer, in both directions: the
    /// driver turns both on (`TBUF_64B_EN` and `RBUF_64B_EN`) when it opens the interface and
    /// never turns them off, so the chip skips the block on the way out and writes one on the way
    /// in. `RBUF_ALIGN_2B` puts two more bytes in front of a received frame, so that its IP header
    /// lands on a four-byte boundary; the driver reserves the two together and reads the frame's
    /// length out of the block rather than out of the descriptor.
    const STATUS_BLOCK = 64;
    const RX_PAD = STATUS_BLOCK + 2;

    /// Where in the block the driver says what it wants checksummed, and what it says there. The
    /// start and the place to put the answer are both counted from the frame, not from the block.
    const TSB_CSUM_INFO = 52;
    const CSUM_LV: u32 = 1 << 31;
    const CSUM_START_SHIFT: u5 = 16;
    const CSUM_START_MASK: u32 = 0x7fff;
    const CSUM_OFFSET_MASK: u32 = 0x7fff;
    const CSUM_PROTO_UDP: u32 = 0x8000;

    /// Every register in the window, so that one the driver touches and this does not model reads
    /// back what was written to it rather than zero.
    words: [SIZE / 4]u32 = @splat(0),
    /// The PHY on the MDIO bus, which is all of the board's Ethernet that is not this chip.
    phy: Phy = .{},
    /// The virtual network the frames go to and come from.
    net: net_mod.VirtualNetwork = .{},
    /// What the MAC answers to, as the driver wrote it into `UMAC_MAC0` and `UMAC_MAC1`.
    mac: [6]u8 = net_mod.VirtualNetwork.DEFAULT_GUEST_MAC,
    /// Where the receive ring was last written to, which the driver follows with its own index.
    rx_write: u16 = 0,
    /// A frame being gathered from the transmit descriptors, between its first and its last.
    tx_len: usize = 0,
    tx_frame: [net_mod.VirtualNetwork.MAX_FRAME_LEN]u8 = undefined,

    /// The BCM54213PE: enough of one that the PHY driver finds it, auto-negotiates and reports a
    /// gigabit link, which is the only answer a simulated socket has to give.
    pub const Phy = struct {
        /// This board's PHY, where the device tree says to look for it.
        pub const ADDRESS: u5 = 1;
        pub const ID = 0x600d_84a2;

        control: u16 = 0x1140,
        advertise: u16 = 0x01e1,
        gig_control: u16 = 0x0300,

        /// The two bits of `BMCR` that take a PHY off the wire: isolated from the MII bus, or
        /// powered down. Both are how a driver parks a port it is not using, and both leave the
        /// PHY answering MDIO perfectly while the link behind it is gone.
        const PDOWN: u16 = 1 << 11;
        const ISOLATE: u16 = 1 << 10;

        /// `BMSR`: auto-negotiation is able, and unless the PHY has been parked the link is up,
        /// negotiation is done, and it can do everything.
        ///
        /// Parking has to be honoured here or it is not modelled at all. A driver that powers the
        /// PHY down and then waits for the link to drop would wait for ever against a status that
        /// always says yes -- and, worse, one that leaves a PHY parked by mistake would be told it
        /// has a link and never find out why nothing crosses it.
        /// Whether there is a link behind this PHY. There always is, unless the driver has
        /// parked it: a simulated socket has no cable to come out.
        fn linkUp(self: *const Phy) bool {
            return self.control & (PDOWN | ISOLATE) == 0;
        }

        fn status(self: *const Phy) u16 {
            // Extended capability, auto-negotiation able, and the extended status register that
            // says a gigabit link is there. These hold whatever the port is doing.
            const caps: u16 = 0x0001 | (1 << 3) | (1 << 8) | (1 << 14);
            if (!self.linkUp()) return caps;
            // Link up and negotiation complete.
            return caps | (1 << 2) | (1 << 5);
        }

        fn read(self: *const Phy, reg: u5) u16 {
            return switch (reg) {
                0x00 => self.control,
                0x01 => self.status(),
                0x02 => @truncate(ID >> 16),
                0x03 => @truncate(ID),
                0x04 => self.advertise,
                // The partner advertises everything this does, so the two settle on a gigabit
                0x05 => 0x01e1 | (1 << 14),
                0x09 => self.gig_control,
                // The partner can take a gigabit, full duplex, and the negotiation is resolved
                0x0a => (1 << 11) | (1 << 12) | (1 << 13),
                0x0f => 1 << 13,
                else => 0,
            };
        }

        fn write(self: *Phy, reg: u5, val: u16) void {
            switch (reg) {
                // A reset finishes before the driver can look, so the bit never reads back
                0x00 => self.control = val & ~@as(u16, 1 << 15),
                0x04 => self.advertise = val,
                0x09 => self.gig_control = val,
                else => {},
            }
        }
    };

    pub fn init(self: *Genet) void {
        self.* = .{};
        // The link is up from the start: there is always a cable, and nothing to unplug it.
        self.setIrq(IRQ_LINK_UP);
    }

    fn word(self: *Genet, offset: u32) *u32 {
        return &self.words[(offset & (SIZE - 1)) / 4];
    }

    fn setIrq(self: *Genet, bits: u32) void {
        self.word(INTRL2_0 + L2_CPU_STAT).* |= bits;
    }

    /// Whether an interrupt block is asking for its line: a status bit the mask does not cover.
    /// The mask registers hold a 1 for a line that is masked off.
    fn blockPending(self: *const Genet, block: u32) bool {
        const stat = self.words[(block + L2_CPU_STAT) / 4];
        const mask = self.words[(block + L2_CPU_MASK_STATUS) / 4];
        return stat & ~mask != 0;
    }

    pub fn irqPending(self: *const Genet) bool {
        return self.blockPending(INTRL2_0);
    }

    pub fn irqPending1(self: *const Genet) bool {
        return self.blockPending(INTRL2_1);
    }

    pub fn read32(self: *Genet, offset: u32) u32 {
        return switch (offset) {
            // Major 6 is a v5 to the driver, and the low half has to read zero or it takes it for
            // the revision of a PHY built into the chip and says so.
            SYS_REV_CTRL => 0x0600_0000,
            INTRL2_0 + L2_CPU_SET, INTRL2_0 + L2_CPU_CLEAR => self.words[(INTRL2_0 + L2_CPU_STAT) / 4],
            INTRL2_1 + L2_CPU_SET, INTRL2_1 + L2_CPU_CLEAR => self.words[(INTRL2_1 + L2_CPU_STAT) / 4],
            INTRL2_0 + L2_CPU_MASK_SET, INTRL2_0 + L2_CPU_MASK_CLEAR => self.words[(INTRL2_0 + L2_CPU_MASK_STATUS) / 4],
            INTRL2_1 + L2_CPU_MASK_SET, INTRL2_1 + L2_CPU_MASK_CLEAR => self.words[(INTRL2_1 + L2_CPU_MASK_STATUS) / 4],
            else => self.word(offset).*,
        };
    }

    pub fn write32(self: *Genet, offset: u32, val: u32, ram: []u8) void {
        switch (offset) {
            SYS_REV_CTRL => {},
            // A flush of either buffer is over as soon as it is asked for
            SYS_PORT_CTRL, SYS_RBUF_FLUSH_CTRL => self.word(offset).* = val,
            // Coming out of the soft reset and starting in one write does not start the chip.
            // The kernel splits the two deliberately -- clear, `udelay(2)`, then enable -- and a
            // model that let one write do both would let a driver which has not noticed look
            // perfect here and say nothing on a board.
            UMAC_CMD => {
                const held = self.word(UMAC_CMD).* & CMD_SW_RESET != 0;
                self.word(UMAC_CMD).* = if (held) val & ~(CMD_TX_EN | CMD_RX_EN) else val;
            },
            UMAC_MDIO_CMD => self.mdio(val),
            // The counters are read-only; the only way to move one is to hold its block in reset.
            UMAC_MIB_RX_PKT...UMAC_MIB_RX_END => {},
            UMAC_MIB_CTRL => {
                self.word(offset).* = val;
                if (val != 0) self.word(UMAC_MIB_RX_PKT).* = 0;
            },
            UMAC_MAC0 => {
                self.word(offset).* = val;
                self.mac[0] = @truncate(val >> 24);
                self.mac[1] = @truncate(val >> 16);
                self.mac[2] = @truncate(val >> 8);
                self.mac[3] = @truncate(val);
            },
            UMAC_MAC1 => {
                self.word(offset).* = val;
                self.mac[4] = @truncate(val >> 8);
                self.mac[5] = @truncate(val);
            },
            INTRL2_0 + L2_CPU_SET => self.word(INTRL2_0 + L2_CPU_STAT).* |= val,
            INTRL2_0 + L2_CPU_CLEAR => self.word(INTRL2_0 + L2_CPU_STAT).* &= ~val,
            INTRL2_0 + L2_CPU_MASK_SET => self.word(INTRL2_0 + L2_CPU_MASK_STATUS).* |= val,
            INTRL2_0 + L2_CPU_MASK_CLEAR => self.word(INTRL2_0 + L2_CPU_MASK_STATUS).* &= ~val,
            INTRL2_1 + L2_CPU_SET => self.word(INTRL2_1 + L2_CPU_STAT).* |= val,
            INTRL2_1 + L2_CPU_CLEAR => self.word(INTRL2_1 + L2_CPU_STAT).* &= ~val,
            INTRL2_1 + L2_CPU_MASK_SET => self.word(INTRL2_1 + L2_CPU_MASK_STATUS).* |= val,
            INTRL2_1 + L2_CPU_MASK_CLEAR => self.word(INTRL2_1 + L2_CPU_MASK_STATUS).* &= ~val,
            // Enabling or halting the DMA is done where it is asked for, and the status register
            // says so by reading as the inverse: a bit set there is a ring that has stopped. The
            // driver waits for that after clearing the control register and gives up if it never
            // comes, which leaves it unable to bring the interface up at all.
            TDMA_REGS + DMA_CTRL, RDMA_REGS + DMA_CTRL => {
                self.word(offset).* = val;
                self.word(offset - DMA_CTRL + DMA_STATUS).* = ~val;
            },
            else => {
                self.word(offset).* = val;
                // Sending is what bumping a transmit ring's producer index means
                if (offset >= TDMA_RINGS and offset < TDMA_REGS) {
                    const ring = (offset - TDMA_RINGS) / RING_SIZE;
                    if ((offset - TDMA_RINGS) % RING_SIZE == RING_HOST_INDEX) self.transmit(@intCast(ring), ram);
                }
            },
        }
    }

    /// One access on the MDIO bus, answered where it stands: the driver waits on the busy bit with
    /// a condition it tests before it sleeps, so clearing it here is answer enough.
    fn mdio(self: *Genet, val: u32) void {
        const phy_addr: u5 = @truncate((val >> 21) & 0x1f);
        const reg: u5 = @truncate((val >> 16) & 0x1f);
        const is_read = (val >> 26) & 3 == 2;
        var out = val & ~@as(u32, (1 << 29) | (1 << 28) | 0xffff);
        if (phy_addr != Phy.ADDRESS) {
            // Nothing answers at any other address, which is how the driver finds the one PHY
            out |= (1 << 28) | 0xffff;
        } else if (is_read) {
            out |= self.phy.read(reg);
        } else {
            self.phy.write(reg, @truncate(val));
        }
        self.word(UMAC_MDIO_CMD).* = out;
    }

    /// Whether the UniMAC is running at all: out of its soft reset, and clocked for the speed the
    /// PHY settled on. The model's PHY always negotiates a gigabit, so that is the speed asked for
    /// here; a MAC and a PHY disagreeing about speed is a wire that carries nothing.
    fn macRunning(self: *Genet) bool {
        const cmd = self.words[UMAC_CMD / 4];
        if (cmd & CMD_SW_RESET != 0) return false;
        // A MAC behind a parked PHY reaches nothing, however it is clocked. Without this the
        // model would carry frames for a driver that had powered its own PHY down, and the one
        // mistake it would never help anybody find is the one it was making itself.
        if (!self.phy.linkUp()) return false;
        return (cmd >> CMD_SPEED_SHIFT) & CMD_SPEED_MASK == CMD_SPEED_1000;
    }

    /// Whether the port is joined to its PHY. A Pi 4's is external and reached over RGMII, which
    /// is a block of its own that has to be switched on; until it is, the MAC is talking to
    /// nothing, however much of it is enabled.
    fn portJoined(self: *Genet) bool {
        const oob = self.words[EXT_RGMII_OOB_CTRL / 4];
        return oob & RGMII_MODE_EN != 0 and oob & OOB_DISABLE == 0;
    }

    /// Whether a DMA engine will look at this ring.
    fn dmaRunning(self: *Genet, regs: u32, ring: u32) bool {
        const ctrl = self.words[(regs + DMA_CTRL) / 4];
        if (ctrl & DMA_EN == 0) return false;
        return ctrl & (@as(u32, 1) << @intCast(ring + DMA_RING_BUF_EN_SHIFT)) != 0;
    }

    /// How much the chip puts in front of a received frame, which is nothing until the driver asks
    /// for it: the 64-byte status block and then the two bytes that land an IP header on a
    /// four-byte boundary, each switched on separately.
    fn rxPad(self: *Genet) u32 {
        const rbuf = self.words[RBUF_CTRL / 4];
        var pad: u32 = 0;
        if (rbuf & RBUF_64B_EN != 0) pad += STATUS_BLOCK;
        if (rbuf & RBUF_ALIGN_2B != 0) pad += 2;
        return pad;
    }

    fn ringWord(self: *Genet, rings: u32, ring: u32, reg: u32) *u32 {
        return self.word(rings + ring * RING_SIZE + reg);
    }

    /// The descriptors of a ring, as the first and last the ring's registers give.
    fn ringSpan(self: *Genet, rings: u32, ring: u32) struct { first: u32, count: u32 } {
        const start = self.ringWord(rings, ring, RING_START_ADDR).* / DESC_WORDS;
        const end = self.ringWord(rings, ring, RING_END_ADDR).*;
        // `END_ADDR` is the last word of the ring, so one descriptor short of its end
        const last = (end + 1) / DESC_WORDS;
        const count = if (last > start) last - start else 1;
        return .{ .first = start, .count = count };
    }

    fn descWord(self: *Genet, descs: u32, index: u32, which: u32) *u32 {
        return self.word(descs + (index % DESC_COUNT) * DESC_WORDS * 4 + which * 4);
    }

    /// Sends whatever the driver has put in a transmit ring since it last said so, and tells it
    /// the descriptors are its own again.
    fn transmit(self: *Genet, ring: u32, ram: []u8) void {
        if (self.read32(UMAC_CMD) & CMD_TX_EN == 0) return;
        if (!self.macRunning() or !self.portJoined()) return;
        if (!self.dmaRunning(TDMA_REGS, ring)) return;
        const span = self.ringSpan(TDMA_RINGS, ring);
        const prod = self.ringWord(TDMA_RINGS, ring, RING_HOST_INDEX).* & 0xffff;
        var cons = self.ringWord(TDMA_RINGS, ring, RING_CHIP_INDEX).* & 0xffff;
        var guard: u32 = 0;
        while (cons != prod and guard < DESC_COUNT) : (guard += 1) {
            const index = span.first + (cons % span.count);
            const status = self.descWord(TDMA_DESC, index, 0).*;
            const len = (status >> DESC_LEN_SHIFT) & DESC_LEN_MASK;
            const addr = self.descWord(TDMA_DESC, index, 1).* & vc_bus.ramMask(ram.len);
            if (status & DESC_SOP != 0) self.tx_len = 0;
            if (addr + len <= ram.len and self.tx_len + len <= self.tx_frame.len) {
                @memcpy(self.tx_frame[self.tx_len..][0..len], ram[addr..][0..len]);
                self.tx_len += len;
            }
            if (status & DESC_EOP != 0) {
                // The frame check sequence is the chip's to append, and a descriptor that does
                // not ask for it gets a frame with no FCS and no padding -- which every switch
                // and every receiver throws away. So it is thrown away here too, rather than
                // arriving perfectly at a virtual network that does not check.
                if (status & DESC_TX_APPEND_CRC != 0) self.send();
                self.tx_len = 0;
            }
            cons = (cons +% 1) & 0xffff;
        }
        self.ringWord(TDMA_RINGS, ring, RING_CHIP_INDEX).* = cons;
        self.word(INTRL2_1 + L2_CPU_STAT).* |= @as(u32, 1) << @intCast(ring);
    }

    /// Puts the gathered frame on the network: past the status block the driver puts in front of
    /// it, and with the checksum that block asks for worked out.
    fn send(self: *Genet) void {
        // Only if the driver turned the transmit status block on. With it off the chip has no
        // reason to think the first 64 bytes are anything but the frame, so a driver that assumes
        // the block is there sends 64 bytes of its own scratch and the network sees nonsense --
        // which is what makes this worth modelling rather than always skipping.
        const tsb = self.words[TBUF_CTRL / 4] & TBUF_64B_EN != 0;
        const skip: usize = if (tsb) STATUS_BLOCK else 0;
        if (self.tx_len < skip + 14) return;
        const info = if (tsb) std.mem.readInt(u32, self.tx_frame[TSB_CSUM_INFO..][0..4], .little) else 0;
        const frame = self.tx_frame[skip..self.tx_len];
        if (info & CSUM_LV != 0) {
            const from = (info >> CSUM_START_SHIFT) & CSUM_START_MASK;
            const at = info & CSUM_OFFSET_MASK;
            if (from < frame.len and at + 2 <= frame.len) {
                // The host's stack has already put the pseudo-header's share where the checksum
                // goes and left the rest to the chip, so summing from `from` to the end over that
                // very word is what finishes it.
                var sum = net_mod.VirtualNetwork.internetChecksum(frame[from..]);
                // A UDP checksum of zero means there is none, so the real one is sent as ~0
                if (sum == 0 and info & CSUM_PROTO_UDP != 0) sum = 0xffff;
                std.mem.writeInt(u16, frame[at..][0..2], sum, .big);
            }
        }
        // In local loopback the frame never leaves the chip. Modelling it is what lets a driver
        // ask the one question the wire cannot answer -- whether its own receive ring works --
        // and a model that quietly put the frame on the network instead would answer yes to a
        // driver whose ring was broken.
        // In local loopback the frame never leaves the chip. Modelling it is what lets a driver
        // ask the one question the wire cannot answer -- whether its own receive ring works --
        // and a model that quietly put the frame on the network instead would answer yes to a
        // driver whose ring was broken.
        if (self.words[UMAC_CMD / 4] & CMD_LCL_LOOP_EN != 0) {
            self.net.enqueueRxFrame(frame);
            return;
        }
        self.net.handleTxFrame(frame);
    }

    /// Which ring a received frame goes in. Real hardware decides this in the hardware filter
    /// block: a frame that matches no filter goes to the chip's own default ring, and a driver
    /// that wants it elsewhere says so with a filter. That is why the two reference drivers look
    /// so different here -- U-Boot enables ring 16 and programs no filters at all, while Linux
    /// enables ring 0 and then, at the end of `bcmgenet_hfb_clear`, turns on filter 0 for the
    /// sole purpose of sending the default flow there.
    ///
    /// Modelling the filter block to tell those two apart would be a great deal of apparatus for
    /// one answer, so this takes the lowest ring the driver enabled: ring 0 for the first and
    /// ring 16 for the second, which is what each of them expects. A driver that enables a ring
    /// and leaves the frames to reach it by themselves gets nothing, here and on the board.
    fn rxRing(self: *Genet) ?u32 {
        const ctrl = self.words[(RDMA_REGS + DMA_CTRL) / 4];
        if (ctrl & DMA_EN == 0) return null;
        var i: u32 = 0;
        while (i < RING_COUNT) : (i += 1) {
            if (ctrl & (@as(u32, 1) << @intCast(i + DMA_RING_BUF_EN_SHIFT)) != 0) return i;
        }
        return null;
    }

    /// Hands the driver whatever the network has for it, a frame to a descriptor of the receive
    /// ring, and moves the ring's producer index on so that it looks.
    pub fn poll(self: *Genet, ram: []u8) void {
        self.net.poll();
        if (self.read32(UMAC_CMD) & CMD_RX_EN == 0) return;
        if (!self.macRunning() or !self.portJoined()) return;
        const rx = self.rxRing() orelse return;
        const span = self.ringSpan(RDMA_RINGS, rx);
        var delivered = false;
        while (self.net.hasRxFrame()) {
            const prod = self.ringWord(RDMA_RINGS, rx, RING_CHIP_INDEX).* & 0xffff;
            const cons = self.ringWord(RDMA_RINGS, rx, RING_HOST_INDEX).* & 0xffff;
            // Full while the driver has not taken what it was given
            if ((prod -% cons) & 0xffff >= span.count) break;
            const frame = self.net.peekRxFrame() orelse break;
            const index = span.first + (prod % span.count);
            const addr = self.descWord(RDMA_DESC, index, 1).* & vc_bus.ramMask(ram.len);
            const pad = self.rxPad();
            const total = pad + frame.len;
            if (addr == 0 or addr + total > ram.len) break;
            // The status block goes at the front of the buffer, and the driver reads the length
            // and the flags out of its first word rather than out of the descriptor. A checksum
            // of zero in it says the chip checked nothing, and the host's stack does it instead.
            const length_status = (@as(u32, @intCast(total)) << DESC_LEN_SHIFT) | DESC_SOP | DESC_EOP;
            @memset(ram[addr..][0..pad], 0);
            if (pad >= STATUS_BLOCK) std.mem.writeInt(u32, ram[addr..][0..4], length_status, .little);
            @memcpy(ram[addr + pad ..][0..frame.len], frame);
            self.descWord(RDMA_DESC, index, 0).* = length_status | DESC_OWN;
            self.net.dropRxFrame();
            self.ringWord(RDMA_RINGS, rx, RING_CHIP_INDEX).* = (prod +% 1) & 0xffff;
            self.word(UMAC_MIB_RX_PKT).* +%= 1;
            delivered = true;
        }
        // The second block has a bit for each of rings 0 to 15. Ring 16 is the default ring and
        // is announced in the first block instead, which nothing here drives yet -- a driver
        // that uses ring 16 polls, as both of the ones that do are happy to.
        if (delivered and rx < IRQ1_RX_SHIFT) {
            self.word(INTRL2_1 + L2_CPU_STAT).* |= @as(u32, 1) << @intCast(IRQ1_RX_SHIFT + rx);
        }
    }
};

/// The bring-up a driver has to do before this chip moves a byte, as `bcmgenet_open` does it. It
/// is a test helper because it is long, and it is long because the chip is: every write here is
/// one the real controller needs, and the tests below that leave one out are there to say so.
fn bringUp(g: *Genet, ram: []u8) void {
    bringUpOmitting(g, ram, .nothing);
}

/// One step of the bring-up, to leave out. Each is a thing the chip needs and FauxPi used not to
/// ask for, which is how an image that could not work on hardware passed here for weeks.
const Omit = enum {
    nothing,
    /// Clear the soft reset and enable in one write, as a driver naturally would.
    reset_and_start_together,
    /// Leave the RGMII block switched off, so the MAC is joined to no PHY.
    rgmii,
    /// Leave the MAC at the speed it resets to, which no gigabit PHY will talk to.
    speed,
    /// Leave the transmit status block off, so the 64 bytes in front are sent as the frame.
    tx_status_block,
    /// Leave the transmit DMA engine off.
    tdma,
    /// Leave the receive DMA engine off.
    rdma,
};

fn bringUpOmitting(g: *Genet, ram: []u8, omit: Omit) void {
    const speed: u32 = if (omit == .speed) 0 else Genet.CMD_SPEED_1000 << Genet.CMD_SPEED_SHIFT;
    g.write32(Genet.UMAC_CMD, Genet.CMD_SW_RESET, ram);
    if (omit == .reset_and_start_together) {
        g.write32(Genet.UMAC_CMD, speed | Genet.CMD_TX_EN | Genet.CMD_RX_EN, ram);
    } else {
        // Out of the soft reset first, in a write of its own, then the directions.
        g.write32(Genet.UMAC_CMD, speed, ram);
        g.write32(Genet.UMAC_CMD, speed | Genet.CMD_TX_EN | Genet.CMD_RX_EN, ram);
    }

    // The port joined to its external PHY.
    if (omit != .rgmii) g.write32(Genet.EXT_RGMII_OOB_CTRL, Genet.RGMII_MODE_EN, ram);

    // The status blocks, in both directions.
    if (omit != .tx_status_block) g.write32(Genet.TBUF_CTRL, Genet.TBUF_64B_EN, ram);
    g.write32(Genet.RBUF_CTRL, Genet.RBUF_64B_EN | Genet.RBUF_ALIGN_2B, ram);

    // Both DMA engines, each with the one ring this chip's parameters give it.
    if (omit != .rdma) g.write32(Genet.RDMA_REGS + Genet.DMA_CTRL, Genet.DMA_EN |
        (@as(u32, 1) << (Genet.RX_RING + Genet.DMA_RING_BUF_EN_SHIFT)), ram);
    if (omit != .tdma) g.write32(Genet.TDMA_REGS + Genet.DMA_CTRL, Genet.DMA_EN | (1 << Genet.DMA_RING_BUF_EN_SHIFT), ram);
}

/// Watches for a frame leaving the chip, which is the only thing these tests need to know.
const SendProbe = struct {
    frames: u32 = 0,
    last: [net_mod.VirtualNetwork.MAX_FRAME_LEN]u8 = undefined,
    last_len: usize = 0,

    fn onFrame(ctx: *anyopaque, frame: []const u8) void {
        const self: *SendProbe = @ptrCast(@alignCast(ctx));
        self.frames += 1;
        self.last_len = @min(frame.len, self.last.len);
        @memcpy(self.last[0..self.last_len], frame[0..self.last_len]);
    }
};

/// A transmit descriptor's length and status word, with everything the chip is asked for.
fn txDesc(len: u32) u32 {
    return (len << Genet.DESC_LEN_SHIFT) | Genet.DESC_SOP | Genet.DESC_EOP | Genet.DESC_TX_APPEND_CRC;
}

test "a Pi 4's PHY answers at the address its device tree gives, and nowhere else" {
    var g: Genet = undefined;
    g.init();

    // The driver sweeps the bus for a PHY: a read of the identifier at address 1 is the BCM54213PE
    g.write32(Genet.UMAC_MDIO_CMD, (1 << 29) | (2 << 26) | (1 << 21) | (2 << 16), &.{});
    try std.testing.expectEqual(@as(u32, 0x600d), g.read32(Genet.UMAC_MDIO_CMD) & 0xffff);
    g.write32(Genet.UMAC_MDIO_CMD, (1 << 29) | (2 << 26) | (1 << 21) | (3 << 16), &.{});
    try std.testing.expectEqual(@as(u32, 0x84a2), g.read32(Genet.UMAC_MDIO_CMD) & 0xffff);

    // Busy is clear by the time the driver looks, which is what it waits on
    try std.testing.expectEqual(@as(u32, 0), g.read32(Genet.UMAC_MDIO_CMD) & (1 << 29));

    // And at any other address the read fails, so the driver stops looking there
    g.write32(Genet.UMAC_MDIO_CMD, (1 << 29) | (2 << 26) | (7 << 21) | (2 << 16), &.{});
    try std.testing.expect(g.read32(Genet.UMAC_MDIO_CMD) & (1 << 28) != 0);
}

test "the chip says which GENET it is" {
    var g: Genet = undefined;
    g.init();
    // Major 6 in bits 27:24 is what the driver reads as a v5; the low half must be zero, which it
    // takes for the revision of an internal PHY and complains about
    const rev = g.read32(0x000);
    try std.testing.expectEqual(@as(u32, 6), (rev >> 24) & 0xf);
    try std.testing.expectEqual(@as(u32, 0), rev & 0xffff);
}

test "the line is asked for only by what the mask lets through" {
    var g: Genet = undefined;
    g.init();

    // The link came up, and with nothing masked the chip is asking
    try std.testing.expect(g.irqPending());

    // Masked off, it is not, though the status still says what happened
    g.write32(0x200 + 0x10, 0xffff_ffff, &.{});
    try std.testing.expect(!g.irqPending());
    try std.testing.expect(g.read32(0x200) & (1 << 4) != 0);

    // Cleared and let through again, it has nothing to say
    g.write32(0x200 + 0x08, 0xffff_ffff, &.{});
    g.write32(0x200 + 0x14, 0xffff_ffff, &.{});
    try std.testing.expect(!g.irqPending());
}

test "a frame the driver sends goes out past its status block" {
    var g: Genet = undefined;
    g.init();
    var ram: [64 * 1024]u8 = @splat(0);

    // Bring the MAC up, and give the ring one descriptor at the start of the block
    bringUp(&g, &ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, &ram);

    // A broadcast ARP, behind the 64-byte status block the driver puts in front of every frame
    const frame_at: u32 = 0x1000;
    var frame: [46]u8 = @splat(0xaa);
    @memcpy(frame[0..14], &[_]u8{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 3, 4, 5, 6, 7, 0x08, 0x06 });
    @memcpy(ram[frame_at + Genet.STATUS_BLOCK ..][0..frame.len], &frame);
    g.write32(Genet.TDMA_DESC + 4, frame_at, &ram);
    g.write32(Genet.TDMA_DESC, txDesc(Genet.STATUS_BLOCK + frame.len), &ram);

    // Writing the driver's index is what sends it
    g.write32(Genet.TDMA_RINGS + Genet.RING_HOST_INDEX, 1, &ram);

    // The chip has taken the descriptor back, and says so on the second block's bit for the ring
    try std.testing.expectEqual(@as(u32, 1), g.read32(Genet.TDMA_RINGS + Genet.RING_CHIP_INDEX));
    try std.testing.expect(g.irqPending1());
}

test "a frame from the network is announced in the chip's own index" {
    var g: Genet = undefined;
    g.init();
    var ram: [64 * 1024]u8 = @splat(0);

    bringUp(&g, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, &ram);
    const buf_at: u32 = 0x2000;
    g.write32(Genet.RDMA_DESC + 4, buf_at, &ram);

    var frame: [46]u8 = @splat(0xbb);
    @memcpy(frame[0..14], &[_]u8{ 2, 3, 4, 5, 6, 7, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x08, 0x06 });
    g.net.enqueueRxFrame(&frame);
    g.poll(&ram);

    // The frame sits past the status block and its two bytes of alignment, and its length is in
    // the block's first word, where the driver reads it: the descriptor alone is not enough.
    try std.testing.expectEqual(
        @as(u32, ((Genet.RX_PAD + frame.len) << 16) | Genet.DESC_SOP | Genet.DESC_EOP),
        std.mem.readInt(u32, ram[buf_at..][0..4], .little),
    );
    try std.testing.expectEqualSlices(u8, &frame, ram[buf_at + Genet.RX_PAD ..][0..frame.len]);

    // Announced in the chip's index, which on a receive ring is the producer: put in the driver's
    // and it would be overwriting the very index the driver uses to say what it has taken.
    try std.testing.expectEqual(@as(u32, 1), g.read32(Genet.RDMA_RINGS + Genet.RING_CHIP_INDEX));
    try std.testing.expectEqual(@as(u32, 0), g.read32(Genet.RDMA_RINGS + Genet.RING_HOST_INDEX));
    try std.testing.expect(g.irqPending1());
}

test "the receive ring comes round to its first descriptor again" {
    var g: Genet = undefined;
    g.init();
    var ram: [64 * 1024]u8 = @splat(0);

    // Four descriptors, each with its own buffer a kilobyte apart
    const ring_len = 4;
    bringUp(&g, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_END_ADDR, ring_len * Genet.DESC_WORDS - 1, &ram);
    for (0..ring_len) |i| {
        g.write32(Genet.RDMA_DESC + @as(u32, @intCast(i)) * Genet.DESC_WORDS * 4 + 4, 0x2000 + @as(u32, @intCast(i)) * 0x400, &ram);
    }

    // More frames than the ring holds, taken as they arrive: each should land in the next
    // descriptor and come round to the first, and the two indices should stay in step.
    var frame: [60]u8 = @splat(0);
    for (0..10) |n| {
        frame[0] = @intCast(n);
        g.net.enqueueRxFrame(&frame);
        g.poll(&ram);
        try std.testing.expectEqual(@as(u32, @intCast(n + 1)), g.read32(Genet.RDMA_RINGS + Genet.RING_CHIP_INDEX));
        // The frame is in the descriptor the ring has come round to
        const at = 0x2000 + (n % ring_len) * 0x400 + Genet.RX_PAD;
        try std.testing.expectEqual(@as(u8, @intCast(n)), ram[at]);
        // The driver takes it, which is what makes room for the next
        g.write32(Genet.RDMA_RINGS + Genet.RING_HOST_INDEX, @intCast(n + 1), &ram);
    }
}

/// Sets a chip up with one frame ready to go, leaving out one step of the bring-up, and says what
/// reached the network.
fn probeSend(g: *Genet, ram: []u8, probe: *SendProbe, omit: Omit, ask_for_crc: bool) void {
    g.init();
    g.net.setTap(probe, SendProbe.onFrame);
    bringUpOmitting(g, ram, omit);
    g.write32(Genet.TDMA_RINGS + Genet.RING_START_ADDR, 0, ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, ram);

    const frame_at: u32 = 0x1000;
    var body: [60]u8 = @splat(0x5a);
    @memcpy(body[0..14], &[_]u8{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 3, 4, 5, 6, 7, 0x08, 0x06 });
    @memcpy(ram[frame_at + Genet.STATUS_BLOCK ..][0..body.len], &body);
    g.write32(Genet.TDMA_DESC + 4, frame_at, ram);
    var status = ((Genet.STATUS_BLOCK + @as(u32, body.len)) << Genet.DESC_LEN_SHIFT) | Genet.DESC_SOP | Genet.DESC_EOP;
    if (ask_for_crc) status |= Genet.DESC_TX_APPEND_CRC;
    g.write32(Genet.TDMA_DESC, status, ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_HOST_INDEX, 1, ram);
}

test "nothing leaves the chip until everything the chip needs has been done" {
    var g: Genet = undefined;
    var ram: [64 * 1024]u8 = @splat(0);

    // The control: the whole sequence, and a frame goes out.
    var probe: SendProbe = .{};
    probeSend(&g, &ram, &probe, .nothing, true);
    try std.testing.expectEqual(@as(u32, 1), probe.frames);

    // And now each step left out on its own. None of these reads back wrong anywhere: a driver
    // that skips one sets an address, enables transmit, bumps an index and is told nothing. That
    // is why they are modelled -- the image in integration/oracle skipped four of them, worked
    // perfectly here, and would have sat silent on a board.
    for ([_]Omit{ .reset_and_start_together, .rgmii, .speed, .tdma }) |omit| {
        var quiet: SendProbe = .{};
        probeSend(&g, &ram, &quiet, omit, true);
        try std.testing.expectEqual(@as(u32, 0), quiet.frames);
    }

    // A descriptor that does not ask for the frame check sequence gets a frame with none, and no
    // padding either; every switch between here and anywhere throws it away.
    var no_crc: SendProbe = .{};
    probeSend(&g, &ram, &no_crc, .nothing, false);
    try std.testing.expectEqual(@as(u32, 0), no_crc.frames);
}

test "with the transmit status block off, the chip sends what is actually in the buffer" {
    var g: Genet = undefined;
    var ram: [64 * 1024]u8 = @splat(0);

    // Not a failure to transmit but a failure to transmit the right thing, which is worse: the
    // frame leaves, and its first 64 bytes are whatever the driver had put in front of it. A
    // model that always skipped the block would turn this into a working link.
    var probe: SendProbe = .{};
    probeSend(&g, &ram, &probe, .tx_status_block, true);
    try std.testing.expectEqual(@as(u32, 1), probe.frames);
    try std.testing.expectEqual(@as(u8, 0), probe.last[0]);
    try std.testing.expect(probe.last_len > Genet.STATUS_BLOCK);
}

test "a frame is delivered only once the receive DMA is running" {
    var g: Genet = undefined;
    var ram: [64 * 1024]u8 = @splat(0);

    for ([_]Omit{ .rdma, .rgmii, .speed }) |omit| {
        g.init();
        bringUpOmitting(&g, &ram, omit);
        g.write32(Genet.RDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
        g.write32(Genet.RDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, &ram);
        g.write32(Genet.RDMA_DESC + 4, 0x2000, &ram);

        var frame: [60]u8 = @splat(0xcc);
        g.net.enqueueRxFrame(&frame);
        g.poll(&ram);

        // Still waiting to be collected, and the chip's index has not moved
        try std.testing.expect(g.net.hasRxFrame());
        try std.testing.expectEqual(@as(u32, 0), g.read32(Genet.RDMA_RINGS + Genet.RING_CHIP_INDEX));
    }
}

test "a received frame sits where the buffer control registers put it" {
    var g: Genet = undefined;
    var ram: [64 * 1024]u8 = @splat(0);

    // With neither status block nor alignment asked for, the frame starts at the top of the
    // buffer: a driver that assumed 66 bytes of preamble would read 66 bytes into its own frame.
    g.init();
    bringUp(&g, &ram);
    g.write32(Genet.RBUF_CTRL, 0, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
    g.write32(Genet.RDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, &ram);
    g.write32(Genet.RDMA_DESC + 4, 0x2000, &ram);

    var frame: [60]u8 = @splat(0xdd);
    frame[0] = 0x11;
    g.net.enqueueRxFrame(&frame);
    g.poll(&ram);

    try std.testing.expectEqual(@as(u8, 0x11), ram[0x2000]);
    try std.testing.expectEqualSlices(u8, &frame, ram[0x2000..][0..frame.len]);
}
