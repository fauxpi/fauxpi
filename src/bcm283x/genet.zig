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
    const UMAC_MDIO_CMD = UMAC + 0x614;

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

    /// The receive ring. The chip has seventeen, but a v5's parameters give it one queue, so the
    /// driver makes just this one and has it span every descriptor.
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

    // What `UMAC_CMD` has to say before anything moves.
    const CMD_TX_EN: u32 = 1 << 0;
    const CMD_RX_EN: u32 = 1 << 1;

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

        /// `BMSR`: the link is up, auto-negotiation is done, and it can do everything.
        fn status(_: *const Phy) u16 {
            // Extended capability, link up, auto-negotiation able and complete, and the extended
            // status register that says a gigabit link is there.
            return 0x0001 | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 8) | (1 << 14);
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
            UMAC_MDIO_CMD => self.mdio(val),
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
                self.send();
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
        if (self.tx_len < STATUS_BLOCK + 14) return;
        const info = std.mem.readInt(u32, self.tx_frame[TSB_CSUM_INFO..][0..4], .little);
        const frame = self.tx_frame[STATUS_BLOCK..self.tx_len];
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
        self.net.handleTxFrame(frame);
    }

    /// Hands the driver whatever the network has for it, a frame to a descriptor of the receive
    /// ring, and moves the ring's producer index on so that it looks.
    pub fn poll(self: *Genet, ram: []u8) void {
        self.net.poll();
        if (self.read32(UMAC_CMD) & CMD_RX_EN == 0) return;
        const span = self.ringSpan(RDMA_RINGS, RX_RING);
        var delivered = false;
        while (self.net.hasRxFrame()) {
            const prod = self.ringWord(RDMA_RINGS, RX_RING, RING_CHIP_INDEX).* & 0xffff;
            const cons = self.ringWord(RDMA_RINGS, RX_RING, RING_HOST_INDEX).* & 0xffff;
            // Full while the driver has not taken what it was given
            if ((prod -% cons) & 0xffff >= span.count) break;
            const frame = self.net.peekRxFrame() orelse break;
            const index = span.first + (prod % span.count);
            const addr = self.descWord(RDMA_DESC, index, 1).* & vc_bus.ramMask(ram.len);
            const total = RX_PAD + frame.len;
            if (addr == 0 or addr + total > ram.len) break;
            // The status block goes at the front of the buffer, and the driver reads the length
            // and the flags out of its first word rather than out of the descriptor. A checksum
            // of zero in it says the chip checked nothing, and the host's stack does it instead.
            const length_status = (@as(u32, @intCast(total)) << DESC_LEN_SHIFT) | DESC_SOP | DESC_EOP;
            @memset(ram[addr..][0..RX_PAD], 0);
            std.mem.writeInt(u32, ram[addr..][0..4], length_status, .little);
            @memcpy(ram[addr + RX_PAD ..][0..frame.len], frame);
            self.descWord(RDMA_DESC, index, 0).* = length_status | DESC_OWN;
            self.net.dropRxFrame();
            self.ringWord(RDMA_RINGS, RX_RING, RING_CHIP_INDEX).* = (prod +% 1) & 0xffff;
            delivered = true;
        }
        if (delivered) self.word(INTRL2_1 + L2_CPU_STAT).* |= @as(u32, 1) << (IRQ1_RX_SHIFT + RX_RING);
    }
};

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
    g.write32(Genet.UMAC_CMD, Genet.CMD_TX_EN | Genet.CMD_RX_EN, &ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_START_ADDR, 0, &ram);
    g.write32(Genet.TDMA_RINGS + Genet.RING_END_ADDR, 4 * Genet.DESC_WORDS - 1, &ram);

    // A broadcast ARP, behind the 64-byte status block the driver puts in front of every frame
    const frame_at: u32 = 0x1000;
    var frame: [46]u8 = @splat(0xaa);
    @memcpy(frame[0..14], &[_]u8{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 2, 3, 4, 5, 6, 7, 0x08, 0x06 });
    @memcpy(ram[frame_at + Genet.STATUS_BLOCK ..][0..frame.len], &frame);
    g.write32(Genet.TDMA_DESC + 4, frame_at, &ram);
    g.write32(Genet.TDMA_DESC, ((Genet.STATUS_BLOCK + frame.len) << 16) | Genet.DESC_SOP | Genet.DESC_EOP, &ram);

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

    g.write32(Genet.UMAC_CMD, Genet.CMD_TX_EN | Genet.CMD_RX_EN, &ram);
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
    g.write32(Genet.UMAC_CMD, Genet.CMD_RX_EN, &ram);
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
