//! Enough of the BCM2711's GENET v5 to get a frame off the board and one back, from bare metal.
//!
//! This is the oracle's way home. The board has no serial console the user can reach, so what the
//! GPU says has to leave over Ethernet, and a kernel is not available to do it: the whole point of
//! the image is that nothing stands between it and the chip.
//!
//! GENET is kinder to a bare-metal driver than a Pi's USB Ethernet is. Its descriptors live in the
//! controller rather than in memory -- 256 of three words, at a fixed offset in the register
//! window -- so there are no rings to allocate and no descriptor coherency to get wrong. Only the
//! frames themselves are in RAM.
//!
//! What it is not kind about is how much has to be true before a single byte moves, and none of it
//! announces itself. The chip comes out of reset with its DMA engines off, with neither status
//! block enabled, with the UniMAC clocked for ten-megabit and the RGMII block not connected to the
//! PHY at all; a driver that writes an address and sets TX_EN gets silence, with no register
//! anywhere reading back wrong. Every write in `init` below is there because the chip needs it,
//! and the order is the kernel's own (`bcmgenet_open`: `init_umac`, `init_dma`, then the enables),
//! because parts of it are order-dependent. The soft reset is the sharpest of those: the kernel
//! clears it in a write of its own, waits two microseconds and only then enables transmit and
//! receive, rather than doing both at once -- which says plainly that a chip asked to come out of
//! reset and start in the same write does not start.
//!
//! The status blocks are the subtlest of those. The chip skips 64 bytes at the front of every
//! buffer it sends, but only once `TBUF_64B_EN` says so, and a driver that assumes it is on and
//! finds it off sends the first 64 bytes of its own scratch as the frame. The receive side has
//! the matching bit and this image does not set it: the block there is what the checksum engine
//! writes into, and asking for one without starting that engine is asking the chip for something
//! nothing produces.
//!
//! Checksums are left to this code rather than asked of the chip: the offload wants a pseudo-header
//! sum already in place and a byte range described in the status block, which is more apparatus
//! than a handful of fixed-size packets is worth. The frame check sequence is the chip's, though
//! (`DMA_TX_APPEND_CRC`), and so is padding a runt out to the minimum -- the UniMAC does both
//! together, and a frame sent without that bit set is dropped by the first switch it meets.

const timer = @import("timer.zig");
const screen = @import("screen.zig");

const base: u32 = 0xfd58_0000;

// The blocks inside the window, as the driver's own offsets name them.
const SYS_PORT_CTRL = 0x004;
const SYS_RBUF_FLUSH_CTRL = 0x008;
const EXT = 0x080;
const EXT_RGMII_OOB_CTRL = EXT + 0x00c;
const RBUF = 0x300;
const RBUF_CTRL = RBUF + 0x000;
/// What the receive buffer could not take, and what arrived in it broken. These are the two
/// numbers that say which side of the buffer a missing frame went missing on: a frame the MAC
/// counted off the wire either reached here, in which case an overflow means the DMA behind it
/// never drained it, or it did not, in which case it was thrown away in front of the buffer and
/// neither of these moves. No other register on the chip distinguishes those two.
const RBUF_TBUF_SIZE_CTRL = RBUF + 0x0b4;
const TBUF_CTRL = 0x600;
const UMAC = 0x800;
const UMAC_CMD = UMAC + 0x008;
const UMAC_MAC0 = UMAC + 0x00c;
const UMAC_MAC1 = UMAC + 0x010;
const UMAC_MAX_FRAME_LEN = UMAC + 0x014;
const UMAC_TX_FLUSH = UMAC + 0x334;
/// The MAC's own counters, which count what arrived at the wire rather than what the DMA engine
/// did about it. Together they settle the question the ring indices cannot: whether a silent
/// receive path is one that nothing reaches, or one that is handed frames and drops them.
const UMAC_MIB_RX_PKT = UMAC + 0x428;
const UMAC_MIB_RX_FCS = UMAC + 0x438;
const UMAC_MIB_CTRL = UMAC + 0x580;
const UMAC_MDIO_CMD = UMAC + 0x614;
/// Which of the destination-address filters are in use. The kernel's promiscuous path is two
/// writes, not one: it sets `CMD_PROMISC` and then clears this, and the order of those two lines
/// in `bcmgenet_set_rx_mode` is not decoration. A filter left enabled by the firmware is a filter
/// this image never asked for and cannot see, deciding which frames reach the buffer.
const UMAC_MDF_CTRL = UMAC + 0x650;
/// The three counter blocks, held in reset and then let go. Both reference drivers do this before
/// they touch anything else, and a counter block left in whatever state the firmware's own use of
/// this controller left it in is not a thing worth inheriting.
const MIB_RESET_ALL: u32 = 0b111;

/// What the port is: an external gigabit PHY over RGMII, which is the only thing a Pi 4 has.
/// `OOB_DISABLE` clear and `RGMII_MODE_EN` set are what join the MAC to it; `RGMII_LINK` is the
/// driver telling the block the link is up, which it does not work out for itself. `ID_MODE_DIS`
/// stays clear: the device tree says `rgmii-rxid`, so the internal transmit delay is wanted.
const PORT_MODE_EXT_GPHY: u32 = 3;
const RGMII_LINK: u32 = 1 << 4;
const OOB_DISABLE: u32 = 1 << 5;
const RGMII_MODE_EN: u32 = 1 << 6;
const ID_MODE_DIS: u32 = 1 << 16;

/// The status blocks, and the two bytes in front of a received frame that put its IP header on a
/// four-byte boundary. `RX_PAD` below depends on `RBUF_ALIGN_2B` being set, so the two are written
/// and read in one place.
const TBUF_64B_EN: u32 = 1 << 0;
/// The receive status block, which this image deliberately does not turn on. The kernel sets it
/// only inside `bcmgenet_set_rx_csum`, in the same breath as `RBUF_RXCHK_EN` in `RBUF_CHK_CTRL`:
/// the block is what the checksum engine writes its findings into, and the two are one feature.
/// This image asked for the block and never started the engine that fills it. U-Boot, which is
/// the other driver that brings this chip up from cold and which receives frames on this board,
/// asks for neither.
const RBUF_64B_EN: u32 = 1 << 0;
const RBUF_ALIGN_2B: u32 = 1 << 1;

const CMD_TX_EN: u32 = 1 << 0;
const CMD_RX_EN: u32 = 1 << 1;
const CMD_SPEED_10: u32 = 0 << 2;
const CMD_SPEED_100: u32 = 1 << 2;
const CMD_SPEED_1000: u32 = 2 << 2;
const CMD_HD_EN: u32 = 1 << 10;
/// Flow control both ways, turned off together. The kernel does this whenever the link came out
/// half duplex, where pause frames have no meaning.
const CMD_PAUSE_IGNORE: u32 = (1 << 8) | (1 << 28);
const CMD_SW_RESET: u32 = 1 << 13;
/// Take every frame off the wire, whoever it was addressed to. The kernel's alternative is a
/// table of destination addresses in `UMAC_MDF_ADDR`, which it fills with the broadcast address
/// and its own before it opens the interface; this image has no use for a table, and a board
/// whose whole purpose is to report what it sees has no business refusing frames. It also takes
/// the address filter off the list of things that can be wrong, which on a receive path that has
/// never once worked is worth more than the frames it lets through.
const CMD_PROMISC: u32 = 1 << 4;

/// Ties the MAC's transmit side to its own receive side inside the chip. Only the reset
/// sequence uses it, which is where U-Boot holds it and the kernel does not.
const CMD_LCL_LOOP_EN: u32 = 1 << 15;
/// Loop the MAC back on itself. Only ever set while the UniMAC is held in reset, which is where
/// U-Boot sets it.
/// What `UMAC_CMD` carries besides the speed whenever the MAC is turned on.
const CMD_ALWAYS: u32 = CMD_PROMISC | CMD_TX_EN | CMD_RX_EN;

/// The longest frame the UniMAC will pass. Its reset value is not this, and a chip that truncates
/// at 64 bytes looks exactly like one that is not transmitting.
const MAX_FRAME_LEN: u32 = 1536;

const DESC_COUNT = 256;
const DESC_WORDS = 3;
const DESC_RAM = DESC_COUNT * DESC_WORDS * 4;
const RDMA_DESC = 0x2000;
const TDMA_DESC = 0x4000;
const RING_SIZE = 0x40;
const RING_COUNT = 17;
const RDMA_RINGS = RDMA_DESC + DESC_RAM;
const TDMA_RINGS = TDMA_DESC + DESC_RAM;
/// A DMA block's own registers sit after its seventeen rings.
const RDMA_REGS = RDMA_RINGS + RING_SIZE * RING_COUNT;
const TDMA_REGS = TDMA_RINGS + RING_SIZE * RING_COUNT;

// A ring's registers.
const RING_POINTER = 0x00;
const RING_CHIP_INDEX = 0x08;
const RING_HOST_INDEX = 0x0c;
const RING_BUF_SIZE = 0x10;
const RING_START_ADDR = 0x14;
const RING_END_ADDR = 0x1c;
const RING_MBUF_DONE_THRESH = 0x24;
/// One register, two meanings: on the transmit side it is how fast a ring may send and on the
/// receive side where flow control kicks in. Both have to be written. Whatever the firmware left
/// in the transmit one is a rate limit this never asked for.
const RING_FLOW_PERIOD = 0x28;
const RING_XON_XOFF = 0x28;
const RING_WRITE_PTR = 0x2c;

// A DMA block's registers.
const DMA_RING_CFG = 0x00;
const DMA_CTRL = 0x04;
const DMA_STATUS = 0x08;
const DMA_SCB_BURST_SIZE = 0x0c;
/// Transmit only: which ring the engine serves when more than one has work, and how they rank.
const DMA_ARB_CTRL = 0x2c;
const DMA_PRIORITY_0 = 0x30;
const DMA_PRIORITY_1 = 0x34;
const DMA_PRIORITY_2 = 0x38;

/// Turning a DMA engine on, and turning one of its rings on. Both are needed: the engine arbitrates
/// between rings and will not look at one that is not enabled.
const DMA_EN: u32 = 1 << 0;
const DMA_RING_BUF_EN_SHIFT: u5 = 1;
const DMA_DISABLED: u32 = 1 << 0;
/// How much the DMA may move in one burst, in words. Every other chip in this family takes 0x10
/// and the driver's own `DMA_MAX_BURST_LENGTH` says so, but the BCM2711 is given 0x08 and only the
/// BCM2711: `bcm2711_plat_data` overrides the constant, and U-Boot's bare-metal driver, written
/// for this board alone, hard-codes the same eight. A Pi 4's SCB bus is narrower than the part the
/// family constant was chosen for, and an engine told to fetch twice what the bus will carry
/// fetches nothing at all -- which looks exactly like an engine that was never enabled.
const DMA_BURST: u32 = 0x08;

/// Strict priority: the transmit engine serves the highest-ranked ring that has work.
///
/// A mode has to be chosen, or at least the kernel chooses one before it uses the engine and this
/// follows it. It is not what a silent board turned out to need -- one that had been told strict
/// priority took no more frames than one that had not -- but round robin, the value a zero means,
/// is a real mode and not the absence of one, so leaving the register as the firmware left it was
/// never the thing to be sure of.
const DMA_ARBITER_SP: u32 = 0x02;
/// Ring 0's rank. The kernel gives queue 0 a one and the rest a zero, so ring 0 wins.
const DMA_PRIORITY_RING0: u32 = 1;
/// Where the receive engine asks the other end to pause, and where it lets it go on again,
/// counted in descriptors out of the two hundred and fifty-six the block holds.
const DMA_FC_THRESH_LO: u32 = 5;
/// Where the receive engine asks the other end to stop, counted in descriptors. Both drivers
/// write `TOTAL_DESC >> 4` because both give the ring every descriptor there is; a ring smaller
/// than the threshold is a ring that is over its mark before it holds anything, so this is
/// derived from the ring rather than copied as a number.
const DMA_FC_THRESH_HI: u32 = rx_count >> 4;

// A descriptor's length and status word.
/// The bit that says a descriptor's buffer belongs to the chip rather than to this image. On the
/// receive side it has to be set before the engine will put anything in the buffer, together with
/// how much room is in it: a descriptor left at zero offers the chip nowhere to write and no space
/// to write it, and the ring stays empty however well the link works. U-Boot's driver writes both
/// for every receive descriptor; the kernel does not, which is the trap -- a driver with a whole
/// subsystem around it can rely on what the last reset left behind, and an image like this cannot.
const DESC_OWN: u32 = 0x8000;
const DESC_EOP: u32 = 0x4000;
const DESC_SOP: u32 = 0x2000;
const DESC_TX_APPEND_CRC: u32 = 0x0040;
const DESC_LEN_SHIFT: u5 = 16;
/// The queue tag every transmit descriptor carries. A v5's is six bits wide and the driver fills
/// all of them.
const DESC_TX_QTAG: u32 = 0x3f << 7;

/// The chip's own 64 bytes in front of a frame going out, which `TBUF_64B_EN` asks for and the
/// transmit path has been sending through for some time.
const TSB = 64;
/// And the two in front of one coming in, which are `RBUF_ALIGN_2B` and nothing else. The 64-byte
/// receive status block that used to sit in front of them is no longer asked for; see the note on
/// `RBUF_64B_EN`.
const RSB = 2;

/// Where the frames live. The image is loaded at 0x80000 and is a few hundred bytes, so anything
/// above a megabyte is ours. With the MMU off these are physical addresses, which is what the
/// chip wants: it does not go through the CPU's translation.
const tx_buf: u32 = 0x10_0000;
const rx_bufs: u32 = 0x11_0000;
const rx_stride: u32 = 0x800;
/// Every descriptor the block has, which is what both reference drivers give their one ring.
/// A smaller ring is not obviously wrong and was not obviously right either: it put the receive
/// engine's flow-control mark beyond the end of its own ring, and it is not a saving worth
/// defending when the descriptors exist whether or not they are used.
const rx_count: u32 = DESC_COUNT;

/// A ring of our own making, spanning `rx_count` descriptors from the first, at each end.
///
/// Transmit picks its own ring, so ring 0 there, and it has worked from the first card.
const tx_ring: u32 = 0;

/// Receive does not pick its own ring, and this took four cards to find out. A frame that matches
/// no filter goes to the chip's default ring, which is ring 16; the hardware filter block is the
/// only thing that can send it anywhere else. U-Boot enables ring 16 and programs no filters.
/// Linux enables ring 0 -- and then, in the last two lines of `bcmgenet_hfb_clear`, turns on
/// filter 0 with the comment "Enable filter 0 to send default flow to ring 0", which is the whole
/// reason ring 0 receives anything at all.
///
/// This image had ring 0 and no filter block, so every frame went to a ring nobody had set up.
/// The kernel's own comment that "Queue 0 is also the default Rx queue" was read here as a fact
/// about the chip; it is a fact about the driver, and the driver makes it true with that filter.
/// Ring 16 needs no filter block, which is the better trade for an image this size.
const rx_ring: u32 = 16;

/// What each ring's indices counted when this image found them. Descriptor slots are counted from
/// here rather than from zero, because the indices are not: see `initDma`.
var tx_base: u32 = 0;
var rx_base: u32 = 0;

pub const mac: [6]u8 = .{ 0xb8, 0x27, 0xeb, 0x00, 0x0a, 0xc1 };

/// The PHY the device tree puts at address 1 of the MDIO bus, and the two registers worth reading
/// there: `BMSR` says whether the link is up, and its link bit latches low, so a single read can
/// report a link that has since come back.
const phy_address: u32 = 1;
const MII_BMCR: u32 = 0x00;
const MII_BMSR: u32 = 0x01;
const BMSR_LINK: u16 = 1 << 2;
/// Auto-negotiation has finished. Live rather than latching, unlike the link bit beside it, and
/// the two together are the only honest answer to "is there a speed to be had yet".
const BMSR_ANEGCOMPLETE: u16 = 1 << 5;
/// The three things a PHY can be that look, from outside, exactly like an unplugged cable:
/// isolated from the bus, powered down, or simply not negotiating.
const BMCR_ANRESTART: u16 = 1 << 9;
const BMCR_ISOLATE: u16 = 1 << 10;
const BMCR_PDOWN: u16 = 1 << 11;
const BMCR_ANENABLE: u16 = 1 << 12;
/// The four registers auto-negotiation settles itself in: what this end offered and what the
/// other end offered, once for gigabit and once for everything slower. The two ends take the
/// fastest mode both of them named, and nothing reports the answer -- it has to be worked out
/// from these, which is what `genphy_read_status` does and what the MAC has to be told.
const MII_ADVERTISE: u32 = 0x04;
const MII_LPA: u32 = 0x05;
const MII_CTRL1000: u32 = 0x09;
const MII_STAT1000: u32 = 0x0a;

/// The BCM54213PE's two windows onto registers that have no numbers of their own: a shadow is
/// picked by what is written to the window, and then read or written through it.
///
/// This is where the RGMII clock delays live, and they are the reason this code exists. `rgmii-rxid`
/// splits them between the two ends: the MAC delays transmit, which is `ID_MODE_DIS` staying clear
/// above, and the PHY delays receive. For that to be the whole story the PHY's own transmit delay
/// has to be off, and nothing here was turning it off -- the oracle runs no PHY driver, so whatever
/// the firmware left in these registers is what the link ran with.
///
/// A delay at both ends is four nanoseconds where two were wanted. At 25 MHz that is inside the
/// window and a hundred-megabit link carries it without complaint; at 125 MHz the window is four
/// nanoseconds wide altogether and every frame the board sends is a frame nobody can read. Which
/// is exactly what a board did: gigabit, 1477 frames received with not one checksum error, 793
/// frames handed to the transmitter, and 311 beacons that nothing on the segment ever heard.
const MII_AUX_CTL: u32 = 0x18;
const MII_SHADOW: u32 = 0x1c;

const AUXCTL_SHDWSEL_MASK: u16 = 0x0007;
const AUXCTL_SHDWSEL_READ_SHIFT: u4 = 12;
const AUXCTL_SHDWSEL_MISC: u16 = 0x0007;
const AUXCTL_MISC_WREN: u16 = 0x8000;
/// Receive: the delay the PHY adds, which `rgmii-rxid` wants on.
const AUXCTL_MISC_RGMII_SKEW_EN: u16 = 0x0100;

const SHADOW_WRITE: u16 = 0x8000;
const SHADOW_CLK_CTL: u16 = 0x3;
/// Transmit: the delay the PHY adds, which `rgmii-rxid` wants off, the MAC having added it.
const SHADOW_CLK_CTL_GTXCLK_EN: u16 = 1 << 9;
const ADVERTISE_10HALF: u16 = 1 << 5;
const ADVERTISE_10FULL: u16 = 1 << 6;
const ADVERTISE_100HALF: u16 = 1 << 7;
const ADVERTISE_100FULL: u16 = 1 << 8;
const ADVERTISE_1000HALF: u16 = 1 << 8;
const ADVERTISE_1000FULL: u16 = 1 << 9;
const LPA_1000HALF: u16 = 1 << 10;
const LPA_1000FULL: u16 = 1 << 11;
/// Everything this board can do, which is everything the PHY can do. The low five bits name the
/// standard being negotiated under; a zero there is an advertisement the other end discards.
/// Pause is deliberately left out: offering flow control this image would not act on would have
/// the other end hold frames for a board that never asked it to stop.
const ADVERTISE_ALL: u16 = 0x0001 | ADVERTISE_10HALF | ADVERTISE_10FULL |
    ADVERTISE_100HALF | ADVERTISE_100FULL;
const CTRL1000_ALL: u16 = ADVERTISE_1000HALF | ADVERTISE_1000FULL;
const MDIO_START_BUSY: u32 = 1 << 29;
const MDIO_READ_FAIL: u32 = 1 << 28;
const MDIO_RD: u32 = 2 << 26;
const MDIO_WR: u32 = 1 << 26;
const MDIO_PMD_SHIFT: u5 = 21;
const MDIO_REG_SHIFT: u5 = 16;

/// How long to give auto-negotiation. A gigabit link takes a second or two to come up from cold
/// and the board boots in less than that, so this wait is the difference between a report that
/// goes out and one that is spoken into a dead wire.
const link_timeout_us: u64 = 6_000_000;

/// The least time between one negotiation being started and the next. A restart throws away
/// whatever the last attempt had reached, so two of them closer together than a negotiation takes
/// are a link that can never come up -- and that is not a hypothetical: a PHY that will not accept
/// some bit this image offers would ask to be restarted on every pass, for ever, and the board
/// would sit there with a cable in it looking exactly like a board with none.
const restart_interval_us: u64 = 5_000_000;
var restart_after: u64 = 0;

/// What the RGMII clock delays held before this touched them, and whether they have been touched.
/// Kept so the board can say what its firmware left, which is the only way anyone finds out.
var skew_written: bool = false;
var skew_was: ?u32 = null;

fn reg(off: u32) *volatile u32 {
    return @ptrFromInt(base + off);
}

fn ring(rings: u32, idx: u32, off: u32) *volatile u32 {
    return reg(rings + idx * RING_SIZE + off);
}

fn desc(descs: u32, idx: u32, word: u32) *volatile u32 {
    return reg(descs + idx * DESC_WORDS * 4 + word * 4);
}

fn mem(at: u32) *volatile u8 {
    return @ptrFromInt(at);
}

fn poke(at: u32, i: u32, v: u8) void {
    mem(at + i).* = v;
}

/// One MDIO access, waited out. The bus is slow in a way nothing else here is -- a transfer is
/// about 25 microseconds -- so this is the one place that polls a chip rather than trusting it.
fn mdioRead(phy: u32, which: u32) ?u16 {
    reg(UMAC_MDIO_CMD).* = MDIO_START_BUSY | MDIO_RD |
        (phy << MDIO_PMD_SHIFT) | (which << MDIO_REG_SHIFT);
    const until = timer.deadline(1000);
    while (reg(UMAC_MDIO_CMD).* & MDIO_START_BUSY != 0) {
        if (timer.expired(until)) return null;
    }
    const out = reg(UMAC_MDIO_CMD).*;
    if (out & MDIO_READ_FAIL != 0) return null;
    return @truncate(out);
}

/// The same access the other way. Nothing comes back, and nothing can be read to check it took,
/// so the only error this can report is a bus that never went idle -- which the next read will
/// find anyway.
/// Reads one of the auxiliary control shadows. The selector goes in twice, once where a write
/// would take it and once in the read field beside it, which is what the register wants.
fn auxctlRead(which: u16) ?u16 {
    mdioWrite(phy_address, MII_AUX_CTL, AUXCTL_SHDWSEL_MASK |
        (which << AUXCTL_SHDWSEL_READ_SHIFT));
    return mdioRead(phy_address, MII_AUX_CTL);
}

fn auxctlWrite(which: u16, val: u16) void {
    mdioWrite(phy_address, MII_AUX_CTL, which | val);
}

fn shadowRead(which: u16) ?u16 {
    mdioWrite(phy_address, MII_SHADOW, (which & 0x1f) << 10);
    return (mdioRead(phy_address, MII_SHADOW) orelse return null) & 0x3ff;
}

fn shadowWrite(which: u16, val: u16) void {
    mdioWrite(phy_address, MII_SHADOW, SHADOW_WRITE | ((which & 0x1f) << 10) | (val & 0x3ff));
}

/// Puts the two RGMII delays where `rgmii-rxid` wants them -- receive delayed by the PHY, transmit
/// left to the MAC -- and answers with what it found before it touched either, so that a board can
/// say what its firmware had left there.
///
/// This is `bcm54xx_config_clock_delay` for the one mode a Pi 4 uses. The kernel runs it out of the
/// PHY driver at probe; nothing was running it here.
fn configureSkew() ?u32 {
    const was_rx = auxctlRead(AUXCTL_SHDWSEL_MISC) orelse return null;
    auxctlWrite(AUXCTL_SHDWSEL_MISC, was_rx | AUXCTL_MISC_WREN | AUXCTL_MISC_RGMII_SKEW_EN);

    const was_tx = shadowRead(SHADOW_CLK_CTL) orelse return null;
    shadowWrite(SHADOW_CLK_CTL, was_tx & ~SHADOW_CLK_CTL_GTXCLK_EN);

    return (@as(u32, was_rx) << 16) | was_tx;
}

fn mdioWrite(phy: u32, which: u32, val: u16) void {
    reg(UMAC_MDIO_CMD).* = MDIO_START_BUSY | MDIO_WR |
        (phy << MDIO_PMD_SHIFT) | (which << MDIO_REG_SHIFT) | val;
    const until = timer.deadline(1000);
    while (reg(UMAC_MDIO_CMD).* & MDIO_START_BUSY != 0) {
        if (timer.expired(until)) return;
    }
}

/// Puts the PHY where the kernel puts it before anyone waits on a link: advertising everything
/// this board can do, negotiating, and neither isolated from the bus nor powered down. A firmware
/// that used the port before us and parked it afterwards reads exactly like a cable nobody
/// plugged in -- both are a link that never arrives -- so the only way to tell the two apart is to
/// take the PHY out of every state that has a name.
///
/// What it does not do is reset the PHY. `BMCR_RESET` clears the shadow registers with everything
/// else, and on this board they carry the RGMII clock delays. The kernel can afford the reset
/// because `bcm54xx_config_init` writes them back afterwards.
///
/// This now writes them too, which it should have done from the start. Leaving them alone was only
/// ever safe if the firmware left them where `rgmii-rxid` wants them, and on a Raspberry Pi 400 it
/// does not: the link came up at a gigabit and every frame the board sent went nowhere, while not
/// one of the 1477 frames it received had a bad checksum. A delay at both ends of the transmit
/// clock is the one fault that looks like that, and it hides at a hundred megabit because the
/// window there is ten times wider -- which is why the same image worked on the run before.
///
/// Only a missing bit counts as a difference. A PHY is free to report capabilities nobody asked
/// for, and a comparison that called those a change would restart negotiation on every pass --
/// and negotiation that restarts every second never finishes, which looks from the outside
/// precisely like the fault this is here to clear.
fn phyConfigure() void {
    // Once, before anything waits on the link, and before the gate below can return early: the
    // delays decide whether a frame is readable at the other end, not whether a link appears, so
    // a pass that skips them is a pass that leaves the board mute.
    if (!skew_written) {
        skew_written = true;
        skew_was = configureSkew();
    }
    if (!timer.expired(restart_after)) return;
    const bmcr = mdioRead(phy_address, MII_BMCR) orelse return;
    var restart = false;

    const adv = mdioRead(phy_address, MII_ADVERTISE) orelse 0;
    if (adv & ADVERTISE_ALL != ADVERTISE_ALL) {
        mdioWrite(phy_address, MII_ADVERTISE, adv | ADVERTISE_ALL);
        restart = true;
    }
    const gig = mdioRead(phy_address, MII_CTRL1000) orelse 0;
    if (gig & CTRL1000_ALL != CTRL1000_ALL) {
        mdioWrite(phy_address, MII_CTRL1000, gig | CTRL1000_ALL);
        restart = true;
    }

    // Restarting costs the seconds negotiation takes to run again, so it is worth doing only when
    // something being negotiated over has moved, or when it was never going to happen at all.
    // `genphy_config_aneg` weighs it the same way.
    const parked = (bmcr & (BMCR_PDOWN | BMCR_ISOLATE) != 0) or (bmcr & BMCR_ANENABLE == 0);
    if (restart or parked) {
        mdioWrite(phy_address, MII_BMCR, (bmcr & ~(BMCR_PDOWN | BMCR_ISOLATE)) |
            BMCR_ANENABLE | BMCR_ANRESTART);
        restart_after = timer.deadline(restart_interval_us);
    }
}

/// What the two ends settled on, in the bits `UMAC_CMD` wants, or null while there is nothing to
/// tell the MAC yet. The standard gives the order: the fastest mode both of them advertised,
/// gigabit resolved from its own pair of registers because it was added after the others ran out
/// of room. No register reports the result, so this is worked out rather than read, exactly as
/// `bcmgenet_mac_config` is handed it.
///
/// A link that is down has no answer, and that is the whole reason for the null. Asked anyway,
/// this would find nothing in common with a partner that never spoke and fall out at the bottom
/// of the list holding ten megabits, half duplex -- the slowest thing the standard describes --
/// and hand it to the MAC as fact. A MAC told the wrong speed is a quiet failure of the worst
/// kind: the descriptors drain, the counters move, and nothing the chip puts on the wire can be
/// read at the other end.
///
/// Pause is ignored in both directions because this image advertises no pause, which is the rule
/// the kernel applies: whichever direction was not negotiated gets its ignore bit.
fn negotiated() ?u32 {
    _ = mdioRead(phy_address, MII_BMSR);
    const bmsr = mdioRead(phy_address, MII_BMSR) orelse return null;
    const ready = BMSR_LINK | BMSR_ANEGCOMPLETE;
    if (bmsr & ready != ready) return null;

    const ctrl1000 = mdioRead(phy_address, MII_CTRL1000) orelse 0;
    const stat1000 = mdioRead(phy_address, MII_STAT1000) orelse 0;
    if (ctrl1000 & ADVERTISE_1000FULL != 0 and stat1000 & LPA_1000FULL != 0) return CMD_SPEED_1000 | CMD_PAUSE_IGNORE;
    if (ctrl1000 & ADVERTISE_1000HALF != 0 and stat1000 & LPA_1000HALF != 0) return CMD_SPEED_1000 | CMD_HD_EN | CMD_PAUSE_IGNORE;
    const mine = mdioRead(phy_address, MII_ADVERTISE) orelse 0;
    const theirs = mdioRead(phy_address, MII_LPA) orelse 0;
    const common = mine & theirs;
    if (common & ADVERTISE_100FULL != 0) return CMD_SPEED_100 | CMD_PAUSE_IGNORE;
    if (common & ADVERTISE_100HALF != 0) return CMD_SPEED_100 | CMD_HD_EN | CMD_PAUSE_IGNORE;
    if (common & ADVERTISE_10FULL != 0) return CMD_SPEED_10 | CMD_PAUSE_IGNORE;
    return CMD_SPEED_10 | CMD_HD_EN | CMD_PAUSE_IGNORE;
}

/// What the MAC was last told, so that the telling can be skipped when nothing has moved.
var applied: u32 = 0;

/// Brings the PHY up to date and, if the link now says something different, tells the MAC. Returns
/// whether there is a link to speak over.
///
/// The kernel runs this from the PHY's state machine on every link event rather than once at open,
/// and this board needs it for the same reason and one of its own: there is no keyboard here. A
/// cable plugged in ten minutes after power-on has to start working by itself, because the only
/// other way to pick it up is a power cycle, and a board that has to be power-cycled to notice a
/// cable is a board that looks broken.
pub fn relink() bool {
    phyConfigure();
    const cmd = (negotiated() orelse return false) | CMD_ALWAYS;
    if (cmd == applied) return true;
    // The two writes the chip is known to want: the speed on its own, then the directions.
    reg(UMAC_CMD).* = cmd & ~CMD_ALWAYS;
    timer.delayUs(2);
    reg(UMAC_CMD).* = cmd;
    applied = cmd;
    return true;
}

/// Brings the whole path up: the UniMAC out of reset, the port joined to its PHY, the status
/// blocks on, a ring at each end with the DMA enabled behind it, and the MAC clocked. Then the
/// PHY is set negotiating and waited on, because a frame handed to a MAC whose link is down is
/// dropped without trace.
///
/// Returns whether the link came up. Everything before that always succeeds -- the MAC is in the
/// chip and needs no bus walked to reach it -- but the wire is the board's business, and saying so
/// is what lets the caller report a dead cable instead of sending into it.
pub fn init() bool {
    // The soft reset, held while the rest is written. `SYS_RBUF_FLUSH_CTRL` first: the driver
    // clears it before the reset because some parts come up with its reset bit set.
    // U-Boot drives this register through a full cycle rather than writing a zero: bit 1 is the
    // UniMAC's own reset on this part, and the firmware has used this controller before we get
    // here. The kernel can skip it because the kernel is not the first thing to run.
    const flush = reg(SYS_RBUF_FLUSH_CTRL).*;
    reg(SYS_RBUF_FLUSH_CTRL).* = flush | (1 << 1);
    timer.delayUs(10);
    reg(SYS_RBUF_FLUSH_CTRL).* = flush & ~@as(u32, 1 << 1);
    timer.delayUs(10);
    reg(SYS_RBUF_FLUSH_CTRL).* = 0;
    timer.delayUs(10);
    // The reset is held with loopback on, which is what U-Boot does and the kernel does not.
    // U-Boot is the one of the two that starts from a cold chip, as this image does.
    reg(UMAC_CMD).* = 0;
    reg(UMAC_CMD).* = CMD_SW_RESET | CMD_LCL_LOOP_EN;
    timer.delayUs(2);
    reg(UMAC_CMD).* = 0;
    reg(UMAC_MIB_CTRL).* = MIB_RESET_ALL;
    reg(UMAC_MIB_CTRL).* = 0;

    // A flush of the transmit side, in case the firmware left anything queued.
    reg(UMAC_TX_FLUSH).* = 1;
    timer.delayUs(10);
    reg(UMAC_TX_FLUSH).* = 0;

    reg(UMAC_MAX_FRAME_LEN).* = MAX_FRAME_LEN;
    reg(TBUF_CTRL).* |= TBUF_64B_EN;
    reg(RBUF_CTRL).* |= RBUF_ALIGN_2B;
    reg(RBUF_TBUF_SIZE_CTRL).* = 1;

    reg(SYS_PORT_CTRL).* = PORT_MODE_EXT_GPHY;
    var oob = reg(EXT_RGMII_OOB_CTRL).*;
    oob &= ~(OOB_DISABLE | ID_MODE_DIS);
    oob |= RGMII_MODE_EN | RGMII_LINK;
    reg(EXT_RGMII_OOB_CTRL).* = oob;

    reg(UMAC_MAC0).* = (@as(u32, mac[0]) << 24) | (@as(u32, mac[1]) << 16) |
        (@as(u32, mac[2]) << 8) | @as(u32, mac[3]);
    reg(UMAC_MAC1).* = (@as(u32, mac[4]) << 8) | @as(u32, mac[5]);
    // And no filtering on top of the address, which is the other half of asking for every frame.
    reg(UMAC_MDF_CTRL).* = 0;

    initDma();

    // And the MAC itself, in the two writes the kernel is careful to use: the soft reset is let
    // go of first, with the speed but with neither direction enabled, and only after a hold are
    // TX and RX turned on. `bcmgenet_mii_setup` goes out of its way to do it in that order --
    // clear, `udelay(2)`, then enable -- so a single write carrying both is a thing the chip is
    // known not to accept.
    // A gigabit, full duplex, as the standing guess. It is what this PHY and any switch it is
    // likely to meet will settle on, and it is what the MAC holds until negotiation has an answer
    // of its own -- held from here rather than from the end of the wait, so that a link which
    // comes up while this is still counting is a link that already works.
    const guess = CMD_SPEED_1000 | CMD_PAUSE_IGNORE;
    reg(UMAC_CMD).* = guess;
    timer.delayUs(2);
    reg(UMAC_CMD).* = guess | CMD_ALWAYS;
    applied = guess | CMD_ALWAYS;

    // Then the PHY, and the wait. A board that powers up with the cable already in spends a
    // second or two negotiating, and the speed cannot be asked for until there is a link to have
    // one. The loop keeps asking rather than sleeping, so the MAC is told the moment there is
    // something to tell it.
    const until = timer.deadline(link_timeout_us);
    while (!timer.expired(until)) {
        if (relink()) return true;
    }
    return false;
}

/// Both DMA engines: a ring each, a buffer behind every receive descriptor, and the engine and
/// that ring enabled. The order matters at the end -- a ring enabled behind a disabled engine
/// moves nothing, and the engine's own bit is in the same register as the rings'.
fn initDma() void {
    // Halt whatever the firmware left running, and wait for each engine to say it has stopped.
    // `DMA_STATUS` is the answer to `DMA_CTRL`, not a copy of it.
    inline for (.{ RDMA_REGS, TDMA_REGS }) |regs| {
        reg(regs + DMA_CTRL).* = 0;
        const until = timer.deadline(10_000);
        while (reg(regs + DMA_STATUS).* & DMA_DISABLED == 0) {
            if (timer.expired(until)) break;
        }
        reg(regs + DMA_SCB_BURST_SIZE).* = DMA_BURST;
    }

    // Each ring spans the first `rx_count` descriptors of its own block. END_ADDR is the last
    // word of the ring rather than one past it, which is a place to be off by three.
    inline for (.{ RDMA_RINGS, TDMA_RINGS }, .{ rx_ring, tx_ring }) |rings, idx| {
        ring(rings, idx, RING_START_ADDR).* = 0;
        ring(rings, idx, RING_END_ADDR).* = rx_count * DESC_WORDS - 1;
        ring(rings, idx, RING_BUF_SIZE).* = (rx_count << 16) | rx_stride;
        ring(rings, idx, RING_MBUF_DONE_THRESH).* = 1;
        // The engine's own two pointers into the descriptor block, which start where the ring
        // does. They are not the indices above: those count frames, these address words.
        ring(rings, idx, RING_POINTER).* = 0;
        ring(rings, idx, RING_WRITE_PTR).* = 0;
    }

    // Where each ring's pair of indices starts. The chip's own index is not ours to set -- U-Boot's
    // driver, which brings this same controller up from bare metal, says in as many words that it
    // cannot be initialised to zero -- so the index this code keeps is started wherever the chip's
    // already stands. Two indices that disagree at the outset describe a ring that is already full
    // of frames nobody wrote, or empty of frames that were never sent.
    tx_base = ring(TDMA_RINGS, tx_ring, RING_CHIP_INDEX).* & 0xffff;
    ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* = tx_base;
    rx_base = ring(RDMA_RINGS, rx_ring, RING_CHIP_INDEX).* & 0xffff;
    ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* = rx_base;

    // The two meanings of 0x28. Transmit wants no rate limiting, which is a zero and which the
    // kernel writes for ring 0 and only ring 0; receive wants the two water marks.
    ring(TDMA_RINGS, tx_ring, RING_FLOW_PERIOD).* = 0;
    ring(RDMA_RINGS, rx_ring, RING_XON_XOFF).* = (DMA_FC_THRESH_LO << 16) | DMA_FC_THRESH_HI;

    // How the transmit engine chooses a ring. Nothing here uses a second one, but the engine does
    // not know that, and an arbiter left in whatever state the firmware wanted serves nobody.
    reg(TDMA_REGS + DMA_ARB_CTRL).* = DMA_ARBITER_SP;
    reg(TDMA_REGS + DMA_PRIORITY_0).* = DMA_PRIORITY_RING0;
    reg(TDMA_REGS + DMA_PRIORITY_1).* = 0;
    reg(TDMA_REGS + DMA_PRIORITY_2).* = 0;

    var i: u32 = 0;
    while (i < rx_count) : (i += 1) {
        desc(RDMA_DESC, i, 1).* = rx_bufs + i * rx_stride;
        desc(RDMA_DESC, i, 2).* = 0;
        desc(RDMA_DESC, i, 0).* = (rx_stride << DESC_LEN_SHIFT) | DESC_OWN;
    }

    reg(RDMA_REGS + DMA_RING_CFG).* = @as(u32, 1) << @intCast(rx_ring);
    reg(RDMA_REGS + DMA_CTRL).* = (@as(u32, 1) << @intCast(rx_ring + DMA_RING_BUF_EN_SHIFT)) | DMA_EN;
    reg(TDMA_REGS + DMA_RING_CFG).* = @as(u32, 1) << @intCast(tx_ring);
    reg(TDMA_REGS + DMA_CTRL).* = (@as(u32, 1) << @intCast(tx_ring + DMA_RING_BUF_EN_SHIFT)) | DMA_EN;
}

/// Draws what this chip has to say about itself, for a board with no other way to say it. Each
/// line is one register, and together they answer the question a silent board raises: how far did
/// the bring-up get, and did anything move afterwards.
pub fn diagnose() void {
    screen.report(2, 0x0002, reg(0x000).*, true); // SYS_REV_CTRL: the window answers at all
    screen.report(3, 0x0003, reg(UMAC_CMD).*, reg(UMAC_CMD).* & (CMD_TX_EN | CMD_RX_EN) != 0);
    // Both engines' control registers share a row, receive above transmit, to spend the row saved
    // on what the MAC counted: frames seen on the wire, and of those, frames with a bad checksum.
    // The receive engine's status above the control register it answers, which is the pairing
    // that made the transmit engine's row worth having. The control register alone was this row
    // for a long time and said only what this image had written into it; the status is the chip
    // speaking. A clear bit 0 is a running engine and a clear bit 1 a running ring 0.
    // All thirty-two bits of it, and not the control register beside it as this row first had:
    // the ring bits run to bit 17 and a ring past the fifteenth has nothing to say in a half
    // word. The control register was this image's own writing read back anyway, and the status
    // answers it bit for bit.
    const rstatus = reg(RDMA_REGS + DMA_STATUS).*;
    const rx_bit = @as(u32, 1) << @intCast(rx_ring + DMA_RING_BUF_EN_SHIFT);
    screen.report(4, 0x0013, rstatus, rstatus & (DMA_DISABLED | rx_bit) == 0);
    screen.report(5, 0x0011, ((reg(UMAC_MIB_RX_PKT).* & 0xffff) << 16) |
        (reg(UMAC_MIB_RX_FCS).* & 0xffff), reg(UMAC_MIB_RX_PKT).* != 0);
    // The PHY's own control register above what the other end offered. `EXT_RGMII_OOB_CTRL` had
    // this row and gave it up: this image writes that register itself and has twice watched it
    // read back what was written, while these two are the board's only account of why a link is
    // or is not there. A `BMCR` without `BMCR_ANENABLE`, or with the power-down or isolate bit
    // set, is a PHY that was parked and will never negotiate; an `LPA` of zero with negotiation
    // finished is nobody on the other end of the cable.
    const bmcr = mdioRead(phy_address, MII_BMCR) orelse 0xffff;
    const lpa = mdioRead(phy_address, MII_LPA) orelse 0xffff;
    screen.report(6, 0x0012, (@as(u32, bmcr) << 16) | lpa, bmcr != 0xffff and
        (bmcr & (BMCR_PDOWN | BMCR_ISOLATE) == 0) and (bmcr & BMCR_ANENABLE != 0));
    // What the receive buffer overflowed by, above what arrived in it broken. `RBUF_CTRL` and
    // `TBUF_CTRL` had this row and gave it up: this image writes both of them and has watched
    // them read back what it wrote, whereas these two answer the question the screen could not.
    // Row 7 is the board's own as well: `0017`, which machine on the wire it is asking after.
    // `0014` had it and counted frames the receive buffer had no room for, which has read zero on
    // every card since the receive ring started working and is a solved problem taking up a row
    // that an open one needs.

    // The PHY, read over MDIO. All ones is the bus not answering, which is itself worth seeing:
    // it means the chip is there but its MDIO is not, and no amount of DMA will help.
    // What the transmit engine itself is doing, for the case the indices have already shown: a
    // ring with frames on it that the chip never takes. `DMA_STATUS` answers `DMA_CTRL` bit for
    // bit -- `bcmgenet_tdma_disable` waits for exactly the mask it cleared to appear there -- so
    // bit 0 clear is a running engine and bit 1 clear a running ring 0, and the rest being set is
    // only the sixteen rings nothing here uses. Beside it the burst size, which is the one number
    // on this chip that differs from the rest of its family. Then the engine's own place in the
    // descriptor block: a read pointer still at the ring's start has not fetched one descriptor.
    const tstatus = reg(TDMA_REGS + DMA_STATUS).*;
    // What the firmware had left in the two RGMII clock delays, which is the one thing on this
    // screen that nobody could have found out any other way. The top half is the auxiliary
    // control shadow, whose `0100` is the receive delay; the bottom is the clock control shadow,
    // whose `0200` is the transmit delay that has to be off for `rgmii-rxid` to mean anything.
    // Green says the PHY answered, not that what it answered was right.
    screen.report(17, 0x0018, skew_was orelse 0, skew_was != null);

    screen.report(15, 0x000f, ((tstatus & 0xffff) << 16) | (reg(TDMA_REGS + DMA_SCB_BURST_SIZE).* & 0xffff), tstatus & DMA_DISABLED == 0);
    // Row 16 is the board's own, not this file's: `0016`, whether anything on the wire has
    // answered it. The loopback self-test had it, and has been retired now that it has given its
    // answer -- it tied the MAC to itself inside the chip, which says nothing about the wire and
    // left the transmit side in a mode nothing else here puts it in.

    // Both reads of the link bit, because it latches low: the first says whether the link has
    // dropped since anyone last looked, the second says where it stands now. Two halves that
    // disagree are a link that is flapping, which no single read could ever have shown.
    const latched = mdioRead(phy_address, MII_BMSR) orelse 0xffff;
    const now = mdioRead(phy_address, MII_BMSR) orelse 0xffff;
    screen.report(9, 0x0009, (@as(u32, latched) << 16) | now, now != 0xffff and now & BMSR_LINK != 0);

    // And whether anything has actually moved. Each engine keeps two indices: what this image has
    // handed it, and what it has taken. Handed-without-taken is a chip that is not running; both
    // climbing together is a working link. One number each would not tell the two apart, which is
    // why the first screen's pair of zeroes meant nothing -- at that point nothing had been sent.
    screen.report(10, 0x000a, (ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* & 0xffff) << 16 |
        (ring(TDMA_RINGS, tx_ring, RING_CHIP_INDEX).* & 0xffff), txMoving());
    screen.report(11, 0x000b, (ring(RDMA_RINGS, rx_ring, RING_CHIP_INDEX).* & 0xffff) << 16 |
        (ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* & 0xffff), rxArrived());
}

/// Whether the transmit engine has taken everything handed to it. Nothing handed over yet counts as
/// working: a chip cannot be blamed for not having sent what it was never given.
fn txMoving() bool {
    const handed = ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* & 0xffff;
    const taken = ring(TDMA_RINGS, tx_ring, RING_CHIP_INDEX).* & 0xffff;
    return handed == taken;
}

fn rxArrived() bool {
    return ring(RDMA_RINGS, rx_ring, RING_CHIP_INDEX).* & 0xffff != 0;
}

/// Puts one frame on the wire. `body` is the Ethernet frame itself; the status block in front of
/// it is this function's business, and it is zeroed so that the chip is asked for no checksum.
pub fn send(body: []const u8) void {
    var i: u32 = 0;
    while (i < TSB) : (i += 1) poke(tx_buf, i, 0);
    for (body, 0..) |b, j| poke(tx_buf, TSB + @as(u32, @intCast(j)), b);

    const total: u32 = TSB + @as(u32, @intCast(body.len));
    const prod = ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* & 0xffff;
    const index = ((prod -% tx_base) & 0xffff) % rx_count;

    desc(TDMA_DESC, index, 1).* = tx_buf;
    desc(TDMA_DESC, index, 2).* = 0;
    // The chip appends the frame check sequence and pads a runt up to the minimum, both of which
    // follow from `APPEND_CRC`; without it a 42-byte ARP goes out short and unchecksummed and is
    // thrown away by the first switch it reaches.
    desc(TDMA_DESC, index, 0).* = (total << DESC_LEN_SHIFT) | DESC_TX_QTAG |
        DESC_TX_APPEND_CRC | DESC_SOP | DESC_EOP;

    // Bumping the producer index is what sends: everything above is only preparation.
    ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* = (prod +% 1) & 0xffff;
}

/// Takes one frame if the chip has left one, copying it into `out` and returning what it filled.
/// The length comes out of the status block the chip wrote, not out of the descriptor.
pub fn recv(out: []u8) ?[]u8 {
    const prod = ring(RDMA_RINGS, rx_ring, RING_CHIP_INDEX).* & 0xffff;
    const cons = ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* & 0xffff;
    if (prod == cons) return null;

    const index = ((cons -% rx_base) & 0xffff) % rx_count;
    const at = rx_bufs + index * rx_stride;
    // The length comes out of the descriptor, which is where both reference drivers read it and
    // where the chip writes it whatever else is switched on. This used to read the first word of
    // the buffer instead -- the front of the receive status block -- which only holds a length
    // while that block is being produced, and made the one thing every frame needs depend on a
    // feature the image had no other use for.
    const total = (desc(RDMA_DESC, index, 0).* >> DESC_LEN_SHIFT) & 0x0fff;

    var n: usize = 0;
    if (total > RSB) {
        n = @min(total - RSB, out.len);
        var k: usize = 0;
        while (k < n) : (k += 1) out[k] = mem(at + RSB + @as(u32, @intCast(k))).*;
    }

    ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* = (cons +% 1) & 0xffff;
    return out[0..n];
}
