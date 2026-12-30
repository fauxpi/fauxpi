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
//! What it is not kind about is the status block. The chip skips 64 bytes at the front of every
//! buffer it sends and writes 66 at the front of every buffer it fills, and the length of a
//! received frame is read out of that block rather than out of the descriptor. A driver that
//! forgets it sends the first 64 bytes of its own header as the frame.
//!
//! Checksums are left to this code rather than asked of the chip: the offload wants a pseudo-header
//! sum already in place and a byte range described in the status block, which is more apparatus
//! than a handful of fixed-size packets is worth.

const base: u32 = 0xfd58_0000;

const UMAC = 0x800;
const UMAC_CMD = UMAC + 0x008;
const UMAC_MAC0 = UMAC + 0x00c;
const UMAC_MAC1 = UMAC + 0x010;
const SYS_RBUF_FLUSH_CTRL = 0x008;

const CMD_TX_EN: u32 = 1 << 0;
const CMD_RX_EN: u32 = 1 << 1;

const DESC_COUNT = 256;
const DESC_WORDS = 3;
const DESC_RAM = DESC_COUNT * DESC_WORDS * 4;
const RDMA_DESC = 0x2000;
const TDMA_DESC = 0x4000;
const RING_SIZE = 0x40;
const RING_COUNT = 17;
const RDMA_RINGS = RDMA_DESC + DESC_RAM;
const TDMA_RINGS = TDMA_DESC + DESC_RAM;

const RING_CHIP_INDEX = 0x08;
const RING_HOST_INDEX = 0x0c;
const RING_BUF_SIZE = 0x10;
const RING_START_ADDR = 0x14;
const RING_END_ADDR = 0x1c;
const RING_WRITE_PTR = 0x2c;

const DESC_OWN: u32 = 0x8000;
const DESC_EOP: u32 = 0x4000;
const DESC_SOP: u32 = 0x2000;
const DESC_LEN_SHIFT: u5 = 16;

/// The chip's own 64 bytes in front of a frame going out, and the 66 in front of one coming in
/// (the block, then two bytes of padding so an IP header lands on a four-byte boundary).
const TSB = 64;
const RSB = 66;

/// Where the frames live. The image is loaded at 0x80000 and is a few hundred bytes, so anything
/// above a megabyte is ours. With the MMU off these are physical addresses, which is what the
/// chip wants: it does not go through the CPU's translation.
const tx_buf: u32 = 0x10_0000;
const rx_bufs: u32 = 0x11_0000;
const rx_stride: u32 = 0x800;
const rx_count: u32 = 8;

/// A ring of our own making, spanning `rx_count` descriptors from the first. The transmit side
/// uses ring 16, which is the one a driver treats as the default queue.
const tx_ring: u32 = 16;
const rx_ring: u32 = 0;

/// How many times to ask for a frame before giving up. Large, because asking costs two register
/// reads: the controller has either already put a frame in memory or it has not. The Pi 3's link
/// sets this three orders of magnitude lower, each of its polls being a USB transfer rather than a
/// load, and getting the two the same way round is not optional -- too few here and the guest
/// gives up inside a single pass of the simulator, before a frame can be handed over at all.
pub const recv_limit: u32 = 1_000_000;

pub const mac: [6]u8 = .{ 0xb8, 0x27, 0xeb, 0x00, 0x0a, 0xc1 };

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

/// Brings the MAC up: its address, a ring at each end, a buffer behind every receive descriptor,
/// and then both directions enabled. Nothing here waits on the PHY -- the link is the board's
/// business and a frame queued before it is up is simply sent late.
/// Always succeeds: the MAC is in the chip and needs no bus walked to reach it. The answer is a
/// bool only so that both boards' links look the same from above, where a Pi 3's USB can fail.
pub fn init() bool {
    reg(UMAC_CMD).* = 0;
    reg(SYS_RBUF_FLUSH_CTRL).* = 0;

    reg(UMAC_MAC0).* = (@as(u32, mac[0]) << 24) | (@as(u32, mac[1]) << 16) |
        (@as(u32, mac[2]) << 8) | @as(u32, mac[3]);
    reg(UMAC_MAC1).* = (@as(u32, mac[4]) << 8) | @as(u32, mac[5]);

    // Each ring spans the first `rx_count` descriptors of its own block. END_ADDR is the last
    // word of the ring rather than one past it, which is a place to be off by three.
    inline for (.{ RDMA_RINGS, TDMA_RINGS }, .{ rx_ring, tx_ring }) |rings, idx| {
        ring(rings, idx, RING_START_ADDR).* = 0;
        ring(rings, idx, RING_END_ADDR).* = rx_count * DESC_WORDS - 1;
        ring(rings, idx, RING_BUF_SIZE).* = (rx_count << 16) | rx_stride;
        ring(rings, idx, RING_CHIP_INDEX).* = 0;
        ring(rings, idx, RING_HOST_INDEX).* = 0;
        ring(rings, idx, RING_WRITE_PTR).* = 0;
    }

    var i: u32 = 0;
    while (i < rx_count) : (i += 1) {
        desc(RDMA_DESC, i, 1).* = rx_bufs + i * rx_stride;
        desc(RDMA_DESC, i, 2).* = 0;
        desc(RDMA_DESC, i, 0).* = 0;
    }

    reg(UMAC_CMD).* = CMD_TX_EN | CMD_RX_EN;
    return true;
}

/// Puts one frame on the wire. `body` is the Ethernet frame itself; the status block in front of
/// it is this function's business, and it is zeroed so that the chip is asked for no checksum.
pub fn send(body: []const u8) void {
    var i: u32 = 0;
    while (i < TSB) : (i += 1) poke(tx_buf, i, 0);
    for (body, 0..) |b, j| poke(tx_buf, TSB + @as(u32, @intCast(j)), b);

    const total: u32 = TSB + @as(u32, @intCast(body.len));
    const prod = ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* & 0xffff;
    const index = prod % rx_count;

    desc(TDMA_DESC, index, 1).* = tx_buf;
    desc(TDMA_DESC, index, 2).* = 0;
    desc(TDMA_DESC, index, 0).* = (total << DESC_LEN_SHIFT) | DESC_SOP | DESC_EOP;

    // Bumping the producer index is what sends: everything above is only preparation.
    ring(TDMA_RINGS, tx_ring, RING_HOST_INDEX).* = (prod +% 1) & 0xffff;
}

/// Takes one frame if the chip has left one, copying it into `out` and returning what it filled.
/// The length comes out of the status block the chip wrote, not out of the descriptor.
pub fn recv(out: []u8) ?[]u8 {
    const prod = ring(RDMA_RINGS, rx_ring, RING_CHIP_INDEX).* & 0xffff;
    const cons = ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* & 0xffff;
    if (prod == cons) return null;

    const index = cons % rx_count;
    const at = rx_bufs + index * rx_stride;
    var length_status: u32 = 0;
    var b: u32 = 0;
    while (b < 4) : (b += 1) {
        length_status |= @as(u32, mem(at + b).*) << @intCast(b * 8);
    }
    const total = (length_status >> DESC_LEN_SHIFT) & 0x0fff;

    var n: usize = 0;
    if (total > RSB) {
        n = @min(total - RSB, out.len);
        var k: usize = 0;
        while (k < n) : (k += 1) out[k] = mem(at + RSB + @as(u32, @intCast(k))).*;
    }

    ring(RDMA_RINGS, rx_ring, RING_HOST_INDEX).* = (cons +% 1) & 0xffff;
    return out[0..n];
}
