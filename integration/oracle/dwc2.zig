//! The Pi 3's way home: a USB host controller driven far enough to find the Ethernet behind it.
//!
//! A Pi 4 has its MAC in the chip, so `genet.zig` writes a descriptor and bumps an index. A Pi 3
//! has no MAC at all. Its Ethernet is a LAN7800 inside the LAN7515 package, behind a hub, behind
//! this DWC2 controller, so before a single frame can move there has to be a host stack: power a
//! port, reset it, enumerate what answers, address it, configure it, reset the hub port the
//! Ethernet is on, enumerate that too, and only then talk to the chip itself.
//!
//! That is the whole reason this file is longer than the Pi 4's. It is also why it is written
//! against the controller's polled interface rather than its interrupts: a transfer is started by
//! setting CHEN in a channel's HCCHAR and is finished when that channel's HCINT says XFERCOMP, so
//! a bare-metal guest needs no interrupt controller, no vector table and no handlers to move data.
//! It only needs to wait, and waiting is all this image ever does.
//!
//! Addresses handed to the controller are bus addresses, not the CPU's. The `0xc0000000` alias is
//! the uncached view of RAM, which is the one a device should be given: the CPU's caches are not
//! coherent with it on real silicon, and a frame written through the cached alias can still be
//! sitting in a dirty line when the controller reads the memory.

const uart = @import("uart.zig");
const screen = @import("screen.zig");

/// BCM2837 puts its peripherals at 0x3f000000, where a BCM2711 puts them at 0xfe000000. The
/// controller itself is at 0x7e980000 on the VideoCore bus, which is this from the ARM's side.
const base: u32 = 0x3f98_0000;

/// The uncached alias, which is what the controller is given rather than the CPU's own address.
const bus_alias: u32 = 0xc000_0000;

// Global registers
const GAHBCFG = 0x008;
const GUSBCFG = 0x00c;
const GINTSTS = 0x014;
const HPRT0 = 0x440;

const GAHBCFG_DMA_EN: u32 = 1 << 5;

const HPRT0_PRTCONNSTS: u32 = 1 << 0;
const HPRT0_PRTCONNDET: u32 = 1 << 1;
const HPRT0_PRTENA: u32 = 1 << 2;
const HPRT0_PRTRST: u32 = 1 << 8;
const HPRT0_PRTPWR: u32 = 1 << 12;

// A channel's registers, at 0x500 + n * 0x20
const HCCHAR = 0x00;
const HCSPLT = 0x04;
const HCINT = 0x08;
const HCTSIZ = 0x10;
const HCDMA = 0x14;

const HCCHAR_CHEN: u32 = 1 << 31;
const HCINT_XFERCOMP: u32 = 1 << 0;
const HCINT_CHHLTD: u32 = 1 << 1;
const HCINT_STALL: u32 = 1 << 3;
const HCINT_XACTERR: u32 = 1 << 7;
const HCINT_ALL: u32 = 0x7ff;

/// Packet identifiers, which live in the top of HCTSIZ. A SETUP packet is its own, and everything
/// after it alternates; nothing here sends enough back-to-back packets for the alternation to
/// matter, so DATA1 is used throughout.
const PID_DATA1: u32 = 2;
const PID_SETUP: u32 = 3;

const EP_CONTROL: u32 = 0;
const EP_BULK: u32 = 2;

/// Buffers, in RAM the image does not occupy: it loads at 0x80000 and is a couple of kilobytes.
/// With the MMU off these are physical addresses, which is what the bus alias is formed from.
const setup_buf: u32 = 0x10_0000;
const data_buf: u32 = 0x10_1000;
const tx_buf: u32 = 0x10_2000;
const rx_buf: u32 = 0x10_4000;

/// How long to wait on a channel before giving up. A transfer at high speed takes tens of
/// microseconds, so a few thousand reads of the status register is already generous.
///
/// It is this small because of what an empty receive poll costs. Asking for a frame when none has
/// arrived does not always halt the channel, so the wait runs to this limit every time -- and the
/// poll above repeats, so the two multiply. Sized for a register read rather than a transfer, they
/// multiplied to more than a run could execute, and a broken link hung instead of saying so.
const spin_limit: u32 = 4_000;

/// Addresses assigned during enumeration. Any non-zero pair would do; these are simply the order
/// things are found in.
const hub_addr: u32 = 2;
const eth_addr: u32 = 3;

/// The LAN7800's own registers, reached by vendor control requests rather than by load and store.
const ID_REV: u16 = 0x000;
const RFE_CTL: u16 = 0x0b0;
const FCT_RX_CTL: u16 = 0x0c0;
const FCT_TX_CTL: u16 = 0x0c4;
const MAC_CR: u16 = 0x100;
const MAC_RX: u16 = 0x104;
const MAC_TX: u16 = 0x108;

const FCT_CTL_EN: u32 = 1 << 31;
const MAC_RXTX_EN: u32 = 1 << 0;
const RFE_CTL_UCAST_EN: u32 = 1 << 8;
const RFE_CTL_BCAST_EN: u32 = 1 << 10;

/// The chip puts eight bytes of command in front of a frame it is given and ten in front of one it
/// delivers, the second of which carries the length. Forgetting either sends or reads rubbish.
const TX_CMD_LEN: u32 = 8;
const RX_CMD_LEN: u32 = 10;

/// A Raspberry Pi's own prefix, so the address looks like what it is on a network.
pub const mac: [6]u8 = .{ 0xb8, 0x27, 0xeb, 0x00, 0x03, 0xb1 };

fn reg(off: u32) *volatile u32 {
    return @ptrFromInt(base + off);
}

fn chan(n: u32, off: u32) *volatile u32 {
    return reg(0x500 + n * 0x20 + off);
}

fn mem(at: u32) *volatile u8 {
    return @ptrFromInt(at);
}

/// Starts a transfer on a channel and waits for it to finish. Returns false on a stall, a
/// transaction error, or a channel that never came back.
fn run(n: u32, hcchar: u32) bool {
    chan(n, HCINT).* = HCINT_ALL;
    chan(n, HCCHAR).* = HCCHAR_CHEN | hcchar;
    var spins: u32 = 0;
    while (spins < spin_limit) : (spins += 1) {
        const status = chan(n, HCINT).*;
        if (status & (HCINT_STALL | HCINT_XACTERR) != 0) return false;
        if (status & HCINT_XFERCOMP != 0) return true;
        if (status & HCINT_CHHLTD != 0) return false;
    }
    return false;
}

fn charFor(devaddr: u32, epnum: u32, in: bool, eptype: u32, mps: u32) u32 {
    return (devaddr << 22) | (eptype << 18) | (@as(u32, @intFromBool(in)) << 15) | (epnum << 11) | mps;
}

fn tsizeFor(pid: u32, packets: u32, len: u32) u32 {
    return (pid << 29) | (packets << 19) | len;
}

/// A control transfer, which is three transfers wearing one name: the eight-byte request, an
/// optional data stage, and a status stage the other way about. `data` is read into or written
/// from depending on the request's direction bit, which the caller sets in `setup[0]`.
fn control(devaddr: u32, setup: [8]u8, data: ?[]u8) bool {
    for (setup, 0..) |b, i| mem(setup_buf + @as(u32, @intCast(i))).* = b;

    chan(0, HCSPLT).* = 0; // the Ethernet is high speed, so nothing is split
    chan(0, HCDMA).* = bus_alias | setup_buf;
    chan(0, HCTSIZ).* = tsizeFor(PID_SETUP, 1, 8);
    if (!run(0, charFor(devaddr, 0, false, EP_CONTROL, 64))) return false;

    const in = setup[0] & 0x80 != 0;
    var len: u32 = 0;
    if (data) |buf| {
        len = @intCast(buf.len);
        if (!in) {
            for (buf, 0..) |b, i| mem(data_buf + @as(u32, @intCast(i))).* = b;
        }
        chan(0, HCDMA).* = bus_alias | data_buf;
        chan(0, HCTSIZ).* = tsizeFor(PID_DATA1, 1, len);
        if (!run(0, charFor(devaddr, 0, in, EP_CONTROL, 64))) return false;
        if (in) {
            for (buf, 0..) |*b, i| b.* = mem(data_buf + @as(u32, @intCast(i))).*;
        }
    }

    // The status stage goes the opposite way to the data, and carries nothing
    chan(0, HCDMA).* = bus_alias | data_buf;
    chan(0, HCTSIZ).* = tsizeFor(PID_DATA1, 1, 0);
    return run(0, charFor(devaddr, 0, !in or len == 0, EP_CONTROL, 64));
}

fn setAddress(to: u32) bool {
    // Answered by whatever is un-addressed on a port that has just been reset, so the request
    // goes to address zero and its status stage does too
    return control(0, .{ 0x00, 0x05, @truncate(to), 0x00, 0x00, 0x00, 0x00, 0x00 }, null);
}

fn setConfiguration(devaddr: u32) bool {
    return control(devaddr, .{ 0x00, 0x09, 1, 0x00, 0x00, 0x00, 0x00, 0x00 }, null);
}

/// SetPortFeature on the hub: 8 powers a port, 4 resets it. Resetting is what makes the device on
/// that port answer at address zero, which is how enumeration gets a word in at all.
fn setPortFeature(port: u8, feature: u8) bool {
    return control(hub_addr, .{ 0x23, 0x03, feature, 0x00, port, 0x00, 0x00, 0x00 }, null);
}

/// Reads one of the Ethernet chip's registers. `wIndex` carries the register's offset, and the
/// four bytes come back in the data stage.
fn readRegister(at: u16) ?u32 {
    var buf: [4]u8 = @splat(0);
    if (!control(eth_addr, .{
        0xc0,          0xa1,               0x00, 0x00,
        @truncate(at), @truncate(at >> 8), 4,    0x00,
    }, &buf)) return null;
    return @as(u32, buf[0]) | (@as(u32, buf[1]) << 8) | (@as(u32, buf[2]) << 16) | (@as(u32, buf[3]) << 24);
}

fn writeRegister(at: u16, value: u32) bool {
    var buf = [4]u8{
        @truncate(value),       @truncate(value >> 8),
        @truncate(value >> 16), @truncate(value >> 24),
    };
    return control(eth_addr, .{
        0x40,          0xa0,               0x00, 0x00,
        @truncate(at), @truncate(at >> 8), 4,    0x00,
    }, &buf);
}

fn setRegisterBits(at: u16, bits: u32) bool {
    const was = readRegister(at) orelse return false;
    return writeRegister(at, was | bits);
}

/// Brings the controller up and walks the bus to the Ethernet: root port, hub, hub port 1, chip.
/// Says where it stopped if it stops, because "no frame arrived" is not a diagnosis.
/// The Ethernet chip's identity, kept so that the screen can say it on a board whose only
/// working output is a monitor.
var last_id: u32 = 0;

/// What this link has to say about itself. Far less than the Pi 4's, because far less of it is
/// ours: the chip is behind a hub behind a host controller, and if the identity came back the
/// control path works end to end.
/// Nothing to do on this board. A LAN78xx carries its own MAC and its own PHY behind one USB
/// device and settles the speed between them without telling the host, so there is no register
/// here to bring up to date when a cable arrives. On a Pi 4 the MAC is the host's and has to be
/// told; that asymmetry is the whole reason this call exists.
pub fn relink() bool {
    return true;
}

pub fn diagnose() void {
    screen.report(2, 0x0100, last_id, last_id != 0);
}

pub fn init() bool {
    reg(GAHBCFG).* = GAHBCFG_DMA_EN;
    _ = reg(GUSBCFG).*;
    _ = reg(GINTSTS).*;

    // Powering the root port makes the hub appear on it; resetting enables it
    reg(HPRT0).* = HPRT0_PRTPWR;
    reg(HPRT0).* = HPRT0_PRTPWR | HPRT0_PRTRST;
    reg(HPRT0).* = HPRT0_PRTPWR;
    if (reg(HPRT0).* & HPRT0_PRTENA == 0) {
        uart.puts("TIMEOUT=usb_port\n");
        return false;
    }

    // The hub answers at address zero until it is given one of its own
    var desc: [18]u8 = @splat(0);
    if (!control(0, .{ 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00 }, &desc)) {
        uart.puts("TIMEOUT=hub_desc\n");
        return false;
    }
    if (!setAddress(hub_addr) or !setConfiguration(hub_addr)) {
        uart.puts("TIMEOUT=hub_addr\n");
        return false;
    }

    // Port 1 is the Ethernet. Power all three, since a hub that has not powered a port reports
    // nothing connected to it, then reset the one that matters.
    var port: u8 = 1;
    while (port <= 3) : (port += 1) {
        _ = setPortFeature(port, 8);
    }
    if (!setPortFeature(1, 4)) {
        uart.puts("TIMEOUT=eth_port\n");
        return false;
    }

    if (!control(0, .{ 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00 }, &desc)) {
        uart.puts("TIMEOUT=eth_desc\n");
        return false;
    }
    if (!setAddress(eth_addr) or !setConfiguration(eth_addr)) {
        uart.puts("TIMEOUT=eth_addr\n");
        return false;
    }

    // Reading the chip's own identity proves the control path reaches the chip rather than the
    // hub, which would otherwise answer plausibly to everything
    const id = readRegister(ID_REV) orelse {
        uart.puts("TIMEOUT=eth_id\n");
        return false;
    };
    last_id = id;
    uart.puts("LAN_ID=");
    uart.putHex(id);
    uart.putc('\n');

    // Nothing moves until both halves of each direction are enabled: the MAC and the chip's own
    // FIFO controller are separate switches, and a frame handed over with one of them off is
    // taken without complaint and dropped.
    if (!setRegisterBits(MAC_TX, MAC_RXTX_EN) or !setRegisterBits(FCT_TX_CTL, FCT_CTL_EN) or
        !setRegisterBits(MAC_RX, MAC_RXTX_EN) or !setRegisterBits(FCT_RX_CTL, FCT_CTL_EN))
    {
        uart.puts("TIMEOUT=eth_enable\n");
        return false;
    }
    // Accept broadcasts, which is what DHCP and ARP requests arrive as, and unicast, which is
    // what their answers come back as. Taking all unicast saves programming the address filter.
    if (!setRegisterBits(RFE_CTL, RFE_CTL_BCAST_EN | RFE_CTL_UCAST_EN)) {
        uart.puts("TIMEOUT=eth_filter\n");
        return false;
    }
    _ = setRegisterBits(MAC_CR, 0);
    return true;
}

/// Sends one frame, behind the eight command bytes the chip expects. Bulk OUT is endpoint 2.
pub fn send(frame: []const u8) void {
    const len: u32 = @intCast(frame.len);
    // Command A is the length; command B is asking for nothing, since this code works out its own
    // checksums rather than describing them to the chip.
    const cmd_a = len;
    var i: u32 = 0;
    while (i < 4) : (i += 1) {
        mem(tx_buf + i).* = @truncate(cmd_a >> @intCast(i * 8));
        mem(tx_buf + 4 + i).* = 0;
    }
    for (frame, 0..) |b, j| mem(tx_buf + TX_CMD_LEN + @as(u32, @intCast(j))).* = b;

    const total = TX_CMD_LEN + len;
    chan(1, HCSPLT).* = 0;
    chan(1, HCDMA).* = bus_alias | tx_buf;
    chan(1, HCTSIZ).* = tsizeFor(PID_DATA1, (total + 511) / 512, total);
    _ = run(1, charFor(eth_addr, 2, false, EP_BULK, 512));
}

/// Takes one frame if the chip has one. Bulk IN is endpoint 1, and the length is in the command
/// words rather than in anything the controller reports.
/// What the last Bulk IN transfer brought back, and how far through it this has read.
///
/// The chip packs as many frames as will fit into one transfer, which is the point of a bulk
/// endpoint and is what the kernel's driver walks in a loop. This code read the first record of
/// a transfer and threw the rest away, which on a quiet link is invisible -- frames arrive one
/// at a time and every transfer holds exactly one -- and on a busy one loses most of them. It
/// cost an ARP reply that had been packed in behind a DHCP acknowledgement, and nothing at all
/// said so: the frame had been delivered to this board and discarded inside it.
var rx_len: u32 = 0;
var rx_at: u32 = 0;

/// The next frame, from the transfer in hand or from a new one when that is used up.
pub fn recv(out: []u8) ?[]u8 {
    if (rx_at >= rx_len) {
        const want: u32 = 2048;
        chan(1, HCSPLT).* = 0;
        chan(1, HCDMA).* = bus_alias | rx_buf;
        chan(1, HCTSIZ).* = tsizeFor(PID_DATA1, (want + 511) / 512, want);
        if (!run(1, charFor(eth_addr, 1, true, EP_BULK, 512))) return null;
        // How much came back, which the controller reports as how much of the transfer it did
        // not use. Without this there is no way to tell a second record from whatever the buffer
        // happened to hold before.
        const left = chan(1, HCTSIZ).* & 0x7ffff;
        rx_len = if (left > want) 0 else want - left;
        rx_at = 0;
        if (rx_len == 0) return null;
    }

    // Records begin on a four-byte boundary, so one may be preceded by up to three bytes of
    // nothing.
    const at = rx_at + ((4 - (rx_at % 4)) % 4);
    if (at + RX_CMD_LEN > rx_len) {
        rx_at = rx_len;
        return null;
    }
    var cmd_a: u32 = 0;
    var i: u32 = 0;
    while (i < 4) : (i += 1) cmd_a |= @as(u32, mem(rx_buf + at + i).*) << @intCast(i * 8);
    const size = cmd_a & 0x3fff;
    // A transfer with nothing in it reads as a zero length, which is the usual answer. A size
    // that runs off the end of what came back is the padding after the last record.
    if (size <= 4 or at + RX_CMD_LEN + size > rx_len) {
        rx_at = rx_len;
        return null;
    }
    rx_at = at + RX_CMD_LEN + size;

    // The reported size counts the four-byte frame check sequence the chip leaves on the end
    const frame_len = @min(size - 4, @as(u32, @intCast(out.len)));
    var k: u32 = 0;
    while (k < frame_len) : (k += 1) out[k] = mem(rx_buf + at + RX_CMD_LEN + k).*;
    return out[0..frame_len];
}
