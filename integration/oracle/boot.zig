//! A `kernel8.img` for the Pi 4 and Pi 400 (BCM2711) that powers the V3D up, asks it what it is,
//! and says so on the PL011. It is the first step of a hardware oracle: the same image runs under
//! FauxPi and on a real board, and what it prints can be compared word for word.
//!
//! The identity registers are the right place to start because they are the only part of the GPU
//! whose correct value is a fact about the silicon rather than a conclusion about a driver. Every
//! other check needs a control list, which needs the V3D MMU, which needs memory the GPU can
//! reach; these seven words need none of that, so a disagreement here is unambiguous.
//!
//! **The V3D does not answer until its power domain is on, and a kernel is handed a board whose
//! firmware may have left it off.** On a BCM2711 that domain is not the firmware mailbox: the
//! device tree puts V3D's `power-domains` on the `brcm,bcm2711-pm` block at `0x7e100000`, whose
//! `GRAFX` register and AXI async bridges `drivers/pmdomain/bcm/bcm2835-power.c` drives directly.
//! So this image drives them too, rather than asking the firmware.
//!
//! It prints the domain and both bridges **before and after** powering up, not only afterwards.
//! What a real board leaves behind is the thing we do not know and cannot learn from the model,
//! so the image reports it rather than asserting it: `GRAFX_BEFORE` is a measurement, and on
//! hardware it is the first genuinely new fact this work produces.
//!
//! Every wait is bounded and failure is printed rather than spun on. An oracle that hangs tells
//! you nothing and costs a power cycle; one that says `TIMEOUT` tells you where it stopped.
//!
//! Addresses are the ARM physical ones a BCM2711 presents, which is what the kernel's own
//! `fec00000.v3d` node says. Nothing here reads the device tree, so there is nothing to fall out
//! of step with.
//!
//! The MMU stays off. With it off every access is Device-nGnRnE, so a register read is a register
//! read and no cache can answer it from a stale line -- right for these words, and no help at all
//! for the coherency a control list will need, the GPU reading through its own MMU.

const board = @import("board.zig");
const uart = @import("uart.zig");
const mailbox = @import("mailbox.zig");
const wire = @import("wire.zig");
const net = @import("net.zig");

const putc = uart.putc;
const puts = uart.puts;
const putHex = uart.putHex;
const report = uart.report;

const v3d_hub: u32 = 0xfec0_0000;
const v3d_core0: u32 = v3d_hub + 0x4000;

/// The power manager, and the graphics domain inside it that V3D sits in.
const pm_base: u32 = 0xfe10_0000;
const pm_grafx: u32 = pm_base + 0x10c;
const pm_password: u32 = 0x5a00_0000;

const PM_POWUP: u32 = 1 << 0;
const PM_POWOK: u32 = 1 << 1;
const PM_ISPOW: u32 = 1 << 2;
const PM_MEMREP: u32 = 1 << 3;
const PM_MRDONE: u32 = 1 << 4;
const PM_ISFUNC: u32 = 1 << 5;
const PM_V3DRSTN: u32 = 1 << 6;
const PM_PERIRSTN: u32 = 1 << 7;

/// The AXI async bridges. A BCM2711 has a second one beside the V3D, and V3D's own two bridge
/// registers are taken from that one rather than from the first; the power driver refuses to
/// probe unless both answer with "brdg".
const asb_base: u32 = 0xfe00_a000;
const asb_v3d_base: u32 = 0xfec1_1000;
const ASB_BRDG_ID: u32 = 0x20;
const ASB_V3D_S: u32 = 0x08;
const ASB_V3D_M: u32 = 0x0c;
const ASB_REQ_STOP: u32 = 1 << 0;
const ASB_ACK: u32 = 1 << 1;

/// How many times a poll may go round before it gives up. Large enough that a working chip is
/// never called slow, small enough that a dead one is reported in a moment rather than hanging.
const spin_limit: u32 = 1_000_000;

/// How many times to ask the link for a frame before giving up, which the link decides: a GENET
/// poll is two register reads and a USB one is a transfer, so the two budgets differ by three
/// orders of magnitude and neither number serves the other board.
const recv_limit: u32 = wire.recv_limit;

/// Where the report is sent. Nothing claims this port; it is simply one to listen on, and the
/// user picks it up with a packet capture or anything that will read a datagram.
const report_port: u16 = 9000;

const Reg = struct { name: []const u8, at: u32 };
const idents = [_]Reg{
    .{ .name = "CTL_IDENT0", .at = v3d_core0 + 0x0000 },
    .{ .name = "CTL_IDENT1", .at = v3d_core0 + 0x0004 },
    .{ .name = "CTL_IDENT2", .at = v3d_core0 + 0x0008 },
    .{ .name = "HUB_IDENT0", .at = v3d_hub + 0x0008 },
    .{ .name = "HUB_IDENT1", .at = v3d_hub + 0x000c },
    .{ .name = "HUB_IDENT2", .at = v3d_hub + 0x0010 },
    .{ .name = "HUB_IDENT3", .at = v3d_hub + 0x0014 },
};

export fn _start() linksection(".text.boot") callconv(.naked) noreturn {
    asm volatile (
    // EL2: hand over to EL1 in AArch64, as the firmware's kernel is handed to.
        \\ movz x0, #0x8000, lsl #16
        \\ msr hcr_el2, x0
        \\ mov x0, #0x3c5
        \\ msr spsr_el2, x0
        \\ adr x0, 1f
        \\ msr elr_el2, x0
        \\ eret
        \\
        \\1:
        // Only the first core goes on; the firmware releases all four at one address, and four
        // cores writing one UART would interleave their lines.
        \\ mrs x0, mpidr_el1
        \\ and x0, x0, #3
        \\ cbz x0, 3f
        \\2:
        \\ wfe
        \\ b 2b
        \\3:
        // A stack below the image, which is loaded at 0x80000 and is far smaller than that.
        \\ mov sp, #0x80000
        \\ bl %[main]
        \\4:
        \\ b 4b
        :
        : [main] "S" (&main),
    );
}

fn mmio(at: u32) *volatile u32 {
    return @ptrFromInt(at);
}

/// Waits for `mask` to read back as `want` under it, and says so if it never does. Returns
/// whether the wait was satisfied, so a caller can carry on and still report the rest.
fn waitFor(at: u32, mask: u32, want: u32, what: []const u8) bool {
    var spins: u32 = 0;
    while (spins < spin_limit) : (spins += 1) {
        if (mmio(at).* & mask == want) return true;
    }
    puts("TIMEOUT=");
    puts(what);
    putc('\n');
    return false;
}

/// Lets a bridge pass traffic again, which is what the power driver does before it powers the
/// domain behind it up.
fn asbStart(at: u32, what: []const u8) bool {
    const v = mmio(at).*;
    mmio(at).* = pm_password | (v & ~ASB_REQ_STOP);
    return waitFor(at, ASB_ACK, 0, what);
}

/// The graphics domain's power-up, in the order `bcm2835-power.c` does it: open the bridges,
/// raise power and wait for it, repair the memory and wait for that, then take V3D out of reset.
fn powerUpV3d() void {
    _ = asbStart(asb_v3d_base + ASB_V3D_S, "asb_v3d_s");
    _ = asbStart(asb_v3d_base + ASB_V3D_M, "asb_v3d_m");

    mmio(pm_grafx).* = pm_password | PM_POWUP;
    _ = waitFor(pm_grafx, PM_POWOK, PM_POWOK, "powok");

    mmio(pm_grafx).* = pm_password | PM_POWUP | PM_ISPOW | PM_MEMREP;
    _ = waitFor(pm_grafx, PM_MRDONE, PM_MRDONE, "mrdone");

    mmio(pm_grafx).* = pm_password | PM_POWUP | PM_ISPOW | PM_MEMREP |
        PM_MRDONE | PM_ISFUNC | PM_V3DRSTN | PM_PERIRSTN;
}

/// Closes the bridges and drops the domain, which is what the power driver does when nothing is
/// using the GPU. The oracle does it to itself so that its power-up has something to undo: on a
/// board that boots with the domain already on, and under FauxPi where it always is, a power-up
/// that never powers anything up cannot be told from one that works.
fn powerDownV3d() void {
    mmio(pm_grafx).* = pm_password | PM_POWUP | PM_ISPOW | PM_MEMREP | PM_MRDONE | PM_ISFUNC;
    mmio(pm_grafx).* = pm_password;

    const s_at = asb_v3d_base + ASB_V3D_S;
    const m_at = asb_v3d_base + ASB_V3D_M;
    mmio(s_at).* = pm_password | ASB_REQ_STOP;
    mmio(m_at).* = pm_password | ASB_REQ_STOP;
    _ = waitFor(s_at, ASB_ACK, ASB_ACK, "asb_v3d_s_stop");
    _ = waitFor(m_at, ASB_ACK, ASB_ACK, "asb_v3d_m_stop");
}

/// Asks who holds 10.0.2.2 and reports the answer. An ARP request is the least a working MAC can
/// be asked to do: broadcast, no addresses to have been given first, and a reply that can only
/// have come back through the receive ring.
fn arpForGateway() void {
    var frame: [42]u8 = @splat(0);
    @memset(frame[0..6], 0xff); // to everyone
    @memcpy(frame[6..12], &wire.mac);
    frame[12] = 0x08;
    frame[13] = 0x06; // ARP
    frame[14] = 0x00;
    frame[15] = 0x01; // Ethernet
    frame[16] = 0x08;
    frame[17] = 0x00; // IPv4
    frame[18] = 6;
    frame[19] = 4;
    frame[20] = 0x00;
    frame[21] = 0x01; // request
    @memcpy(frame[22..28], &wire.mac);
    @memcpy(frame[28..32], &[4]u8{ 10, 0, 2, 15 });
    @memcpy(frame[38..42], &[4]u8{ 10, 0, 2, 2 });
    wire.send(&frame);

    var buf: [1536]u8 = undefined;
    var spins: u32 = 0;
    while (spins < recv_limit) : (spins += 1) {
        const got = wire.recv(&buf) orelse continue;
        if (got.len >= 42 and got[12] == 0x08 and got[13] == 0x06 and got[21] == 0x02) {
            puts("ARP_REPLY=");
            for (got[22..28], 0..) |b, i| {
                if (i != 0) putc(':');
                uart.putHex8(b);
            }
            putc('\n');
            return;
        }
    }
    puts("TIMEOUT=arp\n");
}

/// Gets an address and sends everything said so far to whoever is listening. This is the point of
/// the image: on the real board nothing above has been seen by anyone until this works.
/// Says what was found before there is any address to say it from.
///
/// Every register this image exists to read has been read by the time the link comes up, so
/// holding the report back until a DHCP server answers makes the measurement hostage to a lease --
/// and a board that never gets one would sit there having learnt the answer and told nobody. A
/// host with no address may send from 0.0.0.0, which is the road DHCP's own first datagram takes,
/// so the report takes it too: a broadcast to the same port the later one uses, so that one filter
/// finds the board whether or not it is ever given an address.
///
/// The later report is still worth sending. This one cannot say what the lease was, and a second
/// copy from a real address is also the proof that the address works.
fn announce() void {
    net.sendUdp(@splat(0), net.broadcast_ip, report_port, report_port, uart.log());
    puts("ANNOUNCED\n");
}

fn reportHome() void {
    const lease = net.dhcpAcquire(recv_limit) orelse {
        puts("TIMEOUT=dhcp\n");
        return;
    };
    puts("DHCP=");
    putDotted(lease.ip);
    putc('\n');
    // Said out loud because on the real board these are the first facts about the network nobody
    // chose: whatever the user's own router handed out, which is worth seeing before anything is
    // read into a report that does not arrive.
    if (lease.mask) |mask| {
        puts("MASK=");
        putDotted(mask);
        putc('\n');
    }
    if (lease.router) |router| {
        puts("ROUTER=");
        putDotted(router);
        putc('\n');
    }
    net.sendUdp(lease.ip, net.broadcast_ip, report_port, report_port, uart.log());
    puts("REPORTED\n");
}

fn putDotted(ip: [4]u8) void {
    for (ip, 0..) |b, i| {
        if (i != 0) putc('.');
        uart.putDec(b);
    }
}

/// The Pi 3's GPU is a VideoCore IV: V3D 2.1, no hub, and three identity words rather than seven.
/// Its power domain is not a register either -- on a BCM2837 the firmware owns it, so it is asked
/// over the mailbox, which is the mirror image of the Pi 4 needing a register rather than the
/// firmware. Both oracles therefore read a different GPU through a different power path, which is
/// the reason for having both rather than trusting one.
fn reportGpuIV() void {
    const v3d: u32 = board.periph + 0xc0_0000;

    // The measurement, as on a Pi 4: what the firmware left the domain in. Under FauxPi the
    // mailbox answers without storing anything, so only hardware can make this interesting.
    report("DOMAIN_BEFORE", mailbox.domainState(mailbox.domain_v3d) orelse 0xffff_ffff);
    const powered = mailbox.setDomainState(mailbox.domain_v3d, 1);
    if (!powered) puts("TIMEOUT=mailbox\n");
    report("DOMAIN_AFTER", mailbox.domainState(mailbox.domain_v3d) orelse 0xffff_ffff);

    report("V3D_IDENT0", mmio(v3d + 0x000).*);
    report("V3D_IDENT1", mmio(v3d + 0x004).*);
    report("V3D_IDENT2", mmio(v3d + 0x008).*);
}

/// The Pi 4's half: a VideoCore VI behind a power domain this image drives itself.
fn reportGpuVI() void {
    // What the firmware left behind. This is the measurement, not the setting: under FauxPi the
    // domain starts fully on, and whether a real board does is the thing nobody here knows.
    report("BRDG_ASB", mmio(asb_base + ASB_BRDG_ID).*);
    report("BRDG_V3D", mmio(asb_v3d_base + ASB_BRDG_ID).*);
    report("GRAFX_BEFORE", mmio(pm_grafx).*);

    powerUpV3d();
    report("GRAFX_AFTER", mmio(pm_grafx).*);

    for (idents) |r| report(r.name, mmio(r.at).*);

    // Last, so that a board which does not survive it has already told us everything else. The
    // domain is dropped and raised again, which is the only way this image can show that its
    // power-up does any work: everywhere we can run it today the domain is on before we start.
    powerDownV3d();
    report("GRAFX_OFF", mmio(pm_grafx).*);
    powerUpV3d();
    report("GRAFX_BACK", mmio(pm_grafx).*);
    report("IDENT0_AGAIN", mmio(v3d_core0).*);
}

export fn main() callconv(.c) void {
    uart.init();
    puts("V3D-ORACLE\n");

    switch (board.which) {
        .pi4 => reportGpuVI(),
        .pi3 => reportGpuIV(),
    }

    // The way home. Under FauxPi the virtual network answers an ARP request for its gateway, so
    // one exchange shows both directions working without IP, UDP or DHCP above them -- the
    // smallest thing that can fail for a real reason.
    if (wire.init()) {
        announce();
        arpForGateway();
        reportHome();
    }

    puts("END\n");
}
