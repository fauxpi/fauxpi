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

const wire = @import("wire.zig");
const net = @import("net.zig");

const uart: u32 = 0xfe20_1000;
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

// Everything written to the serial port is kept, so that the same report can go out over the
// wire. The board the oracle is really for has no serial console the user can reach, so the
// copy is the one that matters there and the port is only for running it here.
var log: [2048]u8 = undefined;
var log_len: usize = 0;

fn putc(c: u8) void {
    if (log_len < log.len) {
        log[log_len] = c;
        log_len += 1;
    }
    const fr = mmio(uart + 0x18);
    while (fr.* & (1 << 5) != 0) {} // TXFF: wait for room
    mmio(uart).* = c;
}

fn puts(s: []const u8) void {
    for (s) |c| putc(c);
}

fn putHex(v: u32) void {
    const digits = "0123456789abcdef";
    var i: u5 = 8;
    while (i > 0) {
        i -= 1;
        putc(digits[(v >> (@as(u5, i) * 4)) & 0xf]);
    }
}

fn report(name: []const u8, v: u32) void {
    puts(name);
    putc('=');
    putHex(v);
    putc('\n');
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
    while (spins < spin_limit) : (spins += 1) {
        const got = wire.recv(&buf) orelse continue;
        if (got.len >= 42 and got[12] == 0x08 and got[13] == 0x06 and got[21] == 0x02) {
            puts("ARP_REPLY=");
            for (got[22..28], 0..) |b, i| {
                if (i != 0) putc(':');
                putHex8(b);
            }
            putc('\n');
            return;
        }
    }
    puts("TIMEOUT=arp\n");
}

/// Gets an address and sends everything said so far to whoever is listening. This is the point of
/// the image: on the real board nothing above has been seen by anyone until this works.
fn reportHome() void {
    const lease = net.dhcpAcquire(spin_limit) orelse {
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
    net.sendUdp(lease.ip, net.broadcast_ip, report_port, report_port, log[0..log_len]);
    puts("REPORTED\n");
}

fn putDotted(ip: [4]u8) void {
    for (ip, 0..) |b, i| {
        if (i != 0) putc('.');
        putDec(b);
    }
}

fn putDec(v: u8) void {
    if (v >= 100) putc('0' + v / 100);
    if (v >= 10) putc('0' + (v / 10) % 10);
    putc('0' + v % 10);
}

fn putHex8(v: u8) void {
    const digits = "0123456789abcdef";
    putc(digits[v >> 4]);
    putc(digits[v & 0xf]);
}

export fn main() callconv(.c) void {
    puts("V3D-ORACLE\n");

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

    // The way home. Under FauxPi the virtual network answers an ARP request for its gateway, so
    // one exchange shows both directions working without IP, UDP or DHCP above them -- the
    // smallest thing that can fail for a real reason.
    wire.init();
    arpForGateway();
    reportHome();

    puts("END\n");
}
