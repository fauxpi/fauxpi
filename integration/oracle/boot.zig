//! A `kernel8.img` for a Raspberry Pi that brings its Ethernet up, says where it is, and then
//! does what it is told: a hardware oracle in the form of a remote-controlled board.
//!
//! The question this image exists to answer is whether FauxPi's models agree with the silicon.
//! That is not one question but a stream of them, and the earlier shape of this program -- read a
//! fixed list of GPU registers, print them, send the printout -- could only ever ask the ones it
//! was compiled with. Asking a new one meant editing this repository, rebuilding, writing a card,
//! and walking to the board. So the board no longer knows anything about a GPU. It holds a MAC
//! address, an IP stack and a loop that reads and writes words on command, and everything that
//! knows what a V3D is lives in the client, where there is a compiler and a test suite and a way
//! to see what came back.
//!
//! What stays here is the part that cannot: the board has to be reachable before it is useful, and
//! on a Pi 4 nothing reaches it until GENET's DMA is enabled, its status blocks turned on, its
//! RGMII block joined to the PHY and the UniMAC clocked for the speed the PHY negotiated. None of
//! that reads back wrong when it is missing; the board simply says nothing. `genet.zig` has the
//! sequence and why each write is in it.
//!
//! It says where it is, repeatedly, and that is deliberate. A board that announces itself once at
//! boot has to be caught: the listener must already be running, on a machine whose broadcasts
//! reach it, at the second the kernel starts. A beacon every second can be found whenever somebody
//! thinks to look, and is also the only evidence available that the board is still alive after a
//! command that did not come back.
//!
//! Every wait is bounded. An oracle that hangs tells you nothing and costs a power cycle.
//!
//! The MMU stays off, so every access is Device-nGnRnE: a register read is a register read and no
//! cache can answer it from a stale line. That is right for registers and is a limitation for the
//! buffers a GPU control list will need, which the GPU reads through its own MMU -- a client that
//! gets that far will have to say so in what it writes.

const board = @import("board.zig");
const uart = @import("uart.zig");
const wire = @import("wire.zig");
const net = @import("net.zig");
const agent = @import("agent.zig");
const timer = @import("timer.zig");

const putc = uart.putc;
const puts = uart.puts;

/// How many times to ask the link for a frame before giving up, which the link decides: a GENET
/// poll is two register reads and a USB one is a transfer, so the two budgets differ by three
/// orders of magnitude and neither number serves the other board.
const recv_limit: u32 = wire.recv_limit;

/// Where the board listens and where it beacons. Nothing claims this port; it is simply one to
/// listen on, and the user picks it up with a packet capture or anything that will read a datagram.
const port: u16 = 9000;

/// How often to say where the board is. A second is often enough that nobody has to time their
/// arrival and rare enough that a capture of an idle board is still readable.
const beacon_interval_us: u64 = 1_000_000;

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

/// The chip, as the command language sees it. There is no checking of addresses here on purpose:
/// reaching a GPU means the power manager, the async bridges, V3D's own window and buffers in RAM,
/// and a list of permitted ranges would be a list of questions that cannot be asked. A client can
/// therefore tell the board to overwrite the image running it. The cure is a power cycle.
fn busRead(_: *anyopaque, addr: u32) u32 {
    return mmio(addr).*;
}

fn busWrite(_: *anyopaque, addr: u32, value: u32) void {
    mmio(addr).* = value;
}

fn busDelay(_: *anyopaque, us: u32) void {
    timer.delayUs(us);
}

var bus_ctx: u8 = 0;

fn bus() agent.Bus {
    return .{
        .ctx = &bus_ctx,
        .read32 = busRead,
        .write32 = busWrite,
        .delayUs = busDelay,
    };
}

/// Says the board is here, and enough about it to be told apart from another one: which board it
/// was built for, the MAC that identifies it on the segment, and the address it was given, which
/// is `0.0.0.0` when nothing granted one -- worth knowing, because a board that is beaconing
/// without a lease is a working board on a network with no DHCP, not a broken board.
fn beacon(ip: [4]u8) void {
    var line: [96]u8 = undefined;
    var n: usize = 0;

    const head = "fauxpi-oracle " ++ board.name ++ " mac=";
    @memcpy(line[0..head.len], head);
    n = head.len;
    for (wire.mac) |b| {
        n += hex8(line[n..], b);
    }
    const mid = " ip=";
    @memcpy(line[n..][0..mid.len], mid);
    n += mid.len;
    for (ip, 0..) |b, i| {
        if (i != 0) {
            line[n] = '.';
            n += 1;
        }
        n += dec(line[n..], b);
    }
    const tail = " port=9000\n";
    @memcpy(line[n..][0..tail.len], tail);
    n += tail.len;

    net.sendUdp(ip, net.broadcast_ip, port, port, line[0..n]);
}

fn hex8(out: []u8, value: u8) usize {
    out[0] = "0123456789abcdef"[value >> 4];
    out[1] = "0123456789abcdef"[value & 0xf];
    return 2;
}

fn dec(out: []u8, value: u8) usize {
    if (value >= 100) {
        out[0] = '0' + value / 100;
        out[1] = '0' + (value / 10) % 10;
        out[2] = '0' + value % 10;
        return 3;
    }
    if (value >= 10) {
        out[0] = '0' + value / 10;
        out[1] = '0' + value % 10;
        return 2;
    }
    out[0] = '0' + value;
    return 1;
}

fn putDotted(ip: [4]u8) void {
    for (ip, 0..) |b, i| {
        if (i != 0) putc('.');
        uart.putDec(b);
    }
}

/// The loop: beacon when it is time to, answer a command when one arrives, and otherwise ask the
/// link for a frame. It does not end. A board that stopped serving would have to be power-cycled
/// to be useful again, so there is nothing it could usefully do instead.
fn serve(ip: [4]u8) noreturn {
    var buf: [1536]u8 = undefined;
    var reply: [1400]u8 = undefined;
    var next = timer.now();

    while (true) {
        if (timer.expired(next)) {
            beacon(ip);
            next = timer.deadline(beacon_interval_us);
        }

        const got = wire.recv(&buf) orelse continue;
        const datagram = net.udpFrom(got, port) orelse continue;
        const n = agent.handle(bus(), datagram.payload, &reply);
        // Zero means it was not a command: the board hears every broadcast on the segment, its own
        // beacons included, and must not answer them.
        if (n == 0) continue;
        // Back to whoever asked, by address rather than to everyone -- but still in a broadcast
        // frame, because resolving the client's MAC would mean an ARP implementation and the
        // client's own stack takes the datagram by its address either way.
        net.sendUdp(ip, datagram.src_ip, port, datagram.src_port, reply[0..n]);
    }
}

export fn main() callconv(.c) void {
    uart.init();
    puts("V3D-ORACLE\n");

    // The link first, and nothing before it. Everything this image can report has to leave over
    // Ethernet, so until the link is up there is no one to report to and nothing else is worth
    // attempting -- which is also why a failure here is the one failure the board cannot tell
    // anybody about.
    if (!wire.init()) {
        puts("TIMEOUT=link\n");
        // Nothing can be said, and nothing can be done about it from here. Halting would at least
        // not pretend otherwise, but the beacon loop below costs nothing and a cable plugged in a
        // moment later finds a board that is still trying.
    }
    puts("LINK\n");

    // An address, if the network grants one. The board works without it -- a datagram may be sent
    // from 0.0.0.0 and a client's stack will take a reply from there -- so this is bounded and its
    // failure is not fatal.
    var ip: [4]u8 = @splat(0);
    if (net.dhcpAcquire(recv_limit)) |lease| {
        ip = lease.ip;
        puts("DHCP=");
        putDotted(lease.ip);
        putc('\n');
        if (lease.router) |router| {
            puts("ROUTER=");
            putDotted(router);
            putc('\n');
        }
    } else {
        puts("TIMEOUT=dhcp\n");
    }

    serve(ip);
}
