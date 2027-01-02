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
//! When Ethernet is the thing that is broken, Ethernet is no way to report it, and a Pi 400 has no
//! serial console anybody can get at. So the image also draws its findings on HDMI, as rows of
//! `tttt vvvvvvvv`: a tag and a register. The tags are
//!
//!     0000  how far the image has got: 1 screen up, 2 bringing the link up, 3 link returned,
//!           4 asking for an address, 5 serving without one, 6 serving with one. A phase that
//!           stays below 5 is where the board stopped, and one that sits at 5 is a board nobody
//!           has given an address to -- which it goes on asking for, so 5 can still become 6
//!     00ff  a number that goes up once a second while the board is serving. Frozen beside phase
//!           6 means the loop itself has stopped; absent means it never reached the loop
//!
//! The last two rows of the picture carry the same two facts as plain blocks rather than digits:
//! the phase as that many blocks, and below it a block or two changing every second. A font has
//! two ways to say nothing -- a glyph drawn wrong, and a glyph too small to make out across a
//! room -- and neither can be told from a board that stopped before it drew. Blocks are the fill
//! that painted the background, so a screen with any colour on it can draw them.
//!     0002  GENET SYS_REV_CTRL -- 06000000 on a v5, and proof the register window answers
//!     0003  UMAC_CMD after bring-up: bit 0 transmit, bit 1 receive, bits 3:2 the speed
//!     0013  the receive engine's status, all of it. It answers the control register bit for
//!           bit: a clear bit 0 is a running engine, and a clear bit n+1 a running ring n, so
//!           for the ring this image uses that is bit 17
//!     0011  frames the MAC counted off the wire, and of those, frames with a bad checksum
//!     0012  the PHY's `BMCR` above what the other end advertised. Bit 12 of the upper half
//!           is auto-negotiation enabled, bits 10 and 11 are isolate and power-down -- a PHY
//!           with either set is parked and will never find a link. A zero lower half with
//!           negotiation finished is nobody on the other end of the cable
//!     0017  which machine on the wire the board is asking after, picked out of the traffic it
//!           hears. Zero is a board that has heard nothing it could ask about
//!     0009  `BMSR` read twice, latched above current -- halves that differ are a flapping link
//!           in either half. ffff means MDIO did not answer at all
//!     000a  the transmit ring's two indices, handed over in the top half and taken by the chip
//!           in the bottom. Equal is a chip keeping up; a top half that climbs while the bottom
//!           stays at zero is a chip that is not running
//!     000b  the receive ring's, the other way about: what arrived over what has been read
//!     000c  the address DHCP granted, or zero
//!     000d  the picture the firmware had: its width in the top half, its height in the bottom
//!     000e  the bytes from one scanline to the next, which is four times the width unless the
//!           firmware padded the rows
//!     000f  the transmit engine's status in the top half and its burst size in the bottom. The
//!           status answers the control register bit for bit: a clear bit 0 is a running engine
//!           and a clear bit 1 a running ring 0, and the fourteen set above them are the rings
//!           this image leaves alone
//!     0016  how many machines on the wire have answered the board, over how many times it has
//!           asked. This is the only row that says anything goes out: an ARP reply addressed to
//!           this board left the chip, crossed the wire, was understood and came back. A top
//!           half at zero beside a bottom half that climbs is a board nothing can hear, however
//!           well every register above it reads
//!     0100  on a Pi 3, the USB Ethernet chip's identity
//!     00f1  a fault was taken, and this is `ESR_EL1`: what kind. These three rows appear only
//!           when something has gone wrong, in place of the three below the top, and the board
//!           stops as soon as they are drawn
//!     00f2  `FAR_EL1`: the address the faulting access asked for
//!     00f3  `ELR_EL1`: the instruction that asked, which the image's disassembly names
//!
//! Rows are green when the value is what it should be and red when it is not, so the shape of the
//! answer carries from across a room before any of it is read.
//!
//! Every wait is bounded. An oracle that hangs tells you nothing and costs a power cycle.
//!
//! The MMU stays off, so every access is Device-nGnRnE: a register read is a register read and no
//! cache can answer it from a stale line. That is right for registers and is a limitation for the
//! buffers a GPU control list will need, which the GPU reads through its own MMU -- a client that
//! gets that far will have to say so in what it writes.

const std = @import("std");
const builtin = @import("builtin");
const board = @import("board.zig");
// This image runs with the MMU off, and with no translation every access is Device-nGnRnE,
// where an unaligned load is an alignment fault rather than two aligned loads behind the
// scenes -- SCTLR_EL1.A has nothing to do with it. Without `strict_align` the compiler is free
// to fetch eight bytes of a `[8]u8` at once, and it does: the font table landed six bytes off a
// multiple of eight, a Pi 400 took a data abort at the first glyph it drew, and with no vectors
// installed it stopped there -- a screen with a background, one block of a phase counter and not
// a digit on it. No test here could fail on that, because a simulator serves an unaligned load
// like any other and drew all thirteen rows. So the build refuses rather than the board.
comptime {
    if (!std.Target.aarch64.featureSetHas(builtin.cpu.features, .strict_align))
        @compileError("the oracle runs with the MMU off, where an unaligned access faults: " ++
            "build it with the strict_align feature, as build.zig does");
}

const uart = @import("uart.zig");
const wire = @import("wire.zig");
const net = @import("net.zig");
const agent = @import("agent.zig");
const timer = @import("timer.zig");
const screen = @import("screen.zig");

const putc = uart.putc;
const puts = uart.puts;

/// How long the first beacon is held back for, in the hope of having an address to put in it.
///
/// The board beacons from 0.0.0.0 happily enough and a client's stack will answer it, but an
/// address is the more useful thing to announce and one usually arrives within a few tens of
/// milliseconds of the link coming up. Waiting a moment for it costs nothing; waiting for it is
/// what the board used to do, and that is what went wrong.
const first_beacon_us: u64 = 1_000_000;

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
        // And let EL1 use the floating-point registers. 0x33ff is CPTR_EL2 with its RES1 bits
        // set and every trap clear, which is the half of this that has to be done up here.
        \\ mov x0, #0x33ff
        \\ msr cptr_el2, x0
        \\ mov x0, #0x3c5
        \\ msr spsr_el2, x0
        \\ adr x0, 1f
        \\ msr elr_el2, x0
        \\ eret
        \\
        \\1:
        // Somewhere to go when something goes wrong. With no vectors installed a fault branches
        // into whatever the firmware left in VBAR_EL1, which on a board with nothing to print to
        // is indistinguishable from a halt: the screen keeps its last picture and the image is
        // never heard from again. That is how two bugs here were found by elimination rather
        // than read off, and it is a cost this pays once.
        // The other half, and the one that was missing. A core comes out of reset with
        // CPACR_EL1.FPEN clear, which traps every instruction that touches a floating-point or
        // SIMD register straight to EL1 -- and nothing here asks for floating point, so it is
        // easy to believe none is emitted. LLVM uses a `d` register to move eight bytes at a
        // time in ordinary integer code, and one of those sat in the path a frame takes once the
        // chip starts handing frames over. The board trapped on it with ESR 0x1fe00000.
        \\ mov x0, #0x300000
        \\ msr cpacr_el1, x0
        \\ isb
        \\ adrp x0, __vectors
        \\ add x0, x0, #:lo12:__vectors
        \\ msr vbar_el1, x0
        \\ isb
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
        // Zero .bss, which nothing else will. The image is loaded raw, so the section is not in
        // the file at all, and a real board's DRAM comes up holding whatever it held: a global
        // the compiler put there because it starts at zero does not start at zero. FauxPi hands
        // out zeroed memory, so this is a fix that only hardware can need and only hardware can
        // show -- which is the same shape as everything else that went wrong here.
        \\ adrp x0, __bss_start
        \\ add x0, x0, #:lo12:__bss_start
        \\ adrp x1, __bss_end
        \\ add x1, x1, #:lo12:__bss_end
        \\5:
        \\ cmp x0, x1
        \\ b.hs 6f
        \\ str xzr, [x0], #8
        \\ b 5b
        \\6:
        \\ bl %[main]
        \\4:
        \\ b 4b
        :
        : [main] "S" (&main),
    );
}

/// Where every exception lands. All sixteen entries go to one place: which of them was taken says
/// only where the fault came from, and `ESR_EL1` says what it was, which is the more useful half.
/// The architecture wants the table 2048-byte aligned and each entry 128 bytes long, which is what
/// the padding is for; the linker script gives the section the alignment, since a `.balign` here
/// would only move the table away from the symbol `VBAR_EL1` is given.
export fn __vectors() linksection(".vectors") callconv(.naked) noreturn {
    asm volatile (
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        \\ b %[fault]
        \\ .balign 128
        :
        : [fault] "S" (&faulted),
    );
}

/// Draws the fault and stops. The three registers are the whole of what the processor is willing
/// to say: `ESR_EL1` is the class of fault (0x96000021 and its neighbours are an alignment fault
/// on a data access, 0x02000000 an instruction that does not exist), `FAR_EL1` the address asked
/// for, and `ELR_EL1` the instruction that asked. An address in `ELR_EL1` can be looked up in the
/// image's disassembly, which turns a board that stopped into a line of source.
///
/// The rows land on top of the beat and the two registers under it, which are the least worth
/// keeping once something has gone wrong -- and never on the row above them, so that a board which
/// faults still says which image it was running.
fn faulted() callconv(.c) noreturn {
    const esr = asm volatile ("mrs %[out], esr_el1"
        : [out] "=r" (-> u64),
    );
    const far = asm volatile ("mrs %[out], far_el1"
        : [out] "=r" (-> u64),
    );
    const elr = asm volatile ("mrs %[out], elr_el1"
        : [out] "=r" (-> u64),
    );
    screen.report(2, 0x00f1, @truncate(esr), false);
    screen.report(3, 0x00f2, @truncate(far), false);
    screen.report(4, 0x00f3, @truncate(elr), false);
    while (true) asm volatile ("wfe");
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
fn serve(exchange: *net.Exchange) noreturn {
    var buf: [1536]u8 = undefined;
    var reply: [1400]u8 = undefined;
    var ip: [4]u8 = @splat(0);
    var next = timer.deadline(first_beacon_us);
    var neighbour: net.Neighbour = .{};

    screen.phase(5);
    while (true) {
        // Asking, for as long as there is nothing to ask with. The retries space themselves out,
        // so a network that never answers costs a broadcast every couple of seconds.
        if (unset(ip)) exchange.ask();
        // Asked after for as long as the board runs, not only until it answers once. A wire that
        // stops carrying is worth seeing as plainly as one that never did.
        if (neighbour.ask()) report(&neighbour);

        if (timer.expired(next)) {
            beacon(ip);
            // The screen is brought up to date on the same tick as the beacon: one of the two is
            // reaching somebody.
            screen.beat();
            // The link is looked at again on every tick, because a cable can arrive at any
            // moment and the MAC has to be told the speed it arrived at. Before the screen, so
            // what is drawn is the state the board has already acted on.
            _ = wire.relink();
            wire.diagnose();
            // After it, because these two rows are the board's own and `diagnose` draws the ones
            // around them from the chip.
            report(&neighbour);
            next = timer.deadline(beacon_interval_us);
        }

        const got = wire.recv(&buf) orelse continue;
        neighbour.learn(got);
        // Answered before anything else is done with the frame, so that a client waiting on the
        // answer is not kept behind a command the board is still reading registers for.
        _ = net.answerArp(got, ip);
        // Drawn when it changes rather than on the beacon's tick alone. The tick is a second
        // apart, and an answer that arrives between two of them would otherwise not be on the
        // screen at all until the next one -- which is how this row first read as a dead wire.
        if (neighbour.consider(got)) report(&neighbour);
        if (unset(ip)) {
            // How many frames the board has seen and how long the last one was, until there is an
            // address to put here instead. A count that stands still with the beat beside it
            // moving is a network with nothing to say; a count that climbs with no address at the
            // end of it is a segment with no server on it.
            screen.report(12, 0x000c, (exchange.seen << 16) |
                @as(u32, @intCast(got.len & 0xffff)), false);
            if (exchange.consider(got)) |lease| {
                ip = lease.ip;
                announce(lease);
                screen.phase(6);
                // Say so at once rather than at the next tick. The address is the thing a
                // listener is waiting for, and it has waited long enough by definition.
                next = timer.now();
            }
        }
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

    // A monitor first, because it is the only output that does not depend on anything this image
    // brings up. The rows it draws are register readings, each with a tag; what the tags mean is
    // listed above. `fa11c0de` is the first of them and says only that the kernel is running and
    // the firmware gave us a framebuffer -- which, when a board has said nothing over Ethernet
    // and has no serial anybody can reach, is the fact that was missing.
    if (screen.init()) {
        screen.phase(1);
        // What the firmware's own picture turned out to be. Adopted rather than asked for, so this
        // is the one thing about the report that nothing else can report.
        screen.describe();
        // Which image this is, before anything else is attempted. It is the one row that is worth
        // drawing even if everything below it fails, and the first one to read when a board looks
        // the same as it did before a fix.
        // Green whatever it says. A dirty tree is not a reading that is wrong, and a row whose
        // colour depended on it would turn the whole suite red for anyone with an unsaved edit.
        screen.report(8, 0x0001, board.stamp, true);
        puts("SCREEN\n");
    } else {
        puts("TIMEOUT=screen\n");
    }

    // The link first, and nothing before it. Everything this image can report has to leave over
    // Ethernet, so until the link is up there is no one to report to and nothing else is worth
    // attempting -- which is also why a failure here is the one failure the board cannot tell
    // anybody about.
    screen.phase(2);
    const up = wire.init();
    screen.phase(3);
    wire.diagnose();
    if (!up) {
        puts("TIMEOUT=link\n");
        // Nothing can be said, and nothing can be done about it from here. Halting would at least
        // not pretend otherwise, but the beacon loop below costs nothing and a cable plugged in a
        // moment later finds a board that is still trying.
    }
    puts("LINK\n");

    // An address is asked for from inside the serving loop rather than before it. The board used
    // to stand still until it had one and then never ask again, which is the wrong way round: a
    // board that comes up faster than the switch it is plugged into gets nothing in that window,
    // and then serves for as long as it is powered with no way left to ask. It works without one
    // -- a datagram may be sent from 0.0.0.0 and a client's stack will take a reply from there --
    // so there is nothing worth standing still for.
    screen.phase(4);
    var exchange: net.Exchange = .{};
    serve(&exchange);
}

/// The two rows that are the board's own rather than the chip's: who it is asking after, and
/// who has answered.
fn report(neighbour: *const net.Neighbour) void {
    screen.report(16, 0x0016, (neighbour.answered << 16) |
        (neighbour.asked & 0xffff), neighbour.answered != 0);
    screen.report(7, 0x0017, (@as(u32, neighbour.ip[0]) << 24) | (@as(u32, neighbour.ip[1]) << 16) |
        (@as(u32, neighbour.ip[2]) << 8) | neighbour.ip[3], neighbour.ip[0] != 0);
}

/// Whether the board still has no address of its own.
fn unset(ip: [4]u8) bool {
    return ip[0] | ip[1] | ip[2] | ip[3] == 0;
}

/// Says an address out loud, whenever in the board's life it arrives.
fn announce(lease: net.Lease) void {
    screen.report(12, 0x000c, (@as(u32, lease.ip[0]) << 24) | (@as(u32, lease.ip[1]) << 16) |
        (@as(u32, lease.ip[2]) << 8) | lease.ip[3], true);
    puts("DHCP=");
    putDotted(lease.ip);
    putc('\n');
    if (lease.router) |router| {
        puts("ROUTER=");
        putDotted(router);
        putc('\n');
    }
}
