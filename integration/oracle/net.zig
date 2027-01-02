//! Just enough IPv4 above GENET for the oracle to say what it found: an address asked for over
//! DHCP, and its report sent as UDP.
//!
//! Everything here is broadcast. That is not a shortcut so much as the shape of the problem: the
//! board is told nothing about the network it is plugged into, so it cannot know a listener's
//! address, and a broadcast is the one thing that reaches a machine whose address it does not
//! have. It also means no ARP table and no routing, neither of which is worth writing to send a
//! dozen lines once.
//!
//! The UDP checksum is sent as zero, which IPv4 permits and says means "not computed". The IPv4
//! header checksum is not optional and is worked out here.
//!
//! The DHCP itself is Dazzle's, in `dhcp.zig` beside this file: it does the job already, needs no
//! allocator and makes no system calls, which is what a freestanding image requires. This file
//! only carries its messages and reads its replies.

const wire = @import("wire.zig");
const dhcp = @import("dhcp.zig");
const screen = @import("screen.zig");
const timer = @import("timer.zig");

/// How long to spend asking for an address, and how often to ask again inside that.
///
/// This used to be a count of polls, which is a thing no network has ever been measured in. On
/// the simulator a million of them is a long while, because a poll there costs a pass of the
/// machine; on the board a poll is two register reads, so the same number went by in under a
/// second and the board gave up before any server had finished thinking. The two differed by
/// four orders of magnitude and the number had been chosen against the wrong one.
///
/// Asking again matters as much as waiting longer. A discover is a single broadcast sent at the
/// moment a link comes up, which is the least reliable moment there is: a switch that has not
/// finished bringing the port into forwarding drops it and nothing says so. Real clients
/// retransmit, and for the same reason.
const dhcp_timeout_us: u64 = 10_000_000;
const dhcp_retry_us: u64 = 2_000_000;

pub const broadcast_mac: [6]u8 = @splat(0xff);
pub const broadcast_ip: [4]u8 = @splat(0xff);

/// One frame under construction. Built in place so that nothing here needs an allocator.
var frame: [1536]u8 = undefined;

fn put16(at: usize, v: u16) void {
    frame[at] = @truncate(v >> 8);
    frame[at + 1] = @truncate(v);
}

fn put32(at: usize, v: u32) void {
    frame[at] = @truncate(v >> 24);
    frame[at + 1] = @truncate(v >> 16);
    frame[at + 2] = @truncate(v >> 8);
    frame[at + 3] = @truncate(v);
}

/// The one's-complement sum RFC 1071 describes, which is what both the IPv4 header and the UDP
/// pseudo-header are checked with.
fn checksum(bytes: []const u8) u16 {
    var sum: u32 = 0;
    var i: usize = 0;
    while (i + 1 < bytes.len) : (i += 2) {
        sum += (@as(u32, bytes[i]) << 8) | bytes[i + 1];
    }
    if (i < bytes.len) sum += @as(u32, bytes[i]) << 8;
    while (sum >> 16 != 0) sum = (sum & 0xffff) + (sum >> 16);
    return @truncate(~sum);
}

/// Sends `payload` as UDP from `src_ip` to `dst_ip`, both ports given. The frame is broadcast at
/// the Ethernet layer, so no address has to have been resolved first.
pub fn sendUdp(src_ip: [4]u8, dst_ip: [4]u8, src_port: u16, dst_port: u16, payload: []const u8) void {
    const ip_at = 14;
    const udp_at = ip_at + 20;
    const data_at = udp_at + 8;

    @memcpy(frame[0..6], &broadcast_mac);
    @memcpy(frame[6..12], &wire.mac);
    put16(12, 0x0800);

    const udp_len: u16 = @intCast(8 + payload.len);
    const ip_len: u16 = 20 + udp_len;

    frame[ip_at] = 0x45; // version 4, 20-byte header
    frame[ip_at + 1] = 0;
    put16(ip_at + 2, ip_len);
    put16(ip_at + 4, 0); // no identification: nothing here is fragmented
    put16(ip_at + 6, 0);
    frame[ip_at + 8] = 64; // time to live
    frame[ip_at + 9] = 17; // UDP
    put16(ip_at + 10, 0); // checksum, filled in once the rest is written
    @memcpy(frame[ip_at + 12 ..][0..4], &src_ip);
    @memcpy(frame[ip_at + 16 ..][0..4], &dst_ip);
    put16(ip_at + 10, checksum(frame[ip_at .. ip_at + 20]));

    put16(udp_at, src_port);
    put16(udp_at + 2, dst_port);
    put16(udp_at + 4, udp_len);
    put16(udp_at + 6, 0); // no checksum, which IPv4 allows

    @memcpy(frame[data_at..][0..payload.len], payload);
    wire.send(frame[0 .. data_at + payload.len]);
}

/// A datagram that arrived: who sent it, and what they said. The sender's address is kept because
/// a board that answers commands has to answer the machine that gave them, which it learns no
/// other way -- the first thing it hears from a client is the client's own address.
pub const Datagram = struct {
    src_ip: [4]u8,
    src_port: u16,
    payload: []const u8,
};

/// Where a received UDP payload starts, and how long it is, if the frame is one at all and is
/// addressed to `port`. Nothing here checks the destination address: everything is broadcast.
pub fn udpPayload(got: []const u8, port: u16) ?[]const u8 {
    if (got.len < 42) return null;
    if (got[12] != 0x08 or got[13] != 0x00) return null; // not IPv4
    const ip_at: usize = 14;
    const ihl: usize = @as(usize, got[ip_at] & 0x0f) * 4;
    if (got[ip_at] >> 4 != 4 or ihl < 20) return null;
    if (got[ip_at + 9] != 17) return null; // not UDP
    const udp_at = ip_at + ihl;
    if (udp_at + 8 > got.len) return null;
    const dst = (@as(u16, got[udp_at + 2]) << 8) | got[udp_at + 3];
    if (dst != port) return null;
    const udp_len = (@as(u16, got[udp_at + 4]) << 8) | got[udp_at + 5];
    if (udp_len < 8) return null;
    const end = @min(udp_at + udp_len, got.len);
    return got[udp_at + 8 .. end];
}

/// The same, with the sender kept. Written over `udpPayload` rather than beside it so that there
/// is one place that decides what a UDP frame is.
pub fn udpFrom(got: []const u8, port: u16) ?Datagram {
    const payload = udpPayload(got, port) orelse return null;
    const ip_at: usize = 14;
    const ihl: usize = @as(usize, got[ip_at] & 0x0f) * 4;
    const udp_at = ip_at + ihl;
    return .{
        .src_ip = got[ip_at + 12 ..][0..4].*,
        .src_port = (@as(u16, got[udp_at]) << 8) | got[udp_at + 1],
        .payload = payload,
    };
}

pub const dhcp_client_port = dhcp.client_port;
pub const dhcp_server_port = dhcp.server_port;

/// What the network granted, beyond the address: enough to talk to something that is not on this
/// segment, once there is a reason to.
pub const Lease = struct {
    ip: [4]u8,
    mask: ?[4]u8,
    router: ?[4]u8,
};

var dhcp_out: [dhcp.max_message_size]u8 = undefined;

/// Asks for an address and waits for one: the four messages RFC 2131 wants, DISCOVER and REQUEST
/// out, OFFER and ACK back. Returns nothing if the network never answered.
pub fn dhcpAcquire() ?Lease {
    const xid: u32 = 0xfa_11_c0_de;
    var buf: [1536]u8 = undefined;

    // How many frames the chip has handed over, and how long the last one was. Drawn before the
    // frame is looked at, so that a board which dies reading one still says which one: a count
    // that stands still with the beat beside it moving is a network with nothing to say, and a
    // count that stops with the beat is this image dying on the frame whose length is beside it.
    var seen: u32 = 0;
    var offered = false;
    var yiaddr: [4]u8 = @splat(0);
    var server_id: ?[4]u8 = null;

    const give_up = timer.deadline(dhcp_timeout_us);
    var ask_again = timer.now();
    while (!timer.expired(give_up)) {
        if (timer.expired(ask_again)) {
            // The request once there has been an offer, the discover until then. Sending the
            // discover again after an offer would start the exchange over and throw away the
            // address the server has already set aside.
            const out = if (offered) dhcp.build(&dhcp_out, .{
                .type = .request,
                .xid = xid,
                .mac = wire.mac,
                .requested_ip = yiaddr,
                .server_id = server_id,
            }) else dhcp.build(&dhcp_out, .{
                .type = .discover,
                .xid = xid,
                .mac = wire.mac,
            });
            sendUdp(@splat(0), broadcast_ip, dhcp.client_port, dhcp.server_port, out);
            ask_again = timer.deadline(dhcp_retry_us);
            // Say something while waiting. This wait is the longest thing the board does before
            // it starts serving, and a board part-way through it looks exactly like a board that
            // has stopped: the rows above were drawn before the first frame went out and will not
            // change again by themselves. A beat separates the two, and refreshing the rows says
            // whether the chip is taking what it is handed while nobody is listening.
            wire.diagnose();
            screen.beat();
        }

        const got = wire.recv(&buf) orelse continue;
        seen += 1;
        screen.report(12, 0x000c, (seen << 16) | @as(u32, @intCast(got.len & 0xffff)), true);
        const payload = udpPayload(got, dhcp.client_port) orelse continue;
        const reply = dhcp.parse(payload, wire.mac) orelse continue;
        if (reply.xid != xid) continue;
        switch (reply.type) {
            .offer => if (!offered) {
                offered = true;
                yiaddr = reply.yiaddr;
                server_id = reply.server_id;
                sendUdp(@splat(0), broadcast_ip, dhcp.client_port, dhcp.server_port, dhcp.build(&dhcp_out, .{
                    .type = .request,
                    .xid = xid,
                    .mac = wire.mac,
                    .requested_ip = yiaddr,
                    .server_id = server_id,
                }));
                ask_again = timer.deadline(dhcp_retry_us);
            },
            .ack => return .{
                .ip = reply.yiaddr,
                .mask = reply.subnet_mask,
                .router = reply.router,
            },
            else => {},
        }
    }
    // What the wait saw, rather than the zero this used to leave behind. A board that heard
    // nothing at all and a board that heard the whole segment and no server are different
    // faults, and the row that could tell them apart was being wiped on the way out.
    screen.report(12, 0x000c, seen << 16, false);
    return null;
}
