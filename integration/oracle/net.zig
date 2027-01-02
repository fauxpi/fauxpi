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
const timer = @import("timer.zig");

/// How long to wait before asking for an address again, and the longest that may grow to.
///
/// A discover is a single broadcast, and the moment a link comes up is the least reliable moment
/// to send one: a switch that has not finished bringing the port into forwarding drops it and
/// nothing says so. Real clients retransmit, and for the same reason.
///
/// The first retry is quick because a server that is listening at all answers in milliseconds,
/// so a hundred milliseconds of silence already means the first one was lost. Past that the board
/// is waiting on something slower than a server -- a port coming into forwarding, a cable being
/// plugged in -- and asking ten times a second for as long as that takes would be rude, so the
/// wait doubles to a couple of seconds and stays there.
const dhcp_first_retry_us: u64 = 100_000;
const dhcp_max_retry_us: u64 = 2_000_000;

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
/// An exchange with a DHCP server, carried a frame at a time.
///
/// The board used to stand still until it had an address and then never ask again, which is the
/// wrong way round for a machine plugged into a switch as it boots. A port that has not finished
/// coming into forwarding carries nothing for the first several seconds, so the one window the
/// board gave itself was the window in which no answer could arrive -- the board then served for
/// half a minute, taking frames the whole time, with nothing left that would ask for an address.
/// A frame at a time lets it serve while it is still asking, and keep asking for as long as the
/// network takes to start listening.
pub const Exchange = struct {
    /// One identifier for the life of the board. A server that has already offered an address
    /// against it will offer the same one again, which is what should happen: the board asking
    /// again is the same board, not a new one.
    xid: u32 = 0xfa_11_c0_de,
    offered: bool = false,
    yiaddr: [4]u8 = @splat(0),
    server_id: ?[4]u8 = null,
    /// How many frames have been handed to `consider`, which is every frame the board has seen.
    seen: u32 = 0,
    ask_again: u64 = 0,
    retry_us: u64 = dhcp_first_retry_us,

    /// Sends the next message, if one is due.
    ///
    /// The request once there has been an offer and the discover until then: starting over with
    /// a discover would throw away the address the server has already set aside, and a lost ack
    /// is at least as likely as a lost offer.
    pub fn ask(self: *Exchange) void {
        if (!timer.expired(self.ask_again)) return;
        const out = if (self.offered) dhcp.build(&dhcp_out, .{
            .type = .request,
            .xid = self.xid,
            .mac = wire.mac,
            .requested_ip = self.yiaddr,
            .server_id = self.server_id,
        }) else dhcp.build(&dhcp_out, .{
            .type = .discover,
            .xid = self.xid,
            .mac = wire.mac,
        });
        sendUdp(@splat(0), broadcast_ip, dhcp.client_port, dhcp.server_port, out);
        self.ask_again = timer.deadline(self.retry_us);
        self.retry_us = @min(self.retry_us * 2, dhcp_max_retry_us);
    }

    /// What a frame is worth to the exchange, which for almost all of them is nothing: the board
    /// hears every broadcast on the segment.
    pub fn consider(self: *Exchange, got: []const u8) ?Lease {
        self.seen += 1;
        const payload = udpPayload(got, dhcp.client_port) orelse return null;
        const reply = dhcp.parse(payload, wire.mac) orelse return null;
        if (reply.xid != self.xid) return null;
        switch (reply.type) {
            .offer => {
                if (!self.offered) {
                    self.offered = true;
                    self.yiaddr = reply.yiaddr;
                    self.server_id = reply.server_id;
                    // Answer it now rather than on the next retry: a server holds an offer open
                    // for a little while and there is nothing to gain by using that time up.
                    self.ask_again = 0;
                    self.ask();
                }
                return null;
            },
            .ack => return .{
                .ip = reply.yiaddr,
                .mask = reply.subnet_mask,
                .router = reply.router,
            },
            else => return null,
        }
    }
};
