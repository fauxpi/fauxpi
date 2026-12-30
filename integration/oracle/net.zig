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
//! DHCP is written out rather than taken from Dazzle's `dhcp.zig`, which does the same job and
//! would otherwise have been reused: that file lives in a repository with no licence stated, and
//! copying it into an MIT one is not a decision to make quietly. Only the client half is wanted
//! and it is short.

const genet = @import("genet.zig");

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
    @memcpy(frame[6..12], &genet.mac);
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
    genet.send(frame[0 .. data_at + payload.len]);
}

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

pub const dhcp_client_port = 68;
pub const dhcp_server_port = 67;

const DISCOVER = 1;
const OFFER = 2;
const REQUEST = 3;
const ACK = 5;

/// A DHCP message is a fixed 236-byte front followed by a cookie and then options, and the parts
/// that matter are `yiaddr`, which is the address being handed out, and option 53, which says
/// what kind of message it is.
const dhcp_yiaddr = 16;
const dhcp_cookie = 236;
const dhcp_options = 240;

var dhcp_buf: [548]u8 = undefined;

/// Builds a DISCOVER or a REQUEST. The broadcast flag is set because a machine with no address
/// yet cannot be reached by a unicast reply, which is the whole difficulty DHCP is arranged
/// around.
fn buildDhcp(kind: u8, xid: u32, requested: ?[4]u8, server: ?[4]u8) []const u8 {
    @memset(&dhcp_buf, 0);
    dhcp_buf[0] = 1; // a request, from client to server
    dhcp_buf[1] = 1; // Ethernet
    dhcp_buf[2] = 6; // six bytes of it
    dhcp_buf[4] = @truncate(xid >> 24);
    dhcp_buf[5] = @truncate(xid >> 16);
    dhcp_buf[6] = @truncate(xid >> 8);
    dhcp_buf[7] = @truncate(xid);
    dhcp_buf[10] = 0x80; // broadcast the reply
    @memcpy(dhcp_buf[28..34], &genet.mac);
    dhcp_buf[dhcp_cookie] = 0x63;
    dhcp_buf[dhcp_cookie + 1] = 0x82;
    dhcp_buf[dhcp_cookie + 2] = 0x53;
    dhcp_buf[dhcp_cookie + 3] = 0x63;

    var at: usize = dhcp_options;
    dhcp_buf[at] = 53; // message type
    dhcp_buf[at + 1] = 1;
    dhcp_buf[at + 2] = kind;
    at += 3;
    if (requested) |ip| {
        dhcp_buf[at] = 50; // the address being asked for
        dhcp_buf[at + 1] = 4;
        @memcpy(dhcp_buf[at + 2 ..][0..4], &ip);
        at += 6;
    }
    if (server) |ip| {
        dhcp_buf[at] = 54; // which server is being answered
        dhcp_buf[at + 1] = 4;
        @memcpy(dhcp_buf[at + 2 ..][0..4], &ip);
        at += 6;
    }
    dhcp_buf[at] = 255; // end of options
    at += 1;
    return dhcp_buf[0..at];
}

/// The message type and offered address out of a reply, if it is one and is ours.
fn parseDhcp(msg: []const u8, xid: u32) ?struct { kind: u8, yiaddr: [4]u8, server: [4]u8 } {
    if (msg.len < dhcp_options) return null;
    if (msg[0] != 2) return null; // not a reply
    const got_xid = (@as(u32, msg[4]) << 24) | (@as(u32, msg[5]) << 16) |
        (@as(u32, msg[6]) << 8) | msg[7];
    if (got_xid != xid) return null;
    if (msg[dhcp_cookie] != 0x63 or msg[dhcp_cookie + 1] != 0x82) return null;

    var kind: u8 = 0;
    var server: [4]u8 = @splat(0);
    var at: usize = dhcp_options;
    while (at < msg.len and msg[at] != 255) {
        if (msg[at] == 0) {
            at += 1;
            continue;
        }
        if (at + 2 > msg.len) break;
        const len = msg[at + 1];
        const body = at + 2;
        if (body + len > msg.len) break;
        switch (msg[at]) {
            53 => if (len >= 1) {
                kind = msg[body];
            },
            54 => if (len >= 4) {
                @memcpy(&server, msg[body..][0..4]);
            },
            else => {},
        }
        at = body + len;
    }
    if (kind == 0) return null;
    var yiaddr: [4]u8 = undefined;
    @memcpy(&yiaddr, msg[dhcp_yiaddr..][0..4]);
    return .{ .kind = kind, .yiaddr = yiaddr, .server = server };
}

/// Asks for an address and waits for one, the full four-message exchange. Returns what was
/// granted, or nothing if the network never answered.
pub fn dhcpAcquire(spin_limit: u32) ?[4]u8 {
    const xid: u32 = 0xfa_11_c0_de;
    var buf: [1536]u8 = undefined;

    sendUdp(@splat(0), broadcast_ip, dhcp_client_port, dhcp_server_port, buildDhcp(DISCOVER, xid, null, null));

    var offered: ?[4]u8 = null;
    var server: [4]u8 = @splat(0);
    var spins: u32 = 0;
    while (spins < spin_limit) : (spins += 1) {
        const got = genet.recv(&buf) orelse continue;
        const payload = udpPayload(got, dhcp_client_port) orelse continue;
        const reply = parseDhcp(payload, xid) orelse continue;
        if (reply.kind == OFFER and offered == null) {
            offered = reply.yiaddr;
            server = reply.server;
            sendUdp(@splat(0), broadcast_ip, dhcp_client_port, dhcp_server_port, buildDhcp(REQUEST, xid, reply.yiaddr, reply.server));
        } else if (reply.kind == ACK) {
            return reply.yiaddr;
        }
    }
    return null;
}
