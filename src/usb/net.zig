const std = @import("std");
const host_posix = @import("../host/posix.zig");
const Io = std.Io;
const host_net = std.Io.net;

/// Socket operations are tried without waiting: what is not ready is tried again at the next poll
const no_wait: Io.Timeout = .{ .duration = .{ .raw = .zero, .clock = .awake } };

/// User-mode NAT / SLIRP virtual network stack for the emulated Ethernet and Wi-Fi.
/// Provides virtual gateway `10.0.2.2` (`52:55:0a:00:02:02`), DHCP server (`10.0.2.15/24`),
/// or the same on another 10.0.x.0/24 (`subnet`),
/// ARP responder, ICMP Echo responder, built-in SNTP server (UDP 123), and non-blocking
/// UDP/TCP NAT forwarding via unprivileged host sockets.
pub const VirtualNetwork = struct {
    pub const GATEWAY_MAC = [6]u8{ 0x52, 0x55, 0x0a, 0x00, 0x02, 0x02 };
    pub const DEFAULT_GUEST_MAC = [6]u8{ 0xb8, 0x27, 0xeb, 0x12, 0x34, 0x56 };
    pub const GATEWAY_IP = [4]u8{ 10, 0, 2, 2 };
    pub const DEFAULT_GUEST_IP = [4]u8{ 10, 0, 2, 15 };
    pub const NETMASK = [4]u8{ 255, 255, 255, 0 };
    pub const BROADCAST_IP = [4]u8{ 10, 0, 2, 255 };

    pub const MAX_FRAME_LEN = 1536;
    pub const RX_QUEUE_CAP = 32;
    pub const MAX_UDP_SESSIONS = 16;
    pub const MAX_TCP_CONNS = 16;
    /// The most sent to the guest on one connection that it has not acknowledged
    pub const TCP_RX_BUF_LEN = 16 * 1024;
    /// The most data in one segment to the guest
    pub const TCP_MSS = 1400;
    /// How long a segment waits for the guest's acknowledgement before it is sent
    /// again, at first and at most (doubling each time)
    pub const TCP_RTO_MIN_NS: i96 = 250 * std.time.ns_per_ms;
    pub const TCP_RTO_MAX_NS: i96 = 4 * std.time.ns_per_s;
    /// How many times something is sent again with no acknowledgement before the guest
    /// is taken to be gone and the connection reset
    pub const TCP_MAX_RETRIES = 12;

    pub const UdpSession = struct {
        active: bool = false,
        socket: ?host_net.Socket = null,
        guest_mac: [6]u8 = DEFAULT_GUEST_MAC,
        guest_ip: [4]u8 = DEFAULT_GUEST_IP,
        guest_port: u16 = 0,
        dst_ip: [4]u8 = .{ 0, 0, 0, 0 },
        dst_port: u16 = 0,
        last_tick: u64 = 0,
    };

    pub const TcpState = enum(u8) {
        unused,
        /// The host connect is being made: the guest's SYN is answered when it is
        connecting,
        established,
        fin_sent,
    };

    pub const TcpConn = struct {
        state: TcpState = .unused,
        /// The host connection, once made (connecting until then)
        stream: ?host_net.Stream = null,
        /// Tells this connection's host connect from those of earlier connections in its slot
        generation: u32 = 0,
        /// The guest has finished sending: the host connection is shut for sending once
        /// what the guest sent before is written
        guest_fin: bool = false,
        guest_mac: [6]u8 = DEFAULT_GUEST_MAC,
        guest_ip: [4]u8 = DEFAULT_GUEST_IP,
        guest_port: u16 = 0,
        dst_ip: [4]u8 = .{ 0, 0, 0, 0 },
        dst_port: u16 = 0,
        /// The oldest sequence number sent to the guest that it has not acknowledged
        snd_una: u32 = 0,
        /// The next sequence number to send to the guest (back at `snd_una` to send again)
        snd_nxt: u32 = 0,
        guest_seq: u32 = 0,
        /// How much more the guest said it will take, from `snd_una`
        guest_window: u32 = 0,
        tx_buf: [4096]u8 = undefined,
        tx_len: usize = 0,
        /// What the host sent for the guest, from `snd_una`: kept until the guest
        /// acknowledges it, to be sent again if it is lost
        rx_buf: [TCP_RX_BUF_LEN]u8 = undefined,
        rx_len: usize = 0,
        /// The host has finished sending: a FIN follows the data
        host_eof: bool = false,
        /// The FIN has been sent (at the sequence number after the data)
        fin_out: bool = false,
        /// The guest acknowledging the same thing again, what it does as it gets data
        /// after a segment that was lost
        dup_acks: u8 = 0,
        /// When what is unacknowledged is sent again if it still is, and how long that waits
        rto_deadline_ns: i96 = 0,
        rto_ns: i96 = TCP_RTO_MIN_NS,
        /// How many times in a row it has been sent again with no acknowledgement
        retries: u8 = 0,
        last_tick: u64 = 0,

        /// The sequence number after the data the host has sent
        fn dataEnd(c: *const TcpConn) u32 {
            return c.snd_una +% @as(u32, @intCast(c.rx_len));
        }

        /// Whether something sent to the guest has not been acknowledged
        fn hasUnacked(c: *const TcpConn) bool {
            return c.snd_nxt != c.snd_una or c.fin_out;
        }
    };

    /// Third octet of the network's 10.0.x.0/24 addresses (`GATEWAY_IP` etc. are for 2)
    subnet: u8 = 2,
    guest_mac: [6]u8 = DEFAULT_GUEST_MAC,
    guest_ip: [4]u8 = DEFAULT_GUEST_IP,
    dhcp_enabled: bool = true,
    /// How many DHCP messages to swallow before answering any, which models the thing a board
    /// cannot tell from a broken controller: a switch port that has not finished coming into
    /// forwarding and carries nothing at all for the first seconds after a link comes up. A
    /// client that asks once and waits gets no address on such a port however well it works.
    dhcp_ignore_first: u32 = 0,
    /// Whether everything the guest sends is thrown away. A controller whose transmit path has
    /// been left in the wrong mode takes frames, retires their descriptors and puts nothing on
    /// the wire, and from inside the guest that is indistinguishable from a working one: the
    /// ring indices agree, the counters climb and nobody answers. A driver can only tell the two
    /// apart by provoking a reply, so this is here for tests that check it does.
    tx_black_hole: bool = false,
    ip_id: u16 = 1,
    tick_count: u64 = 0,
    dns_resolved: bool = false,
    host_dns_ip: [4]u8 = .{ 1, 1, 1, 1 },

    rx_frames: [RX_QUEUE_CAP][MAX_FRAME_LEN]u8 = undefined,
    rx_lens: [RX_QUEUE_CAP]u16 = @splat(0),
    rx_head: u5 = 0,
    rx_tail: u5 = 0,
    rx_count: u6 = 0,

    udp_sessions: [MAX_UDP_SESSIONS]UdpSession = @splat(.{}),
    tcp_conns: [MAX_TCP_CONNS]TcpConn = @splat(.{}),

    /// What the host sockets are made and used through: without it (in tests) the network
    /// only answers what it serves itself
    io: ?Io = null,
    /// The host connects still being made, which finish here; made with the first one, and
    /// not to be moved while it has some
    connects: ?Io.Select(ConnectDone) = null,
    connects_buf: [MAX_TCP_CONNS]ConnectDone = undefined,
    /// How many of `connects` have not been taken from it
    connects_pending: usize = 0,

    /// See `setTap`.
    tap: ?*const fn (ctx: *anyopaque, frame: []const u8) void = null,
    tap_ctx: ?*anyopaque = null,

    pub const ConnectDone = union(enum) {
        done: Connected,
    };

    pub const Connected = struct {
        conn: u8,
        generation: u32,
        result: host_net.IpAddress.ConnectError!host_net.Stream,
    };

    fn connectHost(io: Io, address: host_net.IpAddress, conn: u8, generation: u32) Connected {
        return .{ .conn = conn, .generation = generation, .result = address.connect(io, .{ .mode = .stream }) };
    }

    /// The network's addresses: gateway 10.0.<subnet>.2, guest 10.0.<subnet>.15
    pub fn gatewayIp(self: *const VirtualNetwork) [4]u8 {
        return .{ 10, 0, self.subnet, 2 };
    }

    pub fn defaultGuestIp(self: *const VirtualNetwork) [4]u8 {
        return .{ 10, 0, self.subnet, 15 };
    }

    fn broadcastIp(self: *const VirtualNetwork) [4]u8 {
        return .{ 10, 0, self.subnet, 255 };
    }

    pub fn gatewayMac(self: *const VirtualNetwork) [6]u8 {
        return .{ 0x52, 0x55, 0x0a, 0x00, self.subnet, 0x02 };
    }

    pub fn deinit(self: *VirtualNetwork) void {
        for (0..MAX_UDP_SESSIONS) |i| self.closeUdpSession(i);
        for (0..MAX_TCP_CONNS) |i| self.closeTcpConn(i);
        if (self.connects) |*connects| {
            const io = self.io.?;
            while (connects.cancel()) |done| {
                if (done.done.result) |stream| stream.close(io) else |_| {}
            }
            self.connects = null;
            self.connects_pending = 0;
        }
    }

    /// Whether host sockets are open, or being connected, for the guest
    pub fn hasHostSockets(self: *const VirtualNetwork) bool {
        if (self.connects_pending > 0) return true;
        for (&self.udp_sessions) |*s| if (s.socket != null) return true;
        for (&self.tcp_conns) |*c| if (c.stream != null) return true;
        return false;
    }

    /// Whether host connects are being made, which finish without a socket to wait on
    pub fn isConnecting(self: *const VirtualNetwork) bool {
        return self.connects_pending > 0;
    }

    fn closeUdpSession(self: *VirtualNetwork, idx: usize) void {
        const s = &self.udp_sessions[idx];
        if (s.socket) |*socket| socket.close(self.io.?);
        s.* = .{};
    }

    /// A test's wire tap: every frame the guest sends, as it sent it. Nothing in the simulator
    /// proper sets this, and it is left out of the window entirely -- it exists so that a test can
    /// assert on what a guest transmitted rather than on what this stack decided to do with it.
    pub fn setTap(self: *VirtualNetwork, ctx: *anyopaque, tap: *const fn (ctx: *anyopaque, frame: []const u8) void) void {
        self.tap_ctx = ctx;
        self.tap = tap;
    }

    pub fn hasRxFrame(self: *const VirtualNetwork) bool {
        return self.rx_count > 0;
    }

    pub fn enqueueRxFrame(self: *VirtualNetwork, frame: []const u8) void {
        if (frame.len == 0 or frame.len > MAX_FRAME_LEN) return;
        if (self.rx_count >= RX_QUEUE_CAP) return;
        @memcpy(self.rx_frames[self.rx_tail][0..frame.len], frame);
        self.rx_lens[self.rx_tail] = @intCast(frame.len);
        self.rx_tail +%= 1;
        self.rx_count += 1;
    }

    /// The next frame queued for the guest, left in the queue.
    pub fn peekRxFrame(self: *const VirtualNetwork) ?[]const u8 {
        if (self.rx_count == 0) return null;
        return self.rx_frames[self.rx_head][0..self.rx_lens[self.rx_head]];
    }

    pub fn dropRxFrame(self: *VirtualNetwork) void {
        if (self.rx_count == 0) return;
        self.rx_head +%= 1;
        self.rx_count -= 1;
    }

    pub fn popRxFrame(self: *VirtualNetwork, dest: []u8) ?usize {
        if (self.rx_count == 0) return null;
        const frame_len: usize = self.rx_lens[self.rx_head];
        const copy_len = @min(dest.len, frame_len);
        @memcpy(dest[0..copy_len], self.rx_frames[self.rx_head][0..copy_len]);
        self.rx_head +%= 1;
        self.rx_count -= 1;
        return copy_len;
    }

    /// Processes a complete Ethernet frame transmitted by the guest over USB Bulk OUT.
    pub fn handleTxFrame(self: *VirtualNetwork, frame: []const u8) void {
        if (self.tx_black_hole) return;
        // Shown to the tap before anything is made of it. A test that drives a bare-metal guest
        // has to see what the guest actually put on the wire: this stack is a NAT, so a datagram
        // it understands is forwarded to a real socket on the host and one it does not is dropped,
        // and in neither case is the frame itself still available to look at afterwards.
        if (self.tap) |tap| tap(self.tap_ctx.?, frame);
        if (frame.len < 14) return;
        const src_mac = frame[6..12];
        if ((src_mac[0] & 1) == 0) {
            @memcpy(&self.guest_mac, src_mac);
        }
        const ethertype = std.mem.readInt(u16, frame[12..14], .big);
        switch (ethertype) {
            0x0806 => self.handleArp(frame[14..]),
            0x0800 => self.handleIpv4(frame[14..]),
            else => {},
        }
    }

    fn handleArp(self: *VirtualNetwork, pkt: []const u8) void {
        if (pkt.len < 28) return;
        const htype = std.mem.readInt(u16, pkt[0..2], .big);
        const ptype = std.mem.readInt(u16, pkt[2..4], .big);
        const hlen = pkt[4];
        const plen = pkt[5];
        const oper = std.mem.readInt(u16, pkt[6..8], .big);
        if (htype != 1 or ptype != 0x0800 or hlen != 6 or plen != 4 or oper != 1) return;

        const sha = pkt[8..14];
        const spa = pkt[14..18];
        const tpa = pkt[24..28];

        if (!std.mem.eql(u8, spa, &[4]u8{ 0, 0, 0, 0 })) {
            @memcpy(&self.guest_ip, spa);
        }

        // Do not reply to ARP DAD probes for the guest's own IP address
        if (std.mem.eql(u8, tpa, &self.guest_ip) or std.mem.eql(u8, tpa, &self.defaultGuestIp())) {
            if (!std.mem.eql(u8, tpa, &self.gatewayIp())) return;
        }

        var reply: [42]u8 = @splat(0);
        @memcpy(reply[0..6], sha);
        @memcpy(reply[6..12], &self.gatewayMac());
        std.mem.writeInt(u16, reply[12..14], 0x0806, .big);

        std.mem.writeInt(u16, reply[14..16], 1, .big); // Ethernet
        std.mem.writeInt(u16, reply[16..18], 0x0800, .big); // IPv4
        reply[18] = 6;
        reply[19] = 4;
        std.mem.writeInt(u16, reply[20..22], 2, .big); // ARP Reply
        @memcpy(reply[22..28], &self.gatewayMac());
        @memcpy(reply[28..32], tpa);
        @memcpy(reply[32..38], sha);
        @memcpy(reply[38..42], spa);

        self.enqueueRxFrame(&reply);
    }

    fn handleIpv4(self: *VirtualNetwork, pkt: []const u8) void {
        if (pkt.len < 20) return;
        const version = pkt[0] >> 4;
        const ihl: usize = @as(usize, pkt[0] & 0x0f) * 4;
        if (version != 4 or ihl < 20 or pkt.len < ihl) return;

        // A header whose checksum does not add up is dropped, as any real stack drops it. Taking
        // it anyway is the kinder-than-hardware failure that costs the most later: a guest whose
        // arithmetic is wrong is told nothing here and finds out on the wire, where there is
        // nothing to debug it with. Summing a correct header, the checksum field included, gives
        // zero. Nothing excuses the guest from it -- a chip offloads the protocol checksum above
        // this header, never the header's own.
        if (internetChecksum(pkt[0..ihl]) != 0) return;

        const total_len: usize = std.mem.readInt(u16, pkt[2..4], .big);
        if (total_len < ihl or total_len > pkt.len) return;

        const proto = pkt[9];
        var src_ip: [4]u8 = undefined;
        var dst_ip: [4]u8 = undefined;
        @memcpy(&src_ip, pkt[12..16]);
        @memcpy(&dst_ip, pkt[16..20]);

        if (!std.mem.eql(u8, &src_ip, &[4]u8{ 0, 0, 0, 0 })) {
            self.guest_ip = src_ip;
        }

        const payload = pkt[ihl..total_len];
        switch (proto) {
            1 => self.handleIcmp(src_ip, dst_ip, payload),
            6 => self.handleTcp(src_ip, dst_ip, payload),
            17 => self.handleUdp(src_ip, dst_ip, payload),
            else => {},
        }
    }

    fn handleIcmp(self: *VirtualNetwork, src_ip: [4]u8, dst_ip: [4]u8, payload: []const u8) void {
        if (payload.len < 8 or payload.len > 1480) return;
        const icmp_type = payload[0];
        const icmp_code = payload[1];
        if (icmp_type != 8 or icmp_code != 0) return; // Only Echo Request

        var reply_icmp: [1480]u8 = undefined;
        @memcpy(reply_icmp[0..payload.len], payload);
        reply_icmp[0] = 0; // Echo Reply
        reply_icmp[2] = 0;
        reply_icmp[3] = 0;
        const csum = internetChecksum(reply_icmp[0..payload.len]);
        std.mem.writeInt(u16, reply_icmp[2..4], csum, .big);

        self.sendIpv4Packet(dst_ip, src_ip, 1, reply_icmp[0..payload.len]);
    }

    fn handleUdp(self: *VirtualNetwork, src_ip: [4]u8, dst_ip: [4]u8, payload: []const u8) void {
        if (payload.len < 8) return;
        const src_port = std.mem.readInt(u16, payload[0..2], .big);
        const dst_port = std.mem.readInt(u16, payload[2..4], .big);
        const udp_len: usize = std.mem.readInt(u16, payload[4..6], .big);
        if (udp_len < 8 or udp_len > payload.len) return;
        const data = payload[8..udp_len];

        // DHCP (client port 68 -> server port 67)
        if (src_port == 68 and dst_port == 67) {
            if (self.dhcp_ignore_first > 0) {
                self.dhcp_ignore_first -= 1;
            } else if (self.dhcp_enabled) {
                self.handleDhcp(data);
            }
            return;
        }

        // Built-in SNTP responder on UDP port 123
        if (dst_port == 123 and data.len >= 48) {
            self.handleSntp(src_ip, src_port, dst_ip, data);
            return;
        }

        // General UDP NAT forwarding (including DNS port 53)
        self.forwardUdp(src_ip, src_port, dst_ip, dst_port, data);
    }

    fn handleDhcp(self: *VirtualNetwork, data: []const u8) void {
        if (data.len < 240) return;
        if (data[0] != 1) return; // BOOTREQUEST
        if (!std.mem.eql(u8, data[236..240], &[4]u8{ 99, 130, 83, 99 })) return;

        // Parse DHCP options to find Option 53 (DHCP Message Type)
        var msg_type: u8 = 0;
        var idx: usize = 240;
        while (idx < data.len) {
            const opt = data[idx];
            idx += 1;
            if (opt == 255) break;
            if (opt == 0) continue;
            if (idx >= data.len) break;
            const olen = data[idx];
            idx += 1;
            if (idx + olen > data.len) break;
            if (opt == 53 and olen >= 1) {
                msg_type = data[idx];
            }
            idx += olen;
        }

        const reply_type: u8 = switch (msg_type) {
            1 => 2, // DISCOVER -> OFFER
            3 => 5, // REQUEST -> ACK
            else => return,
        };

        self.guest_ip = self.defaultGuestIp();

        var bootp: [300]u8 = @splat(0);
        bootp[0] = 2; // BOOTREPLY
        bootp[1] = 1; // Ethernet
        bootp[2] = 6; // hlen
        bootp[3] = 0;
        @memcpy(bootp[4..8], data[4..8]); // xid
        @memcpy(bootp[10..12], data[10..12]); // flags
        @memcpy(bootp[16..20], &self.defaultGuestIp()); // yiaddr
        @memcpy(bootp[20..24], &self.gatewayIp()); // siaddr
        @memcpy(bootp[28..44], data[28..44]); // chaddr
        @memcpy(bootp[236..240], &[4]u8{ 99, 130, 83, 99 }); // magic cookie

        var o: usize = 240;
        // Option 53: DHCP Message Type
        bootp[o + 0] = 53;
        bootp[o + 1] = 1;
        bootp[o + 2] = reply_type;
        o += 3;

        // Option 54: Server Identifier (10.0.2.2)
        bootp[o + 0] = 54;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &self.gatewayIp());
        o += 6;

        // Option 51: IP Address Lease Time (86400s)
        bootp[o + 0] = 51;
        bootp[o + 1] = 4;
        std.mem.writeInt(u32, bootp[o + 2 .. o + 6][0..4], 86400, .big);
        o += 6;

        // Option 1: Subnet Mask (255.255.255.0)
        bootp[o + 0] = 1;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &NETMASK);
        o += 6;

        // Option 28: Broadcast Address (10.0.2.255)
        bootp[o + 0] = 28;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &self.broadcastIp());
        o += 6;

        // Option 3: Router (10.0.2.2)
        bootp[o + 0] = 3;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &self.gatewayIp());
        o += 6;

        // Option 6: DNS Server (10.0.2.2)
        bootp[o + 0] = 6;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &self.gatewayIp());
        o += 6;

        // Option 42: NTP Server (10.0.2.2)
        bootp[o + 0] = 42;
        bootp[o + 1] = 4;
        @memcpy(bootp[o + 2 .. o + 6], &self.gatewayIp());
        o += 6;

        // Option 255: End
        bootp[o] = 255;
        o += 1;

        const dst_ip = if ((data[10] & 0x80) != 0) [4]u8{ 255, 255, 255, 255 } else self.defaultGuestIp();
        self.sendUdpPacket(self.gatewayIp(), 67, dst_ip, 68, bootp[0..o]);
    }

    fn handleSntp(self: *VirtualNetwork, src_ip: [4]u8, src_port: u16, dst_ip: [4]u8, req: []const u8) void {
        var rep: [48]u8 = @splat(0);
        const vn = (req[0] >> 3) & 0x7;
        rep[0] = ((if (vn == 0) @as(u8, 4) else vn) << 3) | 4; // LI=0, VN, Mode=4 (Server)
        rep[1] = 2; // Stratum 2
        rep[2] = 6; // Poll interval
        rep[3] = 0xec; // Precision (-20)
        @memcpy(rep[12..16], "LOCL");

        const io = self.io orelse return;
        const now_ns: u96 = @intCast(@max(0, Io.Clock.real.now(io).nanoseconds));
        const sec: u64 = @intCast(now_ns / std.time.ns_per_s);
        const nsec: u64 = @intCast(now_ns % std.time.ns_per_s);
        const ntp_sec: u32 = @truncate(sec + 2_208_988_800);
        const ntp_frac: u32 = @truncate((nsec << 32) / 1_000_000_000);

        // Reference Timestamp (16..24)
        std.mem.writeInt(u32, rep[16..20], ntp_sec, .big);
        std.mem.writeInt(u32, rep[20..24], ntp_frac, .big);
        // Originate Timestamp (24..32) = Client Transmit Timestamp (40..48)
        @memcpy(rep[24..32], req[40..48]);
        // Receive Timestamp (32..40)
        std.mem.writeInt(u32, rep[32..36], ntp_sec, .big);
        std.mem.writeInt(u32, rep[36..40], ntp_frac, .big);
        // Transmit Timestamp (40..48)
        std.mem.writeInt(u32, rep[40..44], ntp_sec, .big);
        std.mem.writeInt(u32, rep[44..48], ntp_frac, .big);

        const reply_src = if (std.mem.eql(u8, &dst_ip, &[4]u8{ 255, 255, 255, 255 })) self.gatewayIp() else dst_ip;
        self.sendUdpPacket(reply_src, 123, src_ip, src_port, &rep);
    }

    fn resolveHostDns(self: *VirtualNetwork) [4]u8 {
        if (self.dns_resolved) return self.host_dns_ip;
        self.dns_resolved = true;

        var buf: [4096]u8 = undefined;
        const conf = Io.Dir.cwd().readFile(self.io.?, "/etc/resolv.conf", &buf) catch return self.host_dns_ip;

        var lines = std.mem.splitScalar(u8, conf, '\n');
        while (lines.next()) |line| {
            const trimmed = std.mem.trim(u8, line, " \t\r");
            if (std.mem.startsWith(u8, trimmed, "nameserver")) {
                const rest = std.mem.trim(u8, trimmed["nameserver".len..], " \t");
                if (parseIpv4(rest)) |ip| {
                    self.host_dns_ip = ip;
                    return ip;
                }
            }
        }
        return self.host_dns_ip;
    }

    fn mapTargetIp(self: *VirtualNetwork, dst_ip: [4]u8, dst_port: u16) [4]u8 {
        if (std.mem.eql(u8, &dst_ip, &self.gatewayIp())) {
            if (dst_port == 53) {
                return self.resolveHostDns();
            }
            return .{ 127, 0, 0, 1 };
        }
        return dst_ip;
    }

    fn forwardUdp(self: *VirtualNetwork, src_ip: [4]u8, src_port: u16, dst_ip: [4]u8, dst_port: u16, data: []const u8) void {
        const io = self.io orelse return;
        var session_idx: ?usize = null;
        var oldest_idx: usize = 0;
        var oldest_tick: u64 = std.math.maxInt(u64);

        for (&self.udp_sessions, 0..) |*s, i| {
            if (s.active and s.guest_port == src_port and std.mem.eql(u8, &s.dst_ip, &dst_ip) and s.dst_port == dst_port) {
                session_idx = i;
                break;
            }
            if (!s.active) {
                if (oldest_tick != 0) {
                    oldest_idx = i;
                    oldest_tick = 0;
                }
            } else if (s.last_tick < oldest_tick) {
                oldest_idx = i;
                oldest_tick = s.last_tick;
            }
        }

        if (session_idx == null) {
            self.closeUdpSession(oldest_idx);
            const any: host_net.IpAddress = .{ .ip4 = .unspecified(0) };
            const socket = any.bind(io, .{ .mode = .dgram }) catch return;
            self.udp_sessions[oldest_idx] = .{
                .active = true,
                .socket = socket,
                .guest_mac = self.guest_mac,
                .guest_ip = src_ip,
                .guest_port = src_port,
                .dst_ip = dst_ip,
                .dst_port = dst_port,
                .last_tick = self.tick_count,
            };
            session_idx = oldest_idx;
        }

        const s = &self.udp_sessions[session_idx.?];
        s.last_tick = self.tick_count;
        s.guest_ip = src_ip;
        s.guest_mac = self.guest_mac;

        const dest: host_net.IpAddress = .{ .ip4 = .{ .bytes = self.mapTargetIp(dst_ip, dst_port), .port = dst_port } };
        var message: host_net.OutgoingMessage = .{ .address = &dest, .data_ptr = data.ptr, .data_len = data.len };
        // A datagram that can't be sent now is dropped, as a busy link would
        _ = io.operateTimeout(.{ .net_send = .{
            .socket_handle = s.socket.?.handle,
            .messages = (&message)[0..1],
            .flags = .{},
        } }, no_wait) catch {};
    }

    fn handleTcp(self: *VirtualNetwork, src_ip: [4]u8, dst_ip: [4]u8, payload: []const u8) void {
        if (payload.len < 20) return;
        const src_port = std.mem.readInt(u16, payload[0..2], .big);
        const dst_port = std.mem.readInt(u16, payload[2..4], .big);
        const seq = std.mem.readInt(u32, payload[4..8], .big);
        const data_off: usize = @as(usize, payload[12] >> 4) * 4;
        const flags = payload[13];
        if (data_off < 20 or data_off > payload.len) return;
        const tcp_data = payload[data_off..];

        const flag_fin = (flags & 0x01) != 0;
        const flag_syn = (flags & 0x02) != 0;
        const flag_rst = (flags & 0x04) != 0;

        // Look up existing connection
        var conn_idx: ?usize = null;
        for (&self.tcp_conns, 0..) |*c, i| {
            if (c.state != .unused and c.guest_port == src_port and c.dst_port == dst_port and std.mem.eql(u8, &c.dst_ip, &dst_ip)) {
                conn_idx = i;
                break;
            }
        }

        if (flag_rst) {
            if (conn_idx) |idx| {
                self.closeTcpConn(idx);
            }
            return;
        }

        if (flag_syn and !((flags & 0x10) != 0)) {
            // The guest sending its SYN again while the host connect is still being made
            if (conn_idx) |idx| {
                const c = &self.tcp_conns[idx];
                if (c.state == .connecting and c.guest_seq == seq +% 1) return;
            }
            const idx = conn_idx orelse self.allocTcpConn();
            self.closeTcpConn(idx);

            // The host connect is made concurrently, and the guest's SYN answered once it is
            // made (SYN|ACK) or has failed (RST|ACK), as the host's peer answered
            const generation = self.tcp_conns[idx].generation;
            const address: host_net.IpAddress = .{ .ip4 = .{ .bytes = self.mapTargetIp(dst_ip, dst_port), .port = dst_port } };
            if (!self.startConnect(address, idx, generation)) {
                self.sendTcpSegment(dst_ip, dst_port, src_ip, src_port, 0, seq +% 1, 0x14, &.{}); // RST|ACK
                return;
            }

            const init_seq: u32 = 0x1000_0000 +% (@as(u32, @truncate(self.tick_count)) *% 65537);
            self.tcp_conns[idx] = .{
                .state = .connecting,
                .generation = generation,
                .guest_mac = self.guest_mac,
                .guest_ip = src_ip,
                .guest_port = src_port,
                .dst_ip = dst_ip,
                .dst_port = dst_port,
                .snd_una = init_seq +% 1,
                .snd_nxt = init_seq +% 1,
                .guest_seq = seq +% 1,
                .guest_window = std.mem.readInt(u16, payload[14..16], .big),
                .tx_len = 0,
                .last_tick = self.tick_count,
            };
            return;
        }

        const idx = conn_idx orelse {
            self.sendTcpSegment(dst_ip, dst_port, src_ip, src_port, 0, seq +% @as(u32, @intCast(@max(tcp_data.len, 1))), 0x14, &.{});
            return;
        };
        const c = &self.tcp_conns[idx];
        c.last_tick = self.tick_count;

        if ((flags & 0x10) != 0 and c.state != .connecting) {
            const ack = std.mem.readInt(u32, payload[8..12], .big);
            const window = std.mem.readInt(u16, payload[14..16], .big);
            if (self.handleTcpAck(idx, ack, window, tcp_data.len == 0 and !flag_fin)) return;
        }

        if (tcp_data.len > 0) {
            if (seq == c.guest_seq) {
                const space = c.tx_buf.len - c.tx_len;
                const copy_n = @min(space, tcp_data.len);
                if (copy_n > 0) {
                    @memcpy(c.tx_buf[c.tx_len .. c.tx_len + copy_n], tcp_data[0..copy_n]);
                    c.tx_len += copy_n;
                    c.guest_seq +%= @intCast(copy_n);
                }
                self.flushTcpTx(idx);
            }
            // Acknowledge current expected guest_seq
            self.sendTcpSegment(dst_ip, dst_port, src_ip, src_port, c.snd_nxt, c.guest_seq, 0x10, &.{});
        }

        if (flag_fin) {
            if (seq +% @as(u32, @intCast(tcp_data.len)) == c.guest_seq) {
                c.guest_seq +%= 1;
            }
            c.guest_fin = true;
            self.flushTcpTx(idx);
            self.sendTcpSegment(dst_ip, dst_port, src_ip, src_port, c.snd_nxt, c.guest_seq, 0x10, &.{});
        }
    }

    fn allocTcpConn(self: *VirtualNetwork) usize {
        var oldest_idx: usize = 0;
        var oldest_tick: u64 = std.math.maxInt(u64);
        for (&self.tcp_conns, 0..) |*c, i| {
            if (c.state == .unused) return i;
            if (c.last_tick < oldest_tick) {
                oldest_tick = c.last_tick;
                oldest_idx = i;
            }
        }
        return oldest_idx;
    }

    /// Starts connecting to `address` on the host for connection `idx`
    fn startConnect(self: *VirtualNetwork, address: host_net.IpAddress, idx: usize, generation: u32) bool {
        const io = self.io orelse return false;
        // Every connect must have room in `connects_buf` to finish, or canceling them would wait forever
        if (self.connects_pending == self.connects_buf.len) return false;
        if (self.connects == null) self.connects = .init(io, &self.connects_buf);
        self.connects.?.concurrent(.done, connectHost, .{ io, address, @as(u8, @intCast(idx)), generation }) catch return false;
        self.connects_pending += 1;
        return true;
    }

    fn closeTcpConn(self: *VirtualNetwork, idx: usize) void {
        const c = &self.tcp_conns[idx];
        if (c.stream) |*stream| stream.close(self.io.?);
        // A connect still being made for it is closed when it finishes
        c.* = .{ .generation = c.generation +% 1 };
    }

    /// Writes what the guest sent that the host connection will take now, and once all of
    /// it is written after the guest finished, shuts the host connection for sending
    fn flushTcpTx(self: *VirtualNetwork, idx: usize) void {
        const c = &self.tcp_conns[idx];
        const stream = c.stream orelse return;
        const io = self.io.?;
        if (c.tx_len > 0) {
            const data = [_][]const u8{c.tx_buf[0..c.tx_len]};
            const result = io.operateTimeout(.{ .net_write = .{
                .socket_handle = stream.socket.handle,
                .data = &data,
            } }, no_wait) catch return;
            const sent = result.net_write catch return;
            if (sent < c.tx_len) {
                std.mem.copyForwards(u8, &c.tx_buf, c.tx_buf[sent..c.tx_len]);
            }
            c.tx_len -= sent;
        }
        if (c.tx_len == 0 and c.guest_fin) {
            stream.shutdown(io, .send) catch {};
            c.guest_fin = false;
        }
    }

    /// The host sockets to wait on for the guest (connects being made have none: see `isConnecting`)
    pub fn fillPollFds(self: *const VirtualNetwork, out: []host_posix.pollfd) usize {
        var n: usize = 0;
        for (&self.udp_sessions) |*s| {
            const socket = s.socket orelse continue;
            if (n == out.len) break;
            out[n] = .{ .fd = socket.handle, .events = host_posix.POLL.IN, .revents = 0 };
            n += 1;
        }
        for (&self.tcp_conns) |*c| {
            const stream = c.stream orelse continue;
            if (n == out.len) break;
            const want_in = !c.host_eof and c.rx_len < c.rx_buf.len;
            const ev: i16 = (if (want_in) host_posix.POLL.IN else 0) | (if (c.tx_len > 0) host_posix.POLL.OUT else 0);
            out[n] = .{ .fd = stream.socket.handle, .events = ev, .revents = 0 };
            n += 1;
        }
        return n;
    }

    /// Takes the host connects that have finished
    fn takeConnects(self: *VirtualNetwork) void {
        if (self.connects_pending == 0) return;
        const io = self.io.?;
        var done: [MAX_TCP_CONNS]ConnectDone = undefined;
        const n = self.connects.?.awaitMany(&done, 0) catch return;
        self.connects_pending -= n;
        for (done[0..n]) |d| {
            const r = d.done;
            const c = &self.tcp_conns[r.conn];
            const stream = r.result catch {
                // Refused or unreachable: refuse the guest's connection, if it still has it
                if (c.state != .unused and c.generation == r.generation) {
                    self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, 0, c.guest_seq, 0x14, &.{}); // RST|ACK
                    self.closeTcpConn(r.conn);
                }
                continue;
            };
            if (c.state == .unused or c.generation != r.generation) {
                stream.close(io);
                continue;
            }
            c.stream = stream;
            c.state = .established;
            self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, c.snd_una -% 1, c.guest_seq, 0x12, &.{}); // SYN|ACK
        }
    }

    /// Takes what the host sockets have for the guest, without waiting, and enqueues it as
    /// Ethernet frames
    pub fn poll(self: *VirtualNetwork) void {
        self.tick_count +%= 1;
        const io = self.io orelse return;
        self.takeConnects();

        // UDP NAT sockets
        for (&self.udp_sessions) |*s| {
            const socket = s.socket orelse continue;
            if (self.rx_count >= RX_QUEUE_CAP - 2) break;

            var buf: [1472]u8 = undefined;
            const message = socket.receiveTimeout(io, &buf, no_wait) catch continue;
            s.last_tick = self.tick_count;
            self.sendUdpPacket(s.dst_ip, s.dst_port, s.guest_ip, s.guest_port, message.data);
        }

        // TCP NAT connections
        const now = self.nowNs();
        for (0..MAX_TCP_CONNS) |idx| {
            const c = &self.tcp_conns[idx];
            const stream = c.stream orelse continue;
            if (self.rx_count >= RX_QUEUE_CAP - 2) break;

            if (c.tx_len > 0 or c.guest_fin) {
                self.flushTcpTx(idx);
            }

            // Not acknowledged in time: lost, so sent again from the first of it
            if (c.hasUnacked() and now >= c.rto_deadline_ns) {
                if (c.retries == TCP_MAX_RETRIES) {
                    self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, c.snd_nxt, c.guest_seq, 0x14, &.{}); // RST|ACK
                    self.closeTcpConn(idx);
                    continue;
                }
                c.retries += 1;
                c.snd_nxt = c.snd_una;
                c.fin_out = false;
                c.dup_acks = 0;
                c.rto_ns = @min(c.rto_ns * 2, TCP_RTO_MAX_NS);
            }

            // Only as much from the host as can be kept until the guest has it
            if (!c.host_eof and c.rx_len < c.rx_buf.len) {
                var data = [_][]u8{c.rx_buf[c.rx_len..]};
                const result = io.operateTimeout(.{ .net_read = .{
                    .socket_handle = stream.socket.handle,
                    .data = &data,
                } }, no_wait);
                if (result) |r| {
                    if (r.net_read) |read| {
                        c.last_tick = self.tick_count;
                        if (read.data_len > 0) c.rx_len += read.data_len else c.host_eof = true;
                    } else |_| {
                        // Reset by the host
                        self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, c.snd_nxt, c.guest_seq, 0x14, &.{}); // RST|ACK
                        self.closeTcpConn(idx);
                        continue;
                    }
                } else |_| {}
            }

            self.sendTcpData(idx, now);
        }
    }

    /// Takes the guest's acknowledgement `ack` and `window` on connection `idx`, sending
    /// what that lets be sent; true if the connection is finished and closed. `pure` is
    /// for a segment with nothing else in it, which may be a duplicate acknowledgement.
    fn handleTcpAck(self: *VirtualNetwork, idx: usize, ack: u32, window: u16, pure: bool) bool {
        const c = &self.tcp_conns[idx];
        const fin_seq = c.dataEnd();
        const sent_end = if (c.fin_out) fin_seq +% 1 else c.snd_nxt;
        // Something not sent yet (or from an earlier connection): ignored
        if (seqBefore(sent_end, ack) or seqBefore(ack, c.snd_una)) return false;
        const now = self.nowNs();
        if (c.fin_out and ack == fin_seq +% 1) {
            // The guest has everything, the FIN too
            c.rx_len = 0;
            c.snd_una = fin_seq;
            c.snd_nxt = fin_seq;
            c.fin_out = false;
            self.closeTcpConn(idx);
            return true;
        }
        const acked: usize = ack -% c.snd_una;
        if (acked > 0) {
            std.mem.copyForwards(u8, c.rx_buf[0 .. c.rx_len - acked], c.rx_buf[acked..c.rx_len]);
            c.rx_len -= acked;
            c.snd_una = ack;
            if (seqBefore(c.snd_nxt, ack)) c.snd_nxt = ack;
            c.dup_acks = 0;
            c.retries = 0;
            c.rto_ns = TCP_RTO_MIN_NS;
            c.rto_deadline_ns = now + c.rto_ns;
        } else if (pure and c.hasUnacked() and window == c.guest_window) {
            // The same acknowledgement three more times: what follows it was lost
            c.dup_acks +|= 1;
            if (c.dup_acks == 3) {
                c.snd_nxt = c.snd_una;
                c.fin_out = false;
            }
        }
        c.guest_window = window;
        self.sendTcpData(idx, now);
        return false;
    }

    /// Sends the guest what it has room for of what the host sent, then the FIN once the
    /// host has finished and all of it is sent
    fn sendTcpData(self: *VirtualNetwork, idx: usize, now: i96) void {
        const c = &self.tcp_conns[idx];
        if (c.state != .established) return;
        const end = c.dataEnd();
        const window_end = c.snd_una +% c.guest_window;
        while (self.rx_count < RX_QUEUE_CAP - 2) {
            const in_flight: u32 = c.snd_nxt -% c.snd_una;
            const unsent: u32 = end -% c.snd_nxt;
            if (unsent > 0) {
                const room: u32 = if (seqBefore(c.snd_nxt, window_end)) window_end -% c.snd_nxt else 0;
                const n: u32 = @min(unsent, room, TCP_MSS);
                if (n == 0) break;
                if (!c.hasUnacked()) c.rto_deadline_ns = now + c.rto_ns;
                const off: usize = in_flight;
                self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, c.snd_nxt, c.guest_seq, 0x18, c.rx_buf[off .. off + n]); // PSH|ACK
                c.snd_nxt +%= n;
            } else if (c.host_eof and !c.fin_out) {
                if (!c.hasUnacked()) c.rto_deadline_ns = now + c.rto_ns;
                self.sendTcpSegment(c.dst_ip, c.dst_port, c.guest_ip, c.guest_port, c.snd_nxt, c.guest_seq, 0x11, &.{}); // FIN|ACK
                c.fin_out = true;
                break;
            } else break;
        }
    }

    fn nowNs(self: *const VirtualNetwork) i96 {
        const io = self.io orelse return 0;
        return Io.Clock.awake.now(io).nanoseconds;
    }

    pub fn sendUdpPacket(self: *VirtualNetwork, src_ip: [4]u8, src_port: u16, dst_ip: [4]u8, dst_port: u16, data: []const u8) void {
        if (8 + data.len > 1480) return;
        var udp: [1480]u8 = undefined;
        const udp_len: u16 = @intCast(8 + data.len);
        std.mem.writeInt(u16, udp[0..2], src_port, .big);
        std.mem.writeInt(u16, udp[2..4], dst_port, .big);
        std.mem.writeInt(u16, udp[4..6], udp_len, .big);
        std.mem.writeInt(u16, udp[6..8], 0, .big);
        @memcpy(udp[8 .. 8 + data.len], data);

        const csum = tcpUdpChecksum(src_ip, dst_ip, 17, udp[0..udp_len]);
        std.mem.writeInt(u16, udp[6..8], if (csum == 0) 0xffff else csum, .big);

        self.sendIpv4Packet(src_ip, dst_ip, 17, udp[0..udp_len]);
    }

    pub fn sendTcpSegment(
        self: *VirtualNetwork,
        src_ip: [4]u8,
        src_port: u16,
        dst_ip: [4]u8,
        dst_port: u16,
        seq: u32,
        ack: u32,
        flags: u8,
        data: []const u8,
    ) void {
        if (20 + data.len > 1480) return;
        var tcp: [1480]u8 = @splat(0);
        const tcp_len: usize = 20 + data.len;
        std.mem.writeInt(u16, tcp[0..2], src_port, .big);
        std.mem.writeInt(u16, tcp[2..4], dst_port, .big);
        std.mem.writeInt(u32, tcp[4..8], seq, .big);
        std.mem.writeInt(u32, tcp[8..12], ack, .big);
        tcp[12] = 5 << 4; // 20-byte header
        tcp[13] = flags;
        std.mem.writeInt(u16, tcp[14..16], 32768, .big); // Window size
        std.mem.writeInt(u16, tcp[16..18], 0, .big); // Checksum
        std.mem.writeInt(u16, tcp[18..20], 0, .big); // Urgent pointer
        if (data.len > 0) {
            @memcpy(tcp[20..tcp_len], data);
        }

        const csum = tcpUdpChecksum(src_ip, dst_ip, 6, tcp[0..tcp_len]);
        std.mem.writeInt(u16, tcp[16..18], csum, .big);

        self.sendIpv4Packet(src_ip, dst_ip, 6, tcp[0..tcp_len]);
    }

    pub fn sendIpv4Packet(self: *VirtualNetwork, src_ip: [4]u8, dst_ip: [4]u8, proto: u8, payload: []const u8) void {
        if (14 + 20 + payload.len > MAX_FRAME_LEN) return;
        var frame: [MAX_FRAME_LEN]u8 = undefined;

        const is_bcast = std.mem.eql(u8, &dst_ip, &[4]u8{ 255, 255, 255, 255 });
        const dst_mac = if (is_bcast) [6]u8{ 0xff, 0xff, 0xff, 0xff, 0xff, 0xff } else self.guest_mac;

        @memcpy(frame[0..6], &dst_mac);
        @memcpy(frame[6..12], &self.gatewayMac());
        std.mem.writeInt(u16, frame[12..14], 0x0800, .big);

        const ip = frame[14..34];
        @memset(ip, 0);
        ip[0] = 0x45;
        const total_len: u16 = @intCast(20 + payload.len);
        std.mem.writeInt(u16, ip[2..4], total_len, .big);
        std.mem.writeInt(u16, ip[4..6], self.ip_id, .big);
        self.ip_id +%= 1;
        std.mem.writeInt(u16, ip[6..8], 0x4000, .big); // Don't Fragment
        ip[8] = 64; // TTL
        ip[9] = proto;
        @memcpy(ip[12..16], &src_ip);
        @memcpy(ip[16..20], &dst_ip);
        const ip_csum = internetChecksum(ip);
        std.mem.writeInt(u16, ip[10..12], ip_csum, .big);

        @memcpy(frame[34 .. 34 + payload.len], payload);
        const raw_len = 34 + payload.len;
        const wire_len = @max(raw_len, 60);
        if (wire_len > raw_len) {
            @memset(frame[raw_len..wire_len], 0);
        }
        self.enqueueRxFrame(frame[0..wire_len]);
    }

    /// Whether sequence number `a` comes before `b` (with them wrapping around)
    fn seqBefore(a: u32, b: u32) bool {
        return @as(i32, @bitCast(a -% b)) < 0;
    }

    pub fn parseIpv4(s: []const u8) ?[4]u8 {
        var out: [4]u8 = undefined;
        var it = std.mem.splitScalar(u8, s, '.');
        for (0..4) |i| {
            const part = it.next() orelse return null;
            out[i] = std.fmt.parseInt(u8, part, 10) catch return null;
        }
        if (it.next() != null) return null;
        return out;
    }

    pub fn internetChecksum(data: []const u8) u16 {
        var sum: u32 = 0;
        var i: usize = 0;
        while (i + 1 < data.len) : (i += 2) {
            sum += std.mem.readInt(u16, data[i..][0..2], .big);
        }
        if (i < data.len) {
            sum += @as(u32, data[i]) << 8;
        }
        while ((sum >> 16) != 0) {
            sum = (sum & 0xffff) + (sum >> 16);
        }
        return ~@as(u16, @truncate(sum));
    }

    pub fn tcpUdpChecksum(src_ip: [4]u8, dst_ip: [4]u8, proto: u8, segment: []const u8) u16 {
        var sum: u32 = 0;
        sum += std.mem.readInt(u16, src_ip[0..2], .big);
        sum += std.mem.readInt(u16, src_ip[2..4], .big);
        sum += std.mem.readInt(u16, dst_ip[0..2], .big);
        sum += std.mem.readInt(u16, dst_ip[2..4], .big);
        sum += proto;
        sum += @as(u32, @intCast(segment.len));

        var i: usize = 0;
        while (i + 1 < segment.len) : (i += 2) {
            sum += std.mem.readInt(u16, segment[i..][0..2], .big);
        }
        if (i < segment.len) {
            sum += @as(u32, segment[i]) << 8;
        }
        while ((sum >> 16) != 0) {
            sum = (sum & 0xffff) + (sum >> 16);
        }
        return ~@as(u16, @truncate(sum));
    }
};

test "VirtualNetwork ARP, DHCP, ICMP Echo, and SNTP" {
    var net = VirtualNetwork{ .io = std.testing.io };
    defer net.deinit();

    // 1. Test ARP request for 10.0.2.2
    var arp_req: [42]u8 = @splat(0);
    @memset(arp_req[0..6], 0xff);
    @memcpy(arp_req[6..12], &VirtualNetwork.DEFAULT_GUEST_MAC);
    std.mem.writeInt(u16, arp_req[12..14], 0x0806, .big);
    std.mem.writeInt(u16, arp_req[14..16], 1, .big);
    std.mem.writeInt(u16, arp_req[16..18], 0x0800, .big);
    arp_req[18] = 6;
    arp_req[19] = 4;
    std.mem.writeInt(u16, arp_req[20..22], 1, .big); // Request
    @memcpy(arp_req[22..28], &VirtualNetwork.DEFAULT_GUEST_MAC);
    @memcpy(arp_req[28..32], &VirtualNetwork.DEFAULT_GUEST_IP);
    @memcpy(arp_req[38..42], &VirtualNetwork.GATEWAY_IP);

    net.handleTxFrame(&arp_req);
    try std.testing.expect(net.hasRxFrame());

    var rx_buf: [1536]u8 = undefined;
    const arp_len = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(@as(usize, 42), arp_len);
    try std.testing.expectEqual(@as(u16, 2), std.mem.readInt(u16, rx_buf[20..22], .big));
    try std.testing.expectEqualSlices(u8, &VirtualNetwork.GATEWAY_MAC, rx_buf[22..28]);

    // 2. Test DHCP DISCOVER -> OFFER
    var dhcp_disc: [34 + 8 + 244]u8 = @splat(0);
    @memset(dhcp_disc[0..6], 0xff);
    @memcpy(dhcp_disc[6..12], &VirtualNetwork.DEFAULT_GUEST_MAC);
    std.mem.writeInt(u16, dhcp_disc[12..14], 0x0800, .big);
    dhcp_disc[14] = 0x45;
    std.mem.writeInt(u16, dhcp_disc[16..18], 20 + 8 + 244, .big);
    dhcp_disc[23] = 17; // UDP
    std.mem.writeInt(u16, dhcp_disc[34..36], 68, .big);
    std.mem.writeInt(u16, dhcp_disc[36..38], 67, .big);
    std.mem.writeInt(u16, dhcp_disc[38..40], 8 + 244, .big);
    const bootp = dhcp_disc[42..];
    bootp[0] = 1; // BOOTREQUEST
    bootp[1] = 1;
    bootp[2] = 6;
    std.mem.writeInt(u32, bootp[4..8], 0x12345678, .big);
    @memcpy(bootp[28..34], &VirtualNetwork.DEFAULT_GUEST_MAC);
    @memcpy(bootp[236..240], &[4]u8{ 99, 130, 83, 99 });
    bootp[240] = 53;
    bootp[241] = 1;
    bootp[242] = 1; // DHCPDISCOVER
    bootp[243] = 255;

    testIpv4Checksum(&dhcp_disc);
    net.handleTxFrame(&dhcp_disc);
    const offer_len = net.popRxFrame(&rx_buf).?;
    try std.testing.expect(offer_len > 280);
    // yiaddr at offset 42 + 16 = 58
    try std.testing.expectEqualSlices(u8, &VirtualNetwork.DEFAULT_GUEST_IP, rx_buf[58..62]);

    // 3. Test SNTP request on UDP port 123
    var sntp_pkt: [34 + 8 + 48]u8 = @splat(0);
    @memcpy(sntp_pkt[0..6], &VirtualNetwork.GATEWAY_MAC);
    @memcpy(sntp_pkt[6..12], &VirtualNetwork.DEFAULT_GUEST_MAC);
    std.mem.writeInt(u16, sntp_pkt[12..14], 0x0800, .big);
    sntp_pkt[14] = 0x45;
    std.mem.writeInt(u16, sntp_pkt[16..18], 20 + 8 + 48, .big);
    sntp_pkt[23] = 17;
    @memcpy(sntp_pkt[26..30], &VirtualNetwork.DEFAULT_GUEST_IP);
    @memcpy(sntp_pkt[30..34], &VirtualNetwork.GATEWAY_IP);
    std.mem.writeInt(u16, sntp_pkt[34..36], 40000, .big);
    std.mem.writeInt(u16, sntp_pkt[36..38], 123, .big);
    std.mem.writeInt(u16, sntp_pkt[38..40], 8 + 48, .big);
    sntp_pkt[42] = 0x23; // VN=4, Mode=3 (Client)

    testIpv4Checksum(&sntp_pkt);
    net.handleTxFrame(&sntp_pkt);
    const sntp_len = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(@as(usize, 34 + 8 + 48), sntp_len);
    try std.testing.expectEqual(@as(u8, 0x24), rx_buf[42]); // VN=4, Mode=4 (Server)
}

/// Fills `frame` as an IPv4 packet from the guest to the gateway, of `proto` with `l4_len`
/// bytes after the IP header
/// Fills in an IPv4 header's checksum, over a frame that already holds the rest of the header.
/// A guest computes this one itself -- a chip offloads the protocol checksum above the header,
/// never the header's own -- so a fixture that leaves it out is not sending what a guest sends.
fn testIpv4Checksum(frame: []u8) void {
    std.mem.writeInt(u16, frame[24..26][0..2], 0, .big);
    std.mem.writeInt(u16, frame[24..26][0..2], VirtualNetwork.internetChecksum(frame[14..34]), .big);
}

fn testGuestIpv4(frame: []u8, proto: u8, l4_len: usize) void {
    @memcpy(frame[0..6], &VirtualNetwork.GATEWAY_MAC);
    @memcpy(frame[6..12], &VirtualNetwork.DEFAULT_GUEST_MAC);
    std.mem.writeInt(u16, frame[12..14], 0x0800, .big);
    frame[14] = 0x45;
    std.mem.writeInt(u16, frame[16..18], @intCast(20 + l4_len), .big);
    frame[22] = 64;
    frame[23] = proto;
    @memcpy(frame[26..30], &VirtualNetwork.DEFAULT_GUEST_IP);
    @memcpy(frame[30..34], &VirtualNetwork.GATEWAY_IP);
    testIpv4Checksum(frame);
}

/// Polls `net` until it has a frame for the guest, for up to two seconds
fn testPollForRx(net: *VirtualNetwork) !void {
    for (0..400) |_| {
        net.poll();
        if (net.hasRxFrame()) return;
        try std.testing.io.sleep(.fromMilliseconds(5), .awake);
    }
    return error.Timeout;
}

test "VirtualNetwork forwards UDP and TCP through host sockets" {
    const io = std.testing.io;
    var net = VirtualNetwork{ .io = io };
    defer net.deinit();
    var rx_buf: [VirtualNetwork.MAX_FRAME_LEN]u8 = undefined;
    const loopback: host_net.IpAddress = .{ .ip4 = .loopback(0) };

    // UDP to the gateway reaches the host's loopback, and the reply comes back from it
    const server = try loopback.bind(io, .{ .mode = .dgram });
    defer server.close(io);
    const udp_port = server.address.getPort();
    var udp: [34 + 8 + 4]u8 = @splat(0);
    testGuestIpv4(&udp, 17, 8 + 4);
    std.mem.writeInt(u16, udp[34..36], 40000, .big);
    std.mem.writeInt(u16, udp[36..38], udp_port, .big);
    std.mem.writeInt(u16, udp[38..40], 8 + 4, .big);
    @memcpy(udp[42..46], "ping");
    net.handleTxFrame(&udp);

    var buf: [16]u8 = undefined;
    const got = try server.receiveTimeout(io, &buf, .{ .duration = .{ .raw = .fromSeconds(2), .clock = .awake } });
    try std.testing.expectEqualStrings("ping", got.data);
    try server.send(io, &got.from, "pong");
    try testPollForRx(&net);
    _ = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(udp_port, std.mem.readInt(u16, rx_buf[34..36], .big));
    try std.testing.expectEqualStrings("pong", rx_buf[42..46]);

    // A guest SYN is answered once the host connect is made
    var listener = try loopback.listen(io, .{});
    defer listener.deinit(io);
    const tcp_port = listener.socket.address.getPort();
    var syn: [34 + 20]u8 = @splat(0);
    testGuestIpv4(&syn, 6, 20);
    std.mem.writeInt(u16, syn[34..36], 40001, .big);
    std.mem.writeInt(u16, syn[36..38], tcp_port, .big);
    std.mem.writeInt(u32, syn[38..42], 1000, .big);
    syn[46] = 5 << 4;
    syn[47] = 0x02; // SYN
    std.mem.writeInt(u16, syn[48..50], 65535, .big); // Window
    net.handleTxFrame(&syn);
    try std.testing.expect(!net.hasRxFrame());
    try testPollForRx(&net);
    _ = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(@as(u8, 0x12), rx_buf[47]); // SYN|ACK
    try std.testing.expectEqual(@as(u32, 1001), std.mem.readInt(u32, rx_buf[42..46], .big));

    // What the host sends once connected reaches the guest
    const accepted = try listener.accept(io);
    defer accepted.close(io);
    var write_buf: [16]u8 = undefined;
    var writer = accepted.writer(io, &write_buf);
    try writer.interface.writeAll("hello");
    try writer.interface.flush();
    try testPollForRx(&net);
    _ = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(@as(u8, 0x18), rx_buf[47]); // PSH|ACK
    try std.testing.expectEqualStrings("hello", rx_buf[54..59]);
}

test "VirtualNetwork refuses a guest connection the host refuses" {
    const io = std.testing.io;
    var net = VirtualNetwork{ .io = io };
    defer net.deinit();
    var rx_buf: [VirtualNetwork.MAX_FRAME_LEN]u8 = undefined;

    // A port that was listened on and closed again, so nothing is
    const loopback: host_net.IpAddress = .{ .ip4 = .loopback(0) };
    var listener = try loopback.listen(io, .{});
    const port = listener.socket.address.getPort();
    listener.deinit(io);

    var syn: [34 + 20]u8 = @splat(0);
    testGuestIpv4(&syn, 6, 20);
    std.mem.writeInt(u16, syn[34..36], 40002, .big);
    std.mem.writeInt(u16, syn[36..38], port, .big);
    std.mem.writeInt(u32, syn[38..42], 1000, .big);
    syn[46] = 5 << 4;
    syn[47] = 0x02; // SYN
    net.handleTxFrame(&syn);
    try testPollForRx(&net);
    _ = net.popRxFrame(&rx_buf).?;
    try std.testing.expectEqual(@as(u8, 0x14), rx_buf[47]); // RST|ACK
    try std.testing.expectEqual(@as(u32, 1001), std.mem.readInt(u32, rx_buf[42..46], .big));
    try std.testing.expect(!net.hasHostSockets());
}

/// Sends `net` a TCP segment from the guest's port 40003 to the gateway's `port`
fn testGuestTcp(net: *VirtualNetwork, port: u16, seq: u32, ack: u32, flags: u8, window: u16, data: []const u8) void {
    var frame: [34 + 20 + 64]u8 = @splat(0);
    testGuestIpv4(&frame, 6, 20 + data.len);
    std.mem.writeInt(u16, frame[34..36], 40003, .big);
    std.mem.writeInt(u16, frame[36..38], port, .big);
    std.mem.writeInt(u32, frame[38..42], seq, .big);
    std.mem.writeInt(u32, frame[42..46], ack, .big);
    frame[46] = 5 << 4;
    frame[47] = flags;
    std.mem.writeInt(u16, frame[48..50], window, .big);
    @memcpy(frame[54 .. 54 + data.len], data);
    net.handleTxFrame(frame[0 .. 54 + data.len]);
}

const TestSegment = struct { seq: u32, flags: u8, len: usize, first: u8 };

/// Takes the frames `net` has for the guest
fn testTakeSegments(net: *VirtualNetwork, out: []TestSegment) usize {
    var rx_buf: [VirtualNetwork.MAX_FRAME_LEN]u8 = undefined;
    var n: usize = 0;
    while (net.popRxFrame(&rx_buf)) |len| {
        const ip_len = std.mem.readInt(u16, rx_buf[16..18], .big);
        const data_len = ip_len - 40;
        out[n] = .{ .seq = std.mem.readInt(u32, rx_buf[38..42], .big), .flags = rx_buf[47], .len = data_len, .first = if (data_len > 0) rx_buf[54] else 0 };
        n += 1;
        _ = len;
    }
    return n;
}

/// Polls `net` until it has sent the guest up to `seq` (the sequence number after its data)
fn testPollUntilSent(net: *VirtualNetwork, seq: u32) !void {
    for (0..400) |_| {
        net.poll();
        const c = &net.tcp_conns[0];
        if (c.state == .established and c.snd_nxt == seq) return;
        try std.testing.io.sleep(.fromMilliseconds(5), .awake);
    }
    return error.Timeout;
}

test "VirtualNetwork sends the guest no more than its window, again what it lost, then the FIN" {
    const io = std.testing.io;
    var net = VirtualNetwork{ .io = io };
    defer net.deinit();
    var segs: [VirtualNetwork.RX_QUEUE_CAP]TestSegment = undefined;

    const loopback: host_net.IpAddress = .{ .ip4 = .loopback(0) };
    var listener = try loopback.listen(io, .{});
    defer listener.deinit(io);
    const port = listener.socket.address.getPort();

    testGuestTcp(&net, port, 1000, 0, 0x02, 3000, &.{}); // SYN
    try testPollForRx(&net);
    try std.testing.expectEqual(@as(usize, 1), testTakeSegments(&net, &segs));
    try std.testing.expectEqual(@as(u8, 0x12), segs[0].flags); // SYN|ACK
    const isn = segs[0].seq +% 1;
    testGuestTcp(&net, port, 1001, isn, 0x10, 3000, &.{});

    // The host sends 6000 bytes (each 1400 the next letter) and closes
    const accepted = try listener.accept(io);
    var body: [6000]u8 = undefined;
    for (&body, 0..) |*b, i| b.* = 'a' + @as(u8, @intCast(i / 1400));
    var write_buf: [64]u8 = undefined;
    var writer = accepted.writer(io, &write_buf);
    try writer.interface.writeAll(&body);
    try writer.interface.flush();
    accepted.close(io);

    // Only the 3000 bytes of the window
    try testPollUntilSent(&net, isn +% 3000);
    var n = testTakeSegments(&net, &segs);
    try std.testing.expectEqual(@as(usize, 3), n);
    try std.testing.expectEqual(@as(usize, 1400), segs[0].len);
    try std.testing.expectEqual(@as(usize, 200), segs[2].len);
    try std.testing.expectEqual(isn +% 2800, segs[2].seq);

    // The second segment is lost: the guest acknowledges the first, then the same again
    // for each that follows, and the second is sent again
    testGuestTcp(&net, port, 1001, isn +% 1400, 0x10, 3000, &.{});
    n = testTakeSegments(&net, &segs);
    try std.testing.expectEqual(@as(usize, 1), n);
    try std.testing.expectEqual(isn +% 3000, segs[0].seq);
    try std.testing.expectEqual(@as(usize, 1400), segs[0].len);
    for (0..3) |_| testGuestTcp(&net, port, 1001, isn +% 1400, 0x10, 3000, &.{});
    n = testTakeSegments(&net, &segs);
    try std.testing.expect(n >= 1);
    try std.testing.expectEqual(isn +% 1400, segs[0].seq);
    try std.testing.expectEqual(@as(u8, 'b'), segs[0].first);

    // All the data acknowledged: the FIN follows it, and once that is acknowledged too
    // the connection is finished
    _ = testTakeSegments(&net, &segs);
    testGuestTcp(&net, port, 1001, isn +% 4400, 0x10, 8000, &.{});
    n = testTakeSegments(&net, &segs);
    try std.testing.expectEqual(isn +% 4400, segs[0].seq);
    try std.testing.expectEqual(@as(usize, 1600), segs[0].len + segs[1].len);
    testGuestTcp(&net, port, 1001, isn +% 6000, 0x10, 8000, &.{});
    try testPollUntilFin(&net, &segs, isn +% 6000);
    testGuestTcp(&net, port, 1001, isn +% 6001, 0x10, 8000, &.{});
    try std.testing.expect(!net.hasHostSockets());
}

/// Polls `net` until it sends the guest a FIN at `seq`
fn testPollUntilFin(net: *VirtualNetwork, segs: []TestSegment, seq: u32) !void {
    for (0..400) |_| {
        net.poll();
        const n = testTakeSegments(net, segs);
        for (segs[0..n]) |s| if (s.flags & 0x01 != 0) {
            try std.testing.expectEqual(seq, s.seq);
            return;
        };
        try std.testing.io.sleep(.fromMilliseconds(5), .awake);
    }
    return error.Timeout;
}

test "VirtualNetwork sends again what the guest does not acknowledge in time" {
    const io = std.testing.io;
    var net = VirtualNetwork{ .io = io };
    defer net.deinit();
    var segs: [VirtualNetwork.RX_QUEUE_CAP]TestSegment = undefined;

    const loopback: host_net.IpAddress = .{ .ip4 = .loopback(0) };
    var listener = try loopback.listen(io, .{});
    defer listener.deinit(io);
    const port = listener.socket.address.getPort();

    testGuestTcp(&net, port, 1000, 0, 0x02, 65535, &.{}); // SYN
    try testPollForRx(&net);
    _ = testTakeSegments(&net, &segs);
    const isn = net.tcp_conns[0].snd_una;
    testGuestTcp(&net, port, 1001, isn, 0x10, 65535, &.{});

    const accepted = try listener.accept(io);
    defer accepted.close(io);
    var write_buf: [16]u8 = undefined;
    var writer = accepted.writer(io, &write_buf);
    try writer.interface.writeAll("hello");
    try writer.interface.flush();
    try testPollUntilSent(&net, isn +% 5);
    try std.testing.expectEqual(@as(usize, 1), testTakeSegments(&net, &segs));

    // Lost: sent again once it has waited long enough
    for (0..200) |_| {
        net.poll();
        if (net.hasRxFrame()) break;
        try std.testing.io.sleep(.fromMilliseconds(5), .awake);
    }
    try std.testing.expectEqual(@as(usize, 1), testTakeSegments(&net, &segs));
    try std.testing.expectEqual(isn, segs[0].seq);
    try std.testing.expectEqual(@as(u8, 'h'), segs[0].first);
}
