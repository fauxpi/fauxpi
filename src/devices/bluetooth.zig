//! Broadcom / Cypress Bluetooth controller on the HCI UART (H4) transport.
//!
//! Emulates the Bluetooth half of the onboard wireless module, wired to GPIO 30..33
//! (`uart0_pins` ALT3 for the PL011, or `uart1_bt_pins` ALT5 for the mini UART with
//! `dtoverlay=miniuart-bt`):
//! - BCM43430A1 (Pi Zero W, Pi Zero 2 W) or BCM4345C0 (Pi 3 Model A+ / B+) identity
//! - Broadcom vendor setup used by the kernel `hci_bcm` / `btbcm` drivers (verbose config,
//!   baud rate, PatchRAM firmware download, BD_ADDR)
//! - The standard HCI commands issued by the Linux Bluetooth core and BlueZ to bring up
//!   an adapter. Inquiry and LE scanning complete without finding any devices.

const std = @import("std");
const bt_peer = @import("bt_peer.zig");

pub const Peer = bt_peer.Peer;
pub const PeerKind = bt_peer.Kind;

/// How many devices can be in range at once.
pub const max_peers = 4;

/// How many of them can be connected at once.
pub const max_links = max_peers;

/// The largest ACL packet the controller takes, as `Read Buffer Size` tells the host.
pub const acl_mtu = 1021;

/// A link to one of the devices in range.
pub const Link = struct {
    handle: u16,
    /// Which of `Controller.peers` is at the other end.
    peer: usize,
    /// Whether it is an LE link: the two pair over it differently.
    le: bool = false,
    /// What the host said it can show and take, which decides how the two pair.
    host_io_cap: u8 = bt_peer.io_no_input_no_output,
    /// The passkey or number the two are confirming, while they pair.
    passkey: u32 = 0,
    encrypted: bool = false,
    /// What LE's pairing has got through so far.
    smp: Smp = .{},
};

/// Where an LE pairing has got to on a link.
pub const Smp = struct {
    /// The request and the response, whole, which both sides' confirm values are over.
    preq: [7]u8 = @splat(0),
    pres: [7]u8 = @splat(0),
    /// The device's own random, and the confirm value the host committed to first.
    rand: [16]u8 = @splat(0),
    host_confirm: [16]u8 = @splat(0),
    /// Which keys each side hands over once the link is encrypted.
    init_keys: u8 = 0,
    resp_keys: u8 = 0,
};

pub const Chip = enum {
    bcm43430a1,
    bcm4345c0,
};

/// The board's Bluetooth address: its Wi-Fi MAC address plus one (display order, MSB first).
pub fn addressFromWifiMac(wifi_mac: [6]u8) [6]u8 {
    var addr = wifi_mac;
    addr[5] +%= 1;
    return addr;
}

/// Converts a display-order (MSB first) address to HCI / device-tree (LSB first) order.
pub fn hciOrder(addr: [6]u8) [6]u8 {
    var out = addr;
    std.mem.reverse(u8, &out);
    return out;
}

pub const Controller = struct {
    enabled: bool = false,
    chip: Chip = .bcm43430a1,
    /// BD_ADDR in HCI (least-significant byte first) order.
    bd_addr: [6]u8 = .{ 0, 0, 0, 0, 0, 0 },

    // H4 packet reassembly (host -> controller). Big enough for an ACL packet of the size
    // `Read Buffer Size` offers, header and all.
    rx_buf: [acl_mtu + 5]u8 = undefined,
    rx_len: usize = 0,
    rx_skip: usize = 0,

    // Event bytes (controller -> host)
    out: [4096]u8 = undefined,
    out_head: usize = 0,
    out_len: usize = 0,

    /// Events a command's handler raises before the command itself has been answered. A real
    /// controller answers the host first and reports what the answer set off afterwards, so
    /// these wait for the Command Complete or Command Status to go out ahead of them.
    held: [1024]u8 = undefined,
    held_len: usize = 0,
    holding: bool = false,

    /// The devices in range, which a guest finds, pairs with, and hears nothing more from.
    peers: [max_peers]Peer = undefined,
    peer_count: usize = 0,

    /// The links that are up, over either radio.
    links: [max_links]Link = undefined,
    link_count: usize = 0,
    next_handle: u16 = 1,

    /// Whether the host is listening for advertising at the moment.
    le_scanning: bool = false,

    /// What an inquiry answers with (`Write Inquiry Mode`): a plain result, one with RSSI, or
    /// an extended one carrying the device's name.
    inquiry_mode: u8 = 0,

    /// An L2CAP packet the host is still sending, in pieces.
    asm_buf: [acl_mtu]u8 = undefined,
    asm_len: usize = 0,

    local_name: [248]u8 = @splat(0),
    class_of_device: [3]u8 = .{ 0, 0, 0 },
    scan_enable: u8 = 0,
    page_scan_type: u8 = 0,
    ssp_mode: u8 = 0,
    le_host: u8 = 0,
    simultaneous_le_host: u8 = 0,
    default_link_policy: u16 = 0,
    random_seed: u64 = 0x2545_f491_4f6c_dd1d,

    const EVT_INQUIRY_COMPLETE: u8 = 0x01;
    const EVT_INQUIRY_RESULT: u8 = 0x02;
    const EVT_REMOTE_NAME_COMPLETE: u8 = 0x07;
    const EVT_INQUIRY_RESULT_RSSI: u8 = 0x22;
    const EVT_EXTENDED_INQUIRY_RESULT: u8 = 0x2f;
    const EVT_CONN_COMPLETE: u8 = 0x03;
    const EVT_DISCONNECTION_COMPLETE: u8 = 0x05;
    const EVT_AUTH_COMPLETE: u8 = 0x06;
    const EVT_ENCRYPTION_CHANGE: u8 = 0x08;
    const EVT_REMOTE_FEATURES_COMPLETE: u8 = 0x0b;
    const EVT_REMOTE_VERSION_COMPLETE: u8 = 0x0c;
    const EVT_CMD_COMPLETE: u8 = 0x0e;
    const EVT_LINK_KEY_REQUEST: u8 = 0x17;
    const EVT_LINK_KEY_NOTIFICATION: u8 = 0x18;
    const EVT_CLOCK_OFFSET_COMPLETE: u8 = 0x1c;
    const EVT_REMOTE_EXT_FEATURES_COMPLETE: u8 = 0x23;
    const EVT_IO_CAPABILITY_REQUEST: u8 = 0x31;
    const EVT_IO_CAPABILITY_RESPONSE: u8 = 0x32;
    const EVT_USER_CONFIRMATION_REQUEST: u8 = 0x33;
    const EVT_USER_PASSKEY_REQUEST: u8 = 0x34;
    const EVT_SIMPLE_PAIRING_COMPLETE: u8 = 0x36;
    const EVT_USER_PASSKEY_NOTIFICATION: u8 = 0x3b;
    const EVT_CMD_STATUS: u8 = 0x0f;
    const EVT_NUM_COMPLETED_PACKETS: u8 = 0x13;
    const EVT_LE_META: u8 = 0x3e;

    const STATUS_SUCCESS: u8 = 0x00;
    const STATUS_UNKNOWN_COMMAND: u8 = 0x01;
    const STATUS_PAGE_TIMEOUT: u8 = 0x04;
    const STATUS_NO_CONNECTION: u8 = 0x02;
    const STATUS_AUTH_FAILURE: u8 = 0x05;
    const STATUS_PAIRING_NOT_ALLOWED: u8 = 0x18;

    const MANUFACTURER_BROADCOM: u16 = 15;

    /// Restores the controller to its power-on state (`HCI_Reset` / power cycle).
    pub fn reset(self: *Controller) void {
        self.local_name = @splat(0);
        self.class_of_device = .{ 0, 0, 0 };
        self.scan_enable = 0;
        self.page_scan_type = 0;
        self.ssp_mode = 0;
        self.le_host = 0;
        self.simultaneous_le_host = 0;
        self.default_link_policy = 0;
        self.inquiry_mode = 0;
        self.le_scanning = false;
        self.link_count = 0;
        self.next_handle = 1;
    }

    /// Puts `peer` in range, as far as the guest is concerned. Returns false when there is no
    /// room for it.
    pub fn addPeer(self: *Controller, peer: Peer) bool {
        if (self.peer_count == self.peers.len) return false;
        self.peers[self.peer_count] = peer;
        self.peer_count += 1;
        return true;
    }

    /// Takes the `i`th device out of range.
    pub fn removePeer(self: *Controller, i: usize) void {
        if (i >= self.peer_count) return;
        for (i..self.peer_count - 1) |j| self.peers[j] = self.peers[j + 1];
        self.peer_count -= 1;
    }

    pub fn peersInRange(self: *Controller) []Peer {
        return self.peers[0..self.peer_count];
    }

    pub fn linksUp(self: *Controller) []Link {
        return self.links[0..self.link_count];
    }

    fn linkByHandle(self: *Controller, handle: u16) ?*Link {
        for (self.linksUp()) |*l| {
            if (l.handle == handle) return l;
        }
        return null;
    }

    fn linkToPeer(self: *Controller, peer: usize) ?*Link {
        for (self.linksUp()) |*l| {
            if (l.peer == peer) return l;
        }
        return null;
    }

    fn linkByAddr(self: *Controller, addr: []const u8) ?*Link {
        const p = self.peerIndexAt(addr) orelse return null;
        return self.linkToPeer(p);
    }

    /// Brings up a link to the `peer`th device, and returns it; null when there is no room.
    fn openLink(self: *Controller, peer: usize, le: bool) ?*Link {
        if (self.link_count == self.links.len) return null;
        const handle = self.next_handle;
        self.next_handle += 1;
        self.links[self.link_count] = .{ .handle = handle, .peer = peer, .le = le };
        self.link_count += 1;
        return &self.links[self.link_count - 1];
    }

    fn closeLink(self: *Controller, handle: u16) void {
        for (self.linksUp(), 0..) |l, i| {
            if (l.handle != handle) continue;
            self.peers[l.peer].linkDropped();
            for (i..self.link_count - 1) |j| self.links[j] = self.links[j + 1];
            self.link_count -= 1;
            return;
        }
    }

    /// Which of the devices in range is at `addr`.
    fn peerIndexAt(self: *Controller, addr: []const u8) ?usize {
        if (addr.len < 6) return null;
        for (self.peersInRange(), 0..) |*p, i| {
            if (std.mem.eql(u8, &p.addr, addr[0..6])) return i;
        }
        return null;
    }

    /// The device at `addr`, if one is in range there.
    fn peerAt(self: *Controller, addr: []const u8) ?*Peer {
        if (addr.len < 6) return null;
        for (self.peersInRange()) |*p| {
            if (std.mem.eql(u8, &p.addr, addr[0..6])) return p;
        }
        return null;
    }

    /// Accepts one byte sent by the host on the UART.
    pub fn hostWrite(self: *Controller, byte: u8) void {
        if (!self.enabled) return;
        if (self.rx_skip > 0) {
            self.rx_skip -= 1;
            return;
        }
        self.rx_buf[self.rx_len] = byte;
        self.rx_len += 1;
        switch (self.rx_buf[0]) {
            0x01 => { // HCI command: opcode(2) plen(1) params
                if (self.rx_len >= 4 and self.rx_len == 4 + @as(usize, self.rx_buf[3])) {
                    const opcode = std.mem.readInt(u16, self.rx_buf[1..3], .little);
                    self.rx_len = 0;
                    self.handleCommand(opcode, self.rx_buf[4 .. 4 + @as(usize, self.rx_buf[3])]);
                }
            },
            0x02 => { // ACL data: handle and flags(2) len(2) data
                if (self.rx_len >= 5) {
                    const len = std.mem.readInt(u16, self.rx_buf[3..5], .little);
                    if (len > acl_mtu) {
                        // Longer than the controller said it can take: skip what is left.
                        self.rx_skip = len - (self.rx_len - 5);
                        self.rx_len = 0;
                    } else if (self.rx_len == 5 + @as(usize, len)) {
                        const header = std.mem.readInt(u16, self.rx_buf[1..3], .little);
                        self.rx_len = 0;
                        self.handleAcl(header, self.rx_buf[5..][0..len]);
                    }
                }
            },
            0x03 => { // SCO data: handle(2) len(1) data
                if (self.rx_len == 4) {
                    self.rx_skip = self.rx_buf[3];
                    self.rx_len = 0;
                }
            },
            else => self.rx_len = 0, // Not a packet start; resynchronise
        }
    }

    /// Returns the next byte the controller sends to the host, if any.
    pub fn popOut(self: *Controller) ?u8 {
        if (self.out_len == 0) return null;
        const b = self.out[self.out_head];
        self.out_head = (self.out_head + 1) % self.out.len;
        self.out_len -= 1;
        return b;
    }

    pub fn hasOutput(self: *const Controller) bool {
        return self.out_len > 0;
    }

    fn pushOut(self: *Controller, bytes: []const u8) void {
        if (self.holding) {
            if (self.held_len + bytes.len > self.held.len) return;
            @memcpy(self.held[self.held_len..][0..bytes.len], bytes);
            self.held_len += bytes.len;
            return;
        }
        if (self.out_len + bytes.len > self.out.len) return;
        for (bytes) |b| {
            self.out[(self.out_head + self.out_len) % self.out.len] = b;
            self.out_len += 1;
        }
    }

    fn sendEvent(self: *Controller, code: u8, params: []const u8) void {
        self.pushOut(&.{ 0x04, code, @intCast(params.len) });
        self.pushOut(params);
    }

    /// Answers the command being handled, which goes to the host ahead of anything its
    /// handler has raised in the meantime.
    fn answerHost(self: *Controller, code: u8, params: []const u8) void {
        self.holding = false;
        self.sendEvent(code, params);
        self.flushHeld();
    }

    fn flushHeld(self: *Controller) void {
        const n = self.held_len;
        self.held_len = 0;
        self.pushOut(self.held[0..n]);
    }

    fn sendCommandComplete(self: *Controller, opcode: u16, status: u8, ret: []const u8) void {
        var buf: [255]u8 = undefined;
        buf[0] = 1; // Num_HCI_Command_Packets
        std.mem.writeInt(u16, buf[1..3], opcode, .little);
        buf[3] = status;
        @memcpy(buf[4 .. 4 + ret.len], ret);
        self.answerHost(EVT_CMD_COMPLETE, buf[0 .. 4 + ret.len]);
    }

    fn sendCommandStatus(self: *Controller, opcode: u16, status: u8) void {
        var buf: [4]u8 = .{ status, 1, 0, 0 };
        std.mem.writeInt(u16, buf[2..4], opcode, .little);
        self.answerHost(EVT_CMD_STATUS, &buf);
    }

    /// Passes an ACL packet from the host to whichever device is at the other end of the
    /// link, and sends back whatever it answers.
    fn handleAcl(self: *Controller, header: u16, data: []const u8) void {
        const handle = header & 0x0fff;
        const continuing = (header >> 12) & 0x03 == 0x01;
        // Nothing is at the other end of a link that is not up: the packet is dropped, and
        // there is no packet of the host's to account for.
        const l = self.linkByHandle(handle) orelse return;
        defer self.sendPacketsCompleted(handle);

        // A packet the host had to split arrives in pieces: they are put back together before
        // the device sees any of it.
        if (continuing) {
            const room = self.asm_buf.len - self.asm_len;
            const n = @min(room, data.len);
            @memcpy(self.asm_buf[self.asm_len..][0..n], data[0..n]);
            self.asm_len += n;
        } else {
            const n = @min(self.asm_buf.len, data.len);
            @memcpy(self.asm_buf[0..n], data[0..n]);
            self.asm_len = n;
        }
        if (self.asm_len < 4) return;
        const l2cap_len = std.mem.readInt(u16, self.asm_buf[0..2], .little);
        if (self.asm_len < 4 + @as(usize, l2cap_len)) return; // More pieces to come
        const cid = std.mem.readInt(u16, self.asm_buf[2..4], .little);
        const payload = self.asm_buf[4..][0..l2cap_len];
        self.asm_len = 0;

        var out: bt_peer.Replies = .{};
        if (cid == bt_peer.cid_smp) {
            self.handleSmp(l, payload, &out);
        } else {
            self.peers[l.peer].handleL2cap(cid, payload, &out);
        }
        for (0..out.n) |i| {
            const r = out.get(i);
            self.sendAcl(handle, r.cid, r.data);
        }
    }

    /// Sends one L2CAP packet to the host over `handle`.
    fn sendAcl(self: *Controller, handle: u16, cid: u16, payload: []const u8) void {
        var hdr: [9]u8 = undefined;
        hdr[0] = 0x02; // ACL data
        // The first piece of a packet, which the controller never has to split.
        std.mem.writeInt(u16, hdr[1..3], handle | (0x02 << 12), .little);
        std.mem.writeInt(u16, hdr[3..5], @intCast(4 + payload.len), .little);
        std.mem.writeInt(u16, hdr[5..7], @intCast(payload.len), .little);
        std.mem.writeInt(u16, hdr[7..9], cid, .little);
        self.pushOut(&hdr);
        self.pushOut(payload);
    }

    /// Tells the host its packet is off the controller's hands, which is what lets it send
    /// the next one.
    fn sendPacketsCompleted(self: *Controller, handle: u16) void {
        var evt: [5]u8 = undefined;
        evt[0] = 1; // One link
        std.mem.writeInt(u16, evt[1..3], handle, .little);
        std.mem.writeInt(u16, evt[3..5], 1, .little);
        self.sendEvent(EVT_NUM_COMPLETED_PACKETS, &evt);
    }

    /// LE's pairing, over the link's security channel. The host leads it; the device
    /// answers, and the two end up with a key the host then encrypts the link with.
    fn handleSmp(self: *Controller, l: *Link, data: []const u8, out: *bt_peer.Replies) void {
        if (data.len < 1) return;
        const p = &self.peers[l.peer];
        switch (data[0]) {
            bt_peer.smp.code_pairing_request => {
                if (data.len < 7) return;
                // (As with a classic one: it pairs only while its pairing button is held. SMP
                // has no reason of its own for that, so it answers as a device with nothing to
                // pair over does.)
                if (!p.pairs()) {
                    out.add(bt_peer.cid_smp, &.{ bt_peer.smp.code_pairing_failed, bt_peer.smp.fail_pairing_not_supported });
                    return;
                }
                l.smp = .{ .preq = data[0..7].* };
                // The device takes what the host offered, as far as it goes itself.
                const wanted = bt_peer.smp.key_enc | bt_peer.smp.key_id;
                l.smp.init_keys = data[5] & wanted;
                l.smp.resp_keys = data[6] & wanted;
                l.smp.pres = .{
                    bt_peer.smp.code_pairing_response,
                    p.pairingIoCapability(),
                    0x00, // No out-of-band data
                    0x01, // Bonding, no man-in-the-middle protection, no secure connections
                    16, // The longest key it takes
                    l.smp.init_keys,
                    l.smp.resp_keys,
                };
                out.add(bt_peer.cid_smp, &l.smp.pres);
            },
            bt_peer.smp.code_pairing_confirm => {
                if (data.len < 17) return;
                l.smp.host_confirm = data[1..17].*;
                for (0..2) |i| std.mem.writeInt(u64, l.smp.rand[i * 8 ..][0..8], self.nextRandom(), .little);
                var resp: [17]u8 = undefined;
                resp[0] = bt_peer.smp.code_pairing_confirm;
                resp[1..17].* = self.confirmFor(l, l.smp.rand);
                out.add(bt_peer.cid_smp, &resp);
            },
            bt_peer.smp.code_pairing_random => {
                if (data.len < 17) return;
                // The host's random has to be the one it committed to.
                if (!std.mem.eql(u8, &l.smp.host_confirm, &self.confirmFor(l, data[1..17].*))) {
                    out.add(bt_peer.cid_smp, &.{ bt_peer.smp.code_pairing_failed, bt_peer.smp.fail_confirm_failed });
                    return;
                }
                var resp: [17]u8 = undefined;
                resp[0] = bt_peer.smp.code_pairing_random;
                resp[1..17].* = l.smp.rand;
                out.add(bt_peer.cid_smp, &resp);
            },
            // The keys the host hands over in its turn: the device has no use for them.
            bt_peer.smp.code_encryption_information,
            bt_peer.smp.code_master_identification,
            bt_peer.smp.code_identity_information,
            bt_peer.smp.code_identity_address_information,
            bt_peer.smp.code_signing_information,
            bt_peer.smp.code_pairing_failed,
            => {},
            else => out.add(bt_peer.cid_smp, &.{ bt_peer.smp.code_pairing_failed, bt_peer.smp.fail_pairing_not_supported }),
        }
    }

    /// The confirm value over `r`, for whichever side is sending it: the host is the one
    /// that started the pairing, and the device is at the other end.
    fn confirmFor(self: *Controller, l: *const Link, r: [16]u8) [16]u8 {
        // Just-works pairing, so the key both sides start from is nothing at all.
        const tk: [16]u8 = @splat(0);
        return bt_peer.smp.c1(tk, r, l.smp.preq, l.smp.pres, 0x00, self.bd_addr, 0x00, self.peers[l.peer].addr);
    }

    /// Hands over the device's keys, once the link is encrypted: what the host keeps so it
    /// can take the link up again without pairing afresh.
    fn distributeLeKeys(self: *Controller, l: *Link) void {
        if (l.smp.resp_keys & bt_peer.smp.key_enc != 0) {
            var ltk: [17]u8 = undefined;
            ltk[0] = bt_peer.smp.code_encryption_information;
            for (0..2) |i| std.mem.writeInt(u64, ltk[1 + i * 8 ..][0..8], self.nextRandom(), .little);
            self.sendAcl(l.handle, bt_peer.cid_smp, &ltk);
            var ident: [11]u8 = undefined;
            ident[0] = bt_peer.smp.code_master_identification;
            std.mem.writeInt(u16, ident[1..3], @truncate(self.nextRandom()), .little);
            std.mem.writeInt(u64, ident[3..11], self.nextRandom(), .little);
            self.sendAcl(l.handle, bt_peer.cid_smp, &ident);
        }
        if (l.smp.resp_keys & bt_peer.smp.key_id != 0) {
            var irk: [17]u8 = undefined;
            irk[0] = bt_peer.smp.code_identity_information;
            for (0..2) |i| std.mem.writeInt(u64, irk[1 + i * 8 ..][0..8], self.nextRandom(), .little);
            self.sendAcl(l.handle, bt_peer.cid_smp, &irk);
            var addr: [8]u8 = undefined;
            addr[0] = bt_peer.smp.code_identity_address_information;
            addr[1] = 0x00; // A public address
            @memcpy(addr[2..8], &self.peers[l.peer].addr);
            self.sendAcl(l.handle, bt_peer.cid_smp, &addr);
        }
        l.smp.resp_keys = 0;
    }

    /// What a device in range can do, as `Read Remote Supported Features` answers: the same
    /// as the controller, since both ends are this program.
    fn peerFeatures() [8]u8 {
        return .{ 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 };
    }

    /// Starts Secure Simple Pairing on `l`: the host is asked what it can show and take.
    fn startPairing(self: *Controller, l: *Link) void {
        // One whose pairing button is not held turns it down rather than pairing with whoever
        // asks, so a host it has not paired with gets no further than this
        if (!self.peers[l.peer].pairs()) return self.finishPairing(l, STATUS_PAIRING_NOT_ALLOWED);
        self.sendEvent(EVT_IO_CAPABILITY_REQUEST, &self.peers[l.peer].addr);
    }

    /// Answers with the device's own capabilities, and then asks the host for whatever the
    /// two of them need from the user: nothing, a number to compare, or a passkey.
    fn answerIoCapability(self: *Controller, l: *Link) void {
        const p = &self.peers[l.peer];
        const peer_io = p.pairingIoCapability();
        var resp: [9]u8 = @splat(0);
        @memcpy(resp[0..6], &p.addr);
        resp[6] = peer_io;
        resp[7] = 0x00; // No out-of-band data
        resp[8] = 0x03; // MITM protection wanted, bonding
        self.sendEvent(EVT_IO_CAPABILITY_RESPONSE, &resp);

        l.passkey = @intCast(self.nextRandom() % 1_000_000);
        var evt: [10]u8 = @splat(0);
        @memcpy(evt[0..6], &p.addr);
        std.mem.writeInt(u32, evt[6..10], l.passkey, .little);
        switch (bt_peer.methodFor(l.host_io_cap, peer_io)) {
            // Nothing to compare, but the host is still asked: it says yes by itself.
            .just_works, .numeric_comparison => self.sendEvent(EVT_USER_CONFIRMATION_REQUEST, &evt),
            // The host shows the passkey and the device is typed on, so the device answers
            // as soon as the host has shown it.
            .passkey_shown_by_host => {
                self.sendEvent(EVT_USER_PASSKEY_NOTIFICATION, &evt);
                self.finishPairing(l, STATUS_SUCCESS);
            },
            // The device shows it and the host is typed on: it answers when the user has.
            .passkey_shown_by_peer => self.sendEvent(EVT_USER_PASSKEY_REQUEST, evt[0..6]),
        }
    }

    /// Ends the pairing: on success the two share a link key, which the host keeps for next
    /// time.
    fn finishPairing(self: *Controller, l: *Link, status: u8) void {
        const p = &self.peers[l.peer];
        self.sendEvent(EVT_SIMPLE_PAIRING_COMPLETE, &(.{status} ++ p.addr));
        if (status == STATUS_SUCCESS) {
            var note: [23]u8 = @splat(0);
            @memcpy(note[0..6], &p.addr);
            for (0..2) |i| std.mem.writeInt(u64, note[6 + i * 8 ..][0..8], self.nextRandom(), .little);
            // Whether the user had to do anything decides how far the key is trusted.
            note[22] = switch (bt_peer.methodFor(l.host_io_cap, p.form().ioCapability())) {
                .just_works => 0x04, // Unauthenticated combination key
                else => 0x05, // Authenticated combination key
            };
            self.sendEvent(EVT_LINK_KEY_NOTIFICATION, &note);
        }
        var done: [3]u8 = .{ status, 0, 0 };
        std.mem.writeInt(u16, done[1..3], l.handle, .little);
        self.sendEvent(EVT_AUTH_COMPLETE, &done);
    }

    /// Reports `p`'s advertising to a host that is listening for it.
    fn sendAdvertisingReport(self: *Controller, p: *const Peer) void {
        var ad_buf: [31]u8 = undefined;
        const ad = p.advertisingData(&ad_buf);
        var evt: [43]u8 = @splat(0);
        evt[0] = 0x02; // LE Advertising Report
        evt[1] = 1; // One report
        evt[2] = 0x00; // Connectable undirected advertising
        evt[3] = 0x00; // A public address
        @memcpy(evt[4..10], &p.addr);
        evt[10] = @intCast(ad.len);
        @memcpy(evt[11..][0..ad.len], ad);
        evt[11 + ad.len] = rssi;
        self.sendEvent(EVT_LE_META, evt[0 .. 12 + ad.len]);
    }

    fn sendLeConnectionComplete(self: *Controller, status: u8, handle: u16, addr: []const u8) void {
        var evt: [19]u8 = @splat(0);
        evt[0] = 0x01; // LE Connection Complete
        evt[1] = status;
        std.mem.writeInt(u16, evt[2..4], handle, .little);
        evt[4] = 0x00; // The host is the central
        evt[5] = 0x00; // A public address
        if (addr.len >= 6) @memcpy(evt[6..12], addr[0..6]);
        std.mem.writeInt(u16, evt[12..14], 0x0018, .little); // 30 ms between connection events
        std.mem.writeInt(u16, evt[14..16], 0, .little); // It misses none of them
        std.mem.writeInt(u16, evt[16..18], 0x0190, .little); // 4 s before the link is lost
        self.sendEvent(EVT_LE_META, &evt);
    }

    /// Answers an inquiry for `p`, in whichever result the host asked for
    /// (`Write Inquiry Mode`): a plain one, one with RSSI, or an extended one, which carries
    /// the device's name and saves the host a `Remote Name Request`.
    fn sendInquiryResult(self: *Controller, p: *const Peer) void {
        var evt: [255]u8 = @splat(0);
        evt[0] = 1; // Num_Responses
        @memcpy(evt[1..7], &p.addr);
        evt[7] = 1; // Page_Scan_Repetition_Mode R1
        const cod = p.form().classOfDevice();
        switch (self.inquiry_mode) {
            0 => {
                // Two reserved octets, where the others have one and the class of device.
                @memcpy(evt[10..13], &cod);
                self.sendEvent(EVT_INQUIRY_RESULT, evt[0..15]);
            },
            1 => {
                @memcpy(evt[9..12], &cod);
                evt[14] = rssi;
                self.sendEvent(EVT_INQUIRY_RESULT_RSSI, evt[0..15]);
            },
            else => {
                @memcpy(evt[9..12], &cod);
                evt[14] = rssi;
                p.eir(evt[15..255]);
                self.sendEvent(EVT_EXTENDED_INQUIRY_RESULT, evt[0..255]);
            },
        }
    }

    /// How strongly a device in range is heard, in dBm. They are all the same distance away:
    /// right here.
    const rssi: u8 = @bitCast(@as(i8, -60));

    fn lmpFeatures(self: *const Controller) [8]u8 {
        _ = self;
        // 3-slot/5-slot, encryption, sniff, RSSI with inquiry, EDR, LE + BR/EDR,
        // extended inquiry response, secure simple pairing, extended features.
        return .{ 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 };
    }

    fn localVersion(self: *const Controller) [8]u8 {
        // HCI_Version, HCI_Revision, LMP_Version, Manufacturer, LMP_Subversion.
        // `btbcm` derives the PatchRAM firmware name from LMP_Subversion.
        const hci_ver: u8, const hci_rev: u16, const subver: u16 = switch (self.chip) {
            .bcm43430a1 => .{ 0x07, 0x00a8, 0x2209 }, // Bluetooth 4.1, BCM43430A1
            .bcm4345c0 => .{ 0x08, 0x0157, 0x6119 }, // Bluetooth 4.2, BCM4345C0
        };
        var v: [8]u8 = undefined;
        v[0] = hci_ver;
        std.mem.writeInt(u16, v[1..3], hci_rev, .little);
        v[3] = hci_ver;
        std.mem.writeInt(u16, v[4..6], MANUFACTURER_BROADCOM, .little);
        std.mem.writeInt(u16, v[6..8], subver, .little);
        return v;
    }

    fn nextRandom(self: *Controller) u64 {
        self.random_seed ^= self.random_seed << 13;
        self.random_seed ^= self.random_seed >> 7;
        self.random_seed ^= self.random_seed << 17;
        return self.random_seed;
    }

    fn handleCommand(self: *Controller, opcode: u16, params: []const u8) void {
        self.holding = true;
        // However the command is handled, nothing it raised is left behind the answer.
        defer {
            self.holding = false;
            self.flushHeld();
        }
        var ret: [252]u8 = @splat(0);
        const len: usize = switch (opcode) {
            // Link Control
            0x0401 => { // Inquiry: every classic device in range answers at once
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                for (self.peersInRange()) |*p| {
                    if (p.answersInquiry()) self.sendInquiryResult(p);
                }
                self.sendEvent(EVT_INQUIRY_COMPLETE, &.{STATUS_SUCCESS});
                return;
            },
            0x0402 => 0, // Inquiry Cancel
            0x0419 => { // Remote Name Request
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [255]u8 = @splat(0);
                if (params.len >= 6) @memcpy(evt[1..7], params[0..6]);
                if (self.peerAt(params)) |p| {
                    const nm = p.name();
                    @memcpy(evt[7..][0..nm.len], nm);
                } else {
                    evt[0] = STATUS_PAGE_TIMEOUT;
                }
                self.sendEvent(EVT_REMOTE_NAME_COMPLETE, &evt);
                return;
            },
            0x0405 => { // Create Connection: a classic device in range answers the page
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [11]u8 = @splat(0);
                if (params.len >= 6) @memcpy(evt[3..9], params[0..6]);
                evt[9] = 0x01; // ACL
                const idx = self.peerIndexAt(params);
                const answers = idx != null and self.peers[idx.?].answersPage();
                if (answers) blk: {
                    const link = self.openLink(idx.?, false) orelse break :blk;
                    std.mem.writeInt(u16, evt[1..3], link.handle, .little);
                } else {
                    evt[0] = STATUS_PAGE_TIMEOUT;
                }
                self.sendEvent(EVT_CONN_COMPLETE, &evt);
                return;
            },
            0x0406 => { // Disconnect
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [4]u8 = @splat(0);
                if (params.len >= 3) {
                    const handle = std.mem.readInt(u16, params[0..2], .little);
                    std.mem.writeInt(u16, evt[1..3], handle, .little);
                    evt[3] = params[2]; // The reason the host gave, reflected back
                    if (self.linkByHandle(handle) == null) evt[0] = STATUS_NO_CONNECTION;
                    self.closeLink(handle);
                }
                self.sendEvent(EVT_DISCONNECTION_COMPLETE, &evt);
                return;
            },
            0x040b => blk: { // Link Key Request Reply: the host has the key from last time
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },
            0x040c => blk: { // Link Key Request Negative Reply: it has none, so they pair
                if (self.linkByAddr(params)) |l| self.startPairing(l);
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },
            0x0411 => { // Authentication Requested: the key from last time, or pairing
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                if (params.len >= 2) {
                    const handle = std.mem.readInt(u16, params[0..2], .little);
                    if (self.linkByHandle(handle)) |l| {
                        self.sendEvent(EVT_LINK_KEY_REQUEST, &self.peers[l.peer].addr);
                    } else {
                        self.sendEvent(EVT_AUTH_COMPLETE, &(.{STATUS_NO_CONNECTION} ++ params[0..2].*));
                    }
                }
                return;
            },
            0x0413 => { // Set Connection Encryption
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                if (params.len >= 3) {
                    const handle = std.mem.readInt(u16, params[0..2], .little);
                    var evt: [4]u8 = .{ STATUS_SUCCESS, params[0], params[1], params[2] };
                    if (self.linkByHandle(handle)) |l| {
                        l.encrypted = params[2] != 0;
                    } else {
                        evt[0] = STATUS_NO_CONNECTION;
                    }
                    self.sendEvent(EVT_ENCRYPTION_CHANGE, &evt);
                }
                return;
            },
            0x041b => { // Read Remote Supported Features
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [11]u8 = @splat(0);
                if (params.len >= 2) @memcpy(evt[1..3], params[0..2]);
                evt[3..11].* = peerFeatures();
                self.sendEvent(EVT_REMOTE_FEATURES_COMPLETE, &evt);
                return;
            },
            0x041c => { // Read Remote Extended Features
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [13]u8 = @splat(0);
                if (params.len >= 3) {
                    @memcpy(evt[1..3], params[0..2]);
                    evt[3] = params[2]; // The page asked for
                }
                evt[4] = 1; // Max_Page_Number
                if (evt[3] == 0) {
                    evt[5..13].* = peerFeatures();
                } else if (evt[3] == 1) {
                    evt[5] = 0x01; // Secure Simple Pairing, as the host supports it
                }
                self.sendEvent(EVT_REMOTE_EXT_FEATURES_COMPLETE, &evt);
                return;
            },
            0x041d => { // Read Remote Version Information
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [8]u8 = @splat(0);
                if (params.len >= 2) @memcpy(evt[1..3], params[0..2]);
                evt[3] = 0x08; // Bluetooth 4.2
                std.mem.writeInt(u16, evt[4..6], MANUFACTURER_BROADCOM, .little);
                self.sendEvent(EVT_REMOTE_VERSION_COMPLETE, &evt);
                return;
            },
            0x041f => { // Read Clock Offset
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [5]u8 = @splat(0);
                if (params.len >= 2) @memcpy(evt[1..3], params[0..2]);
                self.sendEvent(EVT_CLOCK_OFFSET_COMPLETE, &evt);
                return;
            },
            0x042b => blk: { // IO Capability Request Reply: what the host can show and take
                if (params.len >= 9) {
                    if (self.linkByAddr(params)) |l| {
                        l.host_io_cap = params[6];
                        self.answerIoCapability(l);
                    }
                    @memcpy(ret[0..6], params[0..6]);
                }
                break :blk 6;
            },
            0x042c => blk: { // User Confirmation Request Reply: the host is content
                if (self.linkByAddr(params)) |l| self.finishPairing(l, STATUS_SUCCESS);
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },
            0x042e => blk: { // User Passkey Request Reply: the host typed it in
                if (self.linkByAddr(params)) |l| self.finishPairing(l, STATUS_SUCCESS);
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },
            0x042d, 0x042f, 0x0434 => blk: { // The host turned the pairing down
                if (self.linkByAddr(params)) |l| self.finishPairing(l, STATUS_AUTH_FAILURE);
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },
            0x0408 => blk: { // Create Connection Cancel
                if (params.len >= 6) @memcpy(ret[0..6], params[0..6]);
                break :blk 6;
            },

            // Link Policy
            0x080e => blk: { // Read Default Link Policy Settings
                std.mem.writeInt(u16, ret[0..2], self.default_link_policy, .little);
                break :blk 2;
            },
            0x080f => blk: { // Write Default Link Policy Settings
                if (params.len >= 2) self.default_link_policy = std.mem.readInt(u16, params[0..2], .little);
                break :blk 0;
            },

            // Controller & Baseband
            0x0c01, 0x0c05, 0x0c16, 0x0c18, 0x0c1c, 0x0c1e, 0x0c20, 0x0c33, 0x0c3a, 0x0c43, 0x0c52, 0x0c63, 0x0c7a => 0,
            0x0c03 => blk: { // Reset
                self.reset();
                break :blk 0;
            },
            0x0c0d => 4, // Read Stored Link Key: Max_Num_Keys = 0, Num_Keys_Read = 0
            0x0c12 => 2, // Delete Stored Link Key: Num_Keys_Deleted = 0
            0x0c13 => blk: { // Write Local Name
                const n = @min(params.len, self.local_name.len);
                self.local_name = @splat(0);
                @memcpy(self.local_name[0..n], params[0..n]);
                break :blk 0;
            },
            0x0c14 => blk: { // Read Local Name
                @memcpy(ret[0..248], &self.local_name);
                break :blk 248;
            },
            0x0c19 => blk: { // Read Scan Enable
                ret[0] = self.scan_enable;
                break :blk 1;
            },
            0x0c1a => blk: { // Write Scan Enable
                if (params.len >= 1) self.scan_enable = params[0];
                break :blk 0;
            },
            0x0c1b => blk: { // Read Page Scan Activity
                std.mem.writeInt(u16, ret[0..2], 0x0800, .little);
                std.mem.writeInt(u16, ret[2..4], 0x0012, .little);
                break :blk 4;
            },
            0x0c23 => blk: { // Read Class of Device
                @memcpy(ret[0..3], &self.class_of_device);
                break :blk 3;
            },
            0x0c24 => blk: { // Write Class of Device
                if (params.len >= 3) @memcpy(&self.class_of_device, params[0..3]);
                break :blk 0;
            },
            0x0c25 => blk: { // Read Voice Setting
                std.mem.writeInt(u16, ret[0..2], 0x0060, .little);
                break :blk 2;
            },
            0x0c38 => blk: { // Read Number of Supported IAC
                ret[0] = 1;
                break :blk 1;
            },
            0x0c39 => blk: { // Read Current IAC LAP: GIAC 0x9e8b33
                ret[0] = 1;
                ret[1] = 0x33;
                ret[2] = 0x8b;
                ret[3] = 0x9e;
                break :blk 4;
            },
            0x0c44 => blk: { // Read Inquiry Mode
                ret[0] = self.inquiry_mode;
                break :blk 1;
            },
            0x0c45 => blk: { // Write Inquiry Mode
                if (params.len >= 1) self.inquiry_mode = params[0];
                break :blk 0;
            },
            0x0c46 => blk: { // Read Page Scan Type
                ret[0] = self.page_scan_type;
                break :blk 1;
            },
            0x0c47 => blk: { // Write Page Scan Type
                if (params.len >= 1) self.page_scan_type = params[0];
                break :blk 0;
            },
            0x0c55 => blk: { // Read Simple Pairing Mode
                ret[0] = self.ssp_mode;
                break :blk 1;
            },
            0x0c56 => blk: { // Write Simple Pairing Mode
                if (params.len >= 1) self.ssp_mode = params[0];
                break :blk 0;
            },
            0x0c57 => blk: { // Read Local OOB Data: C and R
                for (0..4) |i| std.mem.writeInt(u64, ret[i * 8 ..][0..8], self.nextRandom(), .little);
                break :blk 32;
            },
            0x0c58 => blk: { // Read Inquiry Response Transmit Power Level
                ret[0] = 4;
                break :blk 1;
            },
            0x0c6c => blk: { // Read LE Host Support
                ret[0] = self.le_host;
                ret[1] = self.simultaneous_le_host;
                break :blk 2;
            },
            0x0c6d => blk: { // Write LE Host Support
                if (params.len >= 2) {
                    self.le_host = params[0];
                    self.simultaneous_le_host = params[1];
                }
                break :blk 0;
            },

            // Informational
            0x1001 => blk: { // Read Local Version Information
                ret[0..8].* = self.localVersion();
                break :blk 8;
            },
            0x1002 => 64, // Read Local Supported Commands: optional commands are not advertised
            0x1003 => blk: { // Read Local Supported Features
                ret[0..8].* = self.lmpFeatures();
                break :blk 8;
            },
            0x1004 => blk: { // Read Local Extended Features
                const page: u8 = if (params.len >= 1) params[0] else 0;
                ret[0] = page;
                ret[1] = 1; // Max_Page_Number
                if (page == 0) {
                    ret[2..10].* = self.lmpFeatures();
                } else if (page == 1) {
                    // Host-supported features: SSP, LE, simultaneous LE and BR/EDR
                    ret[2] = (if (self.ssp_mode != 0) @as(u8, 0x01) else 0) |
                        (if (self.le_host != 0) @as(u8, 0x02) else 0) |
                        (if (self.simultaneous_le_host != 0) @as(u8, 0x04) else 0);
                }
                break :blk 10;
            },
            0x1005 => blk: { // Read Buffer Size: ACL 1021 x 8, SCO 64 x 1
                std.mem.writeInt(u16, ret[0..2], 1021, .little);
                ret[2] = 64;
                std.mem.writeInt(u16, ret[3..5], 8, .little);
                std.mem.writeInt(u16, ret[5..7], 1, .little);
                break :blk 7;
            },
            0x1009 => blk: { // Read BD_ADDR
                @memcpy(ret[0..6], &self.bd_addr);
                break :blk 6;
            },

            // LE Controller
            0x2001, 0x2005, 0x2006, 0x2008, 0x2009, 0x200a, 0x200b, 0x2010, 0x2011, 0x2012, 0x2014 => 0,
            0x200c => blk: { // LE Set Scan Enable: everything advertising is heard at once
                const on = params.len >= 1 and params[0] != 0;
                const starting = on and !self.le_scanning;
                self.le_scanning = on;
                // The reports are held back until the scan is on as far as the host is
                // concerned, which is once this command has been answered.
                if (starting) {
                    for (self.peersInRange()) |*p| {
                        if (p.advertises()) self.sendAdvertisingReport(p);
                    }
                }
                break :blk 0;
            },
            0x200d => { // LE Create Connection: an LE device in range answers
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                // Scan interval and window, filter policy, then the address type and address
                const addr: []const u8 = if (params.len >= 12) params[6..12] else &.{};
                const idx = self.peerIndexAt(addr);
                const answers = idx != null and self.peers[idx.?].answersLeConnection();
                var handle: u16 = 0;
                if (answers) {
                    if (self.openLink(idx.?, true)) |l| handle = l.handle;
                }
                self.sendLeConnectionComplete(if (handle != 0) STATUS_SUCCESS else STATUS_PAGE_TIMEOUT, handle, addr);
                return;
            },
            0x200e => { // LE Create Connection Cancel: there is none to cancel
                self.sendCommandComplete(opcode, STATUS_SUCCESS, &.{});
                self.sendLeConnectionComplete(STATUS_NO_CONNECTION, 0, &.{});
                return;
            },
            0x2013 => { // LE Connection Update: whatever the host asks for is taken
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [10]u8 = @splat(0);
                evt[0] = 0x03; // LE Connection Update Complete
                if (params.len >= 10) {
                    @memcpy(evt[2..4], params[0..2]);
                    @memcpy(evt[4..6], params[2..4]); // The shorter interval it asked for
                    @memcpy(evt[6..10], params[6..10]); // Latency and timeout
                }
                self.sendEvent(EVT_LE_META, &evt);
                return;
            },
            0x2015 => blk: { // LE Read Channel Map: all of them are in use
                if (params.len >= 2) @memcpy(ret[0..2], params[0..2]);
                @memcpy(ret[2..7], &[_]u8{ 0xff, 0xff, 0xff, 0xff, 0x1f });
                break :blk 7;
            },
            0x2016 => { // LE Read Remote Features
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                var evt: [12]u8 = @splat(0);
                evt[0] = 0x04; // LE Read Remote Features Complete
                if (params.len >= 2) @memcpy(evt[2..4], params[0..2]);
                evt[4] = 0x01; // LE Encryption, as the controller itself offers
                self.sendEvent(EVT_LE_META, &evt);
                return;
            },
            0x2019 => { // LE Start Encryption, with the key the two agreed on
                self.sendCommandStatus(opcode, STATUS_SUCCESS);
                if (params.len >= 2) {
                    const handle = std.mem.readInt(u16, params[0..2], .little);
                    var evt: [4]u8 = .{ STATUS_SUCCESS, params[0], params[1], 0x01 };
                    const l = self.linkByHandle(handle);
                    if (l) |link| {
                        link.encrypted = true;
                    } else {
                        evt[0] = STATUS_NO_CONNECTION;
                        evt[3] = 0x00;
                    }
                    self.sendEvent(EVT_ENCRYPTION_CHANGE, &evt);
                    // The keys follow the encryption, over the link itself.
                    if (l) |link| self.distributeLeKeys(link);
                }
                return;
            },
            0x2002 => 3, // LE Read Buffer Size: 0 -> shares the ACL buffers
            0x2003 => blk: { // LE Read Local Supported Features: LE Encryption
                ret[0] = 0x01;
                break :blk 8;
            },
            0x2007 => blk: { // LE Read Advertising Channel TX Power
                ret[0] = 8;
                break :blk 1;
            },
            0x200f => blk: { // LE Read Filter Accept List Size
                ret[0] = 8;
                break :blk 1;
            },
            0x2018 => blk: { // LE Rand
                std.mem.writeInt(u64, ret[0..8], self.nextRandom(), .little);
                break :blk 8;
            },
            0x201c => blk: { // LE Read Supported States
                ret[0..8].* = .{ 0xff, 0xff, 0xff, 0xff, 0xff, 0x03, 0x00, 0x00 };
                break :blk 8;
            },

            // Broadcom vendor commands (`btbcm` / `hci_bcm`)
            0xfc01 => blk: { // Write BD_ADDR
                if (params.len >= 6) @memcpy(&self.bd_addr, params[0..6]);
                break :blk 0;
            },
            0xfc18, 0xfc1c, 0xfc1e, 0xfc27, 0xfc45 => 0, // UART baud rate, SCO/PCM routing, sleep mode, UART clock
            0xfc2e, 0xfc4c, 0xfc4e => 0, // PatchRAM: Download Minidriver, Write RAM, Launch RAM
            0xfc6e => 8, // Read Controller Features
            0xfc79 => blk: { // Read Verbose Config Version Info: chip_id, target_id, build_base, build_num
                ret[0] = switch (self.chip) {
                    .bcm43430a1 => 0x50,
                    .bcm4345c0 => 0x60,
                };
                ret[1] = 0xff;
                std.mem.writeInt(u16, ret[2..4], 0x0000, .little);
                std.mem.writeInt(u16, ret[4..6], 0x0186, .little);
                break :blk 6;
            },

            else => {
                std.debug.print("fauxpi: bluetooth: unsupported HCI command 0x{x:0>4}\n", .{opcode});
                self.sendCommandComplete(opcode, STATUS_UNKNOWN_COMMAND, &.{});
                return;
            },
        };
        self.sendCommandComplete(opcode, STATUS_SUCCESS, ret[0..len]);
    }
};

test "Bluetooth controller answers HCI commands over H4" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };

    // HCI_Reset
    for ([_]u8{ 0x01, 0x03, 0x0c, 0x00 }) |b| bt.hostWrite(b);
    var evt: [300]u8 = undefined;
    var n: usize = 0;
    while (bt.popOut()) |b| : (n += 1) evt[n] = b;
    try std.testing.expectEqualSlices(u8, &.{ 0x04, 0x0e, 0x04, 0x01, 0x03, 0x0c, 0x00 }, evt[0..n]);

    // Read BD_ADDR
    for ([_]u8{ 0x01, 0x09, 0x10, 0x00 }) |b| bt.hostWrite(b);
    n = 0;
    while (bt.popOut()) |b| : (n += 1) evt[n] = b;
    try std.testing.expectEqualSlices(u8, &.{ 0x04, 0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 }, evt[0..n]);

    // Read Local Version: BCM43430A1 LMP subversion
    for ([_]u8{ 0x01, 0x01, 0x10, 0x00 }) |b| bt.hostWrite(b);
    n = 0;
    while (bt.popOut()) |b| : (n += 1) evt[n] = b;
    try std.testing.expectEqual(@as(usize, 15), n);
    try std.testing.expectEqual(@as(u16, 0x2209), std.mem.readInt(u16, evt[13..15], .little));

    // ACL data is ignored, and the following command is still parsed
    for ([_]u8{ 0x02, 0x01, 0x00, 0x02, 0x00, 0xaa, 0xbb, 0x01, 0x14, 0x0c, 0x00 }) |b| bt.hostWrite(b);
    n = 0;
    while (bt.popOut()) |b| : (n += 1) evt[n] = b;
    try std.testing.expectEqual(@as(usize, 3 + 4 + 248), n);

    // Inquiry: Command Status followed by Inquiry Complete
    for ([_]u8{ 0x01, 0x01, 0x04, 0x05, 0x33, 0x8b, 0x9e, 0x08, 0x00 }) |b| bt.hostWrite(b);
    n = 0;
    while (bt.popOut()) |b| : (n += 1) evt[n] = b;
    try std.testing.expectEqualSlices(u8, &.{ 0x04, 0x0f, 0x04, 0x00, 0x01, 0x01, 0x04, 0x04, 0x01, 0x01, 0x00 }, evt[0..n]);
}

/// Reads every event the controller has for the host, as whole H4 packets.
fn drain(bt: *Controller, buf: []u8) []u8 {
    var n: usize = 0;
    while (bt.popOut()) |b| : (n += 1) buf[n] = b;
    return buf[0..n];
}

/// Walks `bytes` as H4 event packets, calling `f` with each event's code and parameters.
fn forEachEvent(bytes: []const u8, ctx: anytype, f: *const fn (@TypeOf(ctx), u8, []const u8) void) !void {
    var i: usize = 0;
    while (i < bytes.len) {
        try std.testing.expectEqual(@as(u8, 0x04), bytes[i]);
        const len = bytes[i + 2];
        f(ctx, bytes[i + 1], bytes[i + 3 ..][0..len]);
        i += 3 + @as(usize, len);
    }
    try std.testing.expectEqual(bytes.len, i);
}

test "an inquiry finds the classic devices in range, and not the LE ones" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    inline for (.{ .bt_mouse, .ble_mouse, .bt_keyboard }) |k| {
        try std.testing.expect(bt.addPeer(.{ .kind = k, .addr = bt_peer.addressFor(bt.bd_addr, k) }));
    }
    var buf: [2048]u8 = undefined;

    // Extended inquiry results, as the kernel asks for when the controller offers them
    for ([_]u8{ 0x01, 0x45, 0x0c, 0x01, 0x02 }) |b| bt.hostWrite(b);
    _ = drain(&bt, &buf);
    for ([_]u8{ 0x01, 0x01, 0x04, 0x05, 0x33, 0x8b, 0x9e, 0x08, 0x00 }) |b| bt.hostWrite(b);

    const Seen = struct {
        results: usize = 0,
        complete: bool = false,
        names: [4][]const u8 = undefined,
        fn note(self: *@This(), code: u8, params: []const u8) void {
            switch (code) {
                0x2f => {
                    // Num_Responses, BD_ADDR, PSRM, reserved, CoD, clock offset, RSSI, EIR
                    self.names[self.results] = params[17..][0 .. params[15] - 1];
                    self.results += 1;
                },
                0x01 => self.complete = true,
                else => {},
            }
        }
    };
    var seen: Seen = .{};
    try forEachEvent(drain(&bt, &buf), &seen, &Seen.note);
    try std.testing.expectEqual(@as(usize, 2), seen.results);
    try std.testing.expect(seen.complete);
    try std.testing.expectEqualStrings("Bluetooth Mouse", seen.names[0]);
    try std.testing.expectEqualStrings("Bluetooth Keyboard", seen.names[1]);
}

test "a remote name request names a device in range, and times out on one that is not" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    const addr = bt_peer.addressFor(bt.bd_addr, .bt_keyboard);
    try std.testing.expect(bt.addPeer(.{ .kind = .bt_keyboard, .addr = addr }));
    var buf: [2048]u8 = undefined;

    var cmd: [14]u8 = .{ 0x01, 0x19, 0x04, 0x0a } ++ @as([6]u8, addr) ++ [_]u8{ 1, 0, 0, 0 };
    for (cmd) |b| bt.hostWrite(b);
    var out = drain(&bt, &buf);
    // Command Status, then the name
    try std.testing.expectEqual(@as(u8, 0x0f), out[1]);
    const evt = out[7..];
    try std.testing.expectEqual(@as(u8, 0x07), evt[1]);
    try std.testing.expectEqual(@as(u8, 0x00), evt[3]); // success
    try std.testing.expectEqualSlices(u8, &addr, evt[4..10]);
    try std.testing.expectEqualStrings("Bluetooth Keyboard", evt[10..][0..18]);

    // Nothing is at the address next door
    cmd[4] +%= 1;
    for (cmd) |b| bt.hostWrite(b);
    out = drain(&bt, &buf);
    try std.testing.expectEqual(@as(u8, 0x04), out[7 + 3]); // page timeout
}

/// Sends one HCI command, with its parameters, as the host would.
fn command(bt: *Controller, opcode: u16, params: []const u8) void {
    var hdr: [4]u8 = .{ 0x01, 0, 0, @intCast(params.len) };
    std.mem.writeInt(u16, hdr[1..3], opcode, .little);
    for (hdr) |b| bt.hostWrite(b);
    for (params) |b| bt.hostWrite(b);
}

/// How long the H4 packet at the front of `bytes` is, with its header.
fn packetLen(bytes: []const u8) usize {
    return switch (bytes[0]) {
        0x02 => 5 + @as(usize, std.mem.readInt(u16, bytes[3..5], .little)),
        0x03 => 4 + @as(usize, bytes[3]),
        else => 3 + @as(usize, bytes[2]),
    };
}

/// The parameters of the first `code` event among `bytes`, if it is there. What else the
/// controller sent, such as data over a link, is stepped over.
fn eventIn(bytes: []const u8, code: u8) ?[]const u8 {
    var i: usize = 0;
    while (i + 3 <= bytes.len) : (i += packetLen(bytes[i..])) {
        if (bytes[i] == 0x04 and bytes[i + 1] == code) return bytes[i + 3 ..][0..bytes[i + 2]];
    }
    return null;
}

/// Brings up a classic link to the `kind` of device and pairs with it, as BlueZ does, with
/// the host saying it can show a number and answer yes or no. Returns the link key the two
/// ended up sharing.
fn pairClassic(bt: *Controller, kind: bt_peer.Kind, buf: []u8) ![16]u8 {
    const addr = bt_peer.addressFor(bt.bd_addr, kind);
    try std.testing.expect(bt.addPeer(.{ .kind = kind, .addr = addr }));

    command(bt, 0x0405, &(addr ++ [_]u8{ 0x18, 0xcc, 0x01, 0x00, 0x00, 0x01 }));
    const conn = eventIn(drain(bt, buf), 0x03) orelse return error.NoConnection;
    try std.testing.expectEqual(@as(u8, 0x00), conn[0]);
    const handle = std.mem.readInt(u16, conn[1..3], .little);

    // Authentication: the host has no key from last time, so the two pair
    command(bt, 0x0411, &std.mem.toBytes(handle));
    const key_req = eventIn(drain(bt, buf), 0x17) orelse return error.NoLinkKeyRequest;
    try std.testing.expectEqualSlices(u8, &addr, key_req);
    command(bt, 0x040c, &addr);
    var out = drain(bt, buf);
    _ = eventIn(out, 0x31) orelse return error.NoIoCapabilityRequest;

    // The host can show a number and be answered yes or no
    command(bt, 0x042b, &(addr ++ [_]u8{ bt_peer.io_display_yes_no, 0x00, 0x03 }));
    out = drain(bt, buf);
    const resp = eventIn(out, 0x32) orelse return error.NoIoCapabilityResponse;
    try std.testing.expectEqual(kind.form().ioCapability(), resp[6]);

    // Either it is asked to confirm, or it is shown a passkey to type on the device
    if (eventIn(out, 0x33)) |_| {
        command(bt, 0x042c, &addr);
        out = drain(bt, buf);
    } else {
        _ = eventIn(out, 0x3b) orelse return error.NoUserInteraction;
    }

    const pairing_done = eventIn(out, 0x36) orelse return error.NoPairingComplete;
    try std.testing.expectEqual(@as(u8, 0x00), pairing_done[0]);
    const note = eventIn(out, 0x18) orelse return error.NoLinkKey;
    const auth_done = eventIn(out, 0x06) orelse return error.NoAuthComplete;
    try std.testing.expectEqual(@as(u8, 0x00), auth_done[0]);

    // And the link is encrypted with it
    command(bt, 0x0413, &(std.mem.toBytes(handle) ++ [_]u8{0x01}));
    const enc = eventIn(drain(bt, buf), 0x08) orelse return error.NoEncryptionChange;
    try std.testing.expectEqual(@as(u8, 0x00), enc[0]);
    try std.testing.expectEqual(@as(u8, 0x01), enc[3]);
    try std.testing.expect(bt.linkByHandle(handle).?.encrypted);

    return note[6..22].*;
}

test "a classic mouse pairs just-works, since it can show nothing" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    const key = try pairClassic(&bt, .bt_mouse, &buf);
    // A key that is not simply unset
    try std.testing.expect(!std.mem.allEqual(u8, &key, 0));

    // The host can then drop the link, and the controller forgets it
    const handle = bt.links[0].handle;
    command(&bt, 0x0406, &(std.mem.toBytes(handle) ++ [_]u8{0x13}));
    const gone = eventIn(drain(&bt, &buf), 0x05) orelse return error.NoDisconnection;
    try std.testing.expectEqual(@as(u8, 0x00), gone[0]);
    try std.testing.expectEqual(@as(usize, 0), bt.link_count);
}

test "a classic keyboard pairs by a passkey the host shows" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    const addr = bt_peer.addressFor(bt.bd_addr, .bt_keyboard);
    try std.testing.expect(bt.addPeer(.{ .kind = .bt_keyboard, .addr = addr }));

    command(&bt, 0x0405, &(addr ++ [_]u8{ 0x18, 0xcc, 0x01, 0x00, 0x00, 0x01 }));
    _ = drain(&bt, &buf);
    const handle = bt.links[0].handle;
    command(&bt, 0x0411, &std.mem.toBytes(handle));
    _ = drain(&bt, &buf);
    command(&bt, 0x040c, &addr);
    _ = drain(&bt, &buf);
    command(&bt, 0x042b, &(addr ++ [_]u8{ bt_peer.io_display_yes_no, 0x00, 0x03 }));
    const out = drain(&bt, &buf);

    // The host is told the six digits to type on the keyboard, and nothing is asked of it
    const shown = eventIn(out, 0x3b) orelse return error.NoPasskeyShown;
    try std.testing.expectEqualSlices(u8, &addr, shown[0..6]);
    try std.testing.expect(std.mem.readInt(u32, shown[6..10], .little) < 1_000_000);
    try std.testing.expect(eventIn(out, 0x33) == null);
    // The keyboard is typed on, so the two are paired with a key the user took part in
    try std.testing.expect(eventIn(out, 0x36) != null);
    try std.testing.expectEqual(@as(u8, 0x05), eventIn(out, 0x18).?[22]);
}

test "nothing answers a page to an address with no device at it" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [1024]u8 = undefined;
    // An LE device is on the other radio: it does not answer a page either
    const le = bt_peer.addressFor(bt.bd_addr, .ble_mouse);
    try std.testing.expect(bt.addPeer(.{ .kind = .ble_mouse, .addr = le }));
    for ([_][6]u8{ le, .{ 1, 2, 3, 4, 5, 6 } }) |addr| {
        command(&bt, 0x0405, &(addr ++ [_]u8{ 0x18, 0xcc, 0x01, 0x00, 0x00, 0x01 }));
        const conn = eventIn(drain(&bt, &buf), 0x03) orelse return error.NoConnection;
        try std.testing.expectEqual(@as(u8, 0x04), conn[0]); // page timeout
    }
    try std.testing.expectEqual(@as(usize, 0), bt.link_count);
}

/// Sends one L2CAP packet over `handle`, as the host would.
fn sendL2cap(bt: *Controller, handle: u16, cid: u16, payload: []const u8) void {
    var hdr: [9]u8 = undefined;
    hdr[0] = 0x02;
    std.mem.writeInt(u16, hdr[1..3], handle | (0x02 << 12), .little);
    std.mem.writeInt(u16, hdr[3..5], @intCast(4 + payload.len), .little);
    std.mem.writeInt(u16, hdr[5..7], @intCast(payload.len), .little);
    std.mem.writeInt(u16, hdr[7..9], cid, .little);
    for (hdr) |b| bt.hostWrite(b);
    for (payload) |b| bt.hostWrite(b);
}

/// The payload of the first L2CAP packet on `cid` among `bytes`, if it is there.
fn l2capIn(bytes: []const u8, cid: u16) ?[]const u8 {
    var i: usize = 0;
    while (i + 3 <= bytes.len) : (i += packetLen(bytes[i..])) {
        if (bytes[i] != 0x02) continue;
        const packet = bytes[i + 5 ..][0 .. packetLen(bytes[i..]) - 5];
        if (std.mem.readInt(u16, packet[2..4], .little) == cid) return packet[4..];
    }
    return null;
}

test "a paired device answers service discovery with no services at all" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    _ = try pairClassic(&bt, .bt_mouse, &buf);
    const handle = bt.links[0].handle;

    // What the host asks before it opens anything: the device has no extended features
    sendL2cap(&bt, handle, 1, &.{ 0x0a, 0x01, 0x02, 0x00, 0x02, 0x00 });
    var out = drain(&bt, &buf);
    var sig = l2capIn(out, 1) orelse return error.NoInformationResponse;
    try std.testing.expectEqual(@as(u8, 0x0b), sig[0]);
    try std.testing.expectEqual(@as(u16, 0), std.mem.readInt(u16, sig[6..8], .little)); // Success
    try std.testing.expectEqual(@as(u32, 0), std.mem.readInt(u32, sig[8..12], .little));
    // And the host's packet is accounted for, so it can send the next one
    try std.testing.expect(eventIn(out, 0x13) != null);

    // Opening the discovery channel
    sendL2cap(&bt, handle, 1, &.{ 0x02, 0x02, 0x04, 0x00, 0x01, 0x00, 0x40, 0x00 });
    out = drain(&bt, &buf);
    sig = l2capIn(out, 1) orelse return error.NoConnectionResponse;
    try std.testing.expectEqual(@as(u8, 0x03), sig[0]);
    const dcid = std.mem.readInt(u16, sig[4..6], .little);
    try std.testing.expectEqual(@as(u16, 0), std.mem.readInt(u16, sig[8..10], .little)); // Success
    try std.testing.expect(dcid >= 0x0040);

    // Configuring it: agreed to, and the device asks for nothing back
    var cfg: [8]u8 = .{ 0x04, 0x03, 0x04, 0x00, 0, 0, 0x00, 0x00 };
    std.mem.writeInt(u16, cfg[4..6], dcid, .little);
    sendL2cap(&bt, handle, 1, &cfg);
    out = drain(&bt, &buf);
    sig = l2capIn(out, 1) orelse return error.NoConfigurationResponse;
    try std.testing.expectEqual(@as(u8, 0x05), sig[0]);
    try std.testing.expectEqual(@as(u16, 0), std.mem.readInt(u16, sig[8..10], .little));

    // Asking it what it offers: a well-formed answer holding nothing
    const search = [_]u8{ 0x06, 0x00, 0x01, 0x00, 0x0f, 0x35, 0x03, 0x19, 0x11, 0x24, 0xff, 0xff, 0x35, 0x05, 0x0a, 0x00, 0x00, 0xff, 0xff, 0x00 };
    sendL2cap(&bt, handle, dcid, &search);
    out = drain(&bt, &buf);
    const sdp = l2capIn(out, 0x0040) orelse return error.NoSdpResponse;
    try std.testing.expectEqual(@as(u8, 0x07), sdp[0]); // Service Search Attribute Response
    try std.testing.expectEqual(@as(u16, 0x0001), std.mem.readInt(u16, sdp[1..3], .big)); // Its transaction
    try std.testing.expectEqual(@as(u16, 2), std.mem.readInt(u16, sdp[5..7], .big)); // Byte count
    try std.testing.expectEqualSlices(u8, &.{ 0x35, 0x00 }, sdp[7..9]); // An empty sequence
    try std.testing.expectEqual(@as(u8, 0), sdp[9]); // Nothing to continue

    // Closing it again
    var close: [8]u8 = .{ 0x06, 0x05, 0x04, 0x00, 0, 0, 0x40, 0x00 };
    std.mem.writeInt(u16, close[4..6], dcid, .little);
    sendL2cap(&bt, handle, 1, &close);
    sig = l2capIn(drain(&bt, &buf), 1) orelse return error.NoDisconnectionResponse;
    try std.testing.expectEqual(@as(u8, 0x07), sig[0]);
    try std.testing.expectEqual(@as(usize, 0), bt.peers[0].channel_count);
}

test "a device offers nothing on any channel but discovery" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    _ = try pairClassic(&bt, .bt_keyboard, &buf);
    const handle = bt.links[0].handle;
    // The HID control and interrupt channels, which is how a keyboard would carry its keys
    for ([_]u8{ 0x11, 0x13 }) |psm| {
        sendL2cap(&bt, handle, 1, &.{ 0x02, 0x07, 0x04, 0x00, psm, 0x00, 0x41, 0x00 });
        const sig = l2capIn(drain(&bt, &buf), 1) orelse return error.NoConnectionResponse;
        try std.testing.expectEqual(@as(u8, 0x03), sig[0]);
        try std.testing.expectEqual(@as(u16, 2), std.mem.readInt(u16, sig[8..10], .little)); // Refused
    }
    try std.testing.expectEqual(@as(usize, 0), bt.peers[0].channel_count);
}

test "an LE scan hears the LE devices advertising, and not the classic ones" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    inline for (.{ .ble_keyboard, .bt_keyboard }) |k| {
        try std.testing.expect(bt.addPeer(.{ .kind = k, .addr = bt_peer.addressFor(bt.bd_addr, k) }));
    }
    var buf: [2048]u8 = undefined;

    command(&bt, 0x200c, &.{ 0x01, 0x01 }); // Scan on, filtering repeats
    const out = drain(&bt, &buf);
    const meta = eventIn(out, 0x3e) orelse return error.NoAdvertisingReport;
    try std.testing.expectEqual(@as(u8, 0x02), meta[0]); // LE Advertising Report
    try std.testing.expectEqual(@as(u8, 1), meta[1]); // One device
    try std.testing.expectEqualSlices(u8, &bt_peer.addressFor(bt.bd_addr, .ble_keyboard), meta[4..10]);
    const ad = meta[11..][0..meta[10]];
    try std.testing.expect(std.mem.indexOf(u8, ad, "Bluetooth LE Keyboard") != null);

    // Only the one: the classic keyboard is on the other radio, and is not advertising
    var reports: usize = 0;
    var i: usize = 0;
    while (i + 3 <= out.len) : (i += packetLen(out[i..])) {
        if (out[i] == 0x04 and out[i + 1] == 0x3e) reports += 1;
    }
    try std.testing.expectEqual(@as(usize, 1), reports);
}

/// Connects to the `kind` of LE device and pairs with it, as BlueZ does.
fn pairLe(bt: *Controller, kind: bt_peer.Kind, buf: []u8) !u16 {
    const addr = bt_peer.addressFor(bt.bd_addr, kind);
    try std.testing.expect(bt.addPeer(.{ .kind = kind, .addr = addr }));

    const create = [_]u8{ 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 } ++ addr ++
        [_]u8{ 0x00, 0x18, 0x00, 0x28, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x00, 0x00 };
    command(bt, 0x200d, &create);
    const meta = eventIn(drain(bt, buf), 0x3e) orelse return error.NoConnection;
    try std.testing.expectEqual(@as(u8, 0x01), meta[0]); // LE Connection Complete
    try std.testing.expectEqual(@as(u8, 0x00), meta[1]); // Success
    const handle = std.mem.readInt(u16, meta[2..4], .little);

    // Pairing Request: bonding, no man-in-the-middle protection, keys both ways
    const preq = [_]u8{ 0x01, bt_peer.io_display_yes_no, 0x00, 0x01, 0x10, 0x03, 0x03 };
    sendL2cap(bt, handle, bt_peer.cid_smp, &preq);
    // Copied out: what comes next is read into the same buffer.
    const pres: [7]u8 = (l2capIn(drain(bt, buf), bt_peer.cid_smp) orelse return error.NoPairingResponse)[0..7].*;
    try std.testing.expectEqual(@as(u8, 0x02), pres[0]);
    try std.testing.expectEqual(bt_peer.io_no_input_no_output, pres[1]);

    // The host commits to its random, and the device answers with its own commitment
    const host_rand: [16]u8 = .{ 9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2, 3, 4, 5, 6 };
    const tk: [16]u8 = @splat(0);
    const host_confirm = bt_peer.smp.c1(tk, host_rand, preq, pres, 0x00, bt.bd_addr, 0x00, addr);
    sendL2cap(bt, handle, bt_peer.cid_smp, &(.{0x03} ++ host_confirm));
    const confirm: [17]u8 = (l2capIn(drain(bt, buf), bt_peer.cid_smp) orelse return error.NoConfirm)[0..17].*;
    try std.testing.expectEqual(@as(u8, 0x03), confirm[0]);

    // Then the randoms themselves, and the device's confirm has to hold up
    sendL2cap(bt, handle, bt_peer.cid_smp, &(.{0x04} ++ host_rand));
    const random = l2capIn(drain(bt, buf), bt_peer.cid_smp) orelse return error.NoRandom;
    try std.testing.expectEqual(@as(u8, 0x04), random[0]);
    const peer_rand: [16]u8 = random[1..17].*;
    const expect_confirm = bt_peer.smp.c1(tk, peer_rand, preq, pres, 0x00, bt.bd_addr, 0x00, addr);
    try std.testing.expectEqualSlices(u8, &expect_confirm, confirm[1..17]);
    return handle;
}

test "an LE device pairs, and hands over its keys once the link is encrypted" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    const handle = try pairLe(&bt, .ble_mouse, &buf);

    // The host starts the encryption with the key the two worked out
    // The handle, the random and key-identifier the host picked, and the key itself
    const start = std.mem.toBytes(handle) ++ @as([10]u8, @splat(0)) ++ @as([16]u8, @splat(0xaa));
    command(&bt, 0x2019, &start);
    const out = drain(&bt, &buf);
    const enc = eventIn(out, 0x08) orelse return error.NoEncryptionChange;
    try std.testing.expectEqual(@as(u8, 0x00), enc[0]);
    try std.testing.expectEqual(@as(u8, 0x01), enc[3]);
    try std.testing.expect(bt.linkByHandle(handle).?.encrypted);

    // And its keys follow, over the link, so the host can take it up again later
    const ltk = l2capIn(out, bt_peer.cid_smp) orelse return error.NoKeys;
    try std.testing.expectEqual(@as(u8, 0x06), ltk[0]); // Encryption Information
    var codes: [8]u8 = @splat(0);
    var n: usize = 0;
    var i: usize = 0;
    while (i + 3 <= out.len) : (i += packetLen(out[i..])) {
        if (out[i] != 0x02) continue;
        codes[n] = out[i + 9];
        n += 1;
    }
    // The key itself, which key it is, the identity and the address it belongs to
    try std.testing.expectEqualSlices(u8, &.{ 0x06, 0x07, 0x08, 0x09 }, codes[0..n]);
}

test "a device whose pairing button is not held turns a host's pairing down" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;

    // A classic one: the host connects to it and asks to pair, and gets no further
    const addr = bt_peer.addressFor(bt.bd_addr, .bt_mouse);
    try std.testing.expect(bt.addPeer(.{ .kind = .bt_mouse, .addr = addr, .pairing = false }));
    command(&bt, 0x0405, &(addr ++ [_]u8{ 0x18, 0xcc, 0x01, 0x00, 0x00, 0x01 }));
    const conn = eventIn(drain(&bt, &buf), 0x03) orelse return error.NoConnection;
    try std.testing.expectEqual(@as(u8, 0x00), conn[0]); // It is still there to connect to
    const handle = std.mem.readInt(u16, conn[1..3], .little);
    command(&bt, 0x0411, &std.mem.toBytes(handle));
    _ = eventIn(drain(&bt, &buf), 0x17) orelse return error.NoLinkKeyRequest;
    command(&bt, 0x040c, &addr);
    const out = drain(&bt, &buf);
    // Nothing is asked of the user, and the pairing ends as not allowed, with no key
    try std.testing.expect(eventIn(out, 0x31) == null); // No IO Capability Request
    const done = eventIn(out, 0x36) orelse return error.NoPairingComplete;
    try std.testing.expectEqual(@as(u8, 0x18), done[0]); // Pairing Not Allowed
    try std.testing.expect(eventIn(out, 0x18) == null); // No Link Key Notification
    const auth = eventIn(out, 0x06) orelse return error.NoAuthComplete;
    try std.testing.expectEqual(@as(u8, 0x18), auth[0]);

    // An LE one turns its host's pairing request down over the link
    const le_addr = bt_peer.addressFor(bt.bd_addr, .ble_mouse);
    try std.testing.expect(bt.addPeer(.{ .kind = .ble_mouse, .addr = le_addr, .pairing = false }));
    const create = [_]u8{ 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 } ++ le_addr ++ @as([13]u8, @splat(0));
    command(&bt, 0x200d, &create);
    const meta = eventIn(drain(&bt, &buf), 0x3e) orelse return error.NoConnection;
    try std.testing.expectEqual(@as(u8, 0x00), meta[1]);
    const le_handle = std.mem.readInt(u16, meta[2..4], .little);
    sendL2cap(&bt, le_handle, bt_peer.cid_smp, &.{ 0x01, bt_peer.io_display_yes_no, 0x00, 0x01, 0x10, 0x03, 0x03 });
    const answer = l2capIn(drain(&bt, &buf), bt_peer.cid_smp) orelse return error.NoAnswer;
    try std.testing.expectEqual(bt_peer.smp.code_pairing_failed, answer[0]);

    // Held down, the same device pairs
    bt.peers[1].pairing = true;
    sendL2cap(&bt, le_handle, bt_peer.cid_smp, &.{ 0x01, bt_peer.io_display_yes_no, 0x00, 0x01, 0x10, 0x03, 0x03 });
    const resp = l2capIn(drain(&bt, &buf), bt_peer.cid_smp) orelse return error.NoPairingResponse;
    try std.testing.expectEqual(bt_peer.smp.code_pairing_response, resp[0]);
}

test "a pairing whose confirm does not hold up is turned down" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    var buf: [4096]u8 = undefined;
    const addr = bt_peer.addressFor(bt.bd_addr, .ble_keyboard);
    try std.testing.expect(bt.addPeer(.{ .kind = .ble_keyboard, .addr = addr }));
    const create = [_]u8{ 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 } ++ addr ++ @as([13]u8, @splat(0));
    command(&bt, 0x200d, &create);
    const handle = std.mem.readInt(u16, (eventIn(drain(&bt, &buf), 0x3e) orelse unreachable)[2..4], .little);

    sendL2cap(&bt, handle, bt_peer.cid_smp, &.{ 0x01, 0x03, 0x00, 0x01, 0x10, 0x03, 0x03 });
    _ = drain(&bt, &buf);
    sendL2cap(&bt, handle, bt_peer.cid_smp, &(.{0x03} ++ @as([16]u8, @splat(0x11))));
    _ = drain(&bt, &buf);
    // A random that does not go with the confirm the host committed to
    sendL2cap(&bt, handle, bt_peer.cid_smp, &(.{0x04} ++ @as([16]u8, @splat(0x22))));
    const failed = l2capIn(drain(&bt, &buf), bt_peer.cid_smp) orelse return error.NoFailure;
    try std.testing.expectEqualSlices(u8, &.{ 0x05, 0x04 }, failed); // Confirm value failed
}

test "advertising is reported only once the scan is on, and after the command is answered" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    try std.testing.expect(bt.addPeer(.{ .kind = .ble_mouse, .addr = bt_peer.addressFor(bt.bd_addr, .ble_mouse) }));
    var buf: [2048]u8 = undefined;

    command(&bt, 0x200c, &.{ 0x01, 0x01 });
    const out = drain(&bt, &buf);
    // The Command Complete comes first; the report follows it
    try std.testing.expectEqual(@as(u8, 0x0e), out[1]);
    const after = out[packetLen(out)..];
    try std.testing.expectEqual(@as(u8, 0x3e), after[1]);

    // Scanning already, nothing is heard again
    command(&bt, 0x200c, &.{ 0x01, 0x01 });
    try std.testing.expect(eventIn(drain(&bt, &buf), 0x3e) == null);

    // Off and on again, and it is
    command(&bt, 0x200c, &.{ 0x00, 0x01 });
    _ = drain(&bt, &buf);
    command(&bt, 0x200c, &.{ 0x01, 0x01 });
    try std.testing.expect(eventIn(drain(&bt, &buf), 0x3e) != null);
}

test "a command is answered before whatever the answer sets off" {
    var bt: Controller = .{ .enabled = true, .bd_addr = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 } };
    const addr = bt_peer.addressFor(bt.bd_addr, .bt_mouse);
    try std.testing.expect(bt.addPeer(.{ .kind = .bt_mouse, .addr = addr }));
    var buf: [2048]u8 = undefined;

    command(&bt, 0x0405, &(addr ++ [_]u8{ 0x18, 0xcc, 0x01, 0x00, 0x00, 0x01 }));
    const conn = eventIn(drain(&bt, &buf), 0x03) orelse return error.NoConnection;
    const handle = std.mem.readInt(u16, conn[1..3], .little);
    command(&bt, 0x0411, &std.mem.toBytes(handle));
    _ = drain(&bt, &buf);

    // The negative reply is answered before the device is asked what it can do
    command(&bt, 0x040c, &addr);
    var out = drain(&bt, &buf);
    try std.testing.expectEqual(@as(u8, 0x0e), out[1]);
    try std.testing.expectEqual(@as(u8, 0x31), out[packetLen(out)..][1]);

    // And so is the host's own capability, before the device's answer to it
    command(&bt, 0x042b, &(addr ++ [_]u8{ bt_peer.io_display_yes_no, 0x00, 0x03 }));
    out = drain(&bt, &buf);
    try std.testing.expectEqual(@as(u8, 0x0e), out[1]);
    try std.testing.expectEqual(@as(u8, 0x32), out[packetLen(out)..][1]);
}
