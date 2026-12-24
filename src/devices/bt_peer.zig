//! The Bluetooth devices in range of the board: a mouse and a keyboard, each in a BR/EDR
//! ("classic") and a Bluetooth LE version, as the two are different devices on the air.
//!
//! A classic one answers an inquiry and pairs with Secure Simple Pairing; an LE one
//! advertises and pairs with SMP. Neither carries any input: they hold no HID service, so a
//! guest finds them, pairs with them, and gets nothing from them afterwards.
//!
//! What is here is a peer's own side: what it is called, what it looks like to a scan, and
//! how it pairs. The controller (`bluetooth.zig`) holds the links themselves and moves
//! packets between a peer and the host.

const std = @import("std");

/// Which radio a device is on. The two are found in different ways, and pair in different
/// ways, so a device is one or the other and never both.
pub const Transport = enum {
    /// BR/EDR, "classic" Bluetooth: found by an inquiry.
    bredr,
    /// Bluetooth LE: found by its advertising.
    le,

    pub fn label(t: Transport) []const u8 {
        return switch (t) {
            .bredr => "Classic",
            .le => "LE",
        };
    }
};

/// What the device is.
pub const Form = enum {
    mouse,
    keyboard,

    /// Its class of device: a peripheral, pointing or keyboard (no service class, as it
    /// holds no service). Least-significant octet first, as HCI carries it.
    pub fn classOfDevice(f: Form) [3]u8 {
        return switch (f) {
            .mouse => .{ 0x80, 0x05, 0x00 },
            .keyboard => .{ 0x40, 0x05, 0x00 },
        };
    }

    /// Its GAP appearance, which a scan shows it by.
    pub fn appearance(f: Form) u16 {
        return switch (f) {
            .mouse => 0x03c2, // HID mouse
            .keyboard => 0x03c1, // HID keyboard
        };
    }

    /// What it can do about a passkey, which decides how it pairs: a mouse has no keys, so it
    /// pairs just-works; a keyboard can be typed on, so the host can show a passkey to type.
    pub fn ioCapability(f: Form) u8 {
        return switch (f) {
            .mouse => io_no_input_no_output,
            .keyboard => io_keyboard_only,
        };
    }
};

/// One of the devices that can be put in range: what it is, on which radio.
pub const Kind = enum {
    bt_mouse,
    bt_keyboard,
    ble_mouse,
    ble_keyboard,

    pub fn form(k: Kind) Form {
        return switch (k) {
            .bt_mouse, .ble_mouse => .mouse,
            .bt_keyboard, .ble_keyboard => .keyboard,
        };
    }

    pub fn transport(k: Kind) Transport {
        return switch (k) {
            .bt_mouse, .bt_keyboard => .bredr,
            .ble_mouse, .ble_keyboard => .le,
        };
    }

    /// Its name, which is also the name a scan shows it by.
    pub fn name(k: Kind) []const u8 {
        return switch (k) {
            .bt_mouse => "Bluetooth Mouse",
            .bt_keyboard => "Bluetooth Keyboard",
            .ble_mouse => "Bluetooth LE Mouse",
            .ble_keyboard => "Bluetooth LE Keyboard",
        };
    }

    pub fn about(k: Kind) []const u8 {
        return switch (k) {
            .bt_mouse, .bt_keyboard => "Pairs over classic Bluetooth",
            .ble_mouse, .ble_keyboard => "Pairs over Bluetooth LE",
        };
    }

    pub fn fromName(text: []const u8) ?Kind {
        inline for (comptime std.enums.values(Kind)) |k| {
            if (std.ascii.eqlIgnoreCase(text, @tagName(k))) return k;
        }
        return null;
    }
};

pub const io_display_only: u8 = 0x00;
pub const io_display_yes_no: u8 = 0x01;
pub const io_keyboard_only: u8 = 0x02;
pub const io_no_input_no_output: u8 = 0x03;

/// How a pair of IO capabilities pairs, by the Secure Simple Pairing mapping (the same one
/// LE's SMP uses).
pub const Method = enum {
    /// Neither side can show or take a passkey: nothing to compare.
    just_works,
    /// The host shows a passkey and the peer is typed on.
    passkey_shown_by_host,
    /// The peer shows a passkey and the host is typed on.
    passkey_shown_by_peer,
    /// Both can show it: the host confirms the two match.
    numeric_comparison,
};

/// How `host` and `peer` pair, by their IO capabilities.
pub fn methodFor(host: u8, peer: u8) Method {
    if (host == io_no_input_no_output or peer == io_no_input_no_output) return .just_works;
    if (peer == io_keyboard_only) {
        // The peer can be typed on: the host shows the passkey, unless it can only be typed
        // on too (then neither can show one, and it is just-works).
        return if (host == io_keyboard_only) .just_works else .passkey_shown_by_host;
    }
    // The peer can show a passkey.
    if (host == io_keyboard_only) return .passkey_shown_by_peer;
    if (host == io_display_only or peer == io_display_only) return .just_works;
    return .numeric_comparison;
}

/// An L2CAP channel the host has opened to a device.
pub const Channel = struct {
    /// The channel's ends: the device's, which the host sends to, and the host's.
    local_cid: u16,
    remote_cid: u16,
    psm: u16,
};

/// What a device answers an L2CAP packet with: a few packets of its own at most, each on
/// whichever channel it belongs to.
pub const Replies = struct {
    pub const max = 4;
    pub const max_len = 272;

    bytes: [max][max_len]u8 = undefined,
    len: [max]usize = @splat(0),
    cid: [max]u16 = @splat(0),
    n: usize = 0,

    pub fn add(self: *Replies, cid: u16, data: []const u8) void {
        if (self.n == max or data.len > max_len) return;
        @memcpy(self.bytes[self.n][0..data.len], data);
        self.len[self.n] = data.len;
        self.cid[self.n] = cid;
        self.n += 1;
    }

    pub fn get(self: *const Replies, i: usize) struct { cid: u16, data: []const u8 } {
        return .{ .cid = self.cid[i], .data = self.bytes[i][0..self.len[i]] };
    }
};

/// The channels every link has, whatever is opened over them.
pub const cid_signalling = 0x0001;
pub const cid_att = 0x0004;
pub const cid_le_signalling = 0x0005;
pub const cid_smp = 0x0006;

/// The Service Discovery Protocol, which a classic host asks a device what it offers over.
pub const psm_sdp = 0x0001;

/// A device in range.
pub const Peer = struct {
    pub const max_channels = 4;

    kind: Kind,
    /// Its address, least-significant octet first, as HCI carries it.
    addr: [6]u8,
    /// Whether its pairing button is held, in effect. A real mouse or keyboard lets itself be
    /// found and pairs with whoever asks only while it is; the rest of the time it is quietly
    /// waiting for the host it has already paired with to connect to it.
    pairing: bool = true,
    /// The L2CAP channels open to it.
    channels: [max_channels]Channel = undefined,
    channel_count: usize = 0,
    /// The next channel of its own it hands out. They start past the fixed ones.
    next_cid: u16 = 0x0040,

    pub fn name(self: *const Peer) []const u8 {
        return self.kind.name();
    }

    pub fn form(self: *const Peer) Form {
        return self.kind.form();
    }

    pub fn transport(self: *const Peer) Transport {
        return self.kind.transport();
    }

    /// What it says it can show and take while pairing.
    ///
    /// A classic device says what it really is: Secure Simple Pairing runs in the
    /// controller, so a passkey it shows is one the controller made and can tell the host
    /// about. LE is not like that: there the passkey is the host's own stack's, and it is
    /// never sent, so there is no way for a device at this end to learn it. An LE device
    /// therefore pairs just-works, whatever it is.
    pub fn pairingIoCapability(self: *const Peer) u8 {
        return switch (self.transport()) {
            .bredr => self.form().ioCapability(),
            .le => io_no_input_no_output,
        };
    }

    /// The address a `kind` of device is at, as `addressFor` works it out.
    pub const addressFor = @import("bt_peer.zig").addressFor;

    /// Whether an inquiry finds it: only a classic device answers one, and only while its
    /// pairing button is held.
    pub fn answersInquiry(self: *const Peer) bool {
        return self.pairing and self.transport() == .bredr;
    }

    /// Whether an LE scan finds it: only an LE device advertises, and only while its pairing
    /// button is held.
    pub fn advertises(self: *const Peer) bool {
        return self.pairing and self.transport() == .le;
    }

    /// Whether it pairs with a host that asks to: only while its pairing button is held. A
    /// host that has paired with it before does not ask again — it takes the link up with the
    /// key it kept — so this turns down the hosts it does not know, as a real device does.
    pub fn pairs(self: *const Peer) bool {
        return self.pairing;
    }

    /// Whether a connection to it gets through: one that is not letting itself be found is
    /// still there to be connected to by whoever knows where it is, as a mouse that has been
    /// paired once is.
    pub fn answersPage(self: *const Peer) bool {
        return self.transport() == .bredr;
    }

    pub fn answersLeConnection(self: *const Peer) bool {
        return self.transport() == .le;
    }

    /// Its extended inquiry response: its name and appearance, with no service behind them.
    /// Fills all 240 octets, as the event carries them whether or not they are used.
    pub fn eir(self: *const Peer, buf: *[240]u8) void {
        buf.* = @splat(0);
        var n: usize = 0;
        const nm = self.name();
        buf[n] = @intCast(1 + nm.len);
        buf[n + 1] = 0x09; // Complete local name
        @memcpy(buf[n + 2 ..][0..nm.len], nm);
        n += 2 + nm.len;
        buf[n] = 3;
        buf[n + 1] = 0x19; // Appearance
        std.mem.writeInt(u16, buf[n + 2 ..][0..2], self.form().appearance(), .little);
    }

    /// Forgets every channel: the link has gone.
    pub fn linkDropped(self: *Peer) void {
        self.channel_count = 0;
    }

    fn channelByLocal(self: *Peer, cid: u16) ?*Channel {
        for (self.channels[0..self.channel_count]) |*c| {
            if (c.local_cid == cid) return c;
        }
        return null;
    }

    fn closeChannel(self: *Peer, cid: u16) void {
        for (self.channels[0..self.channel_count], 0..) |c, i| {
            if (c.local_cid != cid) continue;
            for (i..self.channel_count - 1) |j| self.channels[j] = self.channels[j + 1];
            self.channel_count -= 1;
            return;
        }
    }

    /// Answers one L2CAP packet the host sent over a link to this device, on `cid`.
    pub fn handleL2cap(self: *Peer, cid: u16, data: []const u8, out: *Replies) void {
        switch (cid) {
            cid_signalling, cid_le_signalling => self.handleSignalling(cid, data, out),
            cid_att => self.handleAtt(data, out),
            else => if (self.channelByLocal(cid)) |c| {
                if (c.psm == psm_sdp) self.handleSdp(c.remote_cid, data, out);
            },
        }
    }

    /// The L2CAP signalling channel: opening, configuring and closing channels.
    fn handleSignalling(self: *Peer, cid: u16, data: []const u8, out: *Replies) void {
        var i: usize = 0;
        // A signalling packet can carry more than one command.
        while (i + 4 <= data.len) {
            const code = data[i];
            const id = data[i + 1];
            const len = std.mem.readInt(u16, data[i + 2 ..][0..2], .little);
            if (i + 4 + len > data.len) return;
            const body = data[i + 4 ..][0..len];
            i += 4 + len;
            self.handleSignallingCommand(cid, code, id, body, out);
        }
    }

    fn handleSignallingCommand(self: *Peer, cid: u16, code: u8, id: u8, body: []const u8, out: *Replies) void {
        var buf: [32]u8 = @splat(0);
        switch (code) {
            0x02 => { // Connection Request
                if (body.len < 4) return;
                const psm = std.mem.readInt(u16, body[0..2], .little);
                const scid = std.mem.readInt(u16, body[2..4], .little);
                // Only service discovery is answered: the device holds no other service, and
                // in particular no HID, so nothing it is paired with carries any input.
                const open = psm == psm_sdp and self.channel_count < max_channels;
                const dcid: u16 = if (open) blk: {
                    const c: Channel = .{ .local_cid = self.next_cid, .remote_cid = scid, .psm = psm };
                    self.next_cid += 1;
                    self.channels[self.channel_count] = c;
                    self.channel_count += 1;
                    break :blk c.local_cid;
                } else 0;
                std.mem.writeInt(u16, buf[4..6], dcid, .little);
                std.mem.writeInt(u16, buf[6..8], scid, .little);
                // 0 is success; 2 is that the device offers nothing on that PSM.
                std.mem.writeInt(u16, buf[8..10], if (open) 0 else 2, .little);
                out.add(cid, signalling(&buf, 0x03, id, 8));
            },
            0x04 => { // Configuration Request: whatever the host asks for is agreed to
                if (body.len < 4) return;
                const dcid = std.mem.readInt(u16, body[0..2], .little);
                const remote = if (self.channelByLocal(dcid)) |c| c.remote_cid else dcid;
                std.mem.writeInt(u16, buf[4..6], remote, .little);
                std.mem.writeInt(u16, buf[6..8], 0, .little); // No more to come
                std.mem.writeInt(u16, buf[8..10], 0, .little); // Success
                out.add(cid, signalling(&buf, 0x05, id, 8));
                // And the device asks for nothing of its own, which the host agrees to in turn
                var req: [12]u8 = @splat(0);
                std.mem.writeInt(u16, req[4..6], remote, .little);
                out.add(cid, signalling(&req, 0x04, id, 4));
            },
            0x06 => { // Disconnection Request
                if (body.len < 4) return;
                const dcid = std.mem.readInt(u16, body[0..2], .little);
                @memcpy(buf[4..8], body[0..4]);
                self.closeChannel(dcid);
                out.add(cid, signalling(&buf, 0x07, id, 4));
            },
            0x0a => { // Information Request
                if (body.len < 2) return;
                const kind_ = std.mem.readInt(u16, body[0..2], .little);
                std.mem.writeInt(u16, buf[4..6], kind_, .little);
                const len: usize = switch (kind_) {
                    1 => blk: { // Connectionless MTU
                        std.mem.writeInt(u16, buf[8..10], 672, .little);
                        break :blk 6;
                    },
                    2 => blk: { // Extended features: none of them
                        std.mem.writeInt(u32, buf[8..12], 0, .little);
                        break :blk 8;
                    },
                    3 => blk: { // Fixed channels: signalling alone
                        std.mem.writeInt(u64, buf[8..16], 0x02, .little);
                        break :blk 12;
                    },
                    else => blk: {
                        std.mem.writeInt(u16, buf[6..8], 1, .little); // Not supported
                        break :blk 4;
                    },
                };
                out.add(cid, signalling(&buf, 0x0b, id, len));
            },
            0x05, 0x0b, 0x01 => {}, // The host's answers to the device, and its rejections
            else => { // Command Reject: the device does not know the command
                std.mem.writeInt(u16, buf[4..6], 0, .little);
                out.add(cid, signalling(&buf, 0x01, id, 2));
            },
        }
    }

    /// Fills in an L2CAP signalling header over a body already in `buf`, and returns the
    /// packet.
    fn signalling(buf: []u8, code: u8, id: u8, body_len: usize) []const u8 {
        buf[0] = code;
        buf[1] = id;
        std.mem.writeInt(u16, buf[2..4], @intCast(body_len), .little);
        return buf[0 .. 4 + body_len];
    }

    /// Service discovery: the device holds no service, so every search finds nothing. That is
    /// what makes it a device a guest can pair with and get nothing from.
    fn handleSdp(self: *Peer, cid: u16, data: []const u8, out: *Replies) void {
        _ = self;
        if (data.len < 5) return;
        const pdu = data[0];
        const transaction = std.mem.readInt(u16, data[1..3], .big);
        var buf: [16]u8 = @splat(0);
        buf[1..3].* = @bitCast(std.mem.nativeToBig(u16, transaction));
        const len: usize = switch (pdu) {
            0x02 => blk: { // Service Search Request: no records match
                buf[0] = 0x03;
                std.mem.writeInt(u16, buf[5..7], 0, .big); // Total records
                std.mem.writeInt(u16, buf[7..9], 0, .big); // Records here
                buf[9] = 0; // No continuation
                break :blk 5;
            },
            0x04 => blk: { // Service Attribute Request: an empty attribute list
                buf[0] = 0x05;
                std.mem.writeInt(u16, buf[5..7], 2, .big); // Attribute list byte count
                buf[7] = 0x35; // A sequence...
                buf[8] = 0x00; // ...with nothing in it
                buf[9] = 0;
                break :blk 5;
            },
            0x06 => blk: { // Service Search Attribute Request: no lists at all
                buf[0] = 0x07;
                std.mem.writeInt(u16, buf[5..7], 2, .big);
                buf[7] = 0x35;
                buf[8] = 0x00;
                buf[9] = 0;
                break :blk 5;
            },
            else => blk: { // Error Response: an unsupported request
                buf[0] = 0x01;
                std.mem.writeInt(u16, buf[5..7], 0x0003, .big); // Invalid request syntax
                break :blk 2;
            },
        };
        std.mem.writeInt(u16, buf[3..5], @intCast(len), .big);
        out.add(cid, buf[0 .. 5 + len]);
    }

    /// The attribute protocol, over LE: the device's attribute table is empty, so a client
    /// discovers nothing on it. Its MTU is the one every LE device has to take.
    fn handleAtt(self: *Peer, data: []const u8, out: *Replies) void {
        _ = self;
        if (data.len < 1) return;
        const op = data[0];
        if (op == 0x02) { // Exchange MTU Request
            var resp: [3]u8 = .{ 0x03, 0, 0 };
            std.mem.writeInt(u16, resp[1..3], att_mtu, .little);
            out.add(cid_att, &resp);
            return;
        }
        // A command (the top bit set) is not answered at all; everything else finds nothing.
        if (op & 0x40 != 0 or op == 0x1b or op == 0x52 or op == 0xd2) return;
        var err: [5]u8 = .{ 0x01, op, 0, 0, 0x0a }; // Attribute not found
        if (data.len >= 3) @memcpy(err[2..4], data[1..3]);
        out.add(cid_att, &err);
    }

    pub const att_mtu = 23;

    /// Its advertising data, as an LE scan reports it. Returns what of `buf` it fills.
    pub fn advertisingData(self: *const Peer, buf: *[31]u8) []const u8 {
        var n: usize = 0;
        buf[n] = 2;
        buf[n + 1] = 0x01; // Flags: LE general discoverable, BR/EDR not supported
        buf[n + 2] = 0x06;
        n += 3;
        buf[n] = 3;
        buf[n + 1] = 0x19; // Appearance
        std.mem.writeInt(u16, buf[n + 2 ..][0..2], self.form().appearance(), .little);
        n += 4;
        const nm = self.name();
        // What is left of the 31 octets holds the name, shortened if it has to be.
        const room = buf.len - n - 2;
        const len = @min(nm.len, room);
        buf[n] = @intCast(1 + len);
        buf[n + 1] = if (len == nm.len) 0x09 else 0x08; // Complete or shortened local name
        @memcpy(buf[n + 2 ..][0..len], nm[0..len]);
        n += 2 + len;
        return buf[0..n];
    }
};

/// SMP, the pairing LE does over a link, and the two functions it is built on. Everything
/// here is least-significant octet first, as it goes over the air.
pub const smp = struct {
    pub const code_pairing_request = 0x01;
    pub const code_pairing_response = 0x02;
    pub const code_pairing_confirm = 0x03;
    pub const code_pairing_random = 0x04;
    pub const code_pairing_failed = 0x05;
    pub const code_encryption_information = 0x06;
    pub const code_master_identification = 0x07;
    pub const code_identity_information = 0x08;
    pub const code_identity_address_information = 0x09;
    pub const code_signing_information = 0x0a;

    pub const fail_confirm_failed = 0x04;
    pub const fail_pairing_not_supported = 0x05;

    /// Which keys a side hands over once the link is encrypted.
    pub const key_enc = 0x01;
    pub const key_id = 0x02;
    pub const key_sign = 0x04;

    /// AES-128 over one block, as SMP's `e`. What it works on is least-significant octet
    /// first and AES is the other way round, so each value is turned around on the way in
    /// and the result on the way out.
    pub fn e(key: [16]u8, data: [16]u8) [16]u8 {
        var k = key;
        var d = data;
        std.mem.reverse(u8, &k);
        std.mem.reverse(u8, &d);
        var out: [16]u8 = undefined;
        std.crypto.core.aes.Aes128.initEnc(k).encrypt(&out, &d);
        std.mem.reverse(u8, &out);
        return out;
    }

    /// SMP's `c1`: the confirm value a side sends before its random, which commits it to
    /// that random without giving it away.
    pub fn c1(
        k: [16]u8,
        r: [16]u8,
        preq: [7]u8,
        pres: [7]u8,
        iat: u8,
        ia: [6]u8,
        rat: u8,
        ra: [6]u8,
    ) [16]u8 {
        var p1: [16]u8 = undefined;
        p1[0] = iat;
        p1[1] = rat;
        @memcpy(p1[2..9], &preq);
        @memcpy(p1[9..16], &pres);
        var x: [16]u8 = undefined;
        for (&x, r, p1) |*o, a, b| o.* = a ^ b;

        var p2: [16]u8 = @splat(0);
        @memcpy(p2[0..6], &ra);
        @memcpy(p2[6..12], &ia);
        const first = e(k, x);
        for (&x, first, p2) |*o, a, b| o.* = a ^ b;
        return e(k, x);
    }

    /// SMP's `s1`: the key the two end up with, from the randoms they traded.
    pub fn s1(k: [16]u8, r1: [16]u8, r2: [16]u8) [16]u8 {
        var r: [16]u8 = undefined;
        @memcpy(r[0..8], r2[0..8]);
        @memcpy(r[8..16], r1[0..8]);
        return e(k, r);
    }
};

/// The address a `kind` of device is at: the board's own, made locally administered and given
/// an octet of its own, so each board's devices are its own and no two are alike.
pub fn addressFor(board_addr: [6]u8, kind: Kind) [6]u8 {
    var addr = board_addr;
    // The most-significant octet is last: its second bit marks a locally administered address,
    // and its first must be clear (a multicast address is not a device).
    addr[5] = (addr[5] | 0x02) & 0xfe;
    addr[0] = switch (kind) {
        .bt_mouse => 0xa1,
        .bt_keyboard => 0xa2,
        .ble_mouse => 0xa3,
        .ble_keyboard => 0xa4,
    };
    return addr;
}

test "a classic peer's inquiry response carries its name and appearance" {
    const p: Peer = .{ .kind = .bt_mouse, .addr = .{ 1, 2, 3, 4, 5, 6 } };
    var buf: [240]u8 = undefined;
    p.eir(&buf);
    try std.testing.expectEqual(@as(u8, 0x09), buf[1]);
    try std.testing.expectEqualSlices(u8, "Bluetooth Mouse", buf[2..17]);
    try std.testing.expectEqual(@as(u8, 0x19), buf[18]);
    try std.testing.expectEqual(@as(u16, 0x03c2), std.mem.readInt(u16, buf[19..21], .little));
}

test "an LE peer's advertising data fits the 31 octets a report carries" {
    for ([_]Kind{ .ble_mouse, .ble_keyboard }) |k| {
        const p: Peer = .{ .kind = k, .addr = .{ 1, 2, 3, 4, 5, 6 } };
        var buf: [31]u8 = undefined;
        const ad = p.advertisingData(&buf);
        try std.testing.expect(ad.len <= 31);
        // Every structure is {length, type, value}, and they fill the data exactly.
        var i: usize = 0;
        var saw_name = false;
        while (i < ad.len) {
            try std.testing.expect(ad[i] >= 1);
            if (ad[i + 1] == 0x09 or ad[i + 1] == 0x08) saw_name = true;
            i += 1 + ad[i];
        }
        try std.testing.expectEqual(ad.len, i);
        try std.testing.expect(saw_name);
        // Its flags say it is LE only.
        try std.testing.expectEqual(@as(u8, 0x06), ad[2]);
    }
}

test "each device is found on its own radio" {
    const classic: Peer = .{ .kind = .bt_keyboard, .addr = @splat(0) };
    const le: Peer = .{ .kind = .ble_keyboard, .addr = @splat(0) };
    try std.testing.expect(classic.answersInquiry() and !classic.advertises());
    try std.testing.expect(le.advertises() and !le.answersInquiry());
    // Both are the same kind of device, so they look alike to whoever finds them.
    try std.testing.expectEqual(classic.form().appearance(), le.form().appearance());
    try std.testing.expectEqual(classic.form().classOfDevice(), le.form().classOfDevice());
}

test "a device that is not letting itself be found is still there to be connected to" {
    var classic: Peer = .{ .kind = .bt_keyboard, .addr = @splat(0), .pairing = false };
    var le: Peer = .{ .kind = .ble_keyboard, .addr = @splat(0), .pairing = false };
    // Neither answers an inquiry or advertises, as a mouse whose pairing button is not held
    try std.testing.expect(!classic.answersInquiry() and !le.advertises());
    // Both answer a host that has paired with them before and knows where they are
    try std.testing.expect(classic.answersPage() and le.answersLeConnection());
    classic.pairing = true;
    le.pairing = true;
    try std.testing.expect(classic.answersInquiry() and le.advertises());
}

test "the pairing method follows the two sides' capabilities" {
    // A mouse shows and takes nothing, so it is always just-works.
    try std.testing.expectEqual(Method.just_works, methodFor(io_display_yes_no, io_no_input_no_output));
    // A keyboard is typed on, so a host that can show a passkey shows one.
    try std.testing.expectEqual(Method.passkey_shown_by_host, methodFor(io_display_yes_no, io_keyboard_only));
    try std.testing.expectEqual(Method.passkey_shown_by_host, methodFor(io_display_only, io_keyboard_only));
    // A host that can show nothing still pairs with it, with nothing to compare.
    try std.testing.expectEqual(Method.just_works, methodFor(io_no_input_no_output, io_keyboard_only));
}

test "peers are at locally administered addresses of their own" {
    const board: [6]u8 = .{ 0x57, 0x34, 0x12, 0xeb, 0x27, 0xb8 };
    var seen: [4][6]u8 = undefined;
    for (comptime std.enums.values(Kind), 0..) |k, i| {
        seen[i] = addressFor(board, k);
        // Locally administered, and not a multicast address.
        try std.testing.expectEqual(@as(u8, 0x02), seen[i][5] & 0x03);
        try std.testing.expect(!std.mem.eql(u8, &seen[i], &board));
        for (seen[0..i]) |earlier| try std.testing.expect(!std.mem.eql(u8, &earlier, &seen[i]));
    }
}

test "the confirm value matches the one in the specification" {
    // Bluetooth Core, Vol 3, Part H, D.2: the worked example for c1.
    const k: [16]u8 = @splat(0);
    const r: [16]u8 = .{
        0xe0, 0x2e, 0x70, 0xc6, 0x4e, 0x27, 0x88, 0x63,
        0x0e, 0x6f, 0xad, 0x56, 0x21, 0xd5, 0x83, 0x57,
    };
    const preq: [7]u8 = .{ 0x01, 0x01, 0x00, 0x00, 0x10, 0x07, 0x07 };
    const pres: [7]u8 = .{ 0x02, 0x03, 0x00, 0x00, 0x08, 0x00, 0x05 };
    const ia: [6]u8 = .{ 0xa6, 0xa5, 0xa4, 0xa3, 0xa2, 0xa1 };
    const ra: [6]u8 = .{ 0xb6, 0xb5, 0xb4, 0xb3, 0xb2, 0xb1 };
    const expected: [16]u8 = .{
        0x86, 0x3b, 0xf1, 0xbe, 0xc5, 0x4d, 0xa7, 0xd2,
        0xea, 0x88, 0x89, 0x87, 0xef, 0x3f, 0x1e, 0x1e,
    };
    try std.testing.expectEqual(expected, smp.c1(k, r, preq, pres, 0x01, ia, 0x00, ra));
}

test "the key from a pair of randoms matches the one in the specification" {
    // Bluetooth Core, Vol 3, Part H, D.3: the worked example for s1.
    const k: [16]u8 = @splat(0);
    const r1: [16]u8 = .{
        0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    const r2: [16]u8 = .{
        0x00, 0xff, 0xee, 0xdd, 0xcc, 0xbb, 0xaa, 0x99,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    const expected: [16]u8 = .{
        0x62, 0xa0, 0x6d, 0x79, 0xae, 0x16, 0x42, 0x5b,
        0x9b, 0xf4, 0xb0, 0xe8, 0xf0, 0xe1, 0x1f, 0x9a,
    };
    try std.testing.expectEqual(expected, smp.s1(k, r1, r2));
}

test "an LE device pairs just-works, whatever kind of device it is" {
    for ([_]Kind{ .ble_mouse, .ble_keyboard }) |k| {
        const p: Peer = .{ .kind = k, .addr = @splat(0) };
        try std.testing.expectEqual(io_no_input_no_output, p.pairingIoCapability());
        try std.testing.expectEqual(Method.just_works, methodFor(io_display_yes_no, p.pairingIoCapability()));
    }
    // A classic one says what it really is, and a keyboard is typed on.
    const kb: Peer = .{ .kind = .bt_keyboard, .addr = @splat(0) };
    try std.testing.expectEqual(io_keyboard_only, kb.pairingIoCapability());
}
