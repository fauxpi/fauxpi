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

/// A device in range.
pub const Peer = struct {
    kind: Kind,
    /// Its address, least-significant octet first, as HCI carries it.
    addr: [6]u8,

    pub fn name(self: *const Peer) []const u8 {
        return self.kind.name();
    }

    pub fn form(self: *const Peer) Form {
        return self.kind.form();
    }

    pub fn transport(self: *const Peer) Transport {
        return self.kind.transport();
    }

    /// Whether an inquiry finds it: only a classic device answers one.
    pub fn answersInquiry(self: *const Peer) bool {
        return self.transport() == .bredr;
    }

    /// Whether an LE scan finds it: only an LE device advertises.
    pub fn advertises(self: *const Peer) bool {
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
