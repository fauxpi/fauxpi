//! The command language the board speaks, and the machine that answers it.
//!
//! The oracle used to be a script: it read a fixed list of GPU registers, printed them and sent
//! the printout home. That answers one question, and answering a second one means editing this
//! repository, rebuilding, writing a card and walking to the board. So the board holds no script
//! any more. It brings its link up, says where it is, and then does what it is told, one register
//! at a time, from whoever is driving it -- which is a machine with a compiler, a test suite and
//! somebody watching, none of which fit in a `kernel8.img`.
//!
//! What a command can do is deliberately the whole machine: any address may be read and any
//! address written, because the thing being investigated is the GPU, and reaching it means the
//! power manager, the async bridges, the V3D's own window and buffers in RAM that the GPU reads
//! through its own MMU. A protocol that allowed only "safe" addresses would be a protocol that
//! could not ask the question. The board can therefore be told to overwrite the image running it
//! or hang itself on a read that never returns; the cure for that is a power cycle, and the client
//! knowing what it is doing.
//!
//! The language is text, for one reason: when a board four metres away says nothing, the only
//! evidence is a packet capture, and a capture of text can be read. The encoding costs a few
//! microseconds per word and saves an afternoon.
//!
//!     fauxpi-cmd <seq>      a request, then one command per line:
//!       r <addr>              read a word
//!       w <addr> <value>      write a word
//!       b <addr> <hex...>     write bytes, for the buffers a control list needs
//!       d <usec>              wait, for the holds a reset needs
//!     fauxpi-rsp <seq>      the reply, one line per command in the order they were given,
//!                           then `end`; a command that could not be parsed stops the batch
//!                           with `err <line>`.
//!
//! Commands come in batches because order matters and datagrams are lost: powering a domain up is
//! a sequence of writes with waits between them, and half of one is worse than none. A batch is
//! one datagram, so it happens entirely or not at all, and the sequence number is echoed so a
//! client can tell a reply to the batch it sent from a reply to the batch it gave up on.
//!
//! Everything here is pure: addresses are read and written through the `Bus` it is handed, so the
//! parser, the formatter and the whole command set are tested on the host by `zig build test`
//! against a fake memory, without a boot and without a board.

const std = @import("std");

/// What the commands act on. The board passes the real thing; a test passes a map.
pub const Bus = struct {
    ctx: *anyopaque,
    read32: *const fn (ctx: *anyopaque, addr: u32) u32,
    write32: *const fn (ctx: *anyopaque, addr: u32, value: u32) void,
    delayUs: *const fn (ctx: *anyopaque, us: u32) void,
};

pub const request_prefix = "fauxpi-cmd ";
pub const reply_prefix = "fauxpi-rsp ";

fn isSpace(c: u8) bool {
    return c == ' ' or c == '\t' or c == '\r';
}

/// One token and what is left, which is all the lexing a line of three fields needs.
fn token(line: []const u8) struct { word: []const u8, rest: []const u8 } {
    var i: usize = 0;
    while (i < line.len and isSpace(line[i])) i += 1;
    const start = i;
    while (i < line.len and !isSpace(line[i])) i += 1;
    const end = i;
    while (i < line.len and isSpace(line[i])) i += 1;
    return .{ .word = line[start..end], .rest = line[i..] };
}

fn parseHex(text: []const u8) ?u32 {
    if (text.len == 0 or text.len > 8) return null;
    var out: u32 = 0;
    for (text) |c| {
        const digit: u32 = switch (c) {
            '0'...'9' => c - '0',
            'a'...'f' => c - 'a' + 10,
            'A'...'F' => c - 'A' + 10,
            else => return null,
        };
        out = (out << 4) | digit;
    }
    return out;
}

fn parseDec(text: []const u8) ?u32 {
    if (text.len == 0 or text.len > 9) return null;
    var out: u32 = 0;
    for (text) |c| {
        if (c < '0' or c > '9') return null;
        out = out * 10 + (c - '0');
    }
    return out;
}

/// A writer that stops at the end of its buffer rather than failing, because a reply that does not
/// fit is still worth sending as far as it goes: the client sees fewer lines than it asked for and
/// knows to ask for less.
const Out = struct {
    buf: []u8,
    len: usize = 0,

    fn str(self: *Out, text: []const u8) void {
        const n = @min(text.len, self.buf.len - self.len);
        @memcpy(self.buf[self.len..][0..n], text[0..n]);
        self.len += n;
    }

    fn byte(self: *Out, c: u8) void {
        if (self.len < self.buf.len) {
            self.buf[self.len] = c;
            self.len += 1;
        }
    }

    fn hex(self: *Out, value: u32, digits: usize) void {
        var i = digits;
        while (i > 0) {
            i -= 1;
            const nibble: u4 = @truncate(value >> @intCast(i * 4));
            self.byte("0123456789abcdef"[nibble]);
        }
    }

    fn dec(self: *Out, value: u32) void {
        var digits: [10]u8 = undefined;
        var n: usize = 0;
        var v = value;
        while (true) {
            digits[n] = '0' + @as(u8, @intCast(v % 10));
            n += 1;
            v /= 10;
            if (v == 0) break;
        }
        while (n > 0) {
            n -= 1;
            self.byte(digits[n]);
        }
    }
};

/// Whether a datagram is a request for this board at all. Everything arrives here, because the
/// board listens to broadcasts -- it has no way to know a client's address until one speaks -- so
/// a datagram that is not a command has to be recognised and dropped rather than parsed.
pub fn isRequest(datagram: []const u8) bool {
    return datagram.len >= request_prefix.len and
        std.mem.eql(u8, datagram[0..request_prefix.len], request_prefix);
}

/// Carries out one batch and writes the reply, returning how much of `out` it used. Returns zero
/// if the datagram was not a request, so the caller sends nothing.
pub fn handle(bus: Bus, datagram: []const u8, out: []u8) usize {
    if (!isRequest(datagram)) return 0;
    var reply: Out = .{ .buf = out };

    var lines = std.mem.splitScalar(u8, datagram, '\n');
    const header = lines.next() orelse return 0;
    const seq = token(header[request_prefix.len..]).word;

    reply.str(reply_prefix);
    reply.str(seq);
    reply.byte('\n');

    var line_number: u32 = 1;
    while (lines.next()) |raw| {
        line_number += 1;
        const first = token(raw);
        // A blank line is not an error: a client that ends its batch with a newline means nothing
        // by it, and failing there would make the protocol depend on how a string was built.
        if (first.word.len == 0) continue;
        if (first.word.len != 1 or !runOne(bus, first.word[0], first.rest, &reply)) {
            reply.str("err ");
            reply.dec(line_number);
            reply.byte('\n');
            break;
        }
    }

    reply.str("end\n");
    return reply.len;
}

/// One command. Returns whether it was understood; an unparseable one stops the batch, because the
/// commands after it were written expecting it to have happened.
fn runOne(bus: Bus, op: u8, args: []const u8, reply: *Out) bool {
    switch (op) {
        'r' => {
            const addr = parseHex(token(args).word) orelse return false;
            const value = bus.read32(bus.ctx, addr);
            reply.byte('r');
            reply.byte(' ');
            reply.hex(addr, 8);
            reply.byte(' ');
            reply.hex(value, 8);
            reply.byte('\n');
            return true;
        },
        'w' => {
            const first = token(args);
            const addr = parseHex(first.word) orelse return false;
            const value = parseHex(token(first.rest).word) orelse return false;
            bus.write32(bus.ctx, addr, value);
            reply.byte('w');
            reply.byte(' ');
            reply.hex(addr, 8);
            reply.byte(' ');
            reply.hex(value, 8);
            reply.byte('\n');
            return true;
        },
        'b' => {
            const first = token(args);
            var addr = parseHex(first.word) orelse return false;
            const bytes = token(first.rest).word;
            if (bytes.len == 0 or bytes.len % 2 != 0) return false;
            var i: usize = 0;
            while (i < bytes.len) : (i += 2) {
                const b = parseHex(bytes[i .. i + 2]) orelse return false;
                // A byte at a time through the word bus: read the word, replace one lane, write it
                // back. Slower than a byte store and right on a window that only answers words.
                const word_at = addr & ~@as(u32, 3);
                const lane: u5 = @intCast((addr & 3) * 8);
                const old = bus.read32(bus.ctx, word_at);
                const new = (old & ~(@as(u32, 0xff) << lane)) | (b << lane);
                bus.write32(bus.ctx, word_at, new);
                addr += 1;
            }
            reply.byte('b');
            reply.byte(' ');
            reply.hex(addr - @as(u32, @intCast(bytes.len / 2)), 8);
            reply.byte(' ');
            reply.dec(@intCast(bytes.len / 2));
            reply.byte('\n');
            return true;
        },
        'd' => {
            const us = parseDec(token(args).word) orelse return false;
            bus.delayUs(bus.ctx, us);
            reply.byte('d');
            reply.byte(' ');
            reply.dec(us);
            reply.byte('\n');
            return true;
        },
        else => return false,
    }
}

// --- tests, which run on the host and need no board ------------------------------------------

/// A stand-in for the chip: a handful of words at known addresses, so a test can say what a read
/// should answer and see what a write did.
const FakeBus = struct {
    const Cell = struct { addr: u32, value: u32 };
    cells: [16]Cell = @splat(.{ .addr = 0, .value = 0 }),
    count: usize = 0,
    waited: u32 = 0,

    fn find(self: *FakeBus, addr: u32) *Cell {
        for (self.cells[0..self.count]) |*c| {
            if (c.addr == addr) return c;
        }
        self.cells[self.count] = .{ .addr = addr, .value = 0 };
        self.count += 1;
        return &self.cells[self.count - 1];
    }

    fn read(ctx: *anyopaque, addr: u32) u32 {
        const self: *FakeBus = @ptrCast(@alignCast(ctx));
        return self.find(addr).value;
    }

    fn write(ctx: *anyopaque, addr: u32, value: u32) void {
        const self: *FakeBus = @ptrCast(@alignCast(ctx));
        self.find(addr).value = value;
    }

    fn wait(ctx: *anyopaque, us: u32) void {
        const self: *FakeBus = @ptrCast(@alignCast(ctx));
        self.waited += us;
    }

    fn bus(self: *FakeBus) Bus {
        return .{ .ctx = self, .read32 = read, .write32 = write, .delayUs = wait };
    }
};

test "a read answers with the word at the address asked for" {
    var fake: FakeBus = .{};
    fake.find(0xfec0_0000).value = 0x0444_3356;

    var out: [256]u8 = undefined;
    const n = handle(fake.bus(), "fauxpi-cmd 7\nr fec00000\n", &out);
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 7
        \\r fec00000 04443356
        \\end
        \\
    , out[0..n]);
}

test "a write reaches the bus, and the reply says what was written" {
    var fake: FakeBus = .{};

    var out: [256]u8 = undefined;
    const n = handle(fake.bus(), "fauxpi-cmd a1\nw fe10010c 5a000001\n", &out);
    try std.testing.expectEqual(@as(u32, 0x5a00_0001), fake.find(0xfe10_010c).value);
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp a1
        \\w fe10010c 5a000001
        \\end
        \\
    , out[0..n]);
}

test "a batch is carried out in the order it was written" {
    var fake: FakeBus = .{};
    // The shape of a power-up: write, wait, read back. The order is the whole point of batching,
    // so the test asserts the reply's order and that the read saw the write.
    var out: [256]u8 = undefined;
    const n = handle(fake.bus(), "fauxpi-cmd 2\nw fe10010c 5a000001\nd 10\nr fe10010c\n", &out);
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 2
        \\w fe10010c 5a000001
        \\d 10
        \\r fe10010c 5a000001
        \\end
        \\
    , out[0..n]);
    try std.testing.expectEqual(@as(u32, 10), fake.waited);
}

test "bytes go in where a control list will want them" {
    var fake: FakeBus = .{};

    var out: [256]u8 = undefined;
    const n = handle(fake.bus(), "fauxpi-cmd 3\nb 100004 0102030405\n", &out);
    try std.testing.expectEqual(@as(u32, 0x0403_0201), fake.find(0x10_0004).value);
    try std.testing.expectEqual(@as(u32, 0x0000_0005), fake.find(0x10_0008).value);
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 3
        \\b 00100004 5
        \\end
        \\
    , out[0..n]);
}

test "a command that cannot be read stops the batch where it stands" {
    var fake: FakeBus = .{};

    // The second line is not a command. What matters is that the third does not happen: the client
    // wrote it expecting the second to have, and carrying on would act on a state it never asked
    // for. The reply names the line so the client can say which.
    var out: [256]u8 = undefined;
    const n = handle(fake.bus(), "fauxpi-cmd 4\nr fec00000\nzz\nw fe10010c 5a000001\n", &out);
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 4
        \\r fec00000 00000000
        \\err 3
        \\end
        \\
    , out[0..n]);
    try std.testing.expectEqual(@as(usize, 1), fake.count);
}

test "an address that is not eight hex digits is not a command" {
    var fake: FakeBus = .{};
    var out: [256]u8 = undefined;

    // Too long to be an address, and a write with nothing to write
    try std.testing.expect(std.mem.indexOf(u8, out[0..handle(fake.bus(), "fauxpi-cmd 5\nr 1234567890\n", &out)], "err 2") != null);
    try std.testing.expect(std.mem.indexOf(u8, out[0..handle(fake.bus(), "fauxpi-cmd 5\nw fec00000\n", &out)], "err 2") != null);
    try std.testing.expect(std.mem.indexOf(u8, out[0..handle(fake.bus(), "fauxpi-cmd 5\nr fecg0000\n", &out)], "err 2") != null);
}

test "anything that is not a request is left alone" {
    var fake: FakeBus = .{};
    var out: [256]u8 = undefined;
    // The board hears every broadcast on the segment. A stray datagram must not be parsed as a
    // batch, and above all must not be replied to: two oracles answering each other's beacons
    // would be a packet storm of our own making.
    try std.testing.expectEqual(@as(usize, 0), handle(fake.bus(), "fauxpi-oracle pi4 mac=b827eb000ac1", &out));
    try std.testing.expectEqual(@as(usize, 0), handle(fake.bus(), "", &out));
    try std.testing.expectEqual(@as(usize, 0), handle(fake.bus(), "r fec00000\n", &out));
}

test "a reply that does not fit is sent as far as it goes" {
    var fake: FakeBus = .{};
    // Sixteen reads will not fit in this, and the point is that the board answers with what does
    // rather than sending nothing or writing past the buffer.
    var out: [64]u8 = undefined;
    var request: [4096]u8 = undefined;
    var w: usize = 0;
    const head = "fauxpi-cmd 6\n";
    @memcpy(request[0..head.len], head);
    w += head.len;
    for (0..16) |_| {
        const line = "r fec00000\n";
        @memcpy(request[w..][0..line.len], line);
        w += line.len;
    }
    const n = handle(fake.bus(), request[0..w], &out);
    try std.testing.expectEqual(out.len, n);
    try std.testing.expect(std.mem.startsWith(u8, out[0..n], "fauxpi-rsp 6\n"));
}
