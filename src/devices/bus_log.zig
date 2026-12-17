//! What a board's I2C and SPI controllers do on their buses, as lines of text for the window's
//! tabs: any board's controllers log through this, so each shows its traffic the same.
//!
//! I2C, a line a transfer (from START to STOP): `48 W 00  48 R 0B 80`, each address with R or W,
//! and what was written or read; NACK where nothing answered.
//! SPI, a line of frames: `TX 03 00 10 00  RX FF FF FF FF`, and a blank line where its chip
//! select went high (its transfer ended).
//!
//! Each writes its lines to a `sink`, which has `write(bytes)`.

const std = @import("std");

/// What an I2C did on its bus, as its master.
pub const I2cEvent = union(enum) {
    start: struct { addr: u7, read: bool },
    no_device: struct { addr: u7, read: bool },
    byte: struct { value: u8, ack: bool = true },
    stop,
};

/// What an I2C did on its bus, kept until its STOP ends the line.
pub const I2cLog = struct {
    line: [128]u8 = undefined,
    len: usize = 0,

    pub fn add(self: *I2cLog, ev: I2cEvent, sink: anytype) void {
        var buf: [16]u8 = undefined;
        const sep = if (self.len == 0) "" else "  ";
        const text = switch (ev) {
            .start => |s| std.fmt.bufPrint(&buf, "{s}{X:0>2} {s}", .{ sep, s.addr, if (s.read) "R" else "W" }),
            .no_device => |s| std.fmt.bufPrint(&buf, "{s}{X:0>2} {s} NACK", .{ sep, s.addr, if (s.read) "R" else "W" }),
            .byte => |b| std.fmt.bufPrint(&buf, " {X:0>2}{s}", .{ b.value, if (b.ack) "" else " NACK" }),
            .stop => "",
        } catch "";
        // (A long one goes on over lines)
        if (self.len + text.len > self.line.len) self.flush(sink);
        @memcpy(self.line[self.len..][0..text.len], text);
        self.len += text.len;
        // (Nothing answered and there was no START: there is no STOP either)
        if (ev == .stop or ev == .no_device) self.flush(sink);
    }

    fn flush(self: *I2cLog, sink: anytype) void {
        if (self.len == 0) return;
        if (self.len < self.line.len) {
            self.line[self.len] = '\n';
            self.len += 1;
        }
        sink.write(self.line[0..self.len]);
        self.len = 0;
    }
};

/// The frames an SPI sent and got back, kept until a line of them is written.
pub const SpiLog = struct {
    out: [8]u16 = undefined,
    in: [8]u16 = undefined,
    n: u4 = 0,
    bits: u5 = 8,
    /// Whether it sent anything since its chip select last went high.
    since_select: bool = false,

    /// A frame of `bits` it sent, and what came back; `last`, if no more are queued.
    pub fn frame(self: *SpiLog, out: u16, in: u16, bits: u5, last: bool, sink: anytype) void {
        // (A line is of frames of one size)
        if (self.n != 0 and bits != self.bits) self.flush(sink);
        self.out[self.n] = out;
        self.in[self.n] = in;
        self.n += 1;
        self.bits = bits;
        self.since_select = true;
        if (self.n == self.out.len or last) self.flush(sink);
    }

    /// Writes the frames kept as a line.
    pub fn flush(self: *SpiLog, sink: anytype) void {
        if (self.n == 0) return;
        var buf: [2 * 8 * 5 + 16]u8 = undefined;
        var w: std.Io.Writer = .fixed(&buf);
        const digits: usize = (@as(usize, self.bits) + 3) / 4;
        for ([_][]const u16{ self.out[0..self.n], self.in[0..self.n] }, [_][]const u8{ "TX", "  RX" }) |frames, label| {
            w.writeAll(label) catch {};
            for (frames) |f| w.print(" {X:0>[1]}", .{ f, digits }) catch {};
        }
        w.writeAll("\n") catch {};
        self.n = 0;
        sink.write(w.buffered());
    }

    /// Its chip select went high: a blank line, if it sent anything since it went low.
    pub fn deselected(self: *SpiLog, sink: anytype) void {
        if (!self.since_select) return;
        self.flush(sink);
        self.since_select = false;
        sink.write("\n");
    }
};

/// Text kept for the window, until it takes it.
pub const Text = struct {
    buf: [4096]u8 = undefined,
    len: usize = 0,
    /// Whether anything was written since it was reset.
    sent: bool = false,

    pub fn write(self: *Text, bytes: []const u8) void {
        self.sent = true;
        // (What doesn't fit, before the window takes it, is lost)
        const n = @min(bytes.len, self.buf.len - self.len);
        @memcpy(self.buf[self.len..][0..n], bytes[0..n]);
        self.len += n;
    }

    /// What was written since this was last called (valid until more is).
    pub fn take(self: *Text) []const u8 {
        defer self.len = 0;
        return self.buf[0..self.len];
    }
};

test "an I2C's transfers, and an SPI's frames, as lines" {
    var t: Text = .{};
    var i2c: I2cLog = .{};
    i2c.add(.{ .start = .{ .addr = 0x76, .read = false } }, &t);
    i2c.add(.{ .byte = .{ .value = 0xd0 } }, &t);
    i2c.add(.{ .start = .{ .addr = 0x76, .read = true } }, &t);
    i2c.add(.{ .byte = .{ .value = 0x58 } }, &t);
    i2c.add(.stop, &t);
    i2c.add(.{ .no_device = .{ .addr = 0x3c, .read = false } }, &t);
    try std.testing.expectEqualStrings("76 W D0  76 R 58\n3C W NACK\n", t.take());

    var spi: SpiLog = .{};
    spi.frame(0xd0, 0xff, 8, false, &t);
    spi.frame(0x00, 0x58, 8, false, &t);
    try std.testing.expectEqualStrings("", t.take());
    spi.deselected(&t);
    spi.deselected(&t);
    try std.testing.expectEqualStrings("TX D0 00  RX FF 58\n\n", t.take());
}
