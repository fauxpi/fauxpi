//! A GNSS receiver on I2C, as the PA1010D is: at 0x10, with the MediaTek MT3333's command set.
//! It streams NMEA sentences for wherever it has been put, a set of them a second, and answers
//! the PMTK commands that say which sentences it should send and how often. A host reading
//! faster than it has anything to say gets the newlines the real module pads with.
//!
//! Its satellite constellation is not modelled: it reports a fix of its own, from the position
//! and the number of satellites it is set to, and keeps time by the board's clock.

const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");
const uart_bus = @import("uart_bus.zig");
const calendar = @import("calendar.zig");
const Clock = @import("clock.zig").Clock;

/// The sentences it can be asked for, in the order PMTK314 lists them.
pub const Sentence = enum(u8) {
    gll = 0,
    rmc = 1,
    vtg = 2,
    gga = 3,
    gsa = 4,
    gsv = 5,
};

/// Padding a host reading ahead of it gets, as the module sends.
const idle_byte = '\n';

pub const Gps = struct {
    i2c_addr: u7 = 0x10,

    /// Where it is: millionths of a degree north and east (negative to the south and west).
    micro_degrees: [2]i32 = .{ 51_477_900, -4_600 }, // The prime meridian at Greenwich
    /// How fast it is going over the ground, in hundredths of a knot, and which way, in
    /// hundredths of a degree.
    centi_knots: i32 = 0,
    centi_course: i32 = 0,
    /// How high it is, in centimetres above sea level.
    centi_metres: i32 = 4500,
    /// How many satellites it has, and so whether its fix is any good.
    satellites: u8 = 9,
    /// Whose satellites its fix is of, as the sentences name it: a receiver that takes in more
    /// than GPS says GN, one that is GPS alone says GP.
    talker: []const u8 = "GN",

    /// The time it reports, in seconds since 2000-01-01, when the board's clock reads nothing.
    base_s: i64 = 852_076_800, // 2027-01-01 00:00:00 UTC
    /// How often it sends a set of sentences, in milliseconds.
    period_ms: u32 = 1000,
    /// Which sentences it sends, as PMTK314 sets them: how many fixes apart, 0 for none.
    rates: [6]u8 = .{ 0, 1, 0, 1, 0, 0 },

    clock: ?Clock = null,
    /// The line it is on, where it is on a UART rather than answering an I2C master.
    line: ?uart_bus.Line = null,
    /// When it last started sending a set of sentences.
    sent_ms: u64 = 0,
    sent_any: bool = false,

    /// What it has left to say, and how much of it the host has taken.
    out: [512]u8 = @splat(0),
    out_len: usize = 0,
    out_pos: usize = 0,

    /// The command the host is writing, up to its newline.
    cmd: [128]u8 = @splat(0),
    cmd_len: usize = 0,

    pub fn useClock(self: *Gps, c: Clock) void {
        self.clock = c;
    }

    fn nowMs(self: *const Gps) u64 {
        return if (self.clock) |c| c.nowUs() / 1000 else 0;
    }

    /// Whether it has enough satellites for the fix it reports to be any good.
    pub fn hasFix(self: *const Gps) bool {
        return self.satellites >= 4;
    }

    /// The time it reports now.
    fn time(self: *const Gps) struct { h: u8, m: u8, s: u8, day: u8, month: u8, year: u8 } {
        const total = self.base_s + @as(i64, @intCast(self.nowMs() / 1000)) + calendar.daysFromCivil(2000, 1, 1) * 86400;
        const days = @divFloor(total, 86400);
        const in_day = @mod(total, 86400);
        const c = calendar.civilFromDays(days);
        return .{
            .h = @intCast(@divTrunc(in_day, 3600)),
            .m = @intCast(@divTrunc(@mod(in_day, 3600), 60)),
            .s = @intCast(@mod(in_day, 60)),
            .day = c[2],
            .month = c[1],
            .year = @intCast(@mod(c[0], 100)),
        };
    }

    /// Adds a sentence, with the checksum and the line ending the receiver sends.
    fn say(self: *Gps, comptime fmt: []const u8, args: anytype) void {
        var body: [200]u8 = undefined;
        const s = std.fmt.bufPrint(&body, fmt, args) catch return;
        var sum: u8 = 0;
        for (s) |c| sum ^= c;
        const line = std.fmt.bufPrint(self.out[self.out_len..], "${s}*{X:0>2}\r\n", .{ s, sum }) catch return;
        self.out_len += line.len;
    }

    /// Writes a position out as NMEA has it: whole degrees, then minutes to four places.
    fn degreesMinutes(buf: []u8, micro: i32, comptime wide: bool) []const u8 {
        const v = @abs(micro);
        const degrees = v / 1_000_000;
        // (Minutes in ten-thousandths, from the millionths of a degree left over)
        const minutes = (v % 1_000_000) * 60 / 100;
        const fmt = if (wide) "{d:0>3}{d:0>2}.{d:0>4}" else "{d:0>2}{d:0>2}.{d:0>4}";
        return std.fmt.bufPrint(buf, fmt, .{ degrees, minutes / 10_000, minutes % 10_000 }) catch "";
    }

    /// Fills its output with the set of sentences it has been asked for.
    fn sendFix(self: *Gps) void {
        self.out_len = 0;
        self.out_pos = 0;
        const t = self.time();
        const status: []const u8 = if (self.hasFix()) "A" else "V";
        const mode: []const u8 = if (self.hasFix()) "A" else "N";
        var lat_buf: [16]u8 = undefined;
        var lon_buf: [16]u8 = undefined;
        const lat = degreesMinutes(&lat_buf, self.micro_degrees[0], false);
        const lon = degreesMinutes(&lon_buf, self.micro_degrees[1], true);
        const ns: []const u8 = if (self.micro_degrees[0] < 0) "S" else "N";
        const ew: []const u8 = if (self.micro_degrees[1] < 0) "W" else "E";
        // (Neither of them is ever reported as less than nothing)
        const knots = .{ @divTrunc(@abs(self.centi_knots), 100), @mod(@abs(self.centi_knots), 100) };
        const course = .{ @divTrunc(@abs(self.centi_course), 100), @mod(@abs(self.centi_course), 100) };

        if (self.rates[@backingInt(Sentence.rmc)] != 0) {
            self.say("{s}RMC,{d:0>2}{d:0>2}{d:0>2}.000,{s},{s},{s},{s},{s},{d:0>3}.{d:0>2},{d:0>3}.{d:0>2},{d:0>2}{d:0>2}{d:0>2},,,{s}", .{
                self.talker,
                t.h,
                t.m,
                t.s,
                status,
                lat,
                ns,
                lon,
                ew,
                knots[0],
                knots[1],
                course[0],
                course[1],
                t.day,
                t.month,
                t.year,
                mode,
            });
        }
        if (self.rates[@backingInt(Sentence.gga)] != 0) {
            self.say("{s}GGA,{d:0>2}{d:0>2}{d:0>2}.000,{s},{s},{s},{s},{d},{d:0>2},0.9,{d}.{d:0>2},M,0.0,M,,", .{
                self.talker,
                t.h,
                t.m,
                t.s,
                lat,
                ns,
                lon,
                ew,
                @intFromBool(self.hasFix()),
                self.satellites,
                @divTrunc(self.centi_metres, 100),
                @mod(@abs(self.centi_metres), 100),
            });
        }
        if (self.rates[@backingInt(Sentence.gll)] != 0) {
            self.say("{s}GLL,{s},{s},{s},{s},{d:0>2}{d:0>2}{d:0>2}.000,{s},{s}", .{ self.talker, lat, ns, lon, ew, t.h, t.m, t.s, status, mode });
        }
        if (self.rates[@backingInt(Sentence.vtg)] != 0) {
            self.say("{s}VTG,{d:0>3}.{d:0>2},T,,M,{d:0>3}.{d:0>2},N,{d:0>3}.{d:0>2},K,{s}", .{
                self.talker,
                course[0],
                course[1],
                knots[0],
                knots[1],
                @divTrunc(@abs(self.centi_knots) * 1852, 100_000),
                @mod(@divTrunc(@abs(self.centi_knots) * 1852, 1000), 100),
                mode,
            });
        }
    }

    /// Brings its output up to date: a set of sentences every period, if the host has taken the
    /// last one (the module overwrites nothing it has not sent).
    fn pump(self: *Gps) void {
        if (self.out_pos < self.out_len) return;
        const now = self.nowMs();
        if (self.sent_any and now - self.sent_ms < self.period_ms) return;
        self.sent_ms = now;
        self.sent_any = true;
        self.sendFix();
    }

    /// Answers a PMTK command, as the module does.
    fn command(self: *Gps, line: []const u8) void {
        // $PMTK<id>,<fields>*<checksum>
        if (!std.mem.startsWith(u8, line, "$PMTK") or line.len < 8) return;
        const body = line[5..];
        const id = std.fmt.parseInt(u32, body[0..@min(3, body.len)], 10) catch return;
        var fields = std.mem.splitScalar(u8, body, ',');
        _ = fields.next();
        switch (id) {
            // Which sentences to send, how many fixes apart
            314 => {
                self.rates = @splat(0);
                for (&self.rates) |*r| {
                    const f = fields.next() orelse break;
                    r.* = std.fmt.parseInt(u8, f, 10) catch 0;
                }
            },
            // How often to fix, in milliseconds
            220 => {
                const f = fields.next() orelse return;
                const end = std.mem.indexOfAny(u8, f, "*\r\n") orelse f.len;
                self.period_ms = std.math.clamp(std.fmt.parseInt(u32, f[0..end], 10) catch return, 100, 10_000);
            },
            else => {},
        }
        // It acknowledges what it was told, ahead of whatever it was about to say
        self.out_len = 0;
        self.out_pos = 0;
        self.say("PMTK001,{d},3", .{id});
    }

    // ---- I2C: the host writes commands a byte at a time, and reads the stream ----

    pub fn i2cAcks(self: *Gps, addr: u7) bool {
        return addr == self.i2c_addr;
    }
    pub fn i2cStart(self: *Gps, addr: u7, is_read: bool) void {
        _ = self;
        _ = addr;
        _ = is_read;
    }
    pub fn i2cWrite(self: *Gps, byte: u8) ?bool {
        if (byte == '\n' or self.cmd_len == self.cmd.len) {
            self.command(self.cmd[0..self.cmd_len]);
            self.cmd_len = 0;
        } else if (byte != '\r') {
            self.cmd[self.cmd_len] = byte;
            self.cmd_len += 1;
        }
        return true;
    }
    pub fn i2cRead(self: *Gps, last: bool) ?u8 {
        _ = last;
        self.pump();
        if (self.out_pos < self.out_len) {
            const b = self.out[self.out_pos];
            self.out_pos += 1;
            return b;
        }
        return idle_byte;
    }
    pub fn i2cStop(self: *Gps) void {
        _ = self;
    }

    pub fn i2cDevice(self: *Gps) i2c_bus.Device {
        return i2c_bus.Device.of(Gps, self);
    }

    // ---- On a UART: it speaks when it likes, a set of sentences a second ----

    pub fn wireUart(self: *Gps, line: uart_bus.Line) void {
        self.line = line;
    }

    /// A byte of a command the host is sending it, which ends at its newline.
    pub fn uartReceive(self: *Gps, b: u8) void {
        _ = self.i2cWrite(b);
    }

    pub fn uartDevice(self: *Gps) uart_bus.Device {
        return uart_bus.Device.of(Gps, self);
    }

    /// Sends a set of sentences down the line whenever one is due, and says when the next is: on
    /// a UART nothing asks it for them, so time passing is what makes it speak. (On I2C it has
    /// no line and does nothing here, the master's reads being what they come out on.)
    pub fn uartPoll(self: *Gps, now_ns: u64) ?u64 {
        const line = self.line orelse return null;
        const now_ms = now_ns / 1_000_000;
        if (!self.sent_any or now_ms -| self.sent_ms >= self.period_ms) {
            self.sent_ms = now_ms;
            self.sent_any = true;
            self.sendFix();
            self.out_pos = self.out_len;
            line.send(self.out[0..self.out_len]);
        }
        return (self.sent_ms + self.period_ms) * 1_000_000;
    }

    /// Time passing, as whatever runs the board counts it.
    pub fn tick(self: *Gps, now_us: u64) void {
        _ = self.uartPoll(now_us * 1000);
    }
};

test "a GNSS receiver sends the sentences it is asked for, for where it is" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    var s: Gps = .{ .micro_degrees = .{ 51_477_900, -4_600 } };
    s.useClock(Clock.of(@TypeOf(chip), &chip));
    const d = s.i2cDevice();
    try std.testing.expect(d.acks(0x10) and !d.acks(0x11));

    // The example's: the recommended minimum sentence, and nothing else
    const init = "$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*29\r\n";
    d.start(0x10, false);
    for (init) |c| _ = d.write(c);
    d.stop();

    var buf: [250]u8 = undefined;
    d.start(0x10, true);
    for (&buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();

    // It answers the command first, and then says where it is
    const ack = std.mem.indexOf(u8, &buf, "$PMTK001,314,3*") orelse return error.NoAck;
    try std.testing.expect(ack == 0);

    // The sentence has the position in degrees and minutes
    const at = std.mem.indexOf(u8, &buf, "$GNRMC,") orelse return error.NoSentence;
    const line = buf[at..][0 .. std.mem.indexOfScalar(u8, buf[at..], '*') orelse return error.NoChecksum];
    try std.testing.expect(std.mem.indexOf(u8, line, ",A,5128.6740,N,00000.2760,W,") != null);
    try std.testing.expect(std.mem.endsWith(u8, line, ",,,A"));

    // Its checksum is the exclusive-or of the sentence, as NMEA has it
    var sum: u8 = 0;
    for (line[1..]) |c| sum ^= c;
    var want: [2]u8 = undefined;
    _ = std.fmt.bufPrint(&want, "{X:0>2}", .{sum}) catch unreachable;
    try std.testing.expectEqualStrings(&want, buf[at + line.len + 1 ..][0..2]);

    // Only the one sentence: nothing else was asked for, and a host reading on gets newlines
    try std.testing.expect(std.mem.indexOf(u8, &buf, "$GNGGA") == null);
    try std.testing.expectEqual(@as(u8, '\n'), d.read(true).?);

    // With no satellites its fix is no good, and it says so
    s.satellites = 2;
    chip.us = 2_000_000;
    d.start(0x10, true);
    for (&buf, 0..) |*b, i| b.* = d.read(i + 1 == buf.len).?;
    d.stop();
    try std.testing.expect(std.mem.indexOf(u8, &buf, ",V,") != null);
}

test "a GNSS receiver fixes as often as it is told to" {
    var chip = struct {
        us: u64 = 0,
        pub fn nowUs(self: *const @This()) u64 {
            return self.us;
        }
    }{};
    var s: Gps = .{};
    s.useClock(Clock.of(@TypeOf(chip), &chip));
    const d = s.i2cDevice();

    // Five times a second, and both sentences
    d.start(0x10, false);
    for ("$PMTK220,200*2C\r\n") |c| _ = d.write(c);
    d.stop();
    try std.testing.expectEqual(@as(u32, 200), s.period_ms);

    // Reading the acknowledgement out of the way, the first fix comes at once
    while (s.out_pos < s.out_len) _ = d.read(false);
    _ = d.read(false);
    try std.testing.expect(s.out_len > 0);

    // And nothing more until the next one is due
    while (s.out_pos < s.out_len) _ = d.read(false);
    chip.us = 100_000;
    try std.testing.expectEqual(@as(u8, '\n'), d.read(false).?);
    chip.us = 250_000;
    try std.testing.expect(d.read(false).? == '$');
}
