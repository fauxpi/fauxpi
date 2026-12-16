//! The RP2350's DMA controller: 16 channels that copy data between memory and peripherals, a
//! transfer each system clock cycle at most (shared round-robin between the channels that are
//! ready), paced by the peripherals' data requests (DREQs) or by its own pacing timers.
//!
//! A transfer reads and writes in the same cycle: there are no transfers in flight. The
//! channels' security levels, the DMA's memory protection unit, and HIGH_PRIORITY are not
//! modelled (their registers keep what is written to them).

const std = @import("std");

pub const base = 0x5000_0000;
pub const num_channels = 16;
/// DMA_IRQ_0 to DMA_IRQ_3.
pub const first_irq = 10;

/// What the DMA needs from the chip around it: `host.dmaRead(addr, size)` and
/// `host.dmaWrite(addr, size, value)` access the bus (`size` is log2 of the bytes, and either may
/// fail with a bus error), `host.dmaDreq(n)` says whether DREQ `n`'s peripheral can take (or
/// has) another transfer now, and `host.dmaTransferred(n)` is told of each transfer DREQ `n`
/// paced.
const treq_timer0 = 59;
const treq_permanent = 63;

pub const Channel = struct {
    read_addr: u32 = 0,
    write_addr: u32 = 0,
    /// The transfers left in this sequence.
    count: u32 = 0,
    /// TRANS_COUNT as last written: its MODE, and the count each sequence starts with.
    reload: u32 = 0,
    /// CTRL's writable fields, and its error flags.
    ctrl: u32 = 0,
    /// Pacing-timer requests not yet used (DBG_CTDREQ), saturating at 63.
    credit: u8 = 0,

    fn enabled(self: *const Channel) bool {
        return self.ctrl & 1 != 0;
    }
    fn dataSize(self: *const Channel) u2 {
        return @min(2, @as(u2, @truncate(self.ctrl >> 2)));
    }
    fn treq(self: *const Channel) u6 {
        return @truncate(self.ctrl >> 17);
    }
    fn chainTo(self: *const Channel) u4 {
        return @truncate(self.ctrl >> 13);
    }
    fn quiet(self: *const Channel) bool {
        return self.ctrl & (1 << 23) != 0;
    }
    fn mode(self: *const Channel) u4 {
        return @truncate(self.reload >> 28);
    }
};

const read_error = 1 << 30;
const write_error = 1 << 29;
const busy_bit = 1 << 26;

pub const Dma = struct {
    channels: [num_channels]Channel = @splat(.{}),
    /// The channels running a transfer sequence (BUSY).
    busy: u16 = 0,
    /// The channels' raw interrupts (INTR), and each IRQ's enables and forces.
    intr: u16 = 0,
    inte: [4]u16 = @splat(0),
    intf: [4]u16 = @splat(0),
    /// The pacing timers: X << 16 | Y, and each one's running remainder.
    timers: [4]u32 = @splat(0),
    timer_acc: [4]u64 = @splat(0),
    sniff_ctrl: u32 = 0,
    sniff_data: u32 = 0,
    /// The registers that only keep what is written (security, the MPU).
    other: [0x100]u32 = @splat(0),
    /// The system clock cycle it has run up to.
    cycle: u64 = 0,
    /// The channel the round-robin looks at first.
    next_rr: u4 = 0,

    /// Runs the channels up to system clock cycle `until`, a transfer a cycle at most.
    pub fn run(self: *Dma, host: anytype, until: u64) void {
        if (until <= self.cycle) return;
        const elapsed = until - self.cycle;
        self.cycle = until;
        if (self.busy == 0) return;
        self.pace(elapsed);
        var budget = elapsed;
        while (budget > 0) {
            var moved = false;
            var i: u5 = 0;
            while (i < num_channels) : (i += 1) {
                const n: u4 = self.next_rr +% @as(u4, @truncate(i));
                if (!self.ready(host, n)) continue;
                self.transfer(host, n);
                self.next_rr = n +% 1;
                moved = true;
                budget -= 1;
                if (budget == 0) break;
            }
            if (!moved) break;
        }
    }

    /// Whether a channel is running and can make a transfer now.
    fn ready(self: *const Dma, host: anytype, n: u4) bool {
        if (self.busy & bit(n) == 0) return false;
        const ch = &self.channels[n];
        if (!ch.enabled()) return false;
        const t = ch.treq();
        if (t == treq_permanent) return true;
        if (t >= treq_timer0) return ch.credit > 0;
        return host.dmaDreq(t);
    }

    /// The DREQs from `first` (`count` of them) that running channels wait on, as a mask.
    pub fn dreqsWanted(self: *const Dma, first: u6, count: u6) u16 {
        var m: u16 = 0;
        for (self.channels, 0..) |ch, n| {
            if (self.busy & bit(@intCast(n)) == 0) continue;
            const t = ch.treq();
            if (t >= first and t < first + count) m |= @as(u16, 1) << @intCast(t - first);
        }
        return m;
    }

    /// Gives the channels paced by a timer the requests it made in `elapsed` cycles.
    fn pace(self: *Dma, elapsed: u64) void {
        var pulses: [4]u64 = @splat(0);
        var used = false;
        for (self.channels, 0..) |ch, n| {
            if (self.busy & bit(@intCast(n)) != 0 and ch.treq() >= treq_timer0 and ch.treq() != treq_permanent) used = true;
        }
        if (!used) return;
        for (0..4) |t| pulses[t] = self.timerPulses(t, elapsed);
        for (&self.channels, 0..) |*ch, n| {
            if (self.busy & bit(@intCast(n)) == 0) continue;
            const t = ch.treq();
            if (t < treq_timer0 or t == treq_permanent) continue;
            ch.credit = @intCast(@min(63, ch.credit + pulses[t - treq_timer0]));
        }
    }

    fn timerPulses(self: *Dma, t: usize, elapsed: u64) u64 {
        const x: u64 = self.timers[t] >> 16;
        const y: u64 = self.timers[t] & 0xffff;
        if (x == 0 or y == 0) return 0;
        if (x >= y) return elapsed;
        const total = self.timer_acc[t] + elapsed * x;
        self.timer_acc[t] = total % y;
        return total / y;
    }

    /// The system clock cycle a channel can next make a transfer (null: not until something
    /// else changes, such as a peripheral's FIFO).
    pub fn nextCycle(self: *const Dma, host: anytype) ?u64 {
        if (self.busy == 0) return null;
        var best: ?u64 = null;
        for (self.channels, 0..) |ch, i| {
            const n: u4 = @intCast(i);
            if (self.busy & bit(n) == 0 or !ch.enabled()) continue;
            if (self.ready(host, n)) return self.cycle;
            const t = ch.treq();
            if (t < treq_timer0 or t == treq_permanent) continue;
            const x: u64 = self.timers[t - treq_timer0] >> 16;
            const y: u64 = self.timers[t - treq_timer0] & 0xffff;
            if (x == 0 or y == 0) continue;
            const acc = self.timer_acc[t - treq_timer0];
            const wait = if (x >= y) 1 else (y - acc + x - 1) / x;
            const at = self.cycle + wait;
            if (best == null or at < best.?) best = at;
        }
        return best;
    }

    /// Makes one transfer on a channel.
    fn transfer(self: *Dma, host: anytype, n: u4) void {
        const ch = &self.channels[n];
        const size = ch.dataSize();
        if (ch.treq() >= treq_timer0 and ch.treq() != treq_permanent) ch.credit -|= 1;
        const raddr = ch.read_addr;
        const waddr = ch.write_addr;
        // The addresses move on as the accesses are made
        ch.read_addr = step(ch, raddr, size, 4, false);
        ch.write_addr = step(ch, waddr, size, 6, true);
        var data = host.dmaRead(raddr, size) catch return self.fail(n, read_error);
        if (ch.ctrl & (1 << 24) != 0) data = swapBytes(data, size);
        host.dmaWrite(waddr, size, data) catch return self.fail(n, write_error);
        if (ch.treq() < treq_timer0) host.dmaTransferred(ch.treq());
        if (self.sniff_ctrl & 1 != 0 and (self.sniff_ctrl >> 1) & 0xf == n and ch.ctrl & (1 << 25) != 0) self.sniff(data, size);
        if (ch.mode() == 0xf) return;
        ch.count -|= 1;
        if (ch.count == 0) self.complete(n);
    }

    /// An address after an access: on by the transfer size (back, or on twice as far, with its
    /// REV bit), wrapping in its ring.
    fn step(ch: *const Channel, addr: u32, size: u2, incr_bit: u5, is_write: bool) u32 {
        const incr = ch.ctrl & (@as(u32, 1) << incr_bit) != 0;
        const rev = ch.ctrl & (@as(u32, 1) << (incr_bit + 1)) != 0;
        const by: u32 = @as(u32, 1) << size;
        const next = if (incr and rev) addr -% by else if (incr) addr +% by else if (rev) addr +% 2 * by else addr;
        const ring_size: u5 = @truncate((ch.ctrl >> 8) & 0xf);
        const ring_write = ch.ctrl & (1 << 12) != 0;
        if (ring_size == 0 or ring_write != is_write) return next;
        const mask = (@as(u32, 1) << ring_size) - 1;
        return (addr & ~mask) | (next & mask);
    }

    fn fail(self: *Dma, n: u4, flag: u32) void {
        self.channels[n].ctrl |= flag;
        self.busy &= ~bit(n);
        self.intr |= bit(n);
    }

    /// The end of a channel's transfer sequence.
    fn complete(self: *Dma, n: u4) void {
        const ch = &self.channels[n];
        self.busy &= ~bit(n);
        if (!ch.quiet()) self.intr |= bit(n);
        if (ch.mode() == 1) self.trigger(n);
        if (ch.chainTo() != n) self.trigger(ch.chainTo());
    }

    /// Starts a channel's transfer sequence, unless it is disabled or running.
    fn trigger(self: *Dma, n: u4) void {
        const ch = &self.channels[n];
        if (!ch.enabled() or self.busy & bit(n) != 0) return;
        ch.count = ch.reload & 0x0fff_ffff;
        self.busy |= bit(n);
        if (ch.count == 0) {
            if (ch.mode() == 0xf) self.busy &= ~bit(n) else self.complete(n);
        }
    }

    fn sniff(self: *Dma, data: u32, size: u2) void {
        const bits: u6 = @as(u6, 8) << size;
        var d: u32 = if (bits == 32) data else data & ((@as(u32, 1) << @intCast(bits)) - 1);
        if (self.sniff_ctrl & (1 << 9) != 0) d = swapBytes(d, size);
        const calc: u4 = @truncate(self.sniff_ctrl >> 5);
        switch (calc) {
            0, 1 => {
                if (calc == 1) d = @bitReverse(d) >> @intCast(32 - @as(u7, bits));
                var acc = self.sniff_data;
                var i: u6 = bits;
                while (i > 0) {
                    i -= 1;
                    const fb = (acc >> 31) ^ ((d >> @intCast(i)) & 1);
                    acc <<= 1;
                    if (fb != 0) acc ^= 0x04c1_1db7;
                }
                self.sniff_data = acc;
            },
            2, 3 => {
                if (calc == 3) d = @bitReverse(d) >> @intCast(32 - @as(u7, bits));
                var acc: u16 = @truncate(self.sniff_data);
                var i: u6 = bits;
                while (i > 0) {
                    i -= 1;
                    const fb = (acc >> 15) ^ @as(u16, @truncate((d >> @intCast(i)) & 1));
                    acc <<= 1;
                    if (fb != 0) acc ^= 0x1021;
                }
                self.sniff_data = acc;
            },
            14 => self.sniff_data ^= @popCount(d) & 1,
            15 => self.sniff_data +%= d,
            else => {},
        }
    }

    /// The DMA's interrupt lines (bits from `first_irq`).
    pub fn irqLevels(self: *const Dma) u64 {
        var levels: u64 = 0;
        for (0..4) |i| {
            if ((self.intr | self.intf[i]) & self.inte[i] != 0) levels |= @as(u64, 1) << @intCast(first_irq + i);
        }
        return levels;
    }

    // ---- Registers ----------------------------------------------------------------------------

    /// What each register of a channel's 16 is: its four registers in each of the four aliases,
    /// the last of each a trigger.
    const Reg = enum { read_addr, write_addr, count, ctrl };
    const alias_regs = [16]Reg{
        .read_addr, .write_addr, .count,      .ctrl,
        .ctrl,      .read_addr,  .write_addr, .count,
        .ctrl,      .count,      .read_addr,  .write_addr,
        .ctrl,      .write_addr, .count,      .read_addr,
    };

    pub fn read(self: *const Dma, off: u32) u32 {
        if (off < 0x400) {
            const ch = &self.channels[off / 0x40];
            return switch (alias_regs[(off & 0x3f) / 4]) {
                .read_addr => ch.read_addr,
                .write_addr => ch.write_addr,
                .count => (ch.reload & 0xf000_0000) | (if (self.busy & bit(@intCast(off / 0x40)) != 0) ch.count else 0),
                .ctrl => self.ctrlValue(@intCast(off / 0x40)),
            };
        }
        if (off >= 0x800 and off < 0xc00) {
            const ch = &self.channels[(off - 0x800) / 0x40];
            return switch (off & 0x3f) {
                0x0 => ch.credit,
                0x4 => ch.reload,
                else => 0,
            };
        }
        return switch (off) {
            0x400 => self.intr,
            0x404, 0x414, 0x424, 0x434 => self.inte[(off - 0x404) / 0x10],
            0x408, 0x418, 0x428, 0x438 => self.intf[(off - 0x408) / 0x10],
            0x40c, 0x41c, 0x42c, 0x43c => blk: {
                const i = (off - 0x40c) / 0x10;
                break :blk (self.intr | self.intf[i]) & self.inte[i];
            },
            0x440...0x44c => self.timers[(off - 0x440) / 4],
            0x454 => self.sniff_ctrl,
            0x458 => blk: {
                var v = self.sniff_data;
                if (self.sniff_ctrl & (1 << 10) != 0) v = @bitReverse(v);
                if (self.sniff_ctrl & (1 << 11) != 0) v = ~v;
                break :blk v;
            },
            0x468 => num_channels,
            0x450, 0x460, 0x464 => 0,
            else => if (off < 0x800) self.other[(off - 0x400) / 4] else 0,
        };
    }

    fn ctrlValue(self: *const Dma, n: u4) u32 {
        const ch = &self.channels[n];
        var v = ch.ctrl;
        if (self.busy & bit(n) != 0) v |= busy_bit;
        if (v & (read_error | write_error) != 0) v |= 1 << 31;
        return v;
    }

    /// A write of `val` (the atomic alias's result) or `raw` (what was written) to a register.
    pub fn write(self: *Dma, off: u32, val: u32, raw: u32, alias: u2) void {
        if (off < 0x400) {
            const n: u4 = @intCast(off / 0x40);
            const ch = &self.channels[n];
            const idx = (off & 0x3f) / 4;
            switch (alias_regs[idx]) {
                .read_addr => ch.read_addr = val,
                .write_addr => ch.write_addr = val,
                .count => {
                    ch.reload = val;
                },
                .ctrl => {
                    // The error flags are cleared by writing 1s
                    const errors = ch.ctrl & (read_error | write_error) & ~(if (alias == 0) raw else 0);
                    ch.ctrl = (val & 0x03ff_ffff & ~@as(u32, busy_bit)) | errors;
                },
            }
            if (idx % 4 == 3) {
                if (val == 0) {
                    // A null trigger: the end of a chain of control blocks
                    if (ch.quiet()) self.intr |= bit(n);
                } else self.trigger(n);
            }
            return;
        }
        if (off >= 0x800 and off < 0xc00) {
            const ch = &self.channels[(off - 0x800) / 0x40];
            if (off & 0x3f == 0) ch.credit = 0;
            return;
        }
        switch (off) {
            0x400 => self.intr &= ~@as(u16, @truncate(raw)),
            0x404, 0x414, 0x424, 0x434 => self.inte[(off - 0x404) / 0x10] = @truncate(val),
            0x408, 0x418, 0x428, 0x438 => self.intf[(off - 0x408) / 0x10] = @truncate(val),
            0x40c, 0x41c, 0x42c, 0x43c => self.intr &= ~@as(u16, @truncate(raw)),
            0x440...0x44c => self.timers[(off - 0x440) / 4] = val,
            0x450 => {
                var m: u16 = @truncate(raw);
                while (m != 0) {
                    const n: u4 = @intCast(@ctz(m));
                    m &= m - 1;
                    self.trigger(n);
                }
            },
            0x454 => self.sniff_ctrl = val & 0xfff,
            0x458 => self.sniff_data = val,
            0x464 => {
                // Aborts finish at once: no transfers are in flight
                const m: u16 = @truncate(raw);
                self.busy &= ~m;
                for (&self.channels, 0..) |*ch, n| {
                    if (m & bit(@intCast(n)) != 0) ch.count = 0;
                }
            },
            0x460, 0x468 => {},
            else => if (off < 0x800) {
                self.other[(off - 0x400) / 4] = val;
            },
        }
    }
};

fn bit(n: u4) u16 {
    return @as(u16, 1) << n;
}

fn swapBytes(v: u32, size: u2) u32 {
    return switch (size) {
        0 => v,
        1 => @byteSwap(@as(u16, @truncate(v))),
        else => @byteSwap(v),
    };
}

// ---- Tests ------------------------------------------------------------------------------------

const TestHost = struct {
    mem: [256]u8 = @splat(0),
    dma: *Dma,
    /// DREQ 0's peripheral: how many more transfers it takes.
    room: u32 = 0,
    taken: std.ArrayList(u32) = .empty,

    fn dmaRead(self: *TestHost, addr: u32, size: u2) error{BusFault}!u32 {
        if (addr >= 0x100) return error.BusFault;
        var v: u32 = 0;
        for (0..@as(u32, 1) << size) |i| v |= @as(u32, self.mem[addr + i]) << @intCast(i * 8);
        return v;
    }
    fn dmaWrite(self: *TestHost, addr: u32, size: u2, v: u32) error{BusFault}!void {
        if (addr == 0x1000) {
            self.room -= 1;
            self.taken.append(std.testing.allocator, v) catch unreachable;
            return;
        }
        if (addr >= base and addr < base + 0x1000) return self.dma.write(addr - base, v, v, 0);
        if (addr >= 0x100) return error.BusFault;
        for (0..@as(u32, 1) << size) |i| self.mem[addr + i] = @truncate(v >> @intCast(i * 8));
    }
    fn dmaDreq(self: *const TestHost, n: u6) bool {
        return n == 0 and self.room > 0;
    }
    fn dmaTransferred(self: *TestHost, n: u6) void {
        _ = self;
        _ = n;
    }
};

fn ctrl(fields: struct { size: u2 = 2, incr_read: bool = true, incr_write: bool = true, treq: u6 = treq_permanent, chain_to: u4, quiet: bool = false, ring: u4 = 0, ring_write: bool = false, sniff: bool = false }) u32 {
    return 1 | @as(u32, fields.size) << 2 | @as(u32, @intFromBool(fields.incr_read)) << 4 |
        @as(u32, @intFromBool(fields.incr_write)) << 6 | @as(u32, fields.ring) << 8 |
        @as(u32, @intFromBool(fields.ring_write)) << 12 | @as(u32, fields.chain_to) << 13 |
        @as(u32, fields.treq) << 17 | @as(u32, @intFromBool(fields.quiet)) << 23 |
        @as(u32, @intFromBool(fields.sniff)) << 25;
}

test "a memory to memory copy takes a cycle a transfer, then raises its interrupt" {
    var dma: Dma = .{};
    var host: TestHost = .{ .dma = &dma };
    for (0..16) |i| host.mem[i] = @intCast(i + 1);
    dma.write(0x404, 1 << 2, 1 << 2, 0); // INTE0: channel 2
    dma.write(2 * 0x40 + 0x0, 0, 0, 0);
    dma.write(2 * 0x40 + 0x4, 0x40, 0x40, 0);
    dma.write(2 * 0x40 + 0x8, 4, 4, 0);
    dma.write(2 * 0x40 + 0xc, ctrl(.{ .chain_to = 2 }), 0, 0);
    try std.testing.expect(dma.read(2 * 0x40 + 0xc) & busy_bit != 0);
    dma.run(&host, 3);
    try std.testing.expectEqual(@as(u32, 1), dma.read(2 * 0x40 + 0x8));
    try std.testing.expectEqual(@as(u64, 0), dma.irqLevels());
    dma.run(&host, 4);
    try std.testing.expectEqualSlices(u8, host.mem[0..16], host.mem[0x40..0x50]);
    try std.testing.expect(dma.read(2 * 0x40 + 0xc) & busy_bit == 0);
    try std.testing.expectEqual(@as(u32, 0x10), dma.read(2 * 0x40 + 0x0));
    try std.testing.expectEqual(@as(u64, 1 << first_irq), dma.irqLevels());
    dma.write(0x40c, 1 << 2, 1 << 2, 0); // INTS0: cleared
    try std.testing.expectEqual(@as(u64, 0), dma.irqLevels());
}

test "a DREQ paces a channel, and a control block chain ends at a null trigger" {
    var dma: Dma = .{};
    var host: TestHost = .{ .dma = &dma };
    defer host.taken.deinit(std.testing.allocator);
    // Channel 1 sends a byte buffer to the peripheral at 0x1000, a byte at a time as DREQ 0 asks
    // for them; channel 0 loads it from control blocks (TRANS_COUNT, READ_ADDR_TRIG), at 0x80
    for (0..8) |i| host.mem[0x20 + i] = @intCast(0x30 + i);
    const blocks = [_]u32{ 3, 0x20, 5, 0x23, 0, 0 };
    for (blocks, 0..) |w, i| std.mem.writeInt(u32, host.mem[0x80 + i * 4 ..][0..4], w, .little);
    dma.write(1 * 0x40 + 0x4, 0x1000, 0x1000, 0);
    dma.write(1 * 0x40 + 0x10, ctrl(.{ .size = 0, .incr_write = false, .treq = 0, .chain_to = 0, .quiet = true }), 0, 0);
    dma.write(0x0, 0x80, 0x80, 0);
    dma.write(0x4, base + 1 * 0x40 + 0x38, 0, 0);
    dma.write(0x8, 2, 2, 0);
    dma.write(0x404, 0b11, 0b11, 0);
    dma.write(0xc, ctrl(.{ .incr_write = true, .ring = 3, .ring_write = true, .chain_to = 0, .quiet = true }), 0, 0);
    // Without requests, channel 1 waits once loaded
    dma.run(&host, 100);
    try std.testing.expectEqual(@as(usize, 0), host.taken.items.len);
    try std.testing.expectEqual(@as(?u64, null), dma.nextCycle(&host));
    host.room = 100;
    try std.testing.expectEqual(@as(?u64, 100), dma.nextCycle(&host));
    dma.run(&host, 200);
    try std.testing.expectEqualSlices(u32, &.{ 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37 }, host.taken.items);
    // Quiet: only the null trigger raised an interrupt
    try std.testing.expectEqual(@as(u32, 0b10), dma.read(0x400));
    try std.testing.expectEqual(@as(u16, 0), dma.busy);
}

test "a pacing timer, a ring, and an abort" {
    var dma: Dma = .{};
    var host: TestHost = .{ .dma = &dma };
    // TIMER0: 1/4 of the clock; an endless copy to a ring of 8 bytes
    dma.write(0x440, 1 << 16 | 4, 0, 0);
    for (0..32) |i| host.mem[i] = @intCast(i + 1);
    dma.write(0x4, 0x40, 0x40, 0);
    dma.write(0x8, 0xf000_0000 | 1, 0, 0);
    dma.write(0xc, ctrl(.{ .size = 1, .treq = treq_timer0, .ring = 3, .ring_write = true, .chain_to = 0 }), 0, 0);
    dma.run(&host, 40);
    // Ten transfers of halfwords, the last four in the ring
    try std.testing.expectEqual(@as(u32, 20), dma.read(0x0));
    try std.testing.expectEqualSlices(u8, &.{ 17, 18, 19, 20, 13, 14, 15, 16 }, host.mem[0x40..0x48]);
    try std.testing.expectEqual(@as(?u64, 44), dma.nextCycle(&host));
    dma.write(0x464, 1, 1, 0);
    try std.testing.expect(dma.read(0xc) & busy_bit == 0);
    try std.testing.expectEqual(@as(u32, 0), dma.read(0x464));
}

test "the sniffer checks a CRC-32 appended to the data" {
    var dma: Dma = .{};
    var host: TestHost = .{ .dma = &dma };
    // "123456789", whose CRC-32 is 0xcbf43926 (as the bit-reflected CRC, before inverting)
    const data = "123456789";
    @memcpy(host.mem[0..9], data);
    std.mem.writeInt(u32, host.mem[9..13], ~@as(u32, 0xcbf4_3926), .little);
    dma.write(0x454, 1 << 10 | 1 << 5 | 1, 0, 0); // CRC32R, its result bit-reversed, channel 0
    dma.write(0x458, 0xffff_ffff, 0, 0);
    dma.write(0x4, 0xf0, 0xf0, 0);
    dma.write(0x8, 13, 13, 0);
    dma.write(0xc, ctrl(.{ .size = 0, .incr_write = false, .sniff = true, .chain_to = 0 }), 0, 0);
    dma.run(&host, 100);
    try std.testing.expectEqual(@as(u32, 0), dma.read(0x458));
}

test "a read from a bad address stops the channel with an error" {
    var dma: Dma = .{};
    var host: TestHost = .{ .dma = &dma };
    dma.write(0x0, 0x200, 0x200, 0);
    dma.write(0x8, 4, 4, 0);
    dma.write(0xc, ctrl(.{ .chain_to = 0 }), 0, 0);
    dma.run(&host, 10);
    const c = dma.read(0xc);
    try std.testing.expect(c & read_error != 0 and c & (1 << 31) != 0 and c & busy_bit == 0);
    try std.testing.expectEqual(@as(u32, 1), dma.read(0x400));
    // Writing a 1 clears it
    dma.write(0xc, (c & 0x03ff_fffe) | read_error, (c & 0x03ff_fffe) | read_error, 0);
    try std.testing.expect(dma.read(0xc) & (read_error | 1 << 31) == 0);
}
