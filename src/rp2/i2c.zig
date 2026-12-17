//! The RP2350's I2C controllers (Synopsys DW_apb_i2c): a master that sends the commands in its
//! TX FIFO (writes, reads, with RESTART and STOP) to the devices on its bus, a byte each 9 SCL
//! periods; or a slave that devices' masters (another controller wired to it) address.
//!
//! What is on its bus comes from the host: `host.i2cFind(instance, addr)`, a device that ACKs the
//! address, if any. As a slave it is such a device itself (`i2cAcks` and the rest). As a master
//! its SCL and SDA are as it drives them (`lineLevels`), a bit each SCL period, with what the
//! device answers; and what it does on the bus it tells the host too, to show
//! (`host.i2cLog(instance, event)`).

const std = @import("std");
const i2c_bus = @import("../devices/i2c_bus.zig");

pub const bases = [2]u32{ 0x4009_0000, 0x4009_8000 };
/// I2C0_IRQ and I2C1_IRQ.
pub const first_irq = 36;
/// DREQ_I2C0_TX: then I2C0_RX, I2C1_TX, I2C1_RX.
pub const first_dreq = 44;
const fifo_depth = 16;

// IC_RAW_INTR_STAT's bits
const rx_under = 1 << 0;
const rx_over = 1 << 1;
const rx_full = 1 << 2;
const tx_over = 1 << 3;
const tx_empty = 1 << 4;
const rd_req = 1 << 5;
const tx_abrt = 1 << 6;
const rx_done = 1 << 7;
const activity = 1 << 8;
const stop_det = 1 << 9;
const start_det = 1 << 10;
const restart_det = 1 << 12;
/// The ones a read of their CLR_ register clears (the rest follow the FIFOs).
const latched = rx_under | rx_over | tx_over | rd_req | tx_abrt | rx_done | activity | stop_det | start_det | (1 << 11) | restart_det;

// IC_TX_ABRT_SOURCE's bits
const abrt_7b_addr_noack = 1 << 0;
const abrt_txdata_noack = 1 << 3;

fn Fifo(comptime T: type) type {
    return struct {
        buf: [fifo_depth]T = undefined,
        head: u4 = 0,
        len: u5 = 0,

        fn push(self: *@This(), v: T) bool {
            if (self.len == fifo_depth) return false;
            self.buf[self.head +% @as(u4, @truncate(self.len))] = v;
            self.len += 1;
            return true;
        }
        fn peek(self: *const @This()) ?T {
            return if (self.len == 0) null else self.buf[self.head];
        }
        fn pop(self: *@This()) ?T {
            const v = self.peek() orelse return null;
            self.head +%= 1;
            self.len -= 1;
            return v;
        }
    };
}

/// What a master is doing on the bus (it ends at `done_at`): a START (or RESTART) and an address,
/// a byte, the clock held low while the device stretches it, or a STOP.
const Op = enum { address, data, stretch, stop };

/// What a master did on its bus: a START (or RESTART) to an address that a device ACKed, or that
/// none did; a byte written (and whether it was ACKed) or read; a STOP.
pub const LogEvent = union(enum) {
    start: struct { addr: u7, read: bool },
    no_device: struct { addr: u7, read: bool },
    byte: struct { value: u8, ack: bool = true },
    stop,
};

pub const I2c = struct {
    instance: u1,
    con: u32 = 0x65,
    tar: u32 = 0x55,
    sar: u32 = 0x55,
    ss_hcnt: u32 = 0x28,
    ss_lcnt: u32 = 0x2f,
    fs_hcnt: u32 = 0x06,
    fs_lcnt: u32 = 0x0d,
    fs_spklen: u32 = 0x07,
    intr_mask: u32 = 0x8ff,
    raw: u32 = 0,
    rx_tl: u32 = 0,
    tx_tl: u32 = 0,
    enable: u32 = 0,
    sda_hold: u32 = 1,
    sda_setup: u32 = 0x64,
    abrt_source: u32 = 0,
    dma_cr: u32 = 0,
    dma_tdlr: u32 = 0,
    dma_rdlr: u32 = 0,
    ack_general_call: u32 = 1,
    slv_data_nack_only: u32 = 0,
    /// The TX FIFO: IC_DATA_CMD's commands (as a master), or data to be read (as a slave).
    tx: Fifo(u16) = .{},
    rx: Fifo(u8) = .{},

    // As a master: what it is doing, the device it has addressed, and whether it is reading it.
    op: ?Op = null,
    /// When `op` started, and its SCL period.
    op_at: u64 = 0,
    op_period: u64 = 1,
    done_at: u64 = 0,
    device: ?i2c_bus.Device = null,
    reading: bool = false,
    /// What `op` sends on SDA: its byte (the address and R/W, or data), then the ACK bit (low for
    /// an ACK), as the device answers.
    sda_bits: u9 = 0x1ff,
    /// What the device answered: to the address, the device that ACKed it; to a byte written,
    /// whether it ACKed; or the byte read.
    found: ?i2c_bus.Device = null,
    acked: bool = false,
    read_byte: u8 = 0,
    /// SCL's and SDA's levels as last run to (to tell when they change).
    shown_lines: u2 = 3,
    /// The system clock cycle it has run to.
    cycle: u64 = 0,

    // As a slave: being read (a master waits for data from it).
    slave_active: bool = false,
    slave_read: bool = false,
    rd_req_raised: bool = false,

    fn enabled(self: *const I2c) bool {
        return self.enable & 1 != 0;
    }
    fn master(self: *const I2c) bool {
        return self.con & 1 != 0;
    }
    fn slave(self: *const I2c) bool {
        return self.con & (1 << 6) == 0;
    }

    /// An SCL period, in system clock cycles.
    fn sclPeriod(self: *const I2c) u64 {
        const fast = (self.con >> 1) & 3 != 1;
        const hl = if (fast) self.fs_hcnt + self.fs_lcnt else self.ss_hcnt + self.ss_lcnt;
        return @max(8, hl + self.fs_spklen + 7);
    }

    /// When the master next finishes something on the bus; or (`edges`, for whom its pins are
    /// watched) its SCL or SDA may next change, a quarter of an SCL period on.
    pub fn nextEvent(self: *const I2c, edges: bool) ?u64 {
        if (self.op == null) return null;
        if (!edges) return self.done_at;
        const q = (self.cycle -| self.op_at) * 4 / self.op_period + 1;
        return @min(self.done_at, self.op_at + (q * self.op_period + 3) / 4);
    }

    /// Whether it drives its SCL and SDA (enabled, as a master).
    pub fn driving(self: *const I2c) bool {
        return self.enabled() and self.master();
    }

    /// SCL's and SDA's levels at `t`: high when the bus is free; SCL low while it holds the bus
    /// between commands (or the device stretches it); during a byte, SDA set while SCL is low
    /// and SCL high for each bit's second half; a START (SDA falling while SCL is high) before
    /// an address, and a STOP (SDA rising while SCL is high) after the last byte.
    pub fn lineLevels(self: *const I2c, t: u64) struct { scl: bool, sda: bool } {
        const op = self.op orelse return if (self.device != null) .{ .scl = false, .sda = false } else .{ .scl = true, .sda = true };
        const dt = t -| self.op_at;
        const k = dt / self.op_period;
        const quarter = (dt % self.op_period) * 4 / self.op_period;
        switch (op) {
            .stretch => return .{ .scl = false, .sda = false },
            .stop => return .{ .scl = quarter >= 1, .sda = quarter >= 3 },
            .address, .data => {
                var bit = k;
                if (op == .address) {
                    // (A RESTART first lets SDA up, while SCL is low)
                    if (k == 0) return .{ .scl = quarter >= 1 or self.device == null, .sda = quarter < 2 };
                    bit -= 1;
                }
                const b = (self.sda_bits >> @intCast(8 - @min(bit, 8))) & 1;
                return .{ .scl = quarter >= 2, .sda = b != 0 };
            },
        }
    }

    fn lines(self: *const I2c) u2 {
        const l = self.lineLevels(self.cycle);
        return @as(u2, @intFromBool(l.sda)) << 1 | @intFromBool(l.scl);
    }

    pub fn busy(self: *const I2c) bool {
        return self.op != null;
    }

    /// Runs the master up to system clock cycle `until`; true if SCL's or SDA's level changed.
    pub fn run(self: *I2c, host: anytype, until: u64) bool {
        while (true) {
            if (self.op == null) self.begin(host, self.cycle);
            if (self.op == null or self.done_at > until) break;
            const t = self.done_at;
            self.cycle = t;
            self.finish(host, t);
        }
        if (until > self.cycle) self.cycle = until;
        const l = self.lines();
        defer self.shown_lines = l;
        return l != self.shown_lines;
    }

    fn startOp(self: *I2c, op: Op, t: u64, periods: u64) void {
        self.op = op;
        self.op_at = t;
        self.op_period = self.sclPeriod();
        self.done_at = t + periods * self.op_period;
    }

    /// Starts on the command's byte (at `t`), with what the device answers to it; or, while it
    /// stretches the clock, holds SCL low a period.
    fn beginData(self: *I2c, t: u64) void {
        const cmd = self.tx.peek().?;
        const dev = self.device.?;
        if (cmd & 0x100 != 0) {
            self.read_byte = dev.read(cmd & 0x200 != 0) orelse return self.startOp(.stretch, t, 1);
            // (It ACKs each byte but the last, before a STOP)
            self.sda_bits = @as(u9, self.read_byte) << 1 | @intFromBool(cmd & 0x200 != 0);
        } else {
            self.acked = dev.write(@truncate(cmd)) orelse return self.startOp(.stretch, t, 1);
            self.sda_bits = @as(u9, @as(u8, @truncate(cmd))) << 1 | @intFromBool(!self.acked);
        }
        self.startOp(.data, t, 9);
    }

    /// Starts on the next command, if there is one (at `t`).
    fn begin(self: *I2c, host: anytype, t: u64) void {
        if (!self.enabled() or !self.master()) return;
        const cmd = self.tx.peek() orelse return;
        const is_read = cmd & 0x100 != 0;
        // Reads wait for room for what they read
        if (is_read and self.device != null and self.rx.len == fifo_depth) return;
        self.raw |= activity;
        // A START (or RESTART: asked for, or as the direction changes) and the address first
        if (self.device == null or cmd & 0x400 != 0 or is_read != self.reading) {
            const addr: u7 = @truncate(self.tar);
            self.found = host.i2cFind(self.instance, addr);
            self.sda_bits = @as(u9, addr) << 2 | @as(u9, @intFromBool(is_read)) << 1 | @intFromBool(self.found == null);
            self.startOp(.address, t, 10);
        } else {
            self.beginData(t);
        }
    }

    fn finish(self: *I2c, host: anytype, t: u64) void {
        const op = self.op.?;
        self.op = null;
        switch (op) {
            .address => {
                const cmd = self.tx.peek().?;
                const is_read = cmd & 0x100 != 0;
                const addr: u7 = @truncate(self.tar);
                const dev = self.found orelse {
                    host.i2cLog(self.instance, .{ .no_device = .{ .addr = addr, .read = is_read } });
                    return self.abort(abrt_7b_addr_noack, t);
                };
                host.i2cLog(self.instance, .{ .start = .{ .addr = addr, .read = is_read } });
                // (START_DET is for RESTARTs too)
                self.raw |= start_det;
                if (self.device != null) self.raw |= restart_det;
                dev.start(addr, is_read);
                self.device = dev;
                self.reading = is_read;
                // Then the command's own byte
                self.beginData(t);
            },
            // (The device asked again, as its stretching ends)
            .stretch => self.beginData(t),
            .data => {
                const cmd = self.tx.peek().?;
                const stop = cmd & 0x200 != 0;
                if (cmd & 0x100 != 0) {
                    host.i2cLog(self.instance, .{ .byte = .{ .value = self.read_byte } });
                    if (!self.rx.push(self.read_byte)) self.raw |= rx_over;
                } else {
                    host.i2cLog(self.instance, .{ .byte = .{ .value = @truncate(cmd), .ack = self.acked } });
                    if (!self.acked) return self.abort(abrt_txdata_noack, t);
                }
                _ = self.tx.pop();
                if (stop) self.startOp(.stop, t, 1);
            },
            .stop => {
                if (self.device) |d| d.stop();
                self.device = null;
                self.raw |= stop_det;
                host.i2cLog(self.instance, .stop);
            },
        }
    }

    /// The transfer fails: the TX FIFO is flushed, and a STOP ends it.
    fn abort(self: *I2c, source: u32, t: u64) void {
        self.abrt_source |= source;
        self.raw |= tx_abrt;
        self.tx = .{};
        if (self.device == null) {
            // (No START had reached a device: the STOP goes out at once)
            self.raw |= stop_det;
            return;
        }
        self.startOp(.stop, t, 1);
    }

    // ---- As a slave, a device on the bus ------------------------------------------------------

    pub fn i2cAcks(self: *I2c, addr: u7) bool {
        return self.enabled() and self.slave() and !self.master() and addr == @as(u7, @truncate(self.sar));
    }

    pub fn i2cStart(self: *I2c, addr: u7, is_read: bool) void {
        _ = addr;
        // (START_DET is for RESTARTs too)
        self.raw |= start_det;
        if (self.slave_active) self.raw |= restart_det;
        self.raw |= activity;
        self.slave_active = true;
        self.slave_read = is_read;
        self.rd_req_raised = false;
    }

    pub fn i2cWrite(self: *I2c, byte: u8) ?bool {
        // A full RX FIFO holds the clock
        if (self.rx.len == fifo_depth) return null;
        _ = self.rx.push(byte);
        return true;
    }

    pub fn i2cRead(self: *I2c, last: bool) ?u8 {
        if (self.tx.pop()) |v| {
            self.rd_req_raised = false;
            if (last) self.raw |= rx_done;
            return @truncate(v);
        }
        // Asks for the data, holding the clock until it comes
        if (!self.rd_req_raised) {
            self.raw |= rd_req;
            self.rd_req_raised = true;
        }
        return null;
    }

    pub fn i2cStop(self: *I2c) void {
        self.slave_active = false;
        self.raw |= stop_det;
    }

    // ---- Interrupts and DMA ---------------------------------------------------------------------

    fn rawIntr(self: *const I2c) u32 {
        var v = self.raw & latched;
        if (self.rx.len > self.rx_tl) v |= rx_full;
        if (self.tx.len <= self.tx_tl and (self.con & (1 << 8) == 0 or self.op == null)) v |= tx_empty;
        return v;
    }

    pub fn irqPending(self: *const I2c) bool {
        return self.rawIntr() & self.intr_mask != 0;
    }

    /// DMA requests: TX (room for commands) and RX (data to read).
    pub fn txDreq(self: *const I2c) bool {
        return self.dma_cr & 2 != 0 and self.tx.len <= self.dma_tdlr;
    }
    pub fn rxDreq(self: *const I2c) bool {
        return self.dma_cr & 1 != 0 and self.rx.len > self.dma_rdlr;
    }

    // ---- Registers ----------------------------------------------------------------------------

    fn status(self: *const I2c) u32 {
        var v: u32 = 0;
        if (self.op != null or self.device != null or self.slave_active) v |= 1;
        if (self.tx.len < fifo_depth) v |= 1 << 1;
        if (self.tx.len == 0) v |= 1 << 2;
        if (self.rx.len > 0) v |= 1 << 3;
        if (self.rx.len == fifo_depth) v |= 1 << 4;
        if (self.op != null or self.device != null) v |= 1 << 5;
        if (self.slave_active) v |= 1 << 6;
        return v;
    }

    /// A register, without side effects.
    pub fn peek(self: *const I2c, off: u32) u32 {
        return switch (off) {
            0x00 => self.con,
            0x04 => self.tar,
            0x08 => self.sar,
            0x10 => if (self.rx.peek()) |b| b else 0,
            0x14 => self.ss_hcnt,
            0x18 => self.ss_lcnt,
            0x1c => self.fs_hcnt,
            0x20 => self.fs_lcnt,
            0x2c => self.rawIntr() & self.intr_mask,
            0x30 => self.intr_mask,
            0x34 => self.rawIntr(),
            0x38 => self.rx_tl,
            0x3c => self.tx_tl,
            0x6c => self.enable,
            0x70 => self.status(),
            0x74 => self.tx.len,
            0x78 => self.rx.len,
            0x7c => self.sda_hold,
            0x80 => self.abrt_source,
            0x84 => self.slv_data_nack_only,
            0x88 => self.dma_cr,
            0x8c => self.dma_tdlr,
            0x90 => self.dma_rdlr,
            0x94 => self.sda_setup,
            0x98 => self.ack_general_call,
            0x9c => self.enable & 1,
            0xa0 => self.fs_spklen,
            0xf4 => 0x00ff_ff6e, // 16-deep FIFOs, DMA, up to fast mode plus
            0xf8 => 0x3230_312a,
            0xfc => 0x4457_0140,
            else => 0,
        };
    }

    /// Reads a register: IC_DATA_CMD pops the RX FIFO, and the CLR_ registers clear interrupts.
    pub fn read(self: *I2c, off: u32) u32 {
        const v = self.peek(off);
        switch (off) {
            0x10 => {
                if (self.rx.pop() == null) self.raw |= rx_under;
            },
            0x40 => {
                self.raw &= ~@as(u32, latched);
                self.abrt_source = 0;
            },
            0x44 => self.raw &= ~@as(u32, rx_under),
            0x48 => self.raw &= ~@as(u32, rx_over),
            0x4c => self.raw &= ~@as(u32, tx_over),
            0x50 => self.raw &= ~@as(u32, rd_req),
            0x54 => {
                self.raw &= ~@as(u32, tx_abrt);
                self.abrt_source = 0;
            },
            0x58 => self.raw &= ~@as(u32, rx_done),
            0x5c => self.raw &= ~@as(u32, activity),
            0x60 => self.raw &= ~@as(u32, stop_det),
            0x64 => self.raw &= ~@as(u32, start_det),
            0x68 => self.raw &= ~@as(u32, 1 << 11),
            0xa8 => self.raw &= ~@as(u32, restart_det),
            else => {},
        }
        return v;
    }

    pub fn write(self: *I2c, host: anytype, now: u64, off: u32, val: u32) void {
        _ = self.run(host, now);
        switch (off) {
            0x00 => self.con = val & 0x7ff,
            0x04 => self.tar = val & 0xfff,
            0x08 => self.sar = val & 0x3ff,
            0x10 => {
                // As a slave, only the data byte matters
                if (!self.enabled()) return;
                if (!self.tx.push(@truncate(val & 0x7ff))) self.raw |= tx_over;
            },
            0x14 => self.ss_hcnt = val & 0xffff,
            0x18 => self.ss_lcnt = val & 0xffff,
            0x1c => self.fs_hcnt = val & 0xffff,
            0x20 => self.fs_lcnt = val & 0xffff,
            0x30 => self.intr_mask = val & 0x1fff,
            0x38 => self.rx_tl = val & 0xff,
            0x3c => self.tx_tl = val & 0xff,
            0x6c => {
                const was = self.enabled();
                self.enable = val & 7;
                if (val & 2 != 0) {
                    // ABORT: the transfer ends, with the TX FIFO flushed
                    self.enable &= ~@as(u32, 2);
                    self.abort(1 << 16, now);
                }
                if (was and !self.enabled()) {
                    // Disabled: its FIFOs are emptied, but the command it is working on finishes.
                    // A master whose last command had no STOP goes on holding the bus, and
                    // carries on with the next command once enabled again.
                    const current = if (self.op == .address or self.op == .data) self.tx.peek() else null;
                    self.tx = .{};
                    self.rx = .{};
                    if (current) |c| _ = self.tx.push(c);
                    self.slave_active = false;
                }
            },
            0x7c => self.sda_hold = val,
            0x84 => self.slv_data_nack_only = val & 1,
            0x88 => self.dma_cr = val & 3,
            0x8c => self.dma_tdlr = val & 0xf,
            0x90 => self.dma_rdlr = val & 0xf,
            0x94 => self.sda_setup = val & 0xff,
            0x98 => self.ack_general_call = val & 1,
            0xa0 => self.fs_spklen = val & 0xff,
            else => {},
        }
    }
};

/// The I2C instance and line on a GPIO with the I2C function: SDA on pins 0, 4, ... (I2C0) and
/// 2, 6, ... (I2C1); SCL on the next.
pub fn lineOf(pin: usize) struct { instance: u1, scl: bool } {
    return .{ .instance = @truncate(pin >> 1), .scl = pin & 1 != 0 };
}

// ---- Tests ------------------------------------------------------------------------------------

const TestHost = struct {
    devices: []const i2c_bus.Device,

    pub fn i2cFind(self: *TestHost, instance: u1, addr: u7) ?i2c_bus.Device {
        _ = instance;
        for (self.devices) |d| {
            if (d.acks(addr)) return d;
        }
        return null;
    }

    pub fn i2cLog(_: *TestHost, _: u1, _: LogEvent) void {}
};

const Mem = struct {
    i2c_addr: u7 = 0x50,
    i2c_first: bool = false,
    i2c_reg: u8 = 0,
    regs: [256]u8 = @splat(0),
    const R = i2c_bus.RegisterDevice(@This());
    pub const i2cAcks = R.i2cAcks;
    pub const i2cStart = R.i2cStart;
    pub const i2cWrite = R.i2cWrite;
    pub const i2cRead = R.i2cRead;
    pub const i2cStop = R.i2cStop;
    pub fn readReg(self: *@This(), reg: u8) u8 {
        return self.regs[reg];
    }
    pub fn writeReg(self: *@This(), reg: u8, v: u8) void {
        self.regs[reg] = v;
    }
};

fn runUntil(c: *I2c, h: anytype, bit: u32) u64 {
    var t = c.cycle;
    while (c.rawIntr() & bit == 0) : (t += 10) _ = c.run(h, t);
    return t;
}

test "a master writes to a device, then reads it back with a RESTART" {
    var m: Mem = .{};
    const devs = [_]i2c_bus.Device{i2c_bus.Device.of(Mem, &m)};
    var h: TestHost = .{ .devices = &devs };
    var c: I2c = .{ .instance = 0 };
    c.write(&h, 0, 0x00, 0x165);
    c.write(&h, 0, 0x04, 0x50);
    c.write(&h, 0, 0x6c, 1);
    for ([_]u32{ 0x10, 0xaa, 0x200 | 0xbb }) |cmd| c.write(&h, 0, 0x10, cmd);
    const t = runUntil(&c, &h, stop_det);
    try std.testing.expectEqualSlices(u8, &.{ 0xaa, 0xbb }, m.regs[0x10..0x12]);
    // START + address + 3 bytes + STOP, at about 30 cycles a bit
    try std.testing.expect(t > 30 * (10 + 27) and t < 40 * (10 + 27 + 2));
    _ = c.read(0x60);
    for ([_]u32{ 0x10, 0x100 | 0x400, 0x100 | 0x200 }) |cmd| c.write(&h, t, 0x10, cmd);
    _ = runUntil(&c, &h, stop_det);
    try std.testing.expectEqual(@as(u32, 2), c.read(0x78));
    try std.testing.expectEqual(@as(u32, 0xaa), c.read(0x10));
    try std.testing.expectEqual(@as(u32, 0xbb), c.read(0x10));
    try std.testing.expect(c.peek(0x34) & restart_det != 0);
}

test "a master's SCL and SDA: a START, the address and R/W, each byte and its ACK, and a STOP" {
    var m: Mem = .{};
    const devs = [_]i2c_bus.Device{i2c_bus.Device.of(Mem, &m)};
    var h: TestHost = .{ .devices = &devs };
    var c: I2c = .{ .instance = 0 };
    c.write(&h, 0, 0x04, 0x50);
    c.write(&h, 0, 0x6c, 1);
    try std.testing.expect(c.lineLevels(0).scl and c.lineLevels(0).sda);
    c.write(&h, 0, 0x10, 0x200 | 0xa5);
    // What is on the bus, as a logic analyser decodes it: bits as SCL rises; a START or STOP as
    // SDA falls or rises while SCL is high
    var bits: [32]u1 = undefined;
    var n: usize = 0;
    var starts: usize = 0;
    var stops: usize = 0;
    var last = c.lineLevels(0);
    var changes: usize = 0;
    var t: u64 = 0;
    while (t < 40 * 30) : (t += 1) {
        _ = c.run(&h, t);
        const l = c.lineLevels(t);
        if (l.scl != last.scl or l.sda != last.sda) changes += 1;
        if (l.scl and !last.scl) {
            bits[n] = @intFromBool(l.sda);
            n += 1;
        } else if (l.scl and last.scl and l.sda != last.sda) {
            if (l.sda) stops += 1 else starts += 1;
        }
        last = l;
    }
    try std.testing.expectEqual(@as(usize, 1), starts);
    try std.testing.expectEqual(@as(usize, 1), stops);
    // 0x50 and W, ACKed; 0xa5, ACKed; (SCL rising, with SDA low, for the STOP)
    try std.testing.expectEqualSlices(u1, &.{ 1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0 }, bits[0..n]);
    try std.testing.expect(c.lineLevels(t).scl and c.lineLevels(t).sda);
    try std.testing.expectEqual(@as(u8, 0xa5), m.i2c_reg); // (its first byte: a register)
    // (Its edges are each told of, by when it next runs to)
    try std.testing.expect(changes > 2 * n);
}

test "an address no device ACKs aborts the transfer" {
    var h: TestHost = .{ .devices = &.{} };
    var c: I2c = .{ .instance = 0 };
    c.write(&h, 0, 0x04, 0x3c);
    c.write(&h, 0, 0x6c, 1);
    c.write(&h, 0, 0x10, 0x200);
    _ = runUntil(&c, &h, tx_abrt);
    try std.testing.expectEqual(@as(u32, abrt_7b_addr_noack), c.peek(0x80));
    try std.testing.expect(c.peek(0x34) & (stop_det | tx_empty) == stop_det | tx_empty);
    _ = c.read(0x54);
    try std.testing.expectEqual(@as(u32, 0), c.peek(0x80));
}

test "a master writes to and reads a slave controller, which answers its read request" {
    var s: I2c = .{ .instance = 0, .con = 0, .sar = 0x17 };
    const devs = [_]i2c_bus.Device{i2c_bus.Device.of(I2c, &s)};
    var h: TestHost = .{ .devices = &devs };
    var m: I2c = .{ .instance = 1 };
    s.write(&h, 0, 0x6c, 1);
    m.write(&h, 0, 0x04, 0x17);
    m.write(&h, 0, 0x6c, 1);
    // Writes 0x42, then (with a RESTART, as the direction changes) reads a byte
    m.write(&h, 0, 0x10, 0x42);
    m.write(&h, 0, 0x10, 0x100 | 0x200);
    var t: u64 = 0;
    while (s.rawIntr() & rd_req == 0) : (t += 10) _ = m.run(&h, t);
    try std.testing.expect(s.rawIntr() & (start_det | restart_det | rx_full) == start_det | restart_det | rx_full);
    try std.testing.expectEqual(@as(u32, 0x42), s.read(0x10));
    // The slave's interrupt handler answers; the master, held meanwhile, goes on
    _ = s.read(0x50);
    s.write(&h, t, 0x10, 0x99);
    _ = runUntil(&m, &h, stop_det);
    try std.testing.expectEqual(@as(u32, 0x99), m.read(0x10));
    try std.testing.expect(s.rawIntr() & (stop_det | rx_done) == stop_det | rx_done);
}
