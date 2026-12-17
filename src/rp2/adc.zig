//! The RP2350's ADC: a 12-bit converter on GPIOs 26 to 29 (channels 0 to 3; the QFN-60 package)
//! and the temperature sensor (channel 4). A conversion takes 96 cycles of its 48 MHz clock: one
//! at a time, or one after another (paced by its divider, and round-robin over channels), into
//! RESULT and an 8-deep FIFO that can interrupt and pace DMA.
//!
//! Conversions never fail (ERR is never set).

const std = @import("std");

pub const base = 0x400a_0000;
/// ADC_IRQ_FIFO.
pub const irq = 35;
pub const dreq = 48;
pub const num_channels = 5;

/// clk_adc against clk_sys (48 MHz and 150 MHz): a conversion's 96 cycles are 300 system cycles.
const sys_per_adc_num = 25;
const sys_per_adc_den = 8;
const conversion_cycles = 96 * sys_per_adc_num / sys_per_adc_den;

/// What the ADC needs from the chip around it: `host.adcInput(channel)`, the level on an input
/// (0 to 4095).
pub const Adc = struct {
    cs: u32 = 0,
    result: u16 = 0,
    fcs: u32 = 0,
    div: u32 = 0,
    inte: bool = false,
    intf: bool = false,
    fifo: [8]u16 = @splat(0),
    fifo_len: u4 = 0,
    fifo_head: u3 = 0,
    /// The channel being converted, and when its conversion ends (a system clock cycle).
    converting: ?u4 = null,
    done_at: u64 = 0,
    /// For START_MANY with a divider: when its pacing started, and (in 256ths of an ADC clock
    /// cycle since then) when it next starts a conversion.
    pace_from: u64 = 0,
    pace_at: u64 = 0,
    /// The system clock cycle it has run to.
    cycle: u64 = 0,

    fn enabled(self: *const Adc) bool {
        return self.cs & 1 != 0;
    }
    fn many(self: *const Adc) bool {
        return self.cs & 8 != 0;
    }
    fn ainsel(self: *const Adc) u4 {
        return @truncate(self.cs >> 12);
    }
    fn paced(self: *const Adc) bool {
        return self.div != 0;
    }
    fn thresh(self: *const Adc) u4 {
        return @truncate(self.fcs >> 24);
    }

    /// When the next pacing tick starts a conversion.
    fn nextPace(self: *const Adc) u64 {
        return self.pace_from + (self.pace_at * sys_per_adc_num + 256 * sys_per_adc_den - 1) / (256 * sys_per_adc_den);
    }

    /// When something next happens: a conversion ends, or the divider starts one.
    pub fn nextEvent(self: *const Adc) ?u64 {
        var at: ?u64 = if (self.converting != null) self.done_at else null;
        if (self.enabled() and self.many() and self.paced()) at = @min(at orelse self.nextPace(), self.nextPace());
        return at;
    }

    /// Runs the ADC up to system clock cycle `until`.
    pub fn run(self: *Adc, host: anytype, until: u64) void {
        while (self.nextEvent()) |t| {
            if (t > until) break;
            if (self.converting != null and self.done_at == t) {
                self.finish(host);
                // Back to back: the next starts at once
                if (self.enabled() and self.many() and !self.paced()) self.start(t);
            }
            if (self.enabled() and self.many() and self.paced() and self.nextPace() == t) {
                if (self.converting == null) self.start(t);
                self.pace_at += 256 * (1 + (self.div >> 8)) + (self.div & 0xff);
            }
        }
        if (until > self.cycle) self.cycle = until;
    }

    fn start(self: *Adc, t: u64) void {
        self.converting = self.ainsel();
        self.done_at = t + conversion_cycles;
    }

    fn finish(self: *Adc, host: anytype) void {
        const ch = self.converting.?;
        self.converting = null;
        const v: u16 = if (ch < num_channels) host.adcInput(ch) else 0;
        self.result = v;
        if (self.fcs & 1 != 0) {
            if (self.fifo_len == self.fifo.len) {
                self.fcs |= 1 << 11; // OVER
            } else {
                const shifted = if (self.fcs & 2 != 0) v >> 4 else v;
                self.fifo[self.fifo_head +% @as(u3, @truncate(self.fifo_len))] = shifted;
                self.fifo_len += 1;
            }
        }
        // Round robin: on to the next channel whose bit is set
        const rr: u32 = (self.cs >> 16) & 0x1ff;
        if (rr != 0) {
            var next = ch;
            for (0..9) |_| {
                next = if (next >= 8) 0 else next + 1;
                if (rr >> next & 1 != 0) break;
            }
            self.cs = (self.cs & ~@as(u32, 0xf000)) | (@as(u32, next) << 12);
        }
    }

    fn pop(self: *Adc) u16 {
        if (self.fifo_len == 0) {
            self.fcs |= 1 << 10; // UNDER
            return 0;
        }
        const v = self.fifo[self.fifo_head];
        self.fifo_head +%= 1;
        self.fifo_len -= 1;
        return v;
    }

    fn intr(self: *const Adc) bool {
        return self.fifo_len >= self.thresh();
    }

    pub fn irqPending(self: *const Adc) bool {
        return (self.intr() and self.inte) or self.intf;
    }

    /// Whether DMA can take a sample.
    pub fn dreqReady(self: *const Adc) bool {
        return self.fcs & 8 != 0 and self.fifo_len > 0;
    }

    fn csValue(self: *const Adc) u32 {
        var v = self.cs & ~@as(u32, 0x104);
        if (self.enabled() and self.converting == null) v |= 1 << 8; // READY
        return v;
    }

    fn fcsValue(self: *const Adc) u32 {
        var v = self.fcs & 0x0f00_0c0f;
        v |= @as(u32, self.fifo_len) << 16;
        if (self.fifo_len == self.fifo.len) v |= 1 << 9;
        if (self.fifo_len == 0) v |= 1 << 8;
        return v;
    }

    /// A register, without side effects (FIFO is not popped).
    pub fn peek(self: *const Adc, off: u32) u32 {
        return switch (off) {
            0x00 => self.csValue(),
            0x04 => self.result,
            0x08 => self.fcsValue(),
            0x0c => if (self.fifo_len > 0) self.fifo[self.fifo_head] else 0,
            0x10 => self.div,
            0x14 => @intFromBool(self.intr()),
            0x18 => @intFromBool(self.inte),
            0x1c => @intFromBool(self.intf),
            0x20 => @intFromBool(self.irqPending()),
            else => 0,
        };
    }

    pub fn read(self: *Adc, off: u32) u32 {
        if (off == 0x0c) return self.pop();
        return self.peek(off);
    }

    /// A write at system clock cycle `now` of `val` (the atomic alias's result), or `raw` (what was
    /// written).
    pub fn write(self: *Adc, host: anytype, now: u64, off: u32, val: u32, raw: u32) void {
        self.run(host, now);
        switch (off) {
            0x00 => {
                const was_many = self.many();
                self.cs = (self.cs & (1 << 10)) | (val & 0x01ff_f00b);
                if (raw & (1 << 10) != 0) self.cs &= ~@as(u32, 1 << 10);
                if (!self.enabled()) return;
                if (self.many() and !was_many) {
                    // Free running: the first conversion now, then as paced
                    self.pace_from = now;
                    self.pace_at = 0;
                    if (self.converting == null and !self.paced()) self.start(now);
                }
                if (val & 4 != 0 and !self.many() and self.converting == null) self.start(now);
            },
            0x08 => {
                const keep = self.fcs & 0x0c00 & ~(raw & 0x0c00); // OVER and UNDER: write 1 to clear
                self.fcs = (val & 0x0f00_000f) | keep;
            },
            0x10 => {
                self.div = val & 0xff_ffff;
                self.pace_from = now;
                self.pace_at = 0;
            },
            0x18 => self.inte = val & 1 != 0,
            0x1c => self.intf = val & 1 != 0,
            else => {},
        }
    }
};

/// The temperature sensor's voltage at `celsius`, in millivolts: 706 mV at 27°C, 1.721 mV less
/// each degree warmer.
pub fn sensorMillivolts(celsius: f32) u16 {
    return @intFromFloat(@round(@max(0, 706 - (celsius - 27) * 1.721)));
}

/// The level (0 to 4095) of `mv` millivolts, against the 3.3 V reference.
pub fn fromMillivolts(mv: u32) u16 {
    return @intCast(@min(4095, mv * 4096 / 3300));
}

// ---- Tests ------------------------------------------------------------------------------------

const TestHost = struct {
    pub fn adcInput(self: *TestHost, ch: u4) u16 {
        _ = self;
        return 100 * @as(u16, ch) + 1;
    }
};

test "a single conversion takes 2 us, and leaves READY low until it ends" {
    var a: Adc = .{};
    var h: TestHost = .{};
    a.write(&h, 0, 0x00, 1 | 2 << 12, 1 | 2 << 12);
    try std.testing.expect(a.peek(0x00) & (1 << 8) != 0);
    a.write(&h, 10, 0x00, 1 | 2 << 12 | 4, 1 | 2 << 12 | 4);
    try std.testing.expect(a.peek(0x00) & (1 << 8) == 0);
    a.run(&h, 309);
    try std.testing.expect(a.peek(0x00) & (1 << 8) == 0);
    a.run(&h, 310);
    try std.testing.expect(a.peek(0x00) & (1 << 8) != 0);
    try std.testing.expectEqual(@as(u32, 201), a.peek(0x04));
}

test "free running, round robin, into the FIFO with its threshold interrupt" {
    var a: Adc = .{};
    var h: TestHost = .{};
    a.write(&h, 0, 0x08, 1 | 3 << 24, 0); // FIFO on, threshold 3
    a.write(&h, 0, 0x18, 1, 1);
    // Channels 1 and 2 by turns, starting on 0; paced every 150 ADC cycles (468.75 cycles)
    a.write(&h, 0, 0x10, 149 << 8, 0);
    a.write(&h, 0, 0x00, 1 | 8 | 0b110 << 16, 0);
    a.run(&h, 1000);
    // Starts at 0, 469, 938: two done by 1000
    try std.testing.expectEqual(@as(u32, 2), (a.peek(0x08) >> 16) & 0xf);
    try std.testing.expect(!a.irqPending());
    a.run(&h, 1300);
    try std.testing.expect(a.irqPending());
    try std.testing.expectEqual(@as(u32, 1), a.read(0x0c));
    try std.testing.expectEqual(@as(u32, 101), a.read(0x0c));
    try std.testing.expectEqual(@as(u32, 201), a.read(0x0c));
    try std.testing.expect(!a.irqPending());
    _ = a.read(0x0c);
    try std.testing.expect(a.peek(0x08) & (1 << 10) != 0); // UNDER
    // Back to back without a divider: a sample every 300 cycles, overflowing the FIFO
    a.write(&h, 1300, 0x00, 1, 1);
    a.write(&h, 1300, 0x10, 0, 0);
    a.write(&h, 1300, 0x00, 1 | 8, 1 | 8);
    a.run(&h, 1300 + 300 * 9);
    try std.testing.expect(a.peek(0x08) & (1 << 9) != 0); // FULL
    try std.testing.expect(a.peek(0x08) & (1 << 11) != 0); // OVER
}
