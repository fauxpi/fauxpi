//! An SPI device on four GPIOs rather than on one of the chip's SPI controllers: what the
//! firmware bit-bangs, with PIO or by hand. It watches the chip select and the clock, takes the
//! bits the controller sends on each rising edge, and drives the device's own bits back out on
//! each falling one — mode 0, which is what the examples that do this use.
//!
//! A byte the device answers with goes out over the byte after the one that asked for it, as it
//! must on real hardware: nothing can answer a byte while it is still arriving.

const std = @import("std");
const pin_watch = @import("pin_watch.zig");
const spi_bus = @import("spi_bus.zig");

pub const PinSpi = struct {
    /// The device the bytes are for, once there is one to give them to.
    device: ?spi_bus.Device = null,
    pins: ?spi_bus.Pins = null,
    /// Its chip select, its clock, and the two data lines: the controller's out and the
    /// device's.
    cs_pin: u6 = 17,
    clk_pin: u6 = 18,
    mosi_pin: u6 = 19,
    miso_pin: u6 = 16,

    selected: bool = false,
    clk_high: bool = false,
    /// The bits of the byte coming in, and how many there are.
    shift: u8 = 0,
    bits: u4 = 0,
    /// The byte going out, and how much of it is left to go.
    out: u8 = 0xff,
    out_bits: u4 = 0,

    pub fn pinsPoll(self: *PinSpi, levels: u64, now_ns: u64) ?u64 {
        _ = now_ns;
        const selected = levels >> self.cs_pin & 1 == 0;
        const clk = levels >> self.clk_pin & 1 != 0;
        defer {
            self.selected = selected;
            self.clk_high = clk;
        }
        if (selected != self.selected) {
            self.shift = 0;
            self.bits = 0;
            self.out = 0xff;
            self.out_bits = 0;
            if (self.pins) |p| p.drive(self.miso_pin, if (selected) true else null);
            if (self.device) |d| d.select(selected);
            return null;
        }
        if (!selected) return null;
        if (clk and !self.clk_high) {
            self.shift = self.shift << 1 | @intFromBool(levels >> self.mosi_pin & 1 != 0);
            self.bits += 1;
            if (self.bits == 8) {
                self.bits = 0;
                // Its answer is what goes out over the byte that follows this one
                self.out = if (self.device) |d| @truncate(d.transfer(self.shift, 8)) else 0xff;
                self.out_bits = 8;
                self.shift = 0;
            }
        }
        if (!clk and self.clk_high) self.bitOut();
        return null;
    }

    /// Puts the next bit of the byte going out on the device's line, most significant first.
    fn bitOut(self: *PinSpi) void {
        const p = self.pins orelse return;
        if (self.out_bits == 0) {
            p.drive(self.miso_pin, true);
            return;
        }
        self.out_bits -= 1;
        p.drive(self.miso_pin, self.out >> @intCast(self.out_bits) & 1 != 0);
    }

    pub fn watcher(self: *PinSpi) pin_watch.Watcher {
        return .of(PinSpi, self);
    }
};
