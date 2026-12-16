const std = @import("std");
const i2c_bus = @import("i2c_bus.zig");

/// The Raspberry Pi Touch Display on the DSI connector, as the guest sees it: the chips on its
/// I2C bus (the display bus `i2c_csi_dsi`, BSC0 muxed onto GPIO 44/45 or 28/29).
///
/// The original Touch Display (7", 800x480) has:
/// - a Toshiba TC358762 DSI-to-DPI bridge, set up over DSI (see `vc4/dsi.zig`);
/// - an Atmel ATtiny at 0x45 that powers the panel and bridge and dims the backlight
///   (`raspberrypi,7inch-touchscreen-panel-regulator`);
/// - a FocalTech FT5406 touch controller at 0x38 (`edt,edt-ft5506`, polled: no interrupt line).
///
/// The firmware finds it with `display_auto_detect=1` and applies `vc4-kms-dsi-7inch`.
///
/// Touch Display 2 (not simulated yet) would be a `Model` of its own: a 720x1280 portrait panel
/// on an Ilitek ILI9881C (DSI commands, not a bridge), a different power controller at 0x45
/// (`raspberrypi,touchscreen-panel-regulator-v2`) and a Goodix GT911 touch controller at 0x5d;
/// the firmware's auto-detect applies `vc4-kms-dsi-ili9881-7inch` for it.
pub const TouchDisplay = struct {
    pub const Model = enum {
        /// The original 7" Touch Display, 800x480.
        original,

        pub fn width(self: Model) u16 {
            return switch (self) {
                .original => 800,
            };
        }

        pub fn height(self: Model) u16 {
            return switch (self) {
                .original => 480,
            };
        }

        /// The overlay the firmware applies when it detects the display.
        pub fn overlayName(self: Model) []const u8 {
            return switch (self) {
                .original => "vc4-kms-dsi-7inch",
            };
        }
    };

    pub const attiny_addr: u7 = 0x45;
    pub const touch_addr: u7 = 0x38;

    // ATtiny registers
    const REG_ID: u8 = 0x80;
    const REG_PORTB: u8 = 0x82;
    const REG_PWM: u8 = 0x86;
    const PB_LCD_MAIN: u8 = 1 << 7;
    /// The ATtiny firmware revision (0xde is version 1, 0xc3 version 2).
    const attiny_id: u8 = 0xde;

    // FT5406 touch report: device mode, gesture, number of touches, then 6 bytes for each point
    const max_points = 10;
    const point_len = 6;
    const report_len = 3 + max_points * point_len;
    const TOUCH_EVENT_UP: u8 = 1;
    const TOUCH_EVENT_ON: u8 = 2;

    model: Model = .original,

    attiny_regs: [256]u8 = attinyReset(),
    touch_regs: [256]u8 = @splat(0),

    /// The register each chip's next byte is read from or written to.
    attiny_ptr: u8 = 0,
    touch_ptr: u8 = 0,
    /// Whether the next byte written is a register number.
    write_first: bool = true,
    /// The chip the transfer on the bus is with.
    addr: u7 = 0,
    /// The touch report being read, taken when a read starts at register 0.
    report: [report_len]u8 = @splat(0xff),

    /// A finger (the pointer) on the screen, in panel pixels.
    touching: bool = false,
    touch_x: u16 = 0,
    touch_y: u16 = 0,
    /// A lift not yet reported.
    lift_pending: bool = false,

    fn attinyReset() [256]u8 {
        var r: [256]u8 = @splat(0);
        r[REG_ID] = attiny_id;
        // Lit by the firmware at boot, until the guest's driver takes it over
        r[REG_PORTB] = PB_LCD_MAIN;
        r[REG_PWM] = 0xff;
        return r;
    }

    /// Whether a chip answers at `addr`.
    pub fn acks(_: *const TouchDisplay, addr: u7) bool {
        return addr == attiny_addr or addr == touch_addr;
    }

    pub fn beginWrite(self: *TouchDisplay, _: u7) void {
        self.write_first = true;
    }

    pub fn writeByte(self: *TouchDisplay, addr: u7, byte: u8) void {
        const ptr = if (addr == attiny_addr) &self.attiny_ptr else &self.touch_ptr;
        if (self.write_first) {
            ptr.* = byte;
            self.write_first = false;
            return;
        }
        switch (addr) {
            attiny_addr => if (ptr.* != REG_ID) {
                self.attiny_regs[ptr.*] = byte;
            },
            touch_addr => self.touch_regs[ptr.*] = byte,
            else => {},
        }
        ptr.* +%= 1;
    }

    pub fn beginRead(self: *TouchDisplay, addr: u7) void {
        if (addr == touch_addr and self.touch_ptr == 0) self.takeReport();
    }

    // ---- On an I2C bus ----

    pub fn i2cAcks(self: *TouchDisplay, addr: u7) bool {
        return self.acks(addr);
    }
    pub fn i2cStart(self: *TouchDisplay, addr: u7, is_read: bool) void {
        self.addr = addr;
        if (is_read) self.beginRead(addr) else self.beginWrite(addr);
    }
    pub fn i2cWrite(self: *TouchDisplay, byte: u8) ?bool {
        self.writeByte(self.addr, byte);
        return true;
    }
    pub fn i2cRead(self: *TouchDisplay, last: bool) ?u8 {
        _ = last;
        return self.readByte(self.addr);
    }
    pub fn i2cStop(self: *TouchDisplay) void {
        _ = self;
    }
    pub fn i2cDevice(self: *TouchDisplay) i2c_bus.Device {
        return i2c_bus.Device.of(TouchDisplay, self);
    }

    pub fn readByte(self: *TouchDisplay, addr: u7) u8 {
        switch (addr) {
            // Each read is of one register, set by the write before it
            attiny_addr => return self.attiny_regs[self.attiny_ptr],
            touch_addr => {
                const reg = self.touch_ptr;
                self.touch_ptr +%= 1;
                if (reg < report_len) return self.report[reg];
                return self.touch_regs[reg];
            },
            else => return 0xff,
        }
    }

    fn takeReport(self: *TouchDisplay) void {
        self.report = @splat(0xff);
        self.report[0] = 0; // Normal operating mode
        self.report[1] = 0; // No gesture
        self.report[2] = 0;
        const event: ?u8 = if (self.touching) TOUCH_EVENT_ON else if (self.lift_pending) TOUCH_EVENT_UP else null;
        if (event) |e| {
            if (self.touching) self.report[2] = 1;
            self.lift_pending = false;
            const p = self.report[3..][0..point_len];
            p[0] = (e << 6) | @as(u8, @truncate(self.touch_x >> 8));
            p[1] = @truncate(self.touch_x);
            p[2] = @as(u8, @truncate(self.touch_y >> 8)) & 0x0f; // Touch id 0
            p[3] = @truncate(self.touch_y);
            p[4] = 0; // Weight
            p[5] = 0; // Area
        }
    }

    /// Puts a finger down, moves it, or (`down` false) lifts it, at panel pixel `x`, `y`.
    pub fn setTouch(self: *TouchDisplay, down: bool, x: u16, y: u16) void {
        if (down) {
            self.touch_x = @min(x, self.model.width() - 1);
            self.touch_y = @min(y, self.model.height() - 1);
        } else if (self.touching) {
            self.lift_pending = true;
        }
        self.touching = down;
    }

    /// Whether the backlight is on (the panel's power on, and not dimmed to nothing).
    pub fn lit(self: *const TouchDisplay) bool {
        return (self.attiny_regs[REG_PORTB] & PB_LCD_MAIN) != 0 and self.attiny_regs[REG_PWM] != 0;
    }

    /// The backlight's brightness, 0 to 255.
    pub fn brightness(self: *const TouchDisplay) u8 {
        return if (self.lit()) self.attiny_regs[REG_PWM] else 0;
    }
};

fn writeRegs(d: *TouchDisplay, addr: u7, bytes: []const u8) void {
    d.beginWrite(addr);
    for (bytes) |b| d.writeByte(addr, b);
}

test "the ATtiny reports its id and takes the backlight level" {
    var d: TouchDisplay = .{};
    writeRegs(&d, TouchDisplay.attiny_addr, &.{0x80});
    d.beginRead(TouchDisplay.attiny_addr);
    try std.testing.expectEqual(@as(u8, 0xde), d.readByte(TouchDisplay.attiny_addr));
    try std.testing.expect(d.lit());
    writeRegs(&d, TouchDisplay.attiny_addr, &.{ 0x86, 0 });
    try std.testing.expect(!d.lit());
    writeRegs(&d, TouchDisplay.attiny_addr, &.{ 0x86, 0x80 });
    try std.testing.expectEqual(@as(u8, 0x80), d.brightness());
}

test "the FT5406 reports a touch, then its lift, then nothing" {
    var d: TouchDisplay = .{};
    const a = TouchDisplay.touch_addr;
    var buf: [9]u8 = undefined;
    const readReport = struct {
        fn f(td: *TouchDisplay, out: *[9]u8) void {
            writeRegs(td, a, &.{0});
            td.beginRead(a);
            for (out) |*b| b.* = td.readByte(a);
        }
    }.f;

    d.setTouch(true, 700, 300);
    readReport(&d, &buf);
    try std.testing.expectEqual(@as(u8, 1), buf[2]);
    try std.testing.expectEqual(@as(u8, 2), buf[3] >> 6);
    try std.testing.expectEqual(@as(u16, 700), (@as(u16, buf[3] & 0x0f) << 8) | buf[4]);
    try std.testing.expectEqual(@as(u16, 300), (@as(u16, buf[5] & 0x0f) << 8) | buf[6]);

    d.setTouch(false, 0, 0);
    readReport(&d, &buf);
    try std.testing.expectEqual(@as(u8, 0), buf[2]);
    try std.testing.expectEqual(@as(u8, 1), buf[3] >> 6);

    readReport(&d, &buf);
    try std.testing.expectEqual(@as(u8, 3), buf[3] >> 6);
}
