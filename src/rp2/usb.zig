//! The RP2350's USB controller (USBCTRL) as a device, plugged into a USB host. The host resets
//! the bus and enumerates the device, as a computer does; if it is a CDC ACM serial port (as the
//! SDK's stdio_usb makes it), the host opens it (setting DTR), takes what the device sends, and
//! sends it what is typed.
//!
//! The controller's endpoints are in its DPRAM (`dpram`, at `dpram_base`): the 8 bytes of the
//! last SETUP packet, each endpoint's control register (its buffer's offset, double buffering)
//! and buffer control registers (a buffer is AVAILABLE to the controller, FULL of data, and how
//! long). The host acts when it is polled (`poll`), on the buffers the device has made available.

const std = @import("std");

pub const dpram_base = 0x5010_0000;
pub const dpram_size = 4096;
pub const regs_base = 0x5011_0000;
/// USBCTRL_IRQ.
pub const irq = 14;

// SIE_STATUS
const sie_vbus_detected: u32 = 1 << 0;
const sie_suspended: u32 = 1 << 4;
const sie_resume: u32 = 1 << 11;
const sie_connected: u32 = 1 << 16;
const sie_setup_rec: u32 = 1 << 17;
const sie_bus_reset: u32 = 1 << 19;
/// The bits that are cleared by writing 1 to them.
const sie_write_clear: u32 = 0xff8f_1c10;

// SIE_CTRL, MAIN_CTRL, USB_PWR
const sie_pullup_en: u32 = 1 << 16;
const main_controller_en: u32 = 1 << 0;
const main_host_ndevice: u32 = 1 << 1;
const pwr_vbus_detect: u32 = 1 << 2;
const pwr_vbus_detect_override_en: u32 = 1 << 3;

// INTR
const intr_buff_status: u32 = 1 << 4;
const intr_bus_reset: u32 = 1 << 12;
const intr_dev_suspend: u32 = 1 << 14;
const intr_dev_resume: u32 = 1 << 15;
const intr_setup_req: u32 = 1 << 16;
const intr_dev_sof: u32 = 1 << 17;

// An endpoint's buffer control (buffer 0 in the low half, buffer 1 in the high half)
const buf_full: u32 = 1 << 15;
const buf_stall: u32 = 1 << 11;
const buf_available: u32 = 1 << 10;
const buf_len: u32 = 0x3ff;
// An endpoint's control
const ep_double_buffered: u32 = 1 << 30;

/// EP0's buffer, which both directions share.
const ep0_buffer = 0x100;
const ep0_max_packet = 64;

/// What the serial port takes in from what is typed (and the device has not yet taken).
const input_size = 1024;

pub const Usb = struct {
    dpram: [dpram_size]u8 = @splat(0),

    addr_endp: u32 = 0,
    main_ctrl: u32 = 0,
    sie_ctrl: u32 = 0,
    sie_status: u32 = 0,
    int_ep_ctrl: u32 = 0,
    buf_status: u32 = 0,
    ep_abort: u32 = 0,
    ep_stall_arm: u32 = 0,
    nak_poll: u32 = 0,
    muxing: u32 = 0,
    pwr: u32 = 0,
    inte: u32 = 0,
    intf: u32 = 0,
    /// The frame number, and whether a start of frame is to be signalled (each millisecond).
    frame: u11 = 0,
    sof_pending: bool = false,
    last_frame_ms: u64 = 0,

    host: Host = .{},
    input: [input_size]u8 = undefined,
    input_len: usize = 0,

    // ---- Registers ----------------------------------------------------------------------------

    pub fn read32(self: *Usb, off: u32) u32 {
        return switch (off) {
            0x00 => self.addr_endp,
            0x40 => self.main_ctrl,
            0x48 => blk: {
                // SOF_RD: reading it clears the start of frame interrupt
                self.sof_pending = false;
                break :blk self.frame;
            },
            0x4c => self.sie_ctrl,
            0x50 => self.sie_status | (if (self.vbus()) sie_vbus_detected else 0),
            0x54 => self.int_ep_ctrl,
            0x58 => self.buf_status,
            0x60 => self.ep_abort,
            0x64 => self.ep_abort, // EP_ABORT_DONE: at once
            0x68 => self.ep_stall_arm,
            0x6c => self.nak_poll,
            0x74 => self.muxing,
            0x78 => self.pwr,
            0x8c => self.intr(),
            0x90 => self.inte,
            0x94 => self.intf,
            0x98 => self.ints(),
            else => 0,
        };
    }

    /// Writes `val` (the alias's result) to the register at `off`; `raw` is what was written,
    /// which clears the write-1-to-clear bits through any alias.
    pub fn write32(self: *Usb, off: u32, val: u32, raw: u32, alias: u2) void {
        switch (off) {
            0x00 => self.addr_endp = val,
            0x40 => self.main_ctrl = val,
            0x4c => self.sie_ctrl = val,
            0x50 => if (alias != 2) {
                self.sie_status &= ~(raw & sie_write_clear);
            },
            0x54 => self.int_ep_ctrl = val,
            0x58 => if (alias != 2) {
                self.buf_status &= ~raw;
            },
            0x60 => self.ep_abort = val,
            0x68 => self.ep_stall_arm = val,
            0x6c => self.nak_poll = val,
            0x74 => self.muxing = val,
            0x78 => self.pwr = val,
            0x90 => self.inte = val,
            0x94 => self.intf = val,
            else => {},
        }
    }

    fn vbus(self: *const Usb) bool {
        // A host is plugged in: VBUS is there (whether or not the device is told so)
        return self.pwr & pwr_vbus_detect_override_en == 0 or self.pwr & pwr_vbus_detect != 0;
    }

    fn intr(self: *const Usb) u32 {
        var r: u32 = 0;
        if (self.buf_status != 0) r |= intr_buff_status;
        if (self.sie_status & sie_bus_reset != 0) r |= intr_bus_reset;
        if (self.sie_status & sie_suspended != 0) r |= intr_dev_suspend;
        if (self.sie_status & sie_resume != 0) r |= intr_dev_resume;
        if (self.sie_status & sie_setup_rec != 0) r |= intr_setup_req;
        if (self.sof_pending) r |= intr_dev_sof;
        return r;
    }

    fn ints(self: *const Usb) u32 {
        return (self.intr() | self.intf) & self.inte;
    }

    pub fn irqPending(self: *const Usb) bool {
        return self.ints() != 0;
    }

    // ---- DPRAM --------------------------------------------------------------------------------

    fn get(self: *const Usb, off: u32) u32 {
        return std.mem.readInt(u32, self.dpram[off..][0..4], .little);
    }

    fn set(self: *Usb, off: u32, v: u32) void {
        std.mem.writeInt(u32, self.dpram[off..][0..4], v, .little);
    }

    fn bufferControl(ep: u4, in: bool) u32 {
        return 0x80 + @as(u32, ep) * 8 + (if (in) @as(u32, 0) else 4);
    }

    fn endpointControl(ep: u4, in: bool) u32 {
        return 0x08 + (@as(u32, ep) - 1) * 8 + (if (in) @as(u32, 0) else 4);
    }

    /// Where an endpoint's buffer 0 is in the DPRAM.
    fn bufferOffset(self: *const Usb, ep: u4, in: bool) u32 {
        if (ep == 0) return ep0_buffer;
        return self.get(endpointControl(ep, in)) & 0xffc0;
    }

    fn doubleBuffered(self: *const Usb, ep: u4, in: bool) bool {
        return ep != 0 and self.get(endpointControl(ep, in)) & ep_double_buffered != 0;
    }

    fn bufferDone(self: *Usb, ep: u4, in: bool) void {
        self.buf_status |= @as(u32, 1) << @intCast(@as(u32, ep) * 2 + @intFromBool(!in));
    }

    // ---- The host -----------------------------------------------------------------------------

    /// Whether the device can be seen on the bus: its controller is on, as a device, with its
    /// pull-up.
    fn attached(self: *const Usb) bool {
        return self.main_ctrl & main_controller_en != 0 and self.main_ctrl & main_host_ndevice == 0 and
            self.sie_ctrl & sie_pullup_en != 0;
    }

    /// Whether the host has something to do: it is to be polled soon (rather than when the
    /// device next runs).
    pub fn busy(self: *const Usb) bool {
        if (!self.attached()) return self.host.state != .detached;
        return switch (self.host.state) {
            .detached, .resetting, .enumerating => true,
            .open => self.input_len != 0 or self.inPending(),
            .failed => false,
        };
    }

    fn inPending(self: *const Usb) bool {
        const ep = self.host.in_ep;
        if (ep == 0) return false;
        return self.get(bufferControl(ep, true)) & buf_available != 0;
    }

    /// Whether the serial port is open.
    pub fn serialOpen(self: *const Usb) bool {
        return self.host.state == .open and self.host.in_ep != 0;
    }

    /// Queues what is typed, for the device's serial port (if it has one).
    pub fn queueInput(self: *Usb, bytes: []const u8) void {
        if (!self.serialOpen()) return;
        const n = @min(bytes.len, self.input.len - self.input_len);
        @memcpy(self.input[self.input_len..][0..n], bytes[0..n]);
        self.input_len += n;
    }

    /// Runs the host at `now_us`: on with the bus reset and enumeration, or moving data between
    /// the serial port and `out` (which has `serialOut(bytes)`).
    pub fn poll(self: *Usb, now_us: u64, out: anytype) void {
        const h = &self.host;
        if (!self.attached()) {
            if (h.state != .detached) {
                h.* = .{};
                self.sie_status &= ~sie_connected;
            }
            return;
        }
        // A start of frame each millisecond
        const ms = now_us / 1000;
        if (ms != self.last_frame_ms) {
            self.last_frame_ms = ms;
            self.frame +%= 1;
            self.sof_pending = true;
        }
        switch (h.state) {
            .detached => {
                // Plugged in: the host resets the bus
                self.sie_status |= sie_connected | sie_bus_reset;
                h.state = .resetting;
                h.wait_until_us = now_us + 10_000;
            },
            .resetting => {
                if (self.sie_status & sie_bus_reset == 0 and now_us >= h.wait_until_us) {
                    h.state = .enumerating;
                    h.step = 0;
                    self.startRequest();
                }
            },
            .enumerating => switch (self.control()) {
                .busy => {},
                .stalled => h.state = .failed,
                .done => {
                    h.step += 1;
                    if (h.step == Host.steps) h.state = .open else self.startRequest();
                },
            },
            .open => {
                if (h.in_ep != 0) self.takeIn(h.in_ep, out);
                if (h.out_ep != 0 and self.input_len != 0) self.giveOut(h.out_ep);
            },
            .failed => {},
        }
    }

    /// Starts the enumeration's next request.
    fn startRequest(self: *Usb) void {
        const h = &self.host;
        switch (h.step) {
            0 => self.startControl(.{ 0x80, 6, 0, 1, 0, 0, 18, 0 }, &.{}), // GET_DESCRIPTOR (device)
            1 => self.startControl(.{ 0x00, 5, 1, 0, 0, 0, 0, 0 }, &.{}), // SET_ADDRESS 1
            2 => self.startControl(.{ 0x80, 6, 0, 2, 0, 0, 9, 0 }, &.{}), // GET_DESCRIPTOR (configuration)
            3 => {
                // The whole configuration, now its length is known
                const total = @min(std.mem.readInt(u16, h.data[2..4], .little), h.data.len);
                self.startControl(.{ 0x80, 6, 0, 2, 0, 0, @truncate(total), @truncate(total >> 8) }, &.{});
            },
            4 => {
                h.findSerialPort();
                self.startControl(.{ 0x00, 9, 1, 0, 0, 0, 0, 0 }, &.{}); // SET_CONFIGURATION 1
            },
            5 => {
                if (h.in_ep == 0) {
                    // Not a serial port: configured, and nothing more to ask it. The
                    // requests left are the serial port's own, and a device that has no
                    // such port takes them for its own class's -- a camera stalls on them
                    h.step = Host.steps;
                    h.state = .open;
                    return;
                }
                // SET_LINE_CODING: 115200 baud, 8N1
                self.startControl(.{ 0x21, 0x20, 0, 0, h.cdc_interface, 0, 7, 0 }, &.{ 0x00, 0xc2, 0x01, 0x00, 0, 0, 8 });
            },
            // SET_CONTROL_LINE_STATE: DTR and RTS (the terminal is open)
            6 => self.startControl(.{ 0x21, 0x22, 3, 0, h.cdc_interface, 0, 0, 0 }, &.{}),
            else => {},
        }
    }

    fn startControl(self: *Usb, setup: [8]u8, out_data: []const u8) void {
        const h = &self.host;
        @memcpy(self.dpram[0..8], &setup);
        self.sie_status |= sie_setup_rec;
        h.setup = setup;
        h.len = 0;
        @memcpy(h.out_data[0..out_data.len], out_data);
        h.out_len = out_data.len;
        const want = std.mem.readInt(u16, setup[6..8], .little);
        h.stage = if (want == 0) .status_in else if (setup[0] & 0x80 != 0) .data_in else .data_out;
    }

    const ControlResult = enum { busy, done, stalled };

    /// Moves the control transfer on, as far as the device has let it.
    fn control(self: *Usb) ControlResult {
        const h = &self.host;
        const want = std.mem.readInt(u16, h.setup[6..8], .little);
        const in_ctrl = bufferControl(0, true);
        const out_ctrl = bufferControl(0, false);
        // The device has not taken the SETUP packet yet
        if (self.sie_status & sie_setup_rec != 0) return .busy;
        while (true) switch (h.stage) {
            .data_in => {
                const c = self.get(in_ctrl);
                if (c & buf_stall != 0) return .stalled;
                if (c & buf_available == 0 or c & buf_full == 0) return .busy;
                const n = @min(c & buf_len, h.data.len - h.len);
                @memcpy(h.data[h.len..][0..n], self.dpram[ep0_buffer..][0..n]);
                h.len += n;
                self.set(in_ctrl, c & ~(buf_available | buf_full));
                self.bufferDone(0, true);
                if (n < ep0_max_packet or h.len >= want) h.stage = .status_out;
                return .busy;
            },
            .data_out => {
                const c = self.get(out_ctrl);
                if (c & buf_stall != 0) return .stalled;
                if (c & buf_available == 0) return .busy;
                const n = @min(@min(c & buf_len, ep0_max_packet), h.out_len - h.len);
                @memcpy(self.dpram[ep0_buffer..][0..n], h.out_data[h.len..][0..n]);
                h.len += n;
                self.set(out_ctrl, (c & ~(buf_available | buf_len)) | buf_full | n);
                self.bufferDone(0, false);
                if (h.len >= h.out_len) h.stage = .status_in;
                return .busy;
            },
            .status_in => {
                // A zero length packet from the device
                const c = self.get(in_ctrl);
                if (c & buf_stall != 0) return .stalled;
                if (c & buf_available == 0) return .busy;
                self.set(in_ctrl, c & ~(buf_available | buf_full));
                self.bufferDone(0, true);
                return .done;
            },
            .status_out => {
                // A zero length packet to the device
                const c = self.get(out_ctrl);
                if (c & buf_stall != 0) return .stalled;
                if (c & buf_available == 0) return .busy;
                self.set(out_ctrl, (c & ~(buf_available | buf_len)) | buf_full);
                self.bufferDone(0, false);
                return .done;
            },
        };
    }

    /// Takes what the device has made ready to send on bulk IN endpoint `ep`.
    fn takeIn(self: *Usb, ep: u4, out: anytype) void {
        const bc = bufferControl(ep, true);
        var c = self.get(bc);
        const base = self.bufferOffset(ep, true);
        var took = false;
        const halves: u5 = if (self.doubleBuffered(ep, true)) 2 else 1;
        for (0..halves) |half| {
            const shift: u5 = @intCast(half * 16);
            const b = c >> shift;
            if (b & buf_available == 0 or b & buf_full == 0) break;
            const n = b & buf_len;
            const at = base + @as(u32, @intCast(half)) * 64;
            if (at + n <= self.dpram.len) out.serialOut(self.dpram[at..][0..n]);
            c &= ~((buf_available | buf_full) << shift);
            took = true;
        }
        if (!took) return;
        self.set(bc, c);
        self.bufferDone(ep, true);
    }

    /// Sends what is typed on bulk OUT endpoint `ep`, if the device is ready for it.
    fn giveOut(self: *Usb, ep: u4) void {
        const bc = bufferControl(ep, false);
        const c = self.get(bc);
        if (c & buf_available == 0 or c & buf_full != 0) return;
        const n: u32 = @intCast(@min(@min(c & buf_len, self.host.out_max), self.input_len));
        const at = self.bufferOffset(ep, false);
        if (at + n > self.dpram.len) return;
        @memcpy(self.dpram[at..][0..n], self.input[0..n]);
        std.mem.copyForwards(u8, self.input[0 .. self.input_len - n], self.input[n..self.input_len]);
        self.input_len -= n;
        self.set(bc, (c & ~(buf_available | buf_len)) | buf_full | n);
        self.bufferDone(ep, false);
    }
};

const Host = struct {
    state: State = .detached,
    wait_until_us: u64 = 0,
    /// Which of the enumeration's requests it is on.
    step: u8 = 0,

    // The control transfer under way
    setup: [8]u8 = @splat(0),
    stage: Stage = .status_in,
    data: [512]u8 = undefined,
    len: usize = 0,
    out_data: [16]u8 = undefined,
    out_len: usize = 0,

    // The serial port: its communications interface, and its data endpoints
    cdc_interface: u8 = 0,
    in_ep: u4 = 0,
    out_ep: u4 = 0,
    out_max: u16 = 64,

    /// The enumeration's requests: up to opening the serial port.
    const steps = 7;

    const State = enum { detached, resetting, enumerating, open, failed };
    const Stage = enum { data_in, data_out, status_in, status_out };

    /// Finds a CDC ACM serial port in the configuration descriptor (in `data`).
    fn findSerialPort(self: *Host) void {
        const desc = self.data[0..self.len];
        var i: usize = 0;
        var class: u8 = 0;
        while (i + 2 <= desc.len) {
            const len = desc[i];
            if (len < 2 or i + len > desc.len) break;
            switch (desc[i + 1]) {
                4 => if (len >= 9) {
                    // An interface: CDC communications (2), or CDC data (10)
                    class = desc[i + 5];
                    if (class == 2 and self.in_ep == 0) self.cdc_interface = desc[i + 2];
                },
                5 => if (len >= 7 and class == 10 and desc[i + 3] & 3 == 2) {
                    // A bulk endpoint of the data interface
                    const addr = desc[i + 2];
                    const num: u4 = @truncate(addr);
                    if (addr & 0x80 != 0) {
                        if (self.in_ep == 0) self.in_ep = num;
                    } else if (self.out_ep == 0) {
                        self.out_ep = num;
                        self.out_max = std.mem.readInt(u16, desc[i + 4 ..][0..2], .little);
                    }
                },
                else => {},
            }
            i += len;
        }
    }
};

test "a USB device with no serial port is left alone once it is configured" {
    var usb: Usb = .{};
    usb.host.state = .enumerating;
    usb.host.step = 5;
    // Nothing a serial port needs turned up in the configuration: a camera, say
    usb.host.in_ep = 0;
    usb.startRequest();

    try std.testing.expectEqual(Host.State.open, usb.host.state);
    // Not one of the serial port's own requests, which it would take for its class's
    try std.testing.expectEqual(@as(u32, 0), usb.sie_status & sie_setup_rec);
}
