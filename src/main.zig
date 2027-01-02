const std = @import("std");
const builtin = @import("builtin");
pub const host_posix = @import("host/posix.zig");

pub const fat32 = @import("boot/fat32.zig");
pub const fdt = @import("boot/fdt.zig");
pub const loader = @import("boot/loader.zig");

pub const mmu = @import("cpu/mmu.zig");
pub const vfp = @import("cpu/vfp.zig");
pub const cp14 = @import("cpu/cp14.zig");
pub const neon = @import("cpu/neon.zig");
pub const decoder = @import("cpu/decoder.zig");
pub const cortex_m = @import("cpu/cortex_m.zig");
pub const hazard3 = @import("cpu/hazard3.zig");
pub const rp2 = @import("rp2/rp2.zig");
pub const rp2_uf2 = @import("rp2/uf2.zig");
const headless = @import("app/headless.zig");
pub const arm1176 = @import("cpu/arm1176.zig");
pub const atomic_ram = @import("cpu/atomic_ram.zig");

pub const intc = @import("bcm283x/intc.zig");
pub const local_intc = @import("bcm283x/local_intc.zig");
pub const timer = @import("bcm283x/timer.zig");
pub const mailbox = @import("bcm283x/mailbox.zig");
pub const cprman = @import("bcm283x/cprman.zig");
pub const pm = @import("bcm283x/pm.zig");
pub const gpio = @import("bcm283x/gpio.zig");
pub const uart = @import("bcm283x/uart.zig");
pub const dma = @import("bcm283x/dma.zig");
pub const qcow2 = @import("boot/qcow2.zig");
pub const sdhost = @import("bcm283x/sdhost.zig");
pub const cyw43430 = @import("devices/cyw43430.zig");
const cyw43_gspi = @import("devices/cyw43_gspi.zig");
pub const pin_devices = @import("devices/pin_devices.zig");
pub const wpa2 = @import("devices/wpa2.zig");
pub const bluetooth = @import("devices/bluetooth.zig");
pub const mphi = @import("bcm283x/mphi.zig");
pub const i2c = @import("bcm283x/i2c.zig");
pub const soc_audio = @import("bcm283x/audio.zig");
pub const bcm2835 = @import("bcm283x/bcm2835.zig");
pub const smp = @import("bcm283x/smp.zig");
pub const smi = @import("bcm283x/smi.zig");
pub const touch_display = @import("devices/touch_display.zig");

pub const hid = @import("usb/hid.zig");
pub const usb_net = @import("usb/net.zig");
pub const dwc2 = @import("usb/dwc2.zig");

pub const vc4_format = @import("vc4/format.zig");
pub const vc4_texture = @import("vc4/texture.zig");
pub const vc4_qpu = @import("vc4/qpu.zig");
pub const vc4_qpu_sim = @import("vc4/qpu_sim.zig");
pub const vc4_gl_renderer = @import("vc4/gl_renderer.zig");
pub const vc4_gpu_draw = @import("vc4/gpu_draw.zig");
pub const vc4_qpu_to_shader = @import("vc4/qpu_to_shader.zig");
pub const vc4_metal_renderer = @import("vc4/metal_renderer.zig");
pub const vc4_v3d = @import("vc4/v3d.zig");
pub const vc4_v3d42 = @import("vc4/v3d42.zig");
pub const vc4_qpu42 = @import("vc4/qpu42.zig");
pub const vc4_qpu42_sim = @import("vc4/qpu42_sim.zig");
pub const vc4_v3d42_mmu = @import("vc4/v3d42_mmu.zig");
pub const vc4_v3d42_texture = @import("vc4/v3d42_texture.zig");
pub const vc4_astc = @import("vc4/astc.zig");
pub const vc4_v3d42_cl = @import("vc4/v3d42_cl.zig");
pub const vc4_v3d42_shader = @import("vc4/v3d42_shader.zig");
pub const vc4_v3d42_draw = @import("vc4/v3d42_draw.zig");
pub const vc4_v3d42_frame = @import("vc4/v3d42_frame.zig");
pub const vc4_v3d42_csd = @import("vc4/v3d42_csd.zig");
pub const vc4_hdmi_pi4 = @import("vc4/hdmi_pi4.zig");
pub const profile = @import("profile.zig");
pub const vc4_hvs = @import("vc4/hvs.zig");
pub const vc4_pv = @import("vc4/pixelvalve.zig");
pub const vc4_hdmi = @import("vc4/hdmi.zig");
pub const vc4_dsi = @import("vc4/dsi.zig");

pub const ui_board = @import("ui/board.zig");
pub const ui_gpio_model = @import("ui/gpio_model.zig");
pub const ui_canvas = @import("ui/canvas.zig");
pub const ui_board_state = @import("ui/board_state.zig");
pub const ui_board_drawing = @import("ui/board_drawing.zig");
pub const ui_device_drawing = @import("ui/device_drawing.zig");
pub const ui_window_ui = @import("ui/window_ui.zig");
const SignalTrace = @import("ui/signal_trace.zig").SignalTrace;
pub const window = @import("app/window.zig");
pub const portal = @import("app/portal.zig");
pub const app_audio = @import("app/audio.zig");

const Bcm2835 = bcm2835.Bcm2835;
const Cpu = arm1176.Arm1176(Bcm2835);

/// What a finished run leaves behind for a test to read. A test drives the whole simulator, so
/// it has no chip of its own to look at and no stdout it can watch: this is where what UART0
/// sent is left for it.
pub const RunObserved = struct {
    /// Room for a guest that reports rather than answers: the oracle prints a line per register,
    /// and a buffer that truncated it would turn a wrong value into a missing one.
    uart_tx: [2048]u8 = @splat(0),
    uart_tx_len: usize = 0,
    /// How many pixels the display is showing that are not black, filled in headless.
    screen_pixels: usize = 0,
    /// How many bands of lit scanlines it is showing, which is how many rows of text.
    screen_rows: usize = 0,
    /// How tall the tallest of those bands is, which is how tall a row of the report is drawn.
    screen_row_px: usize = 0,
    /// How many of its pixels are green, which is the colour a good reading is drawn in.
    screen_green: usize = 0,
    /// How many are the tag's blue, which is the colour that is not itself read backwards.
    screen_tag_blue: usize = 0,
    /// Pixels the report drew in its colour for a reading that is wrong. Counting these is what
    /// makes a test fail when the board gets as far as drawing and the thing it drew is bad news:
    /// the number of rows and the amount of green both survive a report that is all complaint.
    screen_red: usize = 0,
    /// Which rows carried that colour, one bit each, counted from the top. A reading is the only
    /// thing the oracle produces, and whether a particular one is good is the only question worth
    /// asking of it; a count of red pixels says a report is unhappy without saying about what.
    screen_bad_rows: u32 = 0,

    /// A conversation to have with the guest over its own Ethernet, for a guest that answers
    /// commands rather than reporting: each request is sent as a UDP datagram once the one before
    /// it has been answered, and the answers are kept.
    ///
    /// This exists because the oracle is no longer a program that prints what it found. It is a
    /// board that waits to be told what to read, so the only way to test it is to tell it
    /// something -- which means a test has to be able to put a datagram on the wire mid-run and
    /// see what comes back. Nothing in the simulator proper does that.
    requests: []const []const u8 = &.{},
    replies: [8][512]u8 = undefined,
    reply_lens: [8]usize = @splat(0),
    answered: usize = 0,
    sent: usize = 0,
    /// Whether the guest has been heard beaconing, which is what says it has reached its loop.
    /// Sending before that would be sending to a board that is still bringing its link up.
    beaconed: bool = false,
    beacon: [128]u8 = @splat(0),
    beacon_len: usize = 0,
    net: ?*usb_net.VirtualNetwork = null,
    /// How many of the guest's DHCP messages the network swallows before it answers any. The
    /// default of none is an attentive network; a test that wants to watch a board cope with an
    /// inattentive one sets it.
    dhcp_ignore: u32 = 0,
    /// Whether the board has been asked who holds its address, and whether it said. A client that
    /// cannot resolve the address never puts its datagram on the wire, so a board that answers
    /// nothing is reachable only by broadcasting at the whole segment.
    arp_asked: bool = false,
    arp_answered: bool = false,
    /// How many answers it sent in all. The board is asked twice -- once about an address that is
    /// not its own -- and exactly one of those deserves a reply.
    arp_replies: u32 = 0,

    /// Which port the test speaks from. Any port but the board's own does.
    const client_port: u16 = 40000;
    const board_port: u16 = 9000;

    pub fn reply(self: *const RunObserved, i: usize) []const u8 {
        return self.replies[i][0..self.reply_lens[i]];
    }

    pub fn heardBeacon(self: *const RunObserved) []const u8 {
        return self.beacon[0..self.beacon_len];
    }

    /// Picks the UDP payload, source port and destination port out of a frame the guest sent.
    fn guestUdp(frame: []const u8) ?struct { src: u16, dst: u16, data: []const u8 } {
        if (frame.len < 42) return null;
        if (std.mem.readInt(u16, frame[12..14], .big) != 0x0800) return null;
        const ip_at: usize = 14;
        const ihl: usize = @as(usize, frame[ip_at] & 0x0f) * 4;
        if (frame[ip_at] >> 4 != 4 or ihl < 20) return null;
        if (frame[ip_at + 9] != 17) return null;
        const udp_at = ip_at + ihl;
        if (udp_at + 8 > frame.len) return null;
        const length: usize = std.mem.readInt(u16, frame[udp_at + 4 ..][0..2], .big);
        if (length < 8 or udp_at + length > frame.len) return null;
        return .{
            .src = std.mem.readInt(u16, frame[udp_at..][0..2], .big),
            .dst = std.mem.readInt(u16, frame[udp_at + 2 ..][0..2], .big),
            .data = frame[udp_at + 8 .. udp_at + length],
        };
    }

    fn onFrame(ctx: *anyopaque, frame: []const u8) void {
        const self: *RunObserved = @ptrCast(@alignCast(ctx));
        if (frame.len >= 42 and frame[12] == 0x08 and frame[13] == 0x06) {
            const network = self.net orelse return;
            const mine = network.defaultGuestIp();
            if (frame[20] == 0 and frame[21] == 2) {
                self.arp_replies += 1;
                if (std.mem.eql(u8, frame[28..32], &mine)) self.arp_answered = true;
            }
            return;
        }
        const udp = guestUdp(frame) orelse return;
        if (udp.dst == board_port and udp.src == board_port) {
            if (!self.beaconed) {
                self.beacon_len = @min(udp.data.len, self.beacon.len);
                @memcpy(self.beacon[0..self.beacon_len], udp.data[0..self.beacon_len]);
            }
            self.beaconed = true;
            return;
        }
        if (udp.dst != client_port) return;
        if (self.answered >= self.sent or self.answered >= self.replies.len) return;
        const n = @min(udp.data.len, self.replies[self.answered].len);
        @memcpy(self.replies[self.answered][0..n], udp.data[0..n]);
        self.reply_lens[self.answered] = n;
        self.answered += 1;
    }

    /// Called as the simulation runs: attaches the tap the first time, then sends the next request
    /// when the one before it has been answered. One in flight at a time, so that a reply can only
    /// belong to the request it follows.
    pub fn pump(self: *RunObserved, network: *usb_net.VirtualNetwork) void {
        if (self.requests.len == 0) return;
        if (self.net == null) {
            self.net = network;
            network.setTap(self, onFrame);
            network.dhcp_ignore_first = self.dhcp_ignore;
        }
        if (!self.beaconed) return;
        // Asked once every command has been answered, by which point the board is certain to hold
        // the address the question is about.
        if (self.sent == self.requests.len and self.answered == self.sent and !self.arp_asked) {
            self.arp_asked = true;
            // The router's address first, which is not the board's to claim and must go
            // unanswered. Before the board's own, so that a wrong answer is on the wire ahead of
            // the right one rather than after the run has already finished.
            askWhoHas(network, network.gatewayIp());
            askWhoHas(network, network.defaultGuestIp());
        }
        if (self.sent >= self.requests.len or self.sent != self.answered) return;
        network.sendUdpPacket(
            network.gatewayIp(),
            client_port,
            network.defaultGuestIp(),
            board_port,
            self.requests[self.sent],
        );
        self.sent += 1;
    }

    /// Broadcasts a request for whoever holds the board's address, the way a client's own stack
    /// does before it will send anything to it.
    fn askWhoHas(network: *usb_net.VirtualNetwork, target: [4]u8) void {
        const mine = network.gatewayMac();
        const my_ip = network.gatewayIp();
        var frame: [60]u8 = @splat(0);
        @memset(frame[0..6], 0xff);
        @memcpy(frame[6..12], &mine);
        std.mem.writeInt(u16, frame[12..14], 0x0806, .big);
        std.mem.writeInt(u16, frame[14..16], 1, .big);
        std.mem.writeInt(u16, frame[16..18], 0x0800, .big);
        frame[18] = 6;
        frame[19] = 4;
        std.mem.writeInt(u16, frame[20..22], 1, .big);
        @memcpy(frame[22..28], &mine);
        @memcpy(frame[28..32], &my_ip);
        @memcpy(frame[38..42], &target);
        network.enqueueRxFrame(&frame);
    }

    pub fn done(self: *const RunObserved) bool {
        return self.requests.len != 0 and self.answered == self.requests.len and self.arp_answered;
    }
};

const CliOptions = struct {
    sd_path: ?[]const u8 = null,
    board_model: ?ui_board_state.BoardModel = null,
    width: u16 = 1280,
    height: u16 = 720,
    power: bool = false,
    /// Plug the Touch Display into the display connector.
    touch_display: bool = false,
    /// Plug a BMP280 sensor into the I2C1 pins.
    i2c_bmp280: bool = false,
    /// In the window, what a Pi's UARTs send goes to stdout too (it always does headless).
    uart_stdout: bool = false,
    /// `--hdmi-size` was given: in the window, it overrides the HDMI resolution set (unsaved).
    hdmi_size_given: bool = false,
    headless: bool = false,
    /// Run a Pico or Pico 2 (`pico_board`) with this firmware instead of a Raspberry Pi.
    pico_uf2: ?[]const u8 = null,
    pico_board: headless.Board = .pico_2,
    pico_wires: [8][]const u8 = undefined,
    pico_wire_count: usize = 0,
    /// Devices on the Pico's pins.
    pico_devices: [8]headless.PinDevice = undefined,
    pico_device_count: usize = 0,
    max_steps: u64 = 0,
    /// Filled in when the run ends, for a test. Never set from the command line.
    observed: ?*RunObserved = null,
    /// A card the caller already holds, used in place of reading `sd_path`: a test builds one
    /// and has no reason to put it on the filesystem first. Never set from the command line.
    sd_image: ?[]const u8 = null,
    sequential_cores: bool = false,
    strict: bool = false,
    clock: ClockMode = .realtime,
    /// Where to write where the time went (`profile.zig`), when the run ends.
    profile_path: ?[]const u8 = null,
    /// `--type`: a short text to type on the emulated USB keyboard, for a headless guest that has
    /// no one at the keys.
    type_text: ?[]const u8 = null,
    /// Security of the emulated Wi-Fi access point, and its WPA2 passphrase (the board settings'
    /// while null)
    wifi_security: ?ui_board_state.WifiSecurity = null,
    wifi_password: ?[]const u8 = null,
};

/// Longest a parallel slice runs with `--clock realtime` (see `Smp.slice_deadline_ns`). A guest timer
/// due sooner ends it earlier.
const parallel_slice_us: u64 = 100;
/// Shortest parallel slice, so a timer that is overdue but can't interrupt yet (masked) can't stall progress.
const min_slice_us: u64 = 20;

const ClockMode = enum {
    /// Guest time follows the host's monotonic clock, and idle cores sleep in real time.
    realtime,
    /// Guest time advances by instructions executed (~256 per us) and skips over idle periods,
    /// so a `--max-steps` run is reproducible and boots without waiting in real time.
    instructions,
};

/// Maps host time onto the guest's 1 MHz system timer for `--clock realtime`.
const RealtimeClock = struct {
    /// Host time at which guest time was 0.
    base_ns: u64,

    /// Host stalls longer than this (suspend, a debugger, heavy host load) are absorbed instead
    /// of replayed in one step, which would fire the guest watchdog and every pending timer at once.
    const max_step_us: u64 = 250_000;

    fn start(now_ns: u64) RealtimeClock {
        return .{ .base_ns = now_ns };
    }

    /// Returns how many microseconds guest time (`guest_us`) must advance to catch up with the host.
    fn ticks(self: *RealtimeClock, now_ns: u64, guest_us: u64) u64 {
        const target_us = (now_ns -| self.base_ns) / 1000;
        const delta = target_us -| guest_us;
        if (delta > max_step_us) {
            self.base_ns += (delta - max_step_us) * 1000;
            return max_step_us;
        }
        return delta;
    }
};

fn readSdImageLinux(allocator: std.mem.Allocator, path: []const u8) ![]u8 {
    // Ensure simulated SD card is at least 256 MiB so guest OSes have room
    // to grow the boot partition and format a /data partition.
    return readFileWithMinSizeLinux(allocator, path, 256 * 1024 * 1024);
}

fn readFileWithMinSizeLinux(allocator: std.mem.Allocator, path: []const u8, min_size: usize) ![]u8 {
    const fd = try host_posix.openRead(path);
    defer host_posix.close(fd);

    const file_size: usize = @intCast(try host_posix.lseekEnd(fd));
    host_posix.lseekSet(fd, 0);

    const alloc_size = @max(file_size, min_size);
    const buf = try allocator.alloc(u8, alloc_size);
    errdefer allocator.free(buf);

    var off: usize = 0;
    while (off < file_size) {
        const n = host_posix.read(fd, buf[off..file_size]) catch return error.FileReadFailed;
        if (n == 0) break;
        off += n;
    }
    if (alloc_size > off) {
        @memset(buf[off..alloc_size], 0);
    }
    return buf[0..alloc_size];
}

fn monotonicNs() u64 {
    return host_posix.monotonicNs();
}

fn parseHdmiSize(spec: []const u8) ?struct { width: u16, height: u16 } {
    const sep = std.mem.indexOfAny(u8, spec, "xX") orelse return null;
    const w = std.fmt.parseInt(u16, spec[0..sep], 10) catch return null;
    const h = std.fmt.parseInt(u16, spec[sep + 1 ..], 10) catch return null;
    if (w == 0 or h == 0) return null;
    return .{ .width = w, .height = h };
}

/// Whether FauxPi runs in a snap, where it can open only the files the user picks through the
/// desktop's file chooser, so not an SD card image named on the command line.
fn isSandboxed(environ: std.process.Environ) bool {
    if (builtin.os.tag == .linux) {
        return std.process.Environ.getPosix(environ, "SNAP_NAME") != null;
    } else return false;
}

fn printUsage(sandboxed: bool) void {
    host_posix.writeStdout(
        \\Usage: fauxpi [options]
        \\
        \\Options:
        \\
    );
    if (!sandboxed) host_posix.writeStdout(
        \\  --sd <path>         Insert a Raspberry Pi SD card image (FAT32 + rootfs)
        \\
    );
    host_posix.writeStdout(
        \\  --power             Start with the 5V power supply connected
        \\  --model <model>     Board to emulate: zero, zero-w, zero-2-w, 1a+, 1b+, 3a+, 3b+ (default), 4b,
        \\                      400, pico-2
        \\  --hdmi-size <WxH>   HDMI output size in pixels (default: 1280x720; in the window,
        \\                      overriding the board settings)
        \\  --touch-display     Plug the Touch Display into the display (DSI) connector
        \\  --i2c-bmp280        Plug a BMP280 sensor into the I2C1 pins (GPIO2 and 3), at 0x76
        \\  --uart-stdout       Also write what a Pi's UART0 and UART1 send to stdout (the window
        \\                      shows them in its tabs; headless, they always go to stdout)
        \\  --wifi-security <s> Security of the emulated Wi-Fi network: wpa2 (default) or open,
        \\                      overriding the board settings
        \\  --wifi-password <p> WPA2 passphrase <p> (8-63 characters) of the emulated Wi-Fi network,
        \\                      overriding the board settings (default: raspberry)
        \\
    );
    if (!sandboxed) host_posix.writeStdout(
        \\  --headless          Run without opening a desktop window (needs --sd)
        \\  --pico <file.uf2>   Run a Raspberry Pi Pico with this firmware, without a window:
        \\                      UART0 on stdout, GPIO changes on stderr
        \\  --pico-w <file.uf2> The same, on a Raspberry Pi Pico W
        \\  --pico2 <file.uf2>  The same, on a Raspberry Pi Pico 2
        \\  --pico2-w <file.uf2> The same, on a Raspberry Pi Pico 2 W
        \\  --pico-wire <a>-<b> Wire the Pico's GPIO pins a and b together (repeatable)
        \\  --pico-i2c <dev>@<bus>[/<addr>]
        \\                      Put a device on a Pico's I2C bus (i2c0 or i2c1), on the pins its
        \\                      firmware has it (at hex address <addr>, if not its usual)
        \\  --pico-spi <dev>@<bus>[,<cs>][,dc<n>][,busy<n>]
        \\                      Put a device on a Pico's SPI bus (spi0 or spi1), selected by GPIO
        \\                      <cs> (if not the bus's chip select); a display's D/C and BUSY
        \\                      pins on GPIO <n> (if not GP8 and GP13)
        \\  --pico-uart <dev>@<bus>
        \\                      Put a device on a Pico's UART (uart0 or uart1), on the pins its
        \\                      firmware has it
        \\  --pico-gpio <dev>@gpio[/<addr>][,data<n>][,clk<n>][,a<n>][,b<n>]
        \\                      Wire a device to a Pico's GPIOs, on no bus of the chip's: its own
        \\                      pins on GPIO <n> each (if not the ones it usually has). An I2C
        \\                      device's SDA and SCL are its data and clk pins, bit-banged
        \\  --devices           List the devices there are to put on a bus
        \\  --max-steps <n>     Stop simulation after <n> ARM instructions
        \\  --clock <mode>      Guest clock: realtime (default) follows the host clock; instructions
        \\                      counts executed instructions and skips idle time (reproducible --max-steps runs)
        \\  --sequential-cores  Run all emulated cores on one host thread (deterministic)
        \\  --strict            Stop if the guest uses firmware calls or peripherals fauxpi does not emulate
        \\  --profile <file>    Write where the time went (JSON) to <file> when the run ends; headless runs
        \\                      compose the display too, as a window would
        \\  --type <text>       Type <text> on the USB keyboard, once a second while the guest has it
        \\                      open, for a headless run with no one at the keys (letters, digits,
        \\                      space, return)
        \\  --v3d <mode>        Where V3D draws: gpu (default; vertices shaded on the GPU too),
        \\                      gpu-fragments (vertices shaded on the CPU) or cpu
        \\  --help              Show this help message
        \\
    );
}

/// A WPA2 passphrase is 8 to 63 characters of printable ASCII (32..126)
/// Each device there is to put on a bus: what to call it, which buses it can be on, and what it
/// is, so the list need not be repeated in the usage.
fn printDevices() void {
    var buf: [4096]u8 = undefined;
    var n: usize = 0;
    inline for (comptime std.enums.values(pin_devices.Kind)) |k| if (!comptime k.wireless()) {
        var buses: [20]u8 = undefined;
        var b: usize = 0;
        for (k.buses()) |bus| {
            if (b != 0) {
                buses[b] = '/';
                b += 1;
            }
            const name = @tagName(bus);
            @memcpy(buses[b..][0..name.len], name);
            b += name.len;
        }
        const line = std.fmt.bufPrint(buf[n..], "  {s: <12} {s: <13} {s}\n", .{ @tagName(k), buses[0..b], k.about() }) catch "";
        n += line.len;
    };
    host_posix.writeStdout(buf[0..n]);
}

fn isPrintableAscii(s: []const u8) bool {
    for (s) |c| if (c < 32 or c > 126) return false;
    return true;
}

pub fn main(init: std.process.Init.Minimal) u8 {
    var gpa_state: std.heap.DebugAllocator(.{}) = .init;
    defer _ = gpa_state.deinit();
    const gpa = gpa_state.allocator();

    var opts: CliOptions = .{};
    var args = if (builtin.os.tag == .windows)
        (init.args.iterateAllocator(gpa) catch return 1)
    else
        init.args.iterate();
    defer if (builtin.os.tag == .windows) args.deinit();
    _ = args.next(); // program name
    const sandboxed = isSandboxed(init.environ);

    while (args.next()) |arg| {
        if (sandboxed and (std.mem.eql(u8, arg, "--sd") or std.mem.eql(u8, arg, "--headless"))) {
            std.debug.print("{s} is not available in the snap, which can't open SD card images named " ++
                "on the command line: choose the card in FauxPi's window instead\n", .{arg});
            return 1;
        } else if (std.mem.eql(u8, arg, "--sd")) {
            opts.sd_path = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--power")) {
            opts.power = true;
        } else if (std.mem.eql(u8, arg, "--model")) {
            const m = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
            if (std.mem.eql(u8, m, "zero") or std.mem.eql(u8, m, "pi_zero")) {
                opts.board_model = .pi_zero;
            } else if (std.mem.eql(u8, m, "zero-w") or std.mem.eql(u8, m, "pi_zero_w")) {
                opts.board_model = .pi_zero_w;
            } else if (std.mem.eql(u8, m, "zero-2-w") or std.mem.eql(u8, m, "pi_zero_2_w")) {
                opts.board_model = .pi_zero_2_w;
            } else if (std.mem.eql(u8, m, "1a+") or std.mem.eql(u8, m, "pi_1_a_plus")) {
                opts.board_model = .pi_1_a_plus;
            } else if (std.mem.eql(u8, m, "1b+") or std.mem.eql(u8, m, "pi_1_b_plus")) {
                opts.board_model = .pi_1_b_plus;
            } else if (std.mem.eql(u8, m, "3a+") or std.mem.eql(u8, m, "pi_3_a_plus")) {
                opts.board_model = .pi_3_a_plus;
            } else if (std.mem.eql(u8, m, "3b+") or std.mem.eql(u8, m, "pi_3_b_plus")) {
                opts.board_model = .pi_3_b_plus;
            } else if (std.mem.eql(u8, m, "4b") or std.mem.eql(u8, m, "pi_4_b")) {
                opts.board_model = .pi_4_b;
            } else if (std.mem.eql(u8, m, "400") or std.mem.eql(u8, m, "pi_400")) {
                opts.board_model = .pi_400;
            } else if (std.mem.eql(u8, m, "pico-2") or std.mem.eql(u8, m, "pico_2")) {
                opts.board_model = .pico_2;
            } else {
                std.debug.print("Unknown model: {s} (expected zero, zero-w, zero-2-w, 1a+, 1b+, 3a+, 3b+, 4b, 400 or pico-2)\n", .{m});
                return 1;
            }
        } else if (std.mem.eql(u8, arg, "--touch-display")) {
            opts.touch_display = true;
        } else if (std.mem.eql(u8, arg, "--i2c-bmp280")) {
            opts.i2c_bmp280 = true;
        } else if (std.mem.eql(u8, arg, "--uart-stdout")) {
            opts.uart_stdout = true;
        } else if (std.mem.eql(u8, arg, "--hdmi-size")) {
            const s = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
            const sz = parseHdmiSize(s) orelse {
                std.debug.print("Invalid --hdmi-size '{s}' (expected <width>x<height>, e.g. 1280x720)\n", .{s});
                return 1;
            };
            opts.width = sz.width;
            opts.height = sz.height;
            opts.hdmi_size_given = true;
        } else if (std.mem.eql(u8, arg, "--wifi-security")) {
            const v = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
            opts.wifi_security = if (std.mem.eql(u8, v, "wpa2"))
                .wpa2_personal
            else if (std.mem.eql(u8, v, "open"))
                .open
            else {
                std.debug.print("Unknown --wifi-security '{s}' (expected wpa2 or open)\n", .{v});
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--wifi-password")) {
            const p = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
            if (p.len < 8 or p.len > 63 or !isPrintableAscii(p)) {
                std.debug.print("Invalid --wifi-password (expected 8 to 63 printable ASCII characters)\n", .{});
                return 1;
            }
            opts.wifi_password = p;
        } else if (std.mem.eql(u8, arg, "--headless")) {
            opts.headless = true;
        } else if (picoFlag(arg)) |board| {
            opts.pico_board = board;
            opts.pico_uf2 = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--pico-wire")) {
            if (opts.pico_wire_count == opts.pico_wires.len) return 1;
            opts.pico_wires[opts.pico_wire_count] = args.next() orelse return 1;
            opts.pico_wire_count += 1;
        } else if (std.mem.eql(u8, arg, "--pico-i2c") or std.mem.eql(u8, arg, "--pico-spi") or std.mem.eql(u8, arg, "--pico-gpio") or std.mem.eql(u8, arg, "--pico-uart")) {
            if (opts.pico_device_count == opts.pico_devices.len) return 1;
            const dev = args.next() orelse return 1;
            const bus: pin_devices.Bus = if (std.mem.eql(u8, arg, "--pico-spi"))
                .spi
            else if (std.mem.eql(u8, arg, "--pico-gpio"))
                .gpio
            else if (std.mem.eql(u8, arg, "--pico-uart"))
                .uart
            else
                .i2c;
            opts.pico_devices[opts.pico_device_count] = .{ .bus = bus, .spec = dev };
            opts.pico_device_count += 1;
        } else if (std.mem.eql(u8, arg, "--max-steps")) {
            const s = args.next() orelse return 1;
            opts.max_steps = std.fmt.parseInt(u64, s, 10) catch return 1;
        } else if (std.mem.eql(u8, arg, "--clock")) {
            const c = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
            opts.clock = std.meta.stringToEnum(ClockMode, c) orelse {
                std.debug.print("Unknown clock: {s} (expected realtime or instructions)\n", .{c});
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--sequential-cores")) {
            opts.sequential_cores = true;
        } else if (std.mem.eql(u8, arg, "--strict")) {
            opts.strict = true;
        } else if (std.mem.eql(u8, arg, "--profile")) {
            opts.profile_path = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--type")) {
            opts.type_text = args.next() orelse {
                printUsage(sandboxed);
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--v3d")) {
            const m = args.next() orelse "";
            vc4_v3d.V3d.draw_mode = std.meta.stringToEnum(vc4_v3d.V3d.Mode, m) orelse if (std.mem.eql(u8, m, "gpu-fragments")) .gpu_fragments else {
                std.debug.print("--v3d takes gpu, gpu-fragments or cpu\n", .{});
                return 1;
            };
        } else if (std.mem.eql(u8, arg, "--devices")) {
            printDevices();
            return 0;
        } else if (std.mem.eql(u8, arg, "--help")) {
            printUsage(sandboxed);
            return 0;
        } else {
            std.debug.print("Unknown option: {s}\n", .{arg});
            printUsage(sandboxed);
            return 1;
        }
    }

    // Guest-visible randomness must repeat too for `--clock instructions` runs to be reproducible.
    host_posix.deterministic_random = opts.clock == .instructions;

    if (opts.pico_uf2) |path| {
        var threaded: std.Io.Threaded = .init(gpa, .{ .environ = init.environ });
        defer threaded.deinit();
        var host_name_buf: [64]u8 = undefined;
        const host_name = host_posix.hostName(&host_name_buf);
        const wifi = wifiSecurity(null, opts);
        headless.run(gpa, threaded.io(), .{
            .board = opts.pico_board,
            .uf2_path = path,
            .max_steps = opts.max_steps,
            .wires = opts.pico_wires[0..opts.pico_wire_count],
            .devices = opts.pico_devices[0..opts.pico_device_count],
            .wifi_name = if (host_name.len != 0) host_name else "FauxPi",
            .wifi_security = wifi.security,
            .wifi_password = wifi.password,
        }) catch |err| {
            std.debug.print("fauxpi error: {s}\n", .{@errorName(err)});
            return 1;
        };
        return 0;
    }

    if (opts.headless and opts.sd_path == null) {
        printUsage(sandboxed);
        return 1;
    }
    if (opts.wifi_security == .open and opts.wifi_password != null) {
        std.debug.print("--wifi-password needs WPA2, not --wifi-security open\n", .{});
        return 1;
    }

    if (opts.headless and opts.board_model != null and opts.board_model.?.isMicrocontroller()) {
        std.debug.print("A Pico runs headless with --pico <file.uf2> (--pico-w, --pico2 or --pico2-w for the others)\n", .{});
        return 1;
    }

    runSimulator(gpa, init.environ, opts) catch |err| {
        std.debug.print("fauxpi error: {s}\n", .{@errorName(err)});
        return 1;
    };
    return 0;
}

fn loadGuestBoot(
    gpa: std.mem.Allocator,
    opts: CliOptions,
    /// The HDMI monitor's resolution.
    hdmi_size: [2]u16,
    ram: []u8,
    soc: *Bcm2835,
    sd_qcow2: ?*qcow2.Qcow2Disk,
    sd_image_buf: ?[]u8,
    board_model: ui_board_state.BoardModel,
    board_serial: u64,
    mac_address: [6]u8,
    wifi_mac_address: [6]u8,
) !loader.BootResult {
    const saved_hdr_ext_mask = soc.gpio.ext_mask & gpio.Gpio.HEADER_PIN_MASK;
    const saved_hdr_ext_level = soc.gpio.ext_level & gpio.Gpio.HEADER_PIN_MASK;
    const net_io = soc.usb.hid.net.io;
    soc.usb.hid.net.deinit();
    soc.sdhci.wifi.deinit();
    soc.genet.net.deinit();
    @memset(ram[0..@min(board_model.ramBytes(), ram.len)], 0);
    soc.initInPlace(ram, hdmi_size[0], hdmi_size[1]);
    soc.usb.hid.net.io = net_io;
    soc.sdhci.wifi.net.io = net_io;
    soc.genet.net.io = net_io;
    soc.mailbox.fb_allocated = true;
    soc.gpio.ext_mask = (soc.gpio.ext_mask & ~gpio.Gpio.HEADER_PIN_MASK) | saved_hdr_ext_mask;
    soc.gpio.ext_level = (soc.gpio.ext_level & ~gpio.Gpio.HEADER_PIN_MASK) | saved_hdr_ext_level;
    soc.setSoc(board_model.soc());
    soc.setBoardRam(board_model.ramBytes(), loader.default_gpu_mem_bytes);
    soc.setHdmiConnected(true);
    soc.placeFirmwareFramebuffer();
    soc.mailbox.board_revision = board_model.boardRevision();
    soc.mailbox.board_serial = board_serial;
    soc.mailbox.mac_address = if (board_model.hasWireless()) wifi_mac_address else mac_address;
    soc.usb.hid.setHubKind(board_model.hubKind());
    // A Pi 4's sockets come off its own host controller, with no hub chip between.
    soc.usb.hid.direct_ports = board_model.soc().hasPcie();
    soc.usb.hid.net.guest_mac = mac_address;
    soc.sdhci.wireless_enabled = board_model.hasWireless();
    soc.sdhci.wifi.mac_address = wifi_mac_address;
    soc.sdhci.wifi.chip = switch (board_model) {
        .pi_3_a_plus, .pi_3_b_plus, .pi_4_b => .cyw43455,
        else => .cyw43430,
    };
    // Wi-Fi scans find one open access point, named after this machine
    var host_name_buf: [64]u8 = undefined;
    const host_name = host_posix.hostName(&host_name_buf);
    soc.sdhci.wifi.setAccessPointName(if (host_name.len != 0) host_name else "FauxPi");
    syncWifiSecurity(soc, null, opts);
    soc.bt.enabled = board_model.hasWireless();
    soc.bt.chip = switch (board_model) {
        .pi_3_a_plus, .pi_3_b_plus, .pi_4_b => .bcm4345c0,
        else => .bcm43430a1,
    };
    soc.bt.bd_addr = bluetooth.hciOrder(bluetooth.addressFromWifiMac(wifi_mac_address));
    soc.bt.peer_count = 0;
    inline for (comptime std.enums.values(bluetooth.PeerKind)) |k| {
        _ = soc.bt.addPeer(.{ .kind = k, .addr = bluetooth.Peer.addressFor(soc.bt.bd_addr, k) });
    }

    const dsi_display: ?@TypeOf(soc.touch_display.model) = if (soc.dsi_connected) soc.touch_display.model else null;
    const fb_size: [2]u32 = .{ soc.mailbox.fb_width, soc.mailbox.fb_height };
    const boot_res = if (sd_qcow2) |disk| blk: {
        soc.sdhost.attachQcow2(disk);
        const boot_vol = try disk.readBootVolumeAlloc(gpa);
        defer gpa.free(boot_vol);
        break :blk try loader.loadFromSdImageWithDisplay(gpa, soc.ram, boot_vol, board_model, dsi_display, fb_size);
    } else if (sd_image_buf) |img| blk: {
        soc.sdhost.attachMutableSlice(img);
        break :blk try loader.loadFromSdImageWithDisplay(gpa, soc.ram, img, board_model, dsi_display, fb_size);
    } else return error.MissingSdImage;

    soc.mailbox.setBoardClocks(board_model.clocks());
    if (boot_res.core_clock_fixed) soc.mailbox.fixCoreClock(250_000_000);
    // (As the firmware leaves them)
    if (boot_res.uart_pins) |u| for ([_]u6{ 14, 15 }) |pin| soc.gpio.setPinFunction(pin, if (u == .pl011) .alt0 else .alt5);

    const wifi_mac_opt: ?[6]u8 = if (board_model.hasWireless()) wifi_mac_address else null;
    _ = try loader.applyBoardConfigToRamDtb(
        gpa,
        soc.ram,
        boot_res.dtb_size,
        board_model,
        board_serial,
        mac_address,
        wifi_mac_opt,
    );
    return boot_res;
}

fn resetCpusForBoard(
    cpus: *[4]Cpu,
    num_cores: *usize,
    board_model: ui_board_state.BoardModel,
    boot_res: loader.BootResult,
) void {
    const is_a53 = board_model.isArmv8() or boot_res.is_aarch64;
    if (boot_res.is_aarch64) {
        cpus[0].initReset64(boot_res.entry_pc, boot_res.r0);
    } else {
        cpus[0].initReset(boot_res.entry_pc, boot_res.r0, boot_res.r1, boot_res.r2);
        cpus[0].mmu.is_cortex_a53 = is_a53;
        cpus[0].vfp.is_vfpv4 = is_a53;
    }
    if (is_a53) {
        num_cores.* = 4;
        for (1..4) |i| {
            if (boot_res.is_aarch64) {
                cpus[i].initSecondaryCore64(@intCast(i));
            } else {
                cpus[i].initSecondaryCore(@intCast(i));
            }
        }
    } else {
        num_cores.* = 1;
    }
}

/// Wakes core 0 after a second of idling with no timer armed (`--clock realtime`), matching the
/// fast-forward path of `--clock instructions`, so a guest waiting on an event fauxpi never raises still runs.
fn noteRealtimeIdle(since_ns: *?u64, timer_wait_us: u64, cpus: *[4]Cpu) void {
    if (timer_wait_us < 1_000_000) {
        since_ns.* = null;
        return;
    }
    const now = monotonicNs();
    const since = since_ns.* orelse now;
    if (now -| since >= std.time.ns_per_s) {
        cpus[0].mmu.halted_wfi = false;
        since_ns.* = null;
    } else {
        since_ns.* = since;
    }
}

/// The emulated Wi-Fi access point's security and password: `--wifi-security` and
/// `--wifi-password` where given (a password alone means WPA2), else the board settings, else
/// (headless) WPA2-Personal with the default password
fn syncWifiSecurity(soc: *Bcm2835, w: ?*const window.Window, opts: CliOptions) void {
    const wifi = wifiSecurity(w, opts);
    soc.sdhci.wifi.setAccessPointSecurity(wifi.security, wifi.password);
}

fn wifiSecurity(w: ?*const window.Window, opts: CliOptions) struct { security: cyw43430.Cyw43430.Security, password: []const u8 } {
    const ui: ?*const ui_board_state.BoardState = if (w) |win| &win.board else null;
    const security = opts.wifi_security orelse
        (if (opts.wifi_password != null) .wpa2_personal else if (ui) |u| u.wifi_security else .wpa2_personal);
    const password = opts.wifi_password orelse
        (if (ui) |u| u.wifiPassword() else ui_board_state.default_wifi_password);
    return .{ .security = switch (security) {
        .open => .open,
        .wpa2_personal => .wpa2_personal,
    }, .password = password };
}

/// Which of the chip's outputs a display is, where the chip has one: a Pi 4's second HDMI
/// socket is a socket and nothing behind it, so it is none of them.
fn socOutput(d: ui_board_state.DisplayOutput) ?Bcm2835.Output {
    return switch (d) {
        .hdmi => .hdmi,
        .hdmi1 => null,
        .dsi => .dsi,
    };
}

fn syncWindowPeripheralsToSoc(w: *const window.Window, soc: *Bcm2835) void {
    soc.setHdmiConnected(w.status.hdmi_connected);
    soc.setDsiConnected(w.status.dsiPluggedIn());
    soc.setAudioConnected(w.status.audio_connected);
    soc.setCpuTemperatureCelsius(w.status.cpu_temperature_c);
    soc.usb.hid.setHubKind(w.status.board_model.hubKind());
    soc.usb.hid.direct_ports = w.status.board_model.soc().hasPcie();
    soc.usb.hid.hub_connected = w.status.usb_hub_connected;
    soc.usb.hid.keyboard_connected = w.status.usb_keyboard_connected;
    soc.usb.hid.mouse_connected = w.status.usb_mouse_connected;
    soc.usb.hid.ethernet_connected = w.status.ethernet_connected;
    soc.usb.hid.net.dhcp_enabled = w.status.dhcp_enabled;
    soc.sdhci.wifi.net.dhcp_enabled = w.status.dhcp_enabled;
}

/// Set by SIGINT or SIGTERM in a headless run: it stops as if the guest had, and reports.
var stop_requested: std.atomic.Value(bool) = .init(false);

fn requestStop(_: std.posix.SIG) callconv(.c) void {
    stop_requested.store(true, .release);
}

/// Has SIGINT and SIGTERM stop a headless run at the next step, not kill it.
fn stopOnSignals() void {
    if (builtin.os.tag == .windows) return;
    const act: std.posix.Sigaction = .{ .handler = .{ .handler = requestStop }, .mask = std.posix.sigemptyset(), .flags = 0 };
    std.posix.sigaction(.INT, &act, null);
    std.posix.sigaction(.TERM, &act, null);
}

/// A Pico or Pico 2 in the window: its chip runs, in step with the host's clock, while it has
/// power.
/// The board a headless run's flag names: --pico, --pico-w, --pico2 or --pico2-w.
fn picoFlag(arg: []const u8) ?rp2.Board {
    const flags = [_]struct { []const u8, rp2.Board }{
        .{ "--pico", .pico },
        .{ "--pico-w", .pico_w },
        .{ "--pico2", .pico_2 },
        .{ "--pico2-w", .pico_2_w },
    };
    for (flags) |f| if (std.mem.eql(u8, arg, f[0])) return f[1];
    return null;
}

const PicoRun = struct {
    chip: ?PicoChip = null,
    /// Which board `chip` is on, and (a Pico W's) its CYW43439, whose network goes through `io`.
    board: rp2.Board = .pico_2,
    wlan: ?*rp2.Gspi = null,
    gpa: ?std.mem.Allocator = null,
    io: ?std.Io = null,
    opts: CliOptions = .{},
    /// When it was powered (host time), and whether the drawing shows what it is doing now.
    start_ns: u64 = 0,
    shown_power: ?bool = null,
    shown_led: bool = false,
    shown_serial: u32 = 0,
    /// The chip's time the timeline was last drawn at.
    shown_us: u64 = 0,
    /// What the pins did: the chip's while it runs, and kept once it stops (to look back on).
    trace: ?*SignalTrace = null,
    trace_gpa: ?std.mem.Allocator = null,
    shown_active: bool = false,

    /// How much the chip runs before the window is drawn and its events taken.
    const frame_ns: u64 = 16_666_667;

    /// Powers the chip down; what its firmware wrote to its flash is kept (in `w`'s board), as
    /// a Pico's flash keeps it.
    const PicoChip = union(enum) {
        rp2040: *rp2.Rp2040,
        rp2350: *rp2.Rp2350,
        /// The same RP2350, running the RISC-V cores a RISC-V image asks for.
        rp2350_riscv: *rp2.Rp2350Riscv,
    };

    fn stop(self: *PicoRun, w: ?*window.Window) void {
        switch (self.chip orelse return) {
            inline else => |chip| {
                if (chip.flash_written) {
                    if (w) |win| win.board.writePicoFlash(self.board, chip.flash) catch |err| std.log.warn("cannot keep the Pico's flash: {s}", .{@errorName(err)});
                }
                chip.deinit();
            },
        }
        self.chip = null;
        if (self.wlan) |g| cyw43_gspi.destroy(g, self.gpa.?);
        self.wlan = null;
    }

    /// Powers the chip down, and lets what its pins did go.
    fn deinit(self: *PicoRun, w: ?*window.Window) void {
        self.stop(w);
        if (self.trace) |t| self.trace_gpa.?.destroy(t);
        self.trace = null;
    }

    /// Makes a chip, gives it what the window says it has around it, and boots it.
    fn startChip(self: *PicoRun, comptime Chip: type, gpa: std.mem.Allocator, w: *window.Window, board: rp2.Board) !*Chip {
        const chip = try Chip.init(gpa, board.flashSize());
        chip.log_pins = false; // the LED shows it
        chip.captureConsole(); // the window shows it
        if (self.trace == null) {
            self.trace = try gpa.create(SignalTrace);
            self.trace_gpa = gpa;
        }
        chip.useTrace(self.trace.?); // and what its pins do
        w.board.readPicoFlash(board, chip.flash);
        chip.setUniqueId(w.status.serial_u64);
        for (w.board.devices(.rp2).slice()) |*d| d.attach(chip) catch |err| std.log.warn("cannot attach the {s}: {s}", .{ d.kind().name(), @errorName(err) });
        if (board.hasWlan()) {
            const g = try cyw43_gspi.create(gpa, self.io, w.status.wifi_mac_address);
            self.wlan = g;
            self.gpa = gpa;
            var host_name_buf: [64]u8 = undefined;
            const host_name = host_posix.hostName(&host_name_buf);
            g.wifi.setAccessPointName(if (host_name.len != 0) host_name else "FauxPi");
            const wifi = wifiSecurity(w, self.opts);
            g.wifi.setAccessPointSecurity(wifi.security, wifi.password);
            g.wifi.net.dhcp_enabled = w.status.dhcp_enabled;
            chip.attachWlan(g);
        }
        chip.boot();
        return chip;
    }

    fn frame(self: *PicoRun, gpa: std.mem.Allocator, w: *window.Window) !void {
        const powered = w.status.power_connected;
        const board = ui_board_state.picoBoard(w.status.board_model).?;
        if (!powered or w.power_reconnected or board != self.board) self.stop(w);
        if (powered and self.chip == null) {
            w.power_reconnected = false;
            if (w.board.firmwareName(board) != null) {
                // A Pico 2 runs whichever pair of cores its firmware was built for
                if (board.model() == .rp2350 and w.board.firmwareArch(board) == .riscv) {
                    self.chip = .{ .rp2350_riscv = try self.startChip(rp2.Rp2350Riscv, gpa, w, board) };
                } else switch (board.model()) {
                    inline else => |m| {
                        self.chip = @unionInit(PicoChip, @tagName(m), try self.startChip(rp2.Chip(m), gpa, w, board));
                    },
                }
                for (&w.shell.serials) |*sc| sc.clear();
                w.shell.timeline_view.rows_y = 0;
                self.board = board;
                self.start_ns = monotonicNs();
            }
        }
        if (self.chip) |c| switch (c) {
            inline else => |chip| return self.frameWith(@TypeOf(chip.*), gpa, w, chip),
        };
        return self.frameWith(rp2.Rp2350, gpa, w, null);
    }

    /// Runs the chip (if it has power) up to the host's time, and draws what it does.
    fn frameWith(self: *PicoRun, comptime Chip: type, gpa: std.mem.Allocator, w: *window.Window, chip_or_null: ?*Chip) !void {
        const powered = w.status.power_connected;

        // Run the chip up to the host's time (or to where it stops)
        if (chip_or_null) |chip| {
            const target_us = (monotonicNs() - self.start_ns) / 1000;
            const core = &chip.cores[0];
            const deadline_ns = monotonicNs() + frame_ns;
            var n: u32 = 0;
            while (!chip.stopped() and chip.nowUs() < target_us) {
                if (chip.idle() and chip.nextAlarmUs() == null) {
                    // Asleep with nothing to wake it: time passes
                    core.tick(@intCast(@min(target_us - chip.nowUs(), 1_000_000) * Chip.cfg.cycles_per_us));
                    break;
                }
                chip.step();
                n +%= 1;
                // Too slow to keep up: let the window have its turn
                if (n % 65536 == 0 and monotonicNs() > deadline_ns) break;
            }
            // Still behind: its time runs slower than the host's (its clock is held back by
            // what it couldn't run), rather than jumping on to catch up when it next sleeps
            if (!chip.stopped() and chip.nowUs() < target_us) self.start_ns += (target_us - chip.nowUs()) * 1000;

            // And what the devices do of their own accord
            for (w.board.devices(.rp2).slice()) |*d| d.tick(chip.nowUs());
        }

        // What its pins did
        // (It shows the host's time, so that it moves on smoothly as it follows the latest, though
        // the chip runs on in steps (asleep, to its next alarm); but no further than the chip
        // has got, if it falls behind or stops.)
        // (Off, what it did before, if anything, kept still: inactive)
        if (self.trace == null) {
            self.trace = try gpa.create(SignalTrace);
            self.trace.?.* = .{};
            self.trace_gpa = gpa;
        }
        const trace = self.trace.?;
        if (chip_or_null) |chip| {
            const host_us = (monotonicNs() - self.start_ns) / 1000;
            trace.now_us = if (chip.stopped()) chip.nowUs() else @min(chip.nowUs(), host_us);
        }
        const active = chip_or_null != null;
        const trace_changed = w.shell.trace != @as(?*const SignalTrace, trace) or self.shown_active != active;
        w.shell.trace = trace;
        w.shell.trace_active = active;
        self.shown_active = active;
        // The timeline moves on each frame, following the latest
        const timeline_moved = trace.now_us != self.shown_us;

        // Its serial console: what it printed, and what was typed to it; and its inputs, as the
        // timeline's buttons drive them (and, off, it has no buses set up)
        w.shell.bus_pins_used = @splat(0);
        w.shell.pins_driven = 0;
        w.shell.cpu_available = false;
        if (chip_or_null) |chip| {
            chip.driveInputs(w.shell.pin_drive.mask, w.shell.pin_drive.levels);
            chip.setAnalogInputs(w.shell.pin_drive.analog_mv);
            chip.temperature_c = @floatFromInt(w.board.effectiveCpuTemperature(w.status));
            // Where the firmware has each bus: where its devices are wired (or, with none, warned of)
            for (pin_devices.BusId.all, &w.shell.bus_pins_used) |id, *used| used.* = if (!id.bus().onPins()) 0 else chip.busPins(switch (id.bus()) {
                .uart => .uart,
                .i2c => .i2c,
                .spi => .spi,
                // Neither is a bus of the chip's, so neither has pins of the firmware's
                .gpio, .bluetooth => unreachable,
            }, id.instance());
            w.shell.pins_driven = chip.drivenPins();
            var available: [std.enums.values(rp2.SerialPort).len]bool = undefined;
            for (std.enums.values(rp2.SerialPort), &available) |port, *a| a.* = chip.serialAvailable(port);
            w.shell.cpu_available = chip.temperatureSensorOn();
            w.shell.setSerialAvailable(available);
            for (std.enums.values(rp2.SerialPort)) |port| {
                const out = chip.console.take(gpa, port);
                defer gpa.free(out);
                w.shell.serialPrinted(port, out);
                var in_buf: [256]u8 = undefined;
                chip.typeInput(port, w.shell.serials[@backingInt(port)].takeInput(&in_buf));
            }
        }

        const led = if (chip_or_null) |chip| chip.ledOn() else false;
        if (w.ui_dirty or self.shown_power != powered or self.shown_led != led or self.shown_serial != w.shell.serialGen() or trace_changed or timeline_moved) {
            self.shown_serial = w.shell.serialGen();
            self.shown_us = trace.now_us;
            w.status.display_active = false;
            w.status.act_led_on = led;
            w.status.pwr_led_on = powered;
            self.shown_power = powered;
            self.shown_led = led;
            w.compositeUi();
            try w.present();
        }
        if (chip_or_null) |chip| {
            if (!chip.stopped()) {
                // Until the chip's next alarm (if soon), or the next frame
                var wait_us: u64 = frame_ns / 1000;
                if (chip.nextAlarmUs()) |at| {
                    const now_us = (monotonicNs() - self.start_ns) / 1000;
                    wait_us = @min(wait_us, at -| now_us);
                }
                try w.waitEventsUs(wait_us);
                return;
            }
        }
        try w.waitEvents(-1);
    }
};

/// What a Raspberry Pi's window shows of its SoC beside its displays: what its header's pins
/// did (kept, inactive, once it is off), its UARTs' consoles, the devices on its buses, and its
/// CPU.
const PiWindow = struct {
    gpa: std.mem.Allocator,
    trace: ?*SignalTrace = null,
    shown_serial: u32 = 0,
    shown_us: u64 = 0,
    shown_active: bool = false,

    fn deinit(self: *PiWindow) void {
        if (self.trace) |t| self.gpa.destroy(t);
    }

    /// The SoC has just been reset to boot: what its pins do is recorded again (from its
    /// start), its consoles start again, and the devices are attached to its buses.
    fn booted(self: *PiWindow, w: *window.Window, soc: *Bcm2835) !void {
        if (self.trace == null) {
            self.trace = try self.gpa.create(SignalTrace);
        }
        self.trace.?.* = .{};
        soc.gpio.trace = self.trace;
        soc.gpio.clock_us = &soc.timer.counter;
        soc.gpio.record();
        soc.logBuses();
        for (&w.shell.serials) |*sc| sc.clear();
        w.shell.timeline_view.rows_y = 0;
        for (w.board.devices(.bcm283x).slice()) |*d| d.attach(soc) catch |err| std.log.warn("cannot attach the {s}: {s}", .{ d.kind().name(), @errorName(err) });
        putBtDevicesInRange(soc, w.board.devices(.bcm283x).slice());
    }

    /// Puts whichever of `devices` are Bluetooth ones in range of the board's radio, each at
    /// an address of its own. The rest are wired to the chip's buses instead.
    fn putBtDevicesInRange(soc: *Bcm2835, devices: []const pin_devices.PinDevice) void {
        soc.bt.peer_count = 0;
        for (devices) |*d| {
            const kind = d.kind().btKind() orelse continue;
            const addr = bluetooth.Peer.addressFor(soc.bt.bd_addr, kind);
            if (!soc.bt.addPeer(.{ .kind = kind, .addr = addr, .pairing = btPairing(d) })) {
                std.log.warn("no room in range for the {s}", .{d.kind().name()});
            }
        }
    }

    /// Whether a Bluetooth device's pairing button is held, as its panel's switch has it.
    fn btPairing(d: *const pin_devices.PinDevice) bool {
        return switch (d.model) {
            .bt_mouse, .ble_mouse, .bt_keyboard, .ble_keyboard => |b| b.pairing,
            else => true,
        };
    }

    /// Follows each Bluetooth device's switch while it runs: a host finds, and pairs with,
    /// those whose pairing button is held at that moment.
    fn syncBtPairing(soc: *Bcm2835, devices: []const pin_devices.PinDevice) void {
        var i: usize = 0;
        for (devices) |*d| {
            if (d.kind().btKind() == null) continue;
            if (i >= soc.bt.peer_count) break;
            soc.bt.peers[i].pairing = btPairing(d);
            i += 1;
        }
    }

    /// What the window shows of the SoC (`running`, or off): whether it changed, to draw it
    /// again.
    fn sync(self: *PiWindow, w: *window.Window, soc: *Bcm2835, running: bool) bool {
        const sh = &w.shell;
        if (self.trace == null) {
            self.trace = self.gpa.create(SignalTrace) catch return false;
            self.trace.?.* = .{};
        }
        const trace = self.trace.?;
        if (running) trace.now_us = soc.timer.counter;
        // What the devices on its buses do of their own accord
        if (running) for (w.board.devices(.bcm283x).slice()) |*d| d.tick(soc.nowUs());
        if (running) syncBtPairing(soc, w.board.devices(.bcm283x).slice());
        const trace_changed = sh.trace != @as(?*const SignalTrace, trace) or self.shown_active != running;
        sh.trace = trace;
        sh.trace_active = running;
        self.shown_active = running;

        // Where the software has each bus (where its devices are wired, or, with none, warned
        // of); its UARTs' consoles; its inputs, as the timeline's buttons drive them
        sh.bus_pins_used = @splat(0);
        sh.pins_driven = 0;
        // Whether the software has the Bluetooth radio up, which is what a device in range
        // needs before it can be found.
        sh.bluetooth_up = running and soc.bt.enabled and soc.bt_uart != .none;
        sh.cpu_available = running;
        var available: [std.enums.values(rp2.SerialPort).len]bool = @splat(false);
        if (running) {
            soc.gpio.driveHeader(sh.pin_drive.mask, sh.pin_drive.levels);
            for (0..28) |p| {
                const pin: u6 = @intCast(p);
                const role = soc.gpio.roleOf(pin);
                const f = soc.gpio.getPinFunction(pin);
                if (f != .input) sh.pins_driven |= @as(u64, 1) << pin;
                const id: ?pin_devices.BusId = switch (role.bus) {
                    .uart => if (role.instance == 0) .uart0 else .uart1,
                    .i2c => if (role.instance == 0) .i2c0 else .i2c1,
                    .spi => if (role.instance == 0) .spi0 else .spi1,
                    else => null,
                };
                if (id) |b| sh.bus_pins_used[@backingInt(b)] |= @as(u64, 1) << pin;
            }
            // (A UART is there once it is on the header's pins, or has sent anything: Linux's
            // console does before it sets up the pins)
            available[@backingInt(rp2.SerialPort.uart0)] = soc.uart0.console.sent or sh.bus_pins_used[@backingInt(pin_devices.BusId.uart0)] != 0;
            available[@backingInt(rp2.SerialPort.uart1)] = soc.aux_uart.console.sent or sh.bus_pins_used[@backingInt(pin_devices.BusId.uart1)] != 0;
            sh.serialPrinted(.uart0, soc.uart0.console.take());
            sh.serialPrinted(.uart1, soc.aux_uart.console.take());
            // What the header's buses carry (each, once it is set up on its pins, or has)
            const texts = [_]struct { rp2.SerialPort, pin_devices.BusId, *@import("devices/bus_log.zig").Text }{
                .{ .spi0, .spi0, &soc.spi_text[0] },
                .{ .spi1, .spi1, &soc.spi_text[1] },
                .{ .i2c0, .i2c0, &soc.bsc0.log_text },
                .{ .i2c1, .i2c1, &soc.bsc1.log_text },
            };
            for (texts) |t| {
                available[@backingInt(t[0])] = t[2].sent or sh.bus_pins_used[@backingInt(t[1])] != 0;
                sh.serialPrinted(t[0], t[2].take());
            }
            var in_buf: [64]u8 = undefined;
            for (sh.serials[@backingInt(rp2.SerialPort.uart0)].takeInput(in_buf[0..soc.uart0.rxSpace()])) |b| soc.uart0.pushRx(b);
            for (sh.serials[@backingInt(rp2.SerialPort.uart1)].takeInput(in_buf[0..soc.aux_uart.rxSpace()])) |b| soc.aux_uart.pushRx(b);
        }
        sh.setSerialAvailable(available);

        // (The timeline moves on, following the latest, while it is shown)
        const shown = sh.shownTab();
        // The buses' lines are only laid out on the pins while the pins are what is on screen:
        // nothing else can tell a frame on a wire from a byte in the console.
        soc.follow_lines = shown != null and shown.? == .pins;
        const timeline_moved = trace.now_us != self.shown_us and shown != null and shown.? == .pins;
        self.shown_us = trace.now_us;
        const gen = sh.serialGen();
        defer self.shown_serial = gen;
        return trace_changed or timeline_moved or gen != self.shown_serial;
    }
};

fn runSimulator(gpa: std.mem.Allocator, environ: std.process.Environ, opts: CliOptions) !void {
    // Pages are committed as the guest touches them; each boot clears the board's RAM.
    const ram = try gpa.alloc(u8, Bcm2835.BUS_RAM_SIZE);
    defer gpa.free(ram);

    var headless_qcow2: ?qcow2.Qcow2Disk = null;
    defer if (headless_qcow2) |*d| d.deinit();
    var sd_image_buf: ?[]u8 = null;
    defer if (sd_image_buf) |b| gpa.free(b);
    if (opts.headless) {
        if (opts.sd_image) |img| {
            sd_image_buf = try gpa.dupe(u8, img);
        } else if (opts.sd_path) |sd_path| {
            if (qcow2.Qcow2Disk.openExistingFile(gpa, sd_path)) |disk| {
                headless_qcow2 = disk;
            } else |_| {
                const fsize = try qcow2.Qcow2Disk.getFileSizeLinux(sd_path);
                const card_sz = ui_board_state.SdCardSize.smallestFitting(@max(fsize, 256 * 1024 * 1024)) orelse .gb_32;
                if (qcow2.Qcow2Disk.createFromImageFile(gpa, card_sz.bytes(), sd_path)) |disk| {
                    headless_qcow2 = disk;
                } else |_| {
                    sd_image_buf = try readSdImageLinux(gpa, sd_path);
                }
            }
        }
    }

    // The host sockets behind the emulated network are made and used through it
    var threaded: std.Io.Threaded = .init(gpa, .{ .environ = environ });
    defer threaded.deinit();

    const soc = try gpa.create(Bcm2835);
    defer gpa.destroy(soc);
    // The reset below does not write every field before reading it: it frees the user programs
    // V3D has queued, keeps the model of a touch display that is attached and re-attaches a
    // BMP280 if one is, so a fresh allocation must say that none of that is there. The system
    // hands over pages that already read as zero, but an allocator is free to hand back memory
    // that something else has used, and a stale pointer here would be followed.
    @memset(std.mem.asBytes(soc), 0);
    // (Its reset keeps where what the UARTs send goes)
    soc.uart0 = .{};
    soc.aux_uart = .{};
    // Headless, what the UARTs send goes to stdout. A test reads it from `observed` instead and
    // must have it off: a test binary's stdout carries the build runner's protocol, so a guest
    // printing on it does not reach the terminal, it wedges the run.
    if (opts.observed != null) {
        soc.uart0.stdout_enabled = false;
        soc.aux_uart.stdout_enabled = false;
    }
    soc.initInPlace(ram, opts.width, opts.height);
    soc.usb.hid.net.io = threaded.io();
    soc.sdhci.wifi.net.io = threaded.io();
    soc.genet.net.io = threaded.io();
    defer soc.usb.hid.net.deinit();
    defer soc.sdhci.wifi.deinit();
    defer soc.genet.net.deinit();
    const cpus = try gpa.create([4]Cpu);
    defer gpa.destroy(cpus);
    for (cpus) |*cpu| cpu.resetInPlace();
    var num_cores: usize = 1;
    var runner = smp.Runner(Cpu, Bcm2835).init(cpus, soc);
    if (!opts.sequential_cores) runner.start();
    defer runner.deinit();
    var guest_booted = false;
    var guest_boot_ns: u64 = 0;
    var strict_stopped = false;
    var boot_failed = false;
    // Set when the guest asks to be powered off: it stays down until the power is cycled
    var guest_halted = false;

    const initial_power = opts.power or opts.headless;
    profile.enabled = opts.profile_path != null;
    if (opts.headless) stopOnSignals();
    const run_start_ns = monotonicNs();
    // A headless run being profiled composes the display as a window would, to time it.
    const offscreen_display: ?[]u32 = if (opts.headless and profile.enabled)
        try gpa.alloc(u32, @as(usize, opts.width) * opts.height)
    else
        null;
    defer if (offscreen_display) |fb| gpa.free(fb);

    var wl_win: ?*window.Window = null;
    defer if (wl_win) |w| w.destroy();

    if (!opts.headless) {
        wl_win = try window.Window.create(gpa, threaded.io(), environ, if (opts.hdmi_size_given) .{ opts.width, opts.height } else null, &soc.usb.hid, &soc.gpio, &soc.touch_display);
        wl_win.?.wifi_net = &soc.sdhci.wifi.net;
        wl_win.?.status.power_connected = opts.power;
        // What the UARTs send is the window's to show (and stdout's, if asked)
        for ([_]*uart.ConsoleOut{ &soc.uart0.console, &soc.aux_uart.console }) |c| c.enabled = true;
        soc.uart0.stdout_enabled = opts.uart_stdout;
        soc.aux_uart.stdout_enabled = opts.uart_stdout;
        if (opts.sd_path) |sd_path| {
            if (qcow2.Qcow2Disk.getFileSizeLinux(sd_path)) |fsize| {
                const card_sz = ui_board_state.SdCardSize.smallestFitting(@max(fsize, 256 * 1024 * 1024)) orelse .gb_32;
                if (wl_win.?.board.addSdCardFromFile(sd_path, card_sz)) |_| {
                    wl_win.?.status.sd_connected = true;
                    wl_win.?.board.saveSettings(wl_win.?.status) catch {};
                } else |err| {
                    wl_win.?.board.showBootErrorSnackbar(err);
                }
            } else |err| {
                wl_win.?.board.showBootErrorSnackbar(err);
            }
        }
        if (opts.board_model) |bm| {
            wl_win.?.setBoardModel(bm);
        }
        if (opts.touch_display) wl_win.?.status.dsi_connected = true;
        soc.setDsiConnected(wl_win.?.status.dsiPluggedIn());
    } else {
        soc.setDsiConnected(opts.touch_display and (opts.board_model orelse ui_board_state.BoardModel.pi_3_b_plus).hasDisplayConnector());
    }
    if (opts.i2c_bmp280) soc.setBmp280(true);
    var pi_win: PiWindow = .{ .gpa = gpa };
    defer pi_win.deinit();

    const initial_sd = if (wl_win) |w|
        (w.status.sd_connected and (w.board.activeSdCard() != null or sd_image_buf != null or headless_qcow2 != null))
    else
        (sd_image_buf != null or headless_qcow2 != null);

    const initial_bm = if (wl_win) |w| w.status.board_model else (opts.board_model orelse .pi_3_b_plus);
    if (initial_power and initial_sd and !initial_bm.isMicrocontroller()) {
        const bm = initial_bm;
        const serial = if (wl_win) |w| w.status.serial_u64 else 0x00000000fa000001;
        const mac = if (wl_win) |w| w.status.mac_address else [6]u8{ 0xb8, 0x27, 0xeb, 0x12, 0x34, 0x56 };
        const wifi_mac = if (wl_win) |w| w.status.wifi_mac_address else [6]u8{ 0xb8, 0x27, 0xeb, 0x47, 0x61, 0x03 };
        const active_qcow2: ?*qcow2.Qcow2Disk = if (wl_win) |w|
            (if (initial_sd and w.board.activeSdCard() != null) &w.board.activeSdCard().?.disk else if (initial_sd and headless_qcow2 != null) &(headless_qcow2.?) else null)
        else if (initial_sd and headless_qcow2 != null)
            &(headless_qcow2.?)
        else
            null;
        if (loadGuestBoot(gpa, opts, if (wl_win) |w| .{ w.status.hdmi_width, w.status.hdmi_height } else .{ opts.width, opts.height }, ram, soc, active_qcow2, if (initial_sd) sd_image_buf else null, bm, serial, mac, wifi_mac)) |boot_res| {
            if (wl_win) |w| {
                syncWindowPeripheralsToSoc(w, soc);
                try pi_win.booted(w, soc);
            }
            resetCpusForBoard(cpus, &num_cores, bm, boot_res);
            guest_booted = true;
            guest_boot_ns = monotonicNs();
        } else |err| {
            if (wl_win) |w| {
                std.debug.print("fauxpi: failed to boot SD image: {s}\n", .{@errorName(err)});
                w.board.showBootErrorSnackbar(err);
                boot_failed = true;
            } else {
                return err;
            }
        }
    }

    const host_audio: ?*app_audio.HostAudioOutput = if (!opts.headless)
        try app_audio.HostAudioOutput.create(gpa, &soc.audio_fifo)
    else
        null;
    defer if (host_audio) |ha| ha.destroy(gpa);
    if (host_audio) |ha| ha.setPaused(!guest_booted);

    var idle_rendered_power: ?bool = null;
    var idle_rendered_booted: ?bool = null;

    if (wl_win) |w| {
        const disp_pixels = w.displayPixels();
        @memset(disp_pixels, 0xFF101418);
        idle_rendered_power = w.status.power_connected;
        idle_rendered_booted = guest_booted;
        w.compositeUi();
        try w.present();
    }

    const vblank_interval_ns: u64 = 16_666_667; // 60 Hz
    var last_vblank_ns: u64 = monotonicNs();
    var last_guest_vblank_us: u64 = 0;
    var active_us_accum: u64 = 0;
    const realtime = opts.clock == .realtime;
    var rt_clock = RealtimeClock.start(guest_boot_ns);
    // Host time since every core went idle with no timer armed (`--clock realtime`).
    var rt_idle_no_deadline_since_ns: ?u64 = null;

    var pico: PicoRun = .{ .io = threaded.io(), .opts = opts };
    defer pico.deinit(wl_win);

    // When `--type` last sent its text to the keyboard, in the board's own microseconds.
    var typed_at: u64 = 0;

    while (true) {
        if (wl_win) |w| {
            if (w.closed) break;

            // A microcontroller board: its chip runs instead of the Raspberry Pi's
            if (w.status.board_model.isMicrocontroller()) {
                guest_booted = false;
                try pico.frame(gpa, w);
                continue;
            }
            pico.stop(w);

            if (w.sd_disconnected) {
                w.sd_disconnected = false;
                boot_failed = false;
                soc.sdhost.detach();
            }

            if (w.sd_reconnected) {
                w.sd_reconnected = false;
                boot_failed = false;
                if (w.board.activeSdCard()) |card| {
                    soc.sdhost.attachQcow2(&card.disk);
                } else if (sd_image_buf) |img| {
                    soc.sdhost.attachMutableSlice(img);
                }
            }

            if (w.sd_image_chosen) {
                w.sd_image_chosen = false;
                boot_failed = false;
                if (w.board.activeSdCard()) |card| {
                    if (w.status.sd_connected) {
                        soc.sdhost.attachQcow2(&card.disk);
                    }
                }
            }

            const has_sd_media = (w.board.activeSdCard() != null) or (sd_image_buf != null);
            const has_boot_media = w.status.sd_connected and has_sd_media;
            if (!w.status.power_connected) {
                guest_booted = false;
                boot_failed = false;
                guest_halted = false;
            } else if (w.power_reconnected or (!guest_booted and !boot_failed and !guest_halted and has_boot_media)) {
                w.power_reconnected = false;
                const active_qcow2: ?*qcow2.Qcow2Disk = if (w.status.sd_connected and w.board.activeSdCard() != null) &w.board.activeSdCard().?.disk else null;
                const active_sd = if (w.status.sd_connected) sd_image_buf else null;
                if (active_qcow2 != null or active_sd != null) {
                    if (host_audio) |ha| ha.setPaused(true);
                    if (loadGuestBoot(gpa, opts, .{ w.status.hdmi_width, w.status.hdmi_height }, ram, soc, active_qcow2, active_sd, w.status.board_model, w.status.serial_u64, w.status.mac_address, w.status.wifi_mac_address)) |reboot_res| {
                        syncWindowPeripheralsToSoc(w, soc);
                        try pi_win.booted(w, soc);
                        resetCpusForBoard(cpus, &num_cores, w.status.board_model, reboot_res);
                        guest_booted = true;
                        boot_failed = false;
                        w.board.dismissSnackbar();
                        last_guest_vblank_us = 0;
                        active_us_accum = 0;
                        rt_clock = RealtimeClock.start(monotonicNs());
                        rt_idle_no_deadline_since_ns = null;
                        if (host_audio) |ha| ha.setPaused(false);
                    } else |err| {
                        std.debug.print("fauxpi: failed to boot SD image: {s}\n", .{@errorName(err)});
                        w.board.showBootErrorSnackbar(err);
                        w.ui_dirty = true;
                        guest_booted = false;
                        boot_failed = true;
                    }
                } else {
                    guest_booted = false;
                }
            }

            soc.usb.hid.net.dhcp_enabled = w.status.dhcp_enabled;

            soc.sdhci.wifi.net.dhcp_enabled = w.status.dhcp_enabled;
            syncWifiSecurity(soc, w, opts);
            soc.setCpuTemperatureCelsius(w.status.cpu_temperature_c);

            if (!w.status.power_connected or !guest_booted) {
                if (host_audio) |ha| ha.setPaused(true);
                const state_changed = (idle_rendered_power != w.status.power_connected) or
                    (idle_rendered_booted != guest_booted);
                const needs_redraw = pi_win.sync(w, soc, false) or
                    w.ui_dirty or
                    soc.gpio.takeUiDirty() or
                    state_changed;

                if (needs_redraw) {
                    const now_ns = monotonicNs();
                    const elapsed_ns = now_ns -| last_vblank_ns;
                    if (state_changed or elapsed_ns >= vblank_interval_ns) {
                        last_vblank_ns = now_ns;
                        w.status.display_active = false;
                        w.status.act_led_on = false;
                        w.status.pwr_led_on = w.status.power_connected;
                        idle_rendered_power = w.status.power_connected;
                        idle_rendered_booted = guest_booted;
                        w.compositeUi();
                        try w.present();
                    } else {
                        const wait_ms: i32 = @intCast(@max((vblank_interval_ns - elapsed_ns + 999_999) / 1_000_000, 1));
                        try w.waitEvents(wait_ms);
                    }
                } else {
                    try w.waitEvents(-1);
                }
                continue;
            }
            idle_rendered_booted = null;
        }
        if (soc.pm.reboot_requested) {
            // A guest that resets restarts the machine it is on, and the window it is in stays
            // where it was: closing it would be closing the simulator because something inside
            // it rebooted. A run with no window has nothing to go back to, so that one ends.
            if (wl_win) |w| {
                soc.pm.reboot_requested = false;
                // Partition 63 is the halt a `poweroff` asks for: the board stops where it is
                // and waits to be switched off and on again, rather than coming back up
                guest_halted = soc.pm.isPowerOffHalt();
                guest_booted = false;
                boot_failed = false;
                if (!guest_halted) w.power_reconnected = true;
                continue;
            }
            break;
        }
        if (stop_requested.load(.acquire)) break;
        if (opts.strict and soc.unsupportedHardwareUsed()) {
            std.debug.print("fauxpi: stopping (--strict): the guest used unemulated hardware (see warnings above)\n", .{});
            strict_stopped = true;
            break;
        }
        if (opts.max_steps != 0 and cpus[0].cycles >= opts.max_steps) break;

        // A test's conversation with the guest, if it asked for one. Stopping as soon as the last
        // answer is in keeps a test that passes from costing the whole step budget.
        if (opts.observed) |o| {
            if (o.requests.len != 0) {
                o.pump(soc.guestNetwork());
                if (o.done()) break;
            }
        }

        // Check secondary core wakeup via bcm2836-l1-intc mailbox 3 or spin-table at 0xd8..0xf0
        for (1..num_cores) |i| {
            if (cpus[i].halted_spin) {
                if (soc.local_intc.takeCoreWakeup(@intCast(i))) |wakeup_addr| {
                    cpus[i].halted_spin = false;
                    cpus[i].mmu.halted_wfi = false;
                    cpus[i].pc64 = wakeup_addr;
                    cpus[i].releaseFromSpin(wakeup_addr);
                } else {
                    const spin_off: usize = 0xd8 + i * 8;
                    if (cpus[i].is_aarch64) {
                        const spin_addr64 = std.mem.readInt(u64, ram[spin_off..][0..8], .little);
                        if (spin_addr64 != 0) {
                            cpus[i].halted_spin = false;
                            cpus[i].mmu.halted_wfi = false;
                            cpus[i].pc64 = spin_addr64;
                            cpus[i].r[15] = @truncate(spin_addr64);
                        }
                    } else {
                        const spin_addr = std.mem.readInt(u32, ram[spin_off..][0..4], .little);
                        if (spin_addr != 0) {
                            cpus[i].halted_spin = false;
                            cpus[i].mmu.halted_wfi = false;
                            cpus[i].releaseFromSpin(spin_addr);
                        }
                    }
                }
                if (!cpus[i].halted_spin) {
                    soc.setCoreTimerLines(@intCast(i), cpus[i].mmu.syncGenericTimer(soc.timer.counter));
                }
            }
        }

        // Cores in WFI with nothing pending would return immediately; leave them out of the slice.
        var active: u4 = 0;
        var wfi_mask: u4 = 0;
        for (0..num_cores) |i| {
            if (cpus[i].halted_spin) continue;
            const cid: u2 = @intCast(i);
            if (!cpus[i].mmu.halted_wfi or soc.hasPendingIrqForCore(cid) or soc.hasPendingFiqForCore(cid)) {
                active |= @as(u4, 1) << cid;
            } else {
                wfi_mask |= @as(u4, 1) << cid;
            }
        }
        soc.smp.wfi_mask.store(wfi_mask, .release);
        soc.smp.wake_wfi.store(0, .release);
        // With `--clock realtime`, parallel slices end at a shared host-time deadline: when the next guest
        // timer is due, so its interrupt isn't held until the slice ends, or else after the slice budget.
        // Cores then finish together however fast each one runs; the instruction budget is only an upper
        // bound. A core running alone keeps its instruction budget: checking the clock every 256
        // instructions there costs more (shorter JIT runs) than it gains.
        const multi_core_slice = @popCount(active) > 1;
        const timed_slice = realtime and multi_core_slice and !opts.sequential_cores;
        soc.smp.slice_deadline_ns = 0;
        if (timed_slice) {
            var wait_us = @min(
                soc.timer.usUntilNextMatch(parallel_slice_us),
                @min(soc.arm_timer.usUntilNextMatch(parallel_slice_us), soc.pm.usUntilWatchdogExpire(parallel_slice_us)),
            );
            for (0..num_cores) |i| {
                if (!cpus[i].halted_spin) wait_us = @min(wait_us, cpus[i].mmu.usUntilNextGenericTimer(parallel_slice_us));
            }
            soc.smp.slice_deadline_ns = monotonicNs() + @max(wait_us, min_slice_us) * 1000;
        }
        const max_slice: u64 = if (timed_slice) 1 << 20 else if (multi_core_slice) 16384 else 65536;
        const batch: usize = if (opts.max_steps != 0)
            @intCast(@min(max_slice, opts.max_steps -| cpus[0].cycles))
        else
            @intCast(max_slice);
        const max_ran = runner.runSlice(active, batch);

        // `--clock realtime`: advance the 1 MHz system timer and ARM timer to the host clock.
        // `--clock instructions`: advance them proportionally to instructions executed (~256 instructions per us),
        // and when all active cores yield early (WFE / YIELD / timer poll loop), fast-forward up to 16 us (clamped to next IRQ).
        var all_yielded = !realtime and (active != 0) and (max_ran < 64);
        if (all_yielded) {
            for (0..num_cores) |i| {
                if ((active >> @intCast(i)) & 1 == 0) continue;
                if (!cpus[i].yield_slice and !cpus[i].mmu.halted_wfi) {
                    all_yielded = false;
                    break;
                }
            }
        }
        const timer_ticks: u64 = if (realtime)
            rt_clock.ticks(monotonicNs(), soc.timer.counter)
        else if (all_yielded) blk: {
            var wait_us = @min(
                soc.timer.usUntilNextMatch(16),
                @min(
                    soc.arm_timer.usUntilNextMatch(16),
                    @min(soc.pm.usUntilWatchdogExpire(16), soc.usUntilPinEdge(16)),
                ),
            );
            for (0..num_cores) |i| {
                if (!cpus[i].halted_spin) {
                    wait_us = @min(wait_us, cpus[i].mmu.usUntilNextGenericTimer(16));
                }
            }
            break :blk @max(wait_us, 1);
        } else if (max_ran > 0) @max(max_ran / 256, 1) else 1;
        if (!realtime or active != 0) active_us_accum += timer_ticks;
        soc.timer.advance(timer_ticks, &soc.intc);
        soc.arm_timer.advance(timer_ticks, &soc.intc);
        soc.pm.advance(timer_ticks);
        soc.advanceAudio(timer_ticks);
        soc.advancePins();
        const next_cntpct = (soc.timer.counter * 96) / 5;
        for (0..num_cores) |i| {
            if (!cpus[i].halted_spin) {
                soc.setCoreTimerLines(@intCast(i), cpus[i].mmu.syncGenericTimerWithCntpct(next_cntpct));
            }
        }
        soc.updateIrqs();

        // `--type`: the text goes to the keyboard once a second, for as long as the run lasts.
        // Once, when the guest configures the keyboard, would not do: the kernel has the device
        // then, but whatever is going to read from it has not opened it yet, and an input event
        // reaches only what was already listening. Nothing here can see that happen, so the text
        // keeps coming and whoever starts listening gets it within the second.
        if (opts.type_text) |text| {
            if (soc.usb.hid.kbd_configured and
                soc.usb.hid.kbd_count == 0 and
                soc.timer.counter -% typed_at >= 1_000_000)
            {
                typed_at = soc.timer.counter;
                soc.usb.hid.typeText(text);
            }
        }

        const guest_ready_for_realtime_sleep = (wl_win != null) and
            (soc.hvs.isActive(.hdmi) or soc.hvs.isActive(.dsi) or soc.mailbox.fb_allocated) and
            soc.usb.hid.allConnectedDevicesConfigured();

        var all_wfi = true;
        for (0..num_cores) |i| {
            if (cpus[i].halted_spin) continue;
            const cid: u2 = @intCast(i);
            if (!cpus[i].mmu.halted_wfi or soc.hasPendingIrqForCore(cid) or soc.hasPendingFiqForCore(cid)) {
                all_wfi = false;
                break;
            }
        }

        // A MAC fills memory on its own, whatever the cores are doing, so a guest that waits by
        // reading its receive ring is as entitled to a frame as one that sleeps. Polling only
        // when every core is idle is true of a guest with interrupts and a scheduler, and false
        // of bare-metal code with neither: it polls, never idles, and would wait for ever.
        if (!all_wfi) {
            soc.usb.pollNetwork(soc.vc_ram);
            soc.sdhci.wifi.pollNetwork();
            soc.pollGenet();
            soc.updateIrqs();
        }

        if (all_wfi) {
            soc.usb.pollNetwork(soc.vc_ram);
            soc.sdhci.wifi.pollNetwork();
            soc.pollGenet();
            soc.usb.wakeIfPending();
            soc.updateIrqs();
            for (0..num_cores) |i| {
                if (cpus[i].halted_spin) continue;
                const cid: u2 = @intCast(i);
                if (!cpus[i].mmu.halted_wfi or soc.hasPendingIrqForCore(cid) or soc.hasPendingFiqForCore(cid)) {
                    all_wfi = false;
                    break;
                }
            }
        }

        if (all_wfi) {
            if (wl_win != null and (realtime or guest_ready_for_realtime_sleep)) {
                const w = wl_win.?;
                var timer_wait_us = @min(
                    soc.timer.usUntilNextMatch(1_000_000),
                    @min(
                        soc.arm_timer.usUntilNextMatch(1_000_000),
                        @min(soc.pm.usUntilWatchdogExpire(1_000_000), soc.usUntilPinEdge(1_000_000)),
                    ),
                );
                for (0..num_cores) |i| {
                    if (!cpus[i].halted_spin) {
                        timer_wait_us = @min(timer_wait_us, cpus[i].mmu.usUntilNextGenericTimer(1_000_000));
                    }
                }
                timer_wait_us = @max(timer_wait_us, 1);

                const guest_vblank_irq_enabled = (soc.pv0.inten != 0) or
                    (soc.pv1.inten != 0) or
                    (soc.pv2.inten != 0) or
                    (soc.pv3.inten != 0) or
                    (soc.pv4.inten != 0) or
                    ((soc.hvs.dispctrl & 0x3f80) != 0);
                const has_activity = soc.hvs.dlist_updated or
                    (soc.act_led_hold_frames > 0) or
                    soc.sdhost.activity_latch or
                    soc.gpio.act_pulse_latch or
                    soc.gpio.ui_dirty_latch or
                    soc.mailbox.exp_act_latch or
                    w.ui_dirty or
                    soc.usb.pending_csplit_sof or
                    (soc.usb.sof_wakeup_frames > 0) or
                    soc.usb.hid.hasPendingInterruptIn() or
                    soc.usb.hid.hasEthBulkIn() or
                    soc.sdhci.wifi.hasPendingRx();

                const sleep_start_ns = monotonicNs();
                const sleep_us: u64 = if (guest_vblank_irq_enabled or has_activity) blk: {
                    const elapsed_ns = sleep_start_ns -| last_vblank_ns;
                    const until_vblank_us: u64 = if (elapsed_ns >= vblank_interval_ns)
                        0
                    else
                        (vblank_interval_ns - elapsed_ns) / 1000;
                    break :blk @min(timer_wait_us, until_vblank_us);
                } else timer_wait_us;

                const had_ui_dirty = w.ui_dirty;
                const had_pending_in = soc.usb.hid.hasPendingInterruptIn();
                if (sleep_us > 0) {
                    try w.waitEventsUs(sleep_us);
                } else {
                    try w.pollEvents();
                }
                if (realtime) {
                    // Guest time catches up with the host clock on the next pass.
                    soc.usb.pollNetwork(soc.vc_ram);
                    soc.sdhci.wifi.pollNetwork();
                    soc.pollGenet();
                    soc.usb.wakeIfPending();
                    soc.updateIrqs();
                    noteRealtimeIdle(&rt_idle_no_deadline_since_ns, timer_wait_us, cpus);
                } else {
                    const sleep_end_ns = monotonicNs();
                    const elapsed_sleep_us = @max((sleep_end_ns -| sleep_start_ns) / 1000, 1);
                    const woke_for_event = (!had_ui_dirty and w.ui_dirty) or
                        (!had_pending_in and soc.usb.hid.hasPendingInterruptIn()) or
                        soc.usb.hid.hasEthBulkIn() or
                        soc.sdhci.wifi.hasPendingRx();
                    const jump = if (woke_for_event)
                        @min(elapsed_sleep_us, timer_wait_us)
                    else
                        @max(elapsed_sleep_us, sleep_us);
                    soc.timer.advance(jump, &soc.intc);
                    soc.arm_timer.advance(jump, &soc.intc);
                    soc.pm.advance(jump);
                    soc.advanceAudio(jump);
                    soc.advancePins();
                    soc.usb.pollNetwork(soc.vc_ram);
                    soc.sdhci.wifi.pollNetwork();
                    soc.pollGenet();
                    soc.usb.wakeIfPending();
                    for (0..num_cores) |i| {
                        if (!cpus[i].halted_spin) {
                            soc.setCoreTimerLines(@intCast(i), cpus[i].mmu.syncGenericTimer(soc.timer.counter));
                        }
                    }
                    soc.updateIrqs();
                }
            } else if (realtime) {
                // Headless: sleep until the next timer deadline, guest vblank, or USB poll.
                var timer_wait_us = @min(
                    soc.timer.usUntilNextMatch(1_000_000),
                    @min(
                        soc.arm_timer.usUntilNextMatch(1_000_000),
                        @min(soc.pm.usUntilWatchdogExpire(1_000_000), soc.usUntilPinEdge(1_000_000)),
                    ),
                );
                for (0..num_cores) |i| {
                    if (!cpus[i].halted_spin) {
                        timer_wait_us = @min(timer_wait_us, cpus[i].mmu.usUntilNextGenericTimer(1_000_000));
                    }
                }
                const usb_active = soc.usb.pending_csplit_sof or
                    (soc.usb.sof_wakeup_frames > 0) or
                    soc.usb.hid.hasPendingInterruptIn() or
                    soc.usb.hid.hasEthBulkIn() or
                    soc.sdhci.wifi.hasPendingRx();
                const until_vblank_us: u64 = 16_667 -| (soc.timer.counter -| last_guest_vblank_us);
                var sleep_us = @min(timer_wait_us, @max(until_vblank_us, 1));
                if (usb_active) sleep_us = @min(sleep_us, 1000);
                host_posix.sleepUs(sleep_us);
                soc.usb.pollNetwork(soc.vc_ram);
                soc.sdhci.wifi.pollNetwork();
                soc.pollGenet();
                soc.usb.wakeIfPending();
                soc.updateIrqs();
                noteRealtimeIdle(&rt_idle_no_deadline_since_ns, timer_wait_us, cpus);
            } else {
                // Fast-forward timer to next compare match, ARM timer, watchdog, or core generic timer during boot / headless mode
                var timer_wait_us = @min(
                    soc.timer.usUntilNextMatch(1_000_000),
                    @min(
                        soc.arm_timer.usUntilNextMatch(1_000_000),
                        @min(soc.pm.usUntilWatchdogExpire(1_000_000), soc.usUntilPinEdge(1_000_000)),
                    ),
                );
                for (0..num_cores) |i| {
                    if (!cpus[i].halted_spin) {
                        timer_wait_us = @min(timer_wait_us, cpus[i].mmu.usUntilNextGenericTimer(1_000_000));
                    }
                }
                const usb_active = soc.usb.pending_csplit_sof or
                    (soc.usb.sof_wakeup_frames > 0) or
                    soc.usb.hid.hasPendingInterruptIn() or
                    soc.usb.hid.hasEthBulkIn() or
                    soc.sdhci.wifi.hasPendingRx();
                const until_vblank_us: u64 = 16_667 -| (soc.timer.counter -| last_guest_vblank_us);
                var jump = @min(timer_wait_us, @max(until_vblank_us, 1));
                if (usb_active) jump = @min(jump, 1000);
                jump = @max(jump, 1);
                soc.timer.advance(jump, &soc.intc);
                soc.arm_timer.advance(jump, &soc.intc);
                soc.pm.advance(jump);
                soc.advanceAudio(jump);
                soc.advancePins();
                if (soc.timer.counter -| last_guest_vblank_us >= 16_667) {
                    last_guest_vblank_us = soc.timer.counter;
                    soc.triggerVblank();
                }
                for (0..num_cores) |i| {
                    if (!cpus[i].halted_spin) {
                        soc.setCoreTimerLines(@intCast(i), cpus[i].mmu.syncGenericTimer(soc.timer.counter));
                    }
                }
                soc.updateIrqs();
                var any_woke = false;
                for (0..num_cores) |i| {
                    if (cpus[i].halted_spin) continue;
                    const cid: u2 = @intCast(i);
                    if (soc.hasPendingIrqForCore(cid) or soc.hasPendingFiqForCore(cid)) {
                        cpus[i].mmu.halted_wfi = false;
                        any_woke = true;
                    }
                }
                if (!any_woke and timer_wait_us >= 1_000_000) {
                    cpus[0].mmu.halted_wfi = false;
                }
            }
        }

        if (!guest_ready_for_realtime_sleep and soc.timer.counter -| last_guest_vblank_us >= 16_667) {
            last_guest_vblank_us = soc.timer.counter;
            soc.triggerVblank();
        }

        const now_ns = monotonicNs();
        // Headless `--clock instructions` runs use only the guest-time vblank above, to stay reproducible.
        if ((realtime or wl_win != null) and now_ns -| last_vblank_ns >= vblank_interval_ns) {
            last_vblank_ns = now_ns;
            last_guest_vblank_us = soc.timer.counter;
            soc.triggerVblank();

            if (wl_win) |w| {
                const frame_active_us = active_us_accum;
                active_us_accum = 0;

                try w.pollEvents();
                soc.setHdmiConnected(w.status.hdmi_connected);
                soc.setDsiConnected(w.status.dsiPluggedIn());
                soc.setAudioConnected(w.status.audio_connected);
                soc.setCpuTemperatureCelsius(w.status.cpu_temperature_c);
                soc.usb.hid.net.dhcp_enabled = w.status.dhcp_enabled;
                soc.sdhci.wifi.net.dhcp_enabled = w.status.dhcp_enabled;
                soc.usb.wakeIfPending();
                soc.updateIrqs();

                const prev_act = w.status.act_led_on;
                const prev_pwr = w.status.pwr_led_on;
                const leds = soc.sampleBoardLeds(w.status.power_connected);
                w.status.act_led_on = leds.act_on;
                w.status.pwr_led_on = leds.pwr_on;
                const leds_changed = w.boardShown() and ((leds.act_on != prev_act) or (leds.pwr_on != prev_pwr));

                const prev_display_active = w.status.display_active;
                const disp_pixels = w.displayPixels();
                const disp_res = if (socOutput(w.status.shownDisplay())) |out|
                    soc.renderDisplayFrameIfChanged(
                        out,
                        disp_pixels,
                        !prev_display_active,
                        frame_active_us > 0,
                    )
                else
                    Bcm2835.DisplayFrame{ .active = false, .changed = false };
                w.status.display_active = disp_res.active;
                const hdmi_changed = disp_res.changed or (disp_res.active != prev_display_active);
                if (disp_res.changed) {
                    w.notifyDisplayUpdated();
                }

                _ = soc.gpio.takeUiDirty();
                const pi_changed = pi_win.sync(w, soc, true);
                const need_present = hdmi_changed or
                    leds_changed or
                    pi_changed or
                    w.ui_dirty;
                if (need_present) {
                    w.compositeUi();
                    try w.present();
                }
            } else if (offscreen_display) |fb| {
                const frame_active_us = active_us_accum;
                active_us_accum = 0;
                _ = soc.renderDisplayFrameIfChanged(.hdmi, fb, false, frame_active_us > 0);
            }
        }
    }

    if (opts.profile_path) |path| {
        var instructions: u64 = 0;
        for (cpus[0..num_cores]) |*c| instructions += c.cycles;
        var report: std.Io.Writer.Allocating = .init(gpa);
        defer report.deinit();
        try profile.write(&report.writer, .{ .wall_ns = monotonicNs() - run_start_ns, .guest_us = soc.timer.counter, .instructions = instructions });
        const file = try std.Io.Dir.cwd().createFile(threaded.io(), path, .{});
        defer file.close(threaded.io());
        try file.writeStreamingAll(threaded.io(), report.written());
    }

    if (opts.observed) |o| {
        const sent = soc.uart0.tx_log[0..@min(soc.uart0.tx_log_len, o.uart_tx.len)];
        @memcpy(o.uart_tx[0..sent.len], sent);
        o.uart_tx_len = sent.len;
    }

    if (opts.headless) {
        if (cpus[0].is_aarch64) {
            std.debug.print(
                "\n[fauxpi] Stopped (AArch64) at cycle={d} pc=0x{x:0>16} lr=0x{x:0>16} sp=0x{x:0>16} pstate=0x{x:0>8} sctlr_el1=0x{x:0>8} ttbr0_el1=0x{x:0>16} timer_us={d} uart_tx={d}\n",
                .{
                    cpus[0].cycles,
                    cpus[0].pc64,
                    cpus[0].x[30],
                    cpus[0].sp_el[1],
                    cpus[0].pstate,
                    cpus[0].mmu.sctlr_el1,
                    cpus[0].mmu.ttbr0_64,
                    soc.timer.counter,
                    soc.uart0.tx_log_len,
                },
            );
        } else {
            std.debug.print(
                "\n[fauxpi] Stopped at cycle={d} pc=0x{x:0>8} lr=0x{x:0>8} sp=0x{x:0>8} cpsr=0x{x:0>8} sctlr=0x{x:0>8} ttbr0=0x{x:0>8} timer_us={d} uart_us={d}\n",
                .{
                    cpus[0].cycles,
                    cpus[0].r[15],
                    cpus[0].r[14],
                    cpus[0].r[13],
                    cpus[0].cpsr,
                    cpus[0].mmu.sctlr,
                    cpus[0].mmu.ttbr0,
                    soc.timer.counter,
                    soc.uart0.tx_log_len,
                },
            );
        }
        if (num_cores > 1) {
            for (1..num_cores) |i| {
                const pc_val: u64 = if (cpus[i].is_aarch64) cpus[i].pc64 else cpus[i].r[15];
                std.debug.print(
                    "  core[{d}] spin={} wfi={} cycles={d} pc=0x{x:0>8} cpsr=0x{x:0>8}\n",
                    .{ i, cpus[i].halted_spin, cpus[i].mmu.halted_wfi, cpus[i].cycles, pc_val, cpus[i].cpsr },
                );
            }
        }
        const test_fb = try gpa.alloc(u32, @as(usize, opts.width) * @as(usize, opts.height));
        defer gpa.free(test_fb);
        const active_disp = soc.renderDisplayFrame(.hdmi, test_fb, opts.width, opts.height);
        var non_black: usize = 0;
        for (test_fb) |px| {
            if ((px & 0x00FF_FFFF) != 0) non_black += 1;
        }
        // What a test sees of the display. The oracle draws its findings on HDMI for a board that
        // cannot be reached over the wire, and a count of lit pixels is enough to say that the
        // firmware granted a framebuffer and something was drawn into it.
        //
        // The bands of lit scanlines are counted too, because that is the number of rows the
        // report is showing. A count is what a person reads off the screen first, and a report
        // whose rows go missing at the bottom reads exactly like a board that stopped before
        // drawing them -- so the count is worth a test of its own.
        if (opts.observed) |o| {
            o.screen_pixels = non_black;
            // Bands of scanlines carrying text, rather than bands carrying any light at all: the
            // report's background is deliberately not black, so that a framebuffer granted and
            // written to cannot be mistaken for a monitor with no signal, and that makes every
            // scanline lit. Text is what is green or what is the tag's blue; the white band across
            // the top is neither, being white.
            //
            // How thick a band is matters as much as how many there are. What a person reads is a
            // share of the screen, not a count of pixels, and a report drawn at a fixed number of
            // pixels to the dot is a different size on every display: the rows that filled a
            // 640 by 480 picture became, in the firmware's own mode, a few millimetres of
            // television that read from a sofa as a board which had drawn nothing at all. So the
            // thickest band is measured, and the test says what share of the picture a row owes.
            var bands: usize = 0;
            var band_px: usize = 0;
            var tallest: usize = 0;
            var in_band = false;
            var bad_rows: u32 = 0;
            var y: usize = 0;
            while (y < opts.height) : (y += 1) {
                var texty = false;
                var redy = false;
                for (test_fb[y * opts.width ..][0..opts.width]) |px| {
                    const r = (px >> 16) & 0xff;
                    const g = (px >> 8) & 0xff;
                    const b = px & 0xff;
                    if (r > 0xc0 and g < 0x80 and b < 0x80) redy = true;
                    if (g > 0x80 and r < 0xc0) {
                        texty = true;
                    } else if (b > 0xc0 and r < 0xc0) {
                        texty = true;
                    }
                    if (texty and redy) break;
                }
                if (texty and !in_band) bands += 1;
                if (texty) {
                    band_px += 1;
                    if (band_px > tallest) tallest = band_px;
                    // Which row this is, counted the way a person counts them down the screen,
                    // so that a test can name the reading it cares about rather than only say
                    // that something somewhere is wrong.
                    if (redy and bands <= 32) bad_rows |= @as(u32, 1) << @intCast(bands - 1);
                } else band_px = 0;
                in_band = texty;
            }
            o.screen_rows = bands;
            o.screen_row_px = tallest;
            o.screen_bad_rows = bad_rows;

            // Pixels drawn in a colour that is not the same read backwards. A count of lit pixels
            // cannot tell one colour from another, which is how the report's constants came to be
            // stored back to front and red reached a real board as blue with every test passing --
            // and green could not have caught it either, green being the middle byte and so the one
            // byte a red-blue swap leaves alone. The tag is blue and tells them apart.
            var green: usize = 0;
            var tag_blue: usize = 0;
            var red: usize = 0;
            for (test_fb) |px| {
                const r = (px >> 16) & 0xff;
                const g = (px >> 8) & 0xff;
                const b = px & 0xff;
                if (g > 0x80 and r < 0x60 and b < 0x60) green += 1;
                if (b > r + 0x40 and g > 0x40) tag_blue += 1;
                if (r > 0xc0 and g < 0x80 and b < 0x80) red += 1;
            }
            o.screen_green = green;
            o.screen_tag_blue = tag_blue;
            o.screen_red = red;
        }
        std.debug.print(
            "  hvs displist=[0x{x},0x{x},0x{x}] active={} non_black_pixels={d}/{d}\n",
            .{
                soc.hvs.displist[0],
                soc.hvs.displist[1],
                soc.hvs.displist[2],
                active_disp,
                non_black,
                test_fb.len,
            },
        );
        if (soc.dsi_connected) {
            const size = soc.outputSize(.dsi);
            const dsi_px = test_fb[0 .. @as(usize, size.width) * size.height];
            const dsi_active = soc.renderDisplayFrame(.dsi, dsi_px, size.width, size.height);
            var dsi_non_black: usize = 0;
            for (dsi_px) |px| {
                if ((px & 0x00FF_FFFF) != 0) dsi_non_black += 1;
            }
            std.debug.print("  dsi enabled={} lit={} active={} non_black_pixels={d}/{d}\n", .{
                soc.dsi1.enabled(),
                soc.touch_display.lit(),
                dsi_active,
                dsi_non_black,
                dsi_px.len,
            });
        }
    }
    if (strict_stopped) return error.UnsupportedHardwareUsed;
}

test {
    std.testing.refAllDecls(@This());
}

test "parseHdmiSize parses WxH strings and rejects malformed dimensions" {
    const testing = std.testing;
    const def = parseHdmiSize("1280x720").?;
    try testing.expectEqual(@as(u16, 1280), def.width);
    try testing.expectEqual(@as(u16, 720), def.height);

    const upper = parseHdmiSize("800X480").?;
    try testing.expectEqual(@as(u16, 800), upper.width);
    try testing.expectEqual(@as(u16, 480), upper.height);

    try testing.expect(parseHdmiSize("1280") == null);
    try testing.expect(parseHdmiSize("0x720") == null);
    try testing.expect(parseHdmiSize("1280x0") == null);
    try testing.expect(parseHdmiSize("abcxdef") == null);
}

test "RealtimeClock follows the host clock and absorbs long host stalls" {
    const testing = std.testing;
    var clock = RealtimeClock.start(1_000_000_000);
    try testing.expectEqual(@as(u64, 0), clock.ticks(1_000_000_000, 0));
    try testing.expectEqual(@as(u64, 1500), clock.ticks(1_001_500_000, 0));
    // Guest already caught up: nothing to advance
    try testing.expectEqual(@as(u64, 0), clock.ticks(1_001_500_000, 1500));

    // A 10 s stall advances guest time by at most `max_step_us`; the rest is absorbed
    const guest_us: u64 = 1500;
    try testing.expectEqual(RealtimeClock.max_step_us, clock.ticks(11_001_500_000, guest_us));
    const after_stall = guest_us + RealtimeClock.max_step_us;
    try testing.expectEqual(@as(u64, 0), clock.ticks(11_001_500_000, after_stall));
    try testing.expectEqual(@as(u64, 1000), clock.ticks(11_002_500_000, after_stall));
}

test "a Pi 4 boots and takes its first interrupt" {
    const mkimage = @import("mkimage");
    const gpa = std.testing.allocator;
    // The tree and the card it goes on are built once and thrown away together
    var arena_state = std.heap.ArenaAllocator.init(gpa);
    defer arena_state.deinit();
    const arena = arena_state.allocator();

    // A card of the test's own making: the firmware's settings, the boot test's kernel, and a
    // device tree only so that the loader finds one, this guest never reading it.
    var tree = try fdt.Tree.initEmpty(arena);
    try tree.root.setStringProp(arena, "model", "Raspberry Pi 4 Model B");

    const card = try mkimage.build(arena, .{}, &.{
        .{ .name = "config.txt", .data = "arm_64bit=1\nkernel=kernel8.img\nenable_uart=1\n" },
        .{ .name = "kernel8.img", .data = @embedFile("pi4_kernel") },
        .{ .name = "bcm2711-rpi-4-b.dtb", .data = try tree.serialize(arena) },
    });

    var observed: RunObserved = .{};
    try runSimulator(gpa, .empty, .{
        .sd_image = card,
        .board_model = .pi_4_b,
        .headless = true,
        .power = true,
        .clock = .instructions,
        .sequential_cores = true,
        // The timer is armed 2000 ticks out, which the guest reaches in a few hundred
        // instructions; the rest is room for it to count all the way out and say it never
        // came, so that a Pi 4 with no tick fails here rather than running on.
        .max_steps = 800_000,
        .observed = &observed,
    });

    // 'W' is the guest waiting with interrupts unmasked; 'Y' is the ID it acknowledged being
    // the 30 that `bcm2711.dtsi` gives the EL1 physical timer. 'WT' is what a Pi 4 said before
    // its timer line reached the GIC: it waited, and the tick a kernel schedules on never came.
    try std.testing.expectEqualStrings("WY\n", observed.uart_tx[0..observed.uart_tx_len]);
}

test "a client drives a bare-metal Pi 4 over Ethernet and reads its GPU" {
    const mkimage = @import("mkimage");
    const gpa = std.testing.allocator;
    var arena_state = std.heap.ArenaAllocator.init(gpa);
    defer arena_state.deinit();
    const arena = arena_state.allocator();

    var tree = try fdt.Tree.initEmpty(arena);
    try tree.root.setStringProp(arena, "model", "Raspberry Pi 4 Model B");

    const card = try mkimage.build(arena, .{}, &.{
        .{ .name = "config.txt", .data = "arm_64bit=1\nkernel=kernel8.img\nenable_uart=1\n" },
        .{ .name = "kernel8.img", .data = @embedFile("v3d_oracle_kernel") },
        .{ .name = "bcm2711-rpi-4-b.dtb", .data = try tree.serialize(arena) },
    });

    // The whole point of the image, exercised the way it is meant to be used: the board is told
    // what to read, over its own Ethernet, and says what it found. Nothing about a GPU is compiled
    // into the card -- these addresses come from the test, which is what makes a new question a
    // new line here rather than a new image.
    //
    // The two async bridges and the graphics domain first, then V3D's own identity: core and hub.
    // `fec04000` is core 0's IDENT0 and `fec00008` the hub's, which answer the same word.
    var observed: RunObserved = .{
        .requests = &.{
            \\fauxpi-cmd 1
            \\r fe00a020
            \\r fec11020
            \\r fe10010c
            \\
            ,
            \\fauxpi-cmd 2
            \\w fe10010c 5a001040
            \\w fec11008 5a000004
            \\w fec1100c 5a000004
            \\r fec04000
            \\r fec04004
            \\r fec04008
            \\r fec00008
            \\r fec0000c
            \\r fec00010
            \\r fec00014
            \\
            ,
        },
        // The network swallows the board's first request for an address, which is what a switch
        // port does for the first seconds after a link comes up. A board that asks once and waits
        // gets nothing on such a port, and a real one got nothing for exactly that reason: every
        // row of its screen said the controller was working and it still had no address. With
        // this set, the beacon below is only sent if the board asked a second time.
        .dhcp_ignore = 1,
    };
    try runSimulator(gpa, .empty, .{
        .sd_image = card,
        .board_model = .pi_4_b,
        .headless = true,
        // The picture the oracle asks its firmware for, which it reports in row 000d. It used to
        // ask for nothing and take what was already up, and on a Pi 400 that is 640 by 480 -- a
        // picture with room for seventeen rows at a dot large enough to photograph, which is one
        // row fewer than it now has to say. A monitor that cannot do this is a monitor the image
        // falls back to adopting from, so the display here is the one a board is plugged into
        // rather than the smallest one that works.
        .width = 1280,
        .height = 720,
        .power = true,
        .clock = .instructions,
        .sequential_cores = true,
        .max_steps = 400_000_000,
        .observed = &observed,
    });

    // That the board said where it was at all is the first thing to check: a beacon means the
    // link came up, the DMA is moving frames and the address was granted. Before this image
    // beaconed, a board that failed anywhere in that chain was indistinguishable from one that
    // was never plugged in.
    //
    // The address in it is granted only on a second request, the network above having swallowed
    // the first, and is asked for from inside the serving loop rather than before it. Both are
    // the same lesson from the same board: the one moment a machine is certain to ask for an
    // address is the moment its network is least able to answer.
    try std.testing.expectEqualStrings(
        "fauxpi-oracle pi4 mac=b827eb000ac1 ip=10.0.2.15 port=9000\n",
        observed.heardBeacon(),
    );

    // And it said who it was when asked. Without this a client cannot resolve the address the
    // beacon just gave it, so the only way to reach the board is to broadcast at everybody.
    //
    // One answer, not two: the board is asked about its router's address first and its own after,
    // and the first is not its to answer. A reply to it would not be a lie -- the board can only
    // claim the address it holds -- but it is a frame nobody asked this board for, sent to a
    // machine that is waiting to hear from somebody else.
    try std.testing.expect(observed.arp_answered);
    try std.testing.expectEqual(@as(u32, 1), observed.arp_replies);

    // `62726467` is "brdg" little-endian, which is how the power driver satisfies itself that an
    // async bridge is there at all.
    //
    // `00001000` is the answer the oracle was built to fetch, and it is a Raspberry Pi 400's own:
    // `PM_ENAB` and nothing else in the graphics domain, which is to say powered down and held in
    // reset with `V3DRSTN` clear. This line used to read `000000f7` -- every bit but MEMREP, and
    // no ENAB -- which was FauxPi's invention and said the opposite. A simulator that starts the
    // 3D core powered lets a driver that never powers it up work here and hang on a board.
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 1
        \\r fe00a020 62726467
        \\r fec11020 62726467
        \\r fe10010c 00001000
        \\end
        \\
    , observed.reply(0));

    // The three writes are the power-up a Pi 4 needs, sent from the client over Ethernet: let the
    // core out of reset in `PM_GRAFX`, keeping the enable bit the firmware leaves set, and then
    // take the stop off each half of the second AXI bridge. `bcm2835_asb_power_on` does exactly
    // this and nothing else on a BCM2711 -- the `POWUP` handshake beneath it is skipped on this
    // chip. Without them every read that follows comes back zero, which is the state a board
    // hands over and which this simulator now hands over too.
    //
    // V3D 4.2: `04443356` is the core's magic, and `81001422` its version -- 4 and 2 in the middle
    // digits. The hub's `000e1124` and the two after it are what the kernel's driver reads to size
    // the thing before it will touch it.
    //
    // All seven are a Raspberry Pi 400's own, read back off a board through this same command, and
    // three of them were wrong here until it said so. `42554856` is "VHUB": the hub has a magic of
    // its own and this answered "V3D" in both places. `81001422` has a VPM size of 8 where this
    // said 1. And `40078121` was zero, so anything reading the core's second identity word for a
    // capability got nothing at all.
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 2
        \\w fe10010c 5a001040
        \\w fec11008 5a000004
        \\w fec1100c 5a000004
        \\r fec04000 04443356
        \\r fec04004 81001422
        \\r fec04008 40078121
        \\r fec00008 42554856
        \\r fec0000c 000e1124
        \\r fec00010 00000100
        \\r fec00014 00000e00
        \\end
        \\
    , observed.reply(1));

    // The board also drew all of that on a monitor, which is the output that depends on nothing
    // this image brings up -- and so the only one that can report a failure to bring up Ethernet.
    //
    // Eighteen rows: how far it got, a heartbeat, twelve registers off the chip, the address it
    // was granted, the size and pitch of the picture, and what the firmware had left in the PHY's
    // two clock delays. The count is fixed by design, each fact keeping its own row, so that the
    // number on the screen is never itself a thing to interpret.
    //
    // Seventeen was the count for as long as the board drew into 640 by 480, which is what the
    // firmware brings up when nobody asks it for anything: at a dot large enough to photograph,
    // that picture holds seventeen rows and no more, and the eighteenth fact had to push one off.
    // The image asks for 1280 by 720 now and caps the dot, so the extra pixels turn into rows
    // rather than into larger digits.
    // Almost the whole screen is lit, because the background is painted rather than left black.
    // That is the check that the firmware granted a framebuffer and this image filled it, which is
    // the one thing a person can tell from the other side of a room with nothing else working.
    try std.testing.expect(observed.screen_pixels > 250_000);
    try std.testing.expectEqual(@as(usize, 18), observed.screen_rows);
    // A row has to be worth between a twenty-fourth and a twentieth of the picture's height, and
    // both halves of that are requirements: smaller and nobody reads it from across a room,
    // larger and the rows below it run off the bottom. This is the one thing the screen's
    // geometry has to get right that no count of pixels or of rows can see, because the report is
    // sized from the picture rather than fixed -- and a dot fixed at four pixels, which is what
    // the first screens drew, is too large here and fails the second half.
    // 720 is the height the oracle asks the firmware for, and a row is 28 pixels of it: the dot
    // is capped at four and a glyph inks seven of its eight rows. That is a twenty-sixth of the
    // picture where it used to be a twenty-third of a shorter one, so a digit is about a tenth
    // smaller against the screen than the one in the photographs this was read from, and larger
    // in pixels. The lower bound is a twenty-eighth to allow exactly that and no more.
    try std.testing.expect(observed.screen_row_px * 28 >= 720);
    try std.testing.expect(observed.screen_row_px * 20 <= 720);

    // And the colours in the channels they belong in. Every reading on this board is as it should
    // be, so what is drawn is green and the tags beside it blue; the point of both checks is the
    // channel, not the amount. Blue is the one that matters: a tag is red when the words of a
    // colour are stored in the opposite order, and green would look the same either way.
    try std.testing.expect(observed.screen_green > 1_000);
    try std.testing.expect(observed.screen_tag_blue > 1_000);

    // And not one reading comes back bad -- every row, with no exception. Counting pixels cannot
    // say this: a report whose every network row is a complaint still has nine happy rows above
    // them, which is green enough to pass any threshold, and that is how a transmit path that
    // moved nothing went on passing. The rows themselves have to be named.
    //
    // The last row used to be exempt, because it held the transmit engine's read pointer, which
    // this simulator does not model and which therefore read zero however well the rest worked.
    // That exemption outlived the row: it now holds the loopback self-test, which the simulator
    // does model, and leaving the exemption in place meant a broken loopback passed in silence.
    try std.testing.expectEqual(@as(u32, 0), observed.screen_bad_rows);

    // And what the board said on a serial port nobody has: the link, then the lease. Everything
    // else it knows, it now says over the wire.
    try std.testing.expectEqualStrings(
        \\V3D-ORACLE
        \\SCREEN
        \\LINK
        \\DHCP=10.0.2.15
        \\ROUTER=10.0.2.2
        \\
    , observed.uart_tx[0..observed.uart_tx_len]);
}

test "a client drives a bare-metal Pi 3 over USB Ethernet and reads its GPU" {
    const mkimage = @import("mkimage");
    const gpa = std.testing.allocator;
    var arena_state = std.heap.ArenaAllocator.init(gpa);
    defer arena_state.deinit();
    const arena = arena_state.allocator();

    var tree = try fdt.Tree.initEmpty(arena);
    try tree.root.setStringProp(arena, "model", "Raspberry Pi 3 Model B Plus");

    const card = try mkimage.build(arena, .{}, &.{
        .{ .name = "config.txt", .data = "arm_64bit=1\nkernel=kernel8.img\nenable_uart=1\n" },
        .{ .name = "kernel8.img", .data = @embedFile("v3d_oracle_kernel_pi3") },
        .{ .name = "bcm2710-rpi-3-b-plus.dtb", .data = try tree.serialize(arena) },
    });

    // A VideoCore IV's three identity words, at the Pi 3's own peripheral base. The board is told
    // where to look by the same client that tells a Pi 4, over a link that could hardly be more
    // different: there is no MAC in a BCM2837 at all, so every one of these datagrams crossed a
    // USB host stack -- root port, hub, the hub's port 1, the LAN7515 behind it.
    var observed: RunObserved = .{ .requests = &.{
        \\fauxpi-cmd 1
        \\r 3fc00000
        \\r 3fc00004
        \\r 3fc00008
        \\
        ,
    } };
    try runSimulator(gpa, .empty, .{
        .sd_image = card,
        .board_model = .pi_3_b_plus,
        .headless = true,
        // The same picture the Pi 4's test gives it: one image draws both boards' reports.
        .width = 1280,
        .height = 720,
        .power = true,
        .clock = .instructions,
        .sequential_cores = true,
        .max_steps = 400_000_000,
        .observed = &observed,
    });

    try std.testing.expectEqualStrings(
        // A different MAC from the Pi 4's, because it is a different chip: this address belongs
        // to the LAN7515 behind the USB hub, where the other belongs to the GENET in the SoC.
        "fauxpi-oracle pi3 mac=b827eb0003b1 ip=10.0.2.15 port=9000\n",
        observed.heardBeacon(),
    );

    // And it said who it was when asked. Without this a client cannot resolve the address the
    // beacon just gave it, so the only way to reach the board is to broadcast at everybody.
    //
    // One answer, not two: the board is asked about its router's address first and its own after,
    // and the first is not its to answer. A reply to it would not be a lie -- the board can only
    // claim the address it holds -- but it is a frame nobody asked this board for, sent to a
    // machine that is waiting to hear from somebody else.
    try std.testing.expect(observed.arp_answered);
    try std.testing.expectEqual(@as(u32, 1), observed.arp_replies);

    // Nine rows where the Pi 4 shows seventeen: how far it got, a heartbeat, the Ethernet chip's
    // identity, the address, the picture's size and pitch, and the two that are the board's own
    // rather than any chip's -- who on the wire it is asking after and who has answered. The USB
    // link has nothing else to show: almost none of it is ours, being a chip behind a hub behind
    // a host controller, and there is no register window to read the way there is on the other
    // board. Which is the reason those two rows matter more here, not less.
    try std.testing.expectEqual(@as(usize, 9), observed.screen_rows);
    // Every row of the Pi 3's report is good news, there being no read pointer among them.
    try std.testing.expectEqual(@as(u32, 0), observed.screen_bad_rows);

    // V3D 2.1: `02443356` against the Pi 4's `04443356`, and a version word that says 2.1 where
    // the other says 4.2. Reading both boards with one client is the reason the seam between them
    // is a link rather than a GPU -- nothing above `wire.zig` knows which board it is on.
    try std.testing.expectEqualStrings(
        \\fauxpi-rsp 1
        \\r 3fc00000 02443356
        \\r 3fc00004 41101411
        \\r 3fc00008 0000010f
        \\end
        \\
    , observed.reply(0));

    // LAN_ID is the USB link saying what it found: the Ethernet chip's own identity, read
    // through the hub in front of it. The hub would answer plausibly to a good deal, so this is
    // what says the control path reached the chip rather than stopping politely one device short.
    try std.testing.expectEqualStrings(
        \\V3D-ORACLE
        \\SCREEN
        \\LAN_ID=78000002
        \\LINK
        \\DHCP=10.0.2.15
        \\ROUTER=10.0.2.2
        \\
    , observed.uart_tx[0..observed.uart_tx_len]);
}
