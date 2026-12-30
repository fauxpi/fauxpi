//! FauxPi's window, as kete widgets: the title bar, the HDMI output with the
//! sheet over (or above) it, where the board is drawn with what is plugged
//! into it (each connector and peripheral a toggle) and its settings, and the
//! GPIO panel below. `Shell` is what they show and change; the window acts on
//! its `events`.
//!
//! The keyboard goes to the guest's USB keyboard unless a field has it, or
//! the sheet covers the display; the pointer over the display is the guest's
//! USB mouse.

const std = @import("std");
const kete = @import("kete");
const build_info = @import("build_info");
const host_posix = @import("../host/posix.zig");
const canvas_mod = @import("canvas.zig");
const board = @import("board.zig");
const board_state = @import("board_state.zig");
const rp2 = @import("../rp2/rp2.zig");
const drawing = @import("board_drawing.zig");
const gpio_model = @import("gpio_model.zig");
const SerialConsole = @import("serial_console.zig").SerialConsole;
const SerialPort = rp2.SerialPort;
const num_ports = std.enums.values(SerialPort).len;
const timeline = @import("timeline.zig");
const SignalTrace = @import("signal_trace.zig").SignalTrace;
const Gpio = @import("../bcm283x/gpio.zig").Gpio;
const UsbHidComposite = @import("../usb/hid.zig").UsbHidComposite;
const TouchDisplay = @import("../devices/touch_display.zig").TouchDisplay;
const pin_devices = @import("../devices/pin_devices.zig");
const PinDevice = pin_devices.PinDevice;
const device_drawing = @import("device_drawing.zig");
const BusId = pin_devices.BusId;

const Widget = kete.Widget;
const BuildContext = kete.BuildContext;
const WidgetNode = kete.WidgetNode;
const Constraints = kete.Constraints;
const Size = kete.Size;
const Point = kete.Point;
const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Theme = canvas_mod.Theme;
const BoardModel = board.BoardModel;
const BoardState = board_state.BoardState;
const SystemStatus = board_state.SystemStatus;
const SdCardSize = board_state.SdCardSize;
const WifiSecurity = board_state.WifiSecurity;
const InteractiveTarget = drawing.InteractiveTarget;

pub const title_bar_height: u32 = 44;
/// The row of tabs over a Raspberry Pi's display (its displays', its pins', its UARTs'...): as
/// tall as a tab, and the padding over and under it.
pub const tabs_bar_height: u32 = 42;

/// The guest's HDMI output.
/// A display's picture (HDMI's, or the Touch Display's).
pub const Screen = struct {
    /// Its size, in the guest's pixels.
    width: u32,
    height: u32,
    /// Its pixels (`width` by `height`).
    fb: []const u32 = &.{},
    /// `fb` as kete draws it (scaled on the GPU), if it is no bigger than
    /// kete's images can be; or else it is scaled on the CPU.
    image: ?kete.gfx.Image = null,
    /// Changes when `fb` does.
    gen: u64 = 1,
};

/// What happened that the window acts on (and clears).
pub const Events = struct {
    /// The settings changed: to be saved.
    save: bool = false,
    /// Power was connected: the board boots.
    power_on: bool = false,
    /// The SD card went in, came out, or another card image was chosen.
    sd_in: bool = false,
    sd_out: bool = false,
    sd_chosen: bool = false,
    /// An image file is to be picked, to make an SD card from.
    pick_image: bool = false,
    /// A UF2 file is to be picked, to write into the Pico's flash.
    pick_firmware: bool = false,
    /// Another board was chosen: the window's title changes.
    board_changed: bool = false,
    /// The HDMI monitor's resolution was set: its picture changes size.
    hdmi_resized: bool = false,
};

/// What the window's widgets show and change: the board, its status and
/// GPIO, the guest's keyboard and mouse, and how the window is arranged.
pub const Shell = struct {
    board: *BoardState,
    status: *SystemStatus,
    gpio: *Gpio,
    /// The guest's USB keyboard and mouse (and network adapter), if it has them.
    hid: ?*UsbHidComposite = null,
    /// The Touch Display's touch controller, which the pointer on its picture presses.
    touch: ?*TouchDisplay = null,
    /// The text font, to measure what the drawings write.
    font: canvas_mod.Font,
    hdmi: Screen,
    /// A Pi 4's second HDMI output. Nothing draws into it yet, so it stays at no signal.
    hdmi1: Screen,
    /// The Touch Display's picture.
    dsi: Screen,

    /// Whether the sheet is shown over the board's area, and its settings are.
    sheet_open: bool = true,
    settings_open: bool = false,
    /// From the last layout: the window's size, and the display's place in its area.
    width: u32 = 0,
    height: u32 = 0,
    display_rect: kete.Rect = .{ .x = 0, .y = 0, .w = 0, .h = 0 },
    display_area: Size = .{},
    /// What the pointer is over on the board, to say what it is.
    board_tip: ?BoardDiagram.Tip = null,
    events: Events = .{},
    /// A microcontroller's serial consoles (UART0's, UART1's and USB's), which its display area
    /// shows, and the one it shows.
    serials: [num_ports]SerialConsole = @splat(.{}),
    serial_port: SerialPort = .uart0,
    /// Whether one was chosen (rather than the first that printed, which it shows until then).
    serial_chosen: bool = false,
    /// Whether the software has the board's Bluetooth radio up.
    bluetooth_up: bool = false,

    /// The ports there are to use (a UART with pins set up, USB once opened): only they have tabs.
    serial_available: [num_ports]bool = @splat(false),
    /// A microcontroller's pins over time (while it runs; kept, inactive, once it is off), and
    /// what of them is shown.
    trace: ?*const SignalTrace = null,
    trace_active: bool = false,
    timeline_view: timeline.View = .{},
    /// What its inputs are driven to from outside (by the timeline's buttons).
    pin_drive: timeline.Drive = .{},
    /// What each card's buttons in the SD card menu and dialog act on.
    card_actions: [max_cards]CardAction = undefined,
    /// What each firmware's buttons in the firmware's menu and dialog act on.
    firmware_actions: [max_cards]FirmwareAction = undefined,
    /// Whether the Manage Firmware dialog is open, and the firmware being renamed in it (and its
    /// name as typed).
    firmware_manage_open: bool = false,
    renaming_firmware: ?usize = null,
    firmware_rename_buf: [64]u8 = undefined,
    firmware_rename_len: usize = 0,
    /// The device being attached (or changed) in its dialog, while it is open.
    attach_form: ?AttachForm = null,
    /// The device whose tab is shown (its inputs and outputs) in place of a port's.
    device_tab: ?usize = null,
    /// How far the tabs are scrolled along, where there are more of them than fit.
    tab_scroll: timeline.PillScroll = .{},
    /// How far the devices' boxes are scrolled along the board, in pixels (negative is along it
    /// to the right), where there are more of them than fit across it.
    device_scroll: f32 = 0,
    /// Whether the CPU's tab is there (the firmware has turned on its temperature sensor), and
    /// shown in place of a port's.
    cpu_available: bool = false,
    cpu_tab: bool = false,
    /// The pins the firmware has each bus on (as the chip reports them; none while it is off):
    /// where the devices on them are wired, and (with none) warned of.
    bus_pins_used: [BusId.all.len]u64 = @splat(0),
    /// The pins the chip drives (none while it is off): a device's chip select it doesn't is
    /// warned of.
    pins_driven: u64 = 0,
    /// What the tooltip says of a device warned of.
    bus_tip_buf: [64]u8 = undefined,
    /// What each device's inputs' sliders set.
    input_bindings: [board_state.max_pin_devices * max_inputs]InputBinding = undefined,
    /// On a Raspberry Pi, a display (rather than a port's, the CPU's or a device's tab), or its
    /// pins, shown.
    pi_view: ?PiView = .display,
    /// A display device's picture, for its tab: the `picture_device`th's, as it was at
    /// `picture_gen`.
    picture_pixels: [max_picture_pixels]u32 = undefined,
    picture: ?kete.gfx.Image = null,
    picture_device: usize = 0,
    picture_gen: u32 = 0,

    const max_cards = 64;
    const max_inputs = 4;

    /// A tab: on a Raspberry Pi, a display's, or its pins'; a port's (a bus's, or USB's, a
    /// Pico's under its pins), the CPU's, or a device's.
    pub const Tab = union(enum) {
        display: board_state.DisplayOutput,
        pins,
        port: SerialPort,
        cpu,
        device: usize,
    };
    // HDMI0, HDMI1, DSI, each port's and the pins', then the CPU's and each device's
    pub const max_tabs = 4 + num_ports + 1 + board_state.max_pin_devices;

    pub const PiView = enum { display, pins };

    /// The most pixels a display device's picture has.
    const max_picture_pixels = blk: {
        var most: usize = 0;
        for (std.enums.values(pin_devices.Kind)) |k| if (k.picture()) |sz| {
            most = @max(most, @as(usize, sz[0]) * sz[1]);
        };
        break :blk most;
    };

    /// The `i`th device's picture, drawn as it is now.
    fn devicePicture(sh: *Shell, i: usize) ?*const kete.gfx.Image {
        const d = &sh.attached().slice()[i];
        const sz = d.kind().picture() orelse return null;
        const w: u32 = sz[0];
        const h: u32 = sz[1];
        if (sh.picture) |*img| if (img.width == w and img.height == h) {
            if (sh.picture_device == i and sh.picture_gen == d.shownGen()) return img;
            d.render(sh.picture_pixels[0 .. w * h]);
            img.changed();
            sh.picture_device = i;
            sh.picture_gen = d.shownGen();
            return img;
        };
        d.render(sh.picture_pixels[0 .. w * h]);
        sh.picture = .init(sh.picture_pixels[0 .. w * h], w, h);
        sh.picture.?.nearest = true;
        sh.picture_device = i;
        sh.picture_gen = d.shownGen();
        return &sh.picture.?;
    }

    /// What the attach dialog has: the device it attaches (or changes), and its bus.
    pub const AttachForm = struct {
        /// The device it changes (or null, to attach a new one).
        editing: ?usize = null,
        /// What is being attached, once it has been picked: a new one starts with nothing, so
        /// that the dialog asks what it is before how it is wired.
        kind: ?pin_devices.Kind = null,
        bus: BusId,
        /// Its address, on I2C.
        addr: u7,
        /// On SPI, the GPIO that selects it (or null, the bus's chip select).
        cs: ?u6 = null,
        /// The GPIOs its own pins are wired to (or null, the chip's usual ones).
        lines: [std.enums.values(pin_devices.Line).len]?u6 = @splat(null),
    };

    /// A device's input, as a slider sets it.
    pub const InputBinding = struct {
        shell: *Shell,
        device: usize,
        input: usize,

        fn set(b: *InputBinding, v: f32) void {
            const devices = b.shell.attached().slice();
            if (b.device >= devices.len) return;
            const d = &devices[b.device];
            const in = d.kind().inputs()[b.input];
            const scale = std.math.pow(f32, 10, @floatFromInt(in.decimals));
            in.set(&d.model, std.math.clamp(@round(v * scale) / scale, in.min, in.max));
        }

        /// What a switch sets: on is its most, off its least.
        fn toggle(b: *InputBinding, on: bool) void {
            const devices = b.shell.attached().slice();
            if (b.device >= devices.len) return;
            const d = &devices[b.device];
            const in = d.kind().inputs()[b.input];
            in.set(&d.model, if (on) in.max else in.min);
        }
    };

    pub fn init(b: *BoardState, status: *SystemStatus, gpio: *Gpio, hdmi: Screen, dsi: Screen) !Shell {
        return .{
            .board = b,
            .status = status,
            .gpio = gpio,
            .font = try canvas_mod.Font.init(canvas_mod.fira_ttf),
            .hdmi = hdmi,
            // The second socket's picture, which nothing fills in: that is its no signal
            .hdmi1 = .{ .width = hdmi.width, .height = hdmi.height },
            .dsi = dsi,
        };
    }

    /// The picture of the display shown.
    pub fn screen(sh: anytype) switch (@TypeOf(sh)) {
        *Shell => *Screen,
        else => *const Screen,
    } {
        return switch (sh.status.shownDisplay()) {
            .hdmi => &sh.hdmi,
            .hdmi1 => &sh.hdmi1,
            .dsi => &sh.dsi,
        };
    }

    /// Whether the sheet covers the display: the guest then gets no input.
    pub fn sheetCovers(sh: *const Shell) bool {
        return sh.sheet_open;
    }

    fn changed(sh: *Shell) void {
        sh.events.save = true;
    }

    /// Plugs in, or pulls out, what `target` is (not the SD card or the firmware).
    pub fn toggle(sh: *Shell, target: InteractiveTarget) void {
        const st = sh.status;
        switch (target) {
            .hdmi => {
                st.hdmi_connected = !st.hdmi_connected;
                // What is shown may change
                st.display_active = false;
                sh.gpio.setExternalPin(46, !st.hdmi_connected);
            },
            .hdmi1 => {
                // Its own cable, and nothing behind it yet
                st.hdmi1_connected = !st.hdmi1_connected;
                st.display_active = false;
            },
            .dsi => {
                st.dsi_connected = !st.dsi_connected;
                st.display_active = false;
            },
            .audio => st.audio_connected = !st.audio_connected,
            .power => {
                st.power_connected = !st.power_connected;
                if (st.power_connected) {
                    sh.events.power_on = true;
                } else {
                    st.display_active = false;
                    sh.gpio.resetSocState();
                }
                return;
            },
            .usb_hub => {
                st.usb_hub_connected = !st.usb_hub_connected;
                if (sh.hid) |h| h.hub_connected = st.usb_hub_connected;
            },
            .usb_keyboard => {
                st.usb_keyboard_connected = !st.usb_keyboard_connected;
                if (sh.hid) |h| h.keyboard_connected = st.usb_keyboard_connected;
            },
            .usb_mouse => {
                st.usb_mouse_connected = !st.usb_mouse_connected;
                if (sh.hid) |h| h.mouse_connected = st.usb_mouse_connected;
            },
            .ethernet => {
                st.ethernet_connected = !st.ethernet_connected;
                if (sh.hid) |h| h.ethernet_connected = st.ethernet_connected;
            },
        }
        sh.changed();
    }

    /// The card chosen changed: it is in the slot (there is no taking it out), or (with none)
    /// the slot is empty.
    fn sdCardChanged(sh: *Shell) void {
        if (sh.board.activeSdCard() == null) {
            sh.status.sd_connected = false;
            sh.events.sd_out = true;
        } else {
            sh.status.sd_connected = true;
            sh.events.sd_chosen = true;
        }
        sh.changed();
    }

    /// Puts the card `idx` in the slot, while the board is off.
    pub fn selectSdCard(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected or idx >= sh.board.sd_cards.items.len) return;
        sh.board.selected_sd_card_idx = idx;
        sh.sdCardChanged();
    }

    /// Takes away the card `idx`: not the one in the slot while the board is on.
    pub fn deleteSdCard(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected and sh.board.selected_sd_card_idx == idx) return;
        if (sh.board.deleteSdCard(idx)) sh.sdCardChanged();
    }

    /// What the SD card's menu offers `i`: the cards, then (after a divider) Manage Cards.
    pub fn pickCardOption(sh: *Shell, i: usize) void {
        if (i < sh.board.sd_cards.items.len) return sh.selectSdCard(i);
        if (i == sh.board.sd_cards.items.len + 1) sh.openSdManager();
    }

    /// Opens the Manage SD Cards dialog: making a card, if there are none.
    pub fn openSdManager(sh: *Shell) void {
        const b = sh.board;
        b.sd_manage_open = true;
        b.sd_create_open = b.sd_cards.items.len == 0;
        if (b.new_card_name_len == 0) b.resetDefaultNewCardName();
    }

    pub fn closeSdManager(sh: *Shell) void {
        const b = sh.board;
        if (b.isCreatingSdCard()) return;
        if (b.commitRenamingSdCard()) sh.changed();
        b.sd_manage_open = false;
        b.sd_create_open = false;
    }

    /// The dialog's form for making a card, instead of the list of them.
    pub fn showCreateCard(sh: *Shell) void {
        const b = sh.board;
        if (b.commitRenamingSdCard()) sh.changed();
        b.sd_create_open = true;
        b.sd_error_len = 0;
        b.resetDefaultNewCardName();
    }

    /// Back to the list of cards, or (with none) closes the dialog.
    pub fn cancelCreateCard(sh: *Shell) void {
        const b = sh.board;
        if (b.isCreatingSdCard()) return;
        if (b.sd_cards.items.len == 0) return sh.closeSdManager();
        b.sd_create_open = false;
        b.sd_error_len = 0;
    }

    pub fn canCreateCard(sh: *const Shell) bool {
        const b = sh.board;
        return !b.isCreatingSdCard() and b.pending_sd_image_path_len > 0 and !b.hasImageTooLargeError();
    }

    /// Makes a card from the chosen image (in the background, for a file:
    /// `BoardState.pollAsyncSdCreation` finishes it).
    pub fn createCard(sh: *Shell) void {
        const b = sh.board;
        if (b.addPendingSdCard()) {
            b.sd_create_open = false;
            b.sd_manage_open = false;
            sh.sdCardChanged();
        }
    }

    pub fn chooseImage(sh: *Shell) void {
        sh.events.pick_image = true;
    }

    pub fn chooseFirmware(sh: *Shell) void {
        sh.events.pick_firmware = true;
    }

    /// The devices as they would be with what the attach dialog has; `devices` holds them.
    fn proposed(sh: *Shell, devices: *[board_state.max_pin_devices]PinDevice) []PinDevice {
        var n: usize = 0;
        for (sh.attached().slice()) |d| {
            devices[n] = d;
            n += 1;
        }
        const f = sh.attach_form orelse return devices[0..n];
        const kind = f.kind orelse return devices[0..n];
        var d: PinDevice = .init(kind, f.bus, .{ .addr = f.addr, .cs = f.cs });
        d.lines = f.lines;
        if (f.editing) |i| {
            if (devices[i].kind() == kind) d.model = devices[i].model;
            d.powerOn();
            devices[i] = d;
        } else if (n < devices.len) {
            devices[n] = d;
            n += 1;
        }
        return devices[0..n];
    }

    /// Why what the attach dialog has can't be attached, if it can't.
    pub fn attachClash(sh: *Shell, buf: []u8) ?[]const u8 {
        if (sh.attach_form == null) return null;
        var devices: [board_state.max_pin_devices]PinDevice = undefined;
        return pin_devices.clash(sh.chip(), sh.proposed(&devices), buf);
    }

    /// The buses a device of kind `k` can be on.
    pub fn busesFor(sh: *const Shell, k: pin_devices.Kind, buf: *[BusId.all.len]BusId) []BusId {
        if (k.btBus()) |id| {
            buf[0] = id;
            return buf[0..1];
        }
        // (Only a Pico's pins are driven finely enough for a device on the GPIOs)
        var bus_buf: [4]pin_devices.Bus = undefined;
        const on = k.chipBuses(sh.chip(), &bus_buf);
        var n: usize = 0;
        for (BusId.all) |id| {
            if (std.mem.indexOfScalar(pin_devices.Bus, on, id.bus()) == null) continue;
            buf[n] = id;
            n += 1;
        }
        return buf[0..n];
    }

    /// The chip selects an SPI device can have: the bus's own (a Pi's CE0), then the GPIOs on
    /// the header (but CE0, on a Pi).
    pub fn csChoices(sh: *const Shell, bus: BusId, buf: *[49]?u6) []?u6 {
        buf[0] = null;
        var n: usize = 1;
        var m: u64 = switch (sh.chip()) {
            .rp2 => rp2.Board.header_pins,
            .bcm283x => Gpio.HEADER_PIN_MASK,
        };
        if (sh.chip().defaultCs(bus)) |ce0| m &= ~(@as(u64, 1) << ce0);
        while (m != 0) : (m &= m - 1) {
            buf[n] = @intCast(@ctz(m));
            n += 1;
        }
        return buf[0..n];
    }

    /// Puts the dialog's device on the first bus where it doesn't clash, or else its first: on
    /// I2C, at the first address free; on SPI, on the bus's chip select, or else (another
    /// device there) the first of GP20 to GP22 free (on a Pi, its CE1), then any GPIO.
    fn placeAttach(sh: *Shell, buses: []const BusId) void {
        const f = &(sh.attach_form orelse return);
        const kind = f.kind orelse return;
        var why: [64]u8 = undefined;
        const spi_selects: []const ?u6 = switch (sh.chip()) {
            .rp2 => &.{ null, 20, 21, 22 },
            .bcm283x => if (f.bus == .spi0) &.{ null, 7 } else &.{ null, 17, 16 },
        };
        for (buses) |b| {
            f.bus = b;
            f.addr = kind.usualAddress();
            f.cs = null;
            switch (b.bus()) {
                // Nothing to place: a device in range of the radio has no wiring at all, and
                // one on the GPIOs is on the pins it is on.
                .gpio, .bluetooth => if (sh.attachClash(&why) == null) return,
                .i2c => for (kind.i2cAddresses()) |a| {
                    f.addr = a;
                    if (sh.attachClash(&why) == null) return;
                },
                .spi => {
                    var cs_buf: [49]?u6 = undefined;
                    for (spi_selects) |cs| {
                        f.cs = cs;
                        if (sh.attachClash(&why) == null) return;
                    }
                    for (sh.csChoices(b, &cs_buf)) |cs| {
                        f.cs = cs;
                        if (sh.attachClash(&why) == null) return;
                    }
                },
                .uart => if (sh.attachClash(&why) == null) return,
            }
        }
        f.bus = buses[0];
        f.addr = kind.usualAddress();
        f.cs = null;
    }

    /// Opens the dialog to attach a device (while the board is off, if there is room for one).
    pub fn openAttach(sh: *Shell) void {
        if (!sh.canAttach()) return;
        // Nothing picked: what it is comes first, and how it is wired follows from that
        sh.attach_form = .{ .bus = .i2c0, .addr = 0 };
    }

    /// Opens the dialog to change (or detach) the `i`th device; while the board is on, to show
    /// how it is attached.
    pub fn editDevice(sh: *Shell, i: usize) void {
        const devices = sh.attached().slice();
        if (i >= devices.len) return;
        const d = &devices[i];
        sh.attach_form = .{ .editing = i, .kind = d.kind(), .bus = d.bus, .addr = d.addr, .cs = d.cs, .lines = d.lines };
    }

    pub fn cancelAttach(sh: *Shell) void {
        sh.attach_form = null;
    }

    /// The devices this board can have: a wireless one only where it has a radio to find it
    /// on (and the Picos' has no Bluetooth), and one on the GPIOs alone only where the chip can
    /// measure a voltage or drive a pin finely enough for it.
    pub fn attachableKinds(sh: *const Shell, buf: *[kind_count]pin_devices.Kind) []pin_devices.Kind {
        const bluetooth = !sh.status.board_model.isMicrocontroller() and sh.status.board_model.hasWireless();
        var n: usize = 0;
        for (comptime std.enums.values(pin_devices.Kind)) |k| {
            if (k.wireless() and !bluetooth) continue;
            if (!k.onChip(sh.chip())) continue;
            buf[n] = k;
            n += 1;
        }
        return buf[0..n];
    }

    pub const kind_count = std.enums.values(pin_devices.Kind).len;

    pub fn setAttachKind(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected) return;
        const f = &(sh.attach_form orelse return);
        var row_buf: [max_rows]Row = undefined;
        const rows = sh.attachableRows(&row_buf);
        if (idx >= rows.len) return;
        const kind = switch (rows[idx]) {
            .device => |k| k,
            // A group's name is no device: it is there to read, not to pick
            .group => return,
        };
        if (kind == f.kind) return;
        f.kind = kind;
        f.lines = @splat(null);
        var buf: [BusId.all.len]BusId = undefined;
        sh.placeAttach(sh.busesFor(kind, &buf));
    }

    /// A row of the list of devices to attach: a group's name, or one of the devices in it.
    pub const Row = union(enum) {
        group: []const u8,
        device: pin_devices.Kind,
    };

    /// The most rows that list has: every device, and each group's name.
    pub const max_rows = kind_count + pin_devices.Group.all.len;

    /// The devices there are to attach, each under the name of the group it is in: easier to
    /// find one in than the whole lot in a row.
    pub fn attachableRows(sh: *const Shell, buf: *[max_rows]Row) []Row {
        var kind_buf: [kind_count]pin_devices.Kind = undefined;
        const kinds = sh.attachableKinds(&kind_buf);
        var n: usize = 0;
        for (pin_devices.Group.all) |g| {
            var any = false;
            for (kinds) |k| {
                if (k.group() != g) continue;
                if (!any) {
                    any = true;
                    buf[n] = .{ .group = g.label() };
                    n += 1;
                }
                buf[n] = .{ .device = k };
                n += 1;
            }
        }
        return buf[0..n];
    }

    pub fn setAttachBus(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected) return;
        const f = &(sh.attach_form orelse return);
        var buf: [BusId.all.len]BusId = undefined;
        const buses = sh.busesFor(f.kind orelse return, &buf);
        if (idx >= buses.len or buses[idx] == f.bus) return;
        sh.placeAttach(buses[idx .. idx + 1]);
    }

    pub fn setAttachAddr(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected) return;
        const f = &(sh.attach_form orelse return);
        const addrs = (f.kind orelse return).i2cAddresses();
        if (idx < addrs.len) f.addr = addrs[idx];
    }

    pub fn setAttachCs(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected) return;
        const f = &(sh.attach_form orelse return);
        var buf: [49]?u6 = undefined;
        const choices = sh.csChoices(f.bus, &buf);
        if (idx < choices.len) f.cs = choices[idx];
    }

    /// The GPIOs a device's `line` can be wired to: first (null) the chip's usual one, then the
    /// rest of its header's.
    /// The pins a device's line can be on: the one it is on unless it is told otherwise (which
    /// is the device's own, not the chip's), and then every other pin of the header.
    pub fn lineChoices(sh: *const Shell, kind: pin_devices.Kind, line: pin_devices.Line, buf: *[49]?u6) []?u6 {
        buf[0] = null;
        var n: usize = 1;
        var m: u64 = switch (sh.chip()) {
            .rp2 => rp2.Board.header_pins,
            .bcm283x => Gpio.HEADER_PIN_MASK,
        };
        m &= ~(@as(u64, 1) << kind.defaultLine(sh.chip(), line));
        while (m != 0) : (m &= m - 1) {
            buf[n] = @intCast(@ctz(m));
            n += 1;
        }
        return buf[0..n];
    }

    fn setAttachLine(sh: *Shell, line: pin_devices.Line, idx: usize) void {
        if (sh.status.power_connected) return;
        const f = &(sh.attach_form orelse return);
        var buf: [49]?u6 = undefined;
        const choices = sh.lineChoices(f.kind orelse return, line, &buf);
        if (idx < choices.len) f.lines[@backingInt(line)] = choices[idx];
    }

    fn lineSetter(comptime line: pin_devices.Line) fn (*Shell, usize) void {
        return struct {
            fn f(sh: *Shell, idx: usize) void {
                sh.setAttachLine(line, idx);
            }
        }.f;
    }

    /// Attaches the dialog's device (or changes the one it is of, keeping what was set on it).
    pub fn confirmAttach(sh: *Shell) void {
        var why: [64]u8 = undefined;
        if (sh.status.power_connected or sh.attach_form == null or sh.attachClash(&why) != null) return;
        // (Nothing is being added until there is a device to add)
        if (sh.attach_form.?.kind == null) return;
        var devices: [board_state.max_pin_devices]PinDevice = undefined;
        const ds = sh.proposed(&devices);
        sh.attached().set(ds);
        sh.attach_form = null;
        sh.changed();
    }

    /// Detaches the device the dialog is of.
    pub fn removeAttached(sh: *Shell) void {
        const f = sh.attach_form orelse return;
        const i = f.editing orelse return;
        if (sh.status.power_connected) return;
        sh.attached().remove(i);
        sh.device_tab = null;
        sh.attach_form = null;
        sh.changed();
    }

    /// Whether a device can be attached now: while the board is off, with room for one.
    pub fn canAttach(sh: *const Shell) bool {
        return !sh.status.power_connected and sh.attached().len < board_state.max_pin_devices;
    }

    /// The `i`th device's box was pressed on the sheet: to change it (or, while the board is
    /// on, see how it is attached); or the box to add one.
    pub fn pressDevice(sh: *Shell, i: usize) void {
        if (i == device_drawing.add_index) sh.openAttach() else sh.editDevice(i);
    }

    /// Why the `i`th device is warned of, if it is (written in `buf`): the firmware (running)
    /// hasn't set its bus up, or doesn't drive the GPIO that selects it.
    pub fn deviceWarning(sh: *const Shell, i: usize, buf: []u8) ?[]const u8 {
        if (!sh.status.power_connected or i >= sh.attached().len) return null;
        const d = &sh.attached().items[i];
        // A device in range is nothing to the board until the software turns the radio on.
        if (!d.bus.bus().onPins()) {
            if (!sh.bluetooth_up) return std.fmt.bufPrint(buf, "The software hasn't turned Bluetooth on", .{}) catch "";
            return null;
        }
        if (sh.bus_pins_used[@backingInt(d.bus)] == 0) return std.fmt.bufPrint(buf, "The {s} hasn't set up {s}", .{ if (sh.chip() == .rp2) "firmware" else "software", d.bus.label() }) catch "";
        if (d.cs orelse sh.chip().defaultCs(d.bus)) |cs| if (sh.pins_driven & (@as(u64, 1) << cs) == 0) {
            var name_buf: [8]u8 = undefined;
            return std.fmt.bufPrint(buf, "The {s} doesn't drive {s}", .{ if (sh.chip() == .rp2) "firmware" else "software", sh.chip().pinName(cs, &name_buf) }) catch "";
        };
        return null;
    }

    pub fn deviceWarned(sh: *const Shell, i: usize) bool {
        var buf: [64]u8 = undefined;
        return sh.deviceWarning(i, &buf) != null;
    }

    /// The chip whose buses devices are attached to (a Pico's, or a Raspberry Pi's).
    pub fn chip(sh: *const Shell) pin_devices.Chip {
        return sh.status.board_model.chip();
    }

    /// The devices on its buses.
    pub fn attached(sh: *const Shell) *board_state.DeviceList {
        return sh.board.devices(sh.chip());
    }

    /// The Pico shown, if it is one.
    fn pico(sh: *const Shell) ?rp2.Board {
        return board_state.picoBoard(sh.status.board_model);
    }

    /// Gives the Pico the firmware `idx` (of `BoardState.firmwares`), while it is off.
    pub fn selectFirmware(sh: *Shell, idx: usize) void {
        const b = sh.pico() orelse return;
        if (sh.status.power_connected or idx >= sh.board.firmwares.items.len) return;
        sh.board.setFirmwareName(b, sh.board.firmwares.items[idx].name());
        sh.changed();
    }

    /// Takes away the firmware `idx` (and what it kept in its flash), while the Pico is off.
    pub fn deleteFirmware(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected) return;
        sh.renaming_firmware = null;
        sh.board.deleteFirmware(idx);
        sh.changed();
    }

    /// What the firmware's menu offers `i`: the firmware for the Pico's chip (by name), then (after
    /// a divider) Manage Firmware.
    pub fn pickFirmwareOption(sh: *Shell, i: usize) void {
        const b = sh.pico() orelse return;
        var idx_buf: [max_cards]usize = undefined;
        const shown = sh.board.firmwaresFor(b.model(), &idx_buf);
        if (i < shown.len) return sh.selectFirmware(shown[i]);
        if (i == shown.len + 1) sh.openFirmwareManager();
    }

    pub fn openFirmwareManager(sh: *Shell) void {
        sh.firmware_manage_open = true;
    }

    pub fn closeFirmwareManager(sh: *Shell) void {
        sh.commitFirmwareRename();
        sh.firmware_manage_open = false;
    }

    /// Starts renaming the firmware `idx` (or, if it is being renamed, renames it).
    pub fn renameFirmware(sh: *Shell, idx: usize) void {
        if (sh.renaming_firmware == idx) return sh.commitFirmwareRename();
        sh.commitFirmwareRename();
        if (sh.status.power_connected or idx >= sh.board.firmwares.items.len) return;
        const name = sh.board.firmwares.items[idx].name();
        @memcpy(sh.firmware_rename_buf[0..name.len], name);
        sh.firmware_rename_len = name.len;
        sh.renaming_firmware = idx;
    }

    pub fn setFirmwareRenameName(sh: *Shell, text: []const u8) void {
        const n = @min(text.len, sh.firmware_rename_buf.len);
        @memcpy(sh.firmware_rename_buf[0..n], text[0..n]);
        sh.firmware_rename_len = n;
    }

    pub fn commitFirmwareRename(sh: *Shell) void {
        const idx = sh.renaming_firmware orelse return;
        sh.renaming_firmware = null;
        if (sh.board.renameFirmware(idx, sh.firmware_rename_buf[0..sh.firmware_rename_len])) sh.changed();
    }

    pub fn setNewCardName(sh: *Shell, text: []const u8) void {
        sh.board.setNewCardName(text);
    }

    pub fn setNewCardSize(sh: *Shell, idx: usize) void {
        if (idx >= SdCardSize.all.len) return;
        sh.board.pickNewCardSize(SdCardSize.all[idx]);
    }

    pub fn setRenameName(sh: *Shell, text: []const u8) void {
        sh.board.setRenameCardName(text);
    }

    pub fn commitRename(sh: *Shell) void {
        if (sh.board.commitRenamingSdCard()) sh.changed();
    }

    /// Picks the board `BoardModel.all[idx]`: with a new identity, as
    /// another board has.
    pub fn selectBoard(sh: *Shell, idx: usize) void {
        if (idx >= BoardModel.all.len) return;
        const bm = BoardModel.all[idx];
        if (bm == sh.status.board_model) return;
        sh.board.randomizeIdentity();
        sh.setBoardModel(bm);
    }

    /// Makes the board a `bm`, keeping its identity.
    pub fn setBoardModel(sh: *Shell, bm: BoardModel) void {
        const st = sh.status;
        st.board_model = bm;
        sh.identityChanged();
        if (!bm.usesExternalUsbHub()) st.usb_hub_connected = true;
        if (sh.hid) |h| {
            h.setHubKind(bm.hubKind());
            h.hub_connected = st.usb_hub_connected;
        }
        sh.events.board_changed = true;
        sh.changed();
    }

    fn identityChanged(sh: *Shell) void {
        sh.status.serial_u64 = sh.board.parsedSerial();
        sh.status.mac_address = sh.board.parsedMac();
        sh.status.wifi_mac_address = sh.board.parsedWifiMac();
    }

    pub fn setSerial(sh: *Shell, text: []const u8) void {
        sh.board.setSerial(text);
        sh.identityChanged();
        sh.changed();
    }

    pub fn setMac(sh: *Shell, text: []const u8) void {
        sh.board.setMac(text);
        sh.identityChanged();
        sh.changed();
    }

    pub fn setWifiMac(sh: *Shell, text: []const u8) void {
        sh.board.setWifiMac(text);
        sh.identityChanged();
        sh.changed();
    }

    pub fn setWifiSecurity(sh: *Shell, idx: usize) void {
        if (idx >= WifiSecurity.all.len) return;
        sh.board.wifi_security = WifiSecurity.all[idx];
        sh.changed();
    }

    pub fn setWifiPassword(sh: *Shell, text: []const u8) void {
        sh.board.setWifiPassword(text);
        sh.changed();
    }

    pub fn setDhcp(sh: *Shell, on: bool) void {
        sh.status.dhcp_enabled = on;
        if (sh.hid) |h| h.net.dhcp_enabled = on;
        sh.changed();
    }

    /// Sets the HDMI monitor's resolution (the `idx`th of them), while the board is off.
    pub fn setHdmiResolution(sh: *Shell, idx: usize) void {
        if (sh.status.power_connected or idx >= board_state.hdmi_resolutions.len) return;
        const r = board_state.hdmi_resolutions[idx];
        sh.board.hdmi_size = r;
        sh.status.hdmi_width = r[0];
        sh.status.hdmi_height = r[1];
        sh.events.hdmi_resized = true;
        sh.changed();
    }

    pub fn setCpuTemperature(sh: *Shell, value: f32) void {
        sh.board.setCpuTemperature(@intFromFloat(std.math.clamp(@round(value), 0, 100)));
        sh.status.cpu_temperature_c = sh.board.cpu_temperature_c;
        sh.changed();
    }

    /// Shows `output` (when both displays are connected).
    pub fn showDisplay(sh: *Shell, output: board_state.DisplayOutput) void {
        if (sh.status.shown_display == output) return;
        sh.status.shown_display = output;
        sh.status.display_active = false;
        // The touch screen no longer under the pointer
        if (sh.touch) |t| t.setTouch(false, 0, 0);
        sh.changed();
    }

    /// The serial console it shows.
    pub fn serial(sh: *Shell) *SerialConsole {
        return &sh.serials[@backingInt(sh.serial_port)];
    }

    /// Adds what was printed on `port`; showing it, if it is the first to print (and none was
    /// chosen).
    pub fn serialPrinted(sh: *Shell, port: SerialPort, bytes: []const u8) void {
        if (bytes.len == 0) return;
        const i = @backingInt(port);
        if (!sh.serial_chosen and sh.device_tab == null and sh.serial().len == 0 and sh.portShown(port)) sh.serial_port = port;
        sh.serials[i].append(bytes);
    }

    /// Notes which ports there are to use (USB's, once opened). If the tab shown is not there,
    /// it shows another that is (one that printed, if any did).
    pub fn setSerialAvailable(sh: *Shell, available: [num_ports]bool) void {
        sh.serial_available = available;
        sh.pickTab();
    }

    /// Whether `port` has a tab: once the firmware has set it up (USB's, once opened).
    pub fn portShown(sh: *const Shell, port: SerialPort) bool {
        return sh.serial_available[@backingInt(port)];
    }

    /// Shows a tab that is there, if the one shown isn't (on a Raspberry Pi, its display).
    fn pickTab(sh: *Shell) void {
        if (!sh.status.board_model.isMicrocontroller()) {
            // A display's tab goes when its cable does, so with nothing plugged in there is no
            // display tab to be on: its pins' is what the board shows instead.
            if (sh.pi_view == .display and !sh.status.anyDisplayPluggedIn()) sh.pi_view = .pins;
            if (sh.shownTab() != null) return;
            sh.cpu_tab = false;
            sh.device_tab = null;
            sh.pi_view = .display;
            return;
        }
        if (sh.cpu_tab) {
            if (sh.cpu_available) return;
            sh.cpu_tab = false;
        }
        if (sh.device_tab) |d| {
            if (d < sh.attached().len) return;
            sh.device_tab = null;
        }
        if (sh.portShown(sh.serial_port)) return;
        var pick: ?usize = null;
        for (sh.serials, 0..) |c, i| {
            if (!sh.portShown(@fromBackingInt(@intCast(i)))) continue;
            if (pick == null or (c.len != 0 and sh.serials[pick.?].len == 0)) pick = i;
        }
        if (pick) |i| sh.serial_port = @fromBackingInt(@intCast(i)) else if (sh.cpu_available) {
            sh.cpu_tab = true;
        } else if (sh.attached().len > 0) sh.device_tab = 0;
    }

    /// The tabs of the ports there are, of one kind or of every kind, in the ports' own order.
    fn portTabs(sh: *const Shell, out: []Tab, want: enum { console, bus, all }) usize {
        var n: usize = 0;
        for (std.enums.values(SerialPort)) |port| {
            if (!sh.portShown(port)) continue;
            if (want != .all and port.isConsole() != (want == .console)) continue;
            out[n] = .{ .port = port };
            n += 1;
        }
        return n;
    }

    /// The tabs, in the order someone watching a board is likely to want them: on a Raspberry Pi
    /// what it shows, then what it says, then its pins and the buses they are wired to; and on a
    /// microcontroller, which has no pins of its own to show, each port's in the ports' order.
    /// Then the CPU's, and each device's.
    pub fn tabs(sh: *const Shell, buf: *[max_tabs]Tab) []Tab {
        var n: usize = 0;
        const pi = !sh.status.board_model.isMicrocontroller();
        if (pi) {
            // Each display's, while its own cable is in (with nothing behind it, its "no
            // signal")
            if (sh.status.hdmi_connected) {
                buf[n] = .{ .display = .hdmi };
                n += 1;
            }
            if (sh.status.hdmi1PluggedIn()) {
                buf[n] = .{ .display = .hdmi1 };
                n += 1;
            }
            if (sh.status.dsiPluggedIn()) {
                buf[n] = .{ .display = .dsi };
                n += 1;
            }
            // Then what it is saying, which on a board being watched boot is the boot log, and
            // only then its pins and the buses a device on them is talked to over.
            n += sh.portTabs(buf[n..], .console);
            buf[n] = .pins;
            n += 1;
        }
        n += sh.portTabs(buf[n..], if (pi) .bus else .all);
        if (sh.cpu_available) {
            buf[n] = .cpu;
            n += 1;
        }
        for (0..sh.attached().len) |i| {
            buf[n] = .{ .device = i };
            n += 1;
        }
        return buf[0..n];
    }

    /// The tab shown, if it is there.
    pub fn shownTab(sh: *const Shell) ?Tab {
        if (!sh.status.board_model.isMicrocontroller()) if (sh.pi_view) |v| return switch (v) {
            .display => .{ .display = sh.status.shownDisplay() },
            .pins => .pins,
        };
        if (sh.cpu_tab) return if (sh.cpu_available) .cpu else null;
        if (sh.device_tab) |d| return if (d < sh.attached().len) .{ .device = d } else null;
        return if (sh.portShown(sh.serial_port)) .{ .port = sh.serial_port } else null;
    }

    /// Changes when what it shows of the serial consoles (and devices) does.
    pub fn serialGen(sh: *const Shell) u32 {
        var g: u32 = @backingInt(sh.serial_port);
        for (sh.bus_pins_used) |m| g +%= @truncate(m *% 0x9e3779b97f4a7c15);
        g +%= @truncate(sh.pins_driven *% 0xc2b2ae3d27d4eb4f);
        // (And what the devices show)
        for (sh.attached().slice()) |*d| g +%= d.shownGen();
        for (sh.serials) |c| g +%= c.gen;
        for (sh.serial_available, 0..) |a, i| {
            if (a) g +%= @as(u32, 1) << @intCast(24 + i);
        }
        if (sh.cpu_available) g +%= 1 << 31;
        return g;
    }

    fn chooseSerial(sh: *Shell, port: SerialPort) void {
        sh.serial_port = port;
        sh.serial_chosen = true;
        sh.device_tab = null;
        sh.cpu_tab = false;
        sh.pi_view = null;
    }

    /// Shows the `k`th of the tabs.
    fn showAvailable(sh: *Shell, k: usize) void {
        var buf: [max_tabs]Tab = undefined;
        const ts = sh.tabs(&buf);
        if (k >= ts.len) return;
        switch (ts[k]) {
            .display => |o| {
                sh.pi_view = .display;
                sh.showDisplay(o);
            },
            .pins => sh.pi_view = .pins,
            .port => |p| sh.chooseSerial(p),
            .cpu => {
                sh.cpu_tab = true;
                sh.device_tab = null;
                sh.pi_view = null;
            },
            .device => |d| {
                sh.device_tab = d;
                sh.cpu_tab = false;
                sh.pi_view = null;
            },
        }
        // (The keyboard goes to what it shows: its guest's, or a port's)
        if (sh.hid) |h| h.releaseAllKeys();
    }

    /// Whether what is typed goes to the port shown (not an SPI's or I2C's, which only shows
    /// what it sent and got back).
    fn serialTypable(sh: *const Shell) bool {
        return switch (sh.serial_port) {
            .uart0, .uart1, .usb => true,
            .spi0, .spi1, .i2c0, .i2c1 => false,
        };
    }

    pub fn toggleSheet(sh: *Shell) void {
        sh.sheet_open = !sh.sheet_open;
        // Over the display, it takes the keyboard from the guest.
        if (sh.sheetCovers()) {
            if (sh.hid) |h| h.releaseAllKeys();
        }
    }

    pub fn toggleSettings(sh: *Shell) void {
        sh.settings_open = !sh.settings_open;
    }

    pub fn dismissSnackbar(sh: *Shell) void {
        sh.board.dismissSnackbar();
    }

    pub fn dismissFileError(sh: *Shell) void {
        sh.board.dismissFileError();
    }
};

/// What a card's buttons act on: the card `idx`.
const CardAction = struct {
    shell: *Shell,
    idx: usize,

    fn select(a: *CardAction) void {
        a.shell.selectSdCard(a.idx);
    }

    fn rename(a: *CardAction) void {
        const b = a.shell.board;
        if (b.renaming_sd_card_idx == a.idx) return a.shell.commitRename();
        _ = b.startRenamingSdCard(a.idx);
    }

    fn delete(a: *CardAction) void {
        a.shell.deleteSdCard(a.idx);
    }
};

/// What a firmware's buttons act on: the firmware `idx`.
const FirmwareAction = struct {
    shell: *Shell,
    idx: usize,

    fn select(a: *FirmwareAction) void {
        a.shell.selectFirmware(a.idx);
    }

    fn delete(a: *FirmwareAction) void {
        a.shell.deleteFirmware(a.idx);
    }

    fn rename(a: *FirmwareAction) void {
        a.shell.renameFirmware(a.idx);
    }
};

/// The window: what `App.openWindow` is given as its root.
pub const Root = struct {
    shell: *Shell,

    pub fn build(self: *const Root, cx: *BuildContext) Widget {
        const sh = self.shell;
        var rows: [3]Widget = undefined;
        var n: usize = 0;
        rows[n] = cx.make(TitleBar{ .shell = sh });
        n += 1;
        rows[n] = cx.make(kete.Expanded{ .child = cx.make(Body{ .shell = sh, .children = bodyChildren(cx, sh) }) });
        n += 1;
        var content = cx.make(kete.Column{ .cross_axis_alignment = .stretch, .children = rows[0..n] });
        if (sh.board.hasSnackbar()) {
            content = cx.make(kete.Snackbar{
                .message = sh.board.snackbarMessage(),
                .on_dismiss = .of(sh, Shell.dismissSnackbar),
                .child = content,
            });
        }
        if (sh.board.sd_manage_open) content = sdDialog(cx, sh, content);
        if (sh.firmware_manage_open) content = firmwareDialog(cx, sh, content);
        if (sh.attach_form != null) content = attachDialog(cx, sh, content);
        if (sh.board.file_error) |*e| content = fileErrorDialog(cx, sh, e, content);
        return cx.make(Keyboard{ .shell = sh, .child = content });
    }
};

/// The window's contents, which has the keyboard when nothing in it does:
/// the keys go to the guest (Tab too), unless the sheet covers the display,
/// when Escape closes it.
const Keyboard = struct {
    shell: *Shell,
    child: Widget,

    pub const takes_tab = true;

    pub fn layout(self: *const Keyboard, n: *WidgetNode, c: Constraints) Size {
        // Nothing else has the keyboard: the guest has it.
        if (n.ui.focused == null) n.ui.focus(n);
        const size = n.child(0).layout(c);
        n.child(0).place(0, 0);
        self.shell.width = @intFromFloat(@max(size.w, 1));
        self.shell.height = @intFromFloat(@max(size.h, 1));
        return size;
    }

    /// As small as what is in it can be (measured without the layout's
    /// effects: the focus, and the window's size).
    pub fn minSize(_: *const Keyboard, n: *WidgetNode, c: Constraints) Size {
        return n.child(0).minSize(c);
    }

    pub fn focusable(_: *const Keyboard, _: *WidgetNode) bool {
        return true;
    }

    pub fn event(self: *const Keyboard, n: *WidgetNode, e: kete.Event) bool {
        const sh = self.shell;
        switch (e) {
            .key => |k| {
                // A key a field didn't take is not the guest's.
                if (n.ui.focused != n) return false;
                if (sh.sheetCovers()) {
                    if (k.pressed and k.key == .escape) {
                        sh.sheet_open = false;
                        n.ui.needs_frame = true;
                    }
                    return true;
                }
                // (A Raspberry Pi's keyboard is its display's; or a UART's console's, shown)
                const shown = sh.shownTab();
                const to_guest = shown != null and shown.? == .display;
                // Copying out of the console, and picking all of it to copy. Ctrl+C is the
                // guest's, as it is in a terminal, so these take Shift as a terminal's do.
                if (k.pressed and k.ctrl and k.shift and !to_guest) {
                    switch (k.key) {
                        .c => {
                            n.ui.copyText(sh.serial().selectedText());
                            return true;
                        },
                        .a => {
                            sh.serial().selectAll();
                            n.ui.needs_frame = true;
                            return true;
                        },
                        else => {},
                    }
                }
                if (!to_guest and (sh.status.board_model.isMicrocontroller() or (shown != null and shown.? == .port))) {
                    // To its serial console, as a terminal sends keys
                    if (!k.pressed or k.isModifier() or !sh.serialTypable()) return true;
                    var buf: [4]u8 = undefined;
                    const ctrl_letter: ?u8 = if (k.ctrl) letterOf(k.key) else null;
                    sh.serial().send(SerialConsole.keyBytes(&buf, k.char, ctrl_letter, switch (k.key) {
                        .enter, .keypad_enter => .enter,
                        .backspace => .backspace,
                        .tab => .tab,
                        .escape => .escape,
                        else => .none,
                    }));
                    sh.serial().scroll = 0;
                    return true;
                }
                if (!to_guest) return true;
                const code = kete.window.evdev.codeOf(k.key) orelse return false;
                if (sh.hid) |h| h.handleEvdevKey(code, k.pressed);
                return true;
            },
            .blur => if (sh.hid) |h| h.releaseAllKeys(),
            else => {},
        }
        return false;
    }
};

/// The letter a key is (for Control with it), if it is one.
fn letterOf(key: kete.window.KeyboardKey) ?u8 {
    const name = @tagName(key);
    return if (name.len == 1 and name[0] >= 'a' and name[0] <= 'z') name[0] else null;
}

/// The bar across the top: the board's name, and the button that shows the sheet.
/// Dragging it moves the window; kete's window buttons are over its right end.
const TitleBar = struct {
    shell: *Shell,

    pub fn build(self: *const TitleBar, cx: *BuildContext) Widget {
        const sh = self.shell;
        const t = cx.theme();
        var items: [2]Widget = undefined;
        var n: usize = 0;
        items[n] = cx.make(kete.Text{
            .text = sh.status.board_model.windowTitle(),
            .style = .{ .size = t.body_size, .color = t.on_surface },
            .wrap = false,
            .ellipsis = true,
        });
        n += 1;
        // The board, and which way the sheet goes: tinted while it is open.
        items[n] = if (sh.sheet_open) cx.make(kete.TonalButton{
            .icon = .developer_board,
            .trailing_icon = .expand_less,
            .on_press = .of(sh, Shell.toggleSheet),
        }) else cx.make(kete.TextButton{
            .icon = .developer_board,
            .trailing_icon = .expand_more,
            .on_press = .of(sh, Shell.toggleSheet),
        });
        n += 1;
        return cx.make(kete.SizedBox{
            .height = title_bar_height,
            .child = cx.make(kete.RoundedBox{
                .color = t.surface_container,
                .child = cx.make(kete.WindowDragArea{
                    .child = cx.make(kete.Align.center(cx.make(kete.Row{ .fill = false, .spacing = 8, .children = items[0..n] }))),
                }),
            }),
        });
    }
};

/// The board's area (a Raspberry Pi's display and its other tabs, or a Pico's pins and its
/// tabs), and the sheet over it when it is open (dimming what it covers).
fn bodyChildren(cx: *BuildContext, sh: *Shell) []const Widget {
    var out: [3]Widget = undefined;
    var n: usize = 0;
    out[n] = if (sh.status.board_model.isMicrocontroller()) cx.make(PicoArea{ .shell = sh }) else cx.make(PiArea{ .shell = sh });
    n += 1;
    if (sh.sheet_open) {
        out[n] = cx.make(Scrim{ .shell = sh });
        n += 1;
        out[n] = cx.make(Sheet{ .shell = sh });
        n += 1;
    }
    return cx.arena.dupe(Widget, out[0..n]) catch &.{};
}

/// Under the title bar: the board's area, with the sheet over it (scrolling, if it is taller
/// than the window).
const Body = struct {
    shell: *Shell,
    children: []const Widget,

    pub fn layout(_: *const Body, n: *WidgetNode, c: Constraints) Size {
        const size = c.biggest();
        const sheet_w = @min(@min(@max(size.w - 32, 360), 740), size.w);
        for (n.children.items) |ch| {
            if (ch.widget.is(Sheet)) {
                const sheet_h = @min(Sheet.contentHeight(ch, sheet_w), size.h);
                _ = ch.layout(.tight(.{ .w = sheet_w, .h = sheet_h }));
                ch.place(@round((size.w - sheet_w) / 2), 0);
            } else {
                _ = ch.layout(.tight(size));
                ch.place(0, 0);
            }
        }
        return size;
    }

    /// The area and the sheet shrink (and scroll) to fit: the window's least size is its own.
    pub fn minSize(_: *const Body, _: *WidgetNode, c: Constraints) Size {
        return c.smallest();
    }
};

/// The guest's HDMI output, at its size (or smaller, if the window is), in
/// the middle of its area with a border; or the monitor's "no signal". The
/// pointer over it is the guest's mouse.
const DisplayArea = struct {
    shell: *Shell,

    pub fn layout(self: *const DisplayArea, _: *WidgetNode, c: Constraints) Size {
        const sh = self.shell;
        const size = c.biggest();
        const w = @min(size.w, @as(f32, @floatFromInt(sh.screen().width)));
        const h = @min(size.h, @as(f32, @floatFromInt(sh.screen().height)));
        sh.display_area = size;
        sh.display_rect = .{ .x = @floor((size.w - w) / 2), .y = @floor((size.h - h) / 2), .w = w, .h = h };
        return size;
    }

    pub fn minSize(_: *const DisplayArea, _: *WidgetNode, c: Constraints) Size {
        return c.smallest();
    }

    pub fn paint(self: *const DisplayArea, n: *WidgetNode, p: *kete.Painter) void {
        const sh = self.shell;
        const st = sh.status;
        const theme = Theme.fromKete(n.theme());
        var c: Canvas = .{ .painter = p, .font = &sh.font };
        const dr = rectOf(sh.display_rect);

        // The surround, and a line round the display, where there is room.
        if (dr.w < n.size.w or dr.h < n.size.h) {
            c.fillRect(.{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h }, theme.surface);
            c.strokeRect(dr.outset(1.0), 1.0, theme.outline_variant);
        }
        if (!st.display_active) {
            // A panel with no picture is dark; a monitor says why
            const out = st.shownDisplay();
            if (out == .dsi) return c.fillRect(dr, Color.rgb(0x000000));
            return paintNoSignal(&c, dr, st.pluggedIn(out), displayLabel(st.board_model, out));
        }
        const r = sh.display_rect;
        if (sh.screen().image) |*img| {
            // HDMI has no transparency: whatever alpha the pixels have, they
            // are over black.
            const kc = p.canvas();
            kc.fillRect(r, .{ .r = 0, .g = 0, .b = 0 });
            kc.drawImage(img, r, 1);
        } else {
            p.gpuWith(.{ .bounds = r, .key = sh.screen().gen, .fills = true }, sh, drawScreen);
        }
    }

    /// Scales the HDMI framebuffer into the display's rectangle in `area`
    /// (the whole widget's: the bounds only say where it draws), nearest
    /// pixel, so it stays sharp.
    fn drawScreen(sh: *const Shell, target: *kete.gfx.software.Image, area: kete.gfx.GpuArea) anyerror!void {
        const box = area.viewport;
        if (box.width == 0 or box.height == 0 or sh.display_area.w <= 0) return;
        const s = @as(f32, @floatFromInt(box.width)) / sh.display_area.w;
        const dr = sh.display_rect;
        const vp: kete.gfx.Viewport = .{
            .x = box.x + @as(i32, @intFromFloat(@round(dr.x * s))),
            .y = box.y + @as(i32, @intFromFloat(@round(dr.y * s))),
            .width = @intFromFloat(@max(@round(dr.w * s), 0)),
            .height = @intFromFloat(@max(@round(dr.h * s), 0)),
        };
        if (vp.width == 0 or vp.height == 0) return;
        const full: kete.gfx.Viewport = .{ .width = target.width, .height = target.height };
        const sc = full.intersect(if (area.scissor) |cut| vp.intersect(cut) orelse return else vp) orelse return;
        const dw: usize = sh.screen().width;
        const dh: usize = sh.screen().height;
        const stride = target.rowStride();
        for (0..sc.height) |row| {
            const y: usize = @intCast(sc.y + @as(i32, @intCast(row)));
            const local_y = y - @as(usize, @intCast(vp.y));
            const src_row = sh.screen().fb[(local_y * dh / vp.height) * dw ..][0..dw];
            const dst = target.pixels[y * stride ..];
            for (0..sc.width) |col| {
                const x: usize = @intCast(sc.x + @as(i32, @intCast(col)));
                const local_x = x - @as(usize, @intCast(vp.x));
                dst[x] = src_row[local_x * dw / vp.width] | 0xFF000000;
            }
        }
    }

    pub fn cursor(self: *const DisplayArea, _: *WidgetNode, pos: Point) ?kete.PointerCursor {
        // A cross over the display: the guest draws its own pointer.
        return if (rectOf(self.shell.display_rect).contains(pos)) .crosshair else .default;
    }

    pub fn event(self: *const DisplayArea, n: *WidgetNode, e: kete.Event) bool {
        const sh = self.shell;
        if (sh.status.shownDisplay() == .dsi) return self.touchEvent(n, e);
        const hid = sh.hid orelse return false;
        switch (e) {
            .motion => |pos| {
                const at = self.guestPoint(pos);
                hid.setMouseTarget(at[0], at[1]);
            },
            .press, .release => {
                const pos = if (e == .press) e.press.pos else e.release.pos;
                const button = if (e == .press) e.press.button else e.release.button;
                const bit: u8 = switch (button) {
                    .left => 1 << 0,
                    .right => 1 << 1,
                    .middle => 1 << 2,
                    else => return false,
                };
                if (e == .release and e.release.pos[0] < 0) {
                    // Released away from the window: where it was last.
                } else {
                    const at = self.guestPoint(pos);
                    hid.setMouseTarget(at[0], at[1]);
                }
                hid.handleMouseButton(bit, e == .press);
            },
            .scroll => |sc| {
                if (sc.dy == 0) return false;
                hid.handleMouseMotion(0, 0, if (sc.dy < 0) 1 else -1);
            },
            else => return false,
        }
        return true;
    }

    /// The pointer on the Touch Display's picture is a finger: pressing the
    /// left button touches the screen, and moving with it held drags.
    fn touchEvent(self: *const DisplayArea, _: *WidgetNode, e: kete.Event) bool {
        const touch = self.shell.touch orelse return false;
        switch (e) {
            .press => |pr| {
                if (pr.button != .left or !rectOf(self.shell.display_rect).contains(pr.pos)) return false;
                const at = self.guestPoint(pr.pos);
                touch.setTouch(true, @intCast(at[0]), @intCast(at[1]));
            },
            .motion => |pos| {
                if (!touch.touching) return false;
                const at = self.guestPoint(pos);
                touch.setTouch(true, @intCast(at[0]), @intCast(at[1]));
            },
            .release => |rl| {
                if (rl.button != .left or !touch.touching) return false;
                touch.setTouch(false, 0, 0);
            },
            else => return false,
        }
        return true;
    }

    /// Where `pos` (in the widget) is on the guest's display, in its pixels.
    fn guestPoint(self: *const DisplayArea, pos: Point) [2]i32 {
        const sh = self.shell;
        const dr = sh.display_rect;
        const fx = if (dr.w > 0) (pos[0] - dr.x) * @as(f32, @floatFromInt(sh.screen().width)) / dr.w else 0;
        const fy = if (dr.h > 0) (pos[1] - dr.y) * @as(f32, @floatFromInt(sh.screen().height)) / dr.h else 0;
        const max_x: f32 = @floatFromInt(@max(sh.screen().width, 1) - 1);
        const max_y: f32 = @floatFromInt(@max(sh.screen().height, 1) - 1);
        return .{ @intFromFloat(std.math.clamp(@floor(fx), 0, max_x)), @intFromFloat(std.math.clamp(@floor(fy), 0, max_y)) };
    }
};

/// A microcontroller's area, where a computer's display would be: its pins on a timeline (with
/// a toggle, over their names, of which it shows), and under, its serial consoles (with a tab
/// for each).
const PicoArea = struct {
    shell: *Shell,

    pub fn build(self: *const PicoArea, cx: *BuildContext) Widget {
        const sh = self.shell;
        const t = cx.theme();
        const v = &sh.timeline_view;
        const plot = if (sh.trace) |trace| cx.make(timeline.Timeline{ .trace = trace, .active = sh.trace_active, .view = v, .drive = &sh.pin_drive, .font = &sh.font, .label = picoPinLabel, .pins = shownPins(sh.status.board_model) }) else cx.make(kete.SizedBox{});
        const tabs = tabPills(cx, sh);
        const console = cx.make(kete.Expanded{ .flex = 2, .child = if (tabs.shown) |tab| tabContent(cx, sh, tab) else cx.make(ConsoleArea{ .shell = sh }) });
        const column = if (tabs.count == 0) cx.makeAll(.{ kete.Expanded{ .flex = 3, .child = plot }, console }) else cx.makeAll(.{
            kete.Expanded{ .flex = 3, .child = plot },
            tabs.row,
            console,
        });
        return cx.make(kete.RoundedBox{ .color = t.surface, .child = cx.make(kete.Column{ .cross_axis_alignment = .stretch, .children = column }) });
    }
};

/// A Raspberry Pi's area: its tabs (its displays', its pins', its UARTs', its CPU's and its
/// devices'), each a small pill along its top, over the one shown.
const PiArea = struct {
    shell: *Shell,

    pub fn build(self: *const PiArea, cx: *BuildContext) Widget {
        const sh = self.shell;
        const tabs = tabPills(cx, sh);
        const shown = tabs.shown orelse Shell.Tab{ .display = sh.status.shownDisplay() };
        return cx.make(kete.RoundedBox{ .color = cx.theme().surface, .child = cx.make(kete.Column{ .cross_axis_alignment = .stretch, .children = cx.makeAll(.{
            kete.SizedBox{ .height = tabs_bar_height, .child = tabs.row },
            kete.Expanded{ .child = tabContent(cx, sh, shown) },
        }) }) });
    }
};

/// The tabs' small pills (in a row, from the left), the tab shown, and how many there are.
fn tabPills(cx: *BuildContext, sh: *Shell) struct { row: Widget, shown: ?Shell.Tab, count: usize } {
    // A choice of each there is, in a small pill (as the pins' toggle): (a Raspberry Pi's
    // displays, its consoles and its pins) each attached bus's, the CPU's, and then each device's
    const all_labels = [num_ports][]const u8{ "UART0", "UART1", "USB", "SPI0", "SPI1", "I2C0", "I2C1" };
    sh.pickTab();
    var tab_buf: [Shell.max_tabs]Shell.Tab = undefined;
    const tabs = sh.tabs(&tab_buf);
    const shown = sh.shownTab();
    const labels = cx.arena.alloc([]const u8, tabs.len) catch return .{ .row = cx.make(kete.SizedBox{}), .shown = shown, .count = 0 };
    var selected: ?usize = null;
    for (tabs, 0..) |tab, i| {
        if (shown != null and std.meta.eql(shown.?, tab)) selected = i;
        labels[i] = switch (tab) {
            .display => |o| displayLabel(sh.status.board_model, o),
            .pins => "GPIO",
            .port => |port| all_labels[@backingInt(port)],
            .cpu => "CPU",
            .device => |d| blk: {
                const buf = cx.arena.alloc(u8, 16) catch break :blk "";
                break :blk pin_devices.label(sh.attached().slice(), d, buf);
            },
        };
    }
    const pills = cx.make(timeline.SmallPills{
        .labels = labels,
        .selected = selected,
        .on_select = .of(sh, Shell.showAvailable),
        .font = &sh.font,
        .metrics = .large,
        // (More of them than fit across is what a board with devices on every bus comes to:
        // they scroll along, and whichever is picked is brought into view)
        .scroll = &sh.tab_scroll,
    });
    return .{
        .row = cx.make(kete.Padding{ .padding = .{ .left = 16, .right = 16, .top = 8, .bottom = 4 }, .child = cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = pills }) }),
        .shown = shown,
        .count = tabs.len,
    };
}

/// What an output is called: a board with two HDMI sockets tells them apart, and one with a
/// single socket just calls it HDMI. Its tab's pill and its monitor's own badge both say this,
/// so a picture cannot be labelled one thing and sit under another.
fn displayLabel(model: BoardModel, output: board_state.DisplayOutput) []const u8 {
    return switch (output) {
        .hdmi => if (model.hdmiPorts() > 1) "HDMI0" else "HDMI",
        .hdmi1 => "HDMI1",
        .dsi => "DSI",
    };
}

/// What tab `tab` shows.
fn tabContent(cx: *BuildContext, sh: *Shell, tab: Shell.Tab) Widget {
    return switch (tab) {
        .display => cx.make(DisplayArea{ .shell = sh }),
        .pins => if (sh.trace) |trace| cx.make(timeline.Timeline{ .trace = trace, .active = sh.trace_active, .view = &sh.timeline_view, .drive = &sh.pin_drive, .font = &sh.font, .label = piPinLabel, .pins = Gpio.HEADER_PIN_MASK }) else cx.make(kete.SizedBox{}),
        .device => |d| devicePanel(cx, sh, d),
        .cpu => cpuPanel(cx, sh),
        .port => cx.make(ConsoleArea{ .shell = sh }),
    };
}

/// A Raspberry Pi's pins, by their GPIO numbers (and their pins on its header).
fn piPinLabel(pin: u6, buf: []u8) timeline.PinLabel {
    const number: ?u8 = for (gpio_model.header_40, 1..) |p, i| {
        if (p == .gpio and p.gpio == pin) break @intCast(i);
    } else null;
    return .{ .name = std.fmt.bufPrint(buf, "GPIO{d}", .{pin}) catch "", .number = number };
}

/// A Pico's pins, by their GPIO numbers (and its LED, on GP25; or the W boards', on none).
fn picoPinLabel(pin: u6, buf: []u8) timeline.PinLabel {
    if (pin == rp2.Board.wlan_led_signal) return .{ .name = "LED", .led = true, .wireless = true };
    return .{
        .name = std.fmt.bufPrint(buf, "GP{d}", .{pin}) catch "",
        .number = rp2.Board.headerPin(pin),
        .role = if (pin == 25) "LED" else "",
        .led = pin == 25,
    };
}

/// The pins the timeline shows: those on the board's header, and its LED's.
fn shownPins(model: BoardModel) u64 {
    const b = board_state.picoBoard(model) orelse return rp2.Board.header_pins;
    return rp2.Board.header_pins | @as(u64, 1) << b.ledSignal();
}

test "the timeline shows a Pico's header and LED, not the pins of its own parts" {
    // GP0 to GP22, GP25 (the LED) and GP26 to GP28
    try testing.expectEqual(@as(u64, 0x1e7f_ffff), shownPins(.pico));
    try testing.expectEqual(@as(u64, 0x1e7f_ffff), shownPins(.pico_2));
    // Not GP25 on the W boards, where it is the CYW43439's: their LED is the CYW43439's
    try testing.expectEqual(@as(u64, 0x8000_0000_1c7f_ffff), shownPins(.pico_w));
    try testing.expectEqual(@as(u64, 0x8000_0000_1c7f_ffff), shownPins(.pico_2_w));
    var buf: [16]u8 = undefined;
    try testing.expectEqualStrings("LED", picoPinLabel(rp2.Board.wlan_led_signal, &buf).name);
    try testing.expectEqualStrings("LED", picoPinLabel(25, &buf).role);
}

/// A microcontroller's serial console; the wheel scrolls back through it.
const ConsoleArea = struct {
    shell: *Shell,

    pub fn layout(_: *const ConsoleArea, _: *WidgetNode, c: Constraints) Size {
        return c.biggest();
    }

    pub fn minSize(_: *const ConsoleArea, _: *WidgetNode, c: Constraints) Size {
        return c.smallest();
    }

    pub fn paint(self: *const ConsoleArea, n: *WidgetNode, p: *kete.Painter) void {
        var c: Canvas = .{ .painter = p, .font = &self.shell.font };
        paintSerialConsole(&c, self.shell, n, Theme.fromKete(n.theme()));
    }

    pub fn cursor(_: *const ConsoleArea, _: *WidgetNode, _: Point) ?kete.PointerCursor {
        return .text;
    }

    pub fn event(self: *const ConsoleArea, n: *WidgetNode, e: kete.Event) bool {
        const sh = self.shell;
        switch (e) {
            .press => |pr| {
                if (pr.button != .left) return false;
                const at = consoleOffsetAt(sh, n, pr.pos);
                sh.serial().sel_a = at;
                sh.serial().sel_b = at;
                sh.serial().selecting = true;
                n.ui.needs_frame = true;
                return true;
            },
            .motion => |pos| {
                if (!sh.serial().selecting) return false;
                sh.serial().sel_b = consoleOffsetAt(sh, n, pos);
                n.ui.needs_frame = true;
                return true;
            },
            .release => |rl| {
                if (!sh.serial().selecting) return false;
                if (rl.pos[0] >= 0) sh.serial().sel_b = consoleOffsetAt(sh, n, rl.pos);
                sh.serial().selecting = false;
                n.ui.needs_frame = true;
                return true;
            },
            else => {},
        }
        const sc = switch (e) {
            .scroll => |sc| sc,
            else => return false,
        };
        const lines: isize = @intFromFloat(@round(sc.dy / serial_line_h));
        sh.serial().scrollBy(-(if (lines == 0) (if (sc.dy > 0) @as(isize, 1) else -1) else lines), consoleFit(n.size.h));
        n.ui.needs_frame = true;
        return true;
    }
};

const serial_text_size: f32 = 14;
const serial_line_h: f32 = 20;
/// Round the console's panel, and round its text in it.
const console_pad: f32 = 16;
const console_inset: f32 = 10;

/// Where in the console's text the point `pos` is, for a selection to start or end there: the
/// nearest place between two characters, so that dragging past the end of a line takes the whole
/// of it rather than stopping at the last character the pointer was over.
fn consoleOffsetAt(sh: *Shell, n: *WidgetNode, pos: Point) usize {
    const sc = sh.serial();
    var buf: [256][]const u8 = undefined;
    const fit = consoleFit(n.size.h);
    const lines = sc.lastLines(buf[0..@min(fit, buf.len)]);
    if (lines.len == 0) return 0;

    const inner_x = console_pad + console_inset;
    const inner_y = console_pad + console_inset;
    // Which line the pointer is on, held to the ones there are: above the first is its start and
    // below the last is its end, which is what a drag off either end should take.
    const row_f = @floor((pos[1] - inner_y) / serial_line_h);
    if (row_f < 0) return sc.offsetOf(lines[0], 0);
    const row: usize = @intFromFloat(row_f);
    if (row >= lines.len) return sc.offsetOf(lines[lines.len - 1], lines[lines.len - 1].len);
    const line = lines[row];

    // And where along it: the gap nearest the pointer, counting a character as crossed once the
    // pointer is past its middle
    var i: usize = 0;
    while (i < line.len) {
        var next = i + 1;
        while (next < line.len and (line[next] & 0xc0) == 0x80) next += 1;
        const before = inner_x + canvas_mod.measure(&sh.font, serial_text_size, line[0..i]);
        const after = inner_x + canvas_mod.measure(&sh.font, serial_text_size, line[0..next]);
        if (pos[0] < (before + after) / 2) return sc.offsetOf(line, i);
        i = next;
    }
    return sc.offsetOf(line, line.len);
}

/// How many lines the console shows, in an area `h` tall.
fn consoleFit(h: f32) usize {
    return @intFromFloat(@max(@floor((h - 2 * (console_pad + console_inset)) / serial_line_h), 1));
}

/// A microcontroller's serial console: what it printed, from the top (the latest at the bottom,
/// once it is full), on a dark panel (as a terminal is); empty, just its cursor.
fn paintSerialConsole(c: *Canvas, sh: *Shell, n: *WidgetNode, theme: Theme) void {
    const area: Rect = .{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h };
    c.fillRect(area, theme.surface);
    const panel = area.outset(-console_pad);
    if (panel.w <= 0 or panel.h <= 0) return;
    c.fillRect(panel, Color.rgb(0x0c0c0c));
    c.strokeRect(panel, 1.0, theme.outline_variant);
    const inner = panel.outset(-console_inset);
    const old = c.clipTo(panel);
    defer c.restoreClip(old);

    const text_color = Color.rgb(0xd0d0d0);
    var buf: [256][]const u8 = undefined;
    const fit = consoleFit(n.size.h);
    const lines = sh.serial().lastLines(buf[0..@min(fit, buf.len)]);
    // From the top, as a terminal fills (it has no more lines than fit)
    var y = inner.y + serial_text_size;
    const sc = sh.serial();
    for (lines, 0..) |line, i| {
        // Behind the text, what of this line is selected. A line ending inside the selection is
        // shown taking the new line with it, so that several selected lines read as a block.
        if (sc.selection()) |sel| {
            const from = sc.offsetOf(line, 0);
            const to = from + line.len;
            if (sel[1] > from and sel[0] <= to) {
                const a = @max(sel[0], from) - from;
                const b = @min(sel[1], to) - from;
                const x0 = inner.x + canvas_mod.measure(c.font, serial_text_size, line[0..a]);
                var x1 = inner.x + canvas_mod.measure(c.font, serial_text_size, line[0..b]);
                if (sel[1] > to) x1 += serial_text_size * 0.3;
                c.fillRect(
                    .{ .x = x0, .y = y - serial_text_size, .w = @max(x1 - x0, 1), .h = serial_line_h - 2 },
                    theme.primary.withAlpha(0.35),
                );
            }
        }
        // What was printed, and (greyed out) what was typed: a run of each at a time
        var end = inner.x;
        var at: usize = 0;
        while (at < line.len) {
            const typed = sc.wasTyped(line, at);
            var to = at + 1;
            while (to < line.len and sc.wasTyped(line, to) == typed) to += 1;
            end = c.drawText(serial_text_size, end, y, line[at..to], if (typed) text_color.withAlpha(0.45) else text_color);
            at = to;
        }
        // A block cursor after the line being printed, where what is typed goes
        if (i == lines.len - 1 and sh.serial().scroll == 0 and sh.serialTypable())
            c.fillRect(.{ .x = end + 1, .y = y - serial_text_size + 1, .w = serial_text_size * 0.55, .h = serial_text_size + 2 }, text_color);
        y += serial_line_h;
    }
}

/// What a monitor shows with no picture: its message box, naming the socket it is on (`label`)
/// and saying whether the cable is in.
fn paintNoSignal(c: *Canvas, dr: Rect, hdmi_connected: bool, label: []const u8) void {
    if (dr.w <= 0 or dr.h <= 0) return;
    c.fillRect(dr, Color.rgb(0x0b0d11));

    const osd_w: f32 = 288.0;
    const osd_h: f32 = 122.0;
    const osd_x = @round(dr.x + (dr.w - osd_w) * 0.5);
    const osd_y = @round(dr.y + (dr.h - osd_h) * 0.5);
    const osd_rect: Rect = .{ .x = osd_x, .y = osd_y, .w = osd_w, .h = osd_h };
    c.fillRoundedRect(osd_rect, .all(12.0), Color.rgb(0x161920).withAlpha(0.96));
    c.strokeRoundedRect(osd_rect, .all(12.0), 1.5, Color.rgb(0x323846));

    // The input's name, in a badge
    const badge_w: f32 = 64.0;
    const badge_h: f32 = 22.0;
    const badge_rect: Rect = .{ .x = @round(osd_x + (osd_w - badge_w) * 0.5), .y = osd_y + 16.0, .w = badge_w, .h = badge_h };
    c.fillRoundedRect(badge_rect, .all(6.0), Color.rgb(0x252a36));
    c.strokeRoundedRect(badge_rect, .all(6.0), 1.0, Color.rgb(0x414858));
    const badge_label = label;
    const badge_style: canvas_mod.Style = .{ .font = c.font, .size = 12.0 };
    _ = c.drawText(
        12.0,
        @round(badge_rect.x + (badge_w - c.measureText(12.0, badge_label)) * 0.5),
        @round(badge_rect.y + (badge_h - badge_style.lineHeight()) * 0.5 + badge_style.ascent()),
        badge_label,
        Color.rgb(0xb8c0d0),
    );

    const msg = "No signal detected";
    _ = c.drawText(20.0, @round(osd_x + (osd_w - c.measureText(20.0, msg)) * 0.5), osd_y + 68.0, msg, Color.rgb(0xe8ecf4));

    // Why, beside a standby light
    const sub = if (hdmi_connected) "Standby  ·  Waiting for signal" else "HDMI cable disconnected";
    const sub_x0 = @round(osd_x + (osd_w - (12.0 + c.measureText(13.0, sub))) * 0.5);
    c.fillCircle(.{ sub_x0 + 3.0, osd_y + 92.0 }, 3.5, if (hdmi_connected) Color.rgb(0xfb8c00) else Color.rgb(0xe53935));
    _ = c.drawText(13.0, sub_x0 + 12.0, osd_y + 96.0, sub, Color.rgb(0x8c94a6));
}

fn rectOf(r: kete.Rect) Rect {
    return .{ .x = r.x, .y = r.y, .w = r.w, .h = r.h };
}

/// The display dimmed under the sheet that covers it: pressing it closes
/// the sheet.
const Scrim = struct {
    shell: *Shell,

    /// How dark the display is under it: as if 45% of it shows.
    const alpha = 0.55;

    pub fn paint(_: *const Scrim, n: *WidgetNode, p: *kete.Painter) void {
        p.canvas().fillRect(.{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h }, kete.Color.argb(0xff000000).withAlpha(alpha));
    }

    pub fn cursor(_: *const Scrim, _: *WidgetNode, _: Point) ?kete.PointerCursor {
        return .default;
    }

    pub fn event(self: *const Scrim, n: *WidgetNode, e: kete.Event) bool {
        switch (e) {
            .press => |pr| return pr.button == .left,
            .release => |r| {
                if (r.button == .left and r.inside) {
                    self.shell.sheet_open = false;
                    n.ui.needs_frame = true;
                }
                return true;
            },
            .scroll, .motion => return true,
            else => return false,
        }
    }
};

/// The sheet: the board with what is plugged into it, and its settings,
/// scrolling when it doesn't fit.
const Sheet = struct {
    shell: *Shell,

    pub fn build(self: *const Sheet, cx: *BuildContext) Widget {
        const sh = self.shell;
        const t = cx.theme();
        var items: [3]Widget = undefined;
        var n: usize = 0;
        items[n] = cx.make(BoardDiagram{
            .shell = sh,
            .child = if (sh.board_tip) |tip| cx.make(kete.Tooltip{ .text = tip.text, .child = cx.make(kete.SizedBox{}) }) else null,
        });
        n += 1;
        // The SD card (or a Pico's firmware) at the left, and Settings at the right
        items[n] = cx.make(kete.Row{
            .cross_axis_alignment = .center,
            .children = cx.makeAll(.{
                kete.Expanded{ .child = cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = if (sh.pico() != null) firmwareButton(cx, sh) else sdCardButton(cx, sh) }) },
                kete.OutlinedButton{
                    .label = "Settings",
                    .trailing_icon = if (sh.settings_open) .expand_less else .expand_more,
                    .on_press = .of(sh, Shell.toggleSettings),
                },
            }),
        });
        n += 1;
        if (sh.settings_open) {
            items[n] = settingsPanel(cx, sh);
            n += 1;
        }
        return cx.make(kete.RoundedBox{
            .color = t.surface,
            .border_color = t.outline_variant,
            .radius = .{ .bl = 16, .br = 16 },
            .child = cx.make(kete.ScrollView{
                .child = cx.make(kete.Padding{
                    .padding = padding,
                    .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = spacing, .children = items[0..n] }),
                }),
            }),
        });
    }

    /// The space round what is in the sheet.
    const padding: kete.Insets = .{ .left = 24, .right = 24, .top = 24, .bottom = 14 };
    const spacing = 12;

    /// What the sheet is besides the board's drawing (with its settings
    /// closed): the Settings button, and the space round them.
    const chrome = padding.top + spacing + kete.ui.button.height + padding.bottom;

    /// How tall the sheet `n` (laid out `width` wide) is when nothing of it
    /// is hidden: what is in its scroll view, measured on its own.
    fn contentHeight(n: *WidgetNode, width: f32) f32 {
        // The sheet builds a box, holding the scroll view, holding the padding.
        if (n.childCount() == 0) return 0;
        const box = n.child(0);
        if (box.childCount() == 0) return 0;
        const scroll = box.child(0);
        if (scroll.childCount() == 0) return 0;
        return scroll.child(0).layout(.{ .min_w = width, .max_w = width }).h;
    }
};

/// The board, drawn with what is plugged into it: pressing a connector or a peripheral plugs it
/// in or pulls it out, and the SD card offers the card images.
const BoardDiagram = struct {
    shell: *Shell,
    /// The tooltip for what the pointer is over (`Shell.board_tip`), laid over it.
    child: ?Widget = null,

    pub const State = struct {
        hovered: ?InteractiveTarget = null,
        /// The bus or device (attached to a Pico's pins) whose box the pointer is over.
        hovered_device: ?usize = null,
    };

    /// What a part of the board is, and where (in board millimetres).
    pub const Tip = struct {
        text: []const u8,
        rect: board.Rect,
    };

    /// As tall as the drawing is at the sheet's width, up to this.
    const max_height = 300;

    pub fn layout(self: *const BoardDiagram, n: *WidgetNode, c: Constraints) Size {
        const sz = c.constrain(self.size(c));
        if (n.childCount() > 0) {
            const tip = self.shell.board_tip orelse return sz;
            const tr = self.transform(sz);
            const x = @max(0, tr.x + tip.rect.x * tr.scale);
            const y = @max(0, tr.y + tip.rect.y * tr.scale);
            const w = @max(1, @min(sz.w, tr.x + (tip.rect.x + tip.rect.w) * tr.scale) - x);
            const h = @max(1, @min(sz.h, tr.y + (tip.rect.y + tip.rect.h) * tr.scale) - y);
            const ch = n.child(0);
            _ = ch.layout(.tight(.{ .w = w, .h = h }));
            ch.offset = .{ x, y };
        }
        return sz;
    }

    pub fn minSize(self: *const BoardDiagram, _: *WidgetNode, c: Constraints) Size {
        return c.constrain(self.size(c));
    }

    fn size(self: *const BoardDiagram, c: Constraints) Size {
        const w = if (c.boundedWidth()) c.max_w else 600;
        const r = self.bounds();
        return .{ .w = w, .h = @min(w * r.h / r.w, max_height) };
    }

    /// How far the drawing reaches, in board millimetres: the board and what is on it, and how
    /// deep the devices' boxes are above and below it, so that they are not cut off. How far
    /// they reach along it is not in this: where they do not fit they are scrolled.
    fn bounds(self: *const BoardDiagram) board.Rect {
        const sh = self.shell;
        const d = sh.status.board_model.drawing();
        const r = drawing.boardBoundsWithPeripherals(d);
        const lay = self.deviceBoxes();
        const b = lay.bounds() orelse return r;
        const y0 = @min(r.y, b.y);
        const y1 = @max(r.y + r.h, b.y + b.h);
        return .{ .x = r.x, .y = y0, .w = r.w, .h = y1 - y0 };
    }

    /// Where the drawing goes in the widget.
    fn transform(self: *const BoardDiagram, size_: Size) drawing.Transform {
        return drawing.transformIn(self.bounds(), .{ .x = 0, .y = 0, .w = size_.w, .h = size_.h });
    }

    /// The devices' boxes, where they are before they are scrolled along.
    fn deviceBoxes(self: *const BoardDiagram) device_drawing.Layout {
        const sh = self.shell;
        return device_drawing.layout(sh.status.board_model.drawing(), sh.chip(), sh.attached().slice(), sh.bus_pins_used, &sh.font, sh.canAttach());
    }

    /// The devices' boxes as they are drawn: scrolled along the board by as much of what the
    /// shell holds as there is room to scroll, with how much that was.
    fn scrolledLayout(self: *const BoardDiagram, size_: Size) struct { lay: device_drawing.Layout, by: f32 } {
        var lay = self.deviceBoxes();
        const tr = self.transform(size_);
        const b = lay.bounds() orelse return .{ .lay = lay, .by = 0 };
        const left = tr.x + b.x * tr.scale;
        const right = tr.x + (b.x + b.w) * tr.scale;
        // Scrolled no further than there is something to see: with room for all of them, not at
        // all, and never past either end
        const by = std.math.clamp(self.shell.device_scroll, @min(0, size_.w - right), @max(0, -left));
        if (by != 0) lay.shift(by / tr.scale);
        return .{ .lay = lay, .by = by };
    }

    pub fn paint(self: *const BoardDiagram, n: *WidgetNode, p: *kete.Painter) void {
        const sh = self.shell;
        const theme = Theme.fromKete(n.theme());
        var c: Canvas = .{ .painter = p, .font = &sh.font };
        const tr_all = self.transform(n.size);
        drawing.paintBoardAt(&c, sh.status.board_model.drawing(), tr_all.scale, tr_all.x, tr_all.y, sh.status.*, .{
            .theme = &theme,
            .font = &sh.font,
            .hovered = n.state(State).hovered,
        });
        // The devices on its buses, by it: those scrolled past its ends are cut off there
        const lay = self.scrolledLayout(n.size).lay;
        const tr = tr_all;
        var warn: [device_drawing.max_boxes]bool = undefined;
        for (&warn, 0..) |*wb, i| wb.* = sh.deviceWarned(i);
        const clipped = c.clipTo(.{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h });
        defer c.restoreClip(clipped);
        device_drawing.paint(&c, &lay, .{ .scale = tr.scale, .x = tr.x, .y = tr.y }, &theme, n.state(State).hovered_device, warn);
    }

    /// The device (attached to a Pico's bus) whose box is at `pos` (or the box to add one,
    /// `device_drawing.add_index`), and where it is.
    fn deviceAt(self: *const BoardDiagram, n: *const WidgetNode, pos: Point) ?struct { index: usize, rect: board.Rect } {
        const lay = self.scrolledLayout(n.size).lay;
        const p = lay.at(self.toMm(n, pos)) orelse return null;
        return .{ .index = p.index, .rect = p.rect };
    }

    fn toMm(self: *const BoardDiagram, n: *const WidgetNode, pos: Point) [2]f32 {
        const tr = self.transform(n.size);
        return .{ (pos[0] - tr.x) / tr.scale, (pos[1] - tr.y) / tr.scale };
    }

    fn targetAt(self: *const BoardDiagram, n: *const WidgetNode, pos: Point) ?InteractiveTarget {
        return drawing.targetAt(self.shell.status.board_model.drawing(), self.toMm(n, pos));
    }

    /// What to say about what is at `pos`: an interactive part, or the camera connector.
    fn tipAt(self: *const BoardDiagram, n: *const WidgetNode, pos: Point) ?Tip {
        const d = self.shell.status.board_model.drawing();
        const mm = self.toMm(n, pos);
        if (self.deviceAt(n, pos)) |dev| {
            const sh = self.shell;
            if (dev.index == device_drawing.add_index) return .{ .text = "Add a GPIO connected device", .rect = dev.rect };
            if (sh.deviceWarning(dev.index, &sh.bus_tip_buf)) |why| return .{ .text = why, .rect = dev.rect };
            return .{
                .text = if (sh.status.power_connected) "Show how it is attached" else "Change or remove it",
                .rect = dev.rect,
            };
        }
        if (drawing.hitAt(d, mm)) |h| return .{ .text = drawing.describe(d, h.target), .rect = h.rect };
        if (drawing.namedAt(d, mm)) |named| return .{ .text = named.text, .rect = named.rect };
        return null;
    }

    pub fn cursor(self: *const BoardDiagram, n: *WidgetNode, pos: Point) ?kete.PointerCursor {
        return if (self.targetAt(n, pos) != null or self.deviceAt(n, pos) != null) .pointer else .default;
    }

    pub fn event(self: *const BoardDiagram, n: *WidgetNode, e: kete.Event) bool {
        switch (e) {
            .motion => |pos| {
                self.hover(n, self.targetAt(n, pos));
                self.hoverDevice(n, if (self.deviceAt(n, pos)) |d| d.index else null);
                self.showTip(n, self.tipAt(n, pos));
            },
            .leave => {
                self.hover(n, null);
                self.hoverDevice(n, null);
                self.showTip(n, null);
            },
            .scroll => |sc| {
                const by = if (sc.dx != 0) sc.dx else sc.dy;
                if (by == 0) return false;
                const s = self.scrolledLayout(n.size);
                // (Scrolling down or right moves them along to the left)
                self.shell.device_scroll = s.by - by * 24;
                const after = self.scrolledLayout(n.size);
                // (Held where it is: the wheel is the page's to scroll)
                if (after.by == s.by) return false;
                self.shell.device_scroll = after.by;
                self.hoverDevice(n, if (self.deviceAt(n, sc.pos)) |dv| dv.index else null);
                n.ui.needs_frame = true;
                return true;
            },
            .press => |pr| return pr.button == .left and (self.targetAt(n, pr.pos) != null or self.deviceAt(n, pr.pos) != null),
            .release => |r| {
                if (r.button != .left or !r.inside) return true;
                if (self.deviceAt(n, r.pos)) |d| {
                    self.shell.pressDevice(d.index);
                    n.ui.needs_frame = true;
                    return true;
                }
                const target = self.targetAt(n, r.pos) orelse return true;
                self.press(target);
                n.ui.needs_frame = true;
                return true;
            },
            else => return false,
        }
        return true;
    }

    fn showTip(self: *const BoardDiagram, n: *WidgetNode, tip: ?Tip) void {
        const sh = self.shell;
        const same = if (sh.board_tip) |old| (if (tip) |new| old.text.ptr == new.text.ptr and std.meta.eql(old.rect, new.rect) else false) else tip == null;
        if (same) return;
        sh.board_tip = tip;
        n.ui.needs_frame = true;
    }

    fn hoverDevice(_: *const BoardDiagram, n: *WidgetNode, i: ?usize) void {
        const st = n.state(State);
        if (st.hovered_device == i) return;
        st.hovered_device = i;
        n.ui.needs_frame = true;
    }

    fn hover(_: *const BoardDiagram, n: *WidgetNode, target: ?InteractiveTarget) void {
        const st = n.state(State);
        if (st.hovered == target) return;
        st.hovered = target;
        n.ui.needs_frame = true;
    }

    fn press(self: *const BoardDiagram, target: InteractiveTarget) void {
        self.shell.toggle(target);
    }
};

/// A Raspberry Pi's SD card, at the left of the Settings button: a menu of the cards to put in
/// its slot (while it is off), and the dialog to manage them; with none, a button for the
/// dialog. (A Pico has its firmware there instead.)
fn sdCardButton(cx: *BuildContext, sh: *Shell) Widget {
    const b = sh.board;
    const powered = sh.status.power_connected;
    const count = @min(b.sd_cards.items.len, Shell.max_cards);
    if (count == 0) return cx.make(kete.OutlinedButton{ .label = "No SD Card", .icon = .sd_card, .on_press = .of(sh, Shell.openSdManager) });
    const options = cx.arena.alloc(kete.MenuItem, count + 2) catch return cx.make(kete.SizedBox{});
    for (b.sd_cards.items[0..count], 0..) |*card, i| {
        options[i] = .{ .label = cx.fmt("{s} ({s})", .{ card.name(), card.size.label() }), .enabled = !powered };
    }
    // Managing them stays in view below the cards, however many there are.
    options[count] = .{ .kind = .divider, .pinned = true };
    options[count + 1] = .{ .label = "Manage Cards…", .pinned = true };
    return cx.make(kete.DropdownMenu{
        .options = options,
        .selected = if (b.hasActiveSdCard()) b.selected_sd_card_idx else null,
        .label = if (b.hasActiveSdCard()) b.activeSdCardName() else null,
        .placeholder = "No SD Card",
        .icon = .sd_card,
        .on_selected = .of(sh, Shell.pickCardOption),
    });
}

/// A Pico's firmware, at the left of the Settings button: a menu of the firmware for its chip to
/// choose from (while it is off), and the dialog to manage it; with none, a button for the dialog
/// (as the SD card slot is, with no cards).
fn firmwareButton(cx: *BuildContext, sh: *Shell) Widget {
    const pico = sh.pico() orelse return cx.make(kete.SizedBox{});
    const b = sh.board;
    const powered = sh.status.power_connected;
    var idx_buf: [Shell.max_cards]usize = undefined;
    const shown = b.firmwaresFor(pico.model(), &idx_buf);
    if (shown.len == 0) return cx.make(kete.OutlinedButton{ .label = "No Firmware", .icon = .memory, .on_press = .of(sh, Shell.openFirmwareManager) });
    const options = cx.arena.alloc(kete.MenuItem, shown.len + 2) catch return cx.make(kete.SizedBox{});
    var selected: ?usize = null;
    for (shown, 0..) |idx, i| {
        const name = b.firmwares.items[idx].name();
        if (std.mem.eql(u8, name, b.firmwareName(pico) orelse "")) selected = i;
        options[i] = .{ .label = cx.fmt("{s}", .{name}), .enabled = !powered };
    }
    // Managing it stays in view below the firmware, however much there is.
    options[shown.len] = .{ .kind = .divider, .pinned = true };
    options[shown.len + 1] = .{ .label = "Manage Firmware…", .pinned = true };
    return cx.make(kete.DropdownMenu{
        .options = options,
        .selected = selected,
        .placeholder = "No Firmware",
        .icon = .memory,
        .on_selected = .of(sh, Shell.pickFirmwareOption),
    });
}

/// The Manage Firmware dialog: the firmware for the Pico's chip (to pick, rename or take away,
/// while it is off), and a UF2 file to load as more.
/// Why a file couldn't be chosen or read: what went wrong, what to try, and (in a box under,
/// smaller) the details that would help find out why.
fn fileErrorDialog(cx: *BuildContext, sh: *Shell, e: *const board_state.FileError, under: Widget) Widget {
    const t = cx.theme();
    const details = cx.make(kete.RoundedBox{
        .color = t.surface,
        .radius = .all(8),
        .child = cx.make(kete.Padding{ .padding = .all(12), .child = cx.make(kete.Text{
            .text = e.details(),
            .style = .{ .size = 12, .color = t.on_surface_variant },
        }) }),
    });
    return cx.make(kete.Dialog{
        .icon = .error_outline,
        .title = e.title(),
        .description = e.text(),
        .content = details,
        .on_confirm = .of(sh, Shell.dismissFileError),
        .on_dismiss = .of(sh, Shell.dismissFileError),
        .width = 480,
        .child = under,
    });
}

/// The dialog to attach a device to one of a Pico's buses (or change or detach one): what it is,
/// its bus, and its address on it.
fn attachDialog(cx: *BuildContext, sh: *Shell, under: Widget) Widget {
    const f = sh.attach_form.?;
    // (While the board is on, it shows how the device is attached: it can't be changed)
    const running = sh.status.power_connected;
    var rows: [6 + std.enums.values(pin_devices.Line).len]Widget = undefined;
    var n: usize = 0;

    // The devices to pick from, each under the name of the group it is in
    var row_buf: [Shell.max_rows]Shell.Row = undefined;
    const device_rows = sh.attachableRows(&row_buf);
    const kind_options = cx.arena.alloc(kete.MenuItem, device_rows.len) catch return under;
    var selected: ?usize = null;
    for (device_rows, 0..) |row, i| kind_options[i] = switch (row) {
        // A group's name reads as one: it is not there to be picked
        .group => |label| .{ .label = label, .enabled = false },
        .device => |k| blk: {
            if (k == f.kind) selected = i;
            break :blk .{ .label = k.name(), .description = k.about() };
        },
    };
    rows[n] = settingRow(cx, "Device", "", false, cx.make(kete.DropdownMenu{
        .options = kind_options,
        .selected = selected,
        .placeholder = "Choose a device",
        .on_selected = if (running) null else .of(sh, Shell.setAttachKind),
        .width = attach_field_w,
    }));
    n += 1;

    // Nothing else to ask until there is a device to ask it of
    const kind = f.kind orelse return attachDialogFrame(cx, sh, under, &rows, n);

    // A row with one thing in it asks nothing, so it is only there while the dialog is showing
    // how a device that is already on the board is attached
    const asking = !running;

    var bus_buf: [BusId.all.len]BusId = undefined;
    const buses = sh.busesFor(kind, &bus_buf);
    if (buses.len > 1 or !asking) {
        const bus_options = cx.arena.alloc(kete.MenuItem, buses.len) catch return under;
        for (buses, 0..) |b, i| bus_options[i] = .{ .label = b.label() };
        rows[n] = settingRow(cx, "Bus", "", false, cx.make(kete.DropdownMenu{
            .options = bus_options,
            .selected = std.mem.indexOfScalar(BusId, buses, f.bus),
            .on_selected = if (running) null else .of(sh, Shell.setAttachBus),
            .width = attach_field_w,
        }));
        n += 1;
    }

    // (A device bit-banged on two pins is at an address of its own just the same)
    if (f.bus.bus() == .i2c or (f.bus.bus() == .gpio and kind.bitBangable())) {
        const addrs = kind.i2cAddresses();
        if (addrs.len > 1 or !asking) {
            const addr_options = cx.arena.alloc(kete.MenuItem, addrs.len) catch return under;
            for (addrs, 0..) |a, i| addr_options[i] = .{ .label = cx.fmt("0x{x}", .{a}) };
            rows[n] = settingRow(cx, "Address", "", false, cx.make(kete.DropdownMenu{
                .options = addr_options,
                .selected = std.mem.indexOfScalar(u7, addrs, f.addr),
                .on_selected = if (running) null else .of(sh, Shell.setAttachAddr),
                .width = attach_field_w,
            }));
            n += 1;
        }
    }

    if (f.bus.bus() == .spi) {
        var cs_buf: [49]?u6 = undefined;
        const choices = sh.csChoices(f.bus, &cs_buf);
        if (choices.len > 1 or !asking) {
            const cs_options = cx.arena.alloc(kete.MenuItem, choices.len) catch return under;
            for (choices, 0..) |c, i| cs_options[i] = .{ .label = if (c) |pin|
                cx.fmt("{s}", .{sh.chip().pinName(pin, cx.arena.alloc(u8, 8) catch return under)})
            else if (sh.chip().defaultCs(f.bus)) |ce0|
                cx.fmt("CE0 (GPIO{d})", .{ce0})
            else
                cx.fmt("{s}'s", .{f.bus.label()}) };
            rows[n] = settingRow(cx, "Chip Select", "", false, cx.make(kete.DropdownMenu{
                .options = cs_options,
                .selected = for (choices, 0..) |c, i| {
                    if (std.meta.eql(c, f.cs)) break i;
                } else null,
                .on_selected = if (running) null else .of(sh, Shell.setAttachCs),
                .width = attach_field_w,
            }));
            n += 1;
        }
    }

    // Its own pins: which GPIOs they are wired to
    inline for (comptime std.enums.values(pin_devices.Line)) |l| if (std.mem.indexOfScalar(pin_devices.Line, kind.lines(f.bus.bus()), l) != null) {
        var line_buf: [49]?u6 = undefined;
        const choices = sh.lineChoices(kind, l, &line_buf);
        if (choices.len > 1 or !asking) {
            const line_options = cx.arena.alloc(kete.MenuItem, choices.len) catch return under;
            for (choices, 0..) |c, i| line_options[i] = .{ .label = cx.fmt("{s}", .{sh.chip().pinName(c orelse kind.defaultLine(sh.chip(), l), cx.arena.alloc(u8, 8) catch return under)}) };
            // (A device on one pin has only the one to name)
            const row_label = if (kind.lines(f.bus.bus()).len > 1) cx.fmt("{s} Pin", .{kind.lineLabel(l)}) else "Pin";
            rows[n] = settingRow(cx, row_label, "", false, cx.make(kete.DropdownMenu{
                .options = line_options,
                .selected = for (choices, 0..) |c, i| {
                    if (std.meta.eql(c, f.lines[@backingInt(l)])) break i;
                } else null,
                .on_selected = if (running) null else .of(sh, Shell.lineSetter(l)),
                .width = attach_field_w,
            }));
            n += 1;
        }
    };

    return attachDialogFrame(cx, sh, under, &rows, n);
}

/// What the dialog is around its rows: why the device can't go on where it is being put, the
/// button to take it off, and the dialog itself.
fn attachDialogFrame(cx: *BuildContext, sh: *Shell, under: Widget, rows: []Widget, used: usize) Widget {
    const f = sh.attach_form.?;
    const running = sh.status.power_connected;
    var n = used;
    var why_buf: [64]u8 = undefined;
    const why = if (running) null else sh.attachClash(&why_buf);
    if (running) {
        rows[n] = cx.make(kete.Text{ .text = "It can't be changed while the board is on", .style = .{ .size = 13, .color = cx.theme().on_surface_variant } });
        n += 1;
    }
    if (why) |text| {
        rows[n] = cx.make(kete.Text{ .text = cx.fmt("{s}", .{text}), .style = .{ .size = 13, .color = cx.theme().@"error" } });
        n += 1;
    }
    if (f.editing != null) {
        rows[n] = cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = cx.make(kete.OutlinedButton{
            .label = "Remove",
            .icon = .delete_outline,
            .destructive = true,
            .on_press = if (running) null else .of(sh, Shell.removeAttached),
        }) });
        n += 1;
    }
    var name_buf: [16]u8 = undefined;
    return cx.make(kete.Dialog{
        .title = if (f.editing) |i|
            cx.fmt("{s}{s}", .{ if (running) "" else "Change ", pin_devices.label(sh.attached().slice(), i, &name_buf) })
        else
            "Add Device",
        .content = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 12, .children = rows[0..n] }),
        .confirm_label = if (running) "Close" else if (f.editing != null) "Save" else "Add",
        // (Nothing to add until a device is picked)
        .on_confirm = if (running) .of(sh, Shell.cancelAttach) else if (f.kind != null and why == null) .of(sh, Shell.confirmAttach) else null,
        .dismiss_label = if (running) "" else "Cancel",
        .on_dismiss = .of(sh, Shell.cancelAttach),
        .width = 520,
        .child = under,
    });
}

const attach_field_w = 220;

/// The `i`th device's tab: its wiring, what can be set on it (as it runs), and what it shows.
fn devicePanel(cx: *BuildContext, sh: *Shell, i: usize) Widget {
    const t = cx.theme();
    const d = &sh.attached().slice()[i];
    var rows: [4 + Shell.max_inputs + 4]Widget = undefined;
    var n: usize = 0;
    if (sh.devicePicture(i)) |img| {
        rows[n] = cx.make(DevicePicture{ .image = img });
        n += 1;
    }
    const where = switch (d.bus.bus()) {
        .i2c => cx.fmt("On {s} at 0x{x}", .{ d.bus.label(), d.addr }),
        .spi => if (d.cs) |cs| cx.fmt("On {s}, selected by {s}", .{ d.bus.label(), sh.chip().pinName(cs, cx.arena.alloc(u8, 8) catch return cx.make(kete.SizedBox{})) }) else cx.fmt("On {s}", .{d.bus.label()}),
        .uart => cx.fmt("On {s}", .{d.bus.label()}),
        .bluetooth => cx.fmt("In range over {s}", .{d.bus.label()}),
        .gpio => if (d.kind().bitBangable()) cx.fmt("Bit-banged at 0x{x}", .{d.addr}) else "On the GPIOs",
    };
    // (And where its own pins are)
    var own: []const u8 = "";
    for (d.ownLines()) |l| {
        const pin = d.linePin(sh.chip(), l);
        own = cx.fmt("{s}, {s} on {s}", .{ own, d.kind().lineLabel(l), sh.chip().pinName(pin, cx.arena.alloc(u8, 8) catch return cx.make(kete.SizedBox{})) });
    }
    rows[n] = cx.make(kete.Text{ .text = cx.fmt("{s}: {s}{s}", .{ d.kind().about(), where, own }), .style = .{ .size = 13, .color = t.on_surface_variant } });
    n += 1;
    if (d.kind().inputs().len > 0) {
        rows[n] = deviceHeading(cx, "Inputs");
        n += 1;
    }
    for (d.kind().inputs()[0..@min(d.kind().inputs().len, Shell.max_inputs)], 0..) |in, k| {
        const b = &sh.input_bindings[i * Shell.max_inputs + k];
        b.* = .{ .shell = sh, .device = i, .input = k };
        const v = in.get(&d.model);
        // One of two states is a switch; anything in between is a slider, with what it is set to
        rows[n] = if (in.toggle)
            cx.make(kete.Row{ .spacing = 16, .cross_axis_alignment = .center, .children = cx.makeAll(.{
                kete.SizedBox{ .width = device_label_w, .child = cx.make(kete.Text{ .text = in.label, .style = .{ .size = 14, .color = t.on_surface } }) },
                kete.Switch{ .value = v >= (in.min + in.max) / 2, .on_changed = .of(b, Shell.InputBinding.toggle) },
            }) })
        else
            cx.make(kete.Row{ .spacing = 16, .cross_axis_alignment = .center, .children = cx.makeAll(.{
                kete.SizedBox{ .width = device_label_w, .child = cx.make(kete.Text{ .text = in.label, .style = .{ .size = 14, .color = t.on_surface } }) },
                kete.Expanded{ .child = cx.make(kete.Slider{ .value = v, .min = in.min, .max = in.max, .on_changed = .of(b, Shell.InputBinding.set) }) },
                kete.SizedBox{ .width = 96, .child = cx.make(kete.Text{ .text = switch (in.decimals) {
                    0 => cx.fmt("{d:.0} {s}", .{ v, in.unit }),
                    1 => cx.fmt("{d:.1} {s}", .{ v, in.unit }),
                    else => cx.fmt("{d:.2} {s}", .{ v, in.unit }),
                }, .style = .{ .size = 14, .color = t.on_surface } }) },
            }) });
        n += 1;
    }
    var out_buf: [4]pin_devices.Output = undefined;
    const out_text = cx.arena.alloc(u8, 128) catch return cx.make(kete.SizedBox{});
    const outs = d.outputs(&out_buf, out_text);
    if (outs.len > 0) {
        rows[n] = deviceHeading(cx, "Outputs");
        n += 1;
    }
    for (outs) |out| {
        rows[n] = cx.make(kete.Row{ .spacing = 16, .cross_axis_alignment = .center, .children = cx.makeAll(.{
            kete.SizedBox{ .width = device_label_w, .child = cx.make(kete.Text{ .text = out.label, .style = .{ .size = 14, .color = t.on_surface_variant } }) },
            kete.Text{ .text = out.value, .style = .{ .size = 14, .color = t.on_surface } },
        }) });
        n += 1;
    }
    return cx.make(kete.ScrollView{ .child = cx.make(kete.Padding{
        .padding = .{ .left = 16, .right = 16, .top = 8, .bottom = 16 },
        .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 12, .children = rows[0..n] }),
    }) });
}

const device_label_w = 120;

/// A display device's picture: as big as fits (by whole pixels, where it can be), in the middle,
/// in its module's dark surround.
const DevicePicture = struct {
    image: *const kete.gfx.Image,

    const max_h = 360;
    const margin = 12;

    fn scale(self: *const DevicePicture, w: f32) f32 {
        const iw: f32 = @floatFromInt(self.image.width);
        const ih: f32 = @floatFromInt(self.image.height);
        const s = @min((w - 2 * margin) / iw, (max_h - 2 * margin) / ih);
        return if (s >= 1) @floor(s) else @max(s, 0);
    }

    pub fn layout(self: *const DevicePicture, _: *WidgetNode, c: Constraints) Size {
        const w = c.max_w;
        return .{ .w = w, .h = @as(f32, @floatFromInt(self.image.height)) * self.scale(w) + 2 * margin };
    }

    pub fn paint(self: *const DevicePicture, n: *WidgetNode, p: *kete.Painter) void {
        const s = self.scale(n.size.w);
        const w = @as(f32, @floatFromInt(self.image.width)) * s;
        const h = @as(f32, @floatFromInt(self.image.height)) * s;
        const x = @floor((n.size.w - w) / 2);
        const kc = p.canvas();
        kc.fillRect(.{ .x = x - margin, .y = 0, .w = w + 2 * margin, .h = h + 2 * margin }, .{ .r = 0.11, .g = 0.118, .b = 0.133 });
        kc.drawImage(self.image, .{ .x = x, .y = margin, .w = w, .h = h }, 1);
    }
};

/// A microcontroller's CPU's tab: its temperature (as its sensor measures it, on the ADC's
/// input 4), to set, and the sensor's voltage.
fn cpuPanel(cx: *BuildContext, sh: *Shell) Widget {
    const t = cx.theme();
    const c = sh.board.effectiveCpuTemperature(sh.status.*);
    const mv = rp2.sensorMillivolts(@floatFromInt(c));
    const pi = !sh.status.board_model.isMicrocontroller();
    const rows = cx.makeAll(.{
        kete.Text{ .text = if (pi) "The SoC's temperature sensor" else "Its temperature sensor, on the ADC's input 4", .style = .{ .size = 13, .color = t.on_surface_variant } },
        deviceHeading(cx, "Inputs"),
        kete.Row{ .spacing = 16, .cross_axis_alignment = .center, .children = cx.makeAll(.{
            kete.SizedBox{ .width = device_label_w, .child = cx.make(kete.Text{ .text = "Temperature", .style = .{ .size = 14, .color = t.on_surface } }) },
            kete.Expanded{ .child = cx.make(kete.Slider{ .value = @floatFromInt(c), .min = 0, .max = 100, .on_changed = .of(sh, Shell.setCpuTemperature) }) },
            kete.SizedBox{ .width = 96, .child = cx.make(kete.Text{ .text = cx.fmt("{d} °C", .{c}), .style = .{ .size = 14, .color = t.on_surface } }) },
        }) },
        deviceHeading(cx, "Outputs"),
        kete.Row{ .spacing = 16, .cross_axis_alignment = .center, .children = cx.makeAll(.{
            kete.SizedBox{ .width = device_label_w, .child = cx.make(kete.Text{ .text = "Sensor", .style = .{ .size = 14, .color = t.on_surface_variant } }) },
            kete.Text{ .text = cx.fmt("{d:.3} V", .{@as(f32, @floatFromInt(mv)) / 1000}), .style = .{ .size = 14, .color = t.on_surface } },
        }) },
    });
    // (A Raspberry Pi's sensor is read in the SoC: there is no voltage to show)
    return cx.make(kete.ScrollView{ .child = cx.make(kete.Padding{
        .padding = .{ .left = 16, .right = 16, .top = 8, .bottom = 16 },
        .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 12, .children = if (pi) rows[0..3] else rows }),
    }) });
}

fn deviceHeading(cx: *BuildContext, title: []const u8) Widget {
    return cx.make(kete.Padding{ .padding = .{ .top = 4 }, .child = cx.make(kete.Text{ .text = title, .style = .{ .size = 13, .color = cx.theme().primary } }) });
}

fn firmwareDialog(cx: *BuildContext, sh: *Shell, under: Widget) Widget {
    return cx.make(kete.Dialog{
        .title = "Manage Firmware",
        .content = firmwareList(cx, sh),
        .confirm_label = "Done",
        .on_confirm = .of(sh, Shell.closeFirmwareManager),
        .on_dismiss = .of(sh, Shell.closeFirmwareManager),
        .width = 480,
        .child = under,
    });
}

fn firmwareList(cx: *BuildContext, sh: *Shell) Widget {
    const t = cx.theme();
    const b = sh.board;
    const powered = sh.status.power_connected;
    const pico = sh.pico() orelse return cx.make(kete.SizedBox{});
    const chosen = b.firmwareName(pico) orelse "";
    var idx_buf: [Shell.max_cards]usize = undefined;
    const shown = b.firmwaresFor(pico.model(), &idx_buf);
    const rows = cx.arena.alloc(Widget, shown.len) catch return cx.make(kete.SizedBox{});
    for (shown, 0..) |idx, i| {
        sh.firmware_actions[i] = .{ .shell = sh, .idx = idx };
        const action = &sh.firmware_actions[i];
        if (sh.renaming_firmware == idx) {
            rows[i] = cx.make(kete.Row{ .spacing = 8, .children = cx.makeAll(.{
                kete.Expanded{ .child = cx.make(kete.TextField{
                    .initial = sh.firmware_rename_buf[0..sh.firmware_rename_len],
                    .max_len = 64,
                    .width = 360,
                    .autofocus = true,
                    .on_changed = .of(sh, Shell.setFirmwareRenameName),
                    .on_submit = .of(sh, Shell.commitFirmwareRename),
                }) },
                kete.IconButton{ .icon = .check, .on_press = .of(action, FirmwareAction.rename) },
            }) }).withKey(idx);
            continue;
        }
        const fw = &b.firmwares.items[idx];
        rows[i] = cx.make(kete.ListItem{
            .headline = fw.name(),
            .selected = std.mem.eql(u8, fw.name(), chosen),
            .on_press = if (powered) null else .of(action, FirmwareAction.select),
            .trailing = cx.make(kete.Row{ .fill = false, .children = cx.makeAll(.{
                kete.IconButton{ .icon = .edit, .on_press = if (powered) null else .of(action, FirmwareAction.rename) },
                kete.IconButton{ .icon = .delete, .on_press = if (powered) null else .of(action, FirmwareAction.delete) },
            }) }),
        }).withKey(idx);
    }
    // The firmware scrolls, as tall as it is up to what the window leaves for it; the button to
    // load more stays below it (as the SD cards' dialog has them)
    const list = cx.make(ScrollUpTo{
        .max_height = @max(120, @as(f32, @floatFromInt(sh.height)) - dialog_chrome),
        .child = cx.make(kete.ScrollView{ .child = cx.make(kete.Padding{
            .padding = .all(focus_ring_room),
            .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 2 * focus_ring_room - 4, .children = rows }),
        }) }),
    });
    const note: []const u8 = if (powered)
        "Power down the board to change its firmware"
    else if (shown.len == 0)
        "Load a UF2 file to give the board firmware"
    else
        "";
    return cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .children = cx.makeAll(.{
        kete.Text{ .text = note, .style = .{ .size = 12.5, .color = t.on_surface_variant } },
        list,
        kete.Padding{ .padding = .{ .top = 12 }, .child = cx.make(kete.Align{
            .alignment = .center_left,
            .height_factor = 1,
            .child = cx.make(kete.OutlinedButton{ .label = "Add Firmware…", .icon = .add, .on_press = if (powered) null else .of(sh, Shell.chooseFirmware) }),
        }) },
    }) });
}

/// The board's settings: which board it is, its identity (set while it is
/// off), its Wi-Fi network, and whether the network gives out addresses.
/// The board's Wi-Fi MAC address, to set while it is off.
fn wifiMacRow(cx: *BuildContext, sh: *Shell) Widget {
    const powered = sh.status.power_connected;
    var wifi_buf: [17]u8 = undefined;
    return settingRow(cx, "Wireless MAC", "On-board Wi-Fi hardware address", powered, cx.make(kete.TextField{
        .initial = cx.fmt("{s}", .{sh.board.wifiMacText(&wifi_buf)}),
        .max_len = 17,
        .width = field_width,
        .enabled = !powered,
        .on_changed = .of(sh, Shell.setWifiMac),
    }).withKey(fieldKey(3, sh.board.identity_gen)));
}

fn settingsPanel(cx: *BuildContext, sh: *Shell) Widget {
    const t = cx.theme();
    const st = sh.status;
    const b = sh.board;
    const powered = st.power_connected;
    const model = st.board_model;
    var rows: [10]Widget = undefined;
    var n: usize = 0;

    // (Only while it is powered, when they can't be)
    if (powered) {
        rows[n] = cx.make(kete.Text{
            .text = if (model.isMicrocontroller() and !model.hasWireless())
                "Power down the board to set its model and serial number"
            else if (model.isMicrocontroller())
                "Power down the board to set its model, serial number and MAC address"
            else
                "Power down the board to set its model, serial number, MAC addresses and HDMI resolution",
            .style = .{ .size = 12.5, .color = t.on_surface_variant },
        });
        n += 1;
        rows[n] = cx.make(kete.HorizontalDivider{});
        n += 1;
    }

    var board_options: [BoardModel.all.len]kete.MenuItem = undefined;
    var board_idx: usize = 0;
    for (BoardModel.all, 0..) |bm, i| {
        board_options[i] = .{ .label = bm.windowTitle() };
        if (bm == model) board_idx = i;
    }
    rows[n] = settingRow(cx, "Board", "Hardware model", powered, cx.make(kete.DropdownMenu{
        .options = &board_options,
        .selected = board_idx,
        .on_selected = if (powered) null else .of(sh, Shell.selectBoard),
        .width = field_width,
    }));
    n += 1;

    // (A Pico's is its chip's unique ID, or its flash's: the SDK's board ID, and its USB serial
    // number)
    rows[n] = settingRow(cx, "Serial Number", if (model.isMicrocontroller()) "64-bit hex unique board ID" else "64-bit hex board ID", powered, cx.make(kete.TextField{
        .initial = b.serialText(),
        .max_len = 16,
        .width = field_width,
        .enabled = !powered,
        .on_changed = .of(sh, Shell.setSerial),
    }).withKey(fieldKey(1, b.identity_gen)));
    n += 1;

    if (model.isMicrocontroller()) {
        if (model.hasWireless()) {
            rows[n] = wifiMacRow(cx, sh);
            n += 1;
            rows[n] = wifiSecurityRow(cx, sh);
            n += 1;
            rows[n] = dhcpRow(cx, sh);
            n += 1;
        }
        return settingsBox(cx, rows[0..n]);
    }

    var mac_buf: [17]u8 = undefined;
    const external = model.usesExternalUsbHub();
    rows[n] = settingRow(
        cx,
        if (external) "USB Ethernet MAC" else "Ethernet MAC",
        if (external) "External Ethernet hardware address" else "On-board Ethernet hardware address",
        powered,
        cx.make(kete.TextField{
            .initial = cx.fmt("{s}", .{b.macText(&mac_buf)}),
            .max_len = 17,
            .width = field_width,
            .enabled = !powered,
            .on_changed = .of(sh, Shell.setMac),
        }).withKey(fieldKey(2, b.identity_gen)),
    );
    n += 1;

    if (model.hasWireless()) {
        rows[n] = wifiMacRow(cx, sh);
        n += 1;

        rows[n] = wifiSecurityRow(cx, sh);
        n += 1;
    }

    rows[n] = dhcpRow(cx, sh);
    n += 1;

    // The HDMI monitor's resolution (set by the command line's `--hdmi-size`, if it isn't one
    // of these)
    var res_options: [board_state.hdmi_resolutions.len]kete.MenuItem = undefined;
    var res_idx: ?usize = null;
    for (board_state.hdmi_resolutions, 0..) |r, i| {
        res_options[i] = .{ .label = cx.fmt("{d} × {d}", .{ r[0], r[1] }) };
        if (r[0] == st.hdmi_width and r[1] == st.hdmi_height) res_idx = i;
    }
    rows[n] = settingRow(cx, "HDMI Resolution", "The monitor's, from the next boot", powered, cx.make(kete.DropdownMenu{
        .options = &res_options,
        .selected = res_idx,
        .on_selected = if (powered) null else .of(sh, Shell.setHdmiResolution),
        .width = field_width,
    }));
    n += 1;

    return settingsBox(cx, rows[0..n]);
}

/// The emulated access point's security and password (editable while the board runs).
fn wifiSecurityRow(cx: *BuildContext, sh: *Shell) Widget {
    const b = sh.board;
    const open = b.wifi_security == .open;
    const invalid = !open and !board_state.isValidWifiPassword(b.wifiPassword());
    var host_buf: [64]u8 = undefined;
    const host = host_posix.hostName(&host_buf);
    var security_options: [WifiSecurity.all.len]kete.MenuItem = undefined;
    var security_idx: usize = 0;
    for (WifiSecurity.all, 0..) |sec, i| {
        security_options[i] = .{ .label = sec.label() };
        if (sec == b.wifi_security) security_idx = i;
    }
    return cx.make(kete.Row{ .spacing = 16, .children = cx.makeAll(.{
        kete.Expanded{ .child = settingLabel(
            cx,
            "Wi-Fi Security",
            if (invalid) "Password needs 8 to 63 characters" else cx.fmt("Emulated network \u{201c}{s}\u{201d}", .{if (host.len != 0) host else "FauxPi"}),
            false,
            invalid,
        ) },
        kete.DropdownMenu{
            .options = &security_options,
            .selected = security_idx,
            .on_selected = .of(sh, Shell.setWifiSecurity),
            .width = 160,
        },
        cx.make(kete.TextField{
            .initial = b.wifiPassword(),
            .placeholder = "Password",
            .max_len = 63,
            .width = field_width,
            .enabled = !open,
            .on_changed = .of(sh, Shell.setWifiPassword),
        }).withKey(fieldKey(4, b.identity_gen)),
    }) });
}

/// The emulated network's DHCP server: which addresses it leases.
fn dhcpRow(cx: *BuildContext, sh: *Shell) Widget {
    const model = sh.status.board_model;
    return settingRow(
        cx,
        "DHCP Server",
        if (model.isMicrocontroller())
            "Lease 10.0.3.15/24 · Gateway & DNS 10.0.3.2"
        else if (model.hasWireless())
            "Leases 10.0.2.15/24 (Ethernet), 10.0.3.15/24 (Wi-Fi) · Gateway & DNS .2"
        else
            "Lease 10.0.2.15/24 · Gateway & DNS 10.0.2.2",
        false,
        cx.make(kete.Switch{ .value = sh.status.dhcp_enabled, .on_changed = .of(sh, Shell.setDhcp) }),
    );
}

/// The settings' box: `rows`, then which FauxPi this is.
fn settingsBox(cx: *BuildContext, rows_in: []Widget) Widget {
    const t = cx.theme();
    var rows: [10]Widget = undefined;
    @memcpy(rows[0..rows_in.len], rows_in);
    var n = rows_in.len;
    rows[n] = cx.make(kete.Text{
        .text = cx.fmt("FauxPi {s} \u{00b7} {s}", .{ build_info.version, build_info.commit }),
        .style = .{ .size = 11, .color = t.on_surface_variant.withAlpha(0.7) },
        .text_align = .center,
    });
    n += 1;

    return cx.make(kete.RoundedBox{
        .color = t.surface_container,
        .border_color = t.outline_variant,
        .radius = .all(12),
        .child = cx.make(kete.Padding{
            .padding = .all(16),
            .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 12, .children = rows[0..n] }),
        }),
    });
}

/// The width of the settings' fields and menus.
const field_width = 228;

/// A key for a field that starts again (showing what it is set to) when
/// `gen` changes.
fn fieldKey(field: u32, gen: u32) u64 {
    return @as(u64, field) << 32 | gen;
}

/// A setting: its name and what it is, and the control that sets it.
fn settingRow(cx: *BuildContext, title: []const u8, subtitle: []const u8, dimmed: bool, control: Widget) Widget {
    return cx.make(kete.Row{ .spacing = 16, .children = cx.makeAll(.{
        kete.Expanded{ .child = settingLabel(cx, title, subtitle, dimmed, false) },
        control,
    }) });
}

fn settingLabel(cx: *BuildContext, title: []const u8, subtitle: []const u8, dimmed: bool, warn: bool) Widget {
    const t = cx.theme();
    const a: f32 = if (dimmed) 0.42 else 1;
    // (With no subtitle, the title alone, in the middle of its row)
    if (subtitle.len == 0) return cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = cx.make(kete.Text{ .text = title, .style = .{ .size = 14, .color = t.on_surface.withAlpha(a) } }) });
    return cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .start, .spacing = 2, .children = cx.makeAll(.{
        kete.Text{ .text = title, .style = .{ .size = 14, .color = t.on_surface.withAlpha(a) } },
        kete.Text{ .text = subtitle, .style = .{ .size = 11.5, .color = if (warn) t.@"error" else t.on_surface_variant.withAlpha(a) } },
    }) });
}

/// The Manage SD Cards dialog: the card images (to pick, rename or delete),
/// or the form that makes one.
fn sdDialog(cx: *BuildContext, sh: *Shell, under: Widget) Widget {
    const b = sh.board;
    if (b.isSdCreateView()) {
        return cx.make(kete.Dialog{
            .title = "Create SD Card",
            .content = createCardForm(cx, sh),
            .confirm_label = if (b.isCreatingSdCard()) "Creating…" else "Create Card",
            .on_confirm = if (sh.canCreateCard()) .of(sh, Shell.createCard) else null,
            .dismiss_label = "Cancel",
            .on_dismiss = if (b.isCreatingSdCard()) null else .of(sh, Shell.cancelCreateCard),
            .width = 480,
            .child = under,
        });
    }
    return cx.make(kete.Dialog{
        .title = "Manage SD Cards",
        .content = cardList(cx, sh),
        .confirm_label = "Done",
        .on_confirm = .of(sh, Shell.closeSdManager),
        .on_dismiss = .of(sh, Shell.closeSdManager),
        .width = 480,
        .child = under,
    });
}

fn cardList(cx: *BuildContext, sh: *Shell) Widget {
    const b = sh.board;
    const count = @min(b.sd_cards.items.len, Shell.max_cards);
    const rows = cx.arena.alloc(Widget, count) catch return cx.make(kete.SizedBox{});
    for (b.sd_cards.items[0..count], 0..) |*card, i| {
        sh.card_actions[i] = .{ .shell = sh, .idx = i };
        const action = &sh.card_actions[i];
        if (b.renaming_sd_card_idx == i) {
            rows[i] = cx.make(kete.Row{ .spacing = 8, .children = cx.makeAll(.{
                kete.Expanded{ .child = cx.make(kete.TextField{
                    .initial = b.renameCardName(),
                    .max_len = 64,
                    .width = 360,
                    .autofocus = true,
                    .on_changed = .of(sh, Shell.setRenameName),
                    .on_submit = .of(sh, Shell.commitRename),
                }) },
                kete.IconButton{ .icon = .check, .on_press = .of(action, CardAction.rename) },
            }) }).withKey(i);
            continue;
        }
        var size_buf: [32]u8 = undefined;
        rows[i] = cx.make(kete.ListItem{
            .headline = card.name(),
            .supporting_text = cx.fmt("{s}  ·  {s} on disk", .{ card.size.label(), board_state.formatByteSize(&size_buf, card.disk.diskAllocatedBytes()) }),
            .selected = b.selected_sd_card_idx == i,
            .on_press = .of(action, CardAction.select),
            .trailing = cx.make(kete.Row{ .fill = false, .children = cx.makeAll(.{
                kete.IconButton{ .icon = .edit, .on_press = .of(action, CardAction.rename) },
                kete.IconButton{ .icon = .delete, .on_press = .of(action, CardAction.delete) },
            }) }),
        }).withKey(i);
    }
    // The cards scroll, as tall as they are up to what the window leaves
    // for them; the button to make another stays below them. Round and
    // between the cards there is room for a card's focus ring, which is
    // drawn outside it (and the scroll view would cut off).
    const list = cx.make(ScrollUpTo{
        .max_height = @max(120, @as(f32, @floatFromInt(sh.height)) - dialog_chrome),
        .child = cx.make(kete.ScrollView{ .child = cx.make(kete.Padding{
            .padding = .all(focus_ring_room),
            .child = cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 2 * focus_ring_room - 4, .children = rows }),
        }) }),
    });
    return cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .children = cx.makeAll(.{
        list,
        kete.Padding{ .padding = .{ .top = 12 }, .child = cx.make(kete.Align{
            .alignment = .center_left,
            .height_factor = 1,
            .child = cx.make(kete.OutlinedButton{ .label = "New Card…", .icon = .add, .on_press = .of(sh, Shell.showCreateCard) }),
        }) },
    }) });
}

/// How far a focus ring is drawn outside what has the focus.
const focus_ring_room = 5;

/// What the Manage SD Cards dialog has besides its list of cards (its
/// title, the New Card button, its own button and the space round them), and
/// room round it in the window.
const dialog_chrome = 300;

/// A scroll view (`child`) as tall as what it holds, up to `max_height`:
/// past that it scrolls.
const ScrollUpTo = struct {
    max_height: f32,
    child: Widget,

    pub fn layout(self: *const ScrollUpTo, n: *WidgetNode, c: Constraints) Size {
        const scroll = n.child(0);
        const w = c.max_w;
        // The scroll view takes all the height it is given: what it holds,
        // measured on its own, says how much that wants.
        const want = if (scroll.childCount() > 0) scroll.child(0).layout(.{ .min_w = w, .max_w = w }).h else 0;
        const size = scroll.layout(.tight(.{ .w = w, .h = @min(want, self.max_height) }));
        scroll.place(0, 0);
        return c.constrain(size);
    }

    pub fn minSize(_: *const ScrollUpTo, n: *WidgetNode, c: Constraints) Size {
        return n.child(0).minSize(c);
    }
};

/// The form that makes a card: the image to put on it (which names it, and
/// picks the smallest size it fits, unless they are set), its name and its
/// size; or, while it is being made, how far that is.
fn createCardForm(cx: *BuildContext, sh: *Shell) Widget {
    const b = sh.board;
    const t = cx.theme();
    const label: kete.TextStyle = .{ .size = 12.5, .color = t.on_surface_variant };

    if (b.sdCreationProgress()) |done| {
        return cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 8, .children = cx.makeAll(.{
            kete.Text{ .text = cx.fmt("Making \u{201c}{s}\u{201d}…", .{b.newCardName()}), .style = .{ .size = 14, .color = t.on_surface } },
            kete.ProgressBar{ .value = done },
            kete.Text{ .text = cx.fmt("{d}%", .{@as(u32, @intFromFloat(done * 100))}), .style = label },
        }) });
    }

    var rows: [7]Widget = undefined;
    var n: usize = 0;

    // The image: the button shows the one chosen, and chooses another.
    rows[n] = cx.make(kete.Text{ .text = "OS image", .style = label });
    n += 1;
    const has_image = b.pending_sd_image_path_len > 0;
    rows[n] = cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = cx.make(kete.OutlinedButton{
        .label = if (has_image) blk: {
            var size_buf: [32]u8 = undefined;
            const base = std.fs.path.basename(b.pending_sd_image_path_buf[0..b.pending_sd_image_path_len]);
            var short_buf: [max_file_name + 4]u8 = undefined;
            break :blk cx.fmt("{s}  ·  {s}", .{ shortName(&short_buf, base), board_state.formatByteSize(&size_buf, b.pending_sd_image_size) });
        } else "Choose Image…",
        .icon = .insert_drive_file,
        .trailing_icon = if (has_image) .edit else null,
        .on_press = .of(sh, Shell.chooseImage),
    }) });
    n += 1;

    rows[n] = cx.make(kete.Text{ .text = "Card name", .style = label });
    n += 1;
    rows[n] = cx.make(kete.TextField{
        .initial = b.newCardName(),
        .max_len = 64,
        .width = 432,
        .on_changed = .of(sh, Shell.setNewCardName),
    }).withKey(fieldKey(5, b.new_card_name_gen));
    n += 1;

    // The sizes the image doesn't fit on can't be picked.
    var size_options: [SdCardSize.all.len]kete.MenuItem = undefined;
    var size_idx: usize = 0;
    for (SdCardSize.all, 0..) |sz, i| {
        size_options[i] = .{ .label = sz.label(), .enabled = !has_image or b.pending_sd_image_size <= sz.bytes() };
        if (sz == b.new_card_size) size_idx = i;
    }
    rows[n] = cx.make(kete.Text{ .text = "Card size", .style = label });
    n += 1;
    rows[n] = cx.make(kete.Align{ .alignment = .center_left, .height_factor = 1, .child = cx.make(kete.DropdownMenu{
        .options = &size_options,
        .selected = size_idx,
        .on_selected = .of(sh, Shell.setNewCardSize),
        .width = 160,
    }) });
    n += 1;

    if (b.sd_error_len > 0) {
        rows[n] = cx.make(kete.Text{ .text = b.sdErrorMessage(), .style = .{ .size = 12, .color = t.@"error" } });
        n += 1;
    }
    return cx.make(kete.Column{ .fill = false, .cross_axis_alignment = .stretch, .spacing = 6, .children = rows[0..n] });
}

/// The most bytes of a file's name the image button shows.
const max_file_name = 36;

/// `name`, if it is long with its middle left out: its start and its end (a
/// date, and the extension) are what tell images apart.
fn shortName(buf: *[max_file_name + 4]u8, name: []const u8) []const u8 {
    if (name.len <= max_file_name) return name;
    var head: usize = max_file_name / 2;
    var tail: usize = name.len - (max_file_name - head);
    // Not in the middle of a character.
    while (head > 0 and name[head] & 0xc0 == 0x80) head -= 1;
    while (tail < name.len and name[tail] & 0xc0 == 0x80) tail += 1;
    return std.fmt.bufPrint(buf, "{s}…{s}", .{ name[0..head], name[tail..] }) catch name[0..head];
}

const testing = std.testing;

/// The window's widgets, in a UI of their own (drawn on the CPU), for tests.
const TestWindow = struct {
    board: BoardState,
    status: SystemStatus = .{ .board_model = .pi_zero },
    gpio: Gpio = .{},
    shell: Shell = undefined,
    ui: *kete.ui.WindowUi = undefined,
    width: u32 = 1280,
    height: u32 = 764,

    fn create(width: u32, height: u32) !*TestWindow {
        const tw = try testing.allocator.create(TestWindow);
        errdefer testing.allocator.destroy(tw);
        tw.* = .{ .board = try BoardState.init(testing.allocator), .width = width, .height = height };
        tw.shell = try .init(&tw.board, &tw.status, &tw.gpio, .{ .width = 1280, .height = 720 }, .{ .width = 800, .height = 480 });
        tw.ui = try kete.ui.WindowUi.createDefault(testing.allocator, testing.io);
        tw.ui.attachRenderer(tw.ui.shared.software_renderer.renderer(), false);
        tw.frame();
        return tw;
    }

    fn destroy(tw: *TestWindow) void {
        tw.ui.destroy();
        tw.board.deinit();
        testing.allocator.destroy(tw);
    }

    /// Builds, lays out and paints the window (twice: what the first frame
    /// learns, such as whether the sheet stays above the display, the second
    /// shows).
    fn frame(tw: *TestWindow) void {
        for (0..2) |_| tw.ui.frame(tw.width, tw.height, 0, Root{ .shell = &tw.shell });
    }

    /// Draws frames as the window does: one, then more while the UI asks for them.
    fn settle(tw: *TestWindow) void {
        tw.ui.frame(tw.width, tw.height, 0, Root{ .shell = &tw.shell });
        var more: usize = 0;
        while (tw.ui.needs_frame and more < 8) : (more += 1) tw.ui.frame(tw.width, tw.height, 0, Root{ .shell = &tw.shell });
    }

    /// The window as drawn, `width` by `height` (to free).
    fn pixels(tw: *TestWindow) ![]u32 {
        const px = try testing.allocator.alloc(u32, tw.width * tw.height);
        @memset(px, 0xff000000);
        try tw.ui.preview(.{ .pixels = px, .width = tw.width, .height = tw.height });
        return px;
    }

    fn click(tw: *TestWindow, p: Point) void {
        tw.ui.pointerMotion(p);
        tw.ui.pointerButton(p, .left, true);
        tw.ui.pointerButton(p, .left, false);
        tw.frame();
    }

    /// The first node (depth first) of a `T`.
    fn find(tw: *TestWindow, comptime T: type) ?*WidgetNode {
        return findIn(tw.ui.root orelse return null, T);
    }

    fn findIn(n: *WidgetNode, comptime T: type) ?*WidgetNode {
        if (n.widget.is(T)) return n;
        for (n.children.items) |ch| if (findIn(ch, T)) |f| return f;
        return null;
    }

    /// The node of the text `text`, in `n`.
    fn findText(n: *WidgetNode, text: []const u8) ?*WidgetNode {
        if (n.widget.as(kete.Text)) |t| if (std.mem.eql(u8, t.text, text)) return n;
        for (n.children.items) |ch| if (findText(ch, text)) |f| return f;
        return null;
    }

    /// The middle of node `n`, in the window.
    fn centre(n: *const WidgetNode) Point {
        const at = n.position();
        return .{ at[0] + n.size.w / 2, at[1] + n.size.h / 2 };
    }

    /// Where the `i`th device's box is on the board's drawing, in the window.
    fn devicePoint(tw: *TestWindow, i: usize) ?Point {
        const n = tw.find(BoardDiagram) orelse return null;
        const at = n.position();
        const d: BoardDiagram = .{ .shell = &tw.shell };
        var y: f32 = 0;
        while (y < n.size.h) : (y += 2) {
            var x: f32 = 0;
            while (x < n.size.w) : (x += 2) {
                if (d.deviceAt(n, .{ x, y })) |dev| if (dev.index == i) return .{ at[0] + x, at[1] + y };
            }
        }
        return null;
    }

    /// Where `target` is on the board's drawing, in the window.
    fn targetPoint(tw: *TestWindow, target: InteractiveTarget) ?Point {
        const n = tw.find(BoardDiagram) orelse return null;
        const at = n.position();
        var y: f32 = 0;
        while (y < n.size.h) : (y += 1) {
            var x: f32 = 0;
            while (x < n.size.w) : (x += 1) {
                const d: BoardDiagram = .{ .shell = &tw.shell };
                if (d.targetAt(n, .{ x, y }) == target) return .{ at[0] + x, at[1] + y };
            }
        }
        return null;
    }
};

fn findAll(n: *WidgetNode, comptime T: type, out: *std.ArrayList(*WidgetNode)) !void {
    if (n.widget.is(T)) try out.append(testing.allocator, n);
    for (n.children.items) |ch| try findAll(ch, T, out);
}

/// Types `text` into what has the keyboard.
fn typeText(tw: *TestWindow, text: []const u8) void {
    for (text) |ch| {
        tw.ui.key(.{ .key = .a, .pressed = true, .char = ch });
        tw.ui.key(.{ .key = .a, .pressed = false });
    }
    tw.frame();
}

fn pressKey(tw: *TestWindow, key: kete.KeyboardKey, times: usize) void {
    for (0..times) |_| {
        tw.ui.key(.{ .key = key, .pressed = true });
        tw.ui.key(.{ .key = key, .pressed = false });
    }
    tw.frame();
}

test "the sheet covers the board's area until closed" {
    // Over the display, until the title bar's button, or a press on the display beside it,
    // closes it
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    try testing.expect(tw.shell.sheetCovers());
    try testing.expect(tw.find(Scrim) != null);
    // Open: the board with an arrow up, tinted.
    const button = tw.find(kete.TonalButton).?;
    try testing.expectEqual(kete.IconName.expand_less, button.widget.as(kete.TonalButton).?.trailing_icon.?);
    tw.click(TestWindow.centre(button));
    try testing.expect(!tw.shell.sheet_open);
    try testing.expect(tw.find(Sheet) == null);
    // Closed: an arrow down.
    const closed = tw.find(kete.TextButton).?;
    try testing.expectEqual(kete.IconName.developer_board, closed.widget.as(kete.TextButton).?.icon.?);
    try testing.expectEqual(kete.IconName.expand_more, closed.widget.as(kete.TextButton).?.trailing_icon.?);
    tw.click(TestWindow.centre(closed));
    try testing.expect(tw.shell.sheet_open);
    tw.click(.{ 20, 600 });
    try testing.expect(!tw.shell.sheet_open);

    // Escape closes it too, and keys don't reach the guest under it.
    tw.click(TestWindow.centre(tw.find(kete.TextButton).?));
    try testing.expect(tw.ui.focused == tw.find(Keyboard).?);
    pressKey(tw, .escape, 1);
    try testing.expect(!tw.shell.sheet_open);
}

test "pressing what is plugged into the board pulls it out, or plugs it in" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    const st = &tw.status;
    try testing.expect(st.hdmi_connected and st.usb_keyboard_connected and st.usb_mouse_connected and st.ethernet_connected);

    tw.click(tw.targetPoint(.hdmi).?);
    try testing.expect(!st.hdmi_connected);
    try testing.expect(tw.gpio.getPinLevel(46));
    tw.click(tw.targetPoint(.usb_keyboard).?);
    try testing.expect(!st.usb_keyboard_connected);
    tw.click(tw.targetPoint(.usb_mouse).?);
    try testing.expect(!st.usb_mouse_connected);
    tw.click(tw.targetPoint(.ethernet).?);
    try testing.expect(!st.ethernet_connected);
    tw.click(tw.targetPoint(.usb_hub).?);
    try testing.expect(!st.usb_hub_connected);
    try testing.expect(tw.shell.events.save);

    tw.click(tw.targetPoint(.power).?);
    try testing.expect(st.power_connected);
    try testing.expect(tw.shell.events.power_on);
}

test "the SD card button offers to make a card, then the cards made, which go in the slot while the board is off" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.frame();

    // With no card images, the button offers to make one.
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "No SD Card").?));
    try testing.expect(tw.board.sd_manage_open);
    try testing.expect(tw.board.isSdCreateView());
    try testing.expect(tw.find(kete.Dialog) != null);
    // Nothing to make it from yet.
    try testing.expect(!tw.shell.canCreateCard());

    // Choosing the image is the window's (a file chooser).
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Choose Image…").?));
    try testing.expect(tw.shell.events.pick_image);

    // An image in memory is made into a card at once, and is in the slot.
    var img: [512]u8 = @splat(0);
    img[510] = 0x55;
    img[511] = 0xAA;
    tw.board.setPendingSdImageSlice("test.img", &img);
    tw.frame();
    // The button shows it, and it names the card.
    try testing.expect(TestWindow.findText(tw.ui.root.?, "test.img  ·  512 B") != null);
    try testing.expectEqualStrings("test", tw.board.newCardName());
    try testing.expect(tw.shell.canCreateCard());
    tw.shell.createCard();
    tw.frame();
    try testing.expect(!tw.board.sd_manage_open);
    try testing.expectEqualStrings("test", tw.board.activeSdCardName());
    try testing.expect(tw.shell.events.sd_chosen);
    try testing.expect(tw.status.sd_connected);
    // The slot does nothing pressed: there is no taking the card out.
    try testing.expect(tw.targetPoint(.power) != null);

    // The button now offers the cards in a menu, and the dialog.
    _ = try tw.board.addNamedSdCardFromSlice("other", "other.img", .gb_4, &img);
    tw.board.selected_sd_card_idx = 0;
    tw.frame();
    tw.click(TestWindow.centre(tw.find(kete.DropdownMenu).?));
    try testing.expect(tw.ui.menu != null);
    var label_buf: [32]u8 = undefined;
    const label = try std.fmt.bufPrint(&label_buf, "other ({s})", .{board_state.SdCardSize.gb_4.label()});
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.menu_root.?, label).?));
    try testing.expectEqualStrings("other", tw.board.activeSdCardName());
    try testing.expect(tw.status.sd_connected);

    // Not while the board is on: neither another card, nor taking away the one in the slot.
    tw.status.power_connected = true;
    tw.shell.selectSdCard(0);
    tw.shell.deleteSdCard(1);
    try testing.expectEqualStrings("other", tw.board.activeSdCardName());
    try testing.expectEqual(@as(usize, 2), tw.board.sd_cards.items.len);
    tw.status.power_connected = false;
    tw.shell.deleteSdCard(1);
    try testing.expectEqualStrings("test", tw.board.activeSdCardName());
    tw.shell.deleteSdCard(0);
    try testing.expect(!tw.status.sd_connected);
}

test "the settings set which board it is, its identity while it's off, and its network" {
    // Tall enough for all of them above the display.
    const tw = try TestWindow.create(1280, 1700);
    defer tw.destroy();
    tw.frame();
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Settings").?));
    try testing.expect(tw.shell.settings_open);

    // The serial number, typed (keeping only hex digits).
    var fields: std.ArrayList(*WidgetNode) = .empty;
    defer fields.deinit(testing.allocator);
    try findAll(tw.ui.root.?, kete.TextField, &fields);
    try testing.expectEqual(@as(usize, 2), fields.items.len);
    tw.click(TestWindow.centre(fields.items[0]));
    pressKey(tw, .end, 1);
    pressKey(tw, .backspace, 16);
    typeText(tw, "12x34");
    try testing.expectEqualStrings("1234", tw.board.serialText());
    try testing.expectEqual(@as(u64, 0x1234), tw.status.serial_u64);
    try testing.expect(tw.shell.events.save);

    // Another board: a new identity, and its own settings (Wi-Fi).
    const serial = tw.status.serial_u64;
    tw.shell.selectBoard(std.mem.indexOfScalar(BoardModel, &BoardModel.all, .pi_zero_w).?);
    tw.frame();
    try testing.expectEqual(BoardModel.pi_zero_w, tw.status.board_model);
    try testing.expect(tw.shell.events.board_changed);
    try testing.expect(tw.status.serial_u64 != serial);
    fields.clearRetainingCapacity();
    try findAll(tw.ui.root.?, kete.TextField, &fields);
    try testing.expectEqual(@as(usize, 4), fields.items.len);

    // While it runs, its identity can't change; the network's can.
    tw.status.power_connected = true;
    tw.frame();
    fields.clearRetainingCapacity();
    try findAll(tw.ui.root.?, kete.TextField, &fields);
    try testing.expect(!fields.items[0].widget.as(kete.TextField).?.enabled);
    const password = fields.items[3];
    try testing.expect(password.widget.as(kete.TextField).?.enabled);
    tw.click(TestWindow.centre(password));
    pressKey(tw, .end, 1);
    pressKey(tw, .backspace, 9);
    typeText(tw, "secret!!");
    try testing.expectEqualStrings("secret!!", tw.board.wifiPassword());

    // DHCP's switch.
    tw.click(TestWindow.centre(tw.find(kete.Switch).?));
    try testing.expect(!tw.status.dhcp_enabled);
}

test "the settings scroll in a sheet that doesn't fit" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pi_zero_w;
    tw.shell.settings_open = true;
    tw.frame();
    const sheet = tw.find(Sheet).?;
    const scroll = tw.find(kete.ScrollView).?;
    const st = scroll.state(kete.ScrollView.State);
    try testing.expect(st.content > st.viewport);
    try testing.expectEqual(@as(f32, @floatFromInt(tw.height - title_bar_height)), sheet.size.h);

    // The wheel over it scrolls it, down to the DHCP switch.
    tw.ui.pointerScroll(TestWindow.centre(sheet), 0, 2000);
    tw.frame();
    try testing.expectEqual(st.maxOffset(), st.offset);
    const sw = tw.find(kete.Switch).?;
    try testing.expect(sw.position()[1] + sw.size.h <= sheet.position()[1] + sheet.size.h);
}

test "a Pico's CPU has a tab once its temperature sensor is on, which sets its temperature" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.status.power_connected = true;
    tw.shell.setSerialAvailable(.{ true, false, false, false, false, false, false });
    tw.frame();
    try testing.expectEqualDeep(@as([]const []const u8, &.{"UART0"}), tw.find(timeline.SmallPills).?.widget.as(timeline.SmallPills).?.labels);
    tw.shell.cpu_available = true;
    tw.frame();
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "UART0", "CPU" }), tw.find(timeline.SmallPills).?.widget.as(timeline.SmallPills).?.labels);
    tw.shell.showAvailable(1);
    tw.frame();
    try testing.expect(tw.shell.shownTab().? == .cpu);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "42 °C") != null);
    // (706 mV at 27°C, 1.721 mV less each degree warmer)
    try testing.expect(TestWindow.findText(tw.ui.root.?, "0.680 V") != null);
    tw.shell.setCpuTemperature(60);
    tw.frame();
    try testing.expectEqual(@as(u8, 60), tw.board.effectiveCpuTemperature(tw.status));
    try testing.expect(TestWindow.findText(tw.ui.root.?, "60 °C") != null);
    // The sensor off, it goes, and a port's is shown
    tw.shell.cpu_available = false;
    tw.shell.setSerialAvailable(.{ true, false, false, false, false, false, false });
    try testing.expectEqual(Shell.Tab{ .port = .uart0 }, tw.shell.shownTab().?);
}

test "a boot error shows at the bottom of the window until dismissed" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.board.showBootErrorSnackbar(error.KernelNotFound);
    tw.frame();
    const bar = tw.find(kete.Snackbar).?;
    _ = bar;
    var buttons: std.ArrayList(*WidgetNode) = .empty;
    defer buttons.deinit(testing.allocator);
    try findAll(tw.ui.root.?, kete.IconButton, &buttons);
    // The snackbar's dismiss button is the last.
    tw.click(TestWindow.centre(buttons.items[buttons.items.len - 1]));
    try testing.expect(!tw.board.hasSnackbar());
}

test "the window is drawn" {
    for ([_][2]u32{ .{ 1280, 1100 }, .{ 1280, 764 }, .{ 400, 300 } }) |size| {
        const tw = try TestWindow.create(size[0], size[1]);
        defer tw.destroy();
        tw.shell.settings_open = true;
        tw.status.board_model = .pi_3_b_plus;
        tw.board.showBootErrorSnackbar(error.KernelNotFound);
        tw.frame();
        const px = try tw.pixels();
        defer testing.allocator.free(px);
        // The title bar's colour, behind its title.
        const t = tw.ui.theme;
        try testing.expectEqual(Color.fromKete(t.surface_container).toArgb(), px[4 * size[0] + 4]);
    }
}

test "a long list of cards scrolls in their menu, with Manage Cards in view below" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    var img: [512]u8 = @splat(0);
    img[510] = 0x55;
    img[511] = 0xAA;
    for (0..40) |_| _ = try tw.board.addSdCardFromSlice("card.img", .gb_4, &img);
    tw.frame();
    tw.click(TestWindow.centre(tw.find(kete.DropdownMenu).?));
    const menu = tw.ui.menu_root.?;
    try testing.expect(menu.position()[1] + menu.size.h <= @as(f32, @floatFromInt(tw.height)));
    const manage = TestWindow.findText(menu, "Manage Cards…").?;
    try testing.expect(manage.position()[1] + manage.size.h <= menu.position()[1] + menu.size.h);
    const st = TestWindow.findIn(menu, kete.ScrollView).?.state(kete.ScrollView.State);
    try testing.expect(st.content > st.viewport);
}

test "a long list of cards scrolls in their dialog, which fits the window" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    var img: [512]u8 = @splat(0);
    img[510] = 0x55;
    img[511] = 0xAA;
    for (0..40) |_| _ = try tw.board.addSdCardFromSlice("card.img", .gb_4, &img);
    tw.shell.openSdManager();
    tw.frame();

    // The window needn't grow for it.
    const root = tw.ui.root.?;
    try testing.expect(root.minSize(.{}).h < @as(f32, @floatFromInt(tw.height)));
    // The New Card button is in it, and in view.
    const new_card = TestWindow.findText(root, "New Card…").?;
    try testing.expect(new_card.position()[1] + new_card.size.h <= @as(f32, @floatFromInt(tw.height)));
    // The dialog's list is the last scroll view (the sheet's is under it).
    var scrolls: std.ArrayList(*WidgetNode) = .empty;
    defer scrolls.deinit(testing.allocator);
    try findAll(root, kete.ScrollView, &scrolls);
    const list = scrolls.items[scrolls.items.len - 1].state(kete.ScrollView.State);
    try testing.expect(list.content > list.viewport);
}

test "long file names are shortened in the middle" {
    var buf: [max_file_name + 4]u8 = undefined;
    try testing.expectEqualStrings("raspios.img", shortName(&buf, "raspios.img"));
    try testing.expectEqualStrings("2025-05-13-raspios…-bookworm-lite.img", shortName(&buf, "2025-05-13-raspios-bookworm-arm64-bookworm-lite.img"));
}

/// The labels of the tabs there are.
fn tabLabels(tw: *TestWindow, buf: *[Shell.max_tabs][]const u8) []const []const u8 {
    tw.frame();
    const pills = tw.find(timeline.SmallPills).?.widget.as(timeline.SmallPills).?;
    for (pills.labels, 0..) |l, i| buf[i] = l;
    return buf[0..pills.labels.len];
}

test "a Raspberry Pi's tabs: its displays (the Touch Display's once plugged in), and its pins" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    tw.frame();
    // No buttons in the title bar for them
    try testing.expect(tw.find(kete.PillBar) == null);
    var buf: [Shell.max_tabs][]const u8 = undefined;
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI", "GPIO" }), tabLabels(tw, &buf));
    try testing.expectEqual(Shell.Tab{ .display = .hdmi }, tw.shell.shownTab().?);

    tw.click(tw.targetPoint(.dsi).?);
    try testing.expect(tw.status.dsi_connected);
    try testing.expectEqual(board_state.DisplayOutput.hdmi, tw.status.shownDisplay());
    try testing.expectEqual(@as(f32, 1280), tw.shell.display_rect.w);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI", "DSI", "GPIO" }), tabLabels(tw, &buf));

    // DSI's tab shows the Touch Display, the display taking its size
    tw.shell.showAvailable(1);
    tw.frame();
    try testing.expectEqual(board_state.DisplayOutput.dsi, tw.status.shownDisplay());
    try testing.expectEqual(@as(f32, 800), tw.shell.display_rect.w);
    try testing.expectEqual(@as(f32, 480), tw.shell.display_rect.h);

    // HDMI out: the Touch Display alone
    tw.click(tw.targetPoint(.hdmi).?);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "DSI", "GPIO" }), tabLabels(tw, &buf));
    try testing.expectEqual(board_state.DisplayOutput.dsi, tw.status.shownDisplay());

    // The pins' tab: their timeline, in place of the display
    tw.shell.showAvailable(1);
    tw.frame();
    try testing.expectEqual(Shell.Tab.pins, tw.shell.shownTab().?);
    try testing.expect(tw.find(DisplayArea) == null);

    // A Zero has no display connector: HDMI is shown, whatever was plugged in
    tw.status.board_model = .pi_zero_2_w;
    try testing.expectEqual(board_state.DisplayOutput.hdmi, tw.status.shownDisplay());
}

test "a Pi 4's two HDMI sockets plug in one at a time" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.status.board_model = .pi_4_b;
    tw.frame();
    var buf: [Shell.max_tabs][]const u8 = undefined;

    // One cable to start with, and a board with two sockets numbers them
    try testing.expect(tw.status.hdmi_connected);
    try testing.expect(!tw.status.hdmi1_connected);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI0", "GPIO" }), tabLabels(tw, &buf));

    // The second socket is a cable of its own and leaves the first where it is
    tw.click(tw.targetPoint(.hdmi1).?);
    try testing.expect(tw.status.hdmi_connected);
    try testing.expect(tw.status.hdmi1_connected);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI0", "HDMI1", "GPIO" }), tabLabels(tw, &buf));

    // Pulling the first out leaves the second in, and takes the first's tab with it: a socket
    // has a tab while its cable is in it, whichever socket it is
    tw.click(tw.targetPoint(.hdmi).?);
    try testing.expect(!tw.status.hdmi_connected);
    try testing.expect(tw.status.hdmi1_connected);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI1", "GPIO" }), tabLabels(tw, &buf));

    // With the first socket's tab gone, the second's is what is shown: what a picture is labelled
    // has to be the socket it came out of, and there is no being on a tab that is not there
    try testing.expectEqual(Shell.Tab{ .display = .hdmi1 }, tw.shell.shownTab().?);

    // Nothing is behind the second one yet, so its tab shows no picture
    tw.shell.showAvailable(0);
    tw.frame();
    try testing.expectEqual(board_state.DisplayOutput.hdmi1, tw.status.shownDisplay());
    try testing.expect(!tw.status.display_active);

    // And with both out there is no display tab at all, so the pins' is what the board shows
    tw.click(tw.targetPoint(.hdmi1).?);
    try testing.expect(!tw.status.hdmi1_connected);
    try testing.expectEqualDeep(@as([]const []const u8, &.{"GPIO"}), tabLabels(tw, &buf));
    try testing.expectEqual(Shell.Tab.pins, tw.shell.shownTab().?);
}

test "a Raspberry Pi's UART has a tab once it is used, its console taking the keyboard" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    const hid = try testing.allocator.create(UsbHidComposite);
    defer testing.allocator.destroy(hid);
    hid.* = .{};
    tw.shell.hid = hid;
    tw.status.board_model = .pi_3_b_plus;
    tw.shell.sheet_open = false;
    tw.frame();
    // Its display has the keyboard
    tw.ui.key(.{ .key = .a, .pressed = true, .char = 'a' });
    try testing.expect(hid.kbd_state[2] != 0);
    tw.ui.key(.{ .key = .a, .pressed = false });

    // UART0 printed: its tab, between the display's and the pins'
    tw.shell.setSerialAvailable(.{ true, false, false, false, false, false, false });
    tw.shell.serialPrinted(.uart0, "login: ");
    var buf: [Shell.max_tabs][]const u8 = undefined;
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI", "UART0", "GPIO" }), tabLabels(tw, &buf));
    // Still the display shown, until its tab is chosen
    try testing.expectEqual(Shell.Tab{ .display = .hdmi }, tw.shell.shownTab().?);
    tw.shell.showAvailable(1);
    tw.frame();
    try testing.expectEqual(Shell.Tab{ .port = .uart0 }, tw.shell.shownTab().?);
    try testing.expect(tw.find(ConsoleArea) != null);
    typeText(tw, "pi");
    try testing.expectEqualSlices(u8, &@as([8]u8, @splat(0)), &hid.kbd_state);
    var in: [16]u8 = undefined;
    try testing.expectEqualStrings("pi", tw.shell.serials[@backingInt(SerialPort.uart0)].takeInput(&in));

    // Gone (the board off): the display again
    tw.shell.setSerialAvailable(@splat(false));
    tw.frame();
    try testing.expectEqual(Shell.Tab{ .display = .hdmi }, tw.shell.shownTab().?);
}

test "a Raspberry Pi's tabs run picture, console, pins, then the buses" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    tw.shell.sheet_open = false;
    // Everything at once: both UARTs talking and both I2C buses driven
    tw.shell.setSerialAvailable(.{ true, true, false, false, false, true, true });
    var buf: [Shell.max_tabs][]const u8 = undefined;
    try testing.expectEqualDeep(
        @as([]const []const u8, &.{ "HDMI", "UART0", "UART1", "GPIO", "I2C0", "I2C1" }),
        tabLabels(tw, &buf),
    );
    // What a board says comes before what it is wired to, whichever of them there are
    tw.shell.setSerialAvailable(.{ false, false, false, false, false, false, true });
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI", "GPIO", "I2C1" }), tabLabels(tw, &buf));
    tw.shell.setSerialAvailable(.{ false, true, false, false, false, false, false });
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "HDMI", "UART1", "GPIO" }), tabLabels(tw, &buf));
}

test "a Pico's tabs are its ports' in the ports' own order, having no pins of its own to show" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.status.power_connected = true;
    // A microcontroller's window draws its board rather than a pins tab, so nothing divides its
    // consoles from its buses and they stay in one run
    tw.shell.setSerialAvailable(.{ true, false, true, false, false, false, true });
    var buf: [Shell.max_tabs][]const u8 = undefined;
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "UART0", "USB", "I2C1" }), tabLabels(tw, &buf));
}

test "the pointer on the Touch Display's picture touches it" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    var touch: TouchDisplay = .{};
    tw.shell.touch = &touch;
    tw.status.board_model = .pi_3_b_plus;
    tw.status.hdmi_connected = false;
    tw.status.dsi_connected = true;
    tw.status.display_active = true;
    tw.shell.sheet_open = false;
    tw.frame();
    const dr = tw.shell.display_rect;
    const area = tw.find(DisplayArea).?.position();
    const at: Point = .{ area[0] + dr.x + dr.w / 4, area[1] + dr.y + dr.h / 2 };
    tw.ui.pointerMotion(at);
    tw.ui.pointerButton(at, .left, true);
    try testing.expect(touch.touching);
    try testing.expectEqual(@as(u16, 200), touch.touch_x);
    try testing.expectEqual(@as(u16, 240), touch.touch_y);
    tw.ui.pointerButton(at, .left, false);
    try testing.expect(!touch.touching);
    try testing.expect(touch.lift_pending);
}

test "the board's connectors say what they are" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    tw.frame();
    const cases = [_]struct { InteractiveTarget, []const u8 }{
        .{ .hdmi, "HDMI" },
        .{ .ethernet, "Ethernet" },
        .{ .dsi, "Display (DSI)" },
    };
    for (cases) |case| {
        const p = tw.targetPoint(case[0]).?;
        tw.ui.pointerMotion(p);
        tw.settle();
        const bubble = tw.ui.tooltip_root orelse return error.NoTooltip;
        try testing.expect(TestWindow.findText(bubble, case[1]) != null);
    }
    // Over nothing, none
    tw.ui.pointerMotion(.{ 2, 400 });
    tw.settle();
    try testing.expect(tw.ui.tooltip_root == null);
}

test "a Pico 2 is drawn, with its serial number and no MAC address" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.shell.settings_open = true;
    tw.status.board_model = .pico_2;
    tw.frame();
    const root = tw.ui.root.?;
    // Its serial number (its unique ID), and no MAC addresses or network
    try testing.expect(TestWindow.findText(root, "Serial Number") != null);
    try testing.expect(TestWindow.findText(root, "Wireless MAC") == null);
    try testing.expect(TestWindow.findText(root, "Ethernet MAC") == null);
    try testing.expect(TestWindow.findText(root, "DHCP Server") == null);
    // Its USB socket is where its power goes in
    try testing.expect(tw.targetPoint(.power) != null);
    try testing.expect(TestWindow.findText(root, "No SD Card") == null);

    // A Pico 2 W has its Wi-Fi MAC address too
    tw.status.board_model = .pico_2_w;
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Wireless MAC") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Ethernet MAC") == null);
}

test "a Pico's firmware is chosen in a menu left of Settings, from the firmware for its chip, and managed as SD cards are" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.frame();
    // With none, the dialog to load some
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "No Firmware").?));
    try testing.expect(tw.shell.firmware_manage_open);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Add Firmware…").?));
    try testing.expect(tw.shell.events.pick_firmware);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Done").?));
    try testing.expect(!tw.shell.firmware_manage_open);

    try tw.board.addFirmware(.rp2350, "blink");
    try tw.board.addFirmware(.rp2350, "hello");
    try tw.board.addFirmware(.rp2040, "blink_rp2040");
    tw.frame();
    // A menu of the firmware for its chip, and the dialog
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "No Firmware").?));
    try testing.expect(tw.ui.menu != null);
    try testing.expect(TestWindow.findText(tw.ui.menu_root.?, "blink_rp2040") == null);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.menu_root.?, "hello").?));
    try testing.expectEqualStrings("hello", tw.board.firmwareName(.pico_2).?);
    try testing.expect(tw.board.firmwareName(.pico) == null);
    tw.frame();
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "hello").?));
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.menu_root.?, "Manage Firmware…").?));
    try testing.expect(tw.shell.firmware_manage_open);
    // Renamed in it
    tw.shell.renameFirmware(2); // (by name: blink, blink_rp2040, hello)
    tw.shell.setFirmwareRenameName("hi");
    tw.shell.commitFirmwareRename();
    try testing.expectEqualStrings("hi", tw.board.firmwareName(.pico_2).?);
    tw.shell.closeFirmwareManager();

    // Not while it is powered
    tw.status.power_connected = true;
    tw.frame();
    tw.shell.selectFirmware(0);
    tw.shell.deleteFirmware(0);
    try testing.expectEqualStrings("hi", tw.board.firmwareName(.pico_2).?);
    try testing.expectEqual(@as(usize, 3), tw.board.firmwares.items.len);
    tw.status.power_connected = false;
    tw.shell.deleteFirmware(2); // (blink, blink_rp2040, hi)
    try testing.expect(tw.board.firmwareName(.pico_2) == null);

    // A Raspberry Pi has none
    tw.status.board_model = .pi_3_b_plus;
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "No Firmware") == null);
}

test "a Pico 2's serial console shows what it printed, and what is typed goes to it" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.shell.sheet_open = false;
    tw.frame();
    // With no ports set up, it has no choice of them
    try testing.expect(tw.find(timeline.SmallPills) == null);
    // Tabs for the ports set up (UART0, and USB once opened), not UART1; it shows the first to
    // print
    tw.shell.setSerialAvailable(.{ true, false, true, false, false, false, false });
    tw.shell.serialPrinted(.usb, "Hello, world!\r\n");
    tw.frame();
    try testing.expectEqual(SerialPort.usb, tw.shell.serial_port);
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "UART0", "USB" }), tw.find(timeline.SmallPills).?.widget.as(timeline.SmallPills).?.labels);
    // USB closed, it shows UART0
    tw.shell.setSerialAvailable(.{ true, false, false, false, false, false, false });
    try testing.expectEqual(SerialPort.uart0, tw.shell.serial_port);
    tw.shell.setSerialAvailable(.{ true, true, true, true, false, true, false });
    tw.shell.serial_port = .usb;
    tw.frame();
    // The console's dark panel is drawn
    const px = try tw.pixels();
    defer testing.allocator.free(px);
    try testing.expect(std.mem.indexOfScalar(u32, px, 0xff0c0c0c) != null);

    // Its pill chooses the port (UART0, UART1, USB, SPI0, I2C0): what is typed goes to it, and
    // it keeps each port's apart
    const pills = tw.find(timeline.SmallPills).?;
    try testing.expectEqual(@as(usize, 5), pills.widget.as(timeline.SmallPills).?.labels.len);
    // (Where choice `k` of the pill is, as it is drawn: each is as wide as its own label needs)
    const pill = struct {
        fn at(n: *WidgetNode, k: usize) Point {
            const w = n.widget.as(timeline.SmallPills).?;
            const r = timeline.SmallPills.segmentOf(w.metrics, w.font, w.labels, 0, 0, k);
            const o = n.position();
            const from: f32 = if (w.scroll) |sc| -sc.offset else 0;
            return .{ o[0] + from + r.x + r.w / 2, o[1] + r.y + r.h / 2 };
        }
    }.at;
    tw.click(pill(pills, 1));
    try testing.expectEqual(SerialPort.uart1, tw.shell.serial_port);
    tw.shell.serialPrinted(.uart0, "on UART0\r\n");
    try testing.expectEqual(SerialPort.uart1, tw.shell.serial_port);
    try testing.expectEqual(@as(usize, 0), tw.shell.serial().len);
    typeText(tw, "hi");
    pressKey(tw, .enter, 1);
    var buf: [16]u8 = undefined;
    try testing.expectEqualStrings("hi\r", tw.shell.serials[@backingInt(SerialPort.uart1)].takeInput(&buf));
    try testing.expectEqual(@as(usize, 0), tw.shell.serials[@backingInt(SerialPort.usb)].input_len);

    // An SPI's or I2C's shows what it sent and got back: nothing is typed to it
    tw.click(pill(tw.find(timeline.SmallPills).?, 3));
    try testing.expectEqual(SerialPort.spi0, tw.shell.serial_port);
    typeText(tw, "x");
    try testing.expectEqual(@as(usize, 0), tw.shell.serial().input_len);
    tw.click(pill(tw.find(timeline.SmallPills).?, 4));
    try testing.expectEqual(SerialPort.i2c0, tw.shell.serial_port);
    typeText(tw, "x");
    try testing.expectEqual(@as(usize, 0), tw.shell.serial().input_len);
}

test {
    _ = @import("serial_console.zig");
    _ = @import("timeline.zig");
    _ = @import("signal_trace.zig");
}

test "a Pico's pin set up for the ADC is shown as its input, with a slider that sets its voltage" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico;
    tw.shell.sheet_open = false;
    const trace = try testing.allocator.create(SignalTrace);
    defer testing.allocator.destroy(trace);
    trace.* = .{};
    trace.roles[26] = .{ .bus = .adc, .line = 0 };
    trace.record(.{ .at_us = 1000, .analog_mv = .{ 1200, SignalTrace.Change.no_mv, SignalTrace.Change.no_mv, SignalTrace.Change.no_mv } });
    trace.now_us = 2_000_000;
    tw.shell.trace = trace;
    tw.shell.trace_active = true;
    tw.frame();
    const tl = TestWindow.findIn(tw.ui.root.?, timeline.Timeline).?;
    const view = tl.widget.as(timeline.Timeline).?;
    const tl_at = tl.position();

    // Active, though it doesn't change: it may be set from here
    try testing.expectEqual(@as(u64, 1 << 26), view.shown());
    var buf: [16]u8 = undefined;
    try testing.expectEqualStrings("ADC0", trace.roles[26].name(&buf));
    const r = view.slider(tl, 0).?;
    try testing.expect(view.slider(tl, 1) == null);

    // At first, 0 V
    try testing.expectEqual(@as(u16, 0), tw.shell.pin_drive.analog_mv[0]);
    // Pressed halfway along: 1.65 V; dragged to its end: 3.3 V
    const mid: Point = .{ tl_at[0] + r.x + r.w / 2, tl_at[1] + r.y + r.h / 2 };
    tw.ui.pointerMotion(mid);
    tw.ui.pointerButton(mid, .left, true);
    try testing.expectEqual(@as(u16, 1650), tw.shell.pin_drive.analog_mv[0]);
    tw.ui.pointerMotion(.{ mid[0] + 500, mid[1] + 40 });
    try testing.expectEqual(@as(u16, 3300), tw.shell.pin_drive.analog_mv[0]);
    tw.ui.pointerButton(.{ mid[0] + 500, mid[1] + 40 }, .left, false);
    tw.ui.pointerMotion(mid);
    try testing.expectEqual(@as(u16, 3300), tw.shell.pin_drive.analog_mv[0]);
    // And back down to 0 V, at its start (it never floats)
    const start: Point = .{ tl_at[0] + r.x - 4, mid[1] };
    tw.ui.pointerMotion(start);
    tw.ui.pointerButton(start, .left, true);
    tw.ui.pointerButton(start, .left, false);
    try testing.expectEqual(@as(u16, 0), tw.shell.pin_drive.analog_mv[0]);

    // Off, what it did still shows (its pins still active, or set to show), but it can't be
    // set: there's no slider
    tw.shell.trace_active = false;
    tw.frame();
    const off = TestWindow.findIn(tw.ui.root.?, timeline.Timeline).?;
    const off_view = off.widget.as(timeline.Timeline).?;
    try testing.expect(!off_view.active);
    try testing.expectEqual(@as(u64, 1 << 26), off_view.shown());
    try testing.expect(off_view.slider(off, 0) == null);
    tw.ui.pointerMotion(mid);
    tw.ui.pointerButton(mid, .left, true);
    tw.ui.pointerButton(mid, .left, false);
    try testing.expectEqual(@as(u16, 0), tw.shell.pin_drive.analog_mv[0]);
}

test "a Pico 2's active pins are drawn on a timeline, or all of them, and those always shown, but not those hidden" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.shell.sheet_open = false;
    const trace = try testing.allocator.create(SignalTrace);
    defer testing.allocator.destroy(trace);
    trace.* = .{};
    // GP25 blinking every 250 ms, GP2 faster, and what was printed
    var at: u64 = 0;
    while (at < 3_000_000) : (at += 50_000) {
        const led: u64 = if ((at / 250_000) % 2 == 1) 1 << 25 else 0;
        const fast: u64 = if ((at / 50_000) % 2 == 1) 1 << 2 else 0;
        // GP15: an input, pulled up
        trace.record(.{ .at_us = at, .levels = led | fast | (1 << 15), .defined = (1 << 25) | (1 << 2) | (1 << 15), .outputs = (1 << 25) | (1 << 2), .inputs = 1 << 15 });
    }
    trace.now_us = 3_000_000;
    tw.shell.trace = trace;
    tw.shell.trace_active = true;
    tw.frame();
    const tl = TestWindow.findIn(tw.ui.root.?, timeline.Timeline).?;
    const view = tl.widget.as(timeline.Timeline).?;
    const tl_at = tl.position();

    // At first, the active pins: GP2, the LED, and GP15, an input (though it stays high)
    try testing.expectEqual(@as(u64, (1 << 2) | (1 << 15) | (1 << 25)), view.shown());
    try testing.expect(view.driveButton(tl, 15, false) != null);

    // Showing all: every pin on the header, and the LED; a pin's eye shows it always
    const all = timeline.Timeline.toggleRect(1);
    tw.click(.{ tl_at[0] + all.x + all.w / 2, tl_at[1] + all.y + all.h / 2 });
    tw.frame();
    try testing.expect(tw.shell.timeline_view.all);
    try testing.expectEqual(@as(u64, 0x1e7f_ffff), view.shown());
    // (GP15's row, scrolled to the top)
    try testing.expect(view.pinButton(tl, 26) == null); // past the bottom
    tw.shell.timeline_view.rows_y = 15 * 24;
    tw.frame();
    const pin15 = view.pinButton(tl, 15).?;
    tw.click(.{ tl_at[0] + pin15.x + pin15.w / 2, tl_at[1] + pin15.y + pin15.h / 2 });
    try testing.expectEqual(timeline.View.Shown.always, tw.shell.timeline_view.shownWhen(15));
    // And GP2's, pressed twice, hides it (though it is active)
    const pin2 = view.pinButton(tl, 2) orelse blk: {
        tw.shell.timeline_view.rows_y = 0;
        tw.frame();
        break :blk view.pinButton(tl, 2).?;
    };
    tw.click(.{ tl_at[0] + pin2.x + pin2.w / 2, tl_at[1] + pin2.y + pin2.h / 2 });
    tw.click(.{ tl_at[0] + pin2.x + pin2.w / 2, tl_at[1] + pin2.y + pin2.h / 2 });
    try testing.expectEqual(timeline.View.Shown.never, tw.shell.timeline_view.shownWhen(2));

    // The wheel scrolls down through the rows (and no further than the last)
    const over: Point = .{ tl_at[0] + 300, tl_at[1] + 100 };
    tw.ui.pointerMotion(over);
    tw.ui.pointerScroll(over, 0, 10_000);
    tw.frame();
    try testing.expectEqual(@as(f32, 27 * 24) - (tl.size.h - timeline.ruler_h), tw.shell.timeline_view.rows_y); // 26 pins and the LED
    tw.ui.pointerScroll(over, 0, -10_000);
    tw.frame();
    try testing.expectEqual(@as(f32, 0), tw.shell.timeline_view.rows_y);

    // Back to the active ones: GP15 shows too, always, and GP2 not, hidden; GP15's 0 button
    // drives it low, and pressed again lets it go; what is typed still goes to the console
    const active = timeline.Timeline.toggleRect(0);
    tw.click(.{ tl_at[0] + active.x + active.w / 2, tl_at[1] + active.y + active.h / 2 });
    try testing.expect(!tw.shell.timeline_view.all);
    tw.frame();
    try testing.expectEqual(@as(u64, (1 << 15) | (1 << 25)), view.shown());
    const zero = view.driveButton(tl, 15, false).?;
    const press: Point = .{ tl_at[0] + zero.x + zero.w / 2, tl_at[1] + zero.y + zero.h / 2 };
    tw.click(press);
    try testing.expect(tw.shell.pin_drive.drives(15, false));
    tw.click(press);
    try testing.expectEqual(@as(u64, 0), tw.shell.pin_drive.mask);
    typeText(tw, "x");
    var buf: [4]u8 = undefined;
    try testing.expectEqualStrings("x", tw.shell.serial().takeInput(&buf));

    // Long after, nothing changes: only the input is active (and always shown)
    trace.now_us = 100_000_000;
    try testing.expectEqual(@as(u64, 1 << 15), view.shown());
    // Its eye pressed once more hides it, input though it is
    tw.shell.timeline_view.cycle(15);
    try testing.expectEqual(@as(u64, 0), view.shown());
    // And once more, shown while active: an input, so it shows
    tw.shell.timeline_view.cycle(15);
    try testing.expectEqual(@as(u64, 1 << 15), view.shown());
}

test "a file that couldn't be chosen or read says why, with its details, until dismissed" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.board.showFileError("Couldn't open a.uf2", "FauxPi couldn't read the file you chose.", "Opening /run/user/1000/doc/4f8a/a.uf2: ENOENT (No such file or directory)");
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Couldn't open a.uf2") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Opening /run/user/1000/doc/4f8a/a.uf2: ENOENT (No such file or directory)") != null);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "OK").?));
    try testing.expect(tw.board.file_error == null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Couldn't open a.uf2") == null);
}

test "devices are attached to a Pico's buses while it is off, drawn by it with tabs, and changed or detached" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.frame();
    // Attached on I2C0, at its usual address; another at its other address
    for (0..2) |_| {
        tw.click(tw.devicePoint(device_drawing.add_index).?);
        try testing.expect(TestWindow.findText(tw.ui.root.?, "Add Device") != null);
        // (It opens with nothing picked: what it is comes first)
        tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
        tw.frame();
        tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Add").?));
    }
    try testing.expect(tw.shell.attach_form == null);
    try testing.expectEqual(@as(usize, 2), tw.board.devices(.rp2).len);
    try testing.expectEqual(BusId.i2c0, tw.board.devices(.rp2).items[0].bus);
    try testing.expectEqual(@as(u7, 0x76), tw.board.devices(.rp2).items[0].addr);
    try testing.expectEqual(@as(u7, 0x77), tw.board.devices(.rp2).items[1].addr);
    try testing.expect(tw.shell.events.save);
    // A third goes on the next bus with room: I2C1
    tw.shell.openAttach();
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
    try testing.expectEqual(BusId.i2c1, tw.shell.attach_form.?.bus);
    // Put on I2C0, it has no address left; on an SPI, it has none
    tw.shell.setAttachBus(0);
    var why: [64]u8 = undefined;
    try testing.expectEqualStrings("BMP280 1 is at 0x76 on I2C0", tw.shell.attachClash(&why).?);
    tw.shell.setAttachBus(2);
    try testing.expectEqual(BusId.spi0, tw.shell.attach_form.?.bus);
    try testing.expectEqual(@as(?u6, null), tw.shell.attach_form.?.cs);
    try testing.expect(tw.shell.attachClash(&why) == null);
    tw.shell.confirmAttach();
    // Another on SPI0 is selected by a GPIO (SPI0's own taken)
    tw.shell.openAttach();
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
    tw.shell.setAttachBus(2);
    try testing.expectEqual(@as(?u6, 20), tw.shell.attach_form.?.cs);
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Chip Select") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "GP20") != null);
    tw.shell.setAttachCs(0);
    try testing.expectEqualStrings("BMP280 3 is on SPI0's chip select", tw.shell.attachClash(&why).?);
    tw.shell.cancelAttach();
    // Each has a tab, by its name
    tw.frame();
    try testing.expectEqualDeep(@as([]const []const u8, &.{ "BMP280 1", "BMP280 2", "BMP280 3" }), tw.find(timeline.SmallPills).?.widget.as(timeline.SmallPills).?.labels);

    // Pressing its box (while off) changes it, or detaches it
    tw.click(tw.devicePoint(1).?);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Change BMP280 2") != null);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Remove").?));
    try testing.expectEqual(@as(usize, 2), tw.board.devices(.rp2).len);
    try testing.expect(tw.shell.attach_form == null);

    // While it is on, none is attached or changed: pressing its box shows how it is attached,
    // and it is closed
    tw.status.power_connected = true;
    tw.frame();
    tw.shell.openAttach();
    try testing.expect(tw.shell.attach_form == null);
    // (And there is no box to add one with)
    try testing.expect(tw.devicePoint(device_drawing.add_index) == null);
    tw.click(tw.devicePoint(0).?);
    try testing.expect(tw.shell.attach_form != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "It can't be changed while the board is on") != null);
    tw.shell.setAttachBus(1);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Remove").?));
    tw.shell.confirmAttach();
    try testing.expect(tw.shell.attach_form != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Save") == null);
    tw.click(TestWindow.centre(TestWindow.findText(tw.ui.root.?, "Close").?));
    try testing.expect(tw.shell.attach_form == null);
    try testing.expectEqual(@as(usize, 2), tw.board.devices(.rp2).len);
    try testing.expectEqual(BusId.i2c0, tw.board.devices(.rp2).items[0].bus);
    // Its tab shows what can be set on it, and what it shows
    tw.shell.device_tab = 0;
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Inputs") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "25.0 °C") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Sleep") != null);

    // With the firmware not using its bus, it is warned of (saying why); wired to the pins it
    // has the bus on, it isn't
    const n = tw.find(BoardDiagram).?;
    const d: BoardDiagram = .{ .shell = &tw.shell };
    const at = n.position();
    const p = tw.devicePoint(0).?;
    try testing.expect(tw.shell.deviceWarned(0));
    try testing.expectEqualStrings("The firmware hasn't set up I2C0", d.tipAt(n, .{ p[0] - at[0], p[1] - at[1] }).?.text);
    tw.shell.bus_pins_used[@backingInt(BusId.i2c0)] = 0x30;
    try testing.expect(!tw.shell.deviceWarned(0));
    // (Its box moved over them)
    const q = tw.devicePoint(0).?;
    try testing.expect(q[0] != p[0]);
    try testing.expectEqualStrings("Show how it is attached", d.tipAt(n, .{ q[0] - at[0], q[1] - at[1] }).?.text);
    // One selected by a GPIO the firmware doesn't drive is warned of
    tw.board.devices(.rp2).items[1].cs = 20;
    tw.shell.bus_pins_used[@backingInt(BusId.spi0)] = 0xf0000;
    var warn_buf: [64]u8 = undefined;
    try testing.expectEqualStrings("The firmware doesn't drive GP20", tw.shell.deviceWarning(1, &warn_buf).?);
    tw.shell.pins_driven = 1 << 20;
    try testing.expect(!tw.shell.deviceWarned(1));
    // (Off, it isn't)
    tw.shell.bus_pins_used = @splat(0);
    tw.status.power_connected = false;
    try testing.expect(!tw.shell.deviceWarned(0));
}

test "the HDMI monitor's resolution is set in a Raspberry Pi's settings, while it is off" {
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.status.board_model = .pi_zero_2_w;
    tw.shell.settings_open = true;
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "HDMI Resolution") != null);
    tw.shell.setHdmiResolution(5);
    try testing.expectEqual(@as(u16, 1920), tw.status.hdmi_width);
    try testing.expectEqual(@as(u16, 1080), tw.status.hdmi_height);
    try testing.expectEqual([2]u16{ 1920, 1080 }, tw.board.hdmi_size);
    try testing.expect(tw.shell.events.hdmi_resized);
    // Not while it is on
    tw.status.power_connected = true;
    tw.shell.setHdmiResolution(0);
    try testing.expectEqual(@as(u16, 1920), tw.status.hdmi_width);
    // A Pico has no HDMI
    tw.status.power_connected = false;
    tw.status.board_model = .pico_2;
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "HDMI Resolution") == null);
}

test "a display device's tab shows its picture, as it changes" {
    const tw = try TestWindow.create(1000, 700);
    defer tw.destroy();
    tw.status.board_model = .pi_zero_2_w;
    tw.shell.sheet_open = false;
    tw.board.devices(.bcm283x).add(.init(.ssd1306, .i2c1, .{}));
    tw.shell.showAvailable(2);
    tw.frame();
    var pictures: std.ArrayList(*WidgetNode) = .empty;
    defer pictures.deinit(testing.allocator);
    try findAll(tw.ui.root.?, DevicePicture, &pictures);
    try testing.expectEqual(@as(usize, 1), pictures.items.len);
    try testing.expectEqual(@as(u32, 0xff080a0c), tw.shell.picture_pixels[0]);
    // Lit, its top left pixel (as Linux and the Pico SDK's example set it up)
    const m = &tw.board.devices(.bcm283x).slice()[0].model.ssd1306;
    m.on = true;
    m.seg_remap = true;
    m.com_flip = true;
    m.ram[0][0] = 1;
    m.gen +%= 1;
    tw.frame();
    try testing.expect(tw.shell.picture_pixels[0] != 0xff080a0c);
}

test "Bluetooth devices can be added where the board has a radio, and not where it hasn't" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();

    // A Pico has no Bluetooth of FauxPi's, so none of them is offered
    tw.status.board_model = .pico_2;
    var buf: [Shell.kind_count]pin_devices.Kind = undefined;
    for (tw.shell.attachableKinds(&buf)) |k| try testing.expect(!k.wireless());

    // Nor has a Raspberry Pi without wireless
    tw.status.board_model = .pi_1_b_plus;
    for (tw.shell.attachableKinds(&buf)) |k| try testing.expect(!k.wireless());

    // One with wireless has all four: a mouse and a keyboard, classic and LE
    tw.status.board_model = .pi_3_b_plus;
    var wireless: usize = 0;
    for (tw.shell.attachableKinds(&buf)) |k| {
        if (k.wireless()) wireless += 1;
    }
    try testing.expectEqual(@as(usize, 4), wireless);
}

/// Where device `k` is in the dialog's list, to pick it as the dropdown does.
fn kindRow(sh: *const Shell, k: pin_devices.Kind) !usize {
    var buf: [Shell.max_rows]Shell.Row = undefined;
    const rows = sh.attachableRows(&buf);
    for (rows, 0..) |r, i| {
        if (r == .device and r.device == k) return i;
    }
    return error.NoSuchDevice;
}

test "a Bluetooth device is added in range, with no wiring to set" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    tw.frame();

    tw.shell.openAttach();
    const idx = try kindRow(&tw.shell, .ble_keyboard);
    tw.shell.setAttachKind(idx);
    tw.frame();

    // Its radio, and nothing else to set: no address, no chip select, no pins
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Bluetooth LE Keyboard") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Address") == null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Chip Select") == null);
    tw.shell.confirmAttach();
    try testing.expectEqual(@as(usize, 1), tw.shell.attached().len);
    const d = &tw.shell.attached().slice()[0];
    try testing.expectEqual(pin_devices.BusId.bluetooth_le, d.bus);
    try testing.expectEqualStrings("Bluetooth LE Keyboard", d.kind().name());

    // The same one twice is not in range twice: it would be at the one address
    tw.shell.openAttach();
    tw.shell.setAttachKind(idx);
    var why: [64]u8 = undefined;
    try testing.expect(tw.shell.attachClash(&why) != null);
    tw.shell.cancelAttach();

    // The classic keyboard is a different device, and can be in range beside it
    tw.shell.openAttach();
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bt_keyboard));
    try testing.expect(tw.shell.attachClash(&why) == null);
    tw.shell.confirmAttach();
    try testing.expectEqual(@as(usize, 2), tw.shell.attached().len);
    try testing.expectEqual(pin_devices.BusId.bluetooth, tw.shell.attached().slice()[1].bus);
}

test "a Bluetooth device is warned of until the software turns the radio on" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    tw.shell.attached().add(.init(.bt_mouse, .bluetooth, .{}));
    var buf: [64]u8 = undefined;

    // Nothing to say while the board is off
    try testing.expect(tw.shell.deviceWarning(0, &buf) == null);
    tw.status.power_connected = true;
    try testing.expectEqualStrings("The software hasn't turned Bluetooth on", tw.shell.deviceWarning(0, &buf).?);
    tw.shell.bluetooth_up = true;
    try testing.expect(tw.shell.deviceWarning(0, &buf) == null);
}

test "the tabs are scrolled along where there are more of them than fit, and show whichever is picked" {
    const tw = try TestWindow.create(900, 700);
    defer tw.destroy();
    tw.status.board_model = .pi_zero_2_w;
    tw.shell.sheet_open = false;
    // A board with a device on everything it has: more tabs than fit across the window
    for ([_]pin_devices.Kind{ .ssd1306, .bmp280, .mcp9808, .ina219 }) |k| tw.board.devices(.bcm283x).add(.init(k, .i2c1, .{}));
    for ([_]pin_devices.Kind{ .bt_mouse, .ble_mouse, .bt_keyboard, .ble_keyboard }) |k| tw.board.devices(.bcm283x).add(.init(k, .bluetooth, .{}));
    tw.frame();
    const pills = tw.find(timeline.SmallPills) orelse return error.NoTabs;
    // Bigger than the ruler's own toggle, to be read at a glance
    try testing.expectEqual(timeline.SmallPills.Metrics.large.height, pills.size.h);
    try testing.expect(pills.widget.as(timeline.SmallPills).?.metrics.label_size > timeline.SmallPills.Metrics.small.label_size);

    // The wheel over them moves them along, and no further than their end
    try testing.expectEqual(@as(f32, 0), tw.shell.tab_scroll.offset);
    tw.ui.pointerScroll(TestWindow.centre(pills), 0, 60);
    tw.frame();
    try testing.expect(tw.shell.tab_scroll.offset > 0);
    tw.ui.pointerScroll(TestWindow.centre(pills), 0, 10_000);
    tw.frame();
    const end = tw.shell.tab_scroll.offset;
    tw.ui.pointerScroll(TestWindow.centre(pills), 0, 10_000);
    tw.frame();
    try testing.expectEqual(end, tw.shell.tab_scroll.offset);

    // Whichever tab is picked is brought into view, however it was left scrolled
    tw.shell.tab_scroll.offset = 0;
    // (Its displays' and its pins', then one a device: the last is the eighth device's)
    tw.shell.showAvailable(9);
    tw.frame();
    try testing.expect(tw.shell.tab_scroll.offset > 0);
    tw.shell.tab_scroll.offset = end;
    tw.shell.showAvailable(0);
    tw.frame();
    try testing.expectEqual(@as(f32, 0), tw.shell.tab_scroll.offset);
}

test "a Bluetooth device is found, and pairs, while its switch has its pairing button held" {
    const tw = try TestWindow.create(1000, 700);
    defer tw.destroy();
    tw.status.board_model = .pi_zero_2_w;
    tw.shell.sheet_open = false;
    tw.board.devices(.bcm283x).add(.init(.bt_keyboard, .bluetooth, .{}));
    const m = &tw.board.devices(.bcm283x).slice()[0].model.bt_keyboard;
    try testing.expect(m.pairing);
    // Its tab: a switch, which is where a real one's pairing button is
    tw.shell.showAvailable(2);
    tw.frame();
    const label = TestWindow.findText(tw.ui.root.?, "Pairing") orelse return error.NoSwitch;
    _ = label;
    const sw = tw.find(kete.Switch) orelse return error.NoSwitch;
    tw.click(TestWindow.centre(sw));
    try testing.expect(!m.pairing);
    tw.click(TestWindow.centre(sw));
    try testing.expect(m.pairing);
}

test "a Raspberry Pi is offered every device with a bus of its own, on the buses it has" {
    const tw = try TestWindow.create(1280, 764);
    defer tw.destroy();
    tw.status.board_model = .pi_3_b_plus;
    var buf: [Shell.kind_count]pin_devices.Kind = undefined;
    const kinds = tw.shell.attachableKinds(&buf);
    // Its I2C, SPI and UART devices are all there: far more than the handful on no other bus
    try testing.expect(kinds.len > 20);
    for ([_]pin_devices.Kind{ .bmp280, .mcp9808, .ssd1306, .lcd1602, .ssd1680, .neo6m, .bt_mouse }) |k| {
        try testing.expect(std.mem.indexOfScalar(pin_devices.Kind, kinds, k) != null);
    }
    // A device that is on nothing but the pins wants a Pico: a Pi drives them too coarsely
    for ([_]pin_devices.Kind{ .ws2812, .ds18b20, .dht, .seven_segment, .hub75, .dvi }) |k| {
        try testing.expect(std.mem.indexOfScalar(pin_devices.Kind, kinds, k) == null);
    }

    // One that can be bit-banged on the pins is offered its buses, and not the pins
    var bus_buf: [BusId.all.len]BusId = undefined;
    const buses = tw.shell.busesFor(.bmp280, &bus_buf);
    try testing.expect(std.mem.indexOfScalar(BusId, buses, .gpio) == null);
    try testing.expect(std.mem.indexOfScalar(BusId, buses, .i2c1) != null);
    try testing.expect(std.mem.indexOfScalar(BusId, buses, .spi0) != null);

    // And it goes on, as the dialog does it
    tw.shell.openAttach();
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
    tw.shell.confirmAttach();
    try testing.expectEqual(@as(usize, 1), tw.shell.attached().len);
    try testing.expectEqualStrings("BMP280", tw.shell.attached().slice()[0].kind().name());

    // A Pico is still offered the lot, pins and all
    tw.status.board_model = .pico_2;
    const pico_kinds = tw.shell.attachableKinds(&buf);
    try testing.expectEqual(Shell.kind_count - 4, pico_kinds.len); // (all but the Bluetooth four)
    try testing.expect(std.mem.indexOfScalar(BusId, tw.shell.busesFor(.bmp280, &bus_buf), .gpio) != null);
}

test "the Add Device dialog asks what the device is before how it is wired" {
    const tw = try TestWindow.create(1280, 800);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.frame();
    tw.shell.openAttach();
    tw.frame();

    // Nothing picked, so nothing to ask of it yet, and nothing to add
    try testing.expectEqual(@as(?pin_devices.Kind, null), tw.shell.attach_form.?.kind);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Device") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Bus") == null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Address") == null);
    tw.shell.confirmAttach();
    try testing.expectEqual(@as(usize, 0), tw.shell.attached().len);

    // Picked, and the rest of it follows: an I2C device is on a bus, at an address
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Bus") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Address") != null);
    tw.shell.confirmAttach();
    try testing.expectEqual(@as(usize, 1), tw.shell.attached().len);
    try testing.expectEqualStrings("BMP280", tw.shell.attached().slice()[0].kind().name());
}

test "the devices to attach are listed under the group each is in" {
    const tw = try TestWindow.create(1280, 800);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    var row_buf: [Shell.max_rows]Shell.Row = undefined;
    const rows = tw.shell.attachableRows(&row_buf);

    // Every device there is, each after the name of its group and under no other
    var kind_buf: [Shell.kind_count]pin_devices.Kind = undefined;
    const kinds = tw.shell.attachableKinds(&kind_buf);
    var devices: usize = 0;
    var groups: usize = 0;
    var group: ?pin_devices.Group = null;
    for (rows) |r| switch (r) {
        .group => |name| {
            groups += 1;
            group = for (pin_devices.Group.all) |g| {
                if (std.mem.eql(u8, g.label(), name)) break g;
            } else return error.NoSuchGroup;
        },
        .device => |k| {
            devices += 1;
            try testing.expectEqual(group.?, k.group());
        },
    };
    try testing.expectEqual(kinds.len, devices);
    try testing.expect(groups > 1 and groups <= pin_devices.Group.all.len);
    // The first row is a group's name: the list opens with one, not with a device
    try testing.expect(rows[0] == .group);
    // Picking a group's name picks nothing
    tw.shell.openAttach();
    tw.shell.setAttachKind(0);
    try testing.expectEqual(@as(?pin_devices.Kind, null), tw.shell.attach_form.?.kind);
}

test "more devices than fit across the board are scrolled along it, and the board stays as it was" {
    const tw = try TestWindow.create(1280, 800);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.frame();
    const bare = tw.find(BoardDiagram).?.widget.as(BoardDiagram).?.transform(tw.find(BoardDiagram).?.size);

    // A couple of devices fit: there is nothing to scroll, however far it is scrolled
    for ([_]pin_devices.Kind{ .led, .bmp280 }) |k| tw.board.devices(.rp2).add(.init(k, if (k == .bmp280) .i2c0 else .gpio, .{}));
    tw.frame();
    tw.shell.device_scroll = -4000;
    {
        const node = tw.find(BoardDiagram).?;
        try testing.expectEqual(@as(f32, 0), node.widget.as(BoardDiagram).?.scrolledLayout(node.size).by);
    }
    tw.shell.device_scroll = 0;

    for ([_]pin_devices.Kind{ .servo, .mcp9808, .ssd1306, .ws2812, .encoder, .dht }) |k| {
        tw.board.devices(.rp2).add(.init(k, switch (k) {
            .mcp9808, .ssd1306 => .i2c1,
            else => .gpio,
        }, .{}));
    }
    tw.frame();
    const node = tw.find(BoardDiagram).?;
    const diagram = node.widget.as(BoardDiagram).?;
    // The board is drawn no smaller for them
    const full = diagram.transform(node.size);
    try testing.expectEqual(bare.scale, full.scale);

    // They do not fit: the last of them is past the end, and scrolled along it comes into view
    const before = diagram.scrolledLayout(node.size);
    try testing.expectEqual(@as(f32, 0), before.by);
    const far = before.lay.placed()[before.lay.count - 1];
    try testing.expect(full.x + (far.rect.x + far.rect.w) * full.scale > node.size.w);
    // The one past the end is not there to be pressed until it is scrolled to
    try testing.expect(tw.devicePoint(far.index) == null);

    tw.shell.device_scroll = -4000;
    const after = diagram.scrolledLayout(node.size);
    try testing.expect(after.by < 0);
    const moved = after.lay.placed()[after.lay.count - 1].rect;
    try testing.expectApproxEqAbs(node.size.w, full.x + (moved.x + moved.w) * full.scale, 0.5);
    // What is pressed where follows them along
    tw.frame();
    try testing.expect(tw.devicePoint(far.index) != null);

    // The wheel over them is what scrolls them
    tw.shell.device_scroll = 0;
    tw.frame();
    const over = tw.devicePoint(before.lay.placed()[0].index).?;
    tw.ui.pointerScroll(over, 0, 10_000);
    tw.frame();
    try testing.expect(tw.shell.device_scroll < 0);
    tw.ui.pointerScroll(over, 0, -10_000);
    tw.frame();
    try testing.expectEqual(@as(f32, 0), tw.shell.device_scroll);
}

test "the Add Device dialog asks nothing that has only one answer" {
    const tw = try TestWindow.create(1280, 800);
    defer tw.destroy();
    tw.status.board_model = .pico_2;
    tw.frame();

    // A servo is on a pin and nothing else: no bus to pick, and its one pin is just "Pin"
    tw.shell.openAttach();
    tw.shell.setAttachKind(try kindRow(&tw.shell, .servo));
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Bus") == null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Pin") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Data Pin") == null);

    // A device of more than one bus, at more than one address, is asked both
    tw.shell.setAttachKind(try kindRow(&tw.shell, .bmp280));
    tw.frame();
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Bus") != null);
    try testing.expect(TestWindow.findText(tw.ui.root.?, "Address") != null);
    tw.shell.cancelAttach();

    // A Bluetooth keyboard has one radio to be on: there is nothing to ask but what it is
    const pi = try TestWindow.create(1280, 800);
    defer pi.destroy();
    pi.status.board_model = .pi_3_b_plus;
    pi.frame();
    pi.shell.openAttach();
    pi.shell.setAttachKind(try kindRow(&pi.shell, .ble_keyboard));
    pi.frame();
    try testing.expect(TestWindow.findText(pi.ui.root.?, "Bluetooth LE Keyboard") != null);
    try testing.expect(TestWindow.findText(pi.ui.root.?, "Bus") == null);
}

test "the console's text can be picked out with the pointer and copied" {
    // Without this there is no way to get an error message out of the boot log and into a bug
    // report: it is painted text, so a terminal's own selection is not there to fall back on.
    const tw = try TestWindow.create(1280, 1100);
    defer tw.destroy();
    tw.shell.sheet_open = false;
    tw.shell.setSerialAvailable(.{ true, false, false, false, false, false, false });
    // No new line at the end, so that the last line has text in it: dragging past the bottom
    // of one that is empty would land in the same place whether it went to the end or not
    tw.shell.serialPrinted(.uart0, "alpha\nbravo\ncharlie");
    tw.frame();
    tw.shell.showAvailable(1);
    tw.frame();
    try testing.expectEqual(Shell.Tab{ .port = .uart0 }, tw.shell.shownTab().?);
    const area = tw.find(ConsoleArea).?;
    const sc = tw.shell.serial();

    // Nothing picked out yet, so a copy would take the whole log
    try testing.expectEqual(@as(?[2]usize, null), sc.selection());

    // Drag from the start of the first line to three characters into the second
    const o = area.position();
    const x0 = o[0] + console_pad + console_inset;
    const y0 = o[1] + console_pad + console_inset;
    const to_x = x0 + canvas_mod.measure(&tw.shell.font, serial_text_size, "bra");
    tw.ui.pointerMotion(.{ x0, y0 + serial_line_h * 0.5 });
    tw.ui.pointerButton(.{ x0, y0 + serial_line_h * 0.5 }, .left, true);
    tw.ui.pointerMotion(.{ to_x, y0 + serial_line_h * 1.5 });
    tw.ui.pointerButton(.{ to_x, y0 + serial_line_h * 1.5 }, .left, false);
    tw.frame();
    try testing.expectEqualStrings("alpha\nbra", sc.selectedText());

    // Three quarters of the way across a character takes it: the gap picked is the nearer one,
    // not the one before whatever the pointer happens to be over
    const bra = canvas_mod.measure(&tw.shell.font, serial_text_size, "bra");
    const brav = canvas_mod.measure(&tw.shell.font, serial_text_size, "brav");
    const past_v = x0 + bra + (brav - bra) * 0.75;
    tw.ui.pointerMotion(.{ x0, y0 + serial_line_h * 0.5 });
    tw.ui.pointerButton(.{ x0, y0 + serial_line_h * 0.5 }, .left, true);
    tw.ui.pointerMotion(.{ past_v, y0 + serial_line_h * 1.5 });
    tw.ui.pointerButton(.{ past_v, y0 + serial_line_h * 1.5 }, .left, false);
    tw.frame();
    try testing.expectEqualStrings("alpha\nbrav", sc.selectedText());

    // And a quarter of the way across it does not: the character the pointer is barely into is
    // left out, rather than taken as soon as the pointer touches it
    const into_v = x0 + bra + (brav - bra) * 0.25;
    tw.ui.pointerMotion(.{ x0, y0 + serial_line_h * 0.5 });
    tw.ui.pointerButton(.{ x0, y0 + serial_line_h * 0.5 }, .left, true);
    tw.ui.pointerMotion(.{ into_v, y0 + serial_line_h * 1.5 });
    tw.ui.pointerButton(.{ into_v, y0 + serial_line_h * 1.5 }, .left, false);
    tw.frame();
    try testing.expectEqualStrings("alpha\nbra", sc.selectedText());

    // Dragging past the bottom takes to the end rather than stopping where the text does
    tw.ui.pointerMotion(.{ x0, y0 + serial_line_h * 0.5 });
    tw.ui.pointerButton(.{ x0, y0 + serial_line_h * 0.5 }, .left, true);
    tw.ui.pointerMotion(.{ x0 + 4000, y0 + serial_line_h * 40 });
    tw.ui.pointerButton(.{ x0 + 4000, y0 + serial_line_h * 40 }, .left, false);
    tw.frame();
    try testing.expectEqualStrings("alpha\nbravo\ncharlie", sc.selectedText());
}
