//! FauxPi's desktop window, made and drawn with kete (`window_ui.zig`): the
//! title bar, the HDMI output with the board sheet over or above it, and the
//! GPIO panel, with kete's own window buttons over the title bar's right end.
//! This keeps what they show (the board's settings and SD cards, and its
//! status), and acts on what they change.

const std = @import("std");
const builtin = @import("builtin");
const kete = @import("kete");
const portal = @import("portal.zig");
const mac_file_picker = @import("mac_file_picker.zig");
const UsbHidComposite = @import("../usb/hid.zig").UsbHidComposite;
const VirtualNetwork = @import("../usb/net.zig").VirtualNetwork;
const Gpio = @import("../bcm283x/gpio.zig").Gpio;
const TouchDisplay = @import("../devices/touch_display.zig").TouchDisplay;
const board_state = @import("../ui/board_state.zig");
const window_ui = @import("../ui/window_ui.zig");

/// The desktop's file chooser: AppKit's on macOS, the XDG desktop portal's elsewhere.
const FilePicker = if (builtin.os.tag == .macos) mac_file_picker.MacFilePicker else portal.PortalFilePicker;

pub const Window = struct {
    gpa: std.mem.Allocator,
    environ: std.process.Environ = .empty,
    app: *kete.App,
    kwin: *kete.App.Window,
    root: window_ui.Root,
    /// Wakes the window to be drawn again (`compositeUi`).
    waker: kete.Waker,

    /// Logical HDMI display size (e.g. 1280 x 720)
    display_width: u32,
    display_height: u32,

    /// 1x simulated HDMI framebuffer (`display_width * display_height`)
    hdmi_fb: []u32,
    /// The Touch Display's framebuffer (its panel's size)
    dsi_fb: []u32,

    closed: bool = false,
    ui_dirty: bool = true,
    power_reconnected: bool = false,
    sd_disconnected: bool = false,
    sd_reconnected: bool = false,
    sd_image_chosen: bool = false,

    picker: FilePicker = .{},

    hid: ?*UsbHidComposite = null,
    /// The Wi-Fi network, whose sockets wake event waits as Ethernet's do
    wifi_net: ?*VirtualNetwork = null,
    gpio: *Gpio,
    board: board_state.BoardState,
    status: board_state.SystemStatus = .{},
    shell: window_ui.Shell,

    pub fn create(
        gpa: std.mem.Allocator,
        io: std.Io,
        environ: std.process.Environ,
        /// The HDMI monitor's resolution, if not as set (the command line's `--hdmi-size`).
        hdmi_size: ?[2]u16,
        hid: *UsbHidComposite,
        gpio: *Gpio,
        touch: *TouchDisplay,
    ) !*Window {
        var board = try board_state.BoardState.init(gpa);
        errdefer board.deinit();

        const dsi_w: u32 = touch.model.width();
        const dsi_h: u32 = touch.model.height();
        const dsi_fb = try gpa.alloc(u32, @as(usize, dsi_w) * dsi_h);
        errdefer gpa.free(dsi_fb);
        @memset(dsi_fb, 0xFF000000);

        var status: board_state.SystemStatus = .{
            .serial_u64 = board.parsedSerial(),
            .mac_address = board.parsedMac(),
            .wifi_mac_address = board.parsedWifiMac(),
        };
        board.configureXdgStorage(environ, &status);
        if (hdmi_size) |sz| {
            status.hdmi_width = sz[0];
            status.hdmi_height = sz[1];
        }
        const display_width: u32 = status.hdmi_width;
        const display_height: u32 = status.hdmi_height;
        const hdmi_fb = try gpa.alloc(u32, @as(usize, display_width) * @as(usize, display_height));
        errdefer gpa.free(hdmi_fb);
        @memset(hdmi_fb, 0xFF101418);

        gpio.setExternalPin(46, !status.hdmi_connected);
        hid.setHubKind(status.board_model.hubKind());
        hid.hub_connected = status.usb_hub_connected;
        hid.keyboard_connected = status.usb_keyboard_connected;
        hid.mouse_connected = status.usb_mouse_connected;
        hid.ethernet_connected = status.ethernet_connected;
        hid.net.dhcp_enabled = status.dhcp_enabled;

        const width = display_width;
        // (And the tabs over the display)
        const height = display_height + window_ui.title_bar_height + window_ui.tabs_bar_height;

        const win = try gpa.create(Window);
        errdefer gpa.destroy(win);

        // The desktop file's ID, so the shell shows the window with FauxPi's name and icon
        const app = try kete.App.init(gpa, io, environ, .{
            .app_id = "io.github.fauxpi.Fauxpi",
            // Quit in the app's menu (on macOS), and Command-Q, as closing the window
            .on_quit_request = .{ .call = .of(win, quitRequested) },
        });
        errdefer app.deinit();

        win.* = .{
            .gpa = gpa,
            .environ = environ,
            .app = app,
            .kwin = undefined,
            .root = .{ .shell = &win.shell },
            .waker = app.waker(),
            .display_width = display_width,
            .display_height = display_height,
            .hdmi_fb = hdmi_fb,
            .dsi_fb = dsi_fb,
            .hid = hid,
            .gpio = gpio,
            .board = board,
            .status = status,
            .shell = undefined,
        };
        win.shell = try .init(
            &win.board,
            &win.status,
            gpio,
            .{ .width = display_width, .height = display_height, .fb = hdmi_fb },
            .{ .width = dsi_w, .height = dsi_h, .fb = dsi_fb },
        );
        win.shell.hid = hid;
        win.shell.touch = touch;
        win.useHdmiFb();
        win.shell.dsi.image = .init(win.dsi_fb, dsi_w, dsi_h);
        win.shell.dsi.image.?.nearest = true;
        win.kwin = try app.openWindow(.{
            .title = status.board_model.windowTitle(),
            .root = .of(&win.root),
            .size = .{ width, height },
            .min_size = .{ 320, window_ui.title_bar_height + 120 },
            // The title bar is the window's, with kete's buttons over it.
            .draw_in_title_bar = true,
            .clear_color = 0xFF101418,
            .on_close_request = .{ .call = .of(win, closeRequested) },
        });
        return win;
    }

    pub fn destroy(self: *Window) void {
        self.picker.close();
        self.board.saveSettings(self.status) catch {};
        self.app.deinit();
        self.board.deinit();
        self.gpa.free(self.hdmi_fb);
        self.gpa.free(self.dsi_fb);
        self.gpa.destroy(self);
    }

    fn closeRequested(self: *Window, _: *kete.App.Window) void {
        self.closed = true;
    }

    fn quitRequested(self: *Window) void {
        self.closed = true;
    }

    /// Returns the framebuffer of the display shown (HDMI's, or the Touch Display's).
    pub fn displayPixels(self: *Window) []u32 {
        return switch (self.status.shownDisplay()) {
            .hdmi => self.hdmi_fb,
            // Nothing renders into the second HDMI, so it is handed nowhere to render
            .hdmi1 => self.hdmi_fb[0..0],
            .dsi => self.dsi_fb,
        };
    }

    /// The shown display's framebuffer changed.
    pub fn notifyDisplayUpdated(self: *Window) void {
        const screen = self.shell.screen();
        screen.gen +%= 1;
        if (screen.gen == 0) screen.gen = 1;
        if (screen.image) |*img| img.changed();
    }

    /// Has the window drawn again (by `present`, or the next wait).
    pub fn compositeUi(self: *Window) void {
        self.ui_dirty = false;
        self.waker.wake();
    }

    pub fn present(self: *Window) !void {
        try self.pollEvents();
    }

    pub fn pollEvents(self: *Window) !void {
        try self.step(0);
    }

    pub fn waitEvents(self: *Window, timeout_ms: i32) !void {
        const timeout_us: ?u64 = if (timeout_ms < 0) null else @as(u64, @intCast(timeout_ms)) * 1000;
        return self.waitEventsUs(timeout_us);
    }

    /// Waits for input (or the window to be drawn) for up to `timeout_us`
    /// (or until there is some, if null), less while host sockets, the file
    /// picker or a card being made want looking at.
    pub fn waitEventsUs(self: *Window, timeout_us: ?u64) !void {
        var timeout = timeout_us orelse std.math.maxInt(u64) / 1000;
        if (self.ui_dirty or self.closed) timeout = 0;
        if (self.hid) |h| {
            if (h.hasPendingInterruptIn()) timeout = 0;
            if (h.isEthernetLinkUp() and h.net.hasHostSockets()) timeout = @min(timeout, 2_000);
        }
        if (self.wifi_net) |n| {
            if (n.hasHostSockets()) timeout = @min(timeout, 2_000);
        }
        if (self.picker.waiting()) timeout = @min(timeout, 10_000);
        if (self.board.isCreatingSdCard()) timeout = @min(timeout, 16_000);
        try self.step(timeout * std.time.ns_per_us);
    }

    fn step(self: *Window, timeout_ns: u64) !void {
        if (!try self.app.step(timeout_ns)) self.closed = true;
        self.picker.poll(self);
        self.pollAsyncSdCreation();
        self.takeEvents();
    }

    /// Acts on what the window's widgets changed.
    fn takeEvents(self: *Window) void {
        const ev = self.shell.events;
        self.shell.events = .{};
        if (ev.power_on) self.power_reconnected = true;
        if (ev.sd_in) self.sd_reconnected = true;
        if (ev.sd_out) self.sd_disconnected = true;
        if (ev.sd_chosen) self.sd_image_chosen = true;
        if (ev.pick_image) self.picker.open(self, self.environ, .sd_image);
        if (ev.pick_firmware) self.picker.open(self, self.environ, .firmware);
        if (ev.board_changed) self.kwin.setTitle(self.status.board_model.windowTitle());
        if (ev.hdmi_resized) self.resizeHdmi();
        if (ev.save) self.board.saveSettings(self.status) catch {};
    }

    /// The file chooser couldn't give a file: shows why (`title`, `text`), and the `details`
    /// (which go to stderr too).
    pub fn fileChooserFailed(self: *Window, title: []const u8, text: []const u8, details: []const u8) void {
        std.debug.print("fauxpi: {s}: {s}\n", .{ title, details });
        self.board.showFileError(title, text, details);
        self.compositeUi();
    }

    /// Whether the file chosen at `path` can be read; if not, shows why.
    fn chosenReadable(self: *Window, path: []const u8) bool {
        var e_buf: [64]u8 = undefined;
        const why = portal.whyUnreadable(path, &e_buf) orelse return true;
        self.fileOpenFailed(path, why);
        return false;
    }

    /// The file chosen at `path` couldn't be read (`why`).
    fn fileOpenFailed(self: *Window, path: []const u8, why: []const u8) void {
        var title_buf: [128]u8 = undefined;
        var details_buf: [768]u8 = undefined;
        // (Under confinement, the file chooser's files come through the document portal,
        // which may have stopped)
        const text = if (portal.inDocumentPortal(path))
            "Error accessing the document portal (xdg-document-portal)."
        else
            "FauxPi couldn't read the file you chose.";
        self.fileChooserFailed(
            std.fmt.bufPrint(&title_buf, "Couldn't open {s}", .{std.fs.path.basename(path)}) catch "Couldn't open the file",
            text,
            std.fmt.bufPrint(&details_buf, "Opening {s}: {s}", .{ path, why }) catch why,
        );
    }

    /// The image file picked (in the file chooser) to make an SD card from.
    pub fn setChosenSdPath(self: *Window, path: []const u8) void {
        if (path.len == 0 or path.len > std.fs.max_path_bytes) return;
        if (!self.chosenReadable(path)) return;
        const fsize = board_state.Qcow2Disk.getFileSizeLinux(path) catch |err| return self.fileOpenFailed(path, @errorName(err));
        self.board.setPendingSdImageFile(path, fsize);
        self.compositeUi();
    }

    /// The UF2 file picked (in the file chooser) to write into the Pico's flash.
    pub fn setChosenFirmwarePath(self: *Window, path: []const u8) void {
        if (path.len == 0 or path.len > std.fs.max_path_bytes) return;
        const pico = board_state.picoBoard(self.status.board_model) orelse return;
        if (!self.chosenReadable(path)) return;
        self.board.loadFirmware(pico, path) catch |err| {
            var details_buf: [768]u8 = undefined;
            const chip = if (pico.model() == .rp2040) "RP2040" else "RP2350";
            const details = std.fmt.bufPrint(&details_buf, "Loading {s} into the {s}'s flash: {s}", .{ path, chip, @errorName(err) }) catch @errorName(err);
            switch (err) {
                error.NoFirmware => self.fileChooserFailed(
                    "That UF2 file has no firmware for this board",
                    if (pico.model() == .rp2040) "It has nothing for the Pico's chip, the RP2040. It may have been built for another board (such as the Pico 2): check PICO_BOARD when building it." else "It has nothing for the Pico 2's chip, the RP2350. It may have been built for another board (such as the Pico): check PICO_BOARD when building it.",
                    details,
                ),
                error.FileTooBig => self.fileChooserFailed(
                    "That file is too big to be firmware",
                    "A UF2 file of firmware is at most 16 MB. Check that you chose the .uf2 file the build made.",
                    details,
                ),
                else => self.fileChooserFailed("Couldn't load that UF2 file", "FauxPi couldn't write it into the board's flash.", details),
            }
        };
        self.board.saveSettings(self.status) catch {};
        self.compositeUi();
    }

    fn pollAsyncSdCreation(self: *Window) void {
        switch (self.board.pollAsyncSdCreation()) {
            .idle => {},
            // The progress shown moves on.
            .in_progress, .completed_err => self.compositeUi(),
            .completed_ok => {
                self.sd_image_chosen = true;
                self.compositeUi();
                self.board.saveSettings(self.status) catch {};
            },
        }
    }

    /// Shows `hdmi_fb` as the HDMI monitor's picture.
    fn useHdmiFb(self: *Window) void {
        const w = self.display_width;
        const h = self.display_height;
        self.shell.hdmi = .{ .width = w, .height = h, .fb = self.hdmi_fb, .gen = self.shell.hdmi.gen +% 1 };
        if (w <= kete.gfx.Image.max_size and h <= kete.gfx.Image.max_size) {
            self.shell.hdmi.image = .init(self.hdmi_fb, w, h);
            // Each of the guest's pixels a sharp square, as a monitor shows it.
            self.shell.hdmi.image.?.nearest = true;
        }
    }

    /// The HDMI monitor's resolution was set (while the board is off): its picture is that
    /// size, and the window grows or shrinks to fit it (unless it is maximized). The board
    /// takes it when it next boots.
    fn resizeHdmi(self: *Window) void {
        const w: u32 = self.status.hdmi_width;
        const h: u32 = self.status.hdmi_height;
        if (w == self.display_width and h == self.display_height) return;
        const fb = self.gpa.alloc(u32, @as(usize, w) * h) catch return;
        @memset(fb, 0xFF101418);
        self.gpa.free(self.hdmi_fb);
        self.hdmi_fb = fb;
        self.display_width = w;
        self.display_height = h;
        self.useHdmiFb();
        if (!self.kwin.isMaximized()) self.kwin.setSize(w, h + window_ui.title_bar_height + window_ui.tabs_bar_height);
    }

    /// Makes the board a `bm` (from the command line), keeping its identity.
    pub fn setBoardModel(self: *Window, bm: board_state.BoardModel) void {
        self.shell.setBoardModel(bm);
        self.takeEvents();
        self.compositeUi();
    }

    /// Whether the board is drawn now (so its LEDs show).
    pub fn boardShown(self: *const Window) bool {
        return self.shell.sheet_open;
    }
};
