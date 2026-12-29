//! The drawing of the board on the sheet: the Raspberry Pi (from
//! `board.zig`) with its connectors, and the cables, cards and peripherals
//! plugged into them, drawn from what is connected; and which of them is at a
//! point, for the drawing to toggle.

const std = @import("std");
const canvas_mod = @import("canvas.zig");
const board = @import("board.zig");
const board_state = @import("board_state.zig");

const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Radii = canvas_mod.Radii;
const Point = canvas_mod.Point;
const Icon = canvas_mod.Icon;
const Theme = canvas_mod.Theme;
const Font = canvas_mod.Font;
const SystemStatus = board_state.SystemStatus;

/// Status colours.
const red: Color = .rgb(0xe53935);
const orange: Color = .rgb(0xfb8c00);

/// Board drawing line widths.
const line_w: f32 = 1;
const heavy_w: f32 = 2;

/// Puts an edge where a line `w` across covers whole pixels. Such a line is centred on the edge
/// it is given, so it wants to sit half of `w` off a whole pixel: at x.5 one pixel across, at x
/// two across. Left where the millimetres fall, every edge is laid over two columns of pixels at
/// half strength each, which is what made the boards look soft.
fn alignEdge(v: f32, w: f32) f32 {
    return @round(v - w / 2) + w / 2;
}

/// `r` with its edges there, keeping it at least a line thick.
fn alignedRect(r: Rect, w: f32) Rect {
    const x0 = alignEdge(r.x, w);
    const y0 = alignEdge(r.y, w);
    const x1 = alignEdge(r.x + r.w, w);
    const y1 = alignEdge(r.y + r.h, w);
    return .{ .x = x0, .y = y0, .w = @max(w, x1 - x0), .h = @max(w, y1 - y0) };
}

fn strokeRectPx(c: *Canvas, r: Rect, w: f32, color: Color) void {
    c.strokeRect(alignedRect(r, w), w, color);
}

fn strokeRoundedRectPx(c: *Canvas, r: Rect, radii: Radii, w: f32, color: Color) void {
    c.strokeRoundedRect(alignedRect(r, w), radii, w, color);
}

/// How many HDMI sockets a drawing has: two means they are HDMI0 and HDMI1 and not just HDMI.
fn hdmiSockets(drawing: *const board.Board) u8 {
    var n: u8 = 0;
    for (drawing.parts) |p| {
        if (p.kind == .hdmi or p.kind == .mini_hdmi or p.kind == .micro_hdmi) n += 1;
    }
    return n;
}

pub const InteractiveTarget = enum {
    hdmi,
    /// A Pi 4's second HDMI socket, which plugs in on its own.
    hdmi1,
    /// The Touch Display's ribbon cable, and the display connector it goes in.
    dsi,
    audio,
    power,
    usb_hub,
    usb_keyboard,
    usb_mouse,
    ethernet,
};

/// Geometry of the 3-port USB Hub with Ethernet and external cables in board millimetres (`mm`).
pub const HubLayout = struct {
    pub const sd_ext_left_mm: f32 = 21.5;
    pub const bottom_ext_mm: f32 = 18.0; // extends 18mm below board.height
    /// How far a cable runs past the top edge, on a board whose sockets are along it: a 400's,
    /// which has every one of them on the edge its header is on.
    pub const back_ext_mm: f32 = 18.0;
    pub const right_ext_mm: f32 = 19.0; // extends 19mm past board.width on B boards

    pub const hub_rect: board.Rect = .{ .x = 73.0, .y = 14.0, .w = 50.0, .h = 16.0 };
    pub const kbd_port_rect: board.Rect = .{ .x = 75.2, .y = 14.0, .w = 8.6, .h = 5.2 };
    pub const mouse_port_rect: board.Rect = .{ .x = 85.8, .y = 14.0, .w = 8.6, .h = 5.2 };
    pub const spare_port_rect: board.Rect = .{ .x = 96.4, .y = 14.0, .w = 8.6, .h = 5.2 };
    pub const eth_port_rect: board.Rect = .{ .x = 108.6, .y = 14.0, .w = 11.6, .h = 6.8 };

    /// Above the GPIO header, the boxes of the devices on its buses (see `device_drawing`).
    pub const devices_min_y: f32 = -16.5;
    pub const top_cable_min_y: f32 = 0.0;
    pub const bottom_cable_max_y: f32 = 48.0;
    pub const usb_cable_horiz_y: f32 = 45.2;
    pub const usb_cable_turn_r: f32 = 3.5;
    pub const hub_cable_x: f32 = 98.0;

    pub const BoardHubLayout = struct {
        has_external_hub: bool,
        right_usb_plug: bool,
        hub_rect: board.Rect,
        kbd_port_rect: board.Rect,
        mouse_port_rect: board.Rect,
        spare_port_rect: board.Rect,
        eth_port_rect: board.Rect,
        bottom_cable_max_y: f32,
        right_cable_max_x: f32,
    };

    pub fn forBoard(drawing: *const board.Board) BoardHubLayout {
        var has_onboard_eth = false;
        var has_right_usb = false;
        var has_otg = false;
        for (drawing.parts) |p| {
            if (p.kind == .ethernet) has_onboard_eth = true;
            if (p.kind == .usb and p.faces == .right) has_right_usb = true;
            if (p.kind == .usb_otg) has_otg = true;
        }
        const dx: f32 = if (has_right_usb) 13.0 else 0.0;
        const dy: f32 = if (has_right_usb) 2.55 else 0.0;
        const shift = struct {
            fn f(r: board.Rect, sx: f32, sy: f32) board.Rect {
                return .{ .x = r.x + sx, .y = r.y + sy, .w = r.w, .h = r.h };
            }
        }.f;
        return .{
            // A board with a USB host port, but no Ethernet (a microcontroller has neither)
            .has_external_hub = !has_onboard_eth and (has_right_usb or has_otg),
            .right_usb_plug = has_right_usb,
            .hub_rect = shift(hub_rect, dx, dy),
            .kbd_port_rect = shift(kbd_port_rect, dx, dy),
            .mouse_port_rect = shift(mouse_port_rect, dx, dy),
            .spare_port_rect = shift(spare_port_rect, dx, dy),
            .eth_port_rect = shift(eth_port_rect, dx, dy),
            .bottom_cable_max_y = drawing.height + bottom_ext_mm,
            .right_cable_max_x = drawing.width + right_ext_mm,
        };
    }
};

/// What the drawing shows besides the board and what is connected: the
/// target under the pointer, the CPU's temperature, and the SD card's name.
pub const Look = struct {
    theme: *const Theme,
    font: *const Font,
    hovered: ?InteractiveTarget = null,
};

pub fn boardBoundsWithPeripherals(drawing: *const board.Board) board.Rect {
    var r = drawing.bounds();
    const hl = HubLayout.forBoard(drawing);
    var has_sd = false;
    var has_gpio = false;
    var has_right = false;
    var has_bottom = false;
    var has_back = false;
    for (drawing.parts) |p| {
        if (p.faces == .bottom) has_bottom = true;
        if (p.faces == .top) has_back = true;
    }
    for (drawing.parts) |p| switch (p.kind) {
        .micro_sd => has_sd = true,
        .gpio, .gpio_holes => has_gpio = true,
        .usb_double, .ethernet => has_right = true,
        .power => if (p.faces == .right) {
            has_right = true;
        },
        else => {},
    };
    // Room for the Touch Display's ribbon (by the SD card), the devices on the GPIO header (above
    // it) and the plugs on the right
    const x0 = if (has_sd) @min(r.x, -HubLayout.sd_ext_left_mm) else r.x - 2.0;
    var y0 = if (has_gpio) @min(r.y, HubLayout.devices_min_y) else r.y - 2.0;
    // And for the cables of the sockets along that edge, where a board has them there
    if (has_back) y0 = @min(y0, -HubLayout.back_ext_mm);
    const x1 = if (hl.has_external_hub)
        @max(r.x + r.w, hl.hub_rect.x + hl.hub_rect.w + 1.0)
    else if (has_right)
        @max(r.x + r.w, hl.right_cable_max_x)
    else
        r.x + r.w + 2.0;
    var y1 = if (has_bottom) @max(r.y + r.h, hl.bottom_cable_max_y) else r.y + r.h + 2.0;
    // A board whose sockets are along its back edge has its devices below it instead of above,
    // so the room for their boxes goes there (`device_drawing`)
    if (has_back and has_gpio) y1 = @max(y1, drawing.drawnHeight() - HubLayout.devices_min_y);
    r.x = x0;
    r.y = y0;
    r.w = x1 - x0;
    r.h = y1 - y0;
    if (!has_sd) {
        // A board with no SD card (a microcontroller's) is framed as the Zero is, so that it is
        // drawn to the same scale as the Raspberry Pis, in the middle
        const zero = boardBoundsWithPeripherals(&board.pi_zero);
        if (r.w < zero.w) {
            r.x -= (zero.w - r.w) / 2;
            r.w = zero.w;
        }
        if (r.h < zero.h) {
            r.y -= (zero.h - r.h) / 2;
            r.h = zero.h;
        }
    }
    return r;
}

/// Where and how big something is drawn: a scale, and where its top left corner goes.
pub const Transform = struct { scale: f32, x: f32, y: f32 };

/// Where and how big to draw something `r` millimetres across in `box`: as big as fits, in the
/// middle of it.
pub fn transformIn(r: board.Rect, box: Rect) Transform {
    const scale = @min(box.w / r.w, box.h / r.h);
    return .{
        .scale = scale,
        .x = box.x + (box.w - r.w * scale) * 0.5 - r.x * scale,
        .y = box.y + (box.h - r.h * scale) * 0.5 - r.y * scale,
    };
}

pub fn boardTransform(drawing: *const board.Board, box: Rect) Transform {
    const r = boardBoundsWithPeripherals(drawing);
    const scale = @min(box.w / r.w, box.h / r.h);
    const x = box.x + (box.w - r.w * scale) * 0.5 - r.x * scale;
    const y = box.y + (box.h - r.h * scale) * 0.5 - r.y * scale;
    return .{ .scale = scale, .x = x, .y = y };
}

fn rectContainsMm(r: board.Rect, pt: [2]f32) bool {
    return pt[0] >= r.x and pt[0] <= r.x + r.w and pt[1] >= r.y and pt[1] <= r.y + r.h;
}

/// Hit-tests interactive connectors and peripherals at `pt` (in board millimetres).
pub fn targetAt(drawing: *const board.Board, pt: [2]f32) ?InteractiveTarget {
    return if (hitAt(drawing, pt)) |h| h.target else null;
}

/// An interactive connector or peripheral, and the area (in board millimetres) it is pressed in.
pub const Hit = struct {
    target: InteractiveTarget,
    rect: board.Rect,
};

/// The interactive connector or peripheral at `pt` (in board millimetres), with where it is.
/// How far a socket's plug and its cable reach, which is what can be pressed to plug it in or
/// pull it out: the socket itself, and the run of cable out past the edge it faces. A board with
/// its sockets along the back edge has them run up out of it rather than down or across.
fn cableReach(p: *const board.Part, hl: HubLayout.BoardHubLayout) board.Rect {
    return switch (p.faces orelse .bottom) {
        .top => .{
            .x = p.rect.x,
            .y = -HubLayout.back_ext_mm,
            .w = p.rect.w,
            .h = p.rect.y + p.rect.h + HubLayout.back_ext_mm,
        },
        .right => .{
            .x = p.rect.x,
            .y = p.rect.y,
            .w = hl.right_cable_max_x - p.rect.x,
            .h = p.rect.h,
        },
        .left, .bottom => .{
            .x = p.rect.x,
            .y = p.rect.y,
            .w = p.rect.w,
            .h = hl.bottom_cable_max_y - p.rect.y,
        },
    };
}

pub fn hitAt(drawing: *const board.Board, pt: [2]f32) ?Hit {
    const hl = HubLayout.forBoard(drawing);

    if (hl.has_external_hub) {
        // 1. Downstream ports & plugs on the 3-port USB Hub with Ethernet
        const kbd_hit: board.Rect = .{
            .x = hl.kbd_port_rect.x,
            .y = HubLayout.top_cable_min_y,
            .w = hl.kbd_port_rect.w,
            .h = (hl.kbd_port_rect.y + hl.kbd_port_rect.h) - HubLayout.top_cable_min_y,
        };
        if (rectContainsMm(kbd_hit, pt)) return .{ .target = .usb_keyboard, .rect = kbd_hit };

        const mouse_hit: board.Rect = .{
            .x = hl.mouse_port_rect.x,
            .y = HubLayout.top_cable_min_y,
            .w = hl.mouse_port_rect.w,
            .h = (hl.mouse_port_rect.y + hl.mouse_port_rect.h) - HubLayout.top_cable_min_y,
        };
        if (rectContainsMm(mouse_hit, pt)) return .{ .target = .usb_mouse, .rect = mouse_hit };

        const eth_hit: board.Rect = .{
            .x = hl.eth_port_rect.x,
            .y = HubLayout.top_cable_min_y,
            .w = hl.eth_port_rect.w,
            .h = (hl.eth_port_rect.y + hl.eth_port_rect.h) - HubLayout.top_cable_min_y,
        };
        if (rectContainsMm(eth_hit, pt)) return .{ .target = .ethernet, .rect = eth_hit };

        // 2. USB Hub connecting cable (hub body itself is not clickable)
        if (hl.right_usb_plug) {
            const cable: board.Rect = .{ .x = drawing.width, .y = hl.hub_rect.y, .w = hl.hub_rect.x - drawing.width, .h = hl.hub_rect.h };
            if (rectContainsMm(cable, pt)) return .{ .target = .usb_hub, .rect = cable };
        } else {
            const along: board.Rect = .{ .x = 40.0, .y = 42.0, .w = HubLayout.hub_cable_x + 3.0 - 40.0, .h = hl.bottom_cable_max_y - 42.0 };
            if (rectContainsMm(along, pt)) return .{ .target = .usb_hub, .rect = along };
            const up: board.Rect = .{
                .x = HubLayout.hub_cable_x - 3.0,
                .y = hl.hub_rect.y + hl.hub_rect.h,
                .w = 6.0,
                .h = HubLayout.usb_cable_horiz_y + 2.0 - (hl.hub_rect.y + hl.hub_rect.h),
            };
            if (rectContainsMm(up, pt)) return .{ .target = .usb_hub, .rect = up };
        }
    }

    // 3. Connectors on the Raspberry Pi board itself (plus their plugs/cards)
    var usb_double_idx: usize = 0;
    for (drawing.parts) |p| {
        switch (p.kind) {
            .display => if (rectContainsMm(p.rect, pt)) return .{ .target = .dsi, .rect = p.rect },
            .mini_hdmi, .micro_hdmi, .hdmi => {
                const hdmi_hit = cableReach(&p, hl);
                if (rectContainsMm(hdmi_hit, pt)) return .{ .target = if (p.index == 1) .hdmi1 else .hdmi, .rect = hdmi_hit };
            },
            .power => {
                // Its cable runs off the right, the back, or the bottom
                const pwr_hit = cableReach(&p, hl);
                if (rectContainsMm(pwr_hit, pt)) return .{ .target = .power, .rect = pwr_hit };
            },
            .audio => {
                const audio_hit = cableReach(&p, hl);
                if (rectContainsMm(audio_hit, pt)) return .{ .target = .audio, .rect = audio_hit };
            },
            .usb_otg => {
                const usb_hit: board.Rect = .{
                    .x = p.rect.x,
                    .y = p.rect.y,
                    .w = p.rect.w,
                    .h = hl.bottom_cable_max_y - p.rect.y,
                };
                if (rectContainsMm(usb_hit, pt)) return .{ .target = .usb_hub, .rect = usb_hit };
            },
            .usb => {
                if (hl.has_external_hub) {
                    const usb_hit: board.Rect = .{
                        .x = p.rect.x,
                        .y = p.rect.y,
                        .w = hl.hub_rect.x - p.rect.x,
                        .h = p.rect.h,
                    };
                    if (rectContainsMm(usb_hit, pt)) return .{ .target = .usb_hub, .rect = usb_hit };
                } else {
                    // Sockets of its own, one a keyboard goes in and the next a mouse
                    const idx = usb_double_idx;
                    usb_double_idx += 1;
                    if (idx > 1) continue;
                    const usb_hit = cableReach(&p, hl);
                    if (rectContainsMm(usb_hit, pt)) {
                        return .{ .target = if (idx == 0) .usb_keyboard else .usb_mouse, .rect = usb_hit };
                    }
                }
            },
            .usb_double => {
                const idx = usb_double_idx;
                usb_double_idx += 1;
                if (!hl.has_external_hub) {
                    const usb_hit = cableReach(&p, hl);
                    if (rectContainsMm(usb_hit, pt)) {
                        return .{ .target = if (idx == 0) .usb_keyboard else .usb_mouse, .rect = usb_hit };
                    }
                }
            },
            .ethernet => {
                if (!hl.has_external_hub) {
                    const eth_hit = cableReach(&p, hl);
                    if (rectContainsMm(eth_hit, pt)) return .{ .target = .ethernet, .rect = eth_hit };
                }
            },
            else => {},
        }
    }
    // The ribbon, under the SD card where they cross
    for (drawing.parts) |p| {
        if (p.kind != .display) continue;
        const rb = Ribbon.forConnector(p.rect, true, hl.bottom_cable_max_y);
        if (rb.contains(pt)) return .{ .target = .dsi, .rect = rb.bounds() };
    }
    return null;
}

/// The name of a connector or socket (or of what is plugged into it), for its tooltip.
pub fn describe(drawing: *const board.Board, target: InteractiveTarget) []const u8 {
    const has = struct {
        fn f(d: *const board.Board, kind: board.Kind) bool {
            for (d.parts) |p| if (p.kind == kind) return true;
            return false;
        }
    }.f;
    return switch (target) {
        .hdmi => if (hdmiSockets(drawing) > 1) "HDMI0" else if (has(drawing, .micro_hdmi)) "Micro HDMI" else if (has(drawing, .mini_hdmi)) "Mini HDMI" else "HDMI",
        .hdmi1 => "HDMI1",
        .dsi => "Display (DSI)",
        .audio => "Audio",
        .power => "Power",
        .usb_hub => if (has(drawing, .usb_otg)) "USB OTG" else "USB",
        .usb_keyboard => "USB keyboard",
        .usb_mouse => "USB mouse",
        .ethernet => "Ethernet",
    };
}

/// A part that does nothing when pressed (a chip, or the camera connector, which nothing plugs
/// into here), but is named in a tooltip: its name, and where it is.
pub const Named = struct {
    text: []const u8,
    rect: board.Rect,
};

/// The chip or connector at `pt` (in board millimetres) that is only named, if there is one.
pub fn namedAt(drawing: *const board.Board, pt: [2]f32) ?Named {
    for (drawing.parts) |p| {
        if (p.underside or !rectContainsMm(p.rect, pt)) continue;
        const text: []const u8 = switch (p.kind) {
            .soc => "Processor",
            .soc_with_ram => "Processor and memory",
            .ram => "Memory",
            .usb_ethernet => "USB and Ethernet",
            .wireless, .wireless_can => "Wi-Fi and Bluetooth",
            .pmic => "Power management",
            .flash => "Flash memory",
            .micro_sd => "Micro-SD card slot",
            .debug => "Debug (SWD)",
            // (Three pads by themselves, at the Pico's end, are its debug pads)
            .castellated => if (p.pins[1] == 3) "Debug (SWD)" else {
                // A pin, named as the Pico's pinout names it
                const n = p.numbers orelse continue;
                const cols: f32 = @floatFromInt(p.pins[0]);
                const pitch = p.rect.w / cols;
                const k: i32 = @intFromFloat(@floor((pt[0] - p.rect.x) / pitch));
                const number = @as(i32, n.first) + @as(i32, n.step) * k;
                if (number < 1 or number > pico_pin_names.len) continue;
                return .{ .text = pico_pin_names[@intCast(number - 1)], .rect = .{ .x = p.rect.x + @as(f32, @floatFromInt(k)) * pitch, .y = p.rect.y, .w = pitch, .h = p.rect.h } };
            },
            .camera => "Camera (CSI)",
            else => continue,
        };
        return .{ .text = text, .rect = p.rect };
    }
    return null;
}

/// The Pico's pins (1 to 40), as its pinout names them: the same on all four.
const pico_pin_names = [40][]const u8{
    "GP0",         "GP1",         "GND",  "GP2",         "GP3",      "GP4",      "GP5",    "GND", "GP6",  "GP7",
    "GP8",         "GP9",         "GND",  "GP10",        "GP11",     "GP12",     "GP13",   "GND", "GP14", "GP15",
    "GP16",        "GP17",        "GND",  "GP18",        "GP19",     "GP20",     "GP21",   "GND", "GP22", "RUN",
    "GP26 (ADC0)", "GP27 (ADC1)", "AGND", "GP28 (ADC2)", "ADC_VREF", "3V3(OUT)", "3V3_EN", "GND", "VSYS", "VBUS",
};

test "a Pico's pins are named as its pinout names them" {
    for ([_]board.BoardModel{ .pico, .pico_w, .pico_2, .pico_2_w }) |model| {
        const b = model.drawing();
        var named: [40]bool = @splat(false);
        for (b.parts) |p| {
            const n = p.numbers orelse continue;
            const pitch = p.rect.w / @as(f32, @floatFromInt(p.pins[0]));
            for (0..p.pins[0]) |k| {
                const at: [2]f32 = .{ p.rect.x + (@as(f32, @floatFromInt(k)) + 0.5) * pitch, p.rect.y + p.rect.h / 2 };
                const number: usize = @intCast(@as(i32, n.first) + @as(i32, n.step) * @as(i32, @intCast(k)));
                const got = namedAt(b, at).?;
                try std.testing.expectEqualStrings(pico_pin_names[number - 1], got.text);
                try std.testing.expect(rectContainsMm(got.rect, at));
                named[number - 1] = true;
            }
        }
        for (named) |nd| try std.testing.expect(nd);
        // (Pin 1 is GP0, at the USB socket's end of the top edge; 33 is AGND, and 35 ADC_VREF)
        try std.testing.expectEqualStrings("GP0", pico_pin_names[0]);
        try std.testing.expectEqualStrings("AGND", pico_pin_names[32]);
        try std.testing.expectEqualStrings("ADC_VREF", pico_pin_names[34]);
    }
}

test "a 400's sockets are all on its back edge, and are plugged in from above it" {
    const b = &board.pi400;
    // Each is pressed where its cable runs, which on this board is up out of the back edge rather
    // than down past the bottom or across to the right.
    const above: f32 = -6;
    try std.testing.expectEqual(InteractiveTarget.ethernet, hitAt(b, .{ 54.3, above }).?.target);
    try std.testing.expectEqual(InteractiveTarget.usb_keyboard, hitAt(b, .{ 73.4, above }).?.target);
    try std.testing.expectEqual(InteractiveTarget.usb_mouse, hitAt(b, .{ 90.9, above }).?.target);
    try std.testing.expectEqual(InteractiveTarget.power, hitAt(b, .{ 125.5, above }).?.target);
    // HDMI0 is the socket by the power, as it is on a 4 B
    try std.testing.expectEqual(InteractiveTarget.hdmi, hitAt(b, .{ 140.6, above }).?.target);
    try std.testing.expectEqual(InteractiveTarget.hdmi1, hitAt(b, .{ 154.0, above }).?.target);
    // The third socket has nothing to go in it, and the keys are not something to press
    try std.testing.expect(hitAt(b, .{ 108.4, above }) == null);
    try std.testing.expect(hitAt(b, .{ 142.9, 63.4 }) == null);
    // Nothing of it hangs off the bottom or the right, so the drawing leaves room above instead
    for (b.parts) |p| try std.testing.expect(p.faces == null or p.faces == .top);
    const bounds = boardBoundsWithPeripherals(b);
    try std.testing.expect(bounds.y <= -HubLayout.back_ext_mm);
    try std.testing.expect(bounds.y + bounds.h <= b.height + 2.0);
}

test "every board's processor is named, though it does nothing pressed" {
    for (board.BoardModel.all) |model| {
        const b = model.drawing();
        var found = false;
        for (b.parts) |p| {
            if (p.underside or (p.kind != .soc and p.kind != .soc_with_ram)) continue;
            const named = namedAt(b, .{ p.rect.x + p.rect.w / 2, p.rect.y + p.rect.h / 2 }).?;
            try std.testing.expect(std.mem.startsWith(u8, named.text, "Processor"));
            try std.testing.expect(hitAt(b, .{ p.rect.x + p.rect.w / 2, p.rect.y + p.rect.h / 2 }) == null);
            found = true;
        }
        // Every board shows its processor but the 400, which is not a board at all here: it is
        // the case its board is inside, and nothing of the chip shows from above.
        try std.testing.expectEqual(model != .pi_400, found);
    }
}

/// Draws board `b` fitted into `box`, with what `status` has connected.
pub fn paintBoard(
    c: *Canvas,
    b: *const board.Board,
    box: Rect,
    status: SystemStatus,
    look: Look,
) void {
    const tr = boardTransform(b, box);
    paintBoardAt(c, b, tr.scale, tr.x, tr.y, status, look);
}

/// Draws the board at a scale and place worked out already: where something else is drawn around
/// it (a device's box), what it all comes to says how big it is.
/// How far outside a cut board's band anything plugged into it may still be drawn: the cables
/// above its back edge, and the devices below the cut.
const cut_margin: f32 = 4096;

/// Fades the bottom of a cut board into the window, so that it reads as a board running on past
/// what is drawn rather than one that ends there. Painted in bands, the surface over the board,
/// since there is no gradient to fill with.
fn fadeCutEdge(c: *Canvas, band: Rect, surface: Color) void {
    const steps = 24;
    // From just below the sockets, which reach about two thirds of the way down the band, so
    // that what is left of the board under them goes rather than stopping at a hard edge
    const depth = band.h * 0.45;
    if (depth <= 0) return;
    const step_h = depth / steps;
    var i: usize = 0;
    while (i < steps) : (i += 1) {
        const f = @as(f32, @floatFromInt(i + 1)) / steps;
        c.fillRect(.{
            .x = band.x,
            .y = band.y + band.h - depth + @as(f32, @floatFromInt(i)) * step_h,
            .w = band.w,
            // (Over the next band's top, so no seam shows between them)
            .h = step_h + 1,
        }, surface.withAlpha(f));
    }
}

pub fn paintBoardAt(
    c: *Canvas,
    b: *const board.Board,
    scale: f32,
    at_x: f32,
    at_y: f32,
    status: SystemStatus,
    look: Look,
) void {
    const t = look.theme;
    const tr = .{ .scale = scale, .x = at_x, .y = at_y };
    const s = tr.scale;
    const ink = t.on_surface_variant;

    const map = struct {
        fn f(trans: @TypeOf(tr), r: board.Rect) Rect {
            return .{
                .x = trans.x + r.x * trans.scale,
                .y = trans.y + r.y * trans.scale,
                .w = r.w * trans.scale,
                .h = r.h * trans.scale,
            };
        }
    }.f;

    // A board drawn as a band of itself is cut off at the band's edge: everything is drawn
    // inside that, and the body runs on past it so its far corners are not rounded where there
    // is no corner, only a cut.
    const drawn_h = b.drawnHeight();
    const band = map(tr, .{ .x = 0, .y = 0, .w = b.width, .h = drawn_h });
    const cropped = b.shown_h > 0;
    const old_clip = if (cropped) c.clipTo(.{
        .x = band.x - cut_margin,
        .y = band.y - cut_margin,
        .w = band.w + 2 * cut_margin,
        .h = band.h + cut_margin,
    }) else null;

    const outline = map(tr, .{ .x = 0, .y = 0, .w = b.width, .h = b.height });
    c.fillRoundedRect(outline, .all(b.corner * s), t.on_surface.withAlpha(0.04));
    strokeRoundedRectPx(c, outline, .all(b.corner * s), heavy_w, ink);

    for (b.holes) |h| {
        c.strokeCircle(.{ tr.x + h[0] * s, tr.y + h[1] * s }, b.hole_diameter * 0.5 * s, line_w, ink);
    }

    // Underside parts (faint), then top parts
    for (b.parts) |part| {
        if (part.underside) drawPart(c, &part, map(tr, part.rect), s, ink.withAlpha(0.35));
    }
    const hl = HubLayout.forBoard(b);
    var usb_double_idx: usize = 0;
    for (b.parts) |part| {
        const part_hovered = switch (part.kind) {
            .mini_hdmi, .micro_hdmi, .hdmi => look.hovered == (if (part.index == 1) InteractiveTarget.hdmi1 else .hdmi),
            .display => look.hovered == .dsi,
            .audio => look.hovered == .audio,
            .power => look.hovered == .power,
            .usb_otg => look.hovered == .usb_hub,
            .usb => hl.has_external_hub and look.hovered == .usb_hub,
            .usb_double => blk: {
                const idx = usb_double_idx;
                usb_double_idx += 1;
                break :blk !hl.has_external_hub and (look.hovered == if (idx == 0) InteractiveTarget.usb_keyboard else InteractiveTarget.usb_mouse);
            },
            .ethernet => !hl.has_external_hub and look.hovered == .ethernet,
            else => false,
        };
        const pr = map(tr, part.rect);
        if (!part.underside) {
            if (partOverhangsBoard(b, &part)) {
                fillOverhangingPart(c, &part, pr, s, t.surface, t.on_surface.withAlpha(0.04));
            }
            if (part.kind == .act_led and status.power_connected and status.act_led_on) {
                ledLight(c, pr, s, act_led_colour);
            } else if (part.kind == .pwr_led and status.power_connected and status.pwr_led_on) {
                ledLight(c, pr, s, pwr_led_colour);
            }
            const fg = if (part_hovered) t.primary else ink;
            drawPart(c, &part, pr, s, fg);
            if (part.numbers) |nums| drawPinNumbers(c, pr, s, part.pins[0], nums);
        }
        if (part_hovered) {
            c.fillRoundedRect(pr, partRadius(&part, s), t.primary.withAlpha(0.22));
        }
    }

    const max_y = tr.y + hl.bottom_cable_max_y * s;
    const max_x = tr.x + hl.right_cable_max_x * s;
    // Where a cable off the back edge runs to, on a board whose sockets are along it
    const back_y = tr.y - HubLayout.back_ext_mm * s;

    // 1. The micro-SD card in its slot, if there is one, faint (it is behind the ribbon)
    if (status.sd_connected) for (b.parts) |part| {
        if (part.kind == .micro_sd) drawSdCard(c, map(tr, part.rect), part.faces orelse .left, s, ink.withAlpha(0.45), t.surface);
    };

    // 2. The Touch Display's ribbon cable, over the SD card where they cross
    for (b.parts) |part| {
        if (part.kind != .display) continue;
        const hovered = look.hovered == .dsi;
        drawRibbonLayer(
            c,
            Ribbon.forConnector(part.rect, status.dsi_connected, hl.bottom_cable_max_y),
            tr,
            if (hovered) t.primary else ink,
            t.primary,
            t.surface,
            status.dsi_connected,
            hovered,
            1.0,
        );
    }

    // 3. USB peripherals:
    //    - On Zero / A+ boards (`hl.has_external_hub`): external 3-port USB Hub with Ethernet
    //    - On B boards (`!hl.has_external_hub`): direct USB Keyboard, USB Mouse, and Ethernet plugs on the board's sockets
    if (hl.has_external_hub) {
        for (b.parts) |part| {
            if (part.kind == .usb_otg or (part.kind == .usb and part.faces == .right)) {
                drawUsbHubAndPeripherals(
                    c,
                    tr.x,
                    tr.y,
                    s,
                    map(tr, part.rect),
                    hl,
                    ink,
                    t.primary,
                    t.surface,
                    status,
                    look.hovered,
                );
            }
        }
    } else {
        var direct_usb_idx: usize = 0;
        for (b.parts) |part| {
            // Stacked pairs on the right, or single sockets along the back, as a 400 has
            if (part.kind == .usb_double or (part.kind == .usb and part.faces == .top)) {
                const idx = direct_usb_idx;
                direct_usb_idx += 1;
                // A keyboard goes in the first, a mouse in the next; past those a socket is left
                // empty, there being nothing else here to put in one.
                if (idx > 1) continue;
                const is_kbd = (idx == 0);
                const hovered = (look.hovered == if (is_kbd) InteractiveTarget.usb_keyboard else InteractiveTarget.usb_mouse);
                const icon: Icon = if (is_kbd) .keyboard else .mouse;
                const connected = if (is_kbd) status.usb_keyboard_connected else status.usb_mouse_connected;
                if (part.faces == .top) {
                    drawTopPlugAndCable(c, map(tr, part.rect), back_y, s, if (hovered) t.primary else ink, t.primary, t.surface, icon, connected, hovered);
                } else {
                    drawRightPlugAndCable(c, map(tr, part.rect), max_x, s, if (hovered) t.primary else ink, t.primary, t.surface, icon, connected, hovered);
                }
            } else if (part.kind == .ethernet) {
                const hovered = (look.hovered == .ethernet);
                if (part.faces == .top) {
                    drawTopPlugAndCable(c, map(tr, part.rect), back_y, s, if (hovered) t.primary else ink, t.primary, t.surface, .lan, status.ethernet_connected, hovered);
                } else {
                    drawRightPlugAndCable(c, map(tr, part.rect), max_x, s, if (hovered) t.primary else ink, t.primary, t.surface, .lan, status.ethernet_connected, hovered);
                }
            }
        }
    }

    // 4. HDMI, Power, and 3.5 mm Audio cables & plugs on the bottom edge
    for (b.parts) |part| {
        const is_hdmi = (part.kind == .mini_hdmi or part.kind == .micro_hdmi or part.kind == .hdmi);
        if (part.kind == .power and part.faces == .right) {
            const hovered = look.hovered == .power;
            drawRightPlugAndCable(c, map(tr, part.rect), max_x, s, if (hovered) t.primary else ink, t.primary, t.surface, .bolt, status.power_connected, hovered);
            continue;
        }
        const is_power = (part.kind == .power);
        const is_audio = (part.kind == .audio);
        if (is_hdmi or is_power or is_audio) {
            const hovered = if (is_power)
                (look.hovered == .power)
            else if (is_audio)
                (look.hovered == .audio)
            else
                (look.hovered == (if (part.index == 1) InteractiveTarget.hdmi1 else .hdmi));
            const icon: Icon = if (is_power) .bolt else if (is_audio) .headphones else .monitor;
            const connected = if (is_power)
                status.power_connected
            else if (is_audio)
                status.audio_connected
            else if (part.index == 1)
                status.hdmi1PluggedIn()
            else
                status.hdmi_connected;
            if (part.faces == .top) {
                drawTopPlugAndCable(c, map(tr, part.rect), back_y, s, if (hovered) t.primary else ink, t.primary, t.surface, icon, connected, hovered);
                continue;
            }
            drawBottomCable(
                c,
                &part,
                map(tr, part.rect),
                max_y,
                s,
                if (hovered) t.primary else ink,
                t.primary,
                t.surface,
                icon,
                connected,
                hovered,
            );
        }
    }

    if (cropped) {
        fadeCutEdge(c, band, t.surface);
        c.restoreClip(old_clip);
    }
}

fn partOverhangsBoard(b: *const board.Board, part: *const board.Part) bool {
    if (part.underside) return false;
    const r = part.rect;
    return r.x < 0 or r.y < 0 or (r.x + r.w) > b.width or (r.y + r.h) > b.height;
}

fn partRadius(part: *const board.Part, s: f32) Radii {
    return switch (part.kind) {
        .usb, .usb_double, .ethernet, .hdmi, .mini_hdmi, .micro_hdmi, .power, .usb_otg, .micro_sd => .all(0.4 * s),
        .antenna, .camera, .display => .all(0.3 * s),
        else => .all(0.6 * s),
    };
}

fn fillOverhangingPart(c: *Canvas, part: *const board.Part, r: Rect, s: f32, surface_bg: Color, board_tint: Color) void {
    const rad = partRadius(part, s);
    c.fillRoundedRect(r, rad, surface_bg);
    c.fillRoundedRect(r, rad, board_tint);
}

/// Draws a single board part.
pub fn drawPart(c: *Canvas, part: *const board.Part, r: Rect, s: f32, ink: Color) void {
    const radius: Radii = .all(0.6 * s);
    switch (part.kind) {
        .soc, .soc_with_ram, .ram, .usb_ethernet, .wireless, .pmic, .flash => {
            strokeRoundedRectPx(c, r, radius, heavy_w, ink);
            if (part.lidded) {
                strokeRoundedRectPx(c, r.outset(-1.2 * s), radius, line_w, ink);
            } else if (r.w > 3 * s) {
                c.fillCircle(.{ r.x + 1.4 * s, r.y + 1.4 * s }, @max(1.0, 0.4 * s), ink);
            }
        },
        .wireless_can => {
            strokeRoundedRectPx(c, r, radius, line_w, ink);
            strokeRoundedRectPx(c, r.outset(-1.0 * s), radius, line_w, ink.withAlpha(ink.a * 0.5));
        },
        .antenna => strokeRoundedRectPx(c, r, .all(0.3 * s), line_w, ink),
        .gpio, .gpio_holes => {
            if (part.kind == .gpio) strokeRectPx(c, r, line_w, ink);
            const pitch = 2.54 * s;
            for (0..part.pins[1]) |row| for (0..part.pins[0]) |col| {
                const center: Point = .{
                    r.x + (@as(f32, @floatFromInt(col)) + 0.5) * pitch,
                    r.y + (@as(f32, @floatFromInt(row)) + 0.5) * pitch,
                };
                if (part.kind == .gpio)
                    c.fillCircle(center, @max(0.75, 0.35 * s), ink)
                else
                    c.strokeCircle(center, @max(1.0, 0.6 * s), line_w, ink);
            };
        },
        .usb, .usb_double, .ethernet, .hdmi, .mini_hdmi, .micro_hdmi, .power, .usb_otg, .micro_sd => {
            strokeRoundedRectPx(c, r, .all(0.4 * s), line_w, ink);
            const e = part.faces orelse return;
            const ports: usize = if (part.kind == .usb_double) 2 else 1;
            const depth = switch (part.kind) {
                .ethernet, .usb, .usb_double => 3.0 * s,
                else => 1.2 * s,
            };
            for (0..ports) |i| {
                const f: f32 = @floatFromInt(i);
                const across: f32 = @floatFromInt(ports);
                const slot: Rect = switch (e) {
                    .left, .right => .{
                        .x = if (e == .right) r.x + r.w - depth - 0.8 * s else r.x + 0.8 * s,
                        .y = r.y + r.h * (0.2 + f) / across,
                        .w = depth,
                        .h = r.h * 0.6 / across,
                    },
                    .top, .bottom => .{
                        .x = r.x + r.w * 0.2,
                        .y = if (e == .bottom) r.y + r.h - depth - 0.8 * s else r.y + 0.8 * s,
                        .w = r.w * 0.6,
                        .h = depth,
                    },
                };
                strokeRectPx(c, slot, line_w, ink);
            }
        },
        .audio => {
            strokeRoundedRectPx(c, r, .all(0.6 * s), line_w, ink);
            const e = part.faces orelse return;
            const center: Point = switch (e) {
                .bottom => .{ r.x + r.w * 0.5, r.y + r.h - 2.0 * s },
                .top => .{ r.x + r.w * 0.5, r.y + 2.0 * s },
                .left => .{ r.x + 2.0 * s, r.y + r.h * 0.5 },
                .right => .{ r.x + r.w - 2.0 * s, r.y + r.h * 0.5 },
            };
            c.strokeCircle(center, 1.2 * s, line_w, ink);
        },
        .camera, .display => {
            strokeRoundedRectPx(c, r, .all(0.3 * s), line_w, ink);
            const slot: Rect = if (r.w > r.h)
                .{ .x = r.x + 1.2 * s, .y = r.y + r.h * 0.35, .w = r.w - 2.4 * s, .h = r.h * 0.3 }
            else
                .{ .x = r.x + r.w * 0.35, .y = r.y + 1.2 * s, .w = r.w * 0.3, .h = r.h - 2.4 * s };
            c.fillRect(slot, ink);
        },
        .keys => {
            // The keys, in the six rows a 400 has: a short function row, a deeper one for the
            // space bar, and four of a size between. Where each row sits and how deep it is are
            // measured off the product brief's top view; across a row the keys are spread evenly
            // rather than each measured, so a wide one reads as its neighbours' width.
            const rows = [6][2]f32{
                .{ 0.000, 0.080 },
                .{ 0.115, 0.144 },
                .{ 0.293, 0.145 },
                .{ 0.472, 0.145 },
                .{ 0.650, 0.143 },
                .{ 0.828, 0.172 },
            };
            const counts = [6]usize{ 14, 14, 13, 13, 12, 9 };
            for (rows, counts) |row, n| {
                const pitch = r.w / @as(f32, @floatFromInt(n));
                const gap = @max(line_w, 0.16 * pitch);
                for (0..n) |i| {
                    const key: Rect = .{
                        .x = r.x + pitch * @as(f32, @floatFromInt(i)),
                        .y = r.y + r.h * row[0],
                        .w = pitch - gap,
                        .h = r.h * row[1],
                    };
                    strokeRoundedRectPx(c, key, .all(@max(1.0, 0.5 * s)), line_w, ink);
                }
            }
        },
        .castellated => {
            // Half holes along the board's edge, each in a pad
            const pitch = 2.54 * s;
            for (0..part.pins[1]) |row| for (0..part.pins[0]) |col| {
                const center: Point = .{
                    r.x + (@as(f32, @floatFromInt(col)) + 0.5) * pitch,
                    r.y + (@as(f32, @floatFromInt(row)) + 0.5) * pitch,
                };
                const pad = 0.8 * s;
                strokeRoundedRectPx(c, .{ .x = center[0] - pad, .y = center[1] - pad, .w = 2 * pad, .h = 2 * pad }, .all(0.3 * s), line_w, ink);
                c.fillCircle(center, @max(0.75, 0.45 * s), ink);
            };
        },
        .button => {
            // A tactile switch: its body, with a tab at each corner, and its plunger
            strokeRectPx(c, r, line_w, ink);
            const tab = @min(r.w, r.h) * 0.18;
            for ([_][2]f32{ .{ 0, 0 }, .{ 1, 0 }, .{ 0, 1 }, .{ 1, 1 } }) |k| {
                c.fillRect(.{ .x = r.x + k[0] * (r.w - tab), .y = r.y + k[1] * (r.h - tab), .w = tab, .h = tab }, ink.withAlpha(0.6));
            }
            const inset = @min(r.w, r.h) * 0.22;
            strokeRoundedRectPx(c, .{ .x = r.x + inset, .y = r.y + inset, .w = r.w - 2 * inset, .h = r.h - 2 * inset }, .all(0.5 * s), line_w, ink);
        },
        .debug => {
            // Its pads (holes, with no header fitted), along it in an outline
            strokeRoundedRectPx(c, r, .all(0.3 * s), line_w, ink);
            const n: f32 = @floatFromInt(@max(1, part.pins[1]));
            const pitch = r.h / n;
            for (0..part.pins[1]) |i| {
                const center: Point = .{ r.x + r.w / 2, r.y + (@as(f32, @floatFromInt(i)) + 0.5) * pitch };
                const pad = @min(r.w, pitch) * 0.3;
                strokeRoundedRectPx(c, .{ .x = center[0] - pad, .y = center[1] - pad, .w = 2 * pad, .h = 2 * pad }, .all(0.2 * s), line_w, ink);
                c.fillCircle(center, @max(0.75, pad * 0.55), ink);
            }
        },
        .act_led, .pwr_led => ledOutline(c, r, s, ink),
    }
}

/// The boxes the Pico's pinout numbers its pins in: their colour, and their text's.
pub const pin_number_bg = Color.rgb(0xdadcd9);
pub const pin_number_fg = Color.rgb(0x363a44);

/// A row of `count` pins' numbers (in `r`, at `s` pixels a millimetre), faint, just past the
/// row's edge.
fn drawPinNumbers(c: *Canvas, r: Rect, s: f32, count: u8, nums: board.Numbering) void {
    const pitch = 2.54 * s;
    const size = 1.1 * s;
    // (The board's edge is past the pads' row)
    const y = if (nums.side == .top) r.y - 0.34 * s - 0.9 * s else r.y + r.h + 0.34 * s + 0.9 * s;
    for (0..count) |i| {
        const num: i32 = @as(i32, nums.first) + @as(i32, nums.step) * @as(i32, @intCast(i));
        var buf: [4]u8 = undefined;
        const text = std.fmt.bufPrint(&buf, "{d}", .{num}) catch "";
        const cx = r.x + (@as(f32, @floatFromInt(i)) + 0.5) * pitch;
        _ = c.drawText(size, cx - c.measureText(size, text) / 2, y + size * 0.36, text, pin_number_bg.withAlpha(0.45));
    }
}

/// The activity LED's colour lit, and the power LED's.
pub const act_led_colour = Color.rgb(0x22E55E);
pub const pwr_led_colour = Color.rgb(0xF83B3B);

/// An LED in `r` (at `s` pixels a millimetre), as the boards' drawings have it: its outline and
/// lens, lit in `lit` (with its glow) if it is on.
pub fn drawLed(c: *Canvas, r: Rect, s: f32, ink: Color, lit: ?Color) void {
    if (lit) |colour| ledLight(c, r, s, colour);
    ledOutline(c, r, s, ink);
}

fn ledLight(c: *Canvas, r: Rect, s: f32, colour: Color) void {
    c.fillRoundedRect(r.outset(1.0 * s), .all(0.9 * s), colour.withAlpha(0.36));
    c.fillRoundedRect(r, .all(0.25 * s), colour);
}

fn ledOutline(c: *Canvas, r: Rect, s: f32, ink: Color) void {
    strokeRoundedRectPx(c, r, .all(0.25 * s), line_w, ink);
    const lens: Rect = .{
        .x = r.x + r.w * 0.25,
        .y = r.y + r.h * 0.2,
        .w = r.w * 0.5,
        .h = r.h * 0.6,
    };
    strokeRoundedRectPx(c, lens, .all(0.15 * s), line_w, ink.withAlpha(0.75));
}

/// The Touch Display's flat ribbon cable (in board millimetres): from the display connector
/// it runs left off the board, folds and runs down off the bottom of the drawing (the only way
/// down clear of the power and HDMI cables, passing under the SD card). The run down is drawn
/// narrower than the ribbon, as a cable is, with the fold steeper than 45 degrees to suit.
pub const Ribbon = struct {
    /// Its top edge, and its width (that of the connector's slot, less a little).
    top: f32,
    width: f32,
    /// Where its end is: in the connector's slot, or (pulled out) just left of the connector.
    end_x: f32,
    /// The right edge of the run down, where the fold starts at the top.
    fold_x: f32,
    /// The run down's width.
    down_width: f32,
    bottom: f32,

    /// How far it is pulled out of the connector when disconnected.
    const pulled_out: f32 = 2.6;
    /// How far left of the connector it folds down.
    const run_left: f32 = 6.0;
    const down_width_mm: f32 = 6.0;
    /// The stiffened end, with the contacts, that goes in the connector.
    const stiffener: f32 = 2.4;

    pub fn forConnector(r: board.Rect, connected: bool, bottom: f32) Ribbon {
        const width = r.h - 5.0;
        return .{
            .top = r.y + (r.h - width) / 2,
            .width = width,
            .end_x = if (connected) r.x + r.w * 0.5 else r.x - pulled_out,
            .fold_x = r.x - run_left,
            .down_width = down_width_mm,
            .bottom = bottom,
        };
    }

    /// The run from the connector to the fold.
    fn across(self: Ribbon) [4][2]f32 {
        return .{
            .{ self.end_x, self.top },
            .{ self.fold_x, self.top },
            .{ self.fold_x - self.down_width, self.top + self.width },
            .{ self.end_x, self.top + self.width },
        };
    }

    /// The run down, from below the run across (which covers it up to the fold), outlined
    /// from its right edge round to its left.
    fn down(self: Ribbon) [4][2]f32 {
        return .{
            .{ self.fold_x, self.top + self.width },
            .{ self.fold_x, self.bottom },
            .{ self.fold_x - self.down_width, self.bottom },
            .{ self.fold_x - self.down_width, self.top + self.width },
        };
    }

    /// Its bounds, in board millimetres.
    fn bounds(self: Ribbon) board.Rect {
        const x = self.fold_x - self.down_width;
        return .{ .x = x, .y = self.top, .w = self.end_x - x, .h = self.bottom - self.top };
    }

    pub fn contains(self: Ribbon, pt: [2]f32) bool {
        const x = pt[0];
        const y = pt[1];
        // The fold runs from the top of the run down's right edge to the bottom of its left
        const k = self.down_width / self.width;
        if (y >= self.top and y <= self.top + self.width and x <= self.end_x and x >= self.fold_x - (y - self.top) * k) return true;
        return x >= self.fold_x - self.down_width and x <= self.fold_x and y <= self.bottom and y >= self.top + (self.fold_x - x) / k;
    }
};

/// How far below the board's bottom edge the bottom-facing plugs' icons are centred (a plug
/// body 5.4 mm tall starts about 1.7 mm below it).
const plug_icon_below_mm: f32 = 4.4;

/// Draws the Touch Display's ribbon (`rb`, in board millimetres, placed by `tr`): its run down,
/// then the run to the connector folded over it, with its stiffened end in the connector or,
/// pulled out, beside it with the contacts showing.
/// Draws the ribbon at `alpha`.
fn drawRibbonLayer(
    c: *Canvas,
    rb: Ribbon,
    tr: anytype,
    ink_full: Color,
    accent_full: Color,
    surface_full: Color,
    connected: bool,
    hovered: bool,
    alpha: f32,
) void {
    const s = tr.scale;
    const ink = ink_full.withAlpha(ink_full.a * alpha);
    const accent = accent_full.withAlpha(accent_full.a * alpha);
    const surface_bg = surface_full.withAlpha(surface_full.a * alpha);
    const toScreen = struct {
        fn f(t: @TypeOf(tr), pts: [4][2]f32) [4]Point {
            var out: [4]Point = undefined;
            for (pts, 0..) |p, i| out[i] = .{ t.x + p[0] * t.scale, t.y + p[1] * t.scale };
            return out;
        }
    }.f;
    const tint = if (hovered) accent.withAlpha(0.22 * alpha) else ink.withAlpha(0.14 * alpha);
    inline for (.{ rb.down(), rb.across() }, .{ false, true }) |pts, closed| {
        const poly = toScreen(tr, pts);
        c.fillPolygon(&poly, surface_bg);
        c.fillPolygon(&poly, tint);
        // The run down's top is under the run across
        c.strokePolyline(&poly, closed, line_w, ink);
    }

    // The conductors, faintly, along each run
    const lines = 5;
    for (1..lines) |i| {
        const f: f32 = @as(f32, @floatFromInt(i)) / lines;
        const y = rb.top + rb.width * f;
        const x = rb.fold_x - rb.down_width * f;
        const faint = ink.withAlpha(0.25 * alpha);
        // Each meets itself at the crease: across from there to the stiffener
        c.strokePolyline(&.{
            .{ tr.x + x * s, tr.y + y * s },
            .{ tr.x + (rb.end_x - Ribbon.stiffener) * s, tr.y + y * s },
        }, false, 1.0, faint);
        // and down from there
        c.strokePolyline(&.{
            .{ tr.x + x * s, tr.y + y * s },
            .{ tr.x + x * s, tr.y + rb.bottom * s },
        }, false, 1.0, faint);
    }

    // The stiffened end
    const end: Rect = .{
        .x = tr.x + (rb.end_x - Ribbon.stiffener) * s,
        .y = tr.y + rb.top * s,
        .w = Ribbon.stiffener * s,
        .h = rb.width * s,
    };
    c.fillRect(end, surface_bg);
    c.fillRect(end, if (hovered) accent.withAlpha(0.3 * alpha) else ink.withAlpha(0.3 * alpha));
    strokeRectPx(c, end, line_w, ink);
    if (!connected) {
        // Its contacts, 15 at a millimetre apart
        const contacts = 15;
        const pitch = rb.width / contacts;
        for (0..contacts) |i| {
            const cy = rb.top + pitch * (@as(f32, @floatFromInt(i)) + 0.5);
            c.fillRect(.{
                .x = end.x + 0.4 * s,
                .y = tr.y + cy * s - @max(0.5, 0.2 * s),
                .w = end.w - 0.8 * s,
                .h = @max(1.0, 0.4 * s),
            }, ink.withAlpha(0.75 * alpha));
        }
    }

    // What it is, on its run down: video out to a display, with touch, the touch in line with
    // the bottom edge's plugs' icons
    const icon_sz = 3.5 * s;
    const icon_cy = rb.bottom - HubLayout.bottom_ext_mm + plug_icon_below_mm;
    const icon_x = tr.x + (rb.fold_x - rb.down_width * 0.5) * s - icon_sz * 0.5;
    c.drawIcon(.monitor, icon_x, tr.y + (icon_cy - 4.1) * s - icon_sz * 0.5, icon_sz, ink);
    c.drawIcon(.touch_app, icon_x, tr.y + icon_cy * s - icon_sz * 0.5, icon_sz, ink);
}

/// Where the micro-SD card is on a left-facing SD slot (`slot_r`, on screen): seated in it, or
/// pulled out to its left.
/// Draws the micro-SD card seated in its left-facing slot (`slot_r`), in `ink`: its tab
/// sticking out, with its fingernail lip, and its outline inside the slot.
fn drawSdCard(c: *Canvas, slot_r: Rect, e: board.Edge, s: f32, ink: Color, surface_bg: Color) void {
    // The card stands out of the slot, the way the slot faces: out of a board's left edge, or up
    // out of the back edge, which is where a 400's is.
    const protrude = 4.2 * s;
    if (e == .top) {
        const cx = slot_r.x + slot_r.w * 0.5;
        const card_w = slot_r.w * 0.80;
        const card_x = cx - card_w * 0.5;
        const tab_rect: Rect = .{ .x = card_x, .y = slot_r.y - protrude, .w = card_w, .h = protrude + 0.2 * s };
        const radii: Radii = .{ .tl = 0.8 * s, .tr = 0.8 * s, .bl = 0, .br = 0 };
        c.fillRoundedRect(tab_rect, radii, surface_bg);
        c.fillRoundedRect(tab_rect, radii, ink.withAlpha(0.10));
        strokeRoundedRectPx(c, tab_rect, radii, heavy_w, ink);
        const lip_w = card_w * 0.62;
        c.fillRect(.{ .x = cx - lip_w * 0.5, .y = tab_rect.y + 1.2 * s, .w = lip_w, .h = line_w }, ink);
        const inner_rect: Rect = .{ .x = card_x + 0.6 * s, .y = slot_r.y + 0.4 * s, .w = card_w - 1.2 * s, .h = slot_r.h - 2.0 * s };
        strokeRoundedRectPx(c, inner_rect, .{ .tl = 0, .tr = 0, .bl = 0.5 * s, .br = 0.5 * s }, line_w, ink);
        return;
    }
    const cy = slot_r.y + slot_r.h * 0.5;
    const card_h = slot_r.h * 0.80;
    const card_y = cy - card_h * 0.5;
    const tab_rect: Rect = .{ .x = slot_r.x - protrude, .y = card_y, .w = protrude + 0.2 * s, .h = card_h };
    const radii: Radii = .{ .tl = 0.8 * s, .bl = 0.8 * s, .tr = 0, .br = 0 };
    c.fillRoundedRect(tab_rect, radii, surface_bg);
    c.fillRoundedRect(tab_rect, radii, ink.withAlpha(0.10));
    strokeRoundedRectPx(c, tab_rect, radii, heavy_w, ink);
    const lip_h = card_h * 0.62;
    c.fillRect(.{ .x = tab_rect.x + 1.2 * s, .y = cy - lip_h * 0.5, .w = line_w, .h = lip_h }, ink);
    const inner_rect: Rect = .{ .x = slot_r.x + 0.4 * s, .y = card_y + 0.6 * s, .w = slot_r.w - 2.0 * s, .h = card_h - 1.2 * s };
    strokeRoundedRectPx(c, inner_rect, .{ .tl = 0, .bl = 0, .tr = 0.5 * s, .br = 0.5 * s }, line_w, ink);
}

/// Draws a bottom-facing plug and straight vertical cable (used for Mini HDMI and Power).
pub fn drawBottomCable(
    c: *Canvas,
    part: *const board.Part,
    r: Rect,
    max_y: f32,
    s: f32,
    ink: Color,
    accent: Color,
    surface_bg: Color,
    icon: Icon,
    connected: bool,
    hovered: bool,
) void {
    const e = part.faces orelse return;
    if (e != .bottom) return;

    const cx = r.x + r.w * 0.5;
    const sock_bottom = r.y + r.h;

    const is_audio = (part.kind == .audio);
    const plug_w = r.w * 0.88;
    const plug_h = 5.4 * s;
    const tip_w = if (is_audio) (r.w * 0.30) else (r.w * 0.56);
    const tip_h = if (is_audio) (3.0 * s) else (2.4 * s);
    const boot_w = r.w * 0.42;
    const boot_h = 1.8 * s;
    const cable_w = r.w * 0.24;

    const gap: f32 = if (connected) 0.0 else 2.6 * s;
    const body_y = if (connected) sock_bottom + 0.2 * s else sock_bottom + gap + tip_h;

    if (!connected) {
        const tip_rect: Rect = .{
            .x = cx - tip_w * 0.5,
            .y = sock_bottom + gap,
            .w = tip_w,
            .h = tip_h,
        };
        const tip_r: f32 = if (is_audio) (tip_w * 0.5) else (0.3 * s);
        c.fillRoundedRect(tip_rect, .{ .tl = tip_r, .tr = tip_r, .br = 0, .bl = 0 }, surface_bg);
        if (hovered) {
            c.fillRoundedRect(tip_rect, .{ .tl = tip_r, .tr = tip_r, .br = 0, .bl = 0 }, accent.withAlpha(0.22));
        }
        strokeRoundedRectPx(c, tip_rect, .{ .tl = tip_r, .tr = tip_r, .br = 0, .bl = 0 }, line_w, ink);

        if (is_audio) {
            // Horizontal TRRS insulating rings on the 3.5 mm audio plug pin
            c.fillRect(.{ .x = tip_rect.x, .y = tip_rect.y + tip_h * 0.36, .w = tip_w, .h = line_w }, ink.withAlpha(0.75));
            c.fillRect(.{ .x = tip_rect.x, .y = tip_rect.y + tip_h * 0.68, .w = tip_w, .h = line_w }, ink.withAlpha(0.75));
        } else {
            const notch_h = @max(1.0, tip_h * 0.45);
            const notch_y = tip_rect.y + (tip_h - notch_h) * 0.5;
            c.fillRect(.{ .x = cx - tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, ink.withAlpha(0.75));
            c.fillRect(.{ .x = cx + tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, ink.withAlpha(0.75));
        }
    }

    const body_rect: Rect = .{
        .x = cx - plug_w * 0.5,
        .y = body_y,
        .w = plug_w,
        .h = plug_h,
    };
    const body_radii: Radii = .{
        .tl = if (connected) 0.2 * s else 0.6 * s,
        .tr = if (connected) 0.2 * s else 0.6 * s,
        .br = 1.0 * s,
        .bl = 1.0 * s,
    };
    c.fillRoundedRect(body_rect, body_radii, surface_bg);
    c.fillRoundedRect(body_rect, body_radii, if (hovered) accent.withAlpha(0.26) else ink.withAlpha(0.08));
    strokeRoundedRectPx(c, body_rect, body_radii, heavy_w, ink);

    const icon_sz = 3.5 * s;
    c.drawIcon(
        icon,
        body_rect.x + (body_rect.w - icon_sz) * 0.5,
        body_rect.y + (body_rect.h - icon_sz) * 0.5,
        icon_sz,
        ink,
    );

    const boot_y = body_rect.y + body_rect.h;
    if (boot_y + boot_h <= max_y) {
        const boot_rect: Rect = .{
            .x = cx - boot_w * 0.5,
            .y = boot_y,
            .w = boot_w,
            .h = boot_h,
        };
        c.fillRect(boot_rect, surface_bg);
        if (hovered) {
            c.fillRect(boot_rect, accent.withAlpha(0.20));
        }
        strokeRectPx(c, boot_rect, line_w, ink);
    }

    const cable_y = boot_y + boot_h;
    if (cable_y < max_y) {
        const cable_rect: Rect = .{
            .x = cx - cable_w * 0.5,
            .y = cable_y,
            .w = cable_w,
            .h = max_y - cable_y,
        };
        c.fillRect(cable_rect, surface_bg);
        c.fillRect(cable_rect, if (hovered) accent.withAlpha(0.22) else ink.withAlpha(0.14));
        c.fillRect(.{ .x = cable_rect.x, .y = cable_rect.y, .w = line_w, .h = cable_rect.h }, ink);
        c.fillRect(.{ .x = cable_rect.x + cable_rect.w - line_w, .y = cable_rect.y, .w = line_w, .h = cable_rect.h }, ink);
    }
}

/// Draws a top-facing plug and vertical cable extending upward (for Keyboard, Mouse, and Ethernet on the USB Hub).
fn drawTopPlugAndCable(
    c: *Canvas,
    port_r: Rect,
    min_y: f32,
    s: f32,
    ink: Color,
    accent: Color,
    surface_bg: Color,
    icon: Icon,
    connected: bool,
    hovered: bool,
) void {
    const cx = port_r.x + port_r.w * 0.5;
    const sock_top = port_r.y;

    const plug_w = port_r.w * 0.88;
    const plug_h = 5.4 * s;
    const tip_w = port_r.w * 0.58;
    const tip_h = 2.0 * s;
    const boot_w = port_r.w * 0.42;
    const boot_h = 1.5 * s;
    const cable_w = port_r.w * 0.24;

    const gap: f32 = if (connected) 0.0 else 2.2 * s;
    const body_y = if (connected) sock_top - 0.2 * s - plug_h else sock_top - gap - tip_h - plug_h;

    // Exposed metal USB-A / RJ45 connector tip below the plug body when disconnected
    if (!connected) {
        const tip_rect: Rect = .{
            .x = cx - tip_w * 0.5,
            .y = body_y + plug_h,
            .w = tip_w,
            .h = tip_h,
        };
        c.fillRoundedRect(tip_rect, .{ .tl = 0, .tr = 0, .br = 0.3 * s, .bl = 0.3 * s }, surface_bg);
        if (hovered) {
            c.fillRoundedRect(tip_rect, .{ .tl = 0, .tr = 0, .br = 0.3 * s, .bl = 0.3 * s }, accent.withAlpha(0.22));
        }
        strokeRoundedRectPx(c, tip_rect, .{ .tl = 0, .tr = 0, .br = 0.3 * s, .bl = 0.3 * s }, line_w, ink);

        const notch_h = @max(1.0, tip_h * 0.45);
        const notch_y = tip_rect.y + (tip_h - notch_h) * 0.5;
        c.fillRect(.{ .x = cx - tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, ink.withAlpha(0.75));
        c.fillRect(.{ .x = cx + tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, ink.withAlpha(0.75));
    }

    // Overmolded plug housing
    const body_rect: Rect = .{
        .x = cx - plug_w * 0.5,
        .y = body_y,
        .w = plug_w,
        .h = plug_h,
    };
    const body_radii: Radii = .{
        .tl = 1.0 * s,
        .tr = 1.0 * s,
        .br = if (connected) 0.2 * s else 0.6 * s,
        .bl = if (connected) 0.2 * s else 0.6 * s,
    };
    c.fillRoundedRect(body_rect, body_radii, surface_bg);
    c.fillRoundedRect(body_rect, body_radii, if (hovered) accent.withAlpha(0.26) else ink.withAlpha(0.08));
    strokeRoundedRectPx(c, body_rect, body_radii, heavy_w, ink);

    // Icon on the plug body (.keyboard, .mouse, .lan)
    const icon_sz = 3.5 * s;
    c.drawIcon(
        icon,
        body_rect.x + (body_rect.w - icon_sz) * 0.5,
        body_rect.y + (body_rect.h - icon_sz) * 0.5,
        icon_sz,
        ink,
    );

    // Strain relief boot above plug housing
    const boot_y = body_rect.y - boot_h;
    if (boot_y >= min_y) {
        const boot_rect: Rect = .{
            .x = cx - boot_w * 0.5,
            .y = boot_y,
            .w = boot_w,
            .h = boot_h,
        };
        c.fillRect(boot_rect, surface_bg);
        if (hovered) {
            c.fillRect(boot_rect, accent.withAlpha(0.20));
        }
        strokeRectPx(c, boot_rect, line_w, ink);
    }

    // Cable extending upward to min_y
    if (boot_y > min_y) {
        const cable_rect: Rect = .{
            .x = cx - cable_w * 0.5,
            .y = min_y,
            .w = cable_w,
            .h = boot_y - min_y,
        };
        c.fillRect(cable_rect, surface_bg);
        c.fillRect(cable_rect, if (hovered) accent.withAlpha(0.22) else ink.withAlpha(0.14));
        c.fillRect(.{ .x = cable_rect.x, .y = cable_rect.y, .w = line_w, .h = cable_rect.h }, ink);
        c.fillRect(.{ .x = cable_rect.x + cable_rect.w - line_w, .y = cable_rect.y, .w = line_w, .h = cable_rect.h }, ink);
    }
}

/// Draws a 90-degree curved cable bend using quadrant clipping and concentric circles.
fn drawCableBend90(
    c: *Canvas,
    center: Point,
    r_mid: f32,
    cable_w: f32,
    quadrant: enum { bottom_left, bottom_right },
    ink: Color,
    fill_tint: Color,
    surface_bg: Color,
) void {
    const r_out = r_mid + cable_w * 0.5;
    const r_in = @max(0.5, r_mid - cable_w * 0.5);
    const clip_rect: Rect = switch (quadrant) {
        .bottom_left => .{
            .x = center[0] - r_out - heavy_w,
            .y = center[1],
            .w = r_out + heavy_w,
            .h = r_out + heavy_w,
        },
        .bottom_right => .{
            .x = center[0],
            .y = center[1],
            .w = r_out + heavy_w,
            .h = r_out + heavy_w,
        },
    };
    const old_clip = c.clipTo(clip_rect);
    c.fillCircle(center, r_out, surface_bg);
    c.fillCircle(center, r_out, fill_tint);
    c.strokeCircle(center, r_out, line_w, ink);
    c.fillCircle(center, r_in, surface_bg);
    c.strokeCircle(center, r_in + line_w, line_w, ink);
    c.restoreClip(old_clip);
}

/// Draws a right-facing plug and horizontal cable extending rightward (used on B boards for direct
/// USB Keyboard, USB Mouse, and Ethernet connections, and on A+ boards for the USB Hub plug).
pub fn drawRightPlugAndCable(
    c: *Canvas,
    port_r: Rect,
    max_x: f32,
    s: f32,
    ink: Color,
    accent: Color,
    surface_bg: Color,
    icon: Icon,
    connected: bool,
    hovered: bool,
) void {
    const cy = port_r.y + port_r.h * 0.5;
    const sock_right = port_r.x + port_r.w;

    const plug_h = @min(port_r.h * 0.78, 10.2 * s);
    const plug_w = 5.4 * s;
    const tip_h = plug_h * 0.58;
    const tip_w = 2.2 * s;
    const boot_h = @min(plug_h * 0.42, 3.6 * s);
    const boot_w = 1.6 * s;
    const cable_h = @min(plug_h * 0.24, 2.0 * s);

    const gap: f32 = if (connected) 0.0 else 2.2 * s;
    const body_x = if (connected) sock_right + 0.2 * s else sock_right + gap + tip_w;

    // Exposed metal USB-A / RJ45 connector tip to the left of the plug body when disconnected
    if (!connected) {
        const tip_rect: Rect = .{
            .x = sock_right + gap,
            .y = cy - tip_h * 0.5,
            .w = tip_w,
            .h = tip_h,
        };
        c.fillRoundedRect(tip_rect, .{ .tl = 0.3 * s, .bl = 0.3 * s, .tr = 0, .br = 0 }, surface_bg);
        if (hovered) {
            c.fillRoundedRect(tip_rect, .{ .tl = 0.3 * s, .bl = 0.3 * s, .tr = 0, .br = 0 }, accent.withAlpha(0.22));
        }
        strokeRoundedRectPx(c, tip_rect, .{ .tl = 0.3 * s, .bl = 0.3 * s, .tr = 0, .br = 0 }, line_w, ink);

        const notch_w = @max(1.0, tip_w * 0.45);
        const notch_x = tip_rect.x + (tip_w - notch_w) * 0.5;
        c.fillRect(.{ .x = notch_x, .y = cy - tip_h * 0.22 - line_w * 0.5, .w = notch_w, .h = line_w }, ink.withAlpha(0.75));
        c.fillRect(.{ .x = notch_x, .y = cy + tip_h * 0.22 - line_w * 0.5, .w = notch_w, .h = line_w }, ink.withAlpha(0.75));
    }

    // Overmolded plug housing
    const body_rect: Rect = .{
        .x = body_x,
        .y = cy - plug_h * 0.5,
        .w = plug_w,
        .h = plug_h,
    };
    const body_radii: Radii = .{
        .tl = if (connected) 0.2 * s else 0.6 * s,
        .bl = if (connected) 0.2 * s else 0.6 * s,
        .tr = 1.0 * s,
        .br = 1.0 * s,
    };
    c.fillRoundedRect(body_rect, body_radii, surface_bg);
    c.fillRoundedRect(body_rect, body_radii, if (hovered) accent.withAlpha(0.26) else ink.withAlpha(0.08));
    strokeRoundedRectPx(c, body_rect, body_radii, heavy_w, ink);

    const icon_sz = 3.5 * s;
    c.drawIcon(
        icon,
        body_rect.x + (body_rect.w - icon_sz) * 0.5,
        body_rect.y + (body_rect.h - icon_sz) * 0.5,
        icon_sz,
        ink,
    );

    const boot_x = body_rect.x + body_rect.w;
    if (boot_x + boot_w <= max_x) {
        const boot_rect: Rect = .{
            .x = boot_x,
            .y = cy - boot_h * 0.5,
            .w = boot_w,
            .h = boot_h,
        };
        c.fillRect(boot_rect, surface_bg);
        if (hovered) {
            c.fillRect(boot_rect, accent.withAlpha(0.20));
        }
        strokeRectPx(c, boot_rect, line_w, ink);
    }

    const cable_x = boot_x + boot_w;
    if (cable_x < max_x) {
        const cable_rect: Rect = .{
            .x = cable_x,
            .y = cy - cable_h * 0.5,
            .w = max_x - cable_x,
            .h = cable_h,
        };
        c.fillRect(cable_rect, surface_bg);
        c.fillRect(cable_rect, if (hovered) accent.withAlpha(0.22) else ink.withAlpha(0.14));
        c.fillRect(.{ .x = cable_rect.x, .y = cable_rect.y, .w = cable_rect.w, .h = line_w }, ink);
        c.fillRect(.{ .x = cable_rect.x, .y = cable_rect.y + cable_rect.h - line_w, .w = cable_rect.w, .h = line_w }, ink);
    }
}

/// Draws the USB plug, connecting cable, the 3-port USB Hub with Ethernet,
/// and the Keyboard, Mouse, and Ethernet plugs/cables plugged into the top of the hub.
fn drawUsbHubAndPeripherals(
    c: *Canvas,
    tx: f32,
    ty: f32,
    s: f32,
    otg_r: Rect,
    hl: HubLayout.BoardHubLayout,
    ink: Color,
    accent: Color,
    surface_bg: Color,
    status: SystemStatus,
    hovered_target: ?InteractiveTarget,
) void {
    const hub_hovered = (hovered_target == .usb_hub);
    const hub_ink = if (hub_hovered) accent else ink;
    const hub_tint = if (hub_hovered) accent.withAlpha(0.22) else ink.withAlpha(0.14);

    const hub_r: Rect = .{
        .x = tx + hl.hub_rect.x * s,
        .y = ty + hl.hub_rect.y * s,
        .w = hl.hub_rect.w * s,
        .h = hl.hub_rect.h * s,
    };

    if (hl.right_usb_plug) {
        // Right-facing USB-A port on A+ boards: plug into right edge and run cable horizontally into left side of Hub
        const boot_w = 1.6 * s;
        const boot_h = 3.6 * s;
        const cy = otg_r.y + otg_r.h * 0.5;
        drawRightPlugAndCable(
            c,
            otg_r,
            hub_r.x - boot_w,
            s,
            hub_ink,
            accent,
            surface_bg,
            .usb,
            status.usb_hub_connected,
            hub_hovered,
        );
        const hub_left_boot: Rect = .{
            .x = hub_r.x - boot_w,
            .y = cy - boot_h * 0.5,
            .w = boot_w,
            .h = boot_h,
        };
        c.fillRect(hub_left_boot, surface_bg);
        if (hub_hovered) {
            c.fillRect(hub_left_boot, accent.withAlpha(0.20));
        }
        strokeRectPx(c, hub_left_boot, line_w, hub_ink);
    } else {
        // 1. USB OTG micro-USB plug below the Pi Zero's USB OTG socket
        const otg_cx = otg_r.x + otg_r.w * 0.5;
        const sock_bottom = otg_r.y + otg_r.h;
        const plug_w = otg_r.w * 0.88;
        const plug_h = 5.4 * s;
        const tip_w = otg_r.w * 0.56;
        const tip_h = 2.2 * s;
        const boot_w = otg_r.w * 0.42;
        const boot_h = 1.6 * s;
        const cable_w = otg_r.w * 0.24;

        const gap: f32 = if (status.usb_hub_connected) 0.0 else 2.2 * s;
        const body_y = if (status.usb_hub_connected) sock_bottom + 0.2 * s else sock_bottom + gap + tip_h;

        if (!status.usb_hub_connected) {
            const tip_rect: Rect = .{
                .x = otg_cx - tip_w * 0.5,
                .y = sock_bottom + gap,
                .w = tip_w,
                .h = tip_h,
            };
            c.fillRoundedRect(tip_rect, .{ .tl = 0.3 * s, .tr = 0.3 * s, .br = 0, .bl = 0 }, surface_bg);
            if (hub_hovered) {
                c.fillRoundedRect(tip_rect, .{ .tl = 0.3 * s, .tr = 0.3 * s, .br = 0, .bl = 0 }, accent.withAlpha(0.22));
            }
            strokeRoundedRectPx(c, tip_rect, .{ .tl = 0.3 * s, .tr = 0.3 * s, .br = 0, .bl = 0 }, line_w, hub_ink);

            const notch_h = @max(1.0, tip_h * 0.45);
            const notch_y = tip_rect.y + (tip_h - notch_h) * 0.5;
            c.fillRect(.{ .x = otg_cx - tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, hub_ink.withAlpha(0.75));
            c.fillRect(.{ .x = otg_cx + tip_w * 0.22 - line_w * 0.5, .y = notch_y, .w = line_w, .h = notch_h }, hub_ink.withAlpha(0.75));
        }

        const body_rect: Rect = .{
            .x = otg_cx - plug_w * 0.5,
            .y = body_y,
            .w = plug_w,
            .h = plug_h,
        };
        const body_radii: Radii = .{
            .tl = if (status.usb_hub_connected) 0.2 * s else 0.6 * s,
            .tr = if (status.usb_hub_connected) 0.2 * s else 0.6 * s,
            .br = 1.0 * s,
            .bl = 1.0 * s,
        };
        c.fillRoundedRect(body_rect, body_radii, surface_bg);
        c.fillRoundedRect(body_rect, body_radii, if (hub_hovered) accent.withAlpha(0.26) else ink.withAlpha(0.08));
        strokeRoundedRectPx(c, body_rect, body_radii, heavy_w, hub_ink);

        const otg_icon_sz = 3.5 * s;
        c.drawIcon(
            .usb,
            body_rect.x + (body_rect.w - otg_icon_sz) * 0.5,
            body_rect.y + (body_rect.h - otg_icon_sz) * 0.5,
            otg_icon_sz,
            hub_ink,
        );

        const boot_y = body_rect.y + body_rect.h;
        const boot_rect: Rect = .{
            .x = otg_cx - boot_w * 0.5,
            .y = boot_y,
            .w = boot_w,
            .h = boot_h,
        };
        c.fillRect(boot_rect, surface_bg);
        if (hub_hovered) {
            c.fillRect(boot_rect, accent.withAlpha(0.20));
        }
        strokeRectPx(c, boot_rect, line_w, hub_ink);

        // 2. Curved USB cable: down from boot, 90° curve right, horizontal run, 90° curve up into the USB Hub
        const r_turn = HubLayout.usb_cable_turn_r * s;
        const y_horiz = ty + HubLayout.usb_cable_horiz_y * s;
        const y_turn = y_horiz - r_turn;
        const hub_cable_x = tx + HubLayout.hub_cable_x * s;
        const hub_boot_rect: Rect = .{
            .x = hub_cable_x - boot_w * 0.5,
            .y = hub_r.y + hub_r.h,
            .w = boot_w,
            .h = boot_h,
        };

        // Vertical drop below USB OTG boot down to y_turn
        const drop_start_y = boot_y + boot_h;
        if (y_turn > drop_start_y) {
            const seg1: Rect = .{
                .x = otg_cx - cable_w * 0.5,
                .y = drop_start_y,
                .w = cable_w,
                .h = y_turn - drop_start_y,
            };
            c.fillRect(seg1, surface_bg);
            c.fillRect(seg1, hub_tint);
            c.fillRect(.{ .x = seg1.x, .y = seg1.y, .w = line_w, .h = seg1.h }, hub_ink);
            c.fillRect(.{ .x = seg1.x + seg1.w - line_w, .y = seg1.y, .w = line_w, .h = seg1.h }, hub_ink);
        }

        // 90° bend from vertical (going down) to horizontal (going right)
        const turn1_cx = otg_cx + r_turn;
        drawCableBend90(c, .{ turn1_cx, y_turn }, r_turn, cable_w, .bottom_left, hub_ink, hub_tint, surface_bg);

        // Horizontal segment going right
        const turn2_cx = hub_cable_x - r_turn;
        if (turn2_cx > turn1_cx) {
            const seg2: Rect = .{
                .x = turn1_cx,
                .y = y_horiz - cable_w * 0.5,
                .w = turn2_cx - turn1_cx,
                .h = cable_w,
            };
            c.fillRect(seg2, surface_bg);
            c.fillRect(seg2, hub_tint);
            c.fillRect(.{ .x = seg2.x, .y = seg2.y, .w = seg2.w, .h = line_w }, hub_ink);
            c.fillRect(.{ .x = seg2.x, .y = seg2.y + seg2.h - line_w, .w = seg2.w, .h = line_w }, hub_ink);
        }

        // 90° bend from horizontal (going right) to vertical (going up)
        drawCableBend90(c, .{ turn2_cx, y_turn }, r_turn, cable_w, .bottom_right, hub_ink, hub_tint, surface_bg);

        // Vertical segment going up into the bottom of the USB Hub
        const up_top_y = hub_boot_rect.y + hub_boot_rect.h;
        if (y_turn > up_top_y) {
            const seg3: Rect = .{
                .x = hub_cable_x - cable_w * 0.5,
                .y = up_top_y,
                .w = cable_w,
                .h = y_turn - up_top_y,
            };
            c.fillRect(seg3, surface_bg);
            c.fillRect(seg3, hub_tint);
            c.fillRect(.{ .x = seg3.x, .y = seg3.y, .w = line_w, .h = seg3.h }, hub_ink);
            c.fillRect(.{ .x = seg3.x + seg3.w - line_w, .y = seg3.y, .w = line_w, .h = seg3.h }, hub_ink);
        }

        // Hub bottom strain-relief boot
        c.fillRect(hub_boot_rect, surface_bg);
        if (hub_hovered) {
            c.fillRect(hub_boot_rect, accent.withAlpha(0.20));
        }
        strokeRectPx(c, hub_boot_rect, line_w, hub_ink);
    }

    // 3. Three-Port USB Hub with Ethernet body (not highlighted when hovering USB hub cable/plug)
    c.fillRoundedRect(hub_r, .all(2.2 * s), surface_bg);
    c.fillRoundedRect(hub_r, .all(2.2 * s), ink.withAlpha(0.05));
    strokeRoundedRectPx(c, hub_r, .all(2.2 * s), heavy_w, ink);

    // Draw the 3 USB-A ports and 1 RJ45 Ethernet port along the top edge of the hub
    const ports = [_]struct { rect: board.Rect, target: ?InteractiveTarget, is_eth: bool }{
        .{ .rect = hl.kbd_port_rect, .target = .usb_keyboard, .is_eth = false },
        .{ .rect = hl.mouse_port_rect, .target = .usb_mouse, .is_eth = false },
        .{ .rect = hl.spare_port_rect, .target = null, .is_eth = false },
        .{ .rect = hl.eth_port_rect, .target = .ethernet, .is_eth = true },
    };
    for (ports) |p| {
        const pr: Rect = .{
            .x = tx + p.rect.x * s,
            .y = ty + p.rect.y * s,
            .w = p.rect.w * s,
            .h = p.rect.h * s,
        };
        const p_hovered = (p.target != null and hovered_target == p.target);
        const p_ink = if (p_hovered) accent else ink;
        if (p_hovered) {
            c.fillRoundedRect(pr, .all(0.4 * s), accent.withAlpha(0.22));
        }
        strokeRoundedRectPx(c, pr, .all(0.4 * s), line_w, p_ink);
        const depth = (if (p.is_eth) @as(f32, 2.2) else @as(f32, 1.4)) * s;
        const slot: Rect = .{
            .x = pr.x + pr.w * 0.2,
            .y = pr.y + 0.8 * s,
            .w = pr.w * 0.6,
            .h = depth,
        };
        strokeRectPx(c, slot, line_w, p_ink);
    }

    // 4. Downstream plugs & cables plugged into the top of the USB Hub (Keyboard, Mouse, Ethernet)
    const min_y = ty + HubLayout.top_cable_min_y * s;

    const kbd_r: Rect = .{
        .x = tx + hl.kbd_port_rect.x * s,
        .y = ty + hl.kbd_port_rect.y * s,
        .w = hl.kbd_port_rect.w * s,
        .h = hl.kbd_port_rect.h * s,
    };
    const kbd_hov = (hovered_target == .usb_keyboard);
    drawTopPlugAndCable(
        c,
        kbd_r,
        min_y,
        s,
        if (kbd_hov) accent else ink,
        accent,
        surface_bg,
        .keyboard,
        status.usb_keyboard_connected,
        kbd_hov,
    );

    const mouse_r: Rect = .{
        .x = tx + hl.mouse_port_rect.x * s,
        .y = ty + hl.mouse_port_rect.y * s,
        .w = hl.mouse_port_rect.w * s,
        .h = hl.mouse_port_rect.h * s,
    };
    const mouse_hov = (hovered_target == .usb_mouse);
    drawTopPlugAndCable(
        c,
        mouse_r,
        min_y,
        s,
        if (mouse_hov) accent else ink,
        accent,
        surface_bg,
        .mouse,
        status.usb_mouse_connected,
        mouse_hov,
    );

    const eth_r: Rect = .{
        .x = tx + hl.eth_port_rect.x * s,
        .y = ty + hl.eth_port_rect.y * s,
        .w = hl.eth_port_rect.w * s,
        .h = hl.eth_port_rect.h * s,
    };
    const eth_hov = (hovered_target == .ethernet);
    drawTopPlugAndCable(
        c,
        eth_r,
        min_y,
        s,
        if (eth_hov) accent else ink,
        accent,
        surface_bg,
        .lan,
        status.ethernet_connected,
        eth_hov,
    );
}

test "every board offers its connectors, and what is plugged into them" {
    for (board.BoardModel.all) |model| {
        const b = model.drawing();
        const r = boardBoundsWithPeripherals(b);
        var found: std.EnumSet(InteractiveTarget) = .empty;
        var y = r.y;
        while (y < r.y + r.h) : (y += 0.5) {
            var x = r.x;
            while (x < r.x + r.w) : (x += 0.5) {
                if (targetAt(b, .{ x, y })) |t| found.insert(t);
            }
        }
        if (model.isMicrocontroller()) {
            // Its USB socket, for power: none of a computer's connectors
            var expected: std.EnumSet(InteractiveTarget) = .empty;
            expected.insert(.power);
            try std.testing.expect(found.eql(expected));
            continue;
        }
        for ([_]InteractiveTarget{ .hdmi, .power, .usb_keyboard, .usb_mouse, .ethernet }) |t| {
            if (!found.contains(t)) {
                std.debug.print("{s} has no {s}\n", .{ @tagName(model), @tagName(t) });
                return error.TestUnexpectedResult;
            }
        }
        // A hub is plugged into boards without their own USB ports.
        try std.testing.expectEqual(HubLayout.forBoard(b).has_external_hub, found.contains(.usb_hub));
        // The Touch Display's ribbon, on boards with the display connector.
        try std.testing.expectEqual(model.hasDisplayConnector(), found.contains(.dsi));
    }
}

test "the ribbon runs from the display connector, folds, and runs down off the drawing" {
    const b = board.BoardModel.pi_3_b_plus.drawing();
    const hl = HubLayout.forBoard(b);
    const conn = for (b.parts) |p| {
        if (p.kind == .display) break p.rect;
    } else return error.TestUnexpectedResult;
    const rb = Ribbon.forConnector(conn, true, hl.bottom_cable_max_y);
    const mid_y = rb.top + rb.width / 2;
    // Across, from the connector to the fold
    try std.testing.expect(rb.contains(.{ conn.x, mid_y }));
    // Down, off the bottom of the drawing, within its bounds
    try std.testing.expect(rb.contains(.{ rb.fold_x - rb.down_width / 2, hl.bottom_cable_max_y - 0.5 }));
    try std.testing.expect(!rb.contains(.{ rb.fold_x - rb.down_width - 0.5, hl.bottom_cable_max_y - 0.5 }));
    try std.testing.expect(rb.down_width < rb.width);
    // Not past the fold's outside corner
    try std.testing.expect(!rb.contains(.{ rb.fold_x - rb.down_width + 0.5, rb.top + 0.5 }));
    // Pulled out, its end is clear of the connector
    try std.testing.expect(Ribbon.forConnector(conn, false, hl.bottom_cable_max_y).end_x < conn.x);
}

test "a Pico 2 is drawn to the same scale as a Pi Zero" {
    const box: Rect = .{ .x = 0, .y = 0, .w = 900, .h = 300 };
    const zero = boardTransform(board.BoardModel.pi_zero.drawing(), box);
    const pico = boardTransform(board.BoardModel.pico_2.drawing(), box);
    try std.testing.expectEqual(zero.scale, pico.scale);
}

test "a line lands on whole pixels" {
    // One pixel across, a line is centred on its edge, so the edge belongs half a pixel off a
    // whole one; two across, on the whole one. Either way it covers pixels and not halves.
    try std.testing.expectEqual(@as(f32, 10.5), alignEdge(10.3, 1));
    try std.testing.expectEqual(@as(f32, 10.5), alignEdge(10.7, 1));
    try std.testing.expectEqual(@as(f32, 11), alignEdge(10.7, 2));
    try std.testing.expectEqual(@as(f32, 10), alignEdge(10.3, 2));

    // A part's rectangle, off the grid as millimetres leave it, put back on it
    const r = alignedRect(.{ .x = 12.4, .y = 7.8, .w = 20.3, .h = 9.1 }, 1);
    try std.testing.expectEqual(@as(f32, 12.5), r.x);
    try std.testing.expectEqual(@as(f32, 7.5), r.y);
    try std.testing.expectEqual(@as(f32, 20), r.w);
    try std.testing.expectEqual(@as(f32, 9), r.h);

    // Narrower than the line it is drawn with, it stays as wide as the line
    const thin = alignedRect(.{ .x = 3.1, .y = 3.1, .w = 0.2, .h = 0.2 }, 2);
    try std.testing.expectEqual(@as(f32, 2), thin.w);
    try std.testing.expectEqual(@as(f32, 2), thin.h);
}

test "a 400 is drawn as the band of itself its sockets are in, not as a whole keyboard" {
    const b = &board.pi400;
    // The board is 122 mm deep and only the first 24 of it is drawn
    try std.testing.expectEqual(@as(f32, 122), b.height);
    try std.testing.expectEqual(@as(f32, 24), b.drawnHeight());
    try std.testing.expect(b.socketsOnBack());

    // Every socket and the header are inside the band
    for (b.parts) |p| {
        if (p.kind == .keys) continue;
        try std.testing.expect(p.rect.y + p.rect.h <= b.drawnHeight());
    }

    // Which is what it is framed to, so its sockets come out the size other boards' do rather
    // than a tenth of it
    const bounds = boardBoundsWithPeripherals(b);
    try std.testing.expect(bounds.h < b.height);
    const pi4 = boardBoundsWithPeripherals(&board.pi4_b);
    try std.testing.expect(bounds.h < 2 * pi4.h);

    // And there is room below it for the devices on its header, where they do not cross the
    // cables coming down into its sockets
    try std.testing.expect(bounds.y + bounds.h >= b.drawnHeight() - HubLayout.devices_min_y);
    try std.testing.expect(bounds.y <= -HubLayout.back_ext_mm);
}

test "every board drawn whole is framed to the whole of it" {
    for ([_]*const board.Board{ &board.pi4_b, &board.pi_zero, &board.pi3_b_plus }) |b| {
        try std.testing.expectEqual(b.height, b.drawnHeight());
        try std.testing.expect(!b.socketsOnBack());
    }
}
