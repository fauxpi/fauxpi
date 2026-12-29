//! Board drawings for the emulated Raspberry Pi models: each board's outline,
//! its mounting holes, and its parts (chips, connectors, and LEDs), in
//! millimetres from the board's top left corner, seen from above with the
//! GPIO header along the top edge. Parts on the underside are drawn as
//! outlines.

const std = @import("std");
const BoardClocks = @import("../bcm283x/mailbox.zig").BoardClocks;

pub const Rect = struct { x: f32, y: f32, w: f32, h: f32 };

/// What a part is, which says how it is drawn and what it does.
pub const Kind = enum {
    /// The system on a chip: the processor and graphics.
    soc,
    /// The processor with its memory stacked on top.
    soc_with_ram,
    ram,
    /// USB hub and Ethernet adapter.
    usb_ethernet,
    /// Wi-Fi and Bluetooth (in a metal can, or bare).
    wireless,
    wireless_can,
    antenna,
    /// Power management.
    pmic,
    gpio,
    /// GPIO holes with no header fitted (the Zeros').
    gpio_holes,
    usb,
    usb_double,
    /// A micro USB port for data (the Zeros' USB On-The-Go).
    usb_otg,
    power,
    ethernet,
    hdmi,
    mini_hdmi,
    /// The 4 B's pair of HDMI sockets, smaller again than a Zero's mini one.
    micro_hdmi,
    /// 3.5 mm jack: sound, and composite video on later boards.
    audio,
    camera,
    display,
    micro_sd,
    /// Green activity LED (blinks on SD card activity).
    act_led,
    /// Red 5V power LED.
    pwr_led,
    /// A row of castellated pads along an edge (the Pico's pins).
    castellated,
    /// A push button (the Pico's BOOTSEL).
    button,
    /// Flash memory.
    flash,
    /// A debug port (SWD): its pads, in a row (`Part.pins`).
    debug,
    /// A keyboard's keys (the 400's), as the rows they are in.
    keys,
};

pub const Part = struct {
    kind: Kind,
    rect: Rect,
    /// Under the board.
    underside: bool = false,
    /// A metal lid (the B0 chips' heat spreader).
    lidded: bool = false,
    /// Which edge its opening faces, for connectors: for drawing the
    /// opening.
    faces: ?Edge = null,
    /// A header's pins: columns and rows.
    pins: [2]u8 = .{ 0, 0 },
    /// For a row of pins: their numbers, shown beside them.
    numbers: ?Numbering = null,
    /// Which one it is, where a board has more than one of a kind: a Pi 4's two HDMI sockets
    /// are HDMI0 and HDMI1, and plug in one at a time.
    index: u8 = 0,
};

/// The `n`th of its kind, for a board with more than one.
fn nth(p: Part, n: u8) Part {
    var q = p;
    q.index = n;
    return q;
}

/// A row of pins' numbers: the first's (the leftmost's), what each next adds, and the edge of the
/// row they are shown past.
pub const Numbering = struct { first: u8, step: i8, side: Edge };

pub const Edge = enum { top, bottom, left, right };

pub const Board = struct {
    width: f32,
    height: f32,
    corner: f32 = 3,
    holes: []const [2]f32,
    hole_diameter: f32 = 2.75,
    /// How deep a band of it, from its back edge, is drawn; zero to draw it whole. See
    /// `drawnHeight`.
    shown_h: f32 = 0,
    parts: []const Part,

    /// The area drawn: the board, and what sticks out past its edges.
    /// How deep a band of the board, from its back edge, is worth drawing: zero for a board
    /// drawn whole. A Pi 400 is a keyboard with a Pi along its back edge, and all a window has
    /// to show is that edge — drawn whole, the sockets come out a tenth the size they are on
    /// every other board.
    pub fn drawnHeight(b: *const Board) f32 {
        return if (b.shown_h > 0) b.shown_h else b.height;
    }

    /// Whether its sockets are along its back edge, plugged into from above (a Pi 400's are).
    pub fn socketsOnBack(b: *const Board) bool {
        for (b.parts) |p| {
            if (p.faces == .top) return true;
        }
        return false;
    }

    pub fn bounds(b: *const Board) Rect {
        var x0: f32 = 0;
        var y0: f32 = 0;
        var x1: f32 = b.width;
        var y1: f32 = b.drawnHeight();
        for (b.parts) |p| {
            x0 = @min(x0, p.rect.x);
            y0 = @min(y0, p.rect.y);
            x1 = @max(x1, p.rect.x + p.rect.w);
            // (Of a board drawn as a band of itself, only what is in the band)
            if (p.rect.y < y1) y1 = @max(y1, @min(p.rect.y + p.rect.h, b.drawnHeight()));
        }
        return .{ .x = x0, .y = y0, .w = x1 - x0, .h = y1 - y0 };
    }
};

/// A part centred at (`cx`, `cy`).
fn at(kind: Kind, cx: f32, cy: f32, w: f32, h: f32) Part {
    return .{ .kind = kind, .rect = .{ .x = cx - w / 2, .y = cy - h / 2, .w = w, .h = h } };
}

fn chip(kind: Kind, cx: f32, cy: f32, size: f32) Part {
    return at(kind, cx, cy, size, size);
}

fn lidded(p: Part) Part {
    var q = p;
    q.lidded = true;
    return q;
}

fn under(p: Part) Part {
    var q = p;
    q.underside = true;
    return q;
}

fn facing(p: Part, e: Edge) Part {
    var q = p;
    q.faces = e;
    return q;
}

fn header(kind: Kind, cx: f32, cy: f32, cols: u8) Part {
    var p = at(kind, cx, cy, @as(f32, @floatFromInt(cols)) * 2.54, 5.08);
    p.pins = .{ cols, 2 };
    return p;
}

// --- The B+ layout (85 × 56): the 1 B+ and 3 B+ -------------------------------

const b_plus_holes = [_][2]f32{ .{ 3.5, 3.5 }, .{ 61.5, 3.5 }, .{ 3.5, 52.5 }, .{ 61.5, 52.5 } };

/// The connectors of the B+ layout and the A+ layout: GPIO, power, HDMI,
/// audio and video, camera, display, microSD card (underneath), and ACT/PWR LEDs.
fn plusConnectors() [9]Part {
    return .{
        header(.gpio, 32.5, 3.5, 20),
        facing(at(.power, 10.6, 54.1, 7.6, 5.6), .bottom),
        facing(at(.hdmi, 32, 51.75, 15.2, 11.5), .bottom),
        facing(at(.audio, 53.5, 50.5, 7, 14), .bottom),
        at(.camera, 45, 44.5, 4, 22),
        at(.display, 3.6, 28, 4, 22),
        under(facing(at(.micro_sd, 6.5, 28, 15, 12), .left)),
        at(.act_led, 2.0, 43.0, 1.8, 1.2),
        at(.pwr_led, 2.0, 46.2, 1.8, 1.2),
    };
}

fn bPlus(comptime extra: []const Part) [12 + extra.len]Part {
    return plusConnectors() ++ [_]Part{
        facing(at(.usb_double, 78.4, 9, 17.4, 13.1), .right),
        facing(at(.usb_double, 78.4, 27, 17.4, 13.1), .right),
        facing(at(.ethernet, 76.3, 45.75, 21.6, 15.9), .right),
    } ++ extra[0..extra.len].*;
}

pub const pi1_b_plus: Board = .{ .width = 85, .height = 56, .holes = &b_plus_holes, .parts = &bPlus(&.{
    chip(.soc_with_ram, 27, 24.6, 12),
    chip(.usb_ethernet, 60, 22.3, 9),
}) };

pub const pi3_b_plus: Board = .{ .width = 85, .height = 56, .holes = &b_plus_holes, .parts = &bPlus(&.{
    lidded(chip(.soc, 27, 24.6, 14)),
    under(chip(.ram, 27, 24.6, 12)),
    chip(.usb_ethernet, 60, 22.3, 9),
    at(.wireless_can, 13.5, 11.5, 12, 10),
    chip(.pmic, 15.5, 37, 5),
}) };

// --- The 4 B layout (85 × 56) ----------------------------------------------------
//
// The same outline and mounting holes as a B+, with the connectors moved about: Ethernet and
// USB have swapped ends, the one full-size HDMI has become two micro ones, and the power is a
// USB-C socket.
//
// Along the bottom these are the mechanical drawing's own chain, which runs from the 3.5 hole:
// +7.7 to the power, +14.8 to the first HDMI, +13.5 to the second, +7.5 to the camera; the AV
// jack sits 6 back from the 61.5 hole. A Pi 4's camera is not where a B+'s is. The SoC is
// the drawing's 25.75 from that same hole, and the RAM beside it, not where a B+ has them.

pub const pi4_b: Board = .{
    .width = 85,
    .height = 56,
    .holes = &b_plus_holes,
    .parts = &[_]Part{
        header(.gpio, 32.5, 3.5, 20),
        facing(at(.power, 11.2, 54.1, 9, 4.4), .bottom),
        facing(at(.micro_hdmi, 26, 53.3, 7.8, 5.4), .bottom),
        nth(facing(at(.micro_hdmi, 39.5, 53.3, 7.8, 5.4), .bottom), 1),
        facing(at(.audio, 55.5, 50.5, 7, 14), .bottom),
        at(.camera, 47, 44.5, 4, 22),
        at(.display, 3.6, 28, 4, 22),
        under(facing(at(.micro_sd, 6.5, 28, 15, 12), .left)),
        at(.act_led, 2.0, 43.0, 1.8, 1.2),
        at(.pwr_led, 2.0, 46.2, 1.8, 1.2),
        // Ethernet is at this end now, with the two pairs of USB sockets below it
        facing(at(.ethernet, 76.3, 10.25, 21.6, 15.9), .right),
        facing(at(.usb_double, 78.4, 27, 17.4, 13.1), .right),
        facing(at(.usb_double, 78.4, 45, 17.4, 13.1), .right),
        lidded(chip(.soc, 29.25, 24.6, 15)),
        chip(.ram, 45, 24.6, 10),
        at(.wireless_can, 13.5, 11.5, 12, 10),
        chip(.pmic, 15.5, 37, 5),
        // The VL805, which puts the USB sockets on the PCIe bus rather than on the SoC
        chip(.usb_ethernet, 62, 32, 8),
    },
};

// --- The 400 (286 × 122): a 4 B in a keyboard ------------------------------------
//
// Not a bare board, the whole computer: drawn from above with the keys towards the viewer and
// every socket along the back edge, which is the edge its GPIO header is on too.
//
// Raspberry Pi publishes no mechanical drawing of a 400 -- the one its datasheets had is gone --
// and the only figure given for it is "286 mm x 122 mm x 23 mm (maximum)". What is here is
// measured off the two drawings in its product brief and scaled to that width. The keys come from
// its top view, which is drawn to scale: that view's own proportions come out at 2.341 against
// the 2.344 those dimensions give. The sockets come from its view of the back edge, mirrored,
// that one being drawn from behind. The back edge's drawing is not dimensioned, so the sockets
// are where it puts them rather than where a drawing would: its Ethernet socket measures 13.9
// across where a real one is nearer 16.

pub const pi400: Board = .{
    .width = 286,
    .height = 122,
    // The sockets reach 16.2 mm in from the back edge and the GPIO header 7.6 mm, so this is
    // all of them with a few millimetres of board under them. The rest — the keyboard — is
    // faded off rather than drawn: there is nothing on it to plug anything into.
    .shown_h = 24,
    .corner = 6,
    // A keyboard, with nothing to screw it to
    .holes = &.{},
    .parts = &[_]Part{
        // Along the back, left to right as it sits in front of you, each standing 0.3 proud of the
        // edge as the other boards' do. What is drawn is the opening in the case, not the socket
        // behind it: an Ethernet or USB socket is longer than the 11.7 the keys start at, and on a
        // 400 it does lie under them.
        facing(at(.ethernet, 54.3, 4.7, 13.9, 10.0), .top),
        facing(at(.usb, 73.4, 4.2, 14.2, 9.0), .top),
        facing(at(.usb, 90.9, 4.2, 14.2, 9.0), .top),
        facing(at(.usb, 108.4, 4.2, 14.2, 9.0), .top),
        facing(at(.power, 125.5, 1.9, 9.3, 4.4), .top),
        // HDMI0 is the socket by the power, as it is on a 4 B
        facing(at(.micro_hdmi, 140.6, 2.4, 8.3, 5.4), .top),
        nth(facing(at(.micro_hdmi, 154.0, 2.4, 8.3, 5.4), .top), 1),
        facing(at(.micro_sd, 167.7, 5.2, 12.3, 11), .top),
        // The header lies flat, poking out of the case rather than standing on a board
        header(.gpio, 206.5, 2.54, 20),
        at(.keys, 142.95, 63.45, 271.8, 103.5),
    },
};

// --- The A+ layout (65 × 56): the 1 A+ and 3 A+ ---------------------------------

fn aPlus(comptime extra: []const Part) [10 + extra.len]Part {
    return plusConnectors() ++ [_]Part{
        facing(at(.usb, 60.2, 24.55, 14, 13.1), .right),
    } ++ extra[0..extra.len].*;
}

pub const pi1_a_plus: Board = .{ .width = 65, .height = 56, .holes = &b_plus_holes, .parts = &aPlus(&.{
    chip(.soc_with_ram, 27, 24.6, 12),
}) };

pub const pi3_a_plus: Board = .{ .width = 65, .height = 56, .holes = &b_plus_holes, .parts = &aPlus(&.{
    lidded(chip(.soc, 27, 24.6, 14)),
    under(chip(.ram, 27, 24.6, 12)),
    at(.wireless_can, 13.5, 11.5, 12, 10),
    chip(.pmic, 15.5, 37, 5),
}) };

// --- The Zero layout (65 × 30) ---------------------------------------------------

const zero_holes = [_][2]f32{ .{ 3.5, 3.5 }, .{ 61.5, 3.5 }, .{ 3.5, 26.5 }, .{ 61.5, 26.5 } };

fn zero(comptime extra: []const Part) [7 + extra.len]Part {
    return [_]Part{
        header(.gpio_holes, 32.5, 3.5, 20),
        facing(at(.mini_hdmi, 12.4, 26.9, 11.2, 7.5), .bottom),
        facing(at(.usb_otg, 41.4, 28.1, 7.6, 5.6), .bottom),
        facing(at(.power, 54, 28.1, 7.6, 5.6), .bottom),
        facing(at(.micro_sd, 6.75, 13.3, 13.5, 11.5), .left),
        at(.camera, 63.2, 15, 3.6, 17),
        at(.act_led, 59.2, 22.5, 1.8, 1.2),
    } ++ extra[0..extra.len].*;
}

pub const pi_zero: Board = .{ .width = 65, .height = 30, .holes = &zero_holes, .parts = &zero(&.{
    chip(.soc_with_ram, 25.5, 17, 12),
}) };

pub const pi_zero_w: Board = .{ .width = 65, .height = 30, .holes = &zero_holes, .parts = &zero(&.{
    chip(.soc_with_ram, 25.5, 17, 12),
    chip(.wireless, 40, 18, 5),
    at(.antenna, 26, 27.5, 9, 3),
}) };

pub const pi_zero_2_w: Board = .{ .width = 65, .height = 30, .holes = &zero_holes, .parts = &zero(&.{
    chip(.soc_with_ram, 27, 17, 14),
    at(.wireless_can, 42, 14.5, 11, 10),
}) };

// --- The Pico layout (51 × 21), with its USB socket on the right -----------------

fn castellated(cx: f32, cy: f32, cols: u8, rows: u8) Part {
    var p = at(.castellated, cx, cy, @as(f32, @floatFromInt(cols)) * 2.54, @as(f32, @floatFromInt(rows)) * 2.54);
    p.pins = .{ cols, rows };
    return p;
}

/// The Pico's header pins, along its top edge (1 to 20, from its USB socket) and bottom edge (21
/// to 40, to its USB socket), numbered by them.
const pico_top_pins = numbered(castellated(25.5, 1.61, 20, 1), .{ .first = 20, .step = -1, .side = .top });
const pico_bottom_pins = numbered(castellated(25.5, 19.39, 20, 1), .{ .first = 21, .step = 1, .side = .bottom });

fn numbered(p: Part, n: Numbering) Part {
    var q = p;
    q.numbers = n;
    return q;
}

const pico_holes = [_][2]f32{ .{ 2, 4.8 }, .{ 2, 16.2 }, .{ 49, 4.8 }, .{ 49, 16.2 } };

// (Where the Pico series' pinout diagrams have their parts: their flash, beside their BOOTSEL
// button, by their LED at the USB socket's end)

/// The debug pads (SWD) at the end away from the USB socket, castellated as its pins are.
const pico_debug_pads = castellated(1.4, 10.5, 1, 3);

pub const pico_2: Board = .{ .width = 51, .height = 21, .corner = 1, .hole_diameter = 2.1, .holes = &pico_holes, .parts = &.{
    pico_top_pins,
    pico_bottom_pins,
    pico_debug_pads,
    chip(.soc, 25, 10.5, 7),
    at(.flash, 31.9, 6.3, 3, 2),
    at(.button, 39, 7, 4.5, 3.4),
    chip(.pmic, 40.1, 13.4, 2.5),
    at(.act_led, 46.2, 4.8, 0.8, 1.6),
    facing(at(.power, 49.6, 10.5, 5.6, 8), .right),
} };

/// The Pico: the Pico 2's layout, near enough.
pub const pico: Board = .{ .width = 51, .height = 21, .corner = 1, .hole_diameter = 2.1, .holes = &pico_holes, .parts = &.{
    pico_top_pins,
    pico_bottom_pins,
    pico_debug_pads,
    chip(.soc, 25.5, 10.5, 7),
    at(.flash, 32.4, 6.65, 3, 2),
    at(.button, 39.5, 6.9, 4, 3.1),
    chip(.pmic, 40.6, 13.4, 2.5),
    at(.act_led, 46.7, 4.7, 1, 1.5),
    facing(at(.power, 49.6, 10.5, 5.6, 8), .right),
} };

/// The Pico W: its CYW43439 (under its can) towards the end away from its USB socket (and its
/// antenna, just board, past it), and its debug port (SWD) in front of the can.
pub const pico_w: Board = .{ .width = 51, .height = 21, .corner = 1, .hole_diameter = 2.1, .holes = &pico_holes, .parts = &pico_w_parts };

const pico_w_parts = [_]Part{
    pico_top_pins,
    pico_bottom_pins,
    at(.wireless_can, 13.1, 10.6, 10.1, 11.1),
    debugPort(19.75, 13.7, 3),
    chip(.soc, 27.1, 10.9, 7),
    at(.flash, 34, 7.05, 2, 3),
    at(.button, 39.4, 7.05, 4, 3.1),
    at(.pmic, 40.5, 13.1, 2.5, 3.3),
    at(.act_led, 46.5, 4.8, 1, 1.5),
    facing(at(.power, 49.6, 10.5, 5.6, 8), .right),
};

/// The Pico 2 W: laid out as the Pico W is.
pub const pico_2_w: Board = .{ .width = 51, .height = 21, .corner = 1, .hole_diameter = 2.1, .holes = &pico_holes, .parts = &pico_w_parts };

/// A debug port of `pads` pads, across the board at (`cx`, `cy`).
fn debugPort(cx: f32, cy: f32, pads: u8) Part {
    var p = at(.debug, cx, cy, 2.2, @as(f32, @floatFromInt(pads)) * 2.6);
    p.pins = .{ 1, pads };
    return p;
}

pub const BoardModel = enum {
    pi_1_a_plus,
    pi_1_b_plus,
    pi_3_a_plus,
    pi_3_b_plus,
    pi_4_b,
    pi_400,
    pi_zero,
    pi_zero_w,
    pi_zero_2_w,
    pico,
    pico_w,
    pico_2,
    pico_2_w,

    pub const all = [_]BoardModel{
        .pi_1_a_plus,
        .pi_1_b_plus,
        .pi_3_a_plus,
        .pi_3_b_plus,
        .pi_4_b,
        .pi_400,
        .pi_zero,
        .pi_zero_w,
        .pi_zero_2_w,
        .pico,
        .pico_w,
        .pico_2,
        .pico_2_w,
    };

    /// A microcontroller board (an RP2040's or RP2350's): it runs firmware from its flash, not
    /// an SD card.
    pub fn isMicrocontroller(self: BoardModel) bool {
        return switch (self) {
            .pico, .pico_w, .pico_2, .pico_2_w => true,
            else => false,
        };
    }

    /// The chip whose buses devices are attached to.
    pub fn chip(self: BoardModel) @import("../devices/pin_devices.zig").Chip {
        return if (self.isMicrocontroller()) .rp2 else .bcm283x;
    }

    pub fn windowTitle(self: BoardModel) []const u8 {
        return switch (self) {
            .pi_1_a_plus => "Raspberry Pi 1 Model A+",
            .pi_1_b_plus => "Raspberry Pi 1 Model B+",
            .pi_3_a_plus => "Raspberry Pi 3 Model A+",
            .pi_3_b_plus => "Raspberry Pi 3 Model B+",
            .pi_4_b => "Raspberry Pi 4 Model B",
            .pi_400 => "Raspberry Pi 400",
            .pi_zero => "Raspberry Pi Zero",
            .pi_zero_w => "Raspberry Pi Zero W",
            .pi_zero_2_w => "Raspberry Pi Zero 2 W",
            .pico => "Raspberry Pi Pico",
            .pico_w => "Raspberry Pi Pico W",
            .pico_2 => "Raspberry Pi Pico 2",
            .pico_2_w => "Raspberry Pi Pico 2 W",
        };
    }

    pub fn dtModel(self: BoardModel) []const u8 {
        return switch (self) {
            .pi_1_a_plus => "Raspberry Pi Model A Plus Rev 1.1",
            .pi_1_b_plus => "Raspberry Pi Model B Plus Rev 1.2",
            .pi_3_a_plus => "Raspberry Pi 3 Model A Plus Rev 1.0",
            .pi_3_b_plus => "Raspberry Pi 3 Model B Plus Rev 1.3",
            .pi_4_b => "Raspberry Pi 4 Model B Rev 1.1",
            .pi_400 => "Raspberry Pi 400 Rev 1.0",
            .pi_zero => "Raspberry Pi Zero Rev 1.3",
            .pi_zero_w => "Raspberry Pi Zero W Rev 1.1",
            .pi_zero_2_w => "Raspberry Pi Zero 2 W Rev 1.0",
            .pico => "Raspberry Pi Pico",
            .pico_w => "Raspberry Pi Pico W",
            .pico_2 => "Raspberry Pi Pico 2",
            .pico_2_w => "Raspberry Pi Pico 2 W",
        };
    }

    pub fn boardRevision(self: BoardModel) u32 {
        return switch (self) {
            .pi_1_a_plus => 0x00900021,
            .pi_1_b_plus => 0x00900032,
            .pi_3_a_plus => 0x009020e0,
            .pi_3_b_plus => 0x00a020d3,
            // Type 0x11 (4 B), processor 3 (BCM2711), memory field 2 (1 GiB), revision 1.1
            .pi_4_b => 0x00a03111,
            // Type 0x13 (400), processor 3 (BCM2711), memory field 4 (4 GiB), revision 1.0. The
            // only code there is for a 400: unlike a 4 B, it was never sold with less.
            .pi_400 => 0x00c03130,
            .pi_zero => 0x00900093,
            .pi_zero_w => 0x009000c1,
            .pi_zero_2_w => 0x00902120,
            .pico, .pico_w, .pico_2, .pico_2_w => 0, // not Raspberry Pi computers
        };
    }

    /// SDRAM size: what the board revision code's memory-size field says (256 MiB << n), and no
    /// more than FauxPi's own bus memory can stand in for. A 400 is a 4 GiB board and that memory
    /// is a gibibyte, so this is where the two part company: the board says of itself what a real
    /// one says, and is given what there is. Handing the firmware the larger figure would have it
    /// tell the kernel about memory that is not there.
    pub fn ramBytes(self: BoardModel) u32 {
        const said: u64 = @as(u64, 256 * 1024 * 1024) << @intCast((self.boardRevision() >> 20) & 7);
        return @intCast(@min(said, @import("../bcm283x/bcm2835.zig").Bcm2835.BUS_RAM_SIZE));
    }

    /// The firmware's default clocks (`arm_freq`, `core_freq`, ... and their `_min`), in MHz.
    pub fn clocks(self: BoardModel) BoardClocks {
        return switch (self) {
            .pi_1_a_plus, .pi_1_b_plus => .{
                .arm = .mhz(700, 700),
                .core = .mhz(250, 250),
                .v3d = .mhz(250, 250),
                .h264 = .mhz(250, 250),
                .isp = .mhz(250, 250),
                .sdram = .mhz(400, 400),
            },
            .pi_zero, .pi_zero_w, .pico, .pico_w, .pico_2, .pico_2_w => .{
                .arm = .mhz(700, 1000),
                .core = .mhz(250, 400),
                .v3d = .mhz(250, 300),
                .h264 = .mhz(250, 300),
                .isp = .mhz(250, 300),
                .sdram = .mhz(400, 450),
            },
            .pi_zero_2_w => .{
                .arm = .mhz(600, 1000),
                .core = .mhz(250, 400),
                .v3d = .mhz(250, 300),
                .h264 = .mhz(250, 300),
                .isp = .mhz(250, 300),
                .sdram = .mhz(400, 450),
            },
            .pi_3_a_plus, .pi_3_b_plus => .{
                .arm = .mhz(600, 1400),
                .core = .mhz(250, 400),
                .v3d = .mhz(250, 400),
                .h264 = .mhz(250, 400),
                .isp = .mhz(250, 400),
                .sdram = .mhz(400, 500),
            },
            // A 400 is a 4 B clocked higher: the same chip, with a keyboard's worth of metal
            // around it to take the heat away.
            .pi_400 => .{
                .arm = .mhz(600, 1800),
                .core = .mhz(200, 500),
                .v3d = .mhz(270, 500),
                .h264 = .mhz(270, 500),
                .isp = .mhz(270, 500),
                .sdram = .mhz(3200, 3200),
            },
            // A 4 B idles its cores at 600 MHz and runs them at 1500, with LPDDR4 at 3200
            .pi_4_b => .{
                .arm = .mhz(600, 1500),
                .core = .mhz(200, 500),
                .v3d = .mhz(270, 500),
                .h264 = .mhz(270, 500),
                .isp = .mhz(270, 500),
                .sdram = .mhz(3200, 3200),
            },
        };
    }

    pub fn hasWireless(self: BoardModel) bool {
        return switch (self) {
            .pi_1_a_plus, .pi_1_b_plus, .pi_zero, .pico, .pico_2 => false,
            .pi_3_a_plus, .pi_3_b_plus, .pi_4_b, .pi_400, .pi_zero_w, .pi_zero_2_w, .pico_w, .pico_2_w => true,
        };
    }

    pub fn hasHeadphoneJack(self: BoardModel) bool {
        return switch (self) {
            .pi_1_a_plus, .pi_1_b_plus, .pi_3_a_plus, .pi_3_b_plus, .pi_4_b => true,
            // A 400 has no jack at all: it is the one Raspberry Pi computer with no analogue out.
            .pi_400, .pi_zero, .pi_zero_w, .pi_zero_2_w, .pico, .pico_w, .pico_2, .pico_2_w => false,
        };
    }

    pub fn hubKind(self: BoardModel) @import("../usb/hid.zig").HubKind {
        return switch (self) {
            .pi_1_b_plus => .lan9514,
            .pi_3_b_plus => .lan7515,
            .pi_1_a_plus, .pi_3_a_plus, .pi_4_b, .pi_400, .pi_zero, .pi_zero_w, .pi_zero_2_w, .pico, .pico_w, .pico_2, .pico_2_w => .external,
        };
    }

    pub fn usesExternalUsbHub(self: BoardModel) bool {
        return !self.hubKind().isBuiltIn();
    }

    /// Whether it has the DSI display connector (the Zeros have none).
    /// How many HDMI sockets the board has. A Pi 4 has two, told apart as HDMI0 and HDMI1;
    /// every other Pi has the one, which is just HDMI.
    pub fn hdmiPorts(self: BoardModel) u8 {
        return switch (self) {
            .pi_4_b, .pi_400 => 2,
            .pi_1_a_plus, .pi_1_b_plus, .pi_3_a_plus, .pi_3_b_plus, .pi_zero, .pi_zero_w, .pi_zero_2_w => 1,
            .pico, .pico_w, .pico_2, .pico_2_w => 0,
        };
    }

    pub fn hasDisplayConnector(self: BoardModel) bool {
        return switch (self) {
            .pi_1_a_plus, .pi_1_b_plus, .pi_3_a_plus, .pi_3_b_plus, .pi_4_b => true,
            // A 400 has neither the camera's connector nor the display's.
            .pi_400, .pi_zero, .pi_zero_w, .pi_zero_2_w, .pico, .pico_w, .pico_2, .pico_2_w => false,
        };
    }

    /// Which SoC it carries, which is what decides where the ARM sees the peripherals, how many
    /// cores there are and what collects the peripherals' interrupts.
    pub fn soc(self: BoardModel) @import("../bcm283x/bcm2835.zig").Bcm2835.SocKind {
        return switch (self) {
            .pi_4_b, .pi_400 => .bcm2711,
            .pi_3_a_plus, .pi_3_b_plus, .pi_zero_2_w => .bcm2837,
            .pi_1_a_plus, .pi_1_b_plus, .pi_zero, .pi_zero_w, .pico, .pico_w, .pico_2, .pico_2_w => .bcm2835,
        };
    }

    /// Whether its processor is an ARMv8 one, which is what says a 64-bit kernel can run on it
    /// and that the firmware looks for `kernel7.img` rather than `kernel.img`.
    pub fn isArmv8(self: BoardModel) bool {
        return self.soc().isMulticore();
    }

    pub fn drawing(self: BoardModel) *const Board {
        return forModel(self);
    }

    pub fn id(self: BoardModel) []const u8 {
        return switch (self) {
            .pi_1_a_plus => "pi_1_a_plus",
            .pi_1_b_plus => "pi_1_b_plus",
            .pi_3_a_plus => "pi_3_a_plus",
            .pi_3_b_plus => "pi_3_b_plus",
            .pi_4_b => "pi_4_b",
            .pi_400 => "pi_400",
            .pi_zero => "pi_zero",
            .pi_zero_w => "pi_zero_w",
            .pi_zero_2_w => "pi_zero_2_w",
            .pico => "pico",
            .pico_w => "pico_w",
            .pico_2 => "pico_2",
            .pico_2_w => "pico_2_w",
        };
    }

    pub fn fromId(s: []const u8) ?BoardModel {
        for (all) |bm| {
            if (std.mem.eql(u8, s, bm.id()) or std.mem.eql(u8, s, bm.windowTitle())) return bm;
        }
        return null;
    }
};

/// Returns the board drawing for `bm`.
pub fn forModel(bm: BoardModel) *const Board {
    return switch (bm) {
        .pi_1_a_plus => &pi1_a_plus,
        .pi_1_b_plus => &pi1_b_plus,
        .pi_3_a_plus => &pi3_a_plus,
        .pi_3_b_plus => &pi3_b_plus,
        .pi_4_b => &pi4_b,
        .pi_400 => &pi400,
        .pi_zero => &pi_zero,
        .pi_zero_w => &pi_zero_w,
        .pi_zero_2_w => &pi_zero_2_w,
        .pico => &pico,
        .pico_w => &pico_w,
        .pico_2 => &pico_2,
        .pico_2_w => &pico_2_w,
    };
}

const testing = std.testing;

test "a 400 is a 4 GiB board, and is given the memory there is" {
    const m = BoardModel.pi_400;
    // The only revision code a 400 has: it was never sold with less than 4 GiB, so unlike a 4 B
    // there is no smaller one of its own to use.
    try std.testing.expectEqual(@as(u32, 0x00c03130), m.boardRevision());
    try std.testing.expectEqual(@as(u32, 4), (m.boardRevision() >> 20) & 7);
    // What it is given is what FauxPi has to give, which is where it and a real one part company
    try std.testing.expectEqual(@as(u32, 1024 * 1024 * 1024), m.ramBytes());
    // And its chip is a 4 B's, with two HDMI sockets and none of the connectors it dropped
    try std.testing.expectEqual(BoardModel.pi_4_b.soc(), m.soc());
    try std.testing.expectEqual(@as(u8, 2), m.hdmiPorts());
    try std.testing.expect(!m.hasDisplayConnector());
    try std.testing.expect(!m.hasHeadphoneJack());
    try std.testing.expect(m.isArmv8());
}

test "boards by their model" {
    try testing.expect(forModel(.pi_3_b_plus) == &pi3_b_plus);
    try testing.expect(forModel(.pi_3_a_plus) == &pi3_a_plus);
    try testing.expect(forModel(.pi_1_b_plus) == &pi1_b_plus);
    try testing.expect(forModel(.pi_1_a_plus) == &pi1_a_plus);
    try testing.expect(forModel(.pi_zero) == &pi_zero);
    try testing.expect(forModel(.pi_zero_w) == &pi_zero_w);
    try testing.expect(forModel(.pi_zero_2_w) == &pi_zero_2_w);
    try testing.expect(forModel(.pico) == &pico);
    try testing.expect(forModel(.pico_w) == &pico_w);
    try testing.expect(forModel(.pico_2) == &pico_2);
    try testing.expect(forModel(.pico_2_w) == &pico_2_w);

    // USB and Ethernet stick out past the edge.
    const r = pi3_b_plus.bounds();
    try testing.expect(r.w > 85 and r.x < 0);
}

test "board RAM sizes" {
    try std.testing.expectEqual(@as(u32, 1024 * 1024 * 1024), BoardModel.pi_3_b_plus.ramBytes());
    for ([_]BoardModel{ .pi_1_a_plus, .pi_1_b_plus, .pi_3_a_plus, .pi_zero, .pi_zero_w, .pi_zero_2_w }) |bm| {
        try std.testing.expectEqual(@as(u32, 512 * 1024 * 1024), bm.ramBytes());
    }
}

test "board ARM clocks" {
    try std.testing.expectEqual(@as(u32, 700_000_000), BoardModel.pi_1_b_plus.clocks().arm.max_hz);
    try std.testing.expectEqual(@as(u32, 1_000_000_000), BoardModel.pi_zero_w.clocks().arm.max_hz);
    try std.testing.expectEqual(@as(u32, 1_400_000_000), BoardModel.pi_3_b_plus.clocks().arm.max_hz);
    try std.testing.expectEqual(@as(u32, 600_000_000), BoardModel.pi_zero_2_w.clocks().arm.min_hz);
}

test "every part is on or at the edge of its board" {
    for (BoardModel.all) |bm| {
        const b = forModel(bm);
        for (b.parts) |p| {
            // Pads along an edge are on the board (or the edge's outline would be broken)
            if (p.kind == .castellated) try testing.expect(p.rect.x >= 0 and p.rect.y >= 0 and p.rect.x + p.rect.w <= b.width and p.rect.y + p.rect.h <= b.height);
            try testing.expect(p.rect.x + p.rect.w > 0 and p.rect.x < b.width);
            try testing.expect(p.rect.y + p.rect.h > 0 and p.rect.y < b.height);
            try testing.expect(p.rect.x >= -18 and p.rect.x + p.rect.w <= b.width + 3);
        }
    }
}

test "nothing is mounted through the pin header" {
    // The camera connector on a Pi 4 was once given the wireless can's y and came out across
    // the header, which the bounds test above could not see: it was still on the board.
    for (BoardModel.all) |bm| {
        const b = forModel(bm);
        const h = for (b.parts) |p| {
            if (p.kind == .gpio or p.kind == .gpio_holes) break p.rect;
        } else continue;
        for (b.parts) |p| {
            if (p.underside or p.kind == .gpio or p.kind == .gpio_holes) continue;
            const across_x = @max(p.rect.x, h.x) < @min(p.rect.x + p.rect.w, h.x + h.w);
            const across_y = @max(p.rect.y, h.y) < @min(p.rect.y + p.rect.h, h.y + h.h);
            if (across_x and across_y) {
                std.debug.print("{s}: {s} is across the pin header\n", .{ @tagName(bm), @tagName(p.kind) });
                return error.PartAcrossHeader;
            }
        }
    }
}
