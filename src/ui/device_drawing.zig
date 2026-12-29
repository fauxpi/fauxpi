//! The devices attached to a board's buses (a Pico's, or a Raspberry Pi's on its header), drawn
//! beside it: each a box with its
//! name and its bus, wired (in its bus's colour) to the pins the firmware has that bus on as it
//! runs; or, with the bus not set up, warned of. A box goes on the side of the board most of its
//! pins are on, over them, its wires fanning out to it without crossing.
const std = @import("std");
const canvas_mod = @import("canvas.zig");
const board = @import("board.zig");
const pin_devices = @import("../devices/pin_devices.zig");
const rp2 = @import("../rp2/rp2.zig");
const gpio_model = @import("gpio_model.zig");

const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Point = canvas_mod.Point;
const Theme = canvas_mod.Theme;
const Font = canvas_mod.Font;
const PinDevice = pin_devices.PinDevice;
const BusId = pin_devices.BusId;
const Chip = pin_devices.Chip;

pub const max_boxes = 8;
/// The index of the box to add a device with, drawn dotted where the next would go.
pub const add_index = max_boxes;
pub const add_label = "Add Device";
const max_wires = 6;

// Sizes, in board millimetres. A board is drawn to fit its panel and these are drawn at that
// same scale, so they are what a box's text is read at: big enough to read at a glance, which
// on a board as small as a Pico means a box deeper than the device it stands for.
const name_size: f32 = 3.7;
const label_size: f32 = 2.4;
const box_h: f32 = 9.4;
/// How far a box is from the board's edge, and the gap between boxes side by side.
const box_gap: f32 = 8;
const box_space: f32 = 2.5;
/// How far past the board's edge its pins' numbers go (the wires turn past them).
const numbers_h: f32 = 2.8;
/// Where wires from pins on the other side go round the board: past its left end.
const around_x: f32 = -3;

/// The colour a bus's wires are (the lighter of the pinout's colours for it).
pub fn busColour(bus: pin_devices.Bus) Color {
    return .rgb(switch (bus) {
        .uart => 0x9d89ce,
        .spi => 0xd83a94,
        .i2c => 0x439ed6,
        .gpio => 0x7aa95c,
        .bluetooth => 0x5a8cf0,
    });
}

/// A device's box, and its wires.
pub const Placed = struct {
    /// The device's index.
    index: usize,
    bus: BusId,
    rect: board.Rect,
    top: bool,
    name_buf: [16]u8 = undefined,
    name_len: usize = 0,
    wires: [max_wires]Wire = undefined,
    wire_count: usize = 0,

    pub fn name(p: *const Placed) []const u8 {
        return p.name_buf[0..p.name_len];
    }

    /// Whether its wires are named by the device's pin each is to: a device on one pin has the
    /// one wire, which the box it comes from already names.
    pub fn labelled(p: *const Placed) bool {
        return p.wire_count > 1;
    }

    /// From pin `pad` to the box at `x`, turning at `jog` (and from the board's other side, round
    /// its end at `round_x`, from `out_y` past its pins' numbers).
    pub const Wire = struct {
        label: []const u8,
        pad: [2]f32,
        /// Where the pin is, if not at `pad`: a Raspberry Pi's in its header's inner row, which
        /// it goes from diagonally to `pad`, between the outer row's pins.
        pin: ?[2]f32 = null,
        x: f32 = 0,
        jog: f32 = 0,
        around: ?struct { out_y: f32, round_x: f32 } = null,
    };
};

pub const Layout = struct {
    boxes: [max_boxes + 1]Placed = undefined,
    count: usize = 0,

    pub fn placed(l: *const Layout) []const Placed {
        return l.boxes[0..l.count];
    }

    /// How far its boxes reach around the board (in millimetres), to leave room for them: with
    /// none, nothing.
    pub fn bounds(l: *const Layout) ?board.Rect {
        if (l.count == 0) return null;
        var r = l.boxes[0].rect;
        for (l.placed()[1..]) |*p| {
            const x0 = @min(r.x, p.rect.x);
            const y0 = @min(r.y, p.rect.y);
            const x1 = @max(r.x + r.w, p.rect.x + p.rect.w);
            const y1 = @max(r.y + r.h, p.rect.y + p.rect.h);
            r = .{ .x = x0, .y = y0, .w = x1 - x0, .h = y1 - y0 };
        }
        return r;
    }

    /// Moves its boxes along the board by `dx` millimetres, their wires' ends with them: the
    /// wires still run to the pins, which stay where they are.
    pub fn shift(l: *Layout, dx: f32) void {
        for (l.boxes[0..l.count]) |*p| {
            p.rect.x += dx;
            for (p.wires[0..p.wire_count]) |*w| w.x += dx;
        }
    }

    /// The box at `mm`.
    pub fn at(l: *const Layout, mm: [2]f32) ?*const Placed {
        for (l.placed()) |*p| {
            const r = p.rect;
            if (mm[0] >= r.x and mm[0] <= r.x + r.w and mm[1] >= r.y and mm[1] <= r.y + r.h) return p;
        }
        return null;
    }
};

const Pad = struct { at: [2]f32, top: bool, pin: ?[2]f32 = null };

/// Where pin `gpio` is on board `b` (in millimetres), and whether on its top edge, if it is on its
/// header.
fn padOf(b: *const board.Board, gpio: u6) ?Pad {
    // A Raspberry Pi's 40-pin header, along its top edge: pin 1 at its left end, the odd pins
    // in the row nearer the board's middle, the even along its edge
    for (b.parts) |p| {
        if (p.kind != .gpio and p.kind != .gpio_holes) continue;
        const idx = for (gpio_model.header_40, 0..) |pin, i| {
            if (pin == .gpio and pin.gpio == gpio) break i;
        } else return null;
        const at: [2]f32 = .{ p.rect.x + (@as(f32, @floatFromInt(idx / 2)) + 0.5) * 2.54, p.rect.y + p.rect.h * (if (idx % 2 == 0) @as(f32, 0.75) else 0.25) };
        // (From the inner row, its wire goes up and right, then up between the outer row's pins)
        if (idx % 2 == 0) return .{ .at = .{ at[0] + 1.27, at[1] - 1.27 }, .top = true, .pin = at };
        return .{ .at = at, .top = true };
    }
    const number = rp2.Board.headerPin(gpio) orelse return null;
    for (b.parts) |p| {
        const nums = p.numbers orelse continue;
        const off = @as(i32, number) - nums.first;
        if (@rem(off, nums.step) != 0) continue;
        const col = @divTrunc(off, nums.step);
        if (col < 0 or col >= p.pins[0]) continue;
        return .{
            .at = .{ p.rect.x + (@as(f32, @floatFromInt(col)) + 0.5) * 2.54, p.rect.y + p.rect.h / 2 },
            .top = nums.side == .top,
        };
    }
    return null;
}

/// Where `devices` are drawn by board `b` (with `chip`'s pins), wired to `used` (the pins the
/// firmware has each bus on, by `BusId`); and (`add`) the box to add another with.
pub fn layout(b: *const board.Board, chip: Chip, devices: []const PinDevice, used: [BusId.all.len]u64, font: *const Font, add: bool) Layout {
    var l: Layout = .{};
    for (devices, 0..) |*d, i| {
        if (l.count == max_boxes) break;
        var p: Placed = .{ .index = i, .bus = d.bus, .top = true, .rect = undefined };
        var name_buf: [16]u8 = undefined;
        const nm = pin_devices.label(devices, i, &name_buf);
        @memcpy(p.name_buf[0..nm.len], nm);
        p.name_len = nm.len;

        // Its bus's pins (on the header), and the side most are on
        var pads: [max_wires]struct { pad: Pad, label: []const u8 } = undefined;
        var n: usize = 0;
        // (Not the GPIOs selecting the bus's other devices; and, selected by a GPIO, not the
        // bus's chip select, but that GPIO)
        var m = used[@backingInt(d.bus)];
        for (devices) |*o| if (o != d and o.bus == d.bus) if (o.cs orelse chip.defaultCs(o.bus)) |cs| {
            m &= ~(@as(u64, 1) << cs);
        };
        const d_cs = d.cs orelse chip.defaultCs(d.bus);
        if (d_cs) |cs| {
            var lines = m;
            while (lines != 0) : (lines &= lines - 1) {
                const pin: u6 = @intCast(@ctz(lines));
                if (std.mem.eql(u8, chip.lineLabel(d.bus, pin), "CS")) m &= ~(@as(u64, 1) << pin);
            }
            // (The bus's own CE0, once the bus is set up)
            if (d.cs != null or m != 0) m |= @as(u64, 1) << cs;
        }
        while (m != 0 and n < max_wires) {
            const pin: u6 = @intCast(@ctz(m));
            m &= m - 1;
            const pd = padOf(b, pin) orelse continue;
            pads[n] = .{ .pad = pd, .label = if (d_cs == pin) "CS" else chip.lineLabel(d.bus, pin) };
            n += 1;
        }
        // Its own pins
        for (d.ownLines()) |line| {
            if (n == max_wires) break;
            const pd = padOf(b, d.linePin(chip, line)) orelse continue;
            // (what the device calls it: a range finder's Trig and Echo, a stepper's IN1)
            pads[n] = .{ .pad = pd, .label = d.kind().lineLabel(line) };
            n += 1;
        }
        var on_top: usize = 0;
        for (pads[0..n]) |pd| {
            if (pd.pad.top) on_top += 1;
        }
        // Over the header, unless the board's sockets are along its back edge: there the space
        // above it is where their cables go, so the devices go below instead, clear of them.
        p.top = !b.socketsOnBack() and (n == 0 or on_top * 2 >= n);

        // Its wires: from the other side first (they come round the board's left end), then the
        // rest from the left
        var sum_x: f32 = 0;
        var near: f32 = 0;
        for (pads[0..n]) |pd| if (pd.pad.top != p.top) {
            p.wires[p.wire_count] = .{ .label = pd.label, .pad = pd.pad.at, .pin = pd.pad.pin, .around = .{
                .out_y = if (pd.pad.top) -numbers_h - 0.8 else b.drawnHeight() + numbers_h + 0.8,
                .round_x = around_x - @as(f32, @floatFromInt(p.wire_count)) * 0.8,
            } };
            p.wire_count += 1;
        };
        const first_near = p.wire_count;
        for (pads[0..n]) |pd| if (pd.pad.top == p.top) {
            p.wires[p.wire_count] = .{ .label = pd.label, .pad = pd.pad.at, .pin = pd.pad.pin };
            p.wire_count += 1;
            sum_x += pd.pad.at[0];
            near += 1;
        };
        std.mem.sort(Placed.Wire, p.wires[first_near..p.wire_count], {}, struct {
            fn lt(_: void, a: Placed.Wire, c: Placed.Wire) bool {
                return a.pad[0] < c.pad[0];
            }
        }.lt);

        // Wide enough for its name and bus, and for its wires' labels side by side
        // (A device on one pin has nothing to tell apart, so its wire is not labelled)
        var pitch: f32 = 4.4;
        if (p.labelled()) {
            for (p.wires[0..p.wire_count]) |w| pitch = @max(pitch, canvas_mod.measure(font, label_size, w.label) + 1.6);
        }
        const title_w = canvas_mod.measure(font, name_size, p.name()) + 1.2 + canvas_mod.measure(font, label_size, d.bus.label());
        const w = @max(title_w + 4, @as(f32, @floatFromInt(p.wire_count)) * pitch + 1);
        // Over its pins; with none, along the board from its left end
        const centre = if (near > 0) sum_x / near else w / 2;
        p.rect = .{ .x = centre - w / 2, .y = if (p.top) -box_gap - box_h else b.drawnHeight() + box_gap, .w = w, .h = box_h };
        l.boxes[l.count] = p;
        l.count += 1;
    }

    // Side by side, along each edge, in order (moved along to not overlap)
    std.mem.sort(Placed, l.boxes[0..l.count], {}, struct {
        fn lt(_: void, a: Placed, c: Placed) bool {
            return a.rect.x + a.rect.w / 2 < c.rect.x + c.rect.w / 2;
        }
    }.lt);
    for ([_]bool{ true, false }) |top| {
        var right: ?f32 = null;
        for (l.boxes[0..l.count]) |*p| {
            if (p.top != top) continue;
            if (right) |r| p.rect.x = @max(p.rect.x, r + box_space);
            right = p.rect.x + p.rect.w;
        }
    }

    // The box to add one with, where the next goes: after the last along the top (with no wires
    // yet, a device goes there), or at its left end
    if (add) {
        var right: ?f32 = null;
        for (l.boxes[0..l.count]) |*p| {
            if (p.top != b.socketsOnBack()) right = @max(right orelse p.rect.x + p.rect.w, p.rect.x + p.rect.w);
        }
        const w = canvas_mod.measure(font, name_size, add_label) + name_size * 1.2 + 5;
        const on_back = b.socketsOnBack();
        l.boxes[l.count] = .{
            .index = add_index,
            .bus = .i2c0,
            .top = !on_back,
            .rect = .{
                .x = if (right) |r| r + box_space else 0,
                .y = if (on_back) b.drawnHeight() + box_gap else -box_gap - box_h,
                .w = w,
                .h = box_h,
            },
        };
        l.count += 1;
    }

    // Each box's wires along it, and where they turn: those turning right (from the left) turn
    // nearer the box the further left they are, and those turning left the further right, so
    // none cross
    for (l.boxes[0..l.count]) |*p| {
        if (p.wire_count == 0) continue;
        const n: f32 = @floatFromInt(p.wire_count);
        const pitch = (p.rect.w - 1) / n;
        for (p.wires[0..p.wire_count], 0..) |*w, k| w.x = p.rect.x + 0.5 + (@as(f32, @floatFromInt(k)) + 0.5) * pitch;
        const edge = if (p.top) p.rect.y + p.rect.h else p.rect.y;
        const pins_edge = if (p.top) -numbers_h else b.drawnHeight() + numbers_h;
        var rights: usize = 0;
        var lefts: usize = 0;
        for (p.wires[0..p.wire_count]) |w| {
            if (w.around != null or w.x > w.pad[0] + 0.01) rights += 1 else if (w.x < w.pad[0] - 0.01) lefts += 1;
        }
        const levels: f32 = @floatFromInt(@max(rights, lefts) + 1);
        var r_k: usize = 0;
        for (p.wires[0..p.wire_count]) |*w| {
            if (w.around != null or w.x > w.pad[0] + 0.01) {
                w.jog = edge + (pins_edge - edge) * (@as(f32, @floatFromInt(r_k)) + 1) / levels;
                r_k += 1;
            }
        }
        var l_k: usize = 0;
        var k = p.wire_count;
        while (k > 0) {
            k -= 1;
            const w = &p.wires[k];
            if (w.around == null and w.x < w.pad[0] - 0.01) {
                w.jog = edge + (pins_edge - edge) * (@as(f32, @floatFromInt(l_k)) + 1) / levels;
                l_k += 1;
            } else if (w.around == null and w.x <= w.pad[0] + 0.01) {
                w.jog = edge;
            }
        }
    }
    return l;
}

/// Where the board's drawing is: its millimetres' scale, and where its origin is.
pub const Transform = struct { scale: f32, x: f32, y: f32 };

/// Draws `l`'s boxes and wires, the box of device `hovered` highlighted, and a warning on those
/// `warn` has (whose bus the firmware hasn't set up).
pub fn paint(c: *Canvas, l: *const Layout, tr: Transform, theme: *const Theme, hovered: ?usize, warn: [max_boxes]bool) void {
    const s = tr.scale;
    const map = struct {
        fn f(t: Transform, pt: [2]f32) Point {
            return .{ t.x + pt[0] * t.scale, t.y + pt[1] * t.scale };
        }
    }.f;
    const wire_w = @max(1.25, 0.35 * s);
    // The wires, under the boxes
    for (l.placed()) |*p| {
        const colour = busColour(p.bus.bus());
        const edge = if (p.top) p.rect.y + p.rect.h else p.rect.y;
        for (p.wires[0..p.wire_count]) |w| {
            var pts: [8]Point = undefined;
            var n: usize = 0;
            if (w.pin) |pin| {
                pts[n] = map(tr, pin);
                n += 1;
            }
            pts[n] = map(tr, w.pad);
            n += 1;
            if (w.around) |a| {
                pts[n] = map(tr, .{ w.pad[0], a.out_y });
                pts[n + 1] = map(tr, .{ a.round_x, a.out_y });
                pts[n + 2] = map(tr, .{ a.round_x, w.jog });
                n += 3;
            } else {
                pts[n] = map(tr, .{ w.pad[0], w.jog });
                n += 1;
            }
            pts[n] = map(tr, .{ w.x, w.jog });
            pts[n + 1] = map(tr, .{ w.x, edge });
            n += 2;
            c.strokePolyline(pts[0..n], false, wire_w, colour);
            c.fillCircle(pts[0], @max(1.5, 0.55 * s), colour);
        }
    }
    for (l.placed()) |*p| {
        const r: Rect = .{ .x = tr.x + p.rect.x * s, .y = tr.y + p.rect.y * s, .w = p.rect.w * s, .h = p.rect.h * s };
        const lit = hovered == p.index;
        if (p.index == add_index) {
            // Dotted, with what it does in it
            if (lit) c.fillRoundedRect(r, .all(0.8 * s), theme.surface_container_highest);
            c.strokeDashedRect(r, if (lit) 1.5 else 1.25, @max(3, 0.8 * s), if (lit) theme.primary else theme.on_surface_variant);
            const ns = name_size * s;
            const text_w = c.measureText(ns, add_label);
            const icon = ns * 1.1;
            const x0 = r.x + (r.w - icon - 0.3 * s - text_w) / 2;
            const colour = if (lit) theme.primary else theme.on_surface_variant;
            c.drawIcon(.add, x0, r.y + (r.h - icon) / 2, icon, colour);
            _ = c.drawText(ns, x0 + icon + 0.3 * s, r.y + r.h / 2 + ns * 0.36, add_label, colour);
            continue;
        }
        const warned = p.index < warn.len and warn[p.index];
        const colour = busColour(p.bus.bus());
        c.fillRoundedRect(r, .all(0.8 * s), if (lit) theme.surface_container_highest else theme.surface_container);
        c.strokeRoundedRect(r, .all(0.8 * s), if (lit or warned) 1.75 else 1.25, if (lit) theme.primary else if (warned) theme.@"error" else colour);
        // Its name and bus (in its colour), away from its wires, and their labels by them
        const ns = name_size * s;
        const ls = label_size * s;
        const name_w = c.measureText(ns, p.name());
        const bus_w = c.measureText(ls, p.bus.label());
        const title_w = name_w + 1.2 * s + bus_w;
        const labelled = p.labelled();
        const base = if (!labelled) r.y + r.h / 2 + ns * 0.36 else if (p.top) r.y + r.h * 0.42 + ns * 0.36 else r.y + r.h * 0.62 + ns * 0.36;
        const x0 = r.x + (r.w - title_w) / 2;
        _ = c.drawText(ns, x0, base, p.name(), theme.on_surface);
        _ = c.drawText(ls, x0 + name_w + 1.2 * s, base, p.bus.label(), colour);
        const label_base = if (p.top) r.y + r.h - 0.6 * s else r.y + 0.6 * s + ls * 0.8;
        if (labelled) for (p.wires[0..p.wire_count]) |w| {
            const x = tr.x + w.x * s;
            _ = c.drawText(ls, x - c.measureText(ls, w.label) / 2, label_base, w.label, theme.on_surface_variant);
        };
        // A warning on its corner, away from the board
        if (warned) {
            const size = 2.6 * s;
            const x = r.x + r.w - size * 0.6;
            const y = if (p.top) r.y - size * 0.4 else r.y + r.h - size * 0.6;
            c.fillCircle(.{ x + size / 2, y + size / 2 }, size * 0.55, theme.surface_container);
            c.drawIcon(.warning, x, y, size, theme.@"error");
        }
    }
}

const testing = std.testing;

fn find(l: *const Layout, index: usize) *const Placed {
    for (l.placed()) |*p| if (p.index == index) return p;
    unreachable;
}

test "a device's wires are labelled what the device calls its pins, not what the chip does" {
    const font = try Font.init(canvas_mod.fira_ttf);
    const used: [BusId.all.len]u64 = @splat(0);
    const devices = [_]PinDevice{.init(.range_finder, .gpio, .{})};
    const l = layout(&board.pico_2, .rp2, &devices, used, &font, false);
    const p = find(&l, 0);
    try testing.expectEqual(@as(usize, 2), p.wire_count);
    var seen: [2][]const u8 = undefined;
    for (p.wires[0..2], 0..) |w, i| seen[i] = w.label;
    // (Which way round they come is where the pins are; both are there, under its own names)
    try testing.expect(std.mem.eql(u8, seen[0], "Trig") or std.mem.eql(u8, seen[1], "Trig"));
    try testing.expect(std.mem.eql(u8, seen[0], "Echo") or std.mem.eql(u8, seen[1], "Echo"));
}

test "a device on one pin has no label on its wire: its box's name is the whole of it" {
    const font = try Font.init(canvas_mod.fira_ttf);
    const used: [BusId.all.len]u64 = @splat(0);
    const devices = [_]PinDevice{
        .init(.servo, .gpio, .{}),
        .init(.encoder, .gpio, .{}),
    };
    const l = layout(&board.pico_2, .rp2, &devices, used, &font, false);
    try testing.expect(!find(&l, 0).labelled());
    try testing.expectEqual(@as(usize, 1), find(&l, 0).wire_count);
    // (Its two are A and B, which are worth telling apart)
    try testing.expect(find(&l, 1).labelled());
}

test "a device's box is over the pins the firmware has its bus on, on their side, its wires in their order" {
    const font = try Font.init(canvas_mod.fira_ttf);
    // I2C0 on GP4 and GP5 (the top edge's pins 6 and 7); SPI0 on GP16 to GP19 (the bottom's)
    var used: [BusId.all.len]u64 = @splat(0);
    used[@backingInt(BusId.i2c0)] = 0x30;
    used[@backingInt(BusId.spi0)] = 0xf0000;
    const devices = [_]PinDevice{
        .init(.bmp280, .i2c0, .{}),
        .init(.bmp280, .spi0, .{}),
        .init(.bmp280, .i2c1, .{}),
    };
    const l = layout(&board.pico_2, .rp2, &devices, used, &font, false);
    try testing.expectEqual(@as(usize, 3), l.count);
    const i2c = find(&l, 0);
    const spi = find(&l, 1);
    try testing.expect(i2c.top);
    try testing.expect(!spi.top);
    try testing.expectEqualStrings("BMP280 1", i2c.name());
    try testing.expect(i2c.rect.y + i2c.rect.h < 0);
    try testing.expect(spi.rect.y > board.pico_2.height);
    // GP5's pad is left of GP4's (the top edge is numbered from the right): SCL then SDA
    try testing.expectEqual(@as(usize, 2), i2c.wire_count);
    try testing.expectEqualStrings("SCL", i2c.wires[0].label);
    try testing.expectEqualStrings("SDA", i2c.wires[1].label);
    try testing.expect(i2c.wires[0].x < i2c.wires[1].x);
    const mid = (i2c.wires[0].pad[0] + i2c.wires[1].pad[0]) / 2;
    // On its own it is over the middle of its pins; here it is moved along, off the box by it
    try testing.expect(i2c.rect.x + i2c.rect.w / 2 >= mid);
    const alone = layout(&board.pico_2, .rp2, devices[0..1], used, &font, false);
    const one = find(&alone, 0);
    try testing.expectApproxEqAbs(mid, one.rect.x + one.rect.w / 2, 0.01);
    // SPI's four: RX, CS, SCK and TX
    try testing.expectEqual(@as(usize, 4), spi.wire_count);
    try testing.expectEqualStrings("RX", spi.wires[0].label);
    try testing.expectEqualStrings("CS", spi.wires[1].label);
    // On a bus not set up: no wires
    try testing.expectEqual(@as(usize, 0), find(&l, 2).wire_count);
    try testing.expectEqual(@as(usize, 1), l.at(.{ spi.rect.x + 1, spi.rect.y + 1 }).?.index);
    try testing.expect(l.at(.{ 25, 10 }) == null);
    // Boxes side by side don't overlap
    const other = find(&l, 2);
    try testing.expect(other.rect.x + other.rect.w <= i2c.rect.x or other.rect.x >= i2c.rect.x + i2c.rect.w);
}

test "an SPI device selected by a GPIO is wired to it, not the bus's chip select" {
    const font = try Font.init(canvas_mod.fira_ttf);
    // SPI0 on GP16 to GP19 (its CSn on GP17); the second selected by GP20
    var used: [BusId.all.len]u64 = @splat(0);
    used[@backingInt(BusId.spi0)] = 0xf0000;
    const devices = [_]PinDevice{ .init(.bmp280, .spi0, .{}), .init(.bmp280, .spi0, .{ .cs = 20 }) };
    const l = layout(&board.pico_2, .rp2, &devices, used, &font, false);
    for ([_]usize{ 0, 1 }) |i| {
        const p = find(&l, i);
        try testing.expectEqual(@as(usize, 4), p.wire_count);
        var cs: ?[2]f32 = null;
        for (p.wires[0..p.wire_count]) |w| if (std.mem.eql(u8, w.label, "CS")) {
            try testing.expect(cs == null);
            cs = w.pad;
        };
        const want = padOf(&board.pico_2, if (i == 0) 17 else 20).?.at;
        try testing.expectEqual(want, cs.?);
    }
    // (Even with the bus not set up, it is wired to its own)
    const off = layout(&board.pico_2, .rp2, &devices, @splat(0), &font, false);
    try testing.expectEqual(@as(usize, 0), find(&off, 0).wire_count);
    try testing.expectEqual(@as(usize, 1), find(&off, 1).wire_count);
}

test "the box to add a device with goes where the next would: after the last along the top" {
    const font = try Font.init(canvas_mod.fira_ttf);
    const none = layout(&board.pico_2, .rp2, &.{}, @splat(0), &font, true);
    try testing.expectEqual(@as(usize, 1), none.count);
    const first = find(&none, add_index);
    try testing.expect(first.top);
    try testing.expectEqual(@as(f32, 0), first.rect.x);
    const devices = [_]PinDevice{ .init(.bmp280, .i2c0, .{}), .init(.bmp280, .i2c1, .{}) };
    const two = layout(&board.pico_2, .rp2, &devices, @splat(0), &font, true);
    const add = find(&two, add_index);
    for ([_]usize{ 0, 1 }) |i| try testing.expect(find(&two, i).rect.x + find(&two, i).rect.w < add.rect.x);
    try testing.expectEqual(add_index, two.at(.{ add.rect.x + 1, add.rect.y + 1 }).?.index);
}

test "a wire from the board's other side goes round its end" {
    const font = try Font.init(canvas_mod.fira_ttf);
    // SPI0 on GP17 to GP19, its RX on GP4 (on the top edge)
    var used: [BusId.all.len]u64 = @splat(0);
    used[@backingInt(BusId.spi0)] = 0xe0010;
    const devices = [_]PinDevice{.init(.bmp280, .spi0, .{})};
    const l = layout(&board.pico, .rp2, &devices, used, &font, false);
    const p = find(&l, 0);
    try testing.expect(!p.top);
    try testing.expectEqualStrings("RX", p.wires[0].label);
    try testing.expect(p.wires[0].around.?.round_x < 0);
    for (p.wires[1..p.wire_count]) |w| try testing.expect(w.around == null);
}

test "on a Raspberry Pi's header, a wire from the inner row goes between the outer row's pins" {
    const font = try Font.init(canvas_mod.fira_ttf);
    // SPI0 on GPIO 9 to 11 (pins 21, 19 and 23, in the inner row), selected by GPIO8 (its CE0,
    // pin 24, in the outer row)
    var used: [BusId.all.len]u64 = @splat(0);
    used[@backingInt(BusId.spi0)] = 0xe00;
    const devices = [_]PinDevice{.init(.bmp280, .spi0, .{})};
    const l = layout(&board.pi_zero_2_w, .bcm283x, &devices, used, &font, false);
    const p = find(&l, 0);
    try testing.expectEqual(@as(usize, 4), p.wire_count);
    var sck: ?Placed.Wire = null;
    var cs: ?Placed.Wire = null;
    for (p.wires[0..p.wire_count]) |w| {
        if (std.mem.eql(u8, w.label, "SCK")) sck = w;
        if (std.mem.eql(u8, w.label, "CS")) cs = w;
    }
    // CS's pin is in the outer row: its wire goes straight to it
    try testing.expect(cs.?.pin == null);
    // SCK's (in the inner row, under CS's): up and right, then up beside CS's pin
    const pin = sck.?.pin.?;
    try testing.expectApproxEqAbs(cs.?.pad[0], pin[0], 0.01);
    try testing.expectApproxEqAbs(pin[0] + 1.27, sck.?.pad[0], 0.01);
    try testing.expectApproxEqAbs(pin[1] - 1.27, sck.?.pad[1], 0.01);
    try testing.expect(sck.?.pad[1] > cs.?.pad[1]);
}

test "a 400's devices go below it, clear of the cables coming down into its sockets" {
    const font = try Font.init(canvas_mod.fira_ttf);
    const used: [BusId.all.len]u64 = @splat(0);
    const devices = [_]PinDevice{
        .init(.lis3dh, .i2c0, .{}),
        .init(.servo, .gpio, .{}),
    };
    const l = layout(&board.pi400, .bcm283x, &devices, used, &font, true);
    try testing.expect(l.count >= 3); // the two devices and the box to add another with

    // Every box is under the band of the board that is drawn, not in the space above its back
    // edge, which is where the plugs and their cables are
    for (l.boxes[0..l.count]) |p| {
        try testing.expect(!p.top);
        try testing.expect(p.rect.y >= board.pi400.drawnHeight());
    }

    // Where a Pi 4's go above it, as every board with its sockets along its sides does
    const on_a_4 = layout(&board.pi4_b, .bcm283x, &devices, used, &font, true);
    var any_top = false;
    for (on_a_4.boxes[0..on_a_4.count]) |p| {
        if (p.top) any_top = true;
    }
    try testing.expect(any_top);
}
