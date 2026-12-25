//! A board's pins on a timeline, as a logic analyser shows them: a row for each pin, high or
//! low over time, under a ruler of the board's time. It
//! follows the latest; the wheel scrolls through its rows. It shows the pins that are active
//! (whose level changes in it, and the inputs), or all of them; and any always shown, but none hidden.

const std = @import("std");
const kete = @import("kete");
const canvas_mod = @import("canvas.zig");
const SignalTrace = @import("signal_trace.zig").SignalTrace;
const board_drawing = @import("board_drawing.zig");

const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Theme = canvas_mod.Theme;

pub const header_w: f32 = 180;
/// An input's buttons, which drive it low or high: their size, and where the first is.
const drive_w: f32 = 24;
const drive_h: f32 = 18;
const drive_x: f32 = header_w - 2 * drive_w - 12;
/// An ADC input's slider, which sets its voltage: where its buttons would be.
const slider_w: f32 = 2 * drive_w + 4;
const slider_knob: f32 = 6;
/// The ADC's reference (ADC_VREF): the most it reads.
const vref_mv: f32 = 3300;
/// (Over the names: its toggle between the active pins and all.)
pub const ruler_h: f32 = 28;
/// The toggle's segments: their size, and where the first is.
const toggle_w: f32 = 52;
const toggle_h: f32 = 20;
const toggle_x: f32 = 10;
const row_h: f32 = 24;
/// Where a row's text sits in it (its baseline).
const text_y: f32 = 16;
const text_size: f32 = 13;
/// Where a pin's level shows (or the LED).
const level_x: f32 = header_w - 18;
/// The LED's size: pixels a millimetre.
const led_scale: f32 = 6;
/// A pin's eye, which shows it while active, always, or never: its size, and where it is.
const pin_icon: f32 = 16;
const pin_x: f32 = 8;
/// How long across it shows (32 s: it moves slowly enough to read as it follows the latest).
const span_us: f64 = 32e6;

/// What it shows.
pub const View = struct {
    /// All the pins, or only the active ones (and those always shown, but not those hidden).
    all: bool = false,
    /// The pins it shows even when they are not active, and those it doesn't show even when
    /// they are.
    pinned: u64 = 0,
    hidden: u64 = 0,
    /// The ADC input whose slider is being dragged.
    sliding: ?u2 = null,
    /// How far down its rows it has scrolled.
    rows_y: f32 = 0,

    /// Whether `pin` is shown while active (the default), always, or never.
    pub const Shown = enum { active, always, never };

    pub fn shownWhen(v: *const View, pin: u6) Shown {
        const bit = @as(u64, 1) << pin;
        return if (v.pinned & bit != 0) .always else if (v.hidden & bit != 0) .never else .active;
    }

    /// `pin`'s eye pressed: shown while active, then always, then never, then while active.
    pub fn cycle(v: *View, pin: u6) void {
        const bit = @as(u64, 1) << pin;
        switch (v.shownWhen(pin)) {
            .active => v.pinned |= bit,
            .always => {
                v.pinned &= ~bit;
                v.hidden |= bit;
            },
            .never => v.hidden &= ~bit,
        }
    }

    /// Shows the active pins (0) or all (1).
    pub fn choose(v: *View, which: usize) void {
        v.all = which == 1;
        v.rows_y = 0;
    }
};

/// The levels driven on the board's inputs from outside, as switches on them would: `mask`'s
/// pins, at `levels`; and the voltages on the ADC's inputs 0 to 2, as potentiometers on them
/// would set.
pub const Drive = struct {
    mask: u64 = 0,
    levels: u64 = 0,
    analog_mv: [3]u16 = @splat(0),

    /// Whether `pin` is driven to `high`.
    pub fn drives(d: *const Drive, pin: u6, high: bool) bool {
        const bit = @as(u64, 1) << pin;
        return d.mask & bit != 0 and (d.levels & bit != 0) == high;
    }

    /// Drives `pin` to `high`; or, if it is already, lets it go.
    pub fn toggle(d: *Drive, pin: u6, high: bool) void {
        const bit = @as(u64, 1) << pin;
        if (d.drives(pin, high)) {
            d.mask &= ~bit;
            return;
        }
        d.mask |= bit;
        d.levels = if (high) d.levels | bit else d.levels & ~bit;
    }
};

/// A pin's name, its header pin, and what it is on the board (the Pico's LED is on GP25).
pub const PinLabel = struct {
    name: []const u8,
    /// Its pin on the header (1 to 40), if it is on it.
    number: ?u8 = null,
    role: []const u8 = "",
    /// It is the board's LED (drawn, lit or not, beside its name).
    led: bool = false,
    /// It is the W boards' LED, the CYW43439's (its label coloured as the pinout has it).
    wireless: bool = false,
};

/// The boxes the Pico's pinout labels its pins with: their colours, and the colours of their
/// text.
const Box = struct {
    bg: Color,
    fg: Color = Color.rgb(0xffffff),

    const number: Box = .{ .bg = board_drawing.pin_number_bg, .fg = board_drawing.pin_number_fg };
    const gpio: Box = .{ .bg = Color.rgb(0x7ac943) };
    const wireless: Box = .{ .bg = Color.rgb(0xfcee21), .fg = Color.rgb(0x363a44) };

    /// A bus's pin: darker on the pins the SDK has for it by default.
    fn of(role: SignalTrace.Role, pin: u6) Box {
        const sdk = role.sdkDefault(pin);
        return .{ .bg = Color.rgb(switch (role.bus) {
            .none => 0x7ac943,
            .uart => if (sdk) 0x613da5 else 0x9d89ce,
            .spi => if (sdk) 0xa22c6f else 0xd83a94,
            .i2c => if (sdk) 0x1d6089 else 0x439ed6,
            .adc => 0x2e7d32,
            .pwm => 0xb06000,
        }) };
    }

    /// Draws `text` in the box, at `x` in the row at `row_y`, at least `min_w` wide; where it ends.
    fn draw(b: Box, c: *Canvas, x: f32, row_y: f32, min_w: f32, text: []const u8) f32 {
        const w = @max(min_w, c.measureText(box_text, text) + 10);
        const r: Rect = .{ .x = x, .y = row_y + (row_h - box_h) / 2, .w = w, .h = box_h };
        c.fillRect(r, b.bg);
        _ = c.drawText(box_text, r.x + (w - c.measureText(box_text, text)) / 2, r.y + box_h - 4.5, text, b.fg);
        return r.x + r.w;
    }
};
const box_h: f32 = 16;
const box_text: f32 = 11;
/// A header pin's number's box: wide enough for two digits.
const number_w: f32 = 22;

pub const Timeline = struct {
    trace: *const SignalTrace,
    /// Whether the board runs (and its inputs can be driven); while not, what it did (if
    /// anything) is shown still, dimmed.
    active: bool = true,
    view: *View,
    /// What the inputs' buttons drive them to.
    drive: *Drive,
    font: *const canvas_mod.Font,
    /// What each pin is called.
    label: *const fn (pin: u6, buf: []u8) PinLabel,
    /// Its pins (those on the board's header, and its LED's).
    pins: u64,

    pub fn layout(_: *const Timeline, _: *kete.WidgetNode, c: kete.Constraints) kete.Size {
        return c.biggest();
    }

    pub fn minSize(_: *const Timeline, _: *kete.WidgetNode, c: kete.Constraints) kete.Size {
        return c.smallest();
    }

    fn plotRect(n: *const kete.WidgetNode) Rect {
        return .{ .x = header_w, .y = ruler_h, .w = @max(n.size.w - header_w - 32, 1), .h = @max(n.size.h - ruler_h, 0) };
    }

    /// When it starts and ends: the last 32 s.
    fn window(self: *const Timeline) struct { f64, f64 } {
        const t1: f64 = @floatFromInt(self.trace.now_us);
        return .{ t1 - span_us, t1 };
    }

    /// Its rows: all the pins (to set when each shows), or the active and those always shown,
    /// but not those hidden.
    pub fn shown(self: *const Timeline) u64 {
        if (self.view.all) return self.pins;
        const t0, const t1 = self.window();
        return (activePins(self.trace, t0, t1) | self.view.pinned) & ~self.view.hidden & self.pins;
    }

    pub fn paint(self: *const Timeline, n: *kete.WidgetNode, p: *kete.Painter) void {
        const theme = Theme.fromKete(n.theme());
        var c: Canvas = .{ .painter = p, .font = self.font };
        const t = self.trace;
        const area: Rect = .{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h };
        c.fillRect(area, theme.surface);
        const plot = plotRect(n);
        const t0, const t1 = self.window();
        const xOf = struct {
            fn f(pl: Rect, start: f64, at: f64) f32 {
                return pl.x + @as(f32, @floatCast((at - start) / span_us)) * pl.w;
            }
        }.f;

        // The ruler: the board's time, in steps of 1, 2 or 5 of a power of ten
        const step = markStep(span_us, plot.w);
        var mark = @max(@ceil(t0 / step) * step, 0);
        while (mark <= t1) : (mark += step) {
            const x = xOf(plot, t0, mark);
            c.fillRect(.{ .x = x, .y = ruler_h - 6, .w = 1, .h = n.size.h - ruler_h + 6 }, theme.outline_variant.withAlpha(0.5));
            var buf: [32]u8 = undefined;
            _ = c.drawText(11, x + 3, ruler_h - 9, formatTime(&buf, mark, step), theme.on_surface_variant);
        }
        c.fillRect(.{ .x = 0, .y = ruler_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant);
        if (!self.active) {
            const off = "Off";
            const off_x = plot.x + plot.w - c.measureText(11, off) / 2;
            c.fillRect(.{ .x = off_x - 4, .y = 2, .w = c.measureText(11, off) + 8, .h = ruler_h - 4 }, theme.surface);
            _ = c.drawText(11, off_x, ruler_h - 9, off, theme.on_surface_variant);
        }

        // The toggle between the active pins and all
        SmallPills.draw(&c, theme, .small, toggle_x, (ruler_h - toggle_h) / 2, &.{ "Active", "All" }, @intFromBool(self.view.all));

        // The rows, scrolled under the ruler
        const rows_clip = c.clipTo(.{ .x = 0, .y = ruler_h, .w = n.size.w, .h = @max(n.size.h - ruler_h, 0) });
        defer c.restoreClip(rows_clip);
        const shown_pins = self.shown();
        var y = ruler_h - self.scrollY(n, shown_pins);
        var pins = shown_pins;
        // (As at the time it shows: the chip may have run a little past it)
        const latest = t.at(t.now_us);
        if (pins == 0) {
            _ = c.drawText(text_size, 16, y + text_y + 4, if (self.active) "No pins are active" else "No pins were active", theme.on_surface_variant);
            y += row_h;
        }
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            const bit = @as(u64, 1) << pin;
            const row: Rect = .{ .x = 0, .y = y, .w = n.size.w, .h = row_h };
            y += row_h;
            if (row.y > n.size.h) break;
            if (row.y + row_h < ruler_h) continue;
            c.fillRect(.{ .x = 0, .y = row.y + row_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant.withAlpha(0.4));

            // Its eye (showing all): grey, shown while active; white, always; closed, never
            var name_x: f32 = 12;
            if (self.view.all) {
                const r = pinRect(row.y);
                switch (self.view.shownWhen(pin)) {
                    .active => c.drawIcon(.visibility, r.x, r.y, pin_icon, theme.on_surface_variant.withAlpha(0.45)),
                    .always => c.drawIcon(.visibility, r.x, r.y, pin_icon, theme.on_surface),
                    .never => c.drawIcon(.visibility_off, r.x, r.y, pin_icon, theme.on_surface_variant.withAlpha(0.45)),
                }
                name_x = r.x + r.w + 6;
            }
            // As the Pico's pinout has it: its header pin's number, and what it is set up as (a
            // bus's pin), else its GPIO's name; and what it is on the board
            var name_buf: [16]u8 = undefined;
            const l = self.label(pin, &name_buf);
            if (l.number) |num| {
                var num_buf: [4]u8 = undefined;
                _ = Box.number.draw(&c, name_x, row.y, number_w, std.fmt.bufPrint(&num_buf, "{d}", .{num}) catch "");
            }
            const label_x = name_x + number_w + 4;
            var bus_buf: [16]u8 = undefined;
            const bus = t.roles[pin].name(&bus_buf);
            const end_label = if (bus.len != 0)
                Box.of(t.roles[pin], pin).draw(&c, label_x, row.y, 0, bus)
            else
                (if (l.wireless) Box.wireless else Box.gpio).draw(&c, label_x, row.y, 0, l.name);
            const role = if (bus.len != 0) bus else l.role;
            if (bus.len == 0 and l.role.len != 0) _ = c.drawText(11, end_label + 6, row.y + text_y, l.role, theme.on_surface_variant);
            if (l.led) {
                // The LED, as the board's drawing has it (1.8 by 1.2 mm), lit or not: where the
                // others have their level
                const s = led_scale;
                const centre_x = level_x + c.measureText(text_size, "0") / 2;
                const led: Rect = .{ .x = centre_x - 0.9 * s, .y = row.y + (row_h - 1.2 * s) / 2, .w = 1.8 * s, .h = 1.2 * s };
                const on = latest.defined & latest.levels & bit != 0;
                board_drawing.drawLed(&c, led, s, theme.on_surface_variant, if (on) board_drawing.act_led_colour else null);
            }
            const adc: ?u2 = if (t.roles[pin].bus == .adc) t.roles[pin].line else null;
            if (adc) |ch| {
                // The ADC's input: its voltage now (if it has one), and a slider for it
                const mv = latest.analog_mv[ch];
                var v_buf: [16]u8 = undefined;
                const v_text = if (mv == SignalTrace.Change.no_mv) "–" else std.fmt.bufPrint(&v_buf, "{d:.2} V", .{@as(f32, @floatFromInt(mv)) / 1000}) catch "";
                _ = c.drawText(11, end_label + 6, row.y + text_y - 1, v_text, if (self.active) theme.primary else theme.on_surface_variant);
                const r = sliderRect(row.y);
                const mid_y = r.y + r.h / 2;
                if (self.active) c.fillRoundedRect(.{ .x = r.x, .y = mid_y - 1.5, .w = r.w, .h = 3 }, .all(1.5), theme.surface_container_highest);
                if (ch < 3 and self.active) {
                    const kx = r.x + @as(f32, @floatFromInt(self.drive.analog_mv[ch])) / vref_mv * r.w;
                    c.fillRoundedRect(.{ .x = r.x, .y = mid_y - 1.5, .w = kx - r.x, .h = 3 }, .all(1.5), theme.primary);
                    c.fillCircle(.{ kx, mid_y }, slider_knob, theme.primary);
                }
            } else if (latest.inputs & bit != 0 and self.active) {
                // An input: buttons to drive it low or high (or, pressed again, let it go)
                for ([_]bool{ false, true }, 0..) |high, k| {
                    const r = driveRect(row.y, k);
                    const on = self.drive.drives(pin, high);
                    c.fillRoundedRect(r, .all(4), if (on) theme.primary else theme.surface_container_highest);
                    const label: []const u8 = if (high) "1" else "0";
                    _ = c.drawText(text_size, r.x + (r.w - c.measureText(text_size, label)) / 2, row.y + text_y, label, if (on) theme.on_primary else theme.on_surface);
                }
            } else if (role.len == 0 and !l.led) {
                // Its level now (a labelled pin's row says enough)
                const now_text: []const u8 = if (latest.defined & bit == 0) "–" else if (latest.levels & bit != 0) "1" else "0";
                _ = c.drawText(text_size, level_x, row.y + text_y, now_text, if (self.active) theme.primary else theme.on_surface_variant);
            }

            // High and low over time (or the ADC's input's voltage)
            const old = c.clipTo(plot);
            defer c.restoreClip(old);
            const hi_y = row.y + 5;
            const lo_y = row.y + row_h - 6;
            const colour = if (self.active) theme.primary else theme.on_surface_variant.withAlpha(0.6);
            if (adc) |ch| {
                drawAnalog(&c, t, ch, plot, t0, t1, hi_y, lo_y, colour);
                continue;
            }
            const start_us: u64 = @intFromFloat(@max(t0, 0));
            var state = t.at(start_us);
            var x = @max(plot.x, xOf(plot, t0, 0));
            var i = t.firstAfter(start_us);
            // Where levels have changed faster than a pixel apart (drawn as a block)
            var busy_from: ?f32 = null;
            while (true) : (i += 1) {
                const next: ?*const SignalTrace.Change = if (i < t.changes.len) t.changes.get(i) else null;
                const at = if (next) |ch| @as(f64, @floatFromInt(ch.at_us)) else t1;
                if (next) |ch| {
                    // Only where it changes
                    if ((ch.levels ^ state.levels) & bit == 0 and (ch.defined ^ state.defined) & bit == 0) continue;
                }
                const last = next == null or at > t1;
                const x_end = @min(xOf(plot, t0, @min(at, t1)), plot.x + plot.w);
                if (!last and x_end - x < 1) {
                    if (busy_from == null) busy_from = x;
                } else {
                    if (busy_from) |from| {
                        c.fillRect(.{ .x = from, .y = hi_y, .w = @max(x - from, 1.5), .h = lo_y - hi_y + 1.5 }, colour.withAlpha(0.6));
                        busy_from = null;
                    }
                    drawLevel(&c, state, bit, x, x_end, hi_y, lo_y, colour);
                    if (last) break;
                    // The edge
                    c.fillRect(.{ .x = x_end, .y = hi_y, .w = 1.5, .h = lo_y - hi_y + 1.5 }, colour);
                }
                state = next.?.*;
                x = x_end;
            }
        }

        // Now (or, off, when it stopped: marked on the ruler)
        const now_x = plot.x + plot.w;
        c.fillRect(.{ .x = now_x, .y = ruler_h, .w = 1, .h = n.size.h - ruler_h }, theme.on_surface_variant.withAlpha(0.6));
    }

    /// How far down its rows (`pins`', or the note that none are active) it has scrolled: as far
    /// as it was, unless they now fit further up.
    fn scrollY(self: *const Timeline, n: *const kete.WidgetNode, pins: u64) f32 {
        const rows: f32 = @floatFromInt(@max(@popCount(pins), 1));
        const most = @max(rows * row_h - (n.size.h - ruler_h), 0);
        return std.math.clamp(self.view.rows_y, 0, most);
    }

    /// The top of `pin`'s row, if it has one in view (not scrolled up under the ruler, nor down
    /// past the bottom).
    fn rowY(self: *const Timeline, n: *const kete.WidgetNode, shown_pins: u64, pin: u6) ?f32 {
        const bit = @as(u64, 1) << pin;
        if (shown_pins & bit == 0) return null;
        const y = ruler_h - self.scrollY(n, shown_pins) + @as(f32, @floatFromInt(@popCount(shown_pins & (bit - 1)))) * row_h;
        return if (y < ruler_h or y + row_h > n.size.h) null else y;
    }

    /// The toggle's segment for the active pins (0), or all (1).
    pub fn toggleRect(k: usize) Rect {
        return SmallPills.segment(.small, toggle_x, (ruler_h - toggle_h) / 2, k);
    }

    /// The button that drives the input in the row at `row_y` low (0) or high (1).
    fn driveRect(row_y: f32, k: usize) Rect {
        return .{ .x = drive_x + @as(f32, @floatFromInt(k)) * (drive_w + 4), .y = row_y + (row_h - drive_h) / 2, .w = drive_w, .h = drive_h };
    }

    /// The slider of the ADC input in the row at `row_y`.
    fn sliderRect(row_y: f32) Rect {
        return .{ .x = drive_x + slider_knob, .y = row_y, .w = slider_w - 2 * slider_knob, .h = row_h };
    }

    /// The voltage at `x` along a slider.
    fn sliderMv(x: f32) u16 {
        const r = sliderRect(0);
        const f = std.math.clamp((x - r.x) / r.w, 0, 1);
        // (In steps of 10 mV)
        return @intFromFloat(@round(f * vref_mv / 10) * 10);
    }

    /// Where the slider is of the ADC's input `ch`, if it shows.
    pub fn slider(self: *const Timeline, n: *const kete.WidgetNode, ch: u2) ?Rect {
        if (!self.active) return null;
        var pins = self.shown();
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            const role = self.trace.roles[pin];
            if (role.bus != .adc or role.line != ch) continue;
            const y = self.rowY(n, self.shown(), pin) orelse return null;
            return sliderRect(y);
        }
        return null;
    }

    /// The eye of the pin in the row at `row_y`.
    fn pinRect(row_y: f32) Rect {
        return .{ .x = pin_x, .y = row_y + (row_h - pin_icon) / 2, .w = pin_icon, .h = pin_icon };
    }

    /// Where the button is that drives input `pin` low or `high`, if it is an input.
    pub fn driveButton(self: *const Timeline, n: *const kete.WidgetNode, pin: u6, high: bool) ?Rect {
        const bit = @as(u64, 1) << pin;
        if (!self.active or self.trace.at(self.trace.now_us).inputs & bit == 0) return null;
        const y = self.rowY(n, self.shown(), pin) orelse return null;
        return driveRect(y, @intFromBool(high));
    }

    /// Where `pin`'s eye is, while it shows all of them.
    pub fn pinButton(self: *const Timeline, n: *const kete.WidgetNode, pin: u6) ?Rect {
        if (!self.view.all) return null;
        const y = self.rowY(n, self.shown(), pin) orelse return null;
        // (Pressed a little outside it too)
        const r = pinRect(y);
        return .{ .x = r.x - 4, .y = r.y - 4, .w = r.w + 8, .h = r.h + 8 };
    }

    const Press = union(enum) { drive: struct { pin: u6, high: bool }, pin: u6, which: usize, slide: u2 };

    /// What is at `pos`: the toggle between the active pins and all, an input's button, or a
    /// pin's eye.
    fn pressAt(self: *const Timeline, n: *const kete.WidgetNode, pos: kete.Point) ?Press {
        for (0..2) |k| if (toggleRect(k).contains(pos)) return .{ .which = k };
        var pins = self.shown();
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            for ([_]bool{ false, true }) |high| {
                const r = self.driveButton(n, pin, high) orelse continue;
                if (r.contains(pos)) return .{ .drive = .{ .pin = pin, .high = high } };
            }
            if (self.pinButton(n, pin)) |r| if (r.contains(pos)) return .{ .pin = pin };
        }
        for (0..3) |ch| {
            const r = self.slider(n, @intCast(ch)) orelse continue;
            // (Pressed at its ends' knobs too)
            const grab: Rect = .{ .x = r.x - slider_knob, .y = r.y, .w = r.w + 2 * slider_knob, .h = r.h };
            if (grab.contains(pos)) return .{ .slide = @intCast(ch) };
        }
        return null;
    }

    pub fn cursor(self: *const Timeline, n: *kete.WidgetNode, pos: kete.Point) ?kete.PointerCursor {
        return if (self.pressAt(n, pos) != null) .pointer else .default;
    }

    pub fn event(self: *const Timeline, n: *kete.WidgetNode, e: kete.Event) bool {
        const v = self.view;
        switch (e) {
            .press => |pr| {
                if (pr.button != .left) return false;
                switch (self.pressAt(n, pr.pos) orelse return false) {
                    .drive => |d| self.drive.toggle(d.pin, d.high),
                    .pin => |pin| v.cycle(pin),
                    .which => |k| v.choose(k),
                    // Dragged to set its voltage
                    .slide => |ch| {
                        self.drive.analog_mv[ch] = sliderMv(pr.pos[0]);
                        v.sliding = ch;
                    },
                }
            },
            .motion => |pos| {
                const ch = v.sliding orelse return false;
                self.drive.analog_mv[ch] = sliderMv(pos[0]);
            },
            .release => {
                if (v.sliding == null) return false;
                v.sliding = null;
            },
            .scroll => |sc| {
                // Up and down through the rows
                if (sc.dy == 0) return false;
                const shown_pins = self.shown();
                const before = self.scrollY(n, shown_pins);
                v.rows_y = before + sc.dy;
                v.rows_y = self.scrollY(n, shown_pins);
                if (v.rows_y == before) return false;
            },
            else => return false,
        }
        n.ui.needs_frame = true;
        return true;
    }
};

/// A small pill of choices, side by side, the one chosen filled (as kete's pill buttons, but
/// smaller): the timeline's toggle between the active pins and all, and the consoles' ports.
/// How far a pill of choices too wide to fit is scrolled along, and which choice it has brought
/// into view: the app keeps this, the widget being made afresh each frame.
pub const PillScroll = struct {
    offset: f32 = 0,
    shown: ?usize = null,
};

pub const SmallPills = struct {
    labels: []const []const u8,
    selected: ?usize,
    on_select: kete.ValueCallback(usize),
    font: *const canvas_mod.Font,
    /// How big its choices are drawn.
    metrics: Metrics = .small,
    /// Where it is scrolled to, where there are more choices than fit across; with none it is
    /// as wide as its choices need.
    scroll: ?*PillScroll = null,

    /// How big a pill's choices are: the ruler's toggle is as small as the ruler, while the
    /// tabs are read at a glance and sized to be.
    pub const Metrics = struct {
        height: f32,
        label_size: f32,
        least_width: f32,
        /// The space either side of a label, where it needs more than the narrowest.
        padding: f32,

        pub const small: Metrics = .{ .height = toggle_h, .label_size = 12, .least_width = toggle_w, .padding = 6 };
        pub const large: Metrics = .{ .height = 30, .label_size = 14, .least_width = 56, .padding = 8 };

        /// Where the text sits in a choice's height.
        fn baseline(self: Metrics) f32 {
            return @round((self.height + self.label_size * 0.72) / 2);
        }
    };

    /// Where choice `k` is, in a pill at `x`, `y` (of choices no wider than its narrowest).
    pub fn segment(m: Metrics, x: f32, y: f32, k: usize) Rect {
        return .{ .x = x + @as(f32, @floatFromInt(k)) * m.least_width, .y = y, .w = m.least_width, .h = m.height };
    }

    /// How wide a choice is: as wide as its label needs, or the narrowest.
    fn width(m: Metrics, font: *const canvas_mod.Font, label: []const u8) f32 {
        return @max(m.least_width, @ceil(canvas_mod.measure(font, m.label_size, label)) + 2 * m.padding);
    }

    /// Where choice `k` of `labels` is, in a pill at `x`, `y`.
    pub fn segmentOf(m: Metrics, font: *const canvas_mod.Font, labels: []const []const u8, x: f32, y: f32, k: usize) Rect {
        var sx = x;
        for (labels[0..k]) |l| sx += width(m, font, l);
        return .{ .x = sx, .y = y, .w = width(m, font, labels[k]), .h = m.height };
    }

    /// How wide the whole pill is.
    fn fullWidth(m: Metrics, font: *const canvas_mod.Font, labels: []const []const u8) f32 {
        if (labels.len == 0) return 0;
        const end = segmentOf(m, font, labels, 0, 0, labels.len - 1);
        return end.x + end.w;
    }

    /// Draws a pill of `labels` at `x`, `y`, with `selected` filled.
    pub fn draw(c: *Canvas, theme: Theme, m: Metrics, x: f32, y: f32, labels: []const []const u8, selected: ?usize) void {
        if (labels.len == 0) return;
        const round = m.height / 2;
        const last = labels.len - 1;
        for (labels, 0..) |label, k| {
            const seg = segmentOf(m, c.font, labels, x, y, k);
            const chosen = selected == k;
            if (chosen) c.fillRoundedRect(seg, .{
                .tl = if (k == 0) round else 0,
                .bl = if (k == 0) round else 0,
                .tr = if (k == last) round else 0,
                .br = if (k == last) round else 0,
            }, theme.secondary_container);
            _ = c.drawText(m.label_size, seg.x + (seg.w - c.measureText(m.label_size, label)) / 2, seg.y + m.baseline(), label, if (chosen) theme.on_surface else theme.on_surface_variant);
            if (k != 0) c.fillRect(.{ .x = seg.x - 0.5, .y = y, .w = 1, .h = m.height }, theme.outline);
        }
        const end = segmentOf(m, c.font, labels, x, y, last);
        c.strokeRoundedRect(.{ .x = x, .y = y, .w = end.x + end.w - x, .h = m.height }, .all(round), 1, theme.outline);
    }

    fn at(self: *const SmallPills, pos: kete.Point) ?usize {
        const from: f32 = if (self.scroll) |s| -s.offset else 0;
        for (0..self.labels.len) |k| if (segmentOf(self.metrics, self.font, self.labels, from, 0, k).contains(pos)) return k;
        return null;
    }

    /// How far along it can be scrolled, with `view` of it showing.
    fn scrollMax(self: *const SmallPills, view: f32) f32 {
        return @max(fullWidth(self.metrics, self.font, self.labels) - view, 0);
    }

    pub fn layout(self: *const SmallPills, _: *kete.WidgetNode, c: kete.Constraints) kete.Size {
        const full = fullWidth(self.metrics, self.font, self.labels);
        const s = self.scroll orelse return c.constrain(.{ .w = full, .h = self.metrics.height });
        // Scrolled: as wide as it is given, and no wider than its choices need
        const view = @min(if (c.boundedWidth()) c.max_w else full, full);
        // The choice just picked is brought into view, wherever it was left scrolled
        if (self.selected != s.shown) {
            s.shown = self.selected;
            if (self.selected) |k| {
                const seg = segmentOf(self.metrics, self.font, self.labels, 0, 0, k);
                if (seg.x < s.offset) s.offset = seg.x;
                if (seg.x + seg.w > s.offset + view) s.offset = seg.x + seg.w - view;
            }
        }
        s.offset = std.math.clamp(s.offset, 0, @max(full - view, 0));
        return c.constrain(.{ .w = view, .h = self.metrics.height });
    }

    pub fn paint(self: *const SmallPills, n: *kete.WidgetNode, p: *kete.Painter) void {
        var c: Canvas = .{ .painter = p, .font = self.font };
        const theme = Theme.fromKete(n.theme());
        if (self.scroll) |s| {
            // (Only what is in view: the rest of it is scrolled off the side)
            const saved = c.clipTo(.{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h });
            defer c.restoreClip(saved);
            draw(&c, theme, self.metrics, -s.offset, 0, self.labels, self.selected);
            return;
        }
        draw(&c, theme, self.metrics, 0, 0, self.labels, self.selected);
    }

    pub fn cursor(self: *const SmallPills, _: *kete.WidgetNode, pos: kete.Point) ?kete.PointerCursor {
        return if (self.at(pos) != null) .pointer else .default;
    }

    pub fn event(self: *const SmallPills, n: *kete.WidgetNode, e: kete.Event) bool {
        switch (e) {
            .press => |pr| {
                if (pr.button != .left) return false;
                const k = self.at(pr.pos) orelse return false;
                self.on_select.call(k);
                n.ui.needs_frame = true;
                return true;
            },
            // The wheel moves it along, where there is more of it than fits (a wheel with no
            // sideways to it moves it all the same, there being nowhere else for it to go)
            .scroll => |sc| {
                const s = self.scroll orelse return false;
                const max = self.scrollMax(n.size.w);
                if (max == 0) return false;
                const by = if (sc.dx != 0) sc.dx else sc.dy;
                const was = s.offset;
                s.offset = std.math.clamp(s.offset + by, 0, max);
                if (s.offset == was) return false;
                n.ui.needs_frame = true;
                return true;
            },
            else => return false,
        }
    }
};

/// The pins whose level (or whether it is driven) changes between `t0` and `t1`: whose rows
/// would show more than a flat line; and the inputs (which may be driven from here).
fn activePins(t: *const SignalTrace, t0: f64, t1: f64) u64 {
    const start: u64 = @intFromFloat(@max(t0, 0));
    const end: u64 = @intFromFloat(@max(t1, 0));
    var state = t.at(start);
    var active: u64 = t.at(t.now_us).inputs & ~t.quiet_inputs;
    // (And the pins set up as a bus's, and the ADC's inputs, which may be set from here)
    for (t.roles, 0..) |r, pin| {
        if (r.bus != .none) active |= @as(u64, 1) << @intCast(pin);
    }
    var i = t.firstAfter(start);
    while (i < t.changes.len) : (i += 1) {
        const ch = t.changes.get(i);
        if (ch.at_us > end) break;
        active |= (ch.levels ^ state.levels) | (ch.defined ^ state.defined);
        state = ch.*;
    }
    return active;
}

/// Draws the voltage on the ADC's input `ch` over time, between `lo_y` (0 V) and `hi_y` (its
/// reference); or, where none is set, a faint line between.
fn drawAnalog(c: *Canvas, t: *const SignalTrace, ch: u2, plot: Rect, t0: f64, t1: f64, hi_y: f32, lo_y: f32, colour: Color) void {
    const xOf = struct {
        fn f(pl: Rect, start: f64, at: f64) f32 {
            return pl.x + @as(f32, @floatCast((at - start) / span_us)) * pl.w;
        }
    }.f;
    const start_us: u64 = @intFromFloat(@max(t0, 0));
    var mv = t.at(start_us).analog_mv[ch];
    var x = @max(plot.x, xOf(plot, t0, 0));
    var i = t.firstAfter(start_us);
    var prev_y: ?f32 = null;
    while (true) : (i += 1) {
        const next: ?*const SignalTrace.Change = if (i < t.changes.len) t.changes.get(i) else null;
        if (next) |ch_| if (ch_.analog_mv[ch] == mv) continue;
        const at = if (next) |ch_| @as(f64, @floatFromInt(ch_.at_us)) else t1;
        const last = next == null or at > t1;
        const x_end = @min(xOf(plot, t0, @min(at, t1)), plot.x + plot.w);
        if (x_end > x) {
            if (mv == SignalTrace.Change.no_mv) {
                c.fillRect(.{ .x = x, .y = (hi_y + lo_y) / 2, .w = x_end - x, .h = 1 }, colour.withAlpha(0.35));
                prev_y = null;
            } else {
                const f = @min(@as(f32, @floatFromInt(mv)) / vref_mv, 1);
                const y = lo_y - f * (lo_y - hi_y);
                c.fillRect(.{ .x = x, .y = y, .w = x_end - x, .h = lo_y - y }, colour.withAlpha(0.15));
                c.fillRect(.{ .x = x, .y = y, .w = x_end - x, .h = 1.5 }, colour);
                // (Joined to where it was)
                if (prev_y) |py| c.fillRect(.{ .x = x, .y = @min(py, y), .w = 1.5, .h = @abs(py - y) + 1.5 }, colour);
                prev_y = y;
            }
        }
        if (last) break;
        mv = next.?.analog_mv[ch];
        x = @max(x, x_end);
    }
}

/// Draws a pin's level from `x0` to `x1`: high or low, shaded under high; or, while it is not
/// driven, a faint line between.
fn drawLevel(c: *Canvas, state: SignalTrace.Change, bit: u64, x0: f32, x1: f32, hi_y: f32, lo_y: f32, colour: Color) void {
    if (x1 <= x0) return;
    if (state.defined & bit == 0) {
        c.fillRect(.{ .x = x0, .y = (hi_y + lo_y) / 2, .w = x1 - x0, .h = 1 }, colour.withAlpha(0.35));
    } else if (state.levels & bit != 0) {
        c.fillRect(.{ .x = x0, .y = hi_y, .w = x1 - x0, .h = lo_y - hi_y }, colour.withAlpha(0.15));
        c.fillRect(.{ .x = x0, .y = hi_y, .w = x1 - x0, .h = 1.5 }, colour);
    } else {
        c.fillRect(.{ .x = x0, .y = lo_y, .w = x1 - x0, .h = 1.5 }, colour);
    }
}

/// The ruler's step, in microseconds: 1, 2 or 5 of a power of ten, with marks at least 90
/// pixels apart.
fn markStep(span: f64, width: f32) f64 {
    const least = span * 90 / @max(width, 1);
    var step: f64 = 1;
    while (true) : (step *= 10) {
        for ([_]f64{ 1, 2, 5 }) |m| if (step * m >= least) return step * m;
    }
}

/// A time on the ruler, to as many places as its step needs.
fn formatTime(buf: []u8, us: f64, step: f64) []const u8 {
    if (step >= 1e6) return std.fmt.bufPrint(buf, "{d:.0} s", .{us / 1e6}) catch "";
    if (step >= 1e5) return std.fmt.bufPrint(buf, "{d:.1} s", .{us / 1e6}) catch "";
    if (step >= 1e4) return std.fmt.bufPrint(buf, "{d:.2} s", .{us / 1e6}) catch "";
    if (step >= 1e3) return std.fmt.bufPrint(buf, "{d:.3} s", .{us / 1e6}) catch "";
    if (step >= 1e2) return std.fmt.bufPrint(buf, "{d:.1} ms", .{us / 1e3}) catch "";
    if (step >= 10) return std.fmt.bufPrint(buf, "{d:.2} ms", .{us / 1e3}) catch "";
    return std.fmt.bufPrint(buf, "{d:.3} ms", .{us / 1e3}) catch "";
}

test "the ruler's marks are 1, 2 or 5 of a power of ten, and far enough apart" {
    try std.testing.expectEqual(@as(f64, 500_000), markStep(2e6, 400));
    try std.testing.expectEqual(@as(f64, 200_000), markStep(2e6, 1000));
    try std.testing.expectEqual(@as(f64, 10), markStep(100, 900));
    var buf: [32]u8 = undefined;
    try std.testing.expectEqualStrings("1.5 s", formatTime(&buf, 1.5e6, 5e5));
    try std.testing.expectEqualStrings("12.50 ms", formatTime(&buf, 12_500, 50));
}

test "an input's buttons drive it, and pressed again let it go" {
    var d: Drive = .{};
    d.toggle(15, false);
    try std.testing.expect(d.drives(15, false));
    d.toggle(15, true);
    try std.testing.expect(d.drives(15, true));
    d.toggle(15, true);
    try std.testing.expectEqual(@as(u64, 0), d.mask);
}

test "the active pins are those whose level changes in view" {
    var t: SignalTrace = .{};
    // GP2 goes high at 1 s; GP3 is driven low throughout; GP4 toggles at 50 s
    t.record(.{ .at_us = 0, .levels = 0, .defined = (1 << 2) | (1 << 3) | (1 << 4), .outputs = 0b11100 });
    t.record(.{ .at_us = 1_000_000, .levels = 1 << 2, .defined = (1 << 2) | (1 << 3) | (1 << 4), .outputs = 0b11100 });
    t.record(.{ .at_us = 50_000_000, .levels = (1 << 2) | (1 << 4), .defined = (1 << 2) | (1 << 3) | (1 << 4), .outputs = 0b11100 });
    try std.testing.expectEqual(@as(u64, 1 << 2), activePins(&t, -31e6, 1e6));
    // Long after GP2 went high, only GP4 has changed in the last 32 s
    try std.testing.expectEqual(@as(u64, 1 << 4), activePins(&t, 30e6, 62e6));
    try std.testing.expectEqual(@as(u64, 0), activePins(&t, 60e6, 92e6));
}

test "a small pill's choices are as wide as the narrowest, unless their labels need more" {
    const testing = std.testing;
    const font = try canvas_mod.Font.init(canvas_mod.fira_ttf);
    // (The timeline's toggle is drawn at fixed places: its labels fit)
    for ([_][]const u8{ "Active", "All", "UART0", "UART1", "USB", "SPI0", "I2C1" }) |l| try testing.expectEqual(toggle_w, SmallPills.width(.small, &font, l));
    try testing.expect(SmallPills.width(.small, &font, "BMP280 2") > toggle_w);
    const labels = [_][]const u8{ "UART0", "BMP280 2", "USB" };
    const r = SmallPills.segmentOf(.small, &font, &labels, 0, 0, 2);
    try testing.expectEqual(toggle_w + SmallPills.width(.small, &font, "BMP280 2"), r.x);
}
