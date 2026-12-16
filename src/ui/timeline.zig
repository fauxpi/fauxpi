//! A board's pins on a timeline, as a logic analyser shows them: a row for each of its pins,
//! high or low over time, and a row of the lines it printed, under a ruler of the board's time.
//! It follows the latest (live) until it is dragged back; the wheel scrolls through its rows,
//! and with Control held (or a pinch) zooms.

const std = @import("std");
const kete = @import("kete");
const canvas_mod = @import("canvas.zig");
const SignalTrace = @import("../soc/signal_trace.zig").SignalTrace;

const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Theme = canvas_mod.Theme;

const header_w: f32 = 128;
/// An input's buttons, which drive it low or high: their size, and where the first is.
const drive_w: f32 = 24;
const drive_h: f32 = 18;
const drive_x: f32 = header_w - 2 * drive_w - 12;
const ruler_h: f32 = 24;
const row_h: f32 = 24;
/// Where a row's text sits in it (its baseline).
const text_y: f32 = 16;
const text_size: f32 = 13;
/// The least and most it shows across.
const min_span_us: f64 = 20;
const max_span_us: f64 = 3600e6;

/// What it shows: how long across, and where it ends.
pub const View = struct {
    /// (32 s: it moves slowly enough to read as it follows the latest.)
    span_us: f64 = 32e6,
    /// Where it ends, or null to follow the latest.
    end_us: ?f64 = null,
    /// While dragged: where the pointer went down, and where it ended then.
    drag_x: ?f32 = null,
    drag_end_us: f64 = 0,
    /// How far down its rows it has scrolled.
    rows_y: f32 = 0,
    /// Control is held: the wheel zooms.
    ctrl: bool = false,

    pub fn zoomIn(v: *View) void {
        v.span_us = @max(v.span_us / 2, min_span_us);
    }

    pub fn zoomOut(v: *View) void {
        v.span_us = @min(v.span_us * 2, max_span_us);
    }

    pub fn goLive(v: *View) void {
        v.end_us = null;
    }

    /// Zooms by `factor` (more than 1: out), keeping the time at `x` where it is (or, live, the
    /// latest).
    fn zoomAt(v: *View, factor: f64, x: f32, plot: Rect, now: u64) void {
        const span = std.math.clamp(v.span_us * factor, min_span_us, max_span_us);
        if (!v.live()) {
            const frac: f64 = std.math.clamp((x - plot.x) / plot.w, 0, 1);
            const anchor = v.end(now) - (1 - frac) * v.span_us;
            v.setEnd(anchor + (1 - frac) * span, now);
        }
        v.span_us = span;
    }

    pub fn live(v: *const View) bool {
        return v.end_us == null;
    }

    fn end(v: *const View, now_us: u64) f64 {
        return v.end_us orelse @floatFromInt(now_us);
    }

    /// Ends it at `e` (following the latest once it gets there).
    fn setEnd(v: *View, e: f64, now_us: u64) void {
        // Not back before the board started (once it has run that long)
        const now: f64 = @floatFromInt(now_us);
        v.end_us = if (e >= now) null else @max(e, @min(v.span_us, now));
    }
};

/// The levels driven on the board's inputs from outside, as switches on them would: `mask`'s
/// pins, at `levels`.
pub const Drive = struct {
    mask: u64 = 0,
    levels: u64 = 0,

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

/// A pin's name, and what it is on the board (the Pico's LED is on GP25).
pub const PinLabel = struct {
    name: []const u8,
    role: []const u8 = "",
};

pub const Timeline = struct {
    trace: *const SignalTrace,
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

    pub fn paint(self: *const Timeline, n: *kete.WidgetNode, p: *kete.Painter) void {
        const theme = Theme.fromKete(n.theme());
        var c: Canvas = .{ .painter = p, .font = self.font };
        const t = self.trace;
        const area: Rect = .{ .x = 0, .y = 0, .w = n.size.w, .h = n.size.h };
        c.fillRect(area, theme.surface);
        const plot = plotRect(n);
        const span = self.view.span_us;
        const t1 = self.view.end(t.now_us);
        const t0 = t1 - span;
        const xOf = struct {
            fn f(pl: Rect, start: f64, sp: f64, at: f64) f32 {
                return pl.x + @as(f32, @floatCast((at - start) / sp)) * pl.w;
            }
        }.f;

        // The ruler: the board's time, in steps of 1, 2 or 5 of a power of ten
        const step = markStep(span, plot.w);
        var mark = @max(@ceil(t0 / step) * step, 0);
        while (mark <= t1) : (mark += step) {
            const x = xOf(plot, t0, span, mark);
            c.fillRect(.{ .x = x, .y = ruler_h - 6, .w = 1, .h = n.size.h - ruler_h + 6 }, theme.outline_variant.withAlpha(0.5));
            var buf: [32]u8 = undefined;
            _ = c.drawText(11, x + 3, ruler_h - 9, formatTime(&buf, mark, step), theme.on_surface_variant);
        }
        c.fillRect(.{ .x = 0, .y = ruler_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant);

        const now_x = xOf(plot, t0, span, @floatFromInt(t.now_us));
        // The rows, scrolled under the ruler
        const rows_clip = c.clipTo(.{ .x = 0, .y = ruler_h, .w = n.size.w, .h = @max(n.size.h - ruler_h, 0) });
        defer c.restoreClip(rows_clip);
        var y = ruler_h - self.scrollY(n);
        var pins = self.pins;
        // (As at the time it shows: the chip may have run a little past it)
        const latest = t.at(t.now_us);
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            const bit = @as(u64, 1) << pin;
            const row: Rect = .{ .x = 0, .y = y, .w = n.size.w, .h = row_h };
            y += row_h;
            if (row.y > n.size.h) break;
            if (row.y + row_h < ruler_h) continue;
            c.fillRect(.{ .x = 0, .y = row.y + row_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant.withAlpha(0.4));

            // Its name, and its level now
            var name_buf: [16]u8 = undefined;
            const l = self.label(pin, &name_buf);
            const end_name = c.drawText(text_size, 12, row.y + text_y, l.name, theme.on_surface);
            if (l.role.len != 0) _ = c.drawText(11, end_name + 6, row.y + text_y, l.role, theme.on_surface_variant);
            if (latest.inputs & bit != 0) {
                // An input: buttons to drive it low or high (or, pressed again, let it go)
                for ([_]bool{ false, true }, 0..) |high, k| {
                    const r = driveRect(row.y, k);
                    const on = self.drive.drives(pin, high);
                    c.fillRoundedRect(r, .all(4), if (on) theme.primary else theme.surface_container_highest);
                    const label: []const u8 = if (high) "1" else "0";
                    _ = c.drawText(text_size, r.x + (r.w - c.measureText(text_size, label)) / 2, row.y + text_y, label, if (on) theme.on_primary else theme.on_surface);
                }
            } else {
                const now_text: []const u8 = if (latest.defined & bit == 0) "–" else if (latest.levels & bit != 0) "1" else "0";
                _ = c.drawText(text_size, header_w - 18, row.y + text_y, now_text, theme.primary);
            }

            // High and low over time
            const old = c.clipTo(plot);
            defer c.restoreClip(old);
            const hi_y = row.y + 5;
            const lo_y = row.y + row_h - 6;
            const colour = theme.primary;
            const start_us: u64 = @intFromFloat(@max(t0, 0));
            var state = t.at(start_us);
            var x = @max(plot.x, xOf(plot, t0, span, 0));
            var i = t.firstAfter(start_us);
            while (true) : (i += 1) {
                const next: ?*const SignalTrace.Change = if (i < t.changes.len) t.changes.get(i) else null;
                const at = if (next) |ch| @as(f64, @floatFromInt(ch.at_us)) else @as(f64, @floatFromInt(t.now_us));
                if (next) |ch| {
                    // Only where it changes
                    if ((ch.levels ^ state.levels) & bit == 0 and (ch.defined ^ state.defined) & bit == 0) continue;
                }
                const x_end = @min(xOf(plot, t0, span, @min(at, t1)), plot.x + plot.w);
                drawLevel(&c, state, bit, x, x_end, hi_y, lo_y, colour);
                if (next == null or at > t1) break;
                // The edge
                c.fillRect(.{ .x = x_end, .y = hi_y, .w = 1.5, .h = lo_y - hi_y + 1.5 }, colour);
                state = next.?.*;
                x = x_end;
            }
        }

        // What was printed: a mark at each line, with as much of it as fits before the next
        if (y < n.size.h) {
            const row: Rect = .{ .x = 0, .y = y, .w = n.size.w, .h = row_h };
            _ = c.drawText(text_size, 12, row.y + text_y, "Serial", theme.on_surface);
            const old = c.clipTo(plot);
            defer c.restoreClip(old);
            var i: usize = 0;
            while (i < t.lines.len) : (i += 1) {
                const line = t.lines.get(i);
                const at: f64 = @floatFromInt(line.at_us);
                if (at < t0 - span) continue;
                if (at > t1) break;
                const x = xOf(plot, t0, span, at);
                const next_x = if (i + 1 < t.lines.len) xOf(plot, t0, span, @floatFromInt(t.lines.get(i + 1).at_us)) else plot.x + plot.w;
                c.fillRect(.{ .x = x, .y = row.y + 4, .w = 1.5, .h = row_h - 8 }, theme.on_surface_variant);
                if (next_x - x > 24) {
                    const clip = c.clipTo(.{ .x = x, .y = row.y, .w = next_x - x - 4, .h = row_h });
                    _ = c.drawText(12, x + 5, row.y + text_y, line.text(), theme.on_surface);
                    c.restoreClip(clip);
                }
            }
        }

        // Now, when it is in view
        if (now_x >= plot.x and now_x <= plot.x + plot.w + 1)
            c.fillRect(.{ .x = now_x, .y = ruler_h, .w = 1, .h = n.size.h - ruler_h }, theme.on_surface_variant.withAlpha(0.6));
    }

    /// How far down its rows (its pins', and the serial's) it has scrolled: as far as it was,
    /// unless they now fit further up.
    fn scrollY(self: *const Timeline, n: *const kete.WidgetNode) f32 {
        const rows: f32 = @floatFromInt(@popCount(self.pins) + 1);
        const most = @max(rows * row_h - (n.size.h - ruler_h), 0);
        return std.math.clamp(self.view.rows_y, 0, most);
    }

    /// The button that drives the input in the row at `row_y` low (0) or high (1).
    fn driveRect(row_y: f32, k: usize) Rect {
        return .{ .x = drive_x + @as(f32, @floatFromInt(k)) * (drive_w + 4), .y = row_y + (row_h - drive_h) / 2, .w = drive_w, .h = drive_h };
    }

    /// Where the button is that drives input `pin` low or `high`, if it is an input.
    pub fn driveButton(self: *const Timeline, n: *const kete.WidgetNode, pin: u6, high: bool) ?Rect {
        const bit = @as(u64, 1) << pin;
        if (self.trace.at(self.trace.now_us).inputs & self.pins & bit == 0) return null;
        const above = self.pins & (bit - 1);
        const r = driveRect(ruler_h - self.scrollY(n) + @as(f32, @floatFromInt(@popCount(above))) * row_h, @intFromBool(high));
        // (Not while scrolled up under the ruler)
        return if (r.y < ruler_h) null else r;
    }

    /// The input, and the level, whose button is at `pos`.
    fn driveAt(self: *const Timeline, n: *const kete.WidgetNode, pos: kete.Point) ?struct { pin: u6, high: bool } {
        var pins = self.pins;
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            for ([_]bool{ false, true }) |high| {
                const r = self.driveButton(n, pin, high) orelse continue;
                if (r.contains(pos)) return .{ .pin = pin, .high = high };
            }
        }
        return null;
    }

    pub fn cursor(self: *const Timeline, n: *kete.WidgetNode, pos: kete.Point) ?kete.PointerCursor {
        if (self.view.drag_x != null) return .grabbing;
        if (self.driveAt(n, pos) != null) return .pointer;
        return if (plotRect(n).contains(pos)) .grab else .default;
    }

    pub fn event(self: *const Timeline, n: *kete.WidgetNode, e: kete.Event) bool {
        const v = self.view;
        const now = self.trace.now_us;
        const plot = plotRect(n);
        switch (e) {
            .press => |pr| {
                if (pr.button != .left) return false;
                if (self.driveAt(n, pr.pos)) |d| {
                    self.drive.toggle(d.pin, d.high);
                    n.ui.needs_frame = true;
                    return true;
                }
                if (!plot.contains(pr.pos)) return false;
                v.drag_x = pr.pos[0];
                v.drag_end_us = v.end(now);
            },
            .motion => |pos| {
                const from = v.drag_x orelse return false;
                v.setEnd(v.drag_end_us - @as(f64, (pos[0] - from) / plot.w) * v.span_us, now);
            },
            .release => {
                if (v.drag_x == null) return false;
                v.drag_x = null;
            },
            .scroll => |sc| {
                if (sc.dy != 0 and v.ctrl) {
                    // Zoom
                    v.zoomAt(std.math.exp(@as(f64, sc.dy) * 0.004), sc.pos[0], plot, now);
                } else if (sc.dx != 0 and @abs(sc.dx) > @abs(sc.dy)) {
                    // Sideways: back or forward in time
                    v.setEnd(v.end(now) + @as(f64, sc.dx / plot.w) * v.span_us, now);
                } else if (sc.dy != 0) {
                    // Up and down through the rows
                    const before = self.scrollY(n);
                    v.rows_y = before + sc.dy;
                    v.rows_y = self.scrollY(n);
                    if (v.rows_y == before) return false;
                } else return false;
            },
            .pinch => |pi| {
                if (pi.scale <= 0) return false;
                v.zoomAt(1 / @as(f64, pi.scale), pi.pos[0], plot, now);
            },
            else => return false,
        }
        n.ui.needs_frame = true;
        return true;
    }
};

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
fn markStep(span_us: f64, width: f32) f64 {
    const least = span_us * 90 / @max(width, 1);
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

test "dragging goes back in time, and back to the latest follows it again" {
    var v: View = .{ .span_us = 2e6 };
    v.setEnd(2.5e6, 3_000_000);
    try std.testing.expect(!v.live());
    try std.testing.expectEqual(@as(?f64, 2.5e6), v.end_us);
    // Not before it started
    v.setEnd(1e6, 3_000_000);
    try std.testing.expectEqual(@as(?f64, 2e6), v.end_us);
    v.setEnd(4e6, 3_000_000);
    try std.testing.expect(v.live());
    v.zoomIn();
    try std.testing.expectEqual(@as(f64, 1e6), v.span_us);
}
