//! A board's pins on a timeline, as a logic analyser shows them: a row for each pin it has
//! driven, high or low over time, and a row of the lines it printed, under a ruler of the
//! board's time. It follows the latest (live) until it is dragged back; the wheel zooms.

const std = @import("std");
const kete = @import("kete");
const canvas_mod = @import("canvas.zig");
const SignalTrace = @import("../soc/signal_trace.zig").SignalTrace;

const Canvas = canvas_mod.Canvas;
const Color = canvas_mod.Color;
const Rect = canvas_mod.Rect;
const Theme = canvas_mod.Theme;

const header_w: f32 = 96;
const ruler_h: f32 = 24;
const row_h: f32 = 34;
const text_size: f32 = 13;
/// The least and most it shows across.
const min_span_us: f64 = 20;
const max_span_us: f64 = 3600e6;

/// What it shows: how long across, and where it ends.
pub const View = struct {
    span_us: f64 = 2e6,
    /// Where it ends, or null to follow the latest.
    end_us: ?f64 = null,
    /// While dragged: where the pointer went down, and where it ended then.
    drag_x: ?f32 = null,
    drag_end_us: f64 = 0,

    pub fn zoomIn(v: *View) void {
        v.span_us = @max(v.span_us / 2, min_span_us);
    }

    pub fn zoomOut(v: *View) void {
        v.span_us = @min(v.span_us * 2, max_span_us);
    }

    pub fn goLive(v: *View) void {
        v.end_us = null;
    }

    pub fn live(v: *const View) bool {
        return v.end_us == null;
    }

    fn end(v: *const View, now_us: u64) f64 {
        return v.end_us orelse @floatFromInt(now_us);
    }

    /// Ends it at `e` (following the latest once it gets there).
    fn setEnd(v: *View, e: f64, now_us: u64) void {
        v.end_us = if (e >= @as(f64, @floatFromInt(now_us))) null else @max(e, v.span_us * 0.1);
    }
};

/// A pin's name, and what it is on the board (the Pico 2's LED is on GP25).
pub const PinLabel = struct {
    name: []const u8,
    role: []const u8 = "",
};

pub const Timeline = struct {
    trace: *const SignalTrace,
    view: *View,
    font: *const canvas_mod.Font,
    /// What each pin is called.
    label: *const fn (pin: u6, buf: []u8) PinLabel,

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
        var mark = @ceil(t0 / step) * step;
        while (mark <= t1) : (mark += step) {
            const x = xOf(plot, t0, span, mark);
            c.fillRect(.{ .x = x, .y = ruler_h - 6, .w = 1, .h = n.size.h - ruler_h + 6 }, theme.outline_variant.withAlpha(0.5));
            var buf: [32]u8 = undefined;
            _ = c.drawText(11, x + 3, ruler_h - 9, formatTime(&buf, mark, step), theme.on_surface_variant);
        }
        c.fillRect(.{ .x = 0, .y = ruler_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant);

        const now_x = xOf(plot, t0, span, @floatFromInt(t.now_us));
        var y = ruler_h;
        var pins = t.used;
        const latest = t.latest();
        if (pins == 0) {
            _ = c.drawText(text_size, 16, y + 24, "The pins the firmware drives show here", theme.on_surface_variant);
        }
        while (pins != 0) : (pins &= pins - 1) {
            const pin: u6 = @intCast(@ctz(pins));
            const bit = @as(u64, 1) << pin;
            const row: Rect = .{ .x = 0, .y = y, .w = n.size.w, .h = row_h };
            y += row_h;
            if (row.y > n.size.h) break;
            c.fillRect(.{ .x = 0, .y = row.y + row_h - 1, .w = n.size.w, .h = 1 }, theme.outline_variant.withAlpha(0.4));

            // Its name, and its level now
            var name_buf: [16]u8 = undefined;
            const l = self.label(pin, &name_buf);
            const end_name = c.drawText(text_size, 12, row.y + 21, l.name, theme.on_surface);
            if (l.role.len != 0) _ = c.drawText(11, end_name + 6, row.y + 21, l.role, theme.on_surface_variant);
            const now_text: []const u8 = if (latest.driven & bit == 0) "–" else if (latest.levels & bit != 0) "1" else "0";
            _ = c.drawText(text_size, header_w - 18, row.y + 21, now_text, theme.primary);

            // High and low over time
            const old = c.clipTo(plot);
            defer c.restoreClip(old);
            const hi_y = row.y + 7;
            const lo_y = row.y + row_h - 8;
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
                    if ((ch.levels ^ state.levels) & bit == 0 and (ch.driven ^ state.driven) & bit == 0) continue;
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
        if (t.lines.len != 0 and y < n.size.h) {
            const row: Rect = .{ .x = 0, .y = y, .w = n.size.w, .h = row_h };
            _ = c.drawText(text_size, 12, row.y + 21, "Serial", theme.on_surface);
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
                c.fillRect(.{ .x = x, .y = row.y + 6, .w = 1.5, .h = row_h - 12 }, theme.on_surface_variant);
                if (next_x - x > 24) {
                    const clip = c.clipTo(.{ .x = x, .y = row.y, .w = next_x - x - 4, .h = row_h });
                    _ = c.drawText(12, x + 5, row.y + 21, line.text(), theme.on_surface);
                    c.restoreClip(clip);
                }
            }
        }

        // Now, when it is in view
        if (now_x >= plot.x and now_x <= plot.x + plot.w + 1)
            c.fillRect(.{ .x = now_x, .y = ruler_h, .w = 1, .h = n.size.h - ruler_h }, theme.on_surface_variant.withAlpha(0.6));
    }

    pub fn cursor(self: *const Timeline, n: *kete.WidgetNode, pos: kete.Point) ?kete.PointerCursor {
        if (self.view.drag_x != null) return .grabbing;
        return if (plotRect(n).contains(pos)) .grab else .default;
    }

    pub fn event(self: *const Timeline, n: *kete.WidgetNode, e: kete.Event) bool {
        const v = self.view;
        const now = self.trace.now_us;
        const plot = plotRect(n);
        switch (e) {
            .press => |pr| {
                if (pr.button != .left or !plot.contains(pr.pos)) return false;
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
                if (sc.dx != 0 and @abs(sc.dx) > @abs(sc.dy)) {
                    // Sideways: back or forward in time
                    v.setEnd(v.end(now) + @as(f64, sc.dx / plot.w) * v.span_us, now);
                } else if (sc.dy != 0) {
                    // Zoom, keeping the time under the pointer where it is (or the latest, live)
                    const factor = std.math.exp(@as(f64, sc.dy) * 0.004);
                    const span = std.math.clamp(v.span_us * factor, min_span_us, max_span_us);
                    if (!v.live()) {
                        const frac: f64 = std.math.clamp((sc.pos[0] - plot.x) / plot.w, 0, 1);
                        const anchor = v.end(now) - (1 - frac) * v.span_us;
                        v.setEnd(anchor + (1 - frac) * span, now);
                    }
                    v.span_us = span;
                } else return false;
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
    if (state.driven & bit == 0) {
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

test "dragging goes back in time, and back to the latest follows it again" {
    var v: View = .{};
    v.setEnd(1e6, 3_000_000);
    try std.testing.expect(!v.live());
    v.setEnd(4e6, 3_000_000);
    try std.testing.expect(v.live());
    v.zoomIn();
    try std.testing.expectEqual(@as(f64, 1e6), v.span_us);
}
