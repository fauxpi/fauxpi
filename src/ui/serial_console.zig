//! A microcontroller's serial console: what it prints (on its UART and USB serial port), and
//! what is typed to it, as a terminal sends it (and shows, marked as typed).

const std = @import("std");

pub const SerialConsole = struct {
    /// What was printed, and typed: the latest `max_kept` bytes of it, and which were typed.
    text: [max_kept]u8 = undefined,
    typed: [max_kept]bool = undefined,
    len: usize = 0,
    /// What is typed, for the microcontroller to take.
    input: [256]u8 = undefined,
    input_len: usize = 0,
    /// How many lines up from the latest the view is scrolled.
    scroll: usize = 0,
    /// Changes when the text does.
    gen: u32 = 0,
    /// What is selected, as where it starts and ends in `text`: the same offset twice when
    /// nothing is. Which of the two the pointer went down on is not kept apart, so a selection
    /// dragged backwards is the same as one dragged forwards.
    sel_a: usize = 0,
    sel_b: usize = 0,
    /// Set while the pointer is down in the console, so that moving it carries the selection.
    selecting: bool = false,

    const max_kept = 64 * 1024;

    pub fn clear(self: *SerialConsole) void {
        self.len = 0;
        self.scroll = 0;
        self.input_len = 0;
        self.clearSelection();
        self.gen +%= 1;
    }

    pub fn clearSelection(self: *SerialConsole) void {
        self.sel_a = 0;
        self.sel_b = 0;
        self.selecting = false;
    }

    /// Where in `text` the character `i` bytes into `line` is.
    pub fn offsetOf(self: *const SerialConsole, line: []const u8, i: usize) usize {
        return @intFromPtr(line.ptr) - @intFromPtr(&self.text) + i;
    }

    /// What is selected, from where to where, or nothing when the two ends are together.
    pub fn selection(self: *const SerialConsole) ?[2]usize {
        const lo = @min(self.sel_a, self.sel_b);
        const hi = @max(self.sel_a, self.sel_b);
        if (lo == hi) return null;
        return .{ lo, @min(hi, self.len) };
    }

    /// The selected text, or all of it when none is: what a copy takes.
    pub fn selectedText(self: *const SerialConsole) []const u8 {
        const sel = self.selection() orelse return self.text[0..self.len];
        return self.text[sel[0]..sel[1]];
    }

    pub fn selectAll(self: *SerialConsole) void {
        self.sel_a = 0;
        self.sel_b = self.len;
    }

    /// Adds what was printed (carriage returns are dropped, a terminal's new lines being enough).
    /// Scrolled back, the view stays where it is.
    pub fn append(self: *SerialConsole, bytes: []const u8) void {
        for (bytes) |b| {
            if (b == '\r') continue;
            self.add(b, false);
            if (b == '\n' and self.scroll != 0) self.scroll += 1;
        }
        if (bytes.len != 0) self.gen +%= 1;
    }

    /// Scrolls back (or, by a negative number, forward) `lines`: no further back than shows the
    /// first line at the top of a view `fit` lines tall.
    pub fn scrollBy(self: *SerialConsole, lines: isize, fit: usize) void {
        const max = self.lineCount() -| fit;
        self.scroll = @intCast(std.math.clamp(@as(isize, @intCast(self.scroll)) + lines, 0, @as(isize, @intCast(max))));
    }

    fn add(self: *SerialConsole, b: u8, typed: bool) void {
        if (self.len == self.text.len) {
            // Full: the oldest half goes, and with it any selection, which is kept as where in
            // the text it is and would otherwise come to rest over whatever moved into its place
            self.clearSelection();
            const keep = self.text.len / 2;
            std.mem.copyForwards(u8, self.text[0..keep], self.text[self.text.len - keep ..]);
            std.mem.copyForwards(bool, self.typed[0..keep], self.typed[self.typed.len - keep ..]);
            self.len = keep;
        }
        self.text[self.len] = b;
        self.typed[self.len] = typed;
        self.len += 1;
    }

    /// Types `bytes`; and shows them, as typed: Enter starts a new line, and Backspace takes back
    /// what was typed on this one (other control characters show nothing).
    pub fn send(self: *SerialConsole, bytes: []const u8) void {
        const n = @min(bytes.len, self.input.len - self.input_len);
        @memcpy(self.input[self.input_len..][0..n], bytes[0..n]);
        self.input_len += n;
        for (bytes[0..n]) |b| switch (b) {
            '\r' => self.add('\n', true),
            0x7f, 0x08 => if (self.len > 0 and self.typed[self.len - 1] and self.text[self.len - 1] != '\n') {
                // (A whole character, if it was more than a byte)
                self.len -= 1;
                while (self.len > 0 and self.typed[self.len - 1] and self.text[self.len] & 0xc0 == 0x80) self.len -= 1;
            },
            else => if (b >= 0x20) self.add(b, true),
        };
        if (n != 0) {
            self.gen +%= 1;
            self.scroll = 0;
        }
    }

    /// Whether the byte at `line[i]` (a line `lastLines` gave) was typed.
    pub fn wasTyped(self: *const SerialConsole, line: []const u8, i: usize) bool {
        return self.typed[@intFromPtr(line.ptr) - @intFromPtr(&self.text) + i];
    }

    /// Takes what has been typed.
    pub fn takeInput(self: *SerialConsole, buf: []u8) []const u8 {
        const n = @min(buf.len, self.input_len);
        @memcpy(buf[0..n], self.input[0..n]);
        std.mem.copyForwards(u8, self.input[0 .. self.input_len - n], self.input[n..self.input_len]);
        self.input_len -= n;
        return buf[0..n];
    }

    /// The bytes a terminal sends for a key: its character, or a control character.
    pub fn keyBytes(buf: *[4]u8, char: ?u21, ctrl_letter: ?u8, special: Special) []const u8 {
        switch (special) {
            .enter => return "\r",
            .backspace => return "\x7f",
            .tab => return "\t",
            .escape => return "\x1b",
            .none => {},
        }
        if (ctrl_letter) |l| {
            buf[0] = l & 0x1f;
            return buf[0..1];
        }
        const c = char orelse return "";
        const n = std.unicode.utf8Encode(c, buf) catch return "";
        return buf[0..n];
    }

    pub const Special = enum { none, enter, backspace, tab, escape };

    /// The lines that end at the latest (less `scroll`), at most `max` of them, oldest first;
    /// the last is the line being printed.
    pub fn lastLines(self: *const SerialConsole, out: [][]const u8) [][]const u8 {
        const text = self.text[0..self.len];
        var end = text.len;
        var skipped: usize = 0;
        var n: usize = 0;
        var buf_end = out.len;
        while (buf_end > 0) {
            const start = if (std.mem.lastIndexOfScalar(u8, text[0..end], '\n')) |i| i + 1 else 0;
            if (skipped < self.scroll) {
                skipped += 1;
            } else {
                buf_end -= 1;
                out[buf_end] = text[start..end];
                n += 1;
            }
            if (start == 0) break;
            end = start - 1;
        }
        return out[buf_end..][0..n];
    }

    /// How many lines there are.
    pub fn lineCount(self: *const SerialConsole) usize {
        return std.mem.count(u8, self.text[0..self.len], "\n") + 1;
    }
};

test "scrolled back, the console stays put as more is printed, and goes no further back than its first line" {
    var c: SerialConsole = .{};
    c.append("1\n2\n3\n4\n5");
    var buf: [2][]const u8 = undefined;
    c.scrollBy(10, 2);
    try std.testing.expectEqual(@as(usize, 3), c.scroll);
    try std.testing.expectEqualStrings("1", c.lastLines(&buf)[0]);
    try std.testing.expectEqualStrings("2", c.lastLines(&buf)[1]);
    c.scrollBy(-1, 2);
    c.append("\n6\n7");
    try std.testing.expectEqualStrings("2", c.lastLines(&buf)[0]);
    try std.testing.expectEqualStrings("3", c.lastLines(&buf)[1]);
}

test "the console keeps lines, and scrolls back through them" {
    var c: SerialConsole = .{};
    c.append("one\r\ntwo\r\nthr");
    c.append("ee\n");
    var buf: [8][]const u8 = undefined;
    const lines = c.lastLines(&buf);
    try std.testing.expectEqual(@as(usize, 4), lines.len);
    try std.testing.expectEqualStrings("one", lines[0]);
    try std.testing.expectEqualStrings("three", lines[2]);
    try std.testing.expectEqualStrings("", lines[3]);
    c.scroll = 2;
    const up = c.lastLines(buf[0..1]);
    try std.testing.expectEqualStrings("two", up[0]);
}

test "keys are sent as a terminal sends them" {
    var buf: [4]u8 = undefined;
    try std.testing.expectEqualStrings("\r", SerialConsole.keyBytes(&buf, null, null, .enter));
    try std.testing.expectEqualStrings("\x03", SerialConsole.keyBytes(&buf, null, 'c', .none));
    try std.testing.expectEqualStrings("é", SerialConsole.keyBytes(&buf, 'é', null, .none));
    var c: SerialConsole = .{};
    c.send("hi");
    var out: [1]u8 = undefined;
    try std.testing.expectEqualStrings("h", c.takeInput(&out));
    try std.testing.expectEqualStrings("i", c.takeInput(&out));
}

test "what is typed shows, marked as typed, after what was printed" {
    var c: SerialConsole = .{};
    c.append("> ");
    c.send("lsx\x7f\r");
    c.append("ok\n");
    var buf: [8][]const u8 = undefined;
    const lines = c.lastLines(&buf);
    try std.testing.expectEqualStrings("> ls", lines[0]);
    try std.testing.expect(!c.wasTyped(lines[0], 1));
    try std.testing.expect(c.wasTyped(lines[0], 2));
    try std.testing.expectEqualStrings("ok", lines[1]);
    try std.testing.expect(!c.wasTyped(lines[1], 0));
    // Backspace takes back only what was typed
    c.send("\x7f");
    try std.testing.expectEqual(@as(usize, 8), c.len);
}

test "what is selected in the console is where it is in the text, so scrolling does not move it" {
    var c: SerialConsole = .{};
    c.append("alpha\nbravo\ncharlie\n");
    var buf: [4][]const u8 = undefined;
    const lines = c.lastLines(&buf);

    // Nothing selected is no selection, and a copy then takes the whole log
    try std.testing.expectEqual(@as(?[2]usize, null), c.selection());
    try std.testing.expectEqualStrings("alpha\nbravo\ncharlie\n", c.selectedText());

    // From the middle of one line to the middle of a later one, taking the new line between
    c.sel_a = c.offsetOf(lines[0], 2); // "alpha" -> "pha"
    c.sel_b = c.offsetOf(lines[1], 3); // "bravo" -> "bra"
    try std.testing.expectEqualStrings("pha\nbra", c.selectedText());

    // Dragged the other way it is the same text
    const a = c.sel_a;
    c.sel_a = c.sel_b;
    c.sel_b = a;
    try std.testing.expectEqualStrings("pha\nbra", c.selectedText());

    // Scrolling back does not move it: it is held as where in the text it is, not which row
    c.scrollBy(2, 1);
    try std.testing.expectEqualStrings("pha\nbra", c.selectedText());

    c.selectAll();
    try std.testing.expectEqualStrings("alpha\nbravo\ncharlie\n", c.selectedText());
    c.clearSelection();
    try std.testing.expectEqual(@as(?[2]usize, null), c.selection());
}

test "a selection goes when the text it points into is dropped" {
    // The buffer keeps the latest bytes and throws the oldest half away when it fills. Offsets
    // into it would then be over whatever slid into their place, selecting text nobody picked.
    var c: SerialConsole = .{};
    var filler: [1024]u8 = @splat('x');
    while (c.len < c.text.len - 2048) c.append(&filler);
    c.selectAll();
    try std.testing.expect(c.selection() != null);
    while (c.len > c.text.len / 2 + 4096) c.append(&filler);
    try std.testing.expectEqual(@as(?[2]usize, null), c.selection());
}
