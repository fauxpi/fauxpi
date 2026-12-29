//! Edges a bus has put on the header's pins, waiting for the board's clock to reach them.
//!
//! A transfer this model does in one go — a frame exchanged the instant software writes the
//! FIFO, a byte handed to the console — takes real time on a real wire. The controller that did
//! it says what its pins would have done and when, and the chip plays that back as the clock
//! gets there, so the window shows the waveform a Raspberry Pi would show rather than a pin that
//! never moves.
//!
//! Software outruns the wire, as it cannot on the chip: these FIFOs are never full. The wave
//! holds a bounded stretch of what is still to come and no more, and gives up and starts again
//! from now when software has run further ahead than `max_ahead_ns`, so what the window shows
//! stays beside what the console shows rather than drifting behind it for as long as a board
//! runs.

const std = @import("std");

/// What a bus's pins do over a stretch of time, as steps: from each `at_ns` until the next, the
/// pins in `mask` are at `levels`.
pub const PinWave = struct {
    pub const Step = struct { at_ns: u64, levels: u64 };

    /// How many steps are kept: about two bytes of an SPI frame, or four I2C ones.
    pub const capacity = 512;
    /// How far ahead of the board's clock the wire may run before the wave is started again.
    pub const max_ahead_ns: u64 = 2_000_000;

    steps: [capacity]Step = undefined,
    head: u16 = 0,
    len: u16 = 0,
    /// The pins this bus drives while it is laid out, and where they are now.
    mask: u64 = 0,
    levels: u64 = 0,
    /// When the wire is free for the next frame.
    free_ns: u64 = 0,

    pub fn clear(self: *PinWave) void {
        self.head = 0;
        self.len = 0;
    }

    /// Takes a step. The step waiting longest goes when there is no room for it.
    pub fn push(self: *PinWave, at_ns: u64, levels: u64) void {
        if (self.len == capacity) {
            self.head = (self.head + 1) % capacity;
            self.len -= 1;
        }
        self.steps[(self.head + self.len) % capacity] = .{ .at_ns = at_ns, .levels = levels };
        self.len += 1;
    }

    /// When the next frame should start: where the wire is free, unless software has run so far
    /// ahead of the clock that what is queued is no longer worth showing.
    pub fn startFor(self: *PinWave, now_ns: u64) u64 {
        if (self.free_ns > now_ns + max_ahead_ns) {
            self.clear();
            self.free_ns = now_ns;
        }
        return @max(self.free_ns, now_ns);
    }

    /// Runs the wire up to `now_ns`: every step it has reached settles onto the pins.
    pub fn advance(self: *PinWave, now_ns: u64) void {
        while (self.len != 0) {
            const s = self.steps[self.head];
            if (s.at_ns > now_ns) return;
            self.levels = s.levels;
            self.head = (self.head + 1) % capacity;
            self.len -= 1;
        }
    }

    /// When the wire next moves.
    pub fn nextEdgeNs(self: *const PinWave, now_ns: u64) ?u64 {
        if (self.len == 0) return null;
        const at = self.steps[self.head].at_ns;
        return if (at <= now_ns) now_ns else at;
    }

    pub fn busy(self: *const PinWave) bool {
        return self.len != 0;
    }
};

const testing = std.testing;

test "a wave settles each step onto the pins as the clock reaches it" {
    var w: PinWave = .{ .mask = 0b11 };
    w.push(100, 0b01);
    w.push(200, 0b10);
    w.push(300, 0b00);

    w.advance(50);
    try testing.expectEqual(@as(u64, 0), w.levels);
    w.advance(150);
    try testing.expectEqual(@as(u64, 0b01), w.levels);
    // Reaching several at once leaves the pins where the last of them puts them
    w.advance(300);
    try testing.expectEqual(@as(u64, 0), w.levels);
    try testing.expect(!w.busy());
    try testing.expectEqual(@as(?u64, null), w.nextEdgeNs(300));
}

test "the next edge is the step ahead, and now for one the clock has already passed" {
    var w: PinWave = .{};
    w.push(100, 1);
    try testing.expectEqual(@as(?u64, 100), w.nextEdgeNs(0));
    try testing.expectEqual(@as(?u64, 150), w.nextEdgeNs(150));
}

test "a wave that software has run far ahead of is given up and started again from now" {
    var w: PinWave = .{};
    w.free_ns = 10 * PinWave.max_ahead_ns;
    w.push(w.free_ns, 1);

    // Still within reach: the next frame follows the one before it
    try testing.expectEqual(w.free_ns, w.startFor(w.free_ns - PinWave.max_ahead_ns / 2));
    try testing.expect(w.busy());

    // Further ahead than that, and what was queued is dropped for what is happening now
    const now = 1000;
    try testing.expectEqual(@as(u64, now), w.startFor(now));
    try testing.expect(!w.busy());
}

test "a wave keeps a bounded stretch: the step waiting longest goes when it is full" {
    var w: PinWave = .{};
    for (0..PinWave.capacity + 10) |i| w.push(@intCast(i + 1), @intCast(i));
    try testing.expectEqual(@as(u16, PinWave.capacity), w.len);
    // The ten oldest went, so the first still waiting is the eleventh pushed
    try testing.expectEqual(@as(u64, 11), w.steps[w.head].at_ns);
}
