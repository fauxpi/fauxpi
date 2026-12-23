//! A device that watches a chip's GPIOs change, and drives its own in answer, to the nanosecond:
//! what the bit-banged protocols need — a WS2812's train of pulses, a 1-Wire slot, a carrier burst.
//! Reading a pin every so often would miss them, so the chip tells a watcher of every change as
//! it happens, and looks at it again whenever it asks to be.

/// A device watching the pins.
pub const Watcher = struct {
    ptr: *anyopaque,
    poll_fn: *const fn (ptr: *anyopaque, levels: u64, now_ns: u64) ?u64,
    /// When it next wants looking at even if nothing changes (nanoseconds on the board's clock),
    /// as its last look left it: whoever holds it keeps this.
    due: ?u64 = null,

    /// Shows it the pins (`levels`, bit per GPIO) as they are at `now_ns`.
    pub fn poll(self: *Watcher, levels: u64, now_ns: u64) void {
        self.due = self.poll_fn(self.ptr, levels, now_ns);
    }

    /// A device of type `T`, which has a `pinsPoll(levels, now_ns)` method returning when it
    /// wants looking at next.
    pub fn of(comptime T: type, p: *T) Watcher {
        const Gen = struct {
            fn pollFn(ptr: *anyopaque, levels: u64, now_ns: u64) ?u64 {
                return T.pinsPoll(@ptrCast(@alignCast(ptr)), levels, now_ns);
            }
        };
        return .{ .ptr = p, .poll_fn = Gen.pollFn };
    }
};
