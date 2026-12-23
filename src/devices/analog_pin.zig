//! A device that puts a voltage on a pin, as a potentiometer or a microphone does: what the
//! chip's analogue-to-digital converter reads there.

/// A voltage source on one or more of a chip's pins.
pub const Source = struct {
    ptr: *anyopaque,
    mv_fn: *const fn (ptr: *anyopaque, pin: u6, now_us: u64) u16,

    /// What it holds GPIO `pin` at, in millivolts, at `now_us` on the board's clock.
    pub fn millivolts(self: Source, pin: u6, now_us: u64) u16 {
        return self.mv_fn(self.ptr, pin, now_us);
    }

    /// A device of type `T`, which has an `analogMv(pin, now_us)` method.
    pub fn of(comptime T: type, p: *T) Source {
        const Gen = struct {
            fn mvFn(ptr: *anyopaque, pin: u6, now_us: u64) u16 {
                return T.analogMv(@ptrCast(@alignCast(ptr)), pin, now_us);
            }
        };
        return .{ .ptr = p, .mv_fn = Gen.mvFn };
    }
};
