//! A device on an SPI bus, as a controller sees it: any board's SPI controller can talk to any
//! device through this.

pub const Device = struct {
    ptr: *anyopaque,
    vtable: *const VTable,

    pub const VTable = struct {
        select: *const fn (ptr: *anyopaque, selected: bool) void,
        transfer: *const fn (ptr: *anyopaque, out: u16, bits: u5) u16,
    };

    /// Its chip select was driven low (`selected`), or let go high.
    pub fn select(self: Device, selected: bool) void {
        self.vtable.select(self.ptr, selected);
    }
    /// A frame of `bits` (4 to 16) sent to it, MSB first: what it sends back at the same time.
    pub fn transfer(self: Device, out: u16, bits: u5) u16 {
        return self.vtable.transfer(self.ptr, out, bits);
    }

    /// A device of type `T`, which has `spiSelect` and `spiTransfer` methods.
    pub fn of(comptime T: type, p: *T) Device {
        const Gen = struct {
            fn selectFn(ptr: *anyopaque, selected: bool) void {
                T.spiSelect(@ptrCast(@alignCast(ptr)), selected);
            }
            fn transferFn(ptr: *anyopaque, out: u16, bits: u5) u16 {
                return T.spiTransfer(@ptrCast(@alignCast(ptr)), out, bits);
            }
            const vtable: VTable = .{ .select = selectFn, .transfer = transferFn };
        };
        return .{ .ptr = p, .vtable = &Gen.vtable };
    }
};

/// A device's own pins, besides its bus's: wired to the chip's GPIOs, which it reads (as a
/// display's D/C pin) or drives (as its BUSY pin).
pub const Pins = struct {
    ctx: *anyopaque,
    level_fn: *const fn (ctx: *anyopaque, pin: u6) bool,
    drive_fn: *const fn (ctx: *anyopaque, pin: u6, level: ?bool) void,

    /// Whether GPIO `pin` is high.
    pub fn level(self: Pins, pin: u6) bool {
        return self.level_fn(self.ctx, pin);
    }
    /// Drives GPIO `pin` high or low (or, null, lets it go).
    pub fn drive(self: Pins, pin: u6, l: ?bool) void {
        self.drive_fn(self.ctx, pin, l);
    }

    /// A chip's, which has `devicePinLevel(pin)` and `driveDevicePin(pin, level)` methods.
    pub fn of(comptime T: type, p: *T) Pins {
        const Gen = struct {
            fn levelFn(ctx: *anyopaque, pin: u6) bool {
                return T.devicePinLevel(@ptrCast(@alignCast(ctx)), pin);
            }
            fn driveFn(ctx: *anyopaque, pin: u6, l: ?bool) void {
                T.driveDevicePin(@ptrCast(@alignCast(ctx)), pin, l);
            }
        };
        return .{ .ctx = p, .level_fn = Gen.levelFn, .drive_fn = Gen.driveFn };
    }
};
