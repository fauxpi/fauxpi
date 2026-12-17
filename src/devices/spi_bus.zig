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
