//! A device on an I2C bus, as a controller (the master) sees it: any board's I2C controller can
//! talk to any device through this.

const std = @import("std");

pub const Device = struct {
    ptr: *anyopaque,
    vtable: *const VTable,

    pub const VTable = struct {
        acks: *const fn (ptr: *anyopaque, addr: u7) bool,
        start: *const fn (ptr: *anyopaque, addr: u7, read: bool) void,
        write: *const fn (ptr: *anyopaque, byte: u8) ?bool,
        read: *const fn (ptr: *anyopaque, last: bool) ?u8,
        stop: *const fn (ptr: *anyopaque) void,
    };

    /// Whether it answers (ACKs) a START with address `addr`.
    pub fn acks(self: Device, addr: u7) bool {
        return self.vtable.acks(self.ptr, addr);
    }
    /// A START (or repeated START) to `addr`, which it ACKed, to write to it or (`read`) read.
    pub fn start(self: Device, addr: u7, is_read: bool) void {
        self.vtable.start(self.ptr, addr, is_read);
    }
    /// A byte written to it: whether it ACKs it (null: not yet; it holds the clock low).
    pub fn write(self: Device, byte: u8) ?bool {
        return self.vtable.write(self.ptr, byte);
    }
    /// The next byte read from it, the master NACKing it if it is the `last` (null: not yet; it
    /// holds the clock low).
    pub fn read(self: Device, last: bool) ?u8 {
        return self.vtable.read(self.ptr, last);
    }
    /// A STOP: the end of the transfer.
    pub fn stop(self: Device) void {
        self.vtable.stop(self.ptr);
    }

    /// A device of type `T`, which has these functions as methods.
    pub fn of(comptime T: type, p: *T) Device {
        const Gen = struct {
            fn acksFn(ptr: *anyopaque, addr: u7) bool {
                return T.i2cAcks(@ptrCast(@alignCast(ptr)), addr);
            }
            fn startFn(ptr: *anyopaque, addr: u7, is_read: bool) void {
                T.i2cStart(@ptrCast(@alignCast(ptr)), addr, is_read);
            }
            fn writeFn(ptr: *anyopaque, byte: u8) ?bool {
                return T.i2cWrite(@ptrCast(@alignCast(ptr)), byte);
            }
            fn readFn(ptr: *anyopaque, last: bool) ?u8 {
                return T.i2cRead(@ptrCast(@alignCast(ptr)), last);
            }
            fn stopFn(ptr: *anyopaque) void {
                T.i2cStop(@ptrCast(@alignCast(ptr)));
            }
            const vtable: VTable = .{ .acks = acksFn, .start = startFn, .write = writeFn, .read = readFn, .stop = stopFn };
        };
        return .{ .ptr = p, .vtable = &Gen.vtable };
    }
};

/// A device made of registers, as most sensors are: a write's first byte sets the register
/// address, the rest write registers from there; a read reads from there on. `T` gives its
/// address (`i2c_addr`) and `readReg(reg) u8` and `writeReg(reg, v)`.
pub fn RegisterDevice(comptime T: type) type {
    return struct {
        pub fn i2cAcks(self: *T, addr: u7) bool {
            return addr == self.i2c_addr;
        }
        pub fn i2cStart(self: *T, addr: u7, is_read: bool) void {
            _ = addr;
            self.i2c_first = !is_read;
        }
        pub fn i2cWrite(self: *T, byte: u8) ?bool {
            if (self.i2c_first) {
                self.i2c_first = false;
                self.i2c_reg = byte;
            } else {
                self.writeReg(self.i2c_reg, byte);
                self.i2c_reg +%= 1;
            }
            return true;
        }
        pub fn i2cRead(self: *T, last: bool) ?u8 {
            _ = last;
            const v = self.readReg(self.i2c_reg);
            self.i2c_reg +%= 1;
            return v;
        }
        pub fn i2cStop(self: *T) void {
            _ = self;
        }
    };
}

test "a register device: a write sets the address, then reads from it" {
    const Regs = struct {
        i2c_addr: u7 = 0x40,
        i2c_first: bool = false,
        i2c_reg: u8 = 0,
        regs: [256]u8 = @splat(0),
        const R = RegisterDevice(@This());
        pub const i2cAcks = R.i2cAcks;
        pub const i2cStart = R.i2cStart;
        pub const i2cWrite = R.i2cWrite;
        pub const i2cRead = R.i2cRead;
        pub const i2cStop = R.i2cStop;
        pub fn readReg(self: *@This(), reg: u8) u8 {
            return self.regs[reg];
        }
        pub fn writeReg(self: *@This(), reg: u8, v: u8) void {
            self.regs[reg] = v;
        }
    };
    var r: Regs = .{};
    const d = Device.of(Regs, &r);
    try std.testing.expect(!d.acks(0x41));
    try std.testing.expect(d.acks(0x40));
    d.start(0x40, false);
    _ = d.write(0x10);
    _ = d.write(0xaa);
    _ = d.write(0xbb);
    d.start(0x40, false);
    _ = d.write(0x10);
    d.start(0x40, true);
    try std.testing.expectEqual(@as(?u8, 0xaa), d.read(false));
    try std.testing.expectEqual(@as(?u8, 0xbb), d.read(true));
    d.stop();
}
