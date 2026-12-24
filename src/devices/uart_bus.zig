//! A device on a UART, as the other end of the line sees it: bytes each way, and nothing else.
//! What the chip sends arrives a byte at a time; what the device says goes back on the chip's RX.
//! A device that speaks when it likes rather than when spoken to — a GPS sending its sentences
//! once a second — asks to be looked at again through the pin watcher it also is, which is what
//! the chip's devices are given time by.

const std = @import("std");

/// The line back to the chip: what a device sends comes in on the UART it is on.
pub const Line = struct {
    ctx: *anyopaque,
    instance: u1,
    send_fn: *const fn (ctx: *anyopaque, instance: u1, bytes: []const u8) void,

    pub fn send(self: Line, bytes: []const u8) void {
        self.send_fn(self.ctx, self.instance, bytes);
    }

    /// The line of a chip of type `T`, which has a `uartSend` method.
    pub fn of(comptime T: type, p: *T, instance: u1) Line {
        const Gen = struct {
            fn sendFn(ctx: *anyopaque, which: u1, bytes: []const u8) void {
                T.uartSend(@ptrCast(@alignCast(ctx)), which, bytes);
            }
        };
        return .{ .ctx = p, .instance = instance, .send_fn = Gen.sendFn };
    }
};

/// A device on a UART, as the chip sees it.
pub const Device = struct {
    ptr: *anyopaque,
    receive_fn: *const fn (ptr: *anyopaque, byte: u8) void,

    /// A byte the chip has sent it.
    pub fn receive(self: Device, byte: u8) void {
        self.receive_fn(self.ptr, byte);
    }

    /// A device of type `T`, which has a `uartReceive` method.
    pub fn of(comptime T: type, p: *T) Device {
        const Gen = struct {
            fn receiveFn(ptr: *anyopaque, byte: u8) void {
                T.uartReceive(@ptrCast(@alignCast(ptr)), byte);
            }
        };
        return .{ .ptr = p, .receive_fn = Gen.receiveFn };
    }
};
