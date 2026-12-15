//! Runs a Pico 2 without a window: firmware from a UF2 file, what it prints (on its UARTs or USB
//! serial port) on stdout and the GPIO pins' changes on stderr.

const std = @import("std");
const rp = @import("rp2350.zig");

pub const Options = struct {
    uf2_path: []const u8,
    /// Stop after this many instructions (0: run until the firmware stops).
    max_steps: u64 = 0,
    /// Stop when the chip's clock passes this many microseconds (0: no limit).
    max_us: u64 = 0,
    /// Pins wired together, as "2-3".
    wires: []const []const u8 = &.{},
};

pub fn run(gpa: std.mem.Allocator, io: std.Io, opts: Options) !void {
    const file = try std.Io.Dir.cwd().readFileAlloc(io, opts.uf2_path, gpa, .limited(16 * 1024 * 1024));
    defer gpa.free(file);

    const chip = try rp.Rp2350.init(gpa, 4 * 1024 * 1024); // the Pico 2's 4 MB of flash
    defer chip.deinit();
    const written = chip.loadUf2(file) catch |err| {
        std.debug.print("{s}: not a UF2 file ({s})\n", .{ opts.uf2_path, @errorName(err) });
        return err;
    };
    if (written == 0) {
        std.debug.print("{s}: nothing in it for an RP2350's Arm cores\n", .{opts.uf2_path});
        return error.NoFirmware;
    }
    for (opts.wires) |w| {
        var it = std.mem.splitScalar(u8, w, '-');
        const a = std.fmt.parseInt(u6, it.next() orelse "", 10) catch return error.BadWire;
        const b = std.fmt.parseInt(u6, it.next() orelse "", 10) catch return error.BadWire;
        try chip.addWire(a, b);
    }
    chip.boot();

    var steps: u64 = 0;
    while (opts.max_steps == 0 or steps < opts.max_steps) : (steps += 1) {
        chip.step();
        const core = &chip.cores[0];
        if (core.halted) |h| {
            std.debug.print("rp2350: core 0 stopped ({s}) at 0x{x:0>8}\n", .{ @tagName(h), core.r[15] });
            if (core.ipsr == 3) {
                // In the HardFault handler: where the fault was, from the exception's frame
                const sp = core.r[13];
                const pc = chip.read32(0, sp +% 24) catch 0;
                const lr = chip.read32(0, sp +% 20) catch 0;
                std.debug.print("rp2350: a HardFault at 0x{x:0>8} (LR 0x{x:0>8}), CFSR 0x{x:0>8}\n", .{ pc, lr, core.cfsr });
            }
            return;
        }
        if (opts.max_us != 0 and chip.nowUs() >= opts.max_us) return;
    }
    const core = &chip.cores[0];
    std.debug.print("rp2350: stopped after {d} instructions, {d} us; core 0 at 0x{x:0>8} ({s}), IPSR {d}, LR 0x{x:0>8}\n", .{
        steps, chip.nowUs(), core.r[15], @tagName(core.sleep), core.ipsr, core.r[14],
    });
}
