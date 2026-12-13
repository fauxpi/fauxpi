//! Runs a Pico 2 without a window: firmware from a UF2 file, UART0's output on stdout and the
//! GPIO pins' changes on stderr.

const std = @import("std");
const rp = @import("rp2350.zig");

pub const Options = struct {
    uf2_path: []const u8,
    /// Stop after this many instructions (0: run until the firmware stops).
    max_steps: u64 = 0,
    /// Stop when the chip's clock passes this many microseconds (0: no limit).
    max_us: u64 = 0,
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
    chip.boot();

    var steps: u64 = 0;
    while (opts.max_steps == 0 or steps < opts.max_steps) : (steps += 1) {
        chip.step();
        const core = &chip.cores[0];
        if (core.halted) |h| {
            std.debug.print("rp2350: core 0 stopped ({s}) at 0x{x:0>8}\n", .{ @tagName(h), core.r[15] });
            return;
        }
        if (opts.max_us != 0 and chip.nowUs() >= opts.max_us) return;
    }
    const core = &chip.cores[0];
    std.debug.print("rp2350: stopped after {d} instructions, {d} us; core 0 at 0x{x:0>8} ({s}), IPSR {d}, LR 0x{x:0>8}\n", .{
        steps, chip.nowUs(), core.r[15], @tagName(core.sleep), core.ipsr, core.r[14],
    });
}
