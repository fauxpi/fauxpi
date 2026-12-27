//! Runs a Pico or Pico 2 without a window: firmware from a UF2 file, what it prints (on its UARTs or USB
//! serial port) on stdout and the GPIO pins' changes on stderr.

const std = @import("std");
const rp = @import("../rp2/rp2.zig");
const pin_devices = @import("../devices/pin_devices.zig");
const gspi = @import("../devices/cyw43_gspi.zig");
const Cyw43430 = @import("../devices/cyw43430.zig").Cyw43430;

pub const Board = rp.Board;

pub const Options = struct {
    board: Board = .pico_2,
    uf2_path: []const u8,
    /// Stop after this many instructions (0: run until the firmware stops).
    max_steps: u64 = 0,
    /// Stop when the chip's clock passes this many microseconds (0: no limit).
    max_us: u64 = 0,
    /// Pins wired together, as "2-3".
    wires: []const []const u8 = &.{},
    devices: []const PinDevice = &.{},
    /// The Pico W's access point (as a Raspberry Pi's Wi-Fi finds): its name, security and
    /// password.
    wifi_name: []const u8 = "FauxPi",
    wifi_security: Cyw43430.Security = .wpa2_personal,
    wifi_password: []const u8 = "raspberry",
};

/// A device on the pins: on I2C as "bmp280@4" (its SDA pin), or SPI as "bmp280@18,17" (its SCK
/// and chip select pins).
pub const PinDevice = struct { bus: pin_devices.Bus, spec: []const u8 };

pub fn run(gpa: std.mem.Allocator, io: std.Io, opts: Options) !void {
    const file = try std.Io.Dir.cwd().readFileAlloc(io, opts.uf2_path, gpa, .limited(16 * 1024 * 1024));
    defer gpa.free(file);
    // Firmware for the RP2350's RISC-V cores runs on those, not on its Arm ones
    if (opts.board.model() == .rp2350 and rp.uf2Arch(file) == .riscv)
        return runChip(rp.Rp2350Riscv, gpa, io, opts, file);
    switch (opts.board) {
        inline else => |b| return runChip(rp.Chip(comptime b.model()), gpa, io, opts, file),
    }
}

fn runChip(comptime Chip: type, gpa: std.mem.Allocator, io: std.Io, opts: Options, file: []const u8) !void {
    const name = @tagName(opts.board.model());
    const chip = try Chip.init(gpa, opts.board.flashSize());
    defer chip.deinit();
    const wlan: ?*rp.Gspi = if (opts.board.hasWlan()) try gspi.create(gpa, io, rp.Board.wlanMac()) else null;
    defer if (wlan) |g| gspi.destroy(g, gpa);
    if (wlan) |g| {
        g.wifi.setAccessPointName(opts.wifi_name);
        g.wifi.setAccessPointSecurity(opts.wifi_security, opts.wifi_password);
        chip.attachWlan(g);
    }
    const written = chip.loadUf2(file) catch |err| {
        std.debug.print("{s}: not a UF2 file ({s})\n", .{ opts.uf2_path, @errorName(err) });
        return err;
    };
    if (written == 0) {
        std.debug.print("{s}: nothing in it for an {s}'s {s} cores\n", .{
            opts.uf2_path,
            if (opts.board.model() == .rp2040) "RP2040" else "RP2350",
            if (Chip.riscv) "RISC-V" else "Arm",
        });
        return error.NoFirmware;
    }
    for (opts.wires) |w| {
        var it = std.mem.splitScalar(u8, w, '-');
        const a = std.fmt.parseInt(u6, it.next() orelse "", 10) catch return error.BadWire;
        const b = std.fmt.parseInt(u6, it.next() orelse "", 10) catch return error.BadWire;
        try chip.addWire(a, b);
    }
    var devices: [8]pin_devices.PinDevice = undefined;
    for (opts.devices, 0..) |dev, i| {
        devices[i] = pin_devices.PinDevice.parse(dev.spec) catch |err| {
            std.debug.print("{s}: {s} (expected a device, as bmp280, and its bus or pins)\n", .{ dev.spec, @errorName(err) });
            return error.BadDevice;
        };
        if (devices[i].bus.bus() != dev.bus) {
            std.debug.print("{s}: not on {s}\n", .{ dev.spec, switch (dev.bus) {
                .spi => "SPI",
                .i2c => "I2C",
                .gpio => "the GPIOs",
                .uart => "UART",
                .bluetooth => "Bluetooth",
            } });
            return error.BadDevice;
        }
        try devices[i].attach(chip);
    }
    chip.boot();

    var steps: u64 = 0;
    var core1_reported = false;
    while (opts.max_steps == 0 or steps < opts.max_steps) : (steps += 1) {
        chip.step();
        // The devices get on with whatever they do of their own accord, now and again: often
        // enough for what a sensor measures over milliseconds, rarely enough not to be felt
        if (opts.devices.len != 0 and steps % 4096 == 0) {
            for (devices[0..opts.devices.len]) |*d| d.tick(chip.nowUs());
        }
        const core1 = &chip.cores[1];
        if (core1.halted != null and !core1_reported) {
            core1_reported = true;
            std.debug.print("{s}: core 1 stopped ({s}) at 0x{x:0>8}\n", .{ name, @tagName(core1.halted.?), core1.programCounter() });
        }
        const core = &chip.cores[0];
        if (core.halted) |h| {
            // Core 1 runs on without it (for a while, if it is busy), as it would on the chip
            const run_on_until = chip.nowUs() + core1_run_on_us;
            while (!chip.idle() and chip.nowUs() < run_on_until) chip.step();
            std.debug.print("{s}: core 0 stopped ({s}) at 0x{x:0>8}\n", .{ name, @tagName(h), core.programCounter() });
            if (Chip.riscv) {
                // What the core last trapped on, which is where a RISC-V program goes wrong
                std.debug.print("{s}: mcause 0x{x:0>8}, mepc 0x{x:0>8}, mtval 0x{x:0>8}\n", .{ name, core.mcause, core.mepc, core.mtval });
            } else if (core.ipsr == 3) {
                // In the HardFault handler: where the fault was, from the exception's frame
                const sp = core.r[13];
                const pc = chip.read32(0, sp +% 24) catch 0;
                const lr = chip.read32(0, sp +% 20) catch 0;
                std.debug.print("{s}: a HardFault at 0x{x:0>8} (LR 0x{x:0>8}), CFSR 0x{x:0>8}\n", .{ name, pc, lr, core.cfsr });
            }
            return;
        }
        if (opts.max_us != 0 and chip.nowUs() >= opts.max_us) return;
    }
    const core = &chip.cores[0];
    if (Chip.riscv) {
        std.debug.print("{s}: stopped after {d} instructions, {d} us; core 0 at 0x{x:0>8} ({s}), ra 0x{x:0>8}\n", .{
            name, steps, chip.nowUs(), core.programCounter(), @tagName(core.sleep), core.x[1],
        });
    } else {
        std.debug.print("{s}: stopped after {d} instructions, {d} us; core 0 at 0x{x:0>8} ({s}), IPSR {d}, LR 0x{x:0>8}\n", .{
            name, steps, chip.nowUs(), core.programCounter(), @tagName(core.sleep), core.ipsr, core.r[14],
        });
    }
}

/// How long core 1 may run on, once core 0 has stopped (simulated microseconds).
const core1_run_on_us = 100_000;
