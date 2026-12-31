//! Writes the hardware oracle's SD card image: one file the Raspberry Pi Imager can install on a
//! card, holding the firmware the board boots from, a `config.txt` and the oracle's `kernel8.img`.
//!
//! Under FauxPi the oracle needs none of this. The simulator stands in for the firmware, so a test
//! hands it a card with the kernel and nothing else and the kernel starts. A real board has no such
//! shortcut: its ROM reads the card looking for Broadcom's firmware, and only that firmware knows
//! how to bring the SDRAM up and release the ARM cores. So the image a person installs is the test
//! card plus the two or three blobs that get as far as `_start`.
//!
//! The two boards do not boot the same way, which is why there are two images rather than one card
//! with both kernels. A Pi 4 keeps its second-stage loader in an EEPROM on the board and reads
//! `start4.elf` from the card; every earlier board has only a mask ROM, so the card must carry
//! `bootcode.bin` as well, and that pair reads `start.elf`. A board handed the other's firmware
//! does not boot.
//!
//! `zig build v3d-oracle` writes both images. Each is a whole card rather than a set of files
//! to copy, so the Raspberry Pi Imager installs one under "Use custom" with nothing to assemble by
//! hand -- and so does `dd`, for anyone who would rather. The board then boots in a second or two
//! and broadcasts its report to UDP port 9000, where `tcpdump -i any -A udp port 9000` on any
//! machine on the same network will see it; the same words go out of the serial port, for whoever
//! has a cable.
//!
//! usage: card --board=pi4|pi3 --kernel=<kernel8.img> --out=<image.img>

const std = @import("std");
const firmware = @import("firmware");
const mkimage = @import("mkimage");

const Board = enum { pi4, pi3 };

/// What the firmware is told to do with the card.
///
/// `arm_64bit=1` is the oracle's own requirement: it is an AArch64 image, linked to run from
/// 0x80000, which is where the firmware puts a 64-bit kernel.
///
/// `enable_uart=1` is for whoever has a serial cable. The oracle reports over Ethernet because the
/// board it was written for has no reachable console, but it says the same words on the PL011, and
/// this is what gets that port clocked. It pins the core clock at 250 MHz as a side effect, which
/// costs nothing we measure: the oracle reads power and identity registers, not timings.
fn configTxt(board: Board) []const u8 {
    const common =
        \\# FauxPi's hardware oracle: a bare-metal kernel that waits to be told which registers to
        \\# read. It announces itself by broadcast UDP to port 9000, says the same on the serial
        \\# port, and draws its findings on HDMI -- which is the only one of the three that works
        \\# when Ethernet is what has gone wrong.
        \\arm_64bit=1
        \\kernel=kernel8.img
        \\enable_uart=1
        \\init_uart_clock=48000000
        \\# Drive HDMI whether or not a monitor was found at boot. Without this a display switched
        \\# on after the board is the same as no display at all, and the screen is the channel that
        \\# matters most precisely when nothing else is reporting.
        \\hdmi_force_hotplug=1
        \\# Nothing here changes the display mode. A board that drew eleven rows and then, with
        \\# disable_overscan=1 added, drew nothing at all is not evidence against that line -- but
        \\# it is the only line that touches mode setup, and a report nobody can see is worth less
        \\# than a cropped one. The margin and the white band at the top of the picture show
        \\# cropping without asking the firmware for anything.
        \\
    ;
    return switch (board) {
        .pi4 => common ++
            \\# A Pi 4 B or a Pi 400. Reads the VideoCore VI (V3D 4.2) through the power manager.
            \\
        ,
        .pi3 => common ++
            \\# A Pi 3 Model B+, and only that one: its Ethernet is a LAN7515 behind the USB hub,
            \\# and a plain 3 B carries a LAN9514 the oracle does not speak to.
            \\
        ,
    };
}

/// The blobs a board's card carries: what its ROM goes looking for, and the device trees for the
/// boards this image is meant to boot on.
///
/// The firmware chooses a tree by the board's revision. With none to choose from it boots anyway,
/// but then its path to the kernel is not the path a Raspberry Pi OS card takes -- and being
/// comparable to that card is the whole job of an oracle.
fn blobsFor(which: Board) []const firmware.Download {
    return switch (which) {
        .pi4 => &(firmware.eeprom_boot ++ [_]firmware.Download{ firmware.dt_pi_4_b, firmware.dt_pi_400 }),
        .pi3 => &(firmware.rom_boot ++ [_]firmware.Download{firmware.dt_pi_3_b_plus}),
    };
}

pub fn main(init: std.process.Init) !u8 {
    const arena = init.arena.allocator();
    const io = init.io;
    const args = try init.minimal.args.toSlice(arena);

    var board: ?Board = null;
    var kernel_path: ?[]const u8 = null;
    var out_path: ?[]const u8 = null;
    for (args[1..]) |a| {
        if (std.mem.startsWith(u8, a, "--board=")) {
            board = std.meta.stringToEnum(Board, a["--board=".len..]) orelse {
                std.debug.print("--board takes pi4 or pi3\n", .{});
                return 2;
            };
        } else if (std.mem.startsWith(u8, a, "--kernel=")) {
            kernel_path = a["--kernel=".len..];
        } else if (std.mem.startsWith(u8, a, "--out=")) {
            out_path = a["--out=".len..];
        } else {
            std.debug.print("usage: card --board=pi4|pi3 --kernel=<kernel8.img> --out=<image.img>\n", .{});
            return 2;
        }
    }
    const which = board orelse return usageError();
    const kernel = kernel_path orelse return usageError();
    const out = out_path orelse return usageError();

    const cwd = std.Io.Dir.cwd();
    const cache = try firmware.cacheDir(arena, init.environ_map);
    try cwd.createDirPath(io, cache);

    const blobs = try firmware.fetchAll(arena, io, cache, blobsFor(which));

    var files: std.ArrayList(mkimage.File) = .empty;
    try files.append(arena, .{ .name = "config.txt", .data = configTxt(which) });
    try files.append(arena, .{
        .name = "kernel8.img",
        .data = try cwd.readFileAlloc(io, kernel, arena, .limited(16 << 20)),
    });
    for (blobs) |b| try files.append(arena, .{ .name = b.name, .data = b.data });

    const image = try mkimage.build(arena, .{}, files.items);
    const file = try cwd.createFile(io, out, .{});
    defer file.close(io);
    try file.writeStreamingAll(io, image);
    // The board and the size, and deliberately not `out`: the build hands this a path inside its
    // cache and installs the result somewhere else afterwards, so naming it here would send people
    // to a file that is not the one they asked for.
    std.debug.print("built the oracle card for a {s}: {d} KiB\n", .{
        switch (which) {
            .pi4 => "Raspberry Pi 4 B or 400",
            .pi3 => "Raspberry Pi 3 Model B+",
        },
        image.len >> 10,
    });
    return 0;
}

fn usageError() u8 {
    std.debug.print("card needs --board, --kernel and --out\n", .{});
    return 2;
}

fn carries(which: Board, name: []const u8) bool {
    for (blobsFor(which)) |f| if (std.mem.eql(u8, f.name, name)) return true;
    return false;
}

test "each board's card carries the loader its own ROM goes looking for" {
    // Nothing that boots can catch these two lists being swapped. FauxPi stands in for the
    // firmware and never reads a blob off the card, so to the simulator a Pi 4 image holding a Pi
    // 3's loader looks perfect; the first thing to notice would be a real board failing to start,
    // with no output to say why. Hence a test that reads the list rather than a boot that doesn't.
    try std.testing.expect(carries(.pi4, "start4.elf"));
    try std.testing.expect(!carries(.pi4, "start.elf"));
    try std.testing.expect(!carries(.pi4, "bootcode.bin"));

    // An earlier board needs the second stage its ROM cannot supply, and the firmware that one
    // loads, which is a different file from the Pi 4's by name as well as by contents.
    try std.testing.expect(carries(.pi3, "bootcode.bin"));
    try std.testing.expect(carries(.pi3, "start.elf"));
    try std.testing.expect(!carries(.pi3, "start4.elf"));

    // Broadcom's licence travels with Broadcom's firmware.
    try std.testing.expect(carries(.pi4, "LICENCE.broadcom"));
    try std.testing.expect(carries(.pi3, "LICENCE.broadcom"));
}

test "each board's card carries a device tree for every board it claims to boot" {
    // A Pi 400 is a Pi 4 B in a keyboard and boots the same image, behind a tree of its own.
    try std.testing.expect(carries(.pi4, "bcm2711-rpi-4-b.dtb"));
    try std.testing.expect(carries(.pi4, "bcm2711-rpi-400.dtb"));
    try std.testing.expect(carries(.pi3, "bcm2710-rpi-3-b-plus.dtb"));
}

test "the firmware is told to start a 64-bit kernel by the name the card holds" {
    for ([_]Board{ .pi4, .pi3 }) |which| {
        const cfg = configTxt(which);
        // The oracle is an AArch64 image linked for 0x80000; a firmware left to default would load
        // it as a 32-bit kernel and execute its first instruction in the wrong mode.
        try std.testing.expect(std.mem.indexOf(u8, cfg, "arm_64bit=1") != null);
        try std.testing.expect(std.mem.indexOf(u8, cfg, "kernel=kernel8.img") != null);
    }
}
