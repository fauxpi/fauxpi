//! The Raspberry Pi firmware a real board needs on its card: downloaded once into the cache, and
//! checked against the hash this source was written against.
//!
//! Everything comes from one tag of Raspberry Pi's firmware repository, so a card carries one
//! firmware build rather than a mixture of whatever was lying about. The hashes are not belt and
//! braces: these are binaries nobody here can read, going onto a board that will run them before
//! any of our own code, so "the file I meant" has to be decidable without opening it.
//!
//! The blobs are Broadcom's, redistributable for use on Raspberry Pi hardware, so they are fetched
//! rather than kept in the repository, and `LICENCE.broadcom` goes on every card beside them.

const std = @import("std");

/// The release that everything is taken from.
pub const tag = "1.20260915";

pub const Download = struct { name: []const u8, sha256: []const u8 };

/// A file on its way to a card: the name the firmware looks for, and what to write there.
pub const File = struct { name: []const u8, data: []const u8 };

pub const bootcode: Download = .{ .name = "bootcode.bin", .sha256 = "4245ec23b58158dc3e55f3e065eb4ecc0c0705d76c8db506e9f824941feee32e" };
pub const start: Download = .{ .name = "start.elf", .sha256 = "32f990801e7765bae6fe5cb940ba5eeff02dd0dac8dc5474db5b3fd345281790" };
pub const fixup: Download = .{ .name = "fixup.dat", .sha256 = "7853f2b51e4489f8b3ce6f9c52fd0afdda38c7383961524e0883d34afcb4827b" };
pub const start4: Download = .{ .name = "start4.elf", .sha256 = "560ead37044d849325755d3684ac1f74654b3ce6450604a42df6dd832cda9ede" };
pub const fixup4: Download = .{ .name = "fixup4.dat", .sha256 = "d181d5055daebac22513d6904fa9ce21d1e99b852cc391af095ade6f0b45c400" };
pub const licence: Download = .{ .name = "LICENCE.broadcom", .sha256 = "c7283ff51f863d93a275c66e3b4cb08021a5dd4d8c1e7acc47d872fbe52d3d6b" };

/// What a board before the Pi 4 boots from. Its ROM knows only how to find `bootcode.bin` on the
/// card; that is the second-stage loader, and it is what reads `start.elf`.
pub const rom_boot = [_]Download{ bootcode, start, fixup, licence };

/// What a Pi 4 boots from. Its second stage lives in an EEPROM on the board instead of on the
/// card, so the card carries only the GPU firmware -- and a Pi 4 will not boot from `start.elf`,
/// nor an earlier board from `start4.elf`, which is why these two lists exist.
pub const eeprom_boot = [_]Download{ start4, fixup4, licence };

/// The device trees, by the board each belongs to. The firmware picks one by the board's revision
/// and hands it to whatever it boots, so a card needs the tree for every board it is meant for.
pub const dt_pi_zero: Download = .{ .name = "bcm2708-rpi-zero.dtb", .sha256 = "203959c26da495c119fa0b75ce3f85797a91ab61070f4a8f4938349409ddb8f7" };
pub const dt_pi_3_b_plus: Download = .{ .name = "bcm2710-rpi-3-b-plus.dtb", .sha256 = "d41256bdc25b09dbba0bcdb27592560561d39752ebb09c64e82a449e3271807d" };
pub const dt_pi_4_b: Download = .{ .name = "bcm2711-rpi-4-b.dtb", .sha256 = "75761b73c284e26623e4d1624bff13e67bce2ae620880efd81d6571a3739fcfb" };
pub const dt_pi_400: Download = .{ .name = "bcm2711-rpi-400.dtb", .sha256 = "d750046f964db97ded3bffccafcc30f96336da7cf9f2e8b6575aef45c73ee3d2" };

/// $XDG_CACHE_HOME/fauxpi-integration, or ~/.cache/fauxpi-integration.
pub fn cacheDir(arena: std.mem.Allocator, env: *const std.process.Environ.Map) ![]const u8 {
    if (env.get("XDG_CACHE_HOME")) |x| if (x.len > 0) return std.fs.path.join(arena, &.{ x, "fauxpi-integration" });
    const home = env.get("HOME") orelse return error.NoHome;
    return std.fs.path.join(arena, &.{ home, ".cache", "fauxpi-integration" });
}

/// The files, downloaded (once, into the cache) and checked: name and contents.
pub fn fetchAll(arena: std.mem.Allocator, io: std.Io, cache: []const u8, files: []const Download) ![]const File {
    var out: std.ArrayList(File) = .empty;
    const dir = try std.fs.path.join(arena, &.{ cache, tag });
    try std.Io.Dir.cwd().createDirPath(io, dir);
    for (files) |f| {
        const path = try std.fs.path.join(arena, &.{ dir, f.name });
        const data = std.Io.Dir.cwd().readFileAlloc(io, path, arena, .limited(16 << 20)) catch blk: {
            const url = try std.fmt.allocPrint(arena, "https://raw.githubusercontent.com/raspberrypi/firmware/{s}/boot/{s}", .{ tag, f.name });
            std.debug.print("downloading {s}\n", .{url});
            const tmp = try std.fmt.allocPrint(arena, "{s}.part", .{path});
            const res = try std.process.run(arena, io, .{ .argv = &.{ "curl", "-fsSL", "-o", tmp, url } });
            if (res.term != .exited or res.term.exited != 0) {
                std.debug.print("downloading {s} failed: {s}\n", .{ url, res.stderr });
                return error.DownloadFailed;
            }
            try std.Io.Dir.cwd().rename(tmp, std.Io.Dir.cwd(), path, io);
            break :blk try std.Io.Dir.cwd().readFileAlloc(io, path, arena, .limited(16 << 20));
        };
        var digest: [32]u8 = undefined;
        std.crypto.hash.sha2.Sha256.hash(data, &digest, .{});
        const hex = std.fmt.bytesToHex(digest, .lower);
        if (!std.mem.eql(u8, &hex, f.sha256)) {
            std.debug.print("{s} is not the file expected (SHA-256 {s}); delete it to download it again\n", .{ path, &hex });
            return error.ChecksumMismatch;
        }
        try out.append(arena, .{ .name = f.name, .data = data });
    }
    return out.items;
}
