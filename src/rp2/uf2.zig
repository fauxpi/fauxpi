//! UF2 files: the firmware images a Pico takes over USB, as 512-byte blocks that each carry up
//! to 476 bytes for an address.

const std = @import("std");

pub const block_size = 512;

/// The families an RP2350 boots (and the "absolute" family, which the SDK adds to every image to
/// work around erratum RP2350-E10, and which the boot ROM drops).
pub const Family = enum(u32) {
    rp2040 = 0xe48bff56,
    absolute = 0xe48bff57,
    data = 0xe48bff58,
    rp2350_arm_s = 0xe48bff59,
    rp2350_riscv = 0xe48bff5a,
    rp2350_arm_ns = 0xe48bff5b,
    _,
};

const magic_start0 = 0x0a32_4655;
const magic_start1 = 0x9e5d_5157;
const magic_end = 0x0ab1_6f30;
const flag_not_main_flash = 0x0000_0001;
const flag_family_id = 0x0000_2000;

pub const Block = struct {
    address: u32,
    data: []const u8,
    family: ?Family,
};

pub const Error = error{ NotUf2, BadBlock };

/// The blocks of `file`, in order.
pub const Iterator = struct {
    file: []const u8,
    offset: usize = 0,

    pub fn next(self: *Iterator) Error!?Block {
        while (self.offset + block_size <= self.file.len) {
            const b = self.file[self.offset..][0..block_size];
            self.offset += block_size;
            const word = struct {
                fn f(bytes: *const [block_size]u8, i: usize) u32 {
                    return std.mem.readInt(u32, bytes[i * 4 ..][0..4], .little);
                }
            }.f;
            if (word(b, 0) != magic_start0 or word(b, 1) != magic_start1 or word(b, 127) != magic_end) return error.NotUf2;
            const flags = word(b, 2);
            if (flags & flag_not_main_flash != 0) continue;
            const size = word(b, 4);
            if (size > 476) return error.BadBlock;
            return .{
                .address = word(b, 3),
                .data = b[32..][0..size],
                .family = if (flags & flag_family_id != 0) @fromBackingInt(@intCast(word(b, 7))) else null,
            };
        }
        if (self.offset != self.file.len) return error.NotUf2;
        return null;
    }
};

test "UF2 blocks give their address and data" {
    var file: [block_size * 2]u8 = @splat(0);
    for (0..2) |i| {
        const b = file[i * block_size ..][0..block_size];
        std.mem.writeInt(u32, b[0..4], magic_start0, .little);
        std.mem.writeInt(u32, b[4..8], magic_start1, .little);
        std.mem.writeInt(u32, b[8..12], flag_family_id, .little);
        std.mem.writeInt(u32, b[12..16], 0x1000_0000 + @as(u32, @intCast(i)) * 256, .little);
        std.mem.writeInt(u32, b[16..20], 256, .little);
        std.mem.writeInt(u32, b[28..32], @backingInt(Family.rp2350_arm_s), .little);
        b[32] = @intCast(0xa0 + i);
        std.mem.writeInt(u32, b[508..512], magic_end, .little);
    }
    var it: Iterator = .{ .file = &file };
    const first = (try it.next()).?;
    try std.testing.expectEqual(@as(u32, 0x1000_0000), first.address);
    try std.testing.expectEqual(@as(usize, 256), first.data.len);
    try std.testing.expectEqual(@as(u8, 0xa0), first.data[0]);
    try std.testing.expectEqual(Family.rp2350_arm_s, first.family.?);
    try std.testing.expectEqual(@as(u32, 0x1000_0100), (try it.next()).?.address);
    try std.testing.expect(try it.next() == null);
}
