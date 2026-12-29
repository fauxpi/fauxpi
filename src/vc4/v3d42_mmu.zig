//! What a V3D 4.2 sees of memory: the page table its MMU walks, and the reads and writes a frame
//! makes through it.
//!
//! An address in a control list is not a physical address. The VideoCore IV had no MMU and its
//! lists carried bus addresses, but this core has one, and the kernel's `v3d` driver maps every
//! buffer it hands userspace into the core's own 4 GiB address space and gives back the address in
//! *that* space. So a list a guest builds is full of addresses that mean nothing to the bus, and a
//! model that read them as physical would draw out of whatever happened to lie at the same offset.
//! FauxPi's own tests would not notice, because a test lays its scene out flat and the two agree;
//! a guest's frame is not laid out flat and they do not.
//!
//! One page table, one level, one 4 KiB page an entry, covers the whole space: 2^20 entries and
//! 4 MiB of physically contiguous memory. That is dear enough that the driver keeps a single table
//! and loads every buffer of every client into the one address space, which is why there is one
//! table here and not one per client.

const std = @import("std");

/// A page is 4 KiB, and `MMU_PT_PA_BASE` holds the table's own address shifted by that much: the
/// register carries a page number rather than a byte address.
pub const page_shift: u5 = 12;
pub const page_size: u32 = 1 << page_shift;

/// A page table entry. The driver writes a page frame number with `valid` and `writeable` set, and
/// for a big or a super page fills every entry of the run with its own frame number rather than
/// just the first -- so walking a page at a time is right whatever size an entry claims to belong
/// to, and the two size bits are read here only to be ignored.
pub const PTE_VALID: u32 = 1 << 28;
pub const PTE_WRITEABLE: u32 = 1 << 29;
pub const PTE_BIGPAGE: u32 = 1 << 30;
pub const PTE_SUPERPAGE: u32 = 1 << 31;

/// What is left of an entry below the flags is the page frame number, twenty-four bits of it. With
/// a 4 KiB page that reaches 36 bits of physical address, which is what the driver sizes its table
/// from and more than a Pi 4 has memory for. Bits 24 to 27 are not used by either side.
pub const PTE_PFN_MASK: u32 = (1 << 24) - 1;

/// Why a translation failed, which decides which of the MMU's three fault bits is raised and what
/// the driver prints. `cap_exceeded` is the third and cannot happen here: it belongs to the GMP,
/// which the driver does not program.
pub const Fault = enum { pte_invalid, write_violation };

/// The core's view of memory: physical memory, and the table between it and an address a list
/// carries.
///
/// With the MMU off an address *is* a physical address, which is what the hardware does before the
/// driver programs the table and what FauxPi's own frame tests rely on. With it on, every read and
/// write below goes through the table, a page at a time, because two pages next to each other in
/// the core's address space need not be next to each other in memory -- a buffer comes from shmem
/// and is as scattered as the allocator left it. That is why a list is read through this rather
/// than sliced out of memory once.
pub const Mmu = struct {
    ram: []u8,
    /// The page table's physical address as a page number, straight out of `MMU_PT_PA_BASE`.
    pt_page: u32 = 0,
    /// Whether `MMU_CTL.ENABLE` is set. Off, this is a window on physical memory.
    enabled: bool = false,
    /// The first address a walk could not translate and why, for `MMU_VIO_ADDR` and the hub's
    /// fault interrupt. The first and not the last, because the driver logs one such error and
    /// then stays quiet: the address worth having is the one that went wrong first.
    fault: ?Fault = null,
    fault_addr: u32 = 0,

    /// The physical address `va` stands for, or none where no page is mapped there. A walk of its
    /// own costs a read of the table, which is in memory like anything else; where the table
    /// itself is out of range the address is unmapped rather than a fault of some other kind,
    /// there being nothing to read an entry from.
    pub fn translate(self: *Mmu, va: u32) ?u32 {
        if (!self.enabled) return va;
        const entry_at = (@as(u64, self.pt_page) << page_shift) + @as(u64, va >> page_shift) * 4;
        if (entry_at + 4 > self.ram.len) return self.miss(va, .pte_invalid);
        const pte = std.mem.readInt(u32, self.ram[@intCast(entry_at)..][0..4], .little);
        if (pte & PTE_VALID == 0) return self.miss(va, .pte_invalid);
        const frame: u64 = @as(u64, pte & PTE_PFN_MASK) << page_shift;
        const phys = frame | @as(u64, va & (page_size - 1));
        // A page frame can name more memory than the board has, the entry being wider than a Pi 4
        // needs. One that does is as good as unmapped: there is nothing there to read.
        if (phys >= self.ram.len) return self.miss(va, .pte_invalid);
        return @intCast(phys);
    }

    /// Records a fault and answers with none, so that a caller can go on reading zeroes. The
    /// hardware aborts the access that faulted rather than completing it, and raises the
    /// interrupt that tells the driver so; a frame carrying on with zeroes draws wrongly where the
    /// hardware would draw nothing, but it reaches the end of the list either way, which is what
    /// keeps a faulting job from costing the guest the scheduler's timeout and a core reset.
    fn miss(self: *Mmu, va: u32, why: Fault) ?u32 {
        if (self.fault == null) {
            self.fault = why;
            self.fault_addr = va;
        }
        return null;
    }

    pub fn read8(self: *Mmu, va: u32) u8 {
        const phys = self.translate(va) orelse return 0;
        if (phys >= self.ram.len) return 0;
        return self.ram[phys];
    }

    pub fn read16(self: *Mmu, va: u32) u16 {
        return @as(u16, self.read8(va)) | (@as(u16, self.read8(va +% 1)) << 8);
    }

    pub fn read32(self: *Mmu, va: u32) u32 {
        return @as(u32, self.read16(va)) | (@as(u32, self.read16(va +% 2)) << 16);
    }

    pub fn read64(self: *Mmu, va: u32) u64 {
        return @as(u64, self.read32(va)) | (@as(u64, self.read32(va +% 4)) << 32);
    }

    /// Fills `out` from `va` on. A run of bytes is read one at a time rather than copied, because
    /// a run that crosses a page boundary is two places in memory and not one.
    pub fn readBytes(self: *Mmu, va: u32, out: []u8) void {
        for (out, 0..) |*b, i| b.* = self.read8(va +% @as(u32, @intCast(i)));
    }

    /// Writes a byte where `va` points, by the same rules as `write32`. A shader storing one
    /// through the texture unit writes a byte and not a word: writing four would trample the
    /// three bytes after it, which belong to someone else.
    pub fn write8(self: *Mmu, va: u32, v: u8) void {
        const word_at = va & ~@as(u32, 3);
        const shift: u5 = @intCast((va & 3) * 8);
        const old = self.read32(word_at);
        self.write32(word_at, (old & ~(@as(u32, 0xff) << shift)) | (@as(u32, v) << shift));
    }

    /// The same for a half-word, which the chip only ever writes aligned.
    pub fn write16(self: *Mmu, va: u32, v: u16) void {
        self.write8(va, @truncate(v));
        self.write8(va +% 1, @truncate(v >> 8));
    }

    /// Writes a word where `va` points. A page the table marks read-only is a write violation,
    /// which is the fault the driver's own buffers should never cause: it maps them writeable.
    pub fn write32(self: *Mmu, va: u32, v: u32) void {
        if (self.enabled) {
            const entry_at = (@as(u64, self.pt_page) << page_shift) + @as(u64, va >> page_shift) * 4;
            if (entry_at + 4 <= self.ram.len) {
                const pte = std.mem.readInt(u32, self.ram[@intCast(entry_at)..][0..4], .little);
                if (pte & PTE_VALID != 0 and pte & PTE_WRITEABLE == 0) {
                    _ = self.miss(va, .write_violation);
                    return;
                }
            }
        }
        const phys = self.translate(va) orelse return;
        if (phys + 4 > self.ram.len) return;
        std.mem.writeInt(u32, self.ram[phys..][0..4], v, .little);
    }
};

// --- Tests -----------------------------------------------------------------------------------

const testing = std.testing;

/// Writes a page table entry mapping `va_page` to `phys_page`, as the driver's `insert_ptes`
/// writes one.
fn mapPage(ram: []u8, pt_page: u32, va_page: u32, phys_page: u32, writeable: bool) void {
    const at = (pt_page << page_shift) + va_page * 4;
    const pte = phys_page | PTE_VALID | (if (writeable) PTE_WRITEABLE else 0);
    std.mem.writeInt(u32, ram[at..][0..4], pte, .little);
}

test "with the MMU off an address is a physical address" {
    var ram: [0x4000]u8 = @splat(0);
    std.mem.writeInt(u32, ram[0x2040..][0..4], 0xdead_beef, .little);
    var m: Mmu = .{ .ram = &ram };
    try testing.expectEqual(@as(u32, 0x2040), m.translate(0x2040).?);
    try testing.expectEqual(@as(u32, 0xdead_beef), m.read32(0x2040));
    try testing.expect(m.fault == null);
}

test "with it on an address is looked up in the table" {
    var ram: [0x8000]u8 = @splat(0);
    // The table at page 1, mapping the core's page 5 to physical page 6.
    mapPage(&ram, 1, 5, 6, true);
    std.mem.writeInt(u32, ram[0x6040..][0..4], 0xfeed_face, .little);
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    try testing.expectEqual(@as(u32, 0x6040), m.translate(0x5040).?);
    try testing.expectEqual(@as(u32, 0xfeed_face), m.read32(0x5040));
    try testing.expect(m.fault == null);
    // The address the word really sits at means nothing to the core: page 6 of its own space has
    // no entry, so asking for 0x6040 is asking for somewhere unmapped rather than for this word.
    try testing.expectEqual(@as(u32, 0), m.read32(0x6040));
    try testing.expectEqual(Fault.pte_invalid, m.fault.?);
}

test "an address with no entry faults once, and reads as zero" {
    var ram: [0x8000]u8 = @splat(0);
    mapPage(&ram, 1, 5, 6, true);
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    try testing.expect(m.translate(0x9040) == null);
    try testing.expectEqual(@as(u32, 0), m.read32(0x9040));
    try testing.expectEqual(Fault.pte_invalid, m.fault.?);
    try testing.expectEqual(@as(u32, 0x9040), m.fault_addr);
    // A second bad address does not take the first one's place: the driver reports one and the
    // one worth reporting is the one that went wrong first.
    _ = m.translate(0xa000);
    try testing.expectEqual(@as(u32, 0x9040), m.fault_addr);
}

test "a run of bytes follows the table across a page boundary" {
    var ram: [0x10000]u8 = @splat(0);
    // Two pages next to each other in the core's space, far apart in memory and in the other
    // order: a run that crossed them by adding to a physical address would read the wrong half.
    mapPage(&ram, 1, 5, 9, true);
    mapPage(&ram, 1, 6, 4, true);
    ram[0x9ffe] = 0xaa;
    ram[0x9fff] = 0xbb;
    ram[0x4000] = 0xcc;
    ram[0x4001] = 0xdd;
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    var out: [4]u8 = @splat(0);
    m.readBytes(0x5ffe, &out);
    try testing.expectEqualSlices(u8, &.{ 0xaa, 0xbb, 0xcc, 0xdd }, &out);
    try testing.expect(m.fault == null);
}

test "a big page is filled entry by entry, so a walk a page at a time is right" {
    var ram: [0x20000]u8 = @splat(0);
    // What `insert_ptes` writes for a 64 KiB big page: sixteen entries, each with its own frame
    // number and the big-page bit, not one entry standing for the lot.
    for (0..16) |i| {
        const at = (1 << page_shift) + (0x10 + i) * 4;
        const pte = @as(u32, @intCast(0x10 + i)) | PTE_VALID | PTE_WRITEABLE | PTE_BIGPAGE;
        std.mem.writeInt(u32, ram[at..][0..4], pte, .little);
    }
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    // The last page of the run translates to the last frame of it, not to the first.
    try testing.expectEqual(@as(u32, 0x1f040), m.translate(0x1f040).?);
    try testing.expect(m.fault == null);
}

test "a write to a read-only page is a violation and changes nothing" {
    var ram: [0x8000]u8 = @splat(0);
    mapPage(&ram, 1, 5, 6, false);
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    m.write32(0x5040, 0xdead_beef);
    try testing.expectEqual(@as(u32, 0), std.mem.readInt(u32, ram[0x6040..][0..4], .little));
    try testing.expectEqual(Fault.write_violation, m.fault.?);
    try testing.expectEqual(@as(u32, 0x5040), m.fault_addr);
}

test "a write through the table lands where the table says" {
    var ram: [0x8000]u8 = @splat(0);
    mapPage(&ram, 1, 5, 6, true);
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    m.write32(0x5040, 0xdead_beef);
    try testing.expectEqual(@as(u32, 0xdead_beef), std.mem.readInt(u32, ram[0x6040..][0..4], .little));
    try testing.expect(m.fault == null);
}

test "a frame number past the board's memory is as good as unmapped" {
    var ram: [0x8000]u8 = @splat(0);
    // An entry may name 36 bits of physical address; a Pi 4 has nothing like that much.
    mapPage(&ram, 1, 5, 0x80_0000, true);
    var m: Mmu = .{ .ram = &ram, .pt_page = 1, .enabled = true };
    try testing.expect(m.translate(0x5000) == null);
    try testing.expectEqual(Fault.pte_invalid, m.fault.?);
}
