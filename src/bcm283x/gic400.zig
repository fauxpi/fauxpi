//! ARM GIC-400 (`arm,gic-400`), the BCM2711's interrupt controller, which a Raspberry Pi 4
//! uses in place of the `armctrl` controller (`intc.zig`) earlier boards route everything
//! through. `bcm2711.dtsi` puts its distributor on the ARM-local bus at `0x40041000` and its
//! CPU interface at `0x40042000`, which the `soc` node's third range maps to `0xff841000` and
//! `0xff842000` in the ARM's physical address space.
//!
//! A GIC divides its interrupts three ways, and the division is what the rest of this file is
//! about:
//!
//! - **SGIs**, IDs 0..15, raised by one core to interrupt another: how Linux moves work between
//!   cores and how it brings the secondary ones up.
//! - **PPIs**, IDs 16..31, private to a core. The generic timer's four outputs are here, which
//!   is what makes the kernel tick: `bcm2711.dtsi` gives the secure physical timer PPI 13 (ID
//!   29), the non-secure physical PPI 14 (ID 30), the virtual PPI 11 (ID 27) and the
//!   hypervisor's PPI 10 (ID 26).
//! - **SPIs**, IDs 32 up, shared between the cores and raised by the peripherals. A device tree's
//!   `GIC_SPI n` is ID `n + 32`, so the PL011's `GIC_SPI 121` is ID 153.
//!
//! IDs 0..31 are banked: each core has its own enable, pending, active and priority for them,
//! while an SPI is one line the distributor hands to whichever cores `ITARGETSR` names.
//!
//! What is modelled is what a kernel drives: enabling and disabling, priority masking, the
//! acknowledge and end-of-interrupt cycle, software-generated interrupts, and level against edge
//! configuration. One simplification is deliberate: a core tracks a single running priority
//! rather than a stack of preempted ones, because Linux's `irq-gic` takes one interrupt at a
//! time per core and never relies on the deeper behaviour. Binary pointing (`GICC_BPR`) is
//! stored and read back but does not split the priority into group and subpriority fields.

const std = @import("std");

pub const Gic400 = struct {
    /// Interrupt IDs modelled: eight words of enables, which covers every SPI a BCM2711 raises
    /// (the highest, the EMMC2's `GIC_SPI 126`, is ID 158).
    pub const IDS: usize = 256;
    const WORDS: usize = IDS / 32;
    pub const CORES: usize = 4;

    /// The distributor and the CPU interface, on the ARM-local bus as `bcm2711.dtsi` gives them.
    pub const DIST_BASE: u32 = 0x4004_1000;
    pub const DIST_SIZE: u32 = 0x1000;
    pub const CPU_BASE: u32 = 0x4004_2000;
    pub const CPU_SIZE: u32 = 0x2000;

    /// The first SPI's ID: a device tree's `GIC_SPI n` is `SPI_BASE + n`.
    pub const SPI_BASE: u32 = 32;
    /// The first PPI's ID: a device tree's `GIC_PPI n` is `PPI_BASE + n`.
    pub const PPI_BASE: u32 = 16;

    /// The generic timer's four outputs, in the order `Mmu.timer_irq_lines` holds them
    /// (`CNTPS`, `CNTPNS`, `CNTHP`, `CNTV`).
    pub const TIMER_PPI_IDS = [4]u32{ 29, 30, 26, 27 };

    /// What a GIC-400 reports for itself: ARM as the implementer, and its own product id.
    const DIST_IIDR: u32 = 0x0200_143b;
    const CPU_IIDR: u32 = 0x0202_143b;

    /// A GIC-400 implements the top five bits of a priority, so the bottom three read as zero.
    const PRIO_MASK: u8 = 0xf8;
    /// What `GICC_IAR` gives when nothing is pending.
    pub const SPURIOUS: u32 = 1023;
    /// The priority a core runs at when it is handling nothing: lower than any interrupt's.
    const IDLE_PRIO: u16 = 0x100;

    /// `GICD_CTLR` bit 0: the distributor forwards nothing until it is set.
    dist_enabled: bool = false,

    // Shared state, for the SPIs. The banked IDs below 32 have their own copies per core; the
    // low word of each of these is left alone so that the two never tread on each other.
    enabled: [WORDS]u32 = @splat(0),
    /// Latched pending: set by `GICD_ISPENDR` and by an edge arriving on a line.
    pending: [WORDS]u32 = @splat(0),
    active: [WORDS]u32 = @splat(0),
    /// What each line is being held at by the peripheral on it, for the level-sensitive ones.
    level: [WORDS]u32 = @splat(0),
    /// Two bits each (`GICD_ICFGR`): bit 1 set means edge-triggered.
    cfg: [IDS / 16]u32 = @splat(0),
    priority: [IDS]u8 = @splat(0),
    /// Which cores an SPI is handed to, a bit per core.
    targets: [IDS]u8 = @splat(0),
    group: [WORDS]u32 = @splat(0),

    // The banked IDs, 0..31, a set per core.
    banked_enabled: [CORES]u32 = @splat(0),
    banked_pending: [CORES]u32 = @splat(0),
    banked_active: [CORES]u32 = @splat(0),
    /// A PPI's input line, the generic timer's among them.
    banked_level: [CORES]u32 = @splat(0),
    banked_priority: [CORES][32]u8 = @splat(@splat(0)),

    // Each core's CPU interface.
    /// `GICC_CTLR` bit 0: the interface signals nothing to its core until it is set.
    cpu_enabled: [CORES]bool = @splat(false),
    /// `GICC_PMR`: an interrupt is only signalled if its priority is numerically below this.
    pmr: [CORES]u8 = @splat(0),
    bpr: [CORES]u8 = @splat(2),
    /// The priority of what the core is handling, or `IDLE_PRIO` for nothing.
    running: [CORES]u16 = @splat(IDLE_PRIO),

    /// Whether `id` is configured edge-triggered rather than level-sensitive.
    fn isEdge(self: *const Gic400, id: u32) bool {
        if (id < 16) return true; // an SGI is always edge-triggered
        const word = self.cfg[id / 16];
        return (word >> @intCast((id % 16) * 2 + 1)) & 1 != 0;
    }

    /// Puts a peripheral's line at `active`. A level-sensitive interrupt is pending for as long
    /// as the line is up; an edge-triggered one latches as the line rises.
    /// Whether the register at `offset` is one that takes a write a byte at a time. The
    /// distributor's priority and target registers hold a byte per interrupt, and the
    /// architecture has each of those bytes writable on its own; the rest of the GIC is words.
    pub fn takesBytes(dist: bool, offset: u32) bool {
        return dist and offset >= 0x400 and offset < 0xc00;
    }

    pub fn setSpi(self: *Gic400, id: u32, active: bool) void {
        std.debug.assert(id >= SPI_BASE and id < IDS);
        const w = id / 32;
        const bit = @as(u32, 1) << @intCast(id % 32);
        const was = self.level[w] & bit != 0;
        if (active) self.level[w] |= bit else self.level[w] &= ~bit;
        if (active and !was and self.isEdge(id)) self.pending[w] |= bit;
    }

    /// Whether a peripheral's line is up. A level-sensitive interrupt stays pending in the
    /// distributor for as long as this holds, which is what makes a line that is never lowered
    /// show up as a storm rather than as one interrupt.
    pub fn spiActive(self: *const Gic400, id: u32) bool {
        std.debug.assert(id >= SPI_BASE and id < IDS);
        return self.level[id / 32] & (@as(u32, 1) << @intCast(id % 32)) != 0;
    }

    /// Puts core `core`'s private line `id` (16..31) at `active`.
    pub fn setPpi(self: *Gic400, core: u2, id: u32, active: bool) void {
        std.debug.assert(id >= PPI_BASE and id < 32);
        const bit = @as(u32, 1) << @intCast(id);
        const was = self.banked_level[core] & bit != 0;
        if (active) self.banked_level[core] |= bit else self.banked_level[core] &= ~bit;
        if (active and !was and self.isEdge(id)) self.banked_pending[core] |= bit;
    }

    /// Puts core `core`'s four generic timer lines up or down together, as `Mmu.timer_irq_lines`
    /// holds them: this is what makes a kernel on a Pi 4 tick.
    pub fn setCoreTimerLines(self: *Gic400, core: u2, lines: u4) void {
        for (TIMER_PPI_IDS, 0..) |id, i| {
            self.setPpi(core, id, (lines >> @intCast(i)) & 1 != 0);
        }
    }

    /// Raises SGI `sgi` (0..15) on every core in `target_mask`: one core interrupting another.
    pub fn sendSgi(self: *Gic400, target_mask: u4, sgi: u4) void {
        const bit = @as(u32, 1) << sgi;
        for (0..CORES) |c| {
            if ((target_mask >> @intCast(c)) & 1 != 0) self.banked_pending[c] |= bit;
        }
    }

    /// Whether `id` is pending for `core` and not already being handled: a level-sensitive line
    /// that is still up counts, as does anything latched.
    fn isPendingFor(self: *const Gic400, core: u2, id: u32) bool {
        const bit = @as(u32, 1) << @intCast(id % 32);
        if (id < 32) {
            const ready = (self.banked_pending[core] | self.banked_level[core]) & self.banked_enabled[core];
            return (ready & ~self.banked_active[core]) & bit != 0;
        }
        const w = id / 32;
        if ((self.targets[id] >> core) & 1 == 0) return false;
        const ready = (self.pending[w] | self.level[w]) & self.enabled[w];
        return (ready & ~self.active[w]) & bit != 0;
    }

    fn priorityOf(self: *const Gic400, core: u2, id: u32) u8 {
        return if (id < 32) self.banked_priority[core][id] else self.priority[id];
    }

    /// The highest-priority interrupt waiting for `core`, lowest ID breaking a tie, or nothing.
    /// Only what the core's priority mask lets through, and only above what it is already
    /// handling.
    fn highestFor(self: *const Gic400, core: u2) ?u32 {
        if (!self.dist_enabled) return null;
        var best: ?u32 = null;
        var best_prio: u16 = IDLE_PRIO;
        const mask: u16 = self.pmr[core] & PRIO_MASK;
        for (0..IDS) |i| {
            const id: u32 = @intCast(i);
            if (!self.isPendingFor(core, id)) continue;
            const prio: u16 = self.priorityOf(core, id) & PRIO_MASK;
            // A priority passes the mask only if it is numerically below it, and it preempts
            // what is running only if it is below that too
            if (prio >= mask or prio >= self.running[core]) continue;
            if (prio < best_prio) {
                best_prio = prio;
                best = id;
            }
        }
        return best;
    }

    /// Whether the CPU interface is asserting IRQ to `core`.
    pub fn pendingForCore(self: *const Gic400, core: u2) bool {
        if (!self.cpu_enabled[core]) return false;
        return self.highestFor(core) != null;
    }

    /// `GICC_IAR`: the core takes the interrupt, which becomes active and stops being signalled.
    fn acknowledge(self: *Gic400, core: u2) u32 {
        const id = self.highestFor(core) orelse return SPURIOUS;
        const bit = @as(u32, 1) << @intCast(id % 32);
        if (id < 32) {
            self.banked_pending[core] &= ~bit;
            self.banked_active[core] |= bit;
        } else {
            self.pending[id / 32] &= ~bit;
            self.active[id / 32] |= bit;
        }
        self.running[core] = self.priorityOf(core, id) & PRIO_MASK;
        return id;
    }

    /// `GICC_EOIR`: the core is done with it. A level-sensitive line whose peripheral is still
    /// holding it up comes straight back.
    fn endOfInterrupt(self: *Gic400, core: u2, val: u32) void {
        const id = val & 0x3ff;
        if (id >= IDS) return;
        const bit = @as(u32, 1) << @intCast(id % 32);
        if (id < 32) self.banked_active[core] &= ~bit else self.active[id / 32] &= ~bit;
        self.running[core] = IDLE_PRIO;
    }

    pub fn read32(self: *Gic400, core: u2, dist: bool, offset: u32) u32 {
        return if (dist) self.readDist(core, offset) else self.readCpu(core, offset);
    }

    pub fn write32(self: *Gic400, core: u2, dist: bool, offset: u32, val: u32) void {
        if (dist) self.writeDist(core, offset, val) else self.writeCpu(core, offset, val);
    }

    /// Reads a byte-per-interrupt register (`IPRIORITYR`, `ITARGETSR`) as one word.
    fn readBytes(self: *const Gic400, core: u2, first: u32, which: enum { priority, targets }) u32 {
        var out: u32 = 0;
        for (0..4) |i| {
            const id = first + @as(u32, @intCast(i));
            if (id >= IDS) break;
            const b: u8 = switch (which) {
                .priority => self.priorityOf(core, id) & PRIO_MASK,
                // A banked ID is only ever the reading core's own
                .targets => if (id < 32) @as(u8, 1) << core else self.targets[id],
            };
            out |= @as(u32, b) << @intCast(i * 8);
        }
        return out;
    }

    fn readDist(self: *const Gic400, core: u2, offset: u32) u32 {
        return switch (offset) {
            0x000 => @intFromBool(self.dist_enabled),
            // ITLinesNumber in 4:0, and four cores in 7:5
            0x004 => @as(u32, WORDS - 1) | ((CORES - 1) << 5),
            0x008 => DIST_IIDR,
            0x080...0x09f => self.bankedOrShared(core, .group, (offset - 0x080) / 4),
            0x100...0x11f => self.bankedOrShared(core, .enabled, (offset - 0x100) / 4),
            0x180...0x19f => self.bankedOrShared(core, .enabled, (offset - 0x180) / 4),
            0x200...0x21f => self.bankedOrShared(core, .pending, (offset - 0x200) / 4),
            0x280...0x29f => self.bankedOrShared(core, .pending, (offset - 0x280) / 4),
            0x300...0x31f => self.bankedOrShared(core, .active, (offset - 0x300) / 4),
            0x380...0x39f => self.bankedOrShared(core, .active, (offset - 0x380) / 4),
            0x400...0x7ff => self.readBytes(core, offset - 0x400, .priority),
            0x800...0xbff => self.readBytes(core, offset - 0x800, .targets),
            0xc00...0xc3f => self.cfg[(offset - 0xc00) / 4],
            else => 0,
        };
    }

    /// The low word of the shared arrays is not used: IDs 0..31 come from the core's own bank.
    fn bankedOrShared(self: *const Gic400, core: u2, which: enum { group, enabled, pending, active }, word: u32) u32 {
        if (word >= WORDS) return 0;
        if (word == 0) {
            return switch (which) {
                .group => 0,
                .enabled => self.banked_enabled[core],
                // What a core would take: what is latched, and what is still being held up
                .pending => self.banked_pending[core] | (self.banked_level[core] & ~@as(u32, 0xffff)),
                .active => self.banked_active[core],
            };
        }
        return switch (which) {
            .group => self.group[word],
            .enabled => self.enabled[word],
            .pending => self.pending[word] | self.level[word],
            .active => self.active[word],
        };
    }

    fn writeDist(self: *Gic400, core: u2, offset: u32, val: u32) void {
        switch (offset) {
            0x000 => self.dist_enabled = val & 1 != 0,
            0x080...0x09f => {
                const w = (offset - 0x080) / 4;
                if (w > 0 and w < WORDS) self.group[w] = val;
            },
            // Set-enable and clear-enable, which are write-1 registers rather than plain words
            0x100...0x11f => self.setBits(core, .enabled, (offset - 0x100) / 4, val, true),
            0x180...0x19f => self.setBits(core, .enabled, (offset - 0x180) / 4, val, false),
            0x200...0x21f => self.setBits(core, .pending, (offset - 0x200) / 4, val, true),
            0x280...0x29f => self.setBits(core, .pending, (offset - 0x280) / 4, val, false),
            0x300...0x31f => self.setBits(core, .active, (offset - 0x300) / 4, val, true),
            0x380...0x39f => self.setBits(core, .active, (offset - 0x380) / 4, val, false),
            0x400...0x7ff => {
                const first = offset - 0x400;
                for (0..4) |i| {
                    const id = first + @as(u32, @intCast(i));
                    if (id >= IDS) break;
                    const b: u8 = @truncate((val >> @intCast(i * 8)) & 0xff);
                    if (id < 32) self.banked_priority[core][id] = b & PRIO_MASK else self.priority[id] = b & PRIO_MASK;
                }
            },
            0x800...0xbff => {
                const first = offset - 0x800;
                for (0..4) |i| {
                    const id = first + @as(u32, @intCast(i));
                    // A banked ID's targets are fixed to the core itself
                    if (id >= IDS or id < 32) continue;
                    self.targets[id] = @truncate((val >> @intCast(i * 8)) & 0xf);
                }
            },
            0xc00...0xc3f => {
                const w = (offset - 0xc00) / 4;
                // An SGI is always edge-triggered and a PPI's configuration is fixed
                if (w >= 2 and w < self.cfg.len) self.cfg[w] = val;
            },
            0xf00 => {
                const sgi: u4 = @truncate(val & 0xf);
                const filter = (val >> 24) & 3;
                const list: u4 = @truncate((val >> 16) & 0xf);
                self.sendSgi(switch (filter) {
                    0 => list,
                    1 => ~(@as(u4, 1) << core), // every core but this one
                    else => @as(u4, 1) << core, // this one alone
                }, sgi);
            },
            else => {},
        }
    }

    fn setBits(self: *Gic400, core: u2, which: enum { enabled, pending, active }, word: u32, val: u32, set: bool) void {
        if (word >= WORDS) return;
        const target: *u32 = switch (which) {
            .enabled => if (word == 0) &self.banked_enabled[core] else &self.enabled[word],
            .pending => if (word == 0) &self.banked_pending[core] else &self.pending[word],
            .active => if (word == 0) &self.banked_active[core] else &self.active[word],
        };
        if (set) target.* |= val else target.* &= ~val;
    }

    fn readCpu(self: *Gic400, core: u2, offset: u32) u32 {
        return switch (offset) {
            0x000 => @intFromBool(self.cpu_enabled[core]),
            0x004 => self.pmr[core] & PRIO_MASK,
            0x008 => self.bpr[core],
            0x00c => self.acknowledge(core),
            0x014 => if (self.running[core] == IDLE_PRIO) 0xff else @as(u32, @truncate(self.running[core])),
            0x018 => self.highestFor(core) orelse SPURIOUS,
            0x0fc => CPU_IIDR,
            else => 0,
        };
    }

    fn writeCpu(self: *Gic400, core: u2, offset: u32, val: u32) void {
        switch (offset) {
            0x000 => self.cpu_enabled[core] = val & 1 != 0,
            0x004 => self.pmr[core] = @truncate(val & 0xff),
            0x008 => self.bpr[core] = @truncate(val & 7),
            0x010 => self.endOfInterrupt(core, val),
            else => {},
        }
    }

    /// Clears everything a reset clears, leaving the lines the peripherals are holding alone.
    pub fn reset(self: *Gic400) void {
        const level = self.level;
        const banked_level = self.banked_level;
        self.* = .{};
        self.level = level;
        self.banked_level = banked_level;
    }
};

const testing = std.testing;

/// Brings a GIC up the way a kernel does: the distributor and the core's interface on, with the
/// priority mask wide open.
fn enable(g: *Gic400, core: u2) void {
    g.write32(core, true, 0x000, 1);
    g.write32(core, false, 0x000, 1);
    g.write32(core, false, 0x004, 0xf0);
}

test "a peripheral's line reaches the core it is targeted at, and no other" {
    var g: Gic400 = .{};
    enable(&g, 0);
    enable(&g, 1);

    // The PL011 on a Pi 4: `GIC_SPI 121`, so ID 153
    const uart0: u32 = Gic400.SPI_BASE + 121;
    try testing.expectEqual(@as(u32, 153), uart0);
    g.write32(0, true, 0x100 + (uart0 / 32) * 4, @as(u32, 1) << @intCast(uart0 % 32));
    g.write32(0, true, 0x800 + uart0, 0x01); // targeted at core 0

    try testing.expect(!g.pendingForCore(0));
    g.setSpi(uart0, true);
    try testing.expect(g.pendingForCore(0));
    try testing.expect(!g.pendingForCore(1));

    // The core takes it, and stops being told about it while it is handling it
    try testing.expectEqual(uart0, g.read32(0, false, 0x00c));
    try testing.expect(!g.pendingForCore(0));
    // It is still held up, so finishing with it brings it straight back
    g.write32(0, false, 0x010, uart0);
    try testing.expect(g.pendingForCore(0));
    // Until the peripheral lets go
    g.setSpi(uart0, false);
    try testing.expect(!g.pendingForCore(0));
    try testing.expectEqual(Gic400.SPURIOUS, g.read32(0, false, 0x00c));
}

test "nothing is signalled until the distributor and the interface are both on" {
    var g: Gic400 = .{};
    const id: u32 = Gic400.SPI_BASE + 121;
    g.write32(0, true, 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    g.write32(0, true, 0x800 + id, 0x01);
    g.setSpi(id, true);

    // Enabled in the distributor and held up by its peripheral, but nothing is on yet
    try testing.expect(!g.pendingForCore(0));
    g.write32(0, true, 0x000, 1);
    try testing.expect(!g.pendingForCore(0)); // the core's own interface is still off
    g.write32(0, false, 0x000, 1);
    g.write32(0, false, 0x004, 0xf0);
    try testing.expect(g.pendingForCore(0));

    // A mask of zero lets nothing through, whatever its priority
    g.write32(0, false, 0x004, 0x00);
    try testing.expect(!g.pendingForCore(0));
}

test "the generic timer's lines are the PPIs the device tree gives them" {
    var g: Gic400 = .{};
    enable(&g, 2);
    // The non-secure physical timer, `GIC_PPI 14`: what Linux ticks on
    try testing.expectEqual(@as(u32, 30), Gic400.TIMER_PPI_IDS[1]);
    g.write32(2, true, 0x100, @as(u32, 1) << 30);

    g.setCoreTimerLines(2, 0b0010);
    try testing.expect(g.pendingForCore(2));
    try testing.expectEqual(@as(u32, 30), g.read32(2, false, 0x00c));
    // Private to that core: no other sees it
    try testing.expect(!g.pendingForCore(0));
    try testing.expect(!g.pendingForCore(1));
    try testing.expect(!g.pendingForCore(3));

    g.write32(2, false, 0x010, 30);
    g.setCoreTimerLines(2, 0);
    try testing.expect(!g.pendingForCore(2));
}

test "a core interrupts the others with a software-generated interrupt" {
    var g: Gic400 = .{};
    for (0..Gic400.CORES) |c| {
        enable(&g, @intCast(c));
        g.write32(@intCast(c), true, 0x100, 0xffff); // every SGI
    }

    // Core 0 rings every core but itself, as `GICD_SGIR`'s filter 1 does
    g.write32(0, true, 0xf00, (1 << 24) | 3);
    try testing.expect(!g.pendingForCore(0));
    for (1..Gic400.CORES) |c| try testing.expect(g.pendingForCore(@intCast(c)));
    try testing.expectEqual(@as(u32, 3), g.read32(1, false, 0x00c));

    // And a named list of cores
    g.write32(1, true, 0xf00, (0b0101 << 16) | 5);
    try testing.expect(g.pendingForCore(0));
    try testing.expect(g.pendingForCore(2));
    try testing.expectEqual(@as(u32, 5), g.read32(0, false, 0x00c));
}

test "the higher priority goes first, and preempts nothing while it is being handled" {
    var g: Gic400 = .{};
    enable(&g, 0);
    const low: u32 = Gic400.SPI_BASE + 10;
    const high: u32 = Gic400.SPI_BASE + 20;
    for ([_]u32{ low, high }) |id| {
        g.write32(0, true, 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
        g.write32(0, true, 0x800 + id, 0x01);
    }
    g.write32(0, true, 0x400 + low, 0x80);
    g.write32(0, true, 0x400 + high, 0x10);

    g.setSpi(low, true);
    g.setSpi(high, true);
    // The numerically lower priority is the more urgent
    try testing.expectEqual(high, g.read32(0, false, 0x018)); // GICC_HPPIR
    try testing.expectEqual(high, g.read32(0, false, 0x00c));
    // While it is running, the lesser one waits rather than preempting
    try testing.expect(!g.pendingForCore(0));
    g.write32(0, false, 0x010, high);
    g.setSpi(high, false);
    try testing.expectEqual(low, g.read32(0, false, 0x00c));
}

test "an edge latches and a level does not" {
    var g: Gic400 = .{};
    enable(&g, 0);
    const id: u32 = Gic400.SPI_BASE + 40;
    g.write32(0, true, 0x100 + (id / 32) * 4, @as(u32, 1) << @intCast(id % 32));
    g.write32(0, true, 0x800 + id, 0x01);

    // Level-sensitive by default: a pulse that is over before the core looks is gone
    g.setSpi(id, true);
    g.setSpi(id, false);
    try testing.expect(!g.pendingForCore(0));

    // Configured for an edge, the same pulse is held for the core
    const cfg_off = 0xc00 + (id / 16) * 4;
    g.write32(0, true, cfg_off, @as(u32, 2) << @intCast((id % 16) * 2));
    g.setSpi(id, true);
    g.setSpi(id, false);
    try testing.expect(g.pendingForCore(0));
    try testing.expectEqual(id, g.read32(0, false, 0x00c));
    g.write32(0, false, 0x010, id);
    try testing.expect(!g.pendingForCore(0));
}

test "it says what a GIC-400 with four cores says about itself" {
    var g: Gic400 = .{};
    // ITLinesNumber of 7 is 256 IDs; four cores
    try testing.expectEqual(@as(u32, 7 | (3 << 5)), g.read32(0, true, 0x004));
    try testing.expectEqual(@as(u32, 0x0200_143b), g.read32(0, true, 0x008));
    try testing.expectEqual(@as(u32, 0x0202_143b), g.read32(0, false, 0x0fc));

    // Five priority bits: the bottom three of whatever is written read back as zero
    const id: u32 = Gic400.SPI_BASE + 1;
    g.write32(0, true, 0x400 + id, 0xff);
    try testing.expectEqual(@as(u32, 0xf8), g.read32(0, true, 0x400 + id) & 0xff);

    // Its registers are where `bcm2711.dtsi` puts them on the ARM-local bus
    try testing.expectEqual(@as(u32, 0x4004_1000), Gic400.DIST_BASE);
    try testing.expectEqual(@as(u32, 0x4004_2000), Gic400.CPU_BASE);
}

test "enables and targets read back, and a core's own bank is its own" {
    var g: Gic400 = .{};
    const id: u32 = Gic400.SPI_BASE + 50;
    const w = (id / 32) * 4;
    const bit = @as(u32, 1) << @intCast(id % 32);
    g.write32(0, true, 0x100 + w, bit);
    try testing.expectEqual(bit, g.read32(0, true, 0x100 + w) & bit);
    g.write32(0, true, 0x180 + w, bit); // clear-enable
    try testing.expectEqual(@as(u32, 0), g.read32(0, true, 0x100 + w) & bit);

    // Core 1's banked enables are not core 0's
    g.write32(0, true, 0x100, 0xf0);
    g.write32(1, true, 0x100, 0x0f);
    try testing.expectEqual(@as(u32, 0xf0), g.read32(0, true, 0x100));
    try testing.expectEqual(@as(u32, 0x0f), g.read32(1, true, 0x100));
    // And `ITARGETSR` for a banked ID reads as whichever core is asking
    try testing.expectEqual(@as(u32, 0x02), g.read32(1, true, 0x800) & 0xff);
    try testing.expectEqual(@as(u32, 0x08), g.read32(3, true, 0x800) & 0xff);
}
