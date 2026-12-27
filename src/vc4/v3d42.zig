//! VideoCore VI 3D core (`brcm,2711-v3d`), the V3D 4.2 a Raspberry Pi 4 Model B draws with.
//!
//! This is not a larger VideoCore IV. V3D 4.2 keeps the tiled binner and renderer of the V3D 2.x
//! in `v3d.zig`, but almost nothing else: the registers moved wholesale, the control lists are a
//! different encoding, there is a memory management unit where the earlier core had none, and the
//! kernel schedules work on two engines the earlier core did not have at all -- the TFU, which
//! lays textures out, and the CSD, which dispatches compute shaders. So it is its own model, and
//! `brcm,bcm2835-v3d` and `brcm,2711-v3d` never appear on the same board.
//!
//! Where the VideoCore IV had one 4 KiB page of registers, this has two 16 KiB blocks in the same
//! place: the *hub*, at `0x7ec00000`, holds what the cores share -- the identity registers, the
//! MMU, the TFU and the hub's own interrupts -- and *core 0*, at `0x7ec04000`, holds that core's
//! control registers, control list engine, caches, performance counters and errors. A BCM2711 has
//! one core, and the kernel's driver warns if the hub claims more.
//!
//! What is modelled here is enough for the kernel's `v3d` driver to probe: it tells the driver
//! which core this is, answers the MMU and cache flushes it waits on, and takes its interrupt
//! configuration. Nothing executes. A control list, a TFU conversion or a compute dispatch is
//! taken and stored, but no work is done and no done interrupt is raised, so a job the kernel
//! submits runs out its timeout and the driver resets the core -- which is at least a loud
//! failure rather than a quiet wrong picture.

const std = @import("std");

pub const V3d42 = struct {
    /// The hub, where `bcm2711.dtsi` puts it. The two blocks are one window to FauxPi because
    /// they are adjacent and a board has either this core or a VideoCore IV's in the same place.
    pub const BASE_ADDR: u32 = 0x20c00000;
    /// Core 0's block, as an offset into that window.
    pub const CORE0: u32 = 0x4000;
    /// A block is 16 KiB, and there are two of them.
    pub const BLOCK_SIZE: u32 = 0x4000;
    pub const SIZE: u32 = CORE0 + BLOCK_SIZE;

    /// `GIC_SPI 74`, the one interrupt the device tree gives it. The hub and the core share it,
    /// which is why the driver's core handler falls through to its hub handler.
    pub const IRQ_ID: u32 = 32 + 74;

    // --- The hub's registers ---------------------------------------------------------------
    /// How long a burst the core's AXI master may make. Its power-on value is the widest, and the
    /// driver writes it back by hand after a bridge reset on the boards that reset that way.
    pub const HUB_AXICFG = 0x0000;
    pub const HUB_UIFCFG = 0x0004;
    pub const HUB_IDENT0 = 0x0008;
    pub const HUB_IDENT1 = 0x000c;
    pub const HUB_IDENT2 = 0x0010;
    pub const HUB_IDENT3 = 0x0014;
    pub const HUB_INT_STS = 0x0050;
    pub const HUB_INT_SET = 0x0054;
    pub const HUB_INT_CLR = 0x0058;
    pub const HUB_INT_MSK_STS = 0x005c;
    pub const HUB_INT_MSK_SET = 0x0060;
    pub const HUB_INT_MSK_CLR = 0x0064;
    /// The texture formatting unit: its control and status, then the addresses and sizes of the
    /// image it is to lay out. Writing its configuration is what starts a conversion.
    pub const TFU_CS = 0x0400;
    pub const TFU_ICFG = 0x0408;
    pub const MMUC_CONTROL = 0x1000;
    pub const MMU_CTL = 0x1200;
    pub const MMU_PT_PA_BASE = 0x1204;
    pub const MMU_HIT = 0x1208;
    pub const MMU_MISSES = 0x120c;
    pub const MMU_STALLS = 0x1210;
    pub const MMU_SHOOT_DOWN = 0x1218;
    pub const MMU_VIO_ID = 0x122c;
    pub const MMU_ILLEGAL_ADDR = 0x1230;
    pub const MMU_VIO_ADDR = 0x1234;
    pub const MMU_DEBUG_INFO = 0x1238;

    // --- Core 0's registers, as offsets into its own block --------------------------------
    pub const CTL_IDENT0 = 0x0000;
    pub const CTL_IDENT1 = 0x0004;
    pub const CTL_IDENT2 = 0x0008;
    pub const CTL_MISCCFG = 0x0018;
    pub const CTL_L2CACTL = 0x0020;
    pub const CTL_SLCACTL = 0x0024;
    pub const CTL_L2TCACTL = 0x0030;
    pub const CTL_L2TFLSTA = 0x0034;
    pub const CTL_L2TFLEND = 0x0038;
    pub const CTL_INT_STS = 0x0050;
    pub const CTL_INT_SET = 0x0054;
    pub const CTL_INT_CLR = 0x0058;
    pub const CTL_INT_MSK_STS = 0x005c;
    pub const CTL_INT_MSK_SET = 0x0060;
    pub const CTL_INT_MSK_CLR = 0x0064;
    /// The control list engine: a status register for each thread, then where each is reading and
    /// where it is to stop. `CT0` bins and `CT1` renders.
    pub const CLE_CT0CS = 0x0100;
    pub const CLE_CT1CS = 0x0104;
    pub const CLE_CT0EA = 0x0108;
    pub const CLE_CT1EA = 0x010c;
    pub const CLE_CT0CA = 0x0110;
    pub const CLE_CT1CA = 0x0114;
    pub const CLE_CT0RA = 0x0118;
    pub const CLE_CT1RA = 0x011c;
    pub const CLE_CT0QTS = 0x015c;
    pub const CLE_CT0QBA = 0x0160;
    pub const CLE_CT1QBA = 0x0164;
    pub const CLE_CT0QEA = 0x0168;
    pub const CLE_CT1QEA = 0x016c;
    pub const CLE_CT0QMA = 0x0170;
    pub const CLE_CT0QMS = 0x0174;
    /// The primitive tile binner's memory pool: where it is writing, how much is left, and the
    /// overflow block the driver hands it when it runs out.
    pub const PTB_BPCA = 0x0300;
    pub const PTB_BPCS = 0x0304;
    pub const PTB_BPOA = 0x0308;
    pub const PTB_BPOS = 0x030c;
    /// The global memory protection unit, which fences a client's pages off from another's.
    pub const GMP_STATUS = 0x0800;
    pub const GMP_CFG = 0x0804;
    /// The compute shader dispatcher.
    pub const CSD_STATUS = 0x0900;
    pub const CSD_QUEUED_CFG0 = 0x0904;
    pub const ERR_FDBGO = 0x0f04;
    pub const ERR_FDBGB = 0x0f08;
    pub const ERR_FDBGR = 0x0f0c;
    pub const ERR_FDBGS = 0x0f10;
    pub const ERR_STAT = 0x0f20;

    // --- The bits that mean something here ---------------------------------------------------
    /// The hub's interrupts: a TFU conversion finished or overflowed, the MSO, and the MMU's
    /// three faults.
    pub const HUB_INT_TFUF: u32 = 1 << 0;
    pub const HUB_INT_TFUC: u32 = 1 << 1;
    pub const HUB_INT_MSO: u32 = 1 << 2;
    pub const HUB_INT_MMU_CAP: u32 = 1 << 3;
    pub const HUB_INT_MMU_PTI: u32 = 1 << 4;
    pub const HUB_INT_MMU_WRV: u32 = 1 << 5;

    /// The core's interrupts: the render and bin threads finished, the binner ran out of memory,
    /// a spill, a transform feedback, a memory protection violation, the counters and the CSD.
    /// On a 4.x core the CSD's is bit 7; a 7.x moved it to bit 6, where a 4.x has the counters.
    pub const INT_FRDONE: u32 = 1 << 0;
    pub const INT_FLDONE: u32 = 1 << 1;
    pub const INT_OUTOMEM: u32 = 1 << 2;
    pub const INT_SPILLUSE: u32 = 1 << 3;
    pub const INT_TRFB: u32 = 1 << 4;
    pub const INT_GMPV: u32 = 1 << 5;
    pub const INT_PCTR: u32 = 1 << 6;
    pub const INT_CSDDONE: u32 = 1 << 7;

    /// `MMUC_CONTROL`: the driver asks for a flush and waits for `FLUSHING` to fall.
    pub const MMUC_CONTROL_ENABLE: u32 = 1 << 0;
    pub const MMUC_CONTROL_FLUSH: u32 = 1 << 1;
    pub const MMUC_CONTROL_FLUSHING: u32 = 1 << 2;
    pub const MMUC_CONTROL_CLEAR: u32 = 1 << 3;

    /// `MMU_CTL`: the driver asks for a translation buffer clear and waits for `TLB_CLEARING` to
    /// fall. The three fault bits are cleared by writing the register's own value back, which is
    /// what the driver's interrupt handler does.
    pub const MMU_CTL_ENABLE: u32 = 1 << 0;
    pub const MMU_CTL_TLB_CLEAR: u32 = 1 << 2;
    pub const MMU_CTL_TLB_STATS_CLEAR: u32 = 1 << 3;
    pub const MMU_CTL_TLB_CLEARING: u32 = 1 << 7;
    pub const MMU_CTL_WRITE_VIOLATION: u32 = 1 << 12;
    pub const MMU_CTL_PT_INVALID: u32 = 1 << 20;
    pub const MMU_CTL_CAP_EXCEEDED: u32 = 1 << 27;
    const MMU_CTL_FAULTS: u32 = MMU_CTL_WRITE_VIOLATION | MMU_CTL_PT_INVALID | MMU_CTL_CAP_EXCEEDED;

    /// `MMU_SHOOT_DOWN`: asking for a page to be shot down, and the bit that says it is happening.
    pub const MMU_SHOOT_DOWN_SHOOT: u32 = 1 << 28;
    pub const MMU_SHOOT_DOWN_SHOOTING: u32 = 1 << 29;

    /// `CTL_L2TCACTL`: a flush of the texture L2 and a flush of the texture write combiner. Both
    /// are triggers, and the driver's `v3d_clean_caches` polls each until it reads back clear --
    /// on every runtime suspend, which is to say seconds after the driver probes.
    pub const L2TCACTL_L2TFLS: u32 = 1 << 0;
    pub const L2TCACTL_TMUWCF: u32 = 1 << 8;

    /// `TFU_CS`: the reset the driver can ask for, and the busy bit it reads.
    pub const TFU_CS_BUSY: u32 = 1 << 0;
    pub const TFU_CS_TFURST: u32 = 1 << 31;

    /// `GMP_CFG`: asking the unit to stop, which the driver does before powering the core down and
    /// then waits for `GMP_STATUS` to show no outstanding reads, writes or configuration.
    pub const GMP_CFG_STOP_REQ: u32 = 1 << 1;

    // --- What this core says it is -----------------------------------------------------------
    /// `CTL_IDENT0` is "V3D" with the technology version in its top byte, as it has been since the
    /// VideoCore IV read 0x02443356. Userspace takes the major version from here and the minor
    /// one from `CTL_IDENT1`'s revision.
    pub const IDENT0_VALUE: u32 = 0x0444_3356;

    /// `HUB_IDENT1`. The driver reads the technology version and revision as one number -- four
    /// and two make the 42 its device tree promised, and it warns if they disagree -- and takes
    /// the core count from here as well, which has to be the one core a BCM2711 has: zero would
    /// leave the core's own interrupts masked, because the driver configures them in a loop over
    /// the cores the hub claims.
    pub const IDENT1_VALUE: u32 = (1 << 19) | // with MSO
        (1 << 18) | // with TSY
        (1 << 17) | // with TFU
        (1 << 12) | // one host
        (1 << 8) | //  one core
        (2 << 4) | //  revision 2
        4; //           technology version 4

    /// `HUB_IDENT2`: there is an MMU, and no level 3 cache (so its size reads zero).
    pub const IDENT2_VALUE: u32 = 1 << 8;

    /// `HUB_IDENT3`: the IP revision and index, which together with `HUB_IDENT1` make the
    /// "4.2.14.0" the kernel's debugfs prints for a Pi 4.
    pub const IDENT3_VALUE: u32 = 14 << 8;

    /// `CTL_IDENT1`: two slices, each with four QPUs and one TMU -- the eight QPUs and two TMUs
    /// debugfs reports, it multiplying both by the slice count -- revision 2, and no semaphores.
    /// The top nibble is the VPM's size, which only userspace reads.
    pub const CORE_IDENT1_VALUE: u32 = (1 << 28) | // VPM size
        (0 << 16) | // no semaphores
        (1 << 12) | // one TMU a slice
        (4 << 8) | //  four QPUs a slice
        (2 << 4) | //  two slices
        2; //          revision 2

    /// `MMU_DEBUG_INFO`. The driver reads both widths as `30 + field`: a 32-bit virtual address
    /// space, which is the 4 GiB the driver's single-level page table covers, and 36 bits of
    /// physical address, which is as much as a page table entry can hold -- a page frame number
    /// in its low 24 bits, of pages of 4 KiB.
    pub const MMU_DEBUG_INFO_VALUE: u32 = (6 << 8) | (2 << 4);

    /// Every register in both blocks, so that one the driver touches and this does not model
    /// reads back what was written to it rather than zero.
    words: [SIZE / 4]u32 = @splat(0),

    pub fn init(self: *V3d42) void {
        self.* = .{};
        self.words[HUB_AXICFG / 4] = 0xf;
        self.words[HUB_IDENT0 / 4] = IDENT0_VALUE;
        self.words[HUB_IDENT1 / 4] = IDENT1_VALUE;
        self.words[HUB_IDENT2 / 4] = IDENT2_VALUE;
        self.words[HUB_IDENT3 / 4] = IDENT3_VALUE;
        self.words[MMU_DEBUG_INFO / 4] = MMU_DEBUG_INFO_VALUE;
        self.words[(CORE0 + CTL_IDENT0) / 4] = IDENT0_VALUE;
        self.words[(CORE0 + CTL_IDENT1) / 4] = CORE_IDENT1_VALUE;
        // The core comes out of reset with every interrupt masked off, so that nothing asks for
        // the line before the driver has said which ones it wants.
        self.words[HUB_INT_MSK_STS / 4] = 0xffff_ffff;
        self.words[(CORE0 + CTL_INT_MSK_STS) / 4] = 0xffff_ffff;
    }

    fn word(self: *V3d42, offset: u32) *u32 {
        return &self.words[(offset & (SIZE - 1)) / 4];
    }

    /// Runs one of the two control-list threads over the list its queue registers describe, which
    /// is what writing the queued end address does on real hardware: the thread reads from the
    /// queued start address to that end and raises its done interrupt. Thread 0 is the binner,
    /// which walks the geometry and sorts it into tiles, and thread 1 the renderer, which draws
    /// the tiles the binner left it.
    ///
    /// **Nothing is drawn.** A V3D 4.2 control list is a different language from the VideoCore
    /// IV's that FauxPi's own executor reads, and the shaders named in it are a different
    /// instruction set again, so the list is taken to be over rather than carried out. What this
    /// buys is the round trip: a submit from userspace reaches the driver, the driver starts the
    /// thread, the thread finishes and interrupts, and the fence the submit waits on is
    /// signalled -- so a Mesa on a Pi 4 gets on with the next frame rather than waiting out the
    /// scheduler's timeout on every one. What it draws is a separate job and a much larger one.
    fn runControlList(self: *V3d42, thread: u1, end: u32) void {
        const ea: u32 = if (thread == 0) CLE_CT0EA else CLE_CT1EA;
        const ca: u32 = if (thread == 0) CLE_CT0CA else CLE_CT1CA;
        self.word(CORE0 + ea).* = end;
        // How far the thread read, which the driver's timeout handler watches to tell a job that
        // is making slow progress from one that has hung. A list run to its end stopped there.
        self.word(CORE0 + ca).* = end;
        self.word(CORE0 + CTL_INT_STS).* |= if (thread == 0) INT_FLDONE else INT_FRDONE;
    }

    /// Whether either block is asking for the line: a status bit its mask does not cover. The
    /// mask registers hold a 1 for an interrupt that is masked off.
    pub fn irqPending(self: *const V3d42) bool {
        const hub = self.words[HUB_INT_STS / 4] & ~self.words[HUB_INT_MSK_STS / 4];
        const core = self.words[(CORE0 + CTL_INT_STS) / 4] & ~self.words[(CORE0 + CTL_INT_MSK_STS) / 4];
        return (hub | core) != 0;
    }

    pub fn read32(self: *V3d42, offset: u32) u32 {
        const off = offset & (SIZE - 1);
        return if (off < CORE0) self.readHub(off) else self.readCore(off - CORE0);
    }

    pub fn write32(self: *V3d42, offset: u32, val: u32) void {
        const off = offset & (SIZE - 1);
        if (off < CORE0) self.writeHub(off, val) else self.writeCore(off - CORE0, val);
    }

    fn readHub(self: *V3d42, offset: u32) u32 {
        return switch (offset) {
            // What the core is, which the driver checks against its device tree.
            HUB_IDENT0 => IDENT0_VALUE,
            HUB_IDENT1 => IDENT1_VALUE,
            HUB_IDENT2 => IDENT2_VALUE,
            HUB_IDENT3 => IDENT3_VALUE,
            MMU_DEBUG_INFO => MMU_DEBUG_INFO_VALUE,
            // A flush and a buffer clear are over as soon as they are asked for, so the bits that
            // say one is in progress never read set and the driver's waits fall straight through.
            MMUC_CONTROL => self.word(offset).* & ~(MMUC_CONTROL_FLUSH | MMUC_CONTROL_FLUSHING),
            MMU_CTL => self.word(offset).* & ~(MMU_CTL_TLB_CLEAR | MMU_CTL_TLB_CLEARING),
            MMU_SHOOT_DOWN => self.word(offset).* & ~(MMU_SHOOT_DOWN_SHOOT | MMU_SHOOT_DOWN_SHOOTING),
            // Statistics counters, which this keeps none of.
            MMU_HIT, MMU_MISSES, MMU_STALLS => 0,
            // Nothing is ever converting, so the unit is never busy and its reset never pending.
            TFU_CS => self.word(offset).* & ~(TFU_CS_BUSY | TFU_CS_TFURST),
            else => self.word(offset).*,
        };
    }

    fn writeHub(self: *V3d42, offset: u32, val: u32) void {
        switch (offset) {
            // Read-only: what the core is, and how wide its addresses are.
            HUB_IDENT0, HUB_IDENT1, HUB_IDENT2, HUB_IDENT3, MMU_DEBUG_INFO => {},
            HUB_INT_STS, HUB_INT_MSK_STS => {},
            HUB_INT_SET => self.word(HUB_INT_STS).* |= val,
            HUB_INT_CLR => self.word(HUB_INT_STS).* &= ~val,
            HUB_INT_MSK_SET => self.word(HUB_INT_MSK_STS).* |= val,
            HUB_INT_MSK_CLR => self.word(HUB_INT_MSK_STS).* &= ~val,
            // The MMU's three fault bits are cleared by writing the register's own value back,
            // which is how the driver acknowledges a fault; nothing here ever sets them.
            MMU_CTL => self.word(offset).* = val & ~MMU_CTL_FAULTS,
            // The texture formatting unit is started by its configuration register, the driver
            // having written the addresses it is to read and write first.
            TFU_ICFG => {
                self.word(offset).* = val;
                self.word(HUB_INT_STS).* |= HUB_INT_TFUC;
            },
            else => self.word(offset).* = val,
        }
    }

    fn readCore(self: *V3d42, offset: u32) u32 {
        return switch (offset) {
            CTL_IDENT0 => IDENT0_VALUE,
            CTL_IDENT1 => CORE_IDENT1_VALUE,
            // The slice caches are invalidated by writing which ways to drop; there is nothing to
            // read back.
            CTL_SLCACTL => 0,
            // Both cache flushes are over as soon as they are asked for. The driver polls each of
            // these bits until it reads it clear, and gives up loudly after 100 ms if it does not.
            CTL_L2TCACTL => self.word(CORE0 + offset).* & ~(L2TCACTL_L2TFLS | L2TCACTL_TMUWCF),
            // A list is over before the write that started it returns, so neither thread is ever
            // found running, and neither returns from a sublist it was never in. Where a thread
            // read to is kept, and falls through to the plain register read below.
            CLE_CT0CS, CLE_CT1CS, CLE_CT0RA, CLE_CT1RA => 0,
            // Nothing is outstanding on the bus, which is what the driver waits for before it
            // powers the core down -- it asks the memory protection unit to stop and then polls
            // this for an idle read count, write count and configuration state.
            GMP_STATUS => 0,
            // A dispatch is over before the write that started it returns, so no work group is
            // ever found current or queued.
            CSD_STATUS => 0,
            // No error, which is what the driver prints when a job hangs.
            ERR_FDBGO, ERR_FDBGB, ERR_FDBGR, ERR_FDBGS, ERR_STAT => 0,
            else => self.word(CORE0 + offset).*,
        };
    }

    fn writeCore(self: *V3d42, offset: u32, val: u32) void {
        switch (offset) {
            CTL_IDENT0, CTL_IDENT1, CTL_IDENT2 => {},
            CTL_INT_STS, CTL_INT_MSK_STS => {},
            CTL_INT_SET => self.word(CORE0 + CTL_INT_STS).* |= val,
            CTL_INT_CLR => self.word(CORE0 + CTL_INT_STS).* &= ~val,
            CTL_INT_MSK_SET => self.word(CORE0 + CTL_INT_MSK_STS).* |= val,
            CTL_INT_MSK_CLR => self.word(CORE0 + CTL_INT_MSK_STS).* &= ~val,
            // Writing a thread's queued end address is what starts it; the compute dispatcher is
            // started by the first of its configuration registers, which the driver writes last
            // for that reason.
            CLE_CT0QEA => {
                self.word(CORE0 + offset).* = val;
                self.runControlList(0, val);
            },
            CLE_CT1QEA => {
                self.word(CORE0 + offset).* = val;
                self.runControlList(1, val);
            },
            CSD_QUEUED_CFG0 => {
                self.word(CORE0 + offset).* = val;
                self.word(CORE0 + CTL_INT_STS).* |= INT_CSDDONE;
            },
            else => self.word(CORE0 + offset).* = val,
        }
    }
};

test "the core says it is the V3D 4.2 its device tree promised" {
    var v: V3d42 = undefined;
    v.init();

    // What the driver does with the hub's first identity register: four and two make 42, and it
    // warns if that is not the version its device tree matched on
    const ident1 = v.read32(V3d42.HUB_IDENT1);
    try std.testing.expectEqual(@as(u32, 42), (ident1 & 0xf) * 10 + ((ident1 >> 4) & 0xf));

    // One core, which is what the driver expects and loops over to set up interrupts
    try std.testing.expectEqual(@as(u32, 1), (ident1 >> 8) & 0xf);

    // The MMU the driver's page table needs, and the TFU it offers userspace
    try std.testing.expect(v.read32(V3d42.HUB_IDENT2) & (1 << 8) != 0);
    try std.testing.expect(ident1 & (1 << 17) != 0);

    // The core's own identity, which userspace reads the major version out of
    try std.testing.expectEqual(@as(u32, 4), v.read32(V3d42.CORE0 + V3d42.CTL_IDENT0) >> 24);
    try std.testing.expectEqual(@as(u32, 2), v.read32(V3d42.CORE0 + V3d42.CTL_IDENT1) & 0xf);

    // A write cannot talk it into being something else
    v.write32(V3d42.HUB_IDENT1, 0);
    v.write32(V3d42.CORE0 + V3d42.CTL_IDENT0, 0);
    try std.testing.expectEqual(ident1, v.read32(V3d42.HUB_IDENT1));
    try std.testing.expectEqual(V3d42.IDENT0_VALUE, v.read32(V3d42.CORE0 + V3d42.CTL_IDENT0));
}

test "the address widths the driver sizes its page table from" {
    var v: V3d42 = undefined;
    v.init();

    // 30 plus the field, as the driver reads it: 32 bits of virtual address, which is the 4 GiB
    // its one-level page table covers, and 36 of physical, which is as much as an entry can hold
    const info = v.read32(V3d42.MMU_DEBUG_INFO);
    try std.testing.expectEqual(@as(u32, 32), 30 + ((info >> 4) & 0xf));
    try std.testing.expectEqual(@as(u32, 36), 30 + ((info >> 8) & 0xf));
}

test "the flushes the driver waits on are over by the time it looks" {
    var v: V3d42 = undefined;
    v.init();

    // The MMU cache: asked to flush, it is enabled and no longer flushing
    v.write32(V3d42.MMUC_CONTROL, V3d42.MMUC_CONTROL_FLUSH | V3d42.MMUC_CONTROL_ENABLE);
    try std.testing.expectEqual(@as(u32, V3d42.MMUC_CONTROL_ENABLE), v.read32(V3d42.MMUC_CONTROL));

    // The translation buffer: asked to clear, it is enabled and no longer clearing
    v.write32(V3d42.MMU_CTL, V3d42.MMU_CTL_ENABLE);
    v.write32(V3d42.MMU_CTL, v.read32(V3d42.MMU_CTL) | V3d42.MMU_CTL_TLB_CLEAR);
    try std.testing.expectEqual(@as(u32, V3d42.MMU_CTL_ENABLE), v.read32(V3d42.MMU_CTL));

    // The texture caches, which the driver flushes on every runtime suspend: the write combiner
    // first, then the level 2, each polled until it reads back clear
    const l2tcactl = V3d42.CORE0 + V3d42.CTL_L2TCACTL;
    v.write32(l2tcactl, V3d42.L2TCACTL_TMUWCF);
    try std.testing.expectEqual(@as(u32, 0), v.read32(l2tcactl) & V3d42.L2TCACTL_TMUWCF);
    v.write32(l2tcactl, V3d42.L2TCACTL_L2TFLS | (2 << 1));
    try std.testing.expectEqual(@as(u32, 0), v.read32(l2tcactl) & V3d42.L2TCACTL_L2TFLS);

    // And the bus is idle, which is what the driver waits for before it cuts the power: no
    // outstanding reads, no outstanding writes, no configuration in flight
    v.write32(V3d42.CORE0 + V3d42.GMP_CFG, V3d42.GMP_CFG_STOP_REQ);
    try std.testing.expectEqual(@as(u32, 0), v.read32(V3d42.CORE0 + V3d42.GMP_STATUS));
}

test "each block asks for the line only through its own mask" {
    var v: V3d42 = undefined;
    v.init();

    // Out of reset everything is masked off, so nothing is asking
    try std.testing.expect(!v.irqPending());

    // The driver unmasks what it handles: a bin done on the core, a TFU conversion on the hub
    v.write32(V3d42.CORE0 + V3d42.CTL_INT_MSK_CLR, V3d42.INT_FLDONE);
    v.write32(V3d42.HUB_INT_MSK_CLR, V3d42.HUB_INT_TFUC);
    try std.testing.expect(!v.irqPending());

    // The core raising one asks for the line, and clearing it lets go
    v.write32(V3d42.CORE0 + V3d42.CTL_INT_SET, V3d42.INT_FLDONE);
    try std.testing.expect(v.irqPending());
    try std.testing.expectEqual(V3d42.INT_FLDONE, v.read32(V3d42.CORE0 + V3d42.CTL_INT_STS));
    v.write32(V3d42.CORE0 + V3d42.CTL_INT_CLR, V3d42.INT_FLDONE);
    try std.testing.expect(!v.irqPending());

    // So does the hub, on the same line: one interrupt serves both, which is why the driver's
    // core handler falls through to its hub handler
    v.write32(V3d42.HUB_INT_SET, V3d42.HUB_INT_TFUC);
    try std.testing.expect(v.irqPending());

    // Masked off again, it is not asking, though the status still says what happened
    v.write32(V3d42.HUB_INT_MSK_SET, 0xffff_ffff);
    try std.testing.expect(!v.irqPending());
    try std.testing.expectEqual(V3d42.HUB_INT_TFUC, v.read32(V3d42.HUB_INT_STS));
}

test "a control list runs to its end and says so, on whichever thread was given it" {
    var v: V3d42 = undefined;
    v.init();
    const core = V3d42.CORE0;

    // The driver unmasks the interrupts it handles, as `v3d_irq_enable` does
    v.write32(core + V3d42.CTL_INT_MSK_CLR, V3d42.INT_FLDONE | V3d42.INT_FRDONE | V3d42.INT_CSDDONE);
    v.write32(V3d42.HUB_INT_MSK_CLR, V3d42.HUB_INT_TFUC);

    // A binning job, as `v3d_bin_job_run` starts one: the tile memory, the queued start, and then
    // the queued end, which is the write that sets the thread going. Nothing before that does.
    v.write32(core + V3d42.CLE_CT0QMA, 0x4000);
    v.write32(core + V3d42.CLE_CT0QMS, 0x1000);
    v.write32(core + V3d42.CLE_CT0QBA, 0x1000);
    try std.testing.expect(!v.irqPending());

    v.write32(core + V3d42.CLE_CT0QEA, 0x1040);
    try std.testing.expect(v.irqPending());
    try std.testing.expectEqual(V3d42.INT_FLDONE, v.read32(core + V3d42.CTL_INT_STS));
    // How far the thread read, and that it is not still reading
    try std.testing.expectEqual(@as(u32, 0x1040), v.read32(core + V3d42.CLE_CT0CA));
    try std.testing.expectEqual(@as(u32, 0x1040), v.read32(core + V3d42.CLE_CT0EA));
    try std.testing.expectEqual(@as(u32, 0), v.read32(core + V3d42.CLE_CT0CS));

    // The handler acknowledges it, and the core lets the line go
    v.write32(core + V3d42.CTL_INT_CLR, V3d42.INT_FLDONE);
    try std.testing.expect(!v.irqPending());

    // The renderer is the other thread, with an interrupt and a pair of addresses of its own: a
    // job on it says nothing about where the binner got to
    v.write32(core + V3d42.CLE_CT1QBA, 0x2000);
    v.write32(core + V3d42.CLE_CT1QEA, 0x2080);
    try std.testing.expectEqual(V3d42.INT_FRDONE, v.read32(core + V3d42.CTL_INT_STS));
    try std.testing.expectEqual(@as(u32, 0x2080), v.read32(core + V3d42.CLE_CT1CA));
    try std.testing.expectEqual(@as(u32, 0x1040), v.read32(core + V3d42.CLE_CT0CA));
    v.write32(core + V3d42.CTL_INT_CLR, V3d42.INT_FRDONE);

    // The compute dispatcher is started by the first of its configuration registers, which is why
    // the driver writes that one last; the five before it leave it alone
    v.write32(core + V3d42.CSD_QUEUED_CFG0 + 4, 1);
    v.write32(core + V3d42.CSD_QUEUED_CFG0 + 8, 1);
    try std.testing.expect(!v.irqPending());
    v.write32(core + V3d42.CSD_QUEUED_CFG0, 1 << 16);
    try std.testing.expectEqual(V3d42.INT_CSDDONE, v.read32(core + V3d42.CTL_INT_STS));
    try std.testing.expectEqual(@as(u32, 0), v.read32(core + V3d42.CSD_STATUS));
    v.write32(core + V3d42.CTL_INT_CLR, V3d42.INT_CSDDONE);
    try std.testing.expect(!v.irqPending());

    // And the texture formatting unit is the hub's, not the core's, so its finishing is reported
    // on the hub's own status register
    v.write32(V3d42.TFU_ICFG - 4, 0x3000); // the image it reads
    try std.testing.expect(!v.irqPending());
    v.write32(V3d42.TFU_ICFG, 1);
    try std.testing.expectEqual(V3d42.HUB_INT_TFUC, v.read32(V3d42.HUB_INT_STS));
    try std.testing.expectEqual(@as(u32, 0), v.read32(core + V3d42.CTL_INT_STS));
    try std.testing.expect(v.read32(V3d42.TFU_CS) & V3d42.TFU_CS_BUSY == 0);
}

test "the MMU's faults are acknowledged by writing the register back" {
    var v: V3d42 = undefined;
    v.init();

    // The driver sets up the MMU, then acknowledges a fault by writing what it read -- which must
    // not leave the fault bits set, or the next read says the fault is still there
    v.write32(V3d42.MMU_CTL, V3d42.MMU_CTL_ENABLE | V3d42.MMU_CTL_PT_INVALID);
    try std.testing.expectEqual(@as(u32, 0), v.read32(V3d42.MMU_CTL) & V3d42.MMU_CTL_PT_INVALID);
    try std.testing.expectEqual(@as(u32, V3d42.MMU_CTL_ENABLE), v.read32(V3d42.MMU_CTL));

    // The page table base and the page illegal entries fault to are kept as written
    v.write32(V3d42.MMU_PT_PA_BASE, 0x1234);
    v.write32(V3d42.MMU_ILLEGAL_ADDR, 0x8000_5678);
    try std.testing.expectEqual(@as(u32, 0x1234), v.read32(V3d42.MMU_PT_PA_BASE));
    try std.testing.expectEqual(@as(u32, 0x8000_5678), v.read32(V3d42.MMU_ILLEGAL_ADDR));
}

test "the two blocks are separate windows" {
    var v: V3d42 = undefined;
    v.init();

    // The hub and the core have registers at the same offsets within their own blocks, and a
    // write to one must not be the other's: the interrupt registers sit at 0x50 in both
    v.write32(V3d42.HUB_INT_SET, V3d42.HUB_INT_MMU_PTI);
    try std.testing.expectEqual(@as(u32, 0), v.read32(V3d42.CORE0 + V3d42.CTL_INT_STS));

    // And a register this does not model keeps what was written to it, in whichever block
    v.write32(V3d42.CORE0 + V3d42.PTB_BPOS, 0x4_0000);
    v.write32(V3d42.CORE0 + V3d42.CTL_L2TFLEND, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0x4_0000), v.read32(V3d42.CORE0 + V3d42.PTB_BPOS));
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), v.read32(V3d42.CORE0 + V3d42.CTL_L2TFLEND));
    try std.testing.expectEqual(@as(u32, 0), v.read32(V3d42.PTB_BPOS));
}
