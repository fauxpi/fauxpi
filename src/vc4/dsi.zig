const std = @import("std");

/// The VideoCore IV's second MIPI DSI controller, DSI1 (`brcm,bcm2835-dsi1`), at `0x20700000`
/// (IRQ bank 2 bit 12), which the display connector on the B+/A+ boards is wired to.
///
/// DSI1 drops writes from the ARM (its AXI port is broken): only writes from the DMA engine land,
/// which is why Linux writes each register with a 4-byte `DMA_MEMCPY`. Reads from the ARM work.
///
/// The packets sent are to the display's bridge (see `touch_display.zig`), which needs no replies,
/// so they are only accounted for: a transfer finishes at once, raising `TXPKT1_DONE` (or, for a
/// read, `PHY_DIR_RTF` with an empty short reply). The pixels come from HVS channel 2 through
/// PixelValve 1, not from here.
pub const Dsi1 = struct {
    pub const BASE_ADDR: u32 = 0x20700000;
    pub const SIZE: u32 = 0x90;
    pub const ID_VALUE: u32 = 0x00647369; // "dsi"

    pub const CTRL: u32 = 0x00;
    pub const TXPKT1C: u32 = 0x04;
    pub const RXPKT1H: u32 = 0x14;
    pub const RXPKT_FIFO: u32 = 0x24;
    pub const INT_STAT: u32 = 0x30;
    pub const INT_EN: u32 = 0x34;
    pub const STAT: u32 = 0x38;
    pub const PHYC: u32 = 0x4c;
    pub const ID: u32 = 0x8c;

    pub const CTRL_EN: u32 = 1 << 0;
    pub const TXPKT1C_CMD_EN: u32 = 1 << 0;
    /// `TXPKT1C.CMD_CTRL` (bits 2:1): 1 = transmit only, 2 = transmit then read a reply.
    pub const TXPKT1C_CMD_CTRL_RX: u32 = 2 << 1;

    pub const INT_TXPKT1_DONE: u32 = 1 << 1;
    pub const INT_PHY_DIR_RTF: u32 = 1 << 21;

    // PHYC lane enables and ULPS requests, and the STAT bits reporting each lane's state
    const PHYC_DLANE_ENABLE = [4]u32{ 1 << 0, 1 << 4, 1 << 8, 1 << 12 };
    const PHYC_DLANE_ULPS = [4]u32{ 1 << 1, 1 << 5, 1 << 9, 1 << 13 };
    const PHYC_CLANE_ENABLE: u32 = 1 << 16;
    const PHYC_CLANE_ULPS: u32 = 1 << 17;
    const STAT_DLANE_STOP = [4]u32{ 1 << 24, 1 << 26, 1 << 28, 1 << 30 };
    const STAT_DLANE_ULPS = [4]u32{ 1 << 25, 1 << 27, 1 << 29, 1 << 31 };
    const STAT_CLOCK_STOP: u32 = 1 << 16;
    const STAT_CLOCK_ULPS: u32 = 1 << 18;

    regs: [SIZE / 4]u32 = @splat(0),
    int_stat: u32 = 0,
    /// The packets sent (for tests and debugging).
    packets_sent: u32 = 0,

    pub fn irqPending(self: *const Dsi1) bool {
        return (self.int_stat & self.regs[INT_EN / 4]) != 0;
    }

    /// Whether the controller is on (the guest's driver has started the display).
    pub fn enabled(self: *const Dsi1) bool {
        return (self.regs[CTRL / 4] & CTRL_EN) != 0;
    }

    pub fn read32(self: *const Dsi1, offset: u32) u32 {
        return switch (offset) {
            INT_STAT => self.int_stat,
            STAT => self.laneStatus(),
            ID => ID_VALUE,
            // No reply bytes: the bridge sends none
            RXPKT_FIFO => 0,
            else => if (offset < SIZE) self.regs[offset / 4] else 0,
        };
    }

    /// A write from the ARM, which DSI1 drops.
    pub fn armWrite32(_: *Dsi1, _: u32, _: u32) void {}

    /// A write from the DMA engine.
    pub fn dmaWrite32(self: *Dsi1, offset: u32, val: u32) void {
        if (offset >= SIZE) return;
        switch (offset) {
            INT_STAT => self.int_stat &= ~val,
            STAT, ID => {},
            TXPKT1C => {
                self.regs[TXPKT1C / 4] = val;
                if ((val & TXPKT1C_CMD_EN) != 0) {
                    self.packets_sent +%= 1;
                    if ((val & (3 << 1)) == TXPKT1C_CMD_CTRL_RX) {
                        // A short reply with no bytes set
                        self.regs[RXPKT1H / 4] = 0;
                        self.int_stat |= INT_PHY_DIR_RTF;
                    } else {
                        self.int_stat |= INT_TXPKT1_DONE;
                    }
                    self.regs[TXPKT1C / 4] &= ~TXPKT1C_CMD_EN;
                }
            },
            else => self.regs[offset / 4] = val,
        }
    }

    /// Each enabled lane is stopped, or in ULPS when PHYC asks for it.
    fn laneStatus(self: *const Dsi1) u32 {
        const phyc = self.regs[PHYC / 4];
        var stat: u32 = 0;
        for (0..4) |i| {
            if ((phyc & PHYC_DLANE_ENABLE[i]) == 0) continue;
            stat |= if ((phyc & PHYC_DLANE_ULPS[i]) != 0) STAT_DLANE_ULPS[i] else STAT_DLANE_STOP[i];
        }
        if ((phyc & PHYC_CLANE_ENABLE) != 0) {
            stat |= if ((phyc & PHYC_CLANE_ULPS) != 0) STAT_CLOCK_ULPS else STAT_CLOCK_STOP;
        }
        return stat;
    }
};

test "DSI1 drops ARM writes and takes DMA writes" {
    var dsi: Dsi1 = .{};
    try std.testing.expectEqual(Dsi1.ID_VALUE, dsi.read32(Dsi1.ID));
    dsi.armWrite32(Dsi1.CTRL, Dsi1.CTRL_EN);
    try std.testing.expect(!dsi.enabled());
    dsi.dmaWrite32(Dsi1.CTRL, Dsi1.CTRL_EN);
    try std.testing.expect(dsi.enabled());
}

test "DSI1 finishes a packet with TXPKT1_DONE" {
    var dsi: Dsi1 = .{};
    dsi.dmaWrite32(Dsi1.INT_EN, Dsi1.INT_TXPKT1_DONE);
    try std.testing.expect(!dsi.irqPending());
    dsi.dmaWrite32(Dsi1.TXPKT1C, Dsi1.TXPKT1C_CMD_EN | (1 << 1));
    try std.testing.expect(dsi.irqPending());
    dsi.dmaWrite32(Dsi1.INT_STAT, dsi.read32(Dsi1.INT_STAT));
    try std.testing.expect(!dsi.irqPending());
    try std.testing.expectEqual(@as(u32, 1), dsi.packets_sent);
}

test "DSI1 lanes enter and leave ULPS" {
    var dsi: Dsi1 = .{};
    // Clock and data lane 0 on
    dsi.dmaWrite32(Dsi1.PHYC, (1 << 16) | (1 << 0));
    try std.testing.expectEqual(@as(u32, (1 << 16) | (1 << 24)), dsi.read32(Dsi1.STAT));
    dsi.dmaWrite32(Dsi1.PHYC, (1 << 16) | (1 << 17) | (1 << 0) | (1 << 1));
    try std.testing.expectEqual(@as(u32, (1 << 18) | (1 << 25)), dsi.read32(Dsi1.STAT));
}
