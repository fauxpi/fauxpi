//! The corner of a BCM2711's HDMI block that a Raspberry Pi 4 Model B brings up whether or not it
//! has a display driver: the DVP, the always-on interrupt controller, and the two DDC buses.
//!
//! A BCM2711 has two HDMI sockets, and behind each a whole transmitter -- phy, packet RAM, CEC,
//! audio -- none of which is modelled here. What is, is the three blocks the kernel reaches first,
//! because they are claimed by the clock, interrupt and I2C subsystems rather than by a display
//! driver. The *DVP*, the display video path, holds the clock gates and the resets of both
//! transmitters. The *always-on* interrupt controller gathers each transmitter's CEC and hotplug
//! interrupts -- socket 0's on its lines 0 to 5, socket 1's on 6 to 11 -- and offers them to the
//! GIC as the single `GIC_SPI 96`. And each socket's *DDC* bus, the pair of wires a monitor's EDID
//! is read over, is driven by a BSC controller of Broadcom's set-top-box kind, which shares no
//! register with the BSC the earlier Pis use, and has a second window beside it through which the
//! firmware's automatic EDID reader is told to let go of the bus.
//!
//! None of this draws anything. The interrupt controller's inputs are never asserted, because
//! nothing here notices a monitor being plugged into a socket, so its line to the GIC stays low
//! and is not wired up at all; and a transfer on either DDC bus finds it empty, because no EDID
//! is modelled for the controller to read.

const std = @import("std");

/// The display video path (`brcm,brcm2711-dvp`) at `0x7ef00000`: two clock gates and six resets,
/// which the kernel's clock framework claims long before anything wants a picture.
pub const Dvp = struct {
    pub const BASE_ADDR: u32 = 0x20f00000;
    pub const SIZE: u32 = 0x10;

    /// Six resets, a bit each, driven as a `reset-simple` controller: the kernel sets a bit to
    /// hold that part of the path in reset and clears it to let go, and reads the bit back to
    /// find out which it is. Out of reset every one of them is held.
    pub const SW_INIT: u32 = 0x04;
    /// Among much else, the two clock gates: bit 3 is socket 0's 108 MHz clock and bit 4 socket
    /// 1's. They are gates the wrong way round -- a set bit stops the clock -- and both are set
    /// out of reset, so neither socket is clocked until the kernel asks for it.
    pub const MISC_CONFIG: u32 = 0x08;

    pub const SW_INIT_MASK: u32 = 0x3f;
    /// `MISC_CONFIG`: set stops socket 0's clock.
    pub const MISC_CONFIG_HDMI0_GATE: u32 = 1 << 3;
    /// `MISC_CONFIG`: set stops socket 1's clock.
    pub const MISC_CONFIG_HDMI1_GATE: u32 = 1 << 4;

    sw_init: u32 = SW_INIT_MASK,
    misc_config: u32 = MISC_CONFIG_HDMI0_GATE | MISC_CONFIG_HDMI1_GATE,

    pub fn read32(self: *const Dvp, offset: u32) u32 {
        return switch (offset) {
            SW_INIT => self.sw_init,
            MISC_CONFIG => self.misc_config,
            else => 0,
        };
    }

    pub fn write32(self: *Dvp, offset: u32, val: u32) void {
        switch (offset) {
            SW_INIT => self.sw_init = val & SW_INIT_MASK,
            MISC_CONFIG => self.misc_config = val,
            else => {},
        }
    }

    /// Whether a socket's transmitter is being clocked: its gate open and its reset let go.
    pub fn socketClocked(self: *const Dvp, socket: u1) bool {
        const gate: u32 = if (socket == 0) MISC_CONFIG_HDMI0_GATE else MISC_CONFIG_HDMI1_GATE;
        const reset: u32 = @as(u32, 1) << socket;
        return (self.misc_config & gate) == 0 and (self.sw_init & reset) == 0;
    }
};

/// The always-on interrupt controller (`brcm,bcm2711-l2-intc`) at `0x7ef00100`: one of Broadcom's
/// set-top-box level-2 controllers, gathering 32 inputs behind a single line to the GIC.
pub const AonIntc = struct {
    pub const BASE_ADDR: u32 = 0x20f00100;
    pub const SIZE: u32 = 0x30;

    /// Which inputs are asserted. The kernel's handler reads this, takes the masked bits out of
    /// it and walks whatever is left; finding nothing left, it declares the line spurious and
    /// says so loudly, so a bit must only ever be set here for an input that really is asserted.
    pub const STATUS: u32 = 0x00;
    /// Writing a one here lets go of a latched input.
    pub const CLEAR: u32 = 0x08;
    /// Which inputs are masked off. The three mask registers are the usual Broadcom trio: this
    /// one reads the mask back, and the other two set and clear its bits, so that two drivers
    /// sharing the controller never have to read, change and write the whole word.
    pub const MASK_STATUS: u32 = 0x0c;
    pub const MASK_SET: u32 = 0x10;
    pub const MASK_CLEAR: u32 = 0x14;

    status: u32 = 0,
    mask: u32 = 0xffff_ffff,

    /// Whether the controller is asking its parent for attention. Nothing asserts an input yet,
    /// so this is always false and no GIC line is driven from it.
    pub fn irqPending(self: *const AonIntc) bool {
        return (self.status & ~self.mask) != 0;
    }

    pub fn read32(self: *const AonIntc, offset: u32) u32 {
        return switch (offset) {
            STATUS => self.status,
            MASK_STATUS => self.mask,
            else => 0,
        };
    }

    pub fn write32(self: *AonIntc, offset: u32, val: u32) void {
        switch (offset) {
            CLEAR => self.status &= ~val,
            MASK_SET => self.mask |= val,
            MASK_CLEAR => self.mask &= ~val,
            else => {},
        }
    }
};

/// One socket's DDC bus (`brcm,bcm2711-hdmi-i2c`): the BSC controller a monitor's EDID is read
/// through, and the window that takes the bus off the firmware's automatic reader first.
pub const HdmiI2c = struct {
    pub const DDC0_BSC_BASE: u32 = 0x20f04500;
    pub const DDC1_BSC_BASE: u32 = 0x20f09500;
    pub const BSC_SIZE: u32 = 0x100;
    /// The automatic reader's window, which `bcm2711.dtsi` calls `auto-i2c`. The firmware uses it
    /// to fetch a monitor's EDID before Linux is running, and holds the BSC while it does.
    pub const DDC0_AUTO_BASE: u32 = 0x20f00b00;
    pub const DDC1_AUTO_BASE: u32 = 0x20f05b00;
    pub const AUTO_SIZE: u32 = 0x300;

    /// The BSC's registers are a C structure the driver takes offsets from, not a documented
    /// map: a target address, eight words of data to send, a count, two control registers with
    /// the enable and status between them, and eight words of data received.
    pub const CHIP_ADDRESS: u32 = 0x00;
    pub const DATA_IN: u32 = 0x04;
    pub const CNT_REG: u32 = 0x24;
    pub const CTL_REG: u32 = 0x28;
    pub const IIC_ENABLE: u32 = 0x2c;
    pub const DATA_OUT: u32 = 0x30;
    pub const CTLHI_REG: u32 = 0x50;
    pub const SCL_PARAM: u32 = 0x54;

    /// `IIC_ENABLE`: writing this starts a transfer; the controller clears it when the transfer
    /// is over.
    pub const IIC_EN_ENABLE: u32 = 1 << 0;
    /// `IIC_ENABLE`: the transfer has stopped. The driver polls for this, whether or not it took
    /// the interrupt, and also waits for it to go away again before starting the next one.
    pub const IIC_EN_INTRP: u32 = 1 << 1;
    /// `IIC_ENABLE`: nothing on the bus acknowledged its address.
    pub const IIC_EN_NOACK: u32 = 1 << 2;
    /// `CTL_REG`: let the controller raise its interrupt.
    pub const CTL_INT_EN: u32 = 1 << 6;

    /// The automatic reader's one register the kernel writes.
    pub const AUTO_CTRL0: u32 = 0x26c;
    /// `AUTO_CTRL0`: give the BSC back, so that the kernel may drive the bus itself.
    pub const AUTO_CTRL0_RELEASE_BSC: u32 = 1 << 1;

    bsc: [BSC_SIZE / 4]u32 = @splat(0),
    auto_regs: [AUTO_SIZE / 4]u32 = @splat(0),

    pub fn readBsc(self: *const HdmiI2c, offset: u32) u32 {
        return self.bsc[offset / 4];
    }

    pub fn writeBsc(self: *HdmiI2c, offset: u32, val: u32) void {
        if (offset == IIC_ENABLE and (val & IIC_EN_ENABLE) != 0) {
            // Starting a transfer finishes it, there being nothing on the bus to hold it up: the
            // enable bit falls, the interrupt bit says the controller has stopped, and the no-ack
            // bit says why. Merely storing the write would leave the driver polling for the
            // interrupt bit until its hundred milliseconds ran out, and reporting a controller
            // that had hung rather than a socket with nothing in it.
            self.bsc[offset / 4] = (val & ~IIC_EN_ENABLE) | IIC_EN_INTRP | IIC_EN_NOACK;
            return;
        }
        self.bsc[offset / 4] = val;
    }

    pub fn readAuto(self: *const HdmiI2c, offset: u32) u32 {
        return self.auto_regs[offset / 4];
    }

    pub fn writeAuto(self: *HdmiI2c, offset: u32, val: u32) void {
        self.auto_regs[offset / 4] = val;
    }

    /// Whether the kernel has taken the bus off the firmware's automatic reader.
    pub fn bscReleased(self: *const HdmiI2c) bool {
        return (self.auto_regs[AUTO_CTRL0 / 4] & AUTO_CTRL0_RELEASE_BSC) != 0;
    }
};

test "a socket is clocked once its gate is open and its reset let go" {
    var dvp: Dvp = .{};
    // Out of reset the path is held and both clocks are stopped.
    try std.testing.expect(!dvp.socketClocked(0));
    try std.testing.expect(!dvp.socketClocked(1));
    try std.testing.expectEqual(Dvp.SW_INIT_MASK, dvp.read32(Dvp.SW_INIT));

    // Letting go of socket 0's reset is not enough while its clock is stopped.
    dvp.write32(Dvp.SW_INIT, Dvp.SW_INIT_MASK & ~@as(u32, 1));
    try std.testing.expectEqual(Dvp.SW_INIT_MASK & ~@as(u32, 1), dvp.read32(Dvp.SW_INIT));
    try std.testing.expect(!dvp.socketClocked(0));

    dvp.write32(Dvp.MISC_CONFIG, Dvp.MISC_CONFIG_HDMI1_GATE);
    try std.testing.expect(dvp.socketClocked(0));
    // Socket 1 is still held in reset and still gated.
    try std.testing.expect(!dvp.socketClocked(1));
}

test "the always-on controller masks every input off and keeps quiet" {
    var intc: AonIntc = .{};
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), intc.read32(AonIntc.MASK_STATUS));
    try std.testing.expectEqual(@as(u32, 0), intc.read32(AonIntc.STATUS));
    try std.testing.expect(!intc.irqPending());

    // Unmasking a line and masking it again both have to take, so start from nothing masked
    // rather than from the mask the controller comes up with.
    intc.write32(AonIntc.MASK_CLEAR, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0), intc.read32(AonIntc.MASK_STATUS));

    // What the kernel does on probe: mask the lot, then let go of anything latched. Pretend
    // socket 0's hotplug line is asserted, as it would be with a monitor in the socket, to
    // see that letting go is more than a write the controller swallows.
    intc.status = 1 << 4;
    try std.testing.expect(intc.irqPending());
    intc.write32(AonIntc.MASK_SET, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0xffff_ffff), intc.read32(AonIntc.MASK_STATUS));
    try std.testing.expect(!intc.irqPending());
    intc.write32(AonIntc.CLEAR, 0xffff_ffff);
    try std.testing.expectEqual(@as(u32, 0), intc.read32(AonIntc.STATUS));

    // Unmasking that one line again leaves the other 31 masked.
    intc.write32(AonIntc.MASK_CLEAR, 1 << 4);
    try std.testing.expectEqual(~@as(u32, 1 << 4), intc.read32(AonIntc.MASK_STATUS));
    try std.testing.expect(!intc.irqPending());
}

test "a DDC transfer on an empty socket ends in a no-ack, not a hang" {
    var ddc: HdmiI2c = .{};
    ddc.writeBsc(HdmiI2c.CHIP_ADDRESS, 0x50 << 1);
    ddc.writeBsc(HdmiI2c.CNT_REG, 8);
    ddc.writeBsc(HdmiI2c.CTL_REG, HdmiI2c.CTL_INT_EN);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);

    const status = ddc.readBsc(HdmiI2c.IIC_ENABLE);
    try std.testing.expect((status & HdmiI2c.IIC_EN_INTRP) != 0);
    try std.testing.expect((status & HdmiI2c.IIC_EN_NOACK) != 0);
    try std.testing.expect((status & HdmiI2c.IIC_EN_ENABLE) == 0);
    // The address and count the driver wrote read back as it left them.
    try std.testing.expectEqual(@as(u32, 0x50 << 1), ddc.readBsc(HdmiI2c.CHIP_ADDRESS));
    try std.testing.expectEqual(@as(u32, 8), ddc.readBsc(HdmiI2c.CNT_REG));

    // The driver clears the register afterwards, and waits for the interrupt bit to go away
    // before it starts the next transfer.
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, 0);
    try std.testing.expectEqual(@as(u32, 0), ddc.readBsc(HdmiI2c.IIC_ENABLE));
}

test "the firmware is told to let go of a DDC bus" {
    var ddc: HdmiI2c = .{};
    try std.testing.expect(!ddc.bscReleased());
    ddc.writeAuto(HdmiI2c.AUTO_CTRL0, HdmiI2c.AUTO_CTRL0_RELEASE_BSC);
    try std.testing.expect(ddc.bscReleased());
    try std.testing.expectEqual(HdmiI2c.AUTO_CTRL0_RELEASE_BSC, ddc.readAuto(HdmiI2c.AUTO_CTRL0));
}
