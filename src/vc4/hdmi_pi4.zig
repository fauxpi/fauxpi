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
const i2c_mod = @import("../bcm283x/i2c.zig");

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
    /// What a monitor in this socket answers with at address 0x50. The same 256 bytes the
    /// VideoCore IV's DDC offers, so that both generations describe the same screen.
    edid: [256]u8 = @splat(0),
    /// Whether there is a monitor on the bus at all. An empty socket acknowledges nothing.
    has_edid: bool = false,
    /// Where the last write left the read pointer. A monitor's EDID is read by writing the
    /// byte offset wanted and then reading from there, and the pointer carries on across the
    /// several transfers a 128-byte block takes.
    edid_offset: u8 = 0,

    pub fn init(has_edid: bool, width: u16, height: u16) HdmiI2c {
        return .{
            .has_edid = has_edid,
            .edid = i2c_mod.BscController.buildHdmiEdid(width, height),
        };
    }

    pub fn readBsc(self: *const HdmiI2c, offset: u32) u32 {
        return self.bsc[offset / 4];
    }

    pub fn writeBsc(self: *HdmiI2c, offset: u32, val: u32) void {
        if (offset == IIC_ENABLE and (val & IIC_EN_ENABLE) != 0) {
            // Starting a transfer finishes it, nothing here taking any time over it: the enable
            // bit falls and the interrupt bit says the controller has stopped. Merely storing
            // the write would leave the driver polling for that bit until its hundred
            // milliseconds ran out, and reporting a controller that had hung.
            self.runTransfer();
            const acked = self.answers();
            self.bsc[offset / 4] = (val & ~IIC_EN_ENABLE) | IIC_EN_INTRP |
                (if (acked) @as(u32, 0) else IIC_EN_NOACK);
            return;
        }
        self.bsc[offset / 4] = val;
    }

    /// Whether anything on the bus answers to the address the driver put in `CHIP_ADDRESS`. A
    /// monitor answers at 0x50 for its EDID and at 0x30 for the segment pointer an EDID longer
    /// than two blocks needs; an empty socket answers nowhere.
    fn answers(self: *const HdmiI2c) bool {
        const target: u8 = @truncate(self.bsc[CHIP_ADDRESS / 4] >> 1);
        return self.has_edid and (target == 0x50 or target == 0x30);
    }

    /// Moves the bytes of a transfer the moment it is started.
    fn runTransfer(self: *HdmiI2c) void {
        if (!self.answers()) return;
        const reading = (self.bsc[CHIP_ADDRESS / 4] & 1) != 0;
        const len = @min(self.bsc[CNT_REG / 4] & 0x3f, 4 * 8);
        if (reading) {
            // The bytes come back packed four to a word, least significant first, which is how
            // the driver unpacks them.
            var i: u32 = 0;
            while (i < len) : (i += 1) {
                if (i % 4 == 0) self.bsc[DATA_OUT / 4 + i / 4] = 0;
                self.bsc[DATA_OUT / 4 + i / 4] |=
                    @as(u32, self.edid[self.edid_offset]) << @intCast((i % 4) * 8);
                self.edid_offset +%= 1;
            }
        } else if (len >= 1) {
            // A write to a monitor is the byte offset to read from next.
            self.edid_offset = @truncate(self.bsc[DATA_IN / 4]);
        }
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

/// One socket's HDMI transmitter (`brcm,bcm2711-hdmi0` and `-hdmi1`): the nine windows the
/// kernel's `vc4_hdmi` driver maps, scattered across four pages rather than gathered into one.
///
/// A BCM2711 splits a transmitter up far more than the VideoCore IV's single block in `hdmi.zig`
/// does. `hdmi` holds the state machine, the video timings and the hotplug bit; `dvp` the clock
/// stop and the VEC crossbar; `phy` the transmitter's analogue side, its PLL and its lane
/// mapping; `rm` the rate manager; `packet` the RAM the infoframes are written into and
/// `metadata` the HDR ones; `csc` the colour-space converter, which sits with the *other*
/// socket's rather than with its own; and `cec` the consumer-electronics-control registers.
/// A tenth window, `hd`, holds the audio interface and the video enable, and is the one piece
/// the two sockets share -- which is why the driver maps it by hand rather than claiming it.
///
/// What is here is enough for the driver to bind and for a connector to report an empty socket.
/// Every register keeps what was written to it; the hotplug bit is the one that answers for
/// itself, and it says nothing is plugged in, because no EDID is modelled for a monitor to
/// offer. Setting a mode would go a good deal further than this.
pub const HdmiTx = struct {
    pub const HDMI_BASE: u32 = 0x20f00700;
    pub const HDMI_SIZE: u32 = 0x300;
    pub const DVP_BASE: u32 = 0x20f00300;
    pub const DVP_SIZE: u32 = 0x200;
    pub const PHY_BASE: u32 = 0x20f00f00;
    pub const PHY_SIZE: u32 = 0x80;
    pub const RM_BASE: u32 = 0x20f00f80;
    pub const RM_SIZE: u32 = 0x80;
    pub const PACKET_BASE: u32 = 0x20f01b00;
    pub const PACKET_SIZE: u32 = 0x200;
    pub const METADATA_BASE: u32 = 0x20f01f00;
    pub const METADATA_SIZE: u32 = 0x400;
    pub const CSC_BASE: u32 = 0x20f00200;
    pub const CSC_SIZE: u32 = 0x80;
    pub const CEC_BASE: u32 = 0x20f04300;
    pub const CEC_SIZE: u32 = 0x100;

    /// How far socket 1's windows are from socket 0's.
    pub const SOCKET_STRIDE: u32 = 0x5000;
    /// All but the colour-space converter, that is, whose two instances are neighbours.
    pub const CSC_STRIDE: u32 = 0x80;

    /// `hdmi`: whether a monitor is pulling the hotplug line up. The connector's detect reads
    /// this and nothing else, so it is what decides whether the socket looks empty.
    pub const HOTPLUG: u32 = 0x1a8;
    /// `hdmi`: bit 0 of it.
    pub const HOTPLUG_CONNECTED: u32 = 1 << 0;

    /// `hdmi`: the transmitter's state machine. The driver puts it into HDMI mode and then
    /// waits a whole second for the hardware to say it has come up.
    pub const SCHEDULER_CONTROL: u32 = 0x0e0;
    /// `hdmi`: what the driver asks for.
    pub const SCHEDULER_MODE_HDMI: u32 = 1 << 0;
    /// `hdmi`: what it waits to read back.
    pub const SCHEDULER_HDMI_ACTIVE: u32 = 1 << 1;

    /// `hdmi`: the pixel FIFO. Asking it to recentre is answered by a done bit a millisecond
    /// later, and the driver warns once if that never arrives.
    pub const FIFO_CTL: u32 = 0x074;
    /// `hdmi`: what the driver asks for.
    pub const FIFO_CTL_RECENTER: u32 = 1 << 6;
    /// `hdmi`: what it waits to read back.
    pub const FIFO_CTL_RECENTER_DONE: u32 = 1 << 14;

    /// `hdmi`: which infoframes the transmitter has been told to send, a bit each.
    pub const RAM_PACKET_CONFIG: u32 = 0x0bc;
    /// `hdmi`: which it is sending. The driver waits a tenth of a second for this to follow
    /// the config, both when it turns an infoframe off and when it turns one back on, for
    /// every infoframe of every modeset -- which is where most of a timing-out modeset goes.
    pub const RAM_PACKET_STATUS: u32 = 0x0c4;
    /// `hdmi`: the packet ids, which are the low half; bit 16 enables the lot.
    pub const RAM_PACKET_ID_MASK: u32 = 0xffff;

    const Window = struct { base: u32, size: u32, at: u32 };

    /// Each socket's windows and where each one's words live in `regs`.
    const WINDOWS: [2][8]Window = blk: {
        const shape = [_]struct { base: u32, size: u32, stride: u32 }{
            .{ .base = HDMI_BASE, .size = HDMI_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = DVP_BASE, .size = DVP_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = PHY_BASE, .size = PHY_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = RM_BASE, .size = RM_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = PACKET_BASE, .size = PACKET_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = METADATA_BASE, .size = METADATA_SIZE, .stride = SOCKET_STRIDE },
            .{ .base = CSC_BASE, .size = CSC_SIZE, .stride = CSC_STRIDE },
            .{ .base = CEC_BASE, .size = CEC_SIZE, .stride = SOCKET_STRIDE },
        };
        var out: [2][8]Window = undefined;
        for (0..2) |socket| {
            var at: u32 = 0;
            for (shape, 0..) |w, i| {
                out[socket][i] = .{
                    .base = w.base + if (socket == 0) 0 else w.stride,
                    .size = w.size,
                    .at = at,
                };
                at += w.size / 4;
            }
        }
        break :blk out;
    };

    const REG_WORDS: u32 = blk: {
        var n: u32 = 0;
        for (WINDOWS[0]) |w| n += w.size / 4;
        break :blk n;
    };

    regs: [REG_WORDS]u32 = @splat(0),
    /// Which of the board's two sockets this is, which is what places its windows.
    socket: u1,
    /// Whether anything is plugged into it.
    connected: bool = false,

    /// Where `addr` lands in this socket's registers, or null if it is in one of the pages but
    /// not in a window of this socket's.
    pub fn wordFor(self: *const HdmiTx, addr: u32) ?u32 {
        for (WINDOWS[self.socket]) |w| {
            const off = addr -% w.base;
            if (off < w.size) return w.at + off / 4;
        }
        return null;
    }

    pub fn read32(self: *const HdmiTx, word: u32) u32 {
        // The `hdmi` window is the first of them, so its registers are at their own offsets.
        return switch (word) {
            HOTPLUG / 4 => if (self.connected) HOTPLUG_CONNECTED else 0,
            // An infoframe the transmitter has been told to send is one it is sending: with
            // no real frame timing there is nothing for it to wait for.
            RAM_PACKET_STATUS / 4 => self.regs[RAM_PACKET_CONFIG / 4] & RAM_PACKET_ID_MASK,
            else => self.regs[word],
        };
    }

    pub fn write32(self: *HdmiTx, word: u32, val: u32) void {
        self.regs[word] = switch (word) {
            // The state machine comes up with the mode bit and goes down with it. Real
            // hardware takes a frame or two over this, which is why the driver waits at all.
            SCHEDULER_CONTROL / 4 => if (val & SCHEDULER_MODE_HDMI != 0)
                val | SCHEDULER_HDMI_ACTIVE
            else
                val & ~SCHEDULER_HDMI_ACTIVE,
            // Recentring a FIFO that holds nothing is finished by the time the write lands.
            FIFO_CTL / 4 => if (val & FIFO_CTL_RECENTER != 0)
                val | FIFO_CTL_RECENTER_DONE
            else
                val & ~FIFO_CTL_RECENTER_DONE,
            else => val,
        };
    }
};

/// The `hd` window at `0x7ef20000`, the one both sockets share: the audio interface the MAI DMA
/// feeds, the frame counter, and the video enable the driver reads on bind to find out whether
/// the firmware left a picture running. Nothing here has left one, so it reads back disabled.
pub const HdmiHd = struct {
    pub const BASE_ADDR: u32 = 0x20f20000;
    pub const SIZE: u32 = 0x100;

    pub const DVP_CTL: u32 = 0x00;
    pub const MAI_CTL: u32 = 0x10;
    pub const VID_CTL: u32 = 0x44;
    pub const FRAME_COUNT: u32 = 0x60;

    /// `VID_CTL`: scanout is running. The driver takes a set bit on bind to mean the firmware
    /// has a display up that it must take over rather than start from nothing.
    pub const VID_CTL_ENABLE: u32 = 1 << 31;

    regs: [SIZE / 4]u32 = @splat(0),

    pub fn read32(self: *const HdmiHd, offset: u32) u32 {
        return self.regs[offset / 4];
    }

    pub fn write32(self: *HdmiHd, offset: u32, val: u32) void {
        self.regs[offset / 4] = val;
    }
};

test "a socket with nothing in it says so, and the two sockets are different windows" {
    var hdmi0: HdmiTx = .{ .socket = 0 };
    var hdmi1: HdmiTx = .{ .socket = 1 };

    // Socket 0's hotplug bit is in its own `hdmi` window at 0x7ef008a8, socket 1's 0x5000 on.
    const hp0 = hdmi0.wordFor(HdmiTx.HDMI_BASE + HdmiTx.HOTPLUG).?;
    const hp1 = hdmi1.wordFor(HdmiTx.HDMI_BASE + HdmiTx.SOCKET_STRIDE + HdmiTx.HOTPLUG).?;
    try std.testing.expectEqual(@as(u32, 0), hdmi0.read32(hp0));
    hdmi0.connected = true;
    try std.testing.expectEqual(HdmiTx.HOTPLUG_CONNECTED, hdmi0.read32(hp0));
    try std.testing.expectEqual(@as(u32, 0), hdmi1.read32(hp1));

    // Neither socket answers for the other's windows, the shared converters aside.
    try std.testing.expect(hdmi0.wordFor(HdmiTx.HDMI_BASE + HdmiTx.SOCKET_STRIDE) == null);
    try std.testing.expect(hdmi1.wordFor(HdmiTx.HDMI_BASE) == null);
    try std.testing.expect(hdmi0.wordFor(HdmiTx.CSC_BASE) != null);
    try std.testing.expect(hdmi1.wordFor(HdmiTx.CSC_BASE + HdmiTx.CSC_STRIDE) != null);
    try std.testing.expect(hdmi0.wordFor(HdmiTx.CSC_BASE + HdmiTx.CSC_STRIDE) == null);

    // A phy register is its own word, and keeps what the driver puts in it.
    const phy = hdmi0.wordFor(HdmiTx.PHY_BASE + 0x1c).?;
    hdmi0.write32(phy, 0xdeadbeef);
    try std.testing.expectEqual(@as(u32, 0xdeadbeef), hdmi0.read32(phy));
    try std.testing.expectEqual(HdmiTx.HOTPLUG_CONNECTED, hdmi0.read32(hp0));
}

test "the shared window says the firmware left no picture running" {
    var hd: HdmiHd = .{};
    try std.testing.expectEqual(@as(u32, 0), hd.read32(HdmiHd.VID_CTL) & HdmiHd.VID_CTL_ENABLE);
    hd.write32(HdmiHd.MAI_CTL, 0x1234);
    try std.testing.expectEqual(@as(u32, 0x1234), hd.read32(HdmiHd.MAI_CTL));
    try std.testing.expectEqual(@as(u32, 0), hd.read32(HdmiHd.FRAME_COUNT));
}

test "a monitor in the socket answers for its EDID over the DDC bus" {
    var ddc = HdmiI2c.init(true, 1280, 720);

    // What the kernel does: write the offset wanted, then read from there. A 128-byte block
    // takes four transfers of 32 bytes, and the pointer carries on between them.
    ddc.writeBsc(HdmiI2c.CHIP_ADDRESS, 0x50 << 1);
    ddc.writeBsc(HdmiI2c.CNT_REG, 1);
    ddc.writeBsc(HdmiI2c.DATA_IN, 0);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);
    try std.testing.expectEqual(@as(u32, 0), ddc.readBsc(HdmiI2c.IIC_ENABLE) & HdmiI2c.IIC_EN_NOACK);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, 0);

    ddc.writeBsc(HdmiI2c.CHIP_ADDRESS, (0x50 << 1) | 1);
    ddc.writeBsc(HdmiI2c.CNT_REG, 32);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);
    try std.testing.expectEqual(@as(u32, 0), ddc.readBsc(HdmiI2c.IIC_ENABLE) & HdmiI2c.IIC_EN_NOACK);

    // The first eight bytes of any EDID are 00 FF FF FF FF FF FF 00, packed four to a word
    // least significant byte first.
    try std.testing.expectEqual(@as(u32, 0xffff_ff00), ddc.readBsc(HdmiI2c.DATA_OUT));
    try std.testing.expectEqual(@as(u32, 0x00ff_ffff), ddc.readBsc(HdmiI2c.DATA_OUT + 4));

    // The next transfer carries on from byte 32, not from the start again.
    try std.testing.expectEqual(@as(u8, 32), ddc.edid_offset);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, 0);

    // And a fresh offset moves the pointer: the kernel reads the second block this way, which
    // is a different four bytes from the header it would see if the offset went nowhere.
    ddc.writeBsc(HdmiI2c.CHIP_ADDRESS, 0x50 << 1);
    ddc.writeBsc(HdmiI2c.CNT_REG, 1);
    ddc.writeBsc(HdmiI2c.DATA_IN, 0x80);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, 0);
    ddc.writeBsc(HdmiI2c.CHIP_ADDRESS, (0x50 << 1) | 1);
    ddc.writeBsc(HdmiI2c.CNT_REG, 4);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);
    const second = std.mem.readInt(u32, ddc.edid[0x80..0x84], .little);
    try std.testing.expect(second != 0xffff_ff00);
    try std.testing.expectEqual(second, ddc.readBsc(HdmiI2c.DATA_OUT));
    try std.testing.expectEqual(@as(u8, 0x84), ddc.edid_offset);
    ddc.writeBsc(HdmiI2c.IIC_ENABLE, 0);

    // A socket with nothing in it acknowledges neither address.
    var empty: HdmiI2c = .{};
    empty.writeBsc(HdmiI2c.CHIP_ADDRESS, (0x50 << 1) | 1);
    empty.writeBsc(HdmiI2c.CNT_REG, 32);
    empty.writeBsc(HdmiI2c.IIC_ENABLE, HdmiI2c.IIC_EN_ENABLE);
    try std.testing.expect((empty.readBsc(HdmiI2c.IIC_ENABLE) & HdmiI2c.IIC_EN_NOACK) != 0);
    try std.testing.expectEqual(@as(u32, 0), empty.readBsc(HdmiI2c.DATA_OUT));
}

test "the transmitter answers the three waits a modeset makes" {
    var tx: HdmiTx = .{ .socket = 0 };
    const sched = tx.wordFor(HdmiTx.HDMI_BASE + HdmiTx.SCHEDULER_CONTROL).?;
    const fifo = tx.wordFor(HdmiTx.HDMI_BASE + HdmiTx.FIFO_CTL).?;
    const cfg = tx.wordFor(HdmiTx.HDMI_BASE + HdmiTx.RAM_PACKET_CONFIG).?;
    const status = tx.wordFor(HdmiTx.HDMI_BASE + HdmiTx.RAM_PACKET_STATUS).?;

    // In HDMI mode the state machine reports itself up, and out of it, down -- the driver
    // waits a second on each, and warns if it reads the wrong one.
    tx.write32(sched, HdmiTx.SCHEDULER_MODE_HDMI);
    try std.testing.expect(tx.read32(sched) & HdmiTx.SCHEDULER_HDMI_ACTIVE != 0);
    tx.write32(sched, 0);
    try std.testing.expectEqual(@as(u32, 0), tx.read32(sched) & HdmiTx.SCHEDULER_HDMI_ACTIVE);

    // The FIFO answers a recentre with its done bit, keeping the drift bits it was given.
    tx.write32(fifo, 0x21 | HdmiTx.FIFO_CTL_RECENTER);
    try std.testing.expect(tx.read32(fifo) & HdmiTx.FIFO_CTL_RECENTER_DONE != 0);
    try std.testing.expectEqual(@as(u32, 0x21), tx.read32(fifo) & 0xff & ~HdmiTx.FIFO_CTL_RECENTER);
    tx.write32(fifo, 0x21);
    try std.testing.expectEqual(@as(u32, 0), tx.read32(fifo) & HdmiTx.FIFO_CTL_RECENTER_DONE);

    // Infoframes: the status follows the config both ways, which is what the driver polls for
    // a tenth of a second apiece. Bit 16 enables the lot and is not a packet id.
    tx.write32(cfg, (1 << 2) | (1 << 5) | (1 << 16));
    try std.testing.expectEqual(@as(u32, (1 << 2) | (1 << 5)), tx.read32(status));
    tx.write32(cfg, (1 << 5) | (1 << 16));
    try std.testing.expectEqual(@as(u32, 1 << 5), tx.read32(status));
    tx.write32(cfg, 0);
    try std.testing.expectEqual(@as(u32, 0), tx.read32(status));
}
