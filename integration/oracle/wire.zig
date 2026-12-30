//! Which Ethernet the oracle talks to. Everything above this file -- the IPv4, UDP and DHCP in
//! `net.zig`, and the report in `boot.zig` -- works in frames and does not care what carries them,
//! so moving the oracle to another board means writing one of these and changing the import here.
//!
//! A Pi 4 is the easy board and is what this currently points at. Its MAC is in the chip itself,
//! on its own bus, with its descriptors in the controller: `genet.zig` is about 180 lines.
//!
//! A Pi 3 is a different proposition, and the reason this seam exists rather than the Pi 4's
//! registers being used directly. Its Ethernet is a LAN78xx hanging off the USB controller, so
//! there is no MAC to write to at all: a frame goes out as a USB bulk transfer, which means a
//! DWC2 host-controller driver, enumeration, endpoints and transfer descriptors before the first
//! byte moves. That is a far larger job than the whole of the rest of this image, and it is worth
//! knowing two things before starting it:
//!
//!   - FauxPi models both halves already, in `src/usb/dwc2.zig` and `src/devices/lan78xx.zig`, so
//!     the work can be done and tested here before the board is touched.
//!   - It may not be worth doing. The oracle's purpose is to read the GPU's registers and say what
//!     it saw, and on a Pi 3 the answer can come back on the SD card instead -- the image writes
//!     its report to a file and the card is read in a machine afterwards. That tests the same
//!     registers and needs no USB stack, at the price of not being able to watch it live.
//!
//! So the Pi 3 path is deliberately not stubbed out here. A stub would compile and silently send
//! nothing, which is the failure this whole image exists to avoid.

const genet = @import("genet.zig");

/// The address the oracle sends from. A locally administered one would be more correct, but a
/// Raspberry Pi's own prefix is what a network expects to see from a board like this.
pub const mac = genet.mac;

pub fn init() void {
    genet.init();
}

pub fn send(frame: []const u8) void {
    genet.send(frame);
}

pub fn recv(out: []u8) ?[]u8 {
    return genet.recv(out);
}
