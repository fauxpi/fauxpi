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
//! The Pi 3 path is now written, in `dwc2.zig`, and it is the larger half of this image by some
//! margin. Which is the answer to the question the earlier version of this note left open: the
//! report comes back over the wire on both boards, so the GPU can be read on hardware and watched
//! while it happens, rather than read off a card afterwards.

const board = @import("board.zig");

/// A Pi 4 has its MAC in the chip; a Pi 3 reaches one over USB. Both answer the same three calls,
/// so nothing above here changes between the two boards.
const link = switch (board.which) {
    .pi4 => @import("genet.zig"),
    .pi3 => @import("dwc2.zig"),
};

/// The address the oracle sends from. A locally administered one would be more correct, but a
/// Raspberry Pi's own prefix is what a network expects to see from a board like this.
pub const mac = link.mac;

/// How many times to ask this link for a frame before giving up. It belongs to the link because
/// the cost of asking differs by three orders of magnitude between the two boards.
pub const recv_limit = link.recv_limit;

/// Whether the link came up at all. GENET needs nothing but its own registers; USB has a bus to
/// walk first and can fail partway, so this answer is not always yes.
pub fn init() bool {
    return link.init();
}

/// Brings the link up to date with whatever the wire is doing now, and says whether there is one.
/// Called on every beacon tick rather than once at start-up, because a cable plugged in after the
/// board booted has to start working on its own: there is no keyboard here to prompt a retry.
pub fn relink() bool {
    return link.relink();
}

/// Draws what this link has to say about itself. Each board reports its own registers, because
/// the two have nothing in common below this file: there is no shared set of facts to report.
pub fn diagnose() void {
    link.diagnose();
}

pub fn send(frame: []const u8) void {
    link.send(frame);
}

pub fn recv(out: []u8) ?[]u8 {
    return link.recv(out);
}
