//! Which board this image is built for, and the few addresses that differ between them.
//!
//! The two Pis the oracle runs on put their peripherals in different places and carry different
//! GPUs, so one image cannot serve both: `zig build` produces one per board. Everything that
//! differs is here, and the rest of the oracle reads it from this file rather than knowing which
//! board it is on.
//!
//! The GPU difference is the substantive one and worth stating plainly. A Pi 4's VideoCore VI is
//! V3D 4.2 with its own hub; a Pi 3's VideoCore IV is V3D 2.1 and has no hub at all. So the two
//! oracles do not read the same registers and are not checking the same emulation -- which is the
//! point of having both.

const options = @import("board_options");

/// Which commit this image was built from: seven hex digits of it, then `d` if the tree was
/// dirty. Drawn on the screen so that a card in a board can be told from the card before it,
/// which is otherwise a thing nobody can check from across a room.
pub const stamp: u32 = options.stamp;

pub const Which = enum { pi4, pi3 };

pub const which: Which = if (options.pi4) .pi4 else .pi3;

/// What the ARM sees where the VideoCore bus has 0x7e000000.
pub const periph: u32 = switch (which) {
    .pi4 => 0xfe00_0000,
    .pi3 => 0x3f00_0000,
};

pub const uart: u32 = periph + 0x20_1000;

/// What the board calls itself when it announces where it is. Short, and the same word the build
/// uses, so that a beacon on the wire names the image that is running.
pub const name = switch (which) {
    .pi4 => "pi4",
    .pi3 => "pi3",
};
