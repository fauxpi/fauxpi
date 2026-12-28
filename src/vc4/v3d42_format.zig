//! The formats a V3D 4.2 driver writes: the control-list packets, the shader and attribute
//! records, and the instruction encoding. Gathered here so that code compiled separately from
//! this module can write them.
//!
//! Zig puts a file in the module of whatever imported it by path, and these three import each
//! other and the page table that way, so they can only be handed out together. What needs them
//! is `integration/scene42.zig`, which runs on the simulated board and builds the frames the
//! Pi 4's GPU tests draw: it writes the packets and records the decoders behind this file read,
//! so the two sides of that test cannot drift apart on what a packet is called or how long it is.
//!
//! What this deliberately leaves out is the core itself -- `v3d42.zig` and everything that reads
//! memory on the core's behalf. A test's guest has no business with the model of the hardware it
//! is running on.

pub const qpu = @import("qpu42.zig");
pub const cl = @import("v3d42_cl.zig");
pub const shader = @import("v3d42_shader.zig");
