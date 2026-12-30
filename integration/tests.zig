//! The integration tests, by name (shared by the suites and their runner), and what each measures:
//! the bare-metal suite's (integration/baremetal) and the Linux one's (integration/linux).
//!
//! Besides timing workloads, the `v3d_*` feature tests and `kms_v3d_*`/`kms_planes` exercise
//! the VideoCore IV's features as its reference guide (the VideoCore IV 3D Architecture
//! Reference Guide) and Linux's vc4 driver define them, whether FauxPi has them or not. Each
//! reports checksums of what it drew, a value per feature, so a run on a Raspberry Pi (`--image`)
//! is the reference a FauxPi run is compared with:
//!
//! - Control lists: every record (`v3d_control`, `v3d_tile_lists`), branches and sub-lists,
//!   semaphores, extended lists, interrupts, binner overflow, performance counters.
//! - Modes: GL, NV and VG shader state; VG coordinate and inline primitives; compressed and
//!   clipped primitive lists in hand-written tile lists (`v3d_nv_vg`, `v3d_tile_lists`).
//! - Geometry and rasterization: every primitive mode and index size, attributes, point sizes and
//!   line widths, clipping, culling, depth tests, early Z, depth offset, flat shading, oversampling
//!   (`v3d_primitives`, `v3d_clipping`, `v3d_rasterizer`).
//! - Fragments and the tile buffer: shader depth, stencil, discards, the rasterizer's payload;
//!   every colour format and memory layout, general and full-resolution loads and stores, HDR,
//!   multisampling and decimation, double-buffering (`v3d_depth_stencil`, `v3d_tile_buffer`,
//!   `v3d_msaa*`).
//! - The TMU: every texture type, LT and raster formats, filters and mipmaps, wraps and border
//!   colour, cube maps, LOD bias, child images, flips, both units, general memory lookups
//!   (`v3d_tmu`).
//! - The QPU: every ALU operation, pack and unpack, conditions, branches, small immediates,
//!   rotation, the SFU, load immediates, special registers, threads, semaphores and the mutex
//!   (`v3d_qpu`); user programs with VPM DMA and access modes (`v3d_user_programs`).
//! - The HVS: every pixel format and order, tiling, flips, alpha modes, scaling, YUV, background
//!   (`hvs_features`; `kms_planes` through KMS).
//!
//! What they can't show: the HVS's composed output (on a Pi it goes to the display, so the HVS
//! tests measure composing, not pixels), and timing-dependent results (which QPU ran what).

/// What marks the guests' `Config` in a built kernel, so that the runner can find it there and
/// patch in which test to run. The two guests declare `magic` as exactly this many bytes, and the
/// runner skips exactly this many to reach the rest, so all three take it from here: a name of some
/// other length would otherwise leave the runner patching the fields one byte out.
pub const config_magic = "FAUXPI-TESTS-CFG";

pub const Test = struct {
    name: []const u8,
    /// What it measures, for the runner's listing.
    about: []const u8,
};

pub const all = [_]Test{
    .{ .name = "cpu_int", .about = "integer arithmetic in a tight loop (xorshift)" },
    .{ .name = "cpu_branch", .about = "branches and byte loads and stores (a sieve of Eratosthenes)" },
    .{ .name = "cpu_call", .about = "calls and returns (recursive Fibonacci)" },
    .{ .name = "cpu_float", .about = "VFP floating point (a Mandelbrot set)" },
    .{ .name = "cpu_memcpy", .about = "copying memory (8 MiB at a time)" },
    .{ .name = "dma_copy", .about = "the DMA engine copying memory (4 MiB at a time)" },
    .{ .name = "v3d_clear", .about = "V3D frames with no draws: the tiles cleared and stored" },
    .{ .name = "v3d_triangles", .about = "V3D: 20,000 small flat-coloured triangles a frame" },
    .{ .name = "v3d_fill", .about = "V3D: 32 full-screen depth-tested quads a frame" },
    .{ .name = "v3d_texture", .about = "V3D: 2,000 bilinear-textured quads a frame" },
    .{ .name = "v3d_blend", .about = "V3D: 500 translucent quads a frame, blended in the shader" },
    .{ .name = "v3d_draws", .about = "V3D: 1,000 draws of a quad each, a frame" },
    .{ .name = "v3d_lines", .about = "V3D: 10,000 lines 2 pixels wide a frame, some clipped" },
    .{ .name = "v3d_points", .about = "V3D: 10,000 points 1 to 16 pixels wide a frame, sized by the vertex shader" },
    .{ .name = "v3d_msaa", .about = "V3D: 20,000 small triangles a frame, 4x multisampled" },
    .{ .name = "v3d_msaa_blend", .about = "V3D: 500 translucent quads a frame, 4x multisampled, each sample blended" },
    .{ .name = "v3d_primitives", .about = "V3D features: every primitive mode, from arrays and 8 and 16-bit index lists; 8 attribute arrays with 32-bit strides; point sizes, line widths" },
    .{ .name = "v3d_clipping", .about = "V3D features: the near plane, guard band and Z clipping planes, with clipping on and off; viewport offsets and clip windows" },
    .{ .name = "v3d_rasterizer", .about = "V3D features: culling by facing, every depth test, depth updates, early Z, depth offset, flat shading, oversampling" },
    .{ .name = "v3d_depth_stencil", .about = "V3D features: depth written by shaders, the stencil test and ops, discards, the rasterizer's per-fragment data" },
    .{ .name = "v3d_nv_vg", .about = "V3D features: NV mode (pre-shaded vertices, point sizes, clip headers); VG mode (coordinate arrays, inline primitives and shader records, RHTs)" },
    .{ .name = "v3d_tile_lists", .about = "V3D features: rendering from hand-written tile lists: compressed primitive codings, relative branches, XY lists, clipped primitives, sub-lists" },
    .{ .name = "v3d_tile_buffer", .about = "V3D features: every colour format and memory layout; general and full-resolution stores and loads (colour, Z/stencil, VG mask); no-clear stores; HDR; double-buffering; 16x decimation; block sizes" },
    .{ .name = "v3d_control", .about = "V3D features: control list branches and sub-lists, semaphores, extended lists, interrupts, binner overflow (overspill), performance counters, registers" },
    .{ .name = "v3d_tmu", .about = "V3D features: every texture type, LT and raster formats, filters and mipmaps, wrap modes and border colour, cube maps, LOD bias, child images, flips, both TMUs, queued and general memory lookups" },
    .{ .name = "v3d_qpu", .about = "V3D features: the QPU instruction set in fragment shaders: every ALU op, unpacks and packs, conditions, branches, small immediates, rotation, SFU, load immediates, special registers, threads, semaphores, mutex" },
    .{ .name = "v3d_user_programs", .about = "V3D features: QPU user programs (GPGPU): VPM reservation, VDR/VDW DMA, VPM access modes, TMU lookups, mutex, semaphores, host interrupts, the request queue; 20 rounds of 12" },
    .{ .name = "v3d_stress_geometry", .about = "V3D stress: a 515,000-triangle mesh a frame, indexed, in perspective, depth-tested and culled" },
    .{ .name = "v3d_stress_frame", .about = "V3D stress: the largest frame, 2048x2048 4x multisampled, 200 overlapping quads writing each sample" },
    .{ .name = "v3d_stress_textures", .about = "V3D stress: 2048x2048 textures (12-level trilinear RGBA8888, ETC1), 4000 quads at random scales" },
    .{ .name = "v3d_stress_shaders", .about = "V3D stress: a fragment shader of thousands of instructions (loops, SFU) over the frame; 20 varyings from 6 arrays" },
    .{ .name = "v3d_stress_draws", .about = "V3D stress: 10,000 draws a frame, each changing configuration, clip window, flat shading and record" },
    .{ .name = "hvs_planes", .about = "the HVS composing 10 planes, moving, 60 times a second" },
    .{ .name = "hvs_features", .about = "HVS features: every pixel format, order and alpha expansion; T and SAND tiling; flips; alpha modes; every scaling mode; YUV 4:2:0/4:2:2/4:4:4; background fill; 100 planes" },
};

pub const linux = [_]Test{
    .{ .name = "linux_boot", .about = "Linux booting to init, and vc4 to /dev/dri/card0" },
    .{ .name = "linux_syscalls", .about = "system calls (200,000 getppid)" },
    .{ .name = "linux_pagefault", .about = "page faults (fresh memory touched a page at a time)" },
    .{ .name = "linux_network", .about = "Ethernet round trips (UDP to the virtual network's gateway); needs a board with a socket" },
    .{ .name = "kms_flip", .about = "KMS page flips, each waited for (vblank-paced)" },
    .{ .name = "kms_triangles", .about = "vc4 (SUBMIT_CL): 20,000 small triangles a frame, shown by page flips" },
    .{ .name = "kms_fill", .about = "vc4: 32 full-screen depth-tested quads a frame" },
    .{ .name = "kms_texture", .about = "vc4: 2,000 bilinear-textured quads a frame" },
    .{ .name = "kms_blend", .about = "vc4: 500 translucent quads a frame, blended in the shader" },
    .{ .name = "kms_draws", .about = "vc4: 1,000 draws of a quad each, a frame" },
    .{ .name = "kms_lines", .about = "vc4: 10,000 lines 2 pixels wide a frame, some clipped" },
    .{ .name = "kms_points", .about = "vc4: 10,000 points 1 to 16 pixels wide a frame, sized by the vertex shader" },
    .{ .name = "kms_msaa", .about = "vc4: 20,000 small triangles a frame, 4x multisampled" },
    .{ .name = "kms_msaa_blend", .about = "vc4: 500 translucent quads a frame, 4x multisampled, each sample blended" },
    .{ .name = "kms_v3d_pipeline", .about = "vc4 features: primitive modes, 8/16-bit index buffers, point sizes, line widths, culling, depth tests, depth offset, flat shading, viewports; depth, stencil, discard in shaders" },
    .{ .name = "kms_v3d_textures", .about = "vc4 features: every texture type the kernel takes, wrap modes, mipmaps and filters" },
    .{ .name = "kms_v3d_qpu", .about = "vc4 features: the QPU instruction groups the kernel's shader validator accepts" },
    .{ .name = "kms_v3d_surfaces", .about = "vc4 features: colour formats and layouts, depth/stencil written and read, multisampled full-resolution writes and reads, clear values, partial frames" },
    .{ .name = "kms_v3d_stress", .about = "vc4 stress: a 260,000-triangle mesh 4 times a frame, 4000 draws each with its own record, a 2048x2048 multisampled frame" },
    .{ .name = "kms_planes", .about = "KMS/HVS features: overlay planes in every pixel format, linear, T-tiled and SAND128; scaled, reflected, rotated, alpha, blend modes; all overlays at once" },
    .{ .name = "linux_sd_card", .about = "the card the board booted from, read through its own controller: the first sector, the partition the firmware read, and a run of it several blocks at a time" },
    .{ .name = "linux_temperature", .about = "the temperature the board reports, through whichever of the two sensors its own chip has" },
};

/// What a Pi 4 runs of that suite. A Pi 4's graphics are a VideoCore VI: a different 3D core
/// behind a different driver, so none of the `kms_*` tests are here -- those go through vc4,
/// which on that board drives the display and leaves the drawing to v3d. `linux_boot` opens the
/// card a VideoCore IV's driver makes, so that is not here either: a 64-bit board measures the
/// boot itself instead, and a Pi 4 what its own two drivers make of the hardware under them.
pub const linux64 = [_]Test{
    .{ .name = "linux_boot64", .about = "Linux booting to init on a 64-bit board (cores behind the GIC)" },
    .{ .name = "linux_v3d", .about = "the kernel's v3d driver probing a VideoCore VI, and the identity its two register blocks give back; needs a board with one" },
    .{ .name = "linux_vc4", .about = "the kernel's vc4 driver on a VideoCore VI: its outputs, which socket a monitor is in, and the modes read from that monitor's EDID; needs a board with one" },
    .{ .name = "linux_v3d_submit", .about = "a job submitted to a VideoCore VI's 3D core through the kernel's v3d driver, and the wait for the core to say it has finished it; needs a board with one" },
    .{ .name = "linux_v3d_draw", .about = "a frame built in the guest's own memory and drawn by a VideoCore VI: a shader record, three shaders, an attribute array and both control lists, submitted through the kernel's v3d driver and read back pixel by pixel; needs a board with one" },
    .{ .name = "v3d42_qpu", .about = "V3D 4.2 features: the QPU instruction set in fragment shaders run on the core itself: integer arithmetic, shifts and the signed and unsigned limits, relative and absolute branches with their delay slots, and the texture unit's atomics; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_tmu", .about = "V3D 4.2 features: the texture unit read through the core: the nearest texel and a blend of four, the wrap modes, and the two records written at the chip's own bit offsets; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_fixed", .about = "V3D 4.2 features: blending, the write mask, the depth and stencil tests, and points, lines and a triangle strip; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_frame", .about = "V3D 4.2 features: the clip window, which a draw may not write outside, and a multisampled frame, whose tiles are half as wide and whose store folds four samples into each pixel; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_texture", .about = "V3D 4.2 features: an ASTC texture read through the core, whose block says for itself how its pixels are arranged: the block shapes a format number names, and where the block next door sits; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_etc1", .about = "V3D 4.2 features: a compressed picture the size a shell's background is, read through the core with the filters blended -- wide enough to be kept in full UIF rather than the ublinear arrangement a few texels get, which is the arrangement a real shell's pictures arrive in; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_compute", .about = "V3D 4.2 features: a compute job through the dispatcher, which no frame goes near: the seven registers that are the whole of it, and each invocation being told which work group it is; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_tile_list", .about = "V3D 4.2 features: a frame whose per-tile work sits in a generic tile list the render list runs for each tile of each supertile, with a load of the tile buffer inside it; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_indexed", .about = "V3D 4.2 features: a draw that names its vertices through an index buffer rather than counting through the array: both index widths and an offset into the buffer; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_raster", .about = "V3D 4.2 features: the depth offset, wireframe triangles, and a render list that reaches its stores through a branch into a sub-list; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_lines", .about = "V3D 4.2 features: which direction a line's width is measured along, across the shallower axis or square to the line; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_formats", .about = "V3D 4.2 features: storing a frame in a colour format narrower than four bytes a pixel, which a sixteen-bit display mode and a single-channel target both ask for; needs a board with a VideoCore VI" },
    .{ .name = "v3d42_wide", .about = "V3D 4.2 features: storing a frame in a colour format with more than eight bits of a channel, which is what a float render target is for; needs a board with a VideoCore VI" },
    .{ .name = "linux_kms64", .about = "a modeset on a VideoCore VI: a dumb buffer shown on the socket a monitor is in, which is what puts a picture up; needs a board with one" },
    .{ .name = "linux_syscalls", .about = "system calls (200,000 getppid)" },
    .{ .name = "linux_pagefault", .about = "page faults (fresh memory touched a page at a time)" },
    .{ .name = "linux_network", .about = "Ethernet round trips (UDP to the virtual network's gateway), over GENET, the Ethernet in a Pi 4's own chip" },
    .{ .name = "linux_sd_card", .about = "the card the board booted from, read through its own controller: the first sector, the partition the firmware read, and a run of it several blocks at a time" },
    .{ .name = "linux_temperature", .about = "the temperature the board reports, through the AVS monitor, which is where a Pi 4's sensor is" },
    .{ .name = "linux_usb_input", .about = "a key press read from a USB keyboard, over the PCI Express link and the xHCI behind it; needs a board whose USB is there" },
};
