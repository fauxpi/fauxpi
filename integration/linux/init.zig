//! FauxPi's Linux tests: init (PID 1) for a minimal Raspberry Pi kernel on the Pi Zero
//! (integration/linux/armv6.config), run from an initramfs. It times the boot, system calls and
//! page faults, then draws the GPU tests' scenes (integration/scene.zig) through the vc4 DRM
//! driver: the
//! kernel validates each frame's binning control list and shaders (SUBMIT_CL) and writes the
//! rendering list, and KMS shows the frames by page flips. It prints, on the console:
//!
//!     TEST-BEGIN <test>
//!     TEST-END <test> guest_us=<µs> <name>=<value> ...
//!
//! then `TEST-DONE`, and restarts the board (through the watchdog), which ends FauxPi's run.
//! What runs is chosen by patching `config` in this binary (found by its magic), as in the
//! bare-metal suite.

const std = @import("std");
const linux = std.os.linux;
const scene = @import("scene");
const scene42 = @import("scene42");
const integration_tests = @import("integration_tests");
const features = @import("features.zig");

/// What to run: patched in by the runner (as integration/baremetal/main.zig's).
const Config = extern struct {
    magic: [integration_tests.config_magic.len]u8 = integration_tests.config_magic.*,
    test_name: [32]u8 = padded("all"),
    scale: u32 = 100,
    width: u32 = 1280,
    height: u32 = 720,
    reserved: [9]u32 = @splat(0),
};

fn padded(comptime name: []const u8) [32]u8 {
    var out: [32]u8 = @splat(0);
    @memcpy(out[0..name.len], name);
    return out;
}

export const config: Config = .{};

/// The config as patched: a volatile word at a time (a volatile read of the whole struct is
/// copied from the compiler's own copy).
fn readConfig() Config {
    var c: Config = undefined;
    const src: [*]const volatile u32 = @ptrCast(&config);
    const dst: [*]u32 = @ptrCast(&c);
    for (0..@sizeOf(Config) / 4) |i| dst[i] = src[i];
    return c;
}

pub fn print(comptime fmt: []const u8, args: anytype) void {
    var buf: [512]u8 = undefined;
    const s = std.fmt.bufPrint(&buf, fmt, args) catch buf[0..];
    _ = linux.write(1, s.ptr, s.len);
}

pub fn fail(comptime fmt: []const u8, args: anytype) noreturn {
    print("TEST-ERROR " ++ fmt ++ "\n", args);
    finish();
}

/// Ends the run: the board restarts (FauxPi stops).
fn finish() noreturn {
    print("TEST-DONE\n", .{});
    _ = linux.reboot(.MAGIC1, .MAGIC2, .RESTART, null);
    while (true) _ = linux.pause();
}

fn clockUs(clock: linux.clockid_t) u64 {
    var ts: linux.timespec = undefined;
    _ = linux.clock_gettime(clock, &ts);
    return @as(u64, @intCast(ts.sec)) * 1_000_000 + @as(u64, @intCast(ts.nsec)) / 1000;
}

pub fn now() u64 {
    return clockUs(.MONOTONIC);
}

pub fn main() noreturn {
    const boot_us = clockUs(.BOOTTIME);
    // /dev is devtmpfs (the console was opened from the initramfs's own /dev/console).
    _ = linux.mount("devtmpfs", "/dev", "devtmpfs", 0, 0);
    _ = linux.mount("proc", "/proc", "proc", 0, 0);
    // What a driver says about itself is in sysfs, and nothing else here reaches it: a test that
    // reads a device's own reading of something reads it there.
    _ = linux.mount("sysfs", "/sys", "sysfs", 0, 0);

    const cfg = readConfig();
    const name = std.mem.sliceTo(&cfg.test_name, 0);
    const p: Params = .{ .scale = std.math.clamp(cfg.scale, 1, 10000), .width = cfg.width, .height = cfg.height, .boot_us = boot_us };
    print("TEST-START tests={s} scale={d} size={d}x{d}\n", .{ name, p.scale, p.width, p.height });
    var ran: usize = 0;
    for (tests) |t| {
        if (!std.mem.eql(u8, name, "all") and !std.mem.eql(u8, name, t.name)) continue;
        print("TEST-BEGIN {s}\n", .{t.name});
        const start = now();
        var result: Result = .{};
        t.run(p, &result);
        const us = now() - start;
        print("TEST-END {s} guest_us={d}", .{ t.name, us });
        for (result.values[0..result.len]) |v| print(" {s}={d}", .{ v.name, v.value });
        print("\n", .{});
        ran += 1;
    }
    if (ran == 0) print("TEST-ERROR no test named {s}\n", .{name});
    finish();
}

pub const Params = struct {
    scale: u32,
    width: u32,
    height: u32,
    /// When init started, since the kernel did.
    boot_us: u64,

    pub fn amount(p: Params, usual: u64) usize {
        return @intCast(@max(usual * p.scale / 100, 1));
    }
};

pub const Result = struct {
    values: [64]struct { name: []const u8, value: u64 } = undefined,
    len: usize = 0,

    pub fn add(r: *Result, name: []const u8, value: u64) void {
        if (r.len == r.values.len) return;
        r.values[r.len] = .{ .name = name, .value = value };
        r.len += 1;
    }
};

const Test = struct {
    name: []const u8,
    run: *const fn (Params, *Result) void,
};

comptime {
    // Checking every name against every other is a square number of comparisons, which outgrows
    // the compiler's own budget for a loop it runs at compile time once there are enough tests.
    @setEvalBranchQuota(20_000);
    // The table leads with the Zero's tests, in the order integration/tests.zig lists them, and
    // the ones only a Pi 4 runs follow: either list names nothing this cannot run.
    if (tests.len < integration_tests.linux.len) @compileError("integration/tests.zig lists other tests");
    for (tests[0..integration_tests.linux.len], integration_tests.linux) |t, known| {
        if (!std.mem.eql(u8, t.name, known.name)) @compileError("integration/tests.zig lists " ++ known.name ++ ", not " ++ t.name);
    }
    for (integration_tests.linux64) |known| {
        var found = false;
        for (tests) |t| {
            if (std.mem.eql(u8, t.name, known.name)) found = true;
        }
        if (!found) @compileError("integration/tests.zig lists " ++ known.name ++ ", which init cannot run");
    }
}

const tests = [_]Test{
    .{ .name = "linux_boot", .run = boot },
    .{ .name = "linux_syscalls", .run = syscalls },
    .{ .name = "linux_pagefault", .run = pageFaults },
    .{ .name = "linux_network", .run = network },
    .{ .name = "kms_flip", .run = flips },
    .{ .name = "kms_triangles", .run = trianglesScene },
    .{ .name = "kms_fill", .run = fillScene },
    .{ .name = "kms_texture", .run = textureScene },
    .{ .name = "kms_blend", .run = blendScene },
    .{ .name = "kms_draws", .run = drawsScene },
    .{ .name = "kms_lines", .run = linesScene },
    .{ .name = "kms_points", .run = pointsScene },
    .{ .name = "kms_msaa", .run = msaaScene },
    .{ .name = "kms_msaa_blend", .run = msaaBlendScene },
    .{ .name = "kms_v3d_pipeline", .run = features.pipeline },
    .{ .name = "kms_v3d_textures", .run = features.textures },
    .{ .name = "kms_v3d_qpu", .run = features.qpu },
    .{ .name = "kms_v3d_surfaces", .run = features.surfaces },
    .{ .name = "kms_v3d_stress", .run = features.stress },
    .{ .name = "kms_planes", .run = features.planes },
    .{ .name = "linux_sd_card", .run = sdCard },
    .{ .name = "linux_temperature", .run = temperature },
    // What only a Pi 4 runs, after them
    .{ .name = "linux_boot64", .run = bootOnly },
    .{ .name = "linux_v3d", .run = v3dCard },
    .{ .name = "linux_vc4", .run = vc4Card },
    .{ .name = "linux_v3d_submit", .run = v3dSubmit },
    .{ .name = "linux_v3d_draw", .run = v3dDraw },
    .{ .name = "v3d42_qpu", .run = v3d42Qpu },
    .{ .name = "v3d42_tmu", .run = v3d42Tmu },
    .{ .name = "v3d42_fixed", .run = v3d42Fixed },
    .{ .name = "v3d42_frame", .run = v3d42Frame },
    .{ .name = "v3d42_texture", .run = v3d42Texture },
    .{ .name = "v3d42_etc1", .run = v3d42Etc1 },
    .{ .name = "v3d42_compute", .run = v3d42Compute },
    .{ .name = "v3d42_tile_list", .run = v3d42TileList },
    .{ .name = "v3d42_indexed", .run = v3d42Indexed },
    .{ .name = "v3d42_raster", .run = v3d42Raster },
    .{ .name = "v3d42_lines", .run = v3d42Lines },
    .{ .name = "v3d42_formats", .run = v3d42Formats },
    .{ .name = "v3d42_wide", .run = v3d42Wide },
    .{ .name = "linux_kms64", .run = modeset64 },
    // Only a Pi 4 runs this one, its USB being the only USB behind a PCI Express link.
    .{ .name = "linux_usb_input", .run = usbInput },
};

/// The boot: the kernel to init, and the vc4 driver to its device.
fn boot(p: Params, r: *Result) void {
    r.add("kernel_to_init_us", p.boot_us);
    const start = now();
    const fd = openCard();
    _ = linux.close(fd);
    r.add("card_us", now() - start);
}

/// A Pi 4's boot: the kernel reaching init, and no more. Its card is a test of its own, because
/// only one of the boards that boot 64-bit here has a V3D 4.2 behind it.
fn bootOnly(p: Params, r: *Result) void {
    r.add("kernel_to_init_us", p.boot_us);
}

/// What `v3d` makes of a Pi 4's VideoCore VI: the card the driver registers once it has probed,
/// and the identity registers it hands back through `GET_PARAM`. Those come from the core's two
/// register blocks, so reading them here walks the whole path -- FauxPi's model, the driver's
/// probe, the ioctl -- and says whether the numbers that arrive are the ones a V3D 4.2 reports.
/// A core that merely took the driver's writes and answered zero would get this far and fail here.
fn v3dCard(p: Params, r: *Result) void {
    _ = p;
    const start = now();
    const fd = openDriverCard("v3d");
    defer _ = linux.close(fd);
    r.add("card_us", now() - start);

    // The hub's identity: the technology version and revision the driver reads as one number, and
    // which it checks against the device tree, so 42 here is the core answering for itself
    const hub_ident1 = v3dParam(fd, 1);
    const tver = hub_ident1 & 0xf;
    const rev = (hub_ident1 >> 4) & 0xf;
    if (tver * 10 + rev != 42) fail("the core says it is a V3D {d}.{d}", .{ tver, rev });
    const cores = (hub_ident1 >> 8) & 0xf;
    if (cores != 1) fail("the hub claims {d} cores", .{cores});
    if (hub_ident1 & (1 << 17) == 0) fail("the hub has no TFU", .{});
    if (v3dParam(fd, 2) & (1 << 8) == 0) fail("the hub has no MMU", .{});

    // And the core's own, which is where userspace takes the major version from
    const core_ident0 = v3dParam(fd, 4);
    if (core_ident0 >> 24 != 4) fail("core 0 says it is a V3D {d}.x", .{core_ident0 >> 24});
    const slices = (v3dParam(fd, 5) >> 4) & 0xf;
    const qpus_a_slice = (v3dParam(fd, 5) >> 8) & 0xf;

    r.add("v3d_version", tver * 10 + rev);
    r.add("v3d_ip_revision", (v3dParam(fd, 3) >> 8) & 0xff);
    r.add("v3d_slices", slices);
    r.add("v3d_qpus", slices * qpus_a_slice);
}

/// A job on the 3D core: two control lists submitted through the `v3d` driver, and a wait for the
/// core to say it has finished them. The wait is what this is for. A submit returns as soon as the
/// job is queued, so the only thing that tells userspace the core ever ran it is the fence the
/// driver signals from the core's own done interrupt -- which is to say that a core that takes
/// jobs and never finishes them fails here, after the second it takes the wait to give up, rather
/// than quietly.
///
/// The lists themselves are not drawn. What is measured is the round trip: userspace to the
/// driver, the driver to the core's binner and renderer, their interrupts back, and the fence.
fn v3dSubmit(p: Params, r: *Result) void {
    _ = p;
    const fd = openDriverCard("v3d");
    defer _ = linux.close(fd);

    // One buffer holds both control lists, the tile allocation the binner fills in and the tile
    // state beside it. The offset the driver gives back is the address the core sees it at.
    var bo: V3dCreateBo = .{ .size = 64 * 1024 };
    must(ioctl(fd, drmIowr(0x42, V3dCreateBo), &bo), "V3D_CREATE_BO");
    if (bo.offset == 0) fail("the core was given a buffer at address zero", .{});

    var map: V3dMmapBo = .{ .handle = bo.handle };
    must(ioctl(fd, drmIowr(0x43, V3dMmapBo), &map), "V3D_MMAP_BO");
    const addr = linux.mmap(null, bo.size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .SHARED }, fd, @intCast(map.offset));
    if (linux.errno(addr) != .SUCCESS) fail("mmap of a V3D buffer: {s}", .{@tagName(linux.errno(addr))});
    @memset(@as([*]u8, @ptrFromInt(addr))[0..bo.size], 0);

    var handle = bo.handle;
    var submit: V3dSubmitCl = .{
        .bcl_start = bo.offset,
        .bcl_end = bo.offset + 0x40,
        .rcl_start = bo.offset + 0x100,
        .rcl_end = bo.offset + 0x140,
        .qma = bo.offset + 0x1000,
        .qms = 0x1000,
        .qts = bo.offset + 0x2000,
        .bo_handles = @intFromPtr(&handle),
        .bo_handle_count = 1,
    };
    const start = now();
    must(ioctl(fd, drmIowr(0x40, V3dSubmitCl), &submit), "V3D_SUBMIT_CL");
    r.add("submit_us", now() - start);

    // A tenth of a second: a hundred times what a job of this size takes, and a fifth of the
    // scheduler's own half-second timeout. The upper bound is the point. Wait longer than the
    // scheduler does and a core that never finishes still looks like a success, because the
    // scheduler gives up, resets the core and completes the job with an error -- which a wait
    // cannot tell from a job that was done.
    var wait: V3dWaitBo = .{ .handle = bo.handle, .timeout_ns = 100_000_000 };
    const waited = now();
    const e = ioctl(fd, drmIowr(0x41, V3dWaitBo), &wait);
    if (e == .TIME) fail("the core never finished the job it was given", .{});
    must(e, "V3D_WAIT_BO");
    r.add("job_us", now() - waited);
}

/// A frame drawn on a VideoCore VI, from the guest's own memory, and read back pixel by pixel.
///
/// `v3dSubmit` proves a job can be given to the core and come back finished; it submits almost
/// nothing and looks at nothing. This builds a real frame -- a shader record, three shaders, an
/// attribute array, a bin list and a render list -- in a buffer the driver allocated, at the
/// addresses the driver handed back, submits it, and then checks the pixels. Every address in
/// those lists is in the core's own space, so the frame only appears if the page table is walked;
/// every field is at the bit offset the chip's table gives it, so it only appears if the model
/// reads them where the hardware does.
fn v3dDraw(p: Params, r: *Result) void {
    _ = p;
    const fd = openDriverCard("v3d");
    defer _ = linux.close(fd);

    var bo: V3dCreateBo = .{ .size = scene42.buffer_size };
    must(ioctl(fd, drmIowr(0x42, V3dCreateBo), &bo), "V3D_CREATE_BO");
    if (bo.offset == 0) fail("the core was given a buffer at address zero", .{});

    var map: V3dMmapBo = .{ .handle = bo.handle };
    must(ioctl(fd, drmIowr(0x43, V3dMmapBo), &map), "V3D_MMAP_BO");
    const addr = linux.mmap(null, bo.size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .SHARED }, fd, @intCast(map.offset));
    if (linux.errno(addr) != .SUCCESS) fail("mmap of a V3D buffer: {s}", .{@tagName(linux.errno(addr))});
    const buf = @as([*]u8, @ptrFromInt(addr))[0..bo.size];
    @memset(buf, 0);

    // A triangle well inside the frame, so that whichever way the core rounds an edge there are
    // plenty of pixels that are unambiguously in and unambiguously out.
    const verts = [3][2]i32{ .{ 16, 16 }, .{ 112, 16 }, .{ 16, 112 } };
    // Neither black nor white, and every channel different, so that a colour arriving with its
    // channels in the wrong order or its halves exchanged is a colour that does not match.
    const color: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    // Where the core was given the buffer, reported so that a frame which came back wrong can be
    // told apart from one the core wrote somewhere else entirely.
    const built = now();
    const bounds = scene42.build(buf, bo.offset, verts, color, clear);
    r.add("build_us", now() - built);

    var handle = bo.handle;
    var submit: V3dSubmitCl = .{
        .bcl_start = bo.offset + scene42.bcl,
        .bcl_end = bo.offset + bounds.bcl_end,
        .rcl_start = bo.offset + scene42.rcl,
        .rcl_end = bo.offset + bounds.rcl_end,
        .qma = bo.offset + scene42.tile_alloc,
        .qms = scene42.tile_alloc_size,
        .qts = bo.offset + scene42.tile_state,
        .bo_handles = @intFromPtr(&handle),
        .bo_handle_count = 1,
    };
    const start = now();
    must(ioctl(fd, drmIowr(0x40, V3dSubmitCl), &submit), "V3D_SUBMIT_CL");

    var wait: V3dWaitBo = .{ .handle = bo.handle, .timeout_ns = 1_000_000_000 };
    const e = ioctl(fd, drmIowr(0x41, V3dWaitBo), &wait);
    if (e == .TIME) fail("the core never finished the frame it was given", .{});
    must(e, "V3D_WAIT_BO");
    r.add("frame_us", now() - start);

    // Every pixel is either the colour the shader wrote or the colour the tile was cleared to.
    // A third value means something reached the frame that neither of them put there.
    var drawn: u32 = 0;
    var background: u32 = 0;
    var expected: u32 = 0;
    var y: u32 = 0;
    while (y < scene42.height) : (y += 1) {
        var x: u32 = 0;
        while (x < scene42.width) : (x += 1) {
            const at = scene42.target + (y * scene42.width + x) * 4;
            const px = std.mem.readInt(u32, buf[at..][0..4], .little);
            if (scene42.covers(verts, x, y)) expected += 1;
            if (px == color) {
                drawn += 1;
            } else if (px == clear) {
                background += 1;
            } else {
                fail("pixel {d},{d} is 0x{x:0>8}, which is neither the colour drawn nor the clear", .{ x, y, px });
            }
        }
    }

    // The frame has a triangle in it, of about the size the corners describe. The bound either
    // side is what makes this a test: an empty frame, a filled one, or a triangle the wrong way
    // round all fail it, and they are the three things a broken core actually produces.
    if (drawn == 0) fail("nothing was drawn: the whole frame is the clear colour", .{});
    if (background == 0) fail("everything was drawn: the triangle covered the whole frame", .{});
    const low = expected - expected / 8;
    const high = expected + expected / 8;
    if (drawn < low or drawn > high) {
        fail("{d} pixels drawn, where the triangle's own corners say about {d}", .{ drawn, expected });
    }
    r.add("drawn_px", drawn);

    // And two pixels named outright, so that a count landing in range by luck is not enough:
    // one well inside the triangle and one well outside it.
    const inside = std.mem.readInt(u32, buf[scene42.target + (24 * scene42.width + 24) * 4 ..][0..4], .little);
    if (inside != color) fail("the pixel at 24,24 is inside the triangle but was not drawn", .{});
    const outside = std.mem.readInt(u32, buf[scene42.target + (100 * scene42.width + 100) * 4 ..][0..4], .little);
    if (outside != clear) fail("the pixel at 100,100 is outside the triangle but was drawn", .{});
}

/// One buffer, mapped both ways, and the ioctls that put a frame through the core. The feature
/// tests below submit several frames each -- one per group of things they check -- so that a
/// failure names a group rather than a shader, and this is what they submit them with.
const Frame = struct {
    fd: i32,
    handle: u32,
    base: u32,
    buf: []u8,

    fn open() Frame {
        const fd = openDriverCard("v3d");
        var bo: V3dCreateBo = .{ .size = scene42.buffer_size };
        must(ioctl(fd, drmIowr(0x42, V3dCreateBo), &bo), "V3D_CREATE_BO");
        if (bo.offset == 0) fail("the core was given a buffer at address zero", .{});
        var map: V3dMmapBo = .{ .handle = bo.handle };
        must(ioctl(fd, drmIowr(0x43, V3dMmapBo), &map), "V3D_MMAP_BO");
        const addr = linux.mmap(null, bo.size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .SHARED }, fd, @intCast(map.offset));
        if (linux.errno(addr) != .SUCCESS) fail("mmap of a V3D buffer: {s}", .{@tagName(linux.errno(addr))});
        return .{
            .fd = fd,
            .handle = bo.handle,
            .base = bo.offset,
            .buf = @as([*]u8, @ptrFromInt(addr))[0..bo.size],
        };
    }

    fn close(self: *Frame) void {
        _ = linux.close(self.fd);
    }

    /// Clears everything the core will write and everything the test will read, so that a word
    /// found afterwards was put there by this frame and not left over from the one before.
    fn reset(self: *Frame) void {
        @memset(self.buf, 0);
    }

    fn submit(self: *Frame, bounds: scene42.Bounds) void {
        var handle = self.handle;
        var sub: V3dSubmitCl = .{
            .bcl_start = self.base + scene42.bcl,
            .bcl_end = self.base + bounds.bcl_end,
            .rcl_start = self.base + scene42.rcl,
            .rcl_end = self.base + bounds.rcl_end,
            .qma = self.base + scene42.tile_alloc,
            .qms = scene42.tile_alloc_size,
            .qts = self.base + scene42.tile_state,
            .bo_handles = @intFromPtr(&handle),
            .bo_handle_count = 1,
        };
        must(ioctl(self.fd, drmIowr(0x40, V3dSubmitCl), &sub), "V3D_SUBMIT_CL");
        var wait: V3dWaitBo = .{ .handle = self.handle, .timeout_ns = 1_000_000_000 };
        const e = ioctl(self.fd, drmIowr(0x41, V3dWaitBo), &wait);
        if (e == .TIME) fail("the core never finished the frame it was given", .{});
        must(e, "V3D_WAIT_BO");
    }

    /// A word of the area the shaders under test write their answers to.
    fn answer(self: *const Frame, slot: u32) u32 {
        return std.mem.readInt(u32, self.buf[scene42.scratch + slot * 4 ..][0..4], .little);
    }

    fn setAnswer(self: *Frame, slot: u32, v: u32) void {
        std.mem.writeInt(u32, self.buf[scene42.scratch + slot * 4 ..][0..4], v, .little);
    }

    /// The address the core sees a slot at, which is what a shader is handed to store through.
    /// What a pixel of the stored frame holds. The tile store has already put it where the guest
    /// can read it, so this is the colour the core settled on and not the tile buffer's own.
    fn pixel(self: *const Frame, x: u32, y: u32) u32 {
        const at = scene42.target + (y * scene42.width + x) * 4;
        return std.mem.readInt(u32, self.buf[at..][0..4], .little);
    }

    /// A pixel of a frame stored in a format narrower than four bytes, read at the width that
    /// format really wrote. Reading two-byte pixels as words would pick up the pixel next door.
    fn narrowPixel(self: *const Frame, x: u32, y: u32, format: u6) u32 {
        const cpp = scene42.outputBytesPerPixel(format);
        const at = scene42.target + (y * scene42.width + x) * cpp;
        return switch (cpp) {
            1 => self.buf[at],
            2 => std.mem.readInt(u16, self.buf[at..][0..2], .little),
            else => std.mem.readInt(u32, self.buf[at..][0..4], .little),
        };
    }

    /// One word of a pixel stored in a format of more than four bytes, `k` counting words from
    /// the pixel's start: `rgba16f` keeps red and green in word nought and blue and alpha in word
    /// one, and `rgba32f` gives each channel a word of its own.
    fn wideWord(self: *const Frame, x: u32, y: u32, format: u6, k: u32) u32 {
        const cpp = scene42.outputBytesPerPixel(format);
        const at = scene42.target + (y * scene42.width + x) * cpp + k * 4;
        return std.mem.readInt(u32, self.buf[at..][0..4], .little);
    }

    fn answerAddr(self: *const Frame, slot: u32) u32 {
        return self.base + scene42.scratch + slot * 4;
    }

    /// Runs a compute job and waits for it. Nothing about this goes through a control list: the
    /// seven words are the dispatcher's own registers, and the driver writing the first of them
    /// is what starts the job.
    fn dispatch(self: *Frame, cfg: [7]u32) void {
        var handle = self.handle;
        var sub: V3dSubmitCsd = .{
            .cfg = cfg,
            .bo_handles = @intFromPtr(&handle),
            .bo_handle_count = 1,
        };
        must(ioctl(self.fd, drmIowr(0x47, V3dSubmitCsd), &sub), "V3D_SUBMIT_CSD");
        var wait: V3dWaitBo = .{ .handle = self.handle, .timeout_ns = 1_000_000_000 };
        const e = ioctl(self.fd, drmIowr(0x41, V3dWaitBo), &wait);
        if (e == .TIME) fail("the core never finished the compute job it was given", .{});
        must(e, "V3D_WAIT_BO");
    }
};

/// A triangle covering most of the frame, for the tests that care about what a shader computed
/// rather than where: every one of them wants at least one fragment shaded, and a big triangle
/// means a tile loop that cannot miss.
const wide_triangle = [3][2]i32{ .{ 8, 8 }, .{ 120, 8 }, .{ 8, 120 } };

/// Checks one answer and says, when it is wrong, what the instruction was meant to do.
/// Checks one pixel of the stored frame, naming what it was meant to be.
fn expectPixel(f: *const Frame, x: u32, y: u32, want: u32, what: []const u8) void {
    const got = f.pixel(x, y);
    if (got != want) {
        fail("{s} at {d},{d} is 0x{x:0>8}, where 0x{x:0>8} was asked for", .{ what, x, y, got, want });
    }
}

fn expectWord(f: *const Frame, slot: u32, want: u32, what: []const u8) void {
    const got = f.answer(slot);
    if (got != want) fail("{s}: the shader wrote 0x{x:0>8}, where 0x{x:0>8} was asked for", .{ what, got, want });
}

/// The QPU's instruction set, run on the core itself rather than against this repository's own
/// model of it. A fragment shader reaches memory through the texture unit, so each of these
/// computes something and stores the answer where the guest can read it back bit for bit -- a
/// colour would have been through a half float and two roundings by the time it reached the
/// frame, which says nothing about what an integer operation worked out.
fn v3d42Qpu(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();
    var code: [64]scene42.qpu.Inst = undefined;

    // Integer arithmetic. The operands are chosen so that a wrong answer is a different number
    // rather than the same one: a negative value read as unsigned, or a logical shift where the
    // arithmetic one was asked for, both show up here.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20); // 42
        sh.uniform(21); // 7
        sh.uniform(22); // 0xdeadbeef, negative read as signed
        sh.uniform(23); // 4
        const ops = [_]struct { op: scene42.qpu.AddOp, a: u6, b: u6 }{
            .{ .op = .add, .a = 20, .b = 21 },
            .{ .op = .sub, .a = 20, .b = 21 },
            .{ .op = .band, .a = 20, .b = 21 },
            .{ .op = .bor, .a = 20, .b = 21 },
            .{ .op = .bxor, .a = 20, .b = 21 },
            .{ .op = .shl, .a = 22, .b = 23 },
            .{ .op = .shr, .a = 22, .b = 23 },
            .{ .op = .asr, .a = 22, .b = 23 },
            .{ .op = .min, .a = 22, .b = 23 },
            .{ .op = .max, .a = 22, .b = 23 },
            .{ .op = .umin, .a = 22, .b = 23 },
            .{ .op = .umax, .a = 22, .b = 23 },
        };
        var unifs: [4 + ops.len]u32 = undefined;
        unifs[0] = 42;
        unifs[1] = 7;
        unifs[2] = 0xdead_beef;
        unifs[3] = 4;
        for (ops, 0..) |o, i| {
            sh.op2(o.op, 2, o.a, o.b);
            sh.uniform(0);
            sh.store(0, 2);
            unifs[4 + i] = f.answerAddr(@intCast(i));
        }
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = sh.done(),
            .fs_uniforms = &unifs,
        }));

        expectWord(&f, 0, 49, "add");
        expectWord(&f, 1, 35, "sub");
        expectWord(&f, 2, 42 & 7, "and");
        expectWord(&f, 3, 42 | 7, "or");
        expectWord(&f, 4, 42 ^ 7, "xor");
        expectWord(&f, 5, 0xeadb_eef0, "shift left");
        expectWord(&f, 6, 0x0dea_dbee, "shift right, which brings in zeros");
        expectWord(&f, 7, 0xfdea_dbee, "arithmetic shift right, which carries the sign down");
        expectWord(&f, 8, 0xdead_beef, "signed minimum, where the operand is negative");
        expectWord(&f, 9, 4, "signed maximum");
        expectWord(&f, 10, 4, "unsigned minimum, where the same operand is the larger");
        expectWord(&f, 11, 0xdead_beef, "unsigned maximum");
        r.add("alu_ops", ops.len);
    }

    // A relative branch, and the three instructions after it that run before it takes effect.
    // This is the one worth having: the model counted a branch's target from the wrong place and
    // ran two delay slots where the chip runs three, and no test anywhere noticed, because
    // nothing in the suite branched. A shader with a loop or an `if` ran the wrong code.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20); // the marker for having landed past the fall-through
        sh.uniform(21); // the marker for having landed on it
        sh.uniform(22); // one, to count the delay slots with
        sh.op2(.bxor, 2, 2, 2); // the counter starts at nought
        // The target is counted from four instructions on, so an offset of eight lands on the
        // fifth: three delay slots, then the instruction the branch is skipping, then this.
        sh.raw(scene42.qpu.encodeBranch(.{ .cond = .always, .bdi = 1, .offset = 8 }).?);
        sh.op2(.add, 2, 2, 22); // delay slot one
        sh.op2(.add, 2, 2, 22); // delay slot two
        sh.op2(.add, 2, 2, 22); // delay slot three
        sh.op2(.bor, 3, 21, 21); // skipped: the branch lands past it
        sh.op2(.bor, 3, 20, 20); // the target
        sh.uniform(0);
        sh.store(0, 2);
        sh.uniform(1);
        sh.store(1, 3);
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = sh.done(),
            .fs_uniforms = &.{ 0x900d, 0x0bad, 1, f.answerAddr(0), f.answerAddr(1) },
        }));

        expectWord(&f, 0, 3, "the three instructions after a branch, which run before it takes effect");
        expectWord(&f, 1, 0x900d, "where a relative branch lands, counted from four instructions on");
    }

    // An absolute branch, whose target is an address in the core's own space rather than a place
    // in the program -- so where the driver put the shader is part of the sum.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20);
        sh.uniform(21);
        // Instruction seven of this program, named as the address the core will see it at.
        sh.raw(scene42.qpu.encodeBranch(.{ .cond = .always, .bdi = 0, .offset = f.base + scene42.fs + 7 * 8 }).?);
        sh.nop(); // delay slot one
        sh.nop(); // delay slot two
        sh.nop(); // delay slot three
        sh.op2(.bor, 3, 21, 21); // skipped
        sh.op2(.bor, 3, 20, 20); // instruction seven, the target
        sh.uniform(0);
        sh.store(0, 3);
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = sh.done(),
            .fs_uniforms = &.{ 0x900d, 0x0bad, f.answerAddr(0) },
        }));

        expectWord(&f, 0, 0x900d, "where an absolute branch lands, which is an address and not an offset");
    }

    // An atomic, which the texture unit does where the data lives. A shader runs for however many
    // fragments the triangle covered, so the count is not something a test can know -- but an OR
    // gives the same answer however many times it happens, and a plain store of the same word
    // would lose the bits that were already there. Three outcomes, all of them distinguishable:
    // the bits merged, the bits replaced, or nothing done at all.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20); // the bits to merge in
        sh.uniform(0); // where
        sh.toUnit(scene42.qpu.W.tmud, 20);
        // `tmuau` takes the access's configuration from the uniform stream: a thirty-two bit
        // access whose operation is nine, write-OR.
        sh.toUnit(scene42.qpu.W.tmuau, 0);
        const bounds = scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = sh.done(),
            .fs_uniforms = &.{ 0xf0f0_f0f0, f.answerAddr(0), 0xffff_ff00 | (9 << 3) | 7 },
        });
        f.setAnswer(0, 0x0f0f_0f0f);
        f.submit(bounds);

        const got = f.answer(0);
        if (got == 0xf0f0_f0f0) fail("the atomic replaced the word instead of merging into it", .{});
        if (got == 0x0f0f_0f0f) fail("the atomic did nothing at all", .{});
        expectWord(&f, 0, 0xffff_ffff, "an atomic or, which keeps the bits that were already there");
    }
}

/// The texture unit, read through the core rather than through this repository's own model of
/// it. The texels, the two records and the shader are all written here, at the bit offsets the
/// chip's own tables give them, so a field in the wrong place reads as something else and the
/// answer does not match.
///
/// Every channel checked is nought or one, which are exactly representable as half floats: the
/// unit answers two channels a word and a value that had to be rounded would make this a test of
/// rounding rather than of which texel was read. The one exception is the blend, where a half is
/// exact as well.
fn v3d42Tmu(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();
    var code: [32]scene42.qpu.Inst = undefined;

    // Four texels along the top row of a four-wide picture, each a different pair of channels
    // so that the answer says which one was read rather than only whether it was the expected
    // one. A row is all this needs: within a microtile the texels of a row are side by side, so
    // where the next row begins is a question about the layout, which `src/vc4` already asks.
    //
    // Every channel is nought or one, which are exact as half floats, and the unit answers two
    // channels a word with the earlier one in the low half: a value that had to be rounded would
    // make this a test of rounding rather than of which texel was read.
    const texels = [4]u32{
        0xff00_00ff, // red and alpha
        0xff00_ff00, // green and alpha
        0xff00_ffff, // red, green and alpha
        0xffff_0000, // blue and alpha
    };
    const want_lo = [4]u32{ 0x0000_3c00, 0x3c00_0000, 0x3c00_3c00, 0x0000_0000 };
    const want_hi = [4]u32{ 0x3c00_0000, 0x3c00_0000, 0x3c00_0000, 0x3c00_3c00 };

    const Case = struct {
        what: []const u8,
        s: f32,
        nearest: bool,
        wrap: u32,
        want0: u32,
        want1: u32,
    };
    // Texel centres sit half a texel in, so in a four-wide picture texel zero's centre is an
    // eighth of the way across and texel two's five eighths.
    const cases = [_]Case{
        .{ .what = "the nearest texel, which is the first", .s = 0.125, .nearest = true, .wrap = 0, .want0 = want_lo[0], .want1 = want_hi[0] },
        .{ .what = "the nearest texel, two along", .s = 0.625, .nearest = true, .wrap = 0, .want0 = want_lo[2], .want1 = want_hi[2] },
        // A quarter of the way across is exactly between the first two centres, so a blend of
        // the two is half of each: a unit that took the nearest would answer one or nought.
        .{ .what = "a blend of the two texels the coordinate falls between", .s = 0.25, .nearest = false, .wrap = 0, .want0 = 0x3800_3800, .want1 = 0x3c00_0000 },
        // Outside the picture the wrap decides, and the two modes disagree about which texel
        // that is: clamped it is the first, repeated it is the last.
        .{ .what = "a coordinate off the left, clamped to the edge", .s = -0.125, .nearest = true, .wrap = 1, .want0 = want_lo[0], .want1 = want_hi[0] },
        .{ .what = "a coordinate off the left, repeated round to the far side", .s = -0.125, .nearest = true, .wrap = 0, .want0 = want_lo[3], .want1 = want_hi[3] },
    };

    for (cases, 0..) |c, i| {
        f.reset();
        const b: scene42.Builder = .{ .buf = f.buf, .base = f.base };
        for (texels, 0..) |texel, t| {
            std.mem.writeInt(u32, f.buf[scene42.texels + @as(u32, @intCast(t)) * 4 ..][0..4], texel, .little);
        }
        scene42.textureRecord(b, scene42.tex_state, .{
            .base = f.base + scene42.texels,
            .width = 4,
            .height = 4,
        });
        scene42.samplerRecord(b, scene42.sampler_state, .{
            .mag_nearest = c.nearest,
            .min_nearest = c.nearest,
            .wrap_s = c.wrap,
            .wrap_t = c.wrap,
        });

        // The low four bits of the first word say how many words come back; the second word's low
        // bits are flags this test leaves alone, the coordinates being the usual normalised ones.
        // Both half-float words enabled: the field is a mask of which words come back,
        // not a count of them.
        const p0 = (f.base + scene42.tex_state) | 3;
        const p1 = f.base + scene42.sampler_state;
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = scene42.samplingShader(&code),
            .fs_uniforms = &.{
                @bitCast(c.s),
                @bitCast(@as(f32, 0.125)), // the centre of the top row
                p0,
                p1,
                f.answerAddr(0),
                f.answerAddr(1),
            },
        }));

        if (f.answer(0) != c.want0 or f.answer(1) != c.want1) {
            fail("{s}: the unit answered 0x{x:0>8} 0x{x:0>8}, where 0x{x:0>8} 0x{x:0>8} was asked for", .{
                c.what, f.answer(0), f.answer(1), c.want0, c.want1,
            });
        }
        r.add("tmu_case", i);
    }
}

/// Storing a frame in a colour format with more than eight bits of a channel, which is what a
/// float render target is for.
///
/// The tile buffer used to hold eight bits a channel, so these formats had nothing to be made of
/// and the store refused them. It holds the channels themselves now, and the narrowing happens
/// where the colour meets memory, so what a shader wrote survives as far as the format can carry
/// it. A half-float target carries it exactly.
fn v3d42Wide(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const drawn: u32 = 0xff80_4020;
    // What the shader really hands the tile buffer: its colour as half floats, which is what
    // `vfpack` makes and what an eight-bit target used to round away. A float target is the first
    // one that can show it, so it is what these expect.
    const chan = [4]f32{
        @floatCast(@as(f16, @floatCast(@as(f32, 0x20) / 255.0))),
        @floatCast(@as(f16, @floatCast(@as(f32, 0x40) / 255.0))),
        @floatCast(@as(f16, @floatCast(@as(f32, 0x80) / 255.0))),
        @floatCast(@as(f16, @floatCast(@as(f32, 0xff) / 255.0))),
    };

    // rgba16f: eight bytes a pixel, two channels to a word, and every channel kept exactly,
    // because a half float is what arrived.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{ .output_format = 18 }));
    for (0..4) |c| {
        const word = f.wideWord(20, 20, 18, @intCast(c / 2));
        const got: u16 = @truncate(if (c % 2 == 0) word else word >> 16);
        const want: u16 = @bitCast(@as(f16, @floatCast(chan[c])));
        if (got != want) {
            fail("rgba16f channel {d} came back as 0x{x}, where the half float the shader wrote is 0x{x}", .{ c, got, want });
        }
    }
    r.add("rgba16f", 1);

    // rgba32f: sixteen bytes a pixel, a whole float each, holding the same numbers widened.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{ .output_format = 9 }));
    for (0..4) |c| {
        const got: f32 = @bitCast(f.wideWord(20, 20, 9, @intCast(c)));
        if (got != chan[c]) {
            fail("rgba32f channel {d} came back as {d}, where {d} was asked for", .{ c, got, chan[c] });
        }
    }
    r.add("rgba32f", 1);

    // rgb10_a2: four bytes again, but ten bits of each colour, so a channel lands four times
    // higher than an eight-bit one would and the two alpha bits are all the way up.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{ .output_format = 3 }));
    const wide = f.wideWord(20, 20, 3, 0);
    if (wide >> 30 != 3) {
        fail("rgb10_a2 alpha came back as {d}, where an opaque colour is three", .{wide >> 30});
    }
    for (0..3) |c| {
        const got = wide >> @intCast(c * 10) & 0x3ff;
        const want: u32 = @intFromFloat(chan[c] * 1023.0 + 0.5);
        if (got != want) {
            fail("rgb10_a2 channel {d} came back as {d} of a thousand, where {d} was asked for", .{ c, got, want });
        }
    }
    r.add("rgb10_a2", 1);

    // And the eight-bit form of the same draw, so that a model storing every format as a float
    // one would fail here rather than passing everything above by accident.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{ .output_format = 27 }));
    if (f.pixel(20, 20) != drawn) {
        fail("rgba8 came back as 0x{x}, where 0x{x} was asked for", .{ f.pixel(20, 20), drawn });
    }

    // Clearing a float target, which is the other half of being able to draw into one. The clear
    // value is the tile buffer's own bits rather than an eight-bit colour, and it arrives in three
    // pieces of fifty-six, fifty-six and sixteen bits -- so the second starts in the middle of a
    // word. The numbers here are ones no eight-bit colour can hold: a model reading the value as a
    // word, or taking each piece as a word of its own, gets none of them.
    const want = [4]f32{ 8.0, -1.5, 0.25, 1.0 };
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{
        .output_format = 9,
        .target_type = .{ .internal_type = 10, .internal_bpp = 2 },
        .clear_raw = .{
            @bitCast(want[0]),
            @bitCast(want[1]),
            @bitCast(want[2]),
            @bitCast(want[3]),
        },
    }));
    // A pixel the triangle never reaches, so what is there is the clear and nothing else.
    for (0..4) |c| {
        const got: f32 = @bitCast(f.wideWord(100, 100, 9, @intCast(c)));
        if (got != want[c]) {
            fail("a float target cleared to {d} in channel {d} came back as {d}", .{ want[c], c, got });
        }
    }
    r.add("clear_f32", 1);

    // The same through half floats, where two channels share a word and all four fit in the two
    // words part one and part two between them carry.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, 0, .{
        .output_format = 9,
        .target_type = .{ .internal_type = 6, .internal_bpp = 1 },
        .clear_raw = .{
            @as(u16, @bitCast(@as(f16, 8.0))) | @as(u32, @as(u16, @bitCast(@as(f16, -1.5)))) << 16,
            @as(u16, @bitCast(@as(f16, 0.25))) | @as(u32, @as(u16, @bitCast(@as(f16, 1.0)))) << 16,
            0,
            0,
        },
    }));
    for (0..4) |c| {
        const got: f32 = @bitCast(f.wideWord(100, 100, 9, @intCast(c)));
        if (got != want[c]) {
            fail("a half-float target cleared to {d} in channel {d} came back as {d}", .{ want[c], c, got });
        }
    }
    r.add("clear_f16", 1);
}

/// Storing a frame in a colour format narrower than four bytes a pixel, which a sixteen-bit
/// display mode and a single-channel target both ask for.
///
/// Every one of these wrote nothing at all before, which on a screen is a frame that never
/// arrives: the store knew how many bytes a pixel the four-byte formats were and treated every
/// other one as a format it could not write. The colours below are built from the channels rather
/// than written out, so each case says which bits the format puts where.
fn v3d42Formats(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    // A colour whose channels are all different and none of them symmetrical, so that a format
    // packing them in the wrong order cannot come out right by accident.
    const drawn: u32 = 0xff80_4020;
    const red: u32 = 0x20;
    const green: u32 = 0x40;
    const blue: u32 = 0x80;
    const alpha: u32 = 0xff;

    const Case = struct { what: []const u8, format: u6, want: u32 };
    const cases = [_]Case{
        .{ .what = "bgr565", .format = 7, .want = (blue >> 3) | (green >> 2) << 5 | (red >> 3) << 11 },
        .{ .what = "abgr1555", .format = 4, .want = (alpha >> 7) | (blue >> 3) << 1 | (green >> 3) << 6 | (red >> 3) << 11 },
        .{ .what = "abgr4444", .format = 6, .want = (alpha >> 4) | (blue >> 4) << 4 | (green >> 4) << 8 | (red >> 4) << 12 },
        .{ .what = "rgba5551", .format = 45, .want = (red >> 3) | (green >> 3) << 5 | (blue >> 3) << 10 | (alpha >> 7) << 15 },
        .{ .what = "rg8", .format = 29, .want = red | green << 8 },
        .{ .what = "r8", .format = 30, .want = red },
        // And the four-byte form the other tests use, so that a model storing every format as
        // this one would fail the cases above rather than this one failing on its own.
        .{ .what = "rgba8", .format = 27, .want = drawn },
    };

    // A clear colour as well, and both read back in the format under test. Checking one pixel of
    // a frame that is all one colour would say nothing about how far apart the pixels are: every
    // offset lands on the same colour, so a store writing four bytes where it should write two
    // reads back correct. The triangle's left edge is at x equal to eight, so a pixel just inside
    // it and one just outside pin the spacing down -- get the bytes a pixel wrong and the edge
    // moves, and the pixel inside comes back as the clear colour.
    const cleared: u32 = 0xff10_3050;
    const clear_red: u32 = 0x50;
    const clear_green: u32 = 0x30;
    const clear_blue: u32 = 0x10;
    const clear_alpha: u32 = 0xff;

    for (cases) |c| {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, cleared, .{
            .output_format = c.format,
        }));

        const got = f.narrowPixel(10, 20, c.format);
        if (got == 0) {
            fail("{s}: nothing was stored at all, which is a frame that never arrives", .{c.what});
        }
        if (got != c.want) {
            fail("{s}: the frame holds 0x{x}, where the channels packed as that format arranges them are 0x{x}", .{ c.what, got, c.want });
        }

        // The same colour the same way, built from the clear's own channels.
        const want_clear: u32 = switch (c.format) {
            7 => (clear_blue >> 3) | (clear_green >> 2) << 5 | (clear_red >> 3) << 11,
            4 => (clear_alpha >> 7) | (clear_blue >> 3) << 1 | (clear_green >> 3) << 6 | (clear_red >> 3) << 11,
            6 => (clear_alpha >> 4) | (clear_blue >> 4) << 4 | (clear_green >> 4) << 8 | (clear_red >> 4) << 12,
            45 => (clear_red >> 3) | (clear_green >> 3) << 5 | (clear_blue >> 3) << 10 | (clear_alpha >> 7) << 15,
            29 => clear_red | clear_green << 8,
            30 => clear_red,
            else => cleared,
        };
        const outside = f.narrowPixel(4, 20, c.format);
        if (outside != want_clear) {
            fail("{s}: four pixels left of the triangle's edge the frame holds 0x{x}, where the clear colour packed that way is 0x{x} -- the pixels are not the width the format says", .{ c.what, outside, want_clear });
        }
        r.add("format", c.format);
    }
}

/// Which direction a line's width is measured along, which is the one piece of rasteriser state
/// where both settings were already reachable and only one of them was right.
///
/// A line at forty-five degrees is the whole test. Widened straight down it is as tall as the
/// width asked for; widened square to itself it is that wide and taller by the line's own slope,
/// a factor of root two. So counting the pixels in one column says which rule was used, and the
/// counts come from the geometry rather than from what the model happened to draw.
fn v3d42Lines(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const w: u32 = 8;
    // Forty-five degrees, and far enough inside the frame that a widened line stays in it.
    const diagonal = [2][2]i32{ .{ 20, 20 }, .{ 100, 100 } };

    // How many pixels of column `x` the line covers.
    const column = struct {
        fn count(fr: *const Frame, x: u32, colour: u32) u32 {
            var n: u32 = 0;
            for (0..scene42.height) |y| {
                if (fr.pixel(x, @intCast(y)) == colour) n += 1;
            }
            return n;
        }
    }.count;

    // Across whichever axis the line runs along less: the column is exactly the width.
    {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &diagonal, drawn, clear, .{
            .prim = 1,
            .line_width = @floatFromInt(w),
            .cfg = .{ .line_rasterization = 0 },
        }));
        const n = column(&f, 60, drawn);
        if (n != w) {
            fail("widened across the shallower axis, column 60 holds {d} pixels of the line, where the width {d} was asked for", .{ n, w });
        }
        r.add("line_diamond_exit", n);
    }

    // Square to the line: the same width measured the other way, so the column is taller by root
    // two -- eleven pixels and a third, which lands on eleven or twelve however the edges fall.
    {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &diagonal, drawn, clear, .{
            .prim = 1,
            .line_width = @floatFromInt(w),
            .cfg = .{ .line_rasterization = 1 },
        }));
        const n = column(&f, 60, drawn);
        if (n < 11 or n > 12) {
            fail("widened square to the line, column 60 holds {d} pixels, where a width of {d} across a forty-five degree line asks for eleven or twelve", .{ n, w });
        }
        r.add("line_perp_end_caps", n);
    }

    // A flat line has no diagonal to argue about, so both rules draw it the same.
    {
        const flat = [2][2]i32{ .{ 20, 60 }, .{ 100, 60 } };
        var counts: [2]u32 = undefined;
        for ([2]u2{ 0, 1 }, 0..) |mode, i| {
            f.reset();
            f.submit(scene42.buildWith(f.buf, f.base, &flat, drawn, clear, .{
                .prim = 1,
                .line_width = @floatFromInt(w),
                .cfg = .{ .line_rasterization = mode },
            }));
            counts[i] = column(&f, 60, drawn);
        }
        if (counts[0] != counts[1]) {
            fail("a flat line came out {d} pixels tall one way and {d} the other, where it has no diagonal for the two rules to differ over", .{ counts[0], counts[1] });
        }
        if (counts[0] != w) {
            fail("a flat line of width {d} came out {d} pixels tall", .{ w, counts[0] });
        }
        r.add("line_flat", counts[0]);
    }
}

/// The three pieces of rasteriser state that a frame sets and a renderer has to act on: the
/// depth offset, wireframe, and a render list that reaches its stores through a branch.
///
/// All three were packets this model read and then ignored, which is the worst shape a gap takes:
/// a driver sends them, nothing complains, and the picture is wrong in a way that looks like a
/// bug somewhere else. So each case here is chosen so that ignoring the state gives a different
/// picture rather than no picture.
fn v3d42Raster(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    // The depth offset. The triangle's own vertices sit at a depth of a half, and the buffer is
    // cleared to exactly that, so a `less` test refuses the fragment: an offset towards the
    // viewer is the only thing that can let it through.
    {
        const Case = struct { what: []const u8, on: bool, units: f32, drawn: bool };
        for ([_]Case{
            // The packet without the switch does nothing, however large: a driver leaves the
            // packet in place and turns the switch on around the draws that want it.
            .{ .what = "an offset packet with the switch off", .on = false, .units = -200000, .drawn = false },
            .{ .what = "the switch on with nothing to offset by", .on = true, .units = 0, .drawn = false },
            .{ .what = "an offset towards the viewer", .on = true, .units = -100000, .drawn = true },
            .{ .what = "an offset away from the viewer", .on = true, .units = 100000, .drawn = false },
        }) |c| {
            f.reset();
            f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{
                .cfg = .{ .depth_test = 1, .z_updates = true, .depth_offset = c.on },
                .depth_offset = .{ .units = c.units },
                .clear_depth = 0.5,
            }));
            expectPixel(&f, 20, 20, if (c.drawn) drawn else clear, c.what);
        }
        r.add("depth_offset", 1);
    }

    // Wireframe. The triangle is drawn twice, once each way, and what tells them apart is the
    // hole in the middle -- a model that ignored the bit draws a solid triangle both times.
    {
        for ([_]bool{ false, true }) |wireframe| {
            f.reset();
            f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{
                .cfg = .{ .wireframe = wireframe },
                .line_width = 3,
            }));
            const what = if (wireframe) "a wireframe triangle" else "a solid triangle";
            // An edge belongs to the triangle either way.
            expectPixel(&f, 60, 8, drawn, what);
            // Well inside, where three-pixel edges do not reach.
            expectPixel(&f, 30, 30, if (wireframe) clear else drawn, what);
        }
        r.add("wireframe", 1);
    }

    // How the shader says what its colour words mean. Every other test here leaves the specifier
    // at the one the hardware starts with, by writing to `tlb`; a real shell writes to `tlbu` and
    // pushes its own, and the one it pushes has the bit clear that says the write is the whole
    // pixel's colour -- it names a single sample instead. Where a pixel holds one sample, as it
    // does here, the two say the same thing and have to come out the same colour.
    //
    // A model that turned the specifier away instead dropped the fragment, and with every
    // fragment of the draw dropped the frame came back exactly as the clear left it. So the
    // check that bites is the drawn colour against the clear: `clear` here is what the failure
    // looked like.
    {
        var code: [64]scene42.qpu.Inst = undefined;
        const per_sample = scene42.flatShaderPerSample(&code);
        var unifs: [5]u32 = undefined;
        for (scene42.colorUniforms(drawn), 0..) |w, i| unifs[i] = w;
        unifs[4] = scene42.per_sample_conf;

        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{
            .fs_code = per_sample,
            .fs_uniforms = &unifs,
        }));
        expectPixel(&f, 20, 20, drawn, "a colour written for one sample of a single-sampled pixel");
        // And outside the triangle the clear still shows, so the draw was a draw and not a frame
        // painted over.
        expectPixel(&f, 100, 100, clear, "a colour written for one sample of a single-sampled pixel");
        r.add("tlb_per_sample", 1);
    }

    // A render list that branches into a sub-list for each tile's store and returns from it. If
    // the branch went nowhere the frame stores nothing; if the return went astray the first tile
    // stores and the rest do not, so every tile is checked.
    {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{
            .store_via_branch = true,
        }));
        for ([4][2]u32{ .{ 20, 20 }, .{ 100, 20 }, .{ 20, 100 }, .{ 100, 100 } }) |at| {
            const got = f.pixel(at[0], at[1]);
            if (got == 0) {
                fail("the tile holding {d},{d} stored nothing: its branch or its return went astray", .{ at[0], at[1] });
            }
        }
        // And what it stored is the picture, not merely something.
        expectPixel(&f, 20, 20, drawn, "a store reached through a branch");
        expectPixel(&f, 100, 100, clear, "a store reached through a branch");
        r.add("store_via_branch", 1);
    }
}

/// A draw that names its vertices instead of counting through them, which is what a mesh does
/// so that the triangles meeting at a corner can share it.
///
/// Every case draws the same triangle out of the same four vertices, and the first of the four is
/// a corner far outside the frame: a draw that ignored the indices and took the first three
/// vertices in order would put nothing where the triangle belongs, so the picture says whether
/// the indices were read rather than merely whether something was drawn.
fn v3d42Indexed(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    // Vertex nought is the decoy. The other three are the triangle the tests above use, so the
    // pixels inside and outside it are the same ones.
    const verts = [4][2]i32{ .{ -400, -400 }, .{ 8, 8 }, .{ 120, 8 }, .{ 8, 120 } };

    const Case = struct {
        what: []const u8,
        i16s: ?[]const u16 = null,
        i8s: ?[]const u8 = null,
        offset: u32 = 0,
    };
    const cases = [_]Case{
        .{ .what = "sixteen-bit indices", .i16s = &.{ 1, 2, 3 } },
        // The same three indices with three decoys in front of them. A draw that ignored the
        // offset would read the decoys and draw a triangle of the far corner three times over.
        .{ .what = "an index offset past three decoys", .i16s = &.{ 0, 0, 0, 1, 2, 3 }, .offset = 6 },
        // Byte-wide indices, where the three fit in three bytes. Read as pairs they would be
        // 0x0201 and whatever followed, which names vertices that are not there.
        .{ .what = "eight-bit indices", .i8s = &.{ 1, 2, 3 } },
    };

    for (cases, 0..) |c, i| {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &verts, drawn, clear, .{
            .index16 = c.i16s,
            .index8 = c.i8s,
            .index_offset = c.offset,
        }));

        // Inside the triangle the indices name, and outside it. The first says the right vertices
        // were read; the second says a decoy did not stretch the triangle over the whole frame.
        expectPixel(&f, 20, 20, drawn, c.what);
        expectPixel(&f, 100, 100, clear, c.what);
        // And a corner of it, which a draw reading the indices in the wrong order would miss:
        // a triangle of (8,8), (120,8) and (8,120) reaches almost to (115, 10).
        expectPixel(&f, 110, 12, drawn, c.what);
        r.add("indexed_case", i);
    }
}

/// A frame built the way a real driver builds one: the per-tile work in a *generic tile list*
/// that the render list runs once for each tile of each supertile, with a load of the tile buffer
/// inside it.
///
/// Where the load sits is the whole point. The chip runs the sub-list for a tile before that
/// tile's primitives are drawn, so a load belongs between the implicit coordinates and the
/// branch; a load in the render list proper would arrive after the tile had been drawn and wipe
/// the drawing out. A model that acted on one there would pass a test that only ever loaded an
/// empty frame.
fn v3d42TileList(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const drawn: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;
    const loaded: u32 = 0xff11_2233;

    // A pixel the triangle covers, and one in each of the four tiles that it does not, so that a
    // load reaching only the first tile shows up as well as one reaching none. The triangle has
    // corners at (8,8), (120,8) and (8,120), so a pixel is outside it if x or y is under eight or
    // if x + y is over 128 -- which is why the three far points are so far out: inside a 64-pixel
    // tile there is not much of the frame left over.
    const inside = [2]u32{ 20, 20 };
    const outside = [4][2]u32{
        .{ 4, 4 }, // tile (0,0), left of the triangle's own left edge
        .{ 115, 20 }, // tile (1,0), past the hypotenuse
        .{ 50, 100 }, // tile (0,1), the same
        .{ 100, 100 }, // tile (1,1), well past it
    };

    // With a load: what the triangle did not cover is what was in memory, not the clear colour.
    {
        f.reset();
        for (0..scene42.width * scene42.height) |i| {
            std.mem.writeInt(u32, f.buf[scene42.load_src + @as(u32, @intCast(i)) * 4 ..][0..4], loaded, .little);
        }
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{ .load = true }));

        for (outside) |at| {
            const got = f.pixel(at[0], at[1]);
            if (got == clear) {
                fail("at {d},{d} the frame is the clear colour: the tile was never loaded", .{ at[0], at[1] });
            }
            if (got != loaded) {
                fail("at {d},{d} the frame holds 0x{x:0>8}, where the loaded 0x{x:0>8} was asked for", .{ at[0], at[1], got, loaded });
            }
        }
        // And the drawing still happened: a load that ran after the primitives instead of before
        // them would leave the loaded colour here too.
        const over = f.pixel(inside[0], inside[1]);
        if (over != drawn) {
            fail("at {d},{d} the frame holds 0x{x:0>8}, where the drawn 0x{x:0>8} was asked for: the load came after the drawing", .{ inside[0], inside[1], over, drawn });
        }
        r.add("tile_list_load", 1);
    }

    // A clear inside the tile list, after the load. The two are in a fixed order on the chip --
    // the loads come first and the clear after them -- so the clear wins and the loaded colour
    // is gone again. A model that cleared before loading would leave the loaded colour here.
    {
        f.reset();
        for (0..scene42.width * scene42.height) |i| {
            std.mem.writeInt(u32, f.buf[scene42.load_src + @as(u32, @intCast(i)) * 4 ..][0..4], loaded, .little);
        }
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{
            .load = true,
            .clear_in_tile_list = true,
        }));

        for (outside) |at| {
            const got = f.pixel(at[0], at[1]);
            if (got == loaded) {
                fail("at {d},{d} the loaded colour survived a clear that comes after the load", .{ at[0], at[1] });
            }
            if (got != clear) {
                fail("at {d},{d} the frame holds 0x{x:0>8}, where the clear colour 0x{x:0>8} was asked for", .{ at[0], at[1], got, clear });
            }
        }
        expectPixel(&f, inside[0], inside[1], drawn, "a cleared tile list still draws");
        r.add("tile_list_clear", 1);
    }

    // The same frame with no load, which is what says the colour above came from the load and
    // not from the tile list's mere shape.
    {
        f.reset();
        for (0..scene42.width * scene42.height) |i| {
            std.mem.writeInt(u32, f.buf[scene42.load_src + @as(u32, @intCast(i)) * 4 ..][0..4], loaded, .little);
        }
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, drawn, clear, .{}));

        const got = f.pixel(outside[0][0], outside[0][1]);
        if (got != clear) {
            fail("with no load at all, {d},{d} holds 0x{x:0>8} where the clear colour 0x{x:0>8} was asked for", .{
                outside[0][0], outside[0][1], got, clear,
            });
        }
        r.add("tile_list_no_load", 1);
    }
}

/// A compute job: the dispatcher, which is the one part of the core a frame never goes near. No
/// control list, no tile, nothing to rasterise -- the driver writes seven registers and the only
/// thing the shader produces is what it writes to memory.
///
/// What is worth checking from a guest, as against the unit tests that already cover the
/// grouping arithmetic, is that the kernel's own compute path reaches the model at all and that
/// each invocation is told which work group it is. A dispatcher that handed every lane work
/// group zero would run the right number of invocations on the wrong data, which is the shape of
/// fault a single-group test cannot see.
fn v3d42Compute(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();
    var code: [32]scene42.qpu.Inst = undefined;

    // One work group that writes a word. If the seven registers do not reach the dispatcher, or
    // the shader is not found where the fifth of them says, nothing is written at all.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20); // where to write
        sh.uniform(21); // what to write
        sh.store(20, 21);
        writeProgram(&f, sh.done(), &.{ f.answerAddr(0), 0xc0de_0001 });

        f.dispatch(computeConfig(&f, 1));
        if (f.answer(0) != 0xc0de_0001) {
            fail("a single work group wrote 0x{x:0>8} where 0xc0de0001 was asked for: the dispatcher ran nothing", .{f.answer(0)});
        }
        r.add("compute_single", 1);
    }

    // Four work groups, each writing to the slot its own index names. The work group's x index
    // arrives in the first payload word, which the shader finds in register file slot nought.
    {
        f.reset();
        var sh: scene42.Shader = .{ .code = &code };
        sh.uniform(20); // the first slot's address
        sh.uniform(21); // what to write
        sh.uniform(22); // two, to turn an index into a byte offset
        sh.op2(.shl, 23, 0, 22);
        sh.op2(.add, 24, 20, 23);
        sh.store(24, 21);
        writeProgram(&f, sh.done(), &.{ f.answerAddr(0), 0xc0de_0002, 2 });

        f.dispatch(computeConfig(&f, 4));
        for (0..4) |i| {
            if (f.answer(@intCast(i)) != 0xc0de_0002) {
                fail("work group {d} of four wrote 0x{x:0>8} where 0xc0de0002 was asked for: either it never ran or it was told it was a different group", .{
                    i, f.answer(@intCast(i)),
                });
            }
        }
        // And nothing past the four, which is what says the dispatch stopped where it was told
        // to rather than running on into whatever the grouping arithmetic worked out.
        if (f.answer(4) != 0) {
            fail("a fifth work group wrote 0x{x:0>8}, where four were dispatched", .{f.answer(4)});
        }
        r.add("compute_groups", 4);
    }
}

/// Puts a compute shader and its uniforms where `computeConfig` says they are. A program ends at
/// the first word that is not an instruction, and `reset` has left zeros everywhere, so there is
/// nothing to terminate it with.
fn writeProgram(f: *Frame, program: []const scene42.qpu.Inst, uniforms: []const u32) void {
    for (program, 0..) |inst, i| {
        std.mem.writeInt(u64, f.buf[scene42.cs + @as(u32, @intCast(i)) * 8 ..][0..8], inst, .little);
    }
    for (uniforms, 0..) |w, i| {
        std.mem.writeInt(u32, f.buf[scene42.vs_unif + @as(u32, @intCast(i)) * 4 ..][0..4], w, .little);
    }
}

/// The seven registers for a dispatch of `groups` work groups of one invocation each, one group
/// to a supergroup. The counts sit in the top halves of the first three words and the offsets in
/// the bottom; a count of nought in any dimension is no work at all, so the unused two are one.
fn computeConfig(f: *const Frame, groups: u32) [7]u32 {
    return .{
        groups << 16,
        1 << 16,
        1 << 16,
        // A work group of one invocation, one work group to a supergroup, and one batch to a
        // supergroup -- which the field counts from zero. The top field is the last supergroup's
        // own number, so one less than there are.
        1 | (1 << 8) | (0 << 12) | ((groups - 1) << 20),
        // The number of batches, also counted from zero: one group of one invocation is one.
        groups - 1,
        f.base + scene42.cs,
        f.base + scene42.vs_unif,
    };
}

/// An ASTC texture read through the core, which is the one compressed format whose block says
/// for itself how its pixels are arranged. The decoding is checked against the reference decoder
/// in `src/vc4/astc.zig`; what this checks is the path a guest actually drives -- a format number
/// reaching the unit as the right block shape, sixteen bytes read for a block, the block next
/// door found sixteen bytes on, and the colour coming back through the shader.
///
/// Every block here is a void extent, which is ASTC for "this whole block is one colour". That
/// keeps the expected answer something a reader can check by eye rather than something only the
/// decoder knows, and it leaves the thing being tested the addressing rather than the unpacking.
fn v3d42Texture(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();
    var code: [32]scene42.qpu.Inst = undefined;

    const Case = struct {
        what: []const u8,
        format: u32,
        width: u32,
        height: u32,
        s: f32,
        t: f32,
        color: [4]u8,
        want0: u32,
        want1: u32,
    };
    const red = [4]u8{ 0xff, 0x00, 0x00, 0xff };
    const green = [4]u8{ 0x00, 0xff, 0x00, 0xff };
    const blue = [4]u8{ 0x00, 0x00, 0xff, 0xff };
    // Each colour is nought or 255 in every channel, which are exact as half floats: a value that
    // had to be rounded would make this a test of rounding rather than of which block was read.
    // A word comes back as red then green, and the next as blue then alpha.
    const red_lo: u32 = 0x0000_3c00;
    const red_hi: u32 = 0x3c00_0000;
    const green_lo: u32 = 0x3c00_0000;
    const green_hi: u32 = 0x3c00_0000;
    const blue_lo: u32 = 0x0000_0000;
    const blue_hi: u32 = 0x3c00_3c00;

    const cases = [_]Case{
        // One block covering the whole picture: the narrowest shape, and the one a driver reaches
        // for first.
        .{ .what = "a 4x4 block's colour", .format = 64, .width = 4, .height = 4, .s = 0.5, .t = 0.5, .color = red, .want0 = red_lo, .want1 = red_hi },
        // Eight wide of 4x4 blocks is two blocks across, so a coordinate past the middle is in the
        // second -- sixteen bytes on, which is where a sixteen-byte texel at (1, 0) sits. A unit
        // that took the block size from somewhere else would read the first block for both.
        .{ .what = "the first of two blocks side by side", .format = 64, .width = 8, .height = 4, .s = 0.125, .t = 0.5, .color = red, .want0 = red_lo, .want1 = red_hi },
        .{ .what = "the second of two blocks side by side", .format = 64, .width = 8, .height = 4, .s = 0.625, .t = 0.5, .color = red, .want0 = green_lo, .want1 = green_hi },
        // The widest shape there is. A 12x12 block covering a 12x12 picture puts every pixel in
        // the one block, so a shape read as anything narrower would run off the end of it.
        .{ .what = "a 12x12 block, the widest shape", .format = 77, .width = 12, .height = 12, .s = 0.75, .t = 0.75, .color = blue, .want0 = blue_lo, .want1 = blue_hi },
        // And one of the oblong shapes, where the two dimensions differ: a decoder that used the
        // width for both would find the wrong pixel inside the block and, worse, the wrong block.
        .{ .what = "a 10x5 block, whose sides differ", .format = 72, .width = 10, .height = 5, .s = 0.5, .t = 0.5, .color = green, .want0 = green_lo, .want1 = green_hi },
    };

    for (cases, 0..) |c, i| {
        f.reset();
        const b: scene42.Builder = .{ .buf = f.buf, .base = f.base };

        // Two void extent blocks, the second always a different colour from the first, so that
        // reading the wrong block says so rather than giving the right answer for a wrong reason.
        const colors = [2][4]u8{ c.color, if (std.mem.eql(u8, &c.color, &green)) red else green };
        for (colors, 0..) |col, blk| {
            const at = scene42.texels + @as(u32, @intCast(blk)) * 16;
            // Bits 0 to 8 are the void extent's own pattern and bit 9 clear says LDR; bits 12 to
            // 63 are the four extent coordinates, all ones for "no extent recorded"; and the
            // colour sits in the top two words as UNORM16, of which the chip keeps the high byte.
            const words = [4]u32{
                0xffff_fdfc,
                0xffff_ffff,
                (@as(u32, col[1]) << 24) | (@as(u32, col[0]) << 8),
                (@as(u32, col[3]) << 24) | (@as(u32, col[2]) << 8),
            };
            for (words, 0..) |w, k| {
                std.mem.writeInt(u32, f.buf[at + @as(u32, @intCast(k)) * 4 ..][0..4], w, .little);
            }
        }

        scene42.textureRecord(b, scene42.tex_state, .{
            .base = f.base + scene42.texels,
            .width = c.width,
            .height = c.height,
            .format = c.format,
        });
        scene42.samplerRecord(b, scene42.sampler_state, .{
            .mag_nearest = true,
            .min_nearest = true,
            .wrap_s = 1,
            .wrap_t = 1,
        });

        // Both half-float words enabled: the field is a mask of which words come back,
        // not a count of them.
        const p0 = (f.base + scene42.tex_state) | 3;
        const p1 = f.base + scene42.sampler_state;
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = scene42.samplingShader(&code),
            .fs_uniforms = &.{
                @bitCast(c.s),
                @bitCast(c.t),
                p0,
                p1,
                f.answerAddr(0),
                f.answerAddr(1),
            },
        }));

        if (f.answer(0) != c.want0 or f.answer(1) != c.want1) {
            fail("{s}: the unit answered 0x{x:0>8} 0x{x:0>8}, where 0x{x:0>8} 0x{x:0>8} was asked for", .{
                c.what, f.answer(0), f.answer(1), c.want0, c.want1,
            });
        }
        r.add("astc_case", i);
    }
}

/// A compressed picture the size a shell's background is, read through the unit the way a shell
/// reads it. The texture tests above are all a few texels across, which is small enough to be
/// kept in the lineartile arrangement, and they all ask for the nearest texel. A real background
/// is wide enough to be kept in full UIF and is read with the filters blended, and neither of
/// those had ever been through the guest -- so the whole of the arrangement a shell's pictures
/// actually arrive in went unchecked from the guest's side.
fn v3d42Etc1(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();
    var code: [32]scene42.qpu.Inst = undefined;

    // Eight colours, each channel either full or as near nought as an ETC1 block reaches. A block
    // says which it is in its two base colours; every pixel takes the first modifier of plus two,
    // so a nibble of fifteen saturates to 255 and one of nought comes out at 2.
    //
    // The words are what the shader hands back: two channels to a word as half floats, red then
    // green and then blue then alpha. 0x3c00 is one and 0x2004 is two over 255 -- worked out
    // away from the chip rather than by asking it, so this says what the answer should be rather
    // than what the model happens to give.
    const Hue = struct { nibbles: [3]u4, want0: u32, want1: u32 };
    const hues = [8]Hue{
        .{ .nibbles = .{ 0, 0, 0 }, .want0 = 0x2004_2004, .want1 = 0x3c00_2004 },
        .{ .nibbles = .{ 15, 0, 0 }, .want0 = 0x2004_3c00, .want1 = 0x3c00_2004 },
        .{ .nibbles = .{ 0, 15, 0 }, .want0 = 0x3c00_2004, .want1 = 0x3c00_2004 },
        .{ .nibbles = .{ 0, 0, 15 }, .want0 = 0x2004_2004, .want1 = 0x3c00_3c00 },
        .{ .nibbles = .{ 15, 15, 0 }, .want0 = 0x3c00_3c00, .want1 = 0x3c00_2004 },
        .{ .nibbles = .{ 15, 0, 15 }, .want0 = 0x2004_3c00, .want1 = 0x3c00_3c00 },
        .{ .nibbles = .{ 0, 15, 15 }, .want0 = 0x3c00_2004, .want1 = 0x3c00_3c00 },
        .{ .nibbles = .{ 15, 15, 15 }, .want0 = 0x3c00_3c00, .want1 = 0x3c00_3c00 },
    };

    f.reset();
    const b: scene42.Builder = .{ .buf = f.buf, .base = f.base };

    // Thirty-two blocks square. Each one's colour comes from where it sits, by a step that is odd
    // against both the eight-block width of a UIF block and the four-block height, so that a
    // lookup landing on a neighbouring block, the next microtile or the next block row finds a
    // different colour rather than the same one.
    var by: u32 = 0;
    while (by < 32) : (by += 1) {
        var bx: u32 = 0;
        while (bx < 32) : (bx += 1) {
            const n = hues[(bx + by * 5) % 8].nibbles;
            const at = scene42.texels + etc1UifOffset(bx, by);
            // Individual mode, both halves the same colour, tables nought, no flip, and every
            // pixel index clear.
            f.buf[at + 0] = @as(u8, n[0]) << 4 | n[0];
            f.buf[at + 1] = @as(u8, n[1]) << 4 | n[1];
            f.buf[at + 2] = @as(u8, n[2]) << 4 | n[2];
            @memset(f.buf[at + 3 ..][0..5], 0);
        }
    }

    scene42.textureRecord(b, scene42.tex_state, .{
        .base = f.base + scene42.texels,
        .width = 128,
        .height = 128,
        .format = 32,
        // What a shell asks for: the three colour channels as they are and alpha held at one,
        // since a compressed RGB picture carries no alpha of its own.
        .swizzle = .{ 2, 3, 4, 1 },
        .level_0_strictly_uif = true,
    });
    // Blended both ways, which is every driver's default and what the tests above never set.
    scene42.samplerRecord(b, scene42.sampler_state, .{
        .mag_nearest = false,
        .min_nearest = false,
        .wrap_s = 1,
        .wrap_t = 1,
    });

    // The top-left pixel of blocks spread over the grid: the first UIF block, the one beside it,
    // the two that pick the microtiles of a UIF block apart, the next block row, the next group of
    // four, and the far corner.
    const at = [_][2]u32{ .{ 0, 0 }, .{ 1, 0 }, .{ 5, 0 }, .{ 0, 2 }, .{ 8, 0 }, .{ 0, 4 }, .{ 31, 31 } };
    for (at, 0..) |blk, i| {
        const x = blk[0] * 4;
        const y = blk[1] * 4;
        const hue = hues[(blk[0] + blk[1] * 5) % 8];

        scene42.textureRecord(b, scene42.tex_state, .{
            .base = f.base + scene42.texels,
            .width = 128,
            .height = 128,
            .format = 32,
            .swizzle = .{ 2, 3, 4, 1 },
            .level_0_strictly_uif = true,
        });

        // Both half-float words enabled: the field is a mask of which words come back,
        // not a count of them.
        const p0 = (f.base + scene42.tex_state) | 3;
        const p1 = f.base + scene42.sampler_state;
        // Half a texel in, so a blended lookup sits on the texel's own centre and weighs the
        // three beside it at nothing: the answer is that texel and not an average.
        const s: f32 = (@as(f32, @floatFromInt(x)) + 0.5) / 128.0;
        const t: f32 = (@as(f32, @floatFromInt(y)) + 0.5) / 128.0;
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, 0xff20_4080, 0xff80_1008, .{
            .fs_code = scene42.samplingShader(&code),
            .fs_uniforms = &.{
                @bitCast(s),
                @bitCast(t),
                p0,
                p1,
                f.answerAddr(0),
                f.answerAddr(1),
            },
        }));

        if (f.answer(0) != hue.want0 or f.answer(1) != hue.want1) {
            fail("block ({d}, {d}): the unit answered 0x{x:0>8} 0x{x:0>8}, where 0x{x:0>8} 0x{x:0>8} was asked for", .{
                blk[0], blk[1], f.answer(0), f.answer(1), hue.want0, hue.want1,
            });
        }
        r.add("etc1_block", i);
    }
}

/// Where a block of a 128-by-128 ETC1 picture sits in the UIF arrangement. Worked out here from
/// the shape of it rather than by calling the model, so that the test says where the chip would
/// look: UIF blocks of eight blocks by four, in groups of four columns that run the full height
/// of the picture before the next group starts, and four microtiles inside each.
fn etc1UifOffset(bx: u32, by: u32) u32 {
    const ub_x = bx / 8;
    const ub_y = by / 4;
    const in_x = bx % 8;
    const in_y = by % 4;
    // Thirty-two block rows, four to a UIF block, is eight of them down the picture.
    const id = (ub_x / 4) * (8 * 4) + ub_y * 4 + ub_x % 4;
    const in_block = (if (in_y >= 2) @as(u32, 128) else 0) + (if (in_x >= 4) @as(u32, 64) else 0);
    return id * 256 + in_block + (in_x % 4) * 8 + (in_y % 2) * 32;
}

/// The fixed-function state a frame carries: blending, the write mask, the depth and stencil
/// tests, and the primitive the vertices are read as. One test rather than four, because each is
/// the same frame submitted again with one packet changed, and the checking is the same too.
///
/// The colours for the blending cases add channel by channel without carrying into one another,
/// which makes the blended answer the sum of the two words whatever order the channels sit in.
fn v3d42Fixed(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const color: u32 = 0x1020_3040;
    const clear: u32 = 0x0102_0304;

    const Case = struct {
        what: []const u8,
        opts: scene42.Options,
        want: u32,
    };
    const cases = [_]Case{
        // Nothing turned on: the fragment replaces what was there, which is what every other
        // frame in this file relies on without saying so.
        .{ .what = "a draw with nothing turned on replaces the pixel", .opts = .{}, .want = color },
        // One and one with the add mode is the sum of the two. A frame begins with the master
        // switch already on -- that is the core's own state at the start, not something a driver
        // has to ask for -- so the enables packet and a configuration are enough.
        .{
            .what = "a blend of one and one adds the fragment to what was there",
            .opts = .{ .blend = .{ .color_src = 1, .color_dst = 1, .alpha_src = 1, .alpha_dst = 1 } },
            .want = color + clear,
        },
        // A set bit keeps the channel, so all four set keep the whole pixel -- and asking for all
        // four rather than some makes this independent of which channel is which.
        .{ .what = "a write mask over every channel leaves the pixel alone", .opts = .{ .write_mask = 0xf }, .want = clear },
        .{ .what = "a write mask over no channel leaves the write alone", .opts = .{ .write_mask = 0 }, .want = color },
        // The two tests that need no buffer to have been set up: never throws every fragment
        // away and always keeps every one. A core that reads neither field draws both the same.
        .{ .what = "a depth test of always keeps the fragment", .opts = .{ .cfg = .{ .depth_test = 7 } }, .want = color },
        .{ .what = "a depth test of never throws it away", .opts = .{ .cfg = .{ .depth_test = 0 } }, .want = clear },
        .{
            .what = "a stencil test of never throws it away",
            .opts = .{ .cfg = .{ .stencil = true }, .stencil = .{ .func = 0 } },
            .want = clear,
        },
        // The stencil packet without the master switch is no stencil test at all: a fragment the
        // test would have thrown away survives.
        .{ .what = "a stencil configured but not switched on tests nothing", .opts = .{ .stencil = .{ .func = 0 } }, .want = color },
    };

    for (cases, 0..) |c, i| {
        f.reset();
        f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, color, clear, c.opts));
        const got = f.pixel(20, 20);
        if (got != c.want) {
            fail("{s}: the pixel is 0x{x:0>8}, where 0x{x:0>8} was asked for", .{ c.what, got, c.want });
        }
        // And a pixel the triangle never reached, so that a frame which filled everything is not
        // mistaken for one that did any of this correctly.
        if (f.pixel(100, 100) != clear) fail("{s}: a pixel outside the triangle was drawn over", .{c.what});
        r.add("fixed_case", i);
    }

    // The primitive modes, where the same run of vertices is read as points, as lines, or as a
    // strip of triangles rather than as separate ones.
    const points = [_][2]i32{ .{ 32, 32 }, .{ 96, 32 }, .{ 32, 96 }, .{ 96, 96 } };
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &points, color, clear, .{ .prim = 0, .point_size = 8.0 }));
    for (points) |pt| {
        const at = f.pixel(@intCast(pt[0]), @intCast(pt[1]));
        if (at != color) fail("a point at {d},{d} was not drawn: the pixel is 0x{x:0>8}", .{ pt[0], pt[1], at });
    }
    // The middle of the four, which no point of this size reaches.
    if (f.pixel(64, 64) != clear) fail("the gap between the points was drawn over", .{});

    // A line across the middle, which covers its own midpoint and nothing a long way off it.
    const line = [_][2]i32{ .{ 16, 64 }, .{ 112, 64 } };
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &line, color, clear, .{ .prim = 1, .line_width = 4.0 }));
    if (f.pixel(64, 64) != color) fail("the middle of the line was not drawn", .{});
    if (f.pixel(64, 16) != clear) fail("a pixel well off the line was drawn", .{});

    // Four vertices as a strip, which is two triangles sharing an edge. Read as separate
    // triangles the same four make one and a leftover, leaving the far corner clear -- so that
    // corner is what tells the two readings apart.
    const strip = [_][2]i32{ .{ 8, 8 }, .{ 120, 8 }, .{ 8, 120 }, .{ 120, 120 } };
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &strip, color, clear, .{ .prim = 5 }));
    if (f.pixel(100, 100) != color) fail("the strip's second triangle was not drawn", .{});
    r.add("prims", 3);
}

/// The clip window and multisampling, the two things a frame says about the whole of itself
/// rather than about one draw.
///
/// The window was read by the control-list reader and then dropped on the floor: a driver's
/// scissor did nothing at all, and the frame it got back was simply wrong. Multisampling halves
/// a tile each way, so a frame asking for it takes four times as many tiles, and the store folds
/// the four samples of a pixel back into the one word it writes.
fn v3d42Frame(p: Params, r: *Result) void {
    _ = p;
    var f = Frame.open();
    defer f.close();

    const color: u32 = 0xff20_4080;
    const clear: u32 = 0xff80_1008;

    // The window covers the triangle's own top-left corner and nothing else, so a pixel the
    // triangle covers outside it says whether the window was obeyed. 20,20 is inside both; 60,20
    // is inside the triangle and outside the window.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, color, clear, .{
        .clip = .{ 0, 0, 40, 40 },
    }));
    expectPixel(&f, 20, 20, color, "a pixel the window holds");
    expectPixel(&f, 60, 20, clear, "a pixel the triangle covers and the window does not");
    expectPixel(&f, 20, 60, clear, "a pixel below the window");
    r.add("clipped", 1);

    // A window over the whole frame draws what no window at all draws: the same frame, so that
    // the window being obeyed is not confused with the window throwing everything away.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, color, clear, .{
        .clip = .{ 0, 0, scene42.width, scene42.height },
    }));
    expectPixel(&f, 20, 20, color, "a pixel inside a window over the whole frame");
    expectPixel(&f, 60, 20, color, "a pixel the triangle covers, with the window over everything");
    r.add("unclipped", 1);

    // Multisampled, the same triangle still covers its middle and still misses what it misses.
    // What it gains is edges: a pixel the edge passes through holds some of its samples and not
    // others, so the store folds it into a colour that is neither the triangle's nor the clear.
    f.reset();
    f.submit(scene42.buildWith(f.buf, f.base, &wide_triangle, color, clear, .{
        .multisample = true,
        // The rasteriser has to be told to spread the samples as well: the two configurations
        // above only say the buffer holds four of them.
        .cfg = .{ .oversample = 1 },
    }));
    expectPixel(&f, 20, 20, color, "a multisampled pixel well inside the triangle");
    expectPixel(&f, 100, 100, clear, "a multisampled pixel well outside it");

    // Along the long edge, which runs corner to corner, pixels have to be part covered: some of
    // their four samples fall inside the triangle and some outside, and the store averages them
    // into a colour that is neither the triangle's nor the clear. A frame that ignored the extra
    // samples would have none of those, every pixel being wholly one or the other.
    //
    // A blend is looked for across the whole frame rather than along a line of its own working
    // out, so that the test is about the samples and not about which side of the edge a
    // particular pixel centre falls.
    var blended: u32 = 0;
    for (0..scene42.height) |y| {
        for (0..scene42.width) |x| {
            const px = f.pixel(@intCast(x), @intCast(y));
            if (px != color and px != clear) blended += 1;
        }
    }
    // The edge runs about 110 pixels corner to corner, so a working resolve blends dozens.
    if (blended < 20) {
        fail("only {d} pixels of the frame were part covered: the four samples of a pixel are not being spread", .{blended});
    }

    r.add("edge_px", blended);
}

/// The other half of a VideoCore VI: the display. Asks the vc4 driver's card what outputs the
/// board has, which socket a monitor is in, and what modes that monitor offers -- which it can
/// only know from an EDID read over the socket's own DDC bus.
fn vc4Card(p: Params, r: *Result) void {
    _ = p;
    const start = now();
    const fd = openDriverCard("vc4");
    defer _ = linux.close(fd);
    r.add("card_us", now() - start);

    var res: CardRes = .{};
    must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");
    const crtcs = res.count_crtcs;
    var connector_ids: [8]u32 = undefined;
    res.count_crtcs = 0;
    res.count_encoders = 0;
    res.count_fbs = 0;
    res.count_connectors = @min(res.count_connectors, connector_ids.len);
    res.connector_id_ptr = @intFromPtr(&connector_ids);
    must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");
    if (res.count_connectors == 0) fail("the card has no connectors", .{});

    var connected: u32 = 0;
    var mode_count: u32 = 0;
    var width: u32 = 0;
    var height: u32 = 0;
    var edid_bytes: u32 = 0;
    for (connector_ids[0..res.count_connectors]) |id| {
        var conn: GetConnector = .{ .connector_id = id };
        must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
        if (conn.connection != 1) continue; // 1 is connected, 2 disconnected, 3 unknown
        connected += 1;
        if (conn.count_modes == 0) continue;
        var modes: [32]ModeInfo = undefined;
        var prop_ids: [64]u32 = undefined;
        var prop_vals: [64]u64 = undefined;
        conn.count_modes = @min(conn.count_modes, modes.len);
        conn.count_props = @min(conn.count_props, prop_ids.len);
        conn.count_encoders = 0;
        conn.modes_ptr = @intFromPtr(&modes);
        conn.props_ptr = @intFromPtr(&prop_ids);
        conn.prop_values_ptr = @intFromPtr(&prop_vals);
        must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
        mode_count = conn.count_modes;
        width = modes[0].hdisplay;
        height = modes[0].vdisplay;
        edid_bytes = connectorEdid(fd, prop_ids[0..conn.count_props], prop_vals[0..conn.count_props]);
    }
    if (connected == 0) fail("no output says anything is plugged into it", .{});
    // The kernel makes up a handful of standard modes for a connected output whose EDID it could
    // not read, so a mode count alone proves nothing: the blob it kept is the proof.
    if (edid_bytes == 0) fail("no EDID came back over the socket's DDC bus", .{});
    if (mode_count == 0) fail("the monitor offered no mode", .{});

    r.add("vc4_crtcs", crtcs);
    r.add("vc4_connectors", res.count_connectors);
    r.add("vc4_connected", connected);
    r.add("vc4_modes", mode_count);
    r.add("vc4_edid_bytes", edid_bytes);
    r.add("vc4_width", width);
    r.add("vc4_height", height);
}

/// A modeset on a 64-bit board: the display driver given a mode, a framebuffer and a CRTC, which
/// is what puts a picture up. Everything the earlier boards do here goes through a VideoCore IV's
/// own buffer calls, which a VideoCore VI does not have, so this asks KMS for a dumb buffer.
fn modeset64(p: Params, r: *Result) void {
    _ = p;
    const fd = openDriverCard("vc4");
    defer _ = linux.close(fd);

    var res: CardRes = .{};
    must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");
    var crtc_ids: [8]u32 = undefined;
    var connector_ids: [8]u32 = undefined;
    res.count_encoders = 0;
    res.count_fbs = 0;
    res.count_crtcs = @min(res.count_crtcs, crtc_ids.len);
    res.count_connectors = @min(res.count_connectors, connector_ids.len);
    res.crtc_id_ptr = @intFromPtr(&crtc_ids);
    res.connector_id_ptr = @intFromPtr(&connector_ids);
    must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");

    for (connector_ids[0..res.count_connectors]) |id| {
        var conn: GetConnector = .{ .connector_id = id };
        must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
        if (conn.connection != 1 or conn.count_modes == 0) continue;
        var modes: [32]ModeInfo = undefined;
        var enc_ids: [8]u32 = undefined;
        conn.count_modes = @min(conn.count_modes, modes.len);
        conn.count_encoders = @min(conn.count_encoders, enc_ids.len);
        conn.count_props = 0;
        conn.modes_ptr = @intFromPtr(&modes);
        conn.encoders_ptr = @intFromPtr(&enc_ids);
        must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
        const mode = modes[0];

        // The CRTC its encoder drives: each HDMI socket has a pixelvalve of its own.
        var crtc: u32 = 0;
        for (enc_ids[0..conn.count_encoders]) |enc_id| {
            var enc: GetEncoder = .{ .encoder_id = enc_id };
            if (ioctl(fd, drmIowr(0xA6, GetEncoder), &enc) != .SUCCESS) continue;
            if (enc.possible_crtcs == 0) continue;
            for (crtc_ids[0..res.count_crtcs], 0..) |crtc_id, bit| {
                if (enc.possible_crtcs & (@as(u32, 1) << @intCast(bit)) != 0) {
                    crtc = crtc_id;
                    break;
                }
            }
            if (crtc != 0) break;
        }
        if (crtc == 0) fail("the connected output has no CRTC it can drive", .{});

        var dumb: CreateDumb = .{ .width = mode.hdisplay, .height = mode.vdisplay, .bpp = 32 };
        must(ioctl(fd, drmIowr(0xB2, CreateDumb), &dumb), "MODE_CREATE_DUMB");
        var map: MapDumb = .{ .handle = dumb.handle };
        must(ioctl(fd, drmIowr(0xB3, MapDumb), &map), "MODE_MAP_DUMB");
        const size: usize = @intCast(dumb.size);
        const addr = linux.mmap(null, size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .SHARED }, fd, @intCast(map.offset));
        if (linux.errno(addr) != .SUCCESS) fail("mmap of a dumb buffer: {s}", .{@tagName(linux.errno(addr))});
        const pixels = @as([*]u32, @ptrFromInt(addr))[0 .. size / 4];
        for (pixels) |*px| px.* = 0x00ff8000; // one flat colour, so a blank screen is a failure

        var cmd: FbCmd2 = .{ .width = mode.hdisplay, .height = mode.vdisplay, .pixel_format = drm_format_xrgb8888 };
        cmd.handles[0] = dumb.handle;
        cmd.pitches[0] = dumb.pitch;
        must(ioctl(fd, drmIowr(0xB8, FbCmd2), &cmd), "MODE_ADDFB2");

        var conn_id = id;
        var set: SetCrtc = .{ .set_connectors_ptr = @intFromPtr(&conn_id), .count_connectors = 1, .crtc_id = crtc, .fb_id = cmd.fb_id, .mode = mode };
        const start = now();
        must(ioctl(fd, drmIowr(0xA2, SetCrtc), &set), "MODE_SETCRTC");
        r.add("modeset_us", now() - start);

        // Then a page flip, which asks for the buffer to be swapped at the end of a frame and for
        // word of it afterwards. The word comes from the scanout generator's own interrupt and
        // from nothing else, so a flip that is never answered means no frame ever ends.
        var flip: PageFlip = .{ .crtc_id = crtc, .fb_id = cmd.fb_id, .flags = page_flip_event };
        must(ioctl(fd, drmIowr(0xB0, PageFlip), &flip), "MODE_PAGE_FLIP");
        r.add("flip_us", awaitFlip(fd));

        r.add("kms_width", mode.hdisplay);
        r.add("kms_height", mode.vdisplay);
        r.add("kms_clock_khz", mode.clock);
        return;
    }
    fail("no connected output to set a mode on", .{});
}

/// Waits for the flip-complete event a page flip promised, and says how long it took. A display
/// running at 60 Hz answers within a frame; two seconds of nothing means the end of a frame is
/// never reported, which is what a scanout generator whose interrupt goes nowhere looks like.
fn awaitFlip(fd: i32) u64 {
    const start = now();
    var buf: [128]u8 = undefined;
    var tries: usize = 0;
    while (tries < 2000) : (tries += 1) {
        const rc = linux.read(fd, &buf, buf.len);
        if (linux.errno(rc) == .SUCCESS and rc >= 8) {
            if (std.mem.readInt(u32, buf[0..4], .little) == drm_event_flip_complete) return now() - start;
            continue;
        }
        const ts: linux.timespec = .{ .sec = 0, .nsec = 1_000_000 };
        _ = linux.nanosleep(&ts, null);
    }
    fail("the display never reported the end of a frame, so a page flip went unanswered", .{});
}

/// How many bytes of EDID the kernel kept for a connector, which is zero unless the monitor
/// answered for one. The first block starts with a fixed eight-byte header, so a blob that does
/// not begin with it did not come from a monitor.
fn connectorEdid(fd: i32, prop_ids: []const u32, prop_vals: []const u64) u32 {
    for (prop_ids, prop_vals) |id, value| {
        var prop: GetProperty = .{ .prop_id = id };
        if (ioctl(fd, drmIowr(0xAA, GetProperty), &prop) != .SUCCESS) continue;
        const name = std.mem.sliceTo(&prop.name, 0);
        if (!std.mem.eql(u8, name, "EDID")) continue;
        if (value == 0) return 0; // the property is there, but holds no blob
        var blob: GetBlob = .{ .blob_id = @intCast(value) };
        if (ioctl(fd, drmIowr(0xAC, GetBlob), &blob) != .SUCCESS) return 0;
        if (blob.length < 128) return 0;
        var bytes: [256]u8 = undefined;
        blob.length = @min(blob.length, bytes.len);
        blob.data = @intFromPtr(&bytes);
        must(ioctl(fd, drmIowr(0xAC, GetBlob), &blob), "MODE_GETPROPBLOB");
        const header = [_]u8{ 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00 };
        if (!std.mem.eql(u8, bytes[0..8], &header)) {
            fail("the EDID the kernel read does not start like one", .{});
        }
        return blob.length;
    }
    return 0;
}

/// Opens the card a named driver claimed, waiting (up to 10 s) for it to appear. A Pi 4 runs two
/// of them -- vc4 for the display and v3d for the 3D core -- and they are handed their minor
/// numbers in whatever order they bind, so neither can be counted on to be card0.
fn openDriverCard(want: []const u8) i32 {
    const cards = [_][:0]const u8{
        "/dev/dri/card0",
        "/dev/dri/card1",
        "/dev/dri/card2",
        "/dev/dri/card3",
    };
    var tries: usize = 0;
    while (true) : (tries += 1) {
        for (cards) |path| {
            const rc = linux.open(path, .{ .ACCMODE = .RDWR, .CLOEXEC = true, .NONBLOCK = true }, 0);
            if (linux.errno(rc) != .SUCCESS) continue;
            const fd: i32 = @intCast(rc);
            var name: [16]u8 = @splat(0);
            var version: DrmVersion = .{ .name_len = name.len, .name = @intFromPtr(&name) };
            if (ioctl(fd, drmIowr(0x00, DrmVersion), &version) == .SUCCESS and
                std.mem.eql(u8, name[0..version.name_len], want)) return fd;
            _ = linux.close(fd);
        }
        if (tries == 1000) fail("no /dev/dri card is {s}'s", .{want});
        const ts: linux.timespec = .{ .sec = 0, .nsec = 10_000_000 };
        _ = linux.nanosleep(&ts, null);
    }
}

/// One of the V3D driver's parameters, which for the identity ones is the register read back.
fn v3dParam(fd: i32, param: u32) u64 {
    var arg: V3dGetParam = .{ .param = param };
    must(ioctl(fd, drmIowr(0x44, V3dGetParam), &arg), "V3D_GET_PARAM");
    return arg.value;
}

/// Ethernet round trips: the board asks the virtual network's gateway for the time, over and over,
/// waiting for each answer before it asks again. Nothing outside the simulated board takes part --
/// the gateway answers SNTP itself -- so what this measures is FauxPi's Ethernet and the whole path
/// through it: the descriptor rings, the interrupt that says a frame has arrived, and the frames
/// themselves, each way. The kernel has already brought the interface up and taken an address from
/// that same gateway (`ip=dhcp` on the command line), so a board that reaches this test at all has
/// a link; what the test adds is traffic, and enough of it to come round the rings more than once.
fn network(p: Params, r: *Result) void {
    const n = p.amount(200);
    const rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
    if (linux.errno(rc) != .SUCCESS) fail("no UDP socket: {s}", .{@tagName(linux.errno(rc))});
    const fd: i32 = @intCast(rc);
    defer _ = linux.close(fd);

    // An answer that never comes must not hang the run: it is counted as lost instead, and a run
    // of them gives up rather than waiting out every request, which would outlast the runner's own
    // timeout and leave a silent board instead of a reason.
    const timeout: linux.timeval = .{ .sec = 1, .usec = 0 };
    _ = linux.setsockopt(fd, linux.SOL.SOCKET, linux.SO.RCVTIMEO, @ptrCast(&timeout), @sizeOf(linux.timeval));

    // 10.0.2.2 is the gateway of the virtual network every FauxPi board is on, and 123 the port its
    // own SNTP server answers on.
    const addr: linux.sockaddr.in = .{
        .port = std.mem.nativeToBig(u16, 123),
        .addr = @bitCast([4]u8{ 10, 0, 2, 2 }),
    };

    // An SNTP client's request: leap 0, version 4, mode 3, and nothing else to say.
    var request: [48]u8 = @splat(0);
    request[0] = 0x23;
    var reply: [48]u8 = undefined;
    var answered: u64 = 0;
    var lost: u64 = 0;
    for (0..n) |_| {
        const sent = linux.sendto(fd, &request, request.len, 0, @ptrCast(&addr), @sizeOf(linux.sockaddr.in));
        if (linux.errno(sent) != .SUCCESS) fail("sendto: {s}", .{@tagName(linux.errno(sent))});
        const got = linux.recvfrom(fd, &reply, reply.len, 0, null, null);
        if (linux.errno(got) != .SUCCESS) {
            lost += 1;
            if (lost == 5) break;
            continue;
        }
        answered += 1;
    }
    if (answered == 0) fail("the gateway answered none of the first {d} requests", .{lost});
    r.add("round_trips", answered);
    r.add("lost", lost);
    r.add("bytes", (answered + lost) * request.len + answered * reply.len);
}

/// Opens the keyboard's input device, waiting for it to appear. Which `/dev/input/event*` it is
/// cannot be assumed: a board's own devices are there too -- a Pi 4's two HDMI sockets each put a
/// jack detector in front of the keyboard -- so each is opened and asked its name.
///
/// Bounded the way `openCard` is: a device that has not turned up in ten seconds is not going to,
/// and saying so beats leaving the boot to the runner's watchdog, which can only report that the
/// test never finished.
fn openKeyboard() i32 {
    // EVIOCGNAME(64): what the driver calls the device, which is the only way to tell them apart.
    const EVIOCGNAME: u32 = (2 << 30) | (64 << 16) | ('E' << 8) | 0x06;
    var tries: usize = 0;
    while (true) : (tries += 1) {
        for (0..16) |i| {
            var path: [24:0]u8 = @splat(0);
            _ = std.fmt.bufPrint(&path, "/dev/input/event{d}", .{i}) catch unreachable;
            const rc = linux.open(&path, .{ .ACCMODE = .RDONLY, .CLOEXEC = true, .NONBLOCK = true }, 0);
            if (linux.errno(rc) != .SUCCESS) continue;
            const fd: i32 = @intCast(rc);
            var buf: [64]u8 = @splat(0);
            if (linux.errno(linux.ioctl(fd, EVIOCGNAME, @intFromPtr(&buf))) == .SUCCESS and
                std.mem.indexOf(u8, &buf, "Keyboard") != null)
            {
                return fd;
            }
            _ = linux.close(fd);
        }
        if (tries == 1000) fail("no keyboard in /dev/input", .{});
        const ts: linux.timespec = .{ .sec = 0, .nsec = 10_000_000 };
        _ = linux.nanosleep(&ts, null);
    }
}

/// Takes a key press from the keyboard plugged into the board. Everything between the key and
/// here is under test: the PCI Express link, the xHCI controller behind it, the rings the driver
/// drives it with, and the HID device on one of its root ports.
///
/// Nobody is at the keys of a headless run, so FauxPi types for us: the runner passes `--type`,
/// and FauxPi sends the text once the guest has the keyboard open.
fn usbInput(p: Params, r: *Result) void {
    _ = p;
    const fd = openKeyboard();
    // What the kernel delivers for each event: when, what kind, which code, and what it did. The
    // time is two longs, so this is 16 bytes on a 32-bit kernel and 24 on a 64-bit one, which is
    // why it is written in terms of `usize` rather than either.
    const Event = extern struct { time: [2]usize, kind: u16, code: u16, value: i32 };
    const EV_KEY = 1;

    var presses: u64 = 0;
    var code: u64 = 0;
    const deadline = now() + 10_000_000;
    while (presses == 0) {
        var pfd = [1]linux.pollfd{.{ .fd = fd, .events = linux.POLL.IN, .revents = 0 }};
        _ = linux.poll(&pfd, 1, 1000);
        var buf: [16 * @sizeOf(Event)]u8 = undefined;
        const rc = linux.read(fd, &buf, buf.len);
        if (linux.errno(rc) == .SUCCESS and rc > 0) {
            var off: usize = 0;
            while (off + @sizeOf(Event) <= rc) : (off += @sizeOf(Event)) {
                const e: *align(1) const Event = @ptrCast(&buf[off]);
                if (e.kind == EV_KEY and e.value == 1) {
                    presses += 1;
                    code = e.code;
                }
            }
        }
        if (now() > deadline) fail("no key came from the USB keyboard in ten seconds", .{});
    }
    r.add("presses", presses);
    r.add("key", code);
}

/// Opens the card's block device, waiting for it to appear the way `openCard` does: the card is
/// found and sized by a thread of the kernel's own, so it is not there the moment init runs.
fn openSdCard() i32 {
    var tries: usize = 0;
    while (true) : (tries += 1) {
        const rc = linux.open("/dev/mmcblk0", .{ .ACCMODE = .RDWR, .CLOEXEC = true }, 0);
        if (linux.errno(rc) == .SUCCESS) return @intCast(rc);
        if (tries == 1000) fail("no /dev/mmcblk0: {s}", .{@tagName(linux.errno(rc))});
        const ts: linux.timespec = .{ .sec = 0, .nsec = 10_000_000 };
        _ = linux.nanosleep(&ts, null);
    }
}

/// The temperature the board reports. Two sensors do that, depending on the board: a BCM2835's
/// own, among its peripherals, and a BCM2711's, which is a corner of the AVS monitor out on the
/// SCB bus. Linux puts either behind the same thermal zone, and while a sensor says its reading
/// cannot be believed it answers every read with an error and then disables the zone for good.
fn temperature(_: Params, r: *Result) void {
    var path: [48:0]u8 = @splat(0);
    var fd: i32 = -1;
    var zone: u64 = 0;
    while (zone < 4) : (zone += 1) {
        _ = std.fmt.bufPrint(&path, "/sys/class/thermal/thermal_zone{d}/temp", .{zone}) catch unreachable;
        const rc = linux.open(&path, .{ .ACCMODE = .RDONLY, .CLOEXEC = true }, 0);
        if (linux.errno(rc) == .SUCCESS) {
            fd = @intCast(rc);
            break;
        }
    }
    if (fd < 0) fail("no thermal zone: the kernel found no sensor on this board", .{});
    defer _ = linux.close(fd);

    // The read is where a sensor that cannot be believed shows up: the driver answers it with an
    // error rather than a number.
    var buf: [32]u8 = undefined;
    const got = linux.read(fd, &buf, buf.len);
    if (linux.errno(got) != .SUCCESS or got == 0) {
        fail("thermal_zone{d}: {s}", .{ zone, @tagName(linux.errno(got)) });
    }
    const text = std.mem.trim(u8, buf[0..@intCast(got)], " \n");
    const milli = std.fmt.parseInt(i32, text, 10) catch fail("thermal_zone{d} said '{s}'", .{ zone, text });

    // The temperature FauxPi gives a board, within what the sensor's own resolution loses. It is
    // held this close on purpose: the code a sensor reports is read back against coefficients its
    // own chip's device tree gives, and a code worked out against another chip's lands several
    // degrees out -- which a range wide enough for a real room would let through.
    if (@abs(milli - 42_000) > 1_000) fail("the board says it is {d} millidegrees", .{milli});
    r.add("zone", zone);
    r.add("millidegrees", @intCast(milli));
}

fn pread(fd: i32, buf: []u8, at: u64, what: []const u8) void {
    const rc = linux.pread(fd, buf.ptr, buf.len, @intCast(at));
    if (linux.errno(rc) != .SUCCESS or rc != buf.len) {
        fail("{s} at {d}: {s} ({d})", .{ what, at, @tagName(linux.errno(rc)), rc });
    }
}

fn pwrite(fd: i32, buf: []const u8, at: u64, what: []const u8) void {
    const rc = linux.pwrite(fd, buf.ptr, buf.len, @intCast(at));
    if (linux.errno(rc) != .SUCCESS or rc != buf.len) {
        fail("{s} at {d}: {s} ({d})", .{ what, at, @tagName(linux.errno(rc)), rc });
    }
}

/// Reads the card the board booted from, over whichever controller that board reaches it with: a
/// BCM2835's SDHOST, or a BCM2711's EMMC2, which moves the data itself rather than handing it over
/// a word at a time. The firmware read the card before Linux started, so this is the first thing
/// to ask the controller for it as a driver does.
fn sdCard(p: Params, r: *Result) void {
    const fd = openSdCard();
    var sector: [512]u8 = undefined;
    const rc = linux.read(fd, &sector, sector.len);
    if (linux.errno(rc) != .SUCCESS or rc != sector.len) {
        fail("reading the first sector: {s} ({d})", .{ @tagName(linux.errno(rc)), rc });
    }
    // What every partitioned card ends its first sector with, and what the kernel looked for
    // before it would say the card had a partition on it at all.
    if (sector[510] != 0x55 or sector[511] != 0xaa) {
        fail("no boot signature: {x:0>2} {x:0>2}", .{ sector[510], sector[511] });
    }
    // The first partition entry says where the boot partition starts and how big it is, and the
    // board was booted from it, so neither can be empty.
    const entry = sector[0x1be..][0..16];
    const start = std.mem.readInt(u32, entry[8..12], .little);
    const sectors = std.mem.readInt(u32, entry[12..16], .little);
    if (start == 0 or sectors == 0) fail("no first partition: start={d} sectors={d}", .{ start, sectors });

    // And a run of the partition itself, which is the transfer a single block cannot be: several
    // blocks at once, over as many descriptors as the driver cares to split it into. It starts at
    // the partition's own boot sector, so what comes back is the firmware's own files rather than
    // the empty space in front of them -- a controller that handed back nothing but zeroes would
    // otherwise pass this.
    const at = @as(u64, start) * 512;
    const bytes = p.amount(256 * 1024);
    var buf: [64 * 1024]u8 = undefined;
    var read_total: u64 = 0;
    var sum: u64 = 0;
    var first: [2]u8 = .{ 0, 0 };
    while (read_total < bytes) {
        const want = @min(buf.len, bytes - read_total);
        const got = linux.pread(fd, &buf, want, @intCast(at + read_total));
        if (linux.errno(got) != .SUCCESS or got == 0) {
            fail("reading the partition at {d}: {s}", .{ read_total, @tagName(linux.errno(got)) });
        }
        if (read_total == 0) first = .{ buf[510], buf[511] };
        for (buf[0..got]) |b| sum +%= b;
        read_total += got;
    }
    // The boot partition is FAT, whose own first sector ends in the same signature.
    if (first[0] != 0x55 or first[1] != 0xaa) {
        fail("no signature on the partition: {x:0>2} {x:0>2}", .{ first[0], first[1] });
    }
    if (sum == 0) fail("the card gave back {d} bytes of nothing", .{read_total});

    // And writing, which is the half of it a read cannot speak for: a controller that moves the
    // data itself moves it both ways. A run of the card is kept, written over, read back and put
    // back as it was, so the card the board booted from is left as it was found.
    const spot = at + 1024 * 1024;
    var kept: [8 * 1024]u8 = undefined;
    var sent: [8 * 1024]u8 = undefined;
    pread(fd, &kept, spot, "keeping what is there");
    for (&sent, 0..) |*b, i| b.* = @truncate(i *% 7 +% 13);
    pwrite(fd, &sent, spot, "writing over it");
    var back: [8 * 1024]u8 = undefined;
    pread(fd, &back, spot, "reading it back");
    if (!std.mem.eql(u8, &sent, &back)) fail("the card gave back something else than was written", .{});
    pwrite(fd, &kept, spot, "putting it back");
    pread(fd, &back, spot, "checking it is back");
    if (!std.mem.eql(u8, &kept, &back)) fail("the card was not put back as it was found", .{});

    r.add("bytes", read_total);
    r.add("checksum", sum);
    r.add("partition_sectors", sectors);
    r.add("written", sent.len);
}

fn syscalls(p: Params, r: *Result) void {
    const n = p.amount(200_000);
    var sum: u64 = 0;
    for (0..n) |_| sum +%= @intCast(linux.getppid());
    r.add("calls", n);
    r.add("checksum", sum);
}

fn pageFaults(p: Params, r: *Result) void {
    const size = 32 << 20;
    const rounds = p.amount(4);
    var faults: u64 = 0;
    for (0..rounds) |_| {
        const addr = linux.mmap(null, size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .PRIVATE, .ANONYMOUS = true }, -1, 0);
        if (linux.errno(addr) != .SUCCESS) fail("mmap: {s}", .{@tagName(linux.errno(addr))});
        const mem: [*]volatile u8 = @ptrFromInt(addr);
        var off: usize = 0;
        while (off < size) : (off += 4096) {
            mem[off] = 1;
            faults += 1;
        }
        _ = linux.munmap(@ptrFromInt(addr), size);
    }
    r.add("pages", faults);
}

// --- DRM and vc4 --------------------------------------------------------------------------------

pub fn drmIowr(nr: u8, comptime T: type) u32 {
    return linux.IOCTL.IOWR('d', nr, T);
}

pub fn ioctl(fd: i32, req: u32, arg: anytype) linux.E {
    while (true) {
        const rc = linux.ioctl(fd, req, @intFromPtr(arg));
        const e = linux.errno(rc);
        if (e != .INTR and e != .AGAIN) return e;
    }
}

pub fn must(e: linux.E, what: []const u8) void {
    if (e != .SUCCESS) fail("{s}: {s}", .{ what, @tagName(e) });
}

pub const CardRes = extern struct {
    fb_id_ptr: u64 = 0,
    crtc_id_ptr: u64 = 0,
    connector_id_ptr: u64 = 0,
    encoder_id_ptr: u64 = 0,
    count_fbs: u32 = 0,
    count_crtcs: u32 = 0,
    count_connectors: u32 = 0,
    count_encoders: u32 = 0,
    min_width: u32 = 0,
    max_width: u32 = 0,
    min_height: u32 = 0,
    max_height: u32 = 0,
};

pub const ModeInfo = extern struct {
    clock: u32,
    hdisplay: u16,
    hsync_start: u16,
    hsync_end: u16,
    htotal: u16,
    hskew: u16,
    vdisplay: u16,
    vsync_start: u16,
    vsync_end: u16,
    vtotal: u16,
    vscan: u16,
    vrefresh: u32,
    flags: u32,
    type: u32,
    name: [32]u8,
};

pub const GetConnector = extern struct {
    encoders_ptr: u64 = 0,
    modes_ptr: u64 = 0,
    props_ptr: u64 = 0,
    prop_values_ptr: u64 = 0,
    count_modes: u32 = 0,
    count_props: u32 = 0,
    count_encoders: u32 = 0,
    encoder_id: u32 = 0,
    connector_id: u32 = 0,
    connector_type: u32 = 0,
    connector_type_id: u32 = 0,
    connection: u32 = 0,
    mm_width: u32 = 0,
    mm_height: u32 = 0,
    subpixel: u32 = 0,
    pad: u32 = 0,
};

pub const GetProperty = extern struct {
    values_ptr: u64 = 0,
    enum_blob_ptr: u64 = 0,
    prop_id: u32,
    flags: u32 = 0,
    name: [32]u8 = @splat(0),
    count_values: u32 = 0,
    count_enum_blobs: u32 = 0,
};

pub const GetBlob = extern struct {
    blob_id: u32,
    length: u32 = 0,
    data: u64 = 0,
};

pub const GetEncoder = extern struct {
    encoder_id: u32,
    encoder_type: u32 = 0,
    crtc_id: u32 = 0,
    possible_crtcs: u32 = 0,
    possible_clones: u32 = 0,
};

pub const SetCrtc = extern struct {
    set_connectors_ptr: u64,
    count_connectors: u32,
    crtc_id: u32,
    fb_id: u32,
    x: u32 = 0,
    y: u32 = 0,
    gamma_size: u32 = 0,
    mode_valid: u32 = 1,
    mode: ModeInfo,
};

/// A buffer the display can scan out, which is all a VideoCore VI's `vc4` offers: the
/// VideoCore IV's own `VC4_CREATE_BO` is gone on a BCM2711, where the driver hands out plain
/// DMA memory through KMS's dumb-buffer calls instead.
pub const CreateDumb = extern struct {
    height: u32,
    width: u32,
    bpp: u32,
    flags: u32 = 0,
    handle: u32 = 0,
    pitch: u32 = 0,
    size: u64 = 0,
};

pub const MapDumb = extern struct {
    handle: u32,
    pad: u32 = 0,
    offset: u64 = 0,
};

pub const FbCmd2 = extern struct {
    fb_id: u32 = 0,
    width: u32,
    height: u32,
    pixel_format: u32,
    flags: u32 = 0,
    handles: [4]u32 = @splat(0),
    pitches: [4]u32 = @splat(0),
    offsets: [4]u32 = @splat(0),
    modifier: [4]u64 = @splat(0),
};

pub const PageFlip = extern struct {
    crtc_id: u32,
    fb_id: u32,
    flags: u32,
    reserved: u32 = 0,
    user_data: u64 = 0,
};

pub const SubmitRclSurface = extern struct {
    hindex: u32 = ~@as(u32, 0),
    offset: u32 = 0,
    bits: u16 = 0,
    flags: u16 = 0,
};

pub const SubmitCl = extern struct {
    bin_cl: u64 = 0,
    shader_rec: u64 = 0,
    uniforms: u64 = 0,
    bo_handles: u64 = 0,
    bin_cl_size: u32 = 0,
    shader_rec_size: u32 = 0,
    shader_rec_count: u32 = 0,
    uniforms_size: u32 = 0,
    bo_handle_count: u32 = 0,
    width: u16 = 0,
    height: u16 = 0,
    min_x_tile: u8 = 0,
    min_y_tile: u8 = 0,
    max_x_tile: u8 = 0,
    max_y_tile: u8 = 0,
    color_read: SubmitRclSurface = .{},
    color_write: SubmitRclSurface = .{},
    zs_read: SubmitRclSurface = .{},
    zs_write: SubmitRclSurface = .{},
    msaa_color_write: SubmitRclSurface = .{},
    msaa_zs_write: SubmitRclSurface = .{},
    clear_color: [2]u32 = .{ 0, 0 },
    clear_z: u32 = 0,
    clear_s: u8 = 0,
    pad: [3]u8 = .{ 0, 0, 0 },
    flags: u32 = 0,
    seqno: u64 = 0,
    perfmonid: u32 = 0,
    in_sync: u32 = 0,
    out_sync: u32 = 0,
    pad2: u32 = 0,
};

pub const WaitSeqno = extern struct { seqno: u64, timeout_ns: u64 };
pub const CreateBo = extern struct { size: u32, flags: u32 = 0, handle: u32 = 0, pad: u32 = 0 };
pub const MmapBo = extern struct { handle: u32, flags: u32 = 0, offset: u64 = 0 };
pub const CreateShaderBo = extern struct { size: u32, flags: u32 = 0, data: u64, handle: u32 = 0, pad: u32 = 0 };

/// `DRM_IOCTL_VERSION`, of which only the driver's name is wanted here.
pub const DrmVersion = extern struct {
    major: i32 = 0,
    minor: i32 = 0,
    patchlevel: i32 = 0,
    name_len: usize = 0,
    name: u64 = 0,
    date_len: usize = 0,
    date: u64 = 0,
    desc_len: usize = 0,
    desc: u64 = 0,
};

/// `DRM_IOCTL_V3D_GET_PARAM`: one number the V3D driver will answer for, which for the identity
/// parameters is a register of the core read back.
pub const V3dGetParam = extern struct { param: u32, pad: u32 = 0, value: u64 = 0 };

/// A buffer for the 3D core, which hands back both a GEM handle and the address the core itself
/// sees the buffer at: the `v3d` driver gives every open file its own address space, and the
/// addresses in a control list are that space's.
pub const V3dCreateBo = extern struct {
    size: u32,
    flags: u32 = 0,
    handle: u32 = 0,
    offset: u32 = 0,
};

pub const V3dMmapBo = extern struct {
    handle: u32,
    flags: u32 = 0,
    offset: u64 = 0,
};

/// A job for the binner and the renderer: where each one's control list starts and ends, the tile
/// memory between them, and the buffers the job reads or writes, which is what a wait waits on.
/// `drm_v3d_submit_csd`: a compute job, which is seven configuration words and nothing else --
/// no control list, no tile, nothing to rasterise. `cfg[5]` is where the shader is and `cfg[6]`
/// where its uniforms are; the rest say how many work groups there are and how they are grouped.
pub const V3dSubmitCsd = extern struct {
    cfg: [7]u32,
    coef: [4]u32 = @splat(0),
    bo_handles: u64 = 0,
    bo_handle_count: u32 = 0,
    in_sync: u32 = 0,
    out_sync: u32 = 0,
    perfmon_id: u32 = 0,
    extensions: u64 = 0,
    flags: u32 = 0,
    pad: u32 = 0,
};

pub const V3dSubmitCl = extern struct {
    bcl_start: u32,
    bcl_end: u32,
    rcl_start: u32,
    rcl_end: u32,
    in_sync_bcl: u32 = 0,
    in_sync_rcl: u32 = 0,
    out_sync: u32 = 0,
    qma: u32 = 0,
    qms: u32 = 0,
    qts: u32 = 0,
    bo_handles: u64 = 0,
    bo_handle_count: u32 = 0,
    flags: u32 = 0,
    perfmon_id: u32 = 0,
    pad: u32 = 0,
    extensions: u64 = 0,
};

pub const V3dWaitBo = extern struct {
    handle: u32,
    pad: u32 = 0,
    timeout_ns: u64 = 0,
};

pub const drm_format_xrgb8888: u32 = 0x34325258; // 'XR24'
/// Ask for word of the flip once it has happened, rather than only that it was queued.
const page_flip_event: u32 = 1;
/// The event that word arrives as, read off the card's own file descriptor.
const drm_event_flip_complete: u32 = 2;

/// Opens the vc4 device, waiting (up to 10 s) for the driver to make it.
pub fn openCard() i32 {
    var tries: usize = 0;
    while (true) : (tries += 1) {
        const rc = linux.open("/dev/dri/card0", .{ .ACCMODE = .RDWR, .CLOEXEC = true, .NONBLOCK = true }, 0);
        if (linux.errno(rc) == .SUCCESS) return @intCast(rc);
        if (tries == 1000) fail("no /dev/dri/card0: {s}", .{@tagName(linux.errno(rc))});
        const ts: linux.timespec = .{ .sec = 0, .nsec = 10_000_000 };
        _ = linux.nanosleep(&ts, null);
    }
}

/// A buffer the V3D, and KMS, use, mapped.
pub const Bo = struct {
    handle: u32,
    bytes: []u8,

    pub fn create(fd: i32, size: usize) Bo {
        var c: CreateBo = .{ .size = @intCast(std.mem.alignForward(usize, size, 4096)) };
        must(ioctl(fd, drmIowr(0x43, CreateBo), &c), "VC4_CREATE_BO");
        var m: MmapBo = .{ .handle = c.handle };
        must(ioctl(fd, drmIowr(0x44, MmapBo), &m), "VC4_MMAP_BO");
        const addr = linux.mmap(null, c.size, .{ .READ = true, .WRITE = true }, .{ .TYPE = .SHARED }, fd, @intCast(m.offset));
        if (linux.errno(addr) != .SUCCESS) fail("mmap of a BO: {s}", .{@tagName(linux.errno(addr))});
        return .{ .handle = c.handle, .bytes = @as([*]u8, @ptrFromInt(addr))[0..c.size] };
    }

    pub fn floats(b: Bo) []f32 {
        return @as([*]f32, @ptrCast(@alignCast(b.bytes.ptr)))[0 .. b.bytes.len / 4];
    }
};

pub fn shaderBo(fd: i32, code: []const u64) u32 {
    var c: CreateShaderBo = .{ .size = @intCast(code.len * 8), .data = @intFromPtr(code.ptr) };
    must(ioctl(fd, drmIowr(0x45, CreateShaderBo), &c), "VC4_CREATE_SHADER_BO (the kernel rejected a shader)");
    return c.handle;
}

/// The display: a CRTC showing one of two framebuffers, each a BO the V3D draws into.
pub const Display = struct {
    fd: i32,
    crtc: u32,
    width: u32,
    height: u32,
    fbs: [2]struct { bo: Bo, id: u32 },
    /// The one being drawn into next, and whether a flip is waiting for its vblank.
    back: usize = 1,
    flip_pending: bool = false,
    flips: u64 = 0,

    pub fn init() Display {
        const fd = openCard();
        var res: CardRes = .{};
        must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");
        var crtcs: [8]u32 = undefined;
        var connectors: [8]u32 = undefined;
        var encoders: [8]u32 = undefined;
        var fb_ids: [8]u32 = undefined;
        res.count_crtcs = @min(res.count_crtcs, 8);
        res.count_connectors = @min(res.count_connectors, 8);
        res.count_encoders = @min(res.count_encoders, 8);
        res.count_fbs = @min(res.count_fbs, 8);
        res.crtc_id_ptr = @intFromPtr(&crtcs);
        res.connector_id_ptr = @intFromPtr(&connectors);
        res.encoder_id_ptr = @intFromPtr(&encoders);
        res.fb_id_ptr = @intFromPtr(&fb_ids);
        must(ioctl(fd, drmIowr(0xA0, CardRes), &res), "MODE_GETRESOURCES");
        // The first connected connector, at its first (preferred) mode.
        for (connectors[0..res.count_connectors]) |id| {
            var conn: GetConnector = .{ .connector_id = id };
            must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
            if (conn.connection != 1 or conn.count_modes == 0) continue;
            var modes: [32]ModeInfo = undefined;
            var enc_ids: [8]u32 = undefined;
            conn.count_modes = @min(conn.count_modes, 32);
            conn.count_encoders = @min(conn.count_encoders, 8);
            conn.count_props = 0;
            conn.modes_ptr = @intFromPtr(&modes);
            conn.encoders_ptr = @intFromPtr(&enc_ids);
            must(ioctl(fd, drmIowr(0xA7, GetConnector), &conn), "MODE_GETCONNECTOR");
            const mode = modes[0];
            // The CRTC its encoder drives, or one it can (on vc4, HDMI has a pixel valve of its
            // own).
            var crtc: u32 = 0;
            for (enc_ids[0..conn.count_encoders]) |enc_id| {
                var enc: GetEncoder = .{ .encoder_id = enc_id };
                if (ioctl(fd, drmIowr(0xA6, GetEncoder), &enc) != .SUCCESS) continue;
                if (enc.crtc_id != 0) {
                    crtc = enc.crtc_id;
                    break;
                }
                for (crtcs[0..res.count_crtcs], 0..) |c, k| {
                    if (enc.possible_crtcs & (@as(u32, 1) << @intCast(k)) != 0) {
                        crtc = c;
                        break;
                    }
                }
                if (crtc != 0) break;
            }
            if (crtc == 0) fail("no CRTC for the display", .{});
            var d: Display = .{ .fd = fd, .crtc = crtc, .width = mode.hdisplay, .height = mode.vdisplay, .fbs = undefined };
            for (&d.fbs) |*fb| {
                fb.bo = .create(fd, @as(usize, d.width) * d.height * 4);
                var cmd: FbCmd2 = .{ .width = d.width, .height = d.height, .pixel_format = drm_format_xrgb8888 };
                cmd.handles[0] = fb.bo.handle;
                cmd.pitches[0] = d.width * 4;
                must(ioctl(fd, drmIowr(0xB8, FbCmd2), &cmd), "MODE_ADDFB2");
                fb.id = cmd.fb_id;
            }
            var conn_id = id;
            var set: SetCrtc = .{ .set_connectors_ptr = @intFromPtr(&conn_id), .count_connectors = 1, .crtc_id = crtc, .fb_id = d.fbs[0].id, .mode = mode };
            must(ioctl(fd, drmIowr(0xA2, SetCrtc), &set), "MODE_SETCRTC");
            return d;
        }
        fail("no connected display", .{});
    }

    /// Shows the back framebuffer at the next vblank, unless a flip is still waiting (then it is
    /// drawn again). `wait`: until it is shown.
    pub fn flip(d: *Display, wait: bool) void {
        d.drainEvents(false);
        if (d.flip_pending) {
            if (!wait) return;
            d.drainEvents(true);
        }
        var pf: PageFlip = .{ .crtc_id = d.crtc, .fb_id = d.fbs[d.back].id, .flags = page_flip_event };
        must(ioctl(d.fd, drmIowr(0xB0, PageFlip), &pf), "MODE_PAGE_FLIP");
        d.flip_pending = true;
        d.flips += 1;
        d.back = 1 - d.back;
        if (wait) d.drainEvents(true);
    }

    /// Reads the flips' events: those there are, or (`block`) until the pending one comes. A flip
    /// is a frame away, 17 ms, so one whose event has not come in ten seconds is not coming: that
    /// is said here rather than waited on, since a wait with no end leaves the boot to the runner's
    /// watchdog, which can only report that the test never finished. The other waits a test makes
    /// (the card appearing, a frame's seqno) are bounded the same way.
    pub fn drainEvents(d: *Display, block: bool) void {
        const deadline = now() + 10_000_000;
        while (true) {
            var buf: [256]u8 = undefined;
            const rc = linux.read(d.fd, &buf, buf.len);
            const e = linux.errno(rc);
            if (e == .SUCCESS and rc > 0) {
                d.flip_pending = false;
                if (!block) continue;
                return;
            }
            if (!block or !d.flip_pending) return;
            if (now() > deadline) fail("the page flip's event never came (flip {d})", .{d.flips});
            var pfd = [1]linux.pollfd{.{ .fd = d.fd, .events = linux.POLL.IN, .revents = 0 }};
            _ = linux.poll(&pfd, 1, 1000);
        }
    }
};

/// A frame being built: a binning list, shader records and uniforms, as SUBMIT_CL takes them.
pub const Job = struct {
    bcl: [64 * 1024]u8 = undefined,
    bcl_len: usize = 0,
    rec: [96 * 1024]u8 = undefined,
    rec_len: usize = 0,
    rec_count: u32 = 0,
    unifs: [32 * 1024]u32 = undefined,
    unifs_len: usize = 0,
    handles: [64]u32 = undefined,
    handle_count: u32 = 0,
    /// 4x multisampled: tiles are 32 pixels, each pixel's samples averaged as it is stored.
    msaa: bool = false,

    fn tileSize(j: *const Job) u32 {
        return if (j.msaa) 32 else 64;
    }

    fn byte(j: *Job, v: u8) void {
        j.bcl[j.bcl_len] = v;
        j.bcl_len += 1;
    }
    fn half(j: *Job, v: u16) void {
        std.mem.writeInt(u16, j.bcl[j.bcl_len..][0..2], v, .little);
        j.bcl_len += 2;
    }
    fn word(j: *Job, v: u32) void {
        std.mem.writeInt(u32, j.bcl[j.bcl_len..][0..4], v, .little);
        j.bcl_len += 4;
    }
    fn recWord(j: *Job, v: u32) void {
        std.mem.writeInt(u32, j.rec[j.rec_len..][0..4], v, .little);
        j.rec_len += 4;
    }
    fn recHalf(j: *Job, v: u16) void {
        std.mem.writeInt(u16, j.rec[j.rec_len..][0..2], v, .little);
        j.rec_len += 2;
    }
    fn recByte(j: *Job, v: u8) void {
        j.rec[j.rec_len] = v;
        j.rec_len += 1;
    }
    fn unif(j: *Job, v: u32) void {
        j.unifs[j.unifs_len] = v;
        j.unifs_len += 1;
    }

    /// `handle`'s index in the job's buffers.
    fn index(j: *Job, handle: u32) u32 {
        for (j.handles[0..j.handle_count], 0..) |h, i| if (h == handle) return @intCast(i);
        j.handles[j.handle_count] = handle;
        j.handle_count += 1;
        return j.handle_count - 1;
    }

    /// Starts a frame drawn into `target` (`width` by `height`), 4x multisampled if `msaa`.
    fn begin(j: *Job, target: u32, width: u32, height: u32, msaa: bool) void {
        j.* = .{ .msaa = msaa };
        _ = j.index(target);
        // TILE_BINNING_MODE_CONFIG: the kernel's memory, the tiles, multisampled or not.
        j.byte(112);
        j.word(0);
        j.word(0);
        j.word(0);
        j.byte(@intCast((width + j.tileSize() - 1) / j.tileSize()));
        j.byte(@intCast((height + j.tileSize() - 1) / j.tileSize()));
        j.byte(@intFromBool(msaa));
        j.byte(6); // START_TILE_BINNING
        j.byte(56); // PRIMITIVE_LIST_FORMAT: 16-bit indices, triangles
        j.byte(0x12);
    }

    /// A draw of `count` vertices from `first`, of `vertices` shaded as `s` says: triangles, or
    /// (`mode`) 0 points or 1 lines.
    fn draw(j: *Job, d: *const Display, sh: *const ShaderSet, vertices: u32, first: u32, count: u32, depth_test: bool, texture: ?u32) void {
        j.drawMode(d, sh, vertices, 4, first, count, depth_test, texture);
    }

    fn drawMode(j: *Job, d: *const Display, sh: *const ShaderSet, vertices: u32, mode: u8, first: u32, count: u32, depth_test: bool, texture: ?u32) void {
        // CLIP_WINDOW, CONFIGURATION_BITS, VIEWPORT_OFFSET, CLIPPER_XY_SCALING and _Z_.
        j.byte(102);
        j.half(0);
        j.half(0);
        j.half(@intCast(d.width));
        j.half(@intCast(d.height));
        j.byte(96);
        j.byte(0x03);
        j.byte(if (depth_test) 0x80 | (3 << 4) else 7 << 4);
        j.byte(0x02);
        j.byte(103);
        j.half(@intCast(d.width * 8));
        j.half(@intCast(d.height * 8));
        j.byte(105);
        j.word(@bitCast(@as(f32, @floatFromInt(d.width)) * 8.0));
        j.word(@bitCast(-@as(f32, @floatFromInt(d.height)) * 8.0));
        j.byte(106);
        j.word(@bitCast(@as(f32, 0.5)));
        j.word(@bitCast(@as(f32, 0.5)));
        j.byte(99); // LINE_WIDTH
        j.word(@bitCast(scene.line_width));

        // The shader record: the buffers (as indices), then the record, the code and uniform
        // addresses the kernel's.
        const stride: u8 = sh.words * 4;
        j.recWord(j.index(sh.fs));
        j.recWord(j.index(sh.vs));
        j.recWord(j.index(sh.cs));
        j.recWord(j.index(vertices));
        // Single-threaded fragment shader, the vertex shader writing points' sizes, clipping.
        j.recHalf(if (sh.point_size) 1 | 2 | 4 else 1 | 4);
        j.recByte(0);
        j.recByte(sh.varyings);
        j.recWord(0);
        j.recWord(0);
        j.recHalf(0);
        j.recByte(1);
        j.recByte(stride);
        j.recWord(0);
        j.recWord(0);
        j.recHalf(0);
        j.recByte(1);
        j.recByte(stride);
        j.recWord(0);
        j.recWord(0);
        j.recWord(0); // attribute 0: from the start of the vertices
        j.recByte(stride - 1);
        j.recByte(stride);
        j.recByte(0);
        j.recByte(0);
        j.rec_count += 1;

        // Uniforms: the fragment shader's (a texture: its buffer's index, then its parameters),
        // the vertex shader's, the coordinate shader's.
        if (texture) |tex| {
            j.unif(j.index(tex));
            j.unif(0); // P0: the texture at the start of its buffer, RGBA8888 T-format
            j.unif((scene.texture_size << 20) | (scene.texture_size << 8));
        }
        for (0..2) |_| {
            j.unif(@bitCast(@as(f32, @floatFromInt(d.width)) * 8.0));
            j.unif(@bitCast(-@as(f32, @floatFromInt(d.height)) * 8.0));
        }

        j.byte(64); // GL_SHADER_STATE: the next record, 1 attribute
        j.word(1);
        j.byte(33); // GL_ARRAY_PRIMITIVE
        j.byte(mode);
        j.word(count);
        j.word(first);
    }

    /// Submits the frame, clearing to `clear`, and waits until it is drawn.
    fn submit(j: *Job, d: *const Display, target: u32, clear: u32, draws: bool) void {
        if (draws) {
            j.byte(7); // INCREMENT_SEMAPHORE
            j.byte(4); // FLUSH
        }
        _ = target;
        var s: SubmitCl = .{
            .bin_cl = @intFromPtr(&j.bcl),
            .bin_cl_size = if (draws) @intCast(j.bcl_len) else 0,
            .shader_rec = @intFromPtr(&j.rec),
            .shader_rec_size = if (draws) @intCast(j.rec_len) else 0,
            .shader_rec_count = if (draws) j.rec_count else 0,
            .uniforms = @intFromPtr(&j.unifs),
            .uniforms_size = if (draws) @intCast(j.unifs_len * 4) else 0,
            .bo_handles = @intFromPtr(&j.handles),
            .bo_handle_count = j.handle_count,
            .width = @intCast(d.width),
            .height = @intCast(d.height),
            .max_x_tile = @intCast((d.width + j.tileSize() - 1) / j.tileSize() - 1),
            .max_y_tile = @intCast((d.height + j.tileSize() - 1) / j.tileSize() - 1),
            // RGBA8888, linear (what KMS scans out); multisampled, 4x and averaged as stored.
            .color_write = .{ .hindex = 0, .bits = if (j.msaa) 1 << 2 | 1 | 1 << 4 else 1 << 2 },
            .clear_color = .{ clear, clear },
            .clear_z = 0xffffff,
            .flags = 1, // use the clear colour
        };
        must(ioctl(d.fd, drmIowr(0x40, SubmitCl), &s), "VC4_SUBMIT_CL (the kernel rejected the frame)");
        var w: WaitSeqno = .{ .seqno = s.seqno, .timeout_ns = 10_000_000_000 };
        must(ioctl(d.fd, drmIowr(0x41, WaitSeqno), &w), "VC4_WAIT_SEQNO");
    }
};

/// A shading's shaders, as shader buffers the kernel has validated.
pub const ShaderSet = struct {
    vs: u32,
    cs: u32,
    fs: u32,
    words: u8,
    varyings: u8,
    point_size: bool,

    fn make(fd: i32, shading: scene.Shading) ShaderSet {
        // Each copied before the next is made (they share the encoder's buffers).
        const vs = shaderBo(fd, scene.vertexShader(shading, false));
        const cs = shaderBo(fd, scene.vertexShader(shading, true));
        const fs = shaderBo(fd, shading.fragmentShader());
        return .{ .vs = vs, .cs = cs, .fs = fs, .words = shading.words(), .varyings = shading.varyings(), .point_size = shading.pointSize() };
    }
};

var job: Job = .{};

/// Draws frames of `draws` and shows them, as fast as the V3D draws them (a flip when the last
/// one is done): the frames drawn, and flips.
fn sceneFrames(d: *Display, frames: usize, clear: u32, comptime drawFn: anytype, ctx: anytype, r: *Result) void {
    sceneFramesMs(d, frames, clear, false, drawFn, ctx, r);
}

/// `sceneFrames`, 4x multisampled if `msaa`.
fn sceneFramesMs(d: *Display, frames: usize, clear: u32, msaa: bool, comptime drawFn: anytype, ctx: anytype, r: *Result) void {
    for (0..frames) |_| {
        const target = d.fbs[d.back].bo.handle;
        job.begin(target, d.width, d.height, msaa);
        drawFn(&job, d, ctx);
        job.submit(d, target, clear, true);
        d.flip(false);
    }
    r.add("frames", frames);
    r.add("flips", d.flips);
}

/// Page flips, each waited for: clear frames, shown at each vblank.
fn flips(p: Params, r: *Result) void {
    var d: Display = .init();
    const frames = p.amount(120);
    for (0..frames) |f| {
        const target = d.fbs[d.back].bo.handle;
        job.begin(target, d.width, d.height, false);
        job.submit(&d, target, 0xff000000 | @as(u32, @intCast(f * 0x010203 & 0xffffff)), false);
        d.flip(true);
    }
    r.add("frames", frames);
    r.add("width", d.width);
    r.add("height", d.height);
}

fn trianglesScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .flat);
    const n: u32 = @intCast(@min(p.amount(20_000), 21_000));
    const vertices: Bo = .create(d.fd, n * 3 * 6 * 4);
    scene.triangleVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFrames(&d, p.amount(30), 0xff102030, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, c.n * 3, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("triangles", n);
}

fn fillScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .flat);
    const vertices: Bo = .create(d.fd, scene.fill_quads * 6 * 6 * 4);
    scene.fillVertices(vertices.floats());
    const Ctx = struct { s: *const ShaderSet, v: u32 };
    sceneFrames(&d, p.amount(30), 0xff000000, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, scene.fill_quads * 6, true, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle }, r);
}

fn textureScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .textured);
    const tex: Bo = .create(d.fd, scene.texture_size * scene.texture_size * 4);
    scene.textureTexels(tex.bytes);
    const n: u32 = @intCast(@min(p.amount(2000), 10_000));
    const vertices: Bo = .create(d.fd, n * 6 * 5 * 4);
    scene.textureVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32, tex: u32 };
    sceneFrames(&d, p.amount(30), 0xff000000, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, c.n * 6, false, c.tex);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n, .tex = tex.handle }, r);
    r.add("quads", n);
}

fn blendScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .blended);
    const n: u32 = @intCast(@min(p.amount(500), 5000));
    const vertices: Bo = .create(d.fd, n * 6 * 7 * 4);
    scene.blendVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFrames(&d, p.amount(30), 0xff204060, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, c.n * 6, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("quads", n);
}

fn drawsScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .flat);
    // The kernel's limits on a job's records: as many draws as fit.
    const n: u32 = @intCast(@min(p.amount(1000), 1000));
    const vertices: Bo = .create(d.fd, n * 6 * 6 * 4);
    const floats = vertices.floats();
    for (0..n) |i| scene.drawQuad(floats[i * 36 ..][0..36], @intCast(i));
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFrames(&d, p.amount(30), 0xff000000, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            for (0..c.n) |i| j.draw(dd, c.s, c.v, @intCast(i * 6), 6, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("draws", n);
}

fn linesScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .line);
    const n: u32 = @intCast(@min(p.amount(10_000), 20_000));
    const vertices: Bo = .create(d.fd, n * 2 * 6 * 4);
    scene.lineVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFrames(&d, p.amount(30), 0xff000000, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.drawMode(dd, c.s, c.v, 1, 0, c.n * 2, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("lines", n);
}

fn pointsScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .point);
    const n: u32 = @intCast(@min(p.amount(10_000), 20_000));
    const vertices: Bo = .create(d.fd, n * 7 * 4);
    scene.pointVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFrames(&d, p.amount(30), 0xff000000, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.drawMode(dd, c.s, c.v, 0, 0, c.n, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("points", n);
}

fn msaaScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .flat);
    const n: u32 = @intCast(@min(p.amount(20_000), 21_000));
    const vertices: Bo = .create(d.fd, n * 3 * 6 * 4);
    scene.triangleVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFramesMs(&d, p.amount(30), 0xff102030, true, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, c.n * 3, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("triangles", n);
}

fn msaaBlendScene(p: Params, r: *Result) void {
    var d: Display = .init();
    const s: ShaderSet = .make(d.fd, .blended_ms);
    const n: u32 = @intCast(@min(p.amount(500), 5000));
    const vertices: Bo = .create(d.fd, n * 6 * 7 * 4);
    scene.blendVertices(vertices.floats(), n);
    const Ctx = struct { s: *const ShaderSet, v: u32, n: u32 };
    sceneFramesMs(&d, p.amount(30), 0xff204060, true, struct {
        fn f(j: *Job, dd: *const Display, c: Ctx) void {
            j.draw(dd, c.s, c.v, 0, c.n * 6, false, null);
        }
    }.f, Ctx{ .s = &s, .v = vertices.handle, .n = n }, r);
    r.add("quads", n);
}

pub const panic = std.debug.FullPanic(panicked);

fn panicked(msg: []const u8, _: ?usize) noreturn {
    fail("panic: {s}", .{msg});
}
