const std = @import("std");

/// The builder for a V3D 4.2 frame, for a guest to describe one with. It sits beside the model
/// and reaches the model's own packet and record declarations by name, so that the two sides
/// cannot disagree on what a packet is called -- and so that a test on this side of the boundary
/// can put the very same frame to the model without a guest at all.
fn sceneForV3d42(b: *std.Build, target: std.Build.ResolvedTarget) *std.Build.Module {
    return b.createModule(.{
        .root_source_file = b.path("src/vc4/v3d42_scene.zig"),
        .target = target,
        .optimize = .ReleaseFast,
    });
}

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const explicit_optimize = b.option(std.builtin.OptimizeMode, "optimize", "Optimization mode (default: ReleaseFast)");
    const optimize: std.builtin.OptimizeMode = explicit_optimize orelse .ReleaseFast;

    // The UI toolkit the window is drawn with.
    const kete = b.dependency("kete", .{ .target = target, .optimize = optimize }).module("kete");

    // The version is the date of the commit built (2026.11.5), so it goes up by itself; and the
    // commit, to say exactly which build it is.
    const build_info = b.addOptions();
    build_info.addOption([]const u8, "version", gitVersion(b));
    build_info.addOption([]const u8, "commit", gitOutput(b, &.{ "rev-parse", "--short", "HEAD" }) orelse "unknown");

    const root_mod = b.createModule(.{
        .root_source_file = b.path("src/main.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    root_mod.addImport("kete", kete);
    root_mod.addOptions("build_info", build_info);
    // In the App Sandbox, macOS lets an app reach Launch Services (which AppKit needs to start)
    // only if AppKit is loaded with it; kete loads AppKit later, when the window is opened, so a
    // sandboxed build (scripts/macos-app) links it. This needs the macOS SDK.
    const macos_app = b.option(bool, "macos-app", "Link AppKit, as the macOS App Sandbox needs (default: false)") orelse false;
    if (macos_app and target.result.os.tag == .macos) {
        const sdk = std.zig.system.darwin.getSdk(b.allocator, b.graph.io, &target.result) orelse
            std.debug.panic("-Dmacos-app needs the macOS SDK (xcode-select --install)", .{});
        root_mod.addFrameworkPath(.{ .cwd_relative = b.pathJoin(&.{ sdk, "System/Library/Frameworks" }) });
        root_mod.addLibraryPath(.{ .cwd_relative = b.pathJoin(&.{ sdk, "usr/lib" }) });
        root_mod.linkFramework("AppKit", .{});
    }

    // Debug builds use LLVM too: Zig's self-hosted x86-64 backend crashes compiling the
    // 128-bit `cmpxchg` that emulates `STXP` (src/cpu/atomic_ram.zig).
    // https://codeberg.org/ziglang/zig/issues/37289
    const exe = b.addExecutable(.{
        .name = "fauxpi",
        .root_module = root_mod,
        .use_llvm = true,
    });
    b.installArtifact(exe);

    const run_cmd = b.addRunArtifact(exe);
    run_cmd.step.dependOn(b.getInstallStep());
    // `zig build run -- <args>` passes them on.
    run_cmd.addPassthruArgs();

    const run_step = b.step("run", "Run the Raspberry Pi Zero simulator");
    run_step.dependOn(&run_cmd.step);

    const test_mod = b.createModule(.{
        .root_source_file = b.path("src/main.zig"),
        .target = target,
        .optimize = .Debug,
        .link_libc = true,
    });
    test_mod.addImport("kete", b.dependency("kete", .{ .target = target, .optimize = .Debug }).module("kete"));
    test_mod.addOptions("build_info", build_info);
    // The integration tests' SD card image builder, for tests that boot a card.
    test_mod.addImport("mkimage", b.createModule(.{ .root_source_file = b.path("integration/mkimage.zig"), .target = target, .optimize = .Debug }));
    // The Pi 4 boot test's kernel, for the test that puts it on a card and boots a Pi 4 with it.
    const pi4_kernel = addPi4BootKernel(b);
    test_mod.addAnonymousImport("pi4_kernel", .{ .root_source_file = pi4_kernel.getOutput() });
    // The hardware oracle's kernel, for the test that boots it on a 4b and reads back what the
    // V3D says it is. The same image is what goes on a real board.
    const v3d_oracle = addV3dOracleKernel(b, .pi4);
    test_mod.addAnonymousImport("v3d_oracle_kernel", .{ .root_source_file = v3d_oracle.getOutput() });
    const v3d_oracle_pi3 = addV3dOracleKernel(b, .pi3);
    test_mod.addAnonymousImport("v3d_oracle_kernel_pi3", .{ .root_source_file = v3d_oracle_pi3.getOutput() });
    b.step("pi4-kernel", "Build the Pi 4 boot test's kernel (zig-out/integration/kernel8.img)")
        .dependOn(&b.addInstallFile(pi4_kernel.getOutput(), "integration/kernel8.img").step);

    // Running one test rather than all of them. The suite is minutes long because several of its
    // cases boot a whole board, so iterating on one of those without a way to name it means
    // waiting out every other case to see the one line that changed.
    const test_filters = b.option(
        []const []const u8,
        "test-filter",
        "Only run tests whose name contains this",
    ) orelse &.{};

    const unit_tests = b.addTest(.{
        .root_module = test_mod,
        .filters = test_filters,
        // See the `use_llvm` comment on `exe` (https://codeberg.org/ziglang/zig/issues/37289).
        .use_llvm = true,
    });
    // Debug builds keep several copies of the large SoC and CPU structs on the stack, which
    // overflows macOS's fixed 8 MiB main-thread stack.
    unit_tests.stack_size = 64 * 1024 * 1024;
    const run_unit_tests = b.addRunArtifact(unit_tests);

    const test_step = b.step("test", "Run unit tests");
    test_step.dependOn(&run_unit_tests.step);

    // The cards those kernels go on, which is the only form of them anyone installs: the kernel
    // plus the firmware the board's ROM boots from, as whole images, so that the Raspberry Pi
    // Imager or dd can write one without anybody having to assemble a boot partition by hand. A
    // bare kernel is of no use away from a card, so the build does not offer one.
    const card_step = b.step("v3d-oracle", "Build the hardware oracle's SD card images (zig-out/integration/oracle-pi*.img)");
    // The command language the board answers, tested on the host: its parser and its whole command
    // set run against a fake bus, so what the board does with a datagram is checked without a boot.
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = b.createModule(.{
        .root_source_file = b.path("integration/oracle/agent.zig"),
        .target = b.graph.host,
        .optimize = .ReleaseSafe,
    }) })).step);

    const card_tool = oracleCardTool(b, test_step);
    card_step.dependOn(&b.addInstallFile(oracleCard(b, card_tool, v3d_oracle, .pi4), "integration/oracle-pi4.img").step);
    card_step.dependOn(&b.addInstallFile(oracleCard(b, card_tool, v3d_oracle_pi3, .pi3), "integration/oracle-pi3.img").step);

    // And the program that drives a board once one is running, which is the other half of the
    // same thing: the card holds no script, so without this there is nothing to ask it anything
    // with. Installed by the same step for that reason.
    card_step.dependOn(&b.addInstallArtifact(oracleClient(b), .{}).step);

    // The integration tests' QPU programs: each encodes (one that doesn't would panic on the
    // board).
    const programs_mod = b.createModule(.{ .root_source_file = b.path("integration/programs.zig"), .target = target, .optimize = .Debug });
    programs_mod.addImport("qpu", b.createModule(.{ .root_source_file = b.path("src/vc4/qpu.zig"), .target = target, .optimize = .Debug }));
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = programs_mod })).step);

    addIntegration(b, exe, test_step);
}

/// The Pi 4 boot test's guest (integration/baremetal64): a bare-metal `kernel8.img` for the Pi 4's
/// Cortex-A72, raw rather than an arm64 `Image`, so the firmware starts it at `0x80000`.
fn addPi4BootKernel(b: *std.Build) *std.Build.Step.ObjCopy {
    const aarch64 = b.resolveTargetQuery(.{
        .cpu_arch = .aarch64,
        .os_tag = .freestanding,
        .cpu_model = .{ .explicit = &std.Target.aarch64.cpu.cortex_a72 },
    });
    const mod = b.createModule(.{
        .root_source_file = b.path("integration/baremetal64/boot.zig"),
        .target = aarch64,
        .optimize = .ReleaseSmall,
    });
    const guest = b.addExecutable(.{ .name = "fauxpi-pi4-boot", .root_module = mod });
    guest.setLinkerScript(b.path("integration/baremetal64/link.ld"));
    guest.entry = .{ .symbol_name = "_start" };
    return b.addObjCopy(guest.getEmittedBin(), .{ .format = .binary, .basename = "kernel8.img" });
}

/// Which commit an oracle image was built from, as one 32-bit number the board can draw: seven
/// hex digits of HEAD, then a nibble that is `d` when the tree had uncommitted changes and `0`
/// when it did not. A card is flashed, carried to a board and photographed, and between those
/// steps there is nothing to say which image is on it -- a run that looks unchanged is then as
/// likely to be the old card as a fix that did nothing. Zero when there is no git to ask.
fn buildStamp(b: *std.Build) u32 {
    // Asking git which commit this is happens while the build is being configured, and the build
    // system caches that configuration: it cannot see a side effect it did not perform, so it
    // served the first answer forever. The stamp froze at the commit that introduced it, and
    // three cards went to the board announcing a commit they were not built from. Poisoning the
    // cache costs one configure pass per build, which is nothing beside a stamp that lies.
    b.graph.poisonCache();
    var code: u8 = 0;
    const sha = b.runAllowFail(&.{ "git", "rev-parse", "--short=7", "HEAD" }, &code, .ignore) catch return 0;
    if (code != 0) return 0;
    const bits = std.fmt.parseInt(u28, std.mem.trim(u8, sha, " \n\r\t"), 16) catch return 0;
    const status = b.runAllowFail(&.{ "git", "status", "--porcelain" }, &code, .ignore) catch return @as(u32, bits) << 4;
    const dirty: u32 = if (code == 0 and std.mem.trim(u8, status, " \n\r\t").len != 0) 0xd else 0;
    return (@as(u32, bits) << 4) | dirty;
}

/// The hardware oracle's guest (integration/oracle): a bare-metal `kernel8.img` for a BCM2711 that
/// powers the V3D up and reports what it says it is. It is built the same way as the boot test's
/// kernel because it is meant to run in the same two places -- here, and on a real board.
fn addV3dOracleKernel(b: *std.Build, which: enum { pi4, pi3 }) *std.Build.Step.ObjCopy {
    // A Pi 4 is a Cortex-A72 and a Pi 3 an A53, which is also how the two boards' peripheral
    // bases and GPUs are told apart: one image cannot serve both, so there is one per board.
    //
    // `strict_align` is what makes it run in the second place. The image runs with the MMU off,
    // and with no translation every access is Device-nGnRnE, where an unaligned load is an
    // alignment fault rather than two aligned loads in a trenchcoat -- SCTLR_EL1.A does not come
    // into it. Without this LLVM is free to fetch eight bytes of a `[8]u8` in one instruction,
    // which it did: the font table landed six bytes off a multiple of eight, the board took a
    // data abort at the first glyph it drew, and with no vectors installed it stopped there. On
    // the screen that is a report with no digits in it, and under a simulator that allows
    // unaligned access it is thirteen perfect rows. The feature makes the compiler split every
    // access it cannot prove aligned, which is the only way an image with no MMU is safe.
    const aarch64 = b.resolveTargetQuery(.{
        .cpu_arch = .aarch64,
        .os_tag = .freestanding,
        .cpu_model = .{ .explicit = switch (which) {
            .pi4 => &std.Target.aarch64.cpu.cortex_a72,
            .pi3 => &std.Target.aarch64.cpu.cortex_a53,
        } },
        .cpu_features_add = std.Target.aarch64.featureSet(&.{.strict_align}),
    });
    const mod = b.createModule(.{
        .root_source_file = b.path("integration/oracle/boot.zig"),
        .target = aarch64,
        .optimize = .ReleaseSmall,
    });
    const board_options = b.addOptions();
    board_options.addOption(bool, "pi4", which == .pi4);
    board_options.addOption(u32, "stamp", buildStamp(b));
    mod.addOptions("board_options", board_options);
    const guest = b.addExecutable(.{
        .name = switch (which) {
            .pi4 => "fauxpi-v3d-oracle-pi4",
            .pi3 => "fauxpi-v3d-oracle-pi3",
        },
        .root_module = mod,
    });
    guest.setLinkerScript(b.path("integration/oracle/link.ld"));
    guest.entry = .{ .symbol_name = "_start" };
    return b.addObjCopy(guest.getEmittedBin(), .{ .format = .binary, .basename = "kernel8.img" });
}

/// The integration tests (integration/): a bare-metal kernel.img for the Pi Zero that tests the
/// CPU, the DMA engine, V3D and the HVS, a Linux init that tests the same through a real kernel,
/// and a runner that boots them in FauxPi (headless, a test a boot), checks each finished and
/// reports where the time went, as JSON. `zig build integration -- --help` says how to use them.
/// The program that writes an oracle card, and its own tests, which `zig build test` runs: what
/// goes on a card is decided here and nowhere a boot can reach.
fn oracleCardTool(b: *std.Build, test_step: *std.Build.Step) *std.Build.Step.Compile {
    const host = b.graph.host;
    const mod = b.createModule(.{
        .root_source_file = b.path("integration/oracle/card.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    });
    mod.addImport("firmware", b.createModule(.{
        .root_source_file = b.path("integration/firmware.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    }));
    mod.addImport("mkimage", b.createModule(.{
        .root_source_file = b.path("integration/mkimage.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    }));
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = mod })).step);
    return b.addExecutable(.{ .name = "fauxpi-oracle-card", .root_module = mod });
}

/// The program that drives a board: it discovers one by its beacon and speaks the command
/// language `integration/oracle/agent.zig` defines, which it shares with the board so that the two
/// cannot disagree about what a request looks like.
fn oracleClient(b: *std.Build) *std.Build.Step.Compile {
    const host = b.graph.host;
    const mod = b.createModule(.{
        .root_source_file = b.path("integration/oracle/client.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    });
    mod.addImport("agent", b.createModule(.{
        .root_source_file = b.path("integration/oracle/agent.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    }));
    return b.addExecutable(.{ .name = "fauxpi-oracle-client", .root_module = mod });
}

/// The card image for one board's oracle: its kernel, a config.txt and Raspberry Pi's firmware.
///
/// The firmware is downloaded (once, into ~/.cache/fauxpi-integration) rather than kept in the
/// repository, because it is Broadcom's to license and not ours to redistribute at will. So this
/// step, alone among the build's steps, wants a network the first time it runs.
fn oracleCard(b: *std.Build, tool: *std.Build.Step.Compile, kernel: *std.Build.Step.ObjCopy, which: enum { pi4, pi3 }) std.Build.LazyPath {
    const run = b.addRunArtifact(tool);
    // Say what is being downloaded while it downloads. Captured output would be held back until
    // the step ended and then framed as a failed command, which is the opposite of both.
    run.stdio = .inherit;
    run.addArg(switch (which) {
        .pi4 => "--board=pi4",
        .pi3 => "--board=pi3",
    });
    run.addPrefixedFileArg("--kernel=", kernel.getOutput());
    return run.addPrefixedOutputFileArg("--out=", switch (which) {
        .pi4 => "oracle-pi4.img",
        .pi3 => "oracle-pi3.img",
    });
}

fn addIntegration(b: *std.Build, fauxpi: *std.Build.Step.Compile, test_step: *std.Build.Step) void {
    const tests_mod = b.createModule(.{ .root_source_file = b.path("integration/tests.zig") });

    // The Pi Zero's ARM1176, with no operating system.
    const arm = b.resolveTargetQuery(.{
        .cpu_arch = .arm,
        .os_tag = .freestanding,
        .abi = .eabihf,
        .cpu_model = .{ .explicit = &std.Target.arm.cpu.arm1176jzf_s },
    });
    const guest_mod = b.createModule(.{
        .root_source_file = b.path("integration/baremetal/main.zig"),
        .target = arm,
        .optimize = .ReleaseFast,
    });
    guest_mod.addImport("integration_tests", tests_mod);
    const qpu_mod = b.createModule(.{ .root_source_file = b.path("src/vc4/qpu.zig"), .target = arm, .optimize = .ReleaseFast });
    const scene_mod = b.createModule(.{ .root_source_file = b.path("integration/scene.zig"), .target = arm, .optimize = .ReleaseFast });
    scene_mod.addImport("qpu", qpu_mod);
    guest_mod.addImport("qpu", qpu_mod);
    guest_mod.addImport("scene", scene_mod);
    const guest = b.addExecutable(.{ .name = "fauxpi-integration", .root_module = guest_mod });
    guest.setLinkerScript(b.path("integration/baremetal/link.ld"));
    guest.entry = .{ .symbol_name = "_start" };
    const kernel_img = b.addObjCopy(guest.getEmittedBin(), .{ .format = .binary, .basename = "kernel.img" });
    const install_kernel = b.addInstallFile(kernel_img.getOutput(), "integration/kernel.img");
    b.step("integration-kernel", "Build the bare-metal tests (zig-out/integration/kernel.img)").dependOn(&install_kernel.step);

    // The Linux tests' init, for the Pi Zero's Linux (static, no C library).
    const arm_linux = b.resolveTargetQuery(.{
        .cpu_arch = .arm,
        .os_tag = .linux,
        .abi = .eabihf,
        .cpu_model = .{ .explicit = &std.Target.arm.cpu.arm1176jzf_s },
    });
    const linux_qpu = b.createModule(.{ .root_source_file = b.path("src/vc4/qpu.zig"), .target = arm_linux, .optimize = .ReleaseFast });
    const linux_scene = b.createModule(.{ .root_source_file = b.path("integration/scene.zig"), .target = arm_linux, .optimize = .ReleaseFast });
    linux_scene.addImport("qpu", linux_qpu);
    const linux_scene42 = sceneForV3d42(b, arm_linux);
    const init_mod = b.createModule(.{
        .root_source_file = b.path("integration/linux/init.zig"),
        .target = arm_linux,
        .optimize = .ReleaseFast,
    });
    init_mod.addImport("scene", linux_scene);
    init_mod.addImport("scene42", linux_scene42);
    init_mod.addImport("integration_tests", tests_mod);
    const init = b.addExecutable(.{ .name = "init", .root_module = init_mod });
    const install_init = b.addInstallFile(init.getEmittedBin(), "integration/init");
    b.step("integration-init", "Build the Linux tests' init (zig-out/integration/init)").dependOn(&install_init.step);

    // The same init for a Pi 4: a 64-bit kernel, so a 64-bit userspace to boot into.
    const arm64_linux = b.resolveTargetQuery(.{
        .cpu_arch = .aarch64,
        .os_tag = .linux,
        .cpu_model = .{ .explicit = &std.Target.aarch64.cpu.cortex_a72 },
    });
    const linux64_qpu = b.createModule(.{ .root_source_file = b.path("src/vc4/qpu.zig"), .target = arm64_linux, .optimize = .ReleaseFast });
    const linux64_scene = b.createModule(.{ .root_source_file = b.path("integration/scene.zig"), .target = arm64_linux, .optimize = .ReleaseFast });
    linux64_scene.addImport("qpu", linux64_qpu);
    const linux64_scene42 = sceneForV3d42(b, arm64_linux);
    const init64_mod = b.createModule(.{
        .root_source_file = b.path("integration/linux/init.zig"),
        .target = arm64_linux,
        .optimize = .ReleaseFast,
    });
    init64_mod.addImport("scene", linux64_scene);
    init64_mod.addImport("scene42", linux64_scene42);
    init64_mod.addImport("integration_tests", tests_mod);
    const init64 = b.addExecutable(.{ .name = "init64", .root_module = init64_mod });
    b.step("integration-init64", "Build the 64-bit Linux tests' init (zig-out/integration/init64)")
        .dependOn(&b.addInstallFile(init64.getEmittedBin(), "integration/init64").step);

    const host = b.graph.host;
    const mkimage = b.addExecutable(.{ .name = "fauxpi-mkimage", .root_module = b.createModule(.{
        .root_source_file = b.path("integration/mkimage.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    }) });
    const runner_mod = b.createModule(.{
        .root_source_file = b.path("integration/run.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    });
    runner_mod.addImport("integration_tests", tests_mod);
    runner_mod.addImport("firmware", b.createModule(.{
        .root_source_file = b.path("integration/firmware.zig"),
        .target = host,
        .optimize = .ReleaseSafe,
    }));
    const runner = b.addExecutable(.{ .name = "fauxpi-integration", .root_module = runner_mod });

    const run = b.addRunArtifact(runner);
    run.addPrefixedFileArg("--fauxpi=", fauxpi.getEmittedBin());
    run.addPrefixedFileArg("--kernel=", kernel_img.getOutput());
    run.addPrefixedFileArg("--mkimage=", mkimage.getEmittedBin());
    run.addPrefixedFileArg("--init=", init.getEmittedBin());
    run.addPrefixedFileArg("--init64=", init64.getEmittedBin());
    run.addPrefixedFileArg("--linux-config=", b.path("integration/linux/armv6.config"));
    run.addPrefixedFileArg("--linux-config-v7=", b.path("integration/linux/armv7.config"));
    run.addPrefixedFileArg("--linux-config64=", b.path("integration/linux/linux64.config"));
    run.addPrefixedFileArg("--linux-config-vc4=", b.path("integration/linux/vc4.config"));
    run.addPrefixedFileArg("--linux-config-v3d=", b.path("integration/linux/v3d.config"));
    run.addPrefixedFileArg("--linux-config-usb=", b.path("integration/linux/usb.config"));
    run.addPassthruArgs();
    run.has_side_effects = true;
    run.stdio = .inherit;
    const step = b.step("integration", "Boot FauxPi's integration tests in it and report (-- --help)");
    step.dependOn(&run.step);
    step.dependOn(&install_kernel.step);

    // The runner's own unit tests go with the rest, so that `zig build test` covers what decides
    // which kernel a board boots and what goes on its card, without booting anything.
    test_step.dependOn(&b.addRunArtifact(b.addTest(.{ .root_module = runner_mod })).step);
}

/// What `git <args>` prints in the source tree, trimmed; null without git or its history.
fn gitOutput(b: *std.Build, args: []const []const u8) ?[]const u8 {
    var argv: std.ArrayList([]const u8) = .empty;
    argv.append(b.allocator, "git") catch return null;
    argv.appendSlice(b.allocator, args) catch return null;
    var code: u8 = 0;
    const out = b.runAllowFail(argv.items, &code, .ignore) catch return null;
    const trimmed = std.mem.trim(u8, out, " \t\r\n");
    return if (trimmed.len == 0) null else trimmed;
}

/// The date of the commit built as a version: 2026-11-05 is 2026.11.5.
fn gitVersion(b: *std.Build) []const u8 {
    const date = gitOutput(b, &.{ "log", "-1", "--format=%cs" }) orelse return "unknown";
    var parts = std.mem.splitScalar(u8, date, '-');
    const year = std.fmt.parseInt(u16, parts.next() orelse "", 10) catch return "unknown";
    const month = std.fmt.parseInt(u8, parts.next() orelse "", 10) catch return "unknown";
    const day = std.fmt.parseInt(u8, parts.next() orelse "", 10) catch return "unknown";
    return b.fmt("{d}.{d}.{d}", .{ year, month, day });
}
