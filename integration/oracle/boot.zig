//! A `kernel8.img` for the Pi 4 and Pi 400 (BCM2711) that asks the V3D what it is and says so on
//! the PL011. It is the first step of a hardware oracle: the same image runs under FauxPi and on
//! a real board, and what it prints can be compared word for word.
//!
//! The identity registers are the right place to start because they are the only part of the GPU
//! whose correct value is a fact about the silicon rather than a conclusion about a driver. Every
//! other check needs a control list, which needs the V3D MMU, which needs memory the GPU can
//! reach; these six words need none of that, so a disagreement here is unambiguous.
//!
//! It prints one `KEY=VALUE` line per register and then `END`, so a reader can match lines rather
//! than count them, and a line that never arrives is as informative as a wrong one.
//!
//! Addresses are the ARM physical ones a BCM2711 presents, which is what the kernel's own
//! `fec00000.v3d` node says: the V3D hub at `0xfec00000`, its core zero `0x4000` above that, and
//! the PL011 at `0xfe201000`. Nothing here uses the device tree, so there is nothing to fall out
//! of step with.
//!
//! The MMU stays off. With it off, every access is Device-nGnRnE, so a register read is a register
//! read and no cache can answer it from a stale line -- which is exactly what this image wants,
//! and is also why it can say nothing yet about the coherency a control list will need.

const uart: u32 = 0xfe20_1000;
const v3d_hub: u32 = 0xfec0_0000;
const v3d_core0: u32 = v3d_hub + 0x4000;

/// Where each word this image reports lives, and the name it is printed under. The names are the
/// register names the model uses, so a difference can be looked up without a map.
const Reg = struct { name: []const u8, at: u32 };
const regs = [_]Reg{
    .{ .name = "CTL_IDENT0", .at = v3d_core0 + 0x0000 },
    .{ .name = "CTL_IDENT1", .at = v3d_core0 + 0x0004 },
    .{ .name = "CTL_IDENT2", .at = v3d_core0 + 0x0008 },
    .{ .name = "HUB_IDENT0", .at = v3d_hub + 0x0008 },
    .{ .name = "HUB_IDENT1", .at = v3d_hub + 0x000c },
    .{ .name = "HUB_IDENT2", .at = v3d_hub + 0x0010 },
    .{ .name = "HUB_IDENT3", .at = v3d_hub + 0x0014 },
};

export fn _start() linksection(".text.boot") callconv(.naked) noreturn {
    asm volatile (
    // EL2: hand over to EL1 in AArch64, as the firmware's kernel is handed to.
        \\ movz x0, #0x8000, lsl #16
        \\ msr hcr_el2, x0
        \\ mov x0, #0x3c5
        \\ msr spsr_el2, x0
        \\ adr x0, 1f
        \\ msr elr_el2, x0
        \\ eret
        \\
        \\1:
        // Only the first core goes on; the other three park. The firmware releases all four at
        // the same address, and four cores writing one UART would interleave their lines.
        \\ mrs x0, mpidr_el1
        \\ and x0, x0, #3
        \\ cbz x0, 3f
        \\2:
        \\ wfe
        \\ b 2b
        \\3:
        // A stack below the image, which is loaded at 0x80000 and is far smaller than that.
        \\ mov sp, #0x80000
        \\ bl %[main]
        \\4:
        \\ b 4b
        :
        : [main] "S" (&main),
    );
}

fn putc(c: u8) void {
    const dr: *volatile u32 = @ptrFromInt(uart);
    const fr: *volatile u32 = @ptrFromInt(uart + 0x18);
    // Wait for room in the transmit FIFO. TXFF is bit 5.
    while (fr.* & (1 << 5) != 0) {}
    dr.* = c;
}

fn puts(s: []const u8) void {
    for (s) |c| putc(c);
}

fn putHex(v: u32) void {
    const digits = "0123456789abcdef";
    var i: u5 = 8;
    while (i > 0) {
        i -= 1;
        putc(digits[(v >> (@as(u5, i) * 4)) & 0xf]);
    }
}

export fn main() callconv(.c) void {
    puts("V3D-IDENT\n");
    for (regs) |r| {
        const p: *volatile u32 = @ptrFromInt(r.at);
        const v = p.*;
        puts(r.name);
        putc('=');
        putHex(v);
        putc('\n');
    }
    puts("END\n");
}
