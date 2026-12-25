//! FauxPi's Pi 4 boot test: a `kernel8.img` for the Raspberry Pi 4 (BCM2711) that does what a
//! kernel does to get its first interrupt, and says on the PL011 whether it got it.
//!
//! It drops from EL2 to EL1, brings up the GIC-400's distributor and its own CPU interface,
//! enables the EL1 physical timer's `GIC_PPI 14`, arms `CNTP` and waits. Its vector
//! acknowledges, ends the interrupt, and prints whether the ID it was given is the 30 that
//! `bcm2711.dtsi` promises. The line it prints is:
//!
//!     W        setting up finished, interrupts unmasked, waiting
//!     Y / N    the interrupt arrived, and the ID was or was not 30
//!     T        it never arrived, the guest having waited well past when it was due
//!
//! so `WY` is a pass and `WT` is a Pi 4 that never got its tick. The count it waits for is two
//! instructions a turn, and `--clock instructions` spends about 256 of those a microsecond, so
//! it waits some two milliseconds for a tick due in a tenth of one: wide, because what it must
//! not do is give up early on a working chip. It waits by counting rather
//! than in `wfi`, and spins rather than parking in `wfe`, so that a guest that is never
//! interrupted still retires instructions: the run is stopped by a budget of them, which a
//! halted core would never spend, leaving a failed test to hang instead of fail. Nothing needs
//! the device tree, RAM beyond the image, or a stack: it is forty instructions so that what it
//! proves is the chip and not itself.
//!
//! The addresses are where `bcm2711.dtsi` puts them, and appear only in the assembly so that
//! there is nothing beside it to fall out of step: the PL011 at `0xfe201000`, and on the
//! ARM-local bus the GIC's distributor at `0xff841000` and its CPU interface at `0xff842000`.

/// `GIC_PPI 14`, the EL1 physical timer, which is interrupt ID 16 + 14.
const timer_ppi: u32 = 30;

export fn _start() linksection(".text.boot") callconv(.naked) noreturn {
    asm volatile (
    // EL2: hand over to EL1 in AArch64, as the firmware's kernel is handed to
        \\ movz x0, #0x8000, lsl #16
        \\ msr hcr_el2, x0
        \\ mov x0, #0x3c5
        \\ msr spsr_el2, x0
        \\ adr x0, 4f
        \\ msr elr_el2, x0
        \\ eret
        \\
        \\4:
        \\ movz x8, #0xfe20, lsl #16
        \\ movk x8, #0x1000
        \\ movz x1, #0xff84, lsl #16
        \\ movk x1, #0x1000
        \\ movz x3, #0xff84, lsl #16
        \\ movk x3, #0x2000
        \\
        \\ adr x0, 2f
        \\ msr vbar_el1, x0
        \\
        \\ mov w2, #1
        \\ str w2, [x1]
        \\ mov w2, #0xf0
        \\ str w2, [x3, #4]
        \\ mov w2, #1
        \\ str w2, [x3]
        \\ mov w2, #0x40000000
        \\ str w2, [x1, #0x100]
        \\
        \\ mov x4, #2000
        \\ msr cntp_tval_el0, x4
        \\ mov x4, #1
        \\ msr cntp_ctl_el0, x4
        \\
        \\ mov w2, #0x57
        \\ strb w2, [x8]
        \\ msr daifclr, #2
        \\ movz w9, #4, lsl #16
        \\1:
        \\ subs w9, w9, #1
        \\ b.ne 1b
        \\ mov w2, #0x54
        \\ strb w2, [x8]
        \\ mov w2, #0x0a
        \\ strb w2, [x8]
        \\5:
        \\ b 5b
        \\
        \\ .balign 2048
        \\2:
        \\ .space 0x280
        \\ ldr w5, [x3, #0x0c]
        \\ str w5, [x3, #0x10]
        \\ mov w6, #0x4e
        \\ mov w7, #0x59
        \\ cmp w5, %[ppi]
        \\ csel w6, w7, w6, eq
        \\ strb w6, [x8]
        \\ mov w2, #0x0a
        \\ strb w2, [x8]
        \\3:
        \\ b 3b
        :
        : [ppi] "i" (timer_ppi),
    );
}
