/* The V3D identity oracle, as the firmware loads a raw 64-bit kernel8.img: at 0x80000, started
   there. `.eh_frame` is discarded so that nothing is placed in front of `_start`: the image
   is loaded raw, so the first byte of it is the first instruction run. */
ENTRY(_start)

SECTIONS
{
    . = 0x80000;
    .text : {
        KEEP(*(.text.boot))
        *(.text .text.*)
    }
    /* The exception vectors, which VBAR_EL1 points at and the architecture requires to be aligned
       to 2048 bytes. Their own section, because `.text.*` above would otherwise swallow them and
       put them wherever they fell. */
    .vectors : ALIGN(2048) {
        KEEP(*(.vectors))
    }
    .rodata : ALIGN(16) {
        *(.rodata .rodata.*)
    }
    .data : ALIGN(16) {
        *(.data .data.*)
    }
    .bss (NOLOAD) : ALIGN(16) {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }
    /DISCARD/ : {
        *(.comment)
        *(.eh_frame)
        *(.eh_frame_hdr)
        *(.note*)
    }
}
