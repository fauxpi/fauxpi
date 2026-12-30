//! ARM1176JZF-S Processor Core Emulator (ARMv6K + Thumb + VFPv2 + CP15 MMU).
//!
//! Designed for high-speed execution of the Linux 6.12 ARMv6 kernel and
//! userland applications:
//! - Flat active register file `r[0..15]` with mode-banked `r8..r14` and `SPSR`
//! - Inline Instruction TLB caching the current 4 KB code page pointer for
//!   zero-overhead instruction fetches within basic blocks
//! - Base-restored Data Abort semantics for Linux demand paging and COW (`fork`)
//! - Immediate `WFI` detection to fast-forward idle time to the next timer/IO IRQ.

const std = @import("std");
const mmu_mod = @import("mmu.zig");
const vfp_mod = @import("vfp.zig");
const dec = @import("decoder.zig");
const thumb2 = @import("thumb2.zig");
const aarch64_mod = @import("aarch64.zig");
const atomic_ram = @import("atomic_ram.zig");
const jit_mod = @import("jit.zig");
const cp14 = @import("cp14.zig");
const neon = @import("neon.zig");

pub const Mmu = mmu_mod.Mmu;
pub const Vfp = vfp_mod.Vfp;
pub const PsrFlags = dec.PsrFlags;
pub const PstateFlags = aarch64_mod.PstateFlags;

pub const icache_pages: usize = 1024;
pub const icache_size: usize = icache_pages << 10;
pub const icache_mask: usize = icache_size - 1;

pub const thumb_icache_pages: usize = 16;
pub const thumb_icache_size: usize = thumb_icache_pages * 2048;

pub const ThumbOp = enum(u8) {
    slow = 0,
    lsl_imm,
    lsr_imm,
    asr_imm,
    add_reg3,
    sub_reg3,
    add_imm3,
    sub_imm3,
    mov_imm8,
    cmp_imm8,
    add_imm8,
    sub_imm8,
    alu_and,
    alu_eor,
    alu_lsl,
    alu_lsr,
    alu_asr,
    alu_adc,
    alu_sbc,
    alu_ror,
    alu_tst,
    alu_neg,
    alu_cmp,
    alu_cmn,
    alu_orr,
    alu_mul,
    alu_bic,
    alu_mvn,
    hi_add,
    hi_cmp,
    hi_mov,
    bx,
    blx_reg,
    ldr_lit,
    str_reg,
    strh_reg,
    strb_reg,
    ldrsb_reg,
    ldr_reg,
    ldrh_reg,
    ldrb_reg,
    ldrsh_reg,
    str_imm,
    ldr_imm,
    strb_imm,
    ldrb_imm,
    strh_imm,
    ldrh_imm,
    str_sp,
    ldr_sp,
    add_pc,
    add_sp_rd,
    add_sp_imm,
    sub_sp_imm,
    sxth,
    sxtb,
    uxth,
    uxtb,
    rev,
    rev16,
    revsh,
    push,
    pop,
    pop_pc,
    stmia,
    ldmia,
    b_cond,
    b_uncond,
    bl_prefix,
    bl_suffix,
    blx_suffix,
    bl_pair,
    blx_pair,
    b_w_pair,
    movw_pair,
    movt_pair,
    nop,
    jit_trace,
    /// A Thumb-2 instruction (or IT, CBZ, CBNZ), run by `thumb2.zig` (the Cortex-A53's).
    t32,
};

pub const ThumbSlot = struct {
    raw: u16 = 0xffff,
    op: ThumbOp = .slow,
    rd: u8 = 0,
    rn: u8 = 0,
    rm: u8 = 0,
    imm: u16 = 0,
};

pub const DecodedSlot = struct {
    raw: u32 = 0xffff_ffff,
    op: u8 = 0,
    rd: u8 = 0,
    rn: u8 = 0,
    rm: u8 = 0,
    imm: u64 = 0,
};

pub const ArmOp = enum(u8) {
    // Data Processing Immediate (S == 0, rd != 15, rn != 15)
    add_imm_al,
    sub_imm_al,
    rsb_imm_al,
    adc_imm_al,
    sbc_imm_al,
    rsc_imm_al,
    and_imm_al,
    orr_imm_al,
    eor_imm_al,
    bic_imm_al,
    mov_imm_al,
    mvn_imm_al,
    // Compare / Test Immediate (S == 1, rn != 15)
    cmp_imm_al,
    cmn_imm_al,
    tst_imm_al,
    teq_imm_al,
    // Data Processing Immediate with flags (S == 1, rd != 15, rn != 15)
    adds_imm_al,
    subs_imm_al,
    adcs_imm_al,
    sbcs_imm_al,
    // MOVW / MOVT (rd != 15)
    movw_al,
    movt_al,
    // Fused 2-instruction superinstructions (unconditional first instruction + branch / movt / load / store)
    cmp_imm_bcond_al,
    cmp_reg_bcond_al,
    tst_imm_bcond_al,
    tst_reg_bcond_al,
    subs_imm_bcond_al,
    adds_imm_bcond_al,
    movw_movt_al,
    mov_pair_reg_al,
    ldr_pair_imm_al,
    str_pair_imm_al,
    ldr_imm_cmp0_al,
    // Unshifted Register Data Processing (S == 0, shift == 0, rd != 15, rn != 15, rm != 15)
    add_reg_al,
    sub_reg_al,
    rsb_reg_al,
    adc_reg_al,
    sbc_reg_al,
    rsc_reg_al,
    and_reg_al,
    orr_reg_al,
    eor_reg_al,
    bic_reg_al,
    mov_reg_al,
    mvn_reg_al,
    adds_reg_al,
    subs_reg_al,
    adcs_reg_al,
    sbcs_reg_al,
    // Unshifted Register Compare / Test (S == 1, shift == 0, rn != 15, rm != 15)
    cmp_reg_al,
    cmn_reg_al,
    tst_reg_al,
    teq_reg_al,
    // Shifted Register Data Processing (bit4 == 0, S == 0, shift_imm != 0, rd != 15, rn != 15, rm != 15)
    lsl_imm_al,
    lsr_imm_al,
    asr_imm_al,
    mvn_lsl_imm_al,
    mvn_lsr_imm_al,
    add_lsl_reg_al,
    sub_lsl_reg_al,
    rsb_lsl_reg_al,
    orr_lsl_reg_al,
    eor_lsl_reg_al,
    and_lsl_reg_al,
    bic_lsl_reg_al,
    add_lsr_reg_al,
    sub_lsr_reg_al,
    rsb_lsr_reg_al,
    orr_lsr_reg_al,
    eor_lsr_reg_al,
    and_lsr_reg_al,
    bic_lsr_reg_al,
    add_asr_reg_al,
    sub_asr_reg_al,
    orr_asr_reg_al,
    and_asr_reg_al,
    bic_asr_reg_al,
    cmp_lsl_reg_al,
    cmp_lsr_reg_al,
    tst_lsl_reg_al,
    tst_lsr_reg_al,
    // Single Load/Store Immediate & Register Offset
    ldr_imm_al,
    str_imm_al,
    ldrb_imm_al,
    strb_imm_al,
    ldr_lit_al,
    ldrh_imm_al,
    strh_imm_al,
    ldrsb_imm_al,
    ldrsh_imm_al,
    ldrh_reg_al,
    strh_reg_al,
    ldrsb_reg_al,
    ldrsh_reg_al,
    ldrd_imm_al,
    strd_imm_al,
    ldr_wb_al,
    str_wb_al,
    ldrb_wb_al,
    strb_wb_al,
    ldr_reg_lsl_al,
    str_reg_lsl_al,
    ldrb_reg_lsl_al,
    strb_reg_lsl_al,
    ldr_reg_sub_lsl_al,
    str_reg_sub_lsl_al,
    ldrb_reg_sub_lsl_al,
    strb_reg_sub_lsl_al,
    ldr_reg_lsr_al,
    str_reg_lsr_al,
    ldm_al,
    ldm_pc_al,
    stm_al,
    // Branches, Multiply, Atomics & Media
    b_al,
    bl_al,
    bx_lr_al,
    bx_reg_al,
    blx_reg_al,
    clz_al,
    mul_al,
    mla_al,
    mls_al,
    umull_al,
    umlal_al,
    smull_al,
    smlal_al,
    ldrex_al,
    strex_al,
    ldrexd_al,
    strexd_al,
    ldrexb_al,
    strexb_al,
    ldrexh_al,
    strexh_al,
    uxtb_al,
    uxth_al,
    sxtb_al,
    sxth_al,
    uxtab_al,
    uxtah_al,
    sxtab_al,
    sxtah_al,
    rev_al,
    rev16_al,
    rbit_al,
    ubfx_al,
    sbfx_al,
    bfi_al,
    bfc_al,
    udiv_al,
    sdiv_al,
    vldr_f64_al,
    vstr_f64_al,
    vldr_f32_al,
    vstr_f32_al,
    vldm_al,
    vstm_al,
    vmov_r_f64_al,
    vmov_f64_r_al,
    vmov_r_f32_al,
    vmov_f32_r_al,
    vmrs_apsr_al,
    vadd_f64_al,
    vsub_f64_al,
    vmul_f64_al,
    vdiv_f64_al,
    vmla_f64_al,
    vmls_f64_al,
    vmov_f64_al,
    vcmp_f64_al,
    vcmpz_f64_al,
    vadd_f32_al,
    vsub_f32_al,
    vmul_f32_al,
    vdiv_f32_al,
    vmla_f32_al,
    vmls_f32_al,
    vmov_f32_al,
    vfp_dp_al,
    vfp_ls_multi_al,
    mrs_cpsr_al,
    msr_cpsr_c_al,
    mrc_tpidruro_al,
    mrc_tpidrurw_al,
    mrc_tpidrprw_al,
    mcr_barrier_al,
    nop_al,
    yield_wfe_al,
    clrex_al,
    dmb_dsb_v7_al,
    cpsid_al,
    cpsie_al,
    // Pre-classified group fallbacks
    dp_imm_general,
    dp_reg_general,
    misc_000,
    mul_extra_ls,
    ls_wb_imm,
    ls_wb_reg,
    ls_multiple,
    media,
    coproc_svc,
    unconditional,
    jit_trace,
};

pub noinline fn decodeArm32(inst: u32) DecodedSlot {
    const cond: u4 = @truncate(inst >> 28);
    if (cond == 0xf) {
        if ((inst & 0x0f00_0000) == 0x0500_0000 or (inst & 0x0f00_0000) == 0x0700_0000) {
            if ((inst & 0x0fff_fff0) == 0x057f_f010) {
                return .{ .raw = inst, .op = @backingInt(ArmOp.clrex_al) };
            } else if ((inst & 0x0fff_ffe0) == 0x057f_f040) {
                return .{ .raw = inst, .op = @backingInt(ArmOp.dmb_dsb_v7_al), .rd = @intFromBool((inst & 0x10) == 0) };
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.nop_al) }; // PLD / PLI / ISB
        }
        if ((inst & 0x0ff3_0020) == 0x0100_0000) {
            const imod: u2 = @truncate((inst >> 18) & 3);
            const mask_bits: u32 = inst & 0x1c0;
            if (imod == 0b11) {
                return .{ .raw = inst, .op = @backingInt(ArmOp.cpsid_al), .imm = mask_bits };
            } else if (imod == 0b10) {
                return .{ .raw = inst, .op = @backingInt(ArmOp.cpsie_al), .imm = ~mask_bits };
            }
        }
        return .{ .raw = inst, .op = @backingInt(ArmOp.unconditional) };
    }
    const top3: u3 = @truncate((inst >> 25) & 7);
    switch (top3) {
        0b000 => {
            const bit4 = (inst & (1 << 4)) != 0;
            const bit7 = (inst & (1 << 7)) != 0;
            if (bit4 and bit7) {
                const sh: u2 = @truncate((inst >> 5) & 3);
                if (sh == 0b00) {
                    if ((inst & (1 << 24)) == 0) {
                        const mul_op: u3 = @truncate((inst >> 21) & 7);
                        const s = (inst & (1 << 20)) != 0;
                        const rd_hi: u4 = @truncate((inst >> 16) & 0xf);
                        const rn_lo: u4 = @truncate((inst >> 12) & 0xf);
                        const rs: u4 = @truncate((inst >> 8) & 0xf);
                        const rm: u4 = @truncate(inst & 0xf);
                        if (!s and rd_hi != 15 and rs != 15 and rm != 15) {
                            if (mul_op == 0b000) {
                                return .{
                                    .raw = inst,
                                    .op = @backingInt(ArmOp.mul_al),
                                    .rd = rd_hi,
                                    .rn = rs,
                                    .rm = rm,
                                };
                            } else if (rn_lo != 15) {
                                const m_op: ?ArmOp = switch (mul_op) {
                                    0b001 => .mla_al,
                                    0b011 => .mls_al,
                                    0b100 => .umull_al,
                                    0b101 => .umlal_al,
                                    0b110 => .smull_al,
                                    0b111 => .smlal_al,
                                    else => null,
                                };
                                if (m_op) |mop| {
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(mop),
                                        .rd = rd_hi,
                                        .rn = rs,
                                        .rm = rm,
                                        .imm = rn_lo,
                                    };
                                }
                            }
                        }
                    } else {
                        const sync_op: u4 = @truncate((inst >> 20) & 0xf);
                        const rn: u4 = @truncate((inst >> 16) & 0xf);
                        const rd: u4 = @truncate((inst >> 12) & 0xf);
                        const rm: u4 = @truncate(inst & 0xf);
                        if (rd != 15 and rn != 15) {
                            switch (sync_op) {
                                0b1001 => return .{ .raw = inst, .op = @backingInt(ArmOp.ldrex_al), .rd = rd, .rn = rn },
                                0b1000 => if (rm != 15) return .{ .raw = inst, .op = @backingInt(ArmOp.strex_al), .rd = rd, .rn = rn, .rm = rm },
                                0b1011 => if ((rd & 1) == 0 and rd != 14) return .{ .raw = inst, .op = @backingInt(ArmOp.ldrexd_al), .rd = rd, .rn = rn },
                                0b1010 => if ((rm & 1) == 0 and rm != 14) return .{ .raw = inst, .op = @backingInt(ArmOp.strexd_al), .rd = rd, .rn = rn, .rm = rm },
                                0b1101 => return .{ .raw = inst, .op = @backingInt(ArmOp.ldrexb_al), .rd = rd, .rn = rn },
                                0b1100 => if (rm != 15) return .{ .raw = inst, .op = @backingInt(ArmOp.strexb_al), .rd = rd, .rn = rn, .rm = rm },
                                0b1111 => return .{ .raw = inst, .op = @backingInt(ArmOp.ldrexh_al), .rd = rd, .rn = rn },
                                0b1110 => if (rm != 15) return .{ .raw = inst, .op = @backingInt(ArmOp.strexh_al), .rd = rd, .rn = rn, .rm = rm },
                                else => {},
                            }
                        }
                    }
                } else if ((inst & (1 << 24)) != 0 and (inst & (1 << 21)) == 0) {
                    const rn: u4 = @truncate((inst >> 16) & 0xf);
                    const rd: u4 = @truncate((inst >> 12) & 0xf);
                    const u = (inst & (1 << 23)) != 0;
                    const l = (inst & (1 << 20)) != 0;
                    if (rd != 15 and rn != 15) {
                        if ((inst & (1 << 22)) != 0) {
                            const imm8: u32 = (((inst >> 8) & 0xf) << 4) | (inst & 0xf);
                            const signed_off: u32 = if (u) imm8 else (0 -% imm8);
                            if (sh == 0b01) {
                                return .{
                                    .raw = inst,
                                    .op = @backingInt(if (l) ArmOp.ldrh_imm_al else ArmOp.strh_imm_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .imm = signed_off,
                                };
                            } else if (l) {
                                return .{
                                    .raw = inst,
                                    .op = @backingInt(if (sh == 0b10) ArmOp.ldrsb_imm_al else ArmOp.ldrsh_imm_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .imm = signed_off,
                                };
                            } else if ((rd & 1) == 0 and rd != 14) {
                                return .{
                                    .raw = inst,
                                    .op = @backingInt(if (sh == 0b10) ArmOp.ldrd_imm_al else ArmOp.strd_imm_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .imm = signed_off,
                                };
                            }
                        } else if (u) {
                            const rm: u4 = @truncate(inst & 0xf);
                            if (rm != 15) {
                                if (sh == 0b01) {
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (l) ArmOp.ldrh_reg_al else ArmOp.strh_reg_al),
                                        .rd = rd,
                                        .rn = rn,
                                        .rm = rm,
                                    };
                                } else if (l) {
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (sh == 0b10) ArmOp.ldrsb_reg_al else ArmOp.ldrsh_reg_al),
                                        .rd = rd,
                                        .rn = rn,
                                        .rm = rm,
                                    };
                                }
                            }
                        }
                    }
                }
                return .{ .raw = inst, .op = @backingInt(ArmOp.mul_extra_ls) };
            }

            const op: u4 = @truncate((inst >> 21) & 0xf);
            const s = (inst & (1 << 20)) != 0;
            if ((op & 0b1100) == 0b1000 and !s) {
                if ((inst & 0x0fff_ffff) == 0x012f_ff1e) {
                    return .{ .raw = inst, .op = @backingInt(ArmOp.bx_lr_al) };
                }
                if ((inst & 0x0fff_0fff) == 0x010f_0000) {
                    const rd: u4 = @truncate((inst >> 12) & 0xf);
                    if (rd != 15) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.mrs_cpsr_al), .rd = rd };
                    }
                }
                const rm: u4 = @truncate(inst & 0xf);
                if (rm != 15) {
                    if ((inst & 0x0fff_fff0) == 0x012f_ff10) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.bx_reg_al), .rm = rm };
                    }
                    if ((inst & 0x0fff_fff0) == 0x012f_ff30) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.blx_reg_al), .rm = rm };
                    }
                    if ((inst & 0x0fff_0ff0) == 0x016f_0f10) {
                        const rd: u4 = @truncate((inst >> 12) & 0xf);
                        if (rd != 15) {
                            return .{ .raw = inst, .op = @backingInt(ArmOp.clz_al), .rd = rd, .rm = rm };
                        }
                    }
                    if ((inst & 0x0fff_fff0) == 0x0121_f000) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.msr_cpsr_c_al), .rm = rm };
                    }
                }
                return .{ .raw = inst, .op = @backingInt(ArmOp.misc_000) };
            }

            if (!bit4) {
                const rn: u4 = @truncate((inst >> 16) & 0xf);
                const rd: u4 = @truncate((inst >> 12) & 0xf);
                const rm: u4 = @truncate(inst & 0xf);
                const shift_type: u2 = @truncate((inst >> 5) & 3);
                const shift_imm: u5 = @truncate((inst >> 7) & 0x1f);

                if (shift_imm == 0 and shift_type == 0 and rm != 15) {
                    if (!s and rd != 15 and rn != 15) {
                        const fast_op: ?ArmOp = switch (op) {
                            0x0 => .and_reg_al,
                            0x1 => .eor_reg_al,
                            0x2 => .sub_reg_al,
                            0x3 => .rsb_reg_al,
                            0x4 => .add_reg_al,
                            0x5 => .adc_reg_al,
                            0x6 => .sbc_reg_al,
                            0x7 => .rsc_reg_al,
                            0xc => .orr_reg_al,
                            0xd => .mov_reg_al,
                            0xe => .bic_reg_al,
                            0xf => .mvn_reg_al,
                            else => null,
                        };
                        if (fast_op) |fop| {
                            return .{ .raw = inst, .op = @backingInt(fop), .rd = rd, .rn = rn, .rm = rm };
                        }
                    } else if (s and rn != 15) {
                        const fast_s: ?ArmOp = switch (op) {
                            0x2 => if (rd != 15) .subs_reg_al else null,
                            0x4 => if (rd != 15) .adds_reg_al else null,
                            0x5 => if (rd != 15) .adcs_reg_al else null,
                            0x6 => if (rd != 15) .sbcs_reg_al else null,
                            0x8 => .tst_reg_al,
                            0x9 => .teq_reg_al,
                            0xa => .cmp_reg_al,
                            0xb => .cmn_reg_al,
                            else => null,
                        };
                        if (fast_s) |fs| {
                            return .{ .raw = inst, .op = @backingInt(fs), .rd = rd, .rn = rn, .rm = rm };
                        }
                    }
                } else if (!s and shift_imm != 0 and rd != 15 and rm != 15) {
                    if (op == 0xd) {
                        const sh_op: ?ArmOp = switch (shift_type) {
                            0b00 => .lsl_imm_al,
                            0b01 => .lsr_imm_al,
                            0b10 => .asr_imm_al,
                            else => null,
                        };
                        if (sh_op) |sop| {
                            return .{ .raw = inst, .op = @backingInt(sop), .rd = rd, .rm = rm, .imm = shift_imm };
                        }
                    } else if (op == 0xf and (shift_type == 0b00 or shift_type == 0b01)) {
                        return .{
                            .raw = inst,
                            .op = @backingInt(if (shift_type == 0b00) ArmOp.mvn_lsl_imm_al else ArmOp.mvn_lsr_imm_al),
                            .rd = rd,
                            .rm = rm,
                            .imm = shift_imm,
                        };
                    } else if (rn != 15) {
                        if (shift_type == 0b00) {
                            const lsl_op: ?ArmOp = switch (op) {
                                0x0 => .and_lsl_reg_al,
                                0x1 => .eor_lsl_reg_al,
                                0x2 => .sub_lsl_reg_al,
                                0x3 => .rsb_lsl_reg_al,
                                0x4 => .add_lsl_reg_al,
                                0xc => .orr_lsl_reg_al,
                                0xe => .bic_lsl_reg_al,
                                else => null,
                            };
                            if (lsl_op) |lop| {
                                return .{ .raw = inst, .op = @backingInt(lop), .rd = rd, .rn = rn, .rm = rm, .imm = shift_imm };
                            }
                        } else if (shift_type == 0b01) {
                            const lsr_op: ?ArmOp = switch (op) {
                                0x0 => .and_lsr_reg_al,
                                0x1 => .eor_lsr_reg_al,
                                0x2 => .sub_lsr_reg_al,
                                0x3 => .rsb_lsr_reg_al,
                                0x4 => .add_lsr_reg_al,
                                0xc => .orr_lsr_reg_al,
                                0xe => .bic_lsr_reg_al,
                                else => null,
                            };
                            if (lsr_op) |lop| {
                                return .{ .raw = inst, .op = @backingInt(lop), .rd = rd, .rn = rn, .rm = rm, .imm = shift_imm };
                            }
                        } else if (shift_type == 0b10) {
                            const asr_op: ?ArmOp = switch (op) {
                                0x0 => .and_asr_reg_al,
                                0x2 => .sub_asr_reg_al,
                                0x4 => .add_asr_reg_al,
                                0xc => .orr_asr_reg_al,
                                0xe => .bic_asr_reg_al,
                                else => null,
                            };
                            if (asr_op) |aop| {
                                return .{ .raw = inst, .op = @backingInt(aop), .rd = rd, .rn = rn, .rm = rm, .imm = shift_imm };
                            }
                        }
                    }
                } else if (s and shift_imm != 0 and rn != 15 and rm != 15 and (shift_type == 0b00 or shift_type == 0b01)) {
                    if (op == 0xa) {
                        return .{
                            .raw = inst,
                            .op = @backingInt(if (shift_type == 0b00) ArmOp.cmp_lsl_reg_al else ArmOp.cmp_lsr_reg_al),
                            .rn = rn,
                            .rm = rm,
                            .imm = shift_imm,
                        };
                    } else if (op == 0x8) {
                        return .{
                            .raw = inst,
                            .op = @backingInt(if (shift_type == 0b00) ArmOp.tst_lsl_reg_al else ArmOp.tst_lsr_reg_al),
                            .rn = rn,
                            .rm = rm,
                            .imm = shift_imm,
                        };
                    }
                }
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.dp_reg_general) };
        },
        0b001 => {
            const op: u4 = @truncate((inst >> 21) & 0xf);
            const s = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            if ((op & 0b1100) == 0b1000 and !s) {
                if ((op == 0b1000 or op == 0b1010) and rd != 15) {
                    const imm16: u32 = (((inst >> 16) & 0xf) << 12) | (inst & 0xfff);
                    return .{
                        .raw = inst,
                        .op = @backingInt(if (op == 0b1000) ArmOp.movw_al else ArmOp.movt_al),
                        .rd = rd,
                        .imm = imm16,
                    };
                }
                if (op == 0b1001 and rn == 0) {
                    const hint = inst & 0xff;
                    if (hint == 0 or hint > 3) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.nop_al), .rd = if (hint == 4) 4 else 0 };
                    } else if (hint == 1 or hint == 2) {
                        return .{ .raw = inst, .op = @backingInt(ArmOp.yield_wfe_al) };
                    }
                }
                return .{ .raw = inst, .op = @backingInt(ArmOp.dp_imm_general) };
            }

            const imm8: u32 = inst & 0xff;
            const rot: u5 = @as(u5, @truncate((inst >> 8) & 0xf)) * 2;
            const imm32 = std.math.rotr(u32, imm8, rot);

            if (!s and rd != 15 and rn != 15) {
                const fast_op: ?ArmOp = switch (op) {
                    0x0 => .and_imm_al,
                    0x1 => .eor_imm_al,
                    0x2 => .sub_imm_al,
                    0x3 => .rsb_imm_al,
                    0x4 => .add_imm_al,
                    0x5 => .adc_imm_al,
                    0x6 => .sbc_imm_al,
                    0x7 => .rsc_imm_al,
                    0xc => .orr_imm_al,
                    0xd => .mov_imm_al,
                    0xe => .bic_imm_al,
                    0xf => .mvn_imm_al,
                    else => null,
                };
                if (fast_op) |fop| {
                    return .{ .raw = inst, .op = @backingInt(fop), .rd = rd, .rn = rn, .imm = imm32 };
                }
            } else if (s and rn != 15) {
                const fast_s: ?ArmOp = switch (op) {
                    0xa => .cmp_imm_al,
                    0xb => .cmn_imm_al,
                    0x8 => if (rot == 0) .tst_imm_al else null,
                    0x9 => if (rot == 0) .teq_imm_al else null,
                    0x4 => if (rd != 15) .adds_imm_al else null,
                    0x2 => if (rd != 15) .subs_imm_al else null,
                    0x5 => if (rd != 15) .adcs_imm_al else null,
                    0x6 => if (rd != 15) .sbcs_imm_al else null,
                    else => null,
                };
                if (fast_s) |fs| {
                    return .{ .raw = inst, .op = @backingInt(fs), .rd = rd, .rn = rn, .imm = imm32 };
                }
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.dp_imm_general) };
        },
        0b010 => {
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const b = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            const imm12: u32 = inst & 0xfff;
            const signed_off: u32 = if (u) imm12 else (0 -% imm12);
            if (p and !w and rd != 15) {
                if (rn != 15) {
                    const ls_op: ArmOp = if (l)
                        (if (b) .ldrb_imm_al else .ldr_imm_al)
                    else
                        (if (b) .strb_imm_al else .str_imm_al);
                    return .{ .raw = inst, .op = @backingInt(ls_op), .rd = rd, .rn = rn, .imm = signed_off };
                } else if (l and !b) {
                    return .{ .raw = inst, .op = @backingInt(ArmOp.ldr_lit_al), .rd = rd, .imm = signed_off };
                }
            } else if ((p and w) or (!p and !w)) {
                // Pre-index with writeback (`p and w`) or post-index (`!p and !w`, not LDRT/STRT)
                if (rn != 15 and rd != rn and (l or rd != 15) and (!b or rd != 15)) {
                    const addr_off: u32 = if (p) signed_off else 0;
                    const packed_imm: u64 = @as(u64, addr_off) | (@as(u64, signed_off) << 32);
                    const wb_op: ArmOp = if (l)
                        (if (b) .ldrb_wb_al else .ldr_wb_al)
                    else
                        (if (b) .strb_wb_al else .str_wb_al);
                    return .{ .raw = inst, .op = @backingInt(wb_op), .rd = rd, .rn = rn, .imm = packed_imm };
                }
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.ls_wb_imm) };
        },
        0b011 => {
            if ((inst & (1 << 4)) != 0) {
                const op1: u5 = @truncate((inst >> 20) & 0x1f);
                const op2: u3 = @truncate((inst >> 5) & 7);
                const rn: u4 = @truncate((inst >> 16) & 0xf);
                const rd: u4 = @truncate((inst >> 12) & 0xf);
                const rm: u4 = @truncate(inst & 0xf);
                if (op2 == 0b000 and (op1 == 0b10001 or op1 == 0b10011) and rd == 15) {
                    const div_rd: u4 = rn;
                    const div_rn: u4 = rm;
                    const div_rm: u4 = @truncate((inst >> 8) & 0xf);
                    if (div_rd != 15 and div_rn != 15 and div_rm != 15) {
                        return .{
                            .raw = inst,
                            .op = @backingInt(if (op1 == 0b10011) ArmOp.udiv_al else ArmOp.sdiv_al),
                            .rd = div_rd,
                            .rn = div_rn,
                            .rm = div_rm,
                        };
                    }
                }
                if (rd != 15) {
                    if (rm != 15) {
                        if (op2 == 0b011) {
                            const rot: u5 = @as(u5, @truncate((inst >> 10) & 3)) * 8;
                            switch (op1) {
                                0b01110 => return .{
                                    .raw = inst,
                                    .op = @backingInt(if (rn == 15) ArmOp.uxtb_al else ArmOp.uxtab_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .rm = rm,
                                    .imm = rot,
                                },
                                0b01111 => return .{
                                    .raw = inst,
                                    .op = @backingInt(if (rn == 15) ArmOp.uxth_al else ArmOp.uxtah_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .rm = rm,
                                    .imm = rot,
                                },
                                0b01010 => return .{
                                    .raw = inst,
                                    .op = @backingInt(if (rn == 15) ArmOp.sxtb_al else ArmOp.sxtab_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .rm = rm,
                                    .imm = rot,
                                },
                                0b01011 => return .{
                                    .raw = inst,
                                    .op = @backingInt(if (rn == 15) ArmOp.sxth_al else ArmOp.sxtah_al),
                                    .rd = rd,
                                    .rn = rn,
                                    .rm = rm,
                                    .imm = rot,
                                },
                                else => {},
                            }
                        } else if (op1 == 0b01011) {
                            if (op2 == 0b001 and rn == 15) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.rev_al), .rd = rd, .rm = rm };
                            } else if (op2 == 0b101) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.rev16_al), .rd = rd, .rm = rm };
                            }
                        } else if (op1 == 0b01111 and op2 == 0b001) {
                            return .{ .raw = inst, .op = @backingInt(ArmOp.rbit_al), .rd = rd, .rm = rm };
                        } else if ((op1 == 0b11110 or op1 == 0b11111) and (op2 & 0b011) == 0b010) {
                            const lsb: u5 = @truncate((inst >> 7) & 0x1f);
                            const widthm1: u5 = @truncate((inst >> 16) & 0x1f);
                            const width: u6 = @as(u6, widthm1) + 1;
                            const mask: u32 = if (width >= 32) 0xffff_ffff else (@as(u32, 1) << @truncate(width)) -% 1;
                            return .{ .raw = inst, .op = @backingInt(ArmOp.ubfx_al), .rd = rd, .rn = lsb, .rm = rm, .imm = mask };
                        } else if ((op1 == 0b11010 or op1 == 0b11011) and (op2 & 0b011) == 0b010) {
                            const lsb: u5 = @truncate((inst >> 7) & 0x1f);
                            const widthm1: u5 = @truncate((inst >> 16) & 0x1f);
                            const width: u6 = @as(u6, widthm1) + 1;
                            if (width <= 32 - @as(u6, lsb)) {
                                const sh_left: u5 = @truncate(32 - (width + @as(u6, lsb)));
                                const sh_right: u5 = @truncate(32 - width);
                                return .{ .raw = inst, .op = @backingInt(ArmOp.sbfx_al), .rd = rd, .rn = sh_left, .rm = rm, .imm = sh_right };
                            }
                        }
                    }
                    if ((op1 == 0b11100 or op1 == 0b11101) and (op2 & 0b011) == 0b000) {
                        const lsb: u5 = @truncate((inst >> 7) & 0x1f);
                        const msb: u5 = @truncate((inst >> 16) & 0x1f);
                        if (msb >= lsb) {
                            const width: u6 = @as(u6, msb -% lsb) + 1;
                            const mask: u32 = if (width >= 32) 0xffff_ffff else ((@as(u32, 1) << @truncate(width)) -% 1) << lsb;
                            return .{
                                .raw = inst,
                                .op = @backingInt(if (rm == 15) ArmOp.bfc_al else ArmOp.bfi_al),
                                .rd = rd,
                                .rn = lsb,
                                .rm = rm,
                                .imm = mask,
                            };
                        }
                    }
                }
                return .{ .raw = inst, .op = @backingInt(ArmOp.media) };
            }
            // Scaled register offset LDR/STR/LDRB/STRB (P == 1, W == 0)
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const b = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const shift_type: u2 = @truncate((inst >> 5) & 3);
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            const rm: u4 = @truncate(inst & 0xf);
            if (p and !w and rd != 15 and rn != 15 and rm != 15) {
                const shift_imm: u5 = @truncate((inst >> 7) & 0x1f);
                if (shift_type == 0) {
                    const reg_op: ArmOp = if (u)
                        (if (l) (if (b) .ldrb_reg_lsl_al else .ldr_reg_lsl_al) else (if (b) .strb_reg_lsl_al else .str_reg_lsl_al))
                    else
                        (if (l) (if (b) .ldrb_reg_sub_lsl_al else .ldr_reg_sub_lsl_al) else (if (b) .strb_reg_sub_lsl_al else .str_reg_sub_lsl_al));
                    return .{ .raw = inst, .op = @backingInt(reg_op), .rd = rd, .rn = rn, .rm = rm, .imm = shift_imm };
                } else if (shift_type == 0b01 and u and shift_imm != 0 and !b) {
                    return .{
                        .raw = inst,
                        .op = @backingInt(if (l) ArmOp.ldr_reg_lsr_al else ArmOp.str_reg_lsr_al),
                        .rd = rd,
                        .rn = rn,
                        .rm = rm,
                        .imm = shift_imm,
                    };
                }
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.ls_wb_reg) };
        },
        0b100 => {
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const s = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const reg_list: u16 = @truncate(inst & 0xffff);
            if (!s and reg_list != 0 and rn != 15) {
                const count: i32 = @intCast(@popCount(reg_list));
                const total_bytes: i32 = count * 4;
                const start_off: i16 = @intCast(switch (@as(u2, (@as(u2, @intFromBool(p)) << 1) | @intFromBool(u))) {
                    0b00 => -total_bytes + 4, // DA
                    0b01 => 0, // IA
                    0b10 => -total_bytes, // DB
                    0b11 => 4, // IB
                });
                const has_wb = w and (!l or (reg_list & (@as(u16, 1) << rn)) == 0);
                const wb_off: i16 = if (has_wb) @intCast(if (u) total_bytes else -total_bytes) else 0;
                const last_off: u16 = @intCast((count - 1) * 4);
                const packed_imm: u64 = @as(u64, reg_list) |
                    (@as(u64, last_off) << 16) |
                    (@as(u64, @as(u16, @bitCast(start_off))) << 32) |
                    (@as(u64, @as(u16, @bitCast(wb_off))) << 48);
                const op: ArmOp = if (l)
                    (if ((reg_list & (1 << 15)) != 0) .ldm_pc_al else .ldm_al)
                else
                    .stm_al;
                // Pre-detect contiguous register range in r0..r13 (+ optional r14/lr) for single-@memcpy burst
                const low14: u32 = reg_list & 0x3fff;
                const low14_contig = (low14 == 0) or ((low14 & (low14 + (@as(u32, 1) << @intCast(@ctz(low14))))) == 0);
                var first_byte: u8 = 0;
                var contig_meta: u8 = 0;
                if (low14_contig and (l or (reg_list & (1 << 15)) == 0)) {
                    first_byte = if (low14 != 0) @intCast(@ctz(low14) * 4) else 0;
                    const nbytes: u8 = @intCast(@popCount(low14) * 4);
                    const has_lr: u8 = if ((reg_list & (1 << 14)) != 0) 0x40 else 0;
                    contig_meta = 0x80 | has_lr | nbytes;
                }
                return .{
                    .raw = inst,
                    .op = @backingInt(op),
                    .rd = first_byte,
                    .rn = rn,
                    .rm = contig_meta,
                    .imm = packed_imm,
                };
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.ls_multiple) };
        },
        0b101 => {
            const link = (inst & (1 << 24)) != 0;
            const imm24: i24 = @bitCast(@as(u24, @truncate(inst)));
            const shift_imm: i32 = @as(i32, imm24) << 2;
            const offset: u32 = @bitCast(shift_imm);
            return .{
                .raw = inst,
                .op = @backingInt(if (link) ArmOp.bl_al else ArmOp.b_al),
                .imm = offset,
            };
        },
        0b110, 0b111 => {
            if ((inst & 0x0f00_0000) != 0x0f00_0000) {
                const cp_num: u4 = @truncate((inst >> 8) & 0xf);
                if (cp_num == 10 or cp_num == 11) {
                    const is_double = cp_num == 11;
                    if (top3 == 0b110) {
                        if ((inst & 0x0fe0_0000) == 0x0c40_0000) {
                            if (is_double) {
                                const l = (inst & (1 << 20)) != 0;
                                const rt2: u8 = @truncate((inst >> 16) & 0xf);
                                const rt: u8 = @truncate((inst >> 12) & 0xf);
                                const dm: u8 = @truncate((((inst >> 5) & 1) << 4) | (inst & 0xf));
                                if (rt != 15 and rt2 != 15 and (!l or rt != rt2)) {
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (l) ArmOp.vmov_r_f64_al else ArmOp.vmov_f64_r_al),
                                        .rd = rt,
                                        .rn = rt2,
                                        .rm = dm * 2,
                                    };
                                }
                            }
                        } else {
                            const p = (inst & (1 << 24)) != 0;
                            const u = (inst & (1 << 23)) != 0;
                            const d_bit: u8 = @truncate((inst >> 22) & 1);
                            const w = (inst & (1 << 21)) != 0;
                            const l = (inst & (1 << 20)) != 0;
                            const rn: u8 = @truncate((inst >> 16) & 0xf);
                            const vd: u8 = @truncate((inst >> 12) & 0xf);
                            const imm8: u32 = inst & 0xff;
                            const offset_bytes: u32 = imm8 * 4;
                            const signed_off: u32 = if (u) offset_bytes else (0 -% offset_bytes);
                            if (p and !w) {
                                if (is_double) {
                                    const dd: u8 = (d_bit << 4) | vd;
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (l) ArmOp.vldr_f64_al else ArmOp.vstr_f64_al),
                                        .rd = dd * 2,
                                        .rn = rn,
                                        .imm = signed_off,
                                    };
                                } else {
                                    const sd: u8 = (vd << 1) | d_bit;
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (l) ArmOp.vldr_f32_al else ArmOp.vstr_f32_al),
                                        .rd = sd,
                                        .rn = rn,
                                        .imm = signed_off,
                                    };
                                }
                            }
                            const word_count: u32 = if (is_double) (imm8 & ~@as(u32, 1)) else imm8;
                            const first_s: u32 = if (is_double) (@as(u32, (d_bit << 4) | vd) * 2) else ((@as(u32, vd) << 1) | d_bit);
                            if (rn != 15 and word_count > 0 and first_s + word_count <= 64) {
                                const off_i16: i16 = @intCast(offset_bytes);
                                const start_off: i16 = if (u) 0 else -off_i16;
                                const wb_off: i16 = if (w) (if (u) off_i16 else -off_i16) else 0;
                                const last_off: u16 = @intCast((word_count - 1) * 4);
                                const nbytes: u16 = @intCast(word_count * 4);
                                const packed_imm: u64 = @as(u64, nbytes) |
                                    (@as(u64, last_off) << 16) |
                                    (@as(u64, @as(u16, @bitCast(start_off))) << 32) |
                                    (@as(u64, @as(u16, @bitCast(wb_off))) << 48);
                                return .{
                                    .raw = inst,
                                    .op = @backingInt(if (l) ArmOp.vldm_al else ArmOp.vstm_al),
                                    .rd = @intCast(first_s),
                                    .rn = rn,
                                    .rm = @intFromBool(is_double),
                                    .imm = packed_imm,
                                };
                            }
                            return .{ .raw = inst, .op = @backingInt(ArmOp.vfp_ls_multi_al), .rm = @intFromBool(is_double) };
                        }
                    } else {
                        if ((inst & 0x0f00_0010) == 0x0e00_0010) {
                            if ((inst & 0x0fff_ffff) == 0x0ef1_fa10) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.vmrs_apsr_al) };
                            }
                            if (!is_double and ((inst >> 21) & 7) == 0) {
                                const l = (inst & (1 << 20)) != 0;
                                const sn: u8 = @truncate((((inst >> 16) & 0xf) << 1) | ((inst >> 7) & 1));
                                const rt: u8 = @truncate((inst >> 12) & 0xf);
                                if (rt != 15) {
                                    return .{
                                        .raw = inst,
                                        .op = @backingInt(if (l) ArmOp.vmov_r_f32_al else ArmOp.vmov_f32_r_al),
                                        .rd = rt,
                                        .rn = sn,
                                    };
                                }
                            }
                        } else if ((inst & 0x0f00_0010) == 0x0e00_0000) {
                            const p_b: u4 = @truncate((inst >> 23) & 1);
                            const q_b: u4 = @truncate((inst >> 21) & 1);
                            const r_b: u4 = @truncate((inst >> 20) & 1);
                            const s_b: u4 = @truncate((inst >> 6) & 1);
                            const op4: u4 = (p_b << 3) | (q_b << 2) | (r_b << 1) | s_b;
                            const ext_op: u5 = @truncate((((inst >> 16) & 0xf) << 1) | ((inst >> 7) & 1));
                            if (is_double) {
                                const dd: u8 = @truncate((((inst >> 22) & 1) << 4) | ((inst >> 12) & 0xf));
                                const dn: u8 = @truncate((((inst >> 7) & 1) << 4) | ((inst >> 16) & 0xf));
                                const dm: u8 = @truncate((((inst >> 5) & 1) << 4) | (inst & 0xf));
                                const f64_op: ?ArmOp = switch (op4) {
                                    0b0000 => .vmla_f64_al,
                                    0b0001 => .vmls_f64_al,
                                    0b0100 => .vmul_f64_al,
                                    0b0110 => .vadd_f64_al,
                                    0b0111 => .vsub_f64_al,
                                    0b1000 => .vdiv_f64_al,
                                    0b1111 => switch (ext_op) {
                                        0b00000 => .vmov_f64_al,
                                        0b01000, 0b01001 => .vcmp_f64_al,
                                        0b01010, 0b01011 => .vcmpz_f64_al,
                                        else => null,
                                    },
                                    else => null,
                                };
                                if (f64_op) |fop| {
                                    return .{ .raw = inst, .op = @backingInt(fop), .rd = dd, .rn = dn, .rm = dm };
                                }
                            } else {
                                const sd: u8 = @truncate((((inst >> 12) & 0xf) << 1) | ((inst >> 22) & 1));
                                const sn: u8 = @truncate((((inst >> 16) & 0xf) << 1) | ((inst >> 7) & 1));
                                const sm: u8 = @truncate(((inst & 0xf) << 1) | ((inst >> 5) & 1));
                                const f32_op: ?ArmOp = switch (op4) {
                                    0b0000 => .vmla_f32_al,
                                    0b0001 => .vmls_f32_al,
                                    0b0100 => .vmul_f32_al,
                                    0b0110 => .vadd_f32_al,
                                    0b0111 => .vsub_f32_al,
                                    0b1000 => .vdiv_f32_al,
                                    0b1111 => if (sn == 0b00000) .vmov_f32_al else null,
                                    else => null,
                                };
                                if (f32_op) |fop| {
                                    return .{ .raw = inst, .op = @backingInt(fop), .rd = sd, .rn = sn, .rm = sm };
                                }
                            }
                            return .{ .raw = inst, .op = @backingInt(ArmOp.vfp_dp_al) };
                        }
                    }
                } else if (cp_num == 15 and top3 == 0b111 and (inst & 0x0f00_0010) == 0x0e00_0010) {
                    const opc1: u3 = @truncate((inst >> 21) & 7);
                    const l = (inst & (1 << 20)) != 0;
                    const crn: u4 = @truncate((inst >> 16) & 0xf);
                    const rt: u8 = @truncate((inst >> 12) & 0xf);
                    const crm: u4 = @truncate(inst & 0xf);
                    const opc2: u3 = @truncate((inst >> 5) & 7);
                    if (opc1 == 0 and rt != 15) {
                        if (l and crn == 13 and crm == 0) {
                            if (opc2 == 3) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.mrc_tpidruro_al), .rd = rt };
                            } else if (opc2 == 2) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.mrc_tpidrurw_al), .rd = rt };
                            } else if (opc2 == 4) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.mrc_tpidrprw_al), .rd = rt };
                            }
                        } else if (!l and crn == 7) {
                            if (crm == 10 and (opc2 == 4 or opc2 == 5)) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.mcr_barrier_al), .rd = @intFromBool(opc2 == 4) };
                            } else if (crm == 5 and (opc2 == 4 or opc2 == 6)) {
                                return .{ .raw = inst, .op = @backingInt(ArmOp.mcr_barrier_al), .rd = 2 };
                            }
                        }
                    }
                }
            }
            return .{ .raw = inst, .op = @backingInt(ArmOp.coproc_svc) };
        },
    }
}

pub noinline fn decodeAndFuseArm32(inst: u32, code_page_ptr: [*]const u8, page_word: usize) DecodedSlot {
    const d = decodeArm32(inst);
    if (inst < 0xe000_0000 or page_word >= 1022) return d;
    const op: ArmOp = @fromBackingInt(@intCast(d.op));
    switch (op) {
        .cmp_imm_al, .cmp_reg_al, .tst_imm_al, .tst_reg_al, .subs_imm_al, .adds_imm_al => {
            const next_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 1) * 4 ..][0..4], .little);
            if ((next_inst & 0x0f00_0000) == 0x0a00_0000 and next_inst < 0xf000_0000) {
                const after_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 2) * 4 ..][0..4], .little);
                if ((after_inst & 0x0fff_ffe0) != 0x057f_f040) {
                    const b_cond: u8 = @truncate(next_inst >> 28);
                    const imm24: i24 = @bitCast(@as(u24, @truncate(next_inst)));
                    const shift_imm: i32 = @as(i32, imm24) << 2;
                    const target_off: u32 = @bitCast(@as(i32, 12) +% shift_imm);
                    const fused_op: ArmOp = switch (op) {
                        .cmp_imm_al => .cmp_imm_bcond_al,
                        .cmp_reg_al => .cmp_reg_bcond_al,
                        .tst_imm_al => .tst_imm_bcond_al,
                        .tst_reg_al => .tst_reg_bcond_al,
                        .subs_imm_al => .subs_imm_bcond_al,
                        .adds_imm_al => .adds_imm_bcond_al,
                        else => unreachable,
                    };
                    return .{
                        .raw = inst,
                        .op = @backingInt(fused_op),
                        .rd = if (op == .subs_imm_al or op == .adds_imm_al) d.rd else b_cond,
                        .rn = d.rn,
                        .rm = if (op == .subs_imm_al or op == .adds_imm_al) b_cond else d.rm,
                        .imm = (@as(u64, target_off) << 32) | (d.imm & 0xffff_ffff),
                    };
                }
            }
        },
        .movw_al => {
            const next_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 1) * 4 ..][0..4], .little);
            if ((next_inst & 0xfff0_0000) == 0xe340_0000) {
                const rd2: u8 = @truncate((next_inst >> 12) & 0xf);
                if (rd2 == d.rd) {
                    const imm16_hi: u32 = (((next_inst >> 16) & 0xf) << 12) | (next_inst & 0xfff);
                    return .{
                        .raw = inst,
                        .op = @backingInt(ArmOp.movw_movt_al),
                        .rd = d.rd,
                        .imm = (@as(u32, @truncate(d.imm)) & 0xffff) | (imm16_hi << 16),
                    };
                }
            }
        },
        .mov_reg_al => {
            const next_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 1) * 4 ..][0..4], .little);
            if ((next_inst & 0xfff0_0ff0) == 0xe1a0_0000) {
                const rd2: u8 = @truncate((next_inst >> 12) & 0xf);
                const rm2: u8 = @truncate(next_inst & 0xf);
                if (rd2 != 15 and rm2 != 15 and rm2 != d.rd) {
                    return .{
                        .raw = inst,
                        .op = @backingInt(ArmOp.mov_pair_reg_al),
                        .rd = d.rd,
                        .rm = d.rm,
                        .rn = rd2,
                        .imm = rm2,
                    };
                }
            }
        },
        .ldr_imm_al => {
            const next_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 1) * 4 ..][0..4], .little);
            if (d.rd != d.rn and (next_inst & 0xff70_0000) == 0xe510_0000) {
                const rn2: u8 = @truncate((next_inst >> 16) & 0xf);
                const rd2: u8 = @truncate((next_inst >> 12) & 0xf);
                if (rn2 == d.rn and rd2 != 15 and rd2 != d.rd) {
                    const u2_bit = (next_inst & (1 << 23)) != 0;
                    const imm12_2: u32 = next_inst & 0xfff;
                    const off2: u32 = if (u2_bit) imm12_2 else (0 -% imm12_2);
                    return .{
                        .raw = inst,
                        .op = @backingInt(ArmOp.ldr_pair_imm_al),
                        .rd = d.rd,
                        .rn = d.rn,
                        .rm = rd2,
                        .imm = (@as(u64, off2) << 32) | (d.imm & 0xffff_ffff),
                    };
                }
            } else if (next_inst == (0xe350_0000 | (@as(u32, d.rd) << 16))) {
                return .{
                    .raw = inst,
                    .op = @backingInt(ArmOp.ldr_imm_cmp0_al),
                    .rd = d.rd,
                    .rn = d.rn,
                    .imm = d.imm,
                };
            }
        },
        .str_imm_al => {
            const next_inst = std.mem.readInt(u32, code_page_ptr[(page_word + 1) * 4 ..][0..4], .little);
            if ((next_inst & 0xff70_0000) == 0xe500_0000) {
                const rn2: u8 = @truncate((next_inst >> 16) & 0xf);
                const rd2: u8 = @truncate((next_inst >> 12) & 0xf);
                if (rn2 == d.rn and rd2 != 15) {
                    const u2_bit = (next_inst & (1 << 23)) != 0;
                    const imm12_2: u32 = next_inst & 0xfff;
                    const off2: u32 = if (u2_bit) imm12_2 else (0 -% imm12_2);
                    return .{
                        .raw = inst,
                        .op = @backingInt(ArmOp.str_pair_imm_al),
                        .rd = d.rd,
                        .rn = d.rn,
                        .rm = rd2,
                        .imm = (@as(u64, off2) << 32) | (d.imm & 0xffff_ffff),
                    };
                }
            }
        },
        else => {},
    }
    return d;
}

/// Whether a Cortex-A53 runs `hw1` as Thumb-2 (`thumb2.zig`): a 32-bit instruction, IT, CBZ or
/// CBNZ. The ARM1176's Thumb (ARMv6) has none of them but BL and BLX.
pub fn needsThumb2(hw1: u16) bool {
    return thumb2.is32(hw1) or (hw1 & 0xff00 == 0xbf00 and hw1 & 0xf != 0) or (hw1 & 0xf500 == 0xb100);
}

pub noinline fn decodeThumb16(inst: u16, next_hw: ?u16) ThumbSlot {
    const top3: u3 = @truncate(inst >> 13);
    switch (top3) {
        0b000 => {
            const op: u2 = @truncate((inst >> 11) & 3);
            const rd: u8 = @truncate(inst & 7);
            const rm: u8 = @truncate((inst >> 3) & 7);
            if (op != 0b11) {
                const imm5: u16 = (inst >> 6) & 0x1f;
                const top: ThumbOp = switch (op) {
                    0b00 => .lsl_imm,
                    0b01 => .lsr_imm,
                    0b10 => .asr_imm,
                    else => unreachable,
                };
                return .{ .raw = inst, .op = top, .rd = rd, .rm = rm, .imm = imm5 };
            } else {
                const is_imm = (inst & (1 << 10)) != 0;
                const is_sub = (inst & (1 << 9)) != 0;
                const rn_or_imm: u8 = @truncate((inst >> 6) & 7);
                if (is_imm) {
                    return .{
                        .raw = inst,
                        .op = if (is_sub) .sub_imm3 else .add_imm3,
                        .rd = rd,
                        .rn = rm,
                        .imm = rn_or_imm,
                    };
                } else {
                    return .{
                        .raw = inst,
                        .op = if (is_sub) .sub_reg3 else .add_reg3,
                        .rd = rd,
                        .rn = rm,
                        .rm = rn_or_imm,
                    };
                }
            }
        },
        0b001 => {
            const op: u2 = @truncate((inst >> 11) & 3);
            const rd: u8 = @truncate((inst >> 8) & 7);
            const imm8: u16 = inst & 0xff;
            const top: ThumbOp = switch (op) {
                0b00 => .mov_imm8,
                0b01 => .cmp_imm8,
                0b10 => .add_imm8,
                0b11 => .sub_imm8,
            };
            return .{ .raw = inst, .op = top, .rd = rd, .imm = imm8 };
        },
        0b010 => {
            if ((inst & 0xfc00) == 0x4000) {
                const alu_op: u4 = @truncate((inst >> 6) & 0xf);
                const rm: u8 = @truncate((inst >> 3) & 7);
                const rd: u8 = @truncate(inst & 7);
                const top: ThumbOp = @fromBackingInt(@intCast(@backingInt(ThumbOp.alu_and) + alu_op));
                return .{ .raw = inst, .op = top, .rd = rd, .rm = rm };
            } else if ((inst & 0xfc00) == 0x4400) {
                const op: u2 = @truncate((inst >> 8) & 3);
                const rd: u8 = @truncate(((inst >> 4) & 8) | (inst & 7));
                const rm: u8 = @truncate((inst >> 3) & 0xf);
                const top: ThumbOp = switch (op) {
                    0b00 => .hi_add,
                    0b01 => .hi_cmp,
                    0b10 => .hi_mov,
                    0b11 => if ((inst & (1 << 7)) != 0) .blx_reg else .bx,
                };
                return .{ .raw = inst, .op = top, .rd = rd, .rm = rm };
            } else if ((inst & 0xf800) == 0x4800) {
                const rd: u8 = @truncate((inst >> 8) & 7);
                const imm: u16 = (inst & 0xff) * 4;
                return .{ .raw = inst, .op = .ldr_lit, .rd = rd, .imm = imm };
            } else {
                const op: u3 = @truncate((inst >> 9) & 7);
                const rm: u8 = @truncate((inst >> 6) & 7);
                const rn: u8 = @truncate((inst >> 3) & 7);
                const rd: u8 = @truncate(inst & 7);
                const top: ThumbOp = @fromBackingInt(@intCast(@backingInt(ThumbOp.str_reg) + op));
                return .{ .raw = inst, .op = top, .rd = rd, .rn = rn, .rm = rm };
            }
        },
        0b011 => {
            const b = (inst & (1 << 12)) != 0;
            const l = (inst & (1 << 11)) != 0;
            const imm5: u16 = (inst >> 6) & 0x1f;
            const rn: u8 = @truncate((inst >> 3) & 7);
            const rd: u8 = @truncate(inst & 7);
            const top: ThumbOp = if (l) (if (b) .ldrb_imm else .ldr_imm) else (if (b) .strb_imm else .str_imm);
            return .{ .raw = inst, .op = top, .rd = rd, .rn = rn, .imm = if (b) imm5 else imm5 * 4 };
        },
        0b100 => {
            if ((inst & (1 << 12)) == 0) {
                const l = (inst & (1 << 11)) != 0;
                const imm5: u16 = ((inst >> 6) & 0x1f) * 2;
                const rn: u8 = @truncate((inst >> 3) & 7);
                const rd: u8 = @truncate(inst & 7);
                return .{ .raw = inst, .op = if (l) .ldrh_imm else .strh_imm, .rd = rd, .rn = rn, .imm = imm5 };
            } else {
                const l = (inst & (1 << 11)) != 0;
                const rd: u8 = @truncate((inst >> 8) & 7);
                const imm: u16 = (inst & 0xff) * 4;
                return .{ .raw = inst, .op = if (l) .ldr_sp else .str_sp, .rd = rd, .rn = 13, .imm = imm };
            }
        },
        0b101 => {
            if ((inst & (1 << 12)) == 0) {
                const use_sp = (inst & (1 << 11)) != 0;
                const rd: u8 = @truncate((inst >> 8) & 7);
                const imm: u16 = (inst & 0xff) * 4;
                return .{ .raw = inst, .op = if (use_sp) .add_sp_rd else .add_pc, .rd = rd, .imm = imm };
            } else {
                const sub: u4 = @truncate((inst >> 8) & 0xf);
                switch (sub) {
                    0b0000 => {
                        const imm: u16 = (inst & 0x7f) * 4;
                        return .{ .raw = inst, .op = if ((inst & 0x80) != 0) .sub_sp_imm else .add_sp_imm, .imm = imm };
                    },
                    0b0010 => {
                        const op: u2 = @truncate((inst >> 6) & 3);
                        const rm: u8 = @truncate((inst >> 3) & 7);
                        const rd: u8 = @truncate(inst & 7);
                        const top: ThumbOp = switch (op) {
                            0b00 => .sxth,
                            0b01 => .sxtb,
                            0b10 => .uxth,
                            0b11 => .uxtb,
                        };
                        return .{ .raw = inst, .op = top, .rd = rd, .rm = rm };
                    },
                    0b0100, 0b0101 => {
                        const push_lr = (sub & 1) != 0;
                        const rlist: u8 = @truncate(inst & 0xff);
                        const reg_list: u16 = @as(u16, rlist) | (if (push_lr) @as(u16, 1 << 14) else 0);
                        const count: u8 = @popCount(reg_list);
                        if (count > 0) {
                            return .{ .raw = inst, .op = .push, .rn = count * 4, .imm = reg_list };
                        }
                        return .{ .raw = inst, .op = .slow };
                    },
                    0b1010 => {
                        const op: u2 = @truncate((inst >> 6) & 3);
                        const rm: u8 = @truncate((inst >> 3) & 7);
                        const rd: u8 = @truncate(inst & 7);
                        const top: ThumbOp = switch (op) {
                            0b00 => .rev,
                            0b01 => .rev16,
                            0b11 => .revsh,
                            0b10 => .slow,
                        };
                        return .{ .raw = inst, .op = top, .rd = rd, .rm = rm };
                    },
                    0b1100, 0b1101 => {
                        const pop_pc = (sub & 1) != 0;
                        const rlist: u8 = @truncate(inst & 0xff);
                        const count: u8 = @as(u8, @popCount(rlist)) + @intFromBool(pop_pc);
                        if (count > 0) {
                            return .{ .raw = inst, .op = if (pop_pc) .pop_pc else .pop, .rn = count * 4, .rm = rlist };
                        }
                        return .{ .raw = inst, .op = .slow };
                    },
                    0b1111 => {
                        if (inst == 0xbf00) return .{ .raw = inst, .op = .nop };
                        return .{ .raw = inst, .op = .slow };
                    },
                    else => return .{ .raw = inst, .op = .slow },
                }
            }
        },
        0b110 => {
            if ((inst & (1 << 12)) == 0) {
                const l = (inst & (1 << 11)) != 0;
                const rn: u8 = @truncate((inst >> 8) & 7);
                const rlist: u8 = @truncate(inst & 0xff);
                const count: u8 = @popCount(rlist);
                if (count > 0) {
                    return .{ .raw = inst, .op = if (l) .ldmia else .stmia, .rd = count * 4, .rn = rn, .rm = rlist };
                }
                return .{ .raw = inst, .op = .slow };
            } else {
                const cond: u4 = @truncate((inst >> 8) & 0xf);
                if (cond < 0xe) {
                    const imm8: i8 = @bitCast(@as(u8, @truncate(inst)));
                    const offset: i16 = @as(i16, imm8) * 2;
                    return .{ .raw = inst, .op = .b_cond, .rd = cond, .imm = @bitCast(offset) };
                }
                return .{ .raw = inst, .op = .slow };
            }
        },
        0b111 => {
            const op: u2 = @truncate((inst >> 11) & 3);
            const imm11: u16 = inst & 0x7ff;
            switch (op) {
                0b00 => {
                    const s11: i11 = @bitCast(@as(u11, @truncate(imm11)));
                    const offset: i16 = @as(i16, s11) * 2;
                    return .{ .raw = inst, .op = .b_uncond, .imm = @bitCast(offset) };
                },
                0b10 => {
                    if (next_hw) |hw2| {
                        if ((hw2 & 0xf800) == 0xf800 or (hw2 & 0xf800) == 0xe800) {
                            const s11: i32 = @as(i11, @bitCast(@as(u11, @truncate(imm11))));
                            const lo11: i32 = @intCast((hw2 & 0x7ff) << 1);
                            const off32: u32 = @bitCast((s11 << 12) +% lo11);
                            return .{
                                .raw = inst,
                                .op = if ((hw2 & 0x1000) != 0) .bl_pair else .blx_pair,
                                .rn = @truncate(off32 >> 24),
                                .rm = @truncate(off32 >> 16),
                                .imm = @truncate(off32),
                            };
                        } else if ((hw2 & 0xd000) == 0x9000) {
                            // Thumb-2 32-bit unconditional B.W
                            const s_bit: u32 = (inst >> 10) & 1;
                            const j1: u32 = (hw2 >> 13) & 1;
                            const j2: u32 = (hw2 >> 11) & 1;
                            const i1_bit: u32 = ~(j1 ^ s_bit) & 1;
                            const i2_bit: u32 = ~(j2 ^ s_bit) & 1;
                            const imm25: u25 = @truncate((s_bit << 24) | (i1_bit << 23) | (i2_bit << 22) | (@as(u32, inst & 0x3ff) << 12) | (@as(u32, hw2 & 0x7ff) << 1));
                            const off32: u32 = @bitCast(@as(i32, @as(i25, @bitCast(imm25))));
                            return .{
                                .raw = inst,
                                .op = .b_w_pair,
                                .rn = @truncate(off32 >> 24),
                                .rm = @truncate(off32 >> 16),
                                .imm = @truncate(off32),
                            };
                        } else if (((inst & 0xfbf0) == 0xf240 or (inst & 0xfbf0) == 0xf2c0) and (hw2 & 0x8000) == 0) {
                            // Thumb-2 32-bit MOVW / MOVT Rd, #imm16
                            const rd: u8 = @truncate((hw2 >> 8) & 0xf);
                            if (rd < 13) {
                                const imm16: u16 = ((inst & 0xf) << 12) | (((inst >> 10) & 1) << 11) | (((hw2 >> 12) & 7) << 8) | (hw2 & 0xff);
                                return .{
                                    .raw = inst,
                                    .op = if ((inst & 0x0080) != 0) .movt_pair else .movw_pair,
                                    .rd = rd,
                                    .imm = imm16,
                                };
                            }
                        }
                    }
                    const s11: i11 = @bitCast(@as(u11, @truncate(imm11)));
                    return .{ .raw = inst, .op = .bl_prefix, .imm = @bitCast(@as(i16, s11)) };
                },
                0b11 => return .{ .raw = inst, .op = .bl_suffix, .imm = imm11 << 1 },
                0b01 => return .{ .raw = inst, .op = .blx_suffix, .imm = imm11 << 1 },
            }
        },
    }
}

pub const Mode = enum(u5) {
    usr = 0b10000,
    fiq = 0b10001,
    irq = 0b10010,
    svc = 0b10011,
    abt = 0b10111,
    und = 0b11011,
    sys = 0b11111,

    pub inline fn isPrivileged(self: Mode) bool {
        return self != .usr;
    }
};

pub fn Arm1176(comptime Bus: type) type {
    return struct {
        const Self = @This();

        /// Active general-purpose registers r0..r15 (r13=SP, r14=LR, r15=PC)
        r: [16]u32 = @splat(0),
        /// Current Program Status Register
        cpsr: u32 = PsrFlags.I | PsrFlags.F | @backingInt(Mode.svc),

        /// True when executing in 64-bit ARMv8 AArch64 (A64) state (`EL3` / `EL2` / `EL1` / `EL0`)
        is_aarch64: bool = false,
        /// AArch64 64-bit general-purpose registers `X0..X30` plus `X31` (`XZR`/`WZR` == 0)
        x: [32]u64 = @splat(0),
        /// AArch64 Stack Pointers `SP_EL0`, `SP_EL1`, `SP_EL2`, `SP_EL3`
        sp_el: [4]u64 = @splat(0),
        /// AArch64 64-bit Program Counter
        pc64: u64 = 0,
        /// AArch64 Processor State (`NZCV`, `DAIF`, `EL`, `SPSel`)
        pstate: u32 = PstateFlags.D | PstateFlags.A | PstateFlags.I | PstateFlags.F | PstateFlags.M_EL2h,
        /// AArch64 Exception Link Registers (`ELR_EL1..ELR_EL3`)
        elr_el: [4]u64 = @splat(0),
        /// AArch64 Saved Program Status Registers (`SPSR_EL1..SPSR_EL3`)
        spsr_el: [4]u32 = @splat(0),

        /// Banked R8..R12 forUsr/Sys vs FIQ
        usr_r8_12: [5]u32 = @splat(0),
        fiq_r8_12: [5]u32 = @splat(0),

        /// Banked R13 (SP) and R14 (LR) per mode
        bank_r13: [6]u32 = @splat(0), // 0=usr/sys, 1=fiq, 2=irq, 3=svc, 4=abt, 5=und
        bank_r14: [6]u32 = @splat(0),
        /// Saved Program Status Register per exception mode
        bank_spsr: [6]u32 = @splat(0),

        /// CP15 MMU & System Control Coprocessor
        mmu: Mmu = .{},
        /// CP10/CP11 VFPv2 Floating-Point Coprocessor
        vfp: Vfp = .{},

        /// How many instructions this core could not decode, and the first of them. An
        /// instruction the model does not know is executed as a nop so that a guest carries on
        /// -- stopping dead at the first unimplemented corner of the architecture would mean
        /// booting nothing -- but a nop that says nothing is how a wrong answer gets blamed on
        /// the thing being modelled instead of the model.
        ///
        /// A guest whose arithmetic comes back wrong is worth checking against this before
        /// anything else: a vector divide that silently did nothing once cost a long hunt
        /// through the GPU for a fault that was never there.
        undecoded_count: u64 = 0,
        undecoded_inst: u32 = 0,
        undecoded_pc: u64 = 0,
        /// CP14 debug unit, for an ARM1176 or (in AArch32) a Cortex-A53
        debug: cp14.Arm1176Debug = .{},
        debug_v8: cp14.CortexA53Debug = .{},

        /// Exclusive monitor state (`LDREX` / `STREX` / `CLREX`)
        excl_valid: bool = false,
        excl_paddr: u32 = 0,
        /// Value returned by the last load-exclusive (`excl_val_hi` holds the upper half of a 128-bit pair);
        /// the store-exclusive is a compare-and-swap against it so it fails if another core wrote in between
        excl_val: u64 = 0,
        excl_val_hi: u64 = 0,
        /// Private word for host memory barriers (`DMB` / `DSB` while cores run in parallel)
        fence_word: u32 = 0,
        /// True for secondary SMP cores (`1..3`) before wakeup via Mailbox 3 or spin-table
        halted_spin: bool = false,
        /// True when `WFE` or `YIELD` executes so the SMP scheduler switches to the next core immediately
        yield_slice: bool = false,
        spin_wait_count: u32 = 0,

        /// Total executed instructions
        cycles: u64 = 0,
        last_inst: u32 = 0,
        /// PC of a possible spin-wait (a short loop around a barrier, or a call to an empty
        /// function), and a hash of r0..r14 when it last ran. A spin-wait runs again with the same
        /// registers; a loop that is making progress, such as a TLB or cache maintenance loop
        /// stepping through addresses, does not, and keeps its slice.
        last_dmb_pc: u32 = 0xffff_ffff,
        spin_regs: u64 = 0,

        /// Direct-mapped decoded instruction cache (`icache_size` entries, lazily cleared per 64-word block)
        icache: [icache_size]DecodedSlot = undefined,
        /// Physical page base tags (`pbase`) for each 1024-word 4 KB page in `icache` (`0xffff_ffff` = untagged/invalid)
        icache_page_tags: [icache_pages]u32 = @splat(0xffff_ffff),
        /// 16-bit dirty-block masks (1 bit per 64-word block) for each page in `icache`
        icache_page_dirty: [icache_pages]u16 = @splat(0xffff),
        /// Direct-mapped pre-decoded Thumb/Thumb-2 instruction cache (`thumb_icache_size` entries)
        thumb_icache: [thumb_icache_size]ThumbSlot = undefined,
        /// Physical page base tags (`pbase`) for each 2048-halfword 4 KB page in `thumb_icache`
        thumb_icache_page_tags: [thumb_icache_pages]u32 = @splat(0xffff_ffff),
        /// 32-bit dirty-block masks (1 bit per 64-halfword block) for each page in `thumb_icache`
        thumb_icache_page_dirty: [thumb_icache_pages]u32 = @splat(0xffff_ffff),

        /// Per-core native x86-64 JIT code buffer
        jit_buf: jit_mod.JitCodeBuffer = .{},
        /// Number of `Smp.ic_log` entries this core has applied (`syncIcacheInvalidations`)
        ic_seen: u32 = 0,

        pub inline fn icachePageIdx(pbase: u32) usize {
            return @as(usize, (pbase >> 12) ^ (pbase >> 18)) & (icache_pages - 1);
        }

        pub inline fn thumbIcachePageIdx(pbase: u32) usize {
            return @as(usize, (pbase >> 12) ^ (pbase >> 16)) & (thumb_icache_pages - 1);
        }

        pub inline fn prepareIcachePage(self: *Self, page_idx: usize, pbase: u32) [*]DecodedSlot {
            const page_slot = page_idx << 10;
            if (self.icache_page_tags[page_idx] != pbase) {
                self.clearIcachePageDirty(page_idx, page_slot, pbase);
            }
            return self.icache[page_slot..].ptr;
        }

        noinline fn clearIcachePageDirty(self: *Self, page_idx: usize, page_slot: usize, pbase: u32) void {
            if (self.jit_buf.used + 65536 > jit_mod.JitCodeBuffer.capacity) {
                self.invalidateIcache();
            }
            var dirty = self.icache_page_dirty[page_idx];
            while (dirty != 0) {
                const blk_idx: usize = @ctz(dirty);
                dirty &= dirty - 1;
                @memset(self.icache[page_slot + (blk_idx << 6) ..][0..64], .{});
            }
            self.icache_page_dirty[page_idx] = 0;
            self.icache_page_tags[page_idx] = pbase;
        }

        pub inline fn markIcacheDirty(self: *Self, page_idx: usize, page_word: usize) void {
            self.icache_page_dirty[page_idx] |= (@as(u16, 1) << @intCast(page_word >> 6));
        }

        pub inline fn prepareThumbIcachePage(self: *Self, tpage_idx: usize, pbase: u32) [*]ThumbSlot {
            const tpage_slot = tpage_idx << 11;
            if (self.thumb_icache_page_tags[tpage_idx] != pbase) {
                self.clearThumbIcachePageDirty(tpage_idx, tpage_slot, pbase);
            }
            return self.thumb_icache[tpage_slot..].ptr;
        }

        noinline fn clearThumbIcachePageDirty(self: *Self, tpage_idx: usize, tpage_slot: usize, pbase: u32) void {
            var dirty = self.thumb_icache_page_dirty[tpage_idx];
            while (dirty != 0) {
                const blk_idx: usize = @ctz(dirty);
                dirty &= dirty - 1;
                @memset(self.thumb_icache[tpage_slot + (blk_idx << 6) ..][0..64], .{});
            }
            self.thumb_icache_page_dirty[tpage_idx] = 0;
            self.thumb_icache_page_tags[tpage_idx] = pbase;
        }

        pub inline fn markThumbIcacheDirty(self: *Self, tpage_idx: usize, page_hw: usize) void {
            self.thumb_icache_page_dirty[tpage_idx] |= (@as(u32, 1) << @intCast(page_hw >> 6));
        }

        pub inline fn invalidateIcache(self: *Self) void {
            @memset(&self.icache_page_tags, 0xffff_ffff);
            @memset(&self.thumb_icache_page_tags, 0xffff_ffff);
            if (self.jit_buf.used + 65536 > jit_mod.JitCodeBuffer.capacity) {
                self.jit_buf.reset();
            }
        }

        pub inline fn invalidateIcachePage(self: *Self, pbase: u32) void {
            const page_idx = icachePageIdx(pbase);
            if (self.icache_page_tags[page_idx] == pbase) {
                self.icache_page_tags[page_idx] = 0xffff_ffff;
            }
            const tpage_idx = thumbIcachePageIdx(pbase);
            if (self.thumb_icache_page_tags[tpage_idx] == pbase) {
                self.thumb_icache_page_tags[tpage_idx] = 0xffff_ffff;
            }
        }

        /// Applies the instruction-cache invalidations posted to `bus.smp` since this core last looked,
        /// flushing everything if it fell too far behind to read them. Returns true if anything changed.
        pub inline fn syncIcacheInvalidations(self: *Self, bus: anytype) bool {
            const B = @TypeOf(bus.*);
            if (comptime !@hasField(B, "smp")) return false;
            if (bus.smp.ic_next.load(.acquire) == self.ic_seen) return false;
            self.syncIcacheInvalidationsSlow(&bus.smp);
            return true;
        }

        noinline fn syncIcacheInvalidationsSlow(self: *Self, smp: anytype) void {
            const Smp = @TypeOf(smp.*);
            const next = smp.ic_next.load(.acquire);
            var i = self.ic_seen;
            self.ic_seen = next;
            if (next -% i > Smp.ic_log_len / 2) return self.invalidateIcache();
            while (i != next) : (i +%= 1) {
                const entry = smp.ic_log[i % Smp.ic_log_len].load(.acquire);
                // Not written yet (another core is mid-post) or already overwritten: flush everything.
                if ((entry >> 32) != i) return self.invalidateIcache();
                const pbase: u32 = @truncate(entry);
                if (pbase == Smp.ic_all_pages) return self.invalidateIcache();
                self.invalidateIcachePage(pbase);
            }
        }

        pub inline fn invalidateInlineTlb(self: *Self) void {
            self.mmu.flushTlb();
        }

        pub fn resetInPlace(self: *Self) void {
            self.r = @splat(0);
            self.cpsr = PsrFlags.I | PsrFlags.F | @backingInt(Mode.svc);
            self.is_aarch64 = false;
            self.x = @splat(0);
            self.sp_el = @splat(0);
            self.pc64 = 0;
            self.pstate = PstateFlags.D | PstateFlags.A | PstateFlags.I | PstateFlags.F | PstateFlags.M_EL2h;
            self.elr_el = @splat(0);
            self.spsr_el = @splat(0);
            self.usr_r8_12 = @splat(0);
            self.fiq_r8_12 = @splat(0);
            self.bank_r13 = @splat(0);
            self.bank_r14 = @splat(0);
            self.bank_spsr = @splat(0);
            self.mmu = .{};
            self.vfp = .{};
            self.debug = .{};
            self.debug_v8 = .{};
            self.excl_valid = false;
            self.excl_paddr = 0;
            self.excl_val = 0;
            self.excl_val_hi = 0;
            self.fence_word = 0;
            self.halted_spin = false;
            self.yield_slice = false;
            self.spin_wait_count = 0;
            self.cycles = 0;
            self.last_inst = 0;
            self.last_dmb_pc = 0xffff_ffff;
            self.icache_page_tags = @splat(0xffff_ffff);
            self.icache_page_dirty = @splat(0xffff);
            self.thumb_icache_page_tags = @splat(0xffff_ffff);
            self.thumb_icache_page_dirty = @splat(0xffff_ffff);
            self.jit_buf = .{};
            self.ic_seen = 0;
        }

        pub fn initReset(self: *Self, entry_pc: u32, r0: u32, r1: u32, r2: u32) void {
            self.resetInPlace();
            self.r[0] = r0;
            self.r[1] = r1;
            self.r[2] = r2;
            self.r[15] = entry_pc;
            self.cpsr = PsrFlags.I | PsrFlags.F | @backingInt(Mode.svc);
        }

        pub fn initReset64(self: *Self, entry_pc: u64, x0_dtb: u64) void {
            self.resetInPlace();
            self.is_aarch64 = true;
            self.mmu.is_cortex_a53 = true;
            self.vfp.is_vfpv4 = true;
            self.x[0] = x0_dtb;
            self.pc64 = entry_pc;
            self.r[15] = @truncate(entry_pc);
            self.pstate = PstateFlags.D | PstateFlags.A | PstateFlags.I | PstateFlags.F | PstateFlags.M_EL2h;
            self.cpsr = self.pstate;
        }

        pub fn initSecondaryCore(self: *Self, core_id: u2) void {
            self.resetInPlace();
            self.mmu.core_id = core_id;
            self.mmu.is_cortex_a53 = true;
            self.vfp.is_vfpv4 = true;
            self.halted_spin = true;
            self.cpsr = PsrFlags.I | PsrFlags.F | @backingInt(Mode.svc);
        }

        pub fn initSecondaryCore64(self: *Self, core_id: u2) void {
            self.resetInPlace();
            self.is_aarch64 = true;
            self.mmu.core_id = core_id;
            self.mmu.is_cortex_a53 = true;
            self.vfp.is_vfpv4 = true;
            self.halted_spin = true;
            self.pstate = PstateFlags.D | PstateFlags.A | PstateFlags.I | PstateFlags.F | PstateFlags.M_EL2h;
            self.cpsr = self.pstate;
        }

        pub inline fn mode(self: *const Self) Mode {
            return switch (@as(u5, @truncate(self.cpsr & 0x1f))) {
                0b10000 => .usr,
                0b10001 => .fiq,
                0b10010 => .irq,
                0b10011 => .svc,
                0b10111 => .abt,
                0b11011 => .und,
                0b11111 => .sys,
                else => .svc,
            };
        }

        pub inline fn isPrivileged(self: *const Self) bool {
            return (self.cpsr & 0x1f) != 0b10000;
        }

        pub inline fn isThumb(self: *const Self) bool {
            return (self.cpsr & PsrFlags.T) != 0;
        }

        /// CPSR's IT state (bits 26:25 and 15:10): the Thumb-2 IT block being run.
        const it_mask: u32 = (3 << 25) | (0x3f << 10);

        /// CPSR's execution state: Thumb (T), Jazelle (J) and the IT state. Neither `MSR` nor `MRS`
        /// touches these -- `MSR` leaves them as they are whatever it is given, only an exception
        /// return writes them, and `MRS` reads them as zero whatever they hold -- and a Thumb-2
        /// kernel counts on both halves of that. Its `cpu_init` walks the processor modes with
        /// `msr CPSR_c, #<mode>`, a byte whose T is clear, and goes on executing Thumb once it is
        /// done; and its exception vectors build the mode to return in by reading CPSR, flipping
        /// the mode bits and the T bit, and writing that to SPSR, which only reaches Thumb again
        /// because the bit it flips read as zero.
        const exec_state_mask: u32 = PsrFlags.T | (1 << 24) | it_mask;

        inline fn itState(self: *const Self) u8 {
            return @truncate(((self.cpsr >> 25) & 3) | (((self.cpsr >> 10) & 0x3f) << 2));
        }

        fn setItState(self: *Self, it: u8) void {
            self.cpsr = (self.cpsr & ~it_mask) | (@as(u32, it & 3) << 25) | (@as(u32, it >> 2) << 10);
        }

        fn advanceIt(self: *Self) void {
            const it = self.itState();
            self.setItState(if (it & 7 == 0) 0 else (it & 0xe0) | ((it << 1) & 0x1f));
        }

        /// The Undefined Instruction exception for the instruction at `inst_pc`: LR is its address
        /// plus 4 in ARM state, plus 2 in Thumb.
        fn undefinedAt(self: *Self, inst_pc: u32) void {
            self.enterException(.und, 0x04, inst_pc +% @as(u32, if (self.isThumb()) 2 else 4), false);
        }

        /// A coprocessor (VFP, LDC) instruction's base register: the PC reads as the instruction's
        /// address plus 8 in ARM state, and word-aligned plus 4 in Thumb.
        inline fn coprocessorBase(self: *const Self, idx: u4, inst_pc: u32) u32 {
            if (idx != 15) return self.r[idx];
            return if (self.isThumb()) (inst_pc +% 4) & ~@as(u32, 3) else inst_pc +% 8;
        }

        fn bankIndex(m: u5) usize {
            return switch (m) {
                0b10000, 0b11111 => 0, // usr / sys
                0b10001 => 1, // fiq
                0b10010 => 2, // irq
                0b10011 => 3, // svc
                0b10111 => 4, // abt
                0b11011 => 5, // und
                else => 3,
            };
        }

        pub fn getSpsr(self: *const Self) u32 {
            const idx = bankIndex(@truncate(self.cpsr & 0x1f));
            return if (idx == 0) self.cpsr else self.bank_spsr[idx];
        }

        pub fn setSpsr(self: *Self, val: u32) void {
            const idx = bankIndex(@truncate(self.cpsr & 0x1f));
            if (idx != 0) self.bank_spsr[idx] = val;
        }

        /// Changes processor mode, swapping banked `r8..r14` registers.
        pub noinline fn switchMode(self: *Self, new_mode_bits: u5) void {
            const old_mode_bits: u5 = @truncate(self.cpsr & 0x1f);
            if (old_mode_bits == new_mode_bits) return;

            const old_idx = bankIndex(old_mode_bits);
            const new_idx = bankIndex(new_mode_bits);

            self.bank_r13[old_idx] = self.r[13];
            self.bank_r14[old_idx] = self.r[14];
            self.r[13] = self.bank_r13[new_idx];
            self.r[14] = self.bank_r14[new_idx];

            if (old_idx == 1 and new_idx != 1) {
                @memcpy(&self.fiq_r8_12, self.r[8..13]);
                @memcpy(self.r[8..13], &self.usr_r8_12);
            } else if (old_idx != 1 and new_idx == 1) {
                @memcpy(&self.usr_r8_12, self.r[8..13]);
                @memcpy(self.r[8..13], &self.fiq_r8_12);
            }

            self.cpsr = (self.cpsr & ~@as(u32, 0x1f)) | new_mode_bits;
        }

        pub noinline fn setCpsr(self: *Self, new_cpsr: u32) void {
            const new_mode: u5 = @truncate(new_cpsr & 0x1f);
            self.switchMode(new_mode);
            self.cpsr = new_cpsr;
            if ((new_cpsr & PsrFlags.E) != 0) self.yield_slice = true;
        }

        /// Sets `CPSR.E`. Big-endian data accesses run outside the pre-decoded loop and the JIT,
        /// which access RAM directly, so leave the current slice.
        fn setDataEndianness(self: *Self, big: bool) void {
            if (big) {
                self.cpsr |= PsrFlags.E;
                self.yield_slice = true;
            } else {
                self.cpsr &= ~PsrFlags.E;
            }
        }

        fn readUserReg(self: *const Self, reg: u4) u32 {
            if (reg < 8 or reg == 15) return self.r[reg];
            const cur_idx = bankIndex(@truncate(self.cpsr & 0x1f));
            if (reg < 13) {
                return if (cur_idx == 1) self.usr_r8_12[reg - 8] else self.r[reg];
            }
            if (cur_idx == 0) return self.r[reg];
            return if (reg == 13) self.bank_r13[0] else self.bank_r14[0];
        }

        fn writeUserReg(self: *Self, reg: u4, val: u32) void {
            if (reg < 8 or reg == 15) {
                self.r[reg] = val;
                return;
            }
            const cur_idx = bankIndex(@truncate(self.cpsr & 0x1f));
            if (reg < 13) {
                if (cur_idx == 1) self.usr_r8_12[reg - 8] = val else self.r[reg] = val;
                return;
            }
            if (cur_idx == 0) {
                self.r[reg] = val;
            } else if (reg == 13) {
                self.bank_r13[0] = val;
            } else {
                self.bank_r14[0] = val;
            }
        }

        /// Enters an ARM exception vector (`UND`, `SVC`, `PABT`, `DABT`, `IRQ`, `FIQ`).
        pub noinline fn enterException(self: *Self, target_mode: Mode, vector_offset: u32, lr_val: u32, disable_fiq: bool) void {
            const saved_cpsr = self.cpsr;
            self.switchMode(@backingInt(target_mode));
            self.setSpsr(saved_cpsr);
            self.r[14] = lr_val;

            // Clear the IT state, set I (disable IRQ), set A on abort/irq, and take the
            // instruction set and the byte order from SCTLR: TE says which state the vectors are
            // written in, EE which way round their words are. A Thumb-2 kernel sets TE, its
            // vectors being Thumb like the rest of it, and reads as ARM if that is ignored.
            self.cpsr &= ~(PsrFlags.T | PsrFlags.E | it_mask);
            if ((self.mmu.sctlr & (1 << 30)) != 0) self.cpsr |= PsrFlags.T;
            if ((self.mmu.sctlr & (1 << 25)) != 0) self.cpsr |= PsrFlags.E;
            self.cpsr |= PsrFlags.I;
            if (disable_fiq) self.cpsr |= PsrFlags.F;
            if (target_mode == .abt or target_mode == .irq or target_mode == .fiq) {
                self.cpsr |= PsrFlags.A;
            }

            const base: u32 = if (self.mmu.highVectors()) 0xffff_0000 else self.mmu.vbar;
            self.r[15] = base + vector_offset;
            self.excl_valid = false;
        }

        pub noinline fn checkInterrupts(self: *Self, bus: *const Bus) bool {
            const halted = self.mmu.halted_wfi;
            if (halted or (self.cpsr & PsrFlags.F) == 0) {
                const pending_fiq = if (@hasDecl(Bus, "hasPendingFiqForCore"))
                    bus.hasPendingFiqForCore(self.mmu.core_id)
                else
                    bus.hasPendingFiq();
                if (pending_fiq) {
                    self.mmu.halted_wfi = false;
                    if ((self.cpsr & PsrFlags.F) == 0) {
                        self.enterException(.fiq, 0x1c, self.r[15] +% 4, true);
                        return true;
                    }
                }
            }
            if (halted or (self.cpsr & PsrFlags.I) == 0) {
                const pending_irq = if (@hasDecl(Bus, "hasPendingIrqForCore"))
                    bus.hasPendingIrqForCore(self.mmu.core_id)
                else
                    bus.hasPendingIrq();
                if (pending_irq) {
                    self.mmu.halted_wfi = false;
                    if ((self.cpsr & PsrFlags.I) == 0) {
                        self.enterException(.irq, 0x18, self.r[15] +% 4, false);
                        return true;
                    }
                }
            }
            if (atomic_ram.shouldWakeWfi(bus)) {
                self.yield_slice = true;
            }
            return false;
        }

        // --- Memory Access via SoftMMU & Bus ---

        /// Data load; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn read64(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u64 {
            if ((self.cpsr & PsrFlags.E) != 0) return self.read64BigEndian(bus, vaddr);
            return self.read64Le(bus, vaddr);
        }

        noinline fn read64BigEndian(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u64 {
            const lo: u64 = @byteSwap(try self.read32Le(bus, vaddr));
            const hi: u64 = @byteSwap(try self.read32Le(bus, vaddr +% 4));
            return lo | (hi << 32);
        }

        inline fn read64Le(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u64 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                return std.mem.readInt(u64, bus.ram[paddr..][0..8], .little);
            }
            return self.read64Slow(bus, vaddr);
        }

        noinline fn read64Slow(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u64 {
            const lo: u64 = try self.read32Le(bus, vaddr);
            const hi: u64 = try self.read32Le(bus, vaddr +% 4);
            return lo | (hi << 32);
        }

        /// Converts a register value to the byte order it has in RAM: unchanged for little-endian data,
        /// and byte-reversed per element for big-endian data (each word of a doubleword separately,
        /// with the first register still at the lower address).
        inline fn dataToMemoryOrder(comptime T: type, val: T, big: bool) T {
            if (!big or T == u8) return val;
            if (T == u64) {
                const lo: u64 = @byteSwap(@as(u32, @truncate(val)));
                const hi: u64 = @byteSwap(@as(u32, @truncate(val >> 32)));
                return lo | (hi << 32);
            }
            return @byteSwap(val);
        }

        /// Completes a store-exclusive of `val` at `vaddr` and returns the `STREX` status (0 = stored).
        /// RAM stores are a compare-and-swap against the value the load-exclusive returned.
        noinline fn storeExclusive(self: *Self, bus: *Bus, comptime T: type, vaddr: u32, val: T, privileged: bool) error{Abort}!u32 {
            const paddr = try self.mmu.translate(bus.ram, vaddr, .write, privileged);
            if (!self.excl_valid) return 1;
            self.excl_valid = false;
            if (paddr < bus.ram.len) {
                // The load-exclusive value and the new value are in register order; RAM holds memory order
                const big = (self.cpsr & PsrFlags.E) != 0;
                const expected = dataToMemoryOrder(T, @truncate(self.excl_val), big);
                const stored = atomic_ram.compareAndSwap(T, bus.ram, paddr, expected, dataToMemoryOrder(T, val, big));
                if (stored) atomic_ram.signalEvent(bus);
                return if (stored) 0 else 1;
            }
            switch (T) {
                u8 => try self.write8(bus, vaddr, val),
                u16 => try self.write16(bus, vaddr, val),
                u32 => try self.write32(bus, vaddr, val),
                u64 => try self.write64(bus, vaddr, val),
                else => @compileError("unsupported store-exclusive size"),
            }
            return 0;
        }

        /// Guest `DMB` / `DSB`: a host barrier while cores run in parallel. `DSB` also completes this
        /// core's `TLBI*IS` invalidations on the other cores.
        inline fn memoryBarrier(self: *Self, bus: *Bus, is_dsb: bool) void {
            if (!atomic_ram.busParallel(bus)) return;
            atomic_ram.fence(&self.fence_word);
            if (is_dsb) bus.smp.broadcastTlb(self.mmu.core_id, &self.mmu);
        }

        noinline fn syncCoreTimerLines(self: *Self, bus: *Bus) void {
            if (@hasDecl(Bus, "setCoreTimerLines")) {
                bus.setCoreTimerLines(self.mmu.core_id, self.mmu.timer_irq_lines);
            } else if (@hasField(Bus, "local_intc")) {
                bus.local_intc.core_timer_lines[self.mmu.core_id] = self.mmu.timer_irq_lines;
            }
        }

        /// Data store; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn write64(self: *Self, bus: *Bus, vaddr: u32, val: u64) error{Abort}!void {
            if ((self.cpsr & PsrFlags.E) != 0) return self.write64BigEndian(bus, vaddr, val);
            return self.write64Le(bus, vaddr, val);
        }

        noinline fn write64BigEndian(self: *Self, bus: *Bus, vaddr: u32, val: u64) error{Abort}!void {
            try self.write32Le(bus, vaddr, @byteSwap(@as(u32, @truncate(val))));
            try self.write32Le(bus, vaddr +% 4, @byteSwap(@as(u32, @truncate(val >> 32))));
        }

        inline fn write64Le(self: *Self, bus: *Bus, vaddr: u32, val: u64) error{Abort}!void {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                std.mem.writeInt(u64, bus.ram[paddr..][0..8], val, .little);
                return;
            }
            return self.write64Slow(bus, vaddr, val);
        }

        noinline fn write64Slow(self: *Self, bus: *Bus, vaddr: u32, val: u64) error{Abort}!void {
            try self.write32Le(bus, vaddr, @truncate(val));
            try self.write32Le(bus, vaddr +% 4, @truncate(val >> 32));
        }

        /// Data load; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn read32(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u32 {
            if ((self.cpsr & PsrFlags.E) != 0) return self.read32BigEndian(bus, vaddr);
            return self.read32Le(bus, vaddr);
        }

        noinline fn read32BigEndian(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u32 {
            return @byteSwap(try self.read32Le(bus, vaddr));
        }

        inline fn read32Le(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u32 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                return std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
            }
            return self.read32Slow(bus, vaddr, priv);
        }

        noinline fn read32Slow(self: *Self, bus: *Bus, vaddr: u32, priv: u1) error{Abort}!u32 {
            const paddr = try self.mmu.translate(bus.ram, vaddr, .read, priv != 0);
            if (paddr < bus.ram.len and (vaddr & 3) == 0) {
                return std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
            }
            // Handle unaligned RAM access or MMIO access
            if ((vaddr & 3) != 0 and (self.mmu.sctlr & (1 << 22)) != 0) {
                // ARMv6 unaligned word load (may cross page boundary)
                const b0: u32 = try self.read8(bus, vaddr);
                const b1: u32 = try self.read8(bus, vaddr +% 1);
                const b2: u32 = try self.read8(bus, vaddr +% 2);
                const b3: u32 = try self.read8(bus, vaddr +% 3);
                return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
            }
            const aligned_val = if (comptime @hasDecl(Bus, "read32Core"))
                bus.read32Core(paddr & ~@as(u32, 3), self.mmu.core_id)
            else
                bus.read32(paddr & ~@as(u32, 3));
            if ((vaddr & 3) != 0) {
                const rot: u5 = @as(u5, @truncate(vaddr & 3)) * 8;
                return std.math.rotr(u32, aligned_val, rot);
            }
            return aligned_val;
        }

        /// Data store; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn write32(self: *Self, bus: *Bus, vaddr: u32, val: u32) error{Abort}!void {
            if ((self.cpsr & PsrFlags.E) != 0) return self.write32BigEndian(bus, vaddr, val);
            return self.write32Le(bus, vaddr, val);
        }

        noinline fn write32BigEndian(self: *Self, bus: *Bus, vaddr: u32, val: u32) error{Abort}!void {
            return self.write32Le(bus, vaddr, @byteSwap(val));
        }

        inline fn write32Le(self: *Self, bus: *Bus, vaddr: u32, val: u32) error{Abort}!void {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                std.mem.writeInt(u32, bus.ram[paddr..][0..4], val, .little);
                return;
            }
            return self.write32Slow(bus, vaddr, val, priv);
        }

        noinline fn write32Slow(self: *Self, bus: *Bus, vaddr: u32, val: u32, priv: u1) error{Abort}!void {
            if ((vaddr & 3) != 0 and (self.mmu.sctlr & (1 << 22)) != 0) {
                try self.write8(bus, vaddr, @truncate(val));
                try self.write8(bus, vaddr +% 1, @truncate(val >> 8));
                try self.write8(bus, vaddr +% 2, @truncate(val >> 16));
                try self.write8(bus, vaddr +% 3, @truncate(val >> 24));
                return;
            }
            const paddr = try self.mmu.translate(bus.ram, vaddr, .write, priv != 0);
            if (paddr < bus.ram.len and (paddr & 3) == 0) {
                std.mem.writeInt(u32, bus.ram[paddr..][0..4], val, .little);
                return;
            }
            if (comptime @hasDecl(Bus, "write32Core")) {
                bus.write32Core(paddr & ~@as(u32, 3), val, self.mmu.core_id);
                return;
            }
            bus.write32(paddr & ~@as(u32, 3), val);
        }

        /// Data load; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn read16(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u16 {
            if ((self.cpsr & PsrFlags.E) != 0) return self.read16BigEndian(bus, vaddr);
            return self.read16Le(bus, vaddr);
        }

        noinline fn read16BigEndian(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u16 {
            return @byteSwap(try self.read16Le(bus, vaddr));
        }

        inline fn read16Le(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u16 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                return std.mem.readInt(u16, bus.ram[paddr..][0..2], .little);
            }
            return self.read16Slow(bus, vaddr, priv);
        }

        noinline fn read16Slow(self: *Self, bus: *Bus, vaddr: u32, priv: u1) error{Abort}!u16 {
            if ((vaddr & 1) != 0 and (self.mmu.sctlr & (1 << 22)) != 0) {
                const b0: u16 = try self.read8(bus, vaddr);
                const b1: u16 = try self.read8(bus, vaddr +% 1);
                return b0 | (b1 << 8);
            }
            const paddr = try self.mmu.translate(bus.ram, vaddr, .read, priv != 0);
            if (@as(usize, paddr) + 2 <= bus.ram.len) {
                return std.mem.readInt(u16, bus.ram[paddr..][0..2], .little);
            }
            return bus.read16(paddr);
        }

        /// Data store; with `CPSR.E` set (`SETEND BE`) the bytes are reversed.
        pub inline fn write16(self: *Self, bus: *Bus, vaddr: u32, val: u16) error{Abort}!void {
            if ((self.cpsr & PsrFlags.E) != 0) return self.write16BigEndian(bus, vaddr, val);
            return self.write16Le(bus, vaddr, val);
        }

        noinline fn write16BigEndian(self: *Self, bus: *Bus, vaddr: u32, val: u16) error{Abort}!void {
            return self.write16Le(bus, vaddr, @byteSwap(val));
        }

        inline fn write16Le(self: *Self, bus: *Bus, vaddr: u32, val: u16) error{Abort}!void {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                std.mem.writeInt(u16, bus.ram[paddr..][0..2], val, .little);
                return;
            }
            return self.write16Slow(bus, vaddr, val, priv);
        }

        noinline fn write16Slow(self: *Self, bus: *Bus, vaddr: u32, val: u16, priv: u1) error{Abort}!void {
            if ((vaddr & 1) != 0 and (self.mmu.sctlr & (1 << 22)) != 0) {
                try self.write8(bus, vaddr, @truncate(val));
                try self.write8(bus, vaddr +% 1, @truncate(val >> 8));
                return;
            }
            const paddr = try self.mmu.translate(bus.ram, vaddr, .write, priv != 0);
            if (@as(usize, paddr) + 2 <= bus.ram.len) {
                std.mem.writeInt(u16, bus.ram[paddr..][0..2], val, .little);
                return;
            }
            bus.write16(paddr, val);
        }

        pub inline fn read8(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u8 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                return bus.ram[slot.pbase | (vaddr & 0xfff)];
            }
            return self.read8Slow(bus, vaddr, priv);
        }

        noinline fn read8Slow(self: *Self, bus: *Bus, vaddr: u32, priv: u1) error{Abort}!u8 {
            const paddr = try self.mmu.translate(bus.ram, vaddr, .read, priv != 0);
            if (paddr < bus.ram.len) {
                return bus.ram[paddr];
            }
            return bus.read8(paddr);
        }

        pub inline fn write8(self: *Self, bus: *Bus, vaddr: u32, val: u8) error{Abort}!void {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xffff_f000) == slot.w_vbase) {
                bus.ram[slot.pbase | (vaddr & 0xfff)] = val;
                return;
            }
            return self.write8Slow(bus, vaddr, val, priv);
        }

        noinline fn write8Slow(self: *Self, bus: *Bus, vaddr: u32, val: u8, priv: u1) error{Abort}!void {
            const paddr = try self.mmu.translate(bus.ram, vaddr, .write, priv != 0);
            if (paddr < bus.ram.len) {
                bus.ram[paddr] = val;
                return;
            }
            bus.write8(paddr, val);
        }

        noinline fn fetch32(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u32 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xffff_f000) == slot.x_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                return std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
            }
            const paddr = try self.mmu.translate(bus.ram, vaddr, .fetch, priv != 0);
            if (@as(usize, paddr) + 4 <= bus.ram.len) {
                return std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
            }
            return bus.read32(paddr);
        }

        noinline fn fetch16(self: *Self, bus: *Bus, vaddr: u32) error{Abort}!u16 {
            const priv: u1 = @intFromBool(self.isPrivileged());
            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
            if ((vaddr & 0xffff_f000) == slot.x_vbase) {
                const paddr = slot.pbase | (vaddr & 0xfff);
                return std.mem.readInt(u16, bus.ram[paddr..][0..2], .little);
            }
            const paddr = try self.mmu.translate(bus.ram, vaddr, .fetch, priv != 0);
            if (@as(usize, paddr) + 2 <= bus.ram.len) {
                return std.mem.readInt(u16, bus.ram[paddr..][0..2], .little);
            }
            return bus.read16(paddr);
        }

        noinline fn populateIcacheSlot32(
            self: *Self,
            code_page_idx: usize,
            code_icache_ptr: [*]DecodedSlot,
            code_page_ptr: [*]const u8,
            page_word: usize,
        ) void {
            const inst = std.mem.readInt(u32, code_page_ptr[page_word * 4 ..][0..4], .little);
            code_icache_ptr[page_word] = decodeAndFuseArm32(inst, code_page_ptr, page_word);
            self.markIcacheDirty(code_page_idx, page_word);
        }

        noinline fn compileHotLoop32(
            self: *Self,
            code_page_idx: usize,
            code_icache_ptr: [*]DecodedSlot,
            code_page_ptr: [*]const u8,
            start_word: u10,
            end_word_req: u16,
            h: u8,
            count: u8,
        ) bool {
            if (code_icache_ptr[start_word].op == @backingInt(ArmOp.jit_trace)) return false;
            const tc_idx = jit_mod.JitCodeBuffer.traceCacheIdx(code_page_idx, start_word, end_word_req);
            const code_hash = jit_mod.JitCodeBuffer.hashLoopWords(code_page_ptr, start_word, end_word_req);
            const entry = &self.jit_buf.trace_cache[tc_idx];
            if (entry.page_ptr == @intFromPtr(code_page_ptr) and
                entry.start_word == start_word and
                entry.end_word_req == end_word_req and
                entry.code_hash == code_hash)
            {
                if (entry.failed) return entry.is_spin;
                if (entry.fn_ptr) |fn_ptr| {
                    const inst = std.mem.readInt(u32, code_page_ptr[@as(usize, start_word) * 4 ..][0..4], .little);
                    code_icache_ptr[start_word] = .{
                        .raw = inst,
                        .op = @backingInt(ArmOp.jit_trace),
                        .rd = entry.trace_len,
                        .imm = @intFromPtr(fn_ptr),
                    };
                    self.markIcacheDirty(code_page_idx, start_word);
                    return false;
                }
            }
            if ((count & 0x1f) != 0) return false;
            const Jit32 = jit_mod.Arm32Jit(Self, Bus);
            if (self.mmu.is_cortex_a53 and Jit32.isSpinLoop(code_page_ptr, start_word, end_word_req)) {
                self.jit_buf.setSpinHash(h);
                entry.* = .{
                    .page_ptr = @intFromPtr(code_page_ptr),
                    .start_word = start_word,
                    .end_word_req = end_word_req,
                    .trace_len = 0,
                    .failed = true,
                    .is_spin = true,
                    .code_hash = code_hash,
                    .fn_ptr = null,
                };
                return true;
            }
            var end_word: u16 = 0;
            if (Jit32.compileTrace(&self.jit_buf, self.mmu.core_id, code_page_ptr, start_word, end_word_req, &end_word)) |fn_ptr| {
                const inst = std.mem.readInt(u32, code_page_ptr[@as(usize, start_word) * 4 ..][0..4], .little);
                const trace_len: u8 = @intCast(end_word - @as(u16, start_word));
                entry.* = .{
                    .page_ptr = @intFromPtr(code_page_ptr),
                    .start_word = start_word,
                    .end_word_req = end_word_req,
                    .trace_len = trace_len,
                    .failed = false,
                    .is_spin = false,
                    .code_hash = code_hash,
                    .fn_ptr = fn_ptr,
                };
                code_icache_ptr[start_word] = .{
                    .raw = inst,
                    .op = @backingInt(ArmOp.jit_trace),
                    .rd = trace_len,
                    .imm = @intFromPtr(fn_ptr),
                };
                self.markIcacheDirty(code_page_idx, start_word);
            } else {
                entry.* = .{
                    .page_ptr = @intFromPtr(code_page_ptr),
                    .start_word = start_word,
                    .end_word_req = end_word_req,
                    .trace_len = 0,
                    .failed = true,
                    .is_spin = false,
                    .code_hash = code_hash,
                    .fn_ptr = null,
                };
            }
            return false;
        }

        inline fn noteBackwardBranch32(
            self: *Self,
            bus: *Bus,
            code_vbase: u32,
            code_page_idx: usize,
            code_icache_ptr: [*]DecodedSlot,
            code_page_ptr: [*]const u8,
            cur_pc: u32,
            target_pc: u32,
            end_word_req: u16,
        ) void {
            if (target_pc <= cur_pc and (target_pc & ~@as(u32, 0xffc)) == code_vbase) {
                const start_word: u10 = @truncate((target_pc >> 2) & 0x3ff);
                if (end_word_req > @as(u16, start_word) + 1 and end_word_req - @as(u16, start_word) <= 64) {
                    if (code_icache_ptr[start_word].op == @backingInt(ArmOp.jit_trace) and
                        code_icache_ptr[start_word].rd >= end_word_req - @as(u16, start_word)) return;
                    const h: u8 = @truncate((target_pc >> 2) ^ (target_pc >> 10));
                    const c = self.jit_buf.loop_counts[h] +% 1;
                    self.jit_buf.loop_counts[h] = c;
                    const mask: u8 = if (self.jit_buf.isSpinHash(h)) 1 else 0x1f;
                    if ((c & mask) == 0) {
                        if (self.compileHotLoop32(code_page_idx, code_icache_ptr, code_page_ptr, start_word, end_word_req, h, c)) {
                            if (atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                                self.yield_slice = true;
                            }
                        }
                    }
                }
            }
        }

        inline fn noteCallTarget32(
            self: *Self,
            bus: *Bus,
            priv: u1,
            code_vbase: u32,
            code_page_idx: usize,
            code_icache_ptr: [*]DecodedSlot,
            code_page_ptr: [*]const u8,
            target_pc: u32,
            return_pc: u32,
        ) void {
            if ((target_pc & 3) != 0) return;
            const h: u8 = @truncate((target_pc >> 2) ^ (target_pc >> 10));
            const c = self.jit_buf.call_counts[h] +% 1;
            self.jit_buf.call_counts[h] = c;
            if ((c & 0x1f) == 0) {
                self.compileCallTarget32(bus, priv, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, target_pc, return_pc, h);
            }
        }

        noinline fn compileCallTarget32(
            self: *Self,
            bus: *Bus,
            priv: u1,
            code_vbase: u32,
            code_page_idx: usize,
            code_icache_ptr: [*]DecodedSlot,
            code_page_ptr: [*]const u8,
            target_pc: u32,
            return_pc: u32,
            h: u8,
        ) void {
            if ((return_pc & ~@as(u32, 0xffc)) == code_vbase) {
                const ret_word: u10 = @truncate((return_pc >> 2) & 0x3ff);
                if (code_icache_ptr[ret_word].op != @backingInt(ArmOp.jit_trace)) {
                    const rh: u8 = @truncate((return_pc >> 2) ^ (return_pc >> 10));
                    _ = self.compileHotLoop32(code_page_idx, code_icache_ptr, code_page_ptr, ret_word, 0, rh, 0x20);
                }
            }
            const start_word: u10 = @truncate((target_pc >> 2) & 0x3ff);
            if ((target_pc & ~@as(u32, 0xffc)) == code_vbase) {
                if (code_icache_ptr[start_word].op != @backingInt(ArmOp.jit_trace)) {
                    _ = self.compileHotLoop32(code_page_idx, code_icache_ptr, code_page_ptr, start_word, 0, h, 0x20);
                }
            } else {
                const tslot = self.mmu.soft_tlb32[priv][(target_pc >> 12) & Mmu.soft_tlb_mask];
                if ((target_pc & 0xffff_f000) == tslot.x_vbase) {
                    const t_pbase = tslot.pbase;
                    const t_page_idx = icachePageIdx(t_pbase);
                    if (t_page_idx != code_page_idx) {
                        const t_icache_ptr = self.prepareIcachePage(t_page_idx, t_pbase);
                        if (t_icache_ptr[start_word].op != @backingInt(ArmOp.jit_trace)) {
                            _ = self.compileHotLoop32(t_page_idx, t_icache_ptr, bus.ram.ptr + t_pbase, start_word, 0, h, 0x20);
                        }
                    }
                }
            }
        }

        noinline fn populateThumbIcacheSlot(
            self: *Self,
            thumb_page_idx: usize,
            thumb_icache_ptr: [*]ThumbSlot,
            thumb_page_ptr: [*]const u8,
            page_hw: usize,
        ) void {
            const inst16 = std.mem.readInt(u16, thumb_page_ptr[page_hw * 2 ..][0..2], .little);
            const next_hw: ?u16 = if (page_hw < 0x7ff) std.mem.readInt(u16, thumb_page_ptr[(page_hw + 1) * 2 ..][0..2], .little) else null;
            var slot = decodeThumb16(inst16, next_hw);
            if (self.mmu.is_cortex_a53 and needsThumb2(inst16)) switch (slot.op) {
                .bl_pair, .blx_pair, .b_w_pair, .movw_pair, .movt_pair => {},
                else => slot = .{ .raw = inst16, .op = .t32 },
            };
            thumb_icache_ptr[page_hw] = slot;
            self.markThumbIcacheDirty(thumb_page_idx, page_hw);
        }

        noinline fn compileHotLoopThumb(
            self: *Self,
            thumb_page_idx: usize,
            thumb_icache_ptr: [*]ThumbSlot,
            thumb_page_ptr: [*]const u8,
            start_hw: u11,
            end_hw_req: u16,
        ) void {
            if (thumb_icache_ptr[start_hw].op == .jit_trace) return;
            const tc_idx = jit_mod.JitCodeBuffer.traceCacheIdxThumb(thumb_page_idx, start_hw, end_hw_req);
            const code_hash = jit_mod.JitCodeBuffer.hashThumbHalfwords(thumb_page_ptr, start_hw, end_hw_req);
            const entry = &self.jit_buf.trace_cache[tc_idx];
            if (entry.page_ptr == @intFromPtr(thumb_page_ptr) and
                entry.start_word == start_hw and
                entry.end_word_req == end_hw_req and
                entry.code_hash == code_hash)
            {
                if (entry.failed) return;
                if (entry.fn_ptr != null) {
                    const inst16 = std.mem.readInt(u16, thumb_page_ptr[@as(usize, start_hw) * 2 ..][0..2], .little);
                    thumb_icache_ptr[start_hw] = .{
                        .raw = inst16,
                        .op = .jit_trace,
                        .rd = entry.trace_len,
                        .imm = @intCast(tc_idx),
                    };
                    self.markThumbIcacheDirty(thumb_page_idx, start_hw);
                    return;
                }
            }
            const JitThumb = jit_mod.ThumbJit(Self, Bus);
            var end_hw: u16 = 0;
            if (JitThumb.compileTrace(&self.jit_buf, self.mmu.core_id, thumb_page_ptr, start_hw, end_hw_req, &end_hw)) |fn_ptr| {
                const inst16 = std.mem.readInt(u16, thumb_page_ptr[@as(usize, start_hw) * 2 ..][0..2], .little);
                const trace_len: u8 = @intCast(end_hw - @as(u16, start_hw));
                entry.* = .{
                    .page_ptr = @intFromPtr(thumb_page_ptr),
                    .start_word = start_hw,
                    .end_word_req = end_hw_req,
                    .trace_len = trace_len,
                    .failed = false,
                    .is_spin = false,
                    .code_hash = code_hash,
                    .fn_ptr = fn_ptr,
                };
                thumb_icache_ptr[start_hw] = .{
                    .raw = inst16,
                    .op = .jit_trace,
                    .rd = trace_len,
                    .imm = @intCast(tc_idx),
                };
                self.markThumbIcacheDirty(thumb_page_idx, start_hw);
            } else {
                entry.* = .{
                    .page_ptr = @intFromPtr(thumb_page_ptr),
                    .start_word = start_hw,
                    .end_word_req = end_hw_req,
                    .trace_len = 0,
                    .failed = true,
                    .is_spin = false,
                    .code_hash = code_hash,
                    .fn_ptr = null,
                };
            }
        }

        inline fn noteBackwardBranchThumb(
            self: *Self,
            code_vbase: u32,
            thumb_page_idx: usize,
            thumb_icache_ptr: [*]ThumbSlot,
            thumb_page_ptr: [*]const u8,
            cur_pc: u32,
            target_pc: u32,
        ) void {
            if (target_pc <= cur_pc and (target_pc & ~@as(u32, 0xffe)) == code_vbase) {
                const start_hw: u11 = @truncate((target_pc >> 1) & 0x7ff);
                if (thumb_icache_ptr[start_hw].op == .jit_trace) return;
                const end_hw_req: u16 = @as(u16, @truncate((cur_pc >> 1) & 0x7ff)) + 1;
                if (end_hw_req > @as(u16, start_hw) + 1 and end_hw_req - @as(u16, start_hw) <= 64) {
                    const h: u8 = @truncate((target_pc >> 1) ^ (target_pc >> 9));
                    const c = self.jit_buf.loop_counts[h] +% 1;
                    self.jit_buf.loop_counts[h] = c;
                    if ((c & 0x1f) == 0) {
                        self.compileHotLoopThumb(thumb_page_idx, thumb_icache_ptr, thumb_page_ptr, start_hw, end_hw_req);
                    }
                }
            }
        }

        // --- Execution Step ---

        /// Executes up to `max_steps` instructions, stopping early if the CPU
        /// enters `WFI` or an interrupt becomes pending.
        pub fn runSteps(self: *Self, bus: *Bus, max_steps: usize) usize {
            @setEvalBranchQuota(10000);
            if (self.halted_spin) return 0;
            if (self.is_aarch64) {
                const A64 = aarch64_mod.Aarch64Exec(Self, Bus);
                return A64.runSteps64(self, bus, max_steps);
            }
            _ = self.checkInterrupts(bus);
            if (self.mmu.halted_wfi) return 0;
            if ((self.cpsr & PsrFlags.E) != 0) return self.runBigEndianSteps(bus, max_steps);

            self.yield_slice = false;
            self.spin_wait_count = 0;
            self.last_dmb_pc = 0xffff_ffff;

            const limit = if (max_steps >= 4096) max_steps + 256 else max_steps;
            var executed: usize = 0;
            defer {
                self.cycles +%= executed;
                self.mmu.pmccntr +%= @truncate(executed);
                self.excl_valid = false;
            }
            var priv: u1 = @intFromBool(self.isPrivileged());
            var code_vbase: u32 = 0xffff_ffff;
            var code_pbase: u32 = 0;
            var code_page_idx: usize = 0;
            var code_page_ptr: [*]const u8 = bus.ram.ptr;
            var code_icache_ptr: [*]DecodedSlot = self.icache[0..].ptr;
            var data_r_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
            var data_w_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
            var data_r_page_ptr: [2][*]const u8 = .{ bus.ram.ptr, bus.ram.ptr };
            var data_w_page_ptr: [2][*]u8 = .{ bus.ram.ptr, bus.ram.ptr };

            step_loop: while (true) {
                if (executed >= max_steps) {
                    if (executed >= limit or (self.cpsr & PsrFlags.I) == 0) break;
                }
                if ((self.cpsr & PsrFlags.E) != 0) break;
                if (atomic_ram.shouldWakeWfi(bus)) {
                    self.yield_slice = true;
                    break :step_loop;
                }
                if (atomic_ram.busParallel(bus)) {
                    // Apply TLB invalidations other cores broadcast while this slice runs
                    if (bus.smp.serviceTlb(self.mmu.core_id, &self.mmu)) {
                        code_vbase = 0xffff_ffff;
                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                    }
                    if (atomic_ram.hasPendingSmpInterrupt(bus, self.mmu.core_id)) {
                        if (self.checkInterrupts(bus)) {
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        }
                        if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                    }
                    // End a time-budgeted slice at its deadline, but not with IRQs masked (see runSteps64).
                    if ((self.cpsr & PsrFlags.I) == 0 and atomic_ram.sliceExpired(bus)) break :step_loop;
                }
                const batch_end = if (executed >= max_steps)
                    (executed + 1)
                else if (atomic_ram.busParallel(bus))
                    @min(max_steps, executed + 256)
                else
                    max_steps;

                while (executed < batch_end) {
                    const pc = self.r[15];
                    if ((pc & ~@as(u32, 0xffc)) != code_vbase) {
                        if (self.isThumb()) {
                            executed = self.runThumbLoops(bus, executed, max_steps, limit);
                            if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            continue :step_loop;
                        }
                        const aligned_pc = pc & ~@as(u32, 3);
                        self.r[15] = aligned_pc;
                        const islot = self.mmu.soft_tlb32[priv][(aligned_pc >> 12) & Mmu.soft_tlb_mask];
                        if ((aligned_pc & 0xffff_f000) == islot.x_vbase) {
                            code_vbase = islot.x_vbase;
                            code_pbase = islot.pbase;
                            code_page_ptr = bus.ram.ptr + code_pbase;
                            code_page_idx = icachePageIdx(code_pbase);
                            code_icache_ptr = self.prepareIcachePage(code_page_idx, code_pbase);
                            continue;
                        }
                        const fetched = self.fetch32(bus, aligned_pc) catch {
                            self.enterException(.abt, 0x0c, aligned_pc +% 4, false);
                            priv = 1;
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            executed += 1;
                            continue;
                        };
                        const islot2 = self.mmu.soft_tlb32[priv][(aligned_pc >> 12) & Mmu.soft_tlb_mask];
                        if ((aligned_pc & 0xffff_f000) == islot2.x_vbase) {
                            code_vbase = islot2.x_vbase;
                            code_pbase = islot2.pbase;
                            code_page_ptr = bus.ram.ptr + code_pbase;
                            code_page_idx = icachePageIdx(code_pbase);
                            code_icache_ptr = self.prepareIcachePage(code_page_idx, code_pbase);
                            continue;
                        }
                        self.r[15] = aligned_pc +% 4;
                        executed += 1;
                        self.executeArm(bus, aligned_pc, fetched);
                        if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                        _ = self.checkInterrupts(bus);
                        priv = @intFromBool(self.isPrivileged());
                        code_vbase = 0xffff_ffff;
                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        continue;
                    }

                    const page_word: usize = (pc >> 2) & 0x3ff;
                    const d = code_icache_ptr[page_word];
                    if (d.raw == 0xffff_ffff) {
                        self.populateIcacheSlot32(code_page_idx, code_icache_ptr, code_page_ptr, page_word);
                        continue;
                    }

                    const inst = d.raw;
                    self.r[15] = pc +% 4;
                    executed += 1;

                    if (inst < 0xe000_0000) {
                        if (d.op != @backingInt(ArmOp.jit_trace) and !dec.checkCond(@truncate(inst >> 28), self.cpsr)) continue;
                    }

                    const imm32: u32 = @truncate(d.imm);
                    const bank: usize = @intFromBool(d.rn >= 11);
                    const op: ArmOp = @fromBackingInt(@intCast(d.op));
                    switch (op) {
                        .add_imm_al => self.r[d.rd] = self.r[d.rn] +% imm32,
                        .sub_imm_al => self.r[d.rd] = self.r[d.rn] -% imm32,
                        .rsb_imm_al => self.r[d.rd] = imm32 -% self.r[d.rn],
                        .adc_imm_al => self.r[d.rd] = self.r[d.rn] +% imm32 +% ((self.cpsr >> 29) & 1),
                        .sbc_imm_al => self.r[d.rd] = self.r[d.rn] +% ~imm32 +% ((self.cpsr >> 29) & 1),
                        .rsc_imm_al => self.r[d.rd] = imm32 +% ~self.r[d.rn] +% ((self.cpsr >> 29) & 1),
                        .and_imm_al => self.r[d.rd] = self.r[d.rn] & imm32,
                        .orr_imm_al => self.r[d.rd] = self.r[d.rn] | imm32,
                        .eor_imm_al => self.r[d.rd] = self.r[d.rn] ^ imm32,
                        .bic_imm_al => self.r[d.rd] = self.r[d.rn] & ~imm32,
                        .mov_imm_al => self.r[d.rd] = imm32,
                        .mvn_imm_al => self.r[d.rd] = ~imm32,
                        .cmp_imm_al => _ = self.setSubNZCV(self.r[d.rn], imm32),
                        .cmn_imm_al => _ = self.setAddNZCV(self.r[d.rn], imm32),
                        .tst_imm_al => self.setNZ(self.r[d.rn] & imm32),
                        .teq_imm_al => self.setNZ(self.r[d.rn] ^ imm32),
                        .adds_imm_al => self.r[d.rd] = self.setAddNZCV(self.r[d.rn], imm32),
                        .subs_imm_al => self.r[d.rd] = self.setSubNZCV(self.r[d.rn], imm32),
                        .adcs_imm_al => {
                            const res = dec.addWithCarry(self.r[d.rn], imm32, @truncate((self.cpsr >> 29) & 1));
                            self.r[d.rd] = res.val;
                            self.setNZCV(res);
                        },
                        .sbcs_imm_al => {
                            const res = dec.addWithCarry(self.r[d.rn], ~imm32, @truncate((self.cpsr >> 29) & 1));
                            self.r[d.rd] = res.val;
                            self.setNZCV(res);
                        },
                        .movw_al => self.r[d.rd] = imm32,
                        .movt_al => self.r[d.rd] = (self.r[d.rd] & 0x0000_ffff) | (imm32 << 16),
                        .cmp_imm_bcond_al => {
                            _ = self.setSubNZCV(self.r[d.rn], imm32);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rd), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .cmp_reg_bcond_al => {
                            _ = self.setSubNZCV(self.r[d.rn], self.r[d.rm]);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rd), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .tst_imm_bcond_al => {
                            self.setNZ(self.r[d.rn] & imm32);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rd), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .tst_reg_bcond_al => {
                            self.setNZ(self.r[d.rn] & self.r[d.rm]);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rd), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .subs_imm_bcond_al => {
                            self.r[d.rd] = self.setSubNZCV(self.r[d.rn], imm32);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rm), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .adds_imm_bcond_al => {
                            self.r[d.rd] = self.setAddNZCV(self.r[d.rn], imm32);
                            executed += 1;
                            if (dec.checkCond(@truncate(d.rm), self.cpsr)) {
                                const target_off: u32 = @truncate(d.imm >> 32);
                                const target_pc = pc +% target_off;
                                self.r[15] = target_pc;
                                self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 2));
                                if (self.yield_slice) break :step_loop;
                            } else {
                                self.r[15] = pc +% 8;
                            }
                        },
                        .movw_movt_al => {
                            self.r[d.rd] = imm32;
                            self.r[15] = pc +% 8;
                            executed += 1;
                        },
                        .mov_pair_reg_al => {
                            self.r[d.rd] = self.r[d.rm];
                            self.r[d.rn] = self.r[@as(u4, @truncate(imm32))];
                            self.r[15] = pc +% 8;
                            executed += 1;
                        },
                        .ldr_pair_imm_al => {
                            const base_val = self.r[d.rn];
                            const vaddr1 = base_val +% imm32;
                            const vaddr2 = base_val +% @as(u32, @truncate(d.imm >> 32));
                            if ((vaddr1 & ~@as(u32, 0xffc)) == data_r_vbase[bank] and (vaddr2 & ~@as(u32, 0xffc)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr1 & 0xffc ..][0..4], .little);
                                self.r[d.rm] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr2 & 0xffc ..][0..4], .little);
                                self.r[15] = pc +% 8;
                                executed += 1;
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr1 >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr1 & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr1 & 0xffc ..][0..4], .little);
                                    if ((vaddr2 & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                        self.r[d.rm] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr2 & 0xffc ..][0..4], .little);
                                        self.r[15] = pc +% 8;
                                        executed += 1;
                                    }
                                } else {
                                    self.r[d.rd] = self.read32(bus, vaddr1) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .str_pair_imm_al => {
                            const base_val = self.r[d.rn];
                            const vaddr1 = base_val +% imm32;
                            const vaddr2 = base_val +% @as(u32, @truncate(d.imm >> 32));
                            if ((vaddr1 & ~@as(u32, 0xffc)) == data_w_vbase[bank] and (vaddr2 & ~@as(u32, 0xffc)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr1 & 0xffc ..][0..4], self.r[d.rd], .little);
                                std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr2 & 0xffc ..][0..4], self.r[d.rm], .little);
                                self.r[15] = pc +% 8;
                                executed += 1;
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr1 >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr1 & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr1 & 0xffc ..][0..4], self.r[d.rd], .little);
                                    if ((vaddr2 & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                        std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr2 & 0xffc ..][0..4], self.r[d.rm], .little);
                                        self.r[15] = pc +% 8;
                                        executed += 1;
                                    }
                                } else {
                                    self.write32(bus, vaddr1, self.r[d.rd]) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr1 & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr1 >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldr_imm_cmp0_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            const val: u32 = if ((vaddr & ~@as(u32, 0xffc)) == data_r_vbase[bank])
                                std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little)
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                                }
                                break :blk self.read32(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = val;
                            self.cpsr = (self.cpsr & 0x0fff_ffff) | (val & 0x8000_0000) | (@as(u32, @intFromBool(val == 0)) << 30) | (1 << 29);
                            self.r[15] = pc +% 8;
                            executed += 1;
                        },
                        .add_reg_al => self.r[d.rd] = self.r[d.rn] +% self.r[d.rm],
                        .sub_reg_al => self.r[d.rd] = self.r[d.rn] -% self.r[d.rm],
                        .rsb_reg_al => self.r[d.rd] = self.r[d.rm] -% self.r[d.rn],
                        .adc_reg_al => self.r[d.rd] = self.r[d.rn] +% self.r[d.rm] +% ((self.cpsr >> 29) & 1),
                        .sbc_reg_al => self.r[d.rd] = self.r[d.rn] +% ~self.r[d.rm] +% ((self.cpsr >> 29) & 1),
                        .rsc_reg_al => self.r[d.rd] = self.r[d.rm] +% ~self.r[d.rn] +% ((self.cpsr >> 29) & 1),
                        .and_reg_al => self.r[d.rd] = self.r[d.rn] & self.r[d.rm],
                        .orr_reg_al => self.r[d.rd] = self.r[d.rn] | self.r[d.rm],
                        .eor_reg_al => self.r[d.rd] = self.r[d.rn] ^ self.r[d.rm],
                        .bic_reg_al => self.r[d.rd] = self.r[d.rn] & ~self.r[d.rm],
                        .mov_reg_al => self.r[d.rd] = self.r[d.rm],
                        .mvn_reg_al => self.r[d.rd] = ~self.r[d.rm],
                        .adds_reg_al => self.r[d.rd] = self.setAddNZCV(self.r[d.rn], self.r[d.rm]),
                        .subs_reg_al => self.r[d.rd] = self.setSubNZCV(self.r[d.rn], self.r[d.rm]),
                        .adcs_reg_al => {
                            const res = dec.addWithCarry(self.r[d.rn], self.r[d.rm], @truncate((self.cpsr >> 29) & 1));
                            self.r[d.rd] = res.val;
                            self.setNZCV(res);
                        },
                        .sbcs_reg_al => {
                            const res = dec.addWithCarry(self.r[d.rn], ~self.r[d.rm], @truncate((self.cpsr >> 29) & 1));
                            self.r[d.rd] = res.val;
                            self.setNZCV(res);
                        },
                        .cmp_reg_al => _ = self.setSubNZCV(self.r[d.rn], self.r[d.rm]),
                        .cmn_reg_al => _ = self.setAddNZCV(self.r[d.rn], self.r[d.rm]),
                        .tst_reg_al => self.setNZ(self.r[d.rn] & self.r[d.rm]),
                        .teq_reg_al => self.setNZ(self.r[d.rn] ^ self.r[d.rm]),
                        .lsl_imm_al => self.r[d.rd] = self.r[d.rm] << @as(u5, @truncate(imm32)),
                        .lsr_imm_al => self.r[d.rd] = self.r[d.rm] >> @as(u5, @truncate(imm32)),
                        .asr_imm_al => self.r[d.rd] = @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32))),
                        .mvn_lsl_imm_al => self.r[d.rd] = ~(self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .mvn_lsr_imm_al => self.r[d.rd] = ~(self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .add_lsl_reg_al => self.r[d.rd] = self.r[d.rn] +% (self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .sub_lsl_reg_al => self.r[d.rd] = self.r[d.rn] -% (self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .rsb_lsl_reg_al => self.r[d.rd] = (self.r[d.rm] << @as(u5, @truncate(imm32))) -% self.r[d.rn],
                        .orr_lsl_reg_al => self.r[d.rd] = self.r[d.rn] | (self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .eor_lsl_reg_al => self.r[d.rd] = self.r[d.rn] ^ (self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .and_lsl_reg_al => self.r[d.rd] = self.r[d.rn] & (self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .bic_lsl_reg_al => self.r[d.rd] = self.r[d.rn] & ~(self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .add_lsr_reg_al => self.r[d.rd] = self.r[d.rn] +% (self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .sub_lsr_reg_al => self.r[d.rd] = self.r[d.rn] -% (self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .rsb_lsr_reg_al => self.r[d.rd] = (self.r[d.rm] >> @as(u5, @truncate(imm32))) -% self.r[d.rn],
                        .orr_lsr_reg_al => self.r[d.rd] = self.r[d.rn] | (self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .eor_lsr_reg_al => self.r[d.rd] = self.r[d.rn] ^ (self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .and_lsr_reg_al => self.r[d.rd] = self.r[d.rn] & (self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .bic_lsr_reg_al => self.r[d.rd] = self.r[d.rn] & ~(self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .add_asr_reg_al => self.r[d.rd] = self.r[d.rn] +% @as(u32, @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32)))),
                        .sub_asr_reg_al => self.r[d.rd] = self.r[d.rn] -% @as(u32, @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32)))),
                        .orr_asr_reg_al => self.r[d.rd] = self.r[d.rn] | @as(u32, @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32)))),
                        .and_asr_reg_al => self.r[d.rd] = self.r[d.rn] & @as(u32, @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32)))),
                        .bic_asr_reg_al => self.r[d.rd] = self.r[d.rn] & ~@as(u32, @bitCast(@as(i32, @bitCast(self.r[d.rm])) >> @as(u5, @truncate(imm32)))),
                        .cmp_lsl_reg_al => _ = self.setSubNZCV(self.r[d.rn], self.r[d.rm] << @as(u5, @truncate(imm32))),
                        .cmp_lsr_reg_al => _ = self.setSubNZCV(self.r[d.rn], self.r[d.rm] >> @as(u5, @truncate(imm32))),
                        .tst_lsl_reg_al => {
                            const sh: u5 = @truncate(imm32);
                            const inv: u5 = @truncate(@as(u6, 32) -% sh);
                            const rm_val = self.r[d.rm];
                            self.setNZC(self.r[d.rn] & (rm_val << sh), @truncate(rm_val >> inv));
                        },
                        .tst_lsr_reg_al => {
                            const sh: u5 = @truncate(imm32);
                            const m1: u5 = sh -% 1;
                            const rm_val = self.r[d.rm];
                            self.setNZC(self.r[d.rn] & (rm_val >> sh), @truncate(rm_val >> m1));
                        },
                        .mul_al => self.r[d.rd] = self.r[d.rm] *% self.r[d.rn],
                        .mla_al => self.r[d.rd] = self.r[d.rm] *% self.r[d.rn] +% self.r[@as(u4, @truncate(imm32))],
                        .mls_al => self.r[d.rd] = self.r[@as(u4, @truncate(imm32))] -% (self.r[d.rm] *% self.r[d.rn]),
                        .umull_al => {
                            const prod: u64 = @as(u64, self.r[d.rm]) * @as(u64, self.r[d.rn]);
                            self.r[@as(u4, @truncate(imm32))] = @truncate(prod);
                            self.r[d.rd] = @truncate(prod >> 32);
                        },
                        .umlal_al => {
                            const rd_lo: u4 = @truncate(imm32);
                            const acc: u64 = (@as(u64, self.r[d.rd]) << 32) | self.r[rd_lo];
                            const prod: u64 = (@as(u64, self.r[d.rm]) * @as(u64, self.r[d.rn])) +% acc;
                            self.r[rd_lo] = @truncate(prod);
                            self.r[d.rd] = @truncate(prod >> 32);
                        },
                        .smull_al => {
                            const a: i64 = @as(i32, @bitCast(self.r[d.rm]));
                            const b: i64 = @as(i32, @bitCast(self.r[d.rn]));
                            const prod: u64 = @bitCast(a * b);
                            self.r[@as(u4, @truncate(imm32))] = @truncate(prod);
                            self.r[d.rd] = @truncate(prod >> 32);
                        },
                        .smlal_al => {
                            const rd_lo: u4 = @truncate(imm32);
                            const a: i64 = @as(i32, @bitCast(self.r[d.rm]));
                            const b: i64 = @as(i32, @bitCast(self.r[d.rn]));
                            const acc: i64 = @bitCast((@as(u64, self.r[d.rd]) << 32) | self.r[rd_lo]);
                            const prod: u64 = @bitCast((a * b) +% acc);
                            self.r[rd_lo] = @truncate(prod);
                            self.r[d.rd] = @truncate(prod >> 32);
                        },
                        .ldrex_al => {
                            const vaddr = self.r[d.rn];
                            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                            if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                data_r_vbase[bank] = slot.r_vbase;
                                data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                const paddr = slot.pbase | (vaddr & 0xfff);
                                self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                                self.excl_valid = true;
                                self.excl_paddr = paddr;
                                self.excl_val = self.r[d.rd];
                            } else {
                                self.r[d.rd] = self.read32(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                                self.excl_valid = true;
                                self.excl_val = self.r[d.rd];
                                const slot2 = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                self.excl_paddr = if ((vaddr & 0xffff_f000) == slot2.r_vbase) (slot2.pbase | (vaddr & 0xfff)) else 0;
                            }
                        },
                        .strex_al => {
                            const vaddr = self.r[d.rn];
                            const val = self.r[d.rm];
                            const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                            if ((vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                data_w_vbase[bank] = slot.w_vbase;
                                data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                if (self.excl_valid) {
                                    const stored = atomic_ram.compareAndSwap(u32, bus.ram, slot.pbase | (vaddr & 0xfff), @truncate(self.excl_val), val);
                                    if (stored) atomic_ram.signalEvent(bus);
                                    self.r[d.rd] = if (stored) 0 else 1;
                                    self.excl_valid = false;
                                } else {
                                    self.r[d.rd] = 1;
                                }
                            } else {
                                self.r[d.rd] = self.storeExclusive(bus, u32, vaddr, val, priv != 0) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            }
                        },
                        .ldrexd_al => {
                            const vaddr = self.r[d.rn];
                            const pair = self.read64(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, pc +% 8, false);
                                priv = 1;
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                continue;
                            };
                            self.r[d.rd] = @truncate(pair);
                            self.r[d.rd + 1] = @truncate(pair >> 32);
                            self.excl_valid = true;
                            self.excl_val = pair;
                        },
                        .strexd_al => {
                            const vaddr = self.r[d.rn];
                            const val: u64 = @as(u64, self.r[d.rm]) | (@as(u64, self.r[d.rm + 1]) << 32);
                            self.r[d.rd] = self.storeExclusive(bus, u64, vaddr, val, priv != 0) catch {
                                self.enterException(.abt, 0x10, pc +% 8, false);
                                priv = 1;
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                continue;
                            };
                        },
                        .ldrexb_al => {
                            const vaddr = self.r[d.rn];
                            if ((vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                                } else {
                                    self.r[d.rd] = self.read8(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                            self.excl_valid = true;
                            self.excl_val = self.r[d.rd];
                        },
                        .strexb_al => {
                            const vaddr = self.r[d.rn];
                            const val: u8 = @truncate(self.r[d.rm]);
                            self.r[d.rd] = self.storeExclusive(bus, u8, vaddr, val, priv != 0) catch {
                                self.enterException(.abt, 0x10, pc +% 8, false);
                                priv = 1;
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                continue;
                            };
                        },
                        .ldrexh_al => {
                            const vaddr = self.r[d.rn];
                            if ((vaddr & ~@as(u32, 0xffe)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                                } else {
                                    self.r[d.rd] = self.read16(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                            self.excl_valid = true;
                            self.excl_val = self.r[d.rd];
                        },
                        .strexh_al => {
                            const vaddr = self.r[d.rn];
                            const val: u16 = @truncate(self.r[d.rm]);
                            self.r[d.rd] = self.storeExclusive(bus, u16, vaddr, val, priv != 0) catch {
                                self.enterException(.abt, 0x10, pc +% 8, false);
                                priv = 1;
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                continue;
                            };
                        },
                        .clz_al => self.r[d.rd] = @clz(self.r[d.rm]),
                        .uxtb_al => self.r[d.rd] = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32))) & 0xff,
                        .uxth_al => self.r[d.rd] = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32))) & 0xffff,
                        .sxtb_al => {
                            const rot_rm = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32)));
                            self.r[d.rd] = @bitCast(@as(i32, @as(i8, @bitCast(@as(u8, @truncate(rot_rm))))));
                        },
                        .sxth_al => {
                            const rot_rm = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32)));
                            self.r[d.rd] = @bitCast(@as(i32, @as(i16, @bitCast(@as(u16, @truncate(rot_rm))))));
                        },
                        .uxtab_al => self.r[d.rd] = self.r[d.rn] +% (std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32))) & 0xff),
                        .uxtah_al => self.r[d.rd] = self.r[d.rn] +% (std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32))) & 0xffff),
                        .sxtab_al => {
                            const rot_rm = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32)));
                            const sext: u32 = @bitCast(@as(i32, @as(i8, @bitCast(@as(u8, @truncate(rot_rm))))));
                            self.r[d.rd] = self.r[d.rn] +% sext;
                        },
                        .sxtah_al => {
                            const rot_rm = std.math.rotr(u32, self.r[d.rm], @as(u5, @truncate(imm32)));
                            const sext: u32 = @bitCast(@as(i32, @as(i16, @bitCast(@as(u16, @truncate(rot_rm))))));
                            self.r[d.rd] = self.r[d.rn] +% sext;
                        },
                        .rev_al => self.r[d.rd] = @byteSwap(self.r[d.rm]),
                        .rev16_al => {
                            const v = self.r[d.rm];
                            const lo: u16 = @byteSwap(@as(u16, @truncate(v)));
                            const hi: u16 = @byteSwap(@as(u16, @truncate(v >> 16)));
                            self.r[d.rd] = (@as(u32, hi) << 16) | lo;
                        },
                        .rbit_al => self.r[d.rd] = @bitReverse(self.r[d.rm]),
                        .ubfx_al => self.r[d.rd] = (self.r[d.rm] >> @as(u5, @truncate(d.rn))) & imm32,
                        .sbfx_al => {
                            const sh_left: u5 = @truncate(d.rn);
                            const sh_right: u5 = @truncate(imm32);
                            const shifted: i32 = @as(i32, @bitCast(self.r[d.rm] << sh_left)) >> sh_right;
                            self.r[d.rd] = @bitCast(shifted);
                        },
                        .bfi_al => {
                            const lsb: u5 = @truncate(d.rn);
                            self.r[d.rd] = (self.r[d.rd] & ~imm32) | ((self.r[d.rm] << lsb) & imm32);
                        },
                        .bfc_al => self.r[d.rd] &= ~imm32,
                        .udiv_al => {
                            const den = self.r[d.rm];
                            self.r[d.rd] = if (den == 0) 0 else self.r[d.rn] / den;
                        },
                        .sdiv_al => {
                            const den_u = self.r[d.rm];
                            if (den_u == 0) {
                                self.r[d.rd] = 0;
                            } else {
                                const num: i32 = @bitCast(self.r[d.rn]);
                                const den: i32 = @bitCast(den_u);
                                self.r[d.rd] = if (num == std.math.minInt(i32) and den == -1)
                                    @bitCast(num)
                                else
                                    @bitCast(@divTrunc(num, den));
                            }
                        },
                        .ldr_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & ~@as(u32, 0xffc)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                                } else {
                                    self.r[d.rd] = self.read32(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .str_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & ~@as(u32, 0xffc)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                                } else {
                                    self.write32(bus, vaddr, self.r[d.rd]) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldrb_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                                } else {
                                    self.r[d.rd] = self.read8(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .strb_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & 0xffff_f000) == data_w_vbase[bank]) {
                                data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                                } else {
                                    self.write8(bus, vaddr, @truncate(self.r[d.rd])) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldr_lit_al => {
                            const vaddr = (pc +% 8) +% imm32;
                            if ((vaddr & ~@as(u32, 0xffc)) == code_vbase) {
                                self.r[d.rd] = std.mem.readInt(u32, code_page_ptr[vaddr & 0xffc ..][0..4], .little);
                            } else if ((vaddr & ~@as(u32, 0xffc)) == data_r_vbase[0]) {
                                self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[0][vaddr & 0xffc ..][0..4], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[0][vaddr & 0xffc ..][0..4], .little);
                                } else {
                                    self.r[d.rd] = self.read32(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .ldrh_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & ~@as(u32, 0xffe)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                                } else {
                                    self.r[d.rd] = self.read16(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .strh_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            if ((vaddr & ~@as(u32, 0xffe)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u16, data_w_page_ptr[bank][vaddr & 0xffe ..][0..2], @truncate(self.r[d.rd]), .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u16, data_w_page_ptr[bank][vaddr & 0xffe ..][0..2], @truncate(self.r[d.rd]), .little);
                                } else {
                                    self.write16(bus, vaddr, @truncate(self.r[d.rd])) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldrsb_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            const byte_val: u8 = if ((vaddr & 0xffff_f000) == data_r_vbase[bank])
                                data_r_page_ptr[bank][vaddr & 0xfff]
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk data_r_page_ptr[bank][vaddr & 0xfff];
                                }
                                break :blk self.read8(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = @bitCast(@as(i32, @as(i8, @bitCast(byte_val))));
                        },
                        .ldrsh_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            const half_val: u16 = if ((vaddr & ~@as(u32, 0xffe)) == data_r_vbase[bank])
                                std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little)
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                                }
                                break :blk self.read16(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = @bitCast(@as(i32, @as(i16, @bitCast(half_val))));
                        },
                        .ldrh_reg_al => {
                            const vaddr = self.r[d.rn] +% self.r[d.rm];
                            if ((vaddr & ~@as(u32, 0xffe)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                                } else {
                                    self.r[d.rd] = self.read16(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .strh_reg_al => {
                            const vaddr = self.r[d.rn] +% self.r[d.rm];
                            if ((vaddr & ~@as(u32, 0xffe)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u16, data_w_page_ptr[bank][vaddr & 0xffe ..][0..2], @truncate(self.r[d.rd]), .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u16, data_w_page_ptr[bank][vaddr & 0xffe ..][0..2], @truncate(self.r[d.rd]), .little);
                                } else {
                                    self.write16(bus, vaddr, @truncate(self.r[d.rd])) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldrsb_reg_al => {
                            const vaddr = self.r[d.rn] +% self.r[d.rm];
                            const byte_val: u8 = if ((vaddr & 0xffff_f000) == data_r_vbase[bank])
                                data_r_page_ptr[bank][vaddr & 0xfff]
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk data_r_page_ptr[bank][vaddr & 0xfff];
                                }
                                break :blk self.read8(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = @bitCast(@as(i32, @as(i8, @bitCast(byte_val))));
                        },
                        .ldrsh_reg_al => {
                            const vaddr = self.r[d.rn] +% self.r[d.rm];
                            const half_val: u16 = if ((vaddr & ~@as(u32, 0xffe)) == data_r_vbase[bank])
                                std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little)
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk std.mem.readInt(u16, data_r_page_ptr[bank][vaddr & 0xffe ..][0..2], .little);
                                }
                                break :blk self.read16(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = @bitCast(@as(i32, @as(i16, @bitCast(half_val))));
                        },
                        .ldrd_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            const pair: u64 = if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == data_r_vbase[bank])
                                std.mem.readInt(u64, data_r_page_ptr[bank][vaddr & 0xffc ..][0..8], .little)
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk std.mem.readInt(u64, data_r_page_ptr[bank][vaddr & 0xffc ..][0..8], .little);
                                }
                                break :blk self.read64(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rd] = @truncate(pair);
                            self.r[d.rd + 1] = @truncate(pair >> 32);
                        },
                        .strd_imm_al => {
                            const vaddr = self.r[d.rn] +% imm32;
                            const val: u64 = @as(u64, self.r[d.rd]) | (@as(u64, self.r[d.rd + 1]) << 32);
                            if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u64, data_w_page_ptr[bank][vaddr & 0xffc ..][0..8], val, .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xfff) <= 0xff8 and (vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u64, data_w_page_ptr[bank][vaddr & 0xffc ..][0..8], val, .little);
                                } else {
                                    self.write64(bus, vaddr, val) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldr_wb_al => {
                            const base_val = self.r[d.rn];
                            const vaddr = base_val +% imm32;
                            const wb_off: u32 = @truncate(d.imm >> 32);
                            const val: u32 = if ((vaddr & ~@as(u32, 0xffc)) == data_r_vbase[bank])
                                std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little)
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                                }
                                break :blk self.read32(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, pc +% 8, false);
                                    priv = 1;
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    continue;
                                };
                            };
                            self.r[d.rn] = base_val +% wb_off;
                            if (d.rd == 15) {
                                self.setPcWithInterworking(val);
                                if ((val & 1) != 0) code_vbase = 0xffff_ffff;
                            } else {
                                self.r[d.rd] = val;
                            }
                        },
                        .str_wb_al => {
                            const base_val = self.r[d.rn];
                            const vaddr = base_val +% imm32;
                            const wb_off: u32 = @truncate(d.imm >> 32);
                            if ((vaddr & ~@as(u32, 0xffc)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                                self.r[d.rn] = base_val +% wb_off;
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                                    self.r[d.rn] = base_val +% wb_off;
                                } else {
                                    self.write32(bus, vaddr, self.r[d.rd]) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    self.r[d.rn] = base_val +% wb_off;
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldrb_wb_al => {
                            const base_val = self.r[d.rn];
                            const vaddr = base_val +% imm32;
                            const wb_off: u32 = @truncate(d.imm >> 32);
                            if ((vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                                } else {
                                    self.r[d.rd] = self.read8(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                            self.r[d.rn] = base_val +% wb_off;
                        },
                        .strb_wb_al => {
                            const base_val = self.r[d.rn];
                            const vaddr = base_val +% imm32;
                            const wb_off: u32 = @truncate(d.imm >> 32);
                            if ((vaddr & 0xffff_f000) == data_w_vbase[bank]) {
                                data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                                self.r[d.rn] = base_val +% wb_off;
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                                    self.r[d.rn] = base_val +% wb_off;
                                } else {
                                    self.write8(bus, vaddr, @truncate(self.r[d.rd])) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    self.r[d.rn] = base_val +% wb_off;
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldr_reg_lsl_al, .ldr_reg_sub_lsl_al, .ldr_reg_lsr_al => {
                            const scaled = if (op == .ldr_reg_lsr_al)
                                (self.r[d.rm] >> @as(u5, @truncate(imm32)))
                            else
                                (self.r[d.rm] << @as(u5, @truncate(imm32)));
                            const vaddr = if (op == .ldr_reg_sub_lsl_al) (self.r[d.rn] -% scaled) else (self.r[d.rn] +% scaled);
                            if ((vaddr & ~@as(u32, 0xffc)) == data_r_vbase[bank]) {
                                self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xffc ..][0..4], .little);
                                } else {
                                    self.r[d.rd] = self.read32(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .str_reg_lsl_al, .str_reg_sub_lsl_al, .str_reg_lsr_al => {
                            const scaled = if (op == .str_reg_lsr_al)
                                (self.r[d.rm] >> @as(u5, @truncate(imm32)))
                            else
                                (self.r[d.rm] << @as(u5, @truncate(imm32)));
                            const vaddr = if (op == .str_reg_sub_lsl_al) (self.r[d.rn] -% scaled) else (self.r[d.rn] +% scaled);
                            if ((vaddr & ~@as(u32, 0xffc)) == data_w_vbase[bank]) {
                                std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xffc ..][0..4], self.r[d.rd], .little);
                                } else {
                                    self.write32(bus, vaddr, self.r[d.rd]) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldrb_reg_lsl_al, .ldrb_reg_sub_lsl_al => {
                            const scaled = self.r[d.rm] << @as(u5, @truncate(imm32));
                            const vaddr = if (op == .ldrb_reg_sub_lsl_al) (self.r[d.rn] -% scaled) else (self.r[d.rn] +% scaled);
                            if ((vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    self.r[d.rd] = data_r_page_ptr[bank][vaddr & 0xfff];
                                } else {
                                    self.r[d.rd] = self.read8(bus, vaddr) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                }
                            }
                        },
                        .strb_reg_lsl_al, .strb_reg_sub_lsl_al => {
                            const scaled = self.r[d.rm] << @as(u5, @truncate(imm32));
                            const vaddr = if (op == .strb_reg_sub_lsl_al) (self.r[d.rn] -% scaled) else (self.r[d.rn] +% scaled);
                            if ((vaddr & 0xffff_f000) == data_w_vbase[bank]) {
                                data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                            } else {
                                const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                if ((vaddr & 0xffff_f000) == slot.w_vbase) {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    data_w_page_ptr[bank][vaddr & 0xfff] = @truncate(self.r[d.rd]);
                                } else {
                                    self.write8(bus, vaddr, @truncate(self.r[d.rd])) catch {
                                        self.enterException(.abt, 0x10, pc +% 8, false);
                                        priv = 1;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        continue;
                                    };
                                    if ((vaddr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                        if (self.checkInterrupts(bus)) {
                                            priv = 1;
                                            code_vbase = 0xffff_ffff;
                                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        }
                                    }
                                }
                            }
                        },
                        .ldm_al, .ldm_pc_al => {
                            const base_val = self.r[d.rn];
                            const start_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 32))));
                            const start_addr = base_val +% @as(u32, @bitCast(start_off));
                            const last_off: u32 = @as(u16, @truncate(d.imm >> 16));
                            const last_addr = start_addr +% last_off;
                            const hit_page: ?[*]const u8 = if ((start_addr & ~@as(u32, 0xffc)) == data_r_vbase[bank] and
                                (last_addr & ~@as(u32, 0xffc)) == data_r_vbase[bank])
                                data_r_page_ptr[bank]
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                                if ((start_addr & ~@as(u32, 0xffc)) == slot.r_vbase and
                                    (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                                {
                                    data_r_vbase[bank] = slot.r_vbase;
                                    data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk data_r_page_ptr[bank];
                                }
                                break :blk null;
                            };
                            if (hit_page) |page_ptr| {
                                var off: usize = start_addr & 0xfff;
                                if (comptime @import("builtin").cpu.arch.endian() == .little) {
                                    if ((d.rm & 0x80) != 0) {
                                        const nbytes: usize = d.rm & 0x3f;
                                        if (nbytes != 0) {
                                            const r_bytes: *[64]u8 = @ptrCast(&self.r);
                                            @memcpy(r_bytes[d.rd..][0..nbytes], page_ptr[off..][0..nbytes]);
                                            off += nbytes;
                                        }
                                        if ((d.rm & 0x40) != 0) {
                                            self.r[14] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                            off += 4;
                                        }
                                    } else {
                                        var rem: u16 = @truncate(d.imm & 0x7fff);
                                        while (rem != 0) : (rem &= rem - 1) {
                                            const i: u4 = @intCast(@ctz(rem));
                                            self.r[i] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                            off += 4;
                                        }
                                    }
                                } else {
                                    var rem: u16 = @truncate(d.imm & 0x7fff);
                                    while (rem != 0) : (rem &= rem - 1) {
                                        const i: u4 = @intCast(@ctz(rem));
                                        self.r[i] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                        off += 4;
                                    }
                                }
                                const wb_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 48))));
                                if (wb_off != 0) self.r[d.rn] = base_val +% @as(u32, @bitCast(wb_off));
                                if (op == .ldm_pc_al) {
                                    const pc_val = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                    self.setPcWithInterworking(pc_val);
                                    if ((pc_val & 1) != 0) code_vbase = 0xffff_ffff;
                                }
                            } else {
                                self.executeLoadStoreMultiple(bus, pc, inst);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .stm_al => {
                            const base_val = self.r[d.rn];
                            const start_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 32))));
                            const start_addr = base_val +% @as(u32, @bitCast(start_off));
                            const last_off: u32 = @as(u16, @truncate(d.imm >> 16));
                            const last_addr = start_addr +% last_off;
                            const hit_page: ?[*]u8 = if ((start_addr & ~@as(u32, 0xffc)) == data_w_vbase[bank] and
                                (last_addr & ~@as(u32, 0xffc)) == data_w_vbase[bank])
                                data_w_page_ptr[bank]
                            else blk: {
                                const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                                if ((start_addr & ~@as(u32, 0xffc)) == slot.w_vbase and
                                    (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                                {
                                    data_w_vbase[bank] = slot.w_vbase;
                                    data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                    break :blk data_w_page_ptr[bank];
                                }
                                break :blk null;
                            };
                            if (hit_page) |page_ptr| {
                                var off: usize = start_addr & 0xfff;
                                if (comptime @import("builtin").cpu.arch.endian() == .little) {
                                    if ((d.rm & 0x80) != 0) {
                                        const nbytes: usize = d.rm & 0x3f;
                                        if (nbytes != 0) {
                                            const r_bytes: *const [64]u8 = @ptrCast(&self.r);
                                            @memcpy(page_ptr[off..][0..nbytes], r_bytes[d.rd..][0..nbytes]);
                                            off += nbytes;
                                        }
                                        if ((d.rm & 0x40) != 0) {
                                            std.mem.writeInt(u32, page_ptr[off..][0..4], self.r[14], .little);
                                        }
                                    } else {
                                        var rem: u16 = @truncate(d.imm);
                                        while (rem != 0) : (rem &= rem - 1) {
                                            const i: u4 = @intCast(@ctz(rem));
                                            const val = if (i == 15) (pc +% 8) else self.r[i];
                                            std.mem.writeInt(u32, page_ptr[off..][0..4], val, .little);
                                            off += 4;
                                        }
                                    }
                                } else {
                                    var rem: u16 = @truncate(d.imm);
                                    while (rem != 0) : (rem &= rem - 1) {
                                        const i: u4 = @intCast(@ctz(rem));
                                        const val = if (i == 15) (pc +% 8) else self.r[i];
                                        std.mem.writeInt(u32, page_ptr[off..][0..4], val, .little);
                                        off += 4;
                                    }
                                }
                                const wb_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 48))));
                                if (wb_off != 0) self.r[d.rn] = base_val +% @as(u32, @bitCast(wb_off));
                            } else {
                                self.executeLoadStoreMultiple(bus, pc, inst);
                                if ((last_addr & 0xffff_f000) != self.mmu.soft_tlb32[priv][(last_addr >> 12) & Mmu.soft_tlb_mask].w_vbase) {
                                    _ = self.checkInterrupts(bus);
                                }
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .b_al => {
                            const shift_imm: i32 = @bitCast(imm32);
                            if (shift_imm >= -28 and shift_imm < 0) {
                                if (self.last_dmb_pc == pc) {
                                    if (self.spinRepeated() and atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                                        self.yield_slice = true;
                                    }
                                } else if ((pc & 0xfff) < 0xffc and (pc & 0xffff_f000) == code_vbase) {
                                    const next_paddr = code_pbase | ((pc +% 4) & 0xfff);
                                    const next_inst = std.mem.readInt(u32, bus.ram[next_paddr..][0..4], .little);
                                    if ((next_inst & 0x0fff_ffe0) == 0x057f_f040) {
                                        self.noteSpinCandidate(pc);
                                    }
                                }
                            }
                            const target_pc = (pc +% 8) +% imm32;
                            self.r[15] = target_pc;
                            if (self.yield_slice) break :step_loop;
                            self.noteBackwardBranch32(bus, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, pc, target_pc, @intCast(page_word + 1));
                        },
                        .bl_al => {
                            const target_pc = (pc +% 8) +% imm32;
                            self.r[14] = pc +% 4;
                            if (inst >= 0xe000_0000) {
                                if (self.last_dmb_pc == pc) {
                                    if (self.spinRepeated() and atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                                        self.yield_slice = true;
                                    }
                                } else {
                                    const tslot = self.mmu.soft_tlb32[priv][(target_pc >> 12) & Mmu.soft_tlb_mask];
                                    if ((target_pc & 0xffff_f000) == tslot.x_vbase) {
                                        const target_paddr = tslot.pbase | (target_pc & 0xfff);
                                        const target_inst = std.mem.readInt(u32, bus.ram[target_paddr..][0..4], .little);
                                        if (target_inst == 0xe12fff1e) {
                                            self.noteSpinCandidate(pc);
                                        }
                                    }
                                }
                            }
                            self.r[15] = target_pc;
                            if (self.yield_slice) break :step_loop;
                            self.noteCallTarget32(bus, priv, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, target_pc, pc +% 4);
                        },
                        .bx_lr_al => {
                            const target = self.r[14];
                            self.setPcWithInterworking(target);
                            if ((target & 1) != 0) code_vbase = 0xffff_ffff;
                        },
                        .bx_reg_al => {
                            const target = self.r[d.rm];
                            self.setPcWithInterworking(target);
                            if ((target & 1) != 0) code_vbase = 0xffff_ffff;
                        },
                        .blx_reg_al => {
                            const target = self.r[d.rm];
                            self.r[14] = pc +% 4;
                            self.setPcWithInterworking(target);
                            if ((target & 1) != 0) {
                                code_vbase = 0xffff_ffff;
                            } else {
                                self.noteCallTarget32(bus, priv, code_vbase, code_page_idx, code_icache_ptr, code_page_ptr, target, pc +% 4);
                            }
                        },
                        .dp_imm_general => {
                            self.executeGroup001(pc, inst);
                            if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .dp_reg_general => {
                            self.executeGroup000(bus, pc, inst);
                            if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .mrs_cpsr_al => self.r[d.rd] = self.cpsr & ~exec_state_mask,
                        .msr_cpsr_c_al => {
                            if (priv != 0) {
                                const val = self.r[d.rm];
                                const c: u32 = 0xff & ~exec_state_mask;
                                if ((val & 0x1f) == (self.cpsr & 0x1f) and (val & PsrFlags.T) == 0) {
                                    self.cpsr = (self.cpsr & ~c) | (val & c);
                                    if (self.checkInterrupts(bus)) {
                                        priv = @intFromBool(self.isPrivileged());
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    }
                                } else {
                                    self.setCpsr((self.cpsr & ~c) | (val & c));
                                    _ = self.checkInterrupts(bus);
                                    priv = @intFromBool(self.isPrivileged());
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                }
                            }
                        },
                        .mrc_tpidruro_al => self.r[d.rd] = self.mmu.tpidruro,
                        .mrc_tpidrurw_al => self.r[d.rd] = self.mmu.tpidrurw,
                        .mrc_tpidrprw_al => {
                            if (priv != 0) {
                                self.r[d.rd] = self.mmu.tpidrprw;
                            } else {
                                self.enterException(.und, 0x04, pc +% 4, false);
                                priv = 1;
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .mcr_barrier_al => {
                            if (d.rd == 2) {
                                self.invalidateIcache();
                                code_vbase = 0xffff_ffff;
                            } else {
                                self.memoryBarrier(bus, d.rd != 0);
                                atomic_ram.signalEvent(bus);
                            }
                        },
                        .nop_al => {
                            if (d.rd == 4) atomic_ram.signalEvent(bus);
                        },
                        .yield_wfe_al => {
                            if (atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                                self.yield_slice = true;
                                break :step_loop;
                            }
                        },
                        .clrex_al => self.excl_valid = false,
                        .dmb_dsb_v7_al => {
                            self.memoryBarrier(bus, d.rd != 0);
                            if (self.last_dmb_pc == pc and self.spinRepeated()) {
                                if (atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                                    self.yield_slice = true;
                                    break :step_loop;
                                }
                            } else {
                                self.noteSpinCandidate(pc);
                                atomic_ram.signalEvent(bus);
                            }
                        },
                        .cpsid_al => {
                            if (priv != 0) self.cpsr |= imm32;
                        },
                        .cpsie_al => {
                            if (priv != 0) {
                                self.cpsr &= imm32;
                                if (self.checkInterrupts(bus)) {
                                    priv = @intFromBool(self.isPrivileged());
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                }
                            }
                        },
                        .misc_000 => {
                            self.executeMisc000(pc, inst);
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .mul_extra_ls => {
                            self.executeMultipliesAndExtraLoadStore(bus, pc, inst);
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .ls_wb_imm => {
                            self.executeLoadStoreWordByte(bus, pc, inst, false);
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .ls_wb_reg => {
                            self.executeLoadStoreWordByte(bus, pc, inst, true);
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .ls_multiple => {
                            self.executeLoadStoreMultiple(bus, pc, inst);
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .media => {
                            self.executeMediaGroup(pc, inst);
                        },
                        .coproc_svc => {
                            self.executeCoprocOrSvc(bus, pc, inst);
                            if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .vldr_f64_al => {
                            if (self.vfpReady(priv)) {
                                const base = if (d.rn == 15) (pc +% 8) else self.r[d.rn];
                                const vaddr = base +% imm32;
                                if ((vaddr & 0xfff) <= 0xff8 and (vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                    const off: usize = vaddr & 0xfff;
                                    self.vfp.s[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][off..][0..4], .little);
                                    self.vfp.s[d.rd + 1] = std.mem.readInt(u32, data_r_page_ptr[bank][off + 4 ..][0..4], .little);
                                } else if ((vaddr & 0xfff) <= 0xff8 and (vaddr & 0xffff_f000) == code_vbase) {
                                    const off: usize = vaddr & 0xfff;
                                    self.vfp.s[d.rd] = std.mem.readInt(u32, code_page_ptr[off..][0..4], .little);
                                    self.vfp.s[d.rd + 1] = std.mem.readInt(u32, code_page_ptr[off + 4 ..][0..4], .little);
                                } else {
                                    const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                    if ((vaddr & 0xfff) <= 0xff8 and (vaddr & 0xffff_f000) == slot.r_vbase) {
                                        data_r_vbase[bank] = slot.r_vbase;
                                        data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        const off: usize = vaddr & 0xfff;
                                        self.vfp.s[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][off..][0..4], .little);
                                        self.vfp.s[d.rd + 1] = std.mem.readInt(u32, data_r_page_ptr[bank][off + 4 ..][0..4], .little);
                                    } else {
                                        self.executeVfp(bus, pc, inst, true);
                                        priv = @intFromBool(self.isPrivileged());
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    }
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vstr_f64_al => {
                            if (self.vfpReady(priv)) {
                                const base = if (d.rn == 15) (pc +% 8) else self.r[d.rn];
                                const vaddr = base +% imm32;
                                if ((vaddr & 0xfff) <= 0xff8 and (vaddr & 0xffff_f000) == data_w_vbase[bank]) {
                                    const off: usize = vaddr & 0xfff;
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][off..][0..4], self.vfp.s[d.rd], .little);
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][off + 4 ..][0..4], self.vfp.s[d.rd + 1], .little);
                                } else {
                                    const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                    if ((vaddr & 0xfff) <= 0xff8 and (vaddr & 0xffff_f000) == slot.w_vbase) {
                                        data_w_vbase[bank] = slot.w_vbase;
                                        data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        const off: usize = vaddr & 0xfff;
                                        std.mem.writeInt(u32, data_w_page_ptr[bank][off..][0..4], self.vfp.s[d.rd], .little);
                                        std.mem.writeInt(u32, data_w_page_ptr[bank][off + 4 ..][0..4], self.vfp.s[d.rd + 1], .little);
                                    } else {
                                        self.executeVfp(bus, pc, inst, true);
                                        _ = self.checkInterrupts(bus);
                                        priv = @intFromBool(self.isPrivileged());
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    }
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vldr_f32_al => {
                            if (self.vfpReady(priv)) {
                                const base = if (d.rn == 15) (pc +% 8) else self.r[d.rn];
                                const vaddr = base +% imm32;
                                if ((vaddr & 0xfff) <= 0xffc and (vaddr & 0xffff_f000) == data_r_vbase[bank]) {
                                    self.vfp.s[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xfff ..][0..4], .little);
                                } else if ((vaddr & 0xfff) <= 0xffc and (vaddr & 0xffff_f000) == code_vbase) {
                                    self.vfp.s[d.rd] = std.mem.readInt(u32, code_page_ptr[vaddr & 0xfff ..][0..4], .little);
                                } else {
                                    const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                    if ((vaddr & 0xfff) <= 0xffc and (vaddr & 0xffff_f000) == slot.r_vbase) {
                                        data_r_vbase[bank] = slot.r_vbase;
                                        data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        self.vfp.s[d.rd] = std.mem.readInt(u32, data_r_page_ptr[bank][vaddr & 0xfff ..][0..4], .little);
                                    } else {
                                        self.executeVfp(bus, pc, inst, false);
                                        priv = @intFromBool(self.isPrivileged());
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    }
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vstr_f32_al => {
                            if (self.vfpReady(priv)) {
                                const base = if (d.rn == 15) (pc +% 8) else self.r[d.rn];
                                const vaddr = base +% imm32;
                                if ((vaddr & 0xfff) <= 0xffc and (vaddr & 0xffff_f000) == data_w_vbase[bank]) {
                                    std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xfff ..][0..4], self.vfp.s[d.rd], .little);
                                } else {
                                    const slot = self.mmu.soft_tlb32[priv][(vaddr >> 12) & Mmu.soft_tlb_mask];
                                    if ((vaddr & 0xfff) <= 0xffc and (vaddr & 0xffff_f000) == slot.w_vbase) {
                                        data_w_vbase[bank] = slot.w_vbase;
                                        data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        std.mem.writeInt(u32, data_w_page_ptr[bank][vaddr & 0xfff ..][0..4], self.vfp.s[d.rd], .little);
                                    } else {
                                        self.executeVfp(bus, pc, inst, false);
                                        _ = self.checkInterrupts(bus);
                                        priv = @intFromBool(self.isPrivileged());
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    }
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_r_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.r[d.rd] = self.vfp.s[d.rm];
                                self.r[d.rn] = self.vfp.s[d.rm + 1];
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_f64_r_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.s[d.rm] = self.r[d.rd];
                                self.vfp.s[d.rm + 1] = self.r[d.rn];
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_r_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.r[d.rd] = self.vfp.s[d.rn];
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_f32_r_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.s[d.rn] = self.r[d.rd];
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmrs_apsr_al => {
                            if (self.vfpReady(priv)) {
                                self.cpsr = (self.cpsr & 0x0fff_ffff) | (self.vfp.fpscr & 0xf000_0000);
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vadd_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rn)) + self.vfp.getD(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vsub_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rn)) - self.vfp.getD(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmul_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rn)) * self.vfp.getD(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vdiv_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rn)) / self.vfp.getD(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmla_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rd)) + (self.vfp.getD(@truncate(d.rn)) * self.vfp.getD(@truncate(d.rm))));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmls_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setD(@truncate(d.rd), self.vfp.getD(@truncate(d.rd)) - (self.vfp.getD(@truncate(d.rn)) * self.vfp.getD(@truncate(d.rm))));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setDU64(@truncate(d.rd), self.vfp.getDU64(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vcmp_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.updateCmpFlags(f64, self.vfp.getD(@truncate(d.rd)), self.vfp.getD(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vcmpz_f64_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.updateCmpFlags(f64, self.vfp.getD(@truncate(d.rd)), 0.0);
                            } else {
                                self.executeVfp(bus, pc, inst, true);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vadd_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rn)) + self.vfp.getS(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vsub_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rn)) - self.vfp.getS(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmul_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rn)) * self.vfp.getS(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vdiv_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rn)) / self.vfp.getS(@truncate(d.rm)));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmla_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rd)) + (self.vfp.getS(@truncate(d.rn)) * self.vfp.getS(@truncate(d.rm))));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmls_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.setS(@truncate(d.rd), self.vfp.getS(@truncate(d.rd)) - (self.vfp.getS(@truncate(d.rn)) * self.vfp.getS(@truncate(d.rm))));
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vmov_f32_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.s[d.rd] = self.vfp.s[d.rm];
                            } else {
                                self.executeVfp(bus, pc, inst, false);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vfp_dp_al => {
                            if (self.vfpReady(priv)) {
                                self.vfp.executeDataProc(inst);
                            } else {
                                self.executeVfp(bus, pc, inst, ((inst >> 8) & 0xf) == 11);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vldm_al => {
                            if (self.vfpReady(priv)) {
                                const base_val = self.r[d.rn];
                                const start_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 32))));
                                const start_addr = base_val +% @as(u32, @bitCast(start_off));
                                const last_off: u32 = @as(u16, @truncate(d.imm >> 16));
                                const last_addr = start_addr +% last_off;
                                const hit_page: ?[*]const u8 = if ((start_addr & ~@as(u32, 0xffc)) == data_r_vbase[bank] and
                                    (last_addr & ~@as(u32, 0xffc)) == data_r_vbase[bank])
                                    data_r_page_ptr[bank]
                                else blk: {
                                    const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                                    if ((start_addr & ~@as(u32, 0xffc)) == slot.r_vbase and
                                        (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                                    {
                                        data_r_vbase[bank] = slot.r_vbase;
                                        data_r_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        break :blk data_r_page_ptr[bank];
                                    }
                                    break :blk null;
                                };
                                if (hit_page) |page_ptr| {
                                    const off: usize = start_addr & 0xfff;
                                    const nbytes: usize = @as(u16, @truncate(d.imm));
                                    if (comptime @import("builtin").cpu.arch.endian() == .little) {
                                        const s_bytes: *[256]u8 = @ptrCast(&self.vfp.s);
                                        @memcpy(s_bytes[@as(usize, d.rd) * 4 ..][0..nbytes], page_ptr[off..][0..nbytes]);
                                    } else {
                                        var p = off;
                                        for (self.vfp.s[d.rd..][0 .. nbytes / 4]) |*s_reg| {
                                            s_reg.* = std.mem.readInt(u32, page_ptr[p..][0..4], .little);
                                            p += 4;
                                        }
                                    }
                                    const wb_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 48))));
                                    if (wb_off != 0) self.r[d.rn] = base_val +% @as(u32, @bitCast(wb_off));
                                } else {
                                    self.executeVfp(bus, pc, inst, d.rm != 0);
                                    priv = @intFromBool(self.isPrivileged());
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, d.rm != 0);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vstm_al => {
                            if (self.vfpReady(priv)) {
                                const base_val = self.r[d.rn];
                                const start_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 32))));
                                const start_addr = base_val +% @as(u32, @bitCast(start_off));
                                const last_off: u32 = @as(u16, @truncate(d.imm >> 16));
                                const last_addr = start_addr +% last_off;
                                const hit_page: ?[*]u8 = if ((start_addr & ~@as(u32, 0xffc)) == data_w_vbase[bank] and
                                    (last_addr & ~@as(u32, 0xffc)) == data_w_vbase[bank])
                                    data_w_page_ptr[bank]
                                else blk: {
                                    const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                                    if ((start_addr & ~@as(u32, 0xffc)) == slot.w_vbase and
                                        (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                                    {
                                        data_w_vbase[bank] = slot.w_vbase;
                                        data_w_page_ptr[bank] = bus.ram.ptr + slot.pbase;
                                        break :blk data_w_page_ptr[bank];
                                    }
                                    break :blk null;
                                };
                                if (hit_page) |page_ptr| {
                                    const off: usize = start_addr & 0xfff;
                                    const nbytes: usize = @as(u16, @truncate(d.imm));
                                    if (comptime @import("builtin").cpu.arch.endian() == .little) {
                                        const s_bytes: *const [256]u8 = @ptrCast(&self.vfp.s);
                                        @memcpy(page_ptr[off..][0..nbytes], s_bytes[@as(usize, d.rd) * 4 ..][0..nbytes]);
                                    } else {
                                        var p = off;
                                        for (self.vfp.s[d.rd..][0 .. nbytes / 4]) |s_reg| {
                                            std.mem.writeInt(u32, page_ptr[p..][0..4], s_reg, .little);
                                            p += 4;
                                        }
                                    }
                                    const wb_off: i32 = @as(i16, @bitCast(@as(u16, @truncate(d.imm >> 48))));
                                    if (wb_off != 0) self.r[d.rn] = base_val +% @as(u32, @bitCast(wb_off));
                                } else {
                                    self.executeVfp(bus, pc, inst, d.rm != 0);
                                    priv = @intFromBool(self.isPrivileged());
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                }
                            } else {
                                self.executeVfp(bus, pc, inst, d.rm != 0);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                        .vfp_ls_multi_al => {
                            self.executeVfp(bus, pc, inst, d.rm != 0);
                            priv = @intFromBool(self.isPrivileged());
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .unconditional => {
                            self.executeUnconditional(bus, pc, inst);
                            if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            code_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        },
                        .jit_trace => {
                            const max_jit_first: usize = (batch_end - executed) + 1;
                            if (max_jit_first >= d.rd) {
                                var cur_d = d;
                                var cur_entry_pc = pc;
                                var chain_count: u8 = 0;
                                while (true) {
                                    const max_jit: usize = (batch_end - executed) + 1;
                                    self.r[15] = code_vbase;
                                    const fn_ptr: jit_mod.JitFn = @ptrFromInt(@as(usize, @truncate(cur_d.imm)));
                                    const tlb_ptr = &self.mmu.soft_tlb32[priv][0];
                                    const ran = fn_ptr(self, bus, bus.ram.ptr, tlb_ptr, max_jit, bus.ram.ptr);
                                    executed += ran - 1;
                                    const new_priv: u1 = @intFromBool(self.isPrivileged());
                                    if (new_priv != priv or self.isThumb() or self.mmu.halted_wfi or self.yield_slice) {
                                        priv = new_priv;
                                        code_vbase = 0xffff_ffff;
                                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                        break;
                                    }
                                    const next_pc = self.r[15];
                                    if ((next_pc & ~@as(u32, 0xffc)) != code_vbase) {
                                        if ((next_pc & 3) != 0) {
                                            code_vbase = 0xffff_ffff;
                                            break;
                                        }
                                        const islot = self.mmu.soft_tlb32[priv][(next_pc >> 12) & Mmu.soft_tlb_mask];
                                        if ((next_pc & 0xffff_f000) == islot.x_vbase) {
                                            code_vbase = islot.x_vbase;
                                            code_pbase = islot.pbase;
                                            code_page_ptr = bus.ram.ptr + code_pbase;
                                            code_page_idx = icachePageIdx(code_pbase);
                                            code_icache_ptr = self.prepareIcachePage(code_page_idx, code_pbase);
                                        } else {
                                            code_vbase = 0xffff_ffff;
                                            break;
                                        }
                                    }
                                    if (chain_count >= 16 or next_pc == cur_entry_pc or executed >= batch_end) break;
                                    const next_d = code_icache_ptr[(next_pc >> 2) & 0x3ff];
                                    if (next_d.op == @backingInt(ArmOp.jit_trace) and (batch_end - executed) >= next_d.rd) {
                                        executed += 1;
                                        cur_d = next_d;
                                        cur_entry_pc = next_pc;
                                        chain_count += 1;
                                        continue;
                                    }
                                    break;
                                }
                            } else if (batch_end < max_steps and (max_steps - executed) + 1 >= d.rd) {
                                self.r[15] = pc;
                                executed -= 1;
                                if (self.checkInterrupts(bus)) {
                                    priv = @intFromBool(self.isPrivileged());
                                    code_vbase = 0xffff_ffff;
                                    data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                    data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                }
                                break;
                            } else {
                                self.executeArm(bus, pc, inst);
                                if (self.mmu.halted_wfi or self.yield_slice) break :step_loop;
                                _ = self.checkInterrupts(bus);
                                priv = @intFromBool(self.isPrivileged());
                                code_vbase = 0xffff_ffff;
                                data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                                data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            }
                        },
                    }
                }
            }
            return executed;
        }

        /// Runs instructions one at a time through the generic interpreter while `CPSR.E` is set.
        noinline fn runBigEndianSteps(self: *Self, bus: *Bus, max_steps: usize) usize {
            var executed: usize = 0;
            defer {
                self.cycles +%= executed;
                self.mmu.pmccntr +%= @truncate(executed);
            }
            while (executed < max_steps and (self.cpsr & PsrFlags.E) != 0) {
                self.stepOne(bus);
                executed += 1;
                _ = self.checkInterrupts(bus);
                if (self.mmu.halted_wfi) break;
            }
            self.yield_slice = false;
            return executed;
        }

        pub inline fn stepOne(self: *Self, bus: *Bus) void {
            if (self.is_aarch64) {
                aarch64_mod.Aarch64Exec(Self, Bus).step64(self, bus);
                return;
            }
            if (self.isThumb()) {
                const pc = self.r[15] & ~@as(u32, 1);
                const inst16 = self.fetch16(bus, pc) catch {
                    self.enterException(.abt, 0x0c, pc +% 4, false);
                    return;
                };
                self.r[15] = pc +% 2;
                if (self.mmu.is_cortex_a53 and (needsThumb2(inst16) or (self.cpsr & it_mask) != 0)) {
                    _ = self.executeThumb2(bus, pc, inst16);
                    return;
                }
                var data_r_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
                var data_w_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
                var data_r_page_ptr: [2][*]const u8 = .{ bus.ram.ptr, bus.ram.ptr };
                var data_w_page_ptr: [2][*]u8 = .{ bus.ram.ptr, bus.ram.ptr };
                const thumb_priv = @intFromBool(self.isPrivileged());
                if ((self.cpsr & PsrFlags.E) != 0) {
                    _ = self.executeThumb(bus, pc, inst16, thumb_priv, 0xffff_ffff, 0, &data_r_vbase, &data_w_vbase, &data_r_page_ptr, &data_w_page_ptr, true);
                } else {
                    _ = self.executeThumb(bus, pc, inst16, thumb_priv, 0xffff_ffff, 0, &data_r_vbase, &data_w_vbase, &data_r_page_ptr, &data_w_page_ptr, false);
                }
                return;
            }

            const pc = self.r[15] & ~@as(u32, 3);
            const inst = self.fetch32(bus, pc) catch {
                self.enterException(.abt, 0x0c, pc +% 4, false);
                return;
            };
            self.r[15] = pc +% 4;
            self.last_inst = inst;
            self.executeArm(bus, pc, inst);
        }

        inline fn spinRegsHash(self: *const Self) u64 {
            var h: u64 = 0xcbf2_9ce4_8422_2325;
            for (self.r[0..15]) |v| h = (h ^ v) *% 0x0000_0100_0000_01b3;
            return h;
        }

        /// Starts watching `pc` as a possible spin-wait.
        inline fn noteSpinCandidate(self: *Self, pc: u32) void {
            self.last_dmb_pc = pc;
            self.spin_regs = self.spinRegsHash();
        }

        /// The spin-wait at `last_dmb_pc` ran again: true if no register changed since last time.
        inline fn spinRepeated(self: *Self) bool {
            const h = self.spinRegsHash();
            if (h == self.spin_regs) return true;
            self.spin_regs = h;
            return false;
        }

        inline fn getReg(self: *const Self, idx: u4, inst_pc: u32) u32 {
            return if (idx == 15) (inst_pc +% 8) else self.r[idx];
        }

        inline fn setPcWithInterworking(self: *Self, target: u32) void {
            if ((target & 1) != 0) {
                self.cpsr |= PsrFlags.T;
                self.r[15] = target & ~@as(u32, 1);
            } else {
                self.cpsr &= ~PsrFlags.T;
                self.r[15] = target & ~@as(u32, 3);
            }
        }

        /// Brings this core out of the spin it resets into, at the address the boot core handed it
        /// through the mailbox or the spin table. The firmware's own stub branches there with `BX`,
        /// so the address's low bit chooses the instruction set the core starts in: a Thumb-2
        /// kernel's `secondary_startup` is Thumb like the rest of it, and says so with an odd one.
        pub fn releaseFromSpin(self: *Self, addr: u32) void {
            if (self.is_aarch64) {
                self.r[15] = addr;
            } else {
                self.setPcWithInterworking(addr);
            }
        }

        noinline fn exceptionReturn(self: *Self, new_pc: u32) void {
            const spsr = self.getSpsr();
            self.setCpsr(spsr);
            if ((self.cpsr & PsrFlags.T) != 0) {
                self.r[15] = new_pc & ~@as(u32, 1);
            } else {
                self.r[15] = new_pc & ~@as(u32, 3);
            }
        }

        pub fn executeArm(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            const cond: u4 = @truncate(inst >> 28);
            if (cond == 0xf) {
                self.executeUnconditional(bus, inst_pc, inst);
                return;
            }
            if (!dec.checkCond(cond, self.cpsr)) return;

            const top3: u3 = @truncate((inst >> 25) & 7);
            switch (top3) {
                0b000 => self.executeGroup000(bus, inst_pc, inst),
                0b001 => self.executeGroup001(inst_pc, inst),
                0b010 => self.executeLoadStoreWordByte(bus, inst_pc, inst, false),
                0b011 => {
                    if ((inst & (1 << 4)) != 0) {
                        self.executeMediaGroup(inst_pc, inst);
                    } else {
                        self.executeLoadStoreWordByte(bus, inst_pc, inst, true);
                    }
                },
                0b100 => self.executeLoadStoreMultiple(bus, inst_pc, inst),
                0b101 => {
                    // B / BL
                    const link = (inst & (1 << 24)) != 0;
                    const imm24: i24 = @bitCast(@as(u24, @truncate(inst)));
                    const shift_imm: i32 = @as(i32, imm24) << 2;
                    const offset: u32 = @bitCast(shift_imm);
                    const target_pc = (inst_pc +% 8) +% offset;
                    const priv: u1 = @intFromBool(self.isPrivileged());
                    if (link) {
                        self.r[14] = inst_pc +% 4;
                        if (self.last_dmb_pc == inst_pc) {
                            if (self.spinRepeated()) self.yield_slice = true;
                        } else {
                            const tslot = self.mmu.soft_tlb32[priv][(target_pc >> 12) & Mmu.soft_tlb_mask];
                            if ((target_pc & 0xffff_f000) == tslot.x_vbase) {
                                const target_paddr = tslot.pbase | (target_pc & 0xfff);
                                const target_inst = std.mem.readInt(u32, bus.ram[target_paddr..][0..4], .little);
                                if (target_inst == 0xe12fff1e) {
                                    self.noteSpinCandidate(inst_pc);
                                }
                            }
                        }
                    } else if (shift_imm >= -28 and shift_imm < 0) {
                        if (self.last_dmb_pc == inst_pc) {
                            if (self.spinRepeated()) self.yield_slice = true;
                        } else {
                            const islot = self.mmu.soft_tlb32[priv][(inst_pc >> 12) & Mmu.soft_tlb_mask];
                            if ((inst_pc & 0xfff) < 0xffc and (inst_pc & 0xffff_f000) == islot.x_vbase) {
                                const next_paddr = islot.pbase | ((inst_pc +% 4) & 0xfff);
                                const next_inst = std.mem.readInt(u32, bus.ram[next_paddr..][0..4], .little);
                                if ((next_inst & 0x0fff_ffe0) == 0x057f_f040) {
                                    self.noteSpinCandidate(inst_pc);
                                }
                            }
                        }
                    }
                    self.r[15] = target_pc;
                },
                0b110, 0b111 => self.executeCoprocOrSvc(bus, inst_pc, inst),
            }
        }

        noinline fn executeUnconditional(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            // 1. BLX (immediate): 1111 101H imm24
            if ((inst & 0x0e00_0000) == 0x0a00_0000) {
                const h: u32 = (inst >> 23) & 2;
                const imm24: i24 = @bitCast(@as(u24, @truncate(inst)));
                const offset: u32 = @as(u32, @bitCast(@as(i32, imm24) << 2)) | h;
                self.r[14] = inst_pc +% 4;
                self.cpsr |= PsrFlags.T;
                self.r[15] = (inst_pc +% 8) +% offset;
                return;
            }

            // 2. CPS (Change Processor State) / SETEND: 1111 0001 0000 ...
            if ((inst & 0x0ff0_0000) == 0x0100_0000) {
                if ((inst & 0x0001_0020) == 0x0000_0000) {
                    // CPS
                    if (!self.isPrivileged()) return;
                    const imod: u2 = @truncate((inst >> 18) & 3);
                    const mmod = ((inst >> 17) & 1) != 0;
                    if (imod == 0b10) {
                        // CPSIE (enable -> clear mask bits)
                        if ((inst & (1 << 8)) != 0) self.cpsr &= ~PsrFlags.A;
                        if ((inst & (1 << 7)) != 0) self.cpsr &= ~PsrFlags.I;
                        if ((inst & (1 << 6)) != 0) self.cpsr &= ~PsrFlags.F;
                    } else if (imod == 0b11) {
                        // CPSID (disable -> set mask bits)
                        if ((inst & (1 << 8)) != 0) self.cpsr |= PsrFlags.A;
                        if ((inst & (1 << 7)) != 0) self.cpsr |= PsrFlags.I;
                        if ((inst & (1 << 6)) != 0) self.cpsr |= PsrFlags.F;
                    }
                    if (mmod) {
                        const new_mode: u5 = @truncate(inst & 0x1f);
                        self.switchMode(new_mode);
                    }
                } else if ((inst & 0x000f_fdff) == 0x0001_0000) {
                    // SETEND: data accesses become big-endian (E = 1) or little-endian (E = 0)
                    self.setDataEndianness((inst & (1 << 9)) != 0);
                }
                return;
            }

            // 3. CLREX / DSB / DMB / ISB / PLD (`0xf57f_f01f` and `0xf550_f000`)
            if ((inst & 0x0f00_0000) == 0x0500_0000 or (inst & 0x0f00_0000) == 0x0700_0000) {
                if ((inst & 0x0fff_fff0) == 0x057f_f010) {
                    // CLREX
                    self.excl_valid = false;
                } else if ((inst & 0x0fff_ffe0) == 0x057f_f040) {
                    self.memoryBarrier(bus, (inst & 0x10) == 0);
                    // DSB / DMB: yield slice if repeated at the same PC, with the same registers, within the current slice
                    if (self.last_dmb_pc == inst_pc and self.spinRepeated()) {
                        if (atomic_ram.onSpinWait(bus, self.mmu.core_id, &self.mmu, &self.spin_wait_count)) {
                            self.yield_slice = true;
                        }
                    } else {
                        self.noteSpinCandidate(inst_pc);
                        atomic_ram.signalEvent(bus);
                    }
                } else if ((inst & 0x0fff_fff0) == 0x057f_f060) {
                    self.invalidateIcache();
                }
                // PLD / PLI / DMB / DSB / ISB are memory/cache hints
                return;
            }

            // 4. SRS (Store Return State) and RFE (Return From Exception)
            if ((inst & 0x0e50_0000) == 0x0840_0000) {
                // SRS: stores {LR, SPSR} of current mode into stack of target mode `inst & 0x1f`
                if (!self.isPrivileged()) return;
                const p = ((inst >> 24) & 1) != 0;
                const u = ((inst >> 23) & 1) != 0;
                const w = ((inst >> 21) & 1) != 0;
                const target_mode: u5 = @truncate(inst & 0x1f);
                const t_idx = bankIndex(target_mode);
                const cur_idx = bankIndex(@truncate(self.cpsr & 0x1f));
                const base_sp = if (t_idx == cur_idx) self.r[13] else self.bank_r13[t_idx];
                const start_addr = switch (@as(u2, (@as(u2, @intFromBool(p)) << 1) | @intFromBool(u))) {
                    0b00 => base_sp -% 4, // DA
                    0b01 => base_sp, // IA
                    0b10 => base_sp -% 8, // DB
                    0b11 => base_sp +% 4, // IB
                };
                const lr_val = self.r[14];
                const spsr_val = self.getSpsr();
                self.write32(bus, start_addr, lr_val) catch {
                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                    return;
                };
                self.write32(bus, start_addr +% 4, spsr_val) catch {
                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                    return;
                };
                if (w) {
                    const new_sp = if (u) (base_sp +% 8) else (base_sp -% 8);
                    if (t_idx == cur_idx) self.r[13] = new_sp else self.bank_r13[t_idx] = new_sp;
                }
                return;
            }

            if ((inst & 0x0e50_0000) == 0x0810_0000) {
                // RFE: loads {PC, CPSR} from [Rn]
                if (!self.isPrivileged()) return;
                const p = ((inst >> 24) & 1) != 0;
                const u = ((inst >> 23) & 1) != 0;
                const w = ((inst >> 21) & 1) != 0;
                const rn: u4 = @truncate((inst >> 16) & 0xf);
                const base_val = self.r[rn];
                const start_addr = switch (@as(u2, (@as(u2, @intFromBool(p)) << 1) | @intFromBool(u))) {
                    0b00 => base_val -% 4, // DA
                    0b01 => base_val, // IA
                    0b10 => base_val -% 8, // DB
                    0b11 => base_val +% 4, // IB
                };
                const new_pc = self.read32(bus, start_addr) catch {
                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                    return;
                };
                const new_cpsr = self.read32(bus, start_addr +% 4) catch {
                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                    return;
                };
                if (w) {
                    self.r[rn] = if (u) (base_val +% 8) else (base_val -% 8);
                }
                self.setCpsr(new_cpsr);
                if ((self.cpsr & PsrFlags.T) != 0) {
                    self.r[15] = new_pc & ~@as(u32, 1);
                } else {
                    self.r[15] = new_pc & ~@as(u32, 3);
                }
                return;
            }

            // 5. PLI (immediate and register) is a hint
            if ((inst & 0x0d70_0000) == 0x0450_0000) return;

            // Armv8's floating point instructions with no condition: VSEL, VMAXNM, VMINNM,
            // VRINT{A,N,P,M}, VCVT{A,N,P,M} (`1111 1110 ... 101x ...0 ....`)
            if (self.mmu.is_cortex_a53 and (inst & 0x0f00_0e10) == 0x0e00_0a00) {
                if (!self.vfpReady(@intFromBool(self.isPrivileged())) or !vfp_mod.executeArmv8(&self.vfp, inst, self.cpsr)) {
                    self.undefinedAt(inst_pc);
                }
                return;
            }

            // 6. Advanced SIMD data processing (`1111 001U`) and element/structure load/store (`1111 0100 xxx0`)
            if ((inst & 0x0e00_0000) == 0x0200_0000 or (inst & 0x0f10_0000) == 0x0400_0000) {
                self.executeAdvancedSimd(bus, inst_pc, inst);
                return;
            }

            self.undefinedAt(inst_pc);
        }

        /// Whether Advanced SIMD instructions may execute: only the Cortex-A53 has them, and they
        /// need CP10 access, `FPEXC.EN` and `CPACR.ASEDIS` clear.
        fn advancedSimdEnabled(self: *const Self) bool {
            if (!self.mmu.is_cortex_a53) return false;
            const cp10_acc: u2 = @truncate((self.mmu.cpacr >> 20) & 3);
            if (cp10_acc == 0b00 or (cp10_acc == 0b01 and !self.isPrivileged())) return false;
            if ((self.mmu.cpacr & (1 << 31)) != 0) return false;
            return self.vfp.isEnabled();
        }

        pub inline fn bigEndianData(self: *const Self) bool {
            return (self.cpsr & PsrFlags.E) != 0;
        }

        noinline fn executeAdvancedSimd(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            if (!self.advancedSimdEnabled()) {
                self.undefinedAt(inst_pc);
                return;
            }
            if ((inst & 0x0e00_0000) == 0x0200_0000) {
                if (!neon.executeDataProcessing(&self.vfp, inst)) self.undefinedAt(inst_pc);
                return;
            }
            var fault_addr: u32 = 0;
            neon.executeLoadStore(self, bus, inst, &fault_addr) catch |err| switch (err) {
                error.Undefined => self.enterException(.und, 0x04, inst_pc +% 4, false),
                error.Abort => self.enterException(.abt, 0x10, inst_pc +% 8, false),
                error.Alignment => {
                    const access: mmu_mod.AccessKind = if ((inst & (1 << 21)) != 0) .read else .write;
                    self.mmu.recordFault(fault_addr, access, if (self.mmu.isLpae()) 0b100001 else 0b000001, 0);
                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                },
            };
        }

        pub noinline fn executeGroup000(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            const bit4 = (inst & (1 << 4)) != 0;
            const bit7 = (inst & (1 << 7)) != 0;

            if (bit4 and bit7) {
                // Multiplies, Synchronization primitives, and Extra Load/Store (`LDRH`/`STRH`/`LDRSB`/`LDRSH`/`LDRD`/`STRD`)
                self.executeMultipliesAndExtraLoadStore(bus, inst_pc, inst);
                return;
            }

            const op: u4 = @truncate((inst >> 21) & 0xf);
            const s = (inst & (1 << 20)) != 0;

            // Miscellaneous instructions (`op` in `0b1000..0b1011` and `s == false`)
            if ((op & 0b1100) == 0b1000 and !s) {
                self.executeMisc000(inst_pc, inst);
                return;
            }

            // Standard Data Processing (register or register-shifted register)
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            const rm: u4 = @truncate(inst & 0xf);
            const shift_type: u2 = @truncate((inst >> 5) & 3);
            const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);

            const shift_res: dec.ShiftResult = if (!bit4) blk: {
                const shift_imm: u5 = @truncate((inst >> 7) & 0x1f);
                const rm_val = self.getReg(rm, inst_pc);
                break :blk dec.barrelShiftImm(rm_val, shift_type, shift_imm, carry_in);
            } else blk: {
                const rs: u4 = @truncate((inst >> 8) & 0xf);
                const rs_byte: u8 = @truncate(self.r[rs]);
                // Note: when shift is specified by register, reading PC (Rm or Rn == 15) gives inst_pc + 12
                const rm_val = if (rm == 15) (inst_pc +% 12) else self.r[rm];
                break :blk dec.barrelShiftReg(rm_val, shift_type, rs_byte, carry_in);
            };

            const rn_val = if (rn == 15) (if (bit4) inst_pc +% 12 else inst_pc +% 8) else self.r[rn];
            self.applyDataProc(op, s, rd, rn_val, shift_res.val, shift_res.carry);
        }

        pub noinline fn executeGroup001(self: *Self, inst_pc: u32, inst: u32) void {
            const op: u4 = @truncate((inst >> 21) & 0xf);
            const s = (inst & (1 << 20)) != 0;

            // Check for MSR (immediate) / Hints / MOVW / MOVT (`op` in `0b1000..0b1011` and `s == false`)
            if ((op & 0b1100) == 0b1000 and !s) {
                if (op == 0b1000 or op == 0b1010) {
                    // MOVW (op=1000) / MOVT (op=1010)
                    const rd: u4 = @truncate((inst >> 12) & 0xf);
                    const imm16: u32 = (((inst >> 16) & 0xf) << 12) | (inst & 0xfff);
                    if (op == 0b1000) {
                        self.r[rd] = imm16;
                    } else {
                        self.r[rd] = (self.r[rd] & 0x0000_ffff) | (imm16 << 16);
                    }
                    return;
                }
                const mask: u4 = @truncate((inst >> 16) & 0xf);
                if (op == 0b1001 and mask == 0) {
                    // Architecture hints: NOP (0), YIELD (1), WFE (2), WFI (3), SEV (4)
                    const hint = inst & 0xff;
                    if (hint == 3) {
                        self.mmu.halted_wfi = true;
                    } else if (hint == 1 or hint == 2) {
                        self.yield_slice = true;
                    }
                    return;
                }
                // MSR (immediate)
                const imm8: u32 = inst & 0xff;
                const rot: u5 = @as(u5, @truncate((inst >> 8) & 0xf)) * 2;
                const imm32 = std.math.rotr(u32, imm8, rot);
                const write_spsr = (op == 0b1011);
                self.writePsrByMask(write_spsr, mask, imm32);
                return;
            }

            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            const imm8: u32 = inst & 0xff;
            const rot: u5 = @as(u5, @truncate((inst >> 8) & 0xf)) * 2;
            const imm32 = std.math.rotr(u32, imm8, rot);
            const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
            const shifter_carry: u1 = if (rot == 0) carry_in else @truncate(imm32 >> 31);

            const rn_val = self.getReg(rn, inst_pc);
            self.applyDataProc(op, s, rd, rn_val, imm32, shifter_carry);
        }

        inline fn applyDataProc(self: *Self, op: u4, s: bool, rd: u4, rn_val: u32, op2_val: u32, shifter_carry: u1) void {
            const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
            var res: u32 = 0;
            var write_rd = true;
            var new_n: u1 = @truncate((self.cpsr >> 31) & 1);
            var new_z: u1 = @truncate((self.cpsr >> 30) & 1);
            var new_c: u1 = carry_in;
            var new_v: u1 = @truncate((self.cpsr >> 28) & 1);

            switch (op) {
                0x0 => { // AND
                    res = rn_val & op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
                0x1 => { // EOR
                    res = rn_val ^ op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
                0x2 => { // SUB
                    const sub = dec.addWithCarry(rn_val, ~op2_val, 1);
                    res = sub.val;
                    new_n = sub.n;
                    new_z = sub.z;
                    new_c = sub.c;
                    new_v = sub.v;
                },
                0x3 => { // RSB
                    const rsb = dec.addWithCarry(op2_val, ~rn_val, 1);
                    res = rsb.val;
                    new_n = rsb.n;
                    new_z = rsb.z;
                    new_c = rsb.c;
                    new_v = rsb.v;
                },
                0x4 => { // ADD
                    const add = dec.addWithCarry(rn_val, op2_val, 0);
                    res = add.val;
                    new_n = add.n;
                    new_z = add.z;
                    new_c = add.c;
                    new_v = add.v;
                },
                0x5 => { // ADC
                    const adc = dec.addWithCarry(rn_val, op2_val, carry_in);
                    res = adc.val;
                    new_n = adc.n;
                    new_z = adc.z;
                    new_c = adc.c;
                    new_v = adc.v;
                },
                0x6 => { // SBC
                    const sbc = dec.addWithCarry(rn_val, ~op2_val, carry_in);
                    res = sbc.val;
                    new_n = sbc.n;
                    new_z = sbc.z;
                    new_c = sbc.c;
                    new_v = sbc.v;
                },
                0x7 => { // RSC
                    const rsc = dec.addWithCarry(op2_val, ~rn_val, carry_in);
                    res = rsc.val;
                    new_n = rsc.n;
                    new_z = rsc.z;
                    new_c = rsc.c;
                    new_v = rsc.v;
                },
                0x8 => { // TST
                    res = rn_val & op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                    write_rd = false;
                },
                0x9 => { // TEQ
                    res = rn_val ^ op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                    write_rd = false;
                },
                0xa => { // CMP
                    const cmp = dec.addWithCarry(rn_val, ~op2_val, 1);
                    new_n = cmp.n;
                    new_z = cmp.z;
                    new_c = cmp.c;
                    new_v = cmp.v;
                    write_rd = false;
                },
                0xb => { // CMN
                    const cmn = dec.addWithCarry(rn_val, op2_val, 0);
                    new_n = cmn.n;
                    new_z = cmn.z;
                    new_c = cmn.c;
                    new_v = cmn.v;
                    write_rd = false;
                },
                0xc => { // ORR
                    res = rn_val | op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
                0xd => { // MOV
                    res = op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
                0xe => { // BIC
                    res = rn_val & ~op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
                0xf => { // MVN
                    res = ~op2_val;
                    new_n = @truncate(res >> 31);
                    new_z = if (res == 0) 1 else 0;
                    new_c = shifter_carry;
                },
            }

            if (s and rd == 15 and write_rd) {
                self.exceptionReturn(res);
                return;
            }

            if (write_rd) {
                if (rd == 15) {
                    // Writing PC here is ALUWritePC, which from ARMv7 on, in ARM state, is an
                    // interworking branch: the result's low bit chooses the instruction set. A
                    // Thumb-2 zImage enters Thumb exactly that way, with `sub pc, pc, #3`, and
                    // lands in ARM reading its own magic numbers as instructions if the bit is
                    // dropped. An ARM1176 is ARMv6 and branches without interworking.
                    if (self.mmu.is_cortex_a53) {
                        self.setPcWithInterworking(res);
                    } else {
                        self.r[15] = res & ~@as(u32, 3);
                    }
                } else {
                    self.r[rd] = res;
                }
            }

            if (s) {
                const nzcv: u32 = (@as(u32, new_n) << 31) |
                    (@as(u32, new_z) << 30) |
                    (@as(u32, new_c) << 29) |
                    (@as(u32, new_v) << 28);
                self.cpsr = (self.cpsr & 0x0fff_ffff) | nzcv;
            }
        }

        noinline fn executeMisc000(self: *Self, inst_pc: u32, inst: u32) void {
            const op2: u4 = @truncate((inst >> 4) & 0xf);
            const op1: u2 = @truncate((inst >> 21) & 3);
            const rd: u4 = @truncate((inst >> 12) & 0xf);
            const rm: u4 = @truncate(inst & 0xf);

            switch (op2) {
                0b0000 => {
                    if ((inst & (1 << 21)) == 0) {
                        // MRS Rd, CPSR / SPSR
                        const read_spsr = (inst & (1 << 22)) != 0;
                        // An SPSR is read whole, being data; CPSR's execution state reads as zero.
                        self.r[rd] = if (read_spsr) self.getSpsr() else (self.cpsr & ~exec_state_mask);
                    } else {
                        // MSR CPSR/SPSR, Rm
                        const write_spsr = (inst & (1 << 22)) != 0;
                        const mask: u4 = @truncate((inst >> 16) & 0xf);
                        self.writePsrByMask(write_spsr, mask, self.r[rm]);
                    }
                },
                0b0001 => {
                    if (op1 == 0b01) {
                        // BX Rm
                        const target = self.r[rm];
                        self.setPcWithInterworking(target);
                    } else if (op1 == 0b11) {
                        // CLZ Rd, Rm
                        self.r[rd] = @clz(self.r[rm]);
                    }
                },
                0b0011 => {
                    if (op1 == 0b01) {
                        // BLX Rm
                        const target = self.r[rm];
                        self.r[14] = inst_pc +% 4;
                        self.setPcWithInterworking(target);
                    }
                },
                0b0100 => {
                    // CRC32{C}{B,H,W} Rd, Rn, Rm (ARMv8 CRC32; sz in bits 22:21, C in bit 9)
                    if (!self.mmu.is_cortex_a53 or op1 == 0b11) {
                        self.undefinedAt(inst_pc);
                        return;
                    }
                    const rn: u4 = @truncate((inst >> 16) & 0xf);
                    self.r[rd] = dec.crc32(self.r[rn], self.r[rm], @as(u4, 1) << op1, (inst & (1 << 9)) != 0);
                },
                0b0101 => {
                    // Saturating add/subtract: QADD (00), QSUB (01), QDADD (10), QDSUB (11)
                    const rn: u4 = @truncate((inst >> 16) & 0xf);
                    const a: i64 = @as(i32, @bitCast(self.r[rm]));
                    var b: i64 = @as(i32, @bitCast(self.r[rn]));
                    if ((op1 & 2) != 0) {
                        b *= 2;
                        if (b > std.math.maxInt(i32)) {
                            b = std.math.maxInt(i32);
                            self.cpsr |= PsrFlags.Q;
                        } else if (b < std.math.minInt(i32)) {
                            b = std.math.minInt(i32);
                            self.cpsr |= PsrFlags.Q;
                        }
                    }
                    var sum: i64 = if ((op1 & 1) != 0) (a - b) else (a + b);
                    if (sum > std.math.maxInt(i32)) {
                        sum = std.math.maxInt(i32);
                        self.cpsr |= PsrFlags.Q;
                    } else if (sum < std.math.minInt(i32)) {
                        sum = std.math.minInt(i32);
                        self.cpsr |= PsrFlags.Q;
                    }
                    self.r[rd] = @bitCast(@as(i32, @intCast(sum)));
                },
                0b0111 => {
                    // BKPT
                    self.enterException(.abt, 0x0c, inst_pc +% 4, false);
                },
                0b1000, 0b1010, 0b1100, 0b1110 => {
                    // Signed 16-bit multiplies: SMLAxy (00), SMLAWy/SMULWy (01), SMLALxy (10), SMULxy (11)
                    const rn_idx: u4 = @truncate((inst >> 12) & 0xf);
                    const rd_idx: u4 = @truncate((inst >> 16) & 0xf);
                    const rs_idx: u4 = @truncate((inst >> 8) & 0xf);
                    const x_top = (inst & (1 << 5)) != 0;
                    const y_top = (inst & (1 << 6)) != 0;
                    const m_val = self.r[rm];
                    const s_val = self.r[rs_idx];
                    const op_m: i32 = @as(i16, @bitCast(@as(u16, @truncate(if (x_top) (m_val >> 16) else m_val))));
                    const op_s: i32 = @as(i16, @bitCast(@as(u16, @truncate(if (y_top) (s_val >> 16) else s_val))));
                    switch (op1) {
                        0b00 => { // SMLAxy
                            const prod: i64 = @as(i64, op_m) * op_s;
                            const acc: i64 = @as(i32, @bitCast(self.r[rn_idx]));
                            const sum = prod + acc;
                            if (sum > std.math.maxInt(i32) or sum < std.math.minInt(i32)) {
                                self.cpsr |= PsrFlags.Q;
                            }
                            self.r[rd_idx] = @truncate(@as(u64, @bitCast(sum)));
                        },
                        0b01 => { // SMLAWy (x_top=false) / SMULWy (x_top=true)
                            const prod: i64 = (@as(i64, @as(i32, @bitCast(m_val))) * op_s) >> 16;
                            if (x_top) {
                                self.r[rd_idx] = @truncate(@as(u64, @bitCast(prod)));
                            } else {
                                const acc: i64 = @as(i32, @bitCast(self.r[rn_idx]));
                                const sum = prod + acc;
                                if (sum > std.math.maxInt(i32) or sum < std.math.minInt(i32)) {
                                    self.cpsr |= PsrFlags.Q;
                                }
                                self.r[rd_idx] = @truncate(@as(u64, @bitCast(sum)));
                            }
                        },
                        0b10 => { // SMLALxy
                            const prod: i64 = @as(i64, op_m) * op_s;
                            const acc_u: u64 = (@as(u64, self.r[rd_idx]) << 32) | self.r[rn_idx];
                            const sum: u64 = @bitCast(@as(i64, @bitCast(acc_u)) +% prod);
                            self.r[rn_idx] = @truncate(sum);
                            self.r[rd_idx] = @truncate(sum >> 32);
                        },
                        0b11 => { // SMULxy
                            const prod: i32 = op_m * op_s;
                            self.r[rd_idx] = @bitCast(prod);
                        },
                    }
                },
                else => {},
            }
        }

        noinline fn writePsrByMask(self: *Self, write_spsr: bool, mask: u4, val: u32) void {
            var byte_mask: u32 = 0;
            if ((mask & 0b1000) != 0) byte_mask |= 0xff00_0000; // f (flags)
            if ((mask & 0b0100) != 0) byte_mask |= 0x00ff_0000; // s (status / GE)
            if (self.isPrivileged() or write_spsr) {
                if ((mask & 0b0010) != 0) byte_mask |= 0x0000_ff00; // x (extension)
                if ((mask & 0b0001) != 0) byte_mask |= 0x0000_00ff; // c (control)
            }
            if (write_spsr) {
                const cur = self.getSpsr();
                self.setSpsr((cur & ~byte_mask) | (val & byte_mask));
            } else {
                const m = byte_mask & ~exec_state_mask;
                self.setCpsr((self.cpsr & ~m) | (val & m));
            }
        }

        noinline fn executeMultipliesAndExtraLoadStore(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            const sh: u2 = @truncate((inst >> 5) & 3);
            if (sh == 0b00) {
                const op: u4 = @truncate((inst >> 20) & 0xf);
                // 1. Synchronization primitives (`op >= 0b1000` when bit 24 == 1)
                if ((inst & (1 << 24)) != 0) {
                    const rn: u4 = @truncate((inst >> 16) & 0xf);
                    const rd: u4 = @truncate((inst >> 12) & 0xf);
                    const rm: u4 = @truncate(inst & 0xf);
                    const vaddr = self.r[rn];

                    switch (op) {
                        0b0000, 0b0100 => {
                            // SWP (0000) / SWPB (0100)
                            if (op == 0b0000) {
                                const old_val = self.read32(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return;
                                };
                                self.write32(bus, vaddr, self.r[rm]) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return;
                                };
                                self.r[rd] = old_val;
                            } else {
                                const old_val = self.read8(bus, vaddr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return;
                                };
                                self.write8(bus, vaddr, @truncate(self.r[rm])) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return;
                                };
                                self.r[rd] = old_val;
                            }
                        },
                        0b1001 => { // LDREX Rd, [Rn]
                            const val = self.read32(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.r[rd] = val;
                            self.excl_valid = true;
                            self.excl_val = val;
                            self.excl_paddr = self.mmu.translate(bus.ram, vaddr, .read, self.isPrivileged()) catch 0;
                        },
                        0b1000 => { // STREX Rd, Rm, [Rn]
                            self.r[rd] = self.storeExclusive(bus, u32, vaddr, self.r[rm], self.isPrivileged()) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        },
                        0b1011 => { // LDREXD Rd, Rd+1, [Rn]
                            const lo = self.read32(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            const hi = self.read32(bus, vaddr +% 4) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.r[rd] = lo;
                            self.r[rd +% 1] = hi;
                            self.excl_valid = true;
                            self.excl_val = @as(u64, lo) | (@as(u64, hi) << 32);
                        },
                        0b1010 => { // STREXD Rd, Rm, Rm+1, [Rn]
                            const val: u64 = @as(u64, self.r[rm]) | (@as(u64, self.r[rm +% 1]) << 32);
                            self.r[rd] = self.storeExclusive(bus, u64, vaddr, val, self.isPrivileged()) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        },
                        0b1101 => { // LDREXB Rd, [Rn]
                            const val = self.read8(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.r[rd] = val;
                            self.excl_valid = true;
                            self.excl_val = val;
                        },
                        0b1100 => { // STREXB Rd, Rm, [Rn]
                            self.r[rd] = self.storeExclusive(bus, u8, vaddr, @truncate(self.r[rm]), self.isPrivileged()) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        },
                        0b1111 => { // LDREXH Rd, [Rn]
                            const val = self.read16(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.r[rd] = val;
                            self.excl_valid = true;
                            self.excl_val = val;
                        },
                        0b1110 => { // STREXH Rd, Rm, [Rn]
                            self.r[rd] = self.storeExclusive(bus, u16, vaddr, @truncate(self.r[rm]), self.isPrivileged()) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        },
                        else => {},
                    }
                    return;
                }

                // 2. Multiplies (`MUL`, `MLA`, `UMAAL`, `UMULL`, `UMLAL`, `SMULL`, `SMLAL`)
                const rd_hi: u4 = @truncate((inst >> 16) & 0xf);
                const rd_lo: u4 = @truncate((inst >> 12) & 0xf);
                const rs: u4 = @truncate((inst >> 8) & 0xf);
                const rm: u4 = @truncate(inst & 0xf);
                const s = (inst & (1 << 20)) != 0;
                const mul_op: u3 = @truncate((inst >> 21) & 7);

                switch (mul_op) {
                    0b000 => { // MUL
                        const res = self.r[rm] *% self.r[rs];
                        self.r[rd_hi] = res;
                        if (s) self.setNZ(res);
                    },
                    0b001 => { // MLA
                        const res = (self.r[rm] *% self.r[rs]) +% self.r[rd_lo];
                        self.r[rd_hi] = res;
                        if (s) self.setNZ(res);
                    },
                    0b010 => { // UMAAL
                        const prod: u64 = @as(u64, self.r[rm]) * @as(u64, self.r[rs]) +
                            @as(u64, self.r[rd_hi]) + @as(u64, self.r[rd_lo]);
                        self.r[rd_lo] = @truncate(prod);
                        self.r[rd_hi] = @truncate(prod >> 32);
                    },
                    0b011 => { // MLS Rd, Rn, Rm, Ra
                        self.r[rd_hi] = self.r[rd_lo] -% (self.r[rm] *% self.r[rs]);
                    },
                    0b100 => { // UMULL
                        const prod: u64 = @as(u64, self.r[rm]) * @as(u64, self.r[rs]);
                        self.r[rd_lo] = @truncate(prod);
                        self.r[rd_hi] = @truncate(prod >> 32);
                        if (s) self.setNZ64(prod);
                    },
                    0b101 => { // UMLAL
                        const acc: u64 = (@as(u64, self.r[rd_hi]) << 32) | self.r[rd_lo];
                        const prod: u64 = (@as(u64, self.r[rm]) * @as(u64, self.r[rs])) +% acc;
                        self.r[rd_lo] = @truncate(prod);
                        self.r[rd_hi] = @truncate(prod >> 32);
                        if (s) self.setNZ64(prod);
                    },
                    0b110 => { // SMULL
                        const a: i64 = @as(i32, @bitCast(self.r[rm]));
                        const b: i64 = @as(i32, @bitCast(self.r[rs]));
                        const prod: u64 = @bitCast(a * b);
                        self.r[rd_lo] = @truncate(prod);
                        self.r[rd_hi] = @truncate(prod >> 32);
                        if (s) self.setNZ64(prod);
                    },
                    0b111 => { // SMLAL
                        const a: i64 = @as(i32, @bitCast(self.r[rm]));
                        const b: i64 = @as(i32, @bitCast(self.r[rs]));
                        const acc: i64 = @bitCast((@as(u64, self.r[rd_hi]) << 32) | self.r[rd_lo]);
                        const prod: u64 = @bitCast((a * b) +% acc);
                        self.r[rd_lo] = @truncate(prod);
                        self.r[rd_hi] = @truncate(prod >> 32);
                        if (s) self.setNZ64(prod);
                    },
                }
                return;
            }

            // 3. Extra Load/Store (`sh` != 0: `STRH`, `LDRH`, `LDRSB`, `LDRSH`, `LDRD`, `STRD`)
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const i_imm = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);

            const offset: u32 = if (i_imm)
                (((inst >> 8) & 0xf) << 4) | (inst & 0xf)
            else
                self.getReg(@truncate(inst & 0xf), inst_pc);

            const base_val = self.getReg(rn, inst_pc);
            const calc_addr = if (u) (base_val +% offset) else (base_val -% offset);
            const vaddr = if (p) calc_addr else base_val;

            switch (sh) {
                0b01 => { // LDRH / STRH
                    if (l) {
                        const val = self.read16(bus, vaddr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                        self.r[rd] = val;
                    } else {
                        const val: u16 = @truncate(self.getReg(rd, inst_pc));
                        self.write16(bus, vaddr, val) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                    }
                },
                0b10 => { // LDRSB (L=1) or LDRD (L=0)
                    if (l) {
                        const val = self.read8(bus, vaddr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                        const sext: i32 = @as(i8, @bitCast(val));
                        self.r[rd] = @bitCast(sext);
                    } else {
                        // LDRD Rd, Rd+1, [Rn, ...]
                        const lo = self.read32(bus, vaddr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        const hi = self.read32(bus, vaddr +% 4) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                        self.r[rd] = lo;
                        self.r[rd +% 1] = hi;
                    }
                },
                0b11 => { // LDRSH (L=1) or STRD (L=0)
                    if (l) {
                        const val = self.read16(bus, vaddr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                        const sext: i32 = @as(i16, @bitCast(val));
                        self.r[rd] = @bitCast(sext);
                    } else {
                        // STRD Rd, Rd+1, [Rn, ...]
                        const lo = self.r[rd];
                        const hi = self.r[rd +% 1];
                        self.write32(bus, vaddr, lo) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        self.write32(bus, vaddr +% 4, hi) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (!p or w) self.r[rn] = calc_addr;
                    }
                },
                0b00 => unreachable,
            }
        }

        noinline fn executeLoadStoreWordByte(self: *Self, bus: *Bus, inst_pc: u32, inst: u32, reg_offset: bool) void {
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const b = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const rd: u4 = @truncate((inst >> 12) & 0xf);

            const offset: u32 = if (!reg_offset)
                inst & 0xfff
            else blk: {
                const rm: u4 = @truncate(inst & 0xf);
                const shift_type: u2 = @truncate((inst >> 5) & 3);
                const shift_imm: u5 = @truncate((inst >> 7) & 0x1f);
                const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                break :blk dec.barrelShiftImm(self.getReg(rm, inst_pc), shift_type, shift_imm, carry_in).val;
            };

            const base_val = self.getReg(rn, inst_pc);
            const calc_addr = if (u) (base_val +% offset) else (base_val -% offset);
            const vaddr = if (p) calc_addr else base_val;

            // Note: When !p and w (LDRT / STRT / LDRBT / STRBT), access uses unprivileged permissions!
            const unpriv_access = (!p and w);
            const saved_cpsr = self.cpsr;
            if (unpriv_access) {
                self.cpsr = (self.cpsr & ~@as(u32, 0x1f)) | @backingInt(Mode.usr);
            }
            // An access that faults puts the mode back before it takes the abort, not after: the
            // abort writes CPSR, and a restore on the way out would undo the whole entry.
            var aborted = false;
            defer if (unpriv_access and !aborted) {
                self.cpsr = saved_cpsr;
            };

            if (l) {
                if (b) {
                    const val = self.read8(bus, vaddr) catch {
                        if (unpriv_access) self.cpsr = saved_cpsr;
                        aborted = true;
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                    if (!p or w) self.r[rn] = calc_addr;
                    self.r[rd] = val;
                } else {
                    const val = self.read32(bus, vaddr) catch {
                        if (unpriv_access) self.cpsr = saved_cpsr;
                        aborted = true;
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                    if (!p or w) self.r[rn] = calc_addr;
                    if (rd == 15) {
                        self.setPcWithInterworking(val);
                    } else {
                        self.r[rd] = val;
                    }
                }
            } else {
                const store_val = if (rd == 15) (inst_pc +% 8) else self.r[rd];
                if (b) {
                    self.write8(bus, vaddr, @truncate(store_val)) catch {
                        if (unpriv_access) self.cpsr = saved_cpsr;
                        aborted = true;
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                } else {
                    self.write32(bus, vaddr, store_val) catch {
                        if (unpriv_access) self.cpsr = saved_cpsr;
                        aborted = true;
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                }
                if (!p or w) self.r[rn] = calc_addr;
            }
        }

        pub noinline fn executeLoadStoreMultiple(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            const p = (inst & (1 << 24)) != 0;
            const u = (inst & (1 << 23)) != 0;
            const s = (inst & (1 << 22)) != 0;
            const w = (inst & (1 << 21)) != 0;
            const l = (inst & (1 << 20)) != 0;
            const rn: u4 = @truncate((inst >> 16) & 0xf);
            const reg_list: u16 = @truncate(inst & 0xffff);

            const count: u32 = @popCount(reg_list);
            const total_bytes = count * 4;
            const base_val = self.r[rn];

            const start_addr = switch (@as(u2, (@as(u2, @intFromBool(p)) << 1) | @intFromBool(u))) {
                0b00 => base_val -% total_bytes +% 4, // DA
                0b01 => base_val, // IA
                0b10 => base_val -% total_bytes, // DB
                0b11 => base_val +% 4, // IB
            };
            const final_base = if (u) (base_val +% total_bytes) else (base_val -% total_bytes);

            const user_bank = s and (!l or (reg_list & (1 << 15)) == 0);
            const priv: u1 = @intFromBool(self.isPrivileged());

            const little_endian = (self.cpsr & PsrFlags.E) == 0;
            if (l) {
                if (!user_bank and count > 0 and little_endian) {
                    const last_addr = start_addr +% total_bytes -% 4;
                    const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                    if ((start_addr & ~@as(u32, 0xffc)) == slot.r_vbase and
                        (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                    {
                        var paddr = slot.pbase | (start_addr & 0xfff);
                        var rem_fast = reg_list & 0x7fff;
                        while (rem_fast != 0) : (rem_fast &= rem_fast - 1) {
                            const i: u4 = @intCast(@ctz(rem_fast));
                            self.r[i] = std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
                            paddr += 4;
                        }
                        if (w and (reg_list & (@as(u16, 1) << rn)) == 0) {
                            self.r[rn] = final_base;
                        }
                        if ((reg_list & (1 << 15)) != 0) {
                            const pc_val = std.mem.readInt(u32, bus.ram[paddr..][0..4], .little);
                            if (s) {
                                self.exceptionReturn(pc_val);
                            } else {
                                self.setPcWithInterworking(pc_val);
                            }
                        }
                        return;
                    }
                }
                var loaded: [16]u32 = undefined;
                var addr = start_addr;
                var rem = reg_list;
                while (rem != 0) : (rem &= rem - 1) {
                    const i: u4 = @intCast(@ctz(rem));
                    loaded[i] = self.read32(bus, addr) catch {
                        // Base Restored Abort Model: Rn and previous registers untouched!
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                    addr +%= 4;
                }
                if (w and (reg_list & (@as(u16, 1) << rn)) == 0) {
                    self.r[rn] = final_base;
                }
                var rem_commit = reg_list & 0x7fff;
                if (user_bank) {
                    while (rem_commit != 0) : (rem_commit &= rem_commit - 1) {
                        const i: u4 = @intCast(@ctz(rem_commit));
                        self.writeUserReg(i, loaded[i]);
                    }
                } else {
                    while (rem_commit != 0) : (rem_commit &= rem_commit - 1) {
                        const i: u4 = @intCast(@ctz(rem_commit));
                        self.r[i] = loaded[i];
                    }
                }
                if ((reg_list & (1 << 15)) != 0) {
                    if (s) {
                        self.exceptionReturn(loaded[15]);
                    } else {
                        self.setPcWithInterworking(loaded[15]);
                    }
                }
            } else {
                if (!user_bank and count > 0 and little_endian) {
                    const last_addr = start_addr +% total_bytes -% 4;
                    const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                    if ((start_addr & ~@as(u32, 0xffc)) == slot.w_vbase and
                        (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                    {
                        var paddr = slot.pbase | (start_addr & 0xfff);
                        var rem_fast = reg_list;
                        while (rem_fast != 0) : (rem_fast &= rem_fast - 1) {
                            const i: u4 = @intCast(@ctz(rem_fast));
                            const val = if (i == 15) (inst_pc +% 8) else self.r[i];
                            std.mem.writeInt(u32, bus.ram[paddr..][0..4], val, .little);
                            paddr += 4;
                        }
                        if (w) {
                            self.r[rn] = final_base;
                        }
                        return;
                    }
                }
                // STM: Pre-validate write translation on first and last address before committing writes
                if (count > 0) {
                    const last_addr = start_addr +% total_bytes -% 4;
                    const slot = self.mmu.soft_tlb32[priv][(start_addr >> 12) & Mmu.soft_tlb_mask];
                    if ((start_addr & ~@as(u32, 0xffc)) != slot.w_vbase or
                        (last_addr & ~@as(u32, 0xffc)) != slot.w_vbase)
                    {
                        _ = self.mmu.translate(bus.ram, start_addr, .write, priv != 0) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        if (total_bytes > 4) {
                            _ = self.mmu.translate(bus.ram, last_addr, .write, priv != 0) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        }
                    }
                }
                var addr = start_addr;
                var rem = reg_list;
                while (rem != 0) : (rem &= rem - 1) {
                    const i: u4 = @intCast(@ctz(rem));
                    const val = if (i == 15)
                        (inst_pc +% 8)
                    else if (user_bank)
                        self.readUserReg(i)
                    else
                        self.r[i];
                    self.write32(bus, addr, val) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return;
                    };
                    addr +%= 4;
                }
                if (w) {
                    self.r[rn] = final_base;
                }
            }
        }

        noinline fn executeMediaGroup(self: *Self, inst_pc: u32, inst: u32) void {
            // Check for architecturally undefined instruction `0xe7f...f.` (used by Linux BUG() / ptrace / kprobes!)
            const op1: u5 = @truncate((inst >> 20) & 0x1f);
            const op2: u3 = @truncate((inst >> 5) & 7);
            if (op1 == 0b11111 and op2 == 0b111) {
                self.undefinedAt(inst_pc);
                return;
            }

            const rn_idx: u4 = @truncate((inst >> 16) & 0xf);
            const rd_idx: u4 = @truncate((inst >> 12) & 0xf);
            const rs_idx: u4 = @truncate((inst >> 8) & 0xf);
            const rm_idx: u4 = @truncate(inst & 0xf);

            // For signed multiplies (`op1[4:3] == 0b10`) and USAD8/USADA8 (`op1 == 0b11000, op2 == 0`),
            // destination register is in bits 19:16 (`rn_idx`), accumulate is in 15:12 (`rd_idx`),
            // multiplier is in 11:8 (`rs_idx`), and multiplicand is in 3:0 (`rm_idx`).
            if ((op1 & 0b11000) == 0b10000 or (op1 == 0b11000 and op2 == 0b000)) {
                const r_rn = self.r[rm_idx];
                const r_rm = self.r[rs_idx];
                if (op1 == 0b10100 and (op2 & 0b100) == 0) {
                    // SMLALD / SMLSLD: RdHi:RdLo += Rn.lo * Rm.lo +/- Rn.hi * Rm.hi (X swaps Rm's halves)
                    const acc: u64 = (@as(u64, self.r[rn_idx]) << 32) | self.r[rd_idx];
                    const res = dec.dualMultiplyAccumulateLong(r_rn, r_rm, acc, (op2 & 1) != 0, (op2 & 0b010) != 0);
                    self.r[rd_idx] = @truncate(res);
                    self.r[rn_idx] = @truncate(res >> 32);
                    return;
                }
                const r_ra = if (rd_idx == 15) 0 else self.r[rd_idx];
                if (dec.executeMedia(inst, r_rn, r_rm, self.r[rn_idx], r_ra, &self.cpsr)) |res| {
                    self.r[rn_idx] = res;
                } else {
                    self.undefinedAt(inst_pc);
                }
                return;
            }

            // For SXTB / UXTB / SXTH / UXTH / SXTB16 / UXTB16, Rn == 15 means 0 (no accumulate)
            const r_rn = if (rn_idx == 15) 0 else self.getReg(rn_idx, inst_pc);
            const r_rm = self.getReg(rm_idx, inst_pc);
            if (dec.executeMedia(inst, r_rn, r_rm, self.r[rd_idx], 0, &self.cpsr)) |res| {
                self.r[rd_idx] = res;
            } else {
                self.undefinedAt(inst_pc);
            }
        }

        noinline fn executeCoprocOrSvc(self: *Self, bus: *Bus, inst_pc: u32, inst: u32) void {
            // 1. SVC / SWI: 1111 (bit 27..24 == 0b1111)
            if ((inst & 0x0f00_0000) == 0x0f00_0000) {
                self.enterException(.svc, 0x08, inst_pc +% 4, false);
                return;
            }

            const cp_num: u4 = @truncate((inst >> 8) & 0xf);

            // 2. CP15 System Control Coprocessor
            if (cp_num == 15) {
                if ((inst & 0x0f00_0010) == 0x0e00_0010) {
                    const opc1: u3 = @truncate((inst >> 21) & 7);
                    const l = (inst & (1 << 20)) != 0;
                    const crn: u4 = @truncate((inst >> 16) & 0xf);
                    const rt: u4 = @truncate((inst >> 12) & 0xf);
                    const crm: u4 = @truncate(inst & 0xf);
                    const opc2: u3 = @truncate((inst >> 5) & 7);

                    // Unprivileged access to CP15 is allowed for:
                    // - TPIDRURW (c13, 0, c0, 2) and TPIDRURO (c13, 0, c0, 3)
                    // - ARMv6/v7 memory/instruction barriers (c7, 0, c10, 4/5 = DSB/DMB; c7, 0, c5, 4/6 = ISB/BPIALL)
                    // - ARMv7 Generic Timer user reads (c14, 0, c0, 0 = CNTFRQ)
                    if (!self.isPrivileged()) {
                        const allowed_c13 = (crn == 13 and crm == 0 and (opc2 == 2 or (opc2 == 3 and l)));
                        const allowed_c7 = (crn == 7 and !l and ((crm == 10 and (opc2 == 4 or opc2 == 5)) or (crm == 5 and (opc2 == 4 or opc2 == 6))));
                        const allowed_c14 = (crn == 14 and l);
                        if (!allowed_c13 and !allowed_c7 and !allowed_c14) {
                            self.undefinedAt(inst_pc);
                            return;
                        }
                    }

                    if (l) {
                        const val = self.mmu.readCp15(opc1, crn, crm, opc2);
                        if (rt == 15) {
                            // MRC with Rt=15 updates CPSR NZCV flags (set Z=1 for cache test-and-clean)
                            self.cpsr = (self.cpsr & 0x0fff_ffff) | PsrFlags.Z;
                        } else {
                            self.r[rt] = val;
                        }
                    } else {
                        self.mmu.writeCp15(opc1, crn, crm, opc2, self.r[rt]);
                        if (crn == 7) {
                            if (crm == 10 and (opc2 == 4 or opc2 == 5)) {
                                self.memoryBarrier(bus, opc2 == 4);
                            } else if (crm == 5 or crm == 1) {
                                self.invalidateIcache();
                            }
                        }
                        if (crn == 14) self.syncCoreTimerLines(bus);
                    }
                    return;
                }
                // MCRR / MRRC p15 (64-bit TTBR0/TTBR1, PAR, CNTPCT/CNTVCT/CVAL, CPUECTLR)
                if ((inst & 0x0fe0_0000) == 0x0c40_0000) {
                    const l = (inst & (1 << 20)) != 0;
                    const rt2: u4 = @truncate((inst >> 16) & 0xf);
                    const rt: u4 = @truncate((inst >> 12) & 0xf);
                    const opc1_64: u4 = @truncate((inst >> 4) & 0xf);
                    const crm: u4 = @truncate(inst & 0xf);
                    if (!self.isPrivileged() and !(crm == 14 and l)) {
                        self.undefinedAt(inst_pc);
                        return;
                    }
                    if (l) {
                        const val64 = self.mmu.readCp15_64(opc1_64, crm);
                        self.r[rt] = @truncate(val64);
                        self.r[rt2] = @truncate(val64 >> 32);
                        if (crm == 14 and (opc1_64 == 0 or opc1_64 == 1)) {
                            if (self.mmu.noteTimerCounterRead()) self.yield_slice = true;
                        }
                    } else {
                        const val64: u64 = (@as(u64, self.r[rt2]) << 32) | self.r[rt];
                        self.mmu.writeCp15_64(opc1_64, crm, val64);
                        if (crm == 14) self.syncCoreTimerLines(bus);
                    }
                    return;
                }
                self.undefinedAt(inst_pc);
                return;
            }

            // 3. CP14 debug unit (MRC / MCR)
            if (cp_num == 14 and (inst & 0x0f00_0010) == 0x0e00_0010) {
                const opc1: u3 = @truncate((inst >> 21) & 7);
                const l = (inst & (1 << 20)) != 0;
                const crn: u4 = @truncate((inst >> 16) & 0xf);
                const rt: u4 = @truncate((inst >> 12) & 0xf);
                const crm: u4 = @truncate(inst & 0xf);
                const opc2: u3 = @truncate((inst >> 5) & 7);
                const v8 = self.mmu.is_cortex_a53;
                const ok = if (v8)
                    self.debug_v8.accessible(opc1, crn, crm, opc2, self.isPrivileged(), l)
                else
                    self.debug.accessible(opc1, crn, crm, opc2, self.isPrivileged(), l);
                if (!ok) {
                    self.undefinedAt(inst_pc);
                    return;
                }
                if (l) {
                    const val = if (v8) self.debug_v8.read(crn, crm, opc2) else self.debug.read(crm, opc2);
                    if (rt == 15) {
                        self.cpsr = (self.cpsr & 0x0fff_ffff) | (val & 0xf000_0000);
                    } else {
                        self.r[rt] = val;
                    }
                } else if (v8) {
                    self.debug_v8.write(crn, crm, opc2, self.r[rt]);
                } else {
                    self.debug.write(crm, opc2, self.r[rt]);
                }
                return;
            }

            // 4. CP10 / CP11 (VFPv2)
            if (cp_num == 10 or cp_num == 11) {
                self.executeVfp(bus, inst_pc, inst, cp_num == 11);
                return;
            }

            // Any other coprocessor traps to Undefined Instruction
            self.undefinedAt(inst_pc);
        }

        inline fn vfpReady(self: *const Self, priv: u1) bool {
            const cp10_acc: u2 = @truncate((self.mmu.cpacr >> 20) & 3);
            return self.vfp.isEnabled() and (cp10_acc >= 2 or (cp10_acc == 1 and priv != 0));
        }

        pub noinline fn executeVfp(self: *Self, bus: *Bus, inst_pc: u32, inst: u32, is_double: bool) void {
            // Check CPACR bits [21:20] for CP10 access permission
            const cp10_acc: u2 = @truncate((self.mmu.cpacr >> 20) & 3);
            if (cp10_acc == 0b00 or (cp10_acc == 0b01 and !self.isPrivileged())) {
                self.undefinedAt(inst_pc);
                return;
            }

            // Check if this is VMRS / VMSR accessing system registers (allowed in privileged mode even when FPEXC.EN == 0)
            if ((inst & 0x0f00_0010) == 0x0e00_0010 and ((inst >> 21) & 7) == 7 and !is_double) {
                const l = (inst & (1 << 20)) != 0;
                const spec_reg: u4 = @truncate((inst >> 16) & 0xf);
                const rt: u4 = @truncate((inst >> 12) & 0xf);
                // Accessing FPSCR (spec_reg == 1) when FPEXC.EN == 0 traps to UND!
                if (!self.vfp.isEnabled() and spec_reg == 1) {
                    self.undefinedAt(inst_pc);
                    return;
                }
                if (!self.isPrivileged() and spec_reg != 1) {
                    self.undefinedAt(inst_pc);
                    return;
                }
                if (l) {
                    const val = self.vfp.readSysReg(spec_reg);
                    if (rt == 15) {
                        // VMRS APSR_nzcv, FPSCR
                        self.cpsr = (self.cpsr & 0x0fff_ffff) | (val & 0xf000_0000);
                    } else {
                        self.r[rt] = val;
                    }
                } else {
                    self.vfp.writeSysReg(spec_reg, self.r[rt]);
                }
                return;
            }

            // All other VFP instructions trap to UND if FPEXC.EN == 0 (Linux lazy VFP restore!)
            if (!self.vfp.isEnabled()) {
                self.undefinedAt(inst_pc);
                return;
            }

            // 1. 64-bit transfers between two ARM core registers and VFP (`VMOV Dm, Rt, Rt2` / `VMOV Sm, Sm1, Rt, Rt2`)
            if ((inst & 0x0fe0_0000) == 0x0c40_0000) {
                const l = (inst & (1 << 20)) != 0;
                const rt2: u4 = @truncate((inst >> 16) & 0xf);
                const rt: u4 = @truncate((inst >> 12) & 0xf);
                if (!is_double) {
                    const sm: u5 = @truncate(((inst & 0xf) << 1) | ((inst >> 5) & 1));
                    if (l) {
                        self.r[rt] = self.vfp.s[sm];
                        if (sm < 31) self.r[rt2] = self.vfp.s[sm + 1];
                    } else {
                        self.vfp.s[sm] = self.r[rt];
                        if (sm < 31) self.vfp.s[sm + 1] = self.r[rt2];
                    }
                } else {
                    const dm: u5 = @truncate((((inst >> 5) & 1) << 4) | (inst & 0xf));
                    if (l) {
                        const val = self.vfp.getDU64(dm);
                        self.r[rt] = @truncate(val);
                        self.r[rt2] = @truncate(val >> 32);
                    } else {
                        const val: u64 = (@as(u64, self.r[rt2]) << 32) | self.r[rt];
                        self.vfp.setDU64(dm, val);
                    }
                }
                return;
            }

            // 2. VFP Load/Store (`VLDR`, `VSTR`, `VLDM`, `VSTM`, `VPUSH`, `VPOP`)
            if ((inst & 0x0e00_0000) == 0x0c00_0000) {
                const p = (inst & (1 << 24)) != 0;
                const u = (inst & (1 << 23)) != 0;
                const d_bit: u5 = @truncate((inst >> 22) & 1);
                const w = (inst & (1 << 21)) != 0;
                const l = (inst & (1 << 20)) != 0;
                const rn: u4 = @truncate((inst >> 16) & 0xf);
                const vd: u5 = @truncate((inst >> 12) & 0xf);
                const imm8: u32 = inst & 0xff;
                const offset_bytes = imm8 * 4;
                const base_val = self.coprocessorBase(rn, inst_pc);

                if (p and !w) {
                    // Single register VLDR / VSTR
                    const vaddr = if (u) (base_val +% offset_bytes) else (base_val -% offset_bytes);
                    if (!is_double) {
                        const sd: u5 = (vd << 1) | d_bit;
                        if (l) {
                            const val = self.read32(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.vfp.s[sd] = val;
                        } else {
                            self.write32(bus, vaddr, self.vfp.s[sd]) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        }
                    } else {
                        const dd: u5 = (d_bit << 4) | vd;
                        if (l) {
                            const lo = self.read32(bus, vaddr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            const hi = self.read32(bus, vaddr +% 4) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.vfp.setDU64(dd, (@as(u64, hi) << 32) | lo);
                        } else {
                            const val = self.vfp.getDU64(dd);
                            self.write32(bus, vaddr, @truncate(val)) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                            self.write32(bus, vaddr +% 4, @truncate(val >> 32)) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return;
                            };
                        }
                    }
                    return;
                }

                // VLDM / VSTM / FLDMX / FSTMX (multiple registers)
                // Note: for FLDMX/FSTMX, imm8 may be odd (extra alignment word); the number of 32-bit float words is `imm8 & ~1` for double!
                const word_count: u32 = @min(@as(u32, 64), if (is_double) (imm8 & ~@as(u32, 1)) else imm8);
                const start_addr = if (u) base_val else (base_val -% offset_bytes);
                const final_base = if (u) (base_val +% offset_bytes) else (base_val -% offset_bytes);
                const first_s: usize = if (is_double) (@as(usize, (d_bit << 4) | vd) * 2) else ((@as(usize, vd) << 1) | d_bit);

                if (l) {
                    var loaded: [64]u32 = undefined;
                    for (0..word_count) |i| {
                        loaded[i] = self.read32(bus, start_addr +% @as(u32, @intCast(i * 4))) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                    }
                    for (0..word_count) |i| {
                        if (first_s + i < 64) self.vfp.s[first_s + i] = loaded[i];
                    }
                    if (w) self.r[rn] = final_base;
                } else {
                    if (word_count > 0) {
                        _ = self.mmu.translate(bus.ram, start_addr, .write, self.isPrivileged()) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                        _ = self.mmu.translate(bus.ram, start_addr +% (word_count - 1) * 4, .write, self.isPrivileged()) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                    }
                    for (0..word_count) |i| {
                        const val = if (first_s + i < 64) self.vfp.s[first_s + i] else 0;
                        self.write32(bus, start_addr +% @as(u32, @intCast(i * 4)), val) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return;
                        };
                    }
                    if (w) self.r[rn] = final_base;
                }
                return;
            }

            // 3. 32-bit transfers between ARM core register and VFP (`VMOV Sn, Rt` / `VMOV Dm[x], Rt`)
            if ((inst & 0x0f00_0010) == 0x0e00_0010) {
                if (is_double and self.mmu.is_cortex_a53) {
                    // 8, 16 and 32-bit scalars and VDUP (Advanced SIMD)
                    if (!neon.executeCoreTransfer(&self.vfp, &self.r, inst)) self.undefinedAt(inst_pc);
                    return;
                }
                const opc1: u3 = @truncate((inst >> 21) & 7);
                const l = (inst & (1 << 20)) != 0;
                const vn: u5 = @truncate((inst >> 16) & 0xf);
                const rt: u4 = @truncate((inst >> 12) & 0xf);
                const n_bit: u5 = @truncate((inst >> 7) & 1);
                if (!is_double and opc1 == 0) {
                    const sn: u5 = (vn << 1) | n_bit;
                    if (l) self.r[rt] = self.vfp.s[sn] else self.vfp.s[sn] = self.r[rt];
                } else if (is_double and (opc1 == 0 or opc1 == 1)) {
                    const d_idx: u5 = (n_bit << 4) | vn;
                    const s_idx: u6 = (@as(u6, d_idx) << 1) | @as(u6, opc1 & 1);
                    if (l) self.r[rt] = self.vfp.s[s_idx] else self.vfp.s[s_idx] = self.r[rt];
                }
                return;
            }

            // 4. VFP Data Processing (`VADD`, `VSUB`, `VMUL`, `VDIV`, `VMLA`, `VCMP`, `VCVT`, etc.)
            if ((inst & 0x0f00_0010) == 0x0e00_0000) {
                self.vfp.executeDataProc(inst);
                return;
            }
        }

        // --- 16-bit Thumb & 32-bit Thumb-2 Pre-Decoded Execution ---

        noinline fn runThumbLoops(
            self: *Self,
            bus: *Bus,
            executed_in: usize,
            max_steps: usize,
            limit: usize,
        ) usize {
            var executed = executed_in;
            var priv: u1 = @intFromBool(self.isPrivileged());
            var thumb_vbase: u32 = 0xffff_ffff;
            var thumb_pbase: u32 = 0;
            var thumb_page_idx: usize = 0;
            var thumb_page_ptr: [*]const u8 = bus.ram.ptr;
            var thumb_icache_ptr: [*]ThumbSlot = self.thumb_icache[0..].ptr;
            var data_r_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
            var data_w_vbase: [2]u32 = .{ 0xffff_ffff, 0xffff_ffff };
            var data_r_page_ptr: [2][*]const u8 = .{ bus.ram.ptr, bus.ram.ptr };
            var data_w_page_ptr: [2][*]u8 = .{ bus.ram.ptr, bus.ram.ptr };

            while (self.isThumb()) {
                if (executed >= max_steps) {
                    if (executed >= limit or (self.cpsr & PsrFlags.I) == 0) break;
                }
                if (atomic_ram.shouldWakeWfi(bus)) {
                    self.yield_slice = true;
                    break;
                }
                if (atomic_ram.busParallel(bus)) {
                    if (bus.smp.serviceTlb(self.mmu.core_id, &self.mmu)) {
                        thumb_vbase = 0xffff_ffff;
                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                    }
                    if (atomic_ram.hasPendingSmpInterrupt(bus, self.mmu.core_id)) {
                        if (self.checkInterrupts(bus)) {
                            priv = @intFromBool(self.isPrivileged());
                            thumb_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        }
                        if (self.mmu.halted_wfi or self.yield_slice or !self.isThumb()) break;
                    }
                    // End a time-budgeted slice at its deadline, but not with IRQs masked (see runSteps64).
                    if ((self.cpsr & PsrFlags.I) == 0 and atomic_ram.sliceExpired(bus)) break;
                }
                const batch_end = if (executed >= max_steps)
                    (executed + 1)
                else if (atomic_ram.busParallel(bus))
                    @min(max_steps, executed + 256)
                else
                    max_steps;

                while (executed < batch_end and self.isThumb()) {
                    const pc = self.r[15] & ~@as(u32, 1);
                    if ((pc & 0xffff_f000) != thumb_vbase) {
                        const islot = self.mmu.soft_tlb32[priv][(pc >> 12) & Mmu.soft_tlb_mask];
                        if ((pc & 0xffff_f000) == islot.x_vbase) {
                            thumb_vbase = islot.x_vbase;
                            thumb_pbase = islot.pbase;
                            thumb_page_ptr = bus.ram.ptr + thumb_pbase;
                            thumb_page_idx = thumbIcachePageIdx(thumb_pbase);
                            thumb_icache_ptr = self.prepareThumbIcachePage(thumb_page_idx, thumb_pbase);
                            continue;
                        }
                        const inst16 = self.fetch16(bus, pc) catch {
                            self.enterException(.abt, 0x0c, pc +% 4, false);
                            priv = 1;
                            thumb_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            executed += 1;
                            continue;
                        };
                        const islot2 = self.mmu.soft_tlb32[priv][(pc >> 12) & Mmu.soft_tlb_mask];
                        if ((pc & 0xffff_f000) == islot2.x_vbase) {
                            thumb_vbase = islot2.x_vbase;
                            thumb_pbase = islot2.pbase;
                            thumb_page_ptr = bus.ram.ptr + thumb_pbase;
                            thumb_page_idx = thumbIcachePageIdx(thumb_pbase);
                            thumb_icache_ptr = self.prepareThumbIcachePage(thumb_page_idx, thumb_pbase);
                            continue;
                        }
                        self.r[15] = pc +% 2;
                        executed += 1;
                        const changed = if (self.mmu.is_cortex_a53 and (needsThumb2(inst16) or (self.cpsr & it_mask) != 0))
                            self.executeThumb2(bus, pc, inst16)
                        else
                            self.executeThumb(bus, pc, inst16, priv, 0xffff_ffff, 0, &data_r_vbase, &data_w_vbase, &data_r_page_ptr, &data_w_page_ptr, false);
                        if (changed) {
                            if (self.mmu.halted_wfi or self.yield_slice) return executed;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            thumb_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        }
                        continue;
                    }
                    const page_hw: usize = (pc >> 1) & 0x7ff;
                    const td = thumb_icache_ptr[page_hw];
                    if ((self.cpsr & it_mask) != 0) {
                        // In an IT block: each instruction's condition, and 16-bit instructions'
                        // flags, are the IT block's
                        self.r[15] = pc +% 2;
                        executed += 1;
                        const hw1 = std.mem.readInt(u16, thumb_page_ptr[page_hw * 2 ..][0..2], .little);
                        if (self.executeThumb2(bus, pc, hw1)) {
                            if (self.mmu.halted_wfi or self.yield_slice) return executed;
                            _ = self.checkInterrupts(bus);
                            priv = @intFromBool(self.isPrivileged());
                            thumb_vbase = 0xffff_ffff;
                            data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                            data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        }
                        continue;
                    }
                    if (td.raw == 0xffff) {
                        self.populateThumbIcacheSlot(thumb_page_idx, thumb_icache_ptr, thumb_page_ptr, page_hw);
                        continue;
                    }
                    self.r[15] = pc +% 2;
                    executed += 1;
                    if (self.executeThumbDecoded(bus, pc, td, &executed, batch_end, priv, thumb_vbase, thumb_pbase, thumb_page_idx, thumb_icache_ptr, thumb_page_ptr, &data_r_vbase, &data_w_vbase, &data_r_page_ptr, &data_w_page_ptr)) {
                        if (self.mmu.halted_wfi or self.yield_slice) return executed;
                        _ = self.checkInterrupts(bus);
                        priv = @intFromBool(self.isPrivileged());
                        thumb_vbase = 0xffff_ffff;
                        data_r_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                        data_w_vbase = .{ 0xffff_ffff, 0xffff_ffff };
                    }
                }
            }
            return executed;
        }

        inline fn executeThumbDecoded(
            self: *Self,
            bus: *Bus,
            inst_pc: u32,
            td: ThumbSlot,
            executed: *usize,
            batch_end: usize,
            priv: u1,
            code_vbase: u32,
            code_pbase: u32,
            thumb_page_idx: usize,
            thumb_icache_ptr: [*]ThumbSlot,
            thumb_page_ptr: [*]const u8,
            data_r_vbase: *[2]u32,
            data_w_vbase: *[2]u32,
            data_r_page_ptr: *[2][*]const u8,
            data_w_page_ptr: *[2][*]u8,
        ) bool {
            switch (td.op) {
                .nop => return false,
                .jit_trace => {
                    const max_jit: usize = (batch_end - executed.*) + 1;
                    if (max_jit >= td.rd) {
                        if (self.jit_buf.trace_cache[td.imm].fn_ptr) |fn_ptr| {
                            self.r[15] = code_vbase;
                            const tlb_ptr = &self.mmu.soft_tlb32[priv][0];
                            const ran = fn_ptr(self, bus, bus.ram.ptr, tlb_ptr, max_jit, bus.ram.ptr);
                            executed.* += ran - 1;
                            return true;
                        }
                    }
                    return self.executeThumb(bus, inst_pc, td.raw, priv, code_vbase, code_pbase, data_r_vbase, data_w_vbase, data_r_page_ptr, data_w_page_ptr, false);
                },
                .lsl_imm => {
                    const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                    const sh = dec.barrelShiftImm(self.r[td.rm], 0b00, @truncate(td.imm), carry_in);
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .lsr_imm => {
                    const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                    const sh = dec.barrelShiftImm(self.r[td.rm], 0b01, @truncate(td.imm), carry_in);
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .asr_imm => {
                    const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                    const sh = dec.barrelShiftImm(self.r[td.rm], 0b10, @truncate(td.imm), carry_in);
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .add_reg3 => {
                    const res = dec.addWithCarry(self.r[td.rn], self.r[td.rm], 0);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .sub_reg3 => {
                    const res = dec.addWithCarry(self.r[td.rn], ~self.r[td.rm], 1);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .add_imm3 => {
                    const res = dec.addWithCarry(self.r[td.rn], td.imm, 0);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .sub_imm3 => {
                    const res = dec.addWithCarry(self.r[td.rn], ~@as(u32, td.imm), 1);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .mov_imm8 => {
                    self.r[td.rd] = td.imm;
                    self.setNZ(td.imm);
                    return false;
                },
                .cmp_imm8 => {
                    self.setNZCV(dec.addWithCarry(self.r[td.rd], ~@as(u32, td.imm), 1));
                    return false;
                },
                .add_imm8 => {
                    const res = dec.addWithCarry(self.r[td.rd], td.imm, 0);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .sub_imm8 => {
                    const res = dec.addWithCarry(self.r[td.rd], ~@as(u32, td.imm), 1);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .alu_and => {
                    self.r[td.rd] &= self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .alu_eor => {
                    self.r[td.rd] ^= self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .alu_lsl => {
                    const sh = dec.barrelShiftReg(self.r[td.rd], 0b00, @truncate(self.r[td.rm]), @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .alu_lsr => {
                    const sh = dec.barrelShiftReg(self.r[td.rd], 0b01, @truncate(self.r[td.rm]), @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .alu_asr => {
                    const sh = dec.barrelShiftReg(self.r[td.rd], 0b10, @truncate(self.r[td.rm]), @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .alu_adc => {
                    const res = dec.addWithCarry(self.r[td.rd], self.r[td.rm], @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .alu_sbc => {
                    const res = dec.addWithCarry(self.r[td.rd], ~self.r[td.rm], @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .alu_ror => {
                    const sh = dec.barrelShiftReg(self.r[td.rd], 0b11, @truncate(self.r[td.rm]), @truncate((self.cpsr >> 29) & 1));
                    self.r[td.rd] = sh.val;
                    self.setNZC(sh.val, sh.carry);
                    return false;
                },
                .alu_tst => {
                    self.setNZ(self.r[td.rd] & self.r[td.rm]);
                    return false;
                },
                .alu_neg => {
                    const res = dec.addWithCarry(0, ~self.r[td.rm], 1);
                    self.r[td.rd] = res.val;
                    self.setNZCV(res);
                    return false;
                },
                .alu_cmp => {
                    self.setNZCV(dec.addWithCarry(self.r[td.rd], ~self.r[td.rm], 1));
                    return false;
                },
                .alu_cmn => {
                    self.setNZCV(dec.addWithCarry(self.r[td.rd], self.r[td.rm], 0));
                    return false;
                },
                .alu_orr => {
                    self.r[td.rd] |= self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .alu_mul => {
                    self.r[td.rd] *%= self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .alu_bic => {
                    self.r[td.rd] &= ~self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .alu_mvn => {
                    self.r[td.rd] = ~self.r[td.rm];
                    self.setNZ(self.r[td.rd]);
                    return false;
                },
                .hi_add => {
                    const rm_val = if (td.rm == 15) (inst_pc +% 4) else self.r[td.rm];
                    const rd_val = if (td.rd == 15) (inst_pc +% 4) else self.r[td.rd];
                    const sum = rd_val +% rm_val;
                    if (td.rd == 15) self.r[15] = sum & ~@as(u32, 1) else self.r[td.rd] = sum;
                    return false;
                },
                .hi_cmp => {
                    const rm_val = if (td.rm == 15) (inst_pc +% 4) else self.r[td.rm];
                    const rd_val = if (td.rd == 15) (inst_pc +% 4) else self.r[td.rd];
                    self.setNZCV(dec.addWithCarry(rd_val, ~rm_val, 1));
                    return false;
                },
                .hi_mov => {
                    const rm_val = if (td.rm == 15) (inst_pc +% 4) else self.r[td.rm];
                    if (td.rd == 15) self.r[15] = rm_val & ~@as(u32, 1) else self.r[td.rd] = rm_val;
                    return false;
                },
                .bx => {
                    const rm_val = if (td.rm == 15) (inst_pc +% 4) else self.r[td.rm];
                    self.setPcWithInterworking(rm_val);
                    return false;
                },
                .blx_reg => {
                    const rm_val = if (td.rm == 15) (inst_pc +% 4) else self.r[td.rm];
                    self.r[14] = (inst_pc +% 2) | 1;
                    self.setPcWithInterworking(rm_val);
                    return false;
                },
                .ldr_lit => {
                    const addr = ((inst_pc +% 4) & ~@as(u32, 3)) +% td.imm;
                    if ((addr & 0xffff_f000) == code_vbase) {
                        self.r[td.rd] = std.mem.readInt(u32, bus.ram[(code_pbase | (addr & 0xffc))..][0..4], .little);
                        return false;
                    }
                    if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & 0xffff_f000) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    self.r[td.rd] = self.read32(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return false;
                },
                .ldr_imm, .ldr_reg => {
                    const addr = if (td.op == .ldr_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & ~@as(u32, 0xffc)) == data_r_vbase[0]) {
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    self.r[td.rd] = self.read32(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return false;
                },
                .str_imm, .str_reg => {
                    const addr = if (td.op == .str_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & ~@as(u32, 0xffc)) == data_w_vbase[0]) {
                        std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[td.rd], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                        data_w_vbase[0] = slot.w_vbase;
                        data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[td.rd], .little);
                        return false;
                    }
                    self.write32(bus, addr, self.r[td.rd]) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return true;
                },
                .ldrb_imm, .ldrb_reg => {
                    const addr = if (td.op == .ldrb_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                        self.r[td.rd] = data_r_page_ptr[0][addr & 0xfff];
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & 0xffff_f000) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        self.r[td.rd] = data_r_page_ptr[0][addr & 0xfff];
                        return false;
                    }
                    self.r[td.rd] = self.read8(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return false;
                },
                .strb_imm, .strb_reg => {
                    const addr = if (td.op == .strb_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & 0xffff_f000) == data_w_vbase[0]) {
                        data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[td.rd]);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & 0xffff_f000) == slot.w_vbase) {
                        data_w_vbase[0] = slot.w_vbase;
                        data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[td.rd]);
                        return false;
                    }
                    self.write8(bus, addr, @truncate(self.r[td.rd])) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return true;
                },
                .ldrh_imm, .ldrh_reg => {
                    const addr = if (td.op == .ldrh_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & ~@as(u32, 0xffe)) == data_r_vbase[0]) {
                        self.r[td.rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        self.r[td.rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                        return false;
                    }
                    self.r[td.rd] = self.read16(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return false;
                },
                .strh_imm, .strh_reg => {
                    const addr = if (td.op == .strh_imm) (self.r[td.rn] +% td.imm) else (self.r[td.rn] +% self.r[td.rm]);
                    if ((addr & ~@as(u32, 0xffe)) == data_w_vbase[0]) {
                        std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[td.rd]), .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                        data_w_vbase[0] = slot.w_vbase;
                        data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[td.rd]), .little);
                        return false;
                    }
                    self.write16(bus, addr, @truncate(self.r[td.rd])) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return true;
                },
                .ldrsb_reg => {
                    const addr = self.r[td.rn] +% self.r[td.rm];
                    if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                        const bval = data_r_page_ptr[0][addr & 0xfff];
                        self.r[td.rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & 0xffff_f000) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        const bval = data_r_page_ptr[0][addr & 0xfff];
                        self.r[td.rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                        return false;
                    }
                    const bval = self.read8(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    self.r[td.rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                    return false;
                },
                .ldrsh_reg => {
                    const addr = self.r[td.rn] +% self.r[td.rm];
                    if ((addr & ~@as(u32, 0xffe)) == data_r_vbase[0]) {
                        const hval = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                        self.r[td.rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                        data_r_vbase[0] = slot.r_vbase;
                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                        const hval = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                        self.r[td.rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                        return false;
                    }
                    const hval = self.read16(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    self.r[td.rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                    return false;
                },
                .ldr_sp => {
                    const addr = self.r[13] +% td.imm;
                    if ((addr & ~@as(u32, 0xffc)) == data_r_vbase[1]) {
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[1][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                        data_r_vbase[1] = slot.r_vbase;
                        data_r_page_ptr[1] = bus.ram.ptr + slot.pbase;
                        self.r[td.rd] = std.mem.readInt(u32, data_r_page_ptr[1][addr & 0xffc ..][0..4], .little);
                        return false;
                    }
                    self.r[td.rd] = self.read32(bus, addr) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return false;
                },
                .str_sp => {
                    const addr = self.r[13] +% td.imm;
                    if ((addr & ~@as(u32, 0xffc)) == data_w_vbase[1]) {
                        std.mem.writeInt(u32, data_w_page_ptr[1][addr & 0xffc ..][0..4], self.r[td.rd], .little);
                        return false;
                    }
                    const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                    if ((addr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                        data_w_vbase[1] = slot.w_vbase;
                        data_w_page_ptr[1] = bus.ram.ptr + slot.pbase;
                        std.mem.writeInt(u32, data_w_page_ptr[1][addr & 0xffc ..][0..4], self.r[td.rd], .little);
                        return false;
                    }
                    self.write32(bus, addr, self.r[td.rd]) catch {
                        self.enterException(.abt, 0x10, inst_pc +% 8, false);
                        return true;
                    };
                    return true;
                },
                .add_pc => {
                    self.r[td.rd] = ((inst_pc +% 4) & ~@as(u32, 3)) +% td.imm;
                    return false;
                },
                .add_sp_rd => {
                    self.r[td.rd] = self.r[13] +% td.imm;
                    return false;
                },
                .add_sp_imm => {
                    self.r[13] +%= td.imm;
                    return false;
                },
                .sub_sp_imm => {
                    self.r[13] -%= td.imm;
                    return false;
                },
                .sxth => {
                    self.r[td.rd] = @bitCast(@as(i32, @as(i16, @bitCast(@as(u16, @truncate(self.r[td.rm]))))));
                    return false;
                },
                .sxtb => {
                    self.r[td.rd] = @bitCast(@as(i32, @as(i8, @bitCast(@as(u8, @truncate(self.r[td.rm]))))));
                    return false;
                },
                .uxth => {
                    self.r[td.rd] = @as(u16, @truncate(self.r[td.rm]));
                    return false;
                },
                .uxtb => {
                    self.r[td.rd] = @as(u8, @truncate(self.r[td.rm]));
                    return false;
                },
                .rev => {
                    self.r[td.rd] = @byteSwap(self.r[td.rm]);
                    return false;
                },
                .rev16 => {
                    const val = self.r[td.rm];
                    self.r[td.rd] = (@as(u32, @byteSwap(@as(u16, @truncate(val >> 16)))) << 16) | @byteSwap(@as(u16, @truncate(val)));
                    return false;
                },
                .revsh => {
                    self.r[td.rd] = @bitCast(@as(i32, @as(i16, @bitCast(@byteSwap(@as(u16, @truncate(self.r[td.rm])))))));
                    return false;
                },
                .b_cond => {
                    if (dec.checkCond(@truncate(td.rd), self.cpsr)) {
                        const off: u32 = @bitCast(@as(i32, @as(i16, @bitCast(td.imm))));
                        const target_pc = (inst_pc +% 4) +% off;
                        self.r[15] = target_pc;
                        self.noteBackwardBranchThumb(code_vbase, thumb_page_idx, thumb_icache_ptr, thumb_page_ptr, inst_pc, target_pc);
                    }
                    return false;
                },
                .b_uncond => {
                    const off: u32 = @bitCast(@as(i32, @as(i16, @bitCast(td.imm))));
                    const target_pc = (inst_pc +% 4) +% off;
                    self.r[15] = target_pc;
                    self.noteBackwardBranchThumb(code_vbase, thumb_page_idx, thumb_icache_ptr, thumb_page_ptr, inst_pc, target_pc);
                    return false;
                },
                .bl_prefix => {
                    const s16: i16 = @bitCast(td.imm);
                    self.r[14] = (inst_pc +% 4) +% @as(u32, @bitCast(@as(i32, s16) << 12));
                    return false;
                },
                .bl_suffix => {
                    const target = (self.r[14] +% td.imm) & ~@as(u32, 1);
                    self.r[14] = (inst_pc +% 2) | 1;
                    self.r[15] = target;
                    return false;
                },
                .blx_suffix => {
                    const target = (self.r[14] +% td.imm) & ~@as(u32, 3);
                    self.r[14] = (inst_pc +% 2) | 1;
                    self.cpsr &= ~PsrFlags.T;
                    self.r[15] = target;
                    return false;
                },
                .bl_pair => {
                    if (executed.* < batch_end or self.mmu.is_cortex_a53) {
                        const off32: u32 = (@as(u32, td.rn) << 24) | (@as(u32, td.rm) << 16) | td.imm;
                        self.r[14] = (inst_pc +% 4) | 1;
                        self.r[15] = ((inst_pc +% 4) +% off32) & ~@as(u32, 1);
                        executed.* += 1;
                        return false;
                    }
                    const s11: i11 = @bitCast(@as(u11, @truncate(td.raw & 0x7ff)));
                    self.r[14] = (inst_pc +% 4) +% @as(u32, @bitCast(@as(i32, s11) << 12));
                    return false;
                },
                .blx_pair => {
                    if (executed.* < batch_end or self.mmu.is_cortex_a53) {
                        const off32: u32 = (@as(u32, td.rn) << 24) | (@as(u32, td.rm) << 16) | td.imm;
                        self.r[14] = (inst_pc +% 4) | 1;
                        self.cpsr &= ~PsrFlags.T;
                        self.r[15] = ((inst_pc +% 4) +% off32) & ~@as(u32, 3);
                        executed.* += 1;
                        return false;
                    }
                    const s11: i11 = @bitCast(@as(u11, @truncate(td.raw & 0x7ff)));
                    self.r[14] = (inst_pc +% 4) +% @as(u32, @bitCast(@as(i32, s11) << 12));
                    return false;
                },
                .b_w_pair => {
                    const off32: u32 = (@as(u32, td.rn) << 24) | (@as(u32, td.rm) << 16) | td.imm;
                    self.r[15] = ((inst_pc +% 4) +% off32) & ~@as(u32, 1);
                    return false;
                },
                .movw_pair => {
                    self.r[td.rd] = td.imm;
                    self.r[15] = inst_pc +% 4;
                    return false;
                },
                .movt_pair => {
                    self.r[td.rd] = (self.r[td.rd] & 0x0000_ffff) | (@as(u32, td.imm) << 16);
                    self.r[15] = inst_pc +% 4;
                    return false;
                },
                .push => {
                    const reg_list = td.imm;
                    const start_sp = self.r[13] -% td.rn;
                    const last_addr = self.r[13] -% 4;
                    const hit_page: ?[*]u8 = if ((start_sp & ~@as(u32, 0xffc)) == data_w_vbase[1] and
                        (last_addr & ~@as(u32, 0xffc)) == data_w_vbase[1])
                        data_w_page_ptr[1]
                    else blk: {
                        const slot = self.mmu.soft_tlb32[priv][(start_sp >> 12) & Mmu.soft_tlb_mask];
                        if ((start_sp & ~@as(u32, 0xffc)) == slot.w_vbase and
                            (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                        {
                            data_w_vbase[1] = slot.w_vbase;
                            data_w_page_ptr[1] = bus.ram.ptr + slot.pbase;
                            break :blk data_w_page_ptr[1];
                        }
                        break :blk null;
                    };
                    if (hit_page) |page_ptr| {
                        var off: usize = start_sp & 0xfff;
                        var rem = reg_list;
                        while (rem != 0) : (rem &= rem - 1) {
                            const i: u4 = @intCast(@ctz(rem));
                            std.mem.writeInt(u32, page_ptr[off..][0..4], self.r[i], .little);
                            off += 4;
                        }
                        self.r[13] = start_sp;
                        return false;
                    }
                    return self.executeThumb(bus, inst_pc, td.raw, priv, code_vbase, code_pbase, data_r_vbase, data_w_vbase, data_r_page_ptr, data_w_page_ptr, false);
                },
                .pop, .pop_pc => {
                    const pop_pc = td.op == .pop_pc;
                    const rlist = td.rm;
                    const start_sp = self.r[13];
                    const last_addr = start_sp +% td.rn -% 4;
                    const hit_page: ?[*]const u8 = if ((start_sp & ~@as(u32, 0xffc)) == data_r_vbase[1] and
                        (last_addr & ~@as(u32, 0xffc)) == data_r_vbase[1])
                        data_r_page_ptr[1]
                    else blk: {
                        const slot = self.mmu.soft_tlb32[priv][(start_sp >> 12) & Mmu.soft_tlb_mask];
                        if ((start_sp & ~@as(u32, 0xffc)) == slot.r_vbase and
                            (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                        {
                            data_r_vbase[1] = slot.r_vbase;
                            data_r_page_ptr[1] = bus.ram.ptr + slot.pbase;
                            break :blk data_r_page_ptr[1];
                        }
                        break :blk null;
                    };
                    if (hit_page) |page_ptr| {
                        var off: usize = start_sp & 0xfff;
                        var rem = rlist;
                        while (rem != 0) : (rem &= rem - 1) {
                            const i: u4 = @intCast(@ctz(rem));
                            self.r[i] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                            off += 4;
                        }
                        self.r[13] = start_sp +% td.rn;
                        if (pop_pc) {
                            const new_pc = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                            self.setPcWithInterworking(new_pc);
                        }
                        return false;
                    }
                    return self.executeThumb(bus, inst_pc, td.raw, priv, code_vbase, code_pbase, data_r_vbase, data_w_vbase, data_r_page_ptr, data_w_page_ptr, false);
                },
                .t32 => return self.executeThumb2(bus, inst_pc, td.raw),
                .stmia, .ldmia, .slow => {
                    return self.executeThumb(bus, inst_pc, td.raw, priv, code_vbase, code_pbase, data_r_vbase, data_w_vbase, data_r_page_ptr, data_w_page_ptr, false);
                },
            }
        }

        /// Executes a 16-bit Thumb instruction. Returns `true` if privilege/mode changed,
        /// `WFI`/`YIELD` was executed, or an MMIO store occurred that may have raised an IRQ.
        /// Runs the Thumb-2 instruction at `inst_pc` (first halfword `hw1`) through the shared
        /// decoder, in an IT block if there is one. Whether the mode, state or mappings may have
        /// changed (as `executeThumb`'s result).
        noinline fn executeThumb2(self: *Self, bus: *Bus, inst_pc: u32, hw1: u16) bool {
            const wide = thumb2.is32(hw1);
            const len: u32 = if (wide) 4 else 2;
            const hw2: u16 = if (wide) self.fetch16(bus, inst_pc +% 2) catch {
                self.enterException(.abt, 0x0c, inst_pc +% 4, false);
                return true;
            } else 0;
            const it = self.itState();
            if (it & 0xf != 0 and !dec.checkCond(@truncate(it >> 4), self.cpsr)) {
                self.advanceIt();
                self.r[15] = inst_pc +% len;
                return false;
            }
            const before = self.cpsr;
            self.r[15] = inst_pc +% len;
            var t32: T32 = .{ .cpu = self, .bus = bus, .inst_pc = inst_pc, .r = &self.r, .psr = &self.cpsr };
            const next = thumb2.execute(T32, &t32, hw1, hw2, inst_pc) catch return true;
            // IT sets up its block: the instructions in it advance it
            if (it != 0 or !(hw1 & 0xff00 == 0xbf00 and hw1 & 0xf != 0)) self.advanceIt();
            self.r[15] = next;
            const state_bits = PsrFlags.T | PsrFlags.E | PsrFlags.MODE_MASK;
            return t32.changed or ((before ^ self.cpsr) & state_bits) != 0;
        }

        /// What is A-profile's in running Thumb-2 (see `thumb2.zig`): this core, as the shared
        /// decoder sees it. Where Thumb-2 has an ARM instruction's encoding in other bits, it is
        /// re-encoded and run by this core's ARM state code.
        const T32 = struct {
            pub const profile: thumb2.Profile = .a;
            const Fault = error{Fault};
            cpu: *Self,
            bus: *Bus,
            inst_pc: u32,
            r: *[16]u32,
            psr: *u32,
            /// The instruction may have changed the mappings, or the core's mode or state.
            changed: bool = false,

            pub inline fn cycles(_: *T32, _: u32) void {}

            fn abort(self: *T32) Fault {
                self.cpu.enterException(.abt, 0x10, self.inst_pc +% 8, false);
                return error.Fault;
            }

            /// An alignment fault: a Data Abort.
            fn alignmentFault(self: *T32, addr: u32, is_write: bool) Fault {
                const cpu = self.cpu;
                cpu.mmu.recordFault(addr, if (is_write) .write else .read, if (cpu.mmu.isLpae()) 0b100001 else 0b000001, 0);
                return self.abort();
            }

            pub fn read(self: *T32, comptime T: type, addr: u32, unprivileged: bool) Fault!T {
                const cpu = self.cpu;
                const saved = cpu.cpsr;
                if (unprivileged) cpu.cpsr = (cpu.cpsr & ~@as(u32, 0x1f)) | @backingInt(Mode.usr);
                const v = (switch (T) {
                    u8 => cpu.read8(self.bus, addr),
                    u16 => cpu.read16(self.bus, addr),
                    u32 => cpu.read32(self.bus, addr),
                    else => @compileError("unsupported width"),
                }) catch {
                    if (unprivileged) cpu.cpsr = saved;
                    return self.abort();
                };
                if (unprivileged) cpu.cpsr = saved;
                return v;
            }

            pub fn write(self: *T32, comptime T: type, addr: u32, v: T, unprivileged: bool) Fault!void {
                const cpu = self.cpu;
                const saved = cpu.cpsr;
                if (unprivileged) cpu.cpsr = (cpu.cpsr & ~@as(u32, 0x1f)) | @backingInt(Mode.usr);
                (switch (T) {
                    u8 => cpu.write8(self.bus, addr, v),
                    u16 => cpu.write16(self.bus, addr, v),
                    u32 => cpu.write32(self.bus, addr, v),
                    else => @compileError("unsupported width"),
                }) catch {
                    if (unprivileged) cpu.cpsr = saved;
                    return self.abort();
                };
                if (unprivileged) cpu.cpsr = saved;
            }

            pub fn readAligned(self: *T32, addr: u32) Fault!u32 {
                if (addr & 3 != 0) return self.alignmentFault(addr, false);
                return self.read(u32, addr, false);
            }

            pub fn writeAligned(self: *T32, addr: u32, v: u32) Fault!void {
                if (addr & 3 != 0) return self.alignmentFault(addr, true);
                return self.write(u32, addr, v, false);
            }

            pub fn loadExclusive(self: *T32, comptime T: type, addr: u32) Fault!T {
                const cpu = self.cpu;
                if (addr & (@sizeOf(T) - 1) != 0) return self.alignmentFault(addr, false);
                const v: T = (switch (T) {
                    u8 => cpu.read8(self.bus, addr),
                    u16 => cpu.read16(self.bus, addr),
                    u32 => cpu.read32(self.bus, addr),
                    u64 => cpu.read64(self.bus, addr),
                    else => @compileError("unsupported width"),
                }) catch return self.abort();
                cpu.excl_valid = true;
                cpu.excl_val = v;
                const slot = cpu.mmu.soft_tlb32[@intFromBool(cpu.isPrivileged())][(addr >> 12) & Mmu.soft_tlb_mask];
                cpu.excl_paddr = if ((addr & 0xffff_f000) == slot.r_vbase) (slot.pbase | (addr & 0xfff)) else 0;
                return v;
            }

            pub fn storeExclusive(self: *T32, comptime T: type, addr: u32, v: T) Fault!bool {
                const cpu = self.cpu;
                if (addr & (@sizeOf(T) - 1) != 0) return self.alignmentFault(addr, true);
                const status = cpu.storeExclusive(self.bus, T, addr, v, cpu.isPrivileged()) catch return self.abort();
                return status == 0;
            }

            pub fn clearExclusive(self: *T32) void {
                self.cpu.excl_valid = false;
            }

            /// BXWritePC: to ARM state if bit 0 is clear.
            pub fn branchWritePc(self: *T32, v: u32) Fault!u32 {
                if (v & 1 != 0) return v & ~@as(u32, 1);
                self.cpu.cpsr &= ~PsrFlags.T;
                self.changed = true;
                return v & ~@as(u32, 3);
            }

            pub fn inItBlock(self: *T32) bool {
                return self.cpu.itState() & 0xf != 0;
            }

            pub fn setItState(self: *T32, it: u8) void {
                self.cpu.setItState(it);
            }

            pub fn undefinedInstruction(self: *T32) Fault {
                self.cpu.undefinedAt(self.inst_pc);
                return error.Fault;
            }

            pub fn udf(self: *T32, _: u16) Fault!void {
                return self.undefinedInstruction();
            }

            pub fn svc(self: *T32, _: u8) Fault!void {
                // Taken after the instruction: its IT block moves on, and LR is the next one's
                self.cpu.advanceIt();
                self.cpu.enterException(.svc, 0x08, self.inst_pc +% 2, false);
                return error.Fault;
            }

            /// BKPT: a debug event, taken as a Prefetch Abort.
            pub fn bkpt(self: *T32, _: u8) Fault!void {
                self.cpu.enterException(.abt, 0x0c, self.inst_pc +% 4, false);
                return error.Fault;
            }

            /// HLT: with halting debug disabled, undefined.
            pub fn hlt(self: *T32, _: u6) Fault!void {
                return self.undefinedInstruction();
            }

            /// NOP, YIELD, WFE, WFI, SEV, SEVL.
            pub fn hint(self: *T32, op: u8) void {
                switch (op) {
                    3 => {
                        self.cpu.mmu.halted_wfi = true;
                        self.changed = true;
                    },
                    1, 2 => {
                        self.cpu.yield_slice = true;
                        self.changed = true;
                    },
                    else => {},
                }
            }

            /// DSB (4), DMB (5), ISB (6).
            pub fn barrier(self: *T32, op: u4) void {
                if (op == 4 or op == 5) self.cpu.memoryBarrier(self.bus, op == 4);
            }

            /// Runs `arm`, an ARM state instruction this one is a Thumb-2 encoding of; an error if
            /// it took an exception or branched (the PC is set).
            fn runArm(self: *T32, arm: u32) Fault!void {
                const cpu = self.cpu;
                const pc_after = cpu.r[15];
                self.changed = true;
                if (arm >> 28 == 0xf) {
                    cpu.executeUnconditional(self.bus, self.inst_pc, arm);
                } else if ((arm >> 25) & 7 == 0b110 or (arm >> 24) & 0xf == 0b1110) {
                    cpu.executeCoprocOrSvc(self.bus, self.inst_pc, arm);
                } else {
                    cpu.executeArm(self.bus, self.inst_pc, arm);
                }
                if (cpu.r[15] != pc_after) return error.Fault;
            }

            /// CPS, SETEND (16-bit).
            pub fn misc16(self: *T32, hw: u16) Fault!void {
                if (hw & 0xffe8 == 0xb660) {
                    // CPSIE / CPSID
                    const imod: u32 = if (hw & (1 << 4) != 0) 0b11 else 0b10;
                    return self.runArm(0xf100_0000 | (imod << 18) | (@as(u32, hw & 7) << 6));
                }
                if (hw & 0xfff7 == 0xb650) return self.runArm(0xf101_0000 | (@as(u32, (hw >> 3) & 1) << 9)); // SETEND
                return self.undefinedInstruction();
            }

            /// MSR, MRS (and their banked forms), CPS.W, BXJ, SUBS PC, LR, SRS and RFE; HVC and SMC
            /// are undefined.
            pub fn system32(self: *T32, hw1: u16, hw2: u16) Fault!?u32 {
                const cpu = self.cpu;
                if (hw1 >> 9 == 0b1110100) {
                    // SRS (Rn = SP, load = 0), RFE: DB (op 00) or IA (op 11)
                    const ia = hw1 & (1 << 8) != 0;
                    const pu: u32 = if (ia) 0b01 else 0b10;
                    const w: u32 = (hw1 >> 5) & 1;
                    if (hw1 & (1 << 4) == 0) {
                        try self.runArm(0xf84d_0500 | (pu << 23) | (w << 21) | (hw2 & 0x1f));
                    } else {
                        try self.runArm(0xf810_0a00 | (pu << 23) | (w << 21) | (@as(u32, hw1 & 0xf) << 16));
                    }
                    return null;
                }
                const rn: u32 = hw1 & 0xf;
                const r: u32 = (hw1 >> 4) & 1;
                switch ((hw1 >> 4) & 0x7f) {
                    0b0111000, 0b0111001 => {
                        // MSR (register), or banked
                        const arm: u32 = if (hw2 & (1 << 5) != 0)
                            0xe120_f200 | (r << 22) | (@as(u32, (hw2 >> 8) & 0xf) << 16) | (@as(u32, (hw2 >> 4) & 1) << 8) | rn
                        else
                            0xe120_f000 | (r << 22) | (@as(u32, (hw2 >> 8) & 0xf) << 16) | rn;
                        try self.runArm(arm);
                    },
                    0b0111110, 0b0111111 => {
                        // MRS, or banked
                        const rd: u32 = (hw2 >> 8) & 0xf;
                        const arm: u32 = if (hw2 & (1 << 5) != 0)
                            0xe100_0200 | (r << 22) | (rn << 16) | (rd << 12) | (@as(u32, (hw2 >> 4) & 1) << 8)
                        else
                            0xe10f_0000 | (r << 22) | (rd << 12);
                        try self.runArm(arm);
                    },
                    0b0111010 => {
                        // CPS.W
                        const imod: u32 = (hw2 >> 9) & 3;
                        const m: u32 = (hw2 >> 8) & 1;
                        try self.runArm(0xf100_0000 | (imod << 18) | (m << 17) | (@as(u32, (hw2 >> 5) & 7) << 6) | (hw2 & 0x1f));
                    },
                    0b0111100 => return try self.branchWritePc(cpu.r[rn]), // BXJ: no Jazelle, so BX
                    0b0111101 => {
                        // SUBS PC, LR, #imm8 (ERET with imm8 = 0): returns to SPSR's state
                        if (cpu.mode() == .usr or cpu.mode() == .sys) return self.undefinedInstruction();
                        cpu.exceptionReturn(cpu.r[14] -% (hw2 & 0xff));
                        self.changed = true;
                        return error.Fault;
                    },
                    else => return self.undefinedInstruction(),
                }
                return null;
            }

            pub fn divideByZero(_: *T32) Fault!void {}

            /// The coprocessors (CP15, the VFP), and Advanced SIMD: Thumb-2 has their ARM encodings
            /// in other top bits.
            pub fn coprocessor(self: *T32, hw1: u16, hw2: u16) Fault!void {
                const inst = (@as(u32, hw1) << 16) | hw2;
                const arm: u32 = if (hw1 & 0xef00 == 0xef00)
                    // Advanced SIMD data processing: 111U 1111 is ARM's 1111 001U
                    0xf200_0000 | (@as(u32, (hw1 >> 12) & 1) << 24) | (inst & 0x00ff_ffff)
                else if (hw1 & 0xff10 == 0xf900)
                    // Advanced SIMD element and structure loads and stores: 1111 1001 is 1111 0100
                    0xf400_0000 | (inst & 0x00ff_ffff)
                else if (hw1 & 0x1000 != 0)
                    0xf000_0000 | (inst & 0x0fff_ffff)
                else
                    0xe000_0000 | (inst & 0x0fff_ffff);
                const cpu = self.cpu;
                const pc_after = cpu.r[15];
                self.changed = true;
                if (arm >> 28 == 0xf) cpu.executeUnconditional(self.bus, self.inst_pc, arm) else cpu.executeCoprocOrSvc(self.bus, self.inst_pc, arm);
                if (cpu.r[15] != pc_after) return error.Fault;
            }
        };

        noinline fn executeThumb(
            self: *Self,
            bus: *Bus,
            inst_pc: u32,
            inst: u16,
            priv: u1,
            code_vbase: u32,
            code_pbase: u32,
            data_r_vbase: *[2]u32,
            data_w_vbase: *[2]u32,
            data_r_page_ptr: *[2][*]const u8,
            data_w_page_ptr: *[2][*]u8,
            /// `CPSR.E` is set: skip the direct-RAM paths so data goes through the byte-reversing accessors
            comptime big_endian: bool,
        ) bool {
            const top3: u3 = @truncate(inst >> 13);
            switch (top3) {
                0b000 => {
                    const op: u2 = @truncate((inst >> 11) & 3);
                    const rd: u4 = @truncate(inst & 7);
                    const rm: u4 = @truncate((inst >> 3) & 7);
                    if (op != 0b11) {
                        // LSL / LSR / ASR immediate
                        const imm5: u5 = @truncate((inst >> 6) & 0x1f);
                        const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                        const sh = dec.barrelShiftImm(self.r[rm], op, imm5, carry_in);
                        self.r[rd] = sh.val;
                        self.setNZC(sh.val, sh.carry);
                    } else {
                        // ADD / SUB (3-register or 3-bit immediate)
                        const is_imm = (inst & (1 << 10)) != 0;
                        const is_sub = (inst & (1 << 9)) != 0;
                        const rn_or_imm: u32 = @truncate((inst >> 6) & 7);
                        const op2 = if (is_imm) rn_or_imm else self.r[@as(u4, @truncate(rn_or_imm))];
                        const res = if (is_sub) dec.addWithCarry(self.r[rm], ~op2, 1) else dec.addWithCarry(self.r[rm], op2, 0);
                        self.r[rd] = res.val;
                        self.setNZCV(res);
                    }
                    return false;
                },
                0b001 => {
                    // MOV / CMP / ADD / SUB 8-bit immediate
                    const op: u2 = @truncate((inst >> 11) & 3);
                    const rd: u4 = @truncate((inst >> 8) & 7);
                    const imm8: u32 = inst & 0xff;
                    switch (op) {
                        0b00 => { // MOV
                            self.r[rd] = imm8;
                            self.setNZ(imm8);
                        },
                        0b01 => { // CMP
                            const res = dec.addWithCarry(self.r[rd], ~imm8, 1);
                            self.setNZCV(res);
                        },
                        0b10 => { // ADD
                            const res = dec.addWithCarry(self.r[rd], imm8, 0);
                            self.r[rd] = res.val;
                            self.setNZCV(res);
                        },
                        0b11 => { // SUB
                            const res = dec.addWithCarry(self.r[rd], ~imm8, 1);
                            self.r[rd] = res.val;
                            self.setNZCV(res);
                        },
                    }
                    return false;
                },
                0b010 => {
                    if ((inst & 0xfc00) == 0x4000) {
                        // Thumb ALU operations
                        const alu_op: u4 = @truncate((inst >> 6) & 0xf);
                        const rm: u4 = @truncate((inst >> 3) & 7);
                        const rd: u4 = @truncate(inst & 7);
                        const carry_in: u1 = @truncate((self.cpsr >> 29) & 1);
                        switch (alu_op) {
                            0x0 => {
                                self.r[rd] &= self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                            0x1 => {
                                self.r[rd] ^= self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                            0x2 => {
                                const sh = dec.barrelShiftReg(self.r[rd], 0b00, @truncate(self.r[rm]), carry_in);
                                self.r[rd] = sh.val;
                                self.setNZC(sh.val, sh.carry);
                            },
                            0x3 => {
                                const sh = dec.barrelShiftReg(self.r[rd], 0b01, @truncate(self.r[rm]), carry_in);
                                self.r[rd] = sh.val;
                                self.setNZC(sh.val, sh.carry);
                            },
                            0x4 => {
                                const sh = dec.barrelShiftReg(self.r[rd], 0b10, @truncate(self.r[rm]), carry_in);
                                self.r[rd] = sh.val;
                                self.setNZC(sh.val, sh.carry);
                            },
                            0x5 => {
                                const res = dec.addWithCarry(self.r[rd], self.r[rm], carry_in);
                                self.r[rd] = res.val;
                                self.setNZCV(res);
                            },
                            0x6 => {
                                const res = dec.addWithCarry(self.r[rd], ~self.r[rm], carry_in);
                                self.r[rd] = res.val;
                                self.setNZCV(res);
                            },
                            0x7 => {
                                const sh = dec.barrelShiftReg(self.r[rd], 0b11, @truncate(self.r[rm]), carry_in);
                                self.r[rd] = sh.val;
                                self.setNZC(sh.val, sh.carry);
                            },
                            0x8 => self.setNZ(self.r[rd] & self.r[rm]),
                            0x9 => {
                                const res = dec.addWithCarry(0, ~self.r[rm], 1);
                                self.r[rd] = res.val;
                                self.setNZCV(res);
                            },
                            0xa => self.setNZCV(dec.addWithCarry(self.r[rd], ~self.r[rm], 1)),
                            0xb => self.setNZCV(dec.addWithCarry(self.r[rd], self.r[rm], 0)),
                            0xc => {
                                self.r[rd] |= self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                            0xd => {
                                self.r[rd] *%= self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                            0xe => {
                                self.r[rd] &= ~self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                            0xf => {
                                self.r[rd] = ~self.r[rm];
                                self.setNZ(self.r[rd]);
                            },
                        }
                        return false;
                    } else if ((inst & 0xfc00) == 0x4400) {
                        // High register operations / BX / BLX
                        const op: u2 = @truncate((inst >> 8) & 3);
                        const rd: u4 = @truncate(((inst >> 4) & 8) | (inst & 7));
                        const rm: u4 = @truncate((inst >> 3) & 0xf);
                        const rm_val = if (rm == 15) (inst_pc +% 4) else self.r[rm];
                        switch (op) {
                            0b00 => { // ADD
                                const rd_val = if (rd == 15) (inst_pc +% 4) else self.r[rd];
                                const sum = rd_val +% rm_val;
                                if (rd == 15) self.r[15] = sum & ~@as(u32, 1) else self.r[rd] = sum;
                            },
                            0b01 => { // CMP
                                const rd_val = if (rd == 15) (inst_pc +% 4) else self.r[rd];
                                self.setNZCV(dec.addWithCarry(rd_val, ~rm_val, 1));
                            },
                            0b10 => { // MOV
                                if (rd == 15) self.r[15] = rm_val & ~@as(u32, 1) else self.r[rd] = rm_val;
                            },
                            0b11 => { // BX / BLX
                                if ((inst & (1 << 7)) != 0) {
                                    self.r[14] = (inst_pc +% 2) | 1;
                                }
                                self.setPcWithInterworking(rm_val);
                            },
                        }
                        return false;
                    } else if ((inst & 0xf800) == 0x4800) {
                        // LDR Rd, [PC, #imm8*4]
                        const rd: u4 = @truncate((inst >> 8) & 7);
                        const imm: u32 = (@as(u32, inst & 0xff)) * 4;
                        const addr = ((inst_pc +% 4) & ~@as(u32, 3)) +% imm;
                        if ((addr & 0xffff_f000) == code_vbase) {
                            self.r[rd] = std.mem.readInt(u32, bus.ram[(code_pbase | (addr & 0xffc))..][0..4], .little);
                            return false;
                        }
                        if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                            self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                            return false;
                        }
                        const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                        if (!big_endian and (addr & 0xffff_f000) == slot.r_vbase) {
                            data_r_vbase[0] = slot.r_vbase;
                            data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                            self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                            return false;
                        }
                        const val = self.read32(bus, addr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return true;
                        };
                        self.r[rd] = val;
                        return false;
                    } else {
                        // Load/Store register offset
                        const op: u3 = @truncate((inst >> 9) & 7);
                        const rm: u4 = @truncate((inst >> 6) & 7);
                        const rn: u4 = @truncate((inst >> 3) & 7);
                        const rd: u4 = @truncate(inst & 7);
                        const addr = self.r[rn] +% self.r[rm];
                        switch (op) {
                            0b000 => {
                                if ((addr & ~@as(u32, 0xffc)) == data_w_vbase[0]) {
                                    std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[rd], .little);
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                    data_w_vbase[0] = slot.w_vbase;
                                    data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[rd], .little);
                                    return false;
                                }
                                self.write32(bus, addr, self.r[rd]) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return true;
                            },
                            0b001 => {
                                if ((addr & ~@as(u32, 0xffe)) == data_w_vbase[0]) {
                                    std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[rd]), .little);
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                                    data_w_vbase[0] = slot.w_vbase;
                                    data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[rd]), .little);
                                    return false;
                                }
                                self.write16(bus, addr, @truncate(self.r[rd])) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return true;
                            },
                            0b010 => {
                                if ((addr & 0xffff_f000) == data_w_vbase[0]) {
                                    data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[rd]);
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & 0xffff_f000) == slot.w_vbase) {
                                    data_w_vbase[0] = slot.w_vbase;
                                    data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[rd]);
                                    return false;
                                }
                                self.write8(bus, addr, @truncate(self.r[rd])) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return true;
                            },
                            0b011 => {
                                if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                                    const bval = data_r_page_ptr[0][addr & 0xfff];
                                    self.r[rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    const bval = data_r_page_ptr[0][addr & 0xfff];
                                    self.r[rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                                    return false;
                                }
                                const bval = self.read8(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                self.r[rd] = @bitCast(@as(i32, @as(i8, @bitCast(bval))));
                                return false;
                            },
                            0b100 => {
                                if ((addr & ~@as(u32, 0xffc)) == data_r_vbase[0]) {
                                    self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                                    return false;
                                }
                                self.r[rd] = self.read32(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return false;
                            },
                            0b101 => {
                                if ((addr & ~@as(u32, 0xffe)) == data_r_vbase[0]) {
                                    self.r[rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    self.r[rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                    return false;
                                }
                                self.r[rd] = self.read16(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return false;
                            },
                            0b110 => {
                                if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                                    self.r[rd] = data_r_page_ptr[0][addr & 0xfff];
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & 0xffff_f000) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    self.r[rd] = data_r_page_ptr[0][addr & 0xfff];
                                    return false;
                                }
                                self.r[rd] = self.read8(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                return false;
                            },
                            0b111 => {
                                if ((addr & ~@as(u32, 0xffe)) == data_r_vbase[0]) {
                                    const hval = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                    self.r[rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                                    return false;
                                }
                                const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                                if (!big_endian and (addr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                    data_r_vbase[0] = slot.r_vbase;
                                    data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                    const hval = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                    self.r[rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                                    return false;
                                }
                                const hval = self.read16(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                self.r[rd] = @bitCast(@as(i32, @as(i16, @bitCast(hval))));
                                return false;
                            },
                        }
                    }
                },
                0b011 => {
                    // LDR / STR / LDRB / STRB (5-bit immediate offset)
                    const b = (inst & (1 << 12)) != 0;
                    const l = (inst & (1 << 11)) != 0;
                    const imm5: u32 = (inst >> 6) & 0x1f;
                    const rn: u4 = @truncate((inst >> 3) & 7);
                    const rd: u4 = @truncate(inst & 7);
                    const addr = self.r[rn] +% (if (b) imm5 else imm5 * 4);
                    if (l) {
                        if (b) {
                            if ((addr & 0xffff_f000) == data_r_vbase[0]) {
                                self.r[rd] = data_r_page_ptr[0][addr & 0xfff];
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & 0xffff_f000) == slot.r_vbase) {
                                data_r_vbase[0] = slot.r_vbase;
                                data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                self.r[rd] = data_r_page_ptr[0][addr & 0xfff];
                                return false;
                            }
                            self.r[rd] = self.read8(bus, addr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                        } else {
                            if ((addr & ~@as(u32, 0xffc)) == data_r_vbase[0]) {
                                self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                data_r_vbase[0] = slot.r_vbase;
                                data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[0][addr & 0xffc ..][0..4], .little);
                                return false;
                            }
                            self.r[rd] = self.read32(bus, addr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                        }
                        return false;
                    } else {
                        if (b) {
                            if ((addr & 0xffff_f000) == data_w_vbase[0]) {
                                data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[rd]);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & 0xffff_f000) == slot.w_vbase) {
                                data_w_vbase[0] = slot.w_vbase;
                                data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                data_w_page_ptr[0][addr & 0xfff] = @truncate(self.r[rd]);
                                return false;
                            }
                            self.write8(bus, addr, @truncate(self.r[rd])) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return true;
                        } else {
                            if ((addr & ~@as(u32, 0xffc)) == data_w_vbase[0]) {
                                std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[rd], .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                data_w_vbase[0] = slot.w_vbase;
                                data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                std.mem.writeInt(u32, data_w_page_ptr[0][addr & 0xffc ..][0..4], self.r[rd], .little);
                                return false;
                            }
                            self.write32(bus, addr, self.r[rd]) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return true;
                        }
                    }
                },
                0b100 => {
                    if ((inst & (1 << 12)) == 0) {
                        // LDRH / STRH (5-bit immediate offset)
                        const l = (inst & (1 << 11)) != 0;
                        const imm5: u32 = ((inst >> 6) & 0x1f) * 2;
                        const rn: u4 = @truncate((inst >> 3) & 7);
                        const rd: u4 = @truncate(inst & 7);
                        const addr = self.r[rn] +% imm5;
                        if (l) {
                            if ((addr & ~@as(u32, 0xffe)) == data_r_vbase[0]) {
                                self.r[rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffe)) == slot.r_vbase) {
                                data_r_vbase[0] = slot.r_vbase;
                                data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                self.r[rd] = std.mem.readInt(u16, data_r_page_ptr[0][addr & 0xffe ..][0..2], .little);
                                return false;
                            }
                            self.r[rd] = self.read16(bus, addr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return false;
                        } else {
                            if ((addr & ~@as(u32, 0xffe)) == data_w_vbase[0]) {
                                std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[rd]), .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffe)) == slot.w_vbase) {
                                data_w_vbase[0] = slot.w_vbase;
                                data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                std.mem.writeInt(u16, data_w_page_ptr[0][addr & 0xffe ..][0..2], @truncate(self.r[rd]), .little);
                                return false;
                            }
                            self.write16(bus, addr, @truncate(self.r[rd])) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return true;
                        }
                    } else {
                        // LDR / STR [SP, #imm8*4]
                        const l = (inst & (1 << 11)) != 0;
                        const rd: u4 = @truncate((inst >> 8) & 7);
                        const imm: u32 = (@as(u32, inst & 0xff)) * 4;
                        const addr = self.r[13] +% imm;
                        if (l) {
                            if ((addr & ~@as(u32, 0xffc)) == data_r_vbase[1]) {
                                self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[1][addr & 0xffc ..][0..4], .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.r_vbase) {
                                data_r_vbase[1] = slot.r_vbase;
                                data_r_page_ptr[1] = bus.ram.ptr + slot.pbase;
                                self.r[rd] = std.mem.readInt(u32, data_r_page_ptr[1][addr & 0xffc ..][0..4], .little);
                                return false;
                            }
                            self.r[rd] = self.read32(bus, addr) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return false;
                        } else {
                            if ((addr & ~@as(u32, 0xffc)) == data_w_vbase[1]) {
                                std.mem.writeInt(u32, data_w_page_ptr[1][addr & 0xffc ..][0..4], self.r[rd], .little);
                                return false;
                            }
                            const slot = self.mmu.soft_tlb32[priv][(addr >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (addr & ~@as(u32, 0xffc)) == slot.w_vbase) {
                                data_w_vbase[1] = slot.w_vbase;
                                data_w_page_ptr[1] = bus.ram.ptr + slot.pbase;
                                std.mem.writeInt(u32, data_w_page_ptr[1][addr & 0xffc ..][0..4], self.r[rd], .little);
                                return false;
                            }
                            self.write32(bus, addr, self.r[rd]) catch {
                                self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                return true;
                            };
                            return true;
                        }
                    }
                },
                0b101 => {
                    if ((inst & (1 << 12)) == 0) {
                        // ADD Rd, PC/SP, #imm8*4
                        const use_sp = (inst & (1 << 11)) != 0;
                        const rd: u4 = @truncate((inst >> 8) & 7);
                        const imm: u32 = (@as(u32, inst & 0xff)) * 4;
                        const base = if (use_sp) self.r[13] else ((inst_pc +% 4) & ~@as(u32, 3));
                        self.r[rd] = base +% imm;
                        return false;
                    } else {
                        // Misc 16-bit Thumb (ADD/SUB SP, SXTH/SXTB/UXTH/UXTB, PUSH/POP, REV, BKPT)
                        return self.executeThumbMisc(bus, inst_pc, inst, priv, data_r_vbase, data_w_vbase, data_r_page_ptr, data_w_page_ptr, big_endian);
                    }
                },
                0b110 => {
                    if ((inst & (1 << 12)) == 0) {
                        // LDMIA / STMIA
                        const l = (inst & (1 << 11)) != 0;
                        const rn: u4 = @truncate((inst >> 8) & 7);
                        const rlist: u8 = @truncate(inst & 0xff);
                        const base_val = self.r[rn];
                        if (rlist != 0) {
                            const count: u32 = @popCount(rlist);
                            const total_bytes = count * 4;
                            const last_addr = base_val +% total_bytes -% 4;
                            if (l) {
                                const hit_page: ?[*]const u8 = if ((base_val & ~@as(u32, 0xffc)) == data_r_vbase[0] and
                                    (last_addr & ~@as(u32, 0xffc)) == data_r_vbase[0])
                                    data_r_page_ptr[0]
                                else blk: {
                                    const slot = self.mmu.soft_tlb32[priv][(base_val >> 12) & Mmu.soft_tlb_mask];
                                    if (!big_endian and (base_val & ~@as(u32, 0xffc)) == slot.r_vbase and
                                        (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                                    {
                                        data_r_vbase[0] = slot.r_vbase;
                                        data_r_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                        break :blk data_r_page_ptr[0];
                                    }
                                    break :blk null;
                                };
                                if (hit_page) |page_ptr| {
                                    var off: usize = base_val & 0xfff;
                                    self.r[rn] = base_val +% total_bytes;
                                    var rem = rlist;
                                    while (rem != 0) : (rem &= rem - 1) {
                                        const i: u4 = @intCast(@ctz(rem));
                                        self.r[i] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                        off += 4;
                                    }
                                    return false;
                                }
                            } else {
                                const hit_page: ?[*]u8 = if ((base_val & ~@as(u32, 0xffc)) == data_w_vbase[0] and
                                    (last_addr & ~@as(u32, 0xffc)) == data_w_vbase[0])
                                    data_w_page_ptr[0]
                                else blk: {
                                    const slot = self.mmu.soft_tlb32[priv][(base_val >> 12) & Mmu.soft_tlb_mask];
                                    if (!big_endian and (base_val & ~@as(u32, 0xffc)) == slot.w_vbase and
                                        (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                                    {
                                        data_w_vbase[0] = slot.w_vbase;
                                        data_w_page_ptr[0] = bus.ram.ptr + slot.pbase;
                                        break :blk data_w_page_ptr[0];
                                    }
                                    break :blk null;
                                };
                                if (hit_page) |page_ptr| {
                                    var off: usize = base_val & 0xfff;
                                    var rem = rlist;
                                    while (rem != 0) : (rem &= rem - 1) {
                                        const i: u4 = @intCast(@ctz(rem));
                                        std.mem.writeInt(u32, page_ptr[off..][0..4], self.r[i], .little);
                                        off += 4;
                                    }
                                    self.r[rn] = base_val +% total_bytes;
                                    return false;
                                }
                            }
                        }
                        var addr = base_val;
                        if (l) {
                            var loaded: [8]u32 = undefined;
                            var rem = rlist;
                            while (rem != 0) : (rem &= rem - 1) {
                                const i: u4 = @intCast(@ctz(rem));
                                loaded[i] = self.read32(bus, addr) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                addr +%= 4;
                            }
                            self.r[rn] = addr;
                            var rem_c = rlist;
                            while (rem_c != 0) : (rem_c &= rem_c - 1) {
                                const i: u4 = @intCast(@ctz(rem_c));
                                self.r[i] = loaded[i];
                            }
                            return false;
                        } else {
                            var rem = rlist;
                            while (rem != 0) : (rem &= rem - 1) {
                                const i: u4 = @intCast(@ctz(rem));
                                self.write32(bus, addr, self.r[i]) catch {
                                    self.enterException(.abt, 0x10, inst_pc +% 8, false);
                                    return true;
                                };
                                addr +%= 4;
                            }
                            self.r[rn] = addr;
                            return true;
                        }
                    } else {
                        const cond: u4 = @truncate((inst >> 8) & 0xf);
                        if (cond == 0xf) {
                            // SVC (Thumb)
                            self.enterException(.svc, 0x08, inst_pc +% 2, false);
                            return true;
                        } else if (cond == 0xe) {
                            // Permanently undefined
                            self.enterException(.und, 0x04, inst_pc +% 2, false);
                            return true;
                        } else if (dec.checkCond(cond, self.cpsr)) {
                            const imm8: i8 = @bitCast(@as(u8, @truncate(inst)));
                            const offset: u32 = @bitCast(@as(i32, imm8) * 2);
                            self.r[15] = (inst_pc +% 4) +% offset;
                        }
                        return false;
                    }
                },
                0b111 => {
                    const op: u2 = @truncate((inst >> 11) & 3);
                    const imm11: u32 = inst & 0x7ff;
                    switch (op) {
                        0b00 => { // Unconditional B
                            const s11: i11 = @bitCast(@as(u11, @truncate(imm11)));
                            const offset: u32 = @bitCast(@as(i32, s11) * 2);
                            self.r[15] = (inst_pc +% 4) +% offset;
                        },
                        0b10 => { // BL / BLX prefix (high offset)
                            const s11: i11 = @bitCast(@as(u11, @truncate(imm11)));
                            const offset: u32 = @bitCast(@as(i32, s11) << 12);
                            self.r[14] = (inst_pc +% 4) +% offset;
                        },
                        0b11 => { // BL suffix
                            const target = (self.r[14] +% (imm11 << 1)) & ~@as(u32, 1);
                            self.r[14] = (inst_pc +% 2) | 1;
                            self.r[15] = target;
                        },
                        0b01 => { // BLX suffix (switch to ARM state)
                            const target = (self.r[14] +% (imm11 << 1)) & ~@as(u32, 3);
                            self.r[14] = (inst_pc +% 2) | 1;
                            self.cpsr &= ~PsrFlags.T;
                            self.r[15] = target;
                        },
                    }
                    return false;
                },
            }
        }

        fn executeThumbMisc(
            self: *Self,
            bus: *Bus,
            inst_pc: u32,
            inst: u16,
            priv: u1,
            data_r_vbase: *[2]u32,
            data_w_vbase: *[2]u32,
            data_r_page_ptr: *[2][*]const u8,
            data_w_page_ptr: *[2][*]u8,
            comptime big_endian: bool,
        ) bool {
            const sub: u4 = @truncate((inst >> 8) & 0xf);
            switch (sub) {
                0b0000 => { // ADD/SUB SP, #imm7*4
                    const imm: u32 = (@as(u32, inst & 0x7f)) * 4;
                    if ((inst & 0x80) != 0) self.r[13] -%= imm else self.r[13] +%= imm;
                    return false;
                },
                0b0010 => { // SXTH / SXTB / UXTH / UXTB
                    const op: u2 = @truncate((inst >> 6) & 3);
                    const rm: u4 = @truncate((inst >> 3) & 7);
                    const rd: u4 = @truncate(inst & 7);
                    const val = self.r[rm];
                    self.r[rd] = switch (op) {
                        0b00 => @bitCast(@as(i32, @as(i16, @bitCast(@as(u16, @truncate(val)))))),
                        0b01 => @bitCast(@as(i32, @as(i8, @bitCast(@as(u8, @truncate(val)))))),
                        0b10 => @as(u16, @truncate(val)),
                        0b11 => @as(u8, @truncate(val)),
                    };
                    return false;
                },
                0b0100, 0b0101 => { // PUSH
                    const push_lr = (sub & 1) != 0;
                    const rlist: u8 = @truncate(inst & 0xff);
                    const reg_list: u16 = @as(u16, rlist) | (if (push_lr) @as(u16, 1 << 14) else 0);
                    const count: u32 = @popCount(reg_list);
                    const start_sp = self.r[13] -% (count * 4);
                    if (count > 0) {
                        const last_addr = self.r[13] -% 4;
                        const hit_page: ?[*]u8 = if ((start_sp & ~@as(u32, 0xffc)) == data_w_vbase[1] and
                            (last_addr & ~@as(u32, 0xffc)) == data_w_vbase[1])
                            data_w_page_ptr[1]
                        else blk: {
                            const slot = self.mmu.soft_tlb32[priv][(start_sp >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (start_sp & ~@as(u32, 0xffc)) == slot.w_vbase and
                                (last_addr & ~@as(u32, 0xffc)) == slot.w_vbase)
                            {
                                data_w_vbase[1] = slot.w_vbase;
                                data_w_page_ptr[1] = bus.ram.ptr + slot.pbase;
                                break :blk data_w_page_ptr[1];
                            }
                            break :blk null;
                        };
                        if (hit_page) |page_ptr| {
                            var off: usize = start_sp & 0xfff;
                            var rem = reg_list;
                            while (rem != 0) : (rem &= rem - 1) {
                                const i: u4 = @intCast(@ctz(rem));
                                std.mem.writeInt(u32, page_ptr[off..][0..4], self.r[i], .little);
                                off += 4;
                            }
                            self.r[13] = start_sp;
                            return false;
                        }
                    }
                    var addr = start_sp;
                    var rem = reg_list;
                    while (rem != 0) : (rem &= rem - 1) {
                        const i: u4 = @intCast(@ctz(rem));
                        self.write32(bus, addr, self.r[i]) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return true;
                        };
                        addr +%= 4;
                    }
                    self.r[13] = start_sp;
                    return true;
                },
                0b0110 => {
                    // SETEND (0xb650 / 0xb658): data accesses become big-endian (E = 1) or little-endian
                    if ((inst & 0xfff7) == 0xb650) {
                        self.setDataEndianness((inst & (1 << 3)) != 0);
                        return true;
                    }
                    // CPSIE / CPSID (0xb660 / 0xb670 | A I F): unmask or mask exceptions; no effect in User mode
                    if ((inst & 0xffe8) == 0xb660) {
                        if (!self.isPrivileged()) return false;
                        var mask: u32 = 0;
                        if ((inst & (1 << 2)) != 0) mask |= PsrFlags.A;
                        if ((inst & (1 << 1)) != 0) mask |= PsrFlags.I;
                        if ((inst & (1 << 0)) != 0) mask |= PsrFlags.F;
                        if ((inst & (1 << 4)) != 0) self.cpsr |= mask else self.cpsr &= ~mask;
                        return true;
                    }
                    return false;
                },
                0b1010 => { // REV / REV16 / REVSH
                    const op: u2 = @truncate((inst >> 6) & 3);
                    const rm: u4 = @truncate((inst >> 3) & 7);
                    const rd: u4 = @truncate(inst & 7);
                    const val = self.r[rm];
                    self.r[rd] = switch (op) {
                        0b00 => @byteSwap(val),
                        0b01 => (@as(u32, @byteSwap(@as(u16, @truncate(val >> 16)))) << 16) | @byteSwap(@as(u16, @truncate(val))),
                        0b11 => @bitCast(@as(i32, @as(i16, @bitCast(@byteSwap(@as(u16, @truncate(val))))))),
                        else => val,
                    };
                    return false;
                },
                0b1100, 0b1101 => { // POP
                    const pop_pc = (sub & 1) != 0;
                    const rlist: u8 = @truncate(inst & 0xff);
                    const count: u32 = @as(u32, @popCount(rlist)) + @intFromBool(pop_pc);
                    const start_sp = self.r[13];
                    if (count > 0) {
                        const last_addr = start_sp +% (count * 4) -% 4;
                        const hit_page: ?[*]const u8 = if ((start_sp & ~@as(u32, 0xffc)) == data_r_vbase[1] and
                            (last_addr & ~@as(u32, 0xffc)) == data_r_vbase[1])
                            data_r_page_ptr[1]
                        else blk: {
                            const slot = self.mmu.soft_tlb32[priv][(start_sp >> 12) & Mmu.soft_tlb_mask];
                            if (!big_endian and (start_sp & ~@as(u32, 0xffc)) == slot.r_vbase and
                                (last_addr & ~@as(u32, 0xffc)) == slot.r_vbase)
                            {
                                data_r_vbase[1] = slot.r_vbase;
                                data_r_page_ptr[1] = bus.ram.ptr + slot.pbase;
                                break :blk data_r_page_ptr[1];
                            }
                            break :blk null;
                        };
                        if (hit_page) |page_ptr| {
                            var off: usize = start_sp & 0xfff;
                            var rem = rlist;
                            while (rem != 0) : (rem &= rem - 1) {
                                const i: u4 = @intCast(@ctz(rem));
                                self.r[i] = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                off += 4;
                            }
                            self.r[13] = start_sp +% (count * 4);
                            if (pop_pc) {
                                const new_pc = std.mem.readInt(u32, page_ptr[off..][0..4], .little);
                                self.setPcWithInterworking(new_pc);
                            }
                            return false;
                        }
                    }
                    var addr = start_sp;
                    var loaded: [8]u32 = undefined;
                    var rem = rlist;
                    while (rem != 0) : (rem &= rem - 1) {
                        const i: u4 = @intCast(@ctz(rem));
                        loaded[i] = self.read32(bus, addr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return true;
                        };
                        addr +%= 4;
                    }
                    var new_pc: u32 = 0;
                    if (pop_pc) {
                        new_pc = self.read32(bus, addr) catch {
                            self.enterException(.abt, 0x10, inst_pc +% 8, false);
                            return true;
                        };
                        addr +%= 4;
                    }
                    self.r[13] = addr;
                    var rem_c = rlist;
                    while (rem_c != 0) : (rem_c &= rem_c - 1) {
                        const i: u4 = @intCast(@ctz(rem_c));
                        self.r[i] = loaded[i];
                    }
                    if (pop_pc) self.setPcWithInterworking(new_pc);
                    return false;
                },
                0b1111 => { // 16-bit Thumb NOP / YIELD / WFE / WFI / SEV hints (0xbf00..0xbf40)
                    const hint: u4 = @truncate((inst >> 4) & 0xf);
                    if ((inst & 0xf) == 0) {
                        if (hint == 3) {
                            self.mmu.halted_wfi = true;
                            return true;
                        } else if (hint == 1 or hint == 2) {
                            self.yield_slice = true;
                            return true;
                        }
                    }
                    return false;
                },
                else => return false,
            }
        }

        inline fn setNZ(self: *Self, val: u32) void {
            const n: u32 = val & PsrFlags.N;
            const z: u32 = if (val == 0) PsrFlags.Z else 0;
            self.cpsr = (self.cpsr & ~(PsrFlags.N | PsrFlags.Z)) | n | z;
        }

        inline fn setNZ64(self: *Self, val: u64) void {
            const n: u32 = @truncate((val >> 32) & PsrFlags.N);
            const z: u32 = if (val == 0) PsrFlags.Z else 0;
            self.cpsr = (self.cpsr & ~(PsrFlags.N | PsrFlags.Z)) | n | z;
        }

        inline fn setNZC(self: *Self, val: u32, carry: u1) void {
            const n: u32 = val & PsrFlags.N;
            const z: u32 = if (val == 0) PsrFlags.Z else 0;
            const c: u32 = @as(u32, carry) << 29;
            self.cpsr = (self.cpsr & ~(PsrFlags.N | PsrFlags.Z | PsrFlags.C)) | n | z | c;
        }

        inline fn setNZCV(self: *Self, res: dec.AddSubResult) void {
            const nzcv: u32 = (@as(u32, res.n) << 31) |
                (@as(u32, res.z) << 30) |
                (@as(u32, res.c) << 29) |
                (@as(u32, res.v) << 28);
            self.cpsr = (self.cpsr & 0x0fff_ffff) | nzcv;
        }

        inline fn setSubNZCV(self: *Self, a: u32, b: u32) u32 {
            const res = a -% b;
            const nzcv: u32 = (res & 0x8000_0000) |
                (@as(u32, @intFromBool(res == 0)) << 30) |
                (@as(u32, @intFromBool(a >= b)) << 29) |
                ((((a ^ b) & (a ^ res)) >> 3) & 0x1000_0000);
            self.cpsr = (self.cpsr & 0x0fff_ffff) | nzcv;
            return res;
        }

        inline fn setAddNZCV(self: *Self, a: u32, b: u32) u32 {
            const res = a +% b;
            const nzcv: u32 = (res & 0x8000_0000) |
                (@as(u32, @intFromBool(res == 0)) << 30) |
                (@as(u32, @intFromBool(res < a)) << 29) |
                ((((~(a ^ b)) & (a ^ res)) >> 3) & 0x1000_0000);
            self.cpsr = (self.cpsr & 0x0fff_ffff) | nzcv;
            return res;
        }
    };
}

test "ARM1176 data processing, load/store, banked modes, and exceptions" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);

    var bus: TestBus = .{ .ram = ram };
    const Cpu = Arm1176(TestBus);
    var cpu: Cpu = .{};
    cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);

    // Program at 0x1000:
    // 0x1000: mov r0, #42       (0xe3a0002a)
    // 0x1004: add r1, r0, #58   (0xe280103a)
    // 0x1008: str r1, [r2, #4]  (0xe5821004)
    // 0x100c: ldr r3, [r2, #4]  (0xe5923004)
    // 0x1010: rev r4, r3        (0xe6bf4f33)
    // 0x1014: stmia r2, {r0, r1} (0xe8820003)
    // 0x1018: ldmia r2, {r2, r5} (0xe8920024) - base register r2 is in reg_list!
    const prog = [_]u32{
        0xe3a0002a,
        0xe280103a,
        0xe5821004,
        0xe5923004,
        0xe6bf4f33,
        0xe8820003,
        0xe8920024,
    };
    for (prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
    }

    _ = cpu.runSteps(&bus, 7);
    try std.testing.expectEqual(@as(u32, 42), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 100), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 42), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 100), cpu.r[3]);
    try std.testing.expectEqual(@as(u32, 0x64000000), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 100), cpu.r[5]);
    _ = aarch64_mod;
}

test "ARM1176 pre-decoded atomics, 64-bit multiplies, CLZ, and media fast-path" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);

    var bus: TestBus = .{ .ram = ram };
    const Cpu = Arm1176(TestBus);
    var cpu: Cpu = .{};
    cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
    std.mem.writeInt(u32, ram[0x2000..][0..4], 10, .little);

    // 0x1000: ldrex r0, [r2]        (0xe1920f9f) -> r0 = 10, excl_valid = true
    // 0x1004: add r1, r0, #5        (0xe2801005) -> r1 = 15
    // 0x1008: strex r3, r1, [r2]    (0xe1823f91) -> [0x2000] = 15, r3 = 0, excl_valid = false
    // 0x100c: strex r4, r0, [r2]    (0xe1824f90) -> fails (r4 = 1), [0x2000] remains 15
    // 0x1010: movw r5, #0x8000      (0xe3085000)
    // 0x1014: movt r5, #0x0001      (0xe3405001) -> r5 = 0x00018000
    // 0x1018: clz r6, r5            (0xe16f6f15) -> r6 = 15
    // 0x101c: umull r7, r8, r5, r5  (0xe0887595) -> 0x18000 * 0x18000 = 0x00000002_40000000 (r7=0x40000000, r8=2)
    // 0x1020: ubfx r9, r5, #12, #8  (0xe7e79655) -> (0x18000 >> 12) & 0xff = 0x18
    // 0x1024: sxtb r10, r9, ror #0  (0xe6afaa79) -> Wait: sxtb r10, r9 is 0xe6afa079
    const prog = [_]u32{
        0xe1920f9f,
        0xe2801005,
        0xe1823f91,
        0xe1824f90,
        0xe3085000,
        0xe3405001,
        0xe16f6f15,
        0xe0887595,
        0xe7e79655,
        0xe6afa079,
    };
    for (prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
    }

    try std.testing.expectEqual(ArmOp.ldrex_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[0]).op))));
    try std.testing.expectEqual(ArmOp.strex_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[2]).op))));
    try std.testing.expectEqual(ArmOp.clz_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[6]).op))));
    try std.testing.expectEqual(ArmOp.umull_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[7]).op))));
    try std.testing.expectEqual(ArmOp.ubfx_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[8]).op))));
    try std.testing.expectEqual(ArmOp.sxtb_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[9]).op))));

    _ = cpu.runSteps(&bus, prog.len);
    try std.testing.expectEqual(@as(u32, 10), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 15), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[3]);
    try std.testing.expectEqual(@as(u32, 1), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 15), std.mem.readInt(u32, ram[0x2000..][0..4], .little));
    try std.testing.expectEqual(@as(u32, 15), cpu.r[6]);
    try std.testing.expectEqual(@as(u32, 0x4000_0000), cpu.r[7]);
    try std.testing.expectEqual(@as(u32, 2), cpu.r[8]);
    try std.testing.expectEqual(@as(u32, 0x18), cpu.r[9]);
    try std.testing.expectEqual(@as(u32, 0x18), cpu.r[10]);
}

test "ARM1176 pre-decoded VFP load/store and double-precision arithmetic" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);

    var bus: TestBus = .{ .ram = ram };
    const Cpu = Arm1176(TestBus);
    var cpu: Cpu = .{};
    cpu.initReset(0x1000, 0x2000, 0, 0);
    cpu.mmu.cpacr = 0x00f0_0000;
    cpu.vfp.fpexc = 1 << 30;

    std.mem.writeInt(u64, ram[0x2000..][0..8], @bitCast(@as(f64, 12.5)), .little);
    std.mem.writeInt(u64, ram[0x2008..][0..8], @bitCast(@as(f64, 3.5)), .little);

    // 0x1000: vldr d0, [r0, #0]     (0xed900b00) -> d0 = 12.5
    // 0x1004: vldr d1, [r0, #8]     (0xed901b02) -> d1 = 3.5
    // 0x1008: vadd.f64 d2, d0, d1   (0xee302b01) -> d2 = 16.0
    // 0x100c: vmul.f64 d3, d2, d1   (0xee223b01) -> d3 = 56.0
    // 0x1010: vstr d3, [r0, #16]    (0xed803b04) -> [0x2010] = 56.0
    // 0x1014: vcmp.f64 d3, d2       (0xeeb43b42) -> d3 > d2
    // 0x1018: vmrs APSR_nzcv, fpscr (0xeef1fa10) -> C=1, Z=0
    const prog = [_]u32{
        0xed900b00,
        0xed901b02,
        0xee302b01,
        0xee223b01,
        0xed803b04,
        0xeeb43b42,
        0xeef1fa10,
    };
    for (prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
    }

    try std.testing.expectEqual(ArmOp.vldr_f64_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[0]).op))));
    try std.testing.expectEqual(ArmOp.vadd_f64_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[2]).op))));
    try std.testing.expectEqual(ArmOp.vmul_f64_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[3]).op))));
    try std.testing.expectEqual(ArmOp.vstr_f64_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[4]).op))));
    try std.testing.expectEqual(ArmOp.vcmp_f64_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[5]).op))));
    try std.testing.expectEqual(ArmOp.vmrs_apsr_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(prog[6]).op))));

    _ = cpu.runSteps(&bus, prog.len);
    try std.testing.expectEqual(@as(f64, 16.0), cpu.vfp.getD(2));
    try std.testing.expectEqual(@as(f64, 56.0), cpu.vfp.getD(3));
    try std.testing.expectEqual(@as(f64, 56.0), @as(f64, @bitCast(std.mem.readInt(u64, ram[0x2010..][0..8], .little))));
    try std.testing.expect((cpu.cpsr & PsrFlags.C) != 0);
    try std.testing.expect((cpu.cpsr & PsrFlags.Z) == 0);

    // Verify contiguous PUSH/POP (STMDB/LDMIA), VPUSH/VPOP (VSTMDB/VLDMIA), and LDRD/STRD fast-paths
    cpu.r[13] = 0x3000;
    cpu.r[4] = 0x1111_2222;
    cpu.r[5] = 0x3333_4444;
    cpu.r[6] = 0x5555_6666;
    cpu.r[7] = 0x7777_8888;
    cpu.r[14] = 0x1040;
    // 0x101c: push {r4-r7, lr}      (0xe92d40f0) -> contiguous r4..r7 + lr
    // 0x1020: vpush {d2-d3}         (0xed2d2b04) -> vstm_al
    // 0x1024: mov r4, #0            (0xe3a04000)
    // 0x1028: mov r5, #0            (0xe3a05000)
    // 0x102c: vmov.f64 d2, d0       (0xeeb02b40) -> overwrite d2 with 12.5
    // 0x1030: vpop {d2-d3}          (0xecbd2b04) -> vldm_al restores d2=16.0, d3=56.0
    // 0x1034: strd r4, r5, [r0, #24](0xe1c041f8) -> strd_imm_al writes 0, 0
    // 0x1038: pop {r4-r7, pc}       (0xe8bd80f0) -> contiguous r4..r7 + pc (jumps to 0x1040)
    // 0x1040: ldrd r8, r9, [r0, #0] (0xe1c080d0) -> ldrd_imm_al reads d0 raw words into r8, r9
    const block_prog = [_]u32{
        0xe92d40f0,
        0xed2d2b04,
        0xe3a04000,
        0xe3a05000,
        0xeeb02b40,
        0xecbd2b04,
        0xe1c041f8,
        0xe8bd80f0,
        0xe1a00000, // 0x103c: nop (skipped by pop pc)
        0xe1c080d0, // 0x1040: ldrd r8, r9, [r0, #0]
    };
    for (block_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x101c + i * 4 ..][0..4], inst, .little);
    }

    const push_dec = decodeArm32(block_prog[0]);
    try std.testing.expectEqual(ArmOp.stm_al, @as(ArmOp, @fromBackingInt(@intCast(push_dec.op))));
    try std.testing.expect((push_dec.rm & 0x80) != 0); // contiguous fast-path active
    try std.testing.expectEqual(ArmOp.vstm_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(block_prog[1]).op))));
    try std.testing.expectEqual(ArmOp.vldm_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(block_prog[5]).op))));
    try std.testing.expectEqual(ArmOp.strd_imm_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(block_prog[6]).op))));
    try std.testing.expectEqual(ArmOp.ldm_pc_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(block_prog[7]).op))));
    try std.testing.expectEqual(ArmOp.ldrd_imm_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(block_prog[9]).op))));

    _ = cpu.runSteps(&bus, 9);
    try std.testing.expectEqual(@as(u32, 0x3000), cpu.r[13]);
    try std.testing.expectEqual(@as(u32, 0x1111_2222), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 0x3333_4444), cpu.r[5]);
    try std.testing.expectEqual(@as(u32, 0x5555_6666), cpu.r[6]);
    try std.testing.expectEqual(@as(u32, 0x7777_8888), cpu.r[7]);
    try std.testing.expectEqual(@as(f64, 16.0), cpu.vfp.getD(2));
    try std.testing.expectEqual(@as(f64, 56.0), cpu.vfp.getD(3));
    try std.testing.expectEqual(@as(u64, @bitCast(@as(f64, 12.5))), (@as(u64, cpu.r[9]) << 32) | cpu.r[8]);

    // Verify Thumb-1 page-cached fetch, PC-relative literal load fast-path, and inline SoftTLB loads/stores
    cpu.r[15] = 0x1800;
    cpu.cpsr |= PsrFlags.T;
    cpu.r[0] = 0x2400;
    cpu.r[13] = 0x3400;
    std.mem.writeInt(u32, ram[0x1820..][0..4], 0xdead_beef, .little);
    // 0x1800: ldr r1, [pc, #28]     (0x4907) -> base = (0x1804 & ~3) + 28 = 0x1820 -> r1 = 0xdead_beef
    // 0x1802: str r1, [r0, #4]      (0x6041) -> [0x2404] = 0xdead_beef
    // 0x1804: ldrh r2, [r0, #6]     (0x88c2) -> r2 = 0xdead
    // 0x1806: ldrsh r3, [r0, r4]    (where r4=6 -> 0x5f03) -> r3 = 0xffff_dead
    // 0x1808: str r1, [sp, #8]      (0x9102) -> [0x3408] = 0xdead_beef
    // 0x180a: ldr r5, [sp, #8]      (0x9d02) -> r5 = 0xdead_beef
    cpu.r[4] = 6;
    const thumb_prog = [_]u16{
        0x4907,
        0x6041,
        0x88c2,
        0x5f03,
        0x9102,
        0x9d02,
    };
    for (thumb_prog, 0..) |inst, i| {
        std.mem.writeInt(u16, ram[0x1800 + i * 2 ..][0..2], inst, .little);
    }
    try std.testing.expectEqual(ThumbOp.ldr_lit, decodeThumb16(thumb_prog[0], null).op);
    try std.testing.expectEqual(ThumbOp.str_imm, decodeThumb16(thumb_prog[1], null).op);
    try std.testing.expectEqual(ThumbOp.ldrh_imm, decodeThumb16(thumb_prog[2], null).op);
    try std.testing.expectEqual(ThumbOp.ldrsh_reg, decodeThumb16(thumb_prog[3], null).op);
    try std.testing.expectEqual(ThumbOp.str_sp, decodeThumb16(thumb_prog[4], null).op);
    try std.testing.expectEqual(ThumbOp.ldr_sp, decodeThumb16(thumb_prog[5], null).op);
    try std.testing.expectEqual(ThumbOp.bl_pair, decodeThumb16(0xf000, 0xf810).op);
    try std.testing.expectEqual(ThumbOp.movw_pair, decodeThumb16(0xf241, 0x0234).op);
    try std.testing.expectEqual(ThumbOp.movt_pair, decodeThumb16(0xf2c5, 0x0267).op);
    _ = cpu.runSteps(&bus, thumb_prog.len);
    try std.testing.expectEqual(@as(u32, 0xdead_beef), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 0xdead_beef), std.mem.readInt(u32, ram[0x2404..][0..4], .little));
    try std.testing.expectEqual(@as(u32, 0x0000_dead), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 0xffff_dead), cpu.r[3]);
    try std.testing.expectEqual(@as(u32, 0xdead_beef), cpu.r[5]);

    // Verify ARM32 pre-decoded LDREXD/STREXD/LDREXH/STREXH and register-offset LDRH/STRH/LDRSB/LDRSH
    cpu.cpsr &= ~PsrFlags.T;
    cpu.r[15] = 0x1900;
    cpu.r[0] = 0x2500;
    cpu.r[1] = 8;
    std.mem.writeInt(u64, ram[0x2500..][0..8], 0x88776655_44332211, .little);
    // 0x1900: ldrexd r2, r3, [r0]       (0xe1b02f9f) -> r2=0x44332211, r3=0x88776655
    // 0x1904: add r2, r2, #1            (0xe2822001) -> r2=0x44332212
    // 0x1908: strexd r4, r2, r3, [r0]   (0xe1a04f92) -> [0x2500]=0x88776655_44332212, r4=0
    // 0x190c: strh r2, [r0, r1]         (0xe18020b1) -> [0x2508]=0x2212
    // 0x1910: ldrh r5, [r0, r1]         (0xe19050b1) -> r5=0x2212
    // 0x1914: ldrsh r6, [r0, r1]        (0xe19060f1) -> r6=0x0000_2212
    // 0x1918: ldrsb r7, [r0, r1]        (0xe19070d1) -> r7=0x0000_0012
    // 0x191c: ldr r8, [pc, #8]          (0xe59f8008) -> [0x192c] = 0xcafe_babe (hits code_vbase fast path)
    // 0x1920: str r8, [r0, #16]         (0xe5808010) -> [0x2510] = 0xcafe_babe (hits preserved data_w_vbase)
    // 0x1924: ldr r9, [r0, #16]         (0xe5909010) -> r9 = 0xcafe_babe (hits data_r_vbase)
    std.mem.writeInt(u32, ram[0x192c..][0..4], 0xcafe_babe, .little);
    const sync_reg_prog = [_]u32{
        0xe1b02f9f,
        0xe2822001,
        0xe1a04f92,
        0xe18020b1,
        0xe19050b1,
        0xe19060f1,
        0xe19070d1,
        0xe59f8008,
        0xe5808010,
        0xe5909010,
    };
    for (sync_reg_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1900 + i * 4 ..][0..4], inst, .little);
    }
    try std.testing.expectEqual(ArmOp.ldrexd_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[0]).op))));
    try std.testing.expectEqual(ArmOp.strexd_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[2]).op))));
    try std.testing.expectEqual(ArmOp.strh_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[3]).op))));
    try std.testing.expectEqual(ArmOp.ldrh_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[4]).op))));
    try std.testing.expectEqual(ArmOp.ldrsh_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[5]).op))));
    try std.testing.expectEqual(ArmOp.ldrsb_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[6]).op))));
    try std.testing.expectEqual(ArmOp.ldr_lit_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(sync_reg_prog[7]).op))));

    _ = cpu.runSteps(&bus, sync_reg_prog.len);
    try std.testing.expectEqual(@as(u32, 0x4433_2212), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 0x8877_6655), cpu.r[3]);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[4]);
    try std.testing.expectEqual(@as(u64, 0x88776655_44332212), std.mem.readInt(u64, ram[0x2500..][0..8], .little));
    try std.testing.expectEqual(@as(u32, 0x2212), cpu.r[5]);
    try std.testing.expectEqual(@as(u32, 0x2212), cpu.r[6]);
    try std.testing.expectEqual(@as(u32, 0x12), cpu.r[7]);
    try std.testing.expectEqual(@as(u32, 0xcafe_babe), cpu.r[8]);
    try std.testing.expectEqual(@as(u32, 0xcafe_babe), cpu.r[9]);

    // Verify newly pre-decoded ADC/SBC, shifted ALU, media (SBFX/BFI/BFC/RBIT/SXTAB), UDIV/SDIV, and subtracted-offset LSL loads/stores
    cpu.r[15] = 0x1a00;
    cpu.r[0] = 0x2600;
    cpu.r[1] = 2; // index for [r0, -r1, lsl #2] -> 0x2600 - 8 = 0x25f8
    cpu.r[2] = 100;
    cpu.r[3] = 25;
    cpu.cpsr |= PsrFlags.C;
    // 0x1a00: adc r4, r2, #10             (0xe2a2400a) -> 100 + 10 + 1 = 111
    // 0x1a04: sbc r5, r4, r3              (0xe0c45003) -> 111 - 25 - 0 = 86
    // 0x1a08: add r6, r5, r2, lsr #2      (0xe0856122) -> 86 + (100 >> 2) = 111
    // 0x1a0c: sbfx r7, r0, #8, #8         (0xe7a77450) -> signExtend8((0x2600 >> 8) & 0xff) = 0x26 = 38
    // 0x1a10: bfi r7, r3, #8, #8          (0xe7cf7413) -> r7 = (25 << 8) | 38 = 0x1926
    // 0x1a14: bfc r7, #8, #4              (0xe7cb741f) -> clear bits 8..11 of 0x1926 -> 0x1026
    // 0x1a18: rbit r8, r1                 (0xe6ff8f31) -> bitReverse(2) = 0x4000_0000
    // 0x1a1c: sxtab r9, r2, r0, ror #8    (0xe6a29470) -> 100 + signExtend8(0x26) = 138
    // 0x1a20: udiv r10, r2, r3            (0xe73a_f312) -> 100 / 25 = 4
    // 0x1a24: str r9, [r0, -r1, lsl #2]   (0xe7009101) -> [0x25f8] = 138
    // 0x1a28: ldr r11, [r0, -r1, lsl #2]  (0xe710b101) -> r11 = 138
    const ext_prog = [_]u32{
        0xe2a2400a,
        0xe0c45003,
        0xe0856122,
        0xe7a77450,
        0xe7cf7413,
        0xe7cb741f,
        0xe6ff8f31,
        0xe6a29470,
        0xe73af312,
        0xe7009101,
        0xe710b101,
    };
    for (ext_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1a00 + i * 4 ..][0..4], inst, .little);
    }
    try std.testing.expectEqual(ArmOp.adc_imm_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[0]).op))));
    try std.testing.expectEqual(ArmOp.sbc_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[1]).op))));
    try std.testing.expectEqual(ArmOp.add_lsr_reg_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[2]).op))));
    try std.testing.expectEqual(ArmOp.sbfx_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[3]).op))));
    try std.testing.expectEqual(ArmOp.bfi_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[4]).op))));
    try std.testing.expectEqual(ArmOp.bfc_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[5]).op))));
    try std.testing.expectEqual(ArmOp.rbit_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[6]).op))));
    try std.testing.expectEqual(ArmOp.sxtab_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[7]).op))));
    try std.testing.expectEqual(ArmOp.udiv_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[8]).op))));
    try std.testing.expectEqual(ArmOp.str_reg_sub_lsl_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[9]).op))));
    try std.testing.expectEqual(ArmOp.ldr_reg_sub_lsl_al, @as(ArmOp, @fromBackingInt(@intCast(decodeArm32(ext_prog[10]).op))));

    _ = cpu.runSteps(&bus, ext_prog.len);
    try std.testing.expectEqual(@as(u32, 111), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 86), cpu.r[5]);
    try std.testing.expectEqual(@as(u32, 111), cpu.r[6]);
    try std.testing.expectEqual(@as(u32, 0x1026), cpu.r[7]);
    try std.testing.expectEqual(@as(u32, 0x4000_0000), cpu.r[8]);
    try std.testing.expectEqual(@as(u32, 138), cpu.r[9]);
    try std.testing.expectEqual(@as(u32, 4), cpu.r[10]);
    try std.testing.expectEqual(@as(u32, 138), cpu.r[11]);

    // Verify 32-bit ARM superinstruction fusion (movw_movt_al, subs_imm_bcond_al, cmp_imm_bcond_al, tst_imm_bcond_al)
    cpu.r[15] = 0x1b00;
    cpu.r[0] = 5;
    cpu.r[1] = 0;
    // 0x1b00: movw r2, #0x5678          (0xe3052678)
    // 0x1b04: movt r2, #0x1234          (0xe3412234) -> fused movw_movt_al: r2 = 0x12345678
    // 0x1b08: add r1, r1, #10           (0xe281100a) -> loop body: r1 += 10
    // 0x1b0c: subs r0, r0, #1           (0xe2500001)
    // 0x1b10: bne 0x1b08                (0x1afffffc) -> fused subs_imm_bcond_al
    // 0x1b14: cmp r1, #50               (0xe3510032)
    // 0x1b18: beq 0x1b24                (0x0a000001) -> fused cmp_imm_bcond_al (skips 0x1b1c and 0x1b20)
    // 0x1b1c: mov r2, #0                (0xe3a02000) -> skipped
    // 0x1b20: mov r2, #0                (0xe3a02000) -> skipped
    // 0x1b24: tst r2, #0x08             (0xe3120008)
    // 0x1b28: bne 0x1b30                (0x1a000000) -> fused tst_imm_bcond_al (skips 0x1b2c)
    // 0x1b2c: mov r1, #0                (0xe3a01000) -> skipped
    // 0x1b30: add r3, r1, #1            (0xe2813001) -> r3 = 51
    const fuse_prog = [_]u32{
        0xe3052678,
        0xe3412234,
        0xe281100a,
        0xe2500001,
        0x1afffffc,
        0xe3510032,
        0x0a000001,
        0xe3a02000,
        0xe3a02000,
        0xe3120008,
        0x1a000000,
        0xe3a01000,
        0xe2813001,
    };
    for (fuse_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1b00 + i * 4 ..][0..4], inst, .little);
    }
    try std.testing.expectEqual(ArmOp.movw_movt_al, @as(ArmOp, @fromBackingInt(@intCast(decodeAndFuseArm32(fuse_prog[0], ram[0x1000..].ptr, (0x1b00 & 0xfff) >> 2).op))));
    try std.testing.expectEqual(ArmOp.subs_imm_bcond_al, @as(ArmOp, @fromBackingInt(@intCast(decodeAndFuseArm32(fuse_prog[3], ram[0x1000..].ptr, (0x1b0c & 0xfff) >> 2).op))));
    try std.testing.expectEqual(ArmOp.cmp_imm_bcond_al, @as(ArmOp, @fromBackingInt(@intCast(decodeAndFuseArm32(fuse_prog[5], ram[0x1000..].ptr, (0x1b14 & 0xfff) >> 2).op))));
    try std.testing.expectEqual(ArmOp.tst_imm_bcond_al, @as(ArmOp, @fromBackingInt(@intCast(decodeAndFuseArm32(fuse_prog[9], ram[0x1000..].ptr, (0x1b24 & 0xfff) >> 2).op))));

    // Total dynamic instructions executed: 2 (movw+movt) + 5*3 (loop) + 2 (cmp+beq) + 2 (tst+bne) + 1 (add) = 22
    const fuse_ran = cpu.runSteps(&bus, 22);
    try std.testing.expectEqual(@as(usize, 22), fuse_ran);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 50), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 0x1234_5678), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 51), cpu.r[3]);

    // Verify ARM32 hot backward-branch loop triggers baseline x86-64 JIT compilation (.jit_trace)
    // Populate 1:1 SoftTLB32 for code page 0x1000 and data page 0x2000
    cpu.mmu.populateSoftTlb32(ram.len, 0x1000, 0x1000, Mmu.perm_priv_r | Mmu.perm_priv_x);
    cpu.mmu.populateSoftTlb32(ram.len, 0x2000, 0x2000, Mmu.perm_priv_r | Mmu.perm_priv_w);
    cpu.invalidateIcache();

    // 0x1c00: ldmia r4!, {r6, r7}   (0xe8b400c0)
    // 0x1c04: stmia r5!, {r6, r7}   (0xe8a500c0)
    // 0x1c08: add r1, r1, #7        (0xe2811007)
    // 0x1c0c: subs r0, r0, #1       (0xe2500001)
    // 0x1c10: bne 0x1c00            (0x1afffffa)
    // 0x1c14: add r2, r1, #1        (0xe2812001)
    const jit32_prog = [_]u32{
        0xe8b400c0,
        0xe8a500c0,
        0xe2811007,
        0xe2500001,
        0x1afffffa,
        0xe2812001,
    };
    for (jit32_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1c00 + i * 4 ..][0..4], inst, .little);
    }
    for (0..80) |i| {
        std.mem.writeInt(u32, ram[0x2000 + i * 4 ..][0..4], @intCast(0x100 + i), .little);
    }
    cpu.r[15] = 0x1c00;
    cpu.r[0] = 40;
    cpu.r[1] = 0;
    cpu.r[2] = 0;
    cpu.r[4] = 0x2000;
    cpu.r[5] = 0x2200;
    const jit32_ran = cpu.runSteps(&bus, 40 * 5 + 1);
    try std.testing.expectEqual(@as(usize, 201), jit32_ran);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 280), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 281), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 0x2140), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 0x2340), cpu.r[5]);
    try std.testing.expectEqual(@as(u32, 0x100), std.mem.readInt(u32, ram[0x2200..][0..4], .little));
    try std.testing.expectEqual(@as(u32, 0x14f), std.mem.readInt(u32, ram[0x233c..][0..4], .little));
    if (jit_mod.is_x86_64_linux) {
        const page_idx: usize = ((0x1000 >> 12) ^ (0x1000 >> 16) ^ (0x1000 >> 20)) & (icache_pages - 1);
        try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024 + ((0x1c00 & 0xfff) >> 2)].op))));
    }

    // Verify ARM32 hot function (BL/BX LR) compilation and return continuation compilation
    // Callee at 0x1d00 (4 instructions):
    // 0x1d00: add r1, r1, #5         (0xe2811005)
    // 0x1d04: add r1, r1, #4         (0xe2811004)
    // 0x1d08: sub r1, r1, #2         (0xe2411002)
    // 0x1d0c: bx lr                  (0xe12fff1e)
    // Caller at 0x1c40:
    // 0x1c40: bl 0x1d00              (0xeb00002e)
    // 0x1c44: subs r0, r0, #1        (0xe2500001)
    // 0x1c48: bne 0x1c40             (0x1afffffc)
    // 0x1c4c: add r2, r1, #1         (0xe2812001)
    const callee32_prog = [_]u32{
        0xe2811005,
        0xe2811004,
        0xe2411002,
        0xe12fff1e,
    };
    for (callee32_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1d00 + i * 4 ..][0..4], inst, .little);
    }
    const caller32_prog = [_]u32{
        0xeb00002e,
        0xe2500001,
        0x1afffffc,
        0xe2812001,
    };
    for (caller32_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1c40 + i * 4 ..][0..4], inst, .little);
    }
    cpu.invalidateIcache();
    cpu.r[15] = 0x1c40;
    cpu.r[0] = 40;
    cpu.r[1] = 0;
    cpu.r[2] = 0;
    const call32_ran = cpu.runSteps(&bus, 40 * 7 + 1);
    try std.testing.expectEqual(@as(usize, 281), call32_ran);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 280), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 281), cpu.r[2]);
    if (jit_mod.is_x86_64_linux) {
        const page_idx: usize = ((0x1000 >> 12) ^ (0x1000 >> 16) ^ (0x1000 >> 20)) & (icache_pages - 1);
        try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024 + ((0x1d00 & 0xfff) >> 2)].op))));
        try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024 + ((0x1c44 & 0xfff) >> 2)].op))));
    }

    // Verify ARM32 VFPv2/VFPv4 hot loop (VLDR.64 / VADD.F64 / VSTR.64) compiles to .jit_trace
    // Enable VFP (FPEXC.EN = 1, CPACR CP10/11 = 0b1111)
    cpu.vfp.fpexc = 1 << 30;
    cpu.mmu.cpacr = 0x00f0_0000;
    // 0x1c80: vldr d0, [r4]           (0xed940b00)
    // 0x1c84: vadd.f64 d1, d1, d0     (0xee311b00)
    // 0x1c88: vstr d1, [r5]           (0xed851b00)
    // 0x1c8c: subs r0, r0, #1         (0xe2500001)
    // 0x1c90: bne 0x1c80              (0x1afffffa)
    const vfp32_prog = [_]u32{
        0xed940b00,
        0xee311b00,
        0xed851b00,
        0xe2500001,
        0x1afffffa,
    };
    for (vfp32_prog, 0..) |inst, i| {
        std.mem.writeInt(u32, ram[0x1c80 + i * 4 ..][0..4], inst, .little);
    }
    std.mem.writeInt(u64, ram[0x2400..][0..8], @bitCast(@as(f64, 2.5)), .little);
    std.mem.writeInt(u64, ram[0x2408..][0..8], 0, .little);
    cpu.vfp.setDU64(0, 0);
    cpu.vfp.setDU64(1, @bitCast(@as(f64, 0.0)));
    cpu.invalidateIcache();
    cpu.r[15] = 0x1c80;
    cpu.r[0] = 40;
    cpu.r[4] = 0x2400;
    cpu.r[5] = 0x2408;
    const vfp32_ran = cpu.runSteps(&bus, 40 * 5);
    try std.testing.expectEqual(@as(usize, 200), vfp32_ran);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0]);
    try std.testing.expectEqual(@as(f64, 100.0), @as(f64, @bitCast(std.mem.readInt(u64, ram[0x2408..][0..8], .little))));
    if (jit_mod.is_x86_64_linux) {
        const page_idx: usize = ((0x1000 >> 12) ^ (0x1000 >> 16) ^ (0x1000 >> 20)) & (icache_pages - 1);
        try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024 + ((0x1c80 & 0xfff) >> 2)].op))));
    }

    // Verify 16-bit Thumb hot backward-branch loop compiles to .jit_trace
    // 0x1e00: adds r1, #3             (0x3103)
    // 0x1e02: str r1, [r4, #0]        (0x6021)
    // 0x1e04: subs r0, #1             (0x3801)
    // 0x1e06: bne 0x1e00 (-8)         (0xd1fb)
    // 0x1e08: adds r2, r1, #1         (0x1c4a)
    const thumb_jit_prog = [_]u16{
        0x3103,
        0x6021,
        0x3801,
        0xd1fb,
        0x1c4a,
    };
    for (thumb_jit_prog, 0..) |inst16, i| {
        std.mem.writeInt(u16, ram[0x1e00 + i * 2 ..][0..2], inst16, .little);
    }
    cpu.invalidateIcache();
    cpu.cpsr |= PsrFlags.T;
    cpu.r[15] = 0x1e00;
    cpu.r[0] = 40;
    cpu.r[1] = 0;
    cpu.r[2] = 0;
    cpu.r[4] = 0x2500;
    const thumb_ran = cpu.runSteps(&bus, 40 * 4 + 1);
    try std.testing.expectEqual(@as(usize, 161), thumb_ran);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 120), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 121), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 120), std.mem.readInt(u32, ram[0x2500..][0..4], .little));
    if (jit_mod.is_x86_64_linux) {
        const tpage_idx = Cpu.thumbIcachePageIdx(0x1000);
        try std.testing.expectEqual(ThumbOp.jit_trace, cpu.thumb_icache[tpage_idx * 2048 + ((0x1e00 & 0xfff) >> 1)].op);
    }
}

test "ARM1176 runs glibc's ARMv6 strlen (LDRD post-index, UQSUB8, REV, CLZ)" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);

    // strlen from Raspbian trixie's armhf ld.so (glibc sysdeps/arm/armv6/strlen.S)
    const strlen_code = [_]u32{
        0xe5d02000,
        0xe2003007,
        0xe1a01000,
        0xe263300f,
        0xe3520000,
        0x0a000016,
        0xe5f02001,
        0xe2533001,
        0x13520000,
        0x1afffffb,
        0xe3520000,
        0x0a000010,
        0xe2800001,
        0xe0c020d8,
        0xe59fc03c,
        0xf5d0f040,
        0xe66c2ff2,
        0xe66c3ff3,
        0xf5d0f080,
        0xe1933002,
        0x00c020d8,
        0x0afffff9,
        0xe3520000,
        0xe2400004,
        0x01a02003,
        0x12400004,
        0xe6bf2f32,
        0xe16f2f12,
        0xe08001a2,
        0xe0400001,
        0xe12fff1e,
        0x01010101,
    };
    const strings = [_][]const u8{ "cannot open shared object file", "libresolv.so.2", "a", "", "0123456789abcdefghijklmnopqrstuvwxyz" };
    for (strings) |s| {
        for (0..8) |alignment| {
            @memset(ram, 0x55);
            for (strlen_code, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
            // The caller returns to an infinite loop at 0x1800
            std.mem.writeInt(u32, ram[0x1800..][0..4], 0xeafffffe, .little);
            const addr = 0x4000 + alignment;
            @memcpy(ram[addr .. addr + s.len], s);
            ram[addr + s.len] = 0;

            var bus: TestBus = .{ .ram = ram };
            var cpu: Arm1176(TestBus) = .{};
            cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
            cpu.r[0] = @intCast(addr);
            cpu.r[14] = 0x1800;
            var steps: usize = 0;
            while (cpu.r[15] != 0x1800 and steps < 1000) : (steps += 1) _ = cpu.runSteps(&bus, 1);
            std.testing.expectEqual(@as(u32, @intCast(s.len)), cpu.r[0]) catch |err| {
                std.debug.print("strlen(\"{s}\") at +{d}\n", .{ s, alignment });
                return err;
            };
        }
    }
}

test "ARM1176 unaligned word and halfword access with SCTLR.U" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    for (ram, 0..) |*b, i| b.* = @truncate(i);

    // 0x1000: ldr r2, [r0]           0x1004: ldr r3, [r0, #4]      0x1008: ldr r4, [r0], #4
    // 0x100c: ldr r5, [r0, r1]       0x1010: ldrh r6, [r0, #1]     0x1014: ldr r7, [r0, #8]!
    const prog = [_]u32{ 0xe5902000, 0xe5903004, 0xe4904004, 0xe7905001, 0xe1d060b1, 0xe5b07008 };
    for (0..4) |alignment| {
        for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
        var bus: TestBus = .{ .ram = ram };
        var cpu: Arm1176(TestBus) = .{};
        cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
        cpu.mmu.sctlr |= 1 << 22;
        const base: u32 = 0x4001 + @as(u32, @intCast(alignment));
        cpu.r[0] = base;
        cpu.r[1] = 3;
        _ = cpu.runSteps(&bus, prog.len);
        const at = struct {
            fn word(r: []const u8, a: u32) u32 {
                return std.mem.readInt(u32, r[a..][0..4], .little);
            }
        };
        try std.testing.expectEqual(at.word(ram, base), cpu.r[2]);
        try std.testing.expectEqual(at.word(ram, base + 4), cpu.r[3]);
        try std.testing.expectEqual(at.word(ram, base), cpu.r[4]);
        try std.testing.expectEqual(at.word(ram, base + 4 + 3), cpu.r[5]);
        try std.testing.expectEqual(@as(u32, std.mem.readInt(u16, ram[base + 5 ..][0..2], .little)), cpu.r[6]);
        try std.testing.expectEqual(at.word(ram, base + 12), cpu.r[7]);
        try std.testing.expectEqual(base + 12, cpu.r[0]);
    }
}

test "ARM1176 SETEND switches data accesses to big-endian" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);
    @memcpy(ram[0x4000..0x4010], &[_]u8{ 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x00 });

    // 0x1000: setend be                0x1004: ldr r1, [r0]            0x1008: ldrh r2, [r0, #2]
    // 0x100c: ldrd r4, r5, [r0]        0x1010: ldm r0, {r6, r7, r8}    0x1014: str r1, [r0, #16]
    // 0x1018: setend le                0x101c: ldr r9, [r0]            0x1020: ldr r10, [r0, #16]
    // 0x1024: b .
    const prog = [_]u32{ 0xf1010200, 0xe5901000, 0xe1d020b2, 0xe1c040d0, 0xe89001c0, 0xe5801010, 0xf1010000, 0xe5909000, 0xe590a010, 0xeafffffe };
    for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);

    var bus: TestBus = .{ .ram = ram };
    var cpu: Arm1176(TestBus) = .{};
    cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
    cpu.r[0] = 0x4000;
    var steps: usize = 0;
    while (cpu.r[15] != 0x1024 and steps < 100) : (steps += 1) _ = cpu.runSteps(&bus, 1);

    try std.testing.expectEqual(@as(u32, 0x1122_3344), cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 0x3344), cpu.r[2]);
    try std.testing.expectEqual(@as(u32, 0x1122_3344), cpu.r[4]);
    try std.testing.expectEqual(@as(u32, 0x5566_7788), cpu.r[5]);
    try std.testing.expectEqual(@as(u32, 0x1122_3344), cpu.r[6]);
    try std.testing.expectEqual(@as(u32, 0x99aa_bbcc), cpu.r[8]);
    // Stored big-endian, then read back little-endian after SETEND LE
    try std.testing.expectEqualSlices(u8, &[_]u8{ 0x11, 0x22, 0x33, 0x44 }, ram[0x4010..0x4014]);
    try std.testing.expectEqual(@as(u32, 0x4433_2211), cpu.r[9]);
    try std.testing.expectEqual(@as(u32, 0x4433_2211), cpu.r[10]);
    try std.testing.expectEqual(@as(u32, 0), cpu.cpsr & PsrFlags.E);
}

test "ARM1176 big-endian exclusives and Thumb SETEND" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const pattern = [_]u8{ 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x00 };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);

    // ARM: setend be; ldrex r1, [r0]; add r1, #1; strex r2, r1, [r0]; add r7, r0, #8;
    // ldrexd r4, r5, [r7]; add r4, #1; strexd r6, r4, r5, [r7]; setend le; ldr r3, [r0]; b .
    {
        @memset(ram, 0);
        @memcpy(ram[0x4000..0x4010], &pattern);
        const prog = [_]u32{ 0xf1010200, 0xe1901f9f, 0xe2811001, 0xe1802f91, 0xe2807008, 0xe1b74f9f, 0xe2844001, 0xe1a76f94, 0xf1010000, 0xe5903000, 0xeafffffe };
        for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
        var bus: TestBus = .{ .ram = ram };
        var cpu: Arm1176(TestBus) = .{};
        cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
        cpu.r[0] = 0x4000;
        // Long slices: SETEND must leave the pre-decoded loop part-way through
        for (0..4) |_| _ = cpu.runSteps(&bus, 500);
        try std.testing.expectEqual(@as(u32, 0x1028), cpu.r[15]);

        try std.testing.expectEqual(@as(u32, 0x1122_3345), cpu.r[1]);
        try std.testing.expectEqual(@as(u32, 0), cpu.r[2]); // STREX succeeded
        try std.testing.expectEqual(@as(u32, 0), cpu.r[6]); // STREXD succeeded
        try std.testing.expectEqual(@as(u32, 0xddee_ff00), cpu.r[5]);
        try std.testing.expectEqualSlices(u8, &[_]u8{ 0x11, 0x22, 0x33, 0x45 }, ram[0x4000..0x4004]);
        try std.testing.expectEqualSlices(u8, &[_]u8{ 0x99, 0xaa, 0xbb, 0xcd, 0xdd, 0xee, 0xff, 0x00 }, ram[0x4008..0x4010]);
        try std.testing.expectEqual(@as(u32, 0x4533_2211), cpu.r[3]);
    }

    // Thumb: setend be; ldr r1, [r0]; ldrh r2, [r0, #2]; str r1, [r0, #16]; push {r1, r2};
    // pop {r4, r5}; setend le; ldr r3, [r0]; b .
    {
        @memset(ram, 0);
        @memcpy(ram[0x4000..0x4010], &pattern);
        const prog = [_]u16{ 0xb658, 0x6801, 0x8842, 0x6101, 0xb406, 0xbc30, 0xb650, 0x6803, 0xe7fe };
        for (prog, 0..) |inst, i| std.mem.writeInt(u16, ram[0x1100 + i * 2 ..][0..2], inst, .little);
        var bus: TestBus = .{ .ram = ram };
        var cpu: Arm1176(TestBus) = .{};
        cpu.initReset(0x1100, 0, 0xffffffff, 0x2000);
        cpu.cpsr |= PsrFlags.T;
        cpu.r[0] = 0x4000;
        cpu.r[13] = 0x8000;
        for (0..4) |_| _ = cpu.runSteps(&bus, 500);
        try std.testing.expectEqual(@as(u32, 0x1110), cpu.r[15]);

        try std.testing.expectEqual(@as(u32, 0x1122_3344), cpu.r[1]);
        try std.testing.expectEqual(@as(u32, 0x3344), cpu.r[2]);
        try std.testing.expectEqualSlices(u8, &[_]u8{ 0x11, 0x22, 0x33, 0x44 }, ram[0x4010..0x4014]);
        try std.testing.expectEqualSlices(u8, &[_]u8{ 0x11, 0x22, 0x33, 0x44, 0x00, 0x00, 0x33, 0x44 }, ram[0x7ff8..0x8000]);
        try std.testing.expectEqual(@as(u32, 0x1122_3344), cpu.r[4]);
        try std.testing.expectEqual(@as(u32, 0x3344), cpu.r[5]);
        try std.testing.expectEqual(@as(u32, 0x4433_2211), cpu.r[3]);
        try std.testing.expectEqual(@as(u32, 0), cpu.cpsr & PsrFlags.E);
    }
}

test "ARM1176 Thumb CPSIE/CPSID mask and unmask exceptions" {
    const TestBus = struct {
        ram: []u8,
        irq: bool = false,
        pub fn hasPendingIrq(self: *const @This()) bool {
            return self.irq;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);
    // 0x1100: cpsid if; cpsid a; cpsie i; nop; b .
    const prog = [_]u16{ 0xb673, 0xb674, 0xb662, 0x46c0, 0xe7fe };
    for (prog, 0..) |inst, i| std.mem.writeInt(u16, ram[0x1100 + i * 2 ..][0..2], inst, .little);
    // IRQ vector: b .
    std.mem.writeInt(u32, ram[0x18..][0..4], 0xeafffffe, .little);

    var bus: TestBus = .{ .ram = ram };
    var cpu: Arm1176(TestBus) = .{};
    cpu.initReset(0x1100, 0, 0xffffffff, 0x2000);
    cpu.cpsr = (cpu.cpsr & ~(PsrFlags.I | PsrFlags.F | PsrFlags.A)) | PsrFlags.T;

    _ = cpu.runSteps(&bus, 1);
    try std.testing.expectEqual(PsrFlags.I | PsrFlags.F, cpu.cpsr & (PsrFlags.A | PsrFlags.I | PsrFlags.F));
    _ = cpu.runSteps(&bus, 1);
    try std.testing.expectEqual(PsrFlags.A | PsrFlags.I | PsrFlags.F, cpu.cpsr & (PsrFlags.A | PsrFlags.I | PsrFlags.F));

    // With an IRQ pending, unmasking takes it before the next instruction
    bus.irq = true;
    _ = cpu.runSteps(&bus, 1);
    try std.testing.expectEqual(@as(u32, @backingInt(Mode.irq)), cpu.cpsr & PsrFlags.MODE_MASK);
    try std.testing.expectEqual(@as(u32, 0x18), cpu.r[15]);
    try std.testing.expectEqual(@as(u32, 0), cpu.cpsr & PsrFlags.T);
    try std.testing.expectEqual(PsrFlags.A | PsrFlags.F, cpu.getSpsr() & (PsrFlags.A | PsrFlags.I | PsrFlags.F));

    // In User mode CPS has no effect
    var user: Arm1176(TestBus) = .{};
    bus.irq = false;
    user.initReset(0x1100, 0, 0xffffffff, 0x2000);
    user.setCpsr(@backingInt(Mode.usr) | PsrFlags.T);
    _ = user.runSteps(&bus, 1);
    try std.testing.expectEqual(@as(u32, 0), user.cpsr & (PsrFlags.A | PsrFlags.I | PsrFlags.F));
    try std.testing.expectEqual(@as(u32, 0x1102), user.r[15]);
}

test "ARM1176 SMLALD and SMLSLD accumulate dual 16-bit products into 64 bits" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);
    // smlald r2, r3, r0, r1; smlaldx r4, r5, r0, r1; smlsld r6, r7, r0, r1; smlsldx r8, r9, r0, r1;
    // smlsldx r10, r11, r0, r1; then an unallocated signed multiply (op1 = 010)
    const prog = [_]u32{ 0xe7432110, 0xe7454130, 0xe7476150, 0xe7498170, 0xe74ba170, 0xe7201110, 0xeafffffe };
    for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
    std.mem.writeInt(u32, ram[0x04..][0..4], 0xeafffffe, .little); // Undefined Instruction vector: b .

    var bus: TestBus = .{ .ram = ram };
    var cpu: Arm1176(TestBus) = .{};
    cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
    cpu.r[0] = 0x0003_fffe; // Rn: high 3, low -2
    cpu.r[1] = 0xfffb_0007; // Rm: high -5, low 7
    inline for (.{ 2, 4, 6, 8 }) |lo| {
        cpu.r[lo] = 0xffff_fff0;
        cpu.r[lo + 1] = 1;
    }
    cpu.r[10] = 0;
    cpu.r[11] = 0;
    _ = cpu.runSteps(&bus, prog.len - 1);

    const pair = struct {
        fn get(c: *const Arm1176(TestBus), lo: usize) u64 {
            return (@as(u64, c.r[lo + 1]) << 32) | c.r[lo];
        }
    };
    try std.testing.expectEqual(@as(u64, 0x1_ffff_ffd3), pair.get(&cpu, 2)); // -2*7 + 3*-5 = -29
    try std.testing.expectEqual(@as(u64, 0x2_0000_000f), pair.get(&cpu, 4)); // -2*-5 + 3*7 = 31
    try std.testing.expectEqual(@as(u64, 0x1_ffff_fff1), pair.get(&cpu, 6)); // -14 - -15 = 1
    try std.testing.expectEqual(@as(u64, 0x1_ffff_ffe5), pair.get(&cpu, 8)); // 10 - 21 = -11
    try std.testing.expectEqual(@as(u64, 0xffff_ffff_ffff_fff5), pair.get(&cpu, 10));
    try std.testing.expectEqual(@as(u32, @backingInt(Mode.und)), cpu.cpsr & PsrFlags.MODE_MASK);
    try std.testing.expectEqual(@as(u32, 0x04), cpu.r[15]);
}

test "Cortex-A53 AArch32 CRC32 and CRC32C instructions" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };

    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    @memset(ram, 0);
    // crc32w r0, r0, r2; crc32w r0, r0, r3; crc32b r0, r0, r4; crc32cw r1, r1, r2; crc32cw r1, r1, r3;
    // crc32cb r1, r1, r4; crc32h r5, r6, r7; b .
    const prog = [_]u32{ 0xe1400042, 0xe1400043, 0xe1000044, 0xe1411242, 0xe1411243, 0xe1011244, 0xe1265047, 0xeafffffe };
    for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
    std.mem.writeInt(u32, ram[0x04..][0..4], 0xeafffffe, .little); // Undefined Instruction vector: b .

    // The instructions update a CRC without the conventional inversions, so the standard check
    // values of "123456789" come from starting at all-ones and inverting the result.
    var bus: TestBus = .{ .ram = ram };
    var cpu: Arm1176(TestBus) = .{};
    cpu.initReset(0x1000, 0, 0xffffffff, 0x2000);
    cpu.mmu.is_cortex_a53 = true;
    cpu.r[0] = 0xffff_ffff;
    cpu.r[1] = 0xffff_ffff;
    cpu.r[2] = std.mem.readInt(u32, "1234", .little);
    cpu.r[3] = std.mem.readInt(u32, "5678", .little);
    cpu.r[4] = 0xffff_ff00 | '9'; // only the low byte is used
    cpu.r[6] = 0x1234_5678;
    cpu.r[7] = 0xffff_abcd; // only the low halfword is used
    _ = cpu.runSteps(&bus, prog.len - 1);
    try std.testing.expectEqual(@as(u32, 0xcbf4_3926), ~cpu.r[0]);
    try std.testing.expectEqual(@as(u32, 0xe306_9283), ~cpu.r[1]);
    try std.testing.expectEqual(@as(u32, 0x5abe_c668), cpu.r[5]);

    // The ARM1176 has no CRC32 instructions
    var v6: Arm1176(TestBus) = .{};
    v6.initReset(0x1000, 0, 0xffffffff, 0x2000);
    _ = v6.runSteps(&bus, 1);
    try std.testing.expectEqual(@as(u32, @backingInt(Mode.und)), v6.cpsr & PsrFlags.MODE_MASK);
    try std.testing.expectEqual(@as(u32, 0x04), v6.r[15]);
}

test "ARM32 JIT traces run media, CRC32 and saturating instructions through the interpreter" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;

    // loop: uadd8 r6, r6, r7; sel r8, r6, r7; uqsub8 r10, r6, r7; crc32w r9, r9, r6;
    //       qadd r12, r12, r7; smlabb r11, r6, r7, r11; subs r0, r0, #1; bne loop
    const prog = [_]u32{ 0xe6566f97, 0xe6868fb7, 0xe666aff7, 0xe1499046, 0xe107c05c, 0xe10bb786, 0xe2500001, 0x1afffff7, 0xeafffffe };
    const iterations = 40;

    const Result = struct { r: [16]u32, cpsr: u32 };
    var results: [2]Result = undefined;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    for (0..2) |run| {
        @memset(ram, 0);
        for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
        var bus: TestBus = .{ .ram = ram };
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = true;
        cpu.setCpsr(0x10); // user mode
        cpu.r[0] = iterations;
        cpu.r[6] = 0x1234_5678;
        cpu.r[7] = 0x80c0_f001;
        cpu.r[9] = 0xffff_ffff;
        cpu.r[11] = 0x10;
        cpu.r[12] = 0x7000_0000;
        if (run == 0) {
            // With the JIT: the loop is hot and compiles to a trace
            var steps: usize = 0;
            while (cpu.r[15] != 0x1020 and steps < 100) : (steps += 1) _ = cpu.runSteps(&bus, 64);
            if (jit_mod.is_x86_64_linux) {
                const page_idx: usize = ((0x1000 >> 12) ^ (0x1000 >> 16) ^ (0x1000 >> 20)) & (icache_pages - 1);
                try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024].op))));
            }
        } else {
            // Without: one instruction at a time through the interpreter
            while (cpu.r[15] != 0x1020) cpu.stepOne(&bus);
        }
        results[run] = .{ .r = cpu.r, .cpsr = cpu.cpsr };
    }

    try std.testing.expectEqual(@as(u32, 0), results[0].r[0]);
    try std.testing.expect((results[1].cpsr & PsrFlags.Q) != 0); // QADD saturated
    try std.testing.expectEqualSlices(u32, results[1].r[0..13], results[0].r[0..13]);
    try std.testing.expectEqual(results[1].cpsr, results[0].cpsr);
}

test "ARM32 JIT traces run Advanced SIMD and VFP instructions through the interpreter, trapping while VFP is off" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;

    // loop: vld1.8 {d0}, [r4]!; vadd.i8 d1, d1, d0; uadd8 r6, r6, r7; sel r8, r6, r7;
    //       crc32w r9, r9, r6; vmov.u8 r11, d1[3]; vcvtb.f32.f16 s4, s2; subs r0, r0, #1; bne loop
    const prog = [_]u32{ 0xf424070d, 0xf2011800, 0xe6566f97, 0xe6868fb7, 0xe1499046, 0xeed1bb70, 0xeeb22a41, 0xe2500001, 0x1afffff6, 0xeafffffe };
    const iterations = 40;

    const Result = struct { r: [16]u32, cpsr: u32, s: [64]u32 };
    var results: [2]Result = undefined;
    var rams: [2][]u8 = undefined;
    for (0..2) |run| {
        const ram = try allocator.alloc(u8, 64 * 1024);
        rams[run] = ram;
        for (ram, 0..) |*b, i| b.* = @truncate(i *% 37 +% 11);
        for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
        for (0..8) |i| std.mem.writeInt(u32, ram[i * 4 ..][0..4], 0xeafffffe, .little);
        var bus: TestBus = .{ .ram = ram };
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = true;
        cpu.vfp.is_vfpv4 = true;
        cpu.mmu.cpacr = 0xf << 20;
        cpu.vfp.fpexc = 1 << 30;
        cpu.r[0] = iterations;
        cpu.r[4] = 0x3000;
        cpu.r[6] = 0x1234_5678;
        cpu.r[7] = 0x80c0_f001;
        cpu.r[9] = 0xffff_ffff;
        cpu.vfp.setDU64(1, 0x0102_0304_0506_3c00);
        if (run == 0) {
            // With the JIT: the loop is hot and compiles to a trace
            var steps: usize = 0;
            cpu.setCpsr(0x10); // user mode
            var trapped = false;
            while (cpu.r[15] != 0x1024 and steps < 400) : (steps += 1) {
                _ = cpu.runSteps(&bus, 16);
                // Lazy VFP context switching: disable VFP part-way, then service the trap as the kernel does
                if (!trapped and cpu.r[0] <= iterations - 20) {
                    cpu.vfp.fpexc = 0;
                    trapped = true;
                }
                if (cpu.mode() == .und) {
                    cpu.vfp.fpexc = 1 << 30;
                    const ret = cpu.r[14] -% 4;
                    cpu.setCpsr(cpu.getSpsr());
                    cpu.r[15] = ret;
                }
            }
            if (jit_mod.is_x86_64_linux) {
                const page_idx: usize = ((0x1000 >> 12) ^ (0x1000 >> 16) ^ (0x1000 >> 20)) & (icache_pages - 1);
                try std.testing.expectEqual(ArmOp.jit_trace, @as(ArmOp, @fromBackingInt(@intCast(cpu.icache[page_idx * 1024].op))));
            }
        } else {
            // Without: one instruction at a time through the interpreter
            cpu.setCpsr(0x10);
            while (cpu.r[15] != 0x1024) cpu.stepOne(&bus);
        }
        results[run] = .{ .r = cpu.r, .cpsr = cpu.cpsr, .s = cpu.vfp.s };
    }
    defer for (rams) |ram| allocator.free(ram);

    try std.testing.expectEqual(@as(u32, 0), results[0].r[0]);
    try std.testing.expectEqual(@as(u32, 0x3000 + iterations * 8), results[0].r[4]);
    try std.testing.expectEqualSlices(u32, results[1].r[0..13], results[0].r[0..13]);
    try std.testing.expectEqual(results[1].cpsr, results[0].cpsr);
    try std.testing.expectEqualSlices(u32, &results[1].s, &results[0].s);
}

test "the Cortex-A53 runs Thumb-2: wide instructions, IT blocks, CBNZ, BL and CRC32" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    // movw/movt r0; mov.w r1, #3; cmp r1, #3; ite eq; addeq r2, r1, #1; movne r2, #9;
    // udiv r4, r0, r1; mov.w r5, #0; crc32b r5, r5, r1; ubfx r6, r0, #8, #8; ldr.w r7, lit;
    // mov.w r3, #0; bl func; cbnz r3, done; movs r9, #1; done: b .; func: mov.w r3, #7; bx lr
    const prog = [_]u16{
        0xf245, 0x6078, 0xf2c1, 0x2034, 0xf04f, 0x0103, 0x2903, 0xbf0c, 0x1c4a, 0x2209,
        0xfbb0, 0xf4f1, 0xf04f, 0x0500, 0xfac5, 0xf581, 0xf3c0, 0x2607, 0xf8df, 0x7018,
        0xf04f, 0x0300, 0xf000, 0xf804, 0xb90b, 0xf05f, 0x0901, 0xe7fe, 0xf04f, 0x0307,
        0x4770, 0xbf00, 0xf00d, 0xcafe,
    };
    for ([_]bool{ false, true }) |batched| {
        const ram = try allocator.alloc(u8, 64 * 1024);
        defer allocator.free(ram);
        @memset(ram, 0);
        for (prog, 0..) |hw, i| std.mem.writeInt(u16, ram[0x1000 + i * 2 ..][0..2], hw, .little);
        for (0..8) |i| std.mem.writeInt(u32, ram[i * 4 ..][0..4], 0xeafffffe, .little);
        var bus: TestBus = .{ .ram = ram };
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = true;
        cpu.cpsr |= PsrFlags.T;
        if (batched) {
            _ = cpu.runSteps(&bus, 200);
        } else {
            for (0..40) |_| cpu.stepOne(&bus);
        }
        try std.testing.expectEqual(Mode.svc, cpu.mode());
        try std.testing.expect(cpu.isThumb());
        try std.testing.expectEqual(@as(u32, 0x1036), cpu.r[15]);
        try std.testing.expectEqual(@as(u32, 0x1234_5678), cpu.r[0]);
        try std.testing.expectEqual(@as(u32, 4), cpu.r[2]); // the IT block's "then"
        try std.testing.expectEqual(@as(u32, 0x1234_5678 / 3), cpu.r[4]);
        try std.testing.expectEqual(dec.crc32(0, 3, 1, false), cpu.r[5]);
        try std.testing.expectEqual(@as(u32, 0x56), cpu.r[6]);
        try std.testing.expectEqual(@as(u32, 0xcafe_f00d), cpu.r[7]);
        try std.testing.expectEqual(@as(u32, 7), cpu.r[3]);
        try std.testing.expectEqual(@as(u32, 0), cpu.r[9]); // CBNZ branched over it
        try std.testing.expectEqual(@as(u32, 0x1031), cpu.r[14]);
        try std.testing.expectEqual(@as(u32, 0), cpu.cpsr & Cpu.it_mask);
    }
}

test "the Cortex-A53 runs Armv8's VSEL and VRINTA in ARM state; the ARM1176 does not have them" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    // vselge.f32 s2, s0, s1; vrinta.f32 s3, s0; b .
    const prog = [_]u32{ 0xfe201a20, 0xfef81a40, 0xeafffffe };
    for ([_]bool{ true, false }) |a53| {
        const ram = try allocator.alloc(u8, 64 * 1024);
        defer allocator.free(ram);
        @memset(ram, 0);
        for (prog, 0..) |inst, i| std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], inst, .little);
        for (0..8) |i| std.mem.writeInt(u32, ram[i * 4 ..][0..4], 0xeafffffe, .little);
        var bus: TestBus = .{ .ram = ram };
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = a53;
        cpu.vfp.is_vfpv4 = a53;
        cpu.mmu.cpacr = 0xf << 20;
        cpu.vfp.fpexc = 1 << 30;
        cpu.vfp.setS(0, 2.5);
        cpu.vfp.setS(1, -1.0);
        cpu.stepOne(&bus);
        if (!a53) {
            try std.testing.expectEqual(Mode.und, cpu.mode());
            continue;
        }
        cpu.stepOne(&bus);
        try std.testing.expectEqual(@as(f32, 2.5), cpu.vfp.getS(2)); // GE holds with the flags clear
        try std.testing.expectEqual(@as(f32, 3.0), cpu.vfp.getS(3)); // ties away from zero
    }
}

test "MSR and MRS leave CPSR's execution state alone, as a Thumb-2 kernel needs" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);

    // A Thumb-2 kernel's `cpu_init` walks the processor modes to give each one its stack:
    //   movs r3, #0xd2 | movs r2, #0xd7 | movs r1, #0xdb | movs r0, #0xd1
    //   msr CPSR_c, r3 | add.w lr, r4, #0  | mov sp, lr     -- IRQ
    //   msr CPSR_c, r2 | add.w lr, r4, #16 | mov sp, lr     -- abort
    //   msr CPSR_c, r1 | add.w lr, r4, #32 | mov sp, lr     -- undefined
    //   msr CPSR_c, r0                                      -- FIQ
    // Not one of those mode bytes has the T bit set, and the core has to go on executing Thumb all
    // the same: `MSR` does not write CPSR's execution state, only an exception return does. Writing
    // it leaves the halfwords after the first `msr` to be decoded as ARM, which traps as an
    // undefined instruction -- and that early in a boot the vector for it is not mapped yet, so the
    // kernel spins in the abort vector having said nothing at all.
    const thumb_prog = [_]u16{
        0x23d2, 0x22d7, 0x21db, 0x20d1,
        0xf383, 0x8100, 0xf104, 0x0e00,
        0x46f5, 0xf382, 0x8100, 0xf104,
        0x0e10, 0x46f5, 0xf381, 0x8100,
        0xf104, 0x0e20, 0x46f5, 0xf380,
        0x8100, 0xf3ef, 0x8000, 0xe7fe,
    };
    @memset(ram, 0);
    for (thumb_prog, 0..) |hw, i| std.mem.writeInt(u16, ram[0x1000 + i * 2 ..][0..2], hw, .little);
    // The vectors branch to themselves, as a kernel's do once it has them: a core that falls into
    // one stays there, which is what the failure looked like.
    for (0..8) |i| std.mem.writeInt(u32, ram[i * 4 ..][0..4], 0xeafffffe, .little);
    var bus: TestBus = .{ .ram = ram };
    const cpu = try allocator.create(Cpu);
    defer allocator.destroy(cpu);
    cpu.* = .{};
    cpu.initReset(0x1000, 0, 0, 0);
    cpu.mmu.is_cortex_a53 = true;
    cpu.cpsr |= PsrFlags.T;
    cpu.r[4] = 0x2000;
    for (0..15) |_| cpu.stepOne(&bus);
    try std.testing.expect(cpu.isThumb());
    try std.testing.expectEqual(Mode.fiq, cpu.mode());
    try std.testing.expectEqual(@as(u32, 0x102e), cpu.r[15]);
    // The last of those is the `mrs r0, cpsr` an exception vector starts with, and what it reads
    // back has no state in it: the mode is there to be flipped to the one the handler wants, and
    // the T bit reads as zero so that flipping it names Thumb -- the core being in Thumb either way.
    try std.testing.expectEqual(@as(u32, @backingInt(Mode.fiq)), cpu.r[0] & PsrFlags.MODE_MASK);
    try std.testing.expectEqual(@as(u32, 0), cpu.r[0] & Cpu.exec_state_mask);
    // The stacks it gave the modes it passed through, by going back to each. FIQ's own is still
    // zero: `cpu_init` leaves that one to the code that uses it.
    try std.testing.expectEqual(@as(u32, 0), cpu.r[13]);
    for ([_]struct { mode: u32, sp: u32 }{
        .{ .mode = 0xd2, .sp = 0x2000 },
        .{ .mode = 0xd7, .sp = 0x2010 },
        .{ .mode = 0xdb, .sp = 0x2020 },
    }) |want| {
        cpu.switchMode(@truncate(want.mode & 0x1f));
        try std.testing.expectEqual(want.sp, cpu.r[13]);
    }

    // And in ARM state it is the other way about: an `MSR CPSR_fsxc` of all ones sets every flag
    // and mask and the mode, and still leaves T clear and the IT state empty.
    @memset(ram, 0);
    // mvn r0, #0 | msr CPSR_fsxc, r0 | b .
    for ([_]u32{ 0xe3e00000, 0xe12ff000, 0xeafffffe }, 0..) |w, i| {
        std.mem.writeInt(u32, ram[0x1000 + i * 4 ..][0..4], w, .little);
    }
    const arm_cpu = try allocator.create(Cpu);
    defer allocator.destroy(arm_cpu);
    arm_cpu.* = .{};
    arm_cpu.initReset(0x1000, 0, 0, 0);
    arm_cpu.mmu.is_cortex_a53 = true;
    for (0..2) |_| arm_cpu.stepOne(&bus);
    try std.testing.expect(!arm_cpu.isThumb());
    try std.testing.expectEqual(@as(u32, 0), arm_cpu.cpsr & Cpu.it_mask);
    try std.testing.expectEqual(PsrFlags.I, arm_cpu.cpsr & PsrFlags.I);
    try std.testing.expectEqual(@as(u32, 0x1f), arm_cpu.cpsr & PsrFlags.MODE_MASK);
}

test "an exception is entered in the state SCTLR.TE asks for" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    var bus: TestBus = .{ .ram = ram };

    // A Thumb-2 kernel writes its vectors in Thumb and sets SCTLR.TE to say so, every exception
    // then being entered in Thumb state. One entered in ARM reads that vector as an ARM word and
    // branches into nothing. A kernel whose vectors are ARM leaves TE clear and gets ARM state.
    for ([_]bool{ false, true }) |thumb_vectors| {
        @memset(ram, 0);
        std.mem.writeInt(u32, ram[0x1000..][0..4], 0xe7f000f0, .little); // a permanently undefined word
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = true;
        if (thumb_vectors) cpu.mmu.sctlr |= (1 << 30);
        cpu.stepOne(&bus);
        try std.testing.expectEqual(Mode.und, cpu.mode());
        try std.testing.expectEqual(@as(u32, 0x04), cpu.r[15]); // the undefined-instruction vector
        try std.testing.expectEqual(thumb_vectors, cpu.isThumb());
    }
}

test "a data-processing write to PC interworks on an ARMv7 core" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    var bus: TestBus = .{ .ram = ram };

    // Writing PC from a data-processing instruction is ALUWritePC: from ARMv7 on it interworks in
    // ARM state, so the result's low bit picks the instruction set, while an ARMv6 core branches
    // and stays in ARM. A zImage leans on the ARMv7 reading at its very first branch, entering
    // Thumb with `sub pc, pc, #3` -- a core that drops the bit reads the magic numbers that
    // follow as ARM instructions and never saves the machine ID or the device tree it was handed.
    for ([_]bool{ false, true }) |armv7| {
        @memset(ram, 0);
        std.mem.writeInt(u32, ram[0x1000..][0..4], 0xe24ff003, .little); // sub pc, pc, #3
        const cpu = try allocator.create(Cpu);
        defer allocator.destroy(cpu);
        cpu.* = .{};
        cpu.initReset(0x1000, 0, 0, 0);
        cpu.mmu.is_cortex_a53 = armv7;
        cpu.stepOne(&bus);
        try std.testing.expectEqual(@as(u32, 0x1004), cpu.r[15]); // 0x1000 + 8 - 3, low bits off
        try std.testing.expectEqual(armv7, cpu.isThumb());
    }
}

test "a faulting load or store leaves the abort it took in place" {
    const TestBus = struct {
        ram: []u8,
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(self: *@This(), paddr: u32) u32 {
            return std.mem.readInt(u32, self.ram[paddr..][0..4], .little);
        }
        pub fn write32(self: *@This(), paddr: u32, val: u32) void {
            std.mem.writeInt(u32, self.ram[paddr..][0..4], val, .little);
        }
        pub fn read16(self: *@This(), paddr: u32) u16 {
            return std.mem.readInt(u16, self.ram[paddr..][0..2], .little);
        }
        pub fn write16(self: *@This(), paddr: u32, val: u16) void {
            std.mem.writeInt(u16, self.ram[paddr..][0..2], val, .little);
        }
        pub fn read8(self: *@This(), paddr: u32) u8 {
            return self.ram[paddr];
        }
        pub fn write8(self: *@This(), paddr: u32, val: u8) void {
            self.ram[paddr] = val;
        }
    };
    const Cpu = Arm1176(TestBus);
    const allocator = std.testing.allocator;
    const ram = try allocator.alloc(u8, 64 * 1024);
    defer allocator.free(ram);
    var bus: TestBus = .{ .ram = ram };
    @memset(ram, 0);

    // An unprivileged access runs with CPSR's mode set to user for as long as it takes, and one
    // that faults has to put the mode back before it takes the abort, never after: the abort
    // writes the whole of CPSR, so a restore on the way out undoes the entry and leaves the
    // vector running in the interrupted mode, in the interrupted instruction set, inside whatever
    // IT block it was in. Linux's abort stub then reads the wrong banked SPSR and builds the mode
    // to return in out of it, which is how a Thumb-2 kernel ends up running its own handlers in
    // abort mode on the abort stack.
    std.mem.writeInt(u16, ram[0x1000..][0..2], 0xbf5c, .little); // itt pl
    std.mem.writeInt(u16, ram[0x1002..][0..2], 0xf8c0, .little); // strpl.w r2, [r0]
    std.mem.writeInt(u16, ram[0x1004..][0..2], 0x2000, .little);
    // A page table that maps only the first megabyte, so the second one faults
    std.mem.writeInt(u32, ram[0x4000..][0..4], (0b01 << 10) | 0b10, .little);
    const cpu = try allocator.create(Cpu);
    defer allocator.destroy(cpu);
    cpu.* = .{};
    cpu.initReset(0x1000, 0, 0, 0);
    cpu.mmu.is_cortex_a53 = true;
    // MMU on, extended page tables, and Thumb exceptions as a Thumb-2 kernel asks for
    cpu.mmu.writeCp15(0, 1, 0, 0, (1 << 0) | (1 << 23) | (1 << 30));
    cpu.mmu.writeCp15(0, 2, 0, 0, 0x4000); // TTBR0
    cpu.mmu.writeCp15(0, 3, 0, 0, 0x1); // DACR: domain 0 a client, so the descriptor decides
    cpu.mmu.flushTlb();
    cpu.cpsr |= PsrFlags.T; // a Thumb-2 kernel runs in Thumb throughout
    cpu.cpsr &= ~PsrFlags.N; // pl
    cpu.r[0] = 0x0010_0000; // the second megabyte: nothing is mapped there
    cpu.r[2] = 0;

    cpu.stepOne(&bus); // itt pl
    try std.testing.expect((cpu.cpsr & Cpu.it_mask) != 0);
    const before = cpu.cpsr;
    cpu.stepOne(&bus); // the store, which faults

    try std.testing.expectEqual(Mode.abt, cpu.mode());
    try std.testing.expectEqual(@as(u32, 0x10), cpu.r[15]); // the data-abort vector
    try std.testing.expect(cpu.isThumb());
    try std.testing.expectEqual(@as(u32, 0), cpu.cpsr & Cpu.it_mask);
    try std.testing.expectEqual(before, cpu.getSpsr());
}

test "a secondary core starts in the instruction set its release address names" {
    const NoBus = struct {
        pub fn hasPendingIrq(_: *const @This()) bool {
            return false;
        }
        pub fn hasPendingFiq(_: *const @This()) bool {
            return false;
        }
        pub fn read32(_: *@This(), _: u32) u32 {
            return 0;
        }
        pub fn write32(_: *@This(), _: u32, _: u32) void {}
        pub fn read16(_: *@This(), _: u32) u16 {
            return 0;
        }
        pub fn write16(_: *@This(), _: u32, _: u16) void {}
        pub fn read8(_: *@This(), _: u32) u8 {
            return 0;
        }
        pub fn write8(_: *@This(), _: u32, _: u8) void {}
    };
    const Cpu = Arm1176(NoBus);
    const allocator = std.testing.allocator;
    const cpu = try allocator.create(Cpu);
    defer allocator.destroy(cpu);

    // The boot core hands a secondary the address of `secondary_startup`, which in a Thumb-2
    // kernel is a Thumb symbol and so comes with its low bit set. A core released into ARM there
    // reads the first halfwords of Thumb as one ARM word and takes an undefined instruction.
    cpu.* = .{};
    cpu.initSecondaryCore(1);
    cpu.releaseFromSpin(0x0010_5009);
    try std.testing.expect(cpu.isThumb());
    try std.testing.expectEqual(@as(u32, 0x0010_5008), cpu.r[15]);

    // An ARM kernel's is even, and that core starts in ARM
    cpu.* = .{};
    cpu.initSecondaryCore(1);
    cpu.releaseFromSpin(0x0010_5008);
    try std.testing.expect(!cpu.isThumb());
    try std.testing.expectEqual(@as(u32, 0x0010_5008), cpu.r[15]);
}
