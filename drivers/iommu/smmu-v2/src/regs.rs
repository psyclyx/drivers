//! Arm IHI 0062, Linux arm-smmu.h and arm-smmu-qcom.c.
//! GR1 and CB offsets are relative to their own register pages.
use crate::{Error, Result};
use hw::{Mmio, Reg};
hw::regs! {
    /// Global register space 0.
    pub map GR0 {
        /// Client fault, translation and stream policy.
        SCR0: u32 = 0x00, unordered;
        /// Auxiliary control, implementation defined. The secure copy decides
        /// whether this one can be written.
        ACR: u32 = 0x10, unordered;
        /// Translation features and stream matching.
        ID0: u32 = 0x20, unordered;
        /// Page layout and context banks.
        ID1: u32 = 0x24, unordered;
        /// Address widths and translation formats.
        ID2: u32 = 0x28, unordered;
        /// Global fault status, W1C.
        GFSR: u32 = 0x48, unordered;
        /// Global syndrome.
        GFSYNR0: u32 = 0x50, unordered;
        /// Global fault stream.
        GFSYNR1: u32 = 0x54, unordered;
        /// Global implementation syndrome.
        GFSYNR2: u32 = 0x58, unordered;
        /// Invalidate all non-secure non-hyp entries.
        TLBIALLNSNH: u32 = 0x68, unordered;
        /// Invalidate all hyp entries.
        TLBIALLH: u32 = 0x6c, unordered;
        /// Start global synchronization.
        TLBGSYNC: u32 = 0x70, unordered;
        /// Global synchronization active.
        TLBGSTATUS: u32 = 0x74, unordered;
        /// Stream match register.
        SMR: u32 = 0x800, array(256, 4), unordered;
        /// Stream to context register.
        S2CR: u32 = 0xc00, array(256, 4), unordered;
    }
}

hw::regs! {
    /// Global register space 1.
    pub map GR1 {
        /// Context bank attributes.
        CBAR: u32 = 0x000, array(128, 4), unordered;
        /// Context fault stream and substream.
        CBFRSYNRA: u32 = 0x400, array(128, 4), unordered;
        /// Context bank format and VMID.
        CBA2R: u32 = 0x800, array(128, 4), unordered;
    }
}

hw::regs! {
    /// AArch64 stage-1 context bank.
    pub map CB {
        /// Translation and interrupt control.
        SCTLR: u32 = 0x000, unordered;
        /// Auxiliary control.
        ACTLR: u32 = 0x004, unordered;
        /// Retry or terminate a stall.
        RESUME: u32 = 0x008, unordered;
        /// Upper translation control.
        TCR2: u32 = 0x010, unordered;
        /// Table base and ASID.
        TTBR0: u64 = 0x020, unordered;
        /// Unused upper range.
        TTBR1: u64 = 0x028, unordered;
        /// Translation control.
        TCR: u32 = 0x030, unordered;
        /// Software tag for the current table. Hardware ignores it here.
        CONTEXTIDR: u32 = 0x034, unordered;
        /// Memory attributes 0 to 3.
        MAIR0: u32 = 0x038, unordered;
        /// Memory attributes 4 to 7.
        MAIR1: u32 = 0x03c, unordered;
        /// Translation result.
        PAR: u64 = 0x050, unordered;
        /// Context fault status, W1C.
        FSR: u32 = 0x058, unordered;
        /// Fault address.
        FAR: u64 = 0x060, unordered;
        /// Fault syndrome.
        FSYNR0: u32 = 0x068, unordered;
        /// Fault master.
        FSYNR1: u32 = 0x06c, unordered;
        /// Invalidate by address and ASID.
        TLBIVA: u64 = 0x600, unordered;
        /// Invalidate by ASID.
        TLBIASID: u32 = 0x610, unordered;
        /// Invalidate all.
        TLBIALL: u32 = 0x618, unordered;
        /// Invalidate last level only.
        TLBIVAL: u64 = 0x620, unordered;
        /// Context synchronization.
        TLBSYNC: u32 = 0x7f0, unordered;
        /// Synchronization active.
        TLBSTATUS: u32 = 0x7f4, unordered;
        /// Stage-1 privileged read translation request.
        ATS1PR: u64 = 0x800, unordered;
        /// Address translation active.
        ATSR: u32 = 0x8f0, unordered;
    }
}

hw::regs! {
    /// Qualcomm SMMUv2 implementation defined page 6.
    pub map IMPL_DEF4 {
        /// Local halt request and idle status.
        MICRO_MMU_CTRL: u32 = 0x00, unordered;
    }
}
hw::regs! {
    /// Qualcomm v500 translation buffer unit.
    pub map TBU {
        /// Local stream ID and halt request.
        SID_HALT: u32 = 0x00, unordered;
        /// Virtual address.
        VA_ADDR: u64 = 0x08, unordered;
        /// Transaction flags and trigger.
        TXN_TRIGGER: u64 = 0x18, unordered;
        /// Halt acknowledgement and ECATS activity.
        HALT_ACK: u32 = 0x20, unordered;
        /// Translation result.
        TBU_PAR: u64 = 0x28, unordered;
        /// AXI user attributes.
        AXUSER: u64 = 0x30, unordered;
    }
}
hw::regs! {
    /// Qualcomm QTB500 translation buffer unit.
    pub map QTB {
        /// Block identification.
        SWID: u64 = 0x000, unordered;
        /// Fence request.
        FENCE: u64 = 0x410, unordered;
        /// Fence acknowledgement.
        FENCE_ACK: u64 = 0x418, unordered;
        /// Stream of a translation request.
        INFLD0: u64 = 0x430, unordered;
        /// Access of a translation request.
        INFLD1: u64 = 0x438, unordered;
        /// Address of a translation request.
        INFLD2: u64 = 0x440, unordered;
        /// Start of a translation request.
        TRIGGER: u64 = 0x448, unordered;
        /// Completion of a translation request.
        STATUS: u64 = 0x450, unordered;
        /// Translation result.
        OUTFLD0: u64 = 0x458, unordered;
        /// Outstanding transactions of a port.
        SNAPSHOT: u64 = 0xc10, array(2, 0x10), unordered;
    }
}
hw::regs! {
    /// Per-TBU ECATS lock window.
    pub map LOCK {
        /// Read to lock, write zero to release.
        ECATS: u32 = 0x00, unordered;
    }
}
hw::regs! {
    /// Translation control unit identification.
    pub map TCU {
        /// Hardware version.
        HW_VERSION: u32 = 0x18, unordered;
    }
}
/// Keeps the non-secure ACTLR of every context bank from being written.
pub const CACHE_LOCK: u32 = 1 << 26;
/// Disable client translation.
pub const CLIENTPD: u32 = 1;
/// Fault unmatched streams.
pub const USFCFG: u32 = 1 << 10;
/// Extended IDs.
pub const EXIDENABLE: u32 = 1 << 3;
/// Extended entry valid.
pub const EXIDVALID: u32 = 1 << 10;
/// Normal entry valid.
pub const SMR_VALID: u32 = 1 << 31;
/// S2CR route type field.
pub const TYPE: u32 = 3 << 16;
/// S2CR bypass route.
pub const BYPASS: u32 = 1 << 16;
/// S2CR fault route.
pub const FAULT: u32 = 2 << 16;
/// Non-shareable bypass.
pub const NSH: u32 = 3 << 8;
/// Return an abort for a faulting access.
pub const CFRE: u32 = 1 << 5;
/// The TCR fields that select what is walked, as opposed to how.
pub const EPD1_A1_TG0_T0SZ: u32 = 1 << 23 | 1 << 22 | 3 << 14 | 1 << 7 | 63;
/// Stall transactions.
pub const CFCFG: u32 = 1 << 7;
/// Process hits and misses under an outstanding fault.
pub const HUPCF: u32 = 1 << 8;
/// Report context IRQ.
pub const CFIE: u32 = 1 << 6;
/// Stalled transaction.
pub const SS: u32 = 1 << 30;
/// Multiple faults.
pub const MULTI: u32 = 1 << 31;
/// Hold new transactions in the SMMU.
pub const LOCAL_HALT_REQ: u32 = 1 << 2;
/// Nothing is in flight behind the halt.
pub const IDLE: u32 = 1 << 3;
/// Request halt.
pub const HALT: u32 = 1 << 16;
/// Abort a stalled DMA request.
pub const RESUME_TERMINATE: u32 = 1;
/// Linux uses an all-ones *write* for command registers to avoid the
/// Qualcomm zero-register store erratum.
pub const DUMMY: u32 = u32::MAX;
/// Causes and qualifiers in a context's FSR. Bits 10 and 9 are FORMAT,
/// the translation scheme. They are not a fault and cannot be cleared.
pub const FSR_FAULT: u32 = MULTI | SS | 0x1fe;
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

pub(crate) fn write_check(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    write_need(m, r, value, u32::MAX)
}

/// Write, and require only the bits in `need` to have taken. With none
/// needed there is no read, as any value may be there.
pub(crate) fn write_need(m: &impl Mmio, r: Reg<u32>, value: u32, need: u32) -> Result<()> {
    m.write(r, value);
    if need == 0 {
        return Ok(());
    }
    if (read(m, r)? ^ value) & need != 0 {
        return Err(crate::Fault::Readback(r.offset).into());
    }
    Ok(())
}

/// Implementations may fix these. SM4350 ignores the top address byte
/// (TBI0 and TBI1) whatever it is told, and has no ASIDPNE hint. Neither
/// changes what a context can reach.
pub(crate) const TCR2_CHECK: u32 = !(3 << 5);
/// See [`TCR2_CHECK`].
pub(crate) const SCTLR_CHECK: u32 = !(1 << 12);

/// Pending faults of a context.
pub(crate) fn faults(cb: &impl Mmio) -> Result<u32> {
    Ok(read(cb, FSR)? & FSR_FAULT)
}
