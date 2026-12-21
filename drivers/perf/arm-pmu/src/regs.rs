//! AArch64 system registers, with the encoding in instruction
//! bits 20:5. Linux arch/arm64/include/asm/{sysreg,arm_dsu_pmu}.h
//! and include/linux/perf/arm_pmuv3.h.
pub use arm_sysreg::{ID_AA64DFR0_EL1, Register};
use perf::Activity;
/// Processor feature register.
pub const ID_AA64PFR0_EL1: Register = Register::s3(0, 0, 4, 0).unwrap();
/// Control.
pub const PMCR_EL0: Register = Register::s3(3, 9, 12, 0).unwrap();
/// Enable counters.
pub const PMCNTENSET_EL0: Register = Register::s3(3, 9, 12, 1).unwrap();
/// Disable counters.
pub const PMCNTENCLR_EL0: Register = Register::s3(3, 9, 12, 2).unwrap();
/// Overflow status and acknowledge.
pub const PMOVSCLR_EL0: Register = Register::s3(3, 9, 12, 3).unwrap();
/// Software increment.
pub const PMSWINC_EL0: Register = Register::s3(3, 9, 12, 4).unwrap();
/// Indirect counter selector.
pub const PMSELR_EL0: Register = Register::s3(3, 9, 12, 5).unwrap();
/// First common event bitmap.
pub const PMCEID0_EL0: Register = Register::s3(3, 9, 12, 6).unwrap();
/// Second common event bitmap.
pub const PMCEID1_EL0: Register = Register::s3(3, 9, 12, 7).unwrap();
/// Cycle count.
pub const PMCCNTR_EL0: Register = Register::s3(3, 9, 13, 0).unwrap();
/// Selected event type.
pub const PMXEVTYPER_EL0: Register = Register::s3(3, 9, 13, 1).unwrap();
/// Selected counter.
pub const PMXEVCNTR_EL0: Register = Register::s3(3, 9, 13, 2).unwrap();
/// User access.
pub const PMUSERENR_EL0: Register = Register::s3(3, 9, 14, 0).unwrap();
/// Enable interrupt.
pub const PMINTENSET_EL1: Register = Register::s3(0, 9, 14, 1).unwrap();
/// Disable interrupt.
pub const PMINTENCLR_EL1: Register = Register::s3(0, 9, 14, 2).unwrap();
/// Machine identification.
pub const PMMIR_EL1: Register = Register::s3(0, 9, 14, 6).unwrap();
/// Cycle filter.
pub const PMCCFILTR_EL0: Register = Register::s3(3, 14, 15, 7).unwrap();
/// Activity monitor group zero enable.
pub const AMCNTENSET0_EL0: Register = Register::s3(3, 13, 2, 5).unwrap();
/// Cluster control.
pub const CLUSTERPMCR_EL1: Register = Register::s3(0, 15, 5, 0).unwrap();
/// Cluster counter enable.
pub const CLUSTERPMCNTENSET_EL1: Register = Register::s3(0, 15, 5, 1).unwrap();
/// Cluster counter disable.
pub const CLUSTERPMCNTENCLR_EL1: Register = Register::s3(0, 15, 5, 2).unwrap();
/// Cluster overflow set.
pub const CLUSTERPMOVSSET_EL1: Register = Register::s3(0, 15, 5, 3).unwrap();
/// Cluster overflow acknowledge.
pub const CLUSTERPMOVSCLR_EL1: Register = Register::s3(0, 15, 5, 4).unwrap();
/// Cluster event selector.
pub const CLUSTERPMSELR_EL1: Register = Register::s3(0, 15, 5, 5).unwrap();
/// Cluster interrupt enable.
pub const CLUSTERPMINTENSET_EL1: Register = Register::s3(0, 15, 5, 6).unwrap();
/// Cluster interrupt disable.
pub const CLUSTERPMINTENCLR_EL1: Register = Register::s3(0, 15, 5, 7).unwrap();
/// Cluster cycles.
pub const CLUSTERPMCCNTR_EL1: Register = Register::s3(0, 15, 6, 0).unwrap();
/// Selected cluster event.
pub const CLUSTERPMXEVTYPER_EL1: Register = Register::s3(0, 15, 6, 1).unwrap();
/// Selected cluster count.
pub const CLUSTERPMXEVCNTR_EL1: Register = Register::s3(0, 15, 6, 2).unwrap();
/// First cluster event bitmap.
pub const CLUSTERPMCEID0_EL1: Register = Register::s3(0, 15, 6, 4).unwrap();
/// Second cluster event bitmap.
pub const CLUSTERPMCEID1_EL1: Register = Register::s3(0, 15, 6, 5).unwrap();
/// PMEVCNTRn_EL0. Index 31 belongs to the dedicated counter.
#[inline]
#[must_use]
pub const fn pmevcntr(index: u8) -> Option<Register> {
    if index < 31 {
        Register::s3(3, 14, 8 + (index >> 3) as u16, (index & 7) as u16)
    } else {
        None
    }
}
/// PMEVTYPERn_EL0. Index 31 would select PMCCFILTR_EL0.
#[inline]
#[must_use]
pub const fn pmevtyper(index: u8) -> Option<Register> {
    if index < 31 {
        Register::s3(3, 14, 12 + (index >> 3) as u16, (index & 7) as u16)
    } else {
        None
    }
}
/// Architected group zero activity counter, `AMEVCNTR0<n>_EL0`.
#[inline]
#[must_use]
pub const fn amevcntr0(activity: Activity) -> Register {
    Register::s3(3, 13, 4, activity as u16).unwrap()
}
/// Enable the bank.
pub const PMCR_E: u64 = 1;
/// Reset event counters.
pub const PMCR_P: u64 = 2;
/// Reset the cycle counter.
pub const PMCR_C: u64 = 4;
/// Long cycle overflow.
pub const PMCR_LC: u64 = 1 << 6;
/// Long programmable counters.
pub const PMCR_LP: u64 = 1 << 7;
/// Ignore kernel events.
pub const EXCLUDE_EL1: u64 = 1 << 31;
/// Ignore application events.
pub const EXCLUDE_EL0: u64 = 1 << 30;
/// Count hypervisor events.
pub const INCLUDE_EL2: u64 = 1 << 27;
/// Software increment.
pub const SW_INCR: u16 = 0;
/// Retired instructions.
pub const INST_RETIRED: u16 = 8;
/// CPU or cluster cycles.
pub const CPU_CYCLES: u16 = 0x11;
/// L2 data refill.
pub const L2D_CACHE_REFILL: u16 = 0x17;
/// L2 writeback.
pub const L2D_CACHE_WB: u16 = 0x18;
/// Overflow of paired low counter.
pub const CHAIN: u16 = 0x1e;
/// Backend stall.
pub const STALL_BACKEND: u16 = 0x24;
/// L3 data refill.
pub const L3D_CACHE_REFILL: u16 = 0x2a;
/// L3 data accesses.
pub const L3D_CACHE: u16 = 0x2b;
/// Backend memory stall.
pub const STALL_BACKEND_MEM: u16 = 0x4005;
/// Dedicated cycle counter bit and index.
pub const CYCLE: u8 = 31;
