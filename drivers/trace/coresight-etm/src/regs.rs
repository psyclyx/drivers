//! ETM/ETE logical trace offsets. linux: coresight-etm4x.h.
use arm_sysreg::Register;
hw::regs! {
    /// Trace unit registers.
    pub map ETM {
        /// Programming enable.
        TRCPRGCTLR: u32 = 0x004, unordered;
        /// Processor selector.
        TRCPROCSELR: u32 = 0x008, unordered;
        /// Idle and power management status.
        TRCSTATR: u32 = 0x00c, unordered;
        /// Trace configuration.
        TRCCONFIGR: u32 = 0x010, unordered;
        /// Auxiliary control.
        TRCAUXCTLR: u32 = 0x018, unordered;
        /// Event selections.
        TRCEVENTCTL0R: u32 = 0x020, unordered;
        /// Event enables.
        TRCEVENTCTL1R: u32 = 0x024, unordered;
        /// ETE trace resource state.
        TRCRSR: u32 = 0x028, unordered;
        /// Stall control.
        TRCSTALLCTLR: u32 = 0x02c, unordered;
        /// Timestamp event.
        TRCTSCTLR: u32 = 0x030, unordered;
        /// Synchronization period.
        TRCSYNCPR: u32 = 0x034, unordered;
        /// Cycle counter threshold.
        TRCCCCTLR: u32 = 0x038, unordered;
        /// Branch broadcast control.
        TRCBBCTLR: u32 = 0x03c, unordered;
        /// Trace source ID.
        TRCTRACEIDR: u32 = 0x040, unordered;
        /// Q element control.
        TRCQCTLR: u32 = 0x044, unordered;
        /// ViewInst.
        TRCVICTLR: u32 = 0x080, unordered;
        /// Include and exclude pairs.
        TRCVIIECTLR: u32 = 0x084, unordered;
        /// Start and stop points.
        TRCVISSCTLR: u32 = 0x088, unordered;
        /// PE comparator start and stop.
        TRCVIPCSSCTLR: u32 = 0x08c, unordered;
        /// Sequencer transition events.
        TRCSEQEVR: u32 = 0x100, array(3,4), unordered;
        /// Sequencer reset.
        TRCSEQRSTEVR: u32 = 0x118, unordered;
        /// Sequencer state.
        TRCSEQSTR: u32 = 0x11c, unordered;
        /// External input selectors.
        TRCEXTINSELR: u32 = 0x120, array(4,4), unordered;
        /// Counter reload.
        TRCCNTRLDVR: u32 = 0x140, array(4,4), unordered;
        /// Counter control.
        TRCCNTCTLR: u32 = 0x150, array(4,4), unordered;
        /// Current counter value.
        TRCCNTVR: u32 = 0x160, array(4,4), unordered;
        /// Instruction trace features.
        TRCIDR0: u32 = 0x1e0, unordered;
        /// Architecture compatibility ID.
        TRCIDR1: u32 = 0x1e4, unordered;
        /// Context and counter widths.
        TRCIDR2: u32 = 0x1e8, unordered;
        /// Trace filtering features.
        TRCIDR3: u32 = 0x1ec, unordered;
        /// Comparator counts.
        TRCIDR4: u32 = 0x1f0, unordered;
        /// Trace ID and event resources.
        TRCIDR5: u32 = 0x1f4, unordered;
        /// Resource selectors.
        TRCRSCTLR: u32 = 0x200, array(32,4), unordered;
        /// Single shot controls.
        TRCSSCCR: u32 = 0x280, array(8,4), unordered;
        /// Single shot status.
        TRCSSCSR: u32 = 0x2a0, array(8,4), unordered;
        /// Single shot processor comparator input.
        TRCSSPCICR: u32 = 0x2c0, array(8,4), unordered;
        /// Trace OS context lock.
        TRCOSLAR: u32 = 0x300, unordered;
        /// Trace OS context status.
        TRCOSLSR: u32 = 0x304, unordered;
        /// Trace power request.
        TRCPDCR: u32 = 0x310, unordered;
        /// Instruction address comparators.
        TRCACVR: u64 = 0x400, array(16,8), unordered;
        /// Address attributes.
        TRCACATR: u64 = 0x480, array(16,8), unordered;
        /// Context ID comparators.
        TRCCIDCVR: u64 = 0x600, array(8,8), unordered;
        /// VMID comparators.
        TRCVMIDCVR: u64 = 0x640, array(8,8), unordered;
        /// Context ID byte masks zero through three.
        TRCCIDCCTLR0: u32 = 0x680, unordered;
        /// Context ID byte masks four through seven.
        TRCCIDCCTLR1: u32 = 0x684, unordered;
        /// VMID byte masks zero through three.
        TRCVMIDCCTLR0: u32 = 0x688, unordered;
        /// VMID byte masks four through seven.
        TRCVMIDCCTLR1: u32 = 0x68c, unordered;
    }
}
/// Memory-mapped register and management aperture.
pub static MAP: [hw::regmap::RegInfo; ETM.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(ETM);
/// Trace operation idle.
pub const IDLE: u32 = 1;
/// Programmers' model stable for power management.
pub const PMSTABLE: u32 = 2;
/// Memory-mapped power request.
pub const PU: u32 = 8;
/// ETE trace active indication.
pub const TA: u32 = 1 << 12;
/// OS lock asserted.
pub const OSLK: u32 = 2;
/// ETE source architecture, excluding minor version.
pub const ETE: u32 = 0x4770_5a13;
/// ETMv4 source architecture, excluding minor version.
pub const ETMV4: u32 = 0x4770_4a13;
/// Transform an aligned logical offset into the S2_1 encoding.
/// linux: ETM4x_OFFSET_TO_REG and ETM4x_REG_NUM_TO_SYSREG.
#[must_use]
pub const fn system(offset: usize) -> Option<Register> {
    if offset >= 4096 || !offset.is_multiple_of(4) {
        return None;
    }
    let n = (offset / 4) as u16;
    Register::s2(1, (n >> 7) & 7, n & 15, (n >> 4) & 7)
}
