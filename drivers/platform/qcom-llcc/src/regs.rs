//! LLCC 6.0. linux: llcc-qcom.c, `llcc_v6_reg_offset`,
//! `llcc_v6_edac_reg_offset` and the `LLCC_TRP_*` macros.
hw::regs! {
    /// One bank, or a broadcast window over all of them.
    pub map LLCC {
        /// Slice command: opcode and trigger.
        TRP_ACT_CTRL: u32 = 0x0, array(64, 0x1000), unordered;
        /// Slice state.
        TRP_STATUS: Status = 0x4, array(64, 0x1000), unordered;
        /// Write one to drop [`Status::COMPLETE`].
        TRP_ACT_CLEAR: u32 = 0x8, array(64, 0x1000), unordered;
        /// Count one frame for staling. Clears itself.
        TRP_STAL_ATTR0: u32 = 0xc, array(64, 0x1000), unordered;
        /// What makes lines stale.
        TRP_STAL_ATTR1: u32 = 0x10, array(64, 0x1000), unordered;
        /// Reserved ways.
        TRP_ATTR0: u32 = 0x4_1000, array(64, 0x40), unordered;
        /// Bonus ways.
        TRP_ATTR1: u32 = 0x4_1008, array(64, 0x40), unordered;
        /// Mode, probing, size, priority and group.
        TRP_ATTR2: u32 = 0x4_1010, array(64, 0x40), unordered;
        /// Capacity of one bank in cache lines.
        TRP_ATTR3: u32 = 0x4_1014, array(64, 0x40), unordered;
        /// One bit per slice, here and below: no capacity-based allocation.
        TRP_SID_DIS_CAP_ALLOC: u32 = 0x4_2000, array(2, 4), unordered;
        /// Staling.
        TRP_ALGO_STALE_EN: u32 = 0x4_2008, array(2, 4), unordered;
        /// Staling over capacity only.
        TRP_ALGO_STALE_CAP_EN: u32 = 0x4_2010, array(2, 4), unordered;
        /// Roll over on reserved ways under capacity.
        TRP_ALGO_MRU0: u32 = 0x4_2018, array(2, 4), unordered;
        /// Roll over on reserved ways.
        TRP_ALGO_MRU1: u32 = 0x4_2020, array(2, 4), unordered;
        /// Always allocate one way over capacity.
        TRP_ALGO_ALLOC0: u32 = 0x4_2028, array(2, 4), unordered;
        /// Over capacity, take from other slices over capacity.
        TRP_ALGO_ALLOC1: u32 = 0x4_2030, array(2, 4), unordered;
        /// The same, only from lower priority.
        TRP_ALGO_ALLOC2: u32 = 0x4_2038, array(2, 4), unordered;
        /// Under capacity, take lines below the victim priority.
        TRP_ALGO_ALLOC3: u32 = 0x4_2040, array(2, 4), unordered;
        /// Write cache.
        TRP_WRS_EN: u32 = 0x4_2080, array(2, 4), unordered;
        /// Write cache for cacheable writes.
        TRP_WRS_CACHEABLE_EN: u32 = 0x4_2088, array(2, 4), unordered;
        /// Tag RAM error counters, write to clear.
        TRP_ECC_ERROR_CNTR_CLEAR: u32 = 0x4_7444, unordered;
        /// Ways with errors.
        TRP_ECC_ERROR_STATUS0: u32 = 0x4_7448, unordered;
        /// Error counts.
        TRP_ECC_ERROR_STATUS1: u32 = 0x4_7450, unordered;
        /// Single-bit syndrome.
        TRP_ECC_SB_ERR_SYN0: u32 = 0x4_7490, array(6, 4), unordered;
        /// Double-bit syndrome.
        TRP_ECC_DB_ERR_SYN0: u32 = 0x4_74d0, array(6, 4), unordered;
        /// Tag RAM interrupt.
        TRP_INTERRUPT_0_STATUS: u32 = 0x4_7600, unordered;
        /// Its clear register.
        TRP_INTERRUPT_0_CLEAR: u32 = 0x4_7604, unordered;
        /// Its enable register.
        TRP_INTERRUPT_0_ENABLE: u32 = 0x4_7608, unordered;
        /// Version of the block.
        COMMON_HW_INFO: u32 = 0x6_4000, unordered;
        /// Bank count in the top four bits.
        COMMON_STATUS0: u32 = 0x6_400c, unordered;
        /// Which RAMs interrupt.
        CMN_INTERRUPT_0_ENABLE: u32 = 0x6_401c, unordered;
        /// Data RAM single-bit threshold.
        DRP_ECC_ERROR_CFG: u32 = 0x8_0000, unordered;
        /// Data RAM error counters, write to clear.
        DRP_ECC_ERROR_CNTR_CLEAR: u32 = 0x8_0004, unordered;
        /// Data RAM interrupt.
        DRP_INTERRUPT_STATUS: u32 = 0x8_0020, unordered;
        /// Its clear register.
        DRP_INTERRUPT_CLEAR: u32 = 0x8_0028, unordered;
        /// Its enable register.
        DRP_INTERRUPT_ENABLE: u32 = 0x8_002c, unordered;
        /// Ways with errors.
        DRP_ECC_ERROR_STATUS0: u32 = 0x8_20f4, unordered;
        /// Error counts.
        DRP_ECC_ERROR_STATUS1: u32 = 0x8_20f8, unordered;
        /// Single-bit syndrome.
        DRP_ECC_SB_ERR_SYN0: u32 = 0x8_20fc, array(8, 4), unordered;
        /// Double-bit syndrome.
        DRP_ECC_DB_ERR_SYN0: u32 = 0x8_2120, array(8, 4), unordered;
    }
}
hw::bitfield! {
    /// State of a slice in one bank. In the OR window a bit is set if any
    /// bank has it, in the AND window if all have it.
    pub struct Status(u32) {
        /// The slice is in use.
        ACTIVE: [0],
        /// The slice is out of use.
        INACTIVE: [1],
        /// The last command is done.
        COMPLETE: [4],
    }
}
/// Slice command: activate, or deactivate one bit higher.
pub const ACT_CTRL_OPCODE_ACTIVATE: u32 = 1 << 1;
/// Take the slice out of use.
pub const ACT_CTRL_OPCODE_DEACTIVATE: u32 = 2 << 1;
/// The command runs when this goes from one to zero.
pub const ACT_CTRL_ACT_TRIG: u32 = 1;
/// Staling by frame count (bit 0), dropping lines without write-back (12).
pub const STALING_ENABLE_MASK: u32 = 0x1001;
/// Frames before a line is stale.
pub const FRAME_DISTANCE_SHIFT: u32 = 4;

/// The read counters in the memory network, `qcom,llcc-pmu-ver3`.
/// linux: qcom_llcc_pmu.c.
pub mod lagg {
    hw::regs! {
        /// `lagg-base`.
        pub map LAGG {
            /// Reads of one CPU, 24 bits.
            MON_CNT: u32 = 0x220, array(8, 4), unordered;
            /// Enable in bit 0, clear in bit 4.
            MON_CFG: u32 = 0x300, array(8, 4), unordered;
        }
    }
}
