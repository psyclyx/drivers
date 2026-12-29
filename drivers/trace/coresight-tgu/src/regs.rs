//! TGU register layout. linux: coresight-tgu.c.
use hw::regmap::RegInfo;

hw::regs! {
    /// Global trigger control and status.
    pub map CONTROL {
        /// Trigger unit enable.
        TGU_CONTROL: u32 = 0x000, unordered;
        /// Live timer.
        TIMER0_STATUS: u32 = 0x004, unordered;
        /// Live counter.
        COUNTER0_STATUS: u32 = 0x00c, unordered;
        /// Trigger sequencer status.
        TGU_STATUS: u32 = 0x014, unordered;
    }
}
hw::regs! {
    /// Sequencer step zero.
    pub map STEP {
        /// Timer threshold.
        TIMER0_COMPARE_STEP: u32 = 0x040, unordered;
        /// Counter threshold.
        COUNTER0_COMPARE_STEP: u32 = 0x048, unordered;
        /// Condition decode words.
        CONDITION_DECODE_STEP: u32 = 0x050, array(4,4), unordered;
        /// Condition selection words.
        CONDITION_SELECT_STEP: u32 = 0x060, array(4,4), unordered;
        /// First input group.
        GROUP0: u32 = 0x074, array(24,4), unordered;
        /// Second input group.
        GROUP1: u32 = 0x0d4, array(24,4), unordered;
        /// Third input group.
        GROUP2: u32 = 0x134, array(24,4), unordered;
        /// Fourth input group.
        GROUP3: u32 = 0x194, array(24,4), unordered;
    }
}
/// Words between the starts of two groups, and so the most a group can hold.
pub const WORDS: usize = 24;
/// Distance between steps in bytes.
pub const STRIDE: usize = 0x1d8;
/// Maximum number of step or comparator slots within a 4 KiB aperture.
pub const SLOTS: usize = 8;
/// Initial decode pattern from enable_tgu_store.
pub const DEFAULT_DECODE: u32 = 1 << 24;
/// Trigger generation enabled.
pub const ENABLE: u32 = 1;
/// First register of each trigger group.
pub const GROUPS: [hw::Reg<u32>; 4] = [GROUP0, GROUP1, GROUP2, GROUP3];

const N: usize = CONTROL.len() + STEP.len() * SLOTS;
const fn layout() -> [RegInfo; N] {
    let mut rows = [CONTROL[0]; N];
    let mut i = 0;
    while i < CONTROL.len() {
        rows[i] = CONTROL[i];
        i += 1;
    }
    while i < N {
        let n = i - CONTROL.len();
        rows[i] = STEP[n % STEP.len()];
        rows[i].offset += (n / STEP.len()) * STRIDE;
        i += 1;
    }
    rows
}
/// Register audit map including the common lock, claim and ID rows.
pub static MAP: [RegInfo; N + coresight::regs::MANAGEMENT.len()] = coresight::regs::map(&layout());
