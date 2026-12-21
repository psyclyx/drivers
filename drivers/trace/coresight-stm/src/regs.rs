//! STM control aperture. linux: coresight-stm.c.
hw::regs! {
    /// Control, hardware events and stimulus configuration.
    pub map STM {
        /// Hardware event enable.
        STMHEER: u32 = 0xd00, unordered;
        /// Hardware event trigger enable.
        STMHETER: u32 = 0xd20, unordered;
        /// Hardware event bank selection.
        STMHEBSR: u32 = 0xd60, unordered;
        /// Hardware event control.
        STMHEMCR: u32 = 0xd64, unordered;
        /// Hardware event master.
        STMHEMASTR: u32 = 0xdf4, unordered;
        /// Hardware event features.
        STMHEFEAT1R: u32 = 0xdf8, unordered;
        /// Hardware event ID.
        STMHEIDR: u32 = 0xdfc, unordered;
        /// Stimulus enable mask.
        STMSPER: u32 = 0xe00, unordered;
        /// Stimulus trigger enable.
        STMSPTER: u32 = 0xe20, unordered;
        /// Stimulus port selection.
        STMSPSCR: u32 = 0xe60, unordered;
        /// Stimulus master selection.
        STMSPMSCR: u32 = 0xe64, unordered;
        /// Stimulus port trigger control.
        STMSPTRIGCSR: u32 = 0xe70, unordered;
        /// Trace control and status.
        STMTCSR: u32 = 0xe80, unordered;
        /// Timestamp stimulus.
        STMTSSTIMR: u32 = 0xe84, unordered;
        /// Timestamp frequency.
        STMTSFREQR: u32 = 0xe8c, unordered;
        /// Synchronization control.
        STMSYNCR: u32 = 0xe90, unordered;
        /// Auxiliary control.
        STMAUXCR: u32 = 0xe94, unordered;
        /// Stimulus feature 1.
        STMSPFEAT1R: u32 = 0xea0, unordered;
        /// Stimulus feature 2.
        STMSPFEAT2R: u32 = 0xea4, unordered;
        /// Stimulus feature 3.
        STMSPFEAT3R: u32 = 0xea8, unordered;
    }
}
/// Full control page including CoreSight identification.
pub static MAP: [hw::regmap::RegInfo; STM.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(STM);
/// Global trace enable.
pub const ENABLE: u32 = 1;
/// Packets pending.
pub const BUSY: u32 = 1 << 23;
/// Writable trace ID, timestamp enable and trace enable.
pub const CONTROL: u32 = 0x007f_0003;
