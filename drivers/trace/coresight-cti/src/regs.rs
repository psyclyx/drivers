//! Embedded cross trigger registers. linux: coresight-cti.h.
hw::regs! {
    /// CTI registers.
    pub map CTI {
        /// Global trigger control.
        CTICONTROL: u32 = 0x000, unordered;
        /// Interrupt acknowledge by output number.
        CTIINTACK: u32 = 0x010, unordered;
        /// Assert an application channel.
        CTIAPPSET: u32 = 0x014, unordered;
        /// Release an application channel.
        CTIAPPCLEAR: u32 = 0x018, unordered;
        /// Single application pulse.
        CTIAPPPULSE: u32 = 0x01c, unordered;
        /// Channels asserted by each trigger input.
        CTIINEN: u32 = 0x020, array(32, 4), unordered;
        /// Channels connected to each trigger output.
        CTIOUTEN: u32 = 0x0a0, array(32, 4), unordered;
        /// External trigger inputs.
        CTITRIGINSTATUS: u32 = 0x130, unordered;
        /// Trigger outputs.
        CTITRIGOUTSTATUS: u32 = 0x134, unordered;
        /// Incoming matrix channels.
        CTICHINSTATUS: u32 = 0x138, unordered;
        /// Outgoing matrix channels.
        CTICHOUTSTATUS: u32 = 0x13c, unordered;
        /// Propagation to matrix.
        CTIGATE: u32 = 0x140, unordered;
        /// Implementation-specific controls.
        ASICCTL: u32 = 0x144, unordered;
    }
}
/// Combined device and management registers.
pub static MAP: [hw::regmap::RegInfo; CTI.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(CTI);
