//! Embedded cross trigger registers. linux: coresight-cti.h.
use hw::Reg;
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
hw::regs! {
    /// Interface with up to 128 triggers, `qcom,extended_cti` in the
    /// devicetree. Status and acknowledgment have one bit per trigger.
    pub map EXTENDED {
        /// Global trigger control.
        CTICONTROL_EXTENDED: u32 = 0x000, unordered;
        /// Assert an application channel.
        CTIAPPSET_EXTENDED: u32 = 0x004, unordered;
        /// Release an application channel.
        CTIAPPCLEAR_EXTENDED: u32 = 0x008, unordered;
        /// Single application pulse.
        CTIAPPPULSE_EXTENDED: u32 = 0x00c, unordered;
        /// Interrupt acknowledge by output number.
        CTIINTACK_EXTENDED: u32 = 0x020, array(4, 4), unordered;
        /// External trigger inputs.
        CTITRIGINSTATUS_EXTENDED: u32 = 0x040, array(4, 4), unordered;
        /// Trigger outputs.
        CTITRIGOUTSTATUS_EXTENDED: u32 = 0x060, array(4, 4), unordered;
        /// Incoming matrix channels.
        CTICHINSTATUS_EXTENDED: u32 = 0x080, unordered;
        /// Outgoing matrix channels.
        CTICHOUTSTATUS_EXTENDED: u32 = 0x084, unordered;
        /// Propagation to matrix.
        CTIGATE_EXTENDED: u32 = 0x088, unordered;
        /// Implementation-specific controls.
        ASICCTL_EXTENDED: u32 = 0x08c, unordered;
        /// Channels asserted by each trigger input.
        CTIINEN_EXTENDED: u32 = 0x400, array(128, 4), unordered;
        /// Channels connected to each trigger output.
        CTIOUTEN_EXTENDED: u32 = 0x800, array(128, 4), unordered;
    }
}
/// Location of every register the controller uses. Trigger words are the
/// first of their array.
#[derive(Clone, Copy, Debug)]
pub struct Bank {
    /// Global trigger control.
    pub control: Reg<u32>,
    /// Interrupt acknowledge of outputs 0 to 31.
    pub acknowledge: Reg<u32>,
    /// Assert an application channel.
    pub set: Reg<u32>,
    /// Release an application channel.
    pub clear: Reg<u32>,
    /// Single application pulse.
    pub pulse: Reg<u32>,
    /// Channels asserted by input 0.
    pub input: Reg<u32>,
    /// Channels connected to output 0.
    pub output: Reg<u32>,
    /// Trigger inputs 0 to 31.
    pub triggers_in: Reg<u32>,
    /// Trigger outputs 0 to 31.
    pub triggers_out: Reg<u32>,
    /// Incoming matrix channels.
    pub channels_in: Reg<u32>,
    /// Outgoing matrix channels.
    pub channels_out: Reg<u32>,
    /// Propagation to matrix.
    pub gate: Reg<u32>,
}
/// Registers of the ARM component.
pub const STANDARD_BANK: Bank = Bank {
    control: CTICONTROL,
    acknowledge: CTIINTACK,
    set: CTIAPPSET,
    clear: CTIAPPCLEAR,
    pulse: CTIAPPPULSE,
    input: CTIINEN,
    output: CTIOUTEN,
    triggers_in: CTITRIGINSTATUS,
    triggers_out: CTITRIGOUTSTATUS,
    channels_in: CTICHINSTATUS,
    channels_out: CTICHOUTSTATUS,
    gate: CTIGATE,
};
/// Registers of the extended component.
pub const EXTENDED_BANK: Bank = Bank {
    control: CTICONTROL_EXTENDED,
    acknowledge: CTIINTACK_EXTENDED,
    set: CTIAPPSET_EXTENDED,
    clear: CTIAPPCLEAR_EXTENDED,
    pulse: CTIAPPPULSE_EXTENDED,
    input: CTIINEN_EXTENDED,
    output: CTIOUTEN_EXTENDED,
    triggers_in: CTITRIGINSTATUS_EXTENDED,
    triggers_out: CTITRIGOUTSTATUS_EXTENDED,
    channels_in: CTICHINSTATUS_EXTENDED,
    channels_out: CTICHOUTSTATUS_EXTENDED,
    gate: CTIGATE_EXTENDED,
};
/// Combined registers of the extended interface.
pub static EXTENDED_MAP: [hw::regmap::RegInfo; EXTENDED.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(EXTENDED);
/// Combined device and management registers.
pub static MAP: [hw::regmap::RegInfo; CTI.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(CTI);
