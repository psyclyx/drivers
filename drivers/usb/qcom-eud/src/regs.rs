//! linux: drivers/soc/qcom/eud.c EUD_REG_*.
hw::regs! {
    /// EUD cable and attachment controls. The serial FIFOs belong to a
    /// separate function.
    pub map EUD {
        /// Interrupt enables. A platform may select a different group.
        INT1_EN_MASK:u32=0x024,array(8,4),unordered;
        /// Latched group 1 interrupt causes.
        INT_STATUS_1:u32=0x044,unordered;
        /// Current logical levels.
        CTL_OUT_1:u32=0x074,unordered;
        /// High then low acknowledges VBUS.
        VBUS_INT_CLR:u32=0x080,unordered;
        /// High then low acknowledges charger state.
        CHGR_INT_CLR:u32=0x084,unordered;
        /// Local mode selection.
        CSR_EUD_EN:u32=0x1014,unordered;
        /// Re-establish software attachment after safe mode.
        SW_ATTACH_DET:u32=0x1018,unordered;
        /// Low byte of the UTMI switch delay, written as a halfword.
        UTMI_DELAY_LSB:u16=0x1030,unordered;
        /// High byte of the UTMI switch delay, written as a halfword.
        UTMI_DELAY_MSB:u16=0x1034,unordered;
        /// Delay the enable. linux: `EUD_CHIKNBIT_EN_DEL_CNTR`.
        EN_DEL_CNTR:u32=0x118c,unordered;
    }
}
hw::bitfield! {
    /// Latched causes and interrupt mask bits.
    pub struct Interrupt(u32){
        /// Virtual cable changed.
        VBUS:[2],
        /// Charger gate changed.
        CHGR:[3],
        /// Software attachment lost.
        SAFE_MODE:[4],
    }
}
hw::bitfield! {
    /// CTL_OUT_1.
    pub struct Control(u32){
        /// USB attached.
        ATTACHED:[4],
        /// Charger may use negotiated current.
        CHARGER:[6],
    }
}
/// Registers owned by the USB listener.
pub fn events() -> u32 {
    Interrupt::VBUS.mask() | Interrupt::CHGR.mask() | Interrupt::SAFE_MODE.mask()
}
/// MMIO window extent.
pub const SIZE: usize = 0x2000;
