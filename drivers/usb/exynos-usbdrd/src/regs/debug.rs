//! eUSB PHY debug port.
//! linux: `eusb-phy-reg.h`.

hw::regs! {
    /// eUSB PHY debug port.
    pub map EUSB_PHY {
        /// Port reset state machine.
        PHY_CR_XCVR0_DIG_CTL_EUSB_STATE_JMP_DBG_OUT: State = 0x15c, unordered;
    }
}
hw::bitfield! {
    /// Port reset state machine.
    pub struct State(u32) {
        EUSB_STATE_JMP_DBG_OUT: [0..5],
    }
}
