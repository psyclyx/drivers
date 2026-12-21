//! Posted write and readback at the selected doorbell.
//! linux: s51xx_pcie.c s51xx_pcie_send_doorbell_int.
hw::regs! {
    /// Relative to the resolved doorbell address in BAR0.
    pub map REGISTERS{
        /// AP to modem interrupt. A readback drains the posted write.
        DOORBELL: Notification=0x00;
    }
}
hw::bitfield! {
    /// linux: modem_ctrl_s5100.c DOORBELL_INT_MASK.
    pub struct Notification(u32){
        /// Interrupt number.
        INDEX:[0..16],
        /// Send this indication.
        VALID:[16],
    }
}
