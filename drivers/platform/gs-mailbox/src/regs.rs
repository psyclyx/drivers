//! linux: mailbox-wc.c, gsa_mbox.c.
hw::regs! {
    /// Whitechapel mailbox.
    pub map MBOX {
        /// MCU control.
        CONTROL: u32 = 0x00, unordered;
        /// Doorbell generation.
        INTGR: u32 = 0x20, array(2, 32);
        /// Acknowledge pending interrupts.
        INTCR: u32 = 0x24, array(2, 32), unordered;
        /// Suppressed channels.
        INTMR: u32 = 0x28, array(2, 32), unordered;
        /// Raw pending channels.
        INTSR: u32 = 0x2c, array(2, 32), unordered;
        /// Unmasked pending channels.
        INTMSR: u32 = 0x30, array(2, 32), unordered;
        /// Payload registers.
        SHARED: u32 = 0x80, array(16, 4), unordered;
    }
}
