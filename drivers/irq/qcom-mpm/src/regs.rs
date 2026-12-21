//! linux: drivers/irqchip/qcom-mpm.c. The timer occupies two words.
hw::regs! {
    /// Holi request RAM.
    pub map VMPM {
        /// Architectural deadline low word.
        TIMER_LO: u32 = 0x00, unordered;
        /// Architectural deadline high word.
        TIMER_HI: u32 = 0x04, unordered;
        /// Wake enable.
        MPM_REG_ENABLE: u32 = 0x08, array(3, 4), unordered;
        /// Falling edge.
        MPM_REG_FALLING_EDGE: u32 = 0x14, array(3, 4), unordered;
        /// Rising edge.
        MPM_REG_RISING_EDGE: u32 = 0x20, array(3, 4), unordered;
        /// High level.
        MPM_REG_POLARITY: u32 = 0x2c, array(3, 4), unordered;
        /// Latched sources.
        MPM_REG_STATUS: u32 = 0x38, array(3, 4), unordered;
    }
}
hw::regs! {
    /// Separate interrupt window.
    pub map IPC {
        /// Notify RPM.
        IPC_TRIGGER: u32 = 0x00;
    }
}
/// RPM wake request bit.
pub const MPM_NOTIFY: u32 = 2;
/// Pins in the three-bank message format.
pub const PINS: u8 = 96;
/// Words per field.
pub const WORDS: usize = 3;
/// Architectural timer frequency on Holi.
pub const ARCH_TIMER_HZ: u32 = 19_200_000;
