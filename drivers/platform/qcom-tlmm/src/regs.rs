//! PINGROUP, SDC_QDSD_PINGROUP and UFS_RESET. Pad registers have the
//! same place on every SoC here. [`canoe`] has what differs there.
hw::regs! {
    /// Holi register file.
    pub map TLMM {
        /// Bias, mux, drive, OE and extended GPIO.
        GPIO_CFG: u32 = 0x10_0000, array(156, 0x1000), unordered;
        /// Input and output.
        GPIO_IN_OUT: u32 = 0x10_0004, array(156, 0x1000), unordered;
        /// Enable, sense and target.
        GPIO_INTR_CFG: u32 = 0x10_0008, array(156, 0x1000), unordered;
        /// Write zero to clear.
        GPIO_INTR_STATUS: u32 = 0x10_000c, array(156, 0x1000), unordered;
        /// Wake source enable.
        WAKE_ENABLE: u32 = 0x19_c000, array(7, 4), unordered;
        /// eMMC clock, command and data.
        SDC1_CTL: u32 = 0x1a_0000, unordered;
        /// Return clock pull.
        SDC1_RCLK_CTL: u32 = 0x1a_1000, unordered;
        /// SD clock, command and data.
        SDC2_CTL: u32 = 0x1a_2000, unordered;
        /// UFS reset pull and drive.
        UFS_RESET_CTL: u32 = 0x1a_e000, unordered;
        /// UFS reset output.
        UFS_RESET_IO: u32 = 0x1a_e004, unordered;
    }
}
/// Canoe (SM8850), window 0x0f000000, 0x202000 bytes.
/// linux: pinctrl-canoe.c.
pub mod canoe {
    hw::regs! {
        /// Canoe register file.
        pub map TLMM_CANOE {
            /// Bias, mux, drive, OE and extended GPIO.
            GPIO_CFG: u32 = 0x10_0000, array(217, 0x1000), unordered;
            /// Input and output.
            GPIO_IN_OUT: u32 = 0x10_0004, array(217, 0x1000), unordered;
            /// Enable, sense, wake gate and target.
            GPIO_INTR_CFG: u32 = 0x10_0008, array(217, 0x1000), unordered;
            /// Write zero to clear.
            GPIO_INTR_STATUS: u32 = 0x10_000c, array(217, 0x1000), unordered;
            /// SD clock, command and data.
            SDC2_CTL: u32 = 0x1d_d000, unordered;
            /// UFS reset pull and drive.
            UFS_RESET_CTL: u32 = 0x1e_8004, unordered;
            /// UFS reset output.
            UFS_RESET_IO: u32 = 0x1e_9000, unordered;
            /// Pad mode of the serial engines that can do I3C.
            QUP_I3C_MODE: u32 = 0x1f_7000, array(10, 0x1000), unordered;
        }
    }
}
