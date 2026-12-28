//! linux: clk-alpha-pll.c, clk-branch.c, clk-rcg2.c.
//! All banks except APCS are relative to a descriptor offset.
hw::regs! {
    /// Global PLL vote register.
    pub map APCS {
        /// Shared PLL enable votes.
        APCS_PLL_ENA_VOTE: u32 = 0x7_9000, unordered;
    }
}
hw::regs! {
    /// Single enable, branch status or vote word.
    pub map BRANCH {
        /// Enable and halt state.
        CBCR: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// Single block reset.
    pub map RESET {
        /// Block asynchronous reset.
        BCR: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// Linear divider register.
    pub map DIVIDER {
        /// Divide by field plus one.
        DIV: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// Fabia PLL bank.
    pub map FABIA {
        /// Control and lock.
        PLL_MODE: u32 = 0x00, unordered;
        /// Integer factor.
        PLL_L_VAL: u32 = 0x04, unordered;
        /// Calibration factor.
        PLL_CAL_L_VAL: u32 = 0x08, unordered;
        /// Outputs.
        PLL_USER_CTL: u32 = 0x0c, unordered;
        /// User controls.
        PLL_USER_CTL_U: u32 = 0x10, unordered;
        /// Configuration.
        PLL_CONFIG_CTL: u32 = 0x14, unordered;
        /// Upper configuration.
        PLL_CONFIG_CTL_U: u32 = 0x18, unordered;
        /// Trim settings.
        PLL_TEST_CTL: u32 = 0x1c, unordered;
        /// Upper test.
        PLL_TEST_CTL_U: u32 = 0x20, unordered;
        /// Calibration status.
        PLL_STATUS: u32 = 0x24, unordered;
        /// Run or standby.
        PLL_OPMODE: u32 = 0x2c, unordered;
        /// Fractional multiplier.
        PLL_FRAC: u32 = 0x38, unordered;
    }
}
hw::regs! {
    /// Agera PLL bank.
    pub map AGERA {
        /// Control and lock.
        AGERA_MODE: u32 = 0x00, unordered;
        /// Integer factor.
        AGERA_L_VAL: u32 = 0x04, unordered;
        /// Fractional multiplier.
        AGERA_ALPHA_VAL: u32 = 0x08, unordered;
        /// Post-divider.
        AGERA_USER_CTL: u32 = 0x0c, unordered;
        /// Configuration.
        AGERA_CONFIG_CTL: u32 = 0x10, unordered;
        /// Upper configuration.
        AGERA_CONFIG_CTL_U: u32 = 0x14, unordered;
        /// Trim.
        AGERA_TEST_CTL: u32 = 0x18, unordered;
        /// Upper test.
        AGERA_TEST_CTL_U: u32 = 0x1c, unordered;
        /// Status.
        AGERA_STATUS: u32 = 0x2c, unordered;
    }
}
hw::regs! {
    /// Taycan EKO_T PLL bank.
    pub map TAYCAN {
        /// Control, latch and lock.
        EVO_MODE: u32 = 0x00, unordered;
        /// Run or standby. Common to the three canoe types.
        EVO_OPMODE: u32 = 0x04, unordered;
        /// Integer factor, two calibration factors above it.
        EVO_L_VAL: u32 = 0x10, unordered;
        /// Fractional multiplier.
        TAYCAN_ALPHA_VAL: u32 = 0x14, unordered;
        /// Outputs, post-dividers and vote mode.
        TAYCAN_USER_CTL: u32 = 0x18, unordered;
        /// User controls.
        TAYCAN_USER_CTL_U: u32 = 0x1c, unordered;
        /// Configuration words.
        TAYCAN_CONFIG_CTL: u32 = 0x20, array(3,4), unordered;
        /// Test words.
        TAYCAN_TEST_CTL: u32 = 0x2c, array(2,4), unordered;
    }
}
hw::regs! {
    /// Rivian and Pongo EKO_T PLL banks. Mode, state and L are those of
    /// [`TAYCAN`].
    pub map RIVIAN {
        /// Outputs and vote mode.
        RIVIAN_USER_CTL: u32 = 0x14, unordered;
        /// User controls.
        RIVIAN_USER_CTL_U: u32 = 0x18, unordered;
        /// Configuration words.
        RIVIAN_CONFIG_CTL: u32 = 0x1c, array(4,4), unordered;
        /// Test words. Rivian has the first two.
        RIVIAN_TEST_CTL: u32 = 0x2c, array(5,4), unordered;
    }
}
hw::regs! {
    /// One word outside the common banks: a mux, a probe write or a
    /// memory handshake.
    pub map WORD {
        /// The word.
        WORD_REG: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// RCG2 and optional DFS performance levels.
    pub map RCG {
        /// Force and update.
        CMD_RCGR: u32 = 0x00, unordered;
        /// Divider, mux and dual edge.
        CFG_RCGR: u32 = 0x04, unordered;
        /// Numerator.
        M_REG: u32 = 0x08, unordered;
        /// Inverted difference.
        N_REG: u32 = 0x0c, unordered;
        /// Inverted duty.
        D_REG: u32 = 0x10, unordered;
        /// DFS status.
        SE_CMD_DFSR: u32 = 0x14, unordered;
        /// Performance levels.
        SE_PERF_DFSR: u32 = 0x1c, array(8,4), unordered;
        /// DFS numerator.
        SE_PERF_M_DFSR: u32 = 0x5c, array(8,4), unordered;
        /// DFS inverted difference.
        SE_PERF_N_DFSR: u32 = 0x9c, array(8,4), unordered;
    }
}
hw::regs! {
    /// Graphics controller registers outside the clock tree.
    pub map GPUCC {
        /// Cleared by gpu_cc_holi_probe after the PLLs are configured.
        /// The vendor source gives it no name.
        GPUCC_PROBE: u32 = 0x1538, unordered;
    }
}
/// Branch periphery retention, CBCR FORCE_MEM_PERIPH_ON.
pub const RETAIN_PERIPH: u32 = 1 << 13;
/// Branch memory retention, CBCR FORCE_MEM_CORE_ON.
pub const RETAIN_MEM: u32 = 1 << 14;
/// Output control.
pub const OUTCTRL: u32 = 1;
/// Disable Agera bypass.
pub const BYPASSNL: u32 = 1 << 1;
/// Take PLL out of reset.
pub const RESET_N: u32 = 1 << 2;
/// Vote FSM owns PLL.
pub const FSM_ENA: u32 = 1 << 20;
/// Frequency update request.
pub const PLL_UPDATE: u32 = 1 << 22;
/// Software clears update after ACK.
pub const UPDATE_BYPASS: u32 = 1 << 23;
/// Legacy FSM interface.
pub const FSM_LEGACY: u32 = 1 << 24;
/// Update captured.
pub const ACK_LATCH: u32 = 1 << 29;
/// Vote active.
pub const ACTIVE: u32 = 1 << 30;
/// PLL locked.
pub const LOCK: u32 = 1 << 31;
/// Taycan calibration has not run since power on.
pub const EVO_PCAL_NOT_DONE: u32 = 1 << 8;
/// Pongo reference is present.
pub const PONGO_XO_PRESENT: u32 = 1 << 10;
/// Pongo runs from its own clock.
pub const PONGO_CLOCK_SELECT: u32 = 1 << 12;
/// Taycan multiplier captured.
pub const EVO_ACK_LATCH: u32 = 1 << 13;
/// Taycan multiplier load request.
pub const EVO_LATCH: u32 = 1 << 14;
/// Integer factor field.
pub const EVO_L_MASK: u32 = 0xffff;
/// Integer factor field of Pongo.
pub const PONGO_L_MASK: u32 = 0xfff;
/// Taycan enable follows the shared votes.
pub const TAYCAN_VOTE_RUN: u32 = 1 << 25;
/// Rivian enable follows the shared votes.
pub const RIVIAN_VOTE_RUN: u32 = 1 << 21;
/// Main, even and odd PLL outputs.
pub const PLL_OUT_MASK: u32 = 7;
/// Pongo outputs.
pub const PONGO_OUT_MASK: u32 = 3;
/// Branch state of the NoC handshake, bits 30 to 28.
pub const NOC_FSM_STATUS: hw::Field<u32> = hw::Field::new(28, 3);
/// The branch is running although the NoC reports it idle.
pub const NOC_FSM_ON: u32 = 2;
/// Hardware clock control of a root.
pub const HW_CLK_CTRL: u32 = 1 << 20;
/// Branch halted.
pub const CLK_OFF: u32 = 1 << 31;
/// Root stopped.
pub const ROOT_OFF: u32 = 1 << 31;
/// Force root clock.
pub const ROOT_EN: u32 = 2;
/// Commit generator configuration.
pub const UPDATE: u32 = 1;
/// Hardware control, mode, mux and HID fields.
pub const CFG_MASK: u32 = 0x10_371f;
/// Fractional mode.
pub const DUAL_EDGE: u32 = 2 << 12;

/// Linux debugcc-holi.c and clk-debug.c. Each map is relative to the
/// corresponding clock controller's own register aperture.
pub mod debug {
    hw::regs! {
        /// Global mux and XO cycle counter.
        pub map GCC {
            /// GCC debug source.
            GCC_DEBUG_CLK_CTL: u32 = 0x62000, unordered;
            /// GCC post-divider.
            GCC_DEBUG_DIV_CTL: u32 = 0x30000, unordered;
            /// GCC measurement branch.
            GCC_DEBUG_CBCR: u32 = 0x30004, unordered;
            /// Quarter-rate reference gate.
            XO_DIV4_CBCR: u32 = 0x28008, unordered;
            /// Reference terminal count and controls.
            MEASURE_CTL: u32 = 0x62038, unordered;
            /// Completion and edge count.
            MEASURE_STATUS: u32 = 0x6203c, unordered;
        }
    }
    hw::regs! {
        /// CPU clock mux.
        pub map CPU {
            /// CPU debug source, post-divider and enable.
            CPU_DEBUG_CLK_CTL: u32 = 0, unordered;
        }
    }
    hw::regs! {
        /// Display clock mux.
        pub map DISP {
            /// Display debug source.
            DISP_DEBUG_CLK_CTL: u32 = 0x7000, unordered;
            /// Display post-divider.
            DISP_DEBUG_DIV_CTL: u32 = 0x3000, unordered;
            /// Display measurement branch.
            DISP_DEBUG_CBCR: u32 = 0x3004, unordered;
        }
    }
    hw::regs! {
        /// Memory clock period.
        pub map MC {
            /// DRAM clock period in picoseconds.
            MCCC_PERIOD: u32 = 0x20, unordered;
        }
    }
    /// Debug branch gate.
    pub const CBCR_ENA: u32 = 1;
    /// Terminal count at one fourth of XO.
    pub const XO_DIV4_TERM_CNT_MASK: u32 = (1 << 20) - 1;
    /// Measurement start.
    pub const CNT_EN: u32 = 1 << 20;
    /// Reset the counter.
    pub const CLR_CNT: u32 = 1 << 21;
    /// Counter result.
    pub const MEASURE_CNT: u32 = (1 << 25) - 1;
    /// Counter valid.
    pub const XO_DIV4_CNT_DONE: hw::Field<u32> = hw::Field::bit(25);
}
