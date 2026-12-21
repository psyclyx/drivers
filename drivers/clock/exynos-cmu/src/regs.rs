//! Layout shared by the CMUs. linux: zuma/cmucal-sfr.c and ra.c.
use hw::Field;
hw::regs! {
    /// CMU view. The populated indices vary by unit.
    pub map CMU {
        /// Integer PLL enable and feedback dividers.
        PLL_CON3: u32 = 0x010c, array(6, 0x40), unordered;
        /// User mux selection.
        PLL_CON0_MUX: u32 = 0x0600, array(11, 0x10), unordered;
        /// Source selectors.
        CLK_CON_MUX: u32 = 0x1000, array(73, 4), unordered;
        /// Divisors minus one.
        CLK_CON_DIV: u32 = 0x1800, array(72, 4), unordered;
        /// Q-channel gate configuration.
        QCH_CON: u32 = 0x3000, array(70, 4), unordered;
    }
}

hw::regs! {
    /// ETR sideband clock control. linux: HWACG_VCLK_QACTIVE(ATCLK)
    /// and exynos-coresight-etm-zuma.c qch_offset within sfr_base.
    pub map ETR_SFR {
        /// Shared trace clock request.
        QACTIVE: u32 = 0x2c, unordered;
    }
}
/// ATCLK mask and active value in QACTIVE.
pub const ATCLK_REQ: u32 = 1;

hw::regs! {
    /// PMU_ALIVE pads, via the separate system controller.
    pub map PAD {
        /// Oscillator outputs.
        CLKOUT: u32 = 0x3e80, array(2, 4), unordered;
    }
}
/// CLK_CON_MUX and CLK_CON_DIV update pending.
pub const BUSY: Field<u32> = Field::bit(16);
/// Q-channel automatic gating.
pub const ENABLE: u32 = 1;
/// Request the clock in manual mode.
pub const CLOCK_REQ: u32 = 2;
/// Ignore forced power management in manual mode.
pub const IGNORE_FORCE_PM_EN: u32 = 4;
/// PLL_CON3 output selection.
pub const PLL_MUX_SEL: u32 = 1 << 4;
/// PLL_CON3 enable.
pub const PLL_ENABLE: u32 = 1 << 31;
/// CLKOUT active-low enable.
pub const CLKOUT_DISABLE: u32 = 1;
/// CLKOUT source, zero selects TCXO.
pub const CLKOUT_SELECT: u32 = 0x3f00;
