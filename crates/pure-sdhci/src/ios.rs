//! The bus settings Linux keeps in `struct mmc_ios` (`include/linux/mmc/host.h`),
//! as enums the driver and the card layer agree on.

/// `MMC_BUS_WIDTH_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BusWidth {
    /// `MMC_BUS_WIDTH_1`.
    #[default]
    W1,
    /// `MMC_BUS_WIDTH_4`.
    W4,
    /// `MMC_BUS_WIDTH_8`.
    W8,
}

impl BusWidth {
    /// Data lines.
    #[inline]
    #[must_use]
    pub const fn lines(self) -> u8 {
        match self {
            Self::W1 => 1,
            Self::W4 => 4,
            Self::W8 => 8,
        }
    }
}

/// `MMC_TIMING_*`: the bus speed mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Timing {
    /// `MMC_TIMING_LEGACY`.
    #[default]
    Legacy,
    /// `MMC_TIMING_MMC_HS`.
    MmcHs,
    /// `MMC_TIMING_SD_HS`.
    SdHs,
    /// `MMC_TIMING_UHS_SDR12`.
    UhsSdr12,
    /// `MMC_TIMING_UHS_SDR25`.
    UhsSdr25,
    /// `MMC_TIMING_UHS_SDR50`.
    UhsSdr50,
    /// `MMC_TIMING_UHS_SDR104`.
    UhsSdr104,
    /// `MMC_TIMING_UHS_DDR50`.
    UhsDdr50,
    /// `MMC_TIMING_MMC_DDR52`.
    MmcDdr52,
    /// `MMC_TIMING_MMC_HS200`.
    MmcHs200,
    /// `MMC_TIMING_MMC_HS400`.
    MmcHs400,
}

impl Timing {
    /// `sdhci_set_ios`: these timings set `SDHCI_CTRL_HISPD`.
    #[inline]
    #[must_use]
    pub const fn high_speed(self) -> bool {
        matches!(
            self,
            Self::SdHs
                | Self::MmcHs
                | Self::MmcHs400
                | Self::MmcHs200
                | Self::MmcDdr52
                | Self::UhsSdr50
                | Self::UhsSdr104
                | Self::UhsDdr50
                | Self::UhsSdr25
        )
    }
    /// `sdhci_timing_has_preset`: timings with a preset value register.
    #[inline]
    #[must_use]
    pub const fn has_preset(self) -> bool {
        matches!(
            self,
            Self::UhsSdr12
                | Self::UhsSdr25
                | Self::UhsSdr50
                | Self::UhsSdr104
                | Self::UhsDdr50
                | Self::MmcDdr52
        )
    }
    /// `sdhci_set_uhs_signaling`: the `HOST_CONTROL2.UHS_MODE` value, or
    /// `None` for timings that clear it (legacy, HS).
    #[inline]
    #[must_use]
    pub const fn uhs_mode(self) -> Option<u16> {
        use crate::regs::HostControl2 as H;
        match self {
            Self::MmcHs200 | Self::UhsSdr104 => Some(H::UHS_SDR104),
            Self::UhsSdr12 => Some(H::UHS_SDR12),
            Self::UhsSdr25 => Some(H::UHS_SDR25),
            Self::UhsSdr50 => Some(H::UHS_SDR50),
            Self::UhsDdr50 | Self::MmcDdr52 => Some(H::UHS_DDR50),
            Self::MmcHs400 => Some(H::UHS_HS400),
            Self::Legacy | Self::MmcHs | Self::SdHs => None,
        }
    }
    /// `mmc_card_uhs`: an SD UHS-I timing.
    #[inline]
    #[must_use]
    pub const fn is_uhs(self) -> bool {
        matches!(
            self,
            Self::UhsSdr12 | Self::UhsSdr25 | Self::UhsSdr50 | Self::UhsSdr104 | Self::UhsDdr50
        )
    }
    /// `mmc_card_hs`.
    #[inline]
    #[must_use]
    pub const fn is_hs(self) -> bool {
        matches!(self, Self::SdHs | Self::MmcHs)
    }
}

/// `MMC_SIGNAL_VOLTAGE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SignalVoltage {
    /// `MMC_SIGNAL_VOLTAGE_330`.
    #[default]
    V330,
    /// `MMC_SIGNAL_VOLTAGE_180`.
    V180,
    /// `MMC_SIGNAL_VOLTAGE_120`.
    V120,
}

/// `MMC_SET_DRIVER_TYPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DriverType {
    /// `MMC_SET_DRIVER_TYPE_B` (default, 50 Ω).
    #[default]
    B,
    /// `MMC_SET_DRIVER_TYPE_A`.
    A,
    /// `MMC_SET_DRIVER_TYPE_C`.
    C,
    /// `MMC_SET_DRIVER_TYPE_D`.
    D,
}

impl DriverType {
    /// `HOST_CONTROL2.DRV_TYPE` encoding (`SDHCI_CTRL_DRV_TYPE_*`).
    #[inline]
    #[must_use]
    pub const fn hc2(self) -> u16 {
        match self {
            Self::B => 0,
            Self::A => 1,
            Self::C => 2,
            Self::D => 3,
        }
    }
    /// From the preset value's `DRV` field (`SDHCI_PRESET_DRV_MASK`).
    #[inline]
    #[must_use]
    pub const fn from_hc2(v: u16) -> Self {
        match v & 3 {
            0 => Self::B,
            1 => Self::A,
            2 => Self::C,
            _ => Self::D,
        }
    }
    /// `mmc_driver_type_mask(n)` as the SD/eMMC capability bit:
    /// B = bit 0, A = bit 1, C = bit 2, D = bit 3.
    #[inline]
    #[must_use]
    pub const fn mask(self) -> u8 {
        1 << self.hc2()
    }
}

/// `MMC_POWER_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PowerMode {
    /// `MMC_POWER_OFF`.
    #[default]
    Off,
    /// `MMC_POWER_UP`: VDD on, clock about to start.
    Up,
    /// `MMC_POWER_ON`.
    On,
}

/// The bus settings in force (`struct mmc_ios` without SPI and UHS-II).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Ios {
    /// `clock`: requested SD clock in Hz (0 = off).
    pub clock: u32,
    /// `vdd`: the OCR bit index of the supply voltage.
    pub vdd: u8,
    /// `power_mode`.
    pub power_mode: PowerMode,
    /// `bus_width`.
    pub bus_width: BusWidth,
    /// `timing`.
    pub timing: Timing,
    /// `signal_voltage`.
    pub signal_voltage: SignalVoltage,
    /// `drv_type`.
    pub drv_type: DriverType,
    /// `enhanced_strobe`.
    pub enhanced_strobe: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timing_tables() {
        assert!(Timing::SdHs.high_speed());
        assert!(!Timing::Legacy.high_speed());
        assert!(!Timing::UhsSdr12.high_speed());
        assert!(Timing::UhsSdr12.has_preset());
        assert!(!Timing::MmcHs200.has_preset());
        assert_eq!(Timing::MmcHs200.uhs_mode(), Some(3));
        assert_eq!(Timing::MmcHs400.uhs_mode(), Some(5));
        assert_eq!(Timing::SdHs.uhs_mode(), None);
        assert!(Timing::UhsDdr50.is_uhs() && !Timing::MmcDdr52.is_uhs());
        assert_eq!(DriverType::from_hc2(2), DriverType::C);
        assert_eq!(DriverType::D.mask(), 8);
        assert_eq!(BusWidth::W8.lines(), 8);
        assert_eq!(Ios::default().power_mode, PowerMode::Off);
    }
}
