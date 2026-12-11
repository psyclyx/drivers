//! Pure codecs: the fractional clock divider ([`clock`]), latency
//! tolerance ([`ltr`]) and the function type ([`Function`]).

pub mod clock;
pub mod ltr;

pub use clock::{Divider, set_rate};
pub use ltr::ltr_value;

/// `enum intel_lpss_dev_type`: the host controller behind an LPSS
/// function (`LPSS_PRIV_CAPS` bits 7:4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Function {
    /// `LPSS_DEV_I2C`: a Synopsys DesignWare I2C controller (Linux's
    /// `i2c_designware` cell).
    I2c,
    /// `LPSS_DEV_UART`: a DesignWare 8250 UART (`dw-apb-uart`).
    Uart,
    /// `LPSS_DEV_SPI`: a PXA2xx-compatible SSP (`pxa2xx-spi`).
    Spi,
}

impl Function {
    /// `intel_lpss_assign_devs`: decode the type field; `None` for any
    /// other value (`-ENODEV`).
    #[must_use]
    pub const fn from_type(t: u32) -> Option<Self> {
        match t {
            0 => Some(Self::I2c),
            1 => Some(Self::Uart),
            2 => Some(Self::Spi),
            _ => None,
        }
    }
    /// Linux's MFD cell name for the function.
    #[must_use]
    pub const fn cell_name(self) -> &'static str {
        match self {
            Self::I2c => "i2c_designware",
            Self::Uart => "dw-apb-uart",
            Self::Spi => "pxa2xx-spi",
        }
    }
    /// Does Linux register the fractional divider for it
    /// (`intel_lpss_register_clock`: every function but I2C)?
    #[must_use]
    pub const fn has_divider(self) -> bool {
        !matches!(self, Self::I2c)
    }
}
