//! Shared PMU clock output, linux: st21nfc_exynos_clk_control.
//!
//! Hold the platform's oscillator and regulator votes separately. The
//! caller lends the PMU's [`syscon::Syscon`] while the bank is powered.
//! The external pad mode delegates level changes to the clock-request
//! input. The direct mode can follow host-captured clock-request edges.
//! Use one owner per field. When a PMU voter manages the external gate,
//! acquire its vote and use only [`Pad::status`] here.
use crate::{Error, Fault, Invalid, Result};
use hw::{Kind, Reg, error::BusError};
use syscon::Syscon;
const CLOCK: u32 = 1;
const EXTERNAL: u32 = 1 << 16;

/// Clock output control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Software writes the clock enable bit.
    Direct,
    /// The external request line controls the clock in hardware.
    External,
}
impl Route {
    pub(crate) const fn mask(self) -> u32 {
        match self {
            Self::Direct => CLOCK,
            Self::External => EXTERNAL,
        }
    }
}
/// Live PMU pad state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// EXYNOS_CLK_MASK.
    pub clock: bool,
    /// EXYNOS_EXTPAD_CONTROL_EN_MASK.
    pub external: bool,
}
impl Status {
    /// Decode both fields even if only one is software controlled.
    pub const fn decode(bits: u32) -> Self {
        Self {
            clock: bits & CLOCK != 0,
            external: bits & EXTERNAL != 0,
        }
    }
    /// Value of the selected field.
    pub const fn enabled(self, route: Route) -> bool {
        match route {
            Route::Direct => self.clock,
            Route::External => self.external,
        }
    }
}
/// Caller-selected PMU pad and owned field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pad {
    reg: Reg<u32>,
    route: Route,
}
fn fault(kind: Kind) -> Error {
    if kind == Kind::Gone {
        Error::Gone
    } else {
        Fault::Clock(kind).into()
    }
}
impl Pad {
    /// Supply a byte offset in the shared PMU register bank.
    pub const fn new(offset: usize, route: Route) -> Result<Self> {
        if !offset.is_multiple_of(4) {
            return Err(Error::Invalid(Invalid::Clock));
        }
        Ok(Self {
            reg: Reg::new(offset),
            route,
        })
    }
    /// Read state independently of the requested route.
    pub fn status(self, pmu: &(impl Syscon + ?Sized)) -> Result<Status> {
        Ok(Status::decode(pmu.status(self.reg).map_err(fault)?))
    }
    /// Modify only the selected bit and require a matching readback.
    /// Retry on a recoverable failure before dropping the PMU vote.
    pub fn enable(self, pmu: &mut (impl Syscon + ?Sized), on: bool) -> Result<Status> {
        let mask = self.route.mask();
        let old = self.status(pmu)?;
        if old.enabled(self.route) == on {
            return Ok(old);
        }
        pmu.update(self.reg, mask, if on { mask } else { 0 })
            .map_err(|e| fault(e.bus_kind()))?;
        let current = self.status(pmu)?;
        if current.enabled(self.route) != on {
            return Err(Fault::ClockReadback.into());
        }
        Ok(current)
    }
}
