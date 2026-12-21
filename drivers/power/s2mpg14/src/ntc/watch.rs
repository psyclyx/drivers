//! Per-channel NTC warning rearm and interrupt routing.
//! linux: s2mpg15_spmic_thermal_irq, s2mpg15_spmic_thermal_set_trips.
use super::{Controller, Curve, Diag, I2c, Invalid, Result, Rounding, Sleep, comparators};
use thermal::{Trip, Window};

/// Delivery for one side of a thermistor warning window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    /// No next edge on this side.
    Disabled,
    /// The programmed threshold lies beyond the current code.
    Interrupt,
    /// This edge cannot be distinguished at interrupt resolution.
    /// Keep the measurement worker scheduled until it can be armed.
    Poll,
}
fn delivery(edge: Option<i32>, clear: bool) -> Delivery {
    match (edge, clear) {
        (None, _) => Delivery::Disabled,
        (Some(_), true) => Delivery::Interrupt,
        (Some(_), false) => Delivery::Poll,
    }
}

/// Observation and next warning sources for one thermistor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use = "schedule fresh measurements for polling edges"]
pub struct Watch {
    /// Full twelve-bit sample.
    pub raw: u16,
    /// Unfiltered millidegrees Celsius.
    pub temperature: i32,
    /// Selected falling and rising edges in millidegrees Celsius.
    pub window: Window,
    /// Falling temperature delivery.
    pub cold: Delivery,
    /// Rising temperature delivery.
    pub hot: Delivery,
}
impl Watch {
    /// Compute the same decision as [`Controller::watch_ntc`] from an
    /// existing measurement. Explicit trips must lie inside calibration.
    pub fn plan(raw: u16, curve: Curve<'_>, trips: &[Trip]) -> Result<Self> {
        Self::select(raw, curve, trips).map(|(watch, _)| watch)
    }
    fn select(raw: u16, curve: Curve<'_>, trips: &[Trip]) -> Result<(Self, [u8; 2])> {
        if !(1..=0xfff).contains(&raw) {
            return Err(Invalid::Sample.into());
        }
        let temperature = curve.temperature_rounded(u32::from(raw), Rounding::Hotter);
        let window = Window::around(temperature, trips);
        let [low, high] = comparators(curve, window)?;
        let code = (raw >> 4) as u8;
        // In the same ADC bucket a comparator could already be asserted.
        // Equal programmed bytes also leave no open interval.
        let cold = delivery(window.low, low > high && code < low);
        let hot = delivery(window.high, low > high && code > high);
        Ok((
            Self {
                raw,
                temperature,
                window,
                cold,
                hot,
            },
            [low, high],
        ))
    }
    /// Whether interrupt delivery alone is insufficient.
    pub fn needs_poll(self) -> bool {
        self.hot == Delivery::Poll || self.cold == Delivery::Poll
    }
    pub(crate) fn enables(self, index: u8, previous: u64) -> u64 {
        let hot = 1u64 << (48 + index);
        let cold = 1u64 << (56 + index);
        (previous & !(hot | cold))
            | if self.hot == Delivery::Interrupt {
                hot
            } else {
                0
            }
            | if self.cold == Delivery::Interrupt {
                cold
            } else {
                0
            }
    }
}

impl Controller {
    /// Sample one enabled thermistor and take ownership of its two warning
    /// interrupts. Leave the hardware fault and all other enables intact.
    /// A polling edge is masked. The caller must arrange new observations
    /// while [`Watch::needs_poll`] holds, including across power transitions.
    ///
    /// Serialize with mask changes. Keep the parent masked until the worker
    /// has drained pending events. On interruption restore the bus, restart
    /// the controller if outside [`crate::State::Running`], and retry.
    pub async fn watch_ntc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: u8,
        curve: Curve<'_>,
        trips: &[Trip],
    ) -> Result<Watch> {
        let raw = self.ntc_code(b, h, index).await?;
        let (watch, codes) = Watch::select(raw, curve, trips)?;
        let enabled = watch.enables(index, self.enabled());
        if watch.cold == Delivery::Interrupt || watch.hot == Delivery::Interrupt {
            Self::warnings(b, h, index, codes).await?;
        }
        if self.enabled() != enabled {
            self.set_interrupts(b, h, enabled).await?;
        }
        Ok(watch)
    }
}
