//! Power key and reset-input events from PMIC interrupt workers.
//! linux: input/misc/qpnp-power-on.c qpnp_pon_input_dispatch().
use crate::{Controller, Invalid, Keys, Result, State};
use core::time::Duration;
use hw::{Diag, Instant, Sleep};
use spmi::Spmi;

/// PON interrupt source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// KPDPWR.
    Power,
    /// RESIN.
    Resin,
}

/// Changes to publish for one hardware edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    /// Suppressed bounce or unchanged press.
    Quiet,
    /// Key asserted.
    Press,
    /// Key deasserted.
    Release,
    /// Publish press followed by release for a missed short press.
    Tap,
}

/// Per-controller input history. The worker passes only the key
/// whose edge was latched. The other key is left unchanged.
pub struct Reporter {
    period: Duration,
    power_release: Option<Instant>,
    previous: Keys,
}
impl Reporter {
    /// Begin with released keys. A zero period disables software
    /// debounce. Use [`Controller::reporter`] for the hardware interval.
    #[must_use]
    pub const fn new(period: Duration) -> Self {
        Self {
            period,
            power_release: None,
            previous: Keys {
                power: false,
                resin: false,
            },
        }
    }
    /// Post-release interval applied only to KPDPWR.
    #[must_use]
    pub const fn period(&self) -> Duration {
        self.period
    }
    /// Most recent published state of each key.
    #[must_use]
    pub const fn pressed(&self) -> Keys {
        self.previous
    }
    pub(crate) fn suppress(&self, key: Key, now: Instant) -> bool {
        key == Key::Power
            && self
                .power_release
                .is_some_and(|release| now.since(release) < self.period)
    }
    pub(crate) fn publish(&mut self, key: Key, now: Instant, keys: Keys) -> Report {
        let (old, pressed) = match key {
            Key::Power => {
                if !keys.power {
                    self.power_release = Some(now);
                }
                (&mut self.previous.power, keys.power)
            }
            Key::Resin => (&mut self.previous.resin, keys.resin),
        };
        match (core::mem::replace(old, pressed), pressed) {
            (true, true) => Report::Quiet,
            (true, false) => Report::Release,
            (false, true) => Report::Press,
            (false, false) => Report::Tap,
        }
    }
    /// Service a latched key interrupt in worker context. Debounced
    /// interrupts issue no bus commands. No state is consumed until
    /// the sample completes. Polling clients should use [`Controller::keys`].
    pub async fn dispatch<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        pon: &Controller,
        b: &mut B,
        h: &H,
        key: Key,
    ) -> Result<Report> {
        if pon.state() != State::Running {
            return Err(Invalid::State.into());
        }
        if self.suppress(key, h.now()) {
            return Ok(Report::Quiet);
        }
        let keys = pon.keys(b, h).await?;
        Ok(self.publish(key, h.now(), keys))
    }
}
