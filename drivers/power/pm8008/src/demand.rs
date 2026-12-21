//! Physical requests over the seven PM8008 rails. Linux
//! qcom_pm8008-regulator.c pm8008_regulator_set_load,
//! pm8008_regulator_set_voltage and pm8008_regulator_enable.
use crate::{Controller, Error, Invalid, Limits, Rail, Result, Settings, State};
use hw::{Diag, Sleep};
use regulator::demand::{Demand, Provider};
use spmi::Spmi;

fn resolve(rail: Rail, limits: Limits, old: Settings, next: Demand) -> Result<Settings> {
    let uv = match next.voltage {
        Some((lo, hi)) => limits.select(rail, lo, hi).ok_or(Invalid::Voltage)?.uv,
        None if next.enabled && limits.select(rail, old.uv, old.uv).is_none() => {
            return Err(Invalid::Voltage.into());
        }
        None => old.uv,
    };
    let primary = next
        .load_ua
        .map_or(old.primary, |ua| limits.drive(ua).code());
    Ok(Settings {
        uv,
        enabled: next.enabled,
        primary,
    })
}

impl Controller {
    fn requested(&self, rail: Rail, request: Demand) -> Result<Settings> {
        if self.state() != State::Active {
            return Err(Invalid::State.into());
        }
        resolve(
            rail,
            self.limits(rail),
            self.settings(rail).ok_or(Invalid::State)?,
            request,
        )
    }

    /// Prospective minimum input voltages in [crate::Supply] order after
    /// replacing a single rail's aggregate. Use a
    /// [regulator::demand::Manager::preview] result. Raise each parent
    /// to the maximum of [Self::inputs] and these floors before changing
    /// a request. Retain both sets of floors until commit or recovery.
    pub fn planned_inputs(&self, rail: Rail, request: Demand) -> Result<[u32; 5]> {
        self.inputs_with(Some((rail, self.requested(rail, request)?)))
    }
}

impl<B: Spmi + ?Sized> Provider<B> for Controller {
    type Id = Rail;
    type Error = Error;
    fn check(&self, rail: Rail, request: Demand) -> Result<()> {
        self.requested(rail, request).map(|_| ())
    }
    /// Apply a settled aggregate. An absent voltage or load leaves the
    /// corresponding field unchanged. Disable an outgoing rail before
    /// changing those fields. Restore any interrupted register update
    /// with [Controller::restore] before [regulator::demand::Bank::recover].
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        request: Demand,
    ) -> Result<()> {
        let next = self.requested(rail, request)?;
        let old = self.settings(rail).ok_or(Invalid::State)?;
        if old.enabled && !next.enabled {
            self.set_enabled(b, h, rail, false).await?;
        }
        if old.uv != next.uv {
            self.set_voltage(b, h, rail, next.uv, next.uv).await?;
        }
        if old.primary != next.primary
            && let Some(ua) = request.load_ua
        {
            self.set_load(b, h, rail, ua).await?;
        }
        if !old.enabled && next.enabled {
            self.set_enabled(b, h, rail, true).await?;
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn placement_and_drive() {
    let rail = if kani::any() { Rail::L1 } else { Rail::L5 };
    let limits = Limits::linux(rail);
    let old = Settings {
        uv: kani::any(),
        primary: kani::any(),
        enabled: kani::any(),
    };
    let request = Demand {
        enabled: kani::any(),
        voltage: kani::any(),
        load_ua: kani::any(),
    };
    if let Ok(next) = resolve(rail, limits, old, request) {
        assert_eq!(next.enabled, request.enabled);
        if let Some((lo, hi)) = request.voltage {
            assert!(lo <= next.uv && next.uv <= hi);
            assert!(limits.min_uv <= next.uv && next.uv <= limits.max_uv);
        } else {
            assert_eq!(next.uv, old.uv);
        }
        if let Some(ua) = request.load_ua {
            assert_eq!(next.primary, limits.drive(ua).code());
        } else {
            assert_eq!(next.primary, old.primary);
        }
    }
}
