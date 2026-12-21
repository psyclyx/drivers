//! Variable-voltage regulator votes.
//! linux: s2mpg14_set_voltage_sel, s2mpg15_set_voltage_sel and
//! regulator_set_voltage_time_sel.
use super::{Diag, I2c, Invalid, LinearRange, Power, Rail, Result, Sleep, Switch, Voltage};
use crate::Error;
use regulator::Level;

/// One rail with an increasing table of operating voltages. Positive
/// levels index the table starting at one. Level zero disables the rail.
/// Use [`regulator::Manager`] if multiple clients share it. Every client
/// must tolerate every level above its own minimum.
pub struct Levels<'a> {
    switch: Switch,
    requests: &'a [Voltage],
    recovery: bool,
}

fn validate(range: LinearRange, requests: &[Voltage]) -> Result<()> {
    if requests.is_empty() || requests.len() > usize::from(u16::MAX) {
        return Err(Invalid::Voltage.into());
    }
    let mut previous = 0;
    for request in requests {
        let target = range
            .map(request.min_uv, request.max_uv)
            .ok_or(Invalid::Voltage)?;
        if request.rate == Some(0) || target.uv <= previous {
            return Err(Invalid::Voltage.into());
        }
        previous = target.uv;
    }
    Ok(())
}
impl<'a> Levels<'a> {
    /// Consume an exclusive rail handle and validate each operating point
    /// before I/O. The lowest selector inside each window must increase.
    pub fn new(switch: Switch, requests: &'a [Voltage]) -> Result<Self> {
        let range = switch.chip.descriptor(switch.rail)?.range;
        validate(range, requests)?;
        Ok(Self {
            switch,
            requests,
            recovery: false,
        })
    }
    /// Physical regulator.
    pub const fn rail(&self) -> Rail {
        self.switch.rail
    }
    /// Operating points in level order.
    pub const fn requests(&self) -> &'a [Voltage] {
        self.requests
    }
    /// A write may still be settling. Retry with the same provider.
    pub const fn pending_settle(&self) -> bool {
        self.recovery
    }
}

impl<B: I2c + ?Sized> Level<Power<'_, B>> for Levels<'_> {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, B>,
        h: &H,
        level: u16,
    ) -> Result<()> {
        let on = u16::from(level != 0);
        let chip = power.pmic.chip();
        self.switch.request(chip, on)?;
        let rail = self.rail();
        let voltage = match level.checked_sub(1) {
            None => None,
            Some(index) => Some(
                *self
                    .requests
                    .get(usize::from(index))
                    .ok_or(Invalid::Level(level))?,
            ),
        };
        // A digital selector may read back the requested voltage before
        // the analog output has settled. On cancellation wait out the
        // full possible ramp before changing it again.
        // The PMIC tracks the actual selector delta and the time already
        // spent in the wait, including changes by other providers.
        if let Some(request) = voltage {
            self.recovery |= request.rate.is_some();
            power.pmic.set_voltage(power.bus, h, rail, request).await?;
        }
        self.recovery = on != 0 || power.pmic.pending_settle();
        self.switch.level(power, h, on).await?;
        self.recovery = false;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn ordered_selectors() {
    let range = LinearRange::new(1_800_000, 0, 63, 25_000);
    let request = || Voltage {
        min_uv: kani::any(),
        max_uv: kani::any(),
        rate: None,
    };
    let values = [request(), request()];
    if validate(range, &values).is_ok() {
        let [a, b] = values.map(|v| range.map(v.min_uv, v.max_uv).unwrap());
        assert!(a.selector < b.selector && b.selector <= 63);
        assert!(a.uv >= values[0].min_uv && a.uv <= values[0].max_uv);
        assert!(b.uv >= values[1].min_uv && b.uv <= values[1].max_uv);
    }
}
