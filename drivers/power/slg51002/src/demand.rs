//! LDO matrix as a physical supply bank. Linux
//! slg51002-regulator.c slg51002_regulator_ops and VOUT_OK.
use crate::{Controller, Error, Invalid, Mode, Rail, Result, Unsupported};
use hw::{Bound, Diag, Sleep};
use i2c::I2c;
use regulator::demand::{Demand, Provider};

/// Temporary physical outputs for a [regulator::demand::Manager].
/// Keep all upstream references and power controls asserted until
/// every output is idle. Apply any necessary initialization and
/// overrides before binding. After an interrupted register update
/// recover the bus, repeat [Controller::start_with] with the original
/// overrides, then call [regulator::demand::Bank::recover].
pub struct Outputs<'a> {
    owner: &'a mut Controller,
    ready: Bound,
}

impl Controller {
    /// Lend the LDO matrix. The watchdog applies to each enabled
    /// output, including live voltage changes and rollback.
    pub fn outputs(&mut self, ready: Bound) -> Result<Outputs<'_>> {
        self.ldo()?;
        if !ready.is_paced() {
            return Err(Invalid::Interval.into());
        }
        Ok(Outputs { owner: self, ready })
    }
}

impl Outputs<'_> {
    fn validate(&self, rail: Rail, request: Demand) -> Result<()> {
        self.owner.ldo()?;
        if request.load_ua.is_some() {
            return Err(Unsupported::Load.into());
        }
        if let Some((min_uv, max_uv)) = request.voltage {
            if self.owner.mode() == Mode::Control {
                return Err(Unsupported::Mode.into());
            }
            self.owner
                .limits(rail)?
                .map(min_uv, max_uv)
                .ok_or(Invalid::Voltage {
                    rail: rail.number(),
                    min_uv,
                    max_uv,
                })?;
        }
        Ok(())
    }
}

impl<B: I2c + ?Sized> Provider<B> for Outputs<'_> {
    type Id = Rail;
    type Error = Error;
    fn check(&self, rail: Rail, request: Demand) -> Result<()> {
        self.validate(rail, request)
    }
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rail: Rail,
        request: Demand,
    ) -> Result<()> {
        self.validate(rail, request)?;
        let c = &mut *self.owner;
        if !request.enabled {
            c.set_enabled(b, h, rail, false).await?;
        }
        if let Some((lo, hi)) = request.voltage {
            c.set_voltage(b, h, rail, lo, hi).await?;
        }
        if request.enabled {
            c.set_enabled(b, h, rail, true).await?;
            c.wait_ready(b, h, rail, self.ready).await?;
        }
        Ok(())
    }
}
