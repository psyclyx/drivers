//! The TEMP pin carries die temperature or one converter's input current.
//! linux: smb1398_div2_cp_get_master_isns, smb1398_div2_cp_get_slave_isns.
use crate::{
    Controller, Error, Fault, Invalid, Pump, Result, State,
    regs::{
        CFG_DIV2_SYNC_CLK_PHASE_90, PERPH0_DIV2_SLAVE, SEL_OUT_HIGHZ, SEL_OUT_IIN_FB, SEL_OUT_VTEMP,
    },
    wire,
};
use hw::{Diag, Sleep, error::BusError, lifecycle::enter, wait::delay};
use spmi::Spmi;
/// Shared ADC input selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sensor {
    /// Primary die temperature.
    Temperature,
    /// Current sense from the selected converter.
    Current(Pump),
}

/// Processed ADC result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measurement {
    /// Die temperature in thousandths of a degree Celsius.
    MilliCelsius(i32),
    /// Input current in µA.
    Microamps(i32),
}

impl Controller {
    /// Wait for the shared pin to settle, then poll the caller's ADC
    /// conversion. The conversion must use Linux's SMB1398 TEMP scale.
    /// Release the pin on ADC errors before returning the failure.
    pub async fn measure<E: BusError>(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        sensor: Sensor,
        conversion: impl Future<Output = core::result::Result<i32, E>>,
    ) -> Result<Measurement> {
        let status = self.status(b, h, Pump::Primary).await?;
        if !status.available() {
            return Err(Invalid::Source.into());
        }
        if let Sensor::Current(pump) = sensor {
            if !status.switching() {
                return Err(Invalid::Source.into());
            }
            if pump == Pump::Secondary && (!self.plan.dual() || !status.paired()) {
                return Err(Invalid::Secondary.into());
            }
            self.phase =
                Some(self.primary.get(b, h, PERPH0_DIV2_SLAVE).await? & CFG_DIV2_SYNC_CLK_PHASE_90);
            enter(h, &mut self.state, State::Sensing);
            match pump {
                Pump::Primary => {
                    if let Some(dev) = self.secondary {
                        dev.mux(b, h, SEL_OUT_HIGHZ).await?;
                    }
                    self.primary.mux(b, h, SEL_OUT_IIN_FB).await?;
                }
                Pump::Secondary => {
                    self.primary.mux(b, h, SEL_OUT_HIGHZ).await?;
                    self.secondary
                        .ok_or(Invalid::Secondary)?
                        .mux(b, h, SEL_OUT_IIN_FB)
                        .await?;
                }
            }
            self.primary
                .set(b, h, PERPH0_DIV2_SLAVE, CFG_DIV2_SYNC_CLK_PHASE_90, 0)
                .await?;
            delay(h, self.cfg.timeouts.phase).await;
        }
        let output = conversion.await.map_err(|e| match e.bus_kind() {
            hw::Kind::Gone => Error::Gone,
            k => Error::Device(Fault::Adc(k)),
        });
        if self.phase.is_some() {
            self.restore_sensor(b, h).await?;
        }
        let raw = output?;
        match sensor {
            Sensor::Current(_) => Ok(Measurement::Microamps(wire::current(raw)?)),
            Sensor::Temperature if raw > 140_000 => Err(Fault::Thermal(raw).into()),
            Sensor::Temperature => Ok(Measurement::MilliCelsius(raw)),
        }
    }
    /// Undo a canceled or failed mux change after recovering the bus.
    /// The secondary must release the shared pin before VTEMP is restored.
    pub async fn restore_sensor(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Sensing {
            return Err(Invalid::State.into());
        }
        self.release_pin(b, h).await?;
        self.commit(h, self.plan);
        Ok(())
    }
    pub(crate) async fn release_pin(
        &mut self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if let Some(phase) = self.phase {
            self.primary
                .set(b, h, PERPH0_DIV2_SLAVE, CFG_DIV2_SYNC_CLK_PHASE_90, phase)
                .await?;
            if let Some(dev) = self.secondary {
                dev.mux(b, h, SEL_OUT_HIGHZ).await?;
            }
            self.primary.mux(b, h, SEL_OUT_VTEMP).await?;
            self.phase = None;
        }
        Ok(())
    }
}
