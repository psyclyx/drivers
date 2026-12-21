//! Gauge shunt selection during a charger handoff.
//! linux: qg_parallel_status_update and process_rt_fifo_data.
use crate::{Batch, Controller, Result};
use charger::secondary::{Role, Sense};
use hw::{Diag, Sleep};
use spmi::Spmi;

/// Qualification of the board's current measurement paths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wiring {
    /// A separate shunt already measures the parallel buck current.
    pub external_shunt: bool,
    /// Charge pump IIN feedback is connected to the gauge.
    pub pump_iin: bool,
}
impl Wiring {
    /// Enable the additional input only on the paths that need it.
    pub const fn enabled(self, active: Option<Role>) -> bool {
        match active {
            None => false,
            Some(Role::Parallel) => !self.external_shunt,
            Some(Role::Battery | Role::System) => self.pump_iin,
        }
    }
}
/// A gauge sharing the primary charger's control bus. The callback
/// receives a batch under the previous shunt selection. A canceled handoff
/// with a completed drain keeps the batch in the controller. Recover the
/// bus and call `start` before retrying an interrupted update.
pub struct Sensor<'a, F> {
    /// Controller that owns the measurement engine.
    pub controller: &'a mut Controller,
    /// Physical shunt connections.
    pub wiring: Wiring,
    /// Consume each completed batch once, including a partial tail.
    pub consume: F,
}
impl<F: FnMut(Batch)> Sensor<'_, F> {
    fn deliver(&mut self) {
        if let Some(batch) = self.controller.take_interrupted() {
            (self.consume)(batch);
        }
    }
}
impl<P: Spmi + ?Sized, F: FnMut(Batch)> Sense<P> for Sensor<'_, F> {
    type Error = crate::Error;
    async fn select<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut P,
        h: &H,
        active: Option<Role>,
    ) -> Result<()> {
        self.deliver();
        let changed = self
            .controller
            .parallel(b, h, self.wiring.enabled(active))
            .await;
        self.deliver();
        if let Some(batch) = changed? {
            (self.consume)(batch);
        }
        Ok(())
    }
}
