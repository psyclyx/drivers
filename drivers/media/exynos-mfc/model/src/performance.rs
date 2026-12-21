//! Simulated clock, bandwidth and scenario bindings.
use clock::{Demand, Provider};
use exynos_mfc::qos::{Clock, Resources, Step};
use hw::{Diag, Kind, Sleep};
use interconnect::Path;

/// Resource recorder sharing the clock and interconnect test peers.
#[derive(Default)]
pub struct Performance {
    /// Absolute clock requests and injectable failures or delays.
    pub clocks: clock_model::Model<Clock>,
    /// Accepted directional requests and one-shot faults.
    pub traffic: interconnect_model::Directional,
    /// Selected platform scenario.
    pub scenario: Option<usize>,
    /// All attempted operations, including failures.
    pub changes: Vec<Step>,
    /// Optional firmware clock limit in kHz.
    pub ceiling: Option<u32>,
    /// Return a clock readback error.
    pub readback: Option<Kind>,
    /// One step to reject before committing.
    pub failure: Option<(Step, Kind)>,
    requested: u32,
}
impl Resources for Performance {
    async fn change<H: Sleep + Diag + ?Sized>(&mut self, h: &H, step: Step) -> Result<(), Kind> {
        self.changes.push(step);
        if let Some((which, error)) = self.failure
            && which == step
        {
            self.failure = None;
            return Err(error);
        }
        match step {
            Step::Clock(role, rate) => {
                self.clocks.request(&mut (), h, role, rate).await?;
                if role == Clock::Mfc {
                    self.requested = match rate {
                        Demand::Rate(hz) => u32::try_from(hz / 1000).map_err(|_| Kind::Invalid)?,
                        Demand::Off => 0,
                        Demand::Gate => return Err(Kind::Invalid),
                    };
                }
            }
            Step::Bandwidth(v) => self.traffic.request(&mut (), h, v).await?,
            Step::Scenario(v) => self.scenario = v,
        }
        Ok(())
    }
    fn running_khz(&self) -> Result<u32, Kind> {
        if let Some(e) = self.readback {
            return Err(e);
        }
        Ok(self.requested.min(self.ceiling.unwrap_or(u32::MAX)))
    }
}
