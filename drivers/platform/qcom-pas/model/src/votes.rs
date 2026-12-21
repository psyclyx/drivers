//! Vote and provider traces.
use clock::{Demand, Provider};
use core::time::Duration;
use hw::{Diag, Hal, Kind, Sleep, wait::delay};
use qcom_pas::Vote;
use regulator::Level;
/// Group-level power provider.
#[derive(Default)]
pub struct Power {
    /// Group transitions.
    pub trace: Vec<(Vote, bool)>,
    /// Active groups after each posted vote.
    pub active: [bool; 3],
    /// Failure after the matching vote.
    pub fault: Option<(Vote, bool)>,
    /// Delay after applying the request.
    pub latency: Duration,
}
impl qcom_pas::Power for Power {
    type Error = Kind;
    async fn vote<H: Hal + ?Sized>(&mut self, h: &H, group: Vote, on: bool) -> Result<(), Kind> {
        self.trace.push((group, on));
        self.active[group as usize] = on;
        delay(h, self.latency).await;
        if self.fault == Some((group, on)) {
            self.fault = None;
            return Err(Kind::Device);
        }
        Ok(())
    }
}
/// Posted regulator vote trace.
#[derive(Default)]
pub struct RailModel {
    /// Minimum level requests.
    pub requests: Vec<u16>,
}
impl Level for RailModel {
    type Error = Kind;
    fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        level: u16,
    ) -> impl Future<Output = Result<(), Kind>> {
        self.requests.push(level);
        core::future::ready(Ok(()))
    }
}
/// Clock vote trace.
#[derive(Default)]
pub struct ClockModel {
    /// Clock selector and demand.
    pub requests: Vec<(u8, Demand)>,
}
impl Provider for ClockModel {
    type Error = Kind;
    type Id = u8;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        id: u8,
        d: Demand,
    ) -> impl Future<Output = Result<(), Kind>> {
        self.requests.push((id, d));
        core::future::ready(Ok(()))
    }
}
