//! Clock provider recording requested rates and gate transitions.
#![forbid(unsafe_code)]
use clock::{Demand, Provider, Request};
use hw::{Diag, Kind, Sleep};
/// Per-provider operation recorder.
pub struct Model<I, V: Request = Demand> {
    /// Order of all attempts.
    pub attempts: Vec<(I, V)>,
    /// Fail one attempt, zero based.
    pub fail: Option<(usize, Kind)>,
    /// Transition time for each request.
    pub delay: core::time::Duration,
}
impl<I, V: Request> Default for Model<I, V> {
    fn default() -> Self {
        Self {
            attempts: Vec::new(),
            fail: None,
            delay: core::time::Duration::ZERO,
        }
    }
}
impl<I: Copy + Eq, B: ?Sized, V: Request> Provider<B, V> for Model<I, V> {
    type Id = I;
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        h: &H,
        id: I,
        demand: V,
    ) -> Result<(), Kind> {
        let i = self.attempts.len();
        self.attempts.push((id, demand));
        hw::wait::delay(h, self.delay).await;
        if let Some((k, kind)) = self.fail
            && i == k
        {
            return Err(kind);
        }
        Ok(())
    }
}
