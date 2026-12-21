//! A path consumer's view of a fabric supporting delays and one-shot errors.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use interconnect::{Bandwidth, Path, Traffic};
/// Average and peak requests.
pub type Sink = Recorder<Bandwidth>;
/// Directional traffic requests.
pub type Directional = Recorder<Traffic>;
/// Independent path-end traffic consumer.
#[derive(Default)]
pub struct Recorder<V> {
    /// Successful requests, including releases.
    pub accepted: Vec<V>,
    /// Trap one attempt.
    pub reject: Option<Kind>,
    /// Simulated firmware latency.
    pub delay: core::time::Duration,
}
impl<B: ?Sized, V> Path<B, V> for Recorder<V> {
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &mut B,
        h: &H,
        bw: V,
    ) -> Result<(), Kind> {
        hw::wait::delay(h, self.delay).await;
        if let Some(e) = self.reject.take() {
            return Err(e);
        }
        self.accepted.push(bw);
        Ok(())
    }
}
