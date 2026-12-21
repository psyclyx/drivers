//! DMA-aware scripted secure endpoint with fault injection on either
//! side of acceptance. Used by both kernel object and application clients.
use core::time::Duration;
use hw::{Hal, Kind, error::BusError};
use scm::{Mode, Reply, Request, Scm};
use sim::{Bus, Device, Sim};
use std::collections::VecDeque;
/// A device model receiving one complete SCM service call.
pub trait Service {
    /// Produce a monitor reply from the device-visible DMA and request.
    /// Return `None` if this service does not implement the command.
    fn reply(&mut self, bus: &mut Bus, r: &Request) -> Option<Reply>;
}
/// Transport outcome independent of the service-specific status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Failure {
    /// Explicit pre-acceptance rejection.
    Busy,
    /// Unavailable before the request.
    Before(Kind),
    /// Reply lost after the request.
    Lost(Kind),
}
impl BusError for Failure {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Busy => Kind::Device,
            Self::Before(k) | Self::Lost(k) => *k,
        }
    }
}
/// Renders an endpoint on the simulator bus for one attempt per call.
pub struct Endpoint<'a, D, F> {
    host: &'a Sim<D>,
    mode: Mode,
    /// Firmware state and expected message flow.
    pub firmware: F,
    /// Per-attempt fault injection.
    pub failures: VecDeque<Failure>,
    /// One-shot pre-acceptance wait.
    pub delay: Duration,
    /// Last delivered or lost reply.
    pub last: Option<Reply>,
    /// Attempted calls including busy rejections.
    pub calls: Vec<Request>,
}
impl<'a, D: Device, F> Endpoint<'a, D, F> {
    /// Attach a default endpoint.
    pub fn new(host: &'a Sim<D>) -> Self
    where
        F: Default,
    {
        Self::with_service(host, F::default())
    }
    /// Attach a configured firmware model.
    pub fn with_service(host: &'a Sim<D>, firmware: F) -> Self {
        Self {
            host,
            mode: Mode::Once,
            firmware,
            failures: VecDeque::new(),
            delay: Duration::ZERO,
            last: None,
            calls: Vec::new(),
        }
    }
    /// Set the expected call policy. Defaults to a single attempt.
    #[must_use]
    pub fn with_mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }
    /// Apply a service-specific asynchronous input to device-visible DMA.
    pub fn with_bus<R>(&mut self, f: impl FnOnce(&mut F, &mut Bus) -> R) -> R {
        self.host.with_bus(|bus| f(&mut self.firmware, bus))
    }
}
impl<D: Device, F: Service> Scm for Endpoint<'_, D, F> {
    type Error = Failure;
    fn rejected_busy(&self, e: &Failure) -> bool {
        *e == Failure::Busy
    }
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Failure> {
        assert_eq!(r.mode, self.mode);
        self.calls.push(*r);
        self.last = None;
        if !self.delay.is_zero() {
            let d = core::mem::take(&mut self.delay);
            hw::wait::delay(h, d).await;
        }
        let fault = self.failures.pop_front();
        if let Some(e @ (Failure::Busy | Failure::Before(_))) = fault {
            return Err(e);
        }
        let reply = self
            .host
            .with_bus(|bus| self.firmware.reply(bus, r).expect("modeled service"));
        self.last = Some(reply);
        if let Some(e) = fault {
            return Err(e);
        }
        Ok(reply)
    }
}
