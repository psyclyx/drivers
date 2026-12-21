//! Independently acknowledged clock outputs and one interconnect path.
#![forbid(unsafe_code)]
use clock::{Demand, Provider};
use core::time::Duration;
use hw::{Diag, Kind, Sleep, wait::delay};
use interconnect::{Bandwidth, Path};
use qcom_ce_power::{Clock, Controller, Result, Vote};
use std::collections::BTreeMap;
/// Provider latency and removal.
#[derive(Default, Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Delay between applying each grant and its acknowledgment.
    pub ack: Duration,
    /// First rejected vote after physical removal.
    pub remove: Option<usize>,
}
/// One-shot failure.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Fault {
    /// Reject the next vote without affecting resources.
    Reject,
    /// Apply the next vote but lose its reply.
    Lost,
}
/// Transport state common to the two simulated providers.
pub struct Model<I = u16> {
    cfg: ModelConfig,
    fault: Option<Fault>,
    gone: bool,
    clocks: BTreeMap<I, Demand>,
    path: Bandwidth,
    /// Wire requests in order, including any rejected ones.
    pub trace: Vec<Vote<I>>,
}
impl<I: Ord + Copy> Model<I> {
    /// Start with no active requests.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            gone: false,
            clocks: BTreeMap::new(),
            path: Bandwidth::ZERO,
            trace: Vec::new(),
        }
    }
    /// Startup settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Select the next reply.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Reject all later requests.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// A physical clock output.
    pub fn clock(&self, id: I) -> Demand {
        self.clocks.get(&id).copied().unwrap_or(Demand::Off)
    }
    /// A physical interconnect path.
    pub const fn path(&self) -> Bandwidth {
        self.path
    }
    /// No resource in use.
    pub fn idle(&self) -> bool {
        self.clocks.is_empty() && self.path == Bandwidth::ZERO
    }
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        v: Vote<I>,
    ) -> core::result::Result<(), Kind> {
        if self.cfg.remove == Some(self.trace.len()) {
            self.vanish();
        }
        self.trace.push(v);
        if self.gone {
            return Err(Kind::Gone);
        }
        let fault = self.fault.take();
        if fault == Some(Fault::Reject) {
            return Err(Kind::Device);
        }
        match v {
            Vote::Clock(c) => {
                if c.demand == Demand::Off {
                    self.clocks.remove(&c.id);
                } else {
                    self.clocks.insert(c.id, c.demand);
                }
            }
            Vote::Path(bw) => self.path = bw,
        }
        delay(h, self.cfg.ack).await;
        if fault == Some(Fault::Lost) {
            return Err(Kind::Timeout);
        }
        Ok(())
    }
    /// Drive all pending requests on the model's two providers.
    pub async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Controller<I>,
    ) -> Result<()> {
        if matches!(
            c.state(),
            qcom_ce_power::State::Failed | qcom_ce_power::State::Applying
        ) {
            return Err(qcom_ce_power::Error::Invalid(qcom_ce_power::Invalid::Busy));
        }
        let mut left = 5;
        while let Some(v) = c.pending() {
            assert!(left > 0);
            left -= 1;
            match v {
                Vote::Clock(_) => c.clock(self, &mut Port, h).await?,
                Vote::Path(_) => c.path(self, &mut Port, h).await?,
            }
        }
        Ok(())
    }
}
impl<I: Ord + Copy> Default for Model<I> {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
/// Clock or path provider using [`Model`] as its transport.
pub struct Port;
impl<I: Ord + Copy> Provider<Model<I>> for Port {
    type Id = I;
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Model<I>,
        h: &H,
        id: I,
        demand: Demand,
    ) -> core::result::Result<(), Kind> {
        b.request(h, Vote::Clock(Clock { id, demand })).await
    }
}
impl<I: Ord + Copy> Path<Model<I>> for Port {
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Model<I>,
        h: &H,
        bw: Bandwidth,
    ) -> core::result::Result<(), Kind> {
        b.request(h, Vote::Path(bw)).await
    }
}
