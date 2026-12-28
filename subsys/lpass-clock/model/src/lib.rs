//! Scripted LPASS provider. Rejects redundant gates and NPL
//! requests without their corresponding core.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use lpass_clock::{Clock, Mask, Provider};
use sim::Presence;
/// Failure injection by zero-based operation count.
#[derive(Default, Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Delay before each response.
    pub latency: core::time::Duration,
    /// Return Gone starting at this operation.
    pub remove: Option<usize>,
    /// Reject one operation with the chosen error.
    pub fault: Option<(usize, Kind)>,
}
/// One simulated provider with ordered claims.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    /// All gate requests, including failed ones.
    pub requests: Vec<(Clock, bool)>,
    /// Confirmed active resources.
    pub active: Mask,
}
impl Model {
    /// Empty provider.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            requests: Vec::new(),
            active: Mask::NONE,
        }
    }
    /// Active fault configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Replace the single-operation fault.
    pub fn inject(&mut self, fault: Option<(usize, Kind)>) {
        self.cfg.fault = fault;
    }
    /// Peripheral removed.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reset all resource claims.
    pub fn restart(&mut self) {
        self.presence = Presence::new(0);
        self.active = Mask::NONE;
    }
    fn apply(&mut self, clock: Clock, on: bool) -> Result<(), Kind> {
        let i = self.requests.len();
        self.requests.push((clock, on));
        if self.cfg.remove == Some(i) {
            self.vanish();
        }
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        if let Some((index, kind)) = self.cfg.fault
            && index == i
        {
            return Err(kind);
        }
        if self.active.contains(clock.mask()) == on {
            return Err(Kind::Invalid);
        }
        let next = if on {
            self.active.with(clock.mask())
        } else {
            self.active.without(clock.mask())
        };
        for (npl, core) in [
            (Mask::TX_NPL, Mask::TX),
            (Mask::RX_NPL, Mask::RX),
            (Mask::VA_NPL, Mask::VA),
            (Mask::WSA_NPL, Mask::WSA),
            (Mask::BT_SWR_2X, Mask::BT_SWR),
        ] {
            if next.contains(npl) && !next.contains(core) {
                return Err(Kind::Invalid);
            }
        }
        self.active = next;
        Ok(())
    }
}
impl Provider for Model {
    fn current<H: Diag + ?Sized>(&mut self, _h: &H, physical: Mask) -> bool {
        self.presence.is_present() && self.active == physical
    }
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> Result<(), Kind> {
        if !self.cfg.latency.is_zero() {
            hw::wait::delay(h, self.cfg.latency).await;
        }
        self.apply(clock, enable)
    }
}
