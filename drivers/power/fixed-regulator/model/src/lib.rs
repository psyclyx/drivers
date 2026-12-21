//! GPIO-gated rail model tracking physical transitions and readiness.
#![forbid(unsafe_code)]
use core::time::Duration;
use fixed_regulator::{Config, Timing};
use gpio::{Line, Output};
use gpio_model::{Model as Pins, ModelConfig as Levels};
use hw::{Diag, Instant, Kind, Sleep};
/// Wiring and electrical limits.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Low gate voltage enables the regulator.
    pub active_low: bool,
    /// Rail settled before handoff.
    pub initial: bool,
    /// Bus access time.
    pub latency: Duration,
    /// Timing requirements independent of driver configuration.
    pub timing: Timing,
}
/// Gate command failures.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Rejected before reaching the gate.
    Before(Kind),
    /// Accepted but acknowledgement was lost.
    After(Kind),
}
/// Switched fixed supply.
pub struct Model {
    cfg: ModelConfig,
    /// Complete history of gate writes.
    pub pins: Pins<1>,
    /// Successful changes with physical completion time and logical state.
    pub transitions: Vec<(Instant, bool)>,
    /// Number of early re-enables.
    pub violations: u32,
    changed: Option<Instant>,
    fault: Option<Kind>,
}
impl Model {
    /// Initial stable output.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            pins: Pins::new(Levels {
                levels: [cfg.initial ^ cfg.active_low],
                delay: cfg.latency,
            }),
            changed: None,
            transitions: Vec::new(),
            violations: 0,
            fault: None,
        }
    }
    /// Model configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Matching driver resource.
    #[must_use]
    pub fn resource(&self) -> Config<()> {
        Config {
            timing: self.cfg.timing,
            boot_on: self.cfg.initial,
            ..Config::switched(
                Line {
                    pin: (),
                    active_low: self.cfg.active_low,
                },
                Some(1_800_000),
            )
        }
    }
    /// Inject a bus fault.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Before(k) => self.pins.inject(gpio_model::Injection::Failure(0, k)),
            Injection::After(k) => self.fault = Some(k),
        }
    }
    /// Disconnect the GPIO provider.
    pub fn vanish(&mut self) {
        self.pins.vanish();
    }
    /// Current gate, independent of start-up.
    #[must_use]
    pub fn enabled(&self) -> bool {
        self.pins.levels()[0] ^ self.cfg.active_low
    }
    /// Electrical output ready for use.
    #[must_use]
    pub fn ready(&self, now: Instant) -> bool {
        self.enabled()
            && self
                .changed
                .is_none_or(|last| now.since(last) >= self.cfg.timing.startup)
    }
}
impl<B: ?Sized> Output<B> for Model {
    type Pin = ();
    type Error = Kind;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (): (),
        high: bool,
    ) -> Result<(), Kind> {
        let was = self.enabled();
        self.pins.drive(b, h, 0, high).await?;
        let now = h.now();
        let on = self.enabled();
        if was != on {
            if on
                && self
                    .changed
                    .is_some_and(|last| now.since(last) < self.cfg.timing.off_on)
            {
                self.violations += 1;
            }
            self.changed = Some(now);
            self.transitions.push((now, on));
        }
        if let Some(e) = self.fault.take() {
            return Err(e);
        }
        Ok(())
    }
}
