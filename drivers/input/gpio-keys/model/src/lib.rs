//! Electrical buttons and switch edges over a simulated GPIO provider.
#![forbid(unsafe_code)]
use core::time::Duration;
use gpio::{Input, Line};
use gpio_keys::{Button, Config, Route};
pub use gpio_model::Injection;
use gpio_model::{Model as Pins, ModelConfig as Levels};
use hw::{Diag, Kind, Sleep};
/// Independent button wires.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig<const N: usize> {
    /// Electrical level when released.
    pub active_low: [bool; N],
    /// Time to sample each line.
    pub delay: Duration,
}
/// Switches initially idle, one GPIO per switch.
pub struct Model<const N: usize> {
    cfg: ModelConfig<N>,
    /// Backing bank with timing and transaction history.
    pub pins: Pins<N>,
}
impl<const N: usize> Model<N> {
    /// Construct a released bank.
    #[must_use]
    pub fn new(cfg: ModelConfig<N>) -> Self {
        Self {
            cfg,
            pins: Pins::new(Levels {
                levels: cfg.active_low,
                delay: cfg.delay,
            }),
        }
    }
    /// Electrical wiring.
    #[must_use]
    pub const fn config(&self) -> ModelConfig<N> {
        self.cfg
    }
    /// Key descriptors with the caller's codes in physical order.
    #[must_use]
    pub fn buttons(&self, codes: [u16; N]) -> Config<usize, N> {
        Config {
            buttons: core::array::from_fn(|pin| {
                Button::key(
                    Line {
                        pin,
                        active_low: self.cfg.active_low[pin],
                    },
                    codes[pin],
                )
            }),
        }
    }
    /// Pin fault.
    pub fn inject(&mut self, f: Injection) {
        self.pins.inject(f);
    }
    /// Disconnect the provider.
    pub fn vanish(&mut self) {
        self.pins.vanish();
    }
    /// Change one button. Return whether the parent pin IRQ would fire.
    pub fn press(&mut self, index: usize, down: bool, route: Route) -> bool {
        let old = self.pins.levels()[index];
        let new = down ^ self.cfg.active_low[index];
        self.pins.inject(Injection::Input(index, new));
        route.enabled && route.trigger.is_some_and(|t| t.asserted(old, new))
    }
}
impl<const N: usize, B: ?Sized> Input<B> for Model<N> {
    type Pin = usize;
    type Error = Kind;
    fn sense<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pin: usize,
    ) -> impl core::future::Future<Output = Result<bool, Kind>> {
        self.pins.sense(b, h, pin)
    }
}
