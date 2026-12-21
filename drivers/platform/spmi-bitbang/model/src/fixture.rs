//! Connect a GPIO-level target to the Exynos pin controller in a
//! simulated register window. The adapter observes the driven state
//! from the GPIO register file after each controller operation.
use crate::{Model, Pin};
use exynos_pinctrl::{Controller as Bank, Group, Mode, Pin as Pad, regs};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Direction, Gpio};
use hw::{Kind, error::BusError, time::us};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim, SimMmio};
use spmi_bitbang::{Controller, Port};

const GROUP: Group = Group::Peric0;
fn pad(p: Pin) -> Pad {
    GROUP
        .pin(
            0,
            match p {
                Pin::Clock => 0,
                Pin::Data => 4,
            },
        )
        .unwrap()
}
/// Register window and simulated clock.
pub fn world() -> Sim<PinModel> {
    Sim::new(PinModel::new(GROUP), DMA_BASE)
}
/// Check both probe audits over the fixture.
pub fn verify(s: &Sim<PinModel>) {
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::PINCTRL).next(), None);
    assert_eq!(audit::sync(&trace, regs::PINCTRL).next(), None);
}
/// Bus-neutral error classification for test closures.
pub fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}

/// Live GPIO controller paired with the remote line-level peer.
pub struct Pads<'a> {
    s: &'a Sim<PinModel>,
    bank: Bank<Faulty<SimMmio<PinModel>, &'a Removal>>,
    peer: &'a mut Model,
}
impl Pads<'_> {
    fn observe(&mut self, p: Pin) -> Result<(), Kind> {
        let bit = pad(p).bit();
        let level = self.s.with_device(|m, _| {
            let output = m.reg(regs::CON) >> (4 * bit) & 15 == 1;
            output.then(|| m.reg(regs::DAT) & (1 << bit) != 0)
        });
        self.peer.set_direction(p, level)
    }
}
impl Gpio for Pads<'_> {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        let sample = self.peer.get(p)?;
        self.s.with_device(|m, _| m.input(pad(p), sample));
        self.bank.get(pad(p)).map_err(kind)
    }
    fn set(&mut self, p: Pin, level: bool) -> Result<(), Kind> {
        self.bank.set(pad(p), level).map_err(kind)?;
        self.observe(p)
    }
}
impl Direction for Pads<'_> {
    fn set_direction(&mut self, p: Pin, level: Option<bool>) -> Result<(), Kind> {
        self.bank.set_direction(pad(p), level).map_err(kind)?;
        self.observe(p)
    }
}

/// Configure a simulated pair of pads, run a client on the controller
/// and release both pins. Use a new window, peer and removal plan for
/// each test. Injected removal may interrupt teardown.
pub async fn exercise(
    s: &Sim<PinModel>,
    plan: &Removal,
    peer: &mut Model,
    run: impl AsyncFnOnce(&mut Port<'_, Pads<'_>>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut cfg = peer.config().adapter();
    cfg.timeouts.half_period = us(1);
    let mut bank = Bank::new(Faulty::new(s.mmio(), plan), GROUP);
    for p in [Pin::Clock, Pin::Data] {
        bank.configure(pad(p), Mode::Input, Bias::None, 2)
            .map_err(kind)?;
    }
    let mut pins = Pads { s, bank, peer };
    let mut c = Controller::new(cfg).map_err(kind)?;
    c.start(&mut pins, s).map_err(kind)?;
    run(&mut c.port(&mut pins)).await?;
    c.stop(&mut pins, s).map_err(kind)
}
