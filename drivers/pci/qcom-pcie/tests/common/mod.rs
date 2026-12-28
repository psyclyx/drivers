//! A small board program and a radio-like endpoint.
#![allow(dead_code, unreachable_pub)]
use hw::{
    PciId, Window,
    time::{ms, us},
};
use pci::wire::{bar::BarKind, pcie::PortType};
use pci_model::Spec;
use qcom_pcie::{Config, Controller, PhySequence, Result, Sequencer, Timeouts};
use qcom_pcie_model::{ModelConfig, PortModel, resources, windows};
use sim::{DMA_BASE, Sim, SimMmio};

pub type S = Sim<PortModel>;
pub type Host = Controller<'static, Window<SimMmio<PortModel>>>;

/// Synthetic sequence with a pause and the start writes last.
pub const PHY: &[u32] = &[
    0x1440, 3, 0, 0x30, 0x1b, 0, 0x830, 0x2a, 25, 0x1400, 0, 0, 0x1444, 3, 0,
];
pub const PROGRAM: &[u32] = &[0x1c01_8081, 0x7007_4002, 0x1000];
pub const BRANCH: &[u32] = &[4, 0x1c];
pub const ID: PciId = PciId::new(0x17cb, 0x1112);

pub fn sequencer() -> Sequencer<'static> {
    Sequencer::new(PROGRAM, BRANCH, 0x1000, 0x1090).unwrap()
}
pub fn config() -> Config<'static> {
    Config {
        last: 3,
        ..Config::sm8850(PhySequence::new(PHY).unwrap(), sequencer())
    }
}
pub fn short() -> Config<'static> {
    let mut cfg = config();
    let bound = |x: hw::Bound| x.with_limit(ms(3));
    let t = Timeouts::LINUX;
    cfg.endpoint = us(50);
    cfg.timeouts = Timeouts {
        phy: hw::Bound::new(ms(3), us(100)),
        link: hw::Bound::new(ms(3), us(100)),
        active: bound(t.active),
        change: hw::Bound::new(ms(3), us(100)),
        turn_off: hw::Bound::new(ms(3), us(100)),
        ..t
    };
    cfg
}
pub fn radio() -> Spec {
    Spec::endpoint(ID, 0x02_8000)
        .bar(0, BarKind::Mem64 { prefetch: false }, 0x20_0000)
        .pcie(PortType::Endpoint, 0, 0x0046_ec23, None)
        .msi(5, true)
        .pm(0)
        .l1ss(0x28_0a1f)
}
pub fn world(cfg: &Config<'static>, model: ModelConfig) -> (S, Host) {
    let mut m = PortModel::new(model);
    m.attach(radio());
    let s = Sim::new(m, DMA_BASE);
    let host = Controller::new(windows(s.mmio()), *cfg).unwrap();
    (s, host)
}
/// Virtual time any one operation may take.
pub fn bounded<F: Future>(s: &S, f: F) -> F::Output {
    s.run_within(ms(2_000), f)
        .expect("operation hung in virtual time")
}
pub fn start(s: &S, host: &mut Host) -> Result<()> {
    bounded(s, host.start(s, &mut resources(s)))
}
pub fn running(cfg: &Config<'static>, model: ModelConfig) -> (S, Host) {
    let (s, mut host) = world(cfg, model);
    start(&s, &mut host).unwrap();
    (s, host)
}
pub fn clean(s: &S) {
    s.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
}
