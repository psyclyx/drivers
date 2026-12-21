//! Shared SMB1396 fixtures.
use hw::time::{ms, us};
use smb1396::{Controller, Path, Request, Timeouts};
use smb1396_model::{CONFIG, ModelConfig, Probe, ROUTING, bus};
pub(super) type Bridge = qcom_i2c_pmic::Controller<i2c_model::SimI2c, 2>;
pub(super) type World = (sim::Sim<sim::FlatRegs>, Bridge, Controller, Probe);
pub(super) const fn fast() -> Timeouts {
    Timeouts {
        phase: ms(1),
        toggle: us(10),
        taper: ms(5),
    }
}
pub(super) fn world_with(cfg: ModelConfig) -> World {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let (bus, probe) = bus(cfg);
    let b = Bridge::new(i2c_model::SimI2c::new(bus), ROUTING).unwrap();
    let c = Controller::new(smb1396::Config {
        timeouts: fast(),
        ..CONFIG
    })
    .unwrap();
    (s, b, c, probe)
}
pub(super) fn world() -> World {
    world_with(ModelConfig::default())
}
pub(super) fn vote(ua: u32) -> Request {
    Request::for_path(Path::Direct(ua), ua)
}
pub(super) fn bring_up() -> World {
    let (s, mut b, mut c, probe) = world();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.apply(&mut b, &s, vote(4_000_000))).unwrap();
    (s, b, c, probe)
}
