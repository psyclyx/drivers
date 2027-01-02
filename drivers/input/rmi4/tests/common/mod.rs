//! Shared scaffolding: the modelled pad on the ideal adapter `SimI2c` with
//! SMBus emulated over it, and a `sim::Sim` as clock and executor.
#![allow(dead_code, unreachable_pub)]

use i2c::{Client, Emulated, Func};
use i2c_model::{ModelConfig as BusConfig, SimI2c, TargetBus};
use rmi4::{ADDR, Config, Info, Report, Rmi4};
use rmi4_model::{ModelConfig, Rmi4Model, Touch};
use sim::{DMA_BASE, FlatRegs, Sim};

pub type S = Sim<FlatRegs>;
pub type Bus = Emulated<SimI2c>;

/// What the PS/2 side says about the modelled pad.
pub const CLICKPAD: Config = Config::SYNAPTICS
    .with_buttonpad(true)
    .with_stick_buttons(true);

pub fn world(model: Rmi4Model, cfg: Config) -> (S, Bus, Rmi4) {
    let sim = Sim::new(FlatRegs::new(4), DMA_BASE);
    let func = BusConfig::default().func | Func::SMBUS_HOST_NOTIFY;
    let bus = BusConfig {
        func,
        ..BusConfig::default()
    };
    let bus = SimI2c::with_config(TargetBus::new().with(ADDR, model), bus);
    let pad = Rmi4::new(Client::new(ADDR), cfg).expect("valid address");
    (sim, Emulated(bus), pad)
}

pub fn model(bus: &mut Bus) -> &mut Rmi4Model {
    bus.0.bus.target_mut(ADDR).expect("model attached")
}

pub fn started(cfg: ModelConfig) -> (S, Bus, Rmi4, Info) {
    let (sim, mut bus, mut pad) = world(Rmi4Model::new(cfg), CLICKPAD);
    let info = sim.run(pad.start(&mut bus, &sim)).expect("start");
    (sim, bus, pad, info)
}

/// What the pad says if it says anything.
pub fn heard(sim: &S, bus: &mut Bus, pad: &mut Rmi4) -> Option<Report> {
    let attention = model(bus).take_attention();
    attention.then(|| sim.run(pad.attention(bus, sim)).expect("attention"))
}

#[allow(clippy::unnecessary_wraps)] // what `touch` takes
pub fn finger(x: u16, y: u16) -> Option<Touch> {
    Some(Touch {
        x,
        y,
        z: 60,
        wx: 4,
        wy: 5,
        palm: false,
    })
}
