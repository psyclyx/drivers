//! Synthetic links and signal labels. No firmware or board data.
#![allow(dead_code)]
use hw::time::ms;
use qcom_swr::{Clock, Cpu};
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Direction, Endpoint, Id, Number, Path, Port, Protocol, Schedule, Timing};
use soundwire_model::{Memory, Model as Link, Peripheral};
use wcd937x::{
    Adc2, Binding, Capture, Config, Controller, Headphone, Headset, Links, Mode, Playback, Power,
    Routes, Signals,
};
use wcd937x_model::{Model, ModelConfig};
pub(crate) fn id() -> Id {
    Id::from_raw(0x2af1_7d31_5550).unwrap()
}
pub(crate) fn links() -> Links {
    Links {
        rx: Number::new(2).unwrap(),
        tx: Number::new(3).unwrap(),
    }
}
pub(crate) fn port() -> Port {
    Port::new(1).unwrap()
}
pub(crate) fn settings() -> Config {
    let mut cfg = Config::new([1550, 1800, 2300]);
    cfg.timeouts.ramp.limit = ms(10);
    cfg
}
pub(crate) fn swr() -> qcom_swr::Config {
    qcom_swr::Config::new(Clock::Mhz9p6, Cpu::Primary)
}
pub(crate) fn tx(cfg: ModelConfig) -> Link<Model> {
    let mut bus = Link::new(soundwire_model::ModelConfig::default());
    bus.attach(Model::new(cfg).peripheral(links().tx, id()));
    bus
}
pub(crate) fn rx() -> Link<Memory> {
    let mut bus = Link::new(soundwire_model::ModelConfig::default());
    bus.attach(Peripheral::new(links().rx, id(), Memory::default()));
    bus
}
pub(crate) fn clock() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn started() -> (Sim<FlatRegs>, Controller, Link<Model>) {
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    let mut codec = Controller::new(settings()).unwrap();
    s.run(codec.start(&mut tx, &s, links())).unwrap();
    (s, codec, tx)
}
pub(crate) fn target(bus: &mut Link<Model>) -> &mut Model {
    &mut bus.devices.get_mut(&links().tx).unwrap().target
}
pub(crate) fn headset() -> Headset {
    Headset::mechanical(true, false, [25, 50, 100, 150, 250, 400, 500, 750])
}
pub(crate) fn capture() -> Capture {
    Capture {
        analog: 6,
        digital: 0x21,
        adc2: Adc2::In2,
        gain: [10, 12, 14],
        power: [Power::L0, Power::L2],
        bias: 3,
    }
}
pub(crate) fn playback() -> Playback {
    Playback {
        left: Some(Headphone {
            gain: 8,
            compander: true,
        }),
        right: Some(Headphone {
            gain: 6,
            compander: false,
        }),
        ear: None,
        aux: false,
        mode: Mode::HHiFi,
    }
}
pub(crate) fn empty() -> Schedule<'static> {
    Clock::Mhz9p6.schedule(0, &[]).unwrap()
}
pub(crate) struct Plan {
    pub(crate) paths: [Path; 1],
    pub(crate) bindings: Vec<Binding>,
}
impl Plan {
    pub(crate) fn new(direction: Direction, signals: Signals) -> Self {
        let device = if direction == Direction::Capture {
            links().tx
        } else {
            links().rx
        };
        let bindings: Vec<_> = Signals::ALL
            .iter()
            .filter(|(s, _, _)| signals.contains(*s))
            .enumerate()
            .map(|(i, (signal, _, _))| Binding {
                signal: *signal,
                port: port(),
                channel: i as u8,
            })
            .collect();
        let ep = Endpoint {
            port: port(),
            channels: ((1u16 << bindings.len()) - 1) as u8,
            timing: Timing::new(16, 2),
        };
        let path = Path {
            device,
            manager: ep,
            peripheral: ep,
            direction,
            protocol: Protocol::Pdm,
            prepare: true,
        };
        Self {
            paths: [path],
            bindings,
        }
    }
    pub(crate) fn routes(&self) -> Routes<'_> {
        Routes {
            schedule: Clock::Mhz9p6.schedule(9_600_000, &self.paths).unwrap(),
            bindings: &self.bindings,
        }
    }
    pub(crate) fn channels(&self) -> u8 {
        self.paths[0].peripheral.channels
    }
}
