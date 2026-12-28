//! Synthetic links and signal labels. No firmware or board data.
#![allow(dead_code)]
use qcom_swr::{Clock as Link, Cpu};
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Direction, Endpoint, Id, Number, Path, Protocol, Schedule, Timing};
use soundwire_model::{Memory, Model as Wire, Peripheral};
use wcd939x::{
    Adc, Binding, Capture, Clock, Config, Controller, Crosstalk, Ear, EarSource, Headphone,
    Headphones, Headset, Input, Links, Mode, Mux, Playback, Power, Routes, Signals, Stream,
};
use wcd939x_model::{Model, ModelConfig};
pub(crate) fn id() -> Id {
    Id::from_raw(0x2af1_7d31_5550).unwrap()
}
pub(crate) fn links() -> Links {
    Links {
        rx: Number::new(2).unwrap(),
        tx: Number::new(3).unwrap(),
    }
}
pub(crate) fn settings() -> Config {
    Config::new([1550, 1800, 2300, 2700])
}
pub(crate) fn swr() -> qcom_swr::Config {
    qcom_swr::Config::new(Link::Mhz9p6, Cpu::Primary)
}
pub(crate) fn tx(cfg: ModelConfig) -> Wire<Model> {
    let mut bus = Wire::new(soundwire_model::ModelConfig::default());
    bus.attach(Model::new(cfg).peripheral(links().tx, id()));
    bus
}
pub(crate) fn rx() -> Wire<Memory> {
    let mut bus = Wire::new(soundwire_model::ModelConfig::default());
    bus.attach(Peripheral::new(links().rx, id(), Memory::default()));
    bus
}
pub(crate) fn clock() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn started() -> (Sim<FlatRegs>, Controller, Wire<Model>) {
    let s = clock();
    let mut tx = tx(ModelConfig::default());
    let mut codec = Controller::new(settings()).unwrap();
    s.run(codec.start(&mut tx, &s, links())).unwrap();
    target(&mut tx).writes.clear();
    (s, codec, tx)
}
pub(crate) fn target(bus: &mut Wire<Model>) -> &mut Model {
    &mut bus.devices.get_mut(&links().tx).unwrap().target
}
pub(crate) fn adc(input: Input, power: Power) -> Adc {
    Adc {
        input,
        gain: 12,
        power,
    }
}
pub(crate) fn capture() -> Capture {
    Capture {
        analog: [
            Some(adc(Input::In1, Power::Low)),
            Some(adc(Input::In2, Power::Low)),
            None,
            Some(adc(Input::In4, Power::Low)),
        ],
        digital: 0x04 << 4,
        button: true,
        bias: 0b1011,
    }
}
pub(crate) fn headphones(mode: Mode, stream: Stream) -> Headphones {
    Headphones {
        left: Some(Headphone {
            gain: 8,
            compander: true,
        }),
        right: Some(Headphone {
            gain: 6,
            compander: false,
        }),
        mode,
        stream,
        crosstalk: Some([
            Crosstalk {
                alpha: 0x91,
                scale: 7,
            },
            Crosstalk {
                alpha: 0x83,
                scale: 9,
            },
        ]),
    }
}
pub(crate) fn playback() -> Playback {
    Playback::Headphones(headphones(Mode::HHiFi, Stream::Pcm(Clock::Mhz9p6)))
}
pub(crate) fn ear(source: EarSource) -> Playback {
    Playback::Ear(Ear { source, gain: 5 })
}
pub(crate) fn empty() -> Schedule<'static> {
    Link::Mhz9p6.schedule(0, &[]).unwrap()
}
/// One path per port of the codec for a set of signals.
pub(crate) struct Plan {
    pub(crate) paths: Vec<Path>,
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
            .map(|(s, _, _)| s.binding().unwrap())
            .collect();
        let mut paths: Vec<Path> = Vec::new();
        for b in &bindings {
            let pcm = b.port.get() == 6;
            if let Some(p) = paths.iter_mut().find(|p| p.peripheral.port == b.port) {
                p.peripheral.channels |= 1 << b.channel;
                p.manager.channels |= 1 << b.channel;
                continue;
            }
            let ep = Endpoint {
                port: b.port,
                channels: 1 << b.channel,
                timing: Timing::new(32, 1 + 2 * paths.len() as u8),
            };
            paths.push(Path {
                device,
                manager: ep,
                peripheral: ep,
                direction,
                protocol: if pcm { Protocol::Pcm } else { Protocol::Pdm },
                prepare: true,
            });
        }
        Self { paths, bindings }
    }
    pub(crate) fn play(path: Playback) -> Self {
        Self::new(Direction::Playback, path.signals().unwrap())
    }
    pub(crate) fn record(capture: Capture) -> Self {
        Self::new(Direction::Capture, capture.signals().unwrap())
    }
    pub(crate) fn routes(&self) -> Routes<'_> {
        Routes {
            schedule: Link::Mhz9p6.schedule(4_800_000, &self.paths).unwrap(),
            bindings: &self.bindings,
        }
    }
}
pub(crate) fn headset() -> Headset {
    Headset::usb([25, 50, 100, 150, 250, 350, 450, 650])
}
/// Set the levels of the left, right and microphone contacts.
pub(crate) fn contacts(bus: &mut Wire<Model>, left: u8, right: u8, mic: u8) {
    let adc = &mut target(bus).adc;
    adc[Mux::Left as usize] = left;
    adc[Mux::Right as usize] = right;
    adc[Mux::In2 as usize] = mic;
}
