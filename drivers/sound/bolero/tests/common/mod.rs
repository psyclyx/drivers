//! Synthetic LPASS setup for both generations.
#![allow(dead_code)]
use bolero::{
    Bank, Bcl, Capture, Config, Controller, Corner, Decimator, Divider, Family, Headphone, Input,
    Mode, Output, Playback, Root, Sidetone, Source, Timeouts, Version,
};
use bolero_model::{Model, ModelConfig, Supply, windows};
use hw::{Window, time::us};
use lpass_clock::{Manager, Mask};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) type Digital = Controller<Window<SimMmio<Model>>>;
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        gate: us(1),
        latch: us(6),
        dmic: us(40),
        analog: us(100),
        corner: us(300),
    }
}
pub(crate) fn config() -> Config {
    Config {
        hardware: Mask::MACRO | Mask::AUDIO,
        npl: Mask::TX_NPL | Mask::RX_NPL | Mask::VA_NPL,
        rx_root: Root::Transmit,
        va_root: Root::Dedicated,
        capture_bus: Bank::Va,
        reset_links: true,
        frame_sync: true,
        tx_dmic: Divider::Div3,
        va_dmic: Divider::Div16,
        bcl: Some(Bcl {
            group: 0,
            sid: 7,
            ppid: 0x55,
        }),
        timeouts: fast(),
    }
}
pub(crate) fn world_with(cfg: Config, version: Version) -> (Sim<Model>, Digital) {
    let s = Sim::new(Model::new(ModelConfig::new(version)), DMA_BASE);
    let d = Controller::new(windows(s.mmio()), cfg).unwrap();
    (s, d)
}
pub(crate) fn world() -> (Sim<Model>, Digital) {
    world_with(config(), Version::V2p1)
}
pub(crate) fn start<'a>(s: &'a Sim<Model>, d: &mut Digital) -> (Manager<2>, Supply<'a>) {
    let mut m = Manager::<2>::new();
    let mut p = Supply::new(s, lpass_clock_model::ModelConfig::default());
    s.run(d.start(&mut m.port(&mut p, 0).unwrap(), s)).unwrap();
    (m, p)
}
pub(crate) fn rx<'a>(s: &'a Sim<Model>, d: &mut Digital) -> (Manager<2>, Supply<'a>) {
    let (mut m, mut p) = start(s, d);
    s.run(d.receive_link(&mut m.port(&mut p, 0).unwrap(), s, Some(Family::Integer)))
        .unwrap();
    (m, p)
}
pub(crate) fn mic(bank: Bank, index: u8, input: Input) -> Capture {
    Capture {
        path: Decimator { bank, index },
        rate: 16_000,
        gain: 6,
        mode: Mode::HighPerformance,
        input,
        hold: false,
        bcs: None,
        corner: Corner::Hz75,
    }
}
pub(crate) fn hp() -> Headphone {
    Headphone {
        ear: false,
        high_fidelity: true,
        compander: true,
        hd2: true,
        idle: true,
    }
}
pub(crate) fn playback(output: Output) -> Playback {
    Playback {
        output,
        rate: 48_000,
        width: 24,
        gain: -18,
        mix: None,
        sidetone: Sidetone::Off,
        main: [Source::Receive(0), Source::Zero, Source::Zero],
    }
}
