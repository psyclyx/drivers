//! Reusable synthetic service and PCM layout.
#![allow(dead_code)]
use hw::{
    Bound,
    time::{ms, us},
};
use q6::{
    Direction, Layout, afe,
    asm::{self, Performance},
    pcm,
};
use q6audio::{Config, Controller, Notice, Timeouts};
use q6audio_model::{Model, ModelConfig, Port};
use sim::{DMA_BASE, Sim};
pub(crate) fn config() -> Config {
    let poll = Bound::new(us(800), us(20));
    Config {
        timeouts: Timeouts {
            send: poll,
            reply: poll,
            state: poll,
            ready: Bound::new(ms(10), us(100)),
            render: poll,
            position: poll,
        },
        layout: Layout::Instances,
        ..Config::LINUX
    }
}
pub(crate) struct Memory {
    packet: [u8; 2048],
    events: [Option<Notice>; 20],
}
impl Default for Memory {
    fn default() -> Self {
        Self {
            packet: [0; 2048],
            events: [None; 20],
        }
    }
}
impl Memory {
    pub(crate) fn attach(&mut self, cfg: Config) -> Controller<'_> {
        Controller::new(cfg, &mut self.packet, &mut self.events).unwrap()
    }
    pub(crate) fn start(&mut self, s: &Sim<Model>) -> Controller<'_> {
        let mut c = self.attach(config());
        s.run(c.bind(&mut Port(s)).start(s)).unwrap();
        c
    }
}
pub(crate) fn sim() -> Sim<Model> {
    Sim::new(Model::new(ModelConfig::default()), DMA_BASE)
}
pub(crate) fn id() -> asm::Stream {
    asm::Stream::new(2, 1).unwrap()
}
pub(crate) fn endpoint() -> afe::Port {
    afe::Port::new(0xb030).unwrap()
}
pub(crate) fn fmt() -> pcm::Format {
    pcm::Format {
        channels: pcm::Channels::standard(2, false).unwrap(),
        rate: 48000,
        bits: 16,
        word: 16,
        big_endian: false,
        mode: pcm::Mode::Default,
    }
}
pub(crate) fn open(dir: Direction) -> asm::Open {
    asm::Open::pcm(
        id(),
        dir,
        Performance::LowLatency,
        asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
        pcm::Version::V5,
        16,
    )
}
pub(crate) fn iface() -> afe::Config<'static> {
    afe::Config::linux(
        endpoint(),
        Layout::Instances,
        afe::Media {
            rate: 48000,
            bits: 16,
            channels: 2,
            data: afe::Data::Pcm,
        },
        afe::Interface::CodecDma(3),
    )
}
pub(crate) fn words(values: &[u32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}
pub(crate) fn bt_link(dir: Direction, layout: Layout) -> afe::Config<'static> {
    afe::Config::linux(
        afe::slimbus::port(1, dir).unwrap(),
        layout,
        afe::Media {
            channels: 1,
            bits: 16,
            ..iface().media
        },
        afe::Interface::Slimbus(1, &[141]),
    )
}
pub(crate) fn bt_encoder() -> afe::offload::Encoder<'static> {
    let c = afe::offload::Custom {
        rate: 48000,
        channels: fmt().channels,
        size: 4,
    };
    afe::offload::Encoder::Aptx(c, 1, 0)
}
