//! Paired TFE test apertures and deterministic, asynchronous stripes.
use csi2::{Bayer, Raw};
use hw::Window;
use qcom_tfe::{
    Camif, Config, Format, Pattern, Port, Sampling, Stream,
    dual::{self, Side},
};
use qcom_tfe_model::{
    Outcome, Payload, SIZE,
    dual::{Model, ModelConfig},
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub(crate) const IDS: [u8; 2] = [2, 0];
pub(crate) type Host =
    dual::Controller<Window<SimMmio<Model>>, Window<SimMmio<Model>>, SimDma<Model>>;

pub(crate) fn stripe(side: Side, cadence: Sampling) -> Config {
    let (left, width, capacity) = match side {
        Side::Left => (0, 8, 32),
        Side::Right => (8, 4, 80),
    };
    let mut c = Config::new(4);
    for (port, format) in [
        (Port::Full, Format::Mipi(Raw::Bits10)),
        (Port::RawDump, Format::Plain16(Raw::Bits10)),
    ] {
        let mut stream = Stream::new(port, format, width, 3, 24);
        stream.stripe = left;
        stream.sampling = cadence;
        c = c.output(stream).unwrap();
    }
    for port in [Port::Awb, Port::Exposure] {
        c = c.output(Stream::statistics(port, capacity)).unwrap();
    }
    c.camif = Some(Camif::new(Pattern::Bayer(Bayer::Bggr), 3, 4));
    c.timeouts = super::fast();
    c
}
pub(crate) fn pair(cadence: Sampling) -> dual::Config {
    let [l, r] = [Side::Left, Side::Right].map(|side| stripe(side, cadence));
    dual::Config::new(IDS, l, r).unwrap()
}
pub(crate) fn world() -> Sim<Model> {
    let cfg = ModelConfig {
        indices: IDS,
        ..ModelConfig::default()
    };
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn arena(s: &Sim<Model>, cfg: &dual::Config) -> SimDma<Model> {
    let d = s.alloc(cfg.layout().unwrap().bytes(), 64);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) fn attach(s: &Sim<Model>, cfg: &dual::Config) -> Host {
    dual::Controller::new(
        Window::new(s.mmio(), 0),
        Window::new(s.mmio(), SIZE),
        arena(s, cfg),
        cfg,
    )
    .unwrap()
}
pub(crate) fn bring_up(s: &Sim<Model>) -> Host {
    let mut c = attach(s, &pair(Sampling::EVERY));
    s.run(c.start(s)).unwrap();
    c
}
pub(crate) fn send(s: &Sim<Model>, side: Side, seed: u8) -> Outcome {
    let len = if side == Side::Left { 24 } else { 12 };
    let samples = core::array::from_fn::<_, 24, _>(|i| u16::from(seed) + i as u16);
    let stats = [
        Payload {
            port: Port::Awb,
            rows: 1,
            bytes: &[seed; 24],
        },
        Payload {
            port: Port::Exposure,
            rows: 1,
            bytes: &[seed ^ 0xff; 16],
        },
    ];
    s.with_device(|m, cx| m.pixels(cx, side, &samples[..len], &stats))
}
pub(crate) fn deliver(s: &Sim<Model>) {
    send(s, Side::Left, 17);
    send(s, Side::Right, 93);
}
