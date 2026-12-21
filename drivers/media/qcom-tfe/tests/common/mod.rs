//! Shared single and paired TFE fixtures.
#![allow(dead_code)]
pub(crate) mod dual;
use csi2::{Bayer, Raw};
use hw::{Bound, time::us};
use qcom_tfe::{Camif, Config, Format, Path, Pattern, Port, Stream, Timeouts};
use qcom_tfe_model::{ModelConfig, Payload, TfeModel};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(250), us(25)),
        frame: Bound::new(us(300), us(100)),
    }
}
pub(crate) fn cfg() -> Config {
    let mut c = Config::new(4)
        .output(Stream::new(Port::Full, Format::Mipi(Raw::Bits10), 8, 2, 16))
        .unwrap()
        .output(Stream::statistics(Port::Tintless, 24))
        .unwrap()
        .output(Stream::statistics(Port::Histogram, 32))
        .unwrap()
        .output(Stream::new(Port::Rdi0, Format::Mipi(Raw::Bits10), 8, 2, 16))
        .unwrap();
    c.camif = Some(Camif::new(Pattern::Bayer(Bayer::Bggr), 2, 4));
    c.diagnostic = Some(Path::Rdi0);
    c.titan_540_v100 = true;
    c
}
pub(crate) fn world() -> Sim<TfeModel> {
    Sim::new(TfeModel::new(ModelConfig::default()), DMA_BASE)
}
pub(crate) fn arena(s: &Sim<TfeModel>, cfg: &Config) -> SimDma<TfeModel> {
    let d = s.alloc(cfg.layout().unwrap().bytes, 64);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) fn produce(s: &Sim<TfeModel>) {
    s.with_device(|m, cx| {
        m.pixels(
            cx,
            &[15; 16],
            &[
                Payload {
                    port: Port::Tintless,
                    rows: 1,
                    bytes: &[7; 16],
                },
                Payload {
                    port: Port::Histogram,
                    rows: 1,
                    bytes: &[9; 32],
                },
            ],
        )
    });
}
pub(crate) fn raw(s: &Sim<TfeModel>, v: u8) {
    s.with_device(|m, cx| {
        m.capture(
            cx,
            Path::Rdi0,
            &[Payload {
                port: Port::Rdi0,
                rows: 2,
                bytes: &[v; 20],
            }],
        )
    });
}
