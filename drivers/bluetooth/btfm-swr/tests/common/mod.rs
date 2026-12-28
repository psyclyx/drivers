//! The phone's channel map and a simple transport table.
#![allow(dead_code)]
use btfm_swr::{Change, Codec, Config, Controller, Params, Variant};
use btfm_swr_model::{ModelConfig, Radio};
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Frame, Mapping, Number, Path, Port, Protocol, Request, Schedule, Timing};

/// Manager port, port type. From `qcom,swr-port-mapping` of the phone.
const MAP: [(u8, u8); 7] = [
    (1, 0x65),
    (2, 0x67),
    (3, 0x69),
    (5, 0x66),
    (6, 0x68),
    (7, 0x6a),
    (8, 0x6b),
];
pub(crate) const MONO: Params = Params {
    hz: 48_000,
    channels: 1,
    codec: Codec::Plain,
};
pub(crate) fn number(n: u8) -> Number {
    Number::new(n).unwrap()
}
/// Time each request into its own slot of a 48 kHz frame.
pub(crate) fn paths(requests: impl Iterator<Item = Request>) -> Vec<Path> {
    requests
        .enumerate()
        .map(|(i, r)| {
            let (port, target) = *MAP.iter().find(|m| m.1 == r.target).unwrap();
            // The map lists both channels. Mono streams use the first.
            let map = [Mapping {
                target,
                port: Port::new(port).unwrap(),
                channels: r.channels & 3,
            }];
            let timing = Timing {
                full: true,
                word: Some(16),
                ..Timing::new(400, 40 * i as u8)
            };
            r.connect(r.resolve(&map).unwrap(), Protocol::Pcm, timing, timing)
                .unwrap()
        })
        .collect()
}
pub(crate) fn schedule(paths: &[Path]) -> Schedule<'_> {
    Schedule::new(9_600_000, Frame::new(50, 16).unwrap(), paths).unwrap()
}
/// Paths for a change, or none at all if it is refused.
pub(crate) fn planned(c: &Controller, change: Change) -> Vec<Path> {
    c.requests(change).map(paths).unwrap_or_default()
}
pub(crate) type Host = Sim<FlatRegs>;
pub(crate) fn world(variant: Variant) -> (Host, Radio, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Radio::new(ModelConfig {
            second: number(3),
            ..ModelConfig::new(variant.id())
        }),
        Controller::new(variant, Config::LINUX),
    )
}
/// Bounded run of one future.
pub(crate) fn go<R>(s: &Host, f: impl Future<Output = R>) -> R {
    s.run_within(hw::time::ms(5000), f).expect("hung")
}
pub(crate) fn bound(variant: Variant) -> (Host, Radio, Controller) {
    let (s, mut b, mut c) = world(variant);
    go(&s, c.reset(&mut b, &s, number(1))).unwrap();
    go(&s, c.bind(&mut b, &s, number(3))).unwrap();
    (s, b, c)
}
