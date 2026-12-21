//! Connector and topology decisions.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dp::alt::Pin;
use dwc3_exynos::{Peripheral, Port, Route, Signals, Topology};
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;
fn bench(c: &mut Criterion) {
    let signals = Signals {
        device: false,
        host: true,
        host_ready: true,
        data: true,
    };
    c.bench_function("resolve", |b| {
        b.iter(|| {
            Route::resolve(
                Orientation::Cc1,
                black_box(signals),
                Speed::SuperPlus,
                black_box(Some(Pin::E)),
            )
            .and_then(Route::effective)
        });
    });
    let speaker = Peripheral {
        port: Port::Usb2,
        audio: true,
        autosuspend: true,
    };
    c.bench_function("ports", |b| {
        b.iter(|| {
            let mut t = Topology::EMPTY;
            t.add(black_box(speaker), true);
            (t.autosuspend(), t.drop_pipe(), t.hs_wake())
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
