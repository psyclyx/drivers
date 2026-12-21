//! MAP aggregation, checksum insertion and downlink extraction.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{Instant, NopHal};
use qmap::Mode;
use rmnet::{Checksum, Config, Controller, Interface, Route, Tables};
use rmnet_model::{ModelConfig, downlink};
fn bench(c: &mut Criterion) {
    let h = NopHal::new();
    let mut interfaces = [Interface::new()];
    let mut controller = Controller::new(
        Tables {
            interfaces: &mut interfaces,
            bearers: &mut [],
            flows: &mut [],
        },
        Config::LINUX,
    )
    .unwrap();
    controller.start(&h, ModelConfig::default().format).unwrap();
    controller.bind(1, 1500, None).unwrap();
    let mut ip = [0; 1450];
    ip[0] = 0x45;
    ip[9] = 17;
    ip[12] = 10;
    ip[16] = 11;
    raw_ip::repair(&mut ip, raw_ip::Checksum::Full).unwrap();
    let mut out = [0; 4096];
    let route = Route {
        checksum: Checksum::Offload,
        ..Route::new(1)
    };
    c.bench_function("map_v5_udp_pair", |b| {
        b.iter(|| {
            let mut tx = controller.batch(&mut out).unwrap();
            for _ in 0..2 {
                tx.push(Instant::ZERO, route, black_box(&ip)).unwrap();
            }
            black_box(tx.wire());
            tx.commit(Instant::ZERO).unwrap();
        });
    });
    let wire = downlink(Mode::V5, 1, &ip, true, false, 4).unwrap();
    c.bench_function("map_v5_rx", |b| {
        b.iter(|| {
            let mut rx = controller.receive(black_box(wire.as_slice())).unwrap();
            black_box(rx.next(&mut controller, Instant::ZERO).unwrap());
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
