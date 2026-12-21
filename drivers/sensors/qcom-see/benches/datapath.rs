//! Sensor control framing and batched sample dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_see::{Command, Protocol, Rate, Request, Suid, event::Schema, wire::Incoming};
use qcom_see_model::{Model, ModelConfig};
fn bench(c: &mut Criterion) {
    let mut bytes = [0; 256];
    let id = Suid { low: 4, high: 7 };
    let request = Request::new(id, Command::Stream(Rate::millihertz(100_000).unwrap()));
    let cfg = ModelConfig::default();
    let mut peer = Model::new(cfg);
    peer.events(id, &[(1025, 17, &[13, 0, 0, 128, 63, 16, 3][..]); 12])
        .unwrap();
    let report = peer.queue.pop_front().unwrap();
    let mut dma = [0; 104];
    for (word, value) in dma.as_chunks_mut::<4>().0.iter_mut().zip([104u32, 1, 3, 5]) {
        *word = value.to_le_bytes();
    }
    c.bench_function("sns_direct_report", |b| {
        b.iter(|| black_box(qcom_see::direct::Report::parse(black_box(&dma)).unwrap()));
    });
    c.bench_function("sns_client_request", |b| {
        b.iter(|| {
            black_box(
                Protocol::Qmi { jumbo: true }
                    .request(black_box(&mut bytes), 1, 0, black_box(request))
                    .unwrap(),
            )
        });
    });
    c.bench_function("sns_report_12", |b| {
        b.iter(|| {
            let Incoming::Report(r) = cfg.protocol.parse(black_box(&report)).unwrap() else {
                panic!()
            };
            for event in r.batch.events() {
                black_box(event.decode(Schema::Standard).unwrap());
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
