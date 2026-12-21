//! USF command encoding and compact sensor reports.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_usf::{Binary32, Command, Compact, Mode, Sampling, Sensor, kind};
use google_usf_model::{Row, report};
fn bench(c: &mut Criterion) {
    let sensor = Sensor {
        handle: 8,
        kind: kind::GYROSCOPE,
    };
    let cmd = Command::Start(sensor, Sampling::new(Mode::Continuous, 8, 5_000_000));
    let mut bytes = [0; 512];
    c.bench_function("usf/start", |b| {
        b.iter(|| black_box(cmd).encode(5, &mut bytes).unwrap());
    });
    let values = [Binary32::from_scaled(455, 100).unwrap(); 3];
    let row = Row {
        stamp: 21,
        accuracy: 3,
        values: &values,
    };
    let data = report(8, 2, 2, &[row; 32]);
    c.bench_function("usf/compact32", |b| {
        b.iter(|| {
            let matrix = Compact::parse(black_box(&data)).unwrap();
            for sample in matrix.samples() {
                for v in sample.values() {
                    black_box(v.scaled(1_000_000));
                }
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
