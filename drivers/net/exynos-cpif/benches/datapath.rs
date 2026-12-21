//! Shared-memory queue operations.
#![allow(missing_docs)]
use core::hint::black_box;
use cpif::Mode;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_cpif::{Buffers, Controller, Lane};
use exynos_cpif_model::fixture::{BASE, BYTES, config};
use hw::{NopHal, dma::HostDma};

fn bench(c: &mut Criterion) {
    let mut cfg = config();
    cfg.rom = None;
    let mut bytes = vec![0; BYTES as usize];
    let mut link = Controller::new(
        Buffers {
            ipc: HostDma::new(&mut bytes[..], BASE),
            msi: None,
            gnss: None,
        },
        cfg,
    )
    .unwrap();
    link.prepare(&NopHal, Mode::Boot, 0).unwrap();
    link.start(&NopHal).unwrap();
    c.bench_function("CPIF offset table validation", |b| {
        b.iter(|| black_box(&cfg).validate(BYTES));
    });
    c.bench_function("CPIF shared queue idle poll", |b| {
        b.iter(|| black_box(&mut link).peek(&NopHal, Lane::Raw));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
