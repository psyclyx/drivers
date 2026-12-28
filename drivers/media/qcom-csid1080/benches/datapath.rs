//! Setup packing and event decoding.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, PacketId, Phy, Raw};
use qcom_csid1080::{Config, Events, Irq, Path, Source, Stream, Variant};
fn bench(c: &mut Criterion) {
    let mut cfg = Config::new(
        Variant::Full,
        Source::Phy(0),
        Lanes::new(Phy::Dphy, &[0, 1, 2, 3]).unwrap(),
    );
    for (vc, p) in [Path::Rdi0, Path::Rdi1, Path::Rdi2].into_iter().enumerate() {
        let id = PacketId::new(vc as u8, Raw::Bits12.dt()).unwrap();
        cfg = cfg.stream(p, Stream::new(id, Raw::Bits12));
    }
    c.bench_function("csid1080_plan", |b| b.iter(|| black_box(&cfg).plan()));
    let irq = Irq {
        top: 0x7_0008,
        done: 0x7_0000,
        paths: [0, 0, 0, 0, 0x80_0018, 0x80_0018, 0x80_0018, 0, 0],
        ..Irq::default()
    };
    c.bench_function("csid1080_events", |b| {
        b.iter(|| Events::decode(black_box(&irq), Variant::Full));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
