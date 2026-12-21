//! TPG slot preparation.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, Phy, Raw};
use qcom_tpg::{Config, Pattern, Slot};
fn bench(c: &mut Criterion) {
    let slot = Slot {
        width: 1920,
        height: 1080,
        raw: Raw::Bits12,
        pattern: Pattern::Bars,
    };
    let mut cfg = Config::new(1, Lanes::new(Phy::Dphy, &[0, 1, 2, 3]).unwrap(), 0, slot);
    cfg.slots =
        [Raw::Bits12, Raw::Bits10, Raw::Bits8, Raw::Bits6].map(|raw| Some(Slot { raw, ..slot }));
    c.bench_function("tpg_program_four", |b| b.iter(|| black_box(&cfg).plan()));
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
