//! DAI dispatch, timing and port recipes.
#![allow(missing_docs)]
use btfm_slim::{Dai, Params, Variant};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    c.bench_function("btfm_stereo_setup", |b| {
        b.iter(|| {
            let params = Params::new(Dai::FmTx, black_box(48_000));
            black_box(params.format().unwrap());
            for p in Variant::for_soc(black_box(0x4001_0310)).ports(params.dai) {
                black_box(p.setup(params));
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
