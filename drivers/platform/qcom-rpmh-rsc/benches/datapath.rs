//! Fast path vote.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal, hal::block_on};
use qcom_rpmh_rsc::{Config, Controller};
use rpmh::{Command, FastPath};
fn bench(c: &mut Criterion) {
    let h = NopHal::new();
    let m = ArrayMmio::<4096>::new();
    m.set_word(0, 0x0003_0000);
    m.set_word(0x0c, 16 << 27 | 8 << 12);
    m.set_word(0xd00 + 7 * 0x2a0 + 0x28, 1);
    let mut r = Controller::<_, 8, 8>::new(&m, Config::SM8850_APPS).unwrap();
    r.start(&h).unwrap();
    r.arm(&[Command::new(0x5_0000, 0), Command::new(0x5_0004, 0)])
        .unwrap();
    c.bench_function("rpmh/fire", |b| {
        b.iter(|| block_on(r.fire(&h, black_box(&[3, 4]), 3), || {}));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
