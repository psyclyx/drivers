//! Point decoder.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use nt36672c::wire;
fn bench(c: &mut Criterion) {
    let mut b = [0u8; wire::LENGTH];
    for i in 0..10 {
        b[i * 6] = (i as u8 + 1) * 8 + 1;
        b[64] = b[64].wrapping_sub(b[i * 6]);
    }
    c.bench_function("nt36672c_ten_contacts", |ben| {
        ben.iter(|| wire::decode(black_box(&b), false));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
