//! SMB5 field decoding and validation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_smb5::{Adapter, Port};
use qcom_smb5_model::{CONFIG, PROFILE};
fn bench(c: &mut Criterion) {
    c.bench_function("qcom-smb5/profile", |b| {
        b.iter(|| black_box(PROFILE).codes(black_box(CONFIG.cap)));
    });
    c.bench_function("qcom-smb5/cc", |b| {
        b.iter(|| Port::decode(black_box(9), black_box(4), 0, 0));
    });
    c.bench_function("qcom-smb5/apsd", |b| {
        b.iter(|| Adapter::decode(1, black_box(0x48)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
