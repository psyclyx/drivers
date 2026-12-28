//! Mask and unmask, the calls around idle.
#![allow(missing_docs)]
use arm_sdei::call;
use criterion::{Criterion, criterion_group, criterion_main};
use smccc::{Monitor, Registers};
struct Quiet;
impl Monitor for Quiet {
    type Error = hw::Kind;
    fn invoke(&mut self, _: Registers) -> Result<Registers, hw::Kind> {
        Ok([0; 8])
    }
}
fn bench(c: &mut Criterion) {
    c.bench_function("sdei/idle", |b| {
        b.iter(|| {
            call::mask(&mut Quiet).unwrap();
            call::unmask(&mut Quiet).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
