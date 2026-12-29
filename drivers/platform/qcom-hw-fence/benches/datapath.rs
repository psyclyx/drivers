//! A fence made, waited for, signalled and released by the kernel.
#![allow(missing_docs)]
#[path = "../tests/common/mod.rs"]
mod common;
use common::{GPU, VPU, World, small};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let mut w = World::ready(small(256), 1);
    w.host.sim.set_tracing(false);
    let mut n = 0;
    c.bench_function("qcom-hw-fence/create+wait+signal+release", |b| {
        b.iter(|| {
            n += 1;
            let fence = w.fence(GPU, n);
            w.wait(VPU, &fence);
            w.f.signal(&w.host, GPU, &fence, 0, |_| ()).unwrap();
            w.release(fence);
            w.release(fence);
            w.read(VPU).len()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
