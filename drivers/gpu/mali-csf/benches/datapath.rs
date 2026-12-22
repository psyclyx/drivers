//! What a submission costs.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{BusAddr, NopHal};
use mali_csf::iface::StreamFeatures;
use mali_csf::jobs::{Jobs, SYNC_BYTES, Stream};
use mali_csf::sched::Queue;

fn mem(len: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; len], BusAddr(0x8000_0000))
}

fn bench(c: &mut Criterion) {
    // A ring takes 31 jobs, so each round is as many pushes on a fresh one.
    c.bench_function("mali_push_31_jobs", |b| {
        let hal = NopHal::new();
        let features = StreamFeatures(0)
            .with(StreamFeatures::WORK_REGISTERS, 95)
            .with(StreamFeatures::SCOREBOARDS, 8);
        let stream = Stream {
            va: 0x5000_0000,
            len: 64,
        };
        b.iter_batched_ref(
            || {
                let sync = mem(64 * SYNC_BYTES);
                let jobs = Jobs::<_, 64>::new(mem(4096), 4096, sync, 0x7000_0000, 0, features);
                let queue = Queue::new(mem(8192), 0x6000_0000, 4096, 0);
                (
                    jobs.map_err(|(e, ..)| e).unwrap(),
                    queue.map_err(|(e, _)| e).unwrap(),
                )
            },
            |(jobs, queue)| {
                for _ in 0..31 {
                    jobs.push(&hal, queue, black_box(stream), 0).unwrap();
                }
            },
            criterion::BatchSize::SmallInput,
        );
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
