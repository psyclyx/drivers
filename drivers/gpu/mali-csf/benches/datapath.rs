//! What a submission, an interrupt and a scheduling decision cost.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{BusAddr, NopHal};
use mali_csf::iface::StreamFeatures;
use mali_csf::jobs::{Jobs, SYNC_BYTES, Stream};
use mali_csf::mmu::encode::lock_region;
use mali_csf::sched::plan::{Candidate, plan};
use mali_csf::sched::{Class, Queue};
use mali_csf::wire::instr::Job;

fn mem(len: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; len], BusAddr(0x8000_0000))
}

fn bench(c: &mut Criterion) {
    c.bench_function("mali_encode_job", |b| {
        let job = Job {
            stream: 0x7f12_3456_7000,
            len: 0x40,
            flush_id: 9,
            sync: 0x1000,
        };
        b.iter(|| black_box(&job).encode(black_box(96), black_box(8)));
    });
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
    c.bench_function("mali_plan_32_groups_8_slots", |b| {
        let all: [Candidate; 32] = core::array::from_fn(|i| Candidate {
            class: [Class::Low, Class::Medium, Class::High][i % 3],
            space: i as u64 / 2,
            on: (i < 8).then_some((i as u8, i as u8)),
            idle: i % 5 == 0,
            usable: true,
            turn: i as u64,
        });
        b.iter(|| plan::<8>(black_box(&all), 8, 7, true));
    });
    c.bench_function("mali_lock_region", |b| {
        b.iter(|| lock_region(black_box(0x7f00_1234_5000), black_box(0x20_0000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
