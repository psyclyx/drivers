//! Submission of a frame without firmware latency.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, NopHal, dma::HostDma};
use qcom_eva::{Instance, SHARED, Setup, Storage};
use vidc_hfi::queue::Exchange;

fn datapath(c: &mut Criterion) {
    let setup = Setup::default();
    let bytes = setup.scratch_bytes().unwrap() as usize;
    let storage = Storage {
        scratch: HostDma::new(vec![0; bytes], BusAddr(0x4000_0000)),
        data: HostDma::new(vec![0; 1 << 20], BusAddr(0x5000_0000)),
    };
    let mut session = Instance::<_, 64>::new(storage, setup).unwrap();
    c.bench_function("eva/client copy", |b| {
        let data = [7; 4096];
        let mut back = [0; 4096];
        b.iter(|| {
            session.write(&NopHal, 8192, black_box(&data)).unwrap();
            session.read(&NopHal, 8192, black_box(&mut back)).unwrap();
        });
    });
    c.bench_function("eva/longest packet", |b| {
        let memory = HostDma::new(vec![0; SHARED], BusAddr(0x6000_0000));
        let mut queues = Exchange::new(memory, 0x6000_0000).unwrap();
        queues.initialize(b"msm_cvp");
        let mut packet = [0; 600];
        packet[0] = 2400;
        // Nothing is published, so the queue never fills.
        b.iter(|| {
            let mut batch = queues.batch(&NopHal).unwrap();
            batch.push(black_box(&packet)).unwrap();
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
