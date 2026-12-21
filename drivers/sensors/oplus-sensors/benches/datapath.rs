//! Decode published feedback.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, NopHal, dma::HostDma};
use oplus_sensors::{
    Config, Controller,
    feedback::{BYTES, CAPACITY, Event},
};
fn bench(c: &mut Criterion) {
    let region = HostDma::new([0; BYTES], BusAddr(0));
    let mut events = [Event::default(); CAPACITY];
    let mut client = Controller::new(Config::LINUX);
    client.listen(&NopHal).unwrap();
    c.bench_function("ssc_feedback_109", |b| {
        b.iter(|| {
            let list = client
                .receive(&NopHal, black_box(&region), CAPACITY, &mut events)
                .unwrap();
            black_box(list);
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
