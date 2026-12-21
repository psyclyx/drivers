//! QMI request validation and endpoint mapping plan.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_uaudio::{Request, wire};
use qcom_uaudio_model::{CONFIG, PLAY, resources};
use qmi::Message;
fn bench(c: &mut Criterion) {
    let mut packet = [0; wire::REQUEST];
    let size = PLAY.encode(&mut packet, 4).unwrap();
    let r = resources(PLAY.token, 8192, true);
    c.bench_function("uaudio_request", |b| {
        b.iter(|| Request::parse(Message::parse(black_box(&packet[..size])).unwrap()).unwrap());
    });
    c.bench_function("uaudio_mapping", |b| {
        b.iter(|| {
            CONFIG
                .window
                .plan(0, PLAY, black_box(&r))
                .unwrap()
                .encode(CONFIG.window.sid)
                .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
