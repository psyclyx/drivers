//! Message encoding and response parsing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use slim_ngd::{Dialect, Frame};
use slimbus::{Command, Flow, Format, Framer, Logical, Schedule};
fn bench(c: &mut Criterion) {
    let f = Framer::new(24_576_000).unwrap();
    let s = Schedule::new(f, Flow::Sink, Format::pcm(44_100, 16)).unwrap();
    let cmd = Command::Define {
        owner: Logical::new(3).unwrap(),
        channels: &[33, 34],
        schedule: s,
        activate: true,
    };
    c.bench_function("ngd_group_define", |b| {
        b.iter(|| Frame::control(Dialect::Sps, f, black_box(cmd), 3).unwrap());
    });
    let response = Frame::new(0, 0x64, Some(9), &[0xee; 17]).unwrap();
    c.bench_function("ngd_value_reply", |b| {
        b.iter(|| Frame::parse(black_box(response.padded())).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
