//! HFI command and message paths.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use vidc_hfi::{Command, Domain, Frame, Message, MessageId, Region, ring::Ring};

fn datapath(c: &mut Criterion) {
    let f = Frame {
        data: Region {
            addr: 4096,
            len: 8192,
        },
        filled: 4096,
        ..Frame::default()
    };
    let mut dst = [0; 32];
    c.bench_function("HFI write decoder ETB", |b| {
        b.iter(|| {
            let command = Command::Empty {
                sid: 3,
                domain: Domain::Decoder,
                frame: black_box(f),
            };
            let p = command.write(&mut dst).unwrap();
            black_box(p);
        });
    });
    let mut src = [0; 26];
    src[0] = 104;
    src[1] = MessageId::Fill as u32;
    c.bench_function("HFI parse decoder FBD", |b| {
        b.iter(|| Message::parse(black_box(&src)).unwrap());
    });
    c.bench_function("HFI wrap ring", |b| {
        b.iter(|| {
            Ring::new(204_800, 100, black_box(204_795))
                .unwrap()
                .push(60)
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
