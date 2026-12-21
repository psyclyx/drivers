//! SPMI command and data frame encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use spmi_bitbang::wire::{Address, Command, Frame};
fn bench(c: &mut Criterion) {
    c.bench_function("spmi_long_write", |b| {
        b.iter(|| {
            let cmd =
                Command::new(black_box(12), Address::Long(black_box(0x54ab)), false, 8).unwrap();
            black_box(cmd.frame().word());
            for &v in cmd.address().iter().chain(black_box(&[15; 8])) {
                black_box(Frame::data(v).word());
            }
        });
    });
    c.bench_function("spmi_check_frame", |b| {
        b.iter(|| black_box(Frame::decode(black_box(0x1ab))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
