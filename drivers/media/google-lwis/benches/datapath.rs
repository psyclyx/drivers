//! Synchronous frame-boundary register programs and packet patching.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_lwis::{
    Block, Check, Config, Controller, Entry, Guard, Read, Register, Response, Span, Width,
    zuma::processing::Patch,
};
use hw::{ArrayMmio, BusAddr, NopHal};

fn bench(c: &mut Criterion) {
    let h = NopHal::new();
    let m = ArrayMmio::<64>::new();
    let block = Block::new(&m, 256, Width::W32, Guard::present(0));
    let mut ctl = Controller::new([block], &mut [], Config::new(1, &[])).unwrap();
    ctl.start(&h).unwrap();
    let reg = Register::dword(0, 4);
    let list = [
        Entry::WriteBatch {
            start: reg,
            data: &[1; 32],
            fixed: false,
        },
        Entry::Modify(Check::new(reg, 0xff, 3)),
        Entry::Read(reg),
    ];
    let mut out = Response {
        records: &mut [Read::EMPTY],
        bytes: &mut [0; 4],
    };
    c.bench_function("google_lwis_execute_now", |b| {
        b.iter(|| ctl.execute_now(&h, black_box(&list), black_box(&mut out)));
    });
    let span = Span::new(BusAddr(0x2_1234_0000), 4096, 64, 256).unwrap();
    let p = Patch {
        low: 20,
        high: Some(8),
        shift: 4,
    };
    let mut packet = [0x5a; 64];
    c.bench_function("google_lwis_patch", |b| {
        b.iter(|| black_box(p).write(black_box(&mut packet), black_box(span)));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
