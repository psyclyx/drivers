//! Cost of the pure pieces every SMBus transfer runs: PEC, and the
//! SMBus-over-I2C emulation's plan and finish.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use pure_i2c::emulate::{BUF0_LEN, BUF1_LEN, finish, plan};
use pure_i2c::smbus::pec;
use pure_i2c::{Addr, Data, Protocol, ReadWrite, Xfer};

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("codec");
    let bytes = [0x5au8; 34];
    g.bench_function("pec_34_bytes", |b| {
        b.iter(|| black_box(pec(0, black_box(&bytes))));
    });

    let rd = Xfer::new(Addr::new(0x50), ReadWrite::Read, 0x10, Protocol::WordData);
    g.bench_function("emulate_read_word_plan_finish", |b| {
        let mut b0 = [0u8; BUF0_LEN];
        let b1 = [0x34u8; BUF1_LEN];
        b.iter(|| {
            let mut d = Data::new();
            let p = plan(black_box(&rd), &d, &mut b0).unwrap();
            finish(&p, &rd, &b0, black_box(&b1), &mut d).unwrap();
            black_box(d.word())
        });
    });

    let blk = Xfer {
        pec: true,
        ..Xfer::new(Addr::new(0x50), ReadWrite::Write, 0x10, Protocol::BlockData)
    };
    let data = Data::from_block(&[0xa5; 32]).unwrap();
    g.bench_function("emulate_block_write_pec_plan", |b| {
        let mut b0 = [0u8; BUF0_LEN];
        b.iter(|| black_box(plan(black_box(&blk), black_box(&data), &mut b0).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
