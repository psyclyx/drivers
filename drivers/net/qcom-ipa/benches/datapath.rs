//! IPA packet records and classification offsets.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ipa::{
    Ip, Table,
    status::{Format, Packet},
};
use qcom_ipa::{endpoint::Header, tables::Key};
fn bench(c: &mut Criterion) {
    let mut bytes = [0; 280];
    bytes[..32].copy_from_slice(&Packet::new(2, 4, 248, None).unwrap().bytes());
    let format = Format {
        endpoint: 4,
        alignment: 4,
        trailer: false,
    };
    c.bench_function("ipa/status", |b| {
        b.iter(|| format.split(black_box(&bytes)).unwrap());
    });
    let key = Key {
        table: Table::Filter(Ip::V6),
        index: 7,
        hashed: false,
    };
    c.bench_function("ipa/filter", |b| {
        b.iter(|| key.offset(black_box(0xab), 16).unwrap());
    });
    let header = Header::qmap(false, true);
    c.bench_function("ipa/header", |b| {
        b.iter(|| black_box(header).words().unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
