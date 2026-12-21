//! RAW10 and RAW14 packed-row conversion.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, PacketId, Phy, Raw, wire::Packet};
fn bench(c: &mut Criterion) {
    let lanes = Lanes::new(Phy::Cphy, &[1, 2, 0]).unwrap();
    let mut data = [0; 2500];
    Packet::write(
        lanes,
        PacketId::new(17, Raw::Bits10.dt()).unwrap(),
        &[0x17; 2400],
        &mut data,
    )
    .unwrap();
    c.bench_function("csi2_packet_check", |b| {
        b.iter(|| Packet::read(lanes, black_box(&data)));
    });
    for raw in [Raw::Bits10, Raw::Bits14] {
        let mut line = [0u16; 1920];
        let n = raw.row_bytes(1920).unwrap() as usize;
        let mut image = vec![0x5a; n];
        c.bench_function(&format!("csi2_unpack_{}", raw.bits()), |b| {
            b.iter(|| black_box(raw).unpack(black_box(&image), black_box(&mut line)));
        });
        c.bench_function(&format!("csi2_pack_{}", raw.bits()), |b| {
            b.iter(|| black_box(raw).pack(black_box(&line), black_box(&mut image)));
        });
    }
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
