//! Packet control benchmarks.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_wds::{Family, Network};
use qmi::{Message, radio::Method, wds};
fn bench(c: &mut Criterion) {
    let input = wds::StartSettings {
        family: Some(4),
        apn: Some(b"test"),
        profile: Some(3),
        ..Default::default()
    };
    let mut tx = [0; 128];
    c.bench_function("wds/start", |b| {
        b.iter(|| {
            let n = wds::Start.write(&mut tx, 1, black_box(input)).unwrap();
            black_box(&tx[..n]);
        });
    });
    let settings = wds::runtime::Settings {
        family: Some(4),
        address: Some(0xc000_0201),
        netmask: Some(0xffff_ff00),
        mtu: Some(1500),
        ..Default::default()
    };
    let n = wds::GetSettings
        .success(
            &mut tx,
            qmi::Header::request(1, wds::GetSettings::ID),
            settings,
        )
        .unwrap();
    c.bench_function("wds/settings", |b| {
        b.iter(|| {
            let msg = Message::parse(black_box(&tx[..n])).unwrap();
            let qmi::radio::Reply::Success(v) = wds::GetSettings.reply(msg).unwrap() else {
                unreachable!()
            };
            black_box(Network::read(Family::V4, &v).unwrap())
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
