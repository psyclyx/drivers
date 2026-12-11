//! Cost against registers with no device behind them (`ArrayMmio`):
//! reading the time (one load plus the calendar conversion), the
//! interrupt handler (a load, a store), the ST v2 encode/decode and the
//! bare calendar arithmetic.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::ArrayMmio;
use hw::amba::{AMBA_CID, PCELL_ID, PERIPH_ID};
use pl031::wire::stv2::Stv2Time;
use pl031::{Config, Controller, RtcTime};

type Regs = ArrayMmio<1024>;

fn regs(id: u32) -> Regs {
    let r = Regs::new();
    for i in 0..4 {
        r.set_word(PERIPH_ID + 4 * i, (id >> (8 * i)) & 0xff);
        r.set_word(PCELL_ID + 4 * i, (AMBA_CID >> (8 * i)) & 0xff);
    }
    r
}

#[inline(never)]
pub fn probe_take_irq(rtc: &Controller<&Regs>) -> bool {
    rtc.take_irq().alarm()
}

fn bench(c: &mut Criterion) {
    let now = RtcTime {
        year: 2026,
        month: 11,
        day: 14,
        hour: 3,
        min: 46,
        sec: 7,
    };
    let arm = regs(0x0004_1031);
    let rtc = Controller::new(
        &arm,
        pl031::AmbaId::read_from(&arm)
            .and_then(Config::for_amba)
            .unwrap(),
    )
    .unwrap();
    arm.set_word(0x00, now.to_secs().cast_unsigned() as u32);
    let st = regs(0x0028_0031);
    let rtc2 = Controller::new(
        &st,
        pl031::AmbaId::read_from(&st)
            .and_then(Config::for_amba)
            .unwrap(),
    )
    .unwrap();
    let e = Stv2Time::encode(&now, None).unwrap();
    st.set_word(0x00, e.time.0);
    st.set_word(0x30, e.bcd_year);

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));
    g.bench_function("read_time_arm", |b| {
        b.iter(|| black_box(rtc.read_time().unwrap()));
    });
    g.bench_function("read_time_stv2", |b| {
        b.iter(|| black_box(rtc2.read_time().unwrap()));
    });
    g.bench_function("set_time_arm", |b| {
        b.iter(|| black_box(rtc.set_time(black_box(&now))));
    });
    g.bench_function("handle_irq_fired", |b| {
        b.iter(|| {
            arm.set_word(0x18, 1);
            black_box(probe_take_irq(&rtc))
        });
    });
    g.bench_function("from_secs", |b| {
        b.iter(|| black_box(RtcTime::from_secs(black_box(1_794_541_567))));
    });
    g.bench_function("to_secs", |b| {
        b.iter(|| black_box(black_box(&now).to_secs()));
    });
    g.bench_function("stv2_encode", |b| {
        b.iter(|| black_box(Stv2Time::encode(black_box(&now), None)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
