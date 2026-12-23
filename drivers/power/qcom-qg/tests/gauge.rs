//! Battery sensing, retention and accounting.
use hw::time::ms;
use proptest::prelude::*;
use qcom_qg::{
    Controller, Error, Fault, Origin, Range, Sampling, State, Storage, Unsupported, Wait,
    charge::{Charge, Curve},
    wire,
};
use qcom_qg_model::{
    CONFIG, Fault as Inject, Gauge, PAGE, RECORD, SAMPLING, SDAM, SLEEP, Store, bus,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    assert_eq!(s.run(c.start(&mut b, &s)), Ok(Range::A10));
    (s, b, c)
}
fn gauge(b: &mut TargetBus) -> &mut Gauge {
    b.target(PAGE).unwrap()
}
#[test]
fn identity_and_status() {
    let (s, mut b, mut c) = setup();
    let events = s.run(c.events(&mut b, &s)).unwrap();
    assert!(events.fifo() && events.good_ocv() && events.present());
    assert!(!s.run(c.events(&mut b, &s)).unwrap().good_ocv());
    assert_eq!(
        s.run(c.ocv(&mut b, &s, Origin::Sleep)).unwrap().voltage_uv,
        wire::voltage(21_200)
    );
    let sample = s.run(c.average(&mut b, &s)).unwrap();
    assert_eq!(sample.current_ua, -305_176);
    assert_eq!(sample.voltage_uv, wire::voltage(20_170));
    gauge(&mut b).regs[8] = 0;
    assert_eq!(
        s.run(c.latest(&mut b, &s)),
        Err(Error::Device(Fault::Missing))
    );
    gauge(&mut b).regs[5] = 3;
    assert_eq!(s.run(c.start(&mut b, &s)), Ok(Range::A5));
    gauge(&mut b).regs[4] = 0x42;
    b.log.clear();
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Unsupported(Unsupported::Type(0x42)))
    );
    assert!(!b.log.iter().any(|v| v.2));
}
#[test]
fn profile() {
    let (s, mut b, mut c) = setup();
    s.run(c.configure(&mut b, &s, SAMPLING, Some(SLEEP), true))
        .unwrap();
    s.run(c.thresholds(&mut b, &s, 3000, 3350)).unwrap();
    s.run(c.set_soc(&mut b, &s, 50)).unwrap();
    let regs = &gauge(&mut b).regs;
    assert_eq!(regs[0x41], 0);
    assert_eq!(regs[0x43], 0x80);
    assert_eq!(&regs[0x4b..0x4d], [60, 67]);
    assert_eq!(&regs[0x51..0x53], [0x2c, 5]);
    assert_eq!(regs[0x59], 3);
    assert_eq!(&regs[0x5c..0x60], [10, 1, 50, 50]);
    assert_eq!(regs[0xbf], 127);
    let mut invalid = SAMPLING;
    invalid.samples = 7;
    b.log.clear();
    assert!(
        s.run(c.configure(&mut b, &s, invalid, None, false))
            .is_err()
    );
    assert!(s.run(c.set_soc(&mut b, &s, 101)).is_err());
    assert!(s.run(c.thresholds(&mut b, &s, 3400, 3399)).is_err());
    assert_eq!(b.log.len(), 0);
}
#[test]
fn soc_survives_the_register() {
    let (s, mut b, mut c) = setup();
    for percent in 0..=100 {
        s.run(c.set_soc(&mut b, &s, percent)).unwrap();
        // A later owner, which has written nothing.
        let mut next = Controller::new(CONFIG);
        assert!(s.run(next.soc(&mut b, &s)).is_err());
        s.run(next.start(&mut b, &s)).unwrap();
        b.log.clear();
        assert_eq!(s.run(next.soc(&mut b, &s)), Ok(percent));
        assert!(!b.log.iter().any(|v| v.2));
    }
}
#[test]
fn observing_writes_nothing() {
    let (s, mut b, c) = setup();
    b.log.clear();
    // The average current is reset, and the latest sample stands in.
    let sample = s.run(c.observe(&mut b, &s)).unwrap();
    assert_eq!(sample.voltage_uv, wire::voltage(20_120));
    assert_eq!(sample.current_ua, -305_176);
    gauge(&mut b).word(0x82, 500);
    let sample = s.run(c.observe(&mut b, &s)).unwrap();
    assert_eq!(sample.voltage_uv, wire::voltage(20_170));
    assert_eq!(sample.current_ua, 152_588);
    assert!(!b.log.iter().any(|v| v.2));
    // Neither has been measured.
    gauge(&mut b).word(0x82, 0x8000);
    gauge(&mut b).word(0xc6, 0x8000);
    assert_eq!(
        s.run(c.observe(&mut b, &s)),
        Err(Error::Device(Fault::Sample))
    );
    assert_eq!(c.state(), State::Running);
}
#[test]
fn entries_without_a_write() {
    let (s, mut b, c) = setup();
    b.log.clear();
    gauge(&mut b).regs[0x51] = 4 << 3 | 7;
    for i in 0..8 {
        gauge(&mut b).word(0x90 + 2 * i, 20_000 + u16::from(i));
        gauge(&mut b).word(0xa0 + 2 * i, u16::from(i));
    }
    let mut read = |position, count| {
        gauge(&mut b).regs[0x0a] = count;
        let (batch, next) = s.run(c.since(&mut b, &s, position)).unwrap();
        let entry = |v: &qcom_qg::Sample| (v.voltage_uv, v.current_ua);
        (batch.entries().iter().map(entry).collect::<Vec<_>>(), next)
    };
    let all = |range: &[u16]| -> Vec<_> {
        let entry = |&i| {
            (
                wire::voltage(20_000 + i),
                (i64::from(i) * 305_176 / 1000) as i32,
            )
        };
        range.iter().map(entry).collect()
    };
    assert_eq!(read(2, 2), (vec![], 2));
    assert_eq!(read(1, 3), (all(&[1, 2]), 3));
    // Past the last of five, whether it says so with a five or a zero.
    assert_eq!(read(3, 5), (all(&[3, 4]), 0));
    assert_eq!(read(3, 0), (all(&[3, 4]), 0));
    assert_eq!(read(4, 2), (all(&[4, 0, 1]), 2));
    assert!(!b.log.iter().any(|v| v.2));
    gauge(&mut b).regs[0x0a] = 6;
    let fault = s.run(c.since(&mut b, &s, 0));
    assert_eq!(fault, Err(Error::Device(Fault::Count(6))));
}
#[test]
fn snapshots() {
    let (s, mut b, mut c) = setup();
    let batch = s.run(c.snapshot(&mut b, &s)).unwrap();
    assert_eq!(batch.entries().len(), 3);
    let (tail, count) = batch.tail().unwrap();
    assert_eq!(
        (tail.voltage_uv, tail.current_ua, count),
        (wire::voltage(19_000), -305_176, 12)
    );
    let sum: i64 = batch
        .entries()
        .iter()
        .map(|v| i64::from(v.current_ua))
        .sum();
    assert_eq!(batch.discharge(), 100 * (sum * 16 - 12 * 305_176));
    assert_eq!(gauge(&mut b).regs[0x41] & 1, 0);
    gauge(&mut b).accum(9, 20_000, 500);
    assert!(s.run(c.snapshot(&mut b, &s)).unwrap().tail().is_none());
    let full = s.run(c.fifo(&mut b, &s)).unwrap();
    assert_eq!(full.entries().len(), 4);
    assert_eq!(full.interval_ms(), 100);
    let mut q = Charge::new(1_000_000, 5000).unwrap();
    q.apply(&full);
    assert!(q.remaining_uah() < 500_000);
    assert!(q.soc() < 5000);
    gauge(&mut b).regs[10] = 9;
    assert_eq!(
        s.run(c.snapshot(&mut b, &s)),
        Err(Error::Device(Fault::Count(9)))
    );
    assert_eq!(gauge(&mut b).regs[0x41], 0);
}
#[test]
fn failed_read_releases_hold() {
    let (s, mut b, mut c) = setup();
    for offset in [0xc6, 0x90, 0x52] {
        gauge(&mut b).inject(Inject::Fail(offset));
        let error = match offset {
            0xc6 => s.run(c.latest(&mut b, &s)).unwrap_err(),
            0x90 => s.run(c.snapshot(&mut b, &s)).unwrap_err(),
            _ => s
                .run(c.configure(&mut b, &s, SAMPLING, None, false))
                .unwrap_err(),
        };
        assert!(matches!(error, Error::Device(Fault::Bus(_))));
        assert_eq!(&gauge(&mut b).regs[0x41..=0x42], [0, 0]);
        assert_eq!(c.state(), State::Failed);
        s.run(c.start(&mut b, &s)).unwrap();
    }
}
#[test]
fn resistance() {
    let (s, mut b, mut c) = setup();
    let pulse = s.run(c.esr(&mut b, &s)).unwrap();
    assert_eq!(pulse.milliohms(7000, 130_000), Some(96));
    assert_eq!(pulse.milliohms(30_000, 100), None);
    gauge(&mut b).inject(Inject::Stall);
    let err = s.run_within(ms(550), c.esr(&mut b, &s)).unwrap();
    assert!(matches!(
        err,
        Err(Error::Timeout {
            waiting_for: Wait::Esr,
            ..
        })
    ));
    assert_eq!(gauge(&mut b).regs[0x41], 0);
}
#[test]
fn retained() {
    let (s, mut b, _) = setup();
    let mut store = Storage::new(SDAM);
    assert_eq!(s.run(store.load(&mut b, &s)), Ok(None));
    s.run(store.store(&mut b, &s, RECORD)).unwrap();
    let record = s.run(store.load(&mut b, &s)).unwrap().unwrap();
    assert_eq!(record, RECORD);
    assert!(record.recent(RECORD.seconds + 200, 300));
    assert!(!record.recent(RECORD.seconds - 1, 300));
    b.target::<Store>(SDAM).unwrap().fail = Some(0x54);
    assert!(s.run(store.store(&mut b, &s, record)).is_err());
    assert_eq!(s.run(store.load(&mut b, &s)), Ok(None));
}
#[test]
fn relaxed_voltage() {
    let c = Curve::new(&[(3_000_000, 0), (3_700_000, 4000), (4_200_000, 10_000)]).unwrap();
    assert_eq!(c.soc(3_350_000), 2000);
    assert_eq!(c.soc(3_950_000), 7000);
    assert_eq!(c.soc(4_400_000), 10_000);
    assert!(Curve::new(&[(200, 400), (100, 500)]).is_err());
    assert!(Charge::new(0, 10_000).is_err());
}
proptest! {
    #[test]
    fn cadence(v in any::<u8>(),t in 1..=255u8,capacity in 1..=u32::MAX,seed in 0..=10_000u16){
        let cfg=Sampling::decode([v,t]).unwrap();
        prop_assert_eq!(cfg.encode(),Ok([v&0x3f,t]));
        prop_assert!(cfg.period(true)<=cfg.period(false));
        let q=Charge::new(capacity,seed).unwrap();
        prop_assert_eq!(q.soc(),seed);
        prop_assert!(q.remaining_uah()<=capacity);
    }
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let hal = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    let mut storage = Storage::new(SDAM);
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.configure(&mut b, &hal, SAMPLING, Some(SLEEP), true);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.snapshot(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("snapshot {}", size_of_val(&f));
    }
    {
        let f = c.flash_supply(&mut b, &hal, &storage, RECORD.seconds, 0);
        hw::testing::assert_send(&f);
        println!("flash_supply {}", size_of_val(&f));
    }
    {
        let f = c.esr(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("esr {}", size_of_val(&f));
    }
    {
        let f = storage.store(&mut b, &hal, RECORD);
        hw::testing::assert_send(&f);
        println!("store {}", size_of_val(&f));
    }
}
#[test]
fn pack_snapshot() {
    let q = Charge::new(1_800_000, 6051).unwrap();
    let mut sample = qcom_qg::Sample {
        voltage_uv: 3_979_000,
        current_ua: 36_000,
    };
    let p = q.pack(sample, -5400).unwrap();
    assert_eq!(
        (p.current_ua, p.temperature_mc, p.soc(), p.percent()),
        (-36_000, -5400, 6051, 60)
    );
    sample.current_ua = i32::MIN;
    assert_eq!(q.pack(sample, 0).unwrap().current_ua, 2_147_483_648);
    sample.voltage_uv = 0;
    assert_eq!(q.pack(sample, 0), None);
}

#[test]
fn flash_supply_qualifies_pack_data_and_refreshes_current() {
    let (s, mut b, mut c) = setup();
    let mut store = Storage::new(SDAM);
    let t = RECORD.seconds;
    assert_eq!(s.run(c.flash_supply(&mut b, &s, &store, t, 1)), Ok(None));
    for record in [
        qcom_qg::Record {
            resistance: 0,
            ..RECORD
        },
        qcom_qg::Record { ocv: 0, ..RECORD },
    ] {
        s.run(store.store(&mut b, &s, record)).unwrap();
        assert_eq!(s.run(c.flash_supply(&mut b, &s, &store, t, 1)), Ok(None));
    }
    s.run(store.store(&mut b, &s, RECORD)).unwrap();
    for now in [t - 1, t + 11] {
        assert_eq!(s.run(c.flash_supply(&mut b, &s, &store, now, 10)), Ok(None));
    }
    for raw in [-1000i16, 0, 3200] {
        gauge(&mut b).word(0xc6, raw.cast_unsigned());
        let value = s
            .run(c.flash_supply(&mut b, &s, &store, t + 10, 10))
            .unwrap()
            .unwrap();
        assert_eq!(value.ocv_uv, RECORD.ocv);
        assert_eq!(value.resistance_uohm, 90_000);
        assert_eq!(i64::from(value.load_ua), Range::A10.current(i32::from(raw)));
        assert_eq!(gauge(&mut b).regs[0x42], 0);
    }
    gauge(&mut b).word(0xc6, 0x8000);
    assert_eq!(
        s.run(c.flash_supply(&mut b, &s, &store, t, 1)),
        Err(Fault::Sample.into())
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut b, &s)).unwrap();
    gauge(&mut b).inject(Inject::Fail(0xc6));
    assert!(s.run(c.flash_supply(&mut b, &s, &store, t, 1)).is_err());
    assert_eq!(gauge(&mut b).regs[0x42], 0);
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut b, &s)).unwrap();
    gauge(&mut b).regs[8] = 0;
    assert_eq!(
        s.run(c.flash_supply(&mut b, &s, &store, t, 1)),
        Err(Fault::Missing.into())
    );
}
