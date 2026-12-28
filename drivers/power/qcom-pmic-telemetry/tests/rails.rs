//! Overcurrent and alarm events of the regulators.
use hw::{Kind, NopHal, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_pmic_telemetry::{
    Error, Fault,
    rails::{Event, Rails, clear},
};
use qcom_pmic_telemetry_model::{ALARM, CLEAR, OVERCURRENT, bus, forget, sdam, trip};
use qcom_spmi::{Config, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::Injection;

const fn event(sid: u8, page: u8, mode: u8) -> Event {
    let rail = Peripheral::new(sid, page).unwrap();
    Event { rail, mode }
}
/// `periph-1c1-supply`, `periph-d46-supply`, `periph-8c3-supply` and
/// `periph-9a4-supply` of the phone.
const RAILS: [Event; 4] = [
    event(1, 0xc1, 7),
    event(0xd, 0x46, 0),
    event(8, 0xc3, 4),
    event(9, 0xa4, 1),
];

#[test]
fn events() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let log = Rails::new(OVERCURRENT);
    let alarms = Rails::new(ALARM);
    let run = |b: &mut _, log: Rails| s.run_within(ms(10), log.read(b, &s)).expect("hung");
    assert_eq!(run(&mut b, log), Ok([None; 3]));
    trip(&mut b, OVERCURRENT, RAILS[0].rail, RAILS[0].mode);
    assert_eq!(run(&mut b, log), Ok([Some(RAILS[0]), None, None]));
    for e in &RAILS[1..] {
        trip(&mut b, OVERCURRENT, e.rail, e.mode);
    }
    let last = [3, 2, 1].map(|i| Some(RAILS[i]));
    assert_eq!(run(&mut b, log), Ok(last));
    trip(&mut b, ALARM, RAILS[0].rail, 2);
    // Bit 3 has no meaning.
    sdam(&mut b, ALARM).page[0x76] |= 8;
    let r = s.run_within(ms(10), clear(&mut b, &s, CLEAR));
    r.expect("hung").unwrap();
    forget(&mut b);
    assert_eq!(run(&mut b, log), Ok([None; 3]));
    let alarm = Event {
        mode: 2,
        ..RAILS[0]
    };
    assert_eq!(run(&mut b, alarms), Ok([Some(alarm), None, None]));
}
#[test]
fn bus_errors() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let failed = Err(Fault::Bus(Kind::Device).into());
    let page = &mut sdam(&mut b, CLEAR).page;
    page.inject(Injection::Write(0xe5, Kind::Device));
    let r = s.run_within(ms(10), clear(&mut b, &s, CLEAR));
    assert_eq!(r.expect("hung"), failed);
    assert_eq!(sdam(&mut b, CLEAR).triggers, 0);
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    for (i, page) in (0..).zip([OVERCURRENT, ALARM, CLEAR]) {
        dev.assign(i, page, 0, true);
    }
    dev.bus = bus();
    trip(&mut dev.bus, OVERCURRENT, RAILS[2].rail, RAILS[2].mode);
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 0), Config::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let events = Rails::new(OVERCURRENT).read(&mut arb, &s).await?;
            assert_eq!(events, [Some(RAILS[2]), None, None]);
            Rails::new(ALARM).read(&mut arb, &s).await?;
            clear(&mut arb, &s, CLEAR).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = walk(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn send() {
    let mut b = Arb::new(windows(&ZeroMmio), Config::HOLI);
    let h = NopHal;
    let log = Rails::new(OVERCURRENT);
    let f = log.read(&mut b, &h);
    hw::testing::assert_send(&f);
    println!("read {}", size_of_val(&f));
    drop(f);
    let f = clear(&mut b, &h, CLEAR);
    hw::testing::assert_send(&f);
    println!("clear {}", size_of_val(&f));
}
