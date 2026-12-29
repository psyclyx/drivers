//! The voltage adjustment record: rows, range, faults, drops and removal.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use qpnp::{
    Error, Fault, Invalid,
    voltage::{MAX_INDEX, Overrides, Row, VoltageAdjust, encode},
};
use qpnp_model::{SDAM2, pmk8850};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, Page, PauseAfter, TargetBus};

const RECORD: VoltageAdjust = VoltageAdjust::new(0, Row::Canoe).unwrap();
const fn both(global: u8, cpu: u8) -> Overrides {
    Overrides {
        global: Some(global),
        cpu: Some(cpu),
    }
}
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(100), f).expect("hung")
}
fn page(b: &mut TargetBus) -> &mut Page {
    b.target(SDAM2).unwrap()
}

#[test]
fn indices() {
    let s = sim();
    let mut b = pmk8850();
    let none = Overrides {
        global: None,
        cpu: None,
    };
    assert_eq!(run(&s, RECORD.read(&mut b, &s)), Ok(none));
    // Bits without their valid bit are not an index.
    page(&mut b)[0x51] = 0x7d;
    let global = Overrides {
        global: Some(5),
        cpu: None,
    };
    assert_eq!(run(&s, RECORD.read(&mut b, &s)), Ok(global));
    for (row, offset) in [(Row::Chora, 0x51), (Row::Canoe, 0x51), (Row::Malabar, 0x76)] {
        let mut b = pmk8850();
        let record = VoltageAdjust::new(0, row).unwrap();
        run(&s, record.set_next_boot(&mut b, &s, 2, 6)).unwrap();
        assert_eq!(run(&s, record.read(&mut b, &s)), Ok(both(2, 6)));
        // One byte changes.
        for at in 0..=255 {
            let want = if at == offset { 0xea } else { 0 };
            assert_eq!(page(&mut b)[at], want, "{row:?} {at:#x}");
        }
    }
    assert_eq!(VoltageAdjust::new(16, Row::Canoe), None);
}
#[test]
fn refused() {
    let s = sim();
    let mut b = pmk8850();
    for global in 0..=255 {
        for cpu in 0..=255 {
            if global <= MAX_INDEX && cpu <= MAX_INDEX {
                let raw = global | cpu << 4 | 0x88;
                assert_eq!(encode(global, cpu), Some(raw));
                continue;
            }
            let r = run(&s, RECORD.set_next_boot(&mut b, &s, global, cpu));
            assert_eq!(r, Err(Invalid::Index(global, cpu).into()));
        }
    }
    assert_eq!(b.log.len(), 0);
}
#[test]
fn faults() {
    let s = sim();
    let device = || Error::from(Fault::Bus(Kind::Device));
    for (fault, want, after) in [
        (Injection::Ignore(0x51), Fault::Voltage(0x51).into(), 0),
        (Injection::Write(0x51, Kind::Device), device(), 0),
        (Injection::Read(0x51, Kind::Device), device(), 0x9b),
    ] {
        let mut b = pmk8850();
        page(&mut b).inject(fault);
        let r = run(&s, RECORD.set_next_boot(&mut b, &s, 3, 1));
        assert_eq!(r, Err(want));
        assert_eq!(page(&mut b)[0x51], after);
        run(&s, RECORD.set_next_boot(&mut b, &s, 3, 1)).unwrap();
        assert_eq!(run(&s, RECORD.read(&mut b, &s)), Ok(both(3, 1)));
    }
}
/// A dropped call leaves the new value or none, never a mix.
#[test]
fn cancellation() {
    let s = sim();
    {
        let mut b = pmk8850();
        drop(RECORD.set_next_boot(&mut b, &s, 7, 7));
        assert_eq!(b.log.len(), 0);
    }
    for nth in 1..=2 {
        let mut paused = PauseAfter::new(pmk8850(), nth);
        {
            let f = pin!(RECORD.set_next_boot(&mut paused, &s, 7, 0));
            assert_eq!(step(f), Poll::Pending);
        }
        let mut b = paused.into_inner();
        assert_eq!(run(&s, RECORD.read(&mut b, &s)), Ok(both(7, 0)));
    }
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(0, SDAM2, 0, true);
    dev.bus = pmk8850();
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 0), ArbConfig::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            RECORD.read(&mut arb, &s).await?;
            RECORD.set_next_boot(&mut arb, &s, 1, 2).await?;
            assert_eq!(RECORD.read(&mut arb, &s).await?, both(1, 2));
            Ok(())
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
    let mut b = Arb::new(windows(&ZeroMmio), ArbConfig::HOLI);
    let f = RECORD.set_next_boot(&mut b, &NopHal, 0, 0);
    hw::testing::assert_send(&f);
    println!("set {}", size_of_val(&f));
    drop(f);
    let f = RECORD.read(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("read {}", size_of_val(&f));
}
