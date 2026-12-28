//! Tuning per role, faults, cancellation and removal.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_eusb2_repeater::{
    Controller, Error, Fault, Invalid, Role, State, Tune,
    ctrl::Started,
    wire::{FIRST, MASKS},
};
use qcom_eusb2_repeater_model::{DEVICE_CELLS, HOST_CELLS, PAGE, Repeater, bus, config, tunes};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, PauseAfter, TargetBus};

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(100), f).expect("hung")
}
fn page(b: &mut TargetBus) -> &mut Repeater {
    b.target(PAGE).unwrap()
}
/// Enable, tuning and forced clock registers.
fn settings(b: &mut TargetBus) -> [u8; 8] {
    let p = &page(b).page;
    [0x46, 0x51, 0x53, 0x54, 0x55, 0x57, 0xe8, 0xed].map(|r| p[r])
}
const AS_DEVICE: [u8; 8] = [0x81, 14, 7, 4, 2, 4, 2, 4];
const AS_HOST: [u8; 8] = [0x81, 14, 7, 5, 3, 5, 0x42, 0x44];

#[test]
fn roles() {
    let s = sim();
    let mut b = bus();
    let (device, host) = (tunes(DEVICE_CELLS), tunes(HOST_CELLS));
    let mut c = Controller::new(config(&device, &host));
    assert_eq!(run(&s, c.stop(&mut b, &s)), Err(Invalid::State.into()));
    let ok = Started {
        revision: 3,
        ready: true,
    };
    // The clock of a host must be gone in the device role after it.
    for (role, want) in [
        (Role::Host, AS_HOST),
        (Role::Device, AS_DEVICE),
        (Role::Host, AS_HOST),
    ] {
        assert_eq!(run(&s, c.start(&mut b, &s, role)), Ok(ok));
        assert_eq!((c.state(), settings(&mut b)), (State::Running, want));
    }
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!((c.state(), settings(&mut b)[0]), (State::Stopped, 1));
}
#[test]
fn faults() {
    let s = sim();
    let mut b = bus();
    let (device, host) = (tunes(DEVICE_CELLS), tunes(HOST_CELLS));
    let mut c = Controller::new(config(&device, &host));
    for (fault, want) in [
        (Injection::Ignore(0x46), Error::from(Fault::Latch(0x46))),
        (Injection::Ignore(0x54), Fault::Latch(0x54).into()),
        (
            Injection::Write(0x57, Kind::Device),
            Fault::Bus(Kind::Device).into(),
        ),
        (
            Injection::Read(8, Kind::Device),
            Fault::Bus(Kind::Device).into(),
        ),
    ] {
        // A register with the right value is not written again.
        page(&mut b).page[0x54] = 0;
        page(&mut b).page.inject(fault);
        assert_eq!(run(&s, c.start(&mut b, &s, Role::Device)), Err(want));
        assert_eq!(c.state(), State::Failed);
        run(&s, c.start(&mut b, &s, Role::Device)).unwrap();
        assert_eq!(settings(&mut b), AS_DEVICE);
        run(&s, c.stop(&mut b, &s)).unwrap();
    }
    // Without the OK status the setup is complete, as in Linux.
    page(&mut b).polls = None;
    let got = run(&s, c.start(&mut b, &s, Role::Host)).unwrap();
    assert!(!got.ready);
    assert_eq!((c.state(), settings(&mut b)), (State::Running, AS_HOST));
}
/// Drop a start after each transfer, then start or stop again.
#[test]
fn cancellation() {
    let s = sim();
    let (device, host) = (tunes(DEVICE_CELLS), tunes(HOST_CELLS));
    let mut done = 0;
    for nth in 1..64 {
        let mut b = bus();
        page(&mut b).polls = Some(0);
        let mut c = Controller::new(config(&device, &host));
        let mut paused = PauseAfter::new(b, nth);
        let finished = {
            let mut f = pin!(c.start(&mut paused, &s, Role::Host));
            step(f.as_mut()) != Poll::Pending
        };
        let mut b = paused.into_inner();
        if finished {
            done = nth - 1;
            break;
        }
        assert_eq!(c.state(), State::Starting);
        if nth % 2 == 0 {
            run(&s, c.stop(&mut b, &s)).unwrap();
            assert_eq!(settings(&mut b)[0], 1);
        }
        run(&s, c.start(&mut b, &s, Role::Device)).unwrap();
        assert_eq!(settings(&mut b), AS_DEVICE, "nth={nth}");
    }
    // Revision, three checked fields, five checked tunes, status.
    assert_eq!(done, 1 + 3 * 3 + 5 * 2 + 1);
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(9, PAGE, 0, true);
    dev.secondary.attach(PAGE, Repeater::new());
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let (device, host) = (tunes(DEVICE_CELLS), tunes(HOST_CELLS));
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 1), ArbConfig::canoe(1));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut c = Controller::new(config(&device, &host));
            c.start(&mut arb, &s, Role::Device).await?;
            c.start(&mut arb, &s, Role::Host).await?;
            c.stop(&mut arb, &s).await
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
    let mut c = Controller::new(config(&[], &[]));
    let f = c.start(&mut b, &NopHal, Role::Host);
    hw::testing::assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = c.stop(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn tune_range(register: u8, value: u8) {
        let index = usize::from(register).checked_sub(usize::from(FIRST));
        let mask = index.and_then(|i| MASKS.get(i)).copied();
        let ok = mask.is_some_and(|m| value | m == m);
        prop_assert_eq!(Tune::new(register, value).is_ok(), ok);
    }
}
