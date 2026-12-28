//! Four-channel flash: shared budget, thermal look, faults and recovery.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_flash::{
    Battery, Error, Fault, Input, Invalid, Power, Timeouts, Unsupported,
    quad::{Controller, Faults, HEADROOM_UV, Light, State, Trigger, target},
};
use qcom_flash_model::quad::{LEDS, PAGE, Quad, bus};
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
fn quad(b: &mut TargetBus) -> &mut Quad {
    b.target(PAGE).unwrap()
}
fn new() -> Controller {
    Controller::new(PAGE, LEDS, Timeouts::LINUX).unwrap()
}
fn ready(s: &Sim<FlatRegs>) -> (TargetBus, Controller) {
    let mut b = bus();
    let mut c = new();
    run(s, c.start(&mut b, s)).unwrap();
    (b, c)
}
const PULSE: Light = Light::Flash(1500, 400, Trigger::Now);

#[test]
fn shared_budget() {
    let s = sim();
    let (mut b, mut c) = ready(&s);
    assert_eq!((quad(&mut b).lit(), quad(&mut b).page[0xed]), (0, 49));
    // 1500 mA over two channels is 750 mA each, 60 steps of 12.5 mA.
    assert_eq!(run(&s, c.light(&mut b, &s, 0, PULSE, 2000)), Ok(1500));
    let dev = quad(&mut b);
    assert_eq!((dev.lit(), dev.current_ua()), (0b1001, 1_500_000));
    assert_eq!(
        (dev.page[0x42], dev.page[0x3e], dev.page[0x65]),
        (59, 0xa7, 1)
    );
    // The second LED gets what is left of 2 A.
    let torch = Light::Torch(500);
    assert_eq!(run(&s, c.light(&mut b, &s, 1, torch, 2000)), Ok(500));
    let dev = quad(&mut b);
    assert_eq!(
        (dev.lit(), dev.current_ua(), dev.page[0x3f]),
        (15, 2_000_000, 0)
    );
    assert_eq!((dev.page[0x49], dev.unsafe_changes), (0b0110, 0));
    // The third shares its channels with both.
    let r = run(&s, c.light(&mut b, &s, 2, torch, 2000));
    assert_eq!(r, Err(Invalid::Pair.into()));
    run(&s, c.off(&mut b, &s, 0)).unwrap();
    let dev = quad(&mut b);
    assert_eq!(
        (dev.lit(), dev.page[0x65], dev.page[0x46]),
        (0b0110, 0, 0x80)
    );
    run(&s, c.off(&mut b, &s, 1)).unwrap();
    assert_eq!(quad(&mut b).page[0x46], 0);
    // A pin pulse arms the channels and lights nothing yet.
    let armed = Light::Flash(400, 1280, Trigger::Pin);
    assert_eq!(run(&s, c.light(&mut b, &s, 2, armed, 2000)), Ok(400));
    let dev = quad(&mut b);
    assert_eq!((dev.lit(), dev.page[0x4e], dev.page[0x3e]), (0, 15, 0xff));
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!((c.state(), quad(&mut b).page[0x4e]), (State::Stopped, 0));
}
#[test]
fn limits() {
    let s = sim();
    let (mut b, mut c) = ready(&s);
    for (heat, supply, want) in [(0, 900, 900), (1, 2000, 1000), (2, 2000, 500)] {
        quad(&mut b).heat = heat;
        assert_eq!(run(&s, c.light(&mut b, &s, 0, PULSE, supply)), Ok(want));
        // The firmware trips are back.
        let dev = quad(&mut b);
        assert_eq!((dev.page[0x7a], dev.page[0x78]), (5, 6));
    }
    let r = run(&s, c.light(&mut b, &s, 0, PULSE, 0));
    assert_eq!(r, Err(Invalid::Budget(0).into()));
    assert_eq!((c.state(), quad(&mut b).lit()), (State::Ready, 0));
    for (light, want) in [
        (Light::Torch(501), Invalid::Current),
        (Light::Torch(0), Invalid::Current),
        (Light::Flash(2001, 100, Trigger::Now), Invalid::Current),
        (Light::Flash(100, 1290, Trigger::Now), Invalid::Duration),
        (Light::Flash(100, 0, Trigger::Now), Invalid::Duration),
    ] {
        let r = run(&s, c.light(&mut b, &s, 0, light, 2000));
        assert_eq!(r, Err(want.into()));
    }
    let r = run(&s, c.light(&mut b, &s, 3, PULSE, 2000));
    assert_eq!(r, Err(Invalid::Channel.into()));
    let mut leds = LEDS;
    leds[0].as_mut().unwrap().channels = 16;
    assert!(Controller::new(PAGE, leds, Timeouts::LINUX).is_err());
    leds[0].as_mut().unwrap().channels = 1;
    // One channel feeds 1.5 A at most.
    assert!(Controller::new(PAGE, leds, Timeouts::LINUX).is_err());
    assert!(Controller::new(PAGE, [None; 4], Timeouts::LINUX).is_err());
    let old = quad(&mut b);
    old.page[5] = 4;
    let r = run(&s, new().start(&mut b, &s));
    assert_eq!(r, Err(Unsupported::Subtype(4).into()));
}
#[test]
fn battery_budget() {
    let input = Input::Gauge(Battery {
        ocv_uv: 4_000_000,
        resistance_uohm: 100_000,
        load_ua: 500_000,
    });
    let power = Power {
        droop_mv: 2800,
        ..Power::LINUX
    };
    // 4.5 A cap, 3.55 V under it, 4 A left, 90 % into 3.9 V.
    let got = power.budget_at(input, HEADROOM_UV).unwrap();
    assert_eq!(got.input_ua, 3_276_923);
}
#[test]
fn faults() {
    let s = sim();
    let (mut b, mut c) = ready(&s);
    run(&s, c.light(&mut b, &s, 0, PULSE, 2000)).unwrap();
    // Short on channel 1, timeout on channel 4, droop.
    let dev = quad(&mut b);
    dev.page[6] = 1;
    dev.page[7] = 1;
    dev.page[9] = 0x40;
    let want = Faults {
        short: true,
        timeout: true,
        voltage: true,
        ..Faults::default()
    };
    assert_eq!(run(&s, c.faults(&mut b, &s, 0)), Ok(want));
    let other = run(&s, c.faults(&mut b, &s, 1)).unwrap();
    assert!(!other.short && !other.timeout && other.voltage);
    for (fault, want) in [
        (Injection::Ignore(0x42), Error::from(Fault::Readback(0x42))),
        (
            Injection::Read(7, Kind::Device),
            Fault::Bus(Kind::Device).into(),
        ),
    ] {
        quad(&mut b).page.inject(fault);
        let light = Light::Torch(300);
        assert_eq!(run(&s, c.light(&mut b, &s, 0, light, 2000)), Err(want));
        let r = run(&s, c.off(&mut b, &s, 0));
        assert_eq!(r, Err(Invalid::State.into()));
        run(&s, c.stop(&mut b, &s)).unwrap();
        let dev = quad(&mut b);
        assert_eq!((dev.page[0x4e], dev.page[0x7a], dev.page[0x78]), (0, 5, 6));
        run(&s, c.start(&mut b, &s)).unwrap();
    }
}
/// Drop a flash request after each transfer. `stop` leaves the LED dark
/// and the firmware trips in place.
#[test]
fn cancellation() {
    let s = sim();
    let mut done = 0;
    for nth in 1..128 {
        let (b, mut c) = ready(&s);
        let mut paused = PauseAfter::new(b, nth);
        let light = Light::Flash(600, 100, Trigger::Now);
        let finished = {
            let mut f = pin!(c.light(&mut paused, &s, 0, light, 2000));
            step(f.as_mut()) != Poll::Pending
        };
        let mut b = paused.into_inner();
        if finished {
            done = nth - 1;
            break;
        }
        run(&s, c.stop(&mut b, &s)).unwrap();
        let dev = quad(&mut b);
        let left = [
            dev.page[0x4e],
            dev.page[0x46],
            dev.page[0x7a],
            dev.page[0x78],
        ];
        assert_eq!(left, [0, 0, 5, 6], "nth={nth}");
    }
    println!("light takes {done} transfers");
    assert!(done > 20);
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(3, PAGE, 0, true);
    dev.bus = bus();
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 0), ArbConfig::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut c = new();
            c.start(&mut arb, &s).await?;
            c.light(&mut arb, &s, 0, PULSE, 2000).await?;
            c.faults(&mut arb, &s, 0).await?;
            c.off(&mut arb, &s, 0).await?;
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
    let mut c = new();
    let f = c.light(&mut b, &NopHal, 0, PULSE, 2000);
    hw::testing::assert_send(&f);
    println!("light {}", size_of_val(&f));
    drop(f);
    let f = c.stop(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}
proptest! {
    /// The channels together never exceed a request of a step or more each.
    #[test]
    fn split(ma in 1..=2000u16, count in 1..=4u16, torch: bool) {
        let step = if torch { 5000 } else { 12_500 };
        let each = u32::from(ma) * 1000 / u32::from(count);
        let got = step * (u32::from(target(ma, count, torch)) + 1);
        if each >= step {
            prop_assert!(got <= each + 1);
            prop_assert!(each - got.min(each) < step || got == step * 128);
        } else {
            prop_assert_eq!(got, step);
        }
    }
}
