//! ADC5 Gen3 and Gen4 mailbox: conversions, threshold slots, abandoned
//! requests, faults and the SPMI v8 arbiter underneath.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use qcom_vadc::{
    Calibration, Channel, Error, Fault, Invalid, Irq, Mailbox, State, Unsupported, Wait, Window,
    channel::Voltage,
    mailbox::{Crossings, Model, Request, Thermometer, Timeouts},
    ntc::{Scale, Trips},
    scale::{Divider, Temperature, die, ratio_code_of, resistance_of},
};
use qcom_vadc_model::mailbox::{SDAMS, Sdam, Trouble, Watch, input, sdams};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{PauseAfter, TargetBus};
use thermal::Sensor;

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
/// Two seconds of device time bound every request.
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(2000), f).expect("hung")
}
fn page(b: &mut TargetBus, i: usize) -> &mut Sdam {
    b.target(SDAMS[i]).unwrap()
}
fn mailbox(model: Model) -> Mailbox<2> {
    Mailbox::new(model, SDAMS, Timeouts::LINUX)
}
fn started(s: &Sim<FlatRegs>, b: &mut TargetBus, model: Model) -> Mailbox<2> {
    let mut mb = mailbox(model);
    run(s, mb.start(b, s)).unwrap();
    mb
}
/// pmh0101_skin_therm in the OnePlus 15 device tree.
const SKIN: Channel = Channel {
    id: 0x144,
    calibration: Calibration::Ratiometric,
    settle_us: 200,
    ..input(Model::Gen4)
};
const WINDOW: Window = Window {
    low: Some(0x1000),
    high: Some(0xc000),
    interval: 4,
};

#[test]
fn conversion() {
    let s = sim();
    let mut b = sdams();
    let mut mb = mailbox(Model::Gen4);
    let ch = input(Model::Gen4);
    assert_eq!(run(&s, mb.read(&mut b, &s, ch)), Err(Invalid::State.into()));
    run(&s, mb.start(&mut b, &s)).unwrap();
    let regs = &mut page(&mut b, 0).regs;
    regs[0x52] = 0xff;
    regs[0x53] = 0x7f;
    regs[0x55] = 0xff;
    assert_eq!(run(&s, mb.read(&mut b, &s, ch)), Ok(0x2580));
    let p = page(&mut b, 0);
    // SID 7 on bus 1, then the doorbell bytes left by the final clear.
    assert_eq!(p.regs[0x4f..0x56], [0x27, 0, 1, 0xe7, 0xf8, 3, 0xf0]);
    assert_eq!(p.conversions, [0x2703]);
    // Codes above 0x7fff are data on Gen4 only.
    p.sample = 0x8000;
    assert_eq!(run(&s, mb.read(&mut b, &s, ch)), Ok(0x8000));
    assert_eq!(mb.state(), State::Ready);
    let mut old = started(&s, &mut b, Model::Gen3);
    let near = input(Model::Gen3);
    assert_eq!(run(&s, old.read(&mut b, &s, near)), Err(Fault::Data.into()));
    page(&mut b, 0).sample = 5;
    assert_eq!(run(&s, old.read(&mut b, &s, near)), Ok(5));
    run(&s, old.stop(&mut b, &s)).unwrap();
    assert_eq!(old.state(), State::Stopped);
    assert_eq!(
        run(&s, old.read(&mut b, &s, near)),
        Err(Invalid::State.into())
    );
}
#[test]
fn request_limits() {
    let ch = input(Model::Gen4);
    let new = |c, m| Request::new(c, m).map(|_| ());
    assert_eq!(new(ch, Model::Gen4), Ok(()));
    assert_eq!(new(ch, Model::Gen3), Err(Invalid::Channel.into()));
    let far = Channel { id: 0x8000, ..ch };
    assert_eq!(new(far, Model::Gen4), Err(Invalid::Channel.into()));
    let fresh = Channel { fresh: true, ..ch };
    let want = Err(Unsupported::Recalibration.into());
    assert_eq!(new(fresh, Model::Gen4), want);
    let slow = Channel {
        settle_us: 800,
        ..ch
    };
    assert_eq!(new(slow, Model::Gen4), Err(Invalid::Delay.into()));
    for w in [
        Window {
            interval: 1,
            ..WINDOW
        },
        Window {
            interval: 5,
            ..WINDOW
        },
        Window {
            low: None,
            high: None,
            ..WINDOW
        },
        Window {
            low: Some(0xc000),
            ..WINDOW
        },
    ] {
        assert_eq!(w.limits(Model::Gen4), Err(Invalid::Window.into()));
    }
    assert_eq!(WINDOW.limits(Model::Gen4), Ok([3, 0, 0x10, 0, 0xc0]));
    assert_eq!(WINDOW.limits(Model::Gen3), Err(Invalid::Window.into()));
}
#[test]
fn thresholds() {
    let s = sim();
    let mut b = sdams();
    let mut mb = started(&s, &mut b, Model::Gen4);
    for slot in [0, 16] {
        let r = run(&s, mb.arm(&mut b, &s, slot, SKIN, WINDOW));
        assert_eq!(r, Err(Invalid::Window.into()));
    }
    // Slot 8 is the first of the second page.
    for slot in [2, 8] {
        run(&s, mb.arm(&mut b, &s, slot, SKIN, WINDOW)).unwrap();
    }
    run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
    let want = Watch {
        sid: 1,
        mux: 0x44,
        timer: 4,
        enables: 3,
        low: 0x1000,
        high: 0xc000,
    };
    assert_eq!(page(&mut b, 0).watches[2], Some(want));
    let p = page(&mut b, 1);
    // The doorbell of the last request has not been answered yet.
    assert_eq!((p.watches[0], p.regs[0xe5]), (None, 1));
    assert_eq!(
        run(&s, mb.take_irq(&mut b, &s, 1)),
        Ok(Crossings::default())
    );
    assert_eq!(page(&mut b, 1).watches[0], Some(want));
    for (code, low, high) in [(0xfff, 4, 0), (0xc001, 0, 4), (0x1000, 0, 0)] {
        page(&mut b, 0).measure(2, code);
        let got = run(&s, mb.take_irq(&mut b, &s, 0)).unwrap();
        let mut codes = [None; 8];
        codes[2] = (low | high != 0).then_some(code);
        assert_eq!(got.irq, Irq { low, high, codes });
        // The clear is answered before the next request.
        run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
        assert_eq!(page(&mut b, 0).regs[0x48..0x4a], [0, 0]);
    }
    run(&s, mb.disable(&mut b, &s, 2)).unwrap();
    let again = run(&s, mb.disable(&mut b, &s, 2));
    assert_eq!(again, Err(Invalid::Window.into()));
    run(&s, mb.stop(&mut b, &s)).unwrap();
    let regs = &page(&mut b, 1).regs;
    assert_eq!((regs[0x50], regs[0x51], regs[0xe5]), (0x80, 0, 1));
    assert_eq!(
        run(&s, mb.take_irq(&mut b, &s, 0)),
        Err(Invalid::State.into())
    );
}
/// A converter fault stops a periodic slot. The service asks again.
#[test]
fn faults() {
    let s = sim();
    let mut b = sdams();
    let mut mb = started(&s, &mut b, Model::Gen4);
    run(&s, mb.arm(&mut b, &s, 3, SKIN, WINDOW)).unwrap();
    run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
    page(&mut b, 0).fault(3);
    let got = run(&s, mb.take_irq(&mut b, &s, 0)).unwrap();
    assert_eq!((got.irq, got.restarted), (Irq::default(), 8));
    assert_eq!(run(&s, mb.read(&mut b, &s, SKIN)), Ok(0x2580));
    let p = page(&mut b, 0);
    assert!(p.watches[3].is_some() && p.regs[0x46] & 0x80 == 0);
    // An immediate conversion that fails takes a waiting fault with it.
    p.fault(3);
    p.inject(Some(Trouble::Conversion));
    assert_eq!(
        run(&s, mb.read(&mut b, &s, SKIN)),
        Err(Fault::Conversion(0x81).into())
    );
    assert_eq!(mb.state(), State::Failed);
    let got = run(&s, mb.take_irq(&mut b, &s, 0)).unwrap();
    assert_eq!(got.restarted, 8);
    assert_eq!(run(&s, mb.read(&mut b, &s, SKIN)), Ok(0x2580));
    // Deaf and stalled firmware end at the Linux deadlines.
    for (trouble, wait) in [
        (Trouble::Deaf, Wait::Mailbox),
        (Trouble::Stall, Wait::Conversion),
    ] {
        page(&mut b, 0).inject(Some(trouble));
        match run(&s, mb.read(&mut b, &s, SKIN)) {
            Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, wait),
            other => panic!("{other:?}"),
        }
        page(&mut b, 0).inject(None);
        page(&mut b, 0).sample = 0x1234;
        assert_eq!(run(&s, mb.read(&mut b, &s, SKIN)), Ok(0x1234));
    }
    page(&mut b, 0).inject(Some(Trouble::Ignore(0x4f)));
    let ch = input(Model::Gen4);
    assert_eq!(
        run(&s, mb.read(&mut b, &s, ch)),
        Err(Fault::Settings(0x4f).into())
    );
    page(&mut b, 0).inject(Some(Trouble::Fail(0x5c)));
    assert_eq!(
        run(&s, mb.read(&mut b, &s, ch)),
        Err(Fault::Bus(Kind::Device).into())
    );
    assert_eq!(run(&s, mb.read(&mut b, &s, ch)), Ok(0x1234));
}
/// Drop a read after each of its transfers. The next read must return its
/// own channel's sample, never the abandoned one.
#[test]
fn cancelled_reads() {
    let s = sim();
    let mut done = 0;
    for nth in 1..64 {
        let mut b = sdams();
        let mut mb = started(&s, &mut b, Model::Gen4);
        page(&mut b, 0).polls = 0;
        let mut paused = PauseAfter::new(b, nth);
        let finished = {
            let mut f = pin!(mb.read(&mut paused, &s, SKIN));
            matches!(step(f.as_mut()), Poll::Ready(Ok(0x2580)))
        };
        let mut b = paused.into_inner();
        page(&mut b, 0).sample = 0x4321;
        let next = run(&s, mb.read(&mut b, &s, input(Model::Gen4)));
        assert_eq!(next, Ok(0x4321), "nth={nth}");
        assert_eq!(page(&mut b, 0).conversions.last(), Some(&0x2703));
        if finished {
            done = nth;
            break;
        }
    }
    println!("read takes {} transfers", done - 1);
    assert!(done > 8);
}
/// Drop the interrupt service after each transfer. No crossing is lost.
#[test]
fn cancelled_service() {
    let s = sim();
    let mut done = 0;
    for nth in 1..32 {
        let mut b = sdams();
        let mut mb = started(&s, &mut b, Model::Gen4);
        run(&s, mb.arm(&mut b, &s, 5, SKIN, WINDOW)).unwrap();
        run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
        page(&mut b, 0).measure(5, 0x20);
        let mut paused = PauseAfter::new(b, nth);
        let first = {
            let mut f = pin!(mb.take_irq(&mut paused, &s, 0));
            match step(f.as_mut()) {
                Poll::Ready(got) => Some(got.unwrap()),
                Poll::Pending => None,
            }
        };
        let mut b = paused.into_inner();
        let got = first.unwrap_or_else(|| run(&s, mb.take_irq(&mut b, &s, 0)).unwrap());
        assert_eq!((got.irq.low, got.irq.codes[5]), (32, Some(0x20)), "{nth}");
        if first.is_some() {
            done = nth;
            break;
        }
    }
    println!("service takes {} transfers", done - 1);
    assert_eq!(done, 7);
}
#[test]
fn physical_units() {
    let s = sim();
    let mut b = sdams();
    let mut mb = started(&s, &mut b, Model::Gen4);
    // vph_pwr of PMIH010x behind its 1/3 divider.
    let ch = Voltage {
        channel: Channel {
            id: 0x278e,
            ..input(Model::Gen4)
        },
        divider: Divider::new(1, 3).unwrap(),
    };
    page(&mut b, 0).sample = 0x4b43;
    let uv = run(&s, adc::Voltage::microvolts(&mut mb, &mut b, &s, ch));
    assert_eq!(uv, Ok(3_750_063));
    page(&mut b, 0).sample = 0x7fff;
    let mut hot = Thermometer {
        adc: &mut mb,
        channel: SKIN,
        scale: Scale::Gen4.input(),
    };
    // Half of the 16-bit range is the pull-up resistance, 25 °C.
    let mdeg = run(&s, hot.temperature(&mut b, &s)).unwrap();
    assert!((24_990..=25_010).contains(&mdeg), "{mdeg}");
    hot.scale = Scale::Tm7.input();
    let r = run(&s, hot.temperature(&mut b, &s));
    assert_eq!(r, Err(Invalid::Scale.into()));
    hot.scale = Temperature::Die;
    let r = run(&s, hot.temperature(&mut b, &s));
    assert_eq!(r, Err(Invalid::Scale.into()));
    let one = Divider::UNITY;
    let convert = |t: Temperature<'_>, code| t.convert(code, one).unwrap();
    assert_eq!(convert(Temperature::Charger7, 0x4b43), 101_673);
    assert_eq!(convert(Temperature::Charger7, 0), 0);
    assert_eq!(convert(Temperature::DieLite, 0), 160_000);
    assert_eq!(convert(Temperature::DieLite, 0x7fff), -60_000);
    assert_eq!(
        resistance_of(0xffff, 100_000, 0xffff),
        Err(Invalid::Scale.into())
    );
}
#[test]
fn thermal_trips() {
    let s = sim();
    let mut b = sdams();
    let mut mb = started(&s, &mut b, Model::Gen4);
    let trips = |scale| Trips {
        scale,
        cold: Some(10_000),
        hot: Some(45_000),
        interval: 4,
    };
    for scale in [Scale::Tm5, Scale::Tm7, Scale::Tm7Linux] {
        let r = run(&s, mb.arm_thermal(&mut b, &s, 1, SKIN, trips(scale)));
        assert_eq!(r, Err(Invalid::Scale.into()));
    }
    run(&s, mb.arm_thermal(&mut b, &s, 1, SKIN, trips(Scale::Gen4))).unwrap();
    run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
    let w = page(&mut b, 0).watches[1].unwrap();
    assert!(w.low < w.high);
    page(&mut b, 0).measure(1, w.low - 1);
    let got = run(&s, mb.take_irq(&mut b, &s, 0)).unwrap();
    let event = Scale::Gen4.event(&got.irq, 1).unwrap().unwrap();
    assert!(event.hot && !event.cold && event.temperature >= 45_000);
}

fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    for (i, page) in SDAMS.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = sdams();
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(2000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&m, 0), ArbConfig::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut mb = mailbox(Model::Gen4);
            mb.start(&mut arb, &s).await?;
            mb.arm(&mut arb, &s, 9, SKIN, WINDOW).await?;
            mb.read(&mut arb, &s, SKIN).await?;
            s.with_device(|d, _| d.bus.target::<Sdam>(SDAMS[1]).unwrap().measure(1, 1));
            mb.take_irq(&mut arb, &s, 1).await?;
            mb.stop(&mut arb, &s).await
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
    let mut mb = mailbox(Model::Gen4);
    let f = mb.read(&mut b, &NopHal, SKIN);
    hw::testing::assert_send(&f);
    println!("read {}", size_of_val(&f));
    drop(f);
    let f = mb.arm(&mut b, &NopHal, 1, SKIN, WINDOW);
    hw::testing::assert_send(&f);
    println!("arm {}", size_of_val(&f));
    drop(f);
    let f = mb.take_irq(&mut b, &NopHal, 0);
    hw::testing::assert_send(&f);
    println!("service {}", size_of_val(&f));
}

proptest! {
    /// qcom_vadc_map_voltage_temp over adcmap7_die_temp.
    #[test]
    fn die_table(uv in 400_000..900_000i64) {
        let x = [857_300, 820_100, 782_500, 744_600, 706_400, 667_900, 629_300, 590_500,
            551_500, 512_400, 473_100, 433_700i64];
        let y = |i: usize| 160_000 - 20_000 * i64::try_from(i).unwrap();
        let i = x.iter().take_while(|&&p| p > uv).count();
        let want = match i {
            0 => y(0),
            12 => y(11),
            _ => y(i - 1) + (y(i) - y(i - 1)) * (uv - x[i - 1]) / (x[i] - x[i - 1]),
        };
        prop_assert_eq!(i64::from(die(uv as i32)), want);
    }
    /// Thresholds trip exactly at or beyond the requested temperature.
    #[test]
    fn trips_hold(hot in -39_000..125_000i32, linux: bool) {
        let scale = if linux { Scale::Gen4Linux } else { Scale::Gen4 };
        let t = Trips { scale, cold: None, hot: Some(hot), interval: 4 };
        let s = sim();
        let mut b = sdams();
        let mut mb = started(&s, &mut b, Model::Gen4);
        run(&s, mb.arm_thermal(&mut b, &s, 1, SKIN, t)).unwrap();
        run(&s, mb.read(&mut b, &s, SKIN)).unwrap();
        let w = page(&mut b, 0).watches[1].unwrap();
        prop_assert_eq!((w.enables, w.high), (1, 0xffff));
        prop_assert!(scale.temperature(w.low).unwrap() >= hot);
    }
    #[test]
    fn ratio_inverse(ohms in 1_000..4_000_000u32) {
        let code = ratio_code_of(ohms, 100_000, 0xffff).unwrap();
        let back = resistance_of(code, 100_000, 0xffff).unwrap();
        let above = resistance_of(code + 1, 100_000, 0xffff).unwrap();
        prop_assert!(back <= ohms && ohms <= above + 1);
    }
}
