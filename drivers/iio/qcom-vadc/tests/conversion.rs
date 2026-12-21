//! Transfer setup, scaling, conversions and comparator handling.
use hw::time::ms;
use proptest::prelude::*;
use qcom_vadc::{
    Controller, Error, Fault,
    Generation::{self, Adc5, Adc7},
    Invalid, Monitor, Revision, State, Timers, Wait, Window,
    scale::{self, Current, Curve, Divider, Temperature},
    wire,
};
use qcom_vadc_model::{Fault as Inject, Page, WINDOW, bus, channel, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
fn page(b: &mut TargetBus, g: Generation, tm: bool) -> &mut Page {
    b.target(config(g, tm).page).unwrap()
}
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
#[test]
fn request() {
    let s = sim();
    let mut b = bus();
    for kind in [Adc5, Adc7] {
        let mut a = Controller::new(config(kind, false));
        let req = channel(kind);
        assert_eq!(
            s.run(a.read(&mut b, &s, req)),
            Err(Error::Invalid(Invalid::State))
        );
        let r = &mut page(&mut b, kind, false).regs;
        r[0x40] = 0xb0;
        r[0x42] = 3;
        r[0x45] = 0xa0;
        assert_eq!(
            s.run(a.start(&mut b, &s)).unwrap(),
            Revision { major: 5, minor: 3 }
        );
        assert_eq!(s.run(a.read(&mut b, &s, req)), Ok(0x3872));
        let r = &page(&mut b, kind, false).regs;
        match kind {
            Adc5 => assert_eq!(&r[0x42..0x47], &[0x2b, 0, 0x84, 0xa2, 0x80]),
            Adc7 => {
                assert_eq!(&r[0x42..0x47], &[0x27, 0x83, 0x44, 0xa2, 0]);
                assert_eq!(r[0x40], 0xb2);
            }
        }
        assert_eq!(a.state(), State::Ready);
        a.stop(&s);
        assert_eq!(a.state(), State::Stopped);
    }
}
#[test]
fn field_errors() {
    let rev = Revision { major: 5, minor: 2 };
    assert_eq!(wire::settle(800, Adc5, rev), Some(8));
    assert_eq!(wire::settle(800, Adc7, rev), None);
    assert_eq!(wire::settle(128_000, Adc7, rev), Some(15));
    let mut c = channel(Adc5);
    c.id = 256;
    assert_eq!(c.fields(Adc5, rev), Err(Error::Invalid(Invalid::Channel)));
    c.id = 1;
    c.sampling.average = 3;
    assert_eq!(c.fields(Adc5, rev), Err(Error::Invalid(Invalid::Rate)));
    assert!(
        Window {
            low: Some(6),
            high: Some(6),
            interval: 0
        }
        .encode()
        .is_err()
    );
}
#[test]
fn recovery() {
    let s = sim();
    let mut b = bus();
    for kind in [Adc5, Adc7] {
        let mut a = Controller::new(config(kind, false));
        for f in [Inject::Stall, Inject::Conversion, Inject::Invalid] {
            s.run(a.start(&mut b, &s)).unwrap();
            page(&mut b, kind, false).inject(Some(f));
            let err = s
                .run_within(ms(600), a.read(&mut b, &s, channel(kind)))
                .unwrap()
                .unwrap_err();
            match f {
                Inject::Stall => assert!(matches!(
                    err,
                    Error::Timeout {
                        waiting_for: Wait::Conversion,
                        ..
                    }
                )),
                Inject::Conversion => assert_eq!(err, Error::Device(Fault::Conversion(0x81))),
                Inject::Invalid => assert_eq!(err, Error::Device(Fault::Data)),
                Inject::Data | Inject::Write(_) | Inject::Ignore(_) => unreachable!(),
            }
            assert_eq!(a.state(), State::Failed);
        }
        page(&mut b, kind, false).inject(None);
        s.run(a.start(&mut b, &s)).unwrap();
        page(&mut b, kind, false).input(0x4321);
        assert_eq!(s.run(a.read(&mut b, &s, channel(kind))), Ok(0x4321));
        page(&mut b, kind, false).vanish();
        assert_eq!(s.run(a.read(&mut b, &s, channel(kind))), Err(Error::Gone));
    }
}
#[test]
fn scaling() {
    let unity = Divider::UNITY;
    assert_eq!(unity.voltage(0x70e4), Ok(1_875_000));
    assert_eq!(unity.voltage(0xffff), Ok(0));
    assert_eq!(Divider::new(1, 16).unwrap().voltage(0x3872), Ok(15_000_000));
    assert_eq!(unity.current(0x8001, Current::Battery), Ok(-10_000_000));
    assert_eq!(unity.current(0xffff, Current::Raw), Ok(-1));
    assert_eq!(Temperature::Die5.convert(0x3872, unity), Ok(195_600));
    assert_eq!(Temperature::Charger.convert(0x3872, unity), Ok(143_125));
    assert_eq!(scale::die7(551_500), 0);
    assert_eq!(scale::die7(i32::MAX), 160_000);
    assert_eq!(scale::die7(i32::MIN), -60_000);
    assert_eq!(scale::resistance(8192, 100_000), Ok(100_000));
    assert_eq!(scale::ratio_code(100_000, 100_000), Ok(8192));
    assert!(scale::resistance(16384, 100_000).is_err());
    assert!(Divider::new(1, u32::MAX).unwrap().voltage(0x7fff).is_err());
    assert!(Divider::new(u32::MAX, 1).unwrap().code(u32::MAX).is_err());
}
#[test]
fn thermistor() {
    let curve = Curve::new(&[(200_000, -25_000), (100_000, 25_000), (20_000, 65_000)]).unwrap();
    assert_eq!(curve.temperature(150_000), 0);
    assert_eq!(curve.threshold(45_000), Ok(60_000));
    assert!(curve.threshold(80_000).is_err());
    assert_eq!(
        Temperature::Ratio(curve, 100_000).convert(8192, Divider::UNITY),
        Ok(25_000)
    );
    assert!(Curve::new(&[(10, 0), (10, 1)]).is_err());
    assert!(Curve::new(&[(10, 0), (9, -1)]).is_err());
    let extreme = Curve::new(&[(u32::MAX, i32::MIN), (0, i32::MAX)]).unwrap();
    assert_eq!(extreme.temperature(0), i32::MAX);
    assert_eq!(extreme.threshold(i32::MAX), Ok(0));
}
#[test]
fn comparators() {
    let s = sim();
    let mut b = bus();
    for kind in [Adc5, Adc7] {
        let mut tm = Monitor::new(config(kind, true));
        let timers = (kind == Adc5).then_some(Timers::LINUX);
        s.run(tm.start(&mut b, &s, timers)).unwrap();
        for slot in [2, 6] {
            s.run(tm.arm(&mut b, &s, slot, channel(kind), WINDOW))
                .unwrap();
        }
        assert!(s.run(tm.arm(&mut b, &s, 8, channel(kind), WINDOW)).is_err());
        let device = page(&mut b, kind, true);
        device.regs[10] = 1;
        device.sample(2, 1000);
        device.sample(6, 3200);
        let fired = s.run(tm.take_irq(&mut b, &s)).unwrap();
        assert_eq!((fired.low, fired.high), (4, 64));
        assert_eq!(fired.codes[2], Some(1000));
        assert_eq!(fired.codes[6], Some(3200));
        assert_eq!(page(&mut b, kind, true).regs[10], 1);
        assert_eq!(
            s.run(tm.take_irq(&mut b, &s)).unwrap(),
            qcom_vadc::Irq::default()
        );
        if kind == Adc5 {
            assert_eq!(page(&mut b, kind, true).slots[2][4], 0x82);
            assert_eq!(page(&mut b, kind, true).slots[6][4], 0x81);
        }
        s.run(tm.stop(&mut b, &s)).unwrap();
        assert_eq!(page(&mut b, kind, true).slots[2][4], 0);
    }
}
#[test]
fn hold_cleanup() {
    let s = sim();
    let mut b = bus();
    let mut tm = Monitor::new(config(Adc7, true));
    s.run(tm.start(&mut b, &s, None)).unwrap();
    page(&mut b, Adc7, true).inject(Some(Inject::Stall));
    let e = s
        .run_within(ms(1), tm.arm(&mut b, &s, 1, channel(Adc7), WINDOW))
        .unwrap();
    assert!(matches!(
        e,
        Err(Error::Timeout {
            waiting_for: Wait::Handshake,
            ..
        })
    ));
    page(&mut b, Adc7, true).inject(None);
    s.run(tm.disable(&mut b, &s, 1)).unwrap();
    s.run(tm.arm(&mut b, &s, 1, channel(Adc7), WINDOW)).unwrap();
    let device = page(&mut b, Adc7, true);
    device.sample(1, 1100);
    device.inject(Some(Inject::Data));
    assert!(s.run(tm.take_irq(&mut b, &s)).is_err());
    assert_eq!(page(&mut b, Adc7, true).regs[0x48], 0);
    assert_eq!(s.run(tm.take_irq(&mut b, &s)).unwrap().low, 2);
}
proptest! {
    #[test]
    fn ratio(code in 1..0x4000u16,raw in any::<u16>(),mul in 1..=20u32){
        let ohms=scale::resistance(code,100_000).unwrap();
        let back=scale::ratio_code(ohms,100_000).unwrap();
        prop_assert!(back<=code&&code-back<=1);
        let divider=Divider::new(1,mul).unwrap();
        let uv=divider.voltage(raw).unwrap();
        if raw<=0x7fff{
            let adc=divider.code(uv.cast_unsigned()).unwrap();
            prop_assert!(adc<=raw&&raw-adc<=1);
        }else{prop_assert_eq!(uv,0);}
    }
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let hal = hw::NopHal::new();
    let mut c = Controller::new(config(Adc7, false));
    let mut tm = Monitor::new(config(Adc7, true));
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.read(&mut b, &hal, channel(Adc7));
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = tm.arm(&mut b, &hal, 0, channel(Adc7), WINDOW);
        hw::testing::assert_send(&f);
        println!("arm {}", size_of_val(&f));
    }
    {
        let f = tm.take_irq(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
}

proptest! {
#[test]
fn pump(code in any::<u16>(),num in 1u32..=16,den in 1u32..=16){
let raw=if code>32767{0}else{code};
let uv=1_875_000*i64::from(raw)/0x70e4;
let ratio=Divider::new(num,den).unwrap();
let from_linux=uv*i64::from(den)*100/(340*i64::from(num))-268_235;
prop_assert_eq!(Temperature::Smb1398.convert(code,ratio),Ok(i32::try_from(from_linux).unwrap()));
let voltage=uv*i64::from(den)/i64::from(num);
let pm7=((25_000*voltage-24_885_000_000)*10_000/894_000_000+25_000).max(0);
prop_assert_eq!(Temperature::Smb7.convert(code,ratio),Ok(i32::try_from(pm7).unwrap()));
}
}
#[test]
fn pump_extremes() {
    assert_eq!(
        Temperature::Smb1398.convert(0x70e4, Divider::UNITY),
        Ok(283_235)
    );
    assert_eq!(
        Temperature::Smb1398.convert(0xffff, Divider::UNITY),
        Ok(-268_235)
    );
    assert_eq!(
        Temperature::Smb1398.convert(0x7fff, Divider::new(1, u32::MAX).unwrap()),
        Err(Invalid::Scale.into())
    );
}

#[test]
fn resistor_ladder() {
    use scale::Ladder;
    let bands = [(0, 200), (800, 950), (950, 1250)];
    let ids = Ladder::new(&bands).unwrap();
    for bad in [&[][..], &[(50, 25)], &[(0, 10), (9, 50)]] {
        assert!(Ladder::new(bad).is_err());
    }
    assert_eq!(ids.select(200_999), Some(0));
    assert_eq!(ids.select(201_000), None);
    assert_eq!(ids.select(950_999), Some(1));
    assert_eq!(ids.select(951_000), Some(2));
    assert_eq!(ids.select(u32::MAX), None);
    let h = sim();
    let mut b = bus();
    for kind in [Adc5, Adc7] {
        let mut a = Controller::new(config(kind, false));
        h.run(a.start(&mut b, &h)).unwrap();
        let raw = h.run(a.read(&mut b, &h, channel(kind))).unwrap();
        assert_eq!(ids.decode(raw, Divider::UNITY), Ok(Some(1)));
        assert_eq!(ids.decode(raw, Divider::new(1, 2).unwrap()), Ok(None));
        a.stop(&h);
    }
}

proptest! {
    #[test]
    fn ladder_matches_first(intervals in prop::collection::vec((0..100u32,0..200u32),1..64), uv in 0..3_000_000u32) {
        let mut high = 0;
        let bands: Vec<_> = intervals.into_iter().map(|(gap, width)|{
            let low = high + gap;
            high = low + width;
            (low,high)
        }).collect();
        let ladder=scale::Ladder::new(&bands).unwrap();
        let expected=bands.iter().position(|&(a,b)| (a*1000..(b+1)*1000).contains(&uv));
        prop_assert_eq!(ladder.select(uv),expected);
    }
}
