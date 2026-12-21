//! Sample-ready W1C, paged RAM and retry at every I²C completion.
use core::pin::pin;
use hw::{exec::step, testing::assert_send};
use i2c_model::{Indexed, PauseAfter, SimI2c};
use max77779::{
    Controller, Error, Fault, Invalid, Source,
    vimon::{Monitor, Pair, State},
};
use max77779_model::{ModelConfig, Monitor as Device, PMIC, VI, intb};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn setup() -> (Sim<FlatRegs>, SimI2c, Monitor) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(ModelConfig::default().bus()),
        Monitor::new(VI),
    )
}
fn target(bus: &mut SimI2c) -> &mut Device {
    &mut bus.bus.target_mut::<Indexed<Device, 2>>(VI).unwrap().device
}

#[test]
fn trigger_irq_and_current() {
    let (s, mut b, mut m) = setup();
    let mut parent = Controller::new(PMIC);
    let line = Source::Monitor.bit();
    s.run(parent.start(&mut b, &s)).unwrap();
    s.run(parent.unmask(&mut b, &s, line)).unwrap();
    s.run(m.start(&mut b, &s, 0x82, 2)).unwrap();
    assert!(!target(&mut b).fire(2));
    assert!(!s.run(m.ready(&mut b, &s)).unwrap());
    assert!(matches!(
        s.run(m.capture(&mut b, &s, &mut [0; 8])),
        Err(Error::Invalid(Invalid::State))
    ));
    assert!(!intb(&mut b.bus));
    let device = target(&mut b);
    device.first = 495;
    device.words[495] = 50_000;
    device.words[0] = (-13_000i16).cast_unsigned();
    device.words[1] = 45_000;
    device.words[2] = 6_400;
    assert!(device.fire(1));
    assert!(!device.fire(7));
    assert!(intb(&mut b.bus));
    assert!(s.run(m.ready(&mut b, &s)).unwrap());
    assert_eq!(s.run(parent.pending(&mut b, &s)).unwrap(), line);
    let mut bytes = [0xff; 8];
    let c = s.run(m.capture(&mut b, &s, &mut bytes)).unwrap();
    assert_eq!(c.reason, 1);
    assert_eq!(
        c.samples().next().unwrap(),
        Pair {
            voltage: 50_000,
            current: -13_000
        }
    );
    assert!(c.exceeds(4999));
    assert!(!c.exceeds(5000));
    assert_eq!(m.state(), State::Held);
    assert!(!target(&mut b).latched());
    assert!(!b.bus.irq_asserted(VI));
    s.run(parent.ack(&mut b, &s, line)).unwrap();
    assert!(!intb(&mut b.bus));
    s.run(m.arm(&mut b, &s)).unwrap();
    assert!(!intb(&mut b.bus));
    assert!(target(&mut b).fire(7));
    assert!(intb(&mut b.bus));
    assert_eq!(s.run(m.capture(&mut b, &s, &mut bytes)).unwrap().reason, 7);
    s.run(m.stop(&mut b, &s)).unwrap();
    assert!(!target(&mut b).fire(7));
}

#[test]
fn trigger_retry() {
    for immediate in [false, true] {
        let mask = if immediate { 1 } else { 2 };
        for cut in 1..=if immediate { 14 } else { 13 } {
            let (s, b, mut m) = setup();
            let mut bus = PauseAfter::new(b, cut);
            assert!(
                step(pin!(m.start(&mut bus, &s, mask, 2))).is_pending(),
                "cut {cut}"
            );
            let mut b = bus.into_inner();
            if m.state() == State::Arming {
                // Finish an asynchronous acquisition while the worker
                // is absent, including between CTRL and MASK.
                if !immediate && cut % 2 == 0 {
                    assert!(target(&mut b).fire(1));
                }
                s.run(m.arm(&mut b, &s)).unwrap();
            } else {
                s.run(m.start(&mut b, &s, mask, 2)).unwrap();
            }
            assert_eq!(m.state(), State::Running);
            assert_eq!(target(&mut b).starts, 1, "cut {cut}");
            if !target(&mut b).latched() {
                assert!(target(&mut b).fire(1));
            }
            assert!(b.bus.irq_asserted(VI));
            assert_eq!(
                s.run(m.capture(&mut b, &s, &mut [0; 8])).unwrap().reason,
                u8::from(!immediate)
            );
        }
    }
}

#[test]
fn interrupted_drain() {
    for cut in 1..=17 {
        let (s, mut b, mut m) = setup();
        target(&mut b).first = 383;
        s.run(m.start(&mut b, &s, 1, 64)).unwrap();
        let mut bus = PauseAfter::new(b, cut);
        let mut bytes = [0; 256];
        assert!(
            step(pin!(m.capture(&mut bus, &s, &mut bytes))).is_pending(),
            "cut {cut}"
        );
        let mut b = bus.into_inner();
        assert_eq!(target(&mut b).latched(), cut < 5, "cut {cut}");
        assert_eq!(
            m.state(),
            if cut < 4 {
                State::Running
            } else {
                State::Reading
            }
        );
        assert!(s.run(m.ready(&mut b, &s)).unwrap());
        bytes.fill(0xff);
        let c = s.run(m.capture(&mut b, &s, &mut bytes)).unwrap();
        assert_eq!(c.samples().len(), 64);
        for (i, p) in c.samples().enumerate() {
            assert_eq!(usize::from(p.voltage), (383 + i * 2) % 496);
            assert_eq!(usize::try_from(p.current).unwrap(), (384 + i * 2) % 496);
        }
        assert_eq!(target(&mut b).starts, 1);
        assert!(!target(&mut b).latched());
        assert!(!s.run(m.ready(&mut b, &s)).unwrap());
        s.run(m.arm(&mut b, &s)).unwrap();
        assert_eq!(target(&mut b).starts, 2);
    }
}

#[test]
fn lost_write() {
    for r in [0, 1, 0x70] {
        let (s, mut b, mut m) = setup();
        target(&mut b).first = 384;
        s.run(m.start(&mut b, &s, 1, 1)).unwrap();
        target(&mut b).ignore_next(r);
        let mut out = [0; 4];
        assert!(
            matches!(s.run(m.capture(&mut b,&s,&mut out)),Err(Error::Device(Fault::Mismatch(reg))) if reg==r)
        );
        assert!(s.run(m.ready(&mut b, &s)).unwrap());
        let c = s.run(m.capture(&mut b, &s, &mut out)).unwrap();
        assert_eq!(c.samples().next().unwrap().voltage, 384);
    }
    for r in [0x60, 0x62, 0x10] {
        let (s, mut b, mut m) = setup();
        // The stop path writes zero to CTRL first.
        if r == 0x10 {
            s.run(m.start(&mut b, &s, 1, 1)).unwrap();
            s.run(m.capture(&mut b, &s, &mut [0; 4])).unwrap();
            target(&mut b).ignore_next(r);
            assert_eq!(
                s.run(m.arm(&mut b, &s)),
                Err(Error::Device(Fault::Mismatch(r)))
            );
            s.run(m.arm(&mut b, &s)).unwrap();
        } else {
            target(&mut b).ignore_next(r);
            assert_eq!(
                s.run(m.start(&mut b, &s, 1, 1)),
                Err(Error::Device(Fault::Mismatch(r)))
            );
            s.run(m.start(&mut b, &s, 1, 1)).unwrap();
        }
        assert!(b.bus.irq_asserted(VI));
    }
}

proptest! {
    #[test]
    fn pages(first in 0u16..496, count in 1u8..=64, reason in 0u8..=12) {
        let (s,mut b,mut m)=setup();
        target(&mut b).first=first;
        s.run(m.start(&mut b,&s,1<<reason,count)).unwrap();
        if reason != 0 {prop_assert!(target(&mut b).fire(reason));}
        let mut data=[0xff;260];
        let c=s.run(m.capture(&mut b,&s,&mut data)).unwrap();
        prop_assert_eq!(c.reason,reason);
        prop_assert_eq!(c.samples().len(),usize::from(count));
        for (i,p) in c.samples().enumerate(){
            prop_assert_eq!(usize::from(p.voltage),(usize::from(first)+2*i)%496);
            prop_assert_eq!(usize::try_from(p.current).unwrap(),(usize::from(first)+2*i+1)%496);
        }
        prop_assert!(data[usize::from(count)*4..].iter().all(|&v|v==0xff));
    }
}

#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut m = Monitor::new(VI);
    macro_rules! measure {
        ($f:expr,$name:literal) => {{
            let f = $f;
            assert_send(&f);
            println!("monitor {} {}", $name, size_of_val(&f));
        }};
    }
    let mut out = [0; 256];
    measure!(m.start(&mut b, &h, 2, 64), "start");
    measure!(m.capture(&mut b, &h, &mut out), "capture");
    measure!(m.arm(&mut b, &h), "arm");
    measure!(m.stop(&mut b, &h), "stop");
}
