//! Detector routing and simultaneous events on the PMIC INTB pin.

use i2c_model::SimI2c;
use max77779::{
    Charger, Controller, Error, Fault, Invalid, Source,
    droop::{Cause, Count, Limit, current, priority, voltage},
    vimon::Pair,
};
use max77779_model::{ByteBank, Bytes, CHG, DETECTORS, ModelConfig, PMIC};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn setup() -> (Sim<FlatRegs>, Charger, SimI2c) {
    (
        Sim::new(FlatRegs::new(4), DMA_BASE),
        Charger::new(CHG),
        SimI2c::new(ModelConfig::default().bus()),
    )
}
fn charger(b: &mut SimI2c) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(CHG).unwrap().device
}
fn main_bank(b: &mut SimI2c) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(PMIC.addr).unwrap().device
}

#[test]
fn detectors() {
    let (s, mut ch, mut b) = setup();
    for v in &mut charger(&mut b).reg[0xce..=0xd9] {
        *v = 0xff;
    }
    s.run(ch.detectors(&mut b, &s, DETECTORS)).unwrap();
    assert_eq!(
        &charger(&mut b).reg[0xce..=0xd9],
        &[
            0xd8, 0xef, 0xe3, 0x7c, 0xec, 0xa4, 0xe6, 0xb2, 0xf0, 0xe6, 0xa4, 0x75
        ]
    );
    let l = Limit {
        base_ma: 3700,
        ma: 4100,
        open: 8,
    };
    s.run(ch.droop_limits(&mut b, &s, [l; 2])).unwrap();
    assert_eq!(
        &charger(&mut b).reg[0xd2..=0xd9],
        &[0xe2, 0xa4, 0xe6, 0xb8, 0xe2, 0xe6, 0xa4, 0x78]
    );
    assert_eq!(charger(&mut b).reg[0xc2] & 0x0c, 0);
}
#[test]
fn reject_before_programming_and_lock_on_mismatch() {
    let (s, mut ch, mut b) = setup();
    let mut d = DETECTORS;
    d.current[1].interrupt.detect = 32;
    assert_eq!(
        s.run(ch.detectors(&mut b, &s, d)),
        Err(Error::Invalid(Invalid::Droop))
    );
    assert_eq!(charger(&mut b).writes.len(), 0);
    charger(&mut b).ignore_next(0xd9);
    assert_eq!(
        s.run(ch.detectors(&mut b, &s, DETECTORS)),
        Err(Error::Device(Fault::Mismatch(0xd9)))
    );
    assert_eq!(charger(&mut b).reg[0xc2] & 0x0c, 0);
}
#[test]
fn counters() {
    let (s, _, mut b) = setup();
    let mut p = Controller::new(PMIC);
    let enabled = Source::Droop.bit();
    assert_eq!(
        s.run(p.droop_pending(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(p.start(&mut b, &s)).unwrap();
    s.run(p.unmask(&mut b, &s, enabled)).unwrap();
    main_bank(&mut b).reg[0x30] = 0xf8;
    assert_eq!(
        s.run(p.counters(&mut b, &s, Some(4), [1; 4])),
        Err(Error::Invalid(Invalid::Droop))
    );
    s.run(p.counters(&mut b, &s, Some(2), [1, 2, 3, 4]))
        .unwrap();
    assert_eq!(main_bank(&mut b).reg[0x30], 0xfd);
    for n in 0..4 {
        main_bank(&mut b).droop([true, n >= 1, n >= 2, n >= 3]);
    }
    assert!(!b.bus.irq_asserted(PMIC.addr));
    s.run(p.droop_unmask(&mut b, &s, 0xff)).unwrap();
    assert!(b.bus.irq_asserted(PMIC.addr));
    let pending = s.run(p.droop_pending(&mut b, &s)).unwrap();
    assert_eq!(pending, 0xf3);
    assert_eq!(priority(pending), Some(Cause::Uvlo2));
    for (cause, count) in [
        (Cause::Uvlo2, 1),
        (Cause::Oilo1, 4),
        (Cause::Oilo2, 3),
        (Cause::Uvlo1, 2),
    ] {
        assert_eq!(s.run(p.event_count(&mut b, &s, cause)).unwrap(), count);
        assert_eq!(s.run(p.event_count(&mut b, &s, cause)).unwrap(), 0);
    }
    s.run(p.droop_ack(&mut b, &s, pending & Cause::Uvlo2.group()))
        .unwrap();
    s.run(p.ack(&mut b, &s, enabled)).unwrap();
    assert_eq!(s.run(p.pending(&mut b, &s)).unwrap(), enabled);
    assert_eq!(s.run(p.droop_pending(&mut b, &s)).unwrap(), 0x83);
    s.run(p.droop_ack(&mut b, &s, 0x83)).unwrap();
    s.run(p.ack(&mut b, &s, enabled)).unwrap();
    assert!(!b.bus.irq_asserted(PMIC.addr));
    s.run(p.counters(&mut b, &s, None, [0; 4])).unwrap();
    main_bank(&mut b).droop([true; 4]);
    assert_eq!(s.run(p.event_count(&mut b, &s, Cause::Uvlo1)).unwrap(), 0);
}
proptest! {
    #[test]
    fn conversions(v in any::<u16>(),base in any::<u16>(),i in any::<i16>()){
        if let Some(code)=voltage(v){prop_assert_eq!(v,2600+50*u16::from(code));}
        if let Some(code)=current(base,v){prop_assert_eq!(v,base+200*u16::from(code));}
        let sample=Pair{voltage:v,current:i};
        prop_assert_eq!(i64::from(sample.ma()),i64::from(i)*781_250/1_000_000);
        prop_assert_eq!(u64::from(sample.uv()),u64::from(v)*78_122/1_000);
    }
}

const CAUSES: [Cause; 4] = [Cause::Oilo1, Cause::Oilo2, Cause::Uvlo1, Cause::Uvlo2];

#[test]
fn interrupted_snapshot() {
    use core::pin::pin;
    use hw::exec::step;
    use i2c_model::PauseAfter;

    for cut in 1..=9 {
        let (s, _, mut b) = setup();
        let mut p = Controller::new(PMIC);
        s.run(p.start(&mut b, &s)).unwrap();
        s.run(p.unmask(&mut b, &s, Source::Droop.bit())).unwrap();
        s.run(p.counters(&mut b, &s, Some(2), [1; 4])).unwrap();
        s.run(p.droop_unmask(&mut b, &s, u8::MAX)).unwrap();
        main_bank(&mut b).droop([true; 4]);
        let mut bus = PauseAfter::new(b, cut);
        assert!(
            step(pin!(p.take_droop(&mut bus, &s))).is_pending(),
            "cut {cut}"
        );
        let mut b = bus.into_inner();
        assert_eq!(p.held_droop(), if cut >= 4 { 0xff } else { 0 });
        if cut >= 4 {
            // Latch the same cause again after the write. Replaying it
            // would eat the new trip.
            main_bank(&mut b).droop([true, false, false, false]);
            assert_eq!(
                s.run(p.droop_ack(&mut b, &s, 0xff)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(
                s.run(p.droop_unmask(&mut b, &s, 0)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(
                s.run(p.event_count(&mut b, &s, Cause::Uvlo1)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(
                s.run(p.counters(&mut b, &s, None, [0; 4])),
                Err(Error::Invalid(Invalid::State))
            );
        }
        let batch = s.run(p.take_droop(&mut b, &s)).unwrap();
        assert_eq!(p.held_droop(), 0);
        assert_eq!(batch.latched, 0xff);
        // Before the first counter read the total goes from one to two.
        // Only a zero-to-one transition trips the programmed threshold.
        assert_eq!(
            batch.pending,
            match cut {
                1..=3 => 0,
                4 => 0x20,
                _ => 0x22,
            }
        );
        for (i, cause) in CAUSES.into_iter().enumerate() {
            let count = if cut == 5 + i {
                Count::Uncertain
            } else if cut == 4 && i == 0 {
                Count::Value(2)
            } else {
                Count::Value(1)
            };
            assert_eq!(batch.count(cause), count, "cut {cut} on {cause:?}");
        }
        s.run(p.ack(&mut b, &s, Source::Droop.bit())).unwrap();
        assert_eq!(b.bus.irq_asserted(PMIC.addr), cut >= 4);
        let next = s.run(p.take_droop(&mut b, &s)).unwrap();
        assert_eq!(next.latched, batch.pending);
        if cut >= 4 {
            assert_eq!(next.count(Cause::Oilo1), Count::Value(u8::from(cut != 4)));
        }
        assert_eq!(next.pending, 0);
        s.run(p.ack(&mut b, &s, Source::Droop.bit())).unwrap();
        assert!(!b.bus.irq_asserted(PMIC.addr));
    }
}

#[test]
fn lost_write() {
    for reg in 0x30..=0x34 {
        let (s, _, mut b) = setup();
        let mut p = Controller::new(PMIC);
        s.run(p.start(&mut b, &s)).unwrap();
        let target = main_bank(&mut b);
        target.reg[0x30] = 0xf9;
        target.reg[0x31..=0x34].fill(0);
        target.ignore_next(reg);
        assert_eq!(
            s.run(p.counters(&mut b, &s, Some(2), [4; 4])),
            Err(Error::Device(Fault::Mismatch(reg)))
        );
        if reg == 0x30 {
            assert_eq!(&main_bank(&mut b).reg[0x31..=0x34], &[0; 4]);
        } else {
            assert_eq!(main_bank(&mut b).reg[0x30] & 1, 0);
        }
        s.run(p.counters(&mut b, &s, Some(2), [4; 4])).unwrap();
        assert_eq!(main_bank(&mut b).reg[0x30], 0xfd);
        s.run(p.droop_unmask(&mut b, &s, 0xb0)).unwrap();
        main_bank(&mut b).droop([true; 4]);
        main_bank(&mut b).ignore_next(0x23);
        let batch = s.run(p.take_droop(&mut b, &s)).unwrap();
        assert_eq!((batch.latched, batch.pending), (0xb0, 0xb0));
        let retry = s.run(p.take_droop(&mut b, &s)).unwrap();
        assert_eq!((retry.latched, retry.pending), (0xb0, 0));
        assert_eq!(s.run(p.droop_pending(&mut b, &s)).unwrap(), 0x40);
    }
}

proptest! {
    #[test]
    fn snapshot(raw: u8, mask: u8, counting: bool, counts: [u8;4]) {
        let (s, _, mut b) = setup();
        let mut p = Controller::new(PMIC);
        s.run(p.start(&mut b,&s)).unwrap();
        let target = main_bank(&mut b);
        target.reg[0x30]=u8::from(counting);
        target.reg[0x27]=mask;
        target.reg[0x23]=raw;
        target.reg[0x35..=0x38].copy_from_slice(&counts);
        let batch = s.run(p.take_droop(&mut b,&s)).unwrap();
        let selected = raw & !mask;
        prop_assert_eq!(batch.latched,selected);
        prop_assert_eq!(batch.pending,0);
        prop_assert_eq!(main_bank(&mut b).reg[0x23],raw & mask);
        for (i, (cause, high)) in CAUSES.into_iter().zip([0x20,0x10,0x80,0x40]).enumerate(){
            let event = selected & high != 0;
            let threshold = selected & (high>>4) != 0;
            prop_assert_eq!(batch.comparators() & high != 0, event || threshold);
            let read = counting && event || threshold;
            prop_assert_eq!(batch.count(cause), if read { Count::Value(counts[i]) } else { Count::Idle });
            prop_assert_eq!(main_bank(&mut b).reg[0x35+i],if read {0} else {counts[i]});
        }
    }
}
