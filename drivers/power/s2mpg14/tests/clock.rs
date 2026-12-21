//! RTC latching, alarms, timers and invalid dates.
use hw::time::s;
use i2c_model::SimI2c;
use proptest::prelude::*;
use rtc::RtcTime;
use s2mpg14::{
    Chip, Controller, Error, Fault, Invalid, Unsupported,
    bank::{PM, RTC},
    calendar::{self, Oscillator, Reset, Retained, Slot},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};
const DATE: RtcTime = RtcTime::new(2024, 2, 29, 23, 59, 59);
#[test]
fn clock_and_alarms() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut p = Controller::new(config(Chip::S2mpg14));
    sim.run(p.start(&mut b, &sim)).unwrap();
    assert_eq!(
        sim.run(p.time(&mut b, &sim)),
        Err(Error::Device(Fault::Time))
    );
    assert_eq!(sim.run(p.init_rtc(&mut b, &sim, Some(DATE))), Ok(true));
    assert_eq!(
        &bank(&mut b.bus, RTC).reg[6..13],
        &[59, 59, 0x57, 16, 29, 2, 24]
    );
    assert_eq!(bank(&mut b.bus, RTC).reg[0x1c], 222);
    sim.advance(s(1));
    assert_eq!(sim.run(p.init_rtc(&mut b, &sim, Some(DATE))), Ok(false));
    let midnight = RtcTime::new(2024, 3, 1, 0, 0, 0);
    assert_eq!(sim.run(p.time(&mut b, &sim)), Ok(midnight));
    let alarm = RtcTime::new(2127, 12, 31, 12, 0, 0);
    bank(&mut b.bus, PM).reg[11] = 2;
    for (slot, fields) in [(Slot::A0, 7), (Slot::A1, 127)] {
        sim.run(p.set_alarm(&mut b, &sim, slot, alarm, fields))
            .unwrap();
        let got = sim.run(p.alarm(&mut b, &sim, slot)).unwrap();
        assert_eq!(got.matches, fields);
        assert_eq!(got.pending, slot == Slot::A1);
        assert_eq!(got.time, alarm);
        assert_eq!(sim.run(p.time(&mut b, &sim)), Ok(midnight));
    }
    let before = b.transfers;
    for t in [
        RtcTime {
            year: 2128,
            ..alarm
        },
        RtcTime::UNIX_EPOCH,
        RtcTime { year: 2100, ..DATE },
    ] {
        assert_eq!(
            sim.run(p.set_time(&mut b, &sim, t)),
            Err(Error::Invalid(Invalid::Time))
        );
    }
    assert_eq!(b.transfers, before);
}
#[test]
fn reset_controls() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut p = Controller::new(config(Chip::S2mpg14));
    sim.run(p.start(&mut b, &sim)).unwrap();
    let cfg = Reset {
        smpl: Some(6),
        wtsr: Some(5),
        cold: Some(2),
        check_jig: true,
    };
    assert_eq!(sim.run(p.reset_timers(&mut b, &sim, cfg)), Ok(false));
    assert_eq!(&bank(&mut b.bus, RTC).reg[2..4], &[0, 0x5b]);
    bank(&mut b.bus, PM).reg[0x0a] = 2;
    assert_eq!(sim.run(p.reset_timers(&mut b, &sim, cfg)), Ok(true));
    assert_eq!(bank(&mut b.bus, RTC).reg[2], 13);
    bank(&mut b.bus, RTC).reg[4] = 0xf8;
    sim.run(p.oscillator(
        &mut b,
        &sim,
        Oscillator {
            bias_up: true,
            cap: 2,
            xin: 5,
            xout: 6,
        },
    ))
    .unwrap();
    assert_eq!(bank(&mut b.bus, RTC).reg[4], 0xfe);
    assert_eq!(bank(&mut b.bus, RTC).reg[27], 0xb8);
    let mut b = SimI2c::new(bus(Chip::S2mpg15));
    let mut p = Controller::new(config(Chip::S2mpg15));
    sim.run(p.start(&mut b, &sim)).unwrap();
    assert_eq!(
        sim.run(p.time(&mut b, &sim)),
        Err(Error::Unsupported(Unsupported::Bank))
    );
    sim.run(p.secondary_watchdog(&mut b, &sim, true)).unwrap();
    assert_eq!(bank(&mut b.bus, PM).reg[0x0b], 0x20);
}
proptest! {
    #[test]
    fn calendar_round_trip(year in 2000..=2127,month in 1u8..=12,day in 1u8..=31,hour in 0u8..24,min in 0u8..60,sec in 0u8..60){
        let t=RtcTime::new(year,month,day,hour,min,sec);
        if t.is_valid(){let bytes=calendar::encode(t).unwrap();prop_assert_eq!(calendar::decode(bytes),Some(t));}
        else{prop_assert!(calendar::encode(t).is_none());}
    }
}

#[test]
fn latch_delays() {
    use hw::time::us;
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = SimI2c::new(bus(Chip::S2mpg14));
    let mut cfg = config(Chip::S2mpg14);
    cfg.timeouts.rtc_clear = us(75);
    cfg.timeouts.rtc_latch = us(1350);
    let mut controller = Controller::new(cfg);
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    let before = sim.now();
    sim.run(controller.set_time(&mut bus, &sim, DATE)).unwrap();
    assert_eq!(sim.run(controller.time(&mut bus, &sim)), Ok(DATE));
    assert_eq!(sim.now().since(before), us(2850));
}

#[test]
fn sparse_and_periodic_alarms() {
    use s2mpg14::irq::main;
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut p = Controller::new(config(Chip::S2mpg14));
    sim.run(p.start(&mut b, &sim)).unwrap();
    sim.run(p.init_rtc(&mut b, &sim, Some(DATE))).unwrap();
    // Alarm A0 checks seconds only, A1 also requires the same
    // weekday. Both fire at midnight after a seven-day jump.
    let midnight = RtcTime::new(2024, 3, 1, 0, 0, 0);
    sim.run(p.set_alarm(&mut b, &sim, Slot::A0, midnight, 1))
        .unwrap();
    sim.run(p.set_alarm(&mut b, &sim, Slot::A1, midnight, 15))
        .unwrap();
    let events = |p: &mut Controller, b: &mut SimI2c| sim.run(p.events(b, &sim)).unwrap().bits;
    let minute = main::RTC1S | main::RTC60S;
    sim.advance(s(1));
    assert_eq!(events(&mut p, &mut b), minute | main::RTCA0 | main::RTCA1);
    sim.advance(s(59));
    assert_eq!(events(&mut p, &mut b), main::RTC1S);
    sim.advance(s(1));
    assert_eq!(events(&mut p, &mut b), minute | main::RTCA0);
    sim.advance(s(7 * 86_400 - 60));
    assert_eq!(events(&mut p, &mut b), minute | main::RTCA0 | main::RTCA1);
    sim.run(p.set_alarm(&mut b, &sim, Slot::A0, midnight, 0))
        .unwrap();
    sim.advance(s(120));
    assert_eq!(events(&mut p, &mut b), minute);
}

#[test]
fn ignored_alarm_or_mask_is_detected() {
    use s2mpg14::{State, bank::TOP, irq::main};
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut cfg = config(Chip::S2mpg14);
    cfg.enabled = main::PWRONF;
    let mut p = Controller::new(cfg);
    sim.run(p.start(&mut b, &sim)).unwrap();
    bank(&mut b.bus, RTC).ignore = Some(0x0d);
    assert_eq!(
        sim.run(p.set_alarm(&mut b, &sim, Slot::A0, DATE, 127)),
        Err(Fault::Readback(0x0d).into())
    );
    sim.run(p.set_alarm(&mut b, &sim, Slot::A0, DATE, 127))
        .unwrap();
    for (client, reg) in [(TOP, 0x0f), (PM, 6)] {
        bank(&mut b.bus, client).ignore = Some(reg);
        assert_eq!(
            sim.run(p.alarm_irq_enable(&mut b, &sim, Slot::A0, true)),
            Err(Fault::Readback(reg).into())
        );
        assert_eq!(p.state(), State::Failed);
        assert_eq!(p.enabled(), main::PWRONF);
        sim.run(p.start(&mut b, &sim)).unwrap();
    }
    sim.run(p.alarm_irq_enable(&mut b, &sim, Slot::A0, true))
        .unwrap();
    assert_eq!(p.enabled(), main::PWRONF | main::RTCA0);
    assert_eq!(
        sim.run(p.alarm(&mut b, &sim, Slot::A0)).unwrap().matches,
        127
    );
}

/// A common UPDATE register commits both alarm slots. Cancelling a
/// transfer after staging A0 must not let an unrelated A1 write commit it.
#[test]
fn cancelled_shadow_is_not_published_by_the_other_slot() {
    use i2c_model::PauseAfter;
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut cfg = config(Chip::S2mpg14);
    cfg.timeouts.rtc_clear = s(0);
    cfg.timeouts.rtc_latch = s(0);
    let mut p = Controller::new(cfg);
    sim.run(p.start(&mut b, &sim)).unwrap();
    sim.run(p.set_alarm(&mut b, &sim, Slot::A0, DATE, 127))
        .unwrap();
    let replacement = RtcTime::from_secs(DATE.to_secs() + 30);
    let other = RtcTime::from_secs(DATE.to_secs() + 60);
    let mut cuts = 0;
    for nth in 1..64 {
        sim.run(p.set_alarm(&mut b, &sim, Slot::A0, DATE, 127))
            .unwrap();
        let mut paused = PauseAfter::new(&mut b, nth);
        let result = hw::exec::step(core::pin::pin!(p.set_alarm(
            &mut paused,
            &sim,
            Slot::A0,
            replacement,
            127
        )));
        if let core::task::Poll::Ready(r) = result {
            r.unwrap();
            break;
        }
        cuts += 1;
        let expected = bank(&mut b.bus, RTC).committed_alarm(Slot::A0);
        sim.run(p.set_alarm(&mut b, &sim, Slot::A1, other, 127))
            .unwrap();
        assert_eq!(
            bank(&mut b.bus, RTC).committed_alarm(Slot::A0),
            expected,
            "cut {nth}"
        );
        sim.run(p.set_alarm(&mut b, &sim, Slot::A0, replacement, 127))
            .unwrap();
        let a1 = sim.run(p.alarm(&mut b, &sim, Slot::A1)).unwrap();
        assert_eq!((a1.time, a1.matches), (other, 127));
    }
    println!("cancelled at {cuts} alarm transfers");
    assert!(cuts >= 16);
}

proptest! {
    #[test]
    fn independent_alarm_enables(mask:u64, enabled:bool) {
        for (slot,bit) in [(Slot::A0,10),(Slot::A1,9)] {
            let mut bytes=mask.to_le_bytes();
            let lane=1<<(bit-8);
            bytes[1]&=!lane;
            if enabled {bytes[1]|=lane;}
            prop_assert_eq!(slot.with_irq(mask,enabled),u64::from_le_bytes(bytes));
        }
    }
}

#[test]
fn retained_retries() {
    use hw::time::ms;
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Chip::S2mpg14));
    let mut p = Controller::new(config(Chip::S2mpg14));
    let bit = Retained::OVERCURRENT;
    assert_eq!(
        sim.run(p.retained(&mut b, &sim)),
        Err(Error::Invalid(Invalid::State))
    );
    sim.run(p.start(&mut b, &sim)).unwrap();
    let r = bank(&mut b.bus, RTC);
    r.reg[0x2d] = 0xef;
    r.ignore = Some(0x2d);
    let start = sim.now();
    assert_eq!(
        sim.run(p.update_retained(&mut b, &sim, bit, bit)),
        Ok(Retained::MASK)
    );
    assert_eq!(sim.now(), start + ms(5));
    assert_eq!(bank(&mut b.bus, RTC).reg[0x2d], 0xff);
    assert_eq!(
        sim.run(p.update_retained(&mut b, &sim, Retained(2), Retained::NONE)),
        Err(Error::Invalid(Invalid::Mask))
    );
    assert_eq!(
        sim.run(p.update_retained(&mut b, &sim, bit, Retained::USB)),
        Err(Error::Invalid(Invalid::Mask))
    );
    bank(&mut b.bus, RTC).locked = Some(0x2d);
    let result = sim
        .run_within(ms(25), p.update_retained(&mut b, &sim, bit, Retained::NONE))
        .unwrap();
    assert!(
        matches!(result,Err(Error::Timeout {waiting_for:s2mpg14::Wait::Retained,timeout}) if timeout.last==Some(17))
    );
    assert_eq!(sim.now(), start + ms(25));
    bank(&mut b.bus, RTC).locked = None;
    assert_eq!(
        sim.run(p.update_retained(&mut b, &sim, Retained::MASK, Retained::NONE)),
        Ok(Retained::NONE)
    );
    assert_eq!(bank(&mut b.bus, RTC).reg[0x2d], 0xee);
    let mut sub = Controller::new(config(Chip::S2mpg15));
    let mut other = SimI2c::new(bus(Chip::S2mpg15));
    sim.run(sub.start(&mut other, &sim)).unwrap();
    assert_eq!(
        sim.run(sub.update_retained(&mut other, &sim, bit, bit)),
        Err(Error::Unsupported(Unsupported::Bank))
    );
}

#[test]
fn retained_interruptions() {
    use core::pin::pin;
    use i2c_model::PauseAfter;
    for cut in 1..=2 {
        let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut b = SimI2c::new(bus(Chip::S2mpg14));
        let mut p = Controller::new(config(Chip::S2mpg14));
        sim.run(p.start(&mut b, &sim)).unwrap();
        let mut adapter = PauseAfter::new(b, cut);
        let bit = Retained::USB;
        assert!(hw::exec::step(pin!(p.update_retained(&mut adapter, &sim, bit, bit))).is_pending());
        let mut b = adapter.into_inner();
        // Firmware and a different owner update their own fields.
        bank(&mut b.bus, RTC).reg[0x2d] = 0x90;
        assert_eq!(
            sim.run(p.update_retained(&mut b, &sim, bit, bit)),
            Ok(Retained::MASK)
        );
        assert_eq!(bank(&mut b.bus, RTC).reg[0x2d], 0x91);
    }
}

proptest! {
    #[test]
    fn retention(old:u8, requested:u8,mask:u8) {
        let sim=Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut b=SimI2c::new(bus(Chip::S2mpg14));
        let mut p=Controller::new(config(Chip::S2mpg14));
        sim.run(p.start(&mut b,&sim)).unwrap();
        bank(&mut b.bus,RTC).reg[0x2d]=old;
        let m=mask & 0x11;
        let v=requested & m;
        let applied=sim.run(p.update_retained(&mut b,&sim,Retained(m),Retained(v))).unwrap();
        let after=(old & !m) | v;
        prop_assert_eq!(bank(&mut b.bus,RTC).reg[0x2d],after);
        prop_assert_eq!(applied,Retained(after & 0x11));
    }
}
