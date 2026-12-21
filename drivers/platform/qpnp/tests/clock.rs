//! RTC and alarm pages on an SPMI arbiter with a real QPNP interrupt latch.
use core::pin::pin;
use hw::{
    exec::step,
    irq::Trigger,
    time::{ms, s},
};
use proptest::prelude::*;
use qcom_spmi::{Config, Controller, Source};
use qcom_spmi_model::{ArbModel, ModelConfig, Qpnp, windows};
use qpnp::{Alarm, Clock, Error, Fault, Invalid};
use qpnp_model::{ALARM, Fault as Event, Page, RTC, bus, clock_pair};
use rtc::RtcTime;
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, PauseAfter};

fn alarm(t: u32, enabled: bool) -> Alarm {
    Alarm {
        time: RtcTime::from_secs(i64::from(t)),
        enabled,
    }
}

#[test]
fn second_boundary_irq_and_rearm() {
    let mut dev = ArbModel::new(ModelConfig::default());
    let (mut page, comparator) = clock_pair();
    page.clock(u32::MAX - 1);
    dev.assign(0, RTC, 0, false);
    dev.assign(1, ALARM, 0, true);
    dev.bus.attach(RTC, page);
    dev.bus.attach(ALARM, Qpnp::wired(comparator));
    let sim = Sim::new(dev, DMA_BASE);
    let mmio = sim.mmio();
    let mut arb = Controller::new(
        windows(&mmio),
        Config {
            channels: 2,
            ..Config::HOLI
        },
    );
    let src = Source {
        page: ALARM,
        bit: 1,
    };
    arb.start(&sim).unwrap();
    let mut c = Clock::new(RTC, ALARM, false);
    sim.run(async {
        arb.enable(&sim, src, Trigger::Rising).await.unwrap();
        let irq = arb.irq_handle(src).unwrap();
        c.start(&mut arb, &sim).await.unwrap();
        c.set_alarm(&mut arb, &sim, alarm(1, false)).await.unwrap();
        sim.advance(ms(1750));
        assert_eq!(
            c.time(&mut arb, &sim).await,
            Ok(alarm(u32::MAX, false).time)
        );
        c.alarm_irq_enable(&mut arb, &sim, true).await.unwrap();
        sim.advance(ms(1249));
        assert_eq!(irq.take_irq(), Ok(None));
        sim.advance(ms(1));
        assert!(sim.irq_asserted());
        let event = irq.take_irq().unwrap().unwrap();
        assert_eq!(event.source(), src);
        assert!(!sim.irq_asserted());
        c.ack(&mut arb, &sim).await.unwrap();
        arb.on_irq(&sim, event).await.unwrap();
        assert_eq!(c.alarm(&mut arb, &sim).await, Ok(alarm(1, false)));
        assert_eq!(irq.take_irq(), Ok(None));
        c.set_alarm(&mut arb, &sim, alarm(2, true)).await.unwrap();
        c.alarm_irq_enable(&mut arb, &sim, false).await.unwrap();
        assert_eq!(c.alarm(&mut arb, &sim).await, Ok(alarm(0, false)));
        sim.advance(s(2));
        assert_eq!(irq.take_irq(), Ok(None));
        c.set_alarm(&mut arb, &sim, alarm(5, true)).await.unwrap();
        sim.advance(s(3));
        let event = irq.take_irq().unwrap().unwrap();
        c.ack(&mut arb, &sim).await.unwrap();
        arb.on_irq(&sim, event).await.unwrap();
        arb.disable(&sim, src).await.unwrap();
        arb.stop(&sim).unwrap();
        assert!(!sim.irq_asserted());
    });
}

#[test]
fn time_update_cancellation() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for enabled in [false, true] {
        let mut completed = false;
        for nth in 1..=32 {
            let mut b = bus();
            let mut rtc = Clock::new(RTC, ALARM, true);
            let a = alarm(600_001, enabled);
            b.target::<Page>(RTC).unwrap().set(0x46, 0x15);
            b.target::<Page>(ALARM).unwrap().set(0x46, 0x21);
            sim.run(rtc.start(&mut b, &sim)).unwrap();
            sim.run(rtc.set_alarm(&mut b, &sim, a)).unwrap();
            let mut paused = PauseAfter::new(b, nth);
            let result = step(pin!(rtc.set_time(
                &mut paused,
                &sim,
                alarm(400_000, false).time
            )));
            if let core::task::Poll::Ready(r) = result {
                r.unwrap();
                completed = true;
                println!("enabled={enabled}, {} time transfer boundaries", nth - 1);
                break;
            }
            let mut b = paused.into_inner();
            if nth > 2 {
                assert!(rtc.needs_time());
                assert_eq!(
                    sim.run(rtc.time(&mut b, &sim)),
                    Err(Error::Invalid(Invalid::TimeUpdate))
                );
                assert_eq!(
                    sim.run(rtc.alarm_irq_enable(&mut b, &sim, false)),
                    Err(Invalid::TimeUpdate.into())
                );
            }
            let current = alarm(501_234, false).time;
            sim.run(rtc.set_time(&mut b, &sim, current)).unwrap();
            assert!(!rtc.needs_time());
            assert_eq!(sim.run(rtc.time(&mut b, &sim)), Ok(current));
            assert_eq!(sim.run(rtc.alarm(&mut b, &sim)), Ok(a));
            assert_eq!(b.target::<Page>(RTC).unwrap().reg(0x46), 0x95);
            assert_eq!(
                b.target::<Page>(ALARM).unwrap().reg(0x46),
                0x21 | (u8::from(enabled) << 7)
            );
        }
        assert!(completed);
    }
}

#[test]
fn ignored_writes_keep_alarm_closed() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut rtc = Clock::new(RTC, ALARM, true);
    sim.run(rtc.start(&mut b, &sim)).unwrap();
    let a = alarm(100, true);
    sim.run(rtc.set_alarm(&mut b, &sim, a)).unwrap();
    b.target::<Page>(ALARM)
        .unwrap()
        .inject(Event::Register(Injection::Ignore(0x46)));
    assert_eq!(
        sim.run(rtc.set_time(&mut b, &sim, a.time)),
        Err(Fault::Clock(ALARM.id()).into())
    );
    assert!(rtc.needs_time());
    assert_eq!(b.target::<Page>(RTC).unwrap().reg(0x46), 0x80);
    sim.run(rtc.set_time(&mut b, &sim, RtcTime::UNIX_EPOCH))
        .unwrap();
    b.target::<Page>(ALARM)
        .unwrap()
        .inject(Event::Register(Injection::Ignore(0x40)));
    assert_eq!(
        sim.run(rtc.set_alarm(&mut b, &sim, alarm(200, true))),
        Err(Fault::Clock(ALARM.id()).into())
    );
    assert_eq!(sim.run(rtc.alarm(&mut b, &sim)), Ok(alarm(100, false)));
}

proptest! {
    #[test]
    fn counter_and_alarm(base:u32, delay in 1u32..=u32::MAX){
        let sim=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut b=bus();
        let mut rtc=Clock::new(RTC,ALARM,true);
        sim.run(rtc.start(&mut b,&sim)).unwrap();
        sim.run(rtc.set_time(&mut b,&sim,alarm(base,false).time)).unwrap();
        let at=base.wrapping_add(delay);
        sim.run(rtc.set_alarm(&mut b,&sim,alarm(at,true))).unwrap();
        sim.advance(s(u64::from(delay)-1));
        b.tick(sim.now());
        prop_assert_eq!(b.pending(ALARM),0);
        sim.advance(s(1));
        b.tick(sim.now());
        prop_assert_eq!(b.pending(ALARM),2);
        prop_assert_eq!(sim.run(rtc.time(&mut b,&sim)),Ok(alarm(at,false).time));
        sim.run(rtc.ack(&mut b,&sim)).unwrap();
        prop_assert_eq!(b.pending(ALARM),0);
    }
}
