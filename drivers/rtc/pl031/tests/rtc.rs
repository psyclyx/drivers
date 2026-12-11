//! The RTC against the model: attach reads only, probe starts the counter
//! the way `pl031_probe` does, time round-trips, the alarm fires at the
//! right virtual second and the handler acknowledges it, the ST v2 date
//! word and year registers, the weekday reset fix.

mod common;

use common::*;
use hw::Mmio;
use pl031::quirks::Variant;
use pl031::regs::{self, Cr, Irq};
use pl031::wire::stv2::Stv2Time;
use pl031::{Config, Error, Invalid, RtcTime, Unsupported};
use pl031_model::ModelConfig;
use sim::{Access, Width};

#[test]
fn attach_reads_only_and_identifies() {
    let (sim, rtc) = world(Variant::Arm);
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "Controller::new wrote: {trace:?}"
    );
    assert_eq!(rtc.variant(), Variant::Arm);
    assert_eq!(rtc.config().id.0, 0x0004_1031);
    assert_eq!(rtc.range(), (0, i64::from(u32::MAX)));
    assert!(!rtc.is_enabled().unwrap());
    assert!(Config::for_amba(hw::AmbaId(0x0004_1011)).is_none());
}

#[test]
fn probe_enables_the_counter_once() {
    let (sim, rtc) = world(Variant::Arm);
    sim.clear_trace();
    assert!(!bring_up(&rtc), "ARM silicon has no weekday bug");
    let w = writes(&sim.trace(), regs::CR.offset);
    assert_eq!(w, vec![(Width::W32, 1)]);
    assert!(rtc.is_enabled().unwrap());
    assert_eq!(count_writes(&sim.trace(), regs::LR.offset), 0);
    // ST v1: clockwatch bit instead of EN.
    let (sim, rtc) = world(Variant::StV1);
    sim.clear_trace();
    assert!(
        !bring_up(&rtc),
        "ST v1 counter form: the date pattern is not checked as a word"
    );
    assert_eq!(
        writes(&sim.trace(), regs::CR.offset),
        vec![(Width::W32, 1 << 26)]
    );
    assert!(rtc.is_enabled().unwrap());
    assert!(!Cr(rtc.regs().read32(regs::CR.offset)).is_set(Cr::EN));
}

#[test]
fn time_round_trips_and_advances() {
    let (sim, rtc) = world(Variant::Arm);
    bring_up(&rtc);
    let reset = rtc.read_time().unwrap();
    assert_eq!(reset.to_secs(), 1_794_541_567);
    rtc.set_time(&NOW).unwrap();
    assert_eq!(rtc.read_time().unwrap(), NOW);
    assert_eq!(rtc.read_counter(), NOW.to_secs().cast_unsigned() as u32);
    sim.advance(secs(90));
    let later = rtc.read_time().unwrap();
    assert_eq!(later.to_secs(), NOW.to_secs() + 90);
    assert_eq!((later.hour, later.min, later.sec), (3, 47, 37));
    // Out of range and invalid dates are refused before any write.
    sim.clear_trace();
    let far = RtcTime::from_secs(i64::from(u32::MAX) + 1);
    assert_eq!(
        rtc.set_time(&far),
        Err(Error::Invalid(Invalid::OutOfRange {
            secs: i64::from(u32::MAX) + 1,
            min: 0,
            max: i64::from(u32::MAX)
        }))
    );
    assert_eq!(
        rtc.set_time(&RtcTime {
            day: 31,
            month: 11,
            ..NOW
        }),
        Err(Error::Invalid(Invalid::Date))
    );
    assert!(sim.trace().iter().all(|a| matches!(a, Access::Read { .. })));
}

#[test]
fn alarm_fires_and_is_acknowledged() {
    let (sim, rtc) = world(Variant::Arm);
    bring_up(&rtc);
    rtc.set_time(&NOW).unwrap();
    sim.clear_trace();
    let at = RtcTime::from_secs(NOW.to_secs() + 3);
    rtc.set_alarm(&at, true).unwrap();
    // MR, then ICR.AI, then IMSC with AI: pl031_set_alarm -> pl031_alarm_irq_enable.
    let trace = sim.trace();
    let mr = find_write(&trace, regs::MR.offset, |v| {
        v == at.to_secs().cast_unsigned()
    })
    .unwrap();
    let icr = find_write(&trace, regs::ICR.offset, |v| v == 1).unwrap();
    let imsc = find_write(&trace, regs::IMSC.offset, |v| v == 1).unwrap();
    assert!(mr < icr && icr < imsc);
    let a = rtc.read_alarm().unwrap();
    assert_eq!(a.time, at);
    assert!(a.enabled && !a.pending);
    sim.advance(ms(2900));
    assert!(!sim.irq_asserted());
    assert!(!rtc.take_irq().alarm());
    sim.advance(ms(200));
    assert!(sim.irq_asserted());
    assert!(rtc.irq_status().alarm());
    assert!(rtc.read_alarm().unwrap().pending);
    assert!(rtc.take_irq().alarm());
    assert!(!sim.irq_asserted());
    assert!(!rtc.irq_status().alarm());
    assert_eq!(sim.with_device(|m, _| m.fired()), 1);
    // Disable: the next match raises RIS but not MIS.
    rtc.alarm_irq_enable(false).unwrap();
    rtc.set_alarm(&RtcTime::from_secs(NOW.to_secs() + 5), false)
        .unwrap();
    sim.advance(secs(3));
    assert!(!sim.irq_asserted());
    assert!(rtc.read_alarm().unwrap().pending);
    assert!(!rtc.read_alarm().unwrap().enabled);
    assert!(!Irq(rtc.regs().read32(regs::IMSC.offset)).is_set(Irq::AI));
}

#[test]
fn stv2_uses_the_date_word_and_fixes_the_reset_weekday() {
    let (sim, rtc) = world(Variant::StV2);
    assert_eq!(rtc.range(), (-62_167_219_200, 253_402_300_799));
    sim.clear_trace();
    assert!(bring_up(&rtc), "ST v2 reset value needs the weekday fix");
    let trace = sim.trace();
    assert_eq!(writes(&trace, regs::CR.offset), vec![(Width::W32, 1 << 26)]);
    let ylr = find_write(&trace, regs::YLR.offset, |v| v == 0x2000).unwrap();
    let lr = find_write(&trace, regs::LR.offset, |v| (v >> 17) & 7 == 7).unwrap();
    assert!(ylr < lr);
    assert!(!bring_up(&rtc), "fixed once");
    let t = rtc.read_time().unwrap();
    assert_eq!((t.year, t.month, t.day), (2000, 1, 1));
    // Set and read back through the packed word; the model's weekday agrees.
    sim.clear_trace();
    rtc.set_time(&NOW).unwrap();
    let trace = sim.trace();
    let e = Stv2Time::encode(&NOW, None).unwrap();
    assert_eq!(
        writes(&trace, regs::YLR.offset),
        vec![(Width::W32, u64::from(e.bcd_year))]
    );
    assert_eq!(
        writes(&trace, regs::LR.offset),
        vec![(Width::W32, u64::from(e.time.0))]
    );
    assert_eq!(rtc.read_time().unwrap(), NOW);
    assert_eq!(rtc.read_counter(), e.time.0);
    sim.advance(secs(60));
    assert_eq!(rtc.read_time().unwrap().to_secs(), NOW.to_secs() + 60);
    // Alarm by date word and year.
    let at = RtcTime::from_secs(NOW.to_secs() + 62);
    rtc.set_alarm(&at, true).unwrap();
    assert_eq!(rtc.read_alarm().unwrap().time, at);
    sim.advance(secs(1));
    assert!(!sim.irq_asserted());
    sim.advance(secs(1));
    assert!(sim.irq_asserted());
    assert!(rtc.take_irq().alarm());
    // Year 0 and 9999 are representable here but not on ARM silicon.
    let y0 = RtcTime::from_secs(-62_167_219_200);
    assert!(rtc.set_alarm(&y0, false).is_ok());
    assert_eq!(rtc.read_alarm().unwrap().time, y0);
    let regs = rtc.into_regs();
    assert_eq!(regs.read32(regs::YMR.offset), 0);
}

#[test]
fn no_irq_line_means_no_alarm() {
    let cfg = Config {
        has_irq: false,
        ..config(Variant::Arm)
    };
    let (_, rtc) = world_with(ModelConfig::default(), cfg);
    assert_eq!(
        rtc.alarm_irq_enable(true),
        Err(Error::Unsupported(Unsupported::NoAlarm))
    );
    assert_eq!(
        rtc.set_alarm(&NOW, true),
        Err(Error::Unsupported(Unsupported::NoAlarm))
    );
    assert_eq!(
        rtc.read_alarm().unwrap().time,
        NOW,
        "MR was still programmed"
    );
}
