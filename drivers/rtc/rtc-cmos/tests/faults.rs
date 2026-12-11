//! Fault injection: a dead oscillator, a slow or racing update cycle, a
//! dead battery, garbage in the time registers, an empty port. The driver
//! reports each with the right error within Linux's bounds and takes
//! Linux's decisions (retry the read window, refuse an invalid time).

mod common;

use common::*;
use rtc_cmos::regs::{RTC_MINUTES, RTC_MONTH, RTC_SECONDS};
use rtc_cmos::{Config, Controller, Error, Invalid, RtcTime, Timeouts, Wait};
use rtc_cmos_model::{Fault, ModelConfig, RtcModel};
use sim::{BusAddr, Sim};

#[test]
fn uip_stuck_times_out_on_the_linux_bound() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::UipStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_time(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::UipClear,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    // mc146818_get_time(t, 1000): one second, polled every 100 µs.
    assert!(waited >= Timeouts::LINUX.uip.limit, "{waited:?}");
    assert!(waited < Timeouts::LINUX.uip.limit + ms(1), "{waited:?}");
    assert!(
        reg_writes(&sim.trace()).is_empty(),
        "a failed read writes nothing"
    );
}

#[test]
fn uip_stuck_fails_does_rtc_work_and_alarms() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    let now = sim.run(ctrl.read_time(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::UipStuck));
    assert!(matches!(
        sim.run(ctrl.does_rtc_work(&sim)),
        Err(Error::Timeout { .. })
    ));
    // Alarms use the 10 ms bound: cmos_read_alarm returns -EIO.
    let t0 = sim.now();
    assert!(matches!(
        sim.run(ctrl.read_alarm(&sim)),
        Err(Error::Timeout { .. })
    ));
    let waited = sim.now().since(t0);
    assert!(waited >= ms(10) && waited < ms(11), "{waited:?}");
    let r = sim.run(ctrl.set_alarm(&sim, &RtcTime::from_secs(now.to_secs() + 5), true));
    assert!(matches!(r, Err(Error::Timeout { .. })), "{r:?}");
    assert_eq!(ctrl.alarm_expires(), None, "a failed set records nothing");
}

#[test]
fn uip_for_a_few_reads_is_waited_out() {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::UipReads(3)));
    let t0 = sim.now();
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t.to_secs(), START);
    let waited = sim.now().since(t0);
    // UIP_RECHECK_DELAY between attempts.
    assert!(waited >= us(300) && waited < us(400), "{waited:?}");
}

#[test]
fn seconds_race_retries_the_window() {
    // An update slipping between the two seconds reads voids the window
    // ("a long lasting NMI ... cannot make an update cycle invisible");
    // the read is retried until a window holds.
    let (sim, ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::SecondsRace(2)));
    sim.clear_trace();
    let t = sim.run(ctrl.read_time(&sim)).unwrap();
    assert_eq!(t.to_secs(), START);
    let idx = indices(&sim.trace());
    let count = |r: u8| idx.iter().copied().filter(|&i| i == r).count();
    // Two voided windows (2 seconds reads each), then a whole one (3).
    assert_eq!(count(RTC_SECONDS), 7, "{idx:?}");
    assert_eq!(
        count(RTC_MINUTES),
        1,
        "the callback ran in the good window only"
    );
}

#[test]
fn dead_battery_is_reported_not_fatal() {
    let (sim, ctrl) = world(ModelConfig {
        vrt: false,
        ..ModelConfig::default()
    });
    assert!(!ctrl.is_valid());
    sim.run(ctrl.read_time(&sim)).unwrap();
    let (sim, ctrl) = world(ModelConfig::default());
    assert!(ctrl.is_valid());
    sim.with_device(|m, _| m.inject(Fault::VrtClear));
    assert!(!ctrl.is_valid());
    sim.with_device(|m, _| m.clear_faults());
    assert!(ctrl.is_valid());
    // The clock still reads; what to do about VRT is the caller's.
    sim.run(ctrl.read_time(&sim)).unwrap();
}

#[test]
fn garbage_in_the_time_registers_is_invalid_time() {
    let (sim, ctrl) = world(ModelConfig::default());
    // Month 0x13 (BCD 13).
    sim.with_device(|m, _| m.ram_mut()[usize::from(RTC_MONTH)] = 0x13);
    let r = sim.run(ctrl.read_time(&sim));
    assert_eq!(r, Err(Invalid::Time.into()));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.starts_with("invalid date/time"))
    );
}

#[test]
fn invalid_times_are_refused_before_any_write() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    let bad = RtcTime {
        day: 31,
        month: 11, // November has 30 days
        ..RtcTime::new(2024, 1, 1, 0, 0, 0)
    };
    assert_eq!(ctrl.set_time(&bad), Err(Invalid::Time.into()));
    let bad_hour = RtcTime {
        hour: 24,
        ..RtcTime::new(2024, 1, 1, 0, 0, 0)
    };
    assert_eq!(ctrl.set_time(&bad_hour), Err(Invalid::Time.into()));
    assert_eq!(
        sim.run(ctrl.set_alarm(&sim, &bad, true)),
        Err(Invalid::Time.into())
    );
    assert!(sim.trace().is_empty(), "{:?}", sim.trace());
}

#[test]
fn empty_port_at_attach_is_controller_gone() {
    let sim = Sim::new(RtcModel::new(ModelConfig::default()), BusAddr(0));
    sim.with_device(|m, _| m.vanish());
    let r = Controller::new(sim.mmio(), Config::pc());
    assert!(matches!(r, Err(Error::Gone)));
}

#[test]
fn vanishing_later_is_controller_gone_at_once() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    sim.with_device(|m, _| m.vanish());
    let t0 = sim.now();
    assert_eq!(sim.run(ctrl.read_time(&sim)), Err(Error::Gone));
    assert_eq!(sim.now(), t0, "no waiting on an all-ones register A");
    assert_eq!(sim.run(ctrl.does_rtc_work(&sim)), Err(Error::Gone));
    assert!(!sim.irq_asserted());
}

/// Fault sweep findings: the sync paths took a departed chip's all-ones
/// bytes as data. An NVRAM byte of `0xff` is confirmed against register
/// D; `set_time` and `set_periodic_rate` see register A all ones.
#[test]
fn vanished_chip_is_gone_on_the_sync_paths_too() {
    let (sim, ctrl) = world(ModelConfig::default());
    bring_up(&sim, &ctrl);
    ctrl.nvram_write(0, 0xff).unwrap();
    assert_eq!(
        ctrl.nvram_read(0),
        Ok(0xff),
        "an erased byte on a live chip"
    );
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.nvram_read(0), Err(Error::Gone));
    assert_eq!(
        ctrl.set_time(&rtc_cmos::RtcTime::from_secs(START)),
        Err(Error::Gone)
    );
    assert_eq!(ctrl.set_periodic_rate(Some(1024)), Err(Error::Gone));
}
