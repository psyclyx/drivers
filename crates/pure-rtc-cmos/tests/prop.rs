//! Property tests against the model: whatever valid time the driver sets
//! in whatever encoding the chip uses, it reads back; the clock advances
//! by the virtual time elapsed; an alarm within reach fires at its time.

mod common;

use common::*;
use proptest::prelude::*;
use pure_rtc_cmos::{Config, RtcTime};
use pure_rtc_cmos_model::ModelConfig;

/// Seconds since the epoch for 1970-01-01 ..= 2155-12-31 (the century
/// register's reach: `tm_year` up to 255).
const MAX_T: i64 = 5_869_583_999;
/// 1970..=2069, the two-digit range.
const MAX_T_2DIGIT: i64 = 3_155_759_999;

fn chip() -> impl Strategy<Value = (bool, bool, bool)> {
    // (binary, h24, century)
    (any::<bool>(), any::<bool>(), any::<bool>())
}

fn world_for(binary: bool, h24: bool, century: bool) -> (S, Ctrl) {
    let mcfg = ModelConfig {
        binary,
        h24,
        century_reg: century.then_some(0x32),
        ..ModelConfig::default()
    };
    let cfg = Config {
        always_bcd: false,
        century_reg: century.then_some(0x32),
        ..fast_cfg()
    };
    world_with(mcfg, &cfg)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(128))]

    #[test]
    fn set_then_read_round_trips(t in 0..=MAX_T, (binary, h24, century) in chip()) {
        let t = if century { t } else { t % (MAX_T_2DIGIT + 1) };
        let (sim, ctrl) = world_for(binary, h24, century);
        let tm = RtcTime::from_time64(t);
        ctrl.set_time(&tm).unwrap();
        prop_assert_eq!(sim.with_device(|m, _| m.time()), t);
        prop_assert_eq!(sim.run(ctrl.read_time(&sim)).unwrap(), tm);
    }

    #[test]
    fn clock_advances_with_virtual_time(
        t in 0..=MAX_T_2DIGIT - 20_000,
        secs in 0u64..20_000,
        (binary, h24, century) in chip(),
    ) {
        let (sim, ctrl) = world_for(binary, h24, century);
        ctrl.set_time(&RtcTime::from_time64(t)).unwrap();
        // Land mid-second so no update window is involved.
        sim.advance(ms(secs * 1000 + 500));
        let now = sim.run(ctrl.read_time(&sim)).unwrap();
        prop_assert_eq!(now.to_time64(), t + i64::try_from(secs).unwrap());
    }

    #[test]
    fn alarm_within_a_day_fires_at_its_second(
        t in 0..=MAX_T_2DIGIT,
        ahead in 1i64..86_400,
        binary in any::<bool>(),
    ) {
        let (sim, mut ctrl) = world_for(binary, true, true);
        ctrl.set_time(&RtcTime::from_time64(t)).unwrap();
        let at = RtcTime::from_time64(t + ahead);
        sim.run(ctrl.set_alarm(&sim, &at, true)).unwrap();
        let alarm = sim.run(ctrl.read_alarm(&sim)).unwrap();
        prop_assert_eq!(alarm.time.hour, Some(at.hour));
        prop_assert_eq!(alarm.time.min, Some(at.min));
        prop_assert_eq!(alarm.time.sec, Some(at.sec));
        let ahead_ms = u64::try_from(ahead).unwrap() * 1000;
        sim.advance(ms(ahead_ms - 500));
        prop_assert!(!sim.irq_asserted());
        sim.advance(ms(1000));
        prop_assert!(sim.irq_asserted());
        prop_assert!(ctrl.handle_irq().alarm);
    }
}
