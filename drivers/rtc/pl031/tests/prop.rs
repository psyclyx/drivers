//! Property tests of the driver against the model: any representable
//! time round-trips through the registers on every variant, and an alarm
//! any number of seconds ahead fires exactly then.

mod common;

use common::*;
use pl031::RtcTime;
use pl031::quirks::Variant;
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn time_roundtrips_on_every_variant(secs_in in 0i64..=i64::from(u32::MAX), variant in 0u8..3) {
        let variant = [Variant::Arm, Variant::StV1, Variant::StV2][variant as usize];
        let (sim, rtc) = world(variant);
        bring_up(&rtc);
        let tm = RtcTime::from_secs(secs_in);
        rtc.set_time(&tm).unwrap();
        prop_assert_eq!(rtc.read_time().unwrap(), tm);
        sim.advance(secs(7));
        prop_assert_eq!(rtc.read_time().unwrap(), RtcTime::from_secs(secs_in + 7));
    }

    #[test]
    fn alarm_fires_exactly_on_time(ahead in 1u64..3600, variant in 0u8..3) {
        let variant = [Variant::Arm, Variant::StV1, Variant::StV2][variant as usize];
        let (sim, rtc) = world(variant);
        bring_up(&rtc);
        rtc.set_time(&NOW).unwrap();
        let at = RtcTime::from_secs(NOW.to_secs() + ahead.cast_signed());
        rtc.set_alarm(&at, true).unwrap();
        prop_assert_eq!(rtc.read_alarm().unwrap().time, at);
        sim.advance(secs(ahead).checked_sub(ms(1)).unwrap());
        prop_assert!(!sim.irq_asserted());
        sim.advance(ms(1));
        prop_assert!(sim.irq_asserted());
        prop_assert!(rtc.take_irq().alarm());
        prop_assert!(!sim.irq_asserted());
    }
}
