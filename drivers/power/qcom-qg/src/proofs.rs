use crate::wire::{Range, Sampling, monotonic, voltage};
#[kani::proof]
fn fields() {
    let cfg = Sampling {
        length: kani::any(),
        samples: kani::any(),
        interval_ms: kani::any(),
    };
    if let Ok(data) = cfg.encode() {
        assert_eq!(Sampling::decode(data), Ok(cfg));
    }
}
#[kani::proof]
fn units() {
    let v: u16 = kani::any();
    let i = i32::from(v.cast_signed());
    assert!(voltage(v) < 13_000_000);
    assert!((-10_000_100..10_000_100).contains(&Range::A10.current(i)));
    let p: u8 = kani::any();
    if let Some(code) = monotonic(p) {
        assert!(p <= 100);
        assert_eq!(
            u16::from(code) * 100,
            u16::from(p) * 255 - u16::from(p) * 255 % 100
        );
    } else {
        assert!(p > 100);
    }
}

#[kani::proof]
fn sleep_delta() {
    let cfg = crate::SleepConfig {
        minutes: 14,
        tolerance_uv: 700,
        length: kani::any(),
        enter_ua: kani::any(),
        exit_ua: kani::any(),
    };
    let sample = Sampling {
        length: kani::any(),
        samples: 16,
        interval_ms: 80,
    };
    if let Ok([_, _, length, entry, delta]) = cfg.encode(sample) {
        assert!(length <= 7);
        assert!(sample.length > 3 || length == 0);
        assert!(delta > 0);
        assert_eq!(u32::from(entry), cfg.enter_ua / 610);
        assert_eq!(u32::from(entry) + u32::from(delta), cfg.exit_ua / 610);
    }
}
#[kani::proof]
fn shunt() {
    use charger::secondary::Role;
    let wiring = crate::parallel::Wiring {
        external_shunt: kani::any(),
        pump_iin: kani::any(),
    };
    assert!(!wiring.enabled(None));
    assert_eq!(wiring.enabled(Some(Role::Parallel)), !wiring.external_shunt);
    assert_eq!(wiring.enabled(Some(Role::Battery)), wiring.pump_iin);
    assert_eq!(wiring.enabled(Some(Role::System)), wiring.pump_iin);
    let sample = Sampling {
        length: kani::any(),
        samples: 16,
        interval_ms: 100,
    };
    let cadence = crate::profile::Cadence {
        sampling: sample,
        qualify: kani::any(),
    };
    if let Ok(data) = cadence.encode() {
        let out = crate::profile::Cadence::decode(data).unwrap();
        assert_eq!(out.sampling, sample);
        assert!(out.qualify > 0 && out.qualify <= 8);
        assert_eq!(out.encode().unwrap(), data);
        assert!(out.drain_before_sleep(sample.length));
    }
}
#[kani::proof]
#[kani::unwind(34)]
fn retained_history() {
    use crate::sdam::History;
    let data = History {
        cycles: kani::any(),
        learned_mah: kani::any(),
        delta: kani::any(),
        scale: kani::any(),
        age: kani::any(),
    };
    if let Ok(encoded) = data.encode() {
        assert!(data.learned_mah <= i16::MAX as u16);
        assert_eq!(History::decode(encoded), Ok(data));
    }
}

#[kani::proof]
fn pack_resistance() {
    let uv: u32 = kani::any();
    let id = crate::lut::BatteryId::from_uv(uv);
    assert_eq!(id.is_some(), (1_000..1_874_000).contains(&uv));
    if let Some(reading) = id {
        assert_eq!(reading.microvolts(), uv);
        assert!((53..=100_000_000).contains(&reading.ohms()));
    }
}
