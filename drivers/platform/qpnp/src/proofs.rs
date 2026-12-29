use crate::{pins::Bank, wire};
#[kani::proof]
fn encodings() {
    let v: u32 = kani::any();
    assert!(wire::debounce(v) <= 12);
    if let Some(mv) = wire::ldo(v) {
        assert!(mv % 8 == 0 && u32::from(mv) * 1000 >= v && u32::from(mv) * 1000 < v + 8000);
    }
    let (sid, first, count, k): (u8, u8, u8, u8) = kani::any();
    kani::assume(sid < 16);
    let bank = Bank {
        first: spmi::Peripheral::new(sid, first).unwrap(),
        count,
    };
    if let Some(a) = bank.page(k) {
        assert!(k >= 1 && k <= count && a.sid() == sid);
        assert_eq!(u16::from(a.page()), u16::from(first) + u16::from(k) - 1);
    }
}
#[kani::proof]
fn ranges() {
    let (n, off, len): (u8, u8, usize) = kani::any();
    if wire::range(n, off, len) {
        assert!(off >= 64 && len != 0);
        assert!(usize::from(off) + len <= 256);
        assert!(usize::from(off - 64) + len <= usize::from(n));
    }
    let trips = wire::thresholds(kani::any(), n);
    assert!(trips[0] < trips[1] && trips[1] < trips[2]);
    assert!(wire::stage(kani::any(), off) <= 3);
}

#[kani::proof]
fn thermal_policy() {
    use crate::alarm::{Control, Revision, Source};
    let rev = Revision {
        gen2: kani::any(),
        digital: kani::any(),
    };
    let temp: i32 = kani::any();
    let source = if kani::any() {
        Source::Adc
    } else {
        Source::Stages
    };
    let hw = rev.setting(source, Control::Hardware, Some(temp)).unwrap();
    let sw = rev
        .setting(source, Control::Supervised, Some(temp))
        .unwrap();
    assert_eq!(sw & !0x40, hw);
    assert_eq!(hw & !3, 8);
    let t = wire::thresholds(rev.revised(), hw)[1].cast_signed();
    if hw & 3 != 0 {
        assert!(temp > t - 5000);
    }
    if hw & 3 != 3 {
        assert!(temp <= t);
    }
    if sw & 0x40 != 0 {
        assert!(!rev.gen2 || !matches!(rev.digital, 1 | 2 | 0x100 | 0x101));
        assert!(source == Source::Adc || temp <= t);
        assert!(temp >= wire::thresholds(rev.revised(), 0)[1].cast_signed());
    }
    assert_eq!(rev.setting(source, Control::Supervised, None), Some(8));
    assert_eq!(rev.setting(source, Control::Observe, Some(temp)), None);
}
#[kani::proof]
fn thermal_readings() {
    use crate::alarm::Sample;
    let (revised, ctrl, stage, t, previous): (bool, u8, u8, i32, u8) = kani::any();
    let input = Sample {
        stage: previous,
        temperature: t,
    };
    let next = input.transition(revised, ctrl, stage);
    let measured = Sample::measured(revised, ctrl, stage, t);
    assert_eq!(next.is_some(), stage <= 3 && previous <= 3);
    assert_eq!(measured.is_some(), stage <= 3);
    if let Some(v) = measured {
        assert!(v.temperature >= t);
        if stage != 0 {
            assert!(
                v.temperature
                    >= wire::thresholds(revised, ctrl)[usize::from(stage - 1)].cast_signed()
            );
        } else {
            assert_eq!(v.temperature, t);
        }
    }
    if let Some(v) = next {
        if stage == previous {
            assert_eq!(v, input);
        } else {
            assert!((88_000..=162_000).contains(&v.temperature));
        }
    }
}

#[kani::proof]
fn power_key_debounce() {
    let raw: u8 = kani::any();
    let decoded = wire::debounce_us(raw);
    assert!((61..=2_000_000).contains(&decoded));
    let delay: u32 = kani::any();
    let actual = wire::debounce_us(wire::debounce(delay));
    assert!(actual <= delay.max(62));
    assert!(actual <= 250_000);
    assert!(actual * 2 + 1 >= delay.min(250_000));
}
#[kani::proof]
fn power_edge() {
    use crate::{
        Keys,
        input::{Key, Report, Reporter},
    };
    let raw: u8 = kani::any();
    let period = hw::time::us(u64::from(wire::debounce_us(raw)));
    let mut reporter = Reporter::new(period);
    let first = hw::Instant::ZERO;
    let keys = Keys {
        power: false,
        resin: true,
    };
    assert_eq!(reporter.publish(Key::Power, first, keys), Report::Tap);
    assert!(!reporter.pressed().resin);
    let now = hw::Instant::from_nanos(u64::from(kani::any::<u32>()));
    assert_eq!(
        reporter.suppress(Key::Power, now),
        now.since(first) < period
    );
    assert!(!reporter.suppress(Key::Resin, now));
    assert_eq!(reporter.publish(Key::Resin, now, keys), Report::Press);
    assert_eq!(reporter.pressed(), keys);
}

/// Every accepted trip lands on the highest hardware step at or below it,
/// and the register value reads back as that step.
#[kani::proof]
#[kani::unwind(5)]
fn stage_thresholds() {
    use crate::stages::Kind;
    let kind = if kani::any() { Kind::Dac } else { Kind::Lite };
    let stage: usize = kani::any();
    let t: i32 = kani::any();
    kani::assume(stage < 4);
    if let Some((code, exact)) = kind.code(stage, t) {
        assert!(exact <= t);
        assert_eq!(kind.decode(stage, code), exact);
        let step = match kind {
            Kind::Dac => 625,
            Kind::Lite => 15_001,
        };
        assert!(t - exact < step);
        assert!(stage < 3 && (kind == Kind::Dac || (stage != 1 && code & !0x0c == 0)));
    }
}

/// Only indices up to 7 are written, they read back unchanged, and no byte
/// decodes to a larger one.
#[kani::proof]
fn voltage_indices() {
    use crate::voltage::{MAX_INDEX, Overrides, encode};
    let (global, cpu, raw): (u8, u8, u8) = kani::any();
    let byte = encode(global, cpu);
    assert_eq!(byte.is_some(), global <= MAX_INDEX && cpu <= MAX_INDEX);
    if let Some(byte) = byte {
        let want = Overrides {
            global: Some(global),
            cpu: Some(cpu),
        };
        assert_eq!(Overrides::decode(byte), want);
    }
    let got = Overrides::decode(raw);
    assert!(got.global.is_none_or(|i| i <= MAX_INDEX));
    assert!(got.cpu.is_none_or(|i| i <= MAX_INDEX));
    assert_eq!(got.global.is_some(), raw & 8 != 0);
    assert_eq!(got.cpu.is_some(), raw & 0x80 != 0);
}

/// A stored reason reads back, never touches bit 0, and every other code
/// but zero is refused.
#[kani::proof]
#[kani::unwind(22)]
fn restart_reasons() {
    use crate::restart::Reason;
    let (old, code): (u8, u8) = kani::any();
    let i: usize = kani::any();
    kani::assume(i < Reason::ALL.len());
    let reason = Reason::ALL[i];
    let new = reason.pack(old);
    assert_eq!(new & 1, old & 1);
    assert_eq!(new >> 1, reason.code());
    assert_eq!(Reason::from_code(new >> 1), Ok(Some(reason)));
    match Reason::from_code(code) {
        Ok(Some(r)) => assert_eq!(r.code(), code),
        Ok(None) => assert_eq!(code, 0),
        Err(_) => assert!(!matches!(code, 0..=6 | 0x21..=0x2d | 0x3e)),
    }
}
