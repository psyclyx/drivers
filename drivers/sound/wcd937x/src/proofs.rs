//! Small exhaustive checks for codec field conversions.
use crate::{
    Events, Variant,
    bias::voltage,
    headset::{button_code, millivolts},
    impedance::{Range, compensate},
};
#[kani::proof]
fn bias_resolution() {
    let mv: u16 = kani::any();
    let code = voltage(mv);
    assert_eq!(code.is_ok(), (1000..=2850).contains(&mv));
    if let Ok(v) = code {
        let actual = 1000 + u16::from(v) * 50;
        assert!(v <= 37 && actual <= mv && mv - actual < 50);
    }
}
#[kani::proof]
fn threshold_resolution() {
    let mv: u16 = kani::any();
    let code = button_code(mv);
    assert_eq!(code.is_ok(), mv < 800);
    if let Ok(v) = code {
        assert_eq!(v & 3, 0);
        let actual = u16::from(v >> 2) * 25;
        assert!(actual <= mv * 2 && mv * 2 - actual < 25);
    }
}
#[kani::proof]
fn adc_scale() {
    let bias: u16 = kani::any();
    let raw: u8 = kani::any();
    if let Ok(mv) = millivolts(raw, bias) {
        assert!(mv <= 5046);
    }
}
#[kani::proof]
fn impedance_limit() {
    let range = Range::choose(Some(kani::any()));
    let raw: u16 = kani::any();
    if let Ok(Some(z)) = range.milliohms(raw) {
        assert!(z <= 100_000_000);
    }
}
#[kani::proof]
fn fuse_scale() {
    let value: u32 = kani::any();
    let adjusted = compensate(value, kani::any());
    assert!(adjusted <= 6_300_000);
}
#[kani::proof]
fn irq_masks() {
    let events = Events(kani::any());
    let [a, b, c] = events.masks();
    let masks = u32::from_le_bytes([a, b, c, 0]);
    assert_eq!(masks & events.0, 0);
    assert_eq!(masks | (events.0 & 0xf_ffff), 0xf_ffff);
}
#[kani::proof]
fn silicon() {
    let fuse: u8 = kani::any();
    assert_eq!(
        Variant::decode(fuse).is_ok(),
        matches!(fuse >> 1 & 15, 0 | 5)
    );
}

#[kani::proof]
#[kani::unwind(11)]
fn packed_calibration_bounds() {
    let mut data = [0; 118];
    data[48..50].copy_from_slice(&1600u16.to_le_bytes());
    let n: u8 = kani::any();
    data[65] = n;
    let h = crate::Headset::mechanical(true, true, [0; 8]);
    let result = h.calibrated(&data);
    assert_eq!(result.is_ok(), n <= 8);
    if let Ok(cfg) = result {
        assert_eq!(cfg.buttons, n);
        assert_eq!(cfg.vref_mv, 1600);
    }
}
#[kani::proof]
fn impedance_cutoff() {
    let left: Option<u32> = kani::any();
    let right: Option<u32> = kani::any();
    let limit: u32 = kani::any();
    let z = crate::Impedance {
        left,
        right,
        load: crate::Load::Stereo,
    };
    if z.line_out(limit) {
        assert!(!left.is_some_and(|v| v <= limit));
        assert!(!right.is_some_and(|v| v <= limit));
    } else {
        assert!(left.is_some_and(|v| v <= limit) || right.is_some_and(|v| v <= limit));
    }
}

#[kani::proof]
fn overcurrent_budgets() {
    use crate::{Events, irq::remaining};
    let available: [u8; 2] = kani::any();
    let events = Events(kani::any());
    if let Some(next) = remaining(available, events) {
        assert!(!events.is_empty());
        assert!(
            events
                .without(Events::LEFT_OCP | Events::RIGHT_OCP)
                .is_empty()
        );
        assert_eq!(
            available[0] - next[0],
            u8::from(events.contains(Events::LEFT_OCP))
        );
        assert_eq!(
            available[1] - next[1],
            u8::from(events.contains(Events::RIGHT_OCP))
        );
    }
}

#[kani::proof]
fn separate_links() {
    use soundwire::Direction;
    let signals = crate::Signals(kani::any());
    match signals.direction() {
        Some(Direction::Capture) => assert!(signals.0 != 0 && signals.0 & 0x3f == 0),
        Some(Direction::Playback) => assert!((1..64).contains(&signals.0)),
        None => assert!(signals.0 == 0 || (signals.0 & 0x3f != 0 && signals.0 & !0x3f != 0)),
    }
}

#[kani::proof]
fn output_levels() {
    use crate::Output;
    let n: u8 = kani::any();
    let out = if kani::any() {
        Output::Ear
    } else if kani::any() {
        Output::Left
    } else {
        Output::Right
    };
    let result = out.field(n);
    assert_eq!(
        result.is_ok(),
        if out == Output::Ear { n <= 16 } else { n <= 20 }
    );
    if let Ok((_, mask, v)) = result {
        assert_eq!(v & !mask, 0);
        match out {
            Output::Ear => assert_eq!(v >> 2, n),
            _ => assert_eq!(n + v, 20),
        }
    }
}
#[kani::proof]
fn active_adc_levels() {
    use crate::gain::Control;
    let adc: u8 = kani::any();
    let n: u8 = kani::any();
    let gain = Control::Gain(n).field(adc);
    assert_eq!(gain.is_ok(), (1..=3).contains(&adc) && n <= 20);
    let power = Control::Power(crate::Power::L3).field(adc);
    assert_eq!(power.is_ok(), matches!(adc, 1 | 3));
    if let Ok((_, mask, v)) = gain {
        assert_eq!(v, n);
        assert_eq!(mask & 0xe0, 0);
        assert!(adc - 1 < 3);
    }
    if let Ok((_, mask, v)) = power {
        assert_eq!(mask, 0x60);
        assert_eq!(v, 0x60);
        assert!((adc - 1) / 2 < 2);
    }
}
