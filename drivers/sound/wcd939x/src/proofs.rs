//! Bounded proofs of field encodings and path validation.
use crate::{
    Adc, Capture, Events, Input, Power, Revision, Signals, bias::voltage, capture::rate_code,
    headset::button_code,
};
fn input() -> Input {
    match kani::any::<u8>() % 5 {
        0 => Input::In1,
        1 => Input::In2,
        2 => Input::In3,
        3 => Input::In4,
        _ => Input::In5,
    }
}
fn power() -> Power {
    match kani::any::<u8>() % 6 {
        0 => Power::HiFi,
        1 => Power::LoHiFi,
        2 => Power::Normal,
        3 => Power::Low,
        4 => Power::Ulp1,
        _ => Power::Ulp2,
    }
}
fn capture() -> Capture {
    let adc = || {
        kani::any::<bool>().then(|| Adc {
            input: input(),
            gain: kani::any(),
            power: power(),
        })
    };
    Capture {
        analog: [adc(), adc(), adc(), adc()],
        digital: kani::any(),
        button: kani::any(),
        bias: kani::any(),
    }
}
#[kani::proof]
fn voltages_round_down() {
    let mv = kani::any();
    if let Ok(code) = voltage(mv) {
        assert!(code < 0x40);
        let set = 1000 + 50 * u16::from(code);
        assert!(set <= mv && mv - set < 50);
    } else {
        assert!(!(1000..=2850).contains(&mv));
    }
}
#[kani::proof]
fn masks_invert_the_enabled_events() {
    let events = Events(kani::any());
    let [a, b, c] = events.masks();
    let enabled = !u32::from_le_bytes([a, b, c, 0]) & 0xff_ffff;
    assert_eq!(enabled, events.0 & 0xff_ffff);
}
#[kani::proof]
fn revisions_need_a_known_identity() {
    let (id, status) = (kani::any(), kani::any());
    match Revision::decode(id, status) {
        Ok(r) => assert_eq!(id == 1, r == Revision::V2p0),
        Err(_) => assert!(id > 1),
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn captures_never_share_a_pin_or_channel() {
    let c = capture();
    if let Ok(s) = c.signals() {
        let analog = c.analog.iter().flatten().count() as u32;
        let button = u32::from(c.button);
        assert_eq!(s.0.count_ones(), analog + c.digital.count_ones() + button);
        assert!(!(s.contains(Signals::MBHC) && s.contains(Signals::DMIC2)));
        for a in c.analog.iter().flatten() {
            assert!(a.gain <= 20);
            assert!(a.input != Input::In1 || c.digital & 3 == 0);
            assert!(a.input != Input::In5 || c.digital & 0xc0 == 0);
        }
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn stream_rates_match_both_banks() {
    let c = capture();
    let code = c.clock();
    assert_eq!(code >> 4, code & 15);
    // Without converters the link runs at full speed.
    if c.analog.iter().flatten().count() == 0 {
        assert_eq!(code, 0);
    }
    if let [Some(a), None, None, None] = c.analog {
        assert_eq!(code & 15, rate_code(a.power.rate()));
    }
}
#[kani::proof]
fn bindings_fit_a_port() {
    let s = Signals(kani::any());
    if let Some(b) = s.binding() {
        assert!(s.0.is_power_of_two());
        assert!(b.channel < 4 && b.port.get() <= 6);
        assert_eq!(b.signal, s);
    }
}
#[kani::proof]
fn button_steps_round_down() {
    let mv = kani::any();
    match button_code(mv) {
        Ok(code) => {
            assert_eq!(code & 3, 0);
            let steps = u32::from(code >> 2);
            assert!(steps * 25 <= u32::from(mv) * 2);
            assert!(u32::from(mv) * 2 - steps * 25 < 25);
        }
        Err(_) => assert!(mv >= 800),
    }
}
