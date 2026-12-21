//! Pin and slew arithmetic.
use crate::{Direction, Pad, Pull, Settings, Slew, regs::Control, wire::drive};
#[kani::proof]
fn drive_field() {
    let ma: u8 = kani::any();
    let code = drive(ma);
    assert_eq!(code.is_ok(), (2..=16).contains(&ma) && ma & 1 == 0);
    if let Ok(v) = code {
        assert_eq!((v + 1) * 2, u32::from(ma));
    }
}
#[kani::proof]
fn shared_field() {
    let raw: u32 = kani::any();
    let loc = Slew::Auxiliary {
        word: kani::any(),
        shift: kani::any(),
    };
    let value: u8 = kani::any();
    let next = loc.insert(raw, value);
    assert_eq!(next.is_ok(), loc.valid() && value <= 3);
    if let Ok(v) = next {
        assert_eq!(loc.extract(v), Ok(value));
        assert_eq!((raw ^ v) & !(3 << loc.shift()), 0);
    }
}
#[kani::proof]
fn mux_preserves_high_bits() {
    let old: u32 = kani::any();
    let settings = Settings {
        mux: kani::any(),
        pull: Pull::decode(kani::any()),
        drive_ma: kani::any(),
        direction: Direction::Output(false),
        slew: None,
    };
    if let Ok(v) = settings.control(old) {
        let word = Control(v);
        assert_eq!(word.get(Control::FUNCTION), u32::from(settings.mux));
        assert_eq!(
            (word.get(Control::OUT_STRENGTH) + 1) * 2,
            u32::from(settings.drive_ma)
        );
        assert_eq!(word.get(Control::PULL), settings.pull as u32);
        assert_eq!(word.get(Control::OE), 1);
        assert_eq!((old ^ v) & !0x3ff, 0);
    }
}
#[kani::proof]
fn bounded_selector() {
    let pad = Pad {
        slot: 0,
        functions: kani::any(),
        slew: None,
    };
    let selector: u8 = kani::any();
    if pad.supports(selector) {
        assert!(selector < 16);
        assert_ne!(pad.functions & (1 << selector), 0);
    }
}
