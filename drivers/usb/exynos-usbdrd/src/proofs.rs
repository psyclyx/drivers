//! Pure lane selection and register programming facts.
use crate::{
    Orientation, Reference, Revision, UsbTune,
    wire::{Pair, equalizer, mpllb},
};
use dp::{Drive, Rate};

#[kani::proof]
fn pair_never_overlaps() {
    let port = if kani::any() {
        Orientation::Cc1
    } else {
        Orientation::Cc2
    };
    let pair = Pair::for_port(port);
    assert_eq!(
        pair.tx + pair.rx,
        if matches!(port, Orientation::Cc1) {
            0x100
        } else {
            0x500
        }
    );
    assert!(pair.tx != pair.rx);
    assert!(pair.tx + 0x301a <= 0x331a);
    assert!(pair.rx + 0x303e <= 0x323e);
}
#[kani::proof]
fn transmitter_budget() {
    let Ok(rate) = Rate::parse(kani::any()) else {
        return;
    };
    let drive = Drive::request(kani::any());
    let eq = equalizer(rate, drive);
    assert!(eq.post <= eq.main && eq.main < 64);
    assert_eq!(eq.post == 0, drive.pre() == 0);
    assert!(UsbTune::Post1(eq.post).valid() && UsbTune::Main1(eq.main).valid());
}
#[kani::proof]
fn mpllb_fields_fit() {
    let Ok(rate) = Rate::parse(kani::any()) else {
        return;
    };
    let spread: bool = kani::any();
    let cfg = mpllb(rate, spread);
    assert!(cfg.prop < 128 && cfg.integral < 128 && cfg.quotient < 65536);
    assert!(cfg.multiplier < 4096 && cfg.vco < 4 && cfg.v2i < 4 && cfg.div < 8);
    assert!(cfg.peak < 1 << 20 && cfg.step < 1 << 21);
    assert_eq!(spread, cfg.peak != 0 && cfg.step != 0);
}
#[kani::proof]
fn usb_dividers_fit() {
    let reference = match kani::any::<u8>() {
        0 => Reference::Mhz19_2,
        1 => Reference::Mhz20,
        2 => Reference::Mhz24,
        3 => Reference::Mhz26,
        _ => Reference::Mhz48,
    };
    let revision = match kani::any::<u8>() {
        0 => Revision::V700,
        1 => Revision::V701,
        _ => Revision::V702,
    };
    let cfg = reference.pll(revision);
    assert!(cfg.feedback < 4096 && cfg.select < 8 && cfg.reference < 16);
    assert_eq!(cfg.clear_bias, revision != Revision::V700);
    assert_eq!(cfg.reference == 1, reference == Reference::Mhz48);
}

#[kani::proof]
fn armed_lines_match_resources() {
    use crate::{Line, Wake};
    let wake = Wake {
        hs: kani::any(),
        u3: kani::any(),
    };
    assert_eq!(wake.selected(Line::Connection), wake.selected(Line::Wake));
    assert_eq!(wake.selected(Line::Wake), wake.hs);
    assert_eq!(wake.selected(Line::SuperSpeed), wake.u3.is_some());
    assert_eq!(
        wake == Wake::NONE,
        !wake.selected(Line::Wake) && !wake.selected(Line::SuperSpeed)
    );
}
