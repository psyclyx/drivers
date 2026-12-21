//! Arithmetic and register isolation.
use crate::mixer::Factors;
use scanout::{Alpha, Blend};
#[kani::proof]
fn opaque() {
    let opacity: u8 = kani::any();
    let f = Factors::calculate(Blend {
        alpha: Alpha::Opaque,
        opacity,
    });
    assert_eq!(f.alpha >> 16, u32::from(opacity));
    assert_eq!((f.alpha & 0xffff) + (f.alpha >> 16), 255);
    assert_eq!(f.op, 0x100);
}
#[kani::proof]
fn coverage() {
    let opacity: u8 = kani::any();
    let f = Factors::calculate(Blend {
        alpha: Alpha::Coverage,
        opacity,
    });
    assert_eq!(f.alpha & 0xff00_ff00, 0);
    assert_eq!(f.op & 0x202, 0x202);
    if opacity < 255 {
        assert_eq!(f.alpha >> 16, f.alpha & 0xff);
    }
}

#[kani::proof]
fn igc_routing() {
    let v: u16 = kani::any();
    let reset = kani::any();
    kani::assume(v < 4096);
    let w = crate::color::igc_word(v, reset);
    assert_eq!(w >> 28, 14);
    assert_eq!(w & 0xfff, u32::from(v));
    assert_eq!(w & (1 << 25) != 0, reset);
    assert_eq!(w & 0x0dff_f000, 0);
}

#[kani::proof]
fn memory_controls() {
    use crate::color::{Hold, Protect};
    let flags: u8 = kani::any();
    kani::assume(flags <= 63);
    let w = Protect(flags).bits();
    assert_eq!(w & !0x01c6_0008, 0);
    assert_eq!(w >> 22, u32::from(flags & 7));
    assert_eq!((w >> 18) & 1, u32::from((flags >> 3) & 1));
    assert_eq!((w >> 17) & 1, u32::from((flags >> 4) & 1));
    assert_eq!((w >> 3) & 1, u32::from((flags >> 5) & 1));
    let saturation: u8 = kani::any();
    let value: u8 = kani::any();
    let index: u32 = kani::any();
    kani::assume(value < 4 && saturation < 4 && index < 4);
    let hold = Hold { saturation, value }.bits() << (index * 4);
    assert_eq!(hold & !(15 << (index * 4)), 0);
    assert_eq!((hold >> (index * 4)) & 3, u32::from(saturation));
    assert_eq!(hold >> (index * 4 + 2), u32::from(value));
}

/// One step of the MDSS dispatch loop preserves every other source.
/// A strictly smaller population bounds a full drain by 32 steps.
#[kani::proof]
fn mdss_dispatch() {
    use crate::mdss::{Irq, Sources};
    let raw = Sources(kani::any());
    let mask = Sources(kani::any());
    let event = Irq::decode(raw, mask);
    assert_eq!(event.pending.with(event.unassigned), raw);
    assert!(!event.pending.intersects(event.unassigned));
    assert!(!event.unassigned.intersects(mask));
    assert!(mask.contains(event.pending));
    match event.pending.split() {
        None => assert!(event.pending.is_empty()),
        Some((one, rest)) => {
            assert!(one.0.is_power_of_two());
            assert_eq!(one.with(rest), event.pending);
            assert!(!one.intersects(rest));
            assert!(rest.0 < event.pending.0);
            if event.pending.contains(Sources::MDP) {
                assert_eq!(one, Sources::MDP);
            } else {
                assert!(one.0 > rest.0);
            }
        }
    }
}

#[kani::proof]
fn mdss_line() {
    let bit: u32 = kani::any();
    if let Some(v) = crate::mdss::Sources::line(bit) {
        assert!(bit < 32);
        assert!(v.0.is_power_of_two());
        assert_eq!(v.0.trailing_zeros(), bit);
    } else {
        assert!(bit >= 32);
    }
}

#[kani::proof]
fn address_world_per_rectangle() {
    use crate::security::status;
    let first: bool = kani::any();
    let second: Option<bool> = kani::any();
    let bits = status(first, second);
    assert_eq!(bits & 1, u8::from(first));
    assert_eq!((bits >> 2) & 1, u8::from(first));
    assert_eq!((bits >> 1) & 1, u8::from(second.unwrap_or(first)));
    assert_eq!((bits >> 3) & 1, u8::from(second.unwrap_or(first)));
    assert!(bits <= 15);
}

#[kani::proof]
fn frame_requires_an_acknowledged_stream_route() {
    use crate::Domain;
    use scm::display::{
        Phase,
        Purpose::{Camera, Ui},
    };
    let held: bool = kani::any();
    let phase = match kani::any::<u8>() {
        0 => None,
        1 => Some(Phase::Attached),
        2 => Some(Phase::Active(Camera)),
        3 => Some(Phase::Active(Ui)),
        4 => Some(Phase::Detaching(Ui)),
        5 => Some(Phase::Switching(Camera)),
        6 => Some(Phase::Returning(Ui)),
        _ => Some(Phase::Attaching(Camera)),
    };
    let pixel = Domain::Pixel.permitted(phase, held);
    let camera = Domain::Camera.permitted(phase, held);
    let ui = Domain::Ui.permitted(phase, held);
    assert_eq!(pixel, !held && phase.is_none_or(|p| p == Phase::Attached));
    assert_eq!(camera, !held && phase == Some(Phase::Active(Camera)));
    assert_eq!(ui, held && phase == Some(Phase::Active(Ui)));
    assert!(u8::from(pixel) + u8::from(camera) + u8::from(ui) <= 1);
}
