//! Descriptor extents, feedback lengths, packing and panel edges.
use crate::{
    feedback::{self, Device, Power},
    layout::{self, Algorithm, Sensor, Source},
    panel::{Bands, Frame},
};

#[kani::proof]
fn dimensions() {
    assert_eq!(layout::BYTES, 4684);
    assert_eq!(layout::HARDWARE_BYTES, 184);
    assert_eq!(
        Sensor::RearLight.source(Source::Second) + layout::HARDWARE_BYTES,
        layout::ALGORITHM_BASE
    );
    assert_eq!(
        Algorithm::Fusion.offset() + layout::ALGORITHM_BYTES,
        layout::BYTES
    );
    assert_eq!(feedback::BYTES, 2180);
}
#[kani::proof]
fn feedback_extent() {
    let n: usize = kani::any();
    let span = feedback::span(n);
    assert_eq!(span.is_ok(), n <= 109);
    if let Ok(bytes) = span {
        assert!(bytes <= feedback::BYTES);
        assert_eq!(bytes, n * 20);
    }
}
#[kani::proof]
fn packed_clients() {
    let n: usize = kani::any();
    let value = Power {
        device: Device::Light,
        processors: kani::any(),
        delivery: kani::any(),
        wake_rate: 0,
    };
    assert_eq!(value.client(n).is_some(), n < 8);
}
#[kani::proof]
fn display_frame() {
    let value: u16 = kani::any();
    let frame = if kani::any() {
        Frame::DcMode(value)
    } else {
        Frame::Brightness(value)
    };
    let bytes = frame.encode();
    assert_eq!(bytes[1], 0);
    assert_eq!(Frame::parse(&bytes), Ok(frame));
}
#[kani::proof]
fn display_boundaries() {
    let [a, b, c, high, max]: [u16; 5] = kani::any();
    let value: u16 = kani::any();
    if let Ok(bands) = Bands::new([a, b, c], high, max) {
        match bands.quantize(value) {
            Some(n) => {
                assert!(n <= max);
                assert!(n >= value || value > max);
            }
            None => assert!(value >= c && value < high),
        }
    }
}

#[kani::proof]
fn display_reconnect() {
    let bands = Bands::new([1, 2, 3], 4, 5).unwrap();
    let mut state = crate::panel::Panel::new(bands);
    let mode: Option<u16> = kani::any();
    let brightness: Option<u16> = kani::any();
    if let Some(v) = mode {
        state.accepted(Frame::DcMode(v));
    }
    if let Some(v) = brightness {
        state.accepted(Frame::Brightness(v));
    }
    let expected = state;
    let [m, b] = state.invalidate();
    assert_eq!(state, crate::panel::Panel::new(bands));
    if let Some(v) = m {
        state.accepted(v);
    }
    if let Some(v) = b {
        state.accepted(v);
    }
    assert_eq!(state, expected);
}
