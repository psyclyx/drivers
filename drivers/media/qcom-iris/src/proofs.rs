//! Bounds of the buffer arithmetic for every admitted picture.
use crate::sizes::{Decode, Encode, Kind, References, Shape};
use vidc_hfi::gen2::RateControl;
use video::{Codec, Size};

fn shape() -> Option<Shape> {
    let size = Size {
        width: kani::any(),
        height: kani::any(),
    };
    Shape::new(size, kani::any()).ok()
}
fn kind() -> Kind {
    let i: usize = kani::any();
    kani::assume(i < Kind::ALL.len());
    Kind::ALL[i]
}
fn decode(codec: Codec) {
    let Some(shape) = shape() else { return };
    let d = Decode {
        codec,
        shape,
        interlaced: false,
        output: kani::any(),
        deep: false,
        split: false,
    };
    // Overflow checks are the property here, and parts stay aligned.
    if let Ok(bytes) = d.bytes(kind()) {
        assert!(bytes < 1 << 31);
        assert!(bytes % 256 == 0);
    }
}
#[kani::proof]
fn h264_decoder_sizes() {
    decode(Codec::H264);
}
#[kani::proof]
fn hevc_decoder_sizes() {
    decode(Codec::Hevc);
}
#[kani::proof]
fn vp9_decoder_sizes() {
    decode(Codec::Vp9);
}
#[kani::proof]
fn av1_decoder_sizes() {
    decode(Codec::Av1);
}
fn encode(codec: Codec) {
    let Some(shape) = shape() else { return };
    let rate = match kani::any::<u8>() {
        0 => RateControl::Quality,
        1 => RateControl::Lossless,
        _ => RateControl::Variable,
    };
    let e = Encode {
        codec,
        shape,
        rate,
        staged: kani::any(),
        deep: kani::any(),
        scaled: kani::any(),
        references: References {
            bidirectional: kani::any(),
            long_term: kani::any(),
            forward_layers: kani::any(),
            bidirectional_layers: kani::any(),
        },
    };
    if let Ok(bytes) = e.bytes(kind()) {
        assert!(bytes < 1 << 31);
    }
    if let Ok(bytes) = e.bitstream() {
        assert!(bytes > 0 && bytes % 4096 == 0);
    }
}
#[kani::proof]
fn h264_encoder_sizes() {
    encode(Codec::H264);
}
#[kani::proof]
fn hevc_encoder_sizes() {
    encode(Codec::Hevc);
}
