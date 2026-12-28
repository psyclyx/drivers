//! Bounds of the buffer arithmetic for every admitted picture.
use crate::{
    Encoder, Plan,
    sizes::{Decode, Encode, Kind, References, Shape},
};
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

/// The consumer index of the firmware never passes what was committed.
#[kani::proof]
#[kani::unwind(2)]
fn consumer_index_stays_behind_the_commit() {
    use crate::transport::{WORDS, advanced};
    let [previous, current, committed]: [u32; 3] = kani::any();
    kani::assume(previous < WORDS && current < WORDS && committed < WORDS);
    let ahead = |to: u32| {
        if to >= previous {
            to - previous
        } else {
            to + WORDS - previous
        }
    };
    let result = advanced(previous, current, committed);
    assert_eq!(result.is_ok(), ahead(current) <= ahead(committed));
    if let Ok(index) = result {
        assert_eq!(index, current);
    }
}
/// The parts of the work memory are aligned, disjoint and inside it.
#[kani::proof]
#[kani::unwind(10)]
fn work_memory_parts_never_overlap() {
    let sizes: [(u32, u32); Kind::ALL.len()] = kani::any();
    for (bytes, count) in sizes {
        kani::assume(bytes <= 1 << 24 && count <= 8);
    }
    let Ok(plan) = Plan::build(|kind| Ok(sizes[kind as usize])) else {
        return;
    };
    let mut end = 0;
    for kind in Kind::ALL {
        let part = plan.part(kind);
        if part.bytes == 0 {
            continue;
        }
        assert_eq!(part.offset, end);
        assert!(part.offset % Plan::ALIGN == 0 && part.step % Plan::ALIGN == 0);
        assert!(part.step >= part.bytes);
        end = part.offset + part.step * part.count;
    }
    assert_eq!(end, plan.bytes());
}
/// The intra period is a whole number of layer groups close to the request.
#[kani::proof]
#[kani::unwind(2)]
fn intra_period_holds_whole_groups() {
    let layers: u8 = kani::any();
    let gop: u32 = kani::any();
    kani::assume(layers <= 6 && gop <= i32::MAX as u32);
    let mut e = Encoder::new(
        Codec::Hevc,
        Size {
            width: 320,
            height: 240,
        },
        crate::Pixel::Nv12,
        video::Rate::new(30, 1).unwrap(),
        1,
    );
    e.gop = gop;
    e.references.forward_layers = layers;
    let group = 1 << e.references.enhancement();
    let period = e.group();
    assert_eq!(period % group, 0);
    assert!(period.abs_diff(gop) <= group);
}
/// Packed quantizers keep their fields apart.
#[kani::proof]
#[kani::unwind(2)]
fn quantizer_fields_stay_apart() {
    let q = crate::Quantizers {
        i: kani::any(),
        p: kani::any(),
        b: kani::any(),
    };
    kani::assume(q.i <= 51 && q.p <= 51 && q.b <= 51);
    let deep: bool = kani::any();
    let shift = if deep { 12 } else { 0 };
    let [i, p, b, enabled] = q.word(deep).to_le_bytes();
    assert_eq!(
        [i, p, b, enabled],
        [q.i + shift, q.p + shift, q.b + shift, 7]
    );
}
/// Every reply crosses off exactly one expectation.
#[kani::proof]
#[kani::unwind(3)]
fn replies_match_once() {
    use crate::{Operation, Pending};
    use vidc_hfi::gen2::Port;
    let port = |v: bool| if v { Port::Raw } else { Port::Bitstream };
    let [first, second, code]: [u32; 3] = kani::any();
    let [a, b, c]: [bool; 3] = kani::any();
    let (a, b, c) = (port(a), port(b), port(c));
    kani::assume((first, a) != (second, b));
    let mut pending = Pending::new(Operation::Resume, first, a).and(second, b);
    let known = (code, c) == (first, a) || (code, c) == (second, b);
    assert_eq!(pending.answer(code, c), known.then_some(false));
    if known {
        assert_eq!(pending.answer(code, c), None);
        let rest = if (code, c) == (first, a) {
            (second, b)
        } else {
            (first, a)
        };
        assert_eq!(pending.answer(rest.0, rest.1), Some(true));
    }
}
