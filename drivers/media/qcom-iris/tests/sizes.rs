//! Buffer sizes against numbers computed by the vendor macros.
use proptest::prelude::*;
use qcom_iris::sizes::{BLOCKS, Decode, Encode, Kind, PICTURES, References, Shape};
use vidc_hfi::gen2::RateControl;
use video::{Codec, Size};

fn rows(text: &str) -> impl Iterator<Item = Vec<u32>> + '_ {
    text.lines()
        .map(|l| l.split_whitespace().map(|v| v.parse().unwrap()).collect())
}
fn codec(raw: u32) -> Codec {
    [Codec::H264, Codec::Hevc, Codec::Vp9, Codec::Av1][raw as usize]
}
fn rate(raw: u32) -> RateControl {
    [
        RateControl::Variable,
        RateControl::Constant,
        RateControl::Quality,
        RateControl::Off,
        RateControl::Dropping,
        RateControl::Lossless,
    ][raw as usize]
}
fn shape(width: u32, height: u32, pipes: u32) -> Shape {
    let size = Size {
        width: width as u16,
        height: height as u16,
    };
    Shape::new(size, pipes as u8).unwrap()
}

/// Columns: codec, width, height, pipes, outputs, deep, then bin, vectors,
/// commands, line, partial, persist and reference picture.
#[test]
fn decoder_vectors() {
    let mut count = 0;
    for row in rows(include_str!("vectors/decoder.txt")) {
        let d = Decode {
            codec: codec(row[0]),
            shape: shape(row[1], row[2], row[3]),
            interlaced: false,
            output: row[4],
            deep: row[5] != 0,
            split: true,
        };
        let kinds = [
            Kind::Bin,
            Kind::Comv,
            Kind::NonComv,
            Kind::Line,
            Kind::Partial,
            Kind::Persist,
            Kind::Dpb,
        ];
        for (kind, want) in kinds.into_iter().zip(&row[6..]) {
            assert_eq!(d.bytes(kind).unwrap(), *want, "{kind:?} of {d:?}");
        }
        count += 1;
    }
    assert_eq!(count, 64);
}

/// Columns: codec, width, height, pipes, rate control, staged, deep, four
/// reference settings, then bin, vectors, commands, line, reference picture,
/// scaled input, bitstream, picture count and input count.
#[test]
fn encoder_vectors() {
    let mut count = 0;
    for row in rows(include_str!("vectors/encoder.txt")) {
        let e = Encode {
            codec: codec(row[0]),
            shape: shape(row[1], row[2], row[3]),
            rate: rate(row[4]),
            staged: row[5] != 0,
            deep: row[6] != 0,
            scaled: true,
            references: References {
                bidirectional: row[7] as u8,
                long_term: row[8] as u8,
                forward_layers: row[9] as u8,
                bidirectional_layers: row[10] as u8,
            },
        };
        let kinds = [
            Kind::Bin,
            Kind::Comv,
            Kind::NonComv,
            Kind::Line,
            Kind::Dpb,
            Kind::Vpss,
        ];
        for (kind, want) in kinds.into_iter().zip(&row[11..]) {
            assert_eq!(e.bytes(kind).unwrap(), *want, "{kind:?} of {e:?}");
        }
        assert_eq!(e.bitstream().unwrap(), row[17], "bitstream of {e:?}");
        assert_eq!(e.references.pictures(e.codec), row[18]);
        assert_eq!(e.references.inputs(), row[19]);
        assert_eq!(e.count(Kind::Dpb).unwrap(), row[18]);
        count += 1;
    }
    assert_eq!(count, 93);
}

#[test]
fn limits() {
    for (w, h, pipes, ok) in [
        (96, 96, 1, true),
        (95, 96, 1, false),
        (8192, 4320, 2, true),
        (8192, 4336, 2, false),
        (4320, 8192, 2, true),
        (8193, 96, 2, false),
        (1920, 1080, 0, false),
        (1920, 1080, 3, false),
    ] {
        assert_eq!(
            Shape::new(
                Size {
                    width: w,
                    height: h
                },
                pipes
            )
            .is_ok(),
            ok,
            "{w}x{h} on {pipes}"
        );
    }
    let d = Decode {
        codec: Codec::Hevc,
        shape: shape(1920, 1080, 2),
        interlaced: false,
        output: 0,
        deep: false,
        split: false,
    };
    assert!(d.bytes(Kind::Bin).is_err());
    let with = |output, interlaced| Decode {
        output,
        interlaced,
        ..d
    };
    assert!(with(PICTURES + 1, false).check().is_err());
    assert!(with(4, true).check().is_err());
    assert_eq!(with(4, false).bytes(Kind::Dpb), Ok(0));
    assert_eq!(with(4, false).count(Kind::Dpb), Ok(0));
}

proptest! {
    /// Buffers sized for a picture also hold every smaller one, which lets a
    /// session keep its work memory over a resolution change.
    #[test]
    fn decoder_sizes_grow_with_the_picture(
        raw in 0u32..4, w in 96u32..=8192, h in 96u32..=8192, cut in (0u32..8000, 0u32..8000),
        pipes in 1u32..=2, output in 1..=PICTURES, deep in any::<bool>(), split in any::<bool>(),
    ) {
        prop_assume!(w.div_ceil(16) * h.div_ceil(16) <= BLOCKS);
        let large = Decode { codec: codec(raw), shape: shape(w, h, pipes), interlaced: false, output, deep, split };
        let small = Decode { shape: shape(w.saturating_sub(cut.0).max(96), h.saturating_sub(cut.1).max(96), pipes), ..large };
        for kind in [Kind::Bin, Kind::NonComv, Kind::Line, Kind::Partial, Kind::Persist] {
            // The VP9 tables swap axes with the orientation.
            if raw == 2 && kind == Kind::Line { continue }
            prop_assert!(small.bytes(kind).unwrap() <= large.bytes(kind).unwrap(), "{:?} {:?} {:?}", kind, small, large);
        }
    }
}
