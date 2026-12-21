use super::{compose, setup};
use crate::common::{image, job, layer};
use blit::{Address, Engine, Rect};
use exynos_g2d::{
    Family, Job, Layer, Pixel,
    hdr::{Curve, Eotf, Gamut, Hdr, Legacy, LegacyGamut, LegacyTone, Modern, Tone},
};
use scanout::{Matrix, Range};

#[test]
fn matrix_slots_and_studio_range_neutrals() {
    let (sim, mut c, mut power) = setup::<3, 1>(Family::Zuma, 512);
    let mut yuv = image(Pixel::Nv12, 4, 2, 0);
    yuv.format.matrix = Matrix::Bt601;
    c.buffers()
        .write(Address::base(0), &[16, 235, 16, 235, 16, 235, 16, 235])
        .unwrap();
    c.buffers().write(Address::new(0, 16), &[128; 4]).unwrap();
    let layers = [Layer::image(yuv, yuv.crop)];
    let frame = compose(&sim, &mut c, &mut power, &job(1, &layers));
    assert_eq!(frame.register(0x2000), Some(596));
    assert_eq!(frame.register(0x2008), Some(817));
    assert_eq!(frame.register(0x2010), Some(0xff37));
    let mut rgb = [0u8; 8];
    c.buffers().read(Address::base(1), &mut rgb).unwrap();
    assert_eq!(rgb, [0, 0, 0, 255, 255, 255, 255, 255]);

    let target = image(Pixel::Nv12, 4, 2, 2);
    let out = Job::new(target, &layers, 30);
    let frame = compose(&sim, &mut c, &mut power, &out);
    assert_eq!(frame.register(0x178), Some(0x2200));
    assert_eq!(frame.register(0x2100), Some(93));
    let mut luma = [0; 8];
    c.buffers().read(Address::base(2), &mut luma).unwrap();
    assert_eq!(luma, [16, 235, 16, 235, 16, 235, 16, 235]);
    let mut chroma = [0; 4];
    c.buffers().read(Address::new(2, 16), &mut chroma).unwrap();
    assert_eq!(chroma, [128; 4]);
}

#[test]
fn all_csc_banks_with_different_ranges() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Gs201, 64);
    let dst = image(Pixel::Yuv420, 4, 2, 1);
    let layers = [Matrix::Bt601, Matrix::Bt709, Matrix::Bt2020, Matrix::DciP3].map(|matrix| {
        let mut source = image(Pixel::Nv21, 4, 2, 0);
        source.format.matrix = matrix;
        source.format.range = Range::Full;
        Layer::image(source, dst.crop)
    });
    let frame = compose(&sim, &mut c, &mut power, &Job::new(dst, &layers, 60));
    for (i, red) in (0u32..).zip([702, 788, 738, 809]) {
        assert_eq!(frame.register(0x288 + 0x100 * i), Some(16 | i));
        assert_eq!(frame.register(0x2000 + 36 * i), Some(512));
        assert_eq!(frame.register(0x2008 + 36 * i), Some(red));
    }
    assert!(frame.rendered);
}

#[test]
fn p010_input_and_p210_output_keep_high_bit_packing() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 128);
    let src = image(Pixel::P010Vu, 2, 2, 0);
    let dst = image(Pixel::P210, 2, 2, 1);
    let y = [64u16, 940, 64, 940]
        .into_iter()
        .flat_map(|v| (v << 6).to_le_bytes())
        .collect::<Vec<_>>();
    c.buffers().write(Address::base(0), &y).unwrap();
    c.buffers()
        .write(Address::new(0, 16), &[0, 128, 0, 128])
        .unwrap();
    let frame = compose(
        &sim,
        &mut c,
        &mut power,
        &Job::new(dst, &[Layer::image(src, dst.crop)], 30),
    );
    assert_eq!(frame.target.planes.pitch, [4, 4, 0, 0]);
    let mut actual = [0; 24];
    c.buffers().read(Address::base(1), &mut actual).unwrap();
    let samples = actual
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .collect::<Vec<_>>();
    assert!(samples.iter().all(|v| v.trailing_zeros() >= 6));
    assert!((62..=66).contains(&(samples[0] >> 6)));
    assert!((936..=944).contains(&(samples[1] >> 6)));
    assert!(samples[8..].iter().all(|v| (508..=516).contains(&(v >> 6))));
}

#[test]
fn programmable_reduction_filters_preserve_constant_pixels() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 4096);
    let mut data = [0u8; 512];
    for pixel in data.as_chunks_mut::<4>().0 {
        pixel.copy_from_slice(&[40, 110, 200, 255]);
    }
    c.buffers().write(Address::base(0), &data).unwrap();
    let mut l = Layer::image(image(Pixel::Abgr8888, 16, 8, 0), Rect::from_size(4, 2));
    l.phase = [17_000, 57_000];
    let frame = compose(&sim, &mut c, &mut power, &job(1, &[l]));
    assert_eq!(frame.register(0x348), Some(3));
    assert_eq!(frame.register(0x34c), Some(4 << 16));
    assert_eq!(frame.register(0x354), Some(17_000));
    assert_eq!(frame.register(0x6000), Some(127));
    assert_eq!(
        frame.register(0x6090),
        Some(exynos_color::tap(exynos_color::HORIZONTAL[6][0][0]))
    );
    assert_eq!(frame.register(0x6200), None);
    let mut dst = [0; 32];
    c.buffers().read(Address::base(1), &mut dst).unwrap();
    for &pixel in dst.as_chunks::<4>().0 {
        assert_eq!(pixel, [200, 110, 40, 255]);
    }
}
#[test]
fn subpixel_interpolation_uses_mirrored_phase_taps() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Gs201, 256);
    c.buffers()
        .write(Address::base(0), &[0, 0, 0, 255, 255, 0, 0, 255])
        .unwrap();
    let layer = Layer::image(image(Pixel::Abgr8888, 2, 1, 0), Rect::from_size(8, 1));
    let dst = image(Pixel::Argb8888, 8, 1, 1);
    let frame = compose(&sim, &mut c, &mut power, &Job::new(dst, &[layer], 60));
    assert_eq!(frame.register(0x248), Some(3));
    assert_eq!(frame.register(0x24c), Some(1 << 14));
    assert_eq!(frame.register(0x6090), None);
    let mut pixels = [0; 32];
    c.buffers().read(Address::base(1), &mut pixels).unwrap();
    let reds = pixels
        .as_chunks::<4>()
        .0
        .iter()
        .map(|pixel| pixel[2])
        .collect::<Vec<_>>();
    assert_eq!(reds[0], 0);
    assert!(reds[1] > 0 && reds[1] < 128);
    assert_eq!(reds[2], 128);
    assert_eq!(u16::from(reds[1]) + u16::from(reds[3]), 255);
    assert_eq!(reds[4], 255);
}

#[test]
fn chroma_filter_uses_independent_coefficient_regions() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 1024);
    for (pixel, hindex) in [(Pixel::Nv12, 4), (Pixel::Nv16, 6)] {
        let mut src = image(pixel, 16, 8, 0);
        src.format.range = Range::Full;
        let layer = Layer::image(src, Rect::from_size(4, 2));
        let frame = compose(&sim, &mut c, &mut power, &job(1, &[layer]));
        assert_eq!(frame.register(0x6200), Some(104));
        assert_eq!(
            frame.register(0x6290),
            Some(exynos_color::tap(exynos_color::HORIZONTAL[hindex][0][0]))
        );
        assert!(frame.rendered);
    }
}

#[test]
fn legacy_hdr_preserves_last_unpaired_sample() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Gs101, 128);
    let mut eotf = Curve {
        x: [0x10; 129],
        y: [1; 129],
    };
    eotf.x[128] = 1023;
    eotf.y[128] = 65535;
    let mut l = layer();
    let legacy = Legacy {
        eotf: Some(&eotf),
        oetf: Some(&Curve {
            x: [2; 33],
            y: [3; 33],
        }),
        gamut: Some(&LegacyGamut {
            coefficients: [-1; 9],
            offsets: [-1; 3],
        }),
        tone: Some(&LegacyTone {
            luma: [1, 2, 3],
            input: [0, 1000],
            output: [2, 511],
            x: [1; 33],
            y: [5; 33],
        }),
    };
    l.hdr = Hdr::Legacy(legacy);
    let frame = compose(&sim, &mut c, &mut power, &job(1, &[l]));
    assert!(!frame.rendered);
    for (offset, value) in [
        (0x3004, 1),
        (0x3008, 0x27),
        (0x304c, 2),
        (0x3090, 3),
        (0x3194, 1023),
        (0x3398, 65535),
        (0x339c, 0x7_ffff),
        (0x33c0, 0x1_ffff),
        (0x33cc, 1 | (2 << 10) | (3 << 20)),
        (0x349c, 5),
    ] {
        assert_eq!(frame.register(offset), Some(value));
    }
}

#[test]
fn modern_hdr_and_demultiplication() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 128);
    let mut l = layer();
    let eotf = Eotf {
        curve: Curve {
            x: [10; 40],
            y: [0xabcd; 40],
        },
        scaler: 27,
        lookup: false,
    };
    let color = Modern {
        eotf: Some(&eotf),
        gamut: Some(&Gamut {
            coefficients: [-1; 9],
            offsets: [-1; 3],
        }),
        tone: Some(&Tone {
            luma: [131, 258, 50],
            mix: [1, 2, 3, 4],
            curve: Curve {
                x: [23; 48],
                y: [57; 48],
            },
        }),
        oetf: Some(&Curve {
            x: [123; 48],
            y: [254; 48],
        }),
    };
    l.hdr = Hdr::Modern(color);
    let frame = compose(&sim, &mut c, &mut power, &job(1, &[l]));
    assert!(!frame.rendered);
    for (offset, value) in [
        (0x3000, 0x1111_0001),
        (0x3004, 27),
        (0x3010, 0x000a_000a),
        (0x30ac, 0xabcd_abcd),
        (0x30b0, 0xffff),
        (0x30d4, 0x3fff),
        (0x30f4, 3),
        (0x30f8, 4),
        (0x3278, 0x00fe_00fe),
        (0x300, 0x0100_0003),
        (0x390, 0x1000),
    ] {
        assert_eq!(frame.register(offset), Some(value));
    }
    let pq = Eotf {
        lookup: true,
        ..eotf
    };
    l.hdr = Hdr::Modern(Modern {
        eotf: Some(&pq),
        ..Modern::default()
    });
    let frame = compose(&sim, &mut c, &mut power, &job(1, &[l]));
    assert_eq!(frame.register(0x3000), Some(0x0003_0001));
    assert_eq!(frame.register(0x3010), None);
}
