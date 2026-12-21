use super::{compose, setup};
use crate::common::{image, job, layer};
use blit::{Address, Engine, Rect, Storage};
use exynos_g2d::{Block, Family, Format, Image, Job, Layer, Modifier, Pixel, Sbwc};
use scanout::{Alpha, Blend, Transform};

#[test]
fn active_banks_and_all_linear_formats() {
    for family in [Family::Gs101, Family::Gs201, Family::Zuma] {
        let (sim, mut c, mut power) = setup::<2, 1>(family, 512);
        for &pixel in if family == Family::Zuma {
            Pixel::ALL.as_slice()
        } else {
            &Pixel::ALL[..1]
        } {
            let src = image(pixel, 4, 2, 0);
            let dst = image(pixel, 4, 2, 1);
            let layers = [Layer::image(src, dst.crop)];
            let frame = compose(&sim, &mut c, &mut power, &Job::new(dst, &layers, 60));
            assert!(frame.rendered);
            let base = if family == Family::Zuma { 0x300 } else { 0x200 };
            assert_eq!(frame.register(base + 0x28), Some(pixel as u32));
            assert_eq!(
                frame.register(0x108),
                Some(if base == 0x300 { 2 } else { 1 })
            );
            assert_eq!(frame.target.mode, pixel as u32);
            assert_eq!(frame.pairs[0], (0, 4));
            assert_eq!(frame.pairs[1], (0x30, 0));
            assert_eq!(frame.register(0x8000), Some(0));
        }
        sim.run(c.stop(&sim, &mut power)).unwrap();
    }
}
#[test]
fn d4_transforms_preserve_source_and_shape() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 256);
    let mut before = [0u8; 24];
    for (i, chunk) in before.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        chunk.copy_from_slice(&[1 + i as u8, 2, 3, 255]);
    }
    c.buffers().write(Address::base(0), &before).unwrap();
    let expected = [
        [1, 2, 3, 4, 5, 6],
        [3, 2, 1, 6, 5, 4],
        [4, 5, 6, 1, 2, 3],
        [6, 5, 4, 3, 2, 1],
        [3, 6, 2, 5, 1, 4],
        [1, 4, 2, 5, 3, 6],
        [6, 3, 5, 2, 4, 1],
        [4, 1, 5, 2, 6, 3],
    ];
    for (i, pattern) in expected.into_iter().enumerate() {
        let transform = Transform {
            reflect_x: i & 1 != 0,
            reflect_y: i & 2 != 0,
            rotate: i & 4 != 0,
        };
        let (w, h) = transform.size(Rect::from_size(3, 2));
        let dst = image(Pixel::Argb8888, w, h, 1);
        let mut source = Layer::image(image(Pixel::Abgr8888, 3, 2, 0), dst.crop);
        source.transform = transform;
        let frame = compose(&sim, &mut c, &mut power, &Job::new(dst, &[source], 60));
        let mut data = [0u8; 24];
        c.buffers().read(Address::base(1), &mut data).unwrap();
        for (v, &actual) in pattern.into_iter().zip(data.as_chunks::<4>().0) {
            assert_eq!(actual, [3, 2, v, 255]);
        }
        assert_eq!(
            frame.register(0x308),
            Some([0, 16, 32, 48, 1, 33, 17, 49][i])
        );
        c.buffers().read(Address::base(0), &mut data).unwrap();
        assert_eq!(data, before);
    }
}

#[test]
fn clips_keep_padding_and_surroundings() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Gs201, 256);
    let mut target = image(Pixel::Argb8888, 6, 4, 1);
    target.crop = Rect::new(1, 1, 4, 2);
    target.format.stride = 32;
    c.buffers().write(Address::base(1), &[0xea; 128]).unwrap();
    let layers = [Layer::solid(0xf135_7924, Rect::from_size(6, 4))];
    let frame = Job::new(target, &layers, 30);
    let frame = compose(&sim, &mut c, &mut power, &frame);
    assert_eq!(frame.sources, [None]);
    assert_eq!(frame.register(0x124), Some(32));
    let mut actual = [0; 128];
    c.buffers().read(Address::base(1), &mut actual).unwrap();
    for (index, &pixel) in actual.as_chunks::<4>().0.iter().enumerate() {
        if matches!(index,9..=12|17..=20) {
            assert_eq!(pixel, [0x24, 0x79, 0x35, 0xf1]);
        } else {
            assert_eq!(pixel, [0xea; 4]);
        }
    }
}

#[test]
fn coverage_premultiplied_and_forced_opacity() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 256);
    let bg = Layer::solid(0xff00_00ff, Rect::from_size(4, 2));
    let window = Rect::new(1, 0, 1, 1);
    for (alpha, opacity, input, expected, blend) in [
        (
            Alpha::Coverage,
            255,
            [255, 0, 0, 128],
            [127, 0, 128, 255],
            0x4_2222,
        ),
        (
            Alpha::Premultiplied,
            255,
            [128, 0, 0, 128],
            [127, 0, 128, 255],
            0x4_2206,
        ),
        (Alpha::Opaque, 255, [190, 0, 0, 39], [0, 0, 190, 255], 0x106),
        (
            Alpha::Opaque,
            128,
            [255, 0, 0, 39],
            [127, 0, 128, 255],
            0x4_2206,
        ),
        (
            Alpha::Coverage,
            0,
            [255, 0, 0, 231],
            [255, 0, 0, 255],
            0x4_2222,
        ),
    ] {
        c.buffers().write(Address::base(0), &input).unwrap();
        let mut fg = Layer::image(image(Pixel::Abgr8888, 1, 1, 0), window);
        fg.blend = Blend { alpha, opacity };
        let frame = compose(&sim, &mut c, &mut power, &job(1, &[bg, fg]));
        assert_eq!(frame.register(0x43c), Some(blend));
        let mut data = [0u8; 12];
        c.buffers().read(Address::base(1), &mut data).unwrap();
        assert_eq!(&data[4..8], expected);
        assert_eq!(&data[8..12], [255, 0, 0, 255]);
    }
}

#[test]
fn five_layers_with_independent_sources() {
    let (sim, mut c, mut power) = setup::<5, 1>(Family::Zuma, 128);
    let mut layers = [Layer::solid(0, Rect::from_size(4, 2)); 5];
    for i in 0..4u8 {
        c.buffers()
            .write(Address::base(i), &[10 + i, 20 + i, 30 + i, 255])
            .unwrap();
        layers[i as usize + 1] = Layer::image(
            image(Pixel::Abgr8888, 1, 1, i),
            Rect::new(i32::from(i), 1, 1, 1),
        );
    }
    let frame = compose(&sim, &mut c, &mut power, &job(4, &layers));
    assert_eq!(frame.register(0x108), Some(0x3e));
    assert_eq!(frame.register(0x728), Some(Pixel::Abgr8888 as u32));
    let mut data = [0u8; 32];
    c.buffers().read(Address::base(4), &mut data).unwrap();
    assert_eq!(&data[..16], &[0; 16]);
    for i in 0..4u8 {
        let x = 16 + usize::from(i) * 4;
        assert_eq!(&data[x..x + 4], &[30 + i, 20 + i, 10 + i, 255]);
    }
}

#[test]
fn mfc_chroma_origin_and_planar_override() {
    let (sim, mut c, mut power) = setup::<4, 1>(Family::Gs101, 16384);
    let mut src = image(Pixel::Nv12, 66, 8, 0);
    src.format.modifier = Modifier::Mfc;
    let mut out = image(Pixel::Yvu420, 66, 8, 1);
    out.storage = Storage::Split([
        Address::base(1),
        Address::base(2),
        Address::base(3),
        Address::base(0),
    ]);
    let frame = compose(
        &sim,
        &mut c,
        &mut power,
        &Job::new(out, &[Layer::image(src, out.crop)], 30),
    );
    assert_eq!(
        frame.register(0x280).unwrap() - frame.register(0x21c).unwrap(),
        2048
    );
    assert_eq!(frame.register(0x180), Some(48));
    assert_eq!(frame.target.planes.pitch, [66, 48, 48, 0]);
    let bg = Layer::solid(0, Rect::from_size(66, 8));
    let frame = compose(
        &sim,
        &mut c,
        &mut power,
        &Job::new(src, &[bg, Layer::image(out, out.crop)], 30),
    );
    assert_eq!(frame.register(0x3ac), Some(48));
    assert_eq!(
        frame.register(0x170).unwrap() - frame.register(0x120).unwrap(),
        2048
    );
}

#[test]
fn afbc_read_alias_and_write_payload() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 8192);
    for block in [Block::Square, Block::Wide] {
        let mut src = image(Pixel::Rgb565, 62, 30, 0);
        src.format.modifier = Modifier::Afbc(block);
        let mut dst = image(Pixel::P010, 64, 32, 1);
        dst.format.modifier = Modifier::Afbc(block);
        let frame = compose(
            &sim,
            &mut c,
            &mut power,
            &Job::new(dst, &[Layer::image(src, dst.crop)], 60),
        );
        assert!(!frame.rendered);
        assert_eq!(frame.register(0x370), Some(61));
        assert_eq!(frame.register(0x374), Some(29));
        assert_eq!(frame.register(0x364), frame.register(0x368));
        assert_eq!(
            frame.register(0x154).unwrap() - frame.register(0x150).unwrap(),
            128
        );
        assert_eq!(frame.register(0x1b4), frame.register(0x3b4));
        assert_eq!(
            frame.register(0x1b4).unwrap_or(0),
            u32::from(block == Block::Wide)
        );
        assert_eq!(frame.target.planes.segments[1].len, 4096);
    }
}

#[test]
fn split_sbwc_payload_header_and_lossy_aliases() {
    let (sim, mut c, mut power) = setup::<3, 1>(Family::Zuma, 16384);
    for mode in [Sbwc::Lossless, Sbwc::Bytes64, Sbwc::Bytes96, Sbwc::Bytes128] {
        let frame = Format::new(Pixel::P010, Modifier::Sbwc(mode));
        let split = frame
            .sbwc_storage(
                Family::Zuma,
                blit::Access::Write,
                (64, 32),
                Address::base(1),
                Address::base(2),
            )
            .unwrap();
        let dst = Image::new(frame, 64, 32, split);
        let src = Image::new(frame, 64, 32, Storage::one(0));
        let layers = [Layer::solid(0, dst.crop), Layer::image(src, dst.crop)];
        let frame = compose(&sim, &mut c, &mut power, &Job::new(dst, &layers, 60));
        assert!(!frame.rendered);
        assert_eq!(frame.register(0x1b0), Some(mode.info()));
        assert_eq!(frame.register(0x4b0), Some(mode.info()));
        assert_eq!(
            frame.register(0x154),
            Some(c.buffers().region(1).unwrap().addr.0 as u32)
        );
        assert_eq!(
            frame.register(0x174),
            Some(c.buffers().region(2).unwrap().addr.0 as u32)
        );
        let luma = if mode == Sbwc::Lossless { 2624 } else { 0 };
        assert_eq!(
            frame.register(0x150).unwrap() - frame.register(0x154).unwrap(),
            luma
        );
        assert_eq!(
            frame.register(0x464).unwrap() - frame.register(0x468).unwrap(),
            luma
        );
    }
}

#[test]
fn tiled_output_without_pixel_generation() {
    let (sim, mut c, mut power) = setup::<2, 1>(Family::Zuma, 128);
    let layers = [layer()];
    let mut frame = job(1, &layers);
    frame.target.format.modifier = Modifier::UOrder;
    let frame = compose(&sim, &mut c, &mut power, &frame);
    assert_eq!(frame.register(0x12c), Some(0x0020_3210));
    assert!(!frame.rendered);
}
