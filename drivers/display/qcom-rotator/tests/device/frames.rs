//! Pixel transforms over command-driven and direct register paths.
use super::{
    Address, CoreModel, Engine, Field, Format, Image, Invalid, Job, Mode, ModelConfig, Modifier,
    Pixel, Power, Queue, Rect, Remap, Storage, Transfer, Transform, cfg, clean, image, open, r,
    ready, shutdown, world, world_with,
};

#[test]
fn direct_all_orientations_preserve_outside_crop() {
    let s = world();
    let mut policy = cfg();
    policy.mode = Mode::Direct;
    policy.interface.remap = Remap::Four([0, 1, 1, 2]);
    policy.interface.always_on = true;
    let mut c: CoreModel = open(&s, s.mmio(), &policy, 256).unwrap();
    let mut p = Power::default();
    s.run(c.start(&s, &mut p)).unwrap();
    let mut req = Job::new(
        image(Pixel::Argb8888, 5, 4, 0),
        image(Pixel::Rgba8888, 6, 6, 1),
        30,
    );
    req.source.crop = Rect::new(1, 1, 3, 2);
    let source: Vec<_> = (0u8..20).flat_map(|i| [10, 20, i, 255]).collect();
    c.buffers().write(Address::base(0), &source).unwrap();
    for bits in 0..8 {
        let rotate = bits & 4 != 0;
        let flip_x = bits & 1 != 0;
        let flip_y = bits & 2 != 0;
        req.transform = Transform {
            reflect_x: flip_x,
            reflect_y: flip_y,
            rotate,
        };
        req.destination.crop = if rotate {
            Rect::new(2, 1, 2, 3)
        } else {
            Rect::new(2, 1, 3, 2)
        };
        s.run(c.reserve(&s, &mut p, &[req])).unwrap();
        c.buffers().write(Address::base(1), &[0x55; 144]).unwrap();
        assert_eq!(c.submit(&s, Queue::Low, &req), Err(Invalid::Config.into()));
        let t = c.submit(&s, Queue::High, &req).unwrap();
        assert_eq!(c.submit(&s, Queue::High, &req), Err(Invalid::Busy.into()));
        assert!(s.run(c.wait(&s)).unwrap().contains(t));
        let mut out = [0; 144];
        c.buffers().read(Address::base(1), &mut out).unwrap();
        let mut expected = [0x55; 144];
        for y in 0..2 {
            for x in 0..3 {
                let col = if flip_x { 2 - x } else { x };
                let row = if flip_y { 1 - y } else { y };
                let (left, top) = if rotate { (1 - row, col) } else { (col, row) };
                let off = 4 * (6 * (1 + top) + 2 + left);
                let red = ((y + 1) * 5 + x + 1) as u8;
                expected[off..off + 4].copy_from_slice(&[255, 10, 20, red]);
            }
        }
        assert_eq!(out, expected, "orientation {bits}");
    }
    s.with_device(|m, _| {
        assert_eq!(m.descriptors(), []);
        assert_eq!(m.mdss(r::REGDMA_OP_MODE), 0);
        assert_eq!(m.vbif(r::VBIF_CLK_FORCE_CTRL1), 0xffff);
        assert_eq!(m.vbif(r::VBIF_QOS_REMAP.at(3, 4)), (2 << 6) | (2 << 24));
    });
    shutdown(&s, c, p);
}
#[test]
fn fractional_and_power_of_two_decimation() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let input: Vec<_> = (0u8..144).flat_map(|n| [1, 2, n, 3]).collect();
    c.buffers().write(Address::base(0), &input).unwrap();
    for (size, code, numer, denom) in [(8, 1, 3, 2), (6, 2, 2, 1), (3, 4, 4, 1)] {
        let req = Job::new(
            image(Pixel::Argb8888, 12, 12, 0),
            image(Pixel::Xrgb8888, size, size, 1),
            30,
        );
        s.run(c.run(&s, &mut p, &req)).unwrap();
        let mut out = vec![0; 4 * (size * size) as usize];
        c.buffers().read(Address::base(1), &mut out).unwrap();
        for y in 0..size {
            for x in 0..size {
                let n = (x * numer / denom + 12 * (y * numer / denom)) as u8;
                let start = (y * size + x) as usize * 4;
                assert_eq!(out[start..start + 4], [1, 2, n, 0]);
            }
        }
        s.with_device(|m, _| {
            assert_eq!(m.mdss(r::ROTTOP_DNSC), code * 0x1_0001);
            assert_eq!(
                m.mdss(r::SSPP_FETCH_CONFIG) & 0x8000,
                if code == 1 { 0x8000 } else { 0 }
            );
        });
    }
    shutdown(&s, c, p);
}

#[test]
fn alternate_rows_have_the_right_stride_and_origin() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let mut req = Job::new(
        image(Pixel::Rgb565, 6, 8, 0),
        image(Pixel::Rgb565, 6, 4, 1),
        30,
    );
    req.source.crop = Rect::new(0, 0, 6, 4);
    let bytes: Vec<u8> = (0..96).collect();
    c.buffers().write(Address::base(0), &bytes).unwrap();
    let base = c.buffers().region(0).unwrap().addr.0 as u32;
    for parity in 0..2 {
        req.field = if parity == 0 { Field::Even } else { Field::Odd };
        s.run(c.run(&s, &mut p, &req)).unwrap();
        let mut out = [0; 48];
        c.buffers().read(Address::base(1), &mut out).unwrap();
        for (i, row) in out.as_chunks::<12>().0.iter().enumerate() {
            let from = 12 * (2 * i + parity);
            assert_eq!(row, &bytes[from..from + 12]);
        }
        s.with_device(|m, _| {
            assert_eq!(m.mdss(r::SSPP_SRC_ADDR), base + 12 * parity as u32);
            assert_eq!(m.mdss(r::SSPP_SRC_YSTRIDE), 24);
        });
    }
    req.source.crop = Rect::new(0, 1, 6, 4);
    assert_eq!(
        s.run(c.run(&s, &mut p, &req)),
        Err(Invalid::Geometry.into())
    );
    shutdown(&s, c, p);
}
#[test]
fn split_planar_to_interleaved_and_reversed_chroma() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let mut source = image(Pixel::Yuv420, 4, 4, 0);
    source.storage = Storage::Split([
        Address::base(0),
        Address::new(1, 4),
        Address::new(2, 8),
        Address::base(99),
    ]);
    let req = Job::new(source, image(Pixel::Nv21, 4, 4, 3), 25);
    let y: Vec<_> = (0u8..16).collect();
    c.buffers().write(Address::base(0), &y).unwrap();
    c.buffers()
        .write(Address::new(1, 4), &[11, 12, 13, 14])
        .unwrap();
    c.buffers()
        .write(Address::new(2, 8), &[21, 22, 23, 24])
        .unwrap();
    s.run(c.run(&s, &mut p, &req)).unwrap();
    let mut out = [0; 24];
    c.buffers().read(Address::base(3), &mut out).unwrap();
    assert_eq!(&out[..16], &y);
    assert_eq!(out[16..], [21, 11, 22, 12, 23, 13, 24, 14]);
    shutdown(&s, c, p);
}
#[test]
fn yuv422_rotates_the_sampling_grid() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let mut req = Job::new(
        image(Pixel::Nv16, 4, 2, 0),
        image(Pixel::Nv21Vertical, 2, 4, 1),
        24,
    );
    req.transform.rotate = true;
    let src = [1, 2, 3, 4, 5, 6, 7, 8, 11, 21, 12, 22, 13, 23, 14, 24];
    c.buffers().write(Address::base(0), &src).unwrap();
    s.run(c.run(&s, &mut p, &req)).unwrap();
    let mut out = [0; 16];
    c.buffers().read(Address::base(1), &mut out).unwrap();
    assert_eq!(
        out,
        [5, 1, 6, 2, 7, 3, 8, 4, 23, 13, 21, 11, 24, 14, 22, 12]
    );
    shutdown(&s, c, p);
}
#[test]
fn ten_bit_codes_keep_top_alignment() {
    let s = world();
    let (mut c, mut p) = ready(&s);
    let mut req = Job::new(image(Pixel::P010, 4, 2, 0), image(Pixel::P010, 4, 2, 1), 24);
    req.transform.reflect_x = true;
    let values = [
        0u16, 200, 300, 1023, 400, 500, 600, 700, 250, 650, 900, 1000,
    ];
    let src: Vec<_> = values
        .into_iter()
        .flat_map(|n| (n << 6).to_le_bytes())
        .collect();
    c.buffers().write(Address::base(0), &src).unwrap();
    s.run(c.run(&s, &mut p, &req)).unwrap();
    let mut out = [0; 24];
    c.buffers().read(Address::base(1), &mut out).unwrap();
    let actual: Vec<_> = out
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| u16::from_le_bytes([b[0], b[1]]) >> 6)
        .collect();
    assert_eq!(
        actual,
        [1023, 300, 200, 0, 700, 600, 500, 400, 900, 1000, 250, 650]
    );
    shutdown(&s, c, p);
}
#[test]
fn all_defined_source_and_destination_formats_execute() {
    let s = world_with(ModelConfig {
        mdss: 0x4000_0000,
        ..ModelConfig::default()
    });
    let mut c: CoreModel = open(&s, s.mmio(), &cfg(), 384 * 1024).unwrap();
    let mut p = Power::default();
    let caps = s.run(c.start(&s, &mut p)).unwrap();
    let mut inputs = 0;
    let mut outputs = 0;
    for pixel in Pixel::ALL {
        for modifier in Modifier::ALL {
            let input = Format::new(pixel, modifier);
            if !input.valid() {
                continue;
            }
            inputs += 1;
            let output = if input.supported(caps, true, false) {
                outputs += 1;
                input
            } else if pixel == Pixel::Vyuy {
                Format::linear(Pixel::Nv16)
            } else {
                Format::linear(Pixel::Nv12)
            };
            let src = Image::new(input, 4, 4, Storage::one(0));
            let dst = Image::new(output, 4, 4, Storage::one(1));
            let req = Job::new(src, dst, 30);
            let result = s.run(c.run(&s, &mut p, &req));
            clean(&s);
            assert!(result.is_ok(), "{input:?} to {output:?} yielded {result:?}");
            s.with_device(|m, _| {
                let real = &m.frames()[m.frames().len() - 2];
                let expected = if modifier.tiled() {
                    Transfer::Opaque
                } else {
                    Transfer::Linear
                };
                assert_eq!(real.transfer, expected);
            });
        }
    }
    assert_eq!((inputs, outputs), (78, 74));
    shutdown(&s, c, p);
}
