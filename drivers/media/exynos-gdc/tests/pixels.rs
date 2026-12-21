//! Pixel samples, grid programming, pointer banks and transport modes.
mod common;
use blit::{Address, Engine, Rect, Storage};
use common::*;
use exynos_gdc::{Format, Grid, Image, Job, POINTS, Pixel, Revision, Target, Warp, regs as r};
use hw::Reg;
use pablo_cmdq::dma;
use sbwc::{Compression, Depth, V27};

fn read(c: &mut Host, at: u32, n: usize) -> Vec<u8> {
    let mut result = vec![0; n];
    c.buffers().read(Address::new(1, at), &mut result).unwrap();
    result
}
#[test]
fn displacement_and_identity_clear_each_grid() {
    let s = world();
    let mut c = bring_up(&s);
    let data: Vec<u8> = (0_u32..6144).map(|n| (n % 96 + n / 96) as u8).collect();
    c.buffers().write(Address::base(0), &data).unwrap();
    let mut shot = job();
    let grid = Grid {
        horizontal: &[512; POINTS],
        vertical: &[(-256i32).cast_unsigned(); POINTS],
    };
    shot.warp = Warp::Input(grid);
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    let samples = read(&mut c, 0, 6144);
    for row in 0..64usize {
        for x in 0..96 {
            let origin = (x + 2).min(95) + row.saturating_sub(1) * 96;
            assert_eq!(samples[row * 96 + x], data[origin]);
        }
    }
    s.with_device(|m, _| {
        assert_eq!(m.word(r::GRID_DX.at(1088, 4)), 512);
        assert_eq!(m.word(r::GRID_DY), 0xffff_ff00);
        assert_eq!(m.word(r::GRID_DY.at(1088, 4)), 0xffff_ff00);
    });
    shot.warp = Warp::Output(Grid::IDENTITY);
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    assert_eq!(read(&mut c, 0, 6144), data);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::GRID_DX.at(1088, 4)), 0);
        assert_eq!(m.word(r::GRID_DY), 0);
        assert_eq!(m.word(r::GRID_MODE), 1);
    });
}

#[test]
fn asymmetric_scaling_and_padded_input() {
    let s = world();
    let mut c = bring_up(&s);
    let mut src = Image::new(Format::new(Pixel::Gray8), 160, 64, Storage::one(0));
    src.format.pitch[0] = 192;
    src.crop = Rect::new(12, 8, 130, 32);
    let mut shot = Job::new(1, src, image(Pixel::Gray8, 1), Warp::Input(Grid::IDENTITY));
    let data: Vec<u8> = (0_u32..192 * 64)
        .map(|n| (n % 192 + 2 * (n / 192)) as u8)
        .collect();
    c.buffers().write(Address::base(0), &data).unwrap();
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    assert_eq!(read(&mut c, 0, 4), [44, 45, 46, 47]);
    assert_eq!(read(&mut c, 96, 4), [45, 46, 47, 48]);
    assert_eq!(read(&mut c, 192, 4), [46, 47, 48, 49]);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::OUT_CROP_START), 16);
        assert_eq!(m.word(r::INPUT_CROP_START), 0x0008_000c);
        assert_eq!(m.word(r::INPUT_CROP_SIZE), 0x0020_0082);
        assert_eq!(m.word(r::OUT_SCALE), 0x1000_2000);
        assert_eq!(m.word(r::INV_SCALE), 0x0055_00a0);
    });
    shot.warp = Warp::Output(Grid::IDENTITY);
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.word(r::SCALE_SHIFTER), 0));
}

#[test]
fn packed_split_and_reversed_chroma() {
    let s = world();
    let mut c = bring_up(&s);
    let src = image(Pixel::S10b420, 0);
    let dst = image(Pixel::P010Vu, 1);
    let layout = src.format.layout(Revision::V11, 96, 64).unwrap();
    let mut buffers = c.buffers();
    for (lane, bytes) in [[0x7f, 0x7e], [0x01, 0xf0], [9, 0], [14, 0]]
        .into_iter()
        .enumerate()
    {
        buffers
            .write(Address::new(0, layout.offsets[lane]), &bytes)
            .unwrap();
    }
    let shot = Job::new(2, src, dst, Warp::Bypass);
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    let word = |x: u16| (x << 6).to_le_bytes();
    assert_eq!(
        read(&mut c, 0, 4),
        [word(0x7f * 4 + 1), word(0x7e * 4 + 2)].concat()
    );
    assert_eq!(
        read(&mut c, 12288, 4),
        [word(0xf0 * 4 + 3), word(6)].concat()
    );
    s.with_device(|m, _| {
        assert_eq!(m.word(r::YUV_FORMAT), 1 | 4 | 8 | 64);
        assert_eq!(m.word(r::LUMA_MINMAX), 1023 << 16);
        assert_eq!(m.word(Reg::new(0x1a24)), 32);
        assert_eq!(m.word(Reg::new(0x1810)), 36 << 8);
        assert_eq!(m.word(Reg::new(0x1c10)), 33 << 8);
        assert_eq!(m.word(Reg::new(0x1834)), 0);
        assert_eq!(
            m.word(Reg::new(0x1910)) - m.word(Reg::new(0x1850)),
            layout.offsets[2] >> 4
        );
    });
}

#[test]
fn all_linear_packings_process_nonzero_data() {
    let s = world();
    let mut c = bring_up(&s);
    for pixel in Pixel::ALL {
        let frame = Job::new(214, image(pixel, 0), image(pixel, 1), Warp::Bypass);
        let (layout, _) = frame.layouts(Revision::V11).unwrap();
        let value = if pixel.packing() == 1 {
            [0xc0, 0x72]
        } else {
            [1, 127]
        };
        for lane in 0..4 {
            if layout.bytes[lane] != 0 {
                c.buffers()
                    .write(Address::new(0, layout.offsets[lane]), &value)
                    .unwrap();
            }
        }
        c.submit(&s, frame).unwrap();
        s.run(c.wait(&s)).unwrap();
        for lane in 0..4 {
            if layout.bytes[lane] != 0 {
                assert_eq!(
                    read(&mut c, layout.offsets[lane], 2),
                    value,
                    "{pixel:?} lane {lane}"
                );
            }
        }
        c.buffers()
            .clear(Address::base(1), layout.total as usize)
            .unwrap();
    }
}
#[test]
fn stream_to_peer_and_virtual_mode_restoration() {
    let s = world();
    let mut c = bring_up(&s);
    let mut shot = job();
    c.buffers().write(Address::base(0), &[54, 77, 99]).unwrap();
    shot.destination = Target::Stream {
        format: Format::new(Pixel::Gray8),
        width: 96,
        height: 64,
    };
    c.submit(&s, shot).unwrap();
    assert_eq!(c.buffers().busy(), 1);
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.stream().len(), 6144);
        assert_eq!(m.stream()[1].bytes()[0], 77);
        assert_eq!(m.word(r::WRITE), 0);
        assert_eq!(m.word(r::OUTPUT_SELECT), 6);
    });
    shot.virtual_input = true;
    shot.destination = Target::Virtual(image(Pixel::Gray8, 1));
    c.submit(&s, shot).unwrap();
    s.run(c.wait(&s)).unwrap();
    let link = |base: Reg<u32>| Reg::new(base.offset + dma::VOTF_EN.offset);
    s.with_device(|m, _| {
        assert_eq!(m.word(link(r::READ_Y)), 1);
        assert_eq!(m.word(link(r::WRITE)), 3);
        assert_eq!(m.word(Reg::new(0x1c4c)), 0x40);
        assert_eq!(m.word(r::OUTPUT_SELECT), 1);
        assert_eq!(m.stream(), &[]);
    });
    c.submit(&s, job()).unwrap();
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(link(r::READ_Y)), 0);
        assert_eq!(m.word(link(r::WRITE)), 0);
        assert_eq!(m.word(Reg::new(0x1c4c)), 0);
    });
}
#[test]
fn opaque_block_surfaces_preserve_payload_and_headers() {
    let mut count = 0;
    for rev in REV {
        let s = world_with(rev);
        let mut c = host(&s, rev, rev.loader().is_some());
        for depth in [Depth::Eight, Depth::Ten] {
            for compression in [
                Compression::Lossless32,
                Compression::Bytes64,
                Compression::Bytes96,
                Compression::V27(V27::Quality32),
                Compression::V27(V27::Quality64),
                Compression::V27(V27::Footprint),
            ] {
                let f = Format::compressed(sbwc::Format { depth, compression });
                let Ok(layout) = f.layout(rev, 96, 64) else {
                    continue;
                };
                let plane = |n| Image::new(f, 96, 64, Storage::one(n));
                let bytes: Vec<u8> = (0..layout.total).map(|i| (i ^ 0x35) as u8).collect();
                c.buffers().write(Address::base(0), &bytes).unwrap();
                let shot = Job::new(321, plane(0), plane(1), Warp::Bypass);
                c.submit(&s, shot).unwrap();
                s.run(c.wait(&s)).unwrap();
                assert_eq!(read(&mut c, 0, bytes.len()), bytes, "{rev:?} {f:?}");
                c.buffers().clear(Address::base(1), bytes.len()).unwrap();
                let control = match compression {
                    Compression::Lossless32 => 1,
                    Compression::V27(V27::Quality64 | V27::Footprint) => 10,
                    _ => 2,
                };
                let quality = match compression {
                    Compression::Bytes64 | Compression::V27(V27::Footprint) => 2,
                    Compression::Bytes96 => 3,
                    _ => 0,
                };
                s.with_device(|m, _| {
                    for base in [r::READ_Y, r::READ_UV, r::WRITE] {
                        assert_eq!(m.word(Reg::new(base.offset + 4)), control);
                        assert_eq!(m.word(Reg::new(base.offset + 0x18)), quality);
                    }
                });
                count += 1;
            }
        }
    }
    assert_eq!(count, 22);
}
