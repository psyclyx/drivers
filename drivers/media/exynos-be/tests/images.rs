//! Live and DMA images, independent bitstream and side-map oracles.
mod common;
use blit::{Address, Engine, Storage};
use blit_model::Sample;
use common::*;
use exynos_be::{
    Block, Image, Input, Job, Output, Packing, Size, Stage, Table, mcfp,
    regs::{rgbp as r, yuvp as y},
    rgbp::{self, Order},
    yuvp,
};

const FORMATS: [Packing; 7] = [
    Packing::Bits8,
    Packing::Packed10,
    Packing::Msb10,
    Packing::Lsb10,
    Packing::Packed12,
    Packing::Msb12,
    Packing::Lsb12,
];

fn encoded(packing: Packing, samples: &[u16]) -> Vec<u8> {
    let bits = packing.precision();
    let mask = (1 << bits) - 1;
    let step = if packing.packed() { bits } else { 16 };
    let offset = if matches!(packing, Packing::Msb10 | Packing::Msb12) {
        16 - bits
    } else {
        0
    };
    let mut row = vec![0; (samples.len() * step as usize).div_ceil(8)];
    for (i, &component) in samples.iter().enumerate() {
        let level = (u32::from(component) * mask + 32767) / 65535;
        for j in 0..bits {
            let bit = i * step as usize + (j + offset) as usize;
            row[bit / 8] |= (((level >> j) & 1) as u8) << (bit % 8);
        }
    }
    row
}

#[test]
fn rgbp_writeback_covers_all_packing_modes_and_rows() {
    let s = world(Block::Rgbp);
    let mut c = host::<2>(&s, 4096, true);
    let size = Size::new(18, 16).unwrap();
    for (i, packing) in FORMATS.into_iter().enumerate() {
        let image = Image::new(0, packing);
        let frame = rgbp::Frame::new(size, Order::Gbrg, Output::Both(image));
        let job = Job::new(i as u16, Stage::Rgbp(&frame));
        c.buffers().clear(Address::base(0), 4096).unwrap();
        feed(&s, size, 137);
        render(&s, &mut c, job);
        let y = encoded(packing, &[137 * 257; 18]);
        let uv = encoded(packing, &[32768; 18]);
        let pitch = packing.pitch(size);
        for row in [0, 4, 15] {
            assert_eq!(read(&mut c, 0, row * pitch, y.len()), y);
            assert_eq!(read(&mut c, 0, (16 + row) * pitch, uv.len()), uv);
            let padding = pitch as usize - y.len();
            assert_eq!(
                read(&mut c, 0, row * pitch + y.len() as u32, padding),
                vec![0; padding]
            );
        }
        s.with_device(|m, _| {
            assert_eq!(m.word(r::WRITE), 1);
            assert_eq!(m.word(r::WRITE.at(4, 4)), packing as u32);
            assert_eq!(m.word(r::DEMOSAIC_ORDER), 3);
            assert_eq!(m.word(r::REDUCE.at(1, 4)), 1 << 20);
            assert_eq!(m.word(r::SCALER), 0x101);
            assert_eq!(m.transfers().len(), 2);
            let live = m.take_output().unwrap();
            assert_eq!(
                live.pixels,
                vec![Sample([137 * 257, 32768, 32768, 65535]); 18 * 16]
            );
        });
    }
}

#[test]
fn bayer_orders_select_the_same_red_photosites() {
    let s = world(Block::Rgbp);
    let mut c = host::<0>(&s, 0, false);
    for (order, red) in [
        (Order::Rggb, 0),
        (Order::Grbg, 1),
        (Order::Bggr, 3),
        (Order::Gbrg, 2),
    ] {
        let mosaic = core::array::from_fn::<_, 256, _>(|i| {
            if 2 * ((i / 16) % 2) + i % 2 == red {
                65535
            } else {
                0
            }
        });
        let frame = rgbp::Frame::new(square(), order, Output::Live);
        s.with_device(|m, _| m.feed_bayer(16, 16, &mosaic).unwrap());
        render(&s, &mut c, Job::new(4, Stage::Rgbp(&frame)));
        let pixels = s.with_device(|m, _| m.take_output().unwrap().pixels);
        assert!(pixels.iter().all(|s| s.bytes() == [76, 85, 255, 255]));
    }
}

#[test]
fn current_frame_memory_input_decodes_split_planes_and_word_alignment() {
    let s = world(Block::Mcfp);
    let mut c = host::<2>(&s, 1024, false);
    let size = Size::new(18, 16).unwrap();
    for packing in FORMATS {
        let storage = Storage::Split([
            Address::base(1),
            Address::base(0),
            Address::base(0),
            Address::base(0),
        ]);
        let image = Image { storage, packing };
        let y = core::array::from_fn::<_, 18, _>(|i| i as u16 * 3000);
        let uv = core::array::from_fn::<_, 18, _>(|i| if i % 2 == 0 { 30000 } else { 63000 });
        let pitch = packing.pitch(size);
        c.buffers()
            .write(Address::new(1, 15 * pitch), &encoded(packing, &y))
            .unwrap();
        c.buffers()
            .write(Address::new(0, 15 * pitch), &encoded(packing, &uv))
            .unwrap();
        let frame = mcfp::Frame::new(size, Input::Memory(image));
        let done = render(&s, &mut c, Job::new(8, Stage::Mcfp(&frame)));
        assert_eq!((done.events.readers, done.events.writers), (3, 0));
        let pixels = s.with_device(|m, _| m.take_output().unwrap().pixels);
        let tolerance = 32768 / ((1u32 << packing.precision()) - 1) + 1;
        for (i, sample) in pixels[270..].iter().enumerate() {
            for (actual, ideal) in sample.0.into_iter().zip([y[i], 30000, 63000, 65535]) {
                assert!(u32::from(actual.abs_diff(ideal)) <= tolerance);
            }
        }
    }
}

#[test]
fn yuvp_consumes_all_side_inputs_and_clears_them_on_the_next_frame() {
    use yuvp::{Consumers, Distribution, Histogram, Segmentation};
    let s = world(Block::Yuvp);
    let mut c = host::<5>(&s, 4096, true);
    let src = Image::new(0, Packing::Bits8);
    let dst = Image::new(1, Packing::Bits8);
    let plain = yuvp::Frame::new(square(), Input::Memory(src), Output::Both(dst));
    let frame = yuvp::Frame {
        segmentation: Some(Segmentation {
            at: Address::base(2),
            width: 7,
            rows: 5,
            consumers: Consumers::NOISE | Consumers::COLOR | Consumers::SHARPEN,
        }),
        drc: Some(Distribution {
            at: Address::base(3),
            columns: 5,
            rows: 4,
            dual: true,
        }),
        histogram: Some(Histogram {
            at: Address::base(4),
            rows: 3,
        }),
        ..plain
    };
    let data = (0..=255u8).chain([91; 256]).collect::<Vec<_>>();
    c.buffers().write(Address::base(0), &data).unwrap();
    let mut job = Job::new(13, Stage::Yuvp(&frame));
    job.tables = &[Table {
        start: y::SHARPEN_SEG.offset,
        words: &[3],
    }];
    c.submit(&s, job).unwrap();
    assert_eq!(c.buffers().busy(), 31);
    finish(&s, &mut c);
    assert_eq!(read(&mut c, 1, 0, 512), data);
    s.with_device(|m, _| {
        let transfers = m.transfers();
        assert_eq!(transfers.len(), 8);
        let fetch = |gate| transfers.iter().find(|t| t.gate == gate).unwrap();
        assert_eq!(fetch(y::SEGMENT).memory.len, 35);
        assert_eq!(fetch(y::DRC).memory.len, 80);
        assert_eq!(fetch(y::DRC).memory, fetch(y::DRC.at(1, 0x200)).memory);
        assert_eq!(fetch(y::HIST).memory.len, 3072);
        assert_eq!(m.word(y::DEMUX), 0x70103);
        assert_eq!(m.word(y::SHARPEN_SEG), 7);
        assert_eq!(m.word(y::CLAHE_BYPASS), 0);
        assert_eq!(
            m.take_output().unwrap().pixels[127].bytes(),
            [127, 91, 91, 255]
        );
    });
    render(&s, &mut c, Job::new(14, Stage::Yuvp(&plain)));
    s.with_device(|m, _| {
        assert_eq!(m.transfers().len(), 4);
        for gate in [
            y::SEGMENT,
            y::DRC,
            y::DRC.at(1, 0x200),
            y::HIST,
            y::SHARPEN_SEG,
            y::CCM_SEG,
            y::NR_SEG,
        ] {
            assert_eq!(m.word(gate), 0);
        }
        assert_eq!(m.word(y::CLAHE_BYPASS), 1);
        assert_eq!(m.word(y::DEMUX), 0x103);
    });
}

proptest::proptest! {
    #[test]
    fn uniform_site_levels_reach_the_last_word(
        w in 8u32..=16, h in 8u32..=16, value in 0u16..=u16::MAX,
        i in 0usize..FORMATS.len(), order in 0u32..4, loader in proptest::bool::ANY)
    {
        let size=Size::new(2*w,2*h).unwrap();
        let s=world(Block::Rgbp);
        let packing=FORMATS[i];
        let image=Image::new(0,packing);
        let frame=rgbp::Frame::new(size,Order::from_raw(order).unwrap(),Output::Memory(image));
        let mut c=host::<1>(&s,4096,loader);
        s.with_device(|m,_|m.feed_bayer(2*w,2*h,&vec![value;(4*w*h) as usize]).unwrap());
        render(&s,&mut c,Job::new(value,Stage::Rgbp(&frame)));
        let y=encoded(packing,&vec![value;(w*2) as usize]);
        let pitch=packing.pitch(size);
        proptest::prop_assert_eq!(read(&mut c,0,(2*h-1)*pitch,y.len()),y);
    }
}
