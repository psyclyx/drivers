//! Temporal references, motion maps and history update gates.
mod common;
use blit::{Address, Engine};
use common::*;
use exynos_be::{
    Block, Image, Input, Job, Output, Packing, Size, Stage,
    mcfp::{Distribution, Frame, Mode, Motion, Weights},
    regs::mcfp as r,
};

#[test]
fn prepare_first_normal_and_skip_keep_independent_references() {
    for weights in [Weights::Nibbles, Weights::Bytes] {
        let s = world(Block::Mcfp);
        let mut c = host::<4>(&s, 2048, true);
        let a = Image::new(0, Packing::Bits8);
        let b = Image::new(1, Packing::Bits8);
        let (wa, wb) = (Address::base(2), Address::base(3));
        let size = Size::new(18, 16).unwrap();
        let mut frame = Frame {
            mode: Mode::Prepare,
            output: Output::Both(a),
            weights,
            ..Frame::new(size, Input::Live)
        };
        for (index, luma, expect, readers, writers) in [
            (0, 60, 60, 0, 3),
            (1, 120, 90, 0x3c0, 7),
            (2, 150, 110, 0x7c0, 7),
            (3, 190, 130, 0x7c0, 0),
        ] {
            match index {
                1 => {
                    frame.mode = Mode::First {
                        previous: a,
                        update: wb,
                    };
                    frame.output = Output::Both(b);
                }
                2 => {
                    frame.mode = Mode::Normal {
                        previous: b,
                        weights: wb,
                        update: Some(wa),
                    };
                    frame.output = Output::Both(a);
                }
                3 => {
                    frame.mode = Mode::Normal {
                        previous: a,
                        weights: wa,
                        update: None,
                    };
                    frame.output = Output::Live;
                }
                _ => {}
            }
            feed(&s, size, luma);
            let done = render(&s, &mut c, Job::new(index, Stage::Mcfp(&frame)));
            assert_eq!(
                (done.events.readers, done.events.writers),
                (readers, writers)
            );
            let live = s.with_device(|m, _| m.take_output().unwrap());
            assert!(live.pixels.iter().all(|sample| sample.bytes()[0] == expect));
        }
        // The fourth frame left both reference sets untouched.
        assert_eq!(read(&mut c, 0, 0, 18), [110; 18]);
        assert_eq!(read(&mut c, 1, 0, 18), [90; 18]);
        if weights == Weights::Nibbles {
            assert_eq!(read(&mut c, 2, 7 * 16, 6), [0x33, 0x33, 0x33, 0x33, 3, 0]);
            assert_eq!(read(&mut c, 3, 0, 6), [0x22, 0x22, 0x22, 0x22, 2, 0]);
        } else {
            assert_eq!(read(&mut c, 2, 7 * 16, 9), [3; 9]);
            assert_eq!(read(&mut c, 3, 0, 9), [2; 9]);
        }
        // Every history gate must close on bypass.
        let bypass = Frame::new(size, Input::Live);
        feed(&s, size, 80);
        render(&s, &mut c, Job::new(4, Stage::Mcfp(&bypass)));
        s.with_device(|m, _| {
            assert_eq!(m.word(r::MIXER), 0);
            assert_eq!(m.transfers(), &[]);
        });
    }
}

#[test]
fn every_reader_and_writer_enabled_with_motion_and_drc() {
    let s = world(Block::Mcfp);
    let mut c = host::<9>(&s, 9824, false);
    let size = Size::new(66, 34).unwrap();
    let motion = Motion {
        at: Address::base(4),
        x: 1,
        y: 1,
    };
    let current = Address::base(5);
    let previous = Address::base(6);
    let frame = Frame {
        output: Output::Memory(Image::new(2, Packing::Packed10)),
        mode: Mode::Normal {
            previous: Image::new(1, Packing::Packed10),
            weights: Address::base(7),
            update: Some(Address::base(8)),
        },
        motion: Some(motion),
        drc: Some(Distribution { current, previous }),
        saturation: Some(Address::base(3)),
        ..Frame::new(size, Input::Memory(Image::new(0, Packing::Msb12)))
    };
    assert_eq!(motion.plane(size).unwrap().bytes(), 16);
    assert_eq!(Distribution::plane(size).bytes(), 96);
    assert_eq!(frame.saturation_plane().bytes(), 16 * 34);
    let ticket = c.submit(&s, Job::new(55, Stage::Mcfp(&frame))).unwrap();
    assert_eq!(c.buffers().busy(), 0x1ff);
    assert_eq!(
        c.buffers().write(Address::base(4), &[0]),
        Err(blit::Error::Busy)
    );
    let done = finish(&s, &mut c);
    assert_eq!(done.ticket, ticket);
    assert_eq!(done.events.readers, 0x7ff);
    assert_eq!(done.events.writers, 7);
    assert_eq!(c.buffers().busy(), 0);
    s.with_device(|m, _| {
        assert!(m.take_output().is_none());
        let tx = m.transfers();
        assert_eq!(tx.len(), 14);
        let transfer = |reg| tx.iter().find(|t| t.gate == reg).unwrap();
        for i in 0..2 {
            assert_eq!(
                transfer(r::PREVIOUS.at(i, 0x200)).memory,
                transfer(r::PREVIOUS.at(i + 2, 0x200)).memory
            );
        }
        assert_eq!(transfer(r::READ).pitch, 144);
        assert_eq!(transfer(r::MOTION).pitch, 8);
        assert_eq!(transfer(r::DRC).memory.len, 96);
        assert_eq!(transfer(r::UPDATE).pitch, 48);
        assert_eq!(m.word(r::GEOMETRY.at(7, 4)), 5);
        assert_eq!(m.word(r::GEOMETRY.at(8, 4)), 0x0002_0002);
        assert_eq!(m.word(r::GEOMETRY.at(9, 4)), 0x0003_0003);
        assert_eq!(m.word(r::FUSION.at(1, 4)), 0x0011_0042);
        assert_eq!(m.word(r::SHIFT_IN.at(1, 4)), 2);
    });
}

#[test]
fn motion_changes_the_reference_used_at_pixel_edges() {
    let s = world(Block::Mcfp);
    let mut c = host::<4>(&s, 512, true);
    let size = square();
    let frame = Frame {
        mode: Mode::First {
            previous: Image::new(0, Packing::Bits8),
            update: Address::base(2),
        },
        motion: Some(Motion {
            at: Address::base(3),
            x: 0,
            y: 0,
        }),
        output: Output::Memory(Image::new(1, Packing::Bits8)),
        ..Frame::new(size, Input::Live)
    };
    let luma = (0..=255).collect::<Vec<_>>();
    c.buffers().write(Address::base(0), &luma).unwrap();
    c.buffers()
        .write(Address::base(3), &[254, 255, 1, 0])
        .unwrap();
    feed(&s, size, 0);
    render(&s, &mut c, Job::new(33, Stage::Mcfp(&frame)));
    assert_eq!(read(&mut c, 1, 0, 5), [8, 8, 8, 9, 9]);
    assert_eq!(read(&mut c, 1, 240, 3), [120; 3]);
}

#[test]
fn prepare_packed_precision_does_not_leak_on_bypass() {
    let s = world(Block::Mcfp);
    let mut c = host::<1>(&s, 1024, true);
    for (packing, shift) in [
        (Packing::Bits8, 4),
        (Packing::Packed10, 2),
        (Packing::Packed12, 0),
    ] {
        let frame = Frame {
            mode: Mode::Prepare,
            output: Output::Memory(Image::new(0, packing)),
            weights: Weights::Nibbles,
            ..Frame::new(square(), Input::Live)
        };
        feed(&s, square(), 255);
        render(&s, &mut c, Job::new(7, Stage::Mcfp(&frame)));
        s.with_device(|m, _| {
            for base in [0, 4] {
                assert_eq!(m.word(r::SHIFT_IN.at(base, 4)), u32::from(shift == 0));
                assert_eq!(m.word(r::SHIFT_IN.at(base + 1, 4)), shift);
                assert_eq!(m.word(r::SHIFT_IN.at(base + 3, 4)), 4);
            }
        });
        assert_eq!(read(&mut c, 0, 0, 16), [255; 16]);
    }
}
