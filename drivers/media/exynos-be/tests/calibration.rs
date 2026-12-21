//! IP apertures, direct writes and C-loader repeated ports.
mod common;

use common::*;
use exynos_be::{
    Bank, Block, Controller, Input, Invalid, Job, Lookup, Output, Ram, Stage, State, Table,
    regs::yuvp as r, rgbp, yuvp,
};
use exynos_be_model::{Error, Fault};

fn check_range(block: Block, start: usize, words: &[u32]) -> bool {
    Table { start, words }.check(block).is_ok()
}

#[test]
fn tuning_windows_stop_at_each_hole_and_port() {
    for (block, expected) in [(Block::Rgbp, 734), (Block::Mcfp, 485), (Block::Yuvp, 1640)] {
        let mut count = 0;
        for i in (0..0x10000).step_by(4) {
            let here = check_range(block, i, &[0]);
            if here {
                count += 1;
                assert!(i >= if block == Block::Mcfp { 0x5000 } else { 0x3000 });
                assert!(!check_range(block, i + 1, &[0]));
                assert!(!check_range(block, i, &[]));
            }
            assert_eq!(
                check_range(block, i, &[0, 0]),
                here && check_range(block, i + 4, &[0])
            );
        }
        assert_eq!(count, expected);
        assert!(!check_range(block, 0x10000, &[0]));
        assert!(!check_range(block, usize::MAX - 3, &[0]));
    }
    for (block, holes) in [
        (
            Block::Rgbp,
            &[0x3034, 0x303c, 0x3584, 0x3588, 0x358c, 0x3590][..],
        ),
        (
            Block::Mcfp,
            &[0x5c38, 0x5c3c, 0x5dc8, 0x5dcc, 0x5dd0, 0x5dd4, 0x5dd8],
        ),
        (
            Block::Yuvp,
            &[
                0x37e0, 0x37e4, 0x37e8, 0x5fac, 0x5fb0, 0x5fb4, 0x5fb8, 0x5fbc, 0x5fc0, 0x5fc4,
                0x5fc8, 0x5fcc,
            ],
        ),
    ] {
        for &hole in holes {
            assert!(!check_range(block, hole, &[0]));
        }
    }
}

#[test]
fn invalid_calibration_never_reaches_hardware() {
    let s = world(Block::Rgbp);
    let mut c = host::<0>(&s, 0, true);
    let f = rgbp::Frame::new(square(), rgbp::Order::Grbg, Output::Live);
    let before = s.records().len();
    let overlong = vec![0; 1652];
    for words in [&[][..], &[1], &[1, 0x8000], &[0x1_0000, 0], &overlong] {
        let lookup = Lookup {
            ram: Ram::Shading,
            bank: Bank::B,
            words,
        };
        let job = Job {
            lookups: &[lookup],
            ..Job::new(42, Stage::Rgbp(&f))
        };
        let err = Invalid::Tuning(0x3590);
        assert_eq!(job.loader_bytes(), Err(err.into()));
        assert_eq!(c.submit(&s, job), Err(err.into()));
    }
    for ram in [Ram::Tone, Ram::Face] {
        let mut l = Lookup {
            ram,
            bank: Bank::A,
            words: &[u32::MAX],
        };
        l.check(Block::Yuvp).unwrap();
        for b in [Block::Rgbp, Block::Mcfp] {
            assert!(l.check(b).is_err());
        }
        let too_long = vec![0; 2561];
        l.words = &too_long;
        assert!(l.check(Block::Yuvp).is_err());
        l.words = &[];
        assert!(l.check(Block::Yuvp).is_err());
    }
    assert_eq!(s.records().len(), before);
    assert_eq!(c.pending(), None);
}

#[test]
fn full_tables_are_streamed_in_order_to_each_bank() {
    for loader in [false, true] {
        for ram in [Ram::Shading, Ram::Tone, Ram::Face] {
            let block = ram.block();
            let s = world(block);
            let rgbp = rgbp::Frame::new(square(), rgbp::Order::Grbg, Output::Live);
            let yuvp = yuvp::Frame::new(square(), Input::Live, Output::Live);
            let stage = match ram {
                Ram::Shading => Stage::Rgbp(&rgbp),
                _ => Stage::Yuvp(&yuvp),
            };
            let mut data: Vec<_> = (0..ram.capacity() as u32)
                .map(|i| {
                    if ram == Ram::Shading {
                        i * 19
                    } else {
                        u32::MAX - i * 19
                    }
                })
                .collect();
            let other = &[8, 7, 6, 5];
            let job = Job {
                lookups: &[
                    Lookup {
                        ram,
                        bank: Bank::A,
                        words: other,
                    },
                    Lookup {
                        ram,
                        bank: Bank::B,
                        words: &data,
                    },
                ],
                ..Job::new(22, stage)
            };
            let mut c = Controller::new(
                s.mmio(),
                cfg(block),
                [],
                loader.then(|| arena(&s, job.loader_bytes().unwrap())),
            )
            .unwrap();
            s.run(c.start(&s)).unwrap();
            feed(&s, square(), 24);
            render(&s, &mut c, job);
            s.with_device(|m, _| {
                assert_eq!(m.lookup(ram, Bank::A), other);
                assert_eq!(m.lookup(ram, Bank::B), data);
                assert!(m.take_output().is_some());
            });
            let head = [0x7fff, 0x2345];
            let update = Job {
                lookups: &[Lookup {
                    ram,
                    bank: Bank::B,
                    words: &head,
                }],
                ..Job::new(23, stage)
            };
            feed(&s, square(), 47);
            render(&s, &mut c, update);
            data[..head.len()].copy_from_slice(&head);
            s.with_device(|m, _| {
                assert_eq!(m.lookup(ram, Bank::A), other);
                assert_eq!(m.lookup(ram, Bank::B), data);
            });
        }
    }
}

#[test]
fn shared_selector_does_not_alias_tables_and_a_missed_trigger_faults() {
    for loader in [false, true] {
        let s = world(Block::Yuvp);
        let mut c = host::<0>(&s, 0, loader);
        let f = yuvp::Frame::new(square(), Input::Live, Output::Live);
        let entries = [
            Lookup {
                ram: Ram::Tone,
                bank: Bank::B,
                words: &[0xffab_0000, 3, 4],
            },
            Lookup {
                ram: Ram::Face,
                bank: Bank::B,
                words: &[5, 6, 7, 0x32],
            },
        ];
        let job = Job {
            lookups: &entries,
            ..Job::new(37, Stage::Yuvp(&f))
        };
        feed(&s, square(), 77);
        render(&s, &mut c, job);
        s.with_device(|m, _| {
            for t in entries {
                assert_eq!(m.lookup(t.ram, t.bank), t.words);
            }
            m.inject(Fault::Discard(r::FACE_PORT.at(3, 4)));
        });
        feed(&s, square(), 88);
        c.submit(&s, Job { id: 38, ..job }).unwrap();
        assert!(s.run(c.wait(&s)).is_err());
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| assert_eq!(m.error(), Some(Error::Register)));
    }
}
