//! Composite resolution, resident metadata, PWLE and live table snapshots.
mod common;
use cirrus_dsp::{Coefficients, Space};
use cirrus_dsp_model::image::Tuning;
use common::{Files, set};
use cs40l26::{
    Error, Invalid, Wave,
    wave::{
        self, Banks, Open, Section, Table,
        pwle::{Features, Point, Program},
    },
};
use cs40l26_model::image::{ROOT, VIBE, x};
use proptest::prelude::*;

fn words(w: &[u32]) -> Vec<u8> {
    w.iter().flat_map(|v| v.to_be_bytes()).collect()
}
const EMPTY: Section = Section::delay(0);
const ZERO: Point = Point::level(0, 0, 120);
const PROGRAM: Program<'static> = Program {
    features: Features::BUZZ.with(Features::DVL),
    startup: 8,
    points: &[
        Point {
            target: Some(0x00ab_cde5),
            ..Point::level(0, -1024, 600)
        },
        Point {
            chirp: true,
            ..Point::level(16, 2047, 800)
        },
        Point::braking(20, 120),
    ],
};

#[test]
fn pwle_format() {
    let mut scratch = [ZERO; 3];
    let mut dst = [0x55; 60];
    let size = PROGRAM.size().unwrap();
    assert_eq!(size, 52);
    assert!(PROGRAM.write(&mut dst[..size - 1]).is_err());
    assert_eq!(dst, [0x55; 60]);
    let raw = PROGRAM.write(&mut dst).unwrap();
    assert_eq!(
        raw,
        words(&[
            0x0082_000c,
            3,
            10,
            0x0080_0050,
            0,
            0x0030_000c,
            0x2583,
            0x000a_bcde,
            0x0050_0107,
            0x00ff_3209,
            0x0140,
            0x0785,
            0,
        ])
    );
    wave::validate(raw).unwrap();
    assert_eq!(Program::parse(raw, &mut scratch).unwrap(), PROGRAM);
    assert!(Program::parse(raw, &mut [ZERO; 2]).is_err());
    for n in 0..size {
        assert!(Program::parse(&raw[..n], &mut scratch).is_err());
    }
    for (i, v) in [
        (1, 8),
        (3, 10),
        (7, 4),
        (11, 9),
        (15, 16),
        (16, 1),
        (21, 0),
        (27, 2),
        (29, 0xf0),
        (41, 0x10),
        (51, 1),
    ] {
        let mut bad = raw.to_vec();
        bad[i] = v;
        assert!(Program::parse(&bad, &mut scratch).is_err(), "byte {i}");
    }
    assert_eq!(&dst[size..], &[0x55; 8]);
}
#[test]
fn envelope_limits() {
    let mut dst = [0xaa; 1600];
    let mut scratch = [ZERO; 127];
    let long = [Point {
        target: Some(0x00ff_ffff),
        ..Point::level(1, -2048, 4095)
    }; 128];
    let valid = Program {
        points: &long[..127],
        ..PROGRAM
    };
    assert_eq!(valid.size(), Ok(4 * (6 + 127 * 3)));
    let value = valid.write(&mut dst).unwrap();
    assert_eq!(Program::parse(value, &mut scratch).unwrap(), valid);
    for p in [
        Point::level(0, -2049, 120),
        Point::level(0, 2048, 120),
        Point::level(0, 12, 0),
        Point::level(0, 12, 4096),
        Point {
            target: Some(1 << 24),
            ..ZERO
        },
    ] {
        assert!(
            Program {
                points: &[p],
                ..PROGRAM
            }
            .size()
            .is_err()
        );
    }
    assert!(
        Program {
            points: &long,
            ..PROGRAM
        }
        .size()
        .is_err()
    );
    assert!(
        Program {
            points: &[Point::level(65535, 0, 120); 33],
            ..PROGRAM
        }
        .size()
        .is_err()
    );
    assert!(
        Program {
            points: &[ZERO],
            startup: 0,
            ..PROGRAM
        }
        .size()
        .is_err()
    );
    assert!(
        Program {
            startup: u32::MAX,
            ..PROGRAM
        }
        .size()
        .is_err()
    );
}

fn resident() -> Vec<u8> {
    words(&[
        0,
        0,
        0,
        8,
        10,
        1,
        0x0004_000c,
        11,
        1,
        0x00ff_ffff,
        80,
        0x0040_0000,
        0x0002_0100,
        0x0123,
        0x0001_0103,
        157,
        0x00ff_ffff,
    ])
}
#[test]
fn bounded_resident_table() {
    let raw = resident();
    let table = Table::ram(&raw).unwrap();
    assert_eq!(table.count(), 3);
    assert!(table.entry(0).is_err());
    assert!(table.entry(3).is_err());
    assert_eq!(table.entry(1).unwrap().samples(), Ok(Some(80)));
    assert_eq!(table.entry(2).unwrap().samples(), Ok(None));
    assert_eq!(table.braking_ms(1), Ok(None));
    assert_eq!(table.braking_ms(2), Ok(Some(19)));
    assert!(Table::rom(&raw).is_err());
    for n in 0..raw.len() {
        assert!(Table::ram(&raw[..n]).is_err());
    }
    for (i, v) in [
        (4, 9),
        (7, 9999),
        (8, 40),
        (9, 0),
        (12, 0x0002_1100),
        (14, 0x0001_0203),
        (16, 0),
    ] {
        let mut bad = raw.clone();
        bad[4 * i..4 * i + 4].copy_from_slice(&u32::to_be_bytes(v));
        assert!(Table::ram(&bad).is_err(), "word {i}");
    }
}
#[test]
fn open_metadata() {
    let mut data = words(&[
        12,
        4,
        1,
        0x00ff_ffff,
        80,
        0x0004_000c,
        6,
        1,
        0x0001_0103,
        160,
        0x00ff_ffff,
        123,
    ]);
    let view = Open::parse(&data, 2).unwrap();
    assert_eq!(view.braking_ms(0), Ok(None));
    assert_eq!(view.braking_ms(1), Ok(Some(20)));
    assert_eq!(view.entry(1).unwrap().samples(), Ok(Some(123)));
    assert!(view.entry(2).is_err());
    assert!(Open::parse(&data, 1).is_err());
    for n in 0..data.len() {
        assert!(Open::parse(&data[..n], 2).is_err());
    }
    data[27] = 5;
    assert!(Open::parse(&data, 2).is_err());
}

#[test]
fn resolve_composite_from_loaded_images() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let mut rom = [0; wave::ROM_BYTES];
    s.run(c.read_rom(&mut io, &s, &mut rom)).unwrap();
    let mut tuning = Tuning::new(ROOT.version);
    tuning.add(VIBE, Space::X, 128, &resident());
    let bytes = tuning.bytes();
    let file = Coefficients::parse(&bytes).unwrap();
    s.run(c.replace_table(&mut io, &s, file)).unwrap();
    let table = c.ram_table(file, Space::X).unwrap();
    assert_eq!(table.braking_ms(2), Ok(Some(19)));
    assert!(c.ram_table(file, Space::Y).is_err());
    assert!(c.ram_table(file, Space::PackedX).is_err());
    let banks = Banks::default().with(Table::rom(&rom).unwrap()).with(table);
    let parent = Section {
        rom: true,
        index: 2,
        amplitude: 50,
        delay_ms: 4,
        ..EMPTY
    };
    let tail = Section {
        rom: false,
        index: 2,
        amplitude: 100,
        delay_ms: 1,
        duration: Some(12),
        ..EMPTY
    };
    let mut work = [EMPTY; 3];
    let list = banks.expand(&[parent, tail], &mut work).unwrap();
    assert_eq!(
        list,
        &[
            Section {
                rom: true,
                index: 1,
                amplitude: 50,
                samples: Some(80),
                ..EMPTY
            },
            Section::delay(4),
            Section {
                samples: None,
                ..tail
            },
        ]
    );
    let mut out = [0; 60];
    let data = banks
        .compose(&[parent, tail], 1, &mut work, &mut out)
        .unwrap();
    assert_eq!(&data[12..20], words(&[0x0080_0120, 0x0301]));
    let input = words(&[
        0x0201,
        0x0032_0200,
        0x0040_0004,
        0x0064_0200,
        0x0080_0001,
        12,
    ]);
    assert_eq!(banks.custom(&input, &mut work, &mut [0; 60]).unwrap(), data);
    assert_eq!(s.run(c.upload(&mut io, &s, data)), Ok(Wave::Open(0)));
    for bad in [
        Section {
            duration: Some(1),
            ..parent
        },
        Section {
            repeat: 3,
            ..parent
        },
        Section {
            duration: None,
            ..tail
        },
        Section { index: 3, ..tail },
    ] {
        assert!(banks.expand(&[bad], &mut work).is_err());
    }
    assert!(banks.expand(&[parent, tail], &mut work[..2]).is_err());
    assert!(banks.custom(&input[..16], &mut work, &mut out).is_err());
}

#[test]
fn no_recursion_and_loop_splicing() {
    let mut source = [
        0,
        0,
        0,
        8,
        10,
        1,
        10,
        11,
        6,
        255,
        10,
        0x0080_0028,
        0x0200,
        0x0001_01ff,
        0,
        0x0033_0101,
        0,
    ];
    let mut scratch = [EMPTY; 5];
    let parent = Section {
        index: 2,
        amplitude: 50,
        ..EMPTY
    };
    let table = words(&source);
    let banks = Banks::default().with(Table::ram(&table).unwrap());
    let flat = banks.expand(&[parent], &mut scratch).unwrap();
    assert_eq!((flat[0].amplitude, flat[1].amplitude), (1, 26));
    assert_eq!(wave::length(flat, 0), Ok(40));
    let begin = Section {
        repeat: 255,
        ..Section::delay(1)
    };
    assert!(
        banks
            .expand(
                &[begin, parent, Section { repeat: 1, ..EMPTY }],
                &mut scratch
            )
            .is_err()
    );
    for (i, v) in [(12, 0x0201), (13, 0x0001_02ff), (15, 0x0033_0100)] {
        let old = source[i];
        source[i] = v;
        let raw = words(&source);
        let bad = Banks::default().with(Table::ram(&raw).unwrap());
        let mut out = [0xaa; 40];
        assert!(bad.compose(&[parent], 0, &mut scratch, &mut out).is_err());
        assert_eq!(out, [0xaa; 40]);
        source[i] = old;
    }
}

#[test]
fn readback_tracks_deletion() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let mut memory = [0; 128];
    assert_eq!(s.run(c.read_open(&mut io, &s, &mut [])).unwrap().count(), 0);
    let mut composite = [0; 40];
    let first = wave::composite(&[Section::delay(3)], 0, &mut composite).unwrap();
    let mut pwle = [0; 60];
    let second = PROGRAM.write(&mut pwle).unwrap();
    s.run(c.upload(&mut io, &s, first)).unwrap();
    s.run(c.upload(&mut io, &s, second)).unwrap();
    assert!(matches!(
        s.run(c.read_open(&mut io, &s, &mut [0; 12])),
        Err(Error::Invalid(Invalid::Space))
    ));
    let open = s.run(c.read_open(&mut io, &s, &mut memory)).unwrap();
    assert_eq!(open.entry(0).unwrap().data, &first[12..]);
    assert!(open.braking_ms(0).is_err());
    assert_eq!(open.entry(1).unwrap().data, &second[12..]);
    s.run(c.erase(&mut io, &s, 0)).unwrap();
    let open = s.run(c.read_open(&mut io, &s, &mut memory)).unwrap();
    assert_eq!(open.count(), 1);
    assert_eq!(open.entry(0).unwrap().data, &second[12..]);
    set(&s, x(VIBE, 9), 0);
    assert!(s.run(c.read_open(&mut io, &s, &mut memory)).is_err());
    set(&s, x(VIBE, 9), 65535);
    assert!(s.run(c.read_open(&mut io, &s, &mut memory)).is_err());
}

proptest! {
    #[test]
    fn all_endpoint_fields(points in prop::collection::vec(
        (0..1024_u16,-2048..=2047_i16,1..=4095_u16,any::<bool>(),any::<bool>(),prop::option::of(0..1_u32<<24)),1..50)){
        let points:Vec<_>=points.into_iter().map(|(quarters,amplitude,frequency,chirp,brake,target)|Point{quarters,amplitude,frequency,chirp,brake,target}).collect();
        let program=Program{points:&points,..PROGRAM};
        let mut dst=[0;800];
        let mut scratch=[ZERO;50];
        let raw=program.write(&mut dst).unwrap();
        prop_assert_eq!(program.size(),Ok(raw.len()));
        prop_assert_eq!(Program::parse(raw,&mut scratch).unwrap(),program);
        prop_assert_eq!(Open::parse(raw,1).unwrap().entry(0).unwrap().data,&raw[12..]);
    }
    #[test]
    fn parsers(raw in prop::collection::vec(0u32..=0x00ff_ffff,0..72)){
        let data=words(&raw);
        let _=Table::ram(&data);
        let _=Open::parse(&data,1);
        let _=Program::parse(&data,&mut [ZERO;8]);
        let _=Banks::default().custom(&data,&mut [EMPTY;8],&mut [0;120]);
    }
}
