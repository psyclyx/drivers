//! Instruction vectors and malformed streams.
use cdm::{
    Builder, Command as C, Composite, Decoder, Dmi, Error, Interrupt, Span, decode, validate, words,
};

#[test]
fn register_and_fifo_words() {
    let commands = [
        C::Base(0x38000),
        C::Continuous {
            offset: 0x14,
            values: &[0x40, 0x42, 0x44],
        },
        C::Random(&[[0x80, 0xabcd], [0x24, 0x1234]]),
        C::Irq(Interrupt::Fifo {
            index: 2,
            tag: 0x91,
        }),
    ];
    let expected = [
        0x0803_8000,
        0x0300_0003,
        0x14,
        0x40,
        0x42,
        0x44,
        0x0400_0002,
        0x80,
        0xabcd,
        0x24,
        0x1234,
        0x0600_0005,
        0x0091_0000,
    ];
    let mut dst = [0; 13];
    let mut b = Builder::new(&mut dst);
    assert!(b.is_empty());
    assert_eq!(words(&commands), Ok(13));
    b.extend(&commands).unwrap();
    assert_eq!(b.len(), 13);
    assert_eq!(b.remaining(), 0);
    assert_eq!(b.finish(), &expected);
    assert_eq!(validate(&dst), Ok(4));
    assert_eq!(
        Decoder::new(&dst).collect::<Result<Vec<_>, _>>().unwrap(),
        commands
    );
}

#[test]
fn dmi_and_indirect_use_inclusive_lengths() {
    let src = Span::new(0x0100_0000, 65536).unwrap();
    let mut dst = [0; 3];
    for (mode, opcode) in [(Dmi::Native, 1), (Dmi::Word, 10), (Dmi::Double, 11)] {
        let c = C::Dmi {
            mode,
            offset: 0x3ac,
            select: 0x18,
            source: src,
        };
        assert_eq!(c.encode(&mut dst), Ok(3));
        assert_eq!(dst, [opcode << 24 | 0xffff, 0x0100_0000, 0x1800_03ac]);
        assert_eq!(decode(&dst), Ok((c, &[][..])));
    }
    let src = Span::new(0xffff_fffc, 4).unwrap();
    let c = C::Indirect(src);
    assert_eq!(c.encode(&mut dst), Ok(2));
    assert_eq!(&dst[..2], &[0x0500_0003, 0xffff_fffc]);
    assert_eq!(decode(&dst), Ok((c, &dst[2..])));
    assert_eq!(
        C::Dmi {
            mode: Dmi::Double,
            offset: 0,
            select: 0,
            source: src
        }
        .words(),
        Err(Error::Length)
    );
    assert_eq!(Span::new(0xffff_fffc, 8), Err(Error::Address));
    assert_eq!(Span::new(0, 0x10004), Err(Error::Length));
    assert_eq!(Span::new(2, 16), Err(Error::Address));
}

#[test]
fn waits_and_clears() {
    let commands = [
        C::Composite {
            op: Composite::Clear,
            id: 0,
            masks: [3, 7],
        },
        C::Wait {
            id: 0xbe,
            mask: 0xef,
            inline: true,
            offset: 0x84,
            data: 1,
        },
        C::Composite {
            op: Composite::Wait,
            id: 2,
            masks: [4, 8],
        },
        C::Composite {
            op: Composite::PrefetchDisable,
            id: 3,
            masks: [0, 1],
        },
        C::Performance(2),
        C::Irq(Interrupt::Shared(0x1234_5678)),
    ];
    let mut dst = [0; 15];
    Builder::new(&mut dst).extend(&commands).unwrap();
    assert_eq!(
        dst,
        [
            0x0d00_0000,
            3,
            7,
            0x0780_beef,
            0x84,
            1,
            0x0c00_0200,
            4,
            8,
            0x0e00_0300,
            0,
            1,
            0x0900_0002,
            0x0600_0000,
            0x1234_5678
        ]
    );
    assert_eq!(
        Decoder::new(&dst).collect::<Result<Vec<_>, _>>().unwrap(),
        commands
    );
}

#[test]
fn malformed_tail_reports_first_unread_word() {
    for (suffix, error) in [
        (&[0x0600_0007, 1][..], Error::Reserved),
        (&[0x0701_0000, 4, 0], Error::Reserved),
        (&[0x0401_0001, 0, 0], Error::Reserved),
        (&[0x0300_0002, 0, 1], Error::Truncated),
        (&[0x0400_ffff], Error::Truncated),
        (&[0x0400_0000], Error::Length),
        (&[0x0500_0001, 0], Error::Length),
        (&[0x0500_0007, 0xffff_fffc], Error::Address),
        (&[0x0900_0008], Error::Field),
        (&[0x0800_0002], Error::Register(2)),
        (&[0x7300_0003], Error::Opcode(0x73)),
    ] {
        let mut src = vec![0x0800_0004];
        src.extend_from_slice(suffix);
        let mut iter = Decoder::new(&src);
        assert_eq!(iter.next(), Some(Ok(C::Base(4))));
        assert_eq!(iter.next(), Some(Err(error)));
        assert_eq!(iter.offset(), 1);
        assert_eq!(iter.next(), None);
        assert_eq!(validate(&src), Err(error));
    }
}

#[test]
fn validation_precedes_all_output() {
    let mut dst = [0x7777; 8];
    let mut b = Builder::new(&mut dst);
    b.push(C::Base(0)).unwrap();
    let valid = C::Random(&[[0, 1], [4, 2]]);
    let invalid = C::Continuous {
        offset: 0xff_fffc,
        values: &[1, 2],
    };
    assert_eq!(
        b.extend(&[valid, invalid]),
        Err(Error::Register(0x0100_0000))
    );
    assert_eq!(b.extend(&[valid, valid]), Err(Error::Capacity));
    assert_eq!(b.written(), &[0x0800_0000]);
    assert_eq!(
        dst,
        [
            0x0800_0000,
            0x7777,
            0x7777,
            0x7777,
            0x7777,
            0x7777,
            0x7777,
            0x7777
        ]
    );
}

#[test]
fn reject_incomplete_instructions() {
    let src = Span::new(0x1234_0000, 256).unwrap();
    for cmd in [
        C::Indirect(src),
        C::Dmi {
            mode: Dmi::Word,
            offset: 8,
            select: 3,
            source: src,
        },
        C::Continuous {
            offset: 0,
            values: &[1, 2, 3, 4],
        },
        C::Random(&[[4, 3], [8, 2], [12, 0]]),
        C::Irq(Interrupt::Fifo { index: 3, tag: 7 }),
        C::Wait {
            id: 9,
            mask: 2,
            inline: false,
            offset: 0,
            data: 0,
        },
    ] {
        let mut dst = [0; 8];
        let n = cmd.encode(&mut dst).unwrap();
        for i in 0..n {
            assert_eq!(decode(&dst[..i]), Err(Error::Truncated));
        }
        assert_eq!(decode(&dst[..n]), Ok((cmd, &[][..])));
    }
    assert_eq!(validate(&[]), Err(Error::Length));
}
