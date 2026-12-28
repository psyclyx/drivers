//! Container decoding, malformed files and message encoding.
mod common;
use common::device;
use proptest::prelude::*;
use tfa98xx::{
    Container, Error, Field, Invalid,
    container::{File, Item, Malformed},
    regs::AUDFS,
};
use tfa98xx_model::builder::{self, GAIN, MODEL};

fn bad(m: Malformed) -> Error {
    Error::Invalid(Invalid::Container(m))
}
#[test]
fn walks_the_example() {
    let file = builder::example();
    let c = Container::parse(&file).unwrap();
    let addresses: Vec<u8> = c.devices().map(|d| d.address).collect();
    assert_eq!(addresses, [0x34, 0x35]);
    let d = device(&file);
    assert_eq!(d.name(), b"amplifier");
    let names: Vec<&[u8]> = d.profiles().map(|p| p.name()).collect();
    assert_eq!(
        names,
        [&b"music.48"[..], b"music.44", b"voice", b"receiver"]
    );
    assert_eq!(d.find(b"music", 48_000), Some(0));
    assert_eq!(d.find(b"music", 44_100), Some(1));
    // Without a rate of its own a profile runs at 48 kHz.
    assert_eq!(d.find(b"voice", 48_000), Some(2));
    assert_eq!(d.find(b"voice", 16_000), None);
    let music = d.profile(0).unwrap();
    assert_eq!(music.steps(), 2);
    assert_eq!(
        music.settings().take(2).collect::<Vec<_>>(),
        [Item::Field(AUDFS, 8), Item::Field(GAIN, 0x40)]
    );
    assert_eq!(
        music.defaults().collect::<Vec<_>>(),
        [Item::Field(GAIN, 0x10)]
    );
    assert_eq!(d.settings().count(), 2);
}
#[test]
fn messages_in_order() {
    let file = builder::example();
    let d = device(&file);
    let mut all = Vec::new();
    let mut collect = |profile, step| {
        all.clear();
        d.messages(&d.profile(profile).unwrap(), step, |m| {
            let mut out = [0; 16];
            assert!(!m.is_empty());
            assert_eq!(m.write(&mut out[..m.len() - 1]), None);
            let n = m.write(&mut out).unwrap();
            all.push(out[..n].to_vec());
        });
        all.clone()
    };
    // The tuning tool's comment is not a message.
    assert_eq!(collect(0, 0), [MODEL.to_vec(), vec![0, 0x81, 2, 1, 2, 3]]);
    assert_eq!(collect(0, 1)[1], [0, 0x81, 8, 4, 5, 6]);
    assert_eq!(collect(2, 0)[1], [0, 0x80, 0x0a, 0, 0, 1, 0xff, 0xff, 0xfe]);
    assert_eq!(collect(3, 0)[1], [0, 0x81, 1]);
}
#[test]
fn files() {
    let one = |e| {
        builder::build(&[builder::Device {
            address: 0x34,
            entries: vec![e],
            profiles: vec![],
        }])
    };
    let first = |file: &[u8]| match device(file).items().next().unwrap() {
        Item::File(File::Message(m)) => m.command.to_vec(),
        Item::File(File::Other(id)) => id.to_vec(),
        i => panic!("{i:?}"),
    };
    let body = [0, 0x81, 8, 1, 2, 3];
    assert_eq!(
        first(&one(builder::file(*b"MG", b'3', 0, &body))),
        [0, 0x81, 8]
    );
    // A DRC table is loaded with the filters in reset.
    assert_eq!(
        first(&one(builder::file(*b"DR", b'3', 3, &body))),
        [0, 0x81, 7]
    );
    assert_eq!(first(&one(builder::file(*b"DR", b'1', 0, &body))), b"DR");
    assert_eq!(first(&one(builder::file(*b"PR", b'1', 0, &body))), b"PR");
    let torn = one(builder::file(*b"MG", b'3', 0, &body[..5]));
    assert_eq!(Container::parse(&torn).err(), Some(bad(Malformed::Message)));
}
#[test]
fn malformed_headers() {
    let good = builder::example();
    let edit = |f: &dyn Fn(&mut Vec<u8>), seal: bool| {
        let mut b = good.clone();
        f(&mut b);
        if seal {
            builder::seal(&mut b);
        }
        Container::parse(&b).err()
    };
    assert_eq!(edit(&|b| b[0] = b'X', true), Some(bad(Malformed::Magic)));
    assert_eq!(edit(&|b| b[60] ^= 1, false), Some(bad(Malformed::Checksum)));
    assert_eq!(edit(&|b| b[10] ^= 1, false), Some(bad(Malformed::Checksum)));
    assert_eq!(
        edit(&|b| b.truncate(100), false),
        Some(bad(Malformed::Length))
    );
    assert_eq!(
        edit(&|b| b.truncate(1), false),
        Some(bad(Malformed::Bounds))
    );
    assert_eq!(
        edit(&|b| b[4..6].copy_from_slice(b"22"), true),
        Some(bad(Malformed::Version))
    );
    assert_eq!(edit(&|b| b[40] = 200, true), Some(bad(Malformed::Bounds)));
    assert_eq!(
        edit(&|b| b.resize(tfa98xx::container::MAX + 1, 0), true),
        Some(bad(Malformed::Length))
    );
    // Trailing bytes after the stated size are ignored.
    assert_eq!(edit(&|b| b.push(0), false), None);
}
proptest! {
    /// Any edit under a valid checksum decodes or is refused.
    #[test]
    fn edits_never_panic(at in 46usize..1200, v: u8, step: u8) {
        let mut b = builder::example();
        let at = 46 + at % (b.len() - 46);
        b[at] = v;
        builder::seal(&mut b);
        if let Ok(c) = Container::parse(&b) {
            for d in c.devices() {
                for p in d.profiles() {
                    prop_assert!(p.name().len() < b.len());
                    d.messages(&p, step, |m| assert!(m.len() < b.len()));
                    p.items().for_each(drop);
                    let _rate = d.rate(&p);
                }
            }
        }
    }
    #[test]
    fn fields(f: u16, register: u16, value: u16) {
        let f = Field(f);
        let new = f.set(register, value);
        prop_assert_eq!(new & !f.mask(), register & !f.mask());
        prop_assert_eq!(f.set(new, f.get(new)), new);
    }
}
