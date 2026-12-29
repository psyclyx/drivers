//! Container decoding, malformed files and message encoding.
mod common;
use common::device;
use i2c_model::{SimI2c, TargetBus};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use tfa98xx::{
    Container, Controller, Error, Field, Invalid,
    container::{File, Item, Malformed, Message},
    regs::AUDFS,
};
use tfa98xx_model::{
    ModelConfig,
    builder::{self, GAIN, MODEL},
};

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
#[test]
fn last_profile_of_a_name_counts() {
    let profile = |name| builder::Profile {
        name,
        group: 0,
        entries: vec![],
    };
    let file = builder::build(&[builder::Device {
        address: 0x34,
        entries: vec![],
        profiles: vec![profile("a"), profile("b"), profile("a.x"), profile("b")],
    }]);
    let d = device(&file);
    assert_eq!(d.find(b"a", 48_000), Some(2));
    assert_eq!(d.find(b"b", 48_000), Some(3));
    let empty = builder::build(&[]);
    assert_eq!(Container::parse(&empty).unwrap().find(b"a", 48_000), None);
}
/// Decode a vendor file, `TFA98XX_CNT`, and print what came out of it.
#[test]
fn vendor_file() {
    let Some(path) = std::env::var_os("TFA98XX_CNT") else {
        return;
    };
    let bytes = std::fs::read(path).unwrap();
    let c = Container::parse(&bytes).unwrap();
    let hex = |m: Message<'_>| {
        let mut out = vec![0; m.len()];
        assert_eq!(m.write(&mut out), Some(m.len()));
        let bytes: Vec<_> = out.iter().map(|b| format!("{b:02x}")).collect();
        bytes.concat()
    };
    let show = |i: Item<'_>| match i {
        Item::Field(f, v) => println!(" F {:04x} {v:04x}", f.0),
        Item::Register {
            address,
            value,
            mask,
        } => println!(" R {address:02x} {value:04x} {mask:04x}"),
        Item::File(File::Message(m)) | Item::Message(m) => println!(" MSG {}", hex(m)),
        Item::File(File::Other(id)) => println!(" FILE {}", id.escape_ascii()),
        Item::Other(k) => println!(" OTHER {k}"),
        i => println!(" {}", format!("{i:?}").to_uppercase()),
    };
    for d in c.devices() {
        println!("DEV {:02x} {}", d.address, d.name().escape_ascii());
        d.items().for_each(show);
        for p in d.profiles() {
            println!(
                "PROF {} {} rate {}",
                p.group,
                p.name().escape_ascii(),
                d.rate(&p).unwrap()
            );
            p.items().for_each(show);
            println!("COLD");
            d.messages(&p, 0, |m| println!(" MSG {}", hex(m)));
        }
        // Each profile establishes itself on the model, cold and by a change.
        let cfg = tfa98xx::Config::new(i2c::Addr::new(d.address));
        let part = tfa98xx_model::target(ModelConfig::TFA9865_MN1A3);
        let mut bus = SimI2c::new(TargetBus::new().with(cfg.addr, part));
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut amp = Controller::new(cfg).unwrap();
        s.run(amp.probe(&mut bus, &s)).unwrap();
        for (i, p) in (0..).zip(d.profiles()) {
            for cold in [true, false] {
                if cold {
                    s.run(amp.start(&mut bus, &s, &d, i)).unwrap();
                } else {
                    s.run(amp.select(&mut bus, &s, &d, 0, 0)).unwrap();
                    s.run(amp.select(&mut bus, &s, &d, i, 0)).unwrap();
                }
                let status = s.run(amp.status(&mut bus, &s)).unwrap();
                assert_eq!(status.amplifier, !p.standby());
            }
            s.run(amp.stop(&mut bus, &s)).unwrap();
            amp.detach(&s);
            s.run(amp.probe(&mut bus, &s)).unwrap();
        }
        let mut seen = Vec::new();
        for p in d.profiles() {
            if seen.contains(&p.base()) {
                continue;
            }
            seen.push(p.base());
            for rate in [
                8000, 11_025, 12_000, 16_000, 22_050, 24_000, 32_000, 44_100, 48_000,
            ] {
                let found = d.find(p.base(), rate).map_or("-".into(), |i| i.to_string());
                println!("FIND {} {rate} {found}", p.base().escape_ascii());
            }
        }
    }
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
