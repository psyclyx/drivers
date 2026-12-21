//! Signed image and address-space plan tests.
use gcip::{
    Error,
    image::{
        self, Backing, Config, Flags, Generation, Image, Privilege, Region, Target, Telemetry,
    },
};
use proptest::prelude::*;

fn word(data: &mut [u8], off: usize, v: u32) {
    data[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

#[test]
fn common_format_offsets_and_targets() {
    for (revision, magic, cfg, header, fmt, legacy) in [
        (Generation::Legacy1, 1024, 1376, 4096, 0, 1),
        (Generation::Legacy2, 1024, 1408, 4096, 0, 2),
        (Generation::Rdo, 2148, 2544, 4096, 1, 0),
        (Generation::Pq, 17980, 18376, 20480, 2, 0),
    ] {
        let mut b = vec![0; header + 50];
        word(&mut b, 0, fmt);
        word(&mut b, magic, 0x4650_5344);
        word(&mut b, magic + 4, legacy);
        word(&mut b, magic + 12, 16);
        word(&mut b, cfg + 28, 3);
        b[header] = 41;
        let image = Image::parse(&b, Target::Dsp).unwrap();
        assert_eq!(image.generation(), revision);
        assert_eq!(image.standard_header().is_ok(), revision != Generation::Pq);
        assert_eq!(image.target(), Target::Dsp);
        assert_eq!(image.header().len(), header);
        assert_eq!(image.declared(), 16);
        assert_eq!(image.body()[0], 41);
        assert_eq!(image.body().len(), 50);
        assert_eq!(image.config().protocol(), 3);
        assert_eq!(Image::parse(&b, Target::Tpu).unwrap_err(), Error::Header);
        assert_eq!(
            Image::parse(&b[..header], Target::Dsp).unwrap_err(),
            Error::Length
        );
        assert!(Image::parse(&b[..header - 1], Target::Dsp).is_err());
        word(&mut b, magic, 0x4655_5054);
        assert_eq!(
            Image::parse(&b, Target::Tpu)
                .unwrap()
                .into_config()
                .protocol(),
            3
        );
    }
}

#[test]
fn corrupted_or_ambiguous_signature_header() {
    let mut b = vec![0; image::EXTENDED + 1];
    word(&mut b, 0, 2);
    word(&mut b, 1024, Target::Dsp as u32);
    word(&mut b, 1028, 3);
    assert_eq!(Image::parse(&b, Target::Dsp).unwrap_err(), Error::Header);
    word(&mut b, 1028, 1);
    word(&mut b, 17980, Target::Dsp as u32);
    assert_eq!(
        Image::parse(&b, Target::Dsp).unwrap().generation(),
        Generation::Pq
    );
    assert_eq!(
        Image::parse(&b[..3], Target::Dsp).unwrap_err(),
        Error::Length
    );
}

#[test]
fn memory_and_register_nibbles_are_independent() {
    let mut b = [0; 256];
    for (i, v) in [
        0x1000,
        0x3000,
        0x1000,
        5,
        6,
        7,
        8,
        3,
        1,
        0x5000,
        0x1000,
        2,
        0x4000_000f,
        0x9001,
        0x8002,
        0xb801,
    ]
    .into_iter()
    .enumerate()
    {
        word(&mut b, i * 4, v);
    }
    b[192] = 0x32;
    word(&mut b, 196, 0x9000);
    word(&mut b, 200, 0x0008_0403);
    word(&mut b, 204, 43);
    word(&mut b, 208, 42);
    word(&mut b, 220, 0xa000);
    word(&mut b, 224, 0x7000);
    word(&mut b, 228, 0x4000);
    let c = Config::parse(b).unwrap();
    assert_eq!(c.privilege(), Privilege::Trusted);
    assert!(c.privilege().protected());
    assert_eq!(c.versions(), [5, 6, 7, 8]);
    assert_eq!(c.carveout(), 0x2_0000_1000);
    assert_eq!(c.code().unwrap().end(), 0x2_0000_4000);
    assert_eq!(c.secure().unwrap().unwrap().start(), 0x2_0000_5000);
    assert_eq!(c.shared().unwrap().unwrap().start(), 0x2_0000_7000);
    assert_eq!(c.shared_iova(), 0x9000);
    assert_eq!(c.sanitizer(), (3, 10));
    assert_eq!(c.protected(), [42, 0, 0]);
    assert_eq!(c.secure_telemetry(), 0xa000);
    let t = c.telemetry().unwrap();
    assert_eq!(
        t,
        Telemetry {
            count: 3,
            log: 16384,
            trace: 32768
        }
    );
    assert_eq!(t.bytes(), 147_456);
    let a = c.fixed(0).unwrap();
    assert!(a.flags.contains(Flags::READ_ONLY));
    assert_eq!(a.device.start(), 0x4_0000_0000);
    assert_eq!(
        a.backing,
        Backing::Fixed(Region::new(0x3_0000_9000, 8192).unwrap())
    );
    assert_eq!(
        c.fixed(1).unwrap().backing,
        Backing::Fixed(Region::new(0x2_0000_b000, 4096).unwrap())
    );
    assert_eq!(c.host(0), Ok(Some(a)));
    assert_eq!(c.host(2), Err(Error::Length));
}

#[test]
fn host_sees_only_granted_class_of_entries() {
    let mut b = [0; 256];
    for (off, v) in [
        (44, 1),
        (48, 0x7000),
        (52, 0x3002),
        (232, 2),
        (236, 0x10_0002),
        (240, 0x40_0802),
    ] {
        word(&mut b, off, v);
    }
    let c = Config::parse(b).unwrap();
    assert_eq!(c.privilege(), Privilege::Gsa);
    assert_eq!(c.scratch_bytes(), Ok(0x20_2000));
    assert_eq!(c.host(0).unwrap().unwrap().backing, Backing::Scratch(0));
    assert_eq!(
        c.host(1).unwrap().unwrap().backing,
        Backing::Scratch(0x20_0000)
    );
    assert_eq!(c.host(2), Ok(None));
    word(&mut b, 32, 2);
    let c = Config::parse(b).unwrap();
    assert_eq!(c.host(2), c.fixed(0).map(Some));
    assert_eq!(c.shared(), Ok(None));
    assert_eq!(c.secure(), Ok(None));
    assert_eq!(c.telemetry(), None);
    assert_eq!(c.bytes(), &b);
}

#[test]
fn reject_conflicts_before_exposing_a_plan() {
    let mut raw = [0; 256];
    word(&mut raw, 44, 1);
    word(&mut raw, 48, 0x3002);
    word(&mut raw, 52, 0x9002);
    for (off, v, error) in [
        (32, 3, Error::Privilege),
        (44, 19, Error::Length),
        (232, 6, Error::Length),
        (48, 2, Error::Address),
        (48, 0x3012, Error::Value),
        (48, 0xffff_f002, Error::Address),
        (52, 0x9fff_f07f, Error::Size),
        (52, 0x800, Error::Size),
    ] {
        let mut b = raw;
        word(&mut b, off, v);
        assert_eq!(Config::parse(b).unwrap_err(), error);
    }
    word(&mut raw, 232, 1);
    word(&mut raw, 236, 0x6801);
    assert_eq!(Config::parse(raw).unwrap_err(), Error::Overlap);
    word(&mut raw, 236, 0x7801);
    assert!(Config::parse(raw).is_ok());
}

#[test]
fn checked_region_arithmetic() {
    let a = Region::new(image::LIMIT - 8192, 8192).unwrap();
    assert!(a.paged());
    assert_eq!(a.sub(4096, 4096).unwrap().end(), image::LIMIT);
    assert_eq!(a.sub(4096, 4097), Err(Error::Address));
    assert_eq!(a.sub(8192, 0), Err(Error::Size));
    assert_eq!(a.sub(u32::MAX, 1), Err(Error::Address));
    assert_eq!(Region::new(u64::MAX, 1), Err(Error::Address));
    assert_eq!(image::mapping_size(19, false), Ok(1 << 31));
    assert_eq!(image::mapping_size(20, false), Err(Error::Size));
    assert_eq!(image::mapping_size(0, true), Err(Error::Size));
    assert_eq!(image::mapping_size(0xfff, false), Ok(2047 * 4096));
}

proptest! {
    #[test]
    fn generated_fixed_and_dynamic_layouts(mut b in any::<[u8;256]>(),privilege in 0u32..3,fixed in 0u32..=18,scratch in 0u32..=5){
        word(&mut b,32,privilege);
        word(&mut b,44,fixed);
        word(&mut b,232,scratch);
        for i in 0..fixed as usize{
            b[48+8*i]&=15;
            b[49+8*i]&=0xf0;
            b[53+8*i]|=8;
        }
        if let Ok(c)=Config::parse(b){
            for i in 0..c.slots(){
                if let Some(m)=c.host(i).unwrap(){
                    prop_assert!(m.device.paged()&&m.device.end()<=image::LIMIT);
                    for j in 0..i{
                        prop_assert!(c.host(j).unwrap().is_none_or(|v|!v.device.overlaps(m.device)));
                    }
                }
            }
        }
    }
}
