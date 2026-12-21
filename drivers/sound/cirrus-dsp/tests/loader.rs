//! WMFW and WMDR framing, RAM windows, corruption and register transport.
use cirrus_dsp::{
    Algorithm, Coefficients, Error, Firmware, Layout, Register, Space, Transport, discover,
    download,
    memory::{END, XM},
    transport::burst,
};
use cirrus_dsp_model::{
    Fault, Memory, ModelConfig, Target,
    image::{Image, ROOT, Tuning},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
const ALG: Algorithm = Algorithm {
    id: 0x0001_2345,
    version: 0x02_0304,
    x: 256,
    x_words: 48,
    y: 40,
    y_words: 16,
};
const HAPTIC: Layout = Layout::Cs40l26;
const AMP: Layout = Layout::Cs35l41;
fn program() -> Vec<u8> {
    let mut image = Image::new(ROOT, &[ALG]);
    image.ram(Space::Program, 4, &[0xea; 16]);
    image.controls(
        ALG.id,
        &[(Space::Y, b"LEVEL", 3, 4), (Space::X, b"GAIN", 9, 8)],
    );
    image.bytes()
}
fn tune(alg: Algorithm, offset: u16) -> Vec<u8> {
    let mut tuning = Tuning::new(ROOT.version);
    tuning.add(ROOT, Space::X, 0, &0x1122_3344u32.to_be_bytes());
    tuning.add(alg, Space::Y, offset, &0x5566_7788u32.to_be_bytes());
    tuning.bytes()
}
#[test]
fn load_and_resolve() {
    let s = world();
    let bytes = program();
    let fw = Firmware::parse(&bytes).unwrap();
    let bytes = tune(ALG, 12);
    let coeff = Coefficients::parse(&bytes).unwrap();
    for layout in [HAPTIC, AMP] {
        let mut mem = Memory::new(ModelConfig { burst: 11 });
        let mut storage = [Algorithm::EMPTY; 2];
        s.run(download(&mut mem, &s, layout, fw)).unwrap();
        assert_eq!(mem.get(Register::new(0x0380_0014)), 0xeaea_eaea);
        let dir = s.run(discover(&mut mem, &s, layout, &mut storage)).unwrap();
        assert_eq!(dir.entries(), &[ROOT, ALG]);
        assert_eq!(dir.firmware(), ROOT);
        assert_eq!(dir.algorithm(0xab_2345).is_ok(), layout == HAPTIC);
        let gain = dir.symbol(fw, ALG.id, Space::X, b"GAIN").unwrap();
        assert_eq!(gain.control.len, 8);
        assert_eq!(gain.control.flags, 3);
        assert_eq!(gain.register, XM.at(265, 4));
        let level = dir.symbol(fw, ALG.id, Space::Y, b"LEVEL").unwrap();
        assert!(matches!(
            dir.symbol(fw, ALG.id, Space::X, b"LEVEL"),
            Err(Error::Control)
        ));
        s.run(dir.apply(&mut mem, &s, coeff)).unwrap();
        assert_eq!(mem.get(level.register), 0x5566_7788);
        assert_eq!(mem.get(XM.at(128, 4)), 0x1122_3344);
        assert!(mem.bursts.iter().all(|(r, n)| r.offset % 4 == 0 && *n <= 8));
        let prev = mem.writes.len();
        s.run(mem.update(&s, level.register, 0xff, 0x88)).unwrap();
        assert_eq!(mem.writes.len(), prev);
        s.run(mem.update(&s, level.register, 0xff, 0x80)).unwrap();
        assert_eq!(s.run(mem.read(&s, level.register)), Ok(0x5566_7780));
    }
}
#[test]
fn directory_faults() {
    let s = world();
    let mut mem = Memory::default();
    let mut storage = [Algorithm::EMPTY; 2];
    let bytes = program();
    s.run(download(
        &mut mem,
        &s,
        HAPTIC,
        Firmware::parse(&bytes).unwrap(),
    ))
    .unwrap();
    assert!(matches!(
        s.run(discover(&mut mem, &s, HAPTIC, &mut storage[..1])),
        Err(Error::Capacity)
    ));
    for (index, bad) in [
        (9, u32::MAX),
        (9, 33),
        (10, ROOT.id),
        (10, 0),
        (16, END ^ 1),
    ] {
        mem.inject(Fault::Override(XM.at(index, 4), bad));
        assert!(matches!(
            s.run(discover(&mut mem, &s, HAPTIC, &mut storage)),
            Err(Error::Directory)
        ));
    }
}
#[test]
fn preflight_whole_image() {
    let s = world();
    let mut mem = Memory::default();
    for space in [
        Space::X,
        Space::Y,
        Space::Program,
        Space::PackedX,
        Space::PackedY,
    ] {
        let mut image = Image::new(ROOT, &[]);
        image.ram(space, 0xff_ffff, &[0; 4]);
        let bytes = image.bytes();
        assert_eq!(
            s.run(download(
                &mut mem,
                &s,
                HAPTIC,
                Firmware::parse(&bytes).unwrap()
            )),
            Err(Error::Range)
        );
        assert_eq!(mem.writes.len(), 0);
    }
    let mut image = Image::new(ROOT, &[]);
    image.record(0xf000_0020, &[0; 4]);
    assert!(matches!(
        Firmware::parse(&image.bytes()),
        Err(Error::Region(0xf0))
    ));
    let mut bytes = program();
    bytes[8] = 9;
    assert_eq!(
        s.run(download(
            &mut mem,
            &s,
            HAPTIC,
            Firmware::parse(&bytes).unwrap()
        )),
        Err(Error::Version)
    );
    assert_eq!(mem.writes.len(), 0);
}
#[test]
fn preflight_coefficients() {
    let s = world();
    let mut mem = Memory::default();
    let bytes = program();
    let fw = Firmware::parse(&bytes).unwrap();
    s.run(download(&mut mem, &s, HAPTIC, fw)).unwrap();
    let mut storage = [Algorithm::EMPTY; 3];
    let dir = s.run(discover(&mut mem, &s, HAPTIC, &mut storage)).unwrap();
    let writes = mem.writes.len();
    for (alg, offset, fault) in [
        (ALG, 64, Error::Range),
        (ALG, 3, Error::Range),
        (
            Algorithm {
                version: 0x03_0100,
                ..ALG
            },
            0,
            Error::Revision,
        ),
        (Algorithm { id: 0xdead, ..ALG }, 0, Error::Algorithm(0xdead)),
    ] {
        let bytes = tune(alg, offset);
        let file = Coefficients::parse(&bytes).unwrap();
        assert_eq!(s.run(dir.apply(&mut mem, &s, file)), Err(fault));
        assert_eq!(mem.writes.len(), writes);
    }
}
#[test]
fn malformed_and_cut_off_files() {
    let full = program();
    // A prefix ending exactly after a complete RAM block is a valid file.
    for n in 0..full.len() {
        assert_eq!(
            Firmware::parse(&full[..n]).is_ok(),
            n == 116 || n == 140,
            "prefix {n}"
        );
    }
    let file = tune(ALG, 0);
    for n in 0..file.len() {
        assert_eq!(
            Coefficients::parse(&file[..n]).is_ok(),
            n == 40,
            "prefix {n}"
        );
    }
    for i in [0, 4, 10, 11, 43, 44, 144, 164] {
        let mut bad = full.clone();
        bad[i] = 0xfa;
        assert!(Firmware::parse(&bad).is_err(), "byte {i}");
    }
    let mut bad = file;
    bad[32..36].fill(0xff);
    assert!(matches!(Coefficients::parse(&bad), Err(Error::Short)));
}
#[test]
fn widths_and_alignment() {
    for layout in [AMP, HAPTIC] {
        let (base, limit, _) = layout.window(Space::PackedY);
        assert_eq!(
            layout.register(Space::PackedY, 1, 0, 4).unwrap().offset,
            base as usize
        );
        assert_eq!(layout.register(Space::X, 1, 0, 4).unwrap(), XM.at(1, 4));
        assert!(layout.register(Space::Y, u32::MAX, 0, 4).is_err());
        assert!(layout.register(Space::Program, 0, 0, 6).is_err());
        assert!(layout.register(Space::PackedY, 0, limit, 4).is_err());
    }
    assert!(burst(Register::new(0x7fff_fffc), 4, 4).is_ok());
    assert!(burst(Register::new(0x7fff_fffc), 8, 4).is_err());
    assert!(burst(Register::new(0), usize::MAX, 8).is_err());
}
#[test]
fn framing() {
    let mut target = Target::new(Memory::default());
    {
        use i2c_model::Target as _;
        assert!(target.start(false));
        for b in [0, 0, 1, 0, 0x12, 0x34, 0x56, 0x78, 1, 2, 3] {
            assert!(target.write(b));
        }
        target.stop();
        assert_eq!(target.device.get(Register::new(256)), 0x1234_5678);
        assert_eq!(target.device.writes.len(), 1);
        target.start(false);
        for b in [0, 0, 1, 0] {
            assert!(target.write(b));
        }
        target.start(true);
        let data: [u8; 4] = core::array::from_fn(|_| target.read());
        assert_eq!(data, [0x12, 0x34, 0x56, 0x78]);
    }
    {
        use spi_model::Target as _;
        target.select();
        for b in [0x80, 0, 1, 0, 0, 0] {
            target.exchange(b);
        }
        let data: [u8; 4] = core::array::from_fn(|_| target.exchange(0));
        assert_eq!(data, [0x12, 0x34, 0x56, 0x78]);
        target.deselect();
        target.vanish();
        target.select();
        assert_eq!(target.exchange(0), 0xff);
    }
}

#[test]
fn compare_words_in_bounded_bursts() {
    let s = world();
    for burst in [4, 13, 64, 512] {
        let mut mem = Memory::new(ModelConfig { burst });
        let mut data = [0x87; 4 * 37];
        s.run(mem.write_block(&s, XM, &data)).unwrap();
        assert_eq!(s.run(mem.mismatch(&s, XM, Space::X, &data)), Ok(None));
        data[0] = 0xff;
        assert_eq!(s.run(mem.mismatch(&s, XM, Space::Y, &data)), Ok(None));
        assert_eq!(
            s.run(mem.mismatch(&s, XM, Space::PackedX, &data)),
            Ok(Some(XM))
        );
        data[0] = 0x87;
        for i in (0..37).rev() {
            data[i * 4 + 3] ^= 1;
            for space in [Space::X, Space::PackedY] {
                assert_eq!(
                    s.run(mem.mismatch(&s, XM, space, &data)),
                    Ok(Some(XM.at(i, 4)))
                );
            }
        }
        assert_eq!(
            s.run(mem.mismatch(&s, XM, Space::Y, &data[1..])),
            Err(Error::Range)
        );
    }
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut mem = Memory::default();
    let mut table = [Algorithm::EMPTY; 2];
    let bytes = program();
    let fw = Firmware::parse(&bytes).unwrap();
    {
        let f = mem.mismatch(&h, XM, Space::X, &[0; 4]);
        hw::testing::assert_send(&f);
        println!("mismatch {}", size_of_val(&f));
    }
    {
        let f = download(&mut mem, &h, AMP, fw);
        hw::testing::assert_send(&f);
        println!("download {}", size_of_val(&f));
    }
    {
        let f = discover(&mut mem, &h, AMP, &mut table);
        hw::testing::assert_send(&f);
        println!("discover {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn transfer_lengths(start in any::<usize>(),len in any::<usize>(),max in any::<usize>()){
        let expected=(start as u128+len as u128<=0x8000_0000)&&(start|len).is_multiple_of(4)&&len>0&&max>=4;
        prop_assert_eq!(burst(Register::new(start),len,max).ok(),expected.then_some(max/4*4));
    }
    #[test]
    fn decode_words(words in any::<[u32;6]>()){
        let bytes:Vec<_>=words.iter().flat_map(|v|v.to_be_bytes()).collect();
        let a=Algorithm::decode(bytes.as_slice().try_into().unwrap());
        prop_assert_eq!([a.id,a.version,a.x,a.x_words,a.y,a.y_words],words);
    }
    #[test]
    fn address(word in 0..10_000u32,extra in 0..128u32,len in 0..2048usize,slot in 0..5usize,chip in any::<bool>()){
        let space=[Space::X,Space::Y,Space::Program,Space::PackedX,Space::PackedY][slot];
        let layout=if chip{AMP}else{HAPTIC};
        let (base,limit,stride)=layout.window(space);
        let mut expected=u64::from(word)*u64::from(stride);
        if chip&&stride==3{expected=expected/4*4;}
        expected+=u64::from(extra);
        if !chip&&stride==3{expected=expected/4*4;}
        let allowed=expected%4==0&&len%4==0&&len!=0&&expected+len as u64<=u64::from(limit);
        prop_assert_eq!(layout.register(space,word,extra,len).ok().map(|r|r.offset),allowed.then_some(base as usize+expected as usize));
    }
    #[test]
    fn fuzz_meta(data in proptest::collection::vec(any::<u8>(),0..100),code in any::<u16>()){
        prop_assert_eq!(Space::parse(code).is_ok(),matches!(code,5|6|16..=18));
        let mut image=Image::new(ROOT,&[]);
        image.record(0xf200_0000,&data);
        let bytes=image.bytes();
        if let Ok(fw)=Firmware::parse(&bytes){
            for region in fw.regions(){prop_assert!(region.is_ok());}
        }
    }
}

#[test]
fn control_types_and_exact_lengths() {
    use cirrus_dsp::Control;
    let mut image = Image::new(ROOT, &[ALG]);
    image.controls(ALG.id, &[(Space::Y, b"PAIR", 1, 8)]);
    image.typed_controls(
        ALG.id,
        &[(Space::X, b"EVENT", 5, 4)],
        Control::ACKNOWLEDGED,
        7,
    );
    image.typed_controls(
        ALG.id,
        &[(Space::Y, b"EXIT", 8, 4)],
        Control::HOST_EVENT,
        0x8007,
    );
    let bytes = image.bytes();
    let program = Firmware::parse(&bytes).unwrap();
    let find = |space, name: &[u8]| program.control(ALG.id, u32::MAX, space, name).unwrap();
    let pair = find(Space::Y, b"PAIR");
    assert!(pair.readable(8) && pair.writable(8));
    assert!(!pair.readable(4) && !pair.writable(4));
    assert!(!pair.acknowledged() && !pair.host_event());
    for (c, system) in [
        (find(Space::X, b"EVENT"), false),
        (find(Space::Y, b"EXIT"), true),
    ] {
        assert!(c.readable(4));
        assert!(!c.writable(4));
        assert_eq!(c.acknowledged(), !system);
        assert_eq!(c.host_event(), system);
        for bad in [
            Control { len: 8, ..c },
            Control {
                space: Space::PackedX,
                ..c
            },
            Control {
                flags: c.flags ^ 0x8000,
                ..c
            },
            Control {
                flags: c.flags ^ 4,
                ..c
            },
            Control {
                flags: c.flags ^ 2,
                ..c
            },
            Control {
                flags: c.flags ^ 1,
                ..c
            },
        ] {
            assert!(!bad.acknowledged() && !bad.host_event());
        }
    }
}
