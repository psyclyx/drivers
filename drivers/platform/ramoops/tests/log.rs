//! Boot handoff, record allocation, and Linux-compatible byte order.
use proptest::prelude::*;
use ramoops::{
    Config, Controller, Error, Fault, Header, Invalid, Layout, Section, Sections, Stamp, State,
    Unsupported,
    kmsg::MAX_HEADER,
    regs::{DATA, SIZE, START},
};
use ramoops_model::{Fault as Disturbance, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
const CFG: Config = Config {
    mapped: 128,
    offset: 0,
    bytes: 128,
    salt: 0,
};
const STAMP: Stamp = Stamp {
    seconds: 1_700_000_000,
    micros: 49,
    compressed: false,
};

#[test]
fn prior_boot_and_explicit_clear() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut log = Controller::new(s.mmio(), CFG).unwrap();
    assert_eq!(s.trace().len(), 0);
    assert_eq!(log.header(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(log.start(&s), Err(Error::Device(Fault::Signature)));
    assert!(probe::query::only_reads(&s.records()));
    log.clear(&s).unwrap();
    log.append(&s, b"previous boot").unwrap();
    log.stop(&s);
    assert_eq!(log.state(), State::Stopped);
    let image = s.with_device(|m, _| m.image().to_vec());
    assert_eq!(&image[..12], b"DBGC\r\0\0\0\r\0\0\0");
    let s = Sim::new(Model::retained(image.clone()), DMA_BASE);
    let mut log = Controller::new(s.mmio(), CFG).unwrap();
    let h = log.start(&s).unwrap();
    assert_eq!(h.size, 13);
    let mut bytes = [0; 16];
    assert_eq!(log.read(9, &mut bytes), Ok(4));
    assert_eq!(&bytes[..4], b"boot");
    assert_eq!(log.read(13, &mut bytes), Ok(0));
    assert_eq!(
        log.read(14, &mut bytes),
        Err(Error::Invalid(Invalid::Range))
    );
    s.with_device(|m, _| assert_eq!(image, m.image()));
    log.clear(&s).unwrap();
    assert_eq!(log.header(), Ok(Header::EMPTY));
}

#[test]
fn layout_and_isolation() {
    let plan = Layout::new(
        512,
        Sections {
            record: 70,
            console: 131,
            trace: 128,
            trace_zones: 2,
            trace_version: 0x6_0100,
            pmsg: 64,
        },
    )
    .unwrap();
    assert_eq!(plan.dumps(), 3);
    assert_eq!(plan.traces(), 2);
    assert_eq!(plan.next_dump(2), Ok(0));
    assert!(plan.next_dump(3).is_err());
    assert!(plan.zone(Section::Trace(2)).is_err());
    let sim = Sim::new(
        Model::new(ModelConfig {
            bytes: 512,
            fill: 0xaa,
        }),
        DMA_BASE,
    );
    let slices = [
        Section::Dump(0),
        Section::Dump(1),
        Section::Dump(2),
        Section::Console,
        Section::Trace(0),
        Section::Trace(1),
        Section::Pmsg,
    ];
    let mut cursor = 0;
    for (i, section) in slices.into_iter().enumerate() {
        let cfg = plan.zone(section).unwrap();
        assert_eq!(cfg.offset, cursor);
        cursor += cfg.bytes;
        let mut log = Controller::new(sim.mmio(), cfg).unwrap();
        log.clear(&sim).unwrap();
        log.append(&sim, &[i as u8; 170]).unwrap();
        if let Section::Trace(_) = section {
            let mut mismatch = Controller::new(sim.mmio(), Config { salt: 0, ..cfg }).unwrap();
            assert_eq!(mismatch.start(&sim), Err(Error::Device(Fault::Signature)));
        }
    }
    assert_eq!(cursor, 512);
    for (i, section) in slices.into_iter().enumerate() {
        let cfg = plan.zone(section).unwrap();
        let mut log = Controller::new(sim.mmio(), cfg).unwrap();
        log.start(&sim).unwrap();
        let mut out = [0; 128];
        let got = log.read(0, &mut out).unwrap();
        assert_eq!(got, cfg.bytes - 12);
        assert!(out[..got].iter().all(|&x| x == i as u8));
    }
}

#[test]
fn mapping_limits() {
    let empty = Sections::default();
    assert_eq!(
        Layout::new(64, empty),
        Err(Error::Invalid(Invalid::Mapping))
    );
    for (size, chunks) in [(64, 2), (128, 1)] {
        let layout = Layout::new(
            128,
            Sections {
                console: if chunks == 2 { 64 } else { 0 },
                pmsg: size,
                ..empty
            },
        )
        .unwrap();
        let msg = layout.zone(Section::Pmsg).unwrap();
        assert_eq!(msg.offset, 128 - size);
        assert_eq!(layout.dumps(), 0);
        assert!(layout.zone(Section::Dump(0)).is_err());
    }
    assert!(
        Layout::new(
            64,
            Sections {
                console: 64,
                pmsg: 16,
                ..empty
            }
        )
        .is_err()
    );
    assert_eq!(
        Layout::new(
            128,
            Sections {
                trace: 128,
                trace_zones: 3,
                ..empty
            }
        ),
        Err(Error::Unsupported(Unsupported::Alignment))
    );
    assert!(
        Config {
            offset: usize::MAX - 3,
            ..CFG
        }
        .capacity()
        .is_err()
    );
    assert!(Config { bytes: 12, ..CFG }.capacity().is_err());
    assert!(
        Config {
            offset: 1,
            bytes: 20,
            ..CFG
        }
        .capacity()
        .is_err()
    );
    assert_eq!(
        Config {
            bytes: usize::MAX,
            mapped: usize::MAX,
            ..CFG
        }
        .capacity(),
        Err(Error::Unsupported(Unsupported::Capacity))
    );
}

#[test]
fn damaged_and_changing_headers() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    sim.with_device(|m, _| {
        assert!(m.seed(CFG, b"123456"));
        m.inject(Disturbance::Word(START.offset, 7));
    });
    let mut log = Controller::new(sim.mmio(), CFG).unwrap();
    assert_eq!(log.start(&sim), Err(Error::Device(Fault::Header)));
    sim.with_device(|m, _| m.inject(Disturbance::Word(SIZE.offset, 117)));
    assert_eq!(log.start(&sim), Err(Error::Device(Fault::Header)));
    log.clear(&sim).unwrap();
    sim.with_device(|m, _| m.inject(Disturbance::Ignore(START.offset)));
    assert_eq!(log.append(&sim, b"log"), Err(Error::Device(Fault::Commit)));
    sim.with_device(|m, _| {
        assert!(m.seed(CFG, b"123456"));
        m.inject(Disturbance::Change {
            after: DATA.offset,
            offset: START.offset,
            value: 2,
        });
    });
    assert_eq!(log.read(0, &mut [0; 6]), Err(Error::Device(Fault::Changed)));
    sim.with_device(|m, _| m.vanish());
    assert_eq!(log.read(0, &mut [0; 6]), Err(Error::Gone));
}

#[test]
fn dump_record_and_legacy_prefix() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut log = Controller::new(sim.mmio(), CFG).unwrap();
    log.clear(&sim).unwrap();
    assert_eq!(log.dump(&sim, STAMP, &[0x20; 200]), Ok(92));
    let (stamp, offset) = log.stamp().unwrap();
    assert_eq!(stamp, STAMP);
    let mut out = [0; 116];
    assert_eq!(log.read(0, &mut out), Ok(116));
    assert_eq!(&out[..offset], b"====1700000000.000049-D\n");
    assert_eq!(&out[offset..], &[0x20; 92]);
    for seconds in [i64::MIN, -1, 0, i64::MAX] {
        let header = Stamp {
            seconds,
            compressed: true,
            ..STAMP
        };
        assert_eq!(log.dump(&sim, header, b"text"), Ok(4));
        assert_eq!(log.stamp().unwrap().0, header);
    }
    assert_eq!(
        Stamp::decode(b"====-1.821\n payload"),
        Ok((
            Stamp {
                seconds: -1,
                micros: 821,
                compressed: false
            },
            11
        ))
    );
    for bad in [
        b"".as_slice(),
        b"====1.\n",
        b"====-.1\n",
        b"====1.1000000\n",
        b"====1.6-X\n",
        b"====9223372036854775808.0-D\n",
    ] {
        assert!(Stamp::decode(bad).is_err());
    }
}

proptest! {
    #[test]
    fn rolling_window(cap in 1usize..109,writes in prop::collection::vec(prop::collection::vec(any::<u8>(),0..140),0..9),n in any::<usize>()){
        let sim=Sim::new(Model::default(),DMA_BASE);
        let mut log=Controller::new(sim.mmio(),Config{offset:4,bytes:cap+12,..CFG}).unwrap();
        log.clear(&sim).unwrap();
        let mut history=Vec::new();
        for data in writes{
            let written=log.append(&sim,&data).unwrap();
            prop_assert_eq!(written,data.len().min(cap));
            history.extend(data);
            let kept=&history[history.len().saturating_sub(cap)..];
            let mut out=vec![0;cap+1];
            let start=n%(kept.len()+1);
            let count=log.read(start,&mut out).unwrap();
            prop_assert_eq!(&out[..count],&kept[start..]);
            let all=log.read(0,&mut out).unwrap();
            prop_assert_eq!(&out[..all],kept);
        }
        sim.with_device(|m,_|{
            assert_eq!(&m.image()[..4],&[0;4]);
            assert!(m.image()[16+cap..].iter().all(|&b| b==0));
        });
    }
    #[test]
    fn header_text(seconds in any::<i64>(),micros in 0u32..1_000_000,compressed in any::<bool>()){
        let stamp=Stamp{seconds,micros,compressed};
        let mut scratch=[0;MAX_HEADER];
        let prefix=stamp.encode(&mut scratch).unwrap();
        let expected=format!("===={seconds}.{micros:06}-{}\n",if compressed{'C'}else{'D'});
        prop_assert_eq!(prefix,expected.as_bytes());
        prop_assert_eq!(Stamp::decode(prefix),Ok((stamp,prefix.len())));
    }
    #[test]
    fn arbitrary_header(bytes in prop::collection::vec(any::<u8>(),0..72)){
        if let Ok((stamp,n))=Stamp::decode(&bytes){
            prop_assert!((1..=bytes.len()).contains(&n));
            prop_assert!(stamp.micros<1_000_000);
        }
    }
    #[test]
    fn partition(size in any::<usize>(),record in any::<usize>(),pmsg in any::<usize>(),trace in any::<usize>(),console in any::<usize>(),trace_zones in any::<u16>()){
        if let Ok(layout)=Layout::new(size,Sections{record,pmsg,console,trace,trace_zones,trace_version:0}){
            let mut end=0;
            for section in [Section::Dump(layout.dumps().saturating_sub(1)),Section::Console,Section::Trace(layout.traces().saturating_sub(1)),Section::Pmsg]{
                if let Ok(zone)=layout.zone(section){
                    prop_assert!(zone.capacity().is_ok());
                    prop_assert!(zone.offset>=end);
                    end=zone.offset+zone.bytes;
                    prop_assert!(end<=size);
                }
            }
        }
    }
}

#[test]
fn erased_window_initializes_with_no_retained_header() {
    let sim = Sim::new(
        Model::new(ModelConfig {
            bytes: CFG.bytes,
            fill: 0xff,
        }),
        DMA_BASE,
    );
    let mut log = Controller::new(sim.mmio(), CFG).unwrap();
    assert_eq!(log.start(&sim), Err(Error::Gone));
    log.clear(&sim).unwrap();
    assert_eq!(log.header(), Ok(Header::EMPTY));
    assert_eq!(log.append(&sim, &[0xff; 6]), Ok(6));
    let mut out = [0; 6];
    assert_eq!(log.read(0, &mut out), Ok(6));
    assert_eq!(out, [0xff; 6]);
}

#[test]
fn full_inherited_boundary_and_full_replacement() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut log = Controller::new(sim.mmio(), CFG).unwrap();
    let cap = log.capacity();
    sim.with_device(|m, _| {
        assert!(m.seed(CFG, &[4; 116]));
        m.inject(Disturbance::Word(START.offset, cap));
    });
    assert_eq!(
        log.start(&sim),
        Ok(Header {
            size: cap,
            start: cap
        })
    );
    log.append(&sim, &[0xaa; 116]).unwrap();
    assert_eq!(
        log.header(),
        Ok(Header {
            size: cap,
            start: 0
        })
    );
    let mut out = [0; 116];
    assert_eq!(log.read(0, &mut out), Ok(116));
    assert_eq!(out, [0xaa; 116]);
}
