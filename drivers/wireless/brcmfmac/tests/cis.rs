//! Read-only module identity before firmware selection.
mod common;
use brcmfmac::{
    Controller, Error, Fault, Invalid, State,
    regs::{self, config::CORE2_WIN},
    wire::cis::Module,
};
use brcmfmac_model::{Fault as Inject, ModelConfig, TCM};
use common::{config, image, world, world_with};
use hw::{PciConfig, Window};
use probe::{Faulty, FaultyConfig, Record, Removal};
use proptest::prelude::*;

fn tuples() -> [u8; 88] {
    let mut v = [0xff; 88];
    v[..17].copy_from_slice(&[
        0x80, 2, 2, 0, 0, 0x80, 5, 0x81, 0x10, 0, 0x22, 0x36, 0x80, 3, 0x1b, 0x18, 2,
    ]);
    v
}

#[test]
fn secondary_aperture_only_while_halted() {
    let (s, mut c, p) = world();
    p.write32(CORE2_WIN, 0x1800_3000);
    s.with_device(|m, _| m.module_records(&tuples()));
    assert_eq!(c.module(&p, TCM), Err(Invalid::State.into()));
    s.run(c.prepare(&s, &p)).unwrap();
    let start = s.records().len();
    assert_eq!(c.module(&p, 0x4000), Err(Invalid::Config.into()));
    assert_eq!(s.records().len(), start);
    let m = c.module(&p, TCM).unwrap().unwrap();
    assert_eq!(m.vendor(), &[0x10, 0, 0x22, 0x36]);
    assert_eq!(m.board_type, 0x218);
    assert_eq!(p.read32(CORE2_WIN), 0x1800_3000);
    let mut count = 0;
    for r in &s.records()[start..] {
        if let Record::Mmio(io) = r.record {
            assert!(hw::regmap::lookup(regs::BAR0, io.offset).is_some());
            if io.offset >= 0x4000 {
                count += 1;
            }
        }
    }
    assert_eq!(count, 22);
    s.run(c.boot(&s, &p, &image())).unwrap();
    assert_eq!(c.module(&p, TCM), Err(Invalid::State.into()));
}

#[test]
fn selector_must_recover_before_boot() {
    for stop in [false, true] {
        let (s, mut c, p) = world();
        p.write32(CORE2_WIN, 0x1800_3000);
        s.run(c.prepare(&s, &p)).unwrap();
        s.with_device(|m, _| m.inject(Inject::CisRestore));
        assert!(matches!(
            c.module(&p, TCM),
            Err(Error::Device(Fault::Config {
                offset: CORE2_WIN,
                ..
            }))
        ));
        assert_eq!(c.state(), State::Halted);
        assert_eq!(s.run(c.boot(&s, &p, &image())), Err(Invalid::State.into()));
        s.with_device(|m, _| m.inject(Inject::None));
        if stop {
            s.run(c.stop(&s, &p)).unwrap();
        } else {
            assert_eq!(c.module(&p, TCM), Ok(None));
            s.run(c.boot(&s, &p, &image())).unwrap();
        }
        assert_eq!(p.read32(CORE2_WIN), 0x1800_3000);
    }
}

#[test]
fn absent_erased_and_malformed() {
    let (s, mut c, p) = world();
    s.run(c.prepare(&s, &p)).unwrap();
    for raw in [[0; 88], [0xff; 88]] {
        s.with_device(|m, _| m.module_records(&raw));
        assert_eq!(c.module(&p, TCM), Ok(None));
    }
    let mut raw = tuples();
    raw[6] = 0x80;
    s.with_device(|m, _| m.module_records(&raw));
    assert_eq!(c.module(&p, TCM), Err(Fault::Cis.into()));
    assert_eq!(p.read32(CORE2_WIN), 0);
    let (s, mut c, p) = world_with(ModelConfig {
        chip: 0x4394,
        ..ModelConfig::default()
    });
    s.run(c.prepare(&s, &p)).unwrap();
    let start = s.records().len();
    assert_eq!(c.module(&p, TCM), Ok(None));
    assert_eq!(s.records().len(), start);
}

#[test]
fn tuple_layout_and_lengths() {
    for bytes in [
        &[0x80][..],
        &[0x80, 0],
        &[0x80, 1, 0x81],
        &[0x80, 1, 0x1b],
        &[0x80, 4, 0x1b, 1, 2, 3],
        &[0x80, 2, 0x81, 1, 0x80, 2, 0x81, 2],
        &[0x80, 10, 0x81, 1, 2, 3, 4, 5, 6, 7, 8, 9],
    ] {
        assert_eq!(Module::parse(bytes), Err(Fault::Cis.into()));
    }
    assert_eq!(Module::parse(&[0x80, 2, 0x81, 2, 0xff]), Ok(None));
    let m = Module::parse(&[0x80, 2, 0x1b, 5, 0x21, 1, 9, 0x80, 2, 0x81, 2])
        .unwrap()
        .unwrap();
    assert_eq!((m.board_type, m.vendor()), (5, &[2][..]));
}

proptest! {
    #[test]
    fn all_module_identifiers(v in prop::collection::vec(any::<u8>(),1..=8),ty in 1u16..=u16::MAX){
        let mut b=vec![0x80,(v.len()+1)as u8,0x81];
        b.extend_from_slice(&v);
        b.extend_from_slice(&[0x80,3,0x1b]);
        b.extend_from_slice(&ty.to_le_bytes());
        let m=Module::parse(&b).unwrap().unwrap();
        prop_assert_eq!(m.vendor(),&v);
        prop_assert_eq!(m.board_type,ty);
        for i in 0..b.len(){prop_assert!(!matches!(Module::parse(&b[..i]),Ok(Some(_))));}
    }
}

#[test]
fn surprise_removal_at_every_access() {
    let run = |k| {
        let (s, _, p) = world();
        let plan = Removal::after(k);
        let bar = Faulty::new(s.mmio(), &plan);
        let pci = FaultyConfig::new(p, &plan);
        let mut c = Controller::new(
            Window::new(&bar, 0),
            Window::new(&bar, TCM),
            config(ModelConfig::default()),
        )
        .unwrap();
        s.with_device(|m, _| m.module_records(&tuples()));
        s.run(c.prepare(&s, &pci)).unwrap();
        let start = plan.accesses();
        let observed = c.module(&pci, TCM);
        if plan.lost_reads() == 0 {
            assert_eq!(observed, Module::parse(&tuples()));
        } else {
            assert_eq!(observed, Err(Error::Gone));
        }
        (start, plan.accesses())
    };
    let (start, end) = run(u64::MAX);
    println!("CIS {}", end - start);
    for k in start..=end {
        run(k);
    }
}
