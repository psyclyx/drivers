//! TPDA fields, ATB paths and recovery.
use coresight::{
    PortError, TraceId,
    regs::{CLAIMCLR, CLAIMSET},
};
use coresight_tpda::{
    Combined, Config, Controller, Fault, Flush, Format, Invalid, Mode, Part, State, Unsupported,
    Width,
    regs::{TPDA_CR, TPDA_FPID_CR, TPDA_FREQREQ_VAL, TPDA_PN_CR, TPDA_SYNCR},
    wire,
};
use coresight_tpda_model::{Dataset, Fault as Event, Model, ModelConfig};
use hw::AmbaId;
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn config() -> Config {
    let mut cfg = Config::new(TraceId::new(55).unwrap());
    cfg.mode |= Mode::TRIG_ASYNC | Mode::TRIG_FLAG_TS | Mode::CMB_CHANNEL;
    cfg.frequency = Some(24_000_000);
    cfg.connect(
        31,
        Format {
            bc: Some(Width::Bits64),
            tc: None,
            dsb: Some(Width::Bits32),
            cmb: Combined::Bits64,
        },
    )
    .unwrap();
    cfg.connect(3, Format::DEFAULT).unwrap();
    cfg
}
proptest! {
    #[test]fn formats(old in any::<u32>(),wide in any::<bool>(),on in any::<bool>()){
        let f=Format{tc:Some(if wide{Width::Bits64}else{Width::Bits32}),..Format::DEFAULT};
        let v=f.control(old,on);
        prop_assert_eq!(v&0x10,old&0x10);
        prop_assert_eq!(v&0x100,old&0x100);
        prop_assert_eq!(v&0x20!=0,wide);
        prop_assert_eq!(v&0xc0,0);
        prop_assert_eq!(v&0xe,0xa);
        prop_assert_eq!(v&1!=0,on);
        prop_assert_eq!(v>>9,old>>9);
    }
    #[test]fn control(old in any::<u32>(),id in 1u8..112,mode in 0u32..32){
        let mut c=Config::new(TraceId::new(id).unwrap());
        c.mode=Mode(((mode&15)<<2)|((mode&16)<<16));
        let v=c.control(old).unwrap();
        prop_assert_eq!(v>>6&127,u32::from(id));
        prop_assert_eq!(v>>13&127,0);
        prop_assert_eq!(v&0x0010_003c,c.mode.0);
        prop_assert_eq!(v&0xffe0_0003,old&0xffe0_0003);
    }
}
#[test]
fn routes() {
    let mut initial = ModelConfig::default();
    initial.ports[31] = 0x120;
    let s = Sim::new(Model::new(initial), DMA_BASE);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    c.start(&s).unwrap();
    c.acquire(&s, 31).unwrap();
    c.acquire(&s, 31).unwrap();
    c.acquire(&s, 3).unwrap();
    assert_eq!(c.routes().users(31), Ok(2));
    assert_eq!(
        c.acquire(&s, 32),
        Err(Invalid::Port(PortError::Port(32)).into())
    );
    assert_eq!(
        c.acquire(&s, 1),
        Err(Invalid::Port(PortError::Port(1)).into())
    );
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDA_CR), 0x0010_0000 | (55 << 6) | 0x36);
        assert_eq!(m.word(TPDA_FREQREQ_VAL), 24_000_000);
        assert_eq!(m.word(TPDA_SYNCR), 4095);
        for (kind, bits) in [
            (Dataset::Bc, 64),
            (Dataset::Tc, 64),
            (Dataset::Cmb, 64),
            (Dataset::Dsb, 32),
        ] {
            let sample = m.sample(31, kind, u64::MAX).unwrap();
            assert_eq!(sample.bits, bits);
            assert_eq!(sample.id, 55);
        }
        assert_eq!(m.sample(3, Dataset::Cmb, 0x1234).unwrap().value, 0x34);
        assert_eq!(m.sample(1, Dataset::Dsb, 0), None);
    });
    c.release(&s, 31).unwrap();
    assert_eq!(c.routes().enabled(), 0x8000_0008);
    c.suspend(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.sample(31, Dataset::Bc, 0)), None);
    s.with_device(|m, _| m.inject(Event::PowerLoss));
    c.resume(&s).unwrap();
    c.release(&s, 3).unwrap();
    assert_eq!(c.routes().enabled(), 0x8000_0000);
    assert!(
        s.with_device(|m, _| m.sample(31, Dataset::Dsb, 7))
            .is_some()
    );
    c.stop(&s).unwrap();
    assert_eq!(c.routes().enabled(), 0);
}
#[test]
fn flush() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.flush(&s, Flush::All), Err(Invalid::State.into()));
    c.acquire(&s, 31).unwrap();
    assert_eq!(c.flush(&s, Flush::Ports(8)), Err(Invalid::Flush.into()));
    c.flush(&s, Flush::Ports(1 << 31)).unwrap();
    assert_eq!(c.flush_status().unwrap().ports, 1 << 31);
    s.with_device(|m, _| m.complete(u32::MAX, 1 << 31));
    let status = c.flush_status().unwrap();
    assert_eq!(status.status, u32::MAX);
    assert_eq!(status.errors, 1 << 31);
    c.flush(&s, Flush::All).unwrap();
    assert!(c.flush_status().unwrap().global);
    s.with_device(|m, _| m.complete(0, 0));
    assert!(!c.flush_status().unwrap().global);
    c.stop(&s).unwrap();
}
#[test]
fn denied() {
    for value in 0..256 {
        let permitted = (0..4).all(|field| ((value >> (2 * field)) & 3) != 2);
        assert_eq!(wire::authorized(value), permitted);
    }
    let mut model = ModelConfig::default();
    model.management.auth = 0xbf;
    let s = Sim::new(Model::new(model), DMA_BASE);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    assert_eq!(c.start(&s), Err(Unsupported::Access.into()));
    assert_eq!(s.with_device(|m, _| m.block.tags()), 0);
}
#[test]
fn busy() {
    let mut model = ModelConfig::default();
    model.ports[3] = 1;
    let s = Sim::new(Model::new(model), DMA_BASE);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    assert_eq!(c.start(&s), Err(Fault::Busy(3).into()));
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(TPDA_PN_CR.at(3, 4))), 1);
}
#[test]
fn interrupted() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), config()).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::Ignore(TPDA_SYNCR.offset)));
    assert!(c.acquire(&s, 3).is_err());
    assert_eq!(c.routes().enabled(), 0);
    assert_eq!(c.state(), State::Failed);
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(TPDA_PN_CR.at(3, 4))) & 1, 0);
    c.start(&s).unwrap();
    c.acquire(&s, 31).unwrap();
    s.with_device(|m, _| m.inject(Event::Shared(0)));
    assert_eq!(c.acquire(&s, 3), Err(Fault::Context.into()));
    c.stop(&s).unwrap();
}

/// The aggregators of SM8850 (`arm,primecell-periphid = <0xf0f00>`). Invasive
/// debug reads as disabled there and no driver touches the claim tags, so
/// neither may stop the trace.
#[test]
fn second_part() {
    let mut model = ModelConfig::default();
    model.management.pid = AmbaId(0x000f_0f00);
    model.management.auth = 0xaa;
    model.management.tags = 0xf;
    model.ports[31] = 0x13e;
    let s = Sim::new(Model::new(model), DMA_BASE);
    let mut cfg = Config::new(TraceId::new(76).unwrap());
    cfg.mode |= Mode::TRIG_FLAG_TS;
    cfg.connect(
        31,
        Format {
            cmb: Combined::Bits32,
            ..Format::DEFAULT
        },
    )
    .unwrap();
    cfg.connect(
        4,
        Format {
            dsb: Some(Width::Bits64),
            ..Format::DEFAULT
        },
    )
    .unwrap();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    c.start(&s).unwrap();
    c.acquire(&s, 31).unwrap();
    c.acquire(&s, 4).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(TPDA_CR), (76 << 6) | 0x14);
        // Size of the DSB cleared, hold time and counter sizes kept.
        assert_eq!(m.word(TPDA_PN_CR.at(31, 4)), 0x7f);
        assert_eq!(m.word(TPDA_PN_CR.at(4, 4)), 0x101);
        assert_eq!(m.word(TPDA_SYNCR), 0xfff);
        assert_eq!(m.sample(31, Dataset::Cmb, 7).unwrap().bits, 32);
        assert_eq!(m.block.tags(), 0xf);
    });
    c.suspend(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::PowerLoss));
    c.resume(&s).unwrap();
    c.stop(&s).unwrap();
    let trace = s.trace();
    assert_eq!(query::writes(&trace, TPDA_FREQREQ_VAL.offset).count(), 0);
    assert!(query::writes(&trace, TPDA_FPID_CR.offset).count() > 0);
    for r in [CLAIMSET, CLAIMCLR] {
        assert_eq!(query::writes(&trace, r.offset).count(), 0);
        assert_eq!(query::reads(&trace, r.offset).count(), 0);
    }
}
#[test]
fn second_part_settings() {
    assert_eq!(Part::decode(AmbaId(0x001f_0f42)), Ok(Part::Second));
    assert_eq!(Part::decode(AmbaId(0x000b_b969)), Ok(Part::First));
    for id in [0x000f_0e00, 0x000f_0c00, 0x000b_b968] {
        assert_eq!(Part::decode(AmbaId(id)), Err(Unsupported::Identity.into()));
    }
    let mut model = ModelConfig::default();
    model.management.pid = AmbaId(0x000f_0f00);
    // The common configuration asks for 64-bit basic counts and a frequency.
    let mut counts = config();
    counts.frequency = None;
    let mut frequency = Config::new(TraceId::new(55).unwrap());
    frequency.connect(3, Format::DEFAULT).unwrap();
    frequency.frequency = Some(1);
    for cfg in [counts, frequency] {
        let s = Sim::new(Model::new(model), DMA_BASE);
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        assert_eq!(c.start(&s), Err(Unsupported::Setting.into()));
        c.stop(&s).unwrap();
        assert_eq!(s.with_device(|m, _| m.word(TPDA_CR)), 0);
    }
}
