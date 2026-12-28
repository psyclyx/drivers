//! USB sequencing, nonaliasing apertures, event wiring and byte thresholds.
use coresight::regs::{CLAIMCLR, CLAIMSET};
use probe::query;
use proptest::prelude::*;
use qcom_qdss::{
    Block, Controller, Error, Fault, Features, Invalid, Router, State, Unsupported, Usb,
    regs::{
        CSR_ATID, CSR_BYTECNTVAL as COUNT, CSR_STMEXTHWCTRL as EVENTS, CSR_USBBAMCTRL as BAM,
        CSR_USBFLSHCTRL as FLUSH,
    },
    wire,
};
use qcom_qdss_model::{Fault as Inject, Model, ModelConfig};
use sim::{DMA_BASE, Sim};

#[test]
fn features() {
    let h = Sim::new(Model::default(), DMA_BASE);
    for f in 0..=u8::MAX {
        assert_eq!(
            Controller::new(h.mmio(), Features(f)).is_ok(),
            (1..=15).contains(&f) || f == 24
        );
    }
    let mut c = Controller::new(h.mmio(), Features::ALWAYS_ON).unwrap();
    assert_eq!(c.timestamp(&h), Err(Invalid::State.into()));
    assert_eq!(h.trace().len(), 0);
    c.start(&h).unwrap();
    let point = h.trace().len();
    assert_eq!(c.events(&h, 0, 1), Err(Unsupported::Function.into()));
    assert_eq!(c.counter(&h, 0), Err(Unsupported::Function.into()));
    assert_eq!(c.usb(&h, None), Err(Unsupported::Function.into()));
    assert_eq!(point, h.trace().len());
}
#[test]
fn time() {
    for features in [Features::TIMESTAMP, Features::ALWAYS_ON] {
        let h = Sim::new(
            Model::new(ModelConfig {
                features,
                hz: 1_000_000,
                epoch: 0xffff_ffff,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(h.mmio(), features).unwrap();
        c.start(&h).unwrap();
        let start = c.timestamp(&h).unwrap();
        h.advance(hw::time::us(500));
        let end = c.timestamp(&h).unwrap();
        assert_eq!(end - start, 500);
        assert!(end > 0xffff_ffff);
        h.with_device(|m, _| m.vanish());
        assert_eq!(c.timestamp(&h), Err(Error::Gone));
    }
}
#[test]
fn usb() {
    let h = Sim::new(
        Model::new(ModelConfig {
            bam: 0x40,
            flush: 0x0010_0001,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), Features::USB).unwrap();
    c.start(&h).unwrap();
    let mut r = Usb::new(Block::B1024);
    c.usb(&h, Some(r)).unwrap();
    assert_eq!(
        c.usb(&h, Some(Usb::new(Block::B256))),
        Err(Invalid::Block.into())
    );
    r.period = Some(0xffff);
    c.usb(&h, Some(r)).unwrap();
    r.period = None;
    c.usb(&h, Some(r)).unwrap();
    h.with_device(|m, _| {
        assert_eq!(m.word(BAM), 0x46);
        assert_eq!(m.word(FLUSH), 0x0013_fffd);
    });
    r.period = Some(0);
    c.usb(&h, Some(r)).unwrap();
    c.stop(&h).unwrap();
    let trace = h.trace();
    let bam = query::writes(&trace, BAM.offset).collect::<Vec<_>>();
    let flush = query::writes(&trace, FLUSH.offset).collect::<Vec<_>>();
    assert_eq!(
        bam.iter().map(|x| x.1).collect::<Vec<_>>(),
        [0x42, 0x46, 0x42]
    );
    assert_eq!(
        flush.iter().map(|x| x.1).collect::<Vec<_>>(),
        [
            0x0010_2001,
            0x0010_2003,
            0x0013_ffff,
            0x0013_fffd,
            0x0010_0001,
            0x0010_0003,
            0x0010_0001
        ]
    );
    assert!(
        query::find_write(&trace, BAM.offset, |v| v == 0x46).unwrap()
            < query::find_write(&trace, FLUSH.offset, |_| true).unwrap()
    );
    assert!(
        query::rfind(&trace, |r| r.is_write_to(FLUSH.offset)).unwrap()
            < query::rfind(&trace, |r| r.is_write_to(BAM.offset)).unwrap()
    );
    for r in [CLAIMSET, CLAIMCLR] {
        assert_eq!(query::writes(&trace, r.offset).count(), 0);
    }
}
#[test]
fn busy() {
    for (count, flush, bam) in [(u32::MAX, 0, 0), (0, 2, 0), (0, 0, 4)] {
        let cfg = ModelConfig {
            count,
            flush,
            bam,
            ..ModelConfig::default()
        };
        let h = Sim::new(Model::new(cfg), DMA_BASE);
        let mut c = Controller::new(h.mmio(), cfg.features).unwrap();
        assert_eq!(c.start(&h), Err(Fault::Busy.into()));
        c.stop(&h).unwrap();
        h.with_device(|m, _| {
            assert_eq!(m.word(BAM), bam);
            assert_eq!(m.word(FLUSH), flush);
            assert_eq!(m.word(COUNT), count);
        });
    }
}
#[test]
fn retry() {
    let h = Sim::new(
        Model::new(ModelConfig {
            events: [123; 4],
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), ModelConfig::default().features).unwrap();
    c.start(&h).unwrap();
    assert_eq!(c.events(&h, 4, 0), Err(Invalid::Bank(4).into()));
    c.events(&h, 1, 55).unwrap();
    c.events(&h, 1, u32::MAX).unwrap();
    h.with_device(|m, _| m.inject(Inject::Ignore(FLUSH.offset)));
    assert!(c.usb(&h, Some(Usb::new(Block::B512))).is_err());
    assert_eq!(c.state(), State::Failed);
    h.with_device(|m, _| {
        assert!(m.block.locked());
        assert_eq!(m.word(BAM), 5);
        m.inject(Inject::Ignore(BAM.offset));
    });
    assert!(c.stop(&h).is_err());
    c.stop(&h).unwrap();
    h.with_device(|m, _| {
        assert_eq!(m.word(BAM), 1);
        assert_eq!(m.word(EVENTS.at(1, 4)), 123);
    });
}
#[test]
fn counter() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Features::COUNT).unwrap();
    c.start(&h).unwrap();
    assert_eq!(c.counter(&h, 17), Err(Invalid::Bytes(17).into()));
    c.counter(&h, 8).unwrap();
    assert_eq!(h.with_device(|m, _| m.produce(u64::MAX)), u64::MAX / 8);
    assert_eq!(h.with_device(|m, _| m.produce(1)), 1);
    c.counter(&h, u64::from(u32::MAX) * 8).unwrap();
    c.suspend(&h).unwrap();
    assert_eq!(h.with_device(|m, _| m.produce(u64::MAX)), 0);
    c.resume(&h).unwrap();
    assert_eq!(h.with_device(|m, _| m.produce(1 << 35)), 1);
    c.suspend(&h).unwrap();
    let len = h.trace().len();
    c.stop(&h).unwrap();
    assert_eq!(len, h.trace().len());
}
#[test]
fn trace_ids_of_a_router() {
    use coresight::TraceId;
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Features::COUNT).unwrap();
    let id = |n| TraceId::new(n).unwrap();
    assert_eq!(
        c.admit(&h, Router::Apps, id(1), true),
        Err(Invalid::State.into())
    );
    c.start(&h).unwrap();
    let word = |i: usize| h.with_device(|m, _| m.word(CSR_ATID.at(i, 4)));
    c.admit(&h, Router::Apps, id(33), true).unwrap();
    c.admit(&h, Router::Apps, id(35), true).unwrap();
    c.admit(&h, Router::Modem, id(0x6f), true).unwrap();
    assert_eq!((word(1), word(7)), (0b1010, 1 << 15));
    let trace = h.trace();
    assert_eq!(query::count_writes(&trace, 0x108 + 12), 1);
    // Power loss across suspend.
    c.suspend(&h).unwrap();
    assert_eq!((word(1), word(7)), (0, 0));
    h.with_device(|m, _| m.inject(Inject::PowerLoss));
    c.resume(&h).unwrap();
    assert_eq!((word(1), word(7)), (0b1010, 1 << 15));
    c.admit(&h, Router::Apps, id(33), false).unwrap();
    assert_eq!(word(1), 0b1000);
    // A write that did not land leaves the bit to stop.
    h.with_device(|m, _| m.inject(Inject::Ignore(CSR_ATID.at(1, 4).offset)));
    assert!(c.admit(&h, Router::Apps, id(35), false).is_err());
    assert_eq!(c.state(), State::Failed);
    c.stop(&h).unwrap();
    assert_eq!((word(1), word(7)), (0, 0));
}
#[test]
fn trace_ids_need_the_main_window() {
    let h = Sim::new(
        Model::new(ModelConfig {
            features: Features::ALWAYS_ON,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(h.mmio(), Features::ALWAYS_ON).unwrap();
    c.start(&h).unwrap();
    assert_eq!(
        c.admit(&h, Router::Apps, coresight::TraceId::new(1).unwrap(), true),
        Err(Unsupported::Function.into())
    );
}
#[test]
fn stm() {
    use coresight::TraceId;
    use coresight_stm::{Config, Controller as Stm, Events};
    use coresight_stm_model::{Model as Sink, STIMULUS};
    let h = Sim::new(Model::default(), DMA_BASE);
    let s = Sim::new(Sink::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Features::EVENTS).unwrap();
    let mut cfg = Config::new(TraceId::new(15).unwrap(), 32);
    cfg.events = Some(Events {
        bank: 1,
        enable: 0x0f,
        triggers: 0x0a,
    });
    let mut sink = Stm::new(s.mmio(), hw::Window::new(s.mmio(), STIMULUS), cfg).unwrap();
    sink.start(&s).unwrap();
    c.start(&h).unwrap();
    c.events(&h, 1, 0x5a).unwrap();
    // The fixture wires this control word as a bit-per-source mask.
    let route = || h.with_device(|m, _| m.word(EVENTS.at(1, 4))) & 0xf8;
    assert_eq!(s.with_device(|m, _| m.hardware(1, route())), 8);
    c.stop(&h).unwrap();
    assert_eq!(s.with_device(|m, _| m.hardware(1, route())), 0);
    s.run_within(hw::time::ms(1000), sink.stop(&s))
        .unwrap()
        .unwrap();
}
proptest! {
 #[test]
 fn encodings(n in any::<u64>(), seed in any::<u32>(), period in any::<u16>()){
    prop_assert_eq!(wire::count(n).is_ok(),n%8==0 && u32::try_from(n/8).is_ok());
    let usb=Usb{block:Block::B2048,period:Some(period)};
    prop_assert_eq!(usb.flush(seed),(seed & !0x0003_fffe) | (u32::from(period)*4) | 2);
 }
 #[test]
 fn edges(n in 1u32..=u32::MAX,a in any::<u64>(),b in any::<u64>()){
    let mut m=Model::new(ModelConfig{count:n,..ModelConfig::default()});
    let edges=m.produce(a)+m.produce(b);
    prop_assert_eq!(u128::from(edges),(u128::from(a)+u128::from(b))/(8*u128::from(n)));
 }
}
