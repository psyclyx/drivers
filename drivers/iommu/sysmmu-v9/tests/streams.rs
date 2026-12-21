//! Stream selector lifetime and register encoding.
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use sysmmu_v9::{
    Block, Config, Controller, Error, Fault, Invalid, Mode, State, Stream,
    regs::{PMMU_INDICATOR, STREAM_CFG, STREAM_MATCH_MASK, STREAM_MATCH_SID},
    wire::ROOT,
};
use sysmmu_v9_model::{Injection, Model, ModelConfig};

#[test]
fn selector_recovered_after_ignored_write() {
    let m = Model::new(ModelConfig {
        private: 5,
        entries: 70,
        shared_tlbs: 31,
        private_tlbs: 27,
        ..ModelConfig::default()
    });
    let s = Sim::new(m, DMA_BASE);
    let b = Block::new(s.alloc(ROOT, 4096)).unwrap();
    let words = [0x1e1a_016b, 0x301, 0x123, 0x7ff];
    let stream = Stream::decode(Mode::System, 4, 55, words).unwrap();
    let entries = [stream];
    let mut c = Controller::new(
        s.mmio(),
        &b,
        Config {
            streams: &entries,
            ..Config::SYSTEM
        },
    );
    let register = STREAM_CFG.at(55, 16);
    s.with_device(|m, _| {
        m.set(PMMU_INDICATOR.offset, 2);
        m.inject(Injection::Ignore(register.offset));
    });
    assert_eq!(
        c.start(&s),
        Err(Error::Device(Fault::Write(register.offset)))
    );
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| {
        assert_eq!(m.reg(PMMU_INDICATOR.offset), 2);
        assert_eq!(m.stream(4, 55), [0; 4]);
    });
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(PMMU_INDICATOR.offset), 2);
        assert_eq!(m.stream(4, 55), words);
        assert_eq!(m.stream(2, 55), [0; 4]);
    });
    c.suspend(&s).unwrap();
    s.with_device(|m, _| m.inject(Injection::PowerLoss));
    c.resume(&s).unwrap();
    s.with_device(|m, _| assert_eq!(m.stream(4, 55), words));
}

#[test]
fn verify_both_sid_words_before_activating_a_restored_stream() {
    for mode in [Mode::System, Mode::Pcie] {
        let words = [
            0,
            0x300 | u32::from(mode == Mode::System),
            u32::MAX,
            u32::MAX,
        ];
        let streams = [Stream::decode(mode, 1, 2, words).unwrap()];
        for reg in [STREAM_MATCH_SID.at(2, 16), STREAM_MATCH_MASK.at(2, 16)] {
            let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
            let b = Block::new(s.alloc(ROOT, 4096)).unwrap();
            let mut c = Controller::new(
                s.mmio(),
                &b,
                Config {
                    mode,
                    streams: &streams,
                    ..Config::SYSTEM
                },
            );
            c.start(&s).unwrap();
            s.with_device(|m, _| assert_eq!(m.stream(1, 2), words));
            c.suspend(&s).unwrap();
            s.with_device(|m, _| {
                m.inject(Injection::PowerLoss);
                m.inject(Injection::Ignore(reg.offset));
            });
            assert_eq!(c.resume(&s), Err(Error::Device(Fault::Write(reg.offset))));
            assert_eq!(c.state(), State::Failed);
            s.with_device(|m, _| {
                assert_eq!(m.reg(PMMU_INDICATOR.offset), 0);
                assert_eq!(m.stream(1, 2)[1], 0);
                assert_eq!(m.stream(0, 2), [0; 4]);
            });
            c.stop(&s).unwrap();
            c.start(&s).unwrap();
            s.with_device(|m, _| assert_eq!(m.stream(1, 2), words));
        }
    }
}

#[test]
fn reserved_encodings() {
    let bad = Err(Error::Invalid(Invalid::Stream));
    for bits in [0xc, 0x70, 0x80, 0x200] {
        assert_eq!(Stream::decode(Mode::System, 0, 1, [bits, 0, 0, 0]), bad);
    }
    assert_eq!(Stream::decode(Mode::System, 0, 0, [0x108, 1, 0, 0]), bad);
    assert_eq!(Stream::decode(Mode::System, 0, 3, [0, 0x200, 0, 0]), bad);
    assert_eq!(Stream::decode(Mode::Pcie, 0, 3, [0, 0x201, 1, 1]), bad);
    assert_eq!(Stream::decode(Mode::Pcie, 0, 0, [0x100, 0, 0, 0]), bad);
    assert_eq!(Stream::decode(Mode::System, 8, 1, [0; 4]), bad);
    assert_eq!(Stream::decode(Mode::System, 0, 255, [0; 4]), bad);
}

proptest! {
    #[test]
    fn encode_any_stream(
        bank in 0..8u8, index in 1..255u8, caches:u16, log in 0..7u32,
        dir in 0..3u32, prefetch in 0..4u32, stage2:bool,
        access in 0..4u32, system:bool, sid:u32, mask:u32
    ) {
        let mode=if system {Mode::System} else {Mode::Pcie};
        let cfg=u32::from(caches)<<16 | u32::from(stage2 && system)<<8 | log<<4 | dir<<2 | prefetch;
        let words=[cfg,access<<8 | u32::from(system),sid,mask];
        let stream=Stream::decode(mode,bank,index,words).unwrap();
        prop_assert_eq!(stream.tlb.burst,1<<log);
        prop_assert_eq!(stream.tlb.private,caches as u8);
        prop_assert_eq!(stream.tlb.shared,(caches>>8) as u8);
        prop_assert_eq!(stream.words(mode),Ok(words));
    }
}
