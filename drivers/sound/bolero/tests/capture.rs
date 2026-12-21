//! Settling and microphone clock arbitration.
mod common;
use bolero::{Bank, Corner, Error, Input, Invalid, Version, regs as r};
use common::{config, mic, start, world, world_with};
use hw::time::us;
use lpass_clock::{Clocks, Mask};
use proptest::prelude::*;
#[test]
fn delayed_unmute_and_high_pass() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let cap = mic(Bank::Tx, 1, Input::Dmic(7));
    let before = s.now();
    let p = s.run(d.record(&mut slot, &s, cap)).unwrap();
    assert_eq!(p.deadline, Some(before + us(41)));
    assert!(!p.settled());
    s.with_device(|m, _| {
        let state = m.capture(cap.path);
        assert!(state.enabled && state.mute && state.gain == 6);
        assert_eq!(m.value(r::TX_INP_MUX_ADC_MUX0_CFG0.at(1, 8)), 0x80);
        assert_eq!(m.value(r::TX0_TX_PATH_CFG0.at(1, r::PATH)) & 0x60, 0x40);
        assert_eq!(m.value(r::VA_TOP_CSR_DMIC0_CTL.at(3, 4)) & 15, 3);
    });
    s.advance_to(before + us(40));
    assert_eq!(d.advance(&s).unwrap(), p);
    s.advance(us(1));
    let p = d.advance(&s).unwrap();
    assert!(!s.with_device(|m, _| m.capture(cap.path).mute));
    s.advance_to(p.deadline.unwrap());
    assert_eq!(d.advance(&s).unwrap().deadline, Some(s.now() + us(1)));
    assert_eq!(
        s.with_device(|m, _| m.value(r::TX0_TX_PATH_SEC2.at(1, r::PATH)) & 3),
        3
    );
    s.advance(us(1));
    assert!(d.advance(&s).unwrap().settled());
    d.record_gain(cap.path, -84).unwrap();
    assert!(d.record_gain(cap.path, 41).is_err());
    s.with_device(|m, _| {
        assert_eq!(m.capture(cap.path).gain, -84);
        assert_eq!(m.value(r::TX0_TX_PATH_CFG0.at(1, r::PATH)) & 0x60, 0x20);
    });
    s.run(d.stop_recording(&mut slot, &s, cap.path)).unwrap();
    assert!(!s.with_device(|m, _| m.capture(cap.path).enabled));
    assert_eq!(
        s.with_device(|m, _| m.value(r::VA_TOP_CSR_DMIC0_CTL.at(3, 4))),
        0
    );
    assert_eq!(slot.requested(), config().hardware);
}
#[test]
fn pair_follows_fastest_active_consumer() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let va = mic(Bank::Va, 0, Input::Dmic(2));
    let mut second = mic(Bank::Va, 1, Input::Dmic(3));
    second.rate = 32_000;
    let tx = mic(Bank::Tx, 0, Input::Dmic(2));
    let divider = || s.with_device(|m, _| m.value(r::VA_TOP_CSR_DMIC0_CTL.at(1, 4)));
    s.run(d.record(&mut slot, &s, va)).unwrap();
    assert_eq!(divider(), 11);
    s.run(d.record(&mut slot, &s, second)).unwrap();
    assert_eq!(divider(), 9);
    s.run(d.record(&mut slot, &s, tx)).unwrap();
    assert_eq!(divider(), 3);
    assert!(slot.requested().contains(Mask::TX));
    s.run(d.stop_recording(&mut slot, &s, tx.path)).unwrap();
    assert_eq!(divider(), 9);
    assert!(slot.requested().contains(Mask::VA));
    s.run(d.stop_recording(&mut slot, &s, second.path)).unwrap();
    assert_eq!(divider(), 11);
    s.run(d.stop_recording(&mut slot, &s, va.path)).unwrap();
    assert_eq!(divider(), 0);
    assert!(d.progress().settled());
    s.advance(us(500));
    assert!(d.advance(&s).unwrap().settled());
    assert_eq!(s.with_device(|m, _| m.value(r::VA_TOP_CSR_DMIC_CFG)), 0);
}
#[test]
fn shared_adc_release_and_bcs() {
    for version in [Version::V2p0, Version::V2p1] {
        let (s, mut d) = world_with(config(), version);
        let (mut manager, mut supply) = start(&s, &mut d);
        let mut slot = manager.port(&mut supply, 0).unwrap();
        let mut tx = mic(Bank::Tx, 2, Input::SoundWire(3));
        tx.hold = true;
        tx.bcs = Some(7);
        assert_eq!(
            s.run(d.record(&mut slot, &s, tx)),
            Err(Error::Invalid(Invalid::Link))
        );
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
            .unwrap();
        s.run(d.record(&mut slot, &s, tx)).unwrap();
        let mut other = tx;
        other.path.index = 3;
        assert_eq!(
            s.run(d.record(&mut slot, &s, other)),
            Err(Error::Invalid(Invalid::Conflict))
        );
        other.input = Input::SoundWire(2);
        other.bcs = Some(4);
        assert_eq!(
            s.run(d.record(&mut slot, &s, other)),
            Err(Error::Invalid(Invalid::Conflict))
        );
        other.bcs = Some(7);
        s.run(d.record(&mut slot, &s, other)).unwrap();
        assert!(s.run(d.capture_link(&mut slot, &s, None)).is_err());
        d.headset_ready(true).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.value(r::TX0_TX_PATH_SEC7) & 0x40, 0x40);
            if version == Version::V2p0 {
                assert_eq!(m.value(r::TX_TOP_CSR_SWR_CTRL), 0x71);
                assert_eq!(m.value(r::TX_TOP_CSR_SWR_MIC0_CTL), 0x0c);
            } else {
                assert_eq!(m.value(r::VA_TOP_CSR_SWR_CTRL), 7);
            }
        });
        assert!(d.acknowledge_hold(&s, 8).is_err());
        s.advance(us(500));
        let work = d.advance(&s).unwrap();
        assert_eq!(work.release_holds, 12);
        assert_eq!(work.deadline, None);
        assert!(d.acknowledge_hold(&s, 13).is_err());
        let work = d.acknowledge_hold(&s, 8).unwrap();
        assert_eq!(work.release_holds, 4);
        assert_eq!(work.deadline, Some(s.now() + us(62)));
        d.acknowledge_hold(&s, 4).unwrap();
        s.advance(us(61));
        assert!(!d.advance(&s).unwrap().settled());
        s.advance(us(1));
        assert!(d.advance(&s).unwrap().settled());
        s.run(d.stop_recording(&mut slot, &s, tx.path)).unwrap();
        assert_eq!(
            s.with_device(|m, _| m.value(r::TX0_TX_PATH_SEC7) & 0x40),
            0x40
        );
        s.run(d.stop_recording(&mut slot, &s, other.path)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.value(r::TX0_TX_PATH_SEC7) & 0x40, 0);
            assert_eq!(m.value(r::TX_TOP_CSR_SWR_CTRL), 0);
            assert_eq!(m.value(r::VA_TOP_CSR_SWR_CTRL), 0);
        });
        s.run(d.capture_link(&mut slot, &s, None)).unwrap();
    }
}
#[test]
fn extended_paths_and_cancel_hold() {
    let (s, mut d) = world_with(config(), Version::V2p0);
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    s.run(d.capture_link(&mut slot, &s, Some(Bank::Tx)))
        .unwrap();
    let mut tx = mic(Bank::Tx, 7, Input::SoundWire(11));
    tx.corner = Corner::Hz150;
    let mut va = mic(Bank::Va, 3, Input::SoundWire(0));
    va.hold = true;
    s.run(d.record(&mut slot, &s, tx)).unwrap();
    s.run(d.record(&mut slot, &s, va)).unwrap();
    assert_eq!(
        s.with_device(|m, _| m.value(r::TX_TOP_CSR_SWR_MIC2_CTL.at(3, 4)) & 0xe),
        2
    );
    s.advance(us(450));
    assert_eq!(d.advance(&s).unwrap().release_holds, 1);
    s.run(d.stop_recording(&mut slot, &s, va.path)).unwrap();
    assert!(d.progress().settled());
    assert!(d.acknowledge_hold(&s, 1).is_err());
    assert_eq!(s.with_device(|m, _| m.value(r::TX_TOP_CSR_SWR_CTRL) & 1), 1);
    s.run(d.stop_recording(&mut slot, &s, tx.path)).unwrap();
    assert_eq!(s.with_device(|m, _| m.value(r::TX_TOP_CSR_SWR_CTRL) & 1), 0);
}
#[test]
fn bad_paths_never_reach_hardware() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let count = s.records().len();
    let bad = mic(Bank::Tx, 0, Input::Dmic(2));
    for request in [
        mic(Bank::Tx, 4, Input::Dmic(0)),
        mic(Bank::Va, 2, Input::Dmic(0)),
        mic(Bank::Tx, 0, Input::Dmic(8)),
        mic(Bank::Va, 0, Input::SoundWire(12)),
        bolero::Capture {
            rate: 44_100,
            ..bad
        },
        bolero::Capture { hold: true, ..bad },
        bolero::Capture { gain: 42, ..bad },
        bolero::Capture {
            bcs: Some(6),
            ..bad
        },
    ] {
        assert!(s.run(d.record(&mut slot, &s, request)).is_err());
    }
    assert_eq!(s.records().len(), count);
    assert_eq!(slot.requested(), config().hardware);
}
proptest! {
    #[test]
    fn input_fields(n in 0u8..=255, wire in any::<bool>()){
        let input=if wire{Input::SoundWire(n)}else{Input::Dmic(n)};
        let result=input.fields();
        prop_assert_eq!(result.is_ok(),n<if wire{12}else{8});
        if let Ok((mux,kind))=result{
            prop_assert_eq!(kind,u8::from(wire));
            prop_assert_eq!(mux,if wire{n+1}else{(n+1)<<4});
        }
    }
}

#[test]
fn bcs_waits_for_the_confirmed_headset_transition() {
    let (s, mut d) = world();
    let (mut m, mut p) = start(&s, &mut d);
    let mut slot = m.port(&mut p, 0).unwrap();
    s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
        .unwrap();
    let mut tx = mic(Bank::Tx, 0, Input::SoundWire(0));
    tx.bcs = Some(3);
    s.run(d.record(&mut slot, &s, tx)).unwrap();
    let reg = r::TX0_TX_PATH_SEC7;
    let fail = Err(Error::Device(bolero::Fault::Readback(reg.offset)));
    for ready in [true, false] {
        s.with_device(|m, _| m.inject(Some(bolero_model::Fault::Drop(reg.offset))));
        assert_eq!(d.headset_ready(ready), fail);
        s.with_device(|m, _| {
            assert_ne!(m.value(reg) & 0x40 != 0, ready);
            m.inject(None);
        });
        d.headset_ready(ready).unwrap();
        assert_eq!(s.with_device(|m, _| m.value(reg) & 0x40 != 0), ready);
    }
}
