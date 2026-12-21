//! SDCC frequency changes, CQHCI-independent retuning triggers and failures.
#[path = "common/msm.rs"]
mod common;

use common::*;
use hw::DmaBuffer;
use sdhci::{
    DataError, Error, Fault, Invalid, Irq, Poll, Segment, Timing,
    card::{io, mmc, sd},
    msm::{Action, LowSpeed as Low, Rate, choose_phase},
};
use sdhci_model::{CardConfig, FaultRule, msm::Fault as VendorFault};

#[test]
fn sdr104_crosses_dll_threshold_and_restores_old_phase_on_failure() {
    let (s, mut c) = world(card_model(CardConfig::uhs(2048)), socket());
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    let initial = card.clock;
    let low = Low::HighSpeed;
    let down = 80_000_000;
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, down, low)),
        Ok(down)
    );
    assert_eq!(card.timing, Timing::UhsSdr104);
    assert_eq!(card.clock, down);
    s.with_device(|m, _| {
        assert_eq!(m.host().card().unwrap().seen[19], 16);
        assert_eq!(m.bandwidth(), down / 2);
        m.set_eye(0xe003);
    });
    round_trip(&s, &mut c, &card);
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, initial, low)),
        Ok(initial)
    );
    assert_eq!(c.platform().phase(), choose_phase(0xe003));
    round_trip(&s, &mut c, &card);
    s.with_device(|m, _| m.set_eye(0));
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, 157_000_000, low)),
        Err(Fault::TuningFailed.into())
    );
    assert_eq!(c.platform().phase(), choose_phase(0xe003));
    assert_eq!(
        (card.clock, c.ios().clock, c.actual_clock()),
        (initial, initial, initial)
    );
    s.with_device(|m, _| m.set_eye(0xe003));
    round_trip(&s, &mut c, &card);
}

#[test]
fn scaling_validates_before_votes_and_restores_a_rejected_rate() {
    let (s, mut c) = world(card_model(CardConfig::uhs(2048)), socket());
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    let initial = card.clock;
    let low = Low::Ddr52;
    let requested = 158_000_000;
    let before = s.with_device(|m, _| m.actions().len());
    for hz in [0, 1, initial + 1, u32::MAX] {
        assert_eq!(
            s.run(c.set_rate(&s, &mut card, &mut scratch, hz, low)),
            Err(Invalid::Clock(hz).into())
        );
    }
    let mut tiny = s.alloc(32, 512);
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut tiny, requested, low)),
        Err(Invalid::BufferTooSmall { need: 64, have: 32 }.into())
    );
    card.clock -= 1;
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, requested, low)),
        Err(Invalid::CardState.into())
    );
    card.clock += 1;
    s.with_device(|m, _| {
        assert_eq!(m.actions().len(), before);
        m.inject(VendorFault::Resource(Action::Rate(requested)));
    });
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, requested, low)),
        Err(Fault::Resource.into())
    );
    assert_eq!(c.actual_clock(), initial);
    round_trip(&s, &mut c, &card);
    c.set_card_status(false, false);
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, requested, low)),
        Err(Fault::NoCard.into())
    );
}

#[test]
fn emmc_goes_through_hs200_and_ddr52_with_explicit_card_clocks() {
    for es in [false, true] {
        let (s, mut c) = world(card_model(CardConfig::hs400(2048, es)), emmc());
        let mut scratch = s.alloc(512, 512);
        let mut card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
        for (mhz, low, timing, mult) in [
            (48, Low::Ddr52, Timing::MmcDdr52, 2),
            (40, Low::HighSpeed, Timing::MmcHs, 1),
            (95, Low::HighSpeed, Timing::MmcHs200, 1),
            (126, Low::HighSpeed, Timing::MmcHs200, 1),
            (200, Low::HighSpeed, Timing::MmcHs400, 2),
            (50, Low::Ddr52, Timing::MmcDdr52, 2),
            (200, Low::Ddr52, Timing::MmcHs400, 2),
        ] {
            let hz = mhz * 1_000_000;
            assert_eq!(
                s.run(c.set_rate(&s, &mut card, &mut scratch, hz, low)),
                Ok(hz)
            );
            assert_eq!(
                (card.timing, card.clock, c.platform().core_hz()),
                (timing, hz, hz * mult)
            );
            assert_eq!(card.enhanced_strobe, es && timing == Timing::MmcHs400);
            assert!(!c.retune_needed(s.now()));
            round_trip(&s, &mut c, &card);
        }
    }
}

#[test]
fn emmc_without_ddr52_uses_sdr_and_keeps_intermediate_speed_below_ceiling() {
    let mut cfg = emmc();
    cfg.caps = cfg.caps.without(sdhci::HostCaps::DDR_1_8V);
    let (s, mut c) = world(card_model(CardConfig::hs400(2048, false)), cfg);
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
    let hz = 31_000_000;
    assert_eq!(
        Rate::choose(&card, hz, 200_000_000, Low::Ddr52)
            .unwrap()
            .mode,
        Some(mmc::Mode::HighSpeed)
    );
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, hz, Low::Ddr52)),
        Ok(hz)
    );
    let offset = s.with_device(|m, _| m.actions().len());
    let target = 145_000_000;
    assert_eq!(
        s.run(c.set_rate(&s, &mut card, &mut scratch, target, Low::HighSpeed)),
        Ok(target)
    );
    s.with_device(|m, _| {
        for (_, action) in &m.actions()[offset..] {
            if let Action::Rate(rate) = action {
                assert!(*rate <= target);
            }
        }
    });
    round_trip(&s, &mut c, &card);
}

#[test]
fn idle_irq_and_data_crc_latch_and_failed_sweep_stays_pending() {
    let (s, mut c) = world(card_model(CardConfig::uhs(2048)), socket());
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    assert_eq!(
        s.run(c.retune_if_needed(&s, &mut card, &mut scratch)),
        Ok(false)
    );
    let irq = Irq {
        status: 1 << 12,
        ..Irq::default()
    };
    assert_eq!(c.on_irq(&s, irq), Ok(Poll::Idle));
    assert!(c.retune_needed(s.now()));
    s.with_device(|m, _| m.set_eye(0));
    assert_eq!(
        s.run(c.retune_if_needed(&s, &mut card, &mut scratch)),
        Err(Fault::TuningFailed.into())
    );
    assert!(c.retune_needed(s.now()));
    s.with_device(|m, _| m.set_eye(0xf000));
    assert_eq!(
        s.run(c.retune_if_needed(&s, &mut card, &mut scratch)),
        Ok(true)
    );
    assert_eq!(c.platform().phase(), choose_phase(0xf000));
    assert!(!c.retune_needed(s.now()));
    s.with_device(|m, _| {
        m.host_mut().inject(FaultRule {
            opcode: Some(17),
            fault: sdhci_model::Fault::DataCrc,
            times: 1,
        });
    });
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    assert_eq!(
        s.run(io::read(&mut c, &s, &card, 5, 1, &seg)),
        Err(Error::Device(Fault::Data(DataError::Crc)))
    );
    assert!(c.retune_needed(s.now()));
    assert_eq!(
        s.run(c.retune_if_needed(&s, &mut card, &mut scratch)),
        Ok(true)
    );
    assert!(!c.retune_needed(s.now()));
    round_trip(&s, &mut c, &card);
}

#[test]
fn hs400_uses_cmd21_in_sdr_and_enhanced_strobe_recalibrates_without_cmd21() {
    for es in [false, true] {
        let (s, mut c) = world(card_model(CardConfig::hs400(2048, es)), emmc());
        let mut scratch = s.alloc(512, 512);
        let mut card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
        s.with_device(|m, _| m.set_eye(0xf000));
        c.request_retune();
        assert_eq!(
            s.run(c.retune_if_needed(&s, &mut card, &mut scratch)),
            Ok(true)
        );
        assert_eq!((card.timing, card.enhanced_strobe), (Timing::MmcHs400, es));
        assert!(!c.retune_needed(s.now()));
        assert!(c.platform().calibrated());
        assert_eq!(
            c.platform().phase(),
            if es { None } else { choose_phase(0xf000) }
        );
        s.with_device(|m, _| {
            assert_eq!(m.host().card().unwrap().seen[21], if es { 0 } else { 32 });
        });
        round_trip(&s, &mut c, &card);
    }
}
