//! MMC card-level suspend with live command, DMA, DLL and power IRQ paths.

#[path = "common/msm.rs"]
mod common;

use common::*;
use hw::{DmaBuffer, time::ms};
use sdhci::{
    Error, Fault, Invalid, Segment, Timing, Unsupported,
    card::{
        Card, io, mmc, ops,
        pm::{Mode, Power, Resume},
        sd,
    },
    msm::Resources,
    regs,
};
use sdhci_model::{CardConfig, Fault as Injection, FaultRule, State};

fn ready(cfg: CardConfig) -> (S, Ctrl<impl Resources>, Card, D) {
    let (s, mut c) = world(card_model(cfg), emmc());
    let mut scratch = s.alloc(512, 512);
    let card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
    (s, c, card, scratch)
}
fn audit(s: &S) {
    let records = s.records();
    assert_eq!(probe::audit::fences(&records, regs::SDHCI).count(), 0);
    assert_eq!(probe::audit::sync(&records, regs::SDHCI).count(), 0);
}

fn count(s: &S) -> usize {
    s.with_device(|m, _| m.commands().len())
}

fn inject(s: &S, opcode: u8, fault: Injection) {
    s.with_device(|m, _| {
        m.host_mut().inject(FaultRule {
            opcode: Some(opcode),
            times: 1,
            fault,
        });
    });
}

#[test]
fn retained_wake_checks_the_live_settings_and_restores_hs400() {
    for strobe in [false, true] {
        let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, strobe));
        let first = count(&s);
        s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep))
            .unwrap();
        assert_eq!(c.card_power(), Power::Sleeping);
        assert!(card.poweroff_notify_on);
        assert_eq!(c.actual_clock(), 0);
        s.with_device(|m, _| {
            let commands = &m.commands()[first..];
            assert_eq!(
                commands.iter().map(|v| v.opcode).collect::<Vec<_>>(),
                [6, 13, 8, 7, 5]
            );
            assert_eq!(commands[0].argument, 0x0320_0101);
            assert_eq!(commands[3].argument, 0);
            assert_eq!(commands[4].argument, 0x0001_8000);
            assert_eq!(m.host().card().unwrap().state(), State::Sleep);
            assert!(m.powered());
            assert_eq!(m.bandwidth(), 0);
        });
        let mark = count(&s);
        let data = [Segment::new(scratch.bus_addr(), 512)];
        assert_eq!(
            s.run(io::read(&mut c, &s, &card, 0, 1, &data)),
            Err(Invalid::CardPower.into())
        );
        assert_eq!(
            s.run(ops::send_status(&mut c, &s, card.rca)),
            Err(Invalid::CardPower.into())
        );
        assert_eq!(
            s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Cycle)),
            Err(Invalid::CardPower.into())
        );
        assert_eq!(count(&s), mark);
        assert_eq!(
            s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap(),
            Resume::Retained
        );
        assert_eq!(c.card_power(), Power::Active);
        assert_eq!(c.actual_clock(), 200_000_000);
        assert!(c.platform().calibrated());
        s.with_device(|m, _| {
            let commands = &m.commands()[mark..];
            assert_eq!((commands[0].opcode, commands[0].argument), (5, 0x0001_0000));
            assert_eq!(commands[0].card_hz, 400_000);
            assert_eq!((commands[1].opcode, commands[1].argument), (7, 0x0001_0000));
            assert_eq!(commands.last().unwrap().opcode, 8);
            assert_eq!(
                commands.iter().filter(|v| v.opcode == 21).count(),
                if strobe { 0 } else { 16 }
            );
            assert_eq!(m.host().card().unwrap().state(), State::Tran);
            assert_eq!(m.bandwidth(), 400_000_000);
        });
        round_trip(&s, &mut c, &card);
        audit(&s);
    }
}

#[test]
fn full_cycle_and_shutdown_flush_notify_and_stop_without_status_or_sleep() {
    for (mode, notify) in [(Mode::Cycle, 0x0322_0201), (Mode::Shutdown, 0x0322_0301)] {
        let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, true));
        let first = count(&s);
        s.run(c.suspend_card(&s, &mut card, &mut scratch, mode))
            .unwrap();
        assert_eq!(c.card_power(), Power::Off);
        assert!(!card.poweroff_notify_on);
        s.with_device(|m, _| {
            let commands = &m.commands()[first..];
            assert_eq!(
                commands.iter().map(|v| v.opcode).collect::<Vec<_>>(),
                [6, 13, 6]
            );
            assert_eq!(commands[0].argument, 0x0320_0101);
            assert_eq!(commands[2].argument, notify);
            assert!(!m.powered());
            assert_eq!(m.bandwidth(), 0);
        });
        assert_eq!(
            s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap(),
            Resume::Identified
        );
        assert!(card.poweroff_notify_on && card.enhanced_strobe && card.cache_on);
        round_trip(&s, &mut c, &card);
        audit(&s);
    }
}

#[test]
fn sd_deselects_and_reidentifies_only_the_same_medium() {
    let (s, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    let first = count(&s);
    assert_eq!(
        s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep)),
        Err(Unsupported::Sleep.into())
    );
    assert_eq!(c.card_power(), Power::Active);
    s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Cycle))
        .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.commands().len(), first + 1);
        assert_eq!(m.commands()[first].opcode, 7);
        assert_eq!(m.commands()[first].argument, 0);
        assert!(!m.powered());
    });
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap(),
        Resume::Identified
    );
    assert_eq!(card.timing, Timing::UhsSdr104);
    round_trip(&s, &mut c, &card);
    s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Cycle))
        .unwrap();
    c.set_card_status(false, false);
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)),
        Err(Fault::NoCard.into())
    );
    assert_eq!(c.card_power(), Power::Off);
    s.with_device(|m, _| {
        m.host_mut().remove_card();
        m.host_mut().insert_card(CardConfig::uhs(1024));
        m.host_mut().card_mut().unwrap().set_serial(0x0123_abcd);
    });
    c.set_card_status(true, false);
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)),
        Err(Fault::CardChanged.into())
    );
    assert_eq!(c.card_power(), Power::Interrupted);
    s.with_device(|m, _| assert_eq!(m.commands().last().unwrap().opcode, 2));
    s.run(c.discard_suspended(&s)).unwrap();
    let next = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    assert_ne!(next.raw_cid, card.raw_cid);
    round_trip(&s, &mut c, &next);
    audit(&s);
}

#[test]
fn older_mmc_uses_sleep_or_deselect_instead_of_a_notification() {
    for rev in [2, 5] {
        let (s, mut c, mut card, mut scratch) = ready(CardConfig {
            mmc_rev: rev,
            ..CardConfig::mmc(128)
        });
        assert!(!card.poweroff_notify_on);
        let first = count(&s);
        s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Shutdown))
            .unwrap();
        s.with_device(|m, _| {
            let ops = m.commands()[first..]
                .iter()
                .map(|v| v.opcode)
                .collect::<Vec<_>>();
            if rev == 2 {
                assert_eq!(ops, [7]);
            } else {
                assert_eq!(ops, [7, 5]);
            }
            assert!(!m.powered());
        });
    }
}

#[test]
fn retained_wake_lost_power_or_changed_registers_force_a_fresh_attach() {
    for removed in [false, true] {
        let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, true));
        s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::SleepOrCycle))
            .unwrap();
        s.with_device(|m, _| {
            let device = m.host_mut().card_mut().unwrap();
            if removed {
                device.power_off();
            } else {
                device.lose_cache_state();
            }
        });
        let mark = count(&s);
        assert_eq!(
            s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap(),
            Resume::Recovered
        );
        s.with_device(|m, _| {
            assert_eq!(m.commands()[mark].opcode, 5);
            assert!(m.commands()[mark..].iter().any(|v| v.opcode == 2));
            assert_eq!(m.host().card().unwrap().ext_csd()[33], 1);
        });
        round_trip(&s, &mut c, &card);
        audit(&s);
    }
}

#[test]
fn bad_sleep_ack_blocks_new_commands_until_explicit_reset() {
    let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, true));
    inject(&s, 5, Injection::CmdCrc);
    let err = s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep));
    assert!(matches!(err, Err(Error::Device(Fault::Command(_)))));
    s.with_device(|m, _| {
        let d = m.host().card().unwrap();
        assert_eq!(d.state(), State::Sleep);
        assert_eq!(d.seen[5], 1);
        assert!(m.powered());
    });
    assert_eq!(c.card_power(), Power::Interrupted);
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)),
        Err(Invalid::CardPower.into())
    );
    s.run(c.discard_suspended(&s)).unwrap();
    let again = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
    round_trip(&s, &mut c, &again);
}

#[test]
fn cancelled_busy_operations_require_discard_and_fresh_identification() {
    let cfg = CardConfig {
        switch_busy: ms(4),
        ..CardConfig::hs400(128, true)
    };
    let (s, mut c, mut card, mut scratch) = ready(cfg);
    for awake in [false, true] {
        if awake {
            s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep))
                .unwrap();
            assert!(
                s.run_within(ms(1), c.resume_card(&s, &mut card, &mut scratch))
                    .is_none()
            );
        } else {
            assert!(
                s.run_within(
                    ms(1),
                    c.suspend_card(&s, &mut card, &mut scratch, Mode::Cycle)
                )
                .is_none()
            );
        }
        assert_eq!(c.card_power(), Power::Interrupted);
        assert!(c.in_flight());
        s.run(hw::wait::delay(&s, ms(10)));
        s.run(c.discard_suspended(&s)).unwrap();
        assert!(!c.in_flight());
        card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
        round_trip(&s, &mut c, &card);
    }
}

#[test]
fn refusal_and_failed_flush_keep_supply_and_do_not_notify() {
    let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, true));
    let mut short = s.alloc(511, 512);
    assert_eq!(
        s.run(c.suspend_card(&s, &mut card, &mut short, Mode::Sleep)),
        Err(Invalid::BufferTooSmall {
            need: 512,
            have: 511
        }
        .into())
    );
    assert_eq!(c.card_power(), Power::Active);
    let first = count(&s);
    s.with_device(|m, _| {
        m.host_mut().inject(FaultRule {
            opcode: Some(6),
            times: 50,
            fault: Injection::CmdTimeout,
        });
    });
    assert!(
        s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Shutdown))
            .is_err()
    );
    s.with_device(|m, _| {
        assert!(m.powered());
        assert!(
            m.commands()[first..]
                .iter()
                .all(|v| v.opcode == 6 && v.argument == 0x0320_0101)
        );
    });
    assert!(card.poweroff_notify_on);
    assert_eq!(c.card_power(), Power::Interrupted);
}

#[path = "common/mod.rs"]
mod standard;

#[test]
fn r1_hosts_wait_for_dat0_without_a_status_after_cmd5() {
    let mut cfg = standard::emmc_config();
    cfg.max_timeout_count = 0;
    cfg.timeout_clk_khz = Some(1000);
    let card = CardConfig {
        switch_busy: ms(3),
        ..CardConfig::mmc(128)
    };
    let (s, mut c) = standard::world_with(standard::with_card(card), cfg);
    standard::bring_up(&s, &mut c);
    assert_eq!(c.info().max_busy_timeout_ms, 8);
    let mut scratch = standard::scratch(&s);
    let mut card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
    let start = s.now();
    s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep))
        .unwrap();
    assert!(s.now() >= start + ms(6));
    assert!(!c.card_busy());
    let start = s.now();
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap(),
        Resume::Retained
    );
    assert!(s.now() >= start + ms(3));
    assert!(!c.card_busy());
    s.with_device(|m, _| assert_eq!(m.card().unwrap().seen[5], 2));
}

#[test]
fn retained_wake_without_power_cycle_permission_stops_on_mismatch() {
    let (s, mut c, mut card, mut scratch) = ready(CardConfig::hs400(128, true));
    s.run(c.suspend_card(&s, &mut card, &mut scratch, Mode::Sleep))
        .unwrap();
    s.with_device(|m, _| m.host_mut().card_mut().unwrap().lose_cache_state());
    assert_eq!(
        s.run(c.resume_card(&s, &mut card, &mut scratch)),
        Err(Fault::Retention.into())
    );
    assert_eq!(c.card_power(), Power::Interrupted);
    s.with_device(|m, _| {
        assert!(m.powered());
        assert_eq!(m.host().card().unwrap().seen[2], 1);
    });
    s.run(c.discard_suspended(&s)).unwrap();
    s.with_device(|m, _| assert!(!m.powered()));
}
