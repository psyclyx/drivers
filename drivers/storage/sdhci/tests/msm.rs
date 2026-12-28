//! SDCC v5 clock and power transitions, real tuning commands, and DMA.

#[path = "common/msm.rs"]
mod common;

use common::*;
use sdhci::card::{NoUhs, mmc, ops, sd};
use sdhci::msm::{Action, regs as r};
use sdhci::{BusWidth, DriverType, HostCaps, SignalVoltage, Timing};
use sdhci_model::CardConfig;
use sdhci_model::msm::ModelConfig;

#[test]
fn sd_uhs_uses_cmd11_and_selects_sdr104() {
    let mut cfg = socket();
    cfg.sd_driver = DriverType::C;
    cfg.sd_current_ma = Some(650);
    let (sim, mut c) = world(card_model(CardConfig::uhs(2048)), cfg);
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
    assert_eq!(
        (card.timing, card.bus_width),
        (Timing::UhsSdr104, BusWidth::W4)
    );
    assert_eq!(card.drive_strength, 2);
    assert_eq!(c.ios().signal_voltage, SignalVoltage::V180);
    assert_eq!(c.platform().phase(), Some(8));
    assert_eq!(c.actual_clock(), 208_000_000);
    sim.with_device(|m, _| {
        let card = m.host().card().unwrap();
        assert!(card.low_voltage());
        assert_eq!(card.functions(), [3, 0, 2, 2]);
        assert_eq!(card.seen[11], 1);
        assert_eq!(card.seen[19], 16);
        assert_eq!(m.acks(), [r::BUS_SUCCESS, r::IO_SUCCESS]);
        assert_eq!(m.bandwidth(), 104_000_000);
    });
    round_trip(&sim, &mut c, &card);
    sim.run(c.remove_host(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert!(!m.powered());
        assert_eq!(m.bandwidth(), 0);
        assert_eq!(m.acks().last(), Some(&r::BUS_SUCCESS));
        assert_eq!(m.word(r::PWRCTL_MASK), 0);
    });
}

#[test]
fn sm8850_slot_follows_its_device_tree_and_revision() {
    use hw::time::s;
    use sdhci::msm::{Config, DllConfig};
    let device_tree = DllConfig::SM8850_SD;
    for (revision, user) in [
        (0x1000_006e, device_tree.user),
        // The newer DLL replaces the device tree's word.
        (0x1000_0071, DllConfig::POR.user),
        (0x1000_0080, DllConfig::POR.user),
    ] {
        let mut model = card_model(CardConfig::uhs(2048));
        model.revision = revision;
        let (sim, mut c) = world(model, Config::sm8850_sd());
        let mut scratch = sim.alloc(512, 512);
        let card = sim
            .run_within(s(10), sd::attach(&mut c, &sim, &mut scratch))
            .expect("bounded")
            .unwrap();
        assert_eq!(
            (card.timing, card.bus_width),
            (Timing::UhsSdr104, BusWidth::W4)
        );
        assert_eq!(c.actual_clock(), 202_000_000);
        sim.with_device(|m, _| {
            assert_eq!(m.word(r::VENDOR_SPEC4), r::EXTERNAL_FEEDBACK);
            assert_eq!(m.word(r::DLL_USR_CTL), user);
            assert_eq!(m.word(r::DLL_CONFIG_3), 0x10);
            assert_eq!(m.word(r::DDR_CONFIG), 0x8004_0868);
            assert_eq!(m.word(r::DLL_CONFIG) & 0xffff, 0x442c);
        });
        round_trip(&sim, &mut c, &card);
        sim.run_within(s(10), c.remove_host(&sim))
            .expect("bounded")
            .unwrap();
    }
}

#[test]
fn emmc_hs400_trains_in_hs200_and_calibrates_ddr() {
    let (sim, mut c) = world(ModelConfig::default(), emmc());
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
    assert_eq!(
        (card.timing, card.bus_width),
        (Timing::MmcHs400, BusWidth::W8)
    );
    assert!(!card.enhanced_strobe);
    assert_eq!(card.power_class, 7);
    assert!(c.platform().calibrated());
    assert_eq!(c.platform().phase(), Some(8));
    assert_eq!(c.platform().core_hz(), 400_000_000);
    assert_eq!(c.actual_clock(), 200_000_000);
    sim.with_device(|m, _| {
        assert_eq!(m.host().card().unwrap().ext_csd()[183], 6);
        assert_eq!(m.host().card().unwrap().ext_csd()[185], 3);
        assert_eq!(m.bandwidth(), 400_000_000);
        let training: Vec<_> = m.commands().iter().filter(|q| q.opcode == 21).collect();
        assert_eq!(training.len(), 16);
        for (tap, cmd) in training.iter().enumerate() {
            assert_eq!(cmd.tap, Some(tap as u8));
            assert_eq!(cmd.core_hz, 400_000_000);
            assert_eq!(cmd.card_hz, 200_000_000);
            assert!(!cmd.cdr);
        }
        assert!(
            m.actions()
                .iter()
                .any(|(_, a)| *a == Action::CardReset(true))
        );
        assert_ne!(m.word(r::DLL_CONFIG) & r::CMD_DAT_TRACK_SEL, 0);
    });
    round_trip(&sim, &mut c, &card);
    sim.run(c.gate_bus(&sim)).unwrap();
    assert_eq!(c.actual_clock(), 0);
    sim.run(c.resume_bus(&sim)).unwrap();
    assert!(c.platform().calibrated());
    round_trip(&sim, &mut c, &card);
}

#[test]
fn enhanced_strobe_skips_cmd21_and_can_scale_to_ddr52() {
    let (sim, mut c) = world(card_model(CardConfig::hs400(1024, true)), emmc());
    let mut scratch = sim.alloc(512, 512);
    let mut card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
    assert_eq!(card.timing, Timing::MmcHs400);
    assert!(card.enhanced_strobe && c.platform().calibrated());
    assert_eq!(c.platform().phase(), None);
    sim.with_device(|m, _| {
        assert_eq!(m.host().card().unwrap().seen[21], 0);
        assert_eq!(m.host().card().unwrap().ext_csd()[183], 0x86);
        assert_ne!(m.word(r::DDR_200_CFG) & r::CMDIN_RCLK_EN, 0);
    });
    round_trip(&sim, &mut c, &card);
    for (mode, timing, hz) in [
        (mmc::Mode::Ddr52, Timing::MmcDdr52, 104_000_000),
        (mmc::Mode::Hs200, Timing::MmcHs200, 200_000_000),
        (mmc::Mode::HighSpeed, Timing::MmcHs, 52_000_000),
        (mmc::Mode::Hs400, Timing::MmcHs400, 400_000_000),
        (mmc::Mode::Hs400Es, Timing::MmcHs400, 400_000_000),
    ] {
        sim.run(mmc::set_mode(&mut c, &sim, &mut card, &mut scratch, mode))
            .unwrap();
        assert_eq!(card.timing, timing);
        assert_eq!(c.platform().core_hz(), hz);
        round_trip(&sim, &mut c, &card);
    }
}

#[test]
fn card_wiring_constrains_the_negotiated_width() {
    for (wired, width, timing) in [
        (4, BusWidth::W4, Timing::MmcHs200),
        (1, BusWidth::W1, Timing::MmcHs),
    ] {
        let mut model = card_model(CardConfig::hs400(512, true));
        model.host.slot_lines = wired;
        let (sim, mut c) = world(model, emmc());
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!((card.bus_width, card.timing), (width, timing));
        assert!(c.info().host_caps.contains(HostCaps::BIT_DATA_8));
        round_trip(&sim, &mut c, &card);
    }
}

#[test]
fn uhs_preferences_are_intersections_and_follow_linux_priority() {
    for (mask, timing, hz) in [
        (0x17, Timing::UhsDdr50, 100_000_000),
        (7, Timing::UhsSdr50, 100_000_000),
        (3, Timing::UhsSdr25, 50_000_000),
        (1, Timing::UhsSdr12, 25_000_000),
    ] {
        let mut card = CardConfig::uhs(1024);
        card.sd_modes = mask;
        card.high_speed = mask & 2 != 0;
        let mut model = card_model(card);
        model.host.caps |= 1 << 45;
        let (sim, mut c) = world(model, socket());
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!(card.timing, timing);
        assert_eq!(c.platform().core_hz(), hz);
        assert_eq!(c.platform().phase().is_some(), timing == Timing::UhsSdr50);
        round_trip(&sim, &mut c, &card);
    }
}

#[test]
fn voltage_and_tuning_fallback_reidentify_at_high_voltage() {
    for voltage in [false, true] {
        let mut cfg = socket();
        cfg.sweeps = 2;
        let mut model = card_model(CardConfig::uhs(1024));
        if !voltage {
            model.good_phases = 0;
        }
        let (sim, mut c) = world(model, cfg);
        if voltage {
            sim.with_device(|m, _| m.inject(sdhci_model::msm::Fault::Voltage));
        }
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!(card.timing, Timing::SdHs);
        assert_eq!(c.ios().signal_voltage, SignalVoltage::V330);
        sim.with_device(|m, _| {
            let card = m.host().card().unwrap();
            assert_eq!(card.seen[11], 1);
            assert_eq!(card.seen[19], if voltage { 0 } else { 32 });
            assert!(!card.low_voltage());
        });
        round_trip(&sim, &mut c, &card);
    }
}

#[test]
fn disabled_uhs_never_requests_s18r() {
    let mut cfg = socket();
    cfg.caps = HostCaps::BIT_DATA_4;
    let (sim, mut c) = world(card_model(CardConfig::uhs(1024)), cfg);
    assert!(!c.info().can_uhs());
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
    assert_eq!(card.timing, Timing::SdHs);
    sim.with_device(|m, _| {
        assert_eq!(m.host().card().unwrap().seen[11], 0);
        assert!(
            m.commands()
                .iter()
                .filter(|q| q.opcode == 41)
                .all(|q| q.argument & (1 << 24) == 0)
        );
    });
}

#[test]
fn ambiguous_and_empty_tuning_windows_retry_a_bounded_number_of_sweeps() {
    for mask in [0, u16::MAX] {
        let mut cfg = emmc();
        cfg.sweeps = 2;
        let mut model = card_model(CardConfig::hs400(128, false));
        model.good_phases = mask;
        let (sim, mut c) = world(model, cfg);
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!(
            c.platform().phase(),
            if mask == 0 { None } else { Some(11) }
        );
        assert_eq!(
            card.timing,
            if mask == 0 {
                Timing::MmcHs
            } else {
                Timing::MmcHs400
            }
        );
        sim.with_device(|m, _| assert_eq!(m.host().card().unwrap().seen[21], 32));
        round_trip(&sim, &mut c, &card);
    }
}

#[test]
fn isolated_crc_discards_one_tap_and_adma_errors_are_fatal() {
    for dma in [false, true] {
        let mut model = card_model(CardConfig::hs400(128, false));
        model.good_phases = 0x000f;
        let (sim, mut c) = world(model, emmc());
        sim.with_device(|m, _| {
            m.host_mut().inject(sdhci_model::FaultRule {
                opcode: Some(21),
                times: 1,
                fault: if dma {
                    sdhci_model::Fault::Adma
                } else {
                    sdhci_model::Fault::DataCrc
                },
            });
        });
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch));
        if dma {
            assert!(matches!(
                card,
                Err(sdhci::Error::Device(sdhci::Fault::Data(
                    sdhci::DataError::Adma { .. }
                )))
            ));
        } else {
            assert_eq!(c.platform().phase(), Some(2));
            round_trip(&sim, &mut c, &card.unwrap());
        }
    }
}

#[test]
fn discrete_source_clock_rounding_drives_dll_count_and_bandwidth() {
    let mut model = card_model(CardConfig::hs400(256, false));
    model.rates = vec![
        400_000,
        25_000_000,
        50_000_000,
        100_000_000,
        192_000_000,
        384_000_000,
    ];
    let mut cfg = emmc();
    cfg.dll.config2 = Some(r::FLL_CYCLE_CNT);
    cfg.dll.user = 0x42;
    cfg.dll.config3 = 0x97;
    cfg.dll.ddr = 0x4321;
    let (sim, mut c) = world(model, cfg);
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
    assert_eq!(c.actual_clock(), 192_000_000);
    assert_eq!(c.info().timeout_clk_khz, 192_000);
    sim.with_device(|m, _| {
        assert_eq!((m.word(r::DLL_CONFIG_2) >> 10) & 255, 80);
        assert_eq!(m.word(r::DLL_USR_CTL), 0x42);
        assert_eq!(m.word(r::DLL_CONFIG_3), 0x97);
        assert_eq!(m.word(r::DDR_CONFIG), 0x4321);
        assert_eq!(m.bandwidth(), 384_000_000);
    });
    round_trip(&sim, &mut c, &card);
    sim.run(c.reset_core(&sim)).unwrap();
    assert_eq!(c.platform().phase(), None);
    assert!(!c.platform().powered());
    let card = sim.run(mmc::attach(&mut c, &sim, &mut scratch)).unwrap();
    round_trip(&sim, &mut c, &card);
}

#[test]
fn missing_power_or_dll_events_name_their_deadline() {
    use sdhci::{Error, Wait};
    use sdhci_model::msm::Fault;
    for (fault, waiting) in [
        (
            Fault::Power(r::BUS_ON),
            Wait::PowerRequest { bits: r::BUS_ON },
        ),
        (Fault::Clear, Wait::PowerClear { bits: r::BUS_ON }),
        (Fault::Dll, Wait::DllLock),
        (Fault::Output, Wait::DllOutput { enabled: false }),
        (Fault::Ddr, Wait::DdrLock),
    ] {
        let mut cfg = emmc();
        cfg.timeouts.power = hw::Bound::new(hw::time::us(100), hw::time::us(5));
        let (sim, mut c) = world(card_model(CardConfig::hs400(64, false)), cfg);
        sim.with_device(|m, _| m.inject(fault));
        let mut scratch = sim.alloc(512, 512);
        let result = sim.run(mmc::attach(&mut c, &sim, &mut scratch));
        assert!(
            matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==waiting),
            "{fault:?} {result:?}"
        );
        match fault {
            Fault::Power(_) => {
                assert!(c.platform().needs_power_reset());
                sim.with_device(|m, _| {
                    m.clear_faults();
                    m.power_request(r::BUS_ON);
                });
                let irq = c.power_irq_handle().take_irq().unwrap();
                assert_eq!(
                    sim.run(c.on_power_irq(&sim, irq)),
                    Err(sdhci::Invalid::PowerReset.into())
                );
                assert!(!c.platform().powered());
                sim.run(c.reset_core(&sim)).unwrap();
                assert!(!c.platform().needs_power_reset());
            }
            Fault::Clear => {
                assert!(c.platform().power_pending());
                sim.with_device(|m, _| m.clear_faults());
                sim.run(c.retry_power(&sim)).unwrap();
                assert!(c.platform().powered());
                sim.run(c.remove_host(&sim)).unwrap();
            }
            _ => {}
        }
    }
}

#[test]
fn late_voltage_request_requires_reset_before_resuming_sdclk() {
    use sdhci::{Error, Invalid, PowerMode, Wait};
    use sdhci_model::msm::Fault;

    for bits in [r::IO_LOW, r::IO_HIGH] {
        let mut cfg = socket();
        cfg.timeouts.power = hw::Bound::new(hw::time::us(100), hw::time::us(5));
        let (sim, mut c) = world(card_model(CardConfig::uhs(1024)), cfg);
        sim.run(c.set_power(&sim, PowerMode::Up, 21)).unwrap();
        let (from, to) = if bits == r::IO_LOW {
            (SignalVoltage::V330, SignalVoltage::V180)
        } else {
            sim.run(c.start_signal_voltage_switch(&sim, SignalVoltage::V180))
                .unwrap();
            (SignalVoltage::V180, SignalVoltage::V330)
        };
        sim.with_device(|m, _| m.inject(Fault::Power(bits)));
        let e = sim.run(c.start_signal_voltage_switch(&sim, to));
        assert!(
            matches!(e,Err(Error::Timeout {waiting_for: Wait::PowerRequest{bits:b},..}) if b == bits)
        );
        assert_eq!(
            sim.run(c.set_clock(&sim, 400_000)),
            Err(Invalid::PowerReset.into())
        );
        assert!(c.platform().needs_power_reset());
        sim.with_device(|m, _| {
            m.clear_faults();
            m.power_request(bits);
        });
        let irq = c.power_irq_handle().take_irq().unwrap();
        assert_eq!(
            sim.run(c.on_power_irq(&sim, irq)),
            Err(Invalid::PowerReset.into())
        );
        sim.with_device(|m, _| {
            assert_eq!(m.signal(), from);
            assert_eq!(m.acks().last(), Some(&r::IO_FAIL));
        });
        sim.run(c.reset_core(&sim)).unwrap();
        assert!(!c.platform().powered());
        assert!(!c.platform().needs_power_reset());
        sim.run(c.set_power(&sim, PowerMode::Up, 21)).unwrap();
        assert_eq!(c.ios().signal_voltage, SignalVoltage::V330);
        sim.run(c.remove_host(&sim)).unwrap();
    }
}

#[test]
fn power_irq_masks_until_the_rails_commit_and_rechecks_stale_snapshots() {
    use sdhci::PowerMode;
    let (sim, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
    sim.run(c.set_power(&sim, PowerMode::Up, 21)).unwrap();
    let handle = c.power_irq_handle();
    sim.with_device(|m, _| m.power_request(r::IO_LOW));
    let irq = handle.take_irq().unwrap();
    assert_eq!(irq.status, r::IO_LOW);
    sim.with_device(|m, _| {
        assert!(!m.power_irq());
        assert_eq!(m.signal(), SignalVoltage::V330);
        assert_eq!(m.word(r::PWRCTL_STATUS), r::IO_LOW);
    });
    sim.run(c.on_power_irq(&sim, irq)).unwrap();
    sim.run(c.on_power_irq(&sim, irq)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.acks(), [r::BUS_SUCCESS, r::IO_SUCCESS]);
        assert_eq!(m.signal(), SignalVoltage::V180);
        assert_eq!(m.word(r::PWRCTL_MASK), r::POWER);
        assert_ne!(m.word(r::VENDOR_SPEC) & r::PAD_LOW, 0);
        m.power_request(r::IO_HIGH | r::IO_LOW);
    });
    let irq = handle.take_irq().unwrap();
    assert_eq!(
        sim.run(c.on_power_irq(&sim, irq)),
        Err(sdhci::Fault::PowerRequest(12).into())
    );
    sim.with_device(|m, _| assert_eq!(m.acks().last(), Some(&r::IO_FAIL)));
}

#[test]
fn rejected_bus_on_is_acknowledged_as_failure() {
    let (sim, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
    sim.with_device(|m, _| {
        m.inject(sdhci_model::msm::Fault::Resource(Action::Power {
            vdd: Some(21),
            signal: SignalVoltage::V330,
        }));
    });
    assert_eq!(
        sim.run(c.set_power(&sim, sdhci::PowerMode::Up, 21)),
        Err(sdhci::Fault::Resource.into())
    );
    assert!(!c.platform().powered());
    sim.with_device(|m, _| {
        assert!(!m.powered());
        assert_eq!(m.acks(), [r::BUS_FAIL]);
    });
}

#[test]
fn debounced_removal_stops_an_inflight_adma_request() {
    use hw::DmaBuffer;
    use sdhci::{Poll, Segment, card::io, wire::Direction};
    let (sim, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
    assert!(c.take_card_event());
    let mut scratch = sim.alloc(512, 512);
    let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    c.set_card_status(true, true);
    assert_eq!(
        io::rw_request(&c, &card, Direction::Write, 1, 1, &seg),
        Err(sdhci::Unsupported::ReadOnly.into())
    );
    let req = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
    c.issue(&sim, &req).unwrap();
    c.set_card_status(false, false);
    let Poll::Done(done) = c.poll(&sim).unwrap() else {
        panic!("not completed");
    };
    assert!(done.removed && done.needs_reset);
    assert_eq!(c.issue(&sim, &req), Err(sdhci::Fault::NoCard.into()));
    assert!(c.take_card_event());
}

#[test]
fn reinsert_does_not_adopt_an_old_transfer() {
    use hw::DmaBuffer;
    use sdhci::{
        Fault, Poll, ResetReason, Segment,
        card::{io, ops},
        wire::Direction,
    };
    // Split IRQ with a captured completion, polling a queued completion,
    // and a command whose hardware completion has not arrived yet.
    for (split, complete) in [(true, true), (false, true), (false, false)] {
        let (s, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
        let mut scratch = s.alloc(512, 512);
        let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
        let seg = [Segment::new(scratch.bus_addr(), 512)];
        let req = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
        assert!(c.take_card_event());
        c.issue(&s, &req).unwrap();
        if complete {
            s.tick();
        }
        let taken = split.then(|| c.irq_handle().take_irq());
        if let Some(i) = taken {
            assert_eq!(i.status & 3, 3);
        }
        c.set_card_status(false, false);
        assert!(c.take_card_event());
        c.set_card_status(true, false);
        assert!(c.card_present());
        assert!(c.take_card_event());
        assert!(!c.take_card_event());
        let polled = if let Some(i) = taken {
            c.on_irq(&s, i)
        } else {
            c.poll(&s)
        };
        let Poll::Done(done) = polled.unwrap() else {
            panic!("old transfer still active");
        };
        assert_eq!(done.error(), Some(Fault::NoCard.into()));
        assert_eq!(done.bytes_xfered, 0);
        assert!(done.removed && done.needs_reset && !done.stop_pending);
        assert!(!c.in_flight());
        s.run(c.reset_for(&s, ResetReason::CardRemoved)).unwrap();
        assert_eq!(c.poll(&s), Ok(Poll::Idle));
        assert_eq!(c.issue(&s, &req), Err(Fault::CardChanged.into()));
        s.run(ops::power_off(&mut c, &s)).unwrap();
        s.with_device(|m, _| {
            m.host_mut().remove_card();
            m.host_mut().insert_card(CardConfig::uhs(2048));
        });
        let next = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
        assert_ne!(card.sectors, next.sectors);
        round_trip(&s, &mut c, &next);
    }
}

#[test]
fn fixed_emmc_and_write_protect_changes_do_not_eject_an_inflight_card() {
    use hw::DmaBuffer;
    use sdhci::{Poll, Segment, card::io, wire::Direction};
    for fixed in [true, false] {
        let (s, mut c) = if fixed {
            world(ModelConfig::default(), emmc())
        } else {
            world(card_model(CardConfig::uhs(1024)), socket())
        };
        let mut scratch = s.alloc(512, 512);
        let card = if fixed {
            s.run(mmc::attach(&mut c, &s, &mut scratch))
        } else {
            s.run(sd::attach(&mut c, &s, &mut scratch))
        }
        .unwrap();
        assert_eq!(c.take_card_event(), !fixed);
        let seg = [Segment::new(scratch.bus_addr(), 512)];
        let req = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
        c.issue(&s, &req).unwrap();
        c.set_card_status(!fixed, true);
        assert!(c.card_present());
        assert!(!c.take_card_event());
        s.tick();
        let mut irq = c.irq_handle().take_irq();
        // The native card-detect input is unwired. A stray edge must
        // neither re-arm it nor cancel a request in either configuration.
        irq.status |= 1 << 7;
        let Poll::Done(done) = c.on_irq(&s, irq).unwrap() else {
            panic!("in-flight read lost");
        };
        assert!(done.is_ok());
        assert_eq!(done.bytes_xfered, 512);
        assert_eq!(c.ier() & sdhci::regs::IntStatus::CARD_DETECT, 0);
        assert!(!c.take_card_event());
    }
}

#[test]
fn idle_ejection_blocks_restoring_the_old_clock() {
    use hw::DmaBuffer;
    use sdhci::{
        Fault, Invalid, Segment,
        card::{io, ops},
        wire::Direction,
    };
    let (s, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
    let mut scratch = s.alloc(512, 512);
    let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    let stale = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
    s.run(c.gate_bus(&s)).unwrap();
    c.set_card_status(false, false);
    assert_eq!(s.run(c.resume_bus(&s)), Err(Fault::NoCard.into()));
    c.set_card_status(true, false);
    assert!(c.take_card_event());
    assert_eq!(s.run(c.resume_bus(&s)), Err(Fault::CardChanged.into()));
    assert_eq!(c.actual_clock(), 0);
    s.run(ops::power_off(&mut c, &s)).unwrap();
    assert_eq!(c.issue(&s, &stale), Err(Invalid::CardPower.into()));
    c.set_card_status(false, false);
    assert_eq!(c.issue(&s, &stale), Err(Fault::NoCard.into()));
    c.set_card_status(true, false);
    let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    round_trip(&s, &mut c, &card);
}

#[test]
fn bad_source_clock_and_revision_are_rejected() {
    use sdhci_model::MsmModel;
    let mut model = card_model(CardConfig::hs400(64, false));
    model.revision = 0x1000_0011;
    let sim = S::new(MsmModel::new(model), sim::DMA_BASE);
    let ctrl = sdhci::Controller::new_msm(
        sim.mmio(),
        Some(sim.alloc(512, 512)),
        MsmModel::provider(&sim),
        emmc(),
    );
    assert!(matches!(
        ctrl,
        Err(sdhci::Error::Unsupported(sdhci::Unsupported::CoreVersion(
            _
        )))
    ));
    let (sim, mut c) = world(card_model(CardConfig::hs400(64, false)), emmc());
    sim.with_device(|m, _| m.inject(sdhci_model::msm::Fault::Overclock));
    assert_eq!(
        sim.run(c.set_clock(&sim, 400_000)),
        Err(sdhci::Invalid::Clock(400_001).into())
    );
    assert_eq!(c.actual_clock(), 0);
}

#[test]
fn runtime_bus_stays_closed_until_dll_and_rate_commit() {
    use hw::DmaBuffer;
    use sdhci::{Segment, card::io, wire::Direction};
    use sdhci_model::msm::Fault as Inject;
    for fault in [
        None,
        Some(Inject::Resource(Action::Rate(208_000_000))),
        Some(Inject::Resource(Action::Bandwidth(104_000_000))),
        Some(Inject::Dll),
        Some(Inject::Output),
    ] {
        let (s, mut c) = world(card_model(CardConfig::uhs(1024)), socket());
        let mut scratch = s.alloc(512, 512);
        let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
        let seg = [Segment::new(scratch.bus_addr(), 512)];
        let req = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
        let before = s.with_device(|m, _| m.commands().len());
        s.run(c.gate_bus(&s)).unwrap();
        if let Some(f) = fault {
            s.with_device(|m, _| m.inject(f));
            assert!(s.run(c.resume_bus(&s)).is_err(), "{f:?}");
        }
        assert!(!c.platform().clock_ready());
        let accesses = s.trace().len();
        assert_eq!(
            c.issue(&s, &req),
            Err(sdhci::Invalid::ClockInactive.into()),
            "{fault:?}"
        );
        assert!(!c.in_flight());
        assert_eq!(
            io::rw_request(&c, &card, Direction::Read, 1, 1, &seg),
            Err(sdhci::Invalid::ClockInactive.into())
        );
        assert_eq!(s.trace().len(), accesses);
        assert_eq!(s.with_device(|m, _| m.commands().len()), before);
        s.with_device(|m, _| m.clear_faults());
        s.run(c.resume_bus(&s)).unwrap();
        round_trip(&s, &mut c, &card);
    }
}

#[test]
fn runtime_bus_restores_one_fifo_pulse_after_multiple_cancellations() {
    use hw::{DmaBuffer, time::ms};
    use sdhci::{Invalid, Segment, card::io, wire::Direction};
    let mut cfg = emmc();
    cfg.timeouts.fifo = ms(100);
    let (s, mut c) = world(card_model(CardConfig::hs400(512, true)), cfg);
    let mut scratch = s.alloc(512, 512);
    let card = s.run(mmc::attach(&mut c, &s, &mut scratch)).unwrap();
    let seg = [Segment::new(scratch.bus_addr(), 512)];
    let req = io::rw_request(&c, &card, Direction::Read, 1, 1, &seg).unwrap();
    c.issue(&s, &req).unwrap();
    assert_eq!(s.run(c.gate_bus(&s)), Err(Invalid::Busy.into()));
    assert!(c.platform().clock_ready());
    s.tick();
    let sdhci::Poll::Done(done) = c.poll(&s).unwrap() else {
        panic!("missing completion")
    };
    assert!(done.is_ok());
    s.run(c.gate_bus(&s)).unwrap();
    let start = s.now();
    assert_eq!(s.run_within(ms(10), c.resume_bus(&s)), None);
    assert!(c.platform().clock_pending());
    assert!(!c.platform().clock_ready());
    let before = s.with_device(|m, _| {
        assert_ne!(m.word(r::DLL_CONFIG_3) & r::RCLK_TOGGLE, 0);
        m.actions().len()
    });
    assert_eq!(c.issue(&s, &req), Err(Invalid::ClockPending.into()));
    assert_eq!(s.run_within(ms(20), c.resume_bus(&s)), None);
    s.run(c.resume_bus(&s)).unwrap();
    assert!(c.platform().clock_ready());
    assert!(!c.platform().clock_pending());
    let elapsed = s.now().since(start);
    assert!((ms(100)..ms(105)).contains(&elapsed));
    s.with_device(|m, _| {
        assert_eq!(m.word(r::DLL_CONFIG_3) & r::RCLK_TOGGLE, 0);
        assert_eq!(m.actions().len(), before);
    });
    round_trip(&s, &mut c, &card);
}

/// Turn it off and on again. A supply that stays on is found out, as the card
/// keeps 1.8 V signalling and only then reports the fast functions.
#[test]
fn a_supply_that_does_not_fall_is_noticed() {
    for keeps_power in [false, true] {
        let card = CardConfig {
            keeps_power,
            ..CardConfig::uhs(1024)
        };
        let (sim, mut c) = world(card_model(card), socket());
        let mut scratch = sim.alloc(512, 512);
        let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!((card.timing, card.no_uhs), (Timing::UhsSdr104, None));
        assert!(!card.kept_low_signals());
        sim.run(ops::power_off(&mut c, &sim)).unwrap();
        let card = sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap();
        assert_eq!(card.kept_low_signals(), keeps_power);
        assert_eq!(card.timing.is_uhs(), !keeps_power);
        assert_eq!(card.no_uhs, keeps_power.then_some(NoUhs::Refused));
    }
}

#[test]
fn a_card_says_why_it_is_not_fast() {
    let attach = |model, eye: Option<u16>| {
        let (sim, mut c) = world(card_model(model), socket());
        if let Some(eye) = eye {
            sim.with_device(|m, _| m.set_eye(eye));
        }
        let mut scratch = sim.alloc(512, 512);
        sim.run(sd::attach(&mut c, &sim, &mut scratch)).unwrap()
    };
    let refused = attach(CardConfig::sdhc(1024), None);
    assert_eq!(refused.no_uhs, Some(NoUhs::Refused));
    let failed = attach(CardConfig::uhs(1024), Some(0));
    let why = sdhci::Error::Device(sdhci::Fault::TuningFailed);
    assert_eq!(failed.no_uhs, Some(NoUhs::Failed(why)));
    // It was power-cycled for that, so it is back at 3.3 V.
    assert!(!refused.kept_low_signals() && !failed.kept_low_signals());
}
