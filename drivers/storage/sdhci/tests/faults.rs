//! Fault injection: command and data errors with Linux's recovery
//! (retries, CMD/DAT resets, the owed CMD12), ADMA errors, lost
//! interrupts, hung resets, an unstable clock, card removal, a vanished
//! controller.

mod common;

use common::*;
use sdhci::card;
use sdhci::wire::Direction;
use sdhci::{CmdError, DataError, Error, Poll, Segment, Wait};
use sdhci_model::{CardConfig, Fault, FaultRule, ModelConfig};
use sim::DmaBuffer;

fn seg(buf: &impl DmaBuffer) -> [Segment; 1] {
    [Segment::new(buf.bus_addr(), buf.len() as u32)]
}

fn rule(fault: Fault, opcode: Option<u8>, times: u32) -> FaultRule {
    FaultRule {
        fault,
        opcode,
        times,
    }
}

#[test]
fn identification_command_crc_is_retried() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    // CMD9 fails twice; MMC_CMD_RETRIES is 3.
    sim.with_device(|d, _| d.inject(rule(Fault::CmdCrc, Some(9), 2)));
    let mut s = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("attach survives two CRC errors");
    assert_eq!(c.sectors, 1 << 16);
    // Each failure reset the CMD and DAT circuits.
    assert!(sim.with_device(|d, _| d.stats().resets[1]) >= 2);
}

#[test]
fn persistent_command_timeout_fails_attach() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|d, _| d.inject(rule(Fault::CmdTimeout, Some(2), 10)));
    let mut s = scratch(&sim);
    let e = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .unwrap_err();
    assert_eq!(e, Error::Device(sdhci::Fault::Command(CmdError::Timeout)));
}

#[test]
fn data_crc_fails_the_read_and_resets() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 4 * 512);
    sim.with_device(|d, _| d.inject(rule(Fault::DataCrc, Some(18), 1)));
    let before = sim.with_device(|d, _| d.stats().resets);
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 4, &seg(&r)))
        .unwrap_err();
    assert_eq!(e, Error::Device(sdhci::Fault::Data(DataError::Crc)));
    assert!(sdhci::error::is_crc_class(&e));
    let after = sim.with_device(|d, _| d.stats().resets);
    assert!(after[1] > before[1] && after[2] > before[2]);
    // The next request goes through.
    sim.run(card::io::read(&mut ctrl, &sim, &c, 0, 4, &seg(&r)))
        .expect("retry");
}

#[test]
fn data_error_on_open_ended_transfer_sends_the_owed_cmd12() {
    let (sim, mut ctrl, c) = sd_ready(with_card(CardConfig::sdsc_v1(4096)));
    let r = alloc(&sim, 4 * 512);
    sim.with_device(|d, _| d.inject(rule(Fault::DataTimeout, Some(18), 1)));
    let stops = sim.with_device(|d, _| d.card().unwrap().seen[12]);
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 4, &seg(&r)))
        .unwrap_err();
    assert_eq!(e, Error::Device(sdhci::Fault::Data(DataError::Timeout)));
    assert_eq!(
        sim.with_device(|d, _| d.card().unwrap().seen[12]) - stops,
        1
    );
}

#[test]
fn adma_error_is_reported_with_status() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 512);
    sim.with_device(|d, _| d.inject(rule(Fault::Adma, Some(17), 1)));
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 1, &seg(&r)))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(sdhci::Fault::Data(DataError::Adma { status: 1 }))
        ),
        "{e:?}"
    );
}

#[test]
fn lost_interrupt_hits_the_software_timeout() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 512);
    sim.with_device(|d, _| d.inject(rule(Fault::LostInterrupt, Some(17), 1)));
    let t0 = sim.now();
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 1, &seg(&r)))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(
                sdhci::Fault::Data(DataError::NoInterrupt)
                    | sdhci::Fault::Command(CmdError::NoInterrupt)
            )
        ),
        "{e:?}"
    );
    assert!(sim.now().since(t0) >= ms(50).min(ctrl.timeouts().request.limit));
    // The reset released the inhibit bits; I/O continues.
    sim.run(card::io::read(&mut ctrl, &sim, &c, 0, 1, &seg(&r)))
        .expect("after recovery");
}

#[test]
fn hung_reset_times_out() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|d, _| d.set_reset_hangs(true));
    let e = sim.run(ctrl.add_host(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::ResetClear { mask: 1 },
            ..
        }
    ));
}

#[test]
fn unstable_clock_times_out() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|d, _| d.set_clock_never_stable(true));
    let mut s = scratch(&sim);
    let e = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::InternalClockStable,
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn no_card_is_reported_before_the_bus() {
    let model = ModelConfig {
        card: None,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(model);
    bring_up(&sim, &mut ctrl);
    assert!(!ctrl.card_present());
    let mut s = scratch(&sim);
    let e = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .unwrap_err();
    assert_eq!(e, Error::Device(sdhci::Fault::NoCard));
}

#[test]
fn card_removal_mid_request_is_no_card_and_an_event() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 512);
    let segs = seg(&r);
    let req = card::io::rw_request(&ctrl, &c, Direction::Read, 0, 1, &segs).unwrap();
    ctrl.issue(&sim, &req).unwrap();
    sim.with_device(|d, _| d.remove_card());
    sim.tick();
    let done = loop {
        if let Poll::Done(d) = ctrl.poll(&sim).unwrap() {
            break d;
        }
        sim.tick();
    };
    assert!(done.removed);
    assert_eq!(done.error(), Some(Error::Device(sdhci::Fault::NoCard)));
    assert!(ctrl.take_card_event());
    assert!(!ctrl.take_card_event());
    assert!(!ctrl.card_present());
    // Insertion re-arms detection.
    sim.with_device(|d, _| d.insert_card(CardConfig::sdhc(1 << 16)));
    sim.run(ctrl.reset_for(&sim, sdhci::ResetReason::CardRemoved))
        .unwrap();
    assert!(ctrl.card_present());
}

#[test]
fn vanished_controller_is_gone() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    sim.with_device(|d, _| d.vanish());
    let r = alloc(&sim, 512);
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 1, &seg(&r)))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    assert!(ctrl.is_dead() || !ctrl.card_present());
}

#[test]
fn vanished_before_attach() {
    let sim = sim::Sim::new(
        sdhci_model::SdhciModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|d, _| d.vanish());
    let e = Ctrl::new(sim.mmio(), None, config()).err().unwrap();
    assert_eq!(e, Error::Gone);
}

#[test]
fn emmc_switch_error_on_unwritable_byte() {
    let (sim, mut ctrl, c) = emmc_ready(with_card(CardConfig::mmc(1 << 15)));
    let e = sim
        .run(card::mmc::switch(&mut ctrl, &sim, &c, 192, 1, 100, None))
        .unwrap_err();
    assert!(
        matches!(e, Error::Device(sdhci::Fault::CardStatus(s)) if s.is_set(sdhci::wire::CardStatus::SWITCH_ERROR))
    );
}

#[test]
fn emmc_without_hs_stays_legacy() {
    let card = CardConfig {
        high_speed: false,
        ..CardConfig::mmc(1 << 15)
    };
    let (_sim, _ctrl, c) = emmc_ready(with_card(card));
    assert_eq!(c.timing, sdhci::Timing::Legacy);
    assert_eq!(c.clock, 25_000_000);
}

#[test]
fn op_cond_never_ready_times_out() {
    let card = CardConfig {
        op_cond_polls: u32::MAX,
        ..CardConfig::sdhc(1 << 16)
    };
    let (sim, mut ctrl) = world(with_card(card));
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let e = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::OpCond,
            ..
        }
    ));
}

#[test]
fn a_write_that_the_card_reports_as_bad_fails() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let mut w = alloc(&sim, 4 * 512);
    fill(&mut w, 7);
    // `R1_ERROR` in the answer to the write itself, and gone after that.
    let bits = 1 << 19;
    sim.with_device(|d, _| d.inject(rule(Fault::CardStatus(bits), Some(25), 1)));
    let e = sim
        .run(card::io::write(&mut ctrl, &sim, &c, 0, 4, &seg(&w)))
        .unwrap_err();
    assert!(
        matches!(e, Error::Device(sdhci::Fault::CardStatus(s)) if s.errors() == bits),
        "{e:?}"
    );
    sim.run(card::io::write(&mut ctrl, &sim, &c, 0, 4, &seg(&w)))
        .expect("the next one");
}
