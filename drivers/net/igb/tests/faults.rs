//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds, and recovers where Linux
//! does.

mod common;

use common::*;
use core::time::Duration;
use hw::time::ms;
use igb::ctrl::{LinkEvent, State};
use igb::error::{Fault as DevFault, Unsupported, Wait};
use igb::regs::{self, Icr};
use igb::{Error, Timeouts};
use igb_model::{Fault, ModelConfig};
use sim::Level;

fn timeout_for(r: &Result<impl core::fmt::Debug, Error>) -> Option<Wait> {
    match r {
        Err(Error::Timeout { waiting_for, .. }) => Some(*waiting_for),
        _ => None,
    }
}

#[test]
fn mdic_never_ready_times_out_after_96ms() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert_eq!(timeout_for(&r), Some(Wait::MdicReady), "{r:?}");
    assert_eq!(ctrl.state(), State::Failed);
    let waited = sim.now().since(t0);
    // igb_read_phy_reg_mdic: 1920 iterations of 50 us.
    assert!(waited >= Timeouts::LINUX.mdic_ready.limit, "{waited:?}");
    assert!(
        waited < Timeouts::LINUX.mdic_ready.limit + ms(50),
        "{waited:?}"
    );
    // The fault was one-shot, and the PHY semaphore was released: a second
    // reset succeeds.
    assert_eq!(reg(&sim, regs::SW_FW_SYNC.offset) & 0xFFFF, 0);
    assert!(sim.run(ctrl.reset(&sim)).is_ok());
    assert_eq!(ctrl.state(), State::Reset);
}

#[test]
fn mdic_errors_are_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::MdicError));
    let r = sim.run(ctrl.read_phy(&sim, 1));
    assert!(
        matches!(r, Err(Error::Device(DevFault::Mdi { reg: 1 }))),
        "{r:?}"
    );
    assert_eq!(reg(&sim, regs::SW_FW_SYNC.offset) & 0xFFFF, 0);
    assert!(sim.run(ctrl.read_phy(&sim, 1)).is_ok());
}

#[test]
fn unknown_phy_fails_the_first_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::UnknownPhyId));
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Device(DevFault::UnknownPhy { id: 0x1234_5670 }))
        ),
        "{r:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn nvm_checksum_failure() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::BadChecksum));
    let r = sim.run(ctrl.validate_nvm_checksum(&sim));
    assert!(
        matches!(r, Err(Error::Device(DevFault::NvmChecksum { offset: 0, sum })) if sum != 0xBABA),
        "{r:?}"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(l, s)| *l == Level::Error && s.contains("NVM Checksum Is Not Valid"))
    );
}

#[test]
fn eerd_never_done() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::EerdNeverDone));
    let t0 = sim.now();
    let r = sim.run(ctrl.validate_nvm_checksum(&sim));
    assert_eq!(timeout_for(&r), Some(Wait::EerdDone), "{r:?}");
    // igb_poll_eerd_eewr_done: 100000 x 5 us.
    let waited = sim.now().since(t0);
    assert!(
        waited >= Timeouts::LINUX.eerd_done.limit
            && waited < Timeouts::LINUX.eerd_done.limit + ms(10)
    );
    assert!(sim.run(ctrl.validate_nvm_checksum(&sim)).is_ok());
}

#[test]
fn auto_read_never_completing_is_only_logged() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::AutoRdNeverDone));
    // "When auto config read does not complete, do not return with an
    // error."
    sim.run(ctrl.reset(&sim)).expect("reset carries on");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("Auto Read Done did not complete"))
    );
}

#[test]
fn master_disable_failure_is_only_logged() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::MasterNeverDisables));
    let t0 = sim.now();
    sim.run(ctrl.reset(&sim)).expect("reset carries on");
    assert!(sim.now().since(t0) >= Timeouts::LINUX.master_disable.limit);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, s)| s.contains("PCI-E Master disable polling has failed"))
    );
}

#[test]
fn cfg_done_never_set_is_only_logged() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::CfgDoneNeverSet));
    let t0 = sim.now();
    sim.run(ctrl.reset(&sim)).expect("reset carries on");
    // igb_get_cfg_done_82575: 100 x 1 ms after the PHY reset in setup_igp.
    assert!(sim.now().since(t0) >= Timeouts::LINUX.phy_cfg_done.limit);
}

#[test]
fn firmware_holding_the_phy_semaphore() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::FirmwareHoldsSwFwSync));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(timeout_for(&r) == Some(Wait::SwFwSync), "{r:?}");
    // igb_acquire_swfw_sync_82575: 200 x 5 ms.
    let waited = sim.now().since(t0);
    // (200 attempts, 199 sleeps between them.)
    assert!(waited >= Timeouts::LINUX.swfw_sync.limit, "{waited:?}");
    // SMBI/SWESMBI are dropped between attempts and at the end.
    assert_eq!(reg(&sim, regs::SWSM.offset) & 0x3, 0);
    sim.with_device(|m, _| m.clear_faults());
    assert!(sim.run(ctrl.reset(&sim)).is_ok());
}

#[test]
fn stuck_swsm_semaphore() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::SwsmStuck));
    let r = sim.run(ctrl.reset(&sim));
    // igb_get_hw_semaphore(): "Driver can't access device - SMBI bit is
    // set." -> -E1000_ERR_NVM; here the bounded wait for SMBI names itself.
    assert!(timeout_for(&r) == Some(Wait::SwsmSmbi), "{r:?}");
}

#[test]
fn link_that_never_comes_up() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::LinkNeverUp));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 4);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(wait_link(&sim, &mut ctrl).unwrap(), LinkEvent::NoChange);
    assert!(!ctrl.link().up);
}

#[test]
fn tx_hang_is_visible_to_the_caller() {
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(100));
    sim.advance(ms(5000));
    sim.tick();
    // No DD: the caller's tx_timeout (x tx_timeout_factor) fires and it
    // recovers: down, reset, configure, up.
    assert!(!tx.reclaim(&sim, &h));
    assert_eq!(ctrl.tx_timeout_factor(), 1);
    ctrl.mark_failed(&sim);
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).unwrap();
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(100));
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn device_reset_asserted_is_reported() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    ctrl.on_irq(irq(&ctrl).take_irq());
    irq(&ctrl).rearm_queue(1);
    // The device signals DRSTA (another function reset it); ICS raises it.
    hw::Mmio::write(ctrl.mmio(), regs::ICS, Icr(0).with(Icr::DRSTA, 1));
    sim.tick();
    let ev = irq(&ctrl).take_irq();
    ctrl.on_irq(ev);
    assert!(ev.asserted && ev.reset_required, "{ev:?}");
}

#[test]
fn not_our_interrupt_on_a_shared_line() {
    let (_sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    ctrl.on_irq(irq(&ctrl).take_irq());
    let ev = irq(&ctrl).take_irq();
    ctrl.on_irq(ev);
    assert!(!ev.asserted && !ev.rx && !ev.tx && !ev.link_change);
}

#[test]
fn device_vanishes_before_attach() {
    let sim = sim::Sim::new(
        igb_model::IgbModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let r = Igb::new(sim.mmio(), config());
    assert!(matches!(r, Err(Error::Gone)));
}

/// Regression (P4-e sweep): a device whose first reads succeed but which is
/// gone by `STATUS`'s neighbours used to be refined into a SerDes board and
/// refused as `Unsupported`; `igb_rd32()` reports it as removed.
#[test]
fn device_gone_during_attach_is_gone_not_unsupported() {
    use probe::fault::{Faulty, GoneAfter};
    let sim = sim::Sim::new(
        igb_model::IgbModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let regs = Faulty::new(sim.mmio(), GoneAfter { accesses: 1 });
    let r = igb::Controller::new(&regs, config());
    assert!(matches!(r, Err(Error::Gone)), "{:?}", r.err());
}

/// Regression (P4-e sweep): `read_mac_addr` returned the all-ones `RAR[0]`
/// of a removed device as the station address. Linux's `igb_probe()`
/// refuses any `!is_valid_ether_addr()` address.
#[test]
fn read_mac_addr_refuses_invalid_addresses_and_reports_removal() {
    let (sim, mut ctrl) = world(ModelConfig {
        mac: [0x01, 0x02, 0x03, 0x04, 0x05, 0x06],
        ..ModelConfig::default()
    });
    sim.run(ctrl.reset(&sim)).expect("reset");
    let r = sim.run(ctrl.read_mac_addr(&sim));
    assert_eq!(
        r,
        Err(DevFault::InvalidMacAddr {
            addr: [0x01, 0x02, 0x03, 0x04, 0x05, 0x06]
        }
        .into())
    );
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).expect("reset");
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.read_mac_addr(&sim)), Err(Error::Gone));
}

#[test]
fn device_vanishes_after_bring_up() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.reset(&sim));
    assert!(matches!(r, Err(Error::Gone)), "{r:?}");
    assert_eq!(ctrl.state(), State::Failed);
    // The watchdog notices too (it only looks when get_link_status is set).
    ctrl.on_irq(irq(&ctrl).take_irq());
    let mut c2 = ctrl;
    let r = sim.run(c2.read_phy(&sim, 1));
    assert!(matches!(r, Err(Error::Gone)), "{r:?}");
}

#[test]
fn shortened_timeouts_are_honoured() {
    let mut c = config();
    c.timeouts = fast();
    let (sim, mut ctrl) = world_with(ModelConfig::default(), c);
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert_eq!(timeout_for(&r), Some(Wait::MdicReady));
    assert!(sim.now().since(t0) < ms(100));
}

#[test]
fn slow_mdic_and_eerd_still_complete() {
    let (sim, mut ctrl) = world(ModelConfig {
        mdic_latency: Duration::from_micros(500),
        eerd_latency: Duration::from_micros(200),
        ..ModelConfig::default()
    });
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
}

#[test]
fn errors_display_with_context() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::MdicNeverReady));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    let s = format!("{e}");
    assert!(s.contains("MDIC.READY"), "{s}");
    assert!(format!("{}", Error::Gone).contains("all ones"));
    assert!(format!("{}", Error::from(Unsupported::I2cPhy)).contains("unsupported: SGMII PHY"));
}
