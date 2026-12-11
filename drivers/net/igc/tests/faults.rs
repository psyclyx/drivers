//! Fault injection: every bounded wait missing, the semaphores held by
//! firmware or a stale owner, PHY reset trouble, a Tx hang and its
//! recovery, a device reset request, the device leaving the bus.

mod common;

use common::*;
use igc::ctrl::{LinkEvent, State};
use igc::error::{Fault as DevFault, Unsupported, Wait};
use igc::regs;
use igc::{Error, Timeouts};
use igc_model::{Fault, ModelConfig};
use intel_eth::sem::SmbiPolicy;

fn with_fault(f: Fault) -> (S, Ctrl) {
    let (sim, ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(f));
    (sim, ctrl)
}

fn waited_for(e: Error) -> Option<(Wait, core::time::Duration)> {
    match e {
        Error::Timeout {
            waiting_for,
            timeout,
        } => Some((waiting_for, timeout.after)),
        _ => None,
    }
}

#[test]
fn mdic_never_ready_times_out_and_releases_the_semaphore() {
    let (sim, mut ctrl) = with_fault(Fault::MdicNeverReady);
    let e = sim.run(ctrl.identify(&sim, None)).unwrap_err();
    assert_eq!(waited_for(e), Some((Wait::MdicReady, ms(96))));
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(reg(&sim, regs::SW_FW_SYNC.offset) & 0xFFFF, 0);
    assert_eq!(reg(&sim, regs::SWSM.offset) & 3, 0);
    // The next probe works.
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
}

#[test]
fn mdic_error() {
    let (sim, mut ctrl) = with_fault(Fault::MdicError);
    assert_eq!(
        sim.run(ctrl.identify(&sim, None)),
        Err(Error::Device(DevFault::Mdi { reg: 2 }))
    );
}

#[test]
fn bad_nvm_checksum() {
    let (sim, mut ctrl) = with_fault(Fault::BadChecksum);
    assert!(matches!(
        sim.run(ctrl.identify(&sim, None)),
        Err(Error::Device(DevFault::NvmChecksum { .. }))
    ));
}

#[test]
fn eerd_never_done() {
    let (sim, mut ctrl) = with_fault(Fault::EerdNeverDone);
    let e = sim.run(ctrl.identify(&sim, None)).unwrap_err();
    assert_eq!(waited_for(e), Some((Wait::EerdDone, ms(500))));
    assert_eq!(
        reg(&sim, regs::SW_FW_SYNC.offset) & 0xFFFF,
        0,
        "EEP_SM released"
    );
}

#[test]
fn flashless_parts_skip_validation_and_refuse_writes() {
    let model = ModelConfig {
        flash: false,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(model);
    sim.with_device(|m, _| m.inject(Fault::BadChecksum));
    assert_eq!(
        bring_up(&sim, &mut ctrl),
        MAC,
        "no flash: no checksum to validate"
    );
    assert_eq!(
        sim.run(ctrl.write_nvm(&sim, 0x30, &[1])),
        Err(Error::Unsupported(Unsupported::NoFlash))
    );
    assert_eq!(
        sim.run(ctrl.update_nvm_checksum(&sim)),
        Err(Error::Unsupported(Unsupported::NoFlash))
    );
    let mut w = [0u16; 1];
    sim.run(ctrl.read_nvm(&sim, 0x0C, &mut w)).unwrap();
    assert_eq!(w[0], 0x8086);
}

#[test]
fn flash_update_and_eewr_timeouts() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::FlashUpdateNeverDone));
    let e = sim.run(ctrl.update_nvm_checksum(&sim)).unwrap_err();
    assert_eq!(waited_for(e), Some((Wait::FlashUpdate, ms(100))));
    // The flash stays busy (FLUDONE clear): the next update times out on
    // the first poll.
    let e = sim.run(ctrl.update_nvm_checksum(&sim)).unwrap_err();
    assert_eq!(waited_for(e).map(|w| w.0), Some(Wait::FlashUpdate));
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::EewrNeverDone));
    let e = sim.run(ctrl.write_nvm(&sim, 0x30, &[1])).unwrap_err();
    assert_eq!(waited_for(e).map(|w| w.0), Some(Wait::EewrDone));
}

#[test]
fn auto_read_and_master_disable_are_logged_not_fatal() {
    let (sim, mut ctrl) = with_fault(Fault::AutoRdNeverDone);
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.starts_with("igc: ignored AutoReadDone"))
    );
    let (sim, mut ctrl) = with_fault(Fault::MasterNeverDisables);
    let t0 = sim.now();
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    assert!(
        sim.now().since(t0) >= ms(1600),
        "MASTER_DISABLE_TIMEOUT x 2 ms"
    );
    assert!(
        sim.events()
            .iter()
            .any(|e| e.starts_with("igc: ignored MasterDisable"))
    );
}

#[test]
fn firmware_holding_sw_fw_sync() {
    let (sim, mut ctrl) = with_fault(Fault::FirmwareHoldsSwFwSync);
    let t0 = sim.now();
    let e = sim.run(ctrl.identify(&sim, None)).unwrap_err();
    assert_eq!(waited_for(e).map(|w| w.0), Some(Wait::SwFwSync));
    let waited = sim.now().since(t0);
    assert!(
        waited >= ms(995) && waited < ms(1100),
        "200 x 5 ms: {waited:?}"
    );
}

#[test]
fn stuck_and_stale_swsm() {
    let (sim, mut ctrl) = with_fault(Fault::SwsmStuck);
    let e = sim.run(ctrl.identify(&sim, None)).unwrap_err();
    assert_eq!(waited_for(e).map(|w| w.0), Some(Wait::SwsmSmbi));
    assert_eq!(
        ctrl.semaphore().policy(),
        SmbiPolicy::Fail,
        "the one clear was spent"
    );
    // A stale holder: cleared once, then everything works.
    let (sim, mut ctrl) = with_fault(Fault::SwsmStale);
    assert_eq!(ctrl.semaphore().policy(), SmbiPolicy::ClearOnce);
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    assert_eq!(ctrl.semaphore().policy(), SmbiPolicy::Fail);
    // Bound: (word_size + 1) attempts of 500 us.
    assert_eq!(
        Timeouts::LINUX.swsm(4096).limit,
        ms(2048) + core::time::Duration::from_micros(500)
    );
}

#[test]
fn phy_reset_never_completes_is_logged() {
    let (sim, mut ctrl) = with_fault(Fault::PhyResetNeverCompletes);
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.starts_with("igc: ignored PhyResetComplete"))
    );
}

#[test]
fn firmware_blocks_phy_reset() {
    let (sim, mut ctrl) = with_fault(Fault::PhyResetBlocked);
    let before = sim.with_device(|m, _| m.phy_resets());
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
    assert_eq!(
        sim.with_device(|m, _| m.phy_resets()),
        before,
        "no PHY reset"
    );
    let t = sim.trace();
    assert_eq!(
        count_writes(&t, regs::FCT.offset),
        0,
        "igc_setup_link skipped"
    );
    // The PHY is not powered down either.
    assert_eq!(sim.with_device(|m, _| m.phy_reg(0)) & 0x0800, 0);
}

#[test]
fn link_never_up() {
    let (sim, mut ctrl) = with_fault(Fault::LinkNeverUp);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &[]);
    assert_eq!(wait_link(&sim, &mut ctrl).unwrap(), LinkEvent::NoChange);
    assert!(!ctrl.link().up);
    assert_eq!(reg(&sim, regs::LTRMINV.offset), 0, "no link: no LTR");
}

#[test]
fn tx_hang_and_recovery() {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(100));
    sim.advance(ms(5000));
    assert!(!tx.reclaim(&sim, &h));
    assert!(tx.has_pending_work());
    // igc_reset_task(): down, reset, configure, up.
    ctrl.mark_failed(&sim);
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.disable_tx_ring_hw(0);
    tx.reset();
    rx.reset();
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(100));
    sim.tick();
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn lost_link_with_queued_tx_asks_for_a_reset() {
    let (sim, mut ctrl, mut tx, ..) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let (_b, _h) = transmit(&sim, &mut tx, &test_frame(100));
    sim.with_device(|m, _| m.set_link(false));
    ctrl.on_irq(ctrl.irq_handle().take_irq());
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap().event, LinkEvent::Down);
    assert!(tx.has_pending_work(), "Linux schedules igc_reset_task here");
}

#[test]
fn device_reset_asserted() {
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    sim.with_device(|m, bus| {
        sim::Device::mmio_write(m, bus, regs::ICS.offset, sim::Width::W32, 1 << 30);
    });
    let ev = ctrl.irq_handle().take_irq();
    ctrl.on_irq(ev);
    assert!(ev.reset_required && ev.asserted);
}

#[test]
fn device_vanishing() {
    let (sim, ctrl) = world(ModelConfig::default());
    drop(ctrl);
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        igc::Controller::new(sim.mmio(), config(&ModelConfig::default())),
        Err(Error::Gone)
    ));
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.reset(&sim)), Err(Error::Gone));
    ctrl.mark_failed(&sim);
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    ctrl.on_irq(ctrl.irq_handle().take_irq());
    ctrl.mark_failed(&sim);
    // A watchdog with get_link_status set notices.
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    sim.with_device(|m, _| m.set_link(false));
    ctrl.on_irq(ctrl.irq_handle().take_irq());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        sim.run(ctrl.watchdog(&sim)).map(|w| w.event),
        Err(Error::Gone)
    );
    sim.run(ctrl.down(&sim));
    ctrl.release_hw_control();
}

#[test]
fn slow_device_within_bounds() {
    let model = ModelConfig {
        mdic_latency: ms(50),
        eerd_latency: ms(1),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(model);
    assert_eq!(bring_up(&sim, &mut ctrl), MAC);
}

#[test]
fn errors_display() {
    let e = Error::Timeout {
        waiting_for: Wait::PhyResetComplete,
        timeout: hw::Timeout::new(ms(10)),
    };
    assert_eq!(
        e.to_string(),
        "timed out after 10ms waiting for PHPM.RST_COMP (PHY reset completion)"
    );
    assert_eq!(
        Error::from(DevFault::MacAddress(eth::MacAddr([1, 2, 3, 4, 5, 6]))).to_string(),
        "Invalid MAC Address 01:02:03:04:05:06"
    );
    for w in [
        Wait::MdicReady,
        Wait::EerdDone,
        Wait::EewrDone,
        Wait::FlashUpdate,
        Wait::MasterDisable,
        Wait::AutoReadDone,
        Wait::SwsmSmbi,
        Wait::SwsmSwesmbi,
        Wait::SwFwSync,
        Wait::CopperLinkUp,
        Wait::RxQueueDisable,
    ] {
        assert_ne!(w.to_string(), "");
    }
    assert!(
        Error::from(Unsupported::NoFlash)
            .to_string()
            .contains("flash")
    );
    assert!(Error::Gone.to_string().contains("all ones"));
}
