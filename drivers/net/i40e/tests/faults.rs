//! Firmware and device faults: what each looks like to the caller.

mod common;

use common::*;
use hw::error::Kind;
use i40e::ctrl::State;
use i40e::wire::aq::opc;
use i40e::{Error, Fault, Wait};
use i40e_model::{Fault as MFault, ModelConfig};
use libie::AqRc;

fn reset_aq(sim: &S, ctrl: &mut Ix) {
    sim.run(ctrl.reset(sim)).expect("reset");
}

#[test]
fn firmware_that_never_answers_times_out_after_the_retries() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(MFault::AdminStall));
    let e = sim.run(ctrl.init_adminq(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::AdminReady,
                ..
            }
        ),
        "{e:?}"
    );
    let tries = sim
        .events()
        .iter()
        .filter(|e| e.contains("AdminCommand"))
        .count();
    assert!(tries >= 3, "get_version retried: {tries}");
    assert!(!ctrl.admin_queue().is_started());
}

#[test]
fn slow_firmware_is_retried_into_service() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(MFault::FirmwareSlow { n: 2 }));
    let fw = sim.run(ctrl.init_adminq(&sim)).expect("third try answers");
    assert_eq!(fw.fw_major, 8);
}

#[test]
fn a_critical_send_queue_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.run(ctrl.init_adminq(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::AdminCritical));
    let e = sim.run(ctrl.discover(&sim)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::AdminCritical)), "{e:?}");
}

#[test]
fn a_firmware_error_carries_its_return_code() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.run(ctrl.init_adminq(&sim)).unwrap();
    sim.with_device(|m, _| {
        m.inject(MFault::AdminError {
            opcode: opc::MAC_ADDRESS_READ,
            rc: AqRc::Eperm,
        });
    });
    let e = sim.run(ctrl.read_mac_addr(&sim)).unwrap_err();
    assert_eq!(i40e::error::aq_rc(&e), Some(AqRc::Eperm));
    assert_eq!(e.kind(), Kind::Device);
}

#[test]
fn a_short_capability_buffer_is_retried_with_firmwares_size() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.run(ctrl.init_adminq(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::CapsEnomem));
    let caps = sim.run(ctrl.discover(&sim)).expect("second try");
    assert_eq!(caps.num_rx_qp, 64);
    sim.with_device(|m, _| assert_eq!(m.commands.get(&libie::opc::LIST_FUNC_CAPS), Some(&2)));
}

#[test]
fn a_busy_nvm_is_waited_for() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    reset_aq(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(MFault::NvmBusy { n: 3 }));
    sim.run(ctrl.init_adminq(&sim)).expect("resource granted");
    assert!(sim.events().iter().any(|e| e.contains("NvmResource")));
    sim.with_device(|m, _| m.inject(MFault::NvmBusy { n: 1000 }));
    let e = sim.run(ctrl.read_nvm_word(&sim, 0x18)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::NvmResource,
            ..
        }
    ));
}

#[test]
fn no_main_vsi_is_a_device_fault() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::NoMainVsi));
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.init_adminq(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    let l = ctrl.hmc_layout().unwrap();
    ctrl.init_hmc(&sim, sim.alloc(l.fpm_size as usize, 4096))
        .unwrap();
    let e = sim.run(ctrl.setup_switch(&sim)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::NoMainVsi)));
}

#[test]
fn a_stuck_pf_reset_times_out() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MFault::PfResetStuck));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::PfResetRetry,
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn a_queue_that_never_enables_fails_up() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings_on(&sim, &ctrl, 0, RING);
    ctrl.configure_tx_ring(&sim, &tx).unwrap();
    ctrl.configure_rx_ring(&sim, &rx).unwrap();
    let bufs = rx_buffers(&sim, 4);
    rx.refill(posted_addrs(&bufs).into_iter());
    rx.ring_doorbell(&sim);
    sim.with_device(|m, _| m.inject(MFault::QueueStuck));
    let e = sim.run(ctrl.up(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::TxQueueEnable,
            ..
        }
    ));
    assert_eq!(ctrl.state(), State::Failed);
    tx.reset();
}

#[test]
fn a_vanished_device_is_gone_not_a_timeout() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    let e = sim.run(ctrl.update_link(&sim)).unwrap_err();
    assert!(matches!(e, Error::Gone));
    let e = sim.run(ctrl.service(&sim)).unwrap_err();
    assert!(matches!(e, Error::Gone));
    let irq = ctrl.irq_handle();
    assert!(!irq.take_irq().asserted);
}
