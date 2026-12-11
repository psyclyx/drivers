//! Fault injection: the BMC or the bus misbehaves and the driver takes
//! Linux's recovery (KCS `ERROR0..3` abort and restart, BT retry, warm
//! reset, `LONG_BUSY`), within the configured bounds, and reports what is
//! left as the right error.

mod common;

use common::*;
use ipmi::regs::KCS_GET_STATUS_ABORT;
use ipmi::wire::{CompletionCode, Request};
use ipmi::{BtState, Error, Interface, SystemInterface, Unsupported, Wait};
use ipmi_model::{BtModel, Fault, KcsModel, ModelConfig};
use sim::{DMA_BASE, Sim};

fn logged(sim_logs: &[(sim::Level, String)], needle: &str) -> usize {
    sim_logs.iter().filter(|(_, l)| l.contains(needle)).count()
}

// --- KCS -----------------------------------------------------------------------

#[test]
fn kcs_absent_interface_is_gone_at_attach() {
    let sim = Sim::new(KcsModel::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        Interface::kcs(sim.mmio(), fast()),
        Err(Error::Gone)
    ));
}

#[test]
fn kcs_vanish_after_bring_up() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut kcs);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(kcs.identify(&sim)), Err(Error::Gone));
    let mut buf = [0u8; 16];
    // Mid-command: all ones looks like the KCS error state, which the
    // machine would retry out to the transaction bound (as Linux does);
    // the status check before each sleep reports it within a tick (fault
    // sweep finding: it used to take the whole bound).
    let t0 = sim.now();
    let r = sim.run(kcs.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(r, Err(Error::Gone));
    assert!(
        sim.now().since(t0) <= fast().timeouts.tick,
        "{:?}",
        sim.now().since(t0)
    );
    assert!(kcs.sm().is_idle());
}

/// IBF never clears: `IBF not ready in time` three times (one try plus
/// `MAX_ERROR_RETRIES`), then hosed, after about three `ibf` bounds.
#[test]
fn kcs_ibf_stuck_hoses_after_retries() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut kcs);
    sim.with_device(|m, _| m.inject(Fault::IbfStuck));
    let t0 = sim.now();
    let mut buf = [0u8; 16];
    let r = sim.run(kcs.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(r, Err(Error::Device(ipmi::Fault::Hosed)));
    assert!(kcs.is_hosed());
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.ibf * 3 && waited < fast().timeouts.ibf * 4,
        "{waited:?}"
    );
    let logs = sim.logs();
    assert_eq!(logged(&logs, "KCS IBF not ready in time"), 3);
    assert_eq!(logged(&logs, "KCS hosed"), 1);
    // The BMC comes back: the next transaction recovers through the abort
    // dialogue if the BMC is confused, and succeeds.
    sim.with_device(|m, _| m.clear_faults());
    assert!(sim.run(kcs.get_device_id(&sim)).is_ok());
    assert!(!kcs.is_hosed());
}

/// The status register reports ERROR whatever happens: whatever answers
/// is not running the IPMI state machine (`-ENODEV` in `si_detect`).
#[test]
fn kcs_bogus_state_is_not_ipmi() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| m.inject(Fault::BogusState));
    assert_eq!(
        sim.run(kcs.identify(&sim)),
        Err(Error::Unsupported(Unsupported::NotIpmi))
    );
    // Linux's abort was tried before giving up.
    assert!(sim.with_device(|m, _| m.bmc.stats.aborts) >= 1);
    assert!(count_writes(&sim.trace(), KCS_CMD_OFF) >= 2);
    assert!(
        find_write(&sim.trace(), KCS_CMD_OFF, |v| v as u8
            == KCS_GET_STATUS_ABORT)
        .is_some()
    );
}

/// One response lost: OBF timeout in `READ`, the `GET_STATUS/ABORT`
/// dialogue, `restart_kcs_transaction`, and the retried request succeeds.
#[test]
fn kcs_dropped_response_recovers_by_abort_and_restart() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut kcs);
    sim.with_device(|m, _| {
        m.inject(Fault::DropNextResponse);
        m.inject(Fault::AbortCode(0x80));
    });
    let t0 = sim.now();
    let id = sim.run(kcs.get_device_id(&sim)).unwrap();
    assert_eq!(id, ModelConfig::QEMU_DEVICE_ID);
    assert!(sim.now().since(t0) >= fast().timeouts.obf);
    sim.with_device(|m, _| {
        assert_eq!(m.bmc.stats.aborts, 1);
        assert_eq!(m.bmc.stats.requests, 3, "bring-up, the lost one, the retry");
    });
    assert_eq!(kcs.sm().error_retries(), 1, "one recovery");
    assert_eq!(logged(&sim.logs(), "KCS OBF not ready in time"), 1);
}

/// Every response lost: three rounds of abort and restart, then hosed.
#[test]
fn kcs_no_response_ever_hoses() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut kcs);
    sim.with_device(|m, _| m.inject(Fault::DropResponse));
    let mut buf = [0u8; 16];
    let r = sim.run(kcs.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(r, Err(Error::Device(ipmi::Fault::Hosed)));
    sim.with_device(|m, _| {
        assert_eq!(m.bmc.stats.aborts, 2);
        assert_eq!(m.bmc.stats.requests, 1 + 3);
    });
}

/// The BMC keeps answering a non-zero completion code: `try_get_dev_id`
/// retries `GET_DEVICE_ID_MAX_RETRY` times, then reports it.
#[test]
fn kcs_device_id_retries_on_completion_code() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| m.inject(Fault::Completion(CompletionCode::NODE_BUSY.0)));
    let r = sim.run(kcs.identify(&sim));
    assert_eq!(
        r,
        Err(Error::Device(ipmi::Fault::Completion {
            cmd: 0x01,
            code: CompletionCode::NODE_BUSY
        }))
    );
    let n = fast().retries.device_id;
    sim.with_device(|m, _| assert_eq!(m.bmc.stats.requests, u64::from(n) + 1));
    assert_eq!(logged(&sim.logs(), "retry get bmc device id"), n as usize);
}

/// A transaction already in flight refuses a second start.
#[test]
fn kcs_busy_machine_refuses() {
    let (sim, mut kcs) = world_with(ModelConfig::default(), fast());
    kcs.sm_mut().start(&[0x18, 0x01]).unwrap();
    let mut buf = [0u8; 16];
    assert_eq!(
        sim.run(kcs.exec(&sim, &[0x18, 0x01], &mut buf)),
        Err(Error::Invalid(ipmi::Invalid::Refused(
            ipmi::StartError::NotIdle
        )))
    );
}

// --- BT ------------------------------------------------------------------------

#[test]
fn bt_absent_interface_is_gone_at_attach() {
    let sim = Sim::new(BtModel::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        Interface::bt(sim.mmio(), fast()),
        Err(Error::Gone)
    ));
}

#[test]
fn bt_vanish_after_bring_up() {
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), fast());
    bring_up_bt(&sim, &mut bt);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(bt.identify(&sim)), Err(Error::Gone));
    let mut buf = [0u8; 16];
    let r = sim.run(bt.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(r, Err(Error::Gone));
}

/// One response lost: the request-to-response bound fires, a retry is
/// scheduled (`BT_STATE_RESTART`, seq kept), and it succeeds.
#[test]
fn bt_dropped_response_is_retried() {
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), fast());
    bring_up_bt(&sim, &mut bt);
    sim.with_device(|m, _| m.inject(Fault::DropNextResponse));
    let t0 = sim.now();
    let seq = bt.sm().seq();
    assert_eq!(
        sim.run(bt.get_device_id(&sim)).unwrap(),
        ModelConfig::QEMU_DEVICE_ID
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.bt_req2rsp && waited < fast().timeouts.bt_req2rsp * 2,
        "{waited:?}"
    );
    assert_eq!(bt.sm().seq(), seq.wrapping_add(1), "a retry keeps its seq");
    assert_eq!(bt.sm().error_retries(), 1);
    assert_eq!(logged(&sim.logs(), "BT timeout, 1 retries left"), 1);
    sim.with_device(|m, _| {
        // Both copies carried the same sequence number.
        assert_eq!(m.bmc.stats.requests, 3);
    });
}

/// Early in life (`seq <= retries`) a BMC that keeps losing responses gets
/// a soft reset (`BT_STATE_RESET1..3`: `reset_flags`, Warm Reset, hold
/// off), then the request goes again and succeeds.
#[test]
fn bt_early_failures_reset_the_bmc() {
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), fast());
    sim.with_device(|m, _| {
        for _ in 0..3 {
            m.inject(Fault::DropNextResponse);
        }
    });
    let t0 = sim.now();
    assert_eq!(
        sim.run(bt.get_device_id(&sim)).unwrap(),
        ModelConfig::QEMU_DEVICE_ID
    );
    assert!(sim.now().since(t0) >= fast().timeouts.bt_req2rsp * 2 + fast().timeouts.bt_reset_delay);
    sim.with_device(|m, _| {
        assert_eq!(m.bmc.stats.warm_resets, 1);
        assert_eq!(m.bmc.stats.hw_resets, 1);
    });
    let logs = sim.logs();
    assert_eq!(logged(&logs, "BT BMC soft reset"), 1);
    assert_eq!(logged(&logs, "BT timeout, 0 retries left"), 1);
}

/// Responses with someone else's sequence number are discarded ("bad
/// packet"); once past the early-life reset window the transaction ends
/// with `IPMI_TIMEOUT_ERR` after the retries.
#[test]
fn bt_wrong_sequence_times_out_with_completion_code() {
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), fast());
    let mut buf = [0u8; 16];
    for _ in 0..3 {
        sim.run(bt.command(&sim, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf))
            .unwrap();
    }
    sim.with_device(|m, _| m.inject(Fault::WrongSeq));
    let r = sim.run(bt.command(&sim, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf));
    assert_eq!(
        r,
        Err(Error::Device(ipmi::Fault::Completion {
            cmd: Request::GET_BMC_GLOBAL_ENABLES.cmd,
            code: CompletionCode::TIMEOUT
        }))
    );
    assert!(logged(&sim.logs(), "BT bad packet") >= 2);
    assert!(bt.sm().is_idle());
    sim.with_device(|m, _| m.clear_faults());
    assert!(
        sim.run(bt.command(&sim, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf))
            .is_ok()
    );
}

/// A BMC that stays `B_BUSY` past the retries goes `LONG_BUSY`
/// (`IPMI_NODE_BUSY_ERR`); the next command waits it out once the BMC is
/// free and succeeds ("BT doesn't get hosed").
#[test]
fn bt_long_busy_then_recovers() {
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), fast());
    let mut buf = [0u8; 16];
    for _ in 0..3 {
        sim.run(bt.command(&sim, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf))
            .unwrap();
    }
    sim.with_device(|m, _| m.inject(Fault::BmcBusy));
    let r = sim.run(bt.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(
        r,
        Err(Error::Device(ipmi::Fault::Completion {
            cmd: 0x01,
            code: CompletionCode::NODE_BUSY
        }))
    );
    assert_eq!(bt.sm().state(), BtState::LongBusy);
    assert_eq!(logged(&sim.logs(), "BT BMC long busy"), 1);
    // Still busy: the next command is refused within the bound.
    let r = sim.run(bt.command(&sim, &Request::GET_DEVICE_ID, &mut buf));
    assert_eq!(r, Err(Error::Device(ipmi::Fault::LongBusy)));
    // Free again.
    sim.with_device(|m, _| m.clear_faults());
    assert_eq!(
        sim.run(bt.get_device_id(&sim)).unwrap(),
        ModelConfig::QEMU_DEVICE_ID
    );
}

/// A BMC busy from the first command keeps getting reset (Linux's
/// "most likely during insmod" branch); the outer transaction bound ends
/// it.
#[test]
fn bt_busy_from_start_hits_the_transaction_bound() {
    let cfg = fast();
    let (sim, mut bt) = world_bt_with(ModelConfig::default(), cfg);
    sim.with_device(|m, _| m.inject(Fault::BmcBusy));
    let t0 = sim.now();
    let r = sim.run(bt.identify(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Transaction,
                timeout
            }) if timeout.after == cfg.transaction_bound()
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(waited >= cfg.transaction_bound(), "{waited:?}");
    // The transaction wait reports itself (`wait::Paced`).
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.starts_with("ipmi: wait Transaction timed out")),
        "{ev:?}"
    );
    assert!(sim.with_device(|m, _| m.bmc.stats.hw_resets) >= 2);
    assert!(bt.sm().is_idle(), "reset after the timeout");
}
