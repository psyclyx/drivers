//! Fault injection: the TPM misbehaves and the driver reports it with the
//! right error, within Linux's time bounds, taking Linux's retries where
//! Linux takes them.

mod common;

use common::*;
use sim::Width;
use tpm::error::{BadResponse, Io, Wait};
use tpm::regs;
use tpm::wire::cmd::pt;
use tpm::{Error, Rc};
use tpm_model::{Fault, ModelConfig};

#[test]
fn tis_never_ready_times_out_on_b() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::NeverReady));
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::CommandReady,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.timeout_b && waited < fast().timeouts.timeout_b * 2,
        "{waited:?}"
    );
    // tpm_tis_send_data's error path readies the TPM again.
    let w = writes(&sim.trace(), regs::tpm_sts8(0).offset);
    assert_eq!(w.last(), Some(&(Width::W8, 0x40)));
    sim.with_device(|m, _| m.clear_faults());
    assert!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
            .is_ok()
    );
}

#[test]
fn tis_burst_count_zero_times_out_on_a() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::BurstCountZero));
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::BurstCount,
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.timeout_a && waited < fast().timeouts.timeout_a * 2,
        "{waited:?}"
    );
}

#[test]
fn locality_denied_times_out_on_a_and_crb_on_c() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    sim.with_device(|m, _| m.inject(Fault::LocalityDenied));
    let t0 = sim.now();
    let r = sim.run(ctrl.init(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Locality { locality: 0 },
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.timeout_a && waited < fast().timeouts.timeout_a * 2,
        "{waited:?}"
    );

    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    sim.run(ctrl.init(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::LocalityDenied));
    let t0 = sim.now();
    let r = sim.run(ctrl.start(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::CrbLocality,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now().since(t0) >= fast().timeouts.crb.limit);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait CrbLocality timed out"))
    );
}

#[test]
fn oversize_response_is_retried_then_rejected() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::OversizeResponse));
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Device(tpm::Fault::BadResponse(
                BadResponse::BadLength {
                    claimed: 0x1_0000,
                    ..
                }
            )))
        ),
        "{r:?}"
    );
    // tpm_tis_recv: TPM_RETRY rereads with TPM_STS_RESPONSE_RETRY.
    assert_eq!(sim.with_device(|m, _| m.tis().response_retries), 50);
    sim.with_device(|m, _| {
        m.clear_faults();
        m.inject(Fault::UndersizeResponse);
    });
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Device(tpm::Fault::BadResponse(
                BadResponse::BadLength { claimed: 4, .. }
            )))
        ),
        "{r:?}"
    );
    // CRB rejects it without a retry loop.
    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::OversizeResponse));
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(matches!(
        r,
        Err(Error::Device(tpm::Fault::BadResponse(
            BadResponse::BadLength { .. }
        )))
    ));
}

#[test]
fn rc_retry_backs_off_and_succeeds() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::Retry(2)));
    let t0 = sim.now();
    let v = sim
        .run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
        .unwrap();
    assert_eq!(v, Some(tpm_model::responder::MANUFACTURER));
    // Two RETRYs: sleeps of retry_delay and 2 * retry_delay.
    let waited = sim.now().since(t0);
    assert!(waited >= fast().timeouts.retry_delay * 3, "{waited:?}");
    assert!(
        waited < fast().timeouts.retry_delay * 3 + ms(5),
        "{waited:?}"
    );
    let n = sim.with_device(|m, _| m.responder().executed.len());
    // A RETRY forever: the back-off ends past retry_delay_max and the code
    // is reported.
    sim.with_device(|m, _| m.inject(Fault::Retry(1000)));
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Rc(Rc::RETRY))));
    // 2 + 4 + 8 + 16 + 32 = 62 ms of sleeps, then delay 64 > 50 stops.
    let waited = sim.now().since(t0);
    assert!(waited >= ms(62) && waited < ms(70), "{waited:?}");
    assert_eq!(sim.with_device(|m, _| m.responder().executed.len()) - n, 6);
    assert!(sim.logs().iter().any(|(_, l)| l.contains("in retry loop")));
}

#[test]
fn rc_testing_retries_except_for_self_test() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::Testing(1)));
    let v = sim
        .run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
        .unwrap();
    assert!(v.is_some());
    // A self test answering TESTING is not retried and counts as success.
    sim.with_device(|m, _| m.inject(Fault::Testing(1)));
    let n = sim.with_device(|m, _| m.responder().executed.len());
    let rc = sim.run(ctrl.self_test(&sim, &mut b, true)).unwrap();
    assert_eq!(rc, Rc::TESTING);
    assert_eq!(sim.with_device(|m, _| m.responder().executed.len()), n + 1);
}

#[test]
fn never_completes_is_cancelled_at_the_duration() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::NeverCompletes));
    sim.clear_trace();
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Response {
                    command: tpm::wire::cc::GET_CAPABILITY
                },
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.response_cap && waited < fast().timeouts.response_cap + ms(5)
    );
    // tpm_try_transmit cancels: TIS writes commandReady.
    let w = writes(&sim.trace(), regs::tpm_sts8(0).offset);
    assert_eq!(w.last(), Some(&(Width::W8, 0x40)));
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait Response timed out"))
    );

    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::NeverCompletes));
    sim.clear_trace();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Response { .. },
            ..
        })
    ));
    assert!(
        find_write(&sim.trace(), 0x48, |v| v == 1).is_some(),
        "CRB cancel"
    );
    // goIdle still ran after the failure.
    assert!(find_write(&sim.trace(), 0x40, |v| v == 2).is_some());
}

#[test]
fn data_expect_stuck_exhausts_send_retries() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::DataExpectStuck));
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Io(Io::RetriesExhausted))));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Exhausted 50 tpm_tis_send_data retries"))
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("TPM_STS_DATA_EXPECT should be unset"))
    );
    // With the iTPM workaround the check is skipped and the command runs.
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    sim.with_device(|m, _| m.inject(Fault::DataExpectStuck));
    *ctrl.interface_mut() = tpm::Tis::new(sim.mmio()).with_flags(tpm::TisFlags::ITPM_WORKAROUND);
    bring_up(&sim, &mut ctrl, &mut b);
    assert!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
            .is_ok()
    );
}

#[test]
fn crb_error_bit_and_never_ready() {
    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::CrbError));
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Io(Io::CrbError))));
    sim.with_device(|m, _| {
        m.clear_faults();
        m.inject(Fault::NeverReady);
    });
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::CrbCmdReady,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now().since(t0) >= fast().timeouts.crb.limit);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait CrbCmdReady timed out"))
    );
}

#[test]
fn field_upgrade_and_failure_modes() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    sim.with_device(|m, _| m.inject(Fault::FieldUpgrade));
    sim.run(ctrl.init(&sim)).unwrap();
    sim.run(ctrl.start(&sim)).unwrap();
    sim.run(ctrl.identify(&sim, &mut b)).unwrap();
    let st = sim.run(ctrl.auto_startup(&sim, &mut b)).unwrap();
    assert!(st.firmware_upgrade);
    assert_eq!(st.total_commands, None);
    assert!(ctrl.firmware_upgrade());
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("field upgrade mode"))
    );

    let cfg = ModelConfig {
        pre_started: false,
        ..ModelConfig::tis()
    };
    let (sim, mut ctrl) = world_with(cfg, fast());
    sim.with_device(|m, _| m.inject(Fault::FailureMode));
    sim.run(ctrl.init(&sim)).unwrap();
    sim.run(ctrl.start(&sim)).unwrap();
    sim.run(ctrl.identify(&sim, &mut b)).unwrap();
    let r = sim.run(ctrl.auto_startup(&sim, &mut b));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Rc(Rc::FAILURE))));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("A TPM error (TPM_RC_FAILURE (0x101)) occurred"))
    );
}

#[test]
fn vanished_device() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Gone), "{r:?}");
    // Before init: wait_startup sees all ones.
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.init(&sim)), Err(Error::Gone));

    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Gone), "{r:?}");
}

#[test]
fn error_display() {
    let e = Error::Timeout {
        waiting_for: Wait::BurstCount,
        timeout: hw::Timeout::new(ms(750)),
    };
    assert_eq!(
        format!("{e}"),
        "timed out after 750ms waiting for a non-zero burst count"
    );
    assert_eq!(
        format!("{}", Error::Device(tpm::Fault::Rc(Rc::INITIALIZE))),
        "TPM error TPM_RC_INITIALIZE (0x100)"
    );
    assert_eq!(
        format!("{}", Error::Device(tpm::Fault::Io(Io::DataExpectClear))),
        "transfer error: TPM_STS_DATA_EXPECT should be set"
    );
    assert_eq!(
        format!(
            "{}",
            Error::Device(tpm::Fault::BadResponse(BadResponse::NotTpm2 { tag: 0xc4 }))
        ),
        "bad response: response tag 0xc4 is not TPM 2.0"
    );
    assert_eq!(
        tpm::error::rc(&Error::Device(tpm::Fault::Rc(Rc::RETRY))),
        Some(Rc::RETRY)
    );
    assert_eq!(tpm::error::rc(&Error::Device(tpm::Fault::Canceled)), None);
}

#[test]
fn aborted_command_is_canceled_on_winbond_and_times_out_elsewhere() {
    // A Winbond chip reports an abandoned command as stsValid |
    // commandReady, which `tpm_tis_req_canceled` reads as cancelled.
    let mut cfg = ModelConfig::tis();
    cfg.tis.did_vid = 0x0001_1050;
    let (sim, mut ctrl) = world_with(cfg, fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::Abort));
    let t0 = sim.now();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Canceled)));
    assert!(sim.now().since(t0) < fast().timeouts.response_cap);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Operation Canceled"))
    );
    sim.with_device(|m, _| m.clear_faults());
    assert!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
            .is_ok()
    );

    // Any other vendor uses the spec's test (a bare commandReady), so the
    // same state is not a cancellation and the command times out.
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::Abort));
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Response { .. },
                ..
            })
        ),
        "{r:?}"
    );
}

#[test]
fn crb_cancel_from_another_agent_is_reported_and_idles() {
    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::Abort));
    sim.clear_trace();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert_eq!(r, Err(Error::Device(tpm::Fault::Canceled)));
    let trace = sim.trace();
    // crb_send clears a stale cancel before starting; go_idle follows the
    // failure.
    let clear = find_write(&trace, 0x48, |v| v == 0).expect("cancel cleared");
    let start = find_write(&trace, 0x4c, |v| v == 1).expect("start");
    let idle = find_write(&trace, 0x40, |v| v == 2).expect("goIdle");
    assert!(clear < start && start < idle);
    assert_eq!(sim.with_device(|m, _| m.crb().canceled), 1);
}

#[test]
fn crb_go_idle_timeout_is_ignored_not_reported() {
    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::NeverIdle));
    let t0 = sim.now();
    // tpm_try_transmit discards go_idle's result (DEFINE_FREE).
    assert!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
            .is_ok()
    );
    assert!(sim.now().since(t0) >= fast().timeouts.crb.limit);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait CrbGoIdle timed out"))
    );
    assert!(
        sim.events()
            .iter()
            .any(|e| e.starts_with("tpm: ignored CrbGoIdle"))
    );
    // The next command still wakes the device with cmdReady.
    sim.with_device(|m, _| m.clear_faults());
    assert!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
            .is_ok()
    );
}

#[test]
fn crb_relinquish_timeout_on_stop() {
    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::LocalityStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.stop(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::CrbRelinquish,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now().since(t0) >= fast().timeouts.crb.limit);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait CrbRelinquish timed out"))
    );
    assert!(sim.with_device(|m, _| m.crb().locality_assigned()));
}

#[test]
fn tis_locality_denied_after_init_then_granted() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    sim.run(ctrl.init(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::LocalityDenied));
    let t0 = sim.now();
    let r = sim.run(ctrl.start(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Locality { locality: 0 },
                ..
            })
        ),
        "{r:?}"
    );
    let waited = sim.now().since(t0);
    assert!(
        waited >= fast().timeouts.timeout_a && waited < fast().timeouts.timeout_a * 2,
        "{waited:?}"
    );
    // A failed start leaves the nesting count at zero: commands are refused.
    let mut b = buf();
    assert_eq!(
        sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER)),
        Err(Error::Invalid(tpm::Invalid::NotStarted))
    );
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.start(&sim)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.tis().active_locality()), Some(0));
}

#[test]
fn burst_count_stall_recovers_once_cleared() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    sim.with_device(|m, _| m.inject(Fault::BurstCountZero));
    sim.clear_trace();
    let r = sim.run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::BurstCount,
            ..
        })
    ));
    // Nothing reached the FIFO, and the error path readied the TPM again.
    assert_eq!(count_writes(&sim.trace(), regs::tpm_data_fifo(0).offset), 0);
    let w = writes(&sim.trace(), regs::tpm_sts8(0).offset);
    assert_eq!(w.last(), Some(&(Width::W8, 0x40)));
    sim.with_device(|m, _| m.clear_faults());
    let v = sim
        .run(ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER))
        .unwrap();
    assert!(v.is_some());
}

#[test]
fn vanished_during_start_and_before_crb_init() {
    let (sim, mut ctrl) = world_with(ModelConfig::tis(), fast());
    sim.run(ctrl.init(&sim)).unwrap();
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.start(&sim)), Err(Error::Gone));

    let (sim, mut ctrl) = world_crb_with(ModelConfig::crb(), fast());
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.init(&sim));
    assert_eq!(r, Err(Error::Gone), "{r:?}");
}

/// Run `fut`, vanishing the TPM `after` into it.
fn vanish_during<F: core::future::Future>(
    sim: &S,
    after: core::time::Duration,
    fut: F,
) -> F::Output {
    let mut fut = core::pin::pin!(fut);
    let mut timer = core::pin::pin!(sim.sleep(after));
    let mut gone = false;
    sim.run(core::future::poll_fn(|cx| {
        if !gone && timer.as_mut().poll(cx).is_ready() {
            sim.with_device(|m, _| m.vanish());
            gone = true;
        }
        fut.as_mut().poll(cx)
    }))
}

/// Fault sweep finding: a TPM that left while executing a command was
/// polled to the command's duration (TIS: the all-ones status filters to
/// 0, "not complete") or reported as canceled (CRB: `CTRL_CANCEL` reads
/// all ones), as Linux does. Now the completion poll checks the bus and
/// says `Gone` at the next poll.
#[test]
fn leaving_mid_command_is_gone_at_the_next_poll() {
    for crb in [false, true] {
        let mut cfg = if crb {
            ModelConfig::crb()
        } else {
            ModelConfig::tis()
        };
        cfg.tis.exec_latency = ms(50);
        cfg.crb.exec_latency = ms(50);
        let mut b = buf();
        let r = if crb {
            let (sim, mut ctrl) = world_crb_with(cfg, fast());
            bring_up(&sim, &mut ctrl, &mut b);
            let t0 = sim.now();
            let r = vanish_during(&sim, ms(5), ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
            (r, sim.now().since(t0))
        } else {
            let (sim, mut ctrl) = world_with(cfg, fast());
            bring_up(&sim, &mut ctrl, &mut b);
            let t0 = sim.now();
            let r = vanish_during(&sim, ms(5), ctrl.get_tpm_pt(&sim, &mut b, pt::MANUFACTURER));
            (r, sim.now().since(t0))
        };
        assert_eq!(r.0, Err(Error::Gone), "crb={crb}");
        assert!(r.1 < ms(10), "crb={crb}: {:?}", r.1);
    }
}
