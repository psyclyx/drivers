//! Faults: a firmware crash (SYS_ERR into RDDM → dump → restart), the
//! firmware refusing QMI or HTC, a target that never says READY, bad
//! lengths and pointers from the device, a BHI failure, surprise removal.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use ath11k::ctrl::{Escalation, State, escalation};
use ath11k::quirks::HwRev;
use ath11k::wire::htc::svc;
use ath11k::wire::qmi;
use ath11k::{Error, Fault, Rx, Wait};
use ath11k_model::Fault as ModelFault;
use common::*;
use hw::{DmaBuffer, Kind, Segment};

fn inject(sim: &S, f: ModelFault) {
    sim.with_device(|d, cx| d.inject(cx, f));
}

#[test]
fn firmware_crash_is_dumped_and_restarted() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let _ = bring_up(&sim, &mut ctrl, &mut fw);
    inject(&sim, ModelFault::Crash);
    sim.tick();
    let irq = ctrl.irq_handle().unwrap().take_irq();
    let e = ctrl.on_irq(&sim, irq);
    assert_eq!(e, Escalation::CollectDump);
    assert_eq!(ctrl.state(), State::Crashed);
    // The dump lands in the caller's segments.
    let mut dump = sim.alloc(4096, 4096);
    let mut vector = sim.alloc(16, 64);
    let segs = [Segment::new(dump.bus_addr(), 4096)];
    sim.run(ctrl.collect_dump(&sim, &segs, &mut vector))
        .expect("rddm");
    let mut b = [0u8; 16];
    dump.sync_for_cpu(0, 16);
    dump.read_bytes(0, &mut b);
    assert!(b.iter().all(|&x| x == 0xd5), "{b:?}");
    let info = ctrl.crash_info(&sim).unwrap();
    assert!(info.syserr);
    assert_eq!(info.ee, mhi::Ee::RDDM);
    let _ = &mut dump;
    // ath11k_core_reset(): power down, bring up again.
    sim.run(ctrl.power_down(&sim)).expect("power down");
    assert_eq!(ctrl.state(), State::Off);
    let (_q, _l, _eid) = bring_up(&sim, &mut ctrl, &mut fw);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn refused_qmi_request_escalates_to_restart() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    inject(&sim, ModelFault::RefuseQmi(qmi::msg::WLAN_CFG));
    let mut fw = Fw::load(&sim);
    let mc = sim.with_device(|d, _| d.config().clone());
    ctrl.init_pci(&ath11k_model::pci_config(&mc));
    ctrl.identify(&sim).unwrap();
    sim.run(ctrl.power_up(&sim, &mut fw.image())).unwrap();
    let mut q = qmi_link(&sim, &ctrl);
    let mut scratch = vec![0u8; ath11k::qmi_link::SCRATCH];
    let e = sim
        .run(ctrl.qmi_bring_up(&sim, &mut q, &mut fw.files.fw(), &mut scratch))
        .unwrap_err();
    assert_eq!(
        e,
        Error::from(Fault::QmiResult {
            msg: qmi::msg::WLAN_CFG,
            result: 1,
            error: 0x4f
        })
    );
    assert_eq!(escalation(&e), Escalation::Restart);
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn silent_target_times_out_on_htc_ready() {
    let (sim, mut ctrl) = world(model(HwRev::Qcn9074Hw10));
    inject(&sim, ModelFault::NoHtcReady);
    let mut fw = Fw::load(&sim);
    let _q = boot(&sim, &mut ctrl, &mut fw);
    let mut l = link(&sim, &mut ctrl);
    let mut buf = vec![0u8; 4096];
    let e = sim
        .run(ctrl.htc_bring_up(&sim, &mut l, &mut buf))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::HtcReady,
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(escalation(&e), Escalation::Restart);
}

#[test]
fn refused_service_connect_is_a_fault() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    inject(&sim, ModelFault::RefuseService(svc::WMI_CONTROL));
    let mut fw = Fw::load(&sim);
    let _q = boot(&sim, &mut ctrl, &mut fw);
    let mut l = link(&sim, &mut ctrl);
    let mut buf = vec![0u8; 4096];
    let e = sim
        .run(ctrl.htc_bring_up(&sim, &mut l, &mut buf))
        .unwrap_err();
    assert_eq!(
        e,
        Error::from(Fault::HtcConnect {
            service: svc::WMI_CONTROL,
            status: 1
        })
    );
}

#[test]
fn zero_length_receive_is_reported_and_the_slot_reposted() {
    // QCN9074: no credit flow, so the dropped message costs no credit.
    let (sim, mut ctrl) = world(model(HwRev::Qcn9074Hw10));
    let mut fw = Fw::load(&sim);
    let (_q, mut l, eid) = bring_up(&sim, &mut ctrl, &mut fw);
    inject(&sim, ModelFault::ZeroLength);
    let m = ctrl.mmio().clone();
    let mut buf = vec![0u8; 4096];
    let mut ignore = |_: Rx, _: &[u8]| {};
    sim.run(l.wmi_send(
        &sim,
        &m,
        eid,
        0x5002,
        &[],
        fast().wmi_send,
        &mut buf,
        &mut ignore,
    ))
    .unwrap();
    sim.tick();
    let e = l.poll(&sim, &m, &mut buf).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::RxLength { len: 0, .. })),
        "{e:?}"
    );
    // The pipe keeps working.
    sim.run(l.wmi_send(
        &sim,
        &m,
        eid,
        0x5003,
        &[],
        fast().wmi_send,
        &mut buf,
        &mut ignore,
    ))
    .unwrap();
    sim.run(l.wmi_event(&sim, &m, 0x5003, fast().wmi_event, &mut buf, &mut ignore))
        .unwrap();
}

#[test]
fn out_of_range_device_pointer_is_refused() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let (_q, mut l, eid) = bring_up(&sim, &mut ctrl, &mut fw);
    inject(&sim, ModelFault::BadPointer);
    let m = ctrl.mmio().clone();
    let mut buf = vec![0u8; 4096];
    let mut ignore = |_: Rx, _: &[u8]| {};
    sim.run(l.wmi_send(
        &sim,
        &m,
        eid,
        0x5004,
        &[],
        fast().wmi_send,
        &mut buf,
        &mut ignore,
    ))
    .unwrap();
    // The echo brings the credit back.
    sim.run(l.wmi_event(&sim, &m, 0x5004, fast().wmi_event, &mut buf, &mut ignore))
        .unwrap();
    // The source ring's tail came back out of range: the next send refuses it.
    let e = l
        .send_wmi(&sim, &m, eid, 0x5005, &[], &mut buf)
        .unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::RingPointer { .. })),
        "{e:?}"
    );
}

#[test]
fn bhi_failure_is_an_mhi_fault_that_restarts() {
    // A model that expects a different SBL fails the BHI transfer.
    let mut bad = model(HwRev::Qca6390Hw20);
    bad.mhi.sbl = Some(vec![0xee; FW_LEN]);
    let (sim2, mut ctrl2) = world(bad);
    let mut fw2 = Fw::load(&sim2);
    let mc = sim2.with_device(|d, _| d.config().clone());
    ctrl2.init_pci(&ath11k_model::pci_config(&mc));
    ctrl2.identify(&sim2).unwrap();
    let e = sim2
        .run(ctrl2.power_up(&sim2, &mut fw2.image()))
        .unwrap_err();
    assert_eq!(e.kind(), Kind::Device, "{e:?}");
    assert_eq!(escalation(&e), Escalation::Restart);
    assert_eq!(ctrl2.state(), State::Failed);
}

#[test]
fn removal_mid_flight_is_gone() {
    let (sim, mut ctrl) = world(model(HwRev::Qca6390Hw20));
    let mut fw = Fw::load(&sim);
    let (_q, mut l, eid) = bring_up(&sim, &mut ctrl, &mut fw);
    sim.with_device(|d, _| d.vanish());
    let m = ctrl.mmio().clone();
    let mut buf = vec![0u8; 4096];
    let mut ignore = |_: Rx, _: &[u8]| {};
    let r = sim.run(l.wmi_event(&sim, &m, 0x5006, fast().wmi_event, &mut buf, &mut ignore));
    assert_eq!(r.unwrap_err(), Error::Gone);
    let _ = eid;
    assert_eq!(ctrl.crash_info(&sim).unwrap_err(), Error::Gone);
}
