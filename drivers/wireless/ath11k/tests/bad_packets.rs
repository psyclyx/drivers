//! What the firmware sends and Linux drops does not end the boot:
//! `qrtr_endpoint_post()` refuses packets whose header or length is wrong,
//! `qmi_handle_message()` skips messages nobody handles and ones that do
//! not decode. The wait goes on under its own deadline.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use core::time::Duration;

use ath11k::ctrl::State;
use ath11k::qmi_link::SCRATCH;
use ath11k::quirks::HwRev;
use ath11k::wire::qmi::msg;
use ath11k::{Error, Fault, Wait};
use ath11k_model::Fault as ModelFault;
use common::*;

/// A chip in mission mode whose firmware misbehaves as `f`; its QMI boot.
fn qmi_boot(rev: HwRev, f: ModelFault) -> (S, Ctrl, Result<(), Error>) {
    boot_model(model(rev), f)
}

fn boot_model(m: ath11k_model::ModelConfig, f: ModelFault) -> (S, Ctrl, Result<(), Error>) {
    let (sim, mut ctrl) = world(m);
    sim.with_device(|d, cx| d.inject(cx, f));
    let mut fw = Fw::load(&sim);
    let mc = sim.with_device(|d, _| d.config().clone());
    ctrl.init_pci(&ath11k_model::pci_config(&mc));
    ctrl.identify(&sim).unwrap();
    sim.run(ctrl.power_up(&sim, &mut fw.image())).unwrap();
    let mut q = qmi_link(&sim, &ctrl);
    let mut scratch = vec![0u8; SCRATCH];
    let r = sim
        .run_within(
            Duration::from_secs(2),
            ctrl.qmi_bring_up(&sim, &mut q, &mut fw.files.fw(), &mut scratch),
        )
        .expect("ends in time");
    (sim, ctrl, r)
}

fn drops_logged(sim: &S) -> usize {
    let logs = sim.logs();
    logs.iter().filter(|(_, m)| m.contains("dropped")).count()
}

#[test]
fn bad_packets_before_every_message_do_not_end_the_boot() {
    for rev in [HwRev::Qca6390Hw20, HwRev::Wcn7850Hw20, HwRev::PeachHw20] {
        let (sim, ctrl, r) = qmi_boot(rev, ModelFault::BadPackets);
        r.unwrap_or_else(|e| panic!("{rev:?}: {e:?}"));
        assert_ne!(ctrl.state(), State::Failed);
        assert!(sim.with_device(|d, _| d.wlfw().mode_on), "{rev:?}");
        // Said once, however many there were.
        assert_eq!(drops_logged(&sim), 1, "{rev:?}");
    }
}

#[test]
fn a_flood_of_bad_packets_still_meets_the_deadline() {
    // A slot handed back is filled at once: the ring never runs dry.
    let mut m = model(HwRev::Qca6390Hw20);
    m.mhi.db_latency = Duration::ZERO;
    let (_, ctrl, r) = boot_model(m, ModelFault::PacketFlood);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::QmiServer,
                ..
            })
        ),
        "{r:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn an_answer_that_does_not_decode_fails_its_request() {
    let (sim, ctrl, r) = qmi_boot(HwRev::Qca6390Hw20, ModelFault::BadAnswer(msg::CAP));
    assert!(matches!(r, Err(Error::Device(Fault::Qmi(_)))), "{r:?}");
    assert_eq!(ctrl.state(), State::Failed);
    // Nothing was asked after it.
    let last = sim.with_device(|d, _| d.wlfw().requests.last().copied());
    assert_eq!(last, Some(msg::CAP));
}
