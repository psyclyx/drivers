//! Bring-up against the model: the IOC state machine, the doorbell
//! handshake, IOC Init, events, config pages and discovery, in each MPI
//! version class, and every handoff path `mpt3sas_base_make_ioc_ready()`
//! takes.

mod common;

use core::time::Duration;

use common::*;
use hw::{Kind, PciKey};
use mpt3sas::ctrl::{Config, Health, State};
use mpt3sas::error::{Error, Fault, Wait};
use mpt3sas::queue::Choice;
use mpt3sas::quirks::MpiVersion;
use mpt3sas::regs::{self, IocState};
use mpt3sas::wire::IocStatus;
use mpt3sas::wire::config::SasIoUnit0Phy;
use mpt3sas::wire::event::{code, linux_event_masks};
use mpt3sas_model::{Inject, ModelConfig};
use probe::query;
use scsi::{Command, Inquiry};

#[test]
fn sas3_bring_up_discovers_both_disks() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let up = bring_up(&sim, &mut ctrl, CHOICE);
    assert_eq!(ctrl.state(), State::Running);
    let f = ctrl.detected().facts.unwrap();
    assert_eq!(f.msg_version, 0x0205);
    assert!(up.page8.reserved_target_id_0());
    let handles: Vec<u16> = up.devices.iter().map(|d| d.dev_handle).collect();
    assert_eq!(handles, [9, 10]);
    assert_eq!(up.devices[0].sas_address, 0x5000_c500_0000_0009);
    sim.with_device(|m, _| {
        assert_eq!(m.state(), IocState::Operational);
        assert_eq!(m.event_masks(), linux_event_masks());
        assert!(
            m.unacked().is_empty(),
            "topology events acked: {:?}",
            m.unacked()
        );
        assert_eq!(m.msix_vectors(), Some(0));
        assert_eq!(m.resets(), (0, 0), "a clean boot needs no reset");
    });
    // Discovery started, the topology list, discovery completed.
    let evs: Vec<u16> = up.events.iter().map(|e| e.reply.event).collect();
    assert_eq!(
        evs,
        [
            code::SAS_DISCOVERY,
            code::SAS_TOPOLOGY_CHANGE_LIST,
            code::SAS_DISCOVERY
        ]
    );
    assert!(up.events[2].discovery_completed());
    // The IOC Init it received carries the unit's layout.
    let t = sim.trace();
    assert!(query::count_writes(&t, regs::REPLY_FREE_HOST_INDEX.offset) >= 1);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("Ready") && e.contains("Configured"))
    );
}

#[test]
fn sas3_inquiry_through_the_unit() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let buf = sim.alloc(96, 64);
    let c = run(
        &sim,
        &mut up.mu,
        9,
        Command::inquiry(96),
        &[hw::Segment::new(hw::DmaBuffer::bus_addr(&buf), 96)],
    );
    assert!(c.outcome.is_good(), "{c:?}");
    let inq = Inquiry::parse(&contents(&buf, 96)[..]).unwrap();
    assert_eq!(&inq.vendor, b"PURE    ");
}

#[test]
fn sas2_bring_up_with_mpi_sgls() {
    let m = ModelConfig {
        version: MpiVersion::Mpi2,
        facts: ModelConfig::facts_for(MpiVersion::Mpi2),
        ..ModelConfig::default()
    };
    let cfg = Config::for_pci(PciKey::new(SAS2008)).unwrap();
    let (sim, mut ctrl) = world_with(m, cfg);
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    assert_eq!(up.mu.geometry().sgl.format, mpt3sas::wire::SgeFormat::Mpi);
    assert_eq!(up.devices.len(), 2);
    // Three segments: one in the frame, a chain with two.
    let data = pattern(3 * 512, 3);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.mu,
        10,
        Command::write10(8, 3, false, 512),
        &split(&src, 3, 512),
    );
    assert!(c.outcome.is_good());
    let dst = sim.alloc(3 * 512, 4096);
    let c = run(
        &sim,
        &mut up.mu,
        10,
        Command::read10(8, 3, false, 512),
        &split(&dst, 3, 512),
    );
    assert!(c.outcome.is_good());
    assert!(contents(&dst, 3 * 512) == data);
}

#[test]
fn sas_iounit_page0_names_the_attached_phys() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let mut page = sim.alloc(4096, 4096);
    let n = sim
        .run(ctrl.sas_iounit_page0(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap();
    assert_eq!(n, 8);
    let b = contents(&page, 4096);
    let p0 = SasIoUnit0Phy::parse(&b[..], 0).unwrap();
    let p1 = SasIoUnit0Phy::parse(&b[..], 1).unwrap();
    let p2 = SasIoUnit0Phy::parse(&b[..], 2).unwrap();
    assert_eq!(
        (
            p0.attached_dev_handle,
            p1.attached_dev_handle,
            p2.attached_dev_handle
        ),
        (9, 10, 0)
    );
    assert!(SasIoUnit0Phy::parse(&b[..], 8).is_none());
}

#[test]
fn a_missing_device_page_is_an_ioc_status() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let mut page = sim.alloc(4096, 4096);
    let e = sim
        .run(ctrl.sas_device_page0(&sim, &mut up.mu, 0x77, &mut page, |_| {}))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Request {
            status: IocStatus::CONFIG_INVALID_PAGE,
            ..
        })
    ));
    sim.with_device(|m, cx| m.inject(cx, Inject::ConfigStatus(IocStatus::INVALID_STATE)));
    let e = sim
        .run(ctrl.ioc_page8(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Request {
            status: IocStatus::INVALID_STATE,
            ..
        })
    ));
    // The control slot is free again.
    sim.run(ctrl.ioc_page8(&sim, &mut up.mu, &mut page, |_| {}))
        .unwrap();
}

#[test]
fn ready_at_power_on_needs_no_wait() {
    let (sim, mut ctrl) = world(ModelConfig {
        start: IocState::Ready,
        ..ModelConfig::default()
    });
    sim.run(ctrl.make_ready(&sim)).unwrap();
    assert_eq!(sim.now(), hw::Instant::ZERO);
}

#[test]
fn operational_takes_a_message_unit_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let _up = bring_up(&sim, &mut ctrl, CHOICE);
    sim.run(ctrl.stop(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    sim.with_device(|m, _| {
        assert_eq!(m.state(), IocState::Ready);
        assert_eq!(m.resets(), (0, 1));
        assert!(m.interrupt_mask().is_set(regs::HostInterruptMask::RIM));
    });
}

#[test]
fn fault_at_handoff_takes_a_diag_reset() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            start: IocState::Ready,
            ..ModelConfig::default()
        },
        fast(),
    );
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x2622 }));
    assert_eq!(ctrl.health(), Health::Fault { code: 0x2622 });
    sim.run(ctrl.make_ready(&sim)).unwrap();
    assert_eq!(ctrl.detected().diag_resets, 1);
    sim.with_device(|m, _| {
        assert_eq!(m.state(), IocState::Ready);
        assert_eq!(m.resets(), (1, 0));
    });
    let t = sim.trace();
    // The unlock keys, RESET_ADAPTER, the release and the lock.
    assert!(query::count_writes(&t, regs::WRITE_SEQUENCE.offset) >= 8);
    assert!(query::count_writes(&t, regs::HOST_DIAGNOSTIC.offset) >= 2);
}

#[test]
fn hcb_mode_restarts_from_the_hcb() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            start: IocState::Ready,
            hcb_mode: true,
            ..ModelConfig::default()
        },
        fast(),
    );
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 1 }));
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let t = sim.trace();
    assert!(query::find_write(&t, regs::HCB_SIZE.offset, |_| true).is_some());
}

#[test]
fn a_stuck_doorbell_takes_a_diag_reset() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            start: IocState::Ready,
            ..ModelConfig::default()
        },
        fast(),
    );
    sim.with_device(|m, cx| m.inject(cx, Inject::DoorbellStuck));
    // READY with the doorbell in use is READY to make_ready (Linux looks
    // at the state first); IOC Facts sees it and resets.
    sim.run(ctrl.make_ready(&sim)).unwrap();
    sim.run(ctrl.ioc_facts(&sim)).unwrap();
    assert_eq!(ctrl.detected().diag_resets, 1);
}

#[test]
fn coredump_is_waited_out_then_reset() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            start: IocState::Ready,
            ..ModelConfig::default()
        },
        fast(),
    );
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::Coredump {
                code: 7,
                lasts: Duration::from_millis(50),
            },
        );
    });
    assert_eq!(ctrl.health(), Health::Coredump { code: 7 });
    sim.run(ctrl.make_ready(&sim)).unwrap();
    assert!(sim.now() >= hw::Instant::ZERO + Duration::from_millis(50));
    assert_eq!(ctrl.detected().diag_resets, 1);
}

#[test]
fn a_mute_handshake_times_out_on_its_reply() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            start: IocState::Ready,
            ..ModelConfig::default()
        },
        fast(),
    );
    sim.with_device(|m, cx| m.inject(cx, Inject::MuteHandshake));
    let e = sim.run(ctrl.ioc_facts(&sim)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::HandshakeReply { function: 3 },
                ..
            }
        ),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn a_failed_ioc_init_is_retried_after_a_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.run(ctrl.make_ready(&sim)).unwrap();
    sim.run(ctrl.ioc_facts(&sim)).unwrap();
    let mut mu = unit(&sim, &ctrl, CHOICE);
    sim.with_device(|m, cx| m.inject(cx, Inject::IocInitFailsOnce));
    sim.run(ctrl.init(&sim, &mut mu, EPOCH_MS)).unwrap();
    assert_eq!(ctrl.state(), State::Initialized);
    assert_eq!(ctrl.detected().diag_resets, 1);
}

#[test]
fn reset_state_that_never_clears_times_out() {
    let (sim, mut ctrl) = world_with(
        ModelConfig {
            boot: Duration::from_secs(3600),
            ..ModelConfig::default()
        },
        fast(),
    );
    let e = sim.run(ctrl.make_ready(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::ResetToReady,
            ..
        }
    ));
}

#[test]
fn device_gone_at_attach() {
    let sim = sim::Sim::new(
        mpt3sas_model::Mpt3sasModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let e = mpt3sas::Controller::new(sim.mmio(), config())
        .err()
        .unwrap();
    assert_eq!(e.kind(), Kind::Gone);
}

#[test]
fn mcpu_endpoints_are_refused() {
    let key = PciKey::new(hw::PciId::new(
        mpt3sas::quirks::VENDOR_LSI,
        mpt3sas::quirks::id::SWITCH_MPI_EP,
    ));
    let sim = sim::Sim::new(
        mpt3sas_model::Mpt3sasModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let e = mpt3sas::Controller::new(sim.mmio(), Config::for_pci(key).unwrap())
        .err()
        .unwrap();
    assert_eq!(e.kind(), Kind::Unsupported);
}

#[test]
fn several_msix_queues_complete_where_asked() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let choice = Choice {
        msix_vectors: 4,
        ..CHOICE
    };
    let mut up = bring_up(&sim, &mut ctrl, choice);
    sim.with_device(|m, _| assert_eq!(m.msix_vectors(), Some(4)));
    let buf = sim.alloc(512, 512);
    let smid = up
        .mu
        .submit(
            &sim,
            &mpt3sas::Request {
                dev_handle: 9,
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[hw::Segment::new(hw::DmaBuffer::bus_addr(&buf), 512)],
                queue: 2,
            },
        )
        .unwrap();
    sim.advance(Duration::from_millis(1));
    assert_eq!(sim.asserted_vectors(), [2]);
    assert_eq!(up.mu.completions(&sim, 0).count(), 0);
    let c: Vec<_> = up.mu.completions(&sim, 2).collect();
    assert_eq!(scsi(&c)[0].smid, smid);
    assert_eq!(sim.asserted_vectors(), []);
    let t = sim.trace();
    assert_eq!(
        query::writes(&t, regs::REPLY_POST_HOST_INDEX.offset)
            .last()
            .map(|w| w.1),
        Some(0x0200_0001),
        "queue 2 read up to 1"
    );
    assert!(
        up.mu
            .submit(
                &sim,
                &mpt3sas::Request {
                    dev_handle: 9,
                    lun: 0,
                    command: Command::test_unit_ready(),
                    data: &[],
                    queue: 4,
                },
            )
            .is_err()
    );
}

#[test]
fn a_combined_reply_queue_uses_the_supplemental_registers() {
    let cfg = Config::for_pci(PciKey::new(SAS3008).with_revision(2)).unwrap();
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let choice = Choice {
        msix_vectors: 12,
        ..CHOICE
    };
    let mut up = bring_up(&sim, &mut ctrl, choice);
    assert_eq!(up.mu.geometry().sup_registers, 12);
    let c = {
        up.mu
            .submit(
                &sim,
                &mpt3sas::Request {
                    dev_handle: 10,
                    lun: 0,
                    command: Command::test_unit_ready(),
                    data: &[],
                    queue: 9,
                },
            )
            .unwrap();
        sim.advance(Duration::from_millis(1));
        up.mu.completions(&sim, 9).collect::<Vec<_>>()
    };
    assert!(scsi(&c)[0].outcome.is_good());
    let t = sim.trace();
    // Vector 9: bank 1 (0x31c), index field msix & 7 = 1.
    assert_eq!(
        query::writes(&t, regs::SUP_REPLY_POST_HOST_INDEX.offset + 0x10)
            .last()
            .map(|w| w.1),
        Some(0x0100_0001)
    );
}

#[test]
fn irq_handle_sees_replies() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let irq = ctrl.irq_handle();
    assert!(irq.take_irq().is_none());
    up.mu
        .submit(
            &sim,
            &mpt3sas::Request {
                dev_handle: 9,
                lun: 0,
                command: Command::test_unit_ready(),
                data: &[],
                queue: 0,
            },
        )
        .unwrap();
    sim.advance(Duration::from_millis(1));
    assert!(sim.irq_asserted());
    let i = irq.take_irq();
    assert!(i.reply());
    assert_eq!(ctrl.on_irq(i), Health::Ok);
    assert_eq!(up.mu.completions(&sim, 0).count(), 1);
    assert!(!sim.irq_asserted());
    sim.with_device(|m, _| m.vanish());
    assert!(irq.take_irq().gone());
    assert_eq!(ctrl.on_irq(irq.take_irq()), Health::Gone);
}
