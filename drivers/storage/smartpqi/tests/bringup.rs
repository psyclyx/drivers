//! Bring-up against the model: the SIS handshake, PQI mode, the admin
//! queue pair, queue creation, the configuration table, events, the
//! heartbeat and discovery.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use smartpqi::ctrl::{Heartbeat, IrqMode, Recovery, State};
use smartpqi::error::{Error, Fault, Unsupported};
use smartpqi::io::CONTROL_IDS;
use smartpqi::regs::{SIS_EXTENDED_PROPERTIES_SUPPORTED, ShutdownReason};
use smartpqi::wire::bmic::{
    DeviceKind, PQI_FETCH_PTRAID_DATA, PQI_HBA_BUS, PQI_PHYSICAL_DEVICE_BUS, PQI_RAID_VOLUME_BUS,
};
use smartpqi::wire::config_table::Features;
use smartpqi::wire::iu::{
    PQI_EVENT_TYPE_HOTPLUG, PQI_EVENT_TYPE_LOGICAL_DEVICE, PQI_EVENT_TYPE_OFA,
};
use smartpqi_model::{Inject, ModelConfig, drive_addr, volume_addr};

#[test]
fn full_bring_up() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Running);
    let d = ctrl.detected();
    assert_eq!(d.product_id, 0x07);
    assert_eq!(d.product_revision, 0x01);
    assert!(d.properties.reset_quiesce());
    assert_eq!(d.queues.iq_elements, 10);
    assert_eq!(d.queues.oq_elements, 19);
    assert_eq!(d.io.sg_tablesize, 128);
    assert_eq!(d.error_elements, ERRORS);
    // Every feature requested and supported, the three not implemented
    // excepted.
    assert!(d.features.contains(Features::RPL_EXTENDED_FORMAT_4_5));
    assert!(d.features.contains(Features::TMF_IU_TIMEOUT));
    assert!(!d.features.contains(Features::OFA));
    assert!(!d.features.contains(Features::UNIQUE_SATA_WWN));
    assert!(d.table.heartbeat.is_some());
    assert!(matches!(up.heartbeat, Heartbeat::Alive { .. }));
    sim.with_device(|m, _| {
        assert!(m.pqi_mode());
        assert_eq!(m.features_enabled(), d.features);
        let (iqs, oqs) = m.queues();
        assert_eq!(iqs, [1, 2, 3]);
        assert_eq!(oqs, [1, 2, 3]);
        assert!(m.is_aio_queue(3));
        assert!(!m.is_aio_queue(2));
        // Every event Linux handles routed to the event queue (id 1).
        assert_eq!(m.event_routes().len(), 7);
        assert!(m.event_routes().iter().all(|r| r.1 == 1));
    });
    let id = sim
        .run(ctrl.identify_controller(&sim, &up.errs, &mut up.buf))
        .unwrap();
    assert_eq!(&id.product, b"PURE SmartPQI   ");
    let sn = sim
        .run(ctrl.serial_number(&sim, &up.errs, &mut up.buf))
        .unwrap();
    assert_eq!(&sn, b"PURE-PQI-0000001");
    sim.run(ctrl.set_diag_rescan(&sim, &up.errs, &mut up.buf))
        .unwrap();
    sim.with_device(|m, _| {
        assert_eq!(
            m.diag_options() & PQI_FETCH_PTRAID_DATA,
            PQI_FETCH_PTRAID_DATA
        );
    });
    let devs = discover(&sim, &mut ctrl, &mut up);
    assert_eq!(devs.len(), 3);
    assert_eq!(devs[0].addr, volume_addr(0));
    assert_eq!((devs[0].bus, devs[0].lun), (PQI_RAID_VOLUME_BUS, 0));
    assert_eq!(devs[1].addr, drive_addr(0));
    assert_eq!(devs[1].bus, PQI_PHYSICAL_DEVICE_BUS);
    assert_eq!(devs[1].aio_handle(), Some(0x1000));
    assert!(matches!(devs[2].kind, DeviceKind::Physical { .. }));
    let p = sim
        .run(ctrl.identify_physical_device(&sim, &up.errs, drive_addr(1), &mut up.buf))
        .unwrap();
    assert_eq!(p.bay, 1);
    assert_eq!(p.queue_depth_limit, 32);
    // The controller itself, as Linux appends it.
    let hba = smartpqi::wire::bmic::Device::from_entry(smartpqi::wire::bmic::LunEntry {
        addr: smartpqi::wire::bmic::LunAddr::CONTROLLER,
        kind: DeviceKind::Logical { volume_id: [0; 16] },
    })
    .unwrap();
    assert_eq!(hba.bus, PQI_HBA_BUS);
    sim.run(ctrl.inquiry(&sim, &up.errs, hba.addr, None, &mut up.buf, 36))
        .unwrap();
    assert_eq!(contents(&up.buf, 36)[0] & 0x1f, 0x0c);
}

#[test]
fn format_2_without_the_feature() {
    let m = ModelConfig {
        features: Features(Features::LINUX.0 & !Features::RPL_EXTENDED_FORMAT_4_5.0),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    assert_eq!(devs.len(), 3);
    assert_eq!(devs[2].addr, drive_addr(1));
    assert_eq!(devs[2].sas_address(), 0x5000_c500_0000_0001);
}

#[test]
fn reverts_a_controller_left_in_pqi_mode() {
    let m = ModelConfig {
        left_in_pqi: true,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    sim.run(ctrl.handoff(&sim)).unwrap();
    sim.with_device(|m, _| {
        assert!(!m.pqi_mode());
        assert_eq!(m.resets().1, 1);
    });
    assert_eq!(ctrl.state(), State::Sis);
}

#[test]
fn soft_reset_with_reset_devices() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        smartpqi::Config {
            reset_devices: true,
            ..config()
        },
    );
    sim.run(ctrl.handoff(&sim)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.resets().0, 1));
}

#[test]
fn not_a_pqi_controller() {
    let m = ModelConfig {
        properties: 0,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let e = sim.run(ctrl.handoff(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Unsupported(Unsupported::ExtendedProperties { properties: 0 })
    );
    assert_eq!(ctrl.state(), State::Failed);
    let m = ModelConfig {
        properties: SIS_EXTENDED_PROPERTIES_SUPPORTED,
        extended_properties: 0x2,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let e = sim.run(ctrl.handoff(&sim)).unwrap_err();
    assert!(matches!(e, Error::Unsupported(Unsupported::PqiMode { .. })));
}

#[test]
fn firmware_never_comes_up() {
    let m = ModelConfig {
        boot: Duration::from_secs(3600),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(m, fast());
    let e = sim.run(ctrl.handoff(&sim)).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout);
}

#[test]
fn panic_at_handoff() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, cx| m.inject(cx, Inject::Panic { code: 0x77 }));
    let e = sim.run(ctrl.handoff(&sim)).unwrap_err();
    assert_eq!(e, Error::Device(Fault::KernelPanic { code: 0x77 }));
}

#[test]
fn sis_command_failure() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::SisStatus {
                cmd: smartpqi::regs::SIS_CMD_GET_PQI_CAPABILITIES,
                status: 3,
            },
        );
    });
    let e = sim.run(ctrl.handoff(&sim)).unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::SisCommand { status: 3, .. })
    ));
}

#[test]
fn admin_failure_fails_queue_creation() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.handoff(&sim)).unwrap();
    let errs = errors(&sim);
    sim.run(ctrl.enter_pqi_mode(&sim, &errs)).unwrap();
    let mut buf = sim.alloc(4096, 4096);
    sim.run(ctrl.report_device_capability(&sim, &mut buf))
        .unwrap();
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::AdminStatus {
                function: smartpqi::wire::admin::function::CREATE_IQ,
                status: 2,
            },
        );
    });
    let e = sim.run(ctrl.create_control_queues(&sim)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Admin { status: 2, .. })));
}

#[test]
fn capability_without_spanning_is_refused() {
    let mut m = ModelConfig::default();
    m.capability.inbound_spanning = false;
    let (sim, mut ctrl) = world(m);
    sim.run(ctrl.handoff(&sim)).unwrap();
    let errs = errors(&sim);
    sim.run(ctrl.enter_pqi_mode(&sim, &errs)).unwrap();
    let mut buf = sim.alloc(4096, 4096);
    let e = sim
        .run(ctrl.report_device_capability(&sim, &mut buf))
        .unwrap_err();
    assert_eq!(e, Error::Unsupported(Unsupported::InboundSpanning));
}

#[test]
fn feature_update_failure_disables_features() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.handoff(&sim)).unwrap();
    let errs = errors(&sim);
    sim.run(ctrl.enter_pqi_mode(&sim, &errs)).unwrap();
    let mut buf = sim.alloc(4096, 4096);
    sim.run(ctrl.report_device_capability(&sim, &mut buf))
        .unwrap();
    sim.run(ctrl.create_control_queues(&sim)).unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::VendorStatus(5)));
    let f = sim.run(ctrl.process_config_table(&sim)).unwrap();
    assert_eq!(f, Features::NONE);
    assert!(sim.events().iter().any(|e| e.contains("FeatureUpdate")));
}

#[test]
fn second_queue_group_gets_its_own_ids_and_vector() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl);
    let mut q2 = queue(&sim, &ctrl, 1, CONTROL_IDS + SLOTS as u16);
    let c = sim.run(ctrl.create_queue_group(&sim, &mut q2)).unwrap();
    assert_eq!((c.raid_iq, c.aio_iq, c.oq), (4, 5, 4));
    sim.with_device(|m, _| assert_eq!(m.vector_of(4), Some(1)));
    // Overlapping the control ids or past the error buffer is refused.
    let mut bad = queue(&sim, &ctrl, 2, (ERRORS - 4) as u16);
    assert!(sim.run(ctrl.create_queue_group(&sim, &mut bad)).is_err());
    sim.run(ctrl.delete_queue_group(&sim, &mut q2)).unwrap();
    sim.with_device(|m, _| {
        let (iqs, oqs) = m.queues();
        assert_eq!(iqs, [1, 2, 3]);
        assert_eq!(oqs, [1, 2, 3]);
    });
    assert!(q2.created().is_none());
    let _ = &mut up;
}

#[test]
fn events_are_acknowledged() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let _up = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::Event {
                event_type: PQI_EVENT_TYPE_LOGICAL_DEVICE,
                event_id: 7,
            },
        );
        m.inject(
            cx,
            Inject::Event {
                event_type: PQI_EVENT_TYPE_HOTPLUG,
                event_id: 8,
            },
        );
        m.inject(
            cx,
            Inject::Event {
                event_type: PQI_EVENT_TYPE_OFA,
                event_id: 9,
            },
        );
    });
    assert!(sim.asserted_vectors().contains(&0));
    let irq = ctrl.irq_handle().take_irq();
    let s = ctrl.on_irq(&sim, irq).unwrap();
    assert_eq!(s.events, 3);
    assert_eq!(s.pending, 3);
    assert!(s.rescan && s.logical && s.ofa);
    let n = sim.run(ctrl.acknowledge_events(&sim)).unwrap();
    assert_eq!(n, 2);
    sim.advance(Duration::from_millis(1));
    sim.with_device(|m, _| {
        assert_eq!(
            m.acked(),
            [
                (PQI_EVENT_TYPE_HOTPLUG, 8),
                (PQI_EVENT_TYPE_LOGICAL_DEVICE, 7)
            ]
        );
    });
}

#[test]
fn event_producer_out_of_range() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let _up = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, cx| m.inject(cx, Inject::ProducerIndex { oq: 1, pi: 99 }));
    let e = ctrl.poll_events(&sim).unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::ProducerIndex { pi: 99, .. })
    ));
}

#[test]
fn heartbeat_detects_a_lockup() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let up = bring_up(&sim, &mut ctrl);
    let Heartbeat::Alive { next } = up.heartbeat else {
        panic!("no heartbeat");
    };
    sim.advance_to(next);
    let h = ctrl.heartbeat(&sim, 0).unwrap();
    let Heartbeat::Alive { next } = h else {
        panic!("{h:?}");
    };
    sim.with_device(|m, cx| m.inject(cx, Inject::HeartbeatStall));
    sim.advance_to(next);
    // Activity alone keeps it alive.
    assert!(matches!(
        ctrl.heartbeat(&sim, 1).unwrap(),
        Heartbeat::Alive { .. }
    ));
    sim.advance(Duration::from_secs(10));
    assert_eq!(
        ctrl.heartbeat(&sim, 1).unwrap(),
        Heartbeat::Lockup(ShutdownReason::NoHeartbeat)
    );
    assert_eq!(
        ctrl.state(),
        State::Offline {
            reason: ShutdownReason::NoHeartbeat
        }
    );
    sim.with_device(|m, _| {
        // FW_TRIAGE was enabled, so the reason is in the register.
        assert_eq!(m.shutdown(), (true, ShutdownReason::NoHeartbeat.code()));
    });
}

#[test]
fn manual_recovery_reports_a_panic_without_acting() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        smartpqi::Config {
            recovery: Recovery::Manual,
            ..config()
        },
    );
    let _up = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, cx| m.inject(cx, Inject::Panic { code: 1 }));
    assert_eq!(
        ctrl.heartbeat(&sim, 0).unwrap(),
        Heartbeat::Lockup(ShutdownReason::FirmwareKernelNotUp)
    );
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| assert!(!m.shutdown().0));
}

#[test]
fn intx_mode() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        smartpqi::Config {
            irq: IrqMode::Intx,
            ..config()
        },
    );
    let _up = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| assert!(m.intx()));
    let h = ctrl.irq_handle();
    assert!(!h.take_irq().valid);
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::Event {
                event_type: PQI_EVENT_TYPE_HOTPLUG,
                event_id: 1,
            },
        );
    });
    assert!(h.take_irq().valid);
    sim.run(ctrl.enable_msix(&sim)).unwrap();
    sim.with_device(|m, _| assert!(!m.intx()));
}

#[test]
fn shutdown_flushes_and_resets() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl);
    sim.run(ctrl.shutdown(&sim, &up.errs, &mut up.buf, smartpqi::FlushEvent::Shutdown))
        .unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    sim.with_device(|m, _| {
        assert_eq!(m.flushes(), [1]);
        assert_eq!(m.resets().1, 1);
        assert_eq!(m.queues(), (vec![], vec![]));
    });
}

#[test]
fn revert_and_bring_up_again() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let _ = bring_up(&sim, &mut ctrl);
    sim.run(ctrl.revert_to_sis(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    sim.with_device(|m, _| assert!(!m.pqi_mode()));
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    assert_eq!(devs.len(), 3);
}

#[test]
fn device_gone_at_attach() {
    let sim = sim::Sim::new(
        smartpqi_model::PqiModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim.with_device(|m, _| m.vanish());
    let mem = sim.alloc(smartpqi::ctrl::CONTROLLER_MEMORY, 4096);
    let r = smartpqi::Controller::new(sim.mmio(), mem, config());
    assert!(matches!(r, Err(Error::Gone)));
}
