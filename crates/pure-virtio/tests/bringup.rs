//! Bring-up against the model: both transports, the status handshake,
//! feature negotiation and its failures, queue setup, MSI-X vectors,
//! configuration changes, queue reset, the access trace.

mod common;

use common::*;
use pure_hw::DmaBuffer;
use pure_sim::{Access, Width};
use pure_virtio::blk::BlkFeatures;
use pure_virtio::ctrl::{Config, State};
use pure_virtio::error::{Invalid, Unsupported};
use pure_virtio::features::Features;
use pure_virtio::net::{self, NetDevice, NetFeatures};
use pure_virtio::pci::modern::regs;
use pure_virtio::pci::{DeviceStatus, Isr, MSI_NO_VECTOR};
use pure_virtio::quirks::{DeviceType, Quirks};
use pure_virtio::ring::Virtqueue;
use pure_virtio::{Error, Kind, PciId, Transport};
use pure_virtio_model::{Backend, Fault, ModelConfig};

#[test]
fn attach_reads_only() {
    let (sim, ctrl) = world(ModelConfig::blk());
    assert_eq!(ctrl.state(), State::New);
    assert_eq!(ctrl.kind(), Kind::Modern);
    assert_eq!(ctrl.config().device_type(), DeviceType::Block);
    assert!(!ctrl.config().identity.transitional);
    assert_eq!(ctrl.num_queues(), Some(2));
    assert!(
        ctrl.device_features()
            .contains(Features::VERSION_1 | Features::RING_PACKED)
    );
    let writes = sim
        .trace()
        .iter()
        .filter(|a| matches!(a, Access::Write { .. }))
        .count();
    // Only the two feature-select writes, which are how features are read.
    assert_eq!(writes, 2, "{:?}", sim.trace());
    assert!(sim.trace().iter().all(
        |a| !matches!(a, Access::Write { offset, .. } if *offset == regs::DEVICE_STATUS.offset)
    ));
    assert_eq!(sim.with_device(|m, _| m.status()).0, 0);
}

#[test]
fn handshake_follows_virtio_dev_probe() {
    let (sim, mut ctrl) = world_packed(ModelConfig::blk());
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Reset);
    assert_eq!(
        sim.with_device(|m, _| m.status()),
        DeviceStatus(1),
        "ACKNOWLEDGE"
    );
    let f = ctrl
        .negotiate(pure_virtio::blk::wanted(Kind::Modern))
        .unwrap();
    assert_eq!(ctrl.state(), State::Driver);
    assert_eq!(
        sim.with_device(|m, _| m.status()).0,
        3,
        "ACKNOWLEDGE | DRIVER"
    );
    assert!(f.contains(
        Features::VERSION_1
            | Features::RING_INDIRECT_DESC
            | Features::RING_EVENT_IDX
            | Features::RING_PACKED
    ));
    assert!(f.contains(BlkFeatures::FLUSH.into()) && f.contains(BlkFeatures::MQ.into()));
    assert!(
        !f.contains(Features::ANY_LAYOUT),
        "legacy-only bit not kept on modern"
    );
    assert_eq!(sim.with_device(|m, _| m.driver_features()), f);
    ctrl.features_ok().unwrap();
    assert_eq!(ctrl.state(), State::FeaturesOk);
    assert_eq!(sim.with_device(|m, _| m.status()).0, 0b1011);
    // Out of order calls are refused.
    assert!(matches!(
        ctrl.negotiate(Features::NONE),
        Err(Error::Invalid(Invalid::Lifecycle {
            state: State::FeaturesOk
        }))
    ));
    assert!(matches!(ctrl.driver_ok(), Ok(())));
    assert_eq!(ctrl.state(), State::Live);
    assert!(
        sim.with_device(|m, _| m.status())
            .is_set(DeviceStatus::DRIVER_OK)
    );
    assert!(!ctrl.needs_reset());
    // The status write sequence Linux emits: 0, 1, 3, 0xb, 0xf.
    let status_writes: Vec<u64> = sim
        .trace()
        .iter()
        .filter_map(|a| match a {
            Access::Write {
                offset,
                width: Width::W8,
                value,
            } if *offset == regs::DEVICE_STATUS.offset => Some(*value),
            _ => None,
        })
        .collect();
    assert_eq!(status_writes, [0, 1, 3, 0xb, 0xf]);
}

#[test]
fn transport_feature_policy() {
    // A caller with split queues refuses RING_PACKED.
    let (sim, mut ctrl) = world(ModelConfig::blk());
    let f = bring_up(&sim, &mut ctrl, Backend::Blk);
    assert!(
        !f.contains(Features::RING_PACKED),
        "world() refuses RING_PACKED for split queues"
    );
    assert!(f.contains(Features::VERSION_1));
    let (sim, mut ctrl) = world_packed(ModelConfig::blk());
    assert!(bring_up(&sim, &mut ctrl, Backend::Blk).contains(Features::RING_PACKED));
    // A device without VERSION_1 on the modern transport is refused.
    let mut cfg = ModelConfig::blk();
    cfg.device_features = cfg.device_features.without(Features::VERSION_1);
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(
        ctrl.negotiate(Features::NONE),
        Err(Error::Unsupported(Unsupported::NoVersion1))
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert!(
        sim.with_device(|m, _| m.status())
            .is_set(DeviceStatus::FAILED)
    );
    // ACCESS_PLATFORM required by the platform but not offered.
    let pci = pure_virtio_model::PciConfigModel::new(&ModelConfig::blk());
    let mut c = Config::for_pci_config(&pci).unwrap();
    c.quirks = Quirks::ACCESS_PLATFORM_REQUIRED;
    let (sim, mut ctrl) = world_with(ModelConfig::blk(), &c);
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(Features::NONE).unwrap();
    assert_eq!(
        ctrl.features_ok(),
        Err(Error::Unsupported(Unsupported::NoAccessPlatform))
    );
    assert_eq!(ctrl.state(), State::Failed);
    // Offered: accepted.
    let mut cfg = ModelConfig::blk();
    cfg.device_features |= Features::ACCESS_PLATFORM;
    let (sim, mut ctrl) = world_with(cfg, &c);
    let f = bring_up(&sim, &mut ctrl, Backend::Blk);
    assert!(f.contains(Features::ACCESS_PLATFORM));
}

#[test]
fn features_rejected_by_device() {
    let (sim, mut ctrl) = world(ModelConfig::blk());
    sim.with_device(|m, _| m.inject(Fault::RejectFeaturesOk));
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(pure_virtio::blk::wanted(Kind::Modern))
        .unwrap();
    let r = ctrl.features_ok();
    assert!(
        matches!(r, Err(Error::FeaturesRejected { status }) if !status.is_set(DeviceStatus::FEATURES_OK)),
        "{r:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert!(
        sim.with_device(|m, _| m.status())
            .is_set(DeviceStatus::FAILED)
    );
    assert_eq!(sim.logs().len(), 0);
}

#[test]
fn refine_features_must_shrink() {
    let (sim, mut ctrl) = world(ModelConfig::net());
    sim.run(ctrl.reset(&sim)).unwrap();
    let f = ctrl.negotiate(net::wanted(Kind::Modern)).unwrap();
    assert!(ctrl.refine_features(f | Features::bit(50)).is_err());
    ctrl.refine_features(f.without(NetFeatures::MQ.into()))
        .unwrap();
    assert!(!ctrl.features().contains(NetFeatures::MQ.into()));
    assert_eq!(sim.with_device(|m, _| m.driver_features()), ctrl.features());
}

#[test]
fn net_validate_drops_small_mtu_and_refuses_ctrl_features_without_cvq() {
    let mut cfg = ModelConfig::net();
    cfg.mtu = 60;
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(net::wanted(Kind::Modern)).unwrap();
    assert!(ctrl.features().contains(NetFeatures::MTU.into()));
    net::validate(&mut ctrl).unwrap();
    assert!(
        !ctrl.features().contains(NetFeatures::MTU.into()),
        "MTU < 68 drops the feature"
    );
    ctrl.features_ok().unwrap();
    let dev = NetDevice::probe(&ctrl).unwrap();
    assert_eq!(dev.mtu(), 1500);
    // CTRL_RX without CTRL_VQ.
    let mut cfg = ModelConfig::net();
    cfg.device_features = cfg.device_features.without(NetFeatures::CTRL_VQ.into());
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.reset(&sim)).unwrap();
    ctrl.negotiate(net::wanted(Kind::Modern)).unwrap();
    assert!(matches!(
        net::validate(&mut ctrl),
        Err(Error::Invalid(Invalid::FeatureDependency {
            feature: 18,
            needs: 17
        }))
    ));
}

#[test]
fn queue_setup_rules() {
    let (sim, mut ctrl) = world(ModelConfig::blk());
    let vq = {
        // Before features_ok: refused.
        sim.run(ctrl.reset(&sim)).unwrap();
        ctrl.negotiate(pure_virtio::blk::wanted(Kind::Modern))
            .unwrap();
        let vq = split_queue(&sim, &ctrl, 0, 64);
        assert!(matches!(
            setup(&mut ctrl, &vq),
            Err(Error::Invalid(Invalid::Lifecycle { .. }))
        ));
        ctrl.features_ok().unwrap();
        vq
    };
    assert_eq!(ctrl.queue_max_size(0), 256);
    assert_eq!(ctrl.queue_max_size(5), 0);
    assert!(matches!(
        ctrl.setup_queue(7, 64, &vq.addrs()),
        Err(Error::Invalid(Invalid::QueueIndex(7)))
    ));
    assert!(matches!(
        ctrl.setup_queue(0, 512, &vq.addrs()),
        Err(Error::Invalid(Invalid::QueueSize(512)))
    ));
    assert!(matches!(
        ctrl.setup_queue(0, 48, &vq.addrs()),
        Err(Error::Invalid(Invalid::QueueSize(48)))
    ));
    setup(&mut ctrl, &vq).unwrap();
    let q = sim.with_device(|m, _| m.queue(0));
    assert_eq!(q.size, 64);
    assert_eq!(
        (q.desc, q.driver, q.device),
        (vq.addrs().desc.0, vq.addrs().driver.0, vq.addrs().device.0)
    );
    assert!(!q.enabled);
    ctrl.enable_queue(0);
    assert!(sim.with_device(|m, _| m.queue(0)).enabled);
    // Already enabled: unavailable.
    assert_eq!(
        setup(&mut ctrl, &vq),
        Err(Error::QueueUnavailable { index: 0 })
    );
    // Vectors.
    ctrl.set_queue_vector(0, Some(3)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.queue(0)).vector, 3);
    ctrl.set_config_vector(Some(0)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.config_vector()), 0);
    ctrl.set_queue_vector(0, None).unwrap();
    assert_eq!(sim.with_device(|m, _| m.queue(0)).vector, MSI_NO_VECTOR);
    sim.with_device(|m, _| m.inject(Fault::RejectQueueVector));
    assert_eq!(
        ctrl.set_queue_vector(0, Some(1)),
        Err(Error::VectorRejected { index: Some(0) })
    );
    sim.with_device(|m, _| m.inject(Fault::RejectConfigVector));
    assert_eq!(
        ctrl.set_config_vector(Some(1)),
        Err(Error::VectorRejected { index: None })
    );
    assert!(
        ctrl.set_config_vector(None).is_ok(),
        "NO_VECTOR is always accepted"
    );
}

#[test]
fn msix_vectors_and_isr() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    // INTx path: ISR QUEUE bit on completion.
    w.exec(pure_virtio::blk::Request::Flush, &[]).unwrap();
    let isr = w.ctrl.isr();
    assert!(isr.is_set(Isr::QUEUE));
    assert_eq!(w.ctrl.isr(), Isr(0), "read-to-clear");
    assert!(w.ctrl.set_queue_vector(0, Some(2)).is_ok());
    w.ctrl.set_config_vector(Some(0)).unwrap();
    w.exec(pure_virtio::blk::Request::Flush, &[]).unwrap();
    assert_eq!(w.sim.with_device(|m, _| m.asserted_vectors()), [2]);
    assert_eq!(w.ctrl.isr(), Isr(0), "MSI-X: ISR stays clear");
    w.sim.with_device(|m, _| m.clear_vectors());
    // A configuration change lands on vector 0 and bumps the generation.
    let g = w.ctrl.config_generation();
    w.sim.with_device(|m, _| m.resize(4096));
    assert_eq!(w.sim.with_device(|m, _| m.asserted_vectors()), [0]);
    assert_ne!(w.ctrl.config_generation(), g);
    assert_eq!(w.dev.update_capacity(&w.ctrl).unwrap(), 4096);
    assert_eq!(w.dev.limits().capacity, 4096);
    assert!(w.sim.irq_asserted());
}

#[test]
fn config_change_storm_is_bounded() {
    let w = BlkWorld::new(ModelConfig::blk(), 64);
    w.sim
        .with_device(|m, _| m.inject(Fault::ConfigChangeStorm(1000)));
    let r = w.ctrl.read_config(|x| x.config_read64(0));
    assert_eq!(r, Err(Error::ConfigUnstable));
    // Once the storm passes, reads succeed again.
    w.sim.with_device(|m, _| m.clear_faults());
    assert!(w.ctrl.read_config(|x| x.config_read64(0)).is_ok());
}

#[test]
fn reset_after_live_and_queue_reset() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    w.exec(pure_virtio::blk::Request::Flush, &[]).unwrap();
    // Queue reset: RING_RESET negotiated.
    assert!(w.ctrl.features().contains(Features::RING_RESET));
    w.sim.run(w.ctrl.reset_queue(&w.sim, 0)).unwrap();
    assert!(!w.sim.with_device(|m, _| m.queue(0)).enabled);
    w.vq.reset();
    setup(&mut w.ctrl, &w.vq).unwrap();
    w.ctrl.enable_queue(0);
    w.exec(pure_virtio::blk::Request::Flush, &[]).unwrap();
    // Full reset: status 0, device forgets everything, ACKNOWLEDGE again.
    w.sim.run(w.ctrl.reset(&w.sim)).unwrap();
    assert_eq!(w.ctrl.state(), State::Reset);
    assert_eq!(w.sim.with_device(|m, _| m.status()).0, 1);
    assert_eq!(w.sim.with_device(|m, _| m.queue(0)).size, 256);
    assert_eq!(w.ctrl.features(), Features::NONE);
    // A device without RING_RESET: unsupported.
    let mut cfg = ModelConfig::blk();
    cfg.device_features = cfg.device_features.without(Features::RING_RESET);
    let mut w = BlkWorld::new(cfg, 64);
    assert_eq!(
        w.sim.run(w.ctrl.reset_queue(&w.sim, 0)),
        Err(Error::Unsupported(Unsupported::QueueReset))
    );
}

#[test]
fn legacy_transport_bringup_and_io() {
    let (sim, mut ctrl) = legacy_world(ModelConfig::blk().legacy());
    assert_eq!(ctrl.kind(), Kind::Legacy);
    assert_eq!(ctrl.num_queues(), None);
    assert!(ctrl.config().identity.transitional);
    assert_eq!(ctrl.config().pci_id, PciId::new(0x1af4, 0x1001));
    let f = bring_up(&sim, &mut ctrl, Backend::Blk);
    assert!(!f.contains(Features::VERSION_1), "legacy: 32 bits only");
    assert!(f.contains(Features::RING_INDIRECT_DESC | Features::RING_EVENT_IDX));
    assert_eq!(f.0 >> 32, 0);
    assert_eq!(
        ctrl.state(),
        State::FeaturesOk,
        "FEATURES_OK skipped, state still advances"
    );
    assert_eq!(
        sim.with_device(|m, _| m.status()).0,
        3,
        "no FEATURES_OK bit written on legacy"
    );
    let mut vq = legacy_queue(&sim, &ctrl, 0);
    assert_eq!(vq.size(), 256);
    setup(&mut ctrl, &vq).unwrap();
    let q = sim.with_device(|m, _| m.queue(0));
    assert_eq!(q.desc, vq.addrs().desc.0);
    assert!(q.enabled, "the PFN write enables");
    assert_eq!(q.driver, vq.addrs().driver.0);
    assert_eq!(q.device, vq.addrs().device.0);
    let dev = pure_virtio::blk::BlkDevice::probe(&ctrl, 256).unwrap();
    assert_eq!(dev.limits().capacity, (32 << 20) >> 9);
    go_live(&mut ctrl, &[0]);
    // A request through the legacy notify register.
    let mut hdrs = sim.alloc(64, 64);
    let area = pure_virtio::blk::ReqBuf { offset: 0 };
    let mut buf = sim.alloc(1024, 512);
    buf.write_bytes(0, &pattern(9, 1024));
    let seg = pure_hw::Segment::new(buf.bus_addr(), 1024);
    let t = *ctrl.timeouts();
    let segs = [seg];
    let xfer = pure_virtio::blk::Transfer::new(pure_virtio::blk::Request::Out { sector: 4 }, &segs);
    sim.run(pure_virtio::blk::exec(
        &sim, &mut vq, &xfer, &area, &mut hdrs, 1u32, &t,
    ))
    .unwrap();
    assert_eq!(
        &sim.with_device(|m, _| m.store()[2048..3072].to_vec()),
        &pattern(9, 1024)
    );
    assert_eq!(
        count_writes(
            &sim.trace(),
            pure_virtio::pci::legacy::regs::QUEUE_NOTIFY.offset
        ),
        1
    );
    // Legacy configuration space lives at 20 (MSI-X off) or 24.
    let legacy = ctrl.transport();
    assert!(legacy.msix_enabled());
    assert_eq!(legacy.config_read64(0), (32 << 20) >> 9);
    ctrl.deactivate_queue(0);
    assert!(!sim.with_device(|m, _| m.queue(0)).enabled);
    sim.run(ctrl.reset(&sim)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.status()).0, 1);
}

#[test]
fn legacy_queue_layout_is_enforced() {
    let (sim, mut ctrl) = legacy_world(ModelConfig::blk().legacy());
    bring_up(&sim, &mut ctrl, Backend::Blk);
    // Modern-aligned ring on a legacy device: wrong layout.
    let buf = sim.alloc(pure_virtio::ring::layout::SplitLayout::size(256, 64), 4096);
    let vq: LSplitQ = pure_virtio::ring::split::SplitQueue::new(
        256,
        buf,
        64,
        ctrl.notifier(0).unwrap(),
        pure_virtio::ring::QueueOptions::from_features(ctrl.features()),
    )
    .unwrap();
    assert_eq!(
        setup(&mut ctrl, &vq),
        Err(Error::Invalid(Invalid::LegacyLayout))
    );
    // Smaller than the device's size: refused.
    let buf = sim.alloc(
        pure_virtio::ring::layout::SplitLayout::size(128, 4096),
        4096,
    );
    let vq: LSplitQ = pure_virtio::ring::split::SplitQueue::new(
        128,
        buf,
        4096,
        ctrl.notifier(0).unwrap(),
        pure_virtio::ring::QueueOptions::from_features(ctrl.features()),
    )
    .unwrap();
    assert_eq!(
        setup(&mut ctrl, &vq),
        Err(Error::Invalid(Invalid::QueueSize(128)))
    );
}

#[test]
fn gone_device_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig::blk());
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(ctrl.reset(&sim));
    assert_eq!(r, Err(Error::ControllerGone));
    assert_eq!(ctrl.state(), State::Failed);
    // Attaching to a gone device fails at once.
    let pci = sim.with_device(|m, _| m.pci_config());
    let cfg = Config::for_pci_config(&pci).unwrap();
    let xport = pure_virtio::pci::modern::Modern::new(
        pure_hw::Window::new(sim.mmio(), 0),
        64,
        pure_hw::Window::new(sim.mmio(), 0x3000),
        0x1000,
        4,
        pure_hw::Window::new(sim.mmio(), 0x1000),
        None,
    )
    .unwrap();
    assert!(matches!(
        pure_virtio::Controller::new(xport, cfg),
        Err(Error::ControllerGone)
    ));
}

#[test]
fn reset_timeout_with_stuck_status() {
    let c = fast_config(&ModelConfig::blk());
    let (sim, mut ctrl) = world_with(ModelConfig::blk(), &c);
    bring_up(&sim, &mut ctrl, Backend::Blk);
    sim.with_device(|m, _| m.inject(Fault::StatusStuckOnReset));
    let t0 = sim.now();
    let r = sim.run(ctrl.reset(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: pure_virtio::error::Wait::StatusClear,
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now() - t0 >= fast().reset);
    assert_eq!(ctrl.state(), State::Failed);
    assert!(sim.logs().iter().any(|(_, s)| s.starts_with("virtio:")));
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.reset(&sim)).unwrap();
}

#[test]
fn needs_reset_is_visible() {
    let mut w = BlkWorld::new(ModelConfig::blk(), 64);
    w.ctrl.set_config_vector(None).ok();
    w.sim.with_device(|m, _| m.inject(Fault::NeedsReset));
    assert!(w.ctrl.needs_reset());
    assert!(w.ctrl.isr().is_set(Isr::CONFIG));
}

#[test]
fn id_table_and_config_for_pci() {
    assert!(Config::for_pci(PciId::new(0x1af4, 0x1041), 0, 1).is_ok());
    assert!(matches!(
        Config::for_pci(PciId::new(0x8086, 0x1041), 0, 1),
        Err(Error::Invalid(Invalid::UnknownDevice(_)))
    ));
    let c = Config::for_pci(PciId::new(0x1af4, 0x1000), 1, 0).unwrap();
    assert_eq!(c.device_type(), DeviceType::Net);
    assert!(c.legacy_possible() && !c.prefer_legacy());
    let c = Config::for_pci(PciId::new(0x1af4, 0x1000), 1, 1).unwrap();
    assert!(!c.legacy_possible(), "revision must be 0 for legacy");
    assert_eq!(c.timeouts, pure_virtio::Timeouts::LINUX);
    assert_eq!(kind_name(Kind::Modern), "modern");
    let (sim, _) = world(ModelConfig::blk());
    assert_eq!(
        pure_hw::Mmio::read16(&sim.mmio(), regs::NUM_QUEUES.offset),
        2
    );
    assert_eq!(
        mmio_word(&sim, regs::DEVICE_FEATURE_SELECT.offset),
        1,
        "last select written at attach"
    );
}
