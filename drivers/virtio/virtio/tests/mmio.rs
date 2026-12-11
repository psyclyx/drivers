//! The virtio-mmio transport against the model's register block, versions
//! 1 (legacy: `GuestPageSize` + `QueuePFN`) and 2 (three addresses +
//! `QueueReady`): identification, `Config::for_mmio`, bring-up, a blk
//! roundtrip, the register-write order, rejection of bad blocks, a vanished
//! device, configuration generation.

mod common;

use common::{bring_up, go_live, pattern};
use hw::{ArrayMmio, DmaBuffer, Segment};
use proptest::prelude::*;
use sim::trace::{count_writes, find_write, writes};
use sim::{Sim, SimDma, SimMmio};
use virtio::blk::{self, BlkDevice, ReqBuf, Request, Transfer};
use virtio::ctrl::{Config, Controller};
use virtio::error::{Invalid, Unsupported};
use virtio::features::Features;
use virtio::mmio::{GUEST_PAGE_SIZE, MAGIC, MmioInfo, MmioTransport, VRING_ALIGN, regs};
use virtio::pci::Isr;
use virtio::ring::layout::{MODERN_ALIGN, SplitLayout};
use virtio::ring::split::SplitQueue;
use virtio::ring::{QueueOptions, Virtqueue};
use virtio::{DeviceType, Error, Kind, PciId, Transport};
use virtio_model::{Backend, Fault, ModelConfig, QEMU_VENDOR_ID, VirtioModel};

type S = Sim<VirtioModel>;
type M = SimMmio<VirtioModel>;
type Dma = SimDma<VirtioModel>;
type MX = MmioTransport<M>;
type MCtrl = Controller<MX>;
type Q = SplitQueue<Dma, M, u32, 256>;

const RING: u16 = 64;

/// A model behind a virtio-mmio block of `version` and a controller over
/// it with `RING_PACKED` refused.
fn mmio_world(cfg: ModelConfig) -> (S, MCtrl) {
    let sim = Sim::new(VirtioModel::new(cfg), sim::DMA_BASE);
    let xport = MmioTransport::attach(sim.mmio()).expect("probe");
    let info = sim.with_device(|m, _| m.mmio_info());
    assert_eq!(*xport.info(), info);
    let mut config = Config::for_mmio(xport.info()).expect("config");
    config.transport_features = config.transport_features.without(Features::RING_PACKED);
    let ctrl = Controller::new(xport, config).expect("controller attaches");
    (sim, ctrl)
}

/// A split queue for `index` laid out for the transport's version.
fn queue(sim: &S, ctrl: &MCtrl, index: u16) -> Q {
    let align = if ctrl.transport().version() == 1 {
        VRING_ALIGN
    } else {
        MODERN_ALIGN
    };
    let buf = sim.alloc(SplitLayout::size(RING, align), 4096);
    SplitQueue::new(
        RING,
        buf,
        align,
        ctrl.notifier(index).expect("notifier"),
        QueueOptions::from_features(ctrl.features()),
    )
    .expect("split queue")
}

/// virtio-blk over mmio, live with one request queue.
struct MmioBlk {
    sim: S,
    ctrl: MCtrl,
    dev: BlkDevice,
    vq: Q,
    hdrs: Dma,
    next: u32,
}

impl MmioBlk {
    fn new(version: u32) -> Self {
        let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(version));
        bring_up(&sim, &mut ctrl, Backend::Blk);
        let vq = queue(&sim, &ctrl, 0);
        ctrl.setup_queue(0, vq.size(), &vq.addrs())
            .expect("setup queue");
        let dev = BlkDevice::identify(&ctrl, RING).expect("blk probe");
        go_live(&sim, &mut ctrl, &[0]);
        let hdrs = sim.alloc(4096, 64);
        Self {
            sim,
            ctrl,
            dev,
            vq,
            hdrs,
            next: 1,
        }
    }

    fn exec(&mut self, req: Request, data: &[Segment]) -> Result<u32, Error> {
        let token = self.next;
        self.next += 1;
        let t = *self.ctrl.timeouts();
        let area = ReqBuf { offset: 0 };
        self.sim.run(blk::exec(
            &self.sim,
            &mut self.vq,
            &Transfer::new(req, data),
            &area,
            &mut self.hdrs,
            token,
            &t,
        ))
    }

    fn write(&mut self, sector: u64, bytes: &[u8]) -> Result<u32, Error> {
        let mut buf = self.sim.alloc(bytes.len(), 512);
        buf.write_bytes(0, bytes);
        self.exec(
            Request::Out { sector },
            &[Segment::new(buf.bus_addr(), bytes.len() as u32)],
        )
    }

    fn read(&mut self, sector: u64, len: usize) -> Result<Vec<u8>, Error> {
        let buf = self.sim.alloc(len, 512);
        self.exec(
            Request::In { sector },
            &[Segment::new(buf.bus_addr(), len as u32)],
        )?;
        let mut v = vec![0u8; len];
        buf.read_bytes(0, &mut v);
        Ok(v)
    }
}

#[test]
fn probe_identifies_and_config_for_mmio_maps_to_the_modern_pci_row() {
    for version in [1, 2] {
        let (_sim, ctrl) = mmio_world(ModelConfig::blk().mmio(version));
        let x = ctrl.transport();
        assert_eq!(
            *x.info(),
            MmioInfo {
                magic: MAGIC,
                version,
                device_id: 2,
                vendor_id: QEMU_VENDOR_ID,
            }
        );
        assert_eq!(x.version(), version);
        assert_eq!(x.kind(), Kind::Mmio { version });
        assert_eq!(x.info().device_type(), DeviceType::Block);
        assert_eq!(x.shm_region(0), None, "no shared memory regions");
        let c = ctrl.config();
        assert_eq!(c.pci_id, PciId::new(0x1af4, 0x1042));
        assert_eq!(c.device_type(), DeviceType::Block);
        assert_eq!(c.revision, version as u8);
        assert!(!c.identity.transitional);
    }
    let (_sim, ctrl) = mmio_world(ModelConfig::gpu().mmio(2));
    assert_eq!(ctrl.config().device_type(), DeviceType::Gpu);
    assert_eq!(ctrl.config().pci_id, PciId::new(0x1af4, 0x1050));
}

#[test]
fn bad_blocks_are_rejected() {
    let regs_ = ArrayMmio::<64>::new();
    let probe = |r: &ArrayMmio<64>| MmioTransport::attach(r).map(|_| ());
    // Empty slot of QEMU's virt machine: magic and version, device id 0.
    regs_.set_word(0x000, MAGIC);
    regs_.set_word(0x004, 2);
    assert_eq!(probe(&regs_), Err(Error::Invalid(Invalid::MmioPlaceholder)));
    regs_.set_word(0x008, 1);
    assert_eq!(probe(&regs_), Ok(()));
    regs_.set_word(0x000, 0x1234_5678);
    assert_eq!(
        probe(&regs_),
        Err(Error::Invalid(Invalid::MmioMagic(0x1234_5678)))
    );
    regs_.set_word(0x000, MAGIC);
    for v in [0, 4] {
        regs_.set_word(0x004, v);
        assert_eq!(
            probe(&regs_),
            Err(Error::Unsupported(Unsupported::MmioVersion(v)))
        );
    }
    regs_.set_word(0x004, 3);
    assert_eq!(probe(&regs_), Ok(()));
    regs_.set_word(0x000, u32::MAX);
    assert_eq!(probe(&regs_), Err(Error::Gone));
    // Probe writes nothing.
    let sim = Sim::new(VirtioModel::new(ModelConfig::blk().mmio(1)), sim::DMA_BASE);
    sim.clear_trace();
    MmioTransport::attach(sim.mmio()).unwrap();
    assert!(
        sim.trace()
            .iter()
            .all(|a| matches!(a, sim::Access::Read { .. })),
        "probe only reads"
    );
    assert!(
        Config::for_mmio(&MmioInfo {
            magic: MAGIC,
            version: 2,
            device_id: 0,
            vendor_id: 0
        })
        .is_err()
    );
}

#[test]
fn blk_roundtrip_on_both_versions() {
    for version in [1, 2] {
        let mut w = MmioBlk::new(version);
        assert_eq!(w.dev.limits().capacity, (32 << 20) >> 9);
        let legacy = !w.ctrl.features().contains(Features::VERSION_1);
        assert_eq!(legacy, version == 1, "v1 offers only the low 32 bits");
        let data = pattern(version, 8192);
        w.write(16, &data).unwrap();
        assert_eq!(w.read(16, 8192).unwrap(), data);
        assert_eq!(w.exec(Request::Flush, &[]), Ok(1));
        w.sim.with_device(|m, _| {
            assert_eq!(m.store()[16 * 512..16 * 512 + 8192], data[..]);
            assert_eq!(m.mmio_bad_width(), 0, "every register access is 32 bits");
            assert_eq!(m.queue(0).completed, 3);
        });
        // The interrupt status is read and acknowledged.
        let isr = w.ctrl.irq_handle().take_irq().0;
        assert!(isr.is_set(Isr::QUEUE));
        assert!(
            !w.ctrl.irq_handle().take_irq().0.is_set(Isr::QUEUE),
            "acknowledged"
        );
    }
}

#[test]
fn version_2_register_order() {
    let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(2));
    sim.clear_trace();
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let vq = queue(&sim, &ctrl, 0);
    ctrl.setup_queue(0, vq.size(), &vq.addrs()).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let t = sim.trace();
    let status: Vec<u64> = writes(&t, regs::VIRTIO_MMIO_STATUS.offset)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert_eq!(status, vec![0, 1, 3, 0xb, 0xf]);
    // Driver features: high half then low half.
    let sel = writes(&t, regs::VIRTIO_MMIO_DRIVER_FEATURES_SEL.offset);
    assert_eq!(sel.iter().map(|(_, v)| *v).collect::<Vec<_>>(), vec![1, 0]);
    let hi = writes(&t, regs::VIRTIO_MMIO_DRIVER_FEATURES.offset)[0].1;
    assert_eq!(hi & 1, 1, "VERSION_1 is bit 32");
    let a = vq.addrs();
    let num = find_write(&t, regs::VIRTIO_MMIO_QUEUE_NUM.offset, |v| {
        v == u64::from(RING)
    })
    .unwrap();
    let desc = find_write(&t, regs::VIRTIO_MMIO_QUEUE_DESC_LOW.offset, |v| {
        v == a.desc.0 & 0xffff_ffff
    })
    .unwrap();
    let avail = find_write(&t, regs::VIRTIO_MMIO_QUEUE_AVAIL_LOW.offset, |v| {
        v == a.driver.0 & 0xffff_ffff
    })
    .unwrap();
    let used = find_write(&t, regs::VIRTIO_MMIO_QUEUE_USED_LOW.offset, |v| {
        v == a.device.0 & 0xffff_ffff
    })
    .unwrap();
    let ready = find_write(&t, regs::VIRTIO_MMIO_QUEUE_READY.offset, |v| v == 1).unwrap();
    let ok = find_write(&t, regs::VIRTIO_MMIO_STATUS.offset, |v| v == 0xf).unwrap();
    let fok = find_write(&t, regs::VIRTIO_MMIO_STATUS.offset, |v| v == 0xb).unwrap();
    assert!(fok < num && num < desc && desc < avail && avail < used && used < ready && ready < ok);
    assert_eq!(count_writes(&t, regs::VIRTIO_MMIO_QUEUE_PFN.offset), 0);
    assert_eq!(
        count_writes(&t, regs::VIRTIO_MMIO_GUEST_PAGE_SIZE.offset),
        0
    );
    sim.with_device(|m, _| {
        let q = m.queue(0);
        assert!(q.enabled);
        assert_eq!(
            (q.desc, q.driver, q.device),
            (a.desc.0, a.driver.0, a.device.0)
        );
    });
}

#[test]
fn version_1_programs_a_page_frame() {
    let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(1));
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let vq = queue(&sim, &ctrl, 0);
    sim.clear_trace();
    ctrl.setup_queue(0, vq.size(), &vq.addrs()).unwrap();
    go_live(&sim, &mut ctrl, &[0]);
    let t = sim.trace();
    let a = vq.addrs();
    let gps = find_write(&t, regs::VIRTIO_MMIO_GUEST_PAGE_SIZE.offset, |v| {
        v == u64::from(GUEST_PAGE_SIZE)
    })
    .unwrap();
    let num = find_write(&t, regs::VIRTIO_MMIO_QUEUE_NUM.offset, |v| {
        v == u64::from(RING)
    })
    .unwrap();
    let align = find_write(&t, regs::VIRTIO_MMIO_QUEUE_ALIGN.offset, |v| {
        v == VRING_ALIGN as u64
    })
    .unwrap();
    let pfn = find_write(&t, regs::VIRTIO_MMIO_QUEUE_PFN.offset, |v| {
        v == a.desc.0 >> 12
    })
    .unwrap();
    assert!(gps < num && num < align && align < pfn);
    assert_eq!(count_writes(&t, regs::VIRTIO_MMIO_QUEUE_READY.offset), 0);
    assert_eq!(count_writes(&t, regs::VIRTIO_MMIO_QUEUE_DESC_LOW.offset), 0);
    sim.with_device(|m, _| {
        let q = m.queue(0);
        assert!(q.enabled);
        assert_eq!(
            (q.desc, q.driver, q.device),
            (a.desc.0, a.driver.0, a.device.0)
        );
    });
    // A queue not in the vring_init layout is refused on version 1.
    let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(1));
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let buf = sim.alloc(SplitLayout::size(RING, MODERN_ALIGN), 4096);
    let vq = SplitQueue::<Dma, M, u32, 256>::new(
        RING,
        buf,
        MODERN_ALIGN,
        ctrl.notifier(0).unwrap(),
        QueueOptions::from_features(ctrl.features()),
    )
    .unwrap();
    assert_eq!(
        ctrl.setup_queue(0, vq.size(), &vq.addrs()),
        Err(Error::Invalid(Invalid::LegacyLayout))
    );
    // Deactivation writes PFN 0.
    let vq = queue(&sim, &ctrl, 0);
    ctrl.setup_queue(0, vq.size(), &vq.addrs()).unwrap();
    assert!(ctrl.transport().queue_enabled(0));
    sim.clear_trace();
    ctrl.transport().deactivate_queue(0);
    assert_eq!(
        writes(&sim.trace(), regs::VIRTIO_MMIO_QUEUE_PFN.offset),
        vec![(sim::Width::W32, 0)]
    );
    assert!(!ctrl.transport().queue_enabled(0));
}

#[test]
fn vanished_device_is_controller_gone() {
    for version in [1, 2] {
        let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(version));
        sim.with_device(|m, _| m.vanish());
        assert!(ctrl.transport().is_gone());
        assert_eq!(sim.run(ctrl.reset(&sim)), Err(Error::Gone));
        assert_eq!(
            MmioTransport::attach(sim.mmio()).map(|_| ()),
            Err(Error::Gone)
        );
    }
}

#[test]
fn config_generation_retries_and_gives_up() {
    // Version 2: a short storm is retried through, a long one is reported.
    let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(2));
    bring_up(&sim, &mut ctrl, Backend::Blk);
    let g0 = ctrl.transport().config_generation();
    sim.with_device(|m, _| m.inject(Fault::ConfigChangeStorm(3)));
    assert!(BlkDevice::identify(&ctrl, RING).is_ok());
    assert_ne!(ctrl.transport().config_generation(), g0);
    sim.with_device(|m, _| m.inject(Fault::ConfigChangeStorm(1000)));
    assert_eq!(
        BlkDevice::identify(&ctrl, RING).map(|_| ()),
        Err(Error::Device(virtio::error::Fault::ConfigUnstable))
    );
    // Version 1 has no generation register: always 0, never retried.
    let (sim, mut ctrl) = mmio_world(ModelConfig::blk().mmio(1));
    bring_up(&sim, &mut ctrl, Backend::Blk);
    sim.with_device(|m, _| m.inject(Fault::ConfigChangeStorm(1000)));
    sim.clear_trace();
    assert_eq!(ctrl.transport().config_generation(), 0);
    assert!(BlkDevice::identify(&ctrl, RING).is_ok());
    assert!(
        sim.trace().iter().all(|a| !matches!(
            a,
            sim::Access::Read { offset, .. } if *offset == regs::VIRTIO_MMIO_CONFIG_GENERATION.offset
        )),
        "version 1 never reads ConfigGeneration"
    );
    // Byte-wise configuration reads on version 1 still decode the capacity.
    assert_eq!(
        ctrl.read_config(|x| x.config_read32(0)).unwrap(),
        (32 << 20) >> 9
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(12))]

    /// Random writes and reads over either version against a shadow disk.
    #[test]
    fn random_io_over_mmio(v2: bool, ops in prop::collection::vec((any::<bool>(), 0u64..64, 1usize..=8, any::<u32>()), 1..10)) {
        let mut w = MmioBlk::new(if v2 { 2 } else { 1 });
        let mut shadow = vec![0u8; 72 * 512];
        for (write, sector, n, seed) in ops {
            let (s, len) = (sector as usize * 512, n * 512);
            if write {
                let data = pattern(seed, len);
                w.write(sector, &data).unwrap();
                shadow[s..s + len].copy_from_slice(&data);
            } else {
                let back = w.read(sector, len).unwrap();
                prop_assert_eq!(&back[..], &shadow[s..s + len]);
            }
        }
        let bad = w.sim.with_device(|m, _| m.mmio_bad_width());
        prop_assert_eq!(bad, 0);
    }
}
