//! Every transport (modern PCI, legacy PCI, virtio-mmio 1 and 2) and every
//! device class, brought up the same way, for two properties:
//!
//! * memory ordering: `probe`'s fence and sync auditors find nothing over
//!   bring-up and blk I/O on each transport;
//! * surprise removal at every register access: brought up over a register
//!   block wrapped in `probe::Faulty` with
//!   `GoneAfter { accesses: k }` for every `k` up to the access count of
//!   a clean bring-up, the driver reports `Gone`: never `Ok` with what an
//!   absent device's all-ones registers decode to, never a timeout, never
//!   a panic.

mod common;

use common::{assert_audits_clean, fast, modern_map, pattern};
use hw::error::Kind as ErrorKind;
use hw::{DmaBuffer, PciKey, Segment, Window};
use probe::fault::{Faulty, GoneAfter};
use sim::{DMA_BASE, Sim, SimMmio};
use virtio::blk::{self, BlkDevice, ReqBuf, Request, Transfer};
use virtio::ctrl::{Config, Controller};
use virtio::features::Features;
use virtio::mmio::{MmioTransport, VRING_ALIGN};
use virtio::pci::Transport;
use virtio::pci::cap::discover;
use virtio::pci::legacy::Legacy;
use virtio::pci::modern::Modern;
use virtio::ring::layout::{LEGACY_ALIGN, MODERN_ALIGN, SplitLayout};
use virtio::ring::split::SplitQueue;
use virtio::ring::{QueueOptions, Virtqueue};
use virtio::{Error, Kind};
use virtio_model::{Backend, ModelConfig, VirtioModel};

type S = Sim<VirtioModel>;
type F = Faulty<SimMmio<VirtioModel>, GoneAfter>;

const RING: u16 = 16;

/// Which register interface to put in front of the model.
#[derive(Debug, Clone, Copy)]
enum Via {
    Modern,
    Legacy,
    Mmio(u32),
}

/// `virtio_dev_probe()` and the class's probe over `ctrl`: reset,
/// negotiate, validate, `FEATURES_OK`, the class's configuration reads,
/// queue 0 set up, `DRIVER_OK`, then one more configuration read (the
/// first thing a running driver does on a config interrupt). With
/// `io`, a blk write and read-back as well.
fn bring_up<X: Transport>(
    sim: &S,
    ctrl: &mut Controller<X>,
    backend: Backend,
    io: bool,
) -> Result<(), Error> {
    sim.run(ctrl.reset(sim))?;
    let k = ctrl.kind();
    let wanted = match backend {
        Backend::Net => virtio::net::wanted(k),
        Backend::Blk => blk::wanted(k),
        Backend::Gpu => virtio::gpu::wanted(k),
        Backend::Input => virtio::input::wanted(k),
        Backend::Console => virtio::console::wanted(k),
        Backend::Scsi => virtio::scsi::wanted(k),
        Backend::Rng => virtio::rng::wanted(k),
        Backend::Balloon => virtio::balloon::wanted(k),
    };
    ctrl.negotiate(sim, wanted)?;
    if backend == Backend::Net {
        virtio::net::validate(ctrl)?;
    }
    ctrl.features_ok(sim)?;
    match backend {
        Backend::Net => drop(virtio::net::NetDevice::identify(ctrl)?),
        Backend::Blk => drop(BlkDevice::identify(ctrl, RING)?),
        Backend::Gpu => drop(virtio::gpu::GpuDevice::identify(ctrl)?),
        Backend::Input => drop(virtio::input::InputDevice::identify(ctrl)?),
        Backend::Console => drop(virtio::console::ConsoleDevice::identify(ctrl)?),
        Backend::Scsi => drop(virtio::scsi::ScsiDevice::identify(ctrl)?),
        Backend::Rng => {}
        Backend::Balloon => drop(virtio::balloon::BalloonDevice::identify(ctrl, 12)?),
    }
    let align = match k {
        Kind::Legacy => LEGACY_ALIGN,
        Kind::Mmio { version: 1 } => VRING_ALIGN,
        _ => MODERN_ALIGN,
    };
    let size = if k == Kind::Legacy {
        ctrl.queue_max_size(0)?
    } else {
        RING
    };
    let mut vq: SplitQueue<_, _, u32, 256> = SplitQueue::new(
        size,
        sim.alloc(SplitLayout::size(size, align), 4096),
        align,
        ctrl.notifier(0)?,
        QueueOptions::from_features(ctrl.features()),
    )?;
    ctrl.setup_queue(sim, 0, vq.size(), &vq.addrs())?;
    ctrl.enable_queue(0);
    ctrl.driver_ok(sim)?;
    if io && backend == Backend::Blk {
        let t = *ctrl.timeouts();
        let mut hdrs = sim.alloc(4096, 64);
        let mut data = sim.alloc(512, 512);
        data.write_bytes(0, &pattern(3, 512));
        data.sync_for_device(0, 512);
        let seg = [Segment::new(data.bus_addr(), 512)];
        for (token, req) in [
            (1, Request::Out { sector: 2 }),
            (2, Request::In { sector: 2 }),
        ] {
            let xfer = Transfer::new(req, &seg);
            let area = ReqBuf { offset: 0 };
            sim.run(blk::exec(sim, &mut vq, &xfer, &area, &mut hdrs, token, &t))
                .map_err(|e| ctrl.gone_or(e))?;
        }
    }
    ctrl.read_config(|x| x.config_read32(0))?;
    Ok(())
}

fn config_for(pci: &virtio_model::PciConfigModel) -> Config {
    let mut c = Config::for_pci(PciKey::read_from(pci)).expect("virtio id");
    c.timeouts = fast();
    c.transport_features = c.transport_features.without(Features::RING_PACKED);
    c
}

/// Bring a `backend` device up over `via` with the registers gone after
/// `k` accesses; the access count and the result.
fn run(
    cfg: &ModelConfig,
    backend: Backend,
    via: Via,
    k: u64,
    io: bool,
) -> (u64, Result<(), Error>, S, hw::RegMap) {
    let cfg = match via {
        Via::Modern => cfg.clone(),
        Via::Legacy => cfg.clone().legacy(),
        Via::Mmio(v) => cfg.clone().mmio(v),
    };
    let sim = Sim::new(VirtioModel::new(cfg.clone()), DMA_BASE);
    let f: F = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let r = match via {
        Via::Modern => {
            let pci = sim.with_device(|m, _| m.pci_config());
            let layout = discover(&pci).expect("caps").expect("modern");
            (|| {
                let x = Modern::map(&layout, |c| Window::new(&f, c.offset as usize))?;
                let mut ctrl = Controller::new(x, config_for(&pci))?;
                bring_up(&sim, &mut ctrl, backend, io)
            })()
        }
        Via::Legacy => {
            let pci = sim.with_device(|m, _| m.pci_config());
            let msix = cfg.legacy_msix;
            (|| {
                let mut ctrl = Controller::new(Legacy::new(&f, msix), config_for(&pci))?;
                bring_up(&sim, &mut ctrl, backend, io)
            })()
        }
        Via::Mmio(_) => (|| {
            let x = MmioTransport::attach(&f)?;
            let mut c = Config::for_mmio(x.info())?;
            c.timeouts = fast();
            c.transport_features = c.transport_features.without(Features::RING_PACKED);
            let mut ctrl = Controller::new(x, c)?;
            bring_up(&sim, &mut ctrl, backend, io)
        })(),
    };
    let map = match via {
        Via::Modern => modern_map(&sim),
        Via::Legacy => virtio::pci::legacy::regs::VIRTIO_PCI_LEGACY,
        Via::Mmio(_) => virtio::mmio::regs::VIRTIO_MMIO,
    };
    let n = f.accesses();
    drop(f);
    (n, r, sim, map)
}

/// Every `k` short of a clean run's access count yields `Gone`.
fn sweep(cfg: &ModelConfig, backend: Backend, via: Via, io: bool) {
    let (total, r, ..) = run(cfg, backend, via, u64::MAX, io);
    assert_eq!(r, Ok(()), "{backend:?} over {via:?} comes up");
    assert!(total > 20, "{total} accesses");
    let wrong: Vec<_> = (0..total)
        .filter_map(|k| {
            let (_, r, ..) = run(cfg, backend, via, k, io);
            (r.map_err(|e| e.kind()) != Err(ErrorKind::Gone)).then_some((k, r))
        })
        .collect();
    assert!(
        wrong.is_empty(),
        "{backend:?} over {via:?} ({total} accesses), not Gone: {wrong:?}"
    );
}

#[test]
fn every_class_over_modern_pci() {
    for (cfg, b) in [
        (ModelConfig::net(), Backend::Net),
        (ModelConfig::blk(), Backend::Blk),
        (ModelConfig::gpu(), Backend::Gpu),
        (ModelConfig::keyboard(), Backend::Input),
        (ModelConfig::tablet(), Backend::Input),
        (ModelConfig::console(), Backend::Console),
        (ModelConfig::scsi(), Backend::Scsi),
        (ModelConfig::rng(), Backend::Rng),
        (ModelConfig::balloon(), Backend::Balloon),
    ] {
        sweep(&cfg, b, Via::Modern, false);
    }
}

#[test]
fn transitional_classes_over_legacy_pci() {
    for (cfg, b) in [
        (ModelConfig::net(), Backend::Net),
        (ModelConfig::blk(), Backend::Blk),
        (ModelConfig::console(), Backend::Console),
        (ModelConfig::scsi(), Backend::Scsi),
        (ModelConfig::rng(), Backend::Rng),
        (ModelConfig::balloon(), Backend::Balloon),
    ] {
        sweep(&cfg, b, Via::Legacy, false);
    }
}

#[test]
fn every_class_over_virtio_mmio() {
    for v in [1, 2] {
        for (cfg, b) in [
            (ModelConfig::net(), Backend::Net),
            (ModelConfig::blk(), Backend::Blk),
            (ModelConfig::gpu(), Backend::Gpu),
            (ModelConfig::console(), Backend::Console),
            (ModelConfig::scsi(), Backend::Scsi),
            (ModelConfig::rng(), Backend::Rng),
            (ModelConfig::balloon(), Backend::Balloon),
        ] {
            sweep(&cfg, b, Via::Mmio(v), false);
        }
    }
    // virtio-input is VERSION_1 only (Linux `virtinput_probe`).
    sweep(
        &ModelConfig::keyboard(),
        Backend::Input,
        Via::Mmio(2),
        false,
    );
}

/// With a request in flight the queue sees no register it could read: the
/// request times out, and the controller says why (`gone_or`).
#[test]
fn blk_io_on_every_transport() {
    for via in [Via::Modern, Via::Legacy, Via::Mmio(1), Via::Mmio(2)] {
        sweep(&ModelConfig::blk(), Backend::Blk, via, true);
    }
}

/// Bring-up and blk I/O on each transport, and the transitional classes'
/// bring-up on the legacy and mmio ones (the modern one has a scenario
/// audit per class in its own file), pass `probe`'s fence and sync audits.
#[test]
fn every_transport_passes_the_fence_and_sync_audits() {
    for via in [Via::Modern, Via::Legacy, Via::Mmio(1), Via::Mmio(2)] {
        let (_, r, sim, map) = run(&ModelConfig::blk(), Backend::Blk, via, u64::MAX, true);
        assert_eq!(r, Ok(()), "{via:?}");
        assert_audits_clean(&sim, map);
    }
    for via in [Via::Legacy, Via::Mmio(1), Via::Mmio(2)] {
        for (cfg, b) in [
            (ModelConfig::net(), Backend::Net),
            (ModelConfig::console(), Backend::Console),
            (ModelConfig::scsi(), Backend::Scsi),
            (ModelConfig::rng(), Backend::Rng),
            (ModelConfig::balloon(), Backend::Balloon),
        ] {
            let (_, r, sim, map) = run(&cfg, b, via, u64::MAX, false);
            assert_eq!(r, Ok(()), "{b:?} over {via:?}");
            assert_audits_clean(&sim, map);
        }
    }
}
