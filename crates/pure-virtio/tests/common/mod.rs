//! Shared scaffolding for the scenario tests: a simulated virtio device
//! (modern or legacy transport, net or blk backend), helpers to bring the
//! controller up, build queues over simulated DMA, and run requests.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_hw::{BusAddr, DmaBuffer, Mmio, Segment, Window};
use pure_sim::{Sim, SimDma, SimMmio};
use pure_virtio::blk::{self, BlkDevice, ReqBuf, Request, Transfer};
use pure_virtio::ctrl::{Config, Controller, Timeouts};
use pure_virtio::features::Features;
use pure_virtio::net::{self, NetDevice};
use pure_virtio::pci::Transport;
use pure_virtio::pci::cap::discover;
use pure_virtio::pci::legacy::Legacy;
use pure_virtio::pci::modern::Modern;
use pure_virtio::ring::layout::{LEGACY_ALIGN, MODERN_ALIGN, PackedLayout, SplitLayout};
use pure_virtio::ring::packed::PackedQueue;
use pure_virtio::ring::split::SplitQueue;
use pure_virtio::ring::{QueueOptions, Virtqueue};
use pure_virtio::{Error, Kind};
use pure_virtio_model::{Backend, ModelConfig, VirtioModel};

pub type S = Sim<VirtioModel>;
pub type M = Window<SimMmio<VirtioModel>>;
pub type Dma = SimDma<VirtioModel>;
pub type Xport = Modern<M>;
pub type Ctrl = Controller<Xport>;
pub type LXport = Legacy<SimMmio<VirtioModel>>;
pub type LCtrl = Controller<LXport>;
/// Queues carry a `u32` token and have room for 256 descriptors.
pub type SplitQ = SplitQueue<Dma, M, u32, 256>;
pub type PackedQ = PackedQueue<Dma, M, u32, 256>;
pub type LSplitQ = SplitQueue<Dma, SimMmio<VirtioModel>, u32, 256>;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Short bounds so fault tests run quickly in virtual time.
pub fn fast() -> Timeouts {
    Timeouts {
        reset: ms(20),
        reset_poll: ms(1),
        queue_reset: ms(20),
        queue_reset_poll: ms(1),
        ctrl_cmd: ms(50),
        ctrl_cmd_poll: Duration::from_micros(10),
        request: ms(100),
        request_poll: Duration::from_micros(50),
        gpu_response: ms(100),
        gpu_response_poll: Duration::from_micros(50),
    }
}

/// A simulation around a model built from `cfg` and a controller over the
/// modern transport, attached with Linux's defaults for the function and
/// `RING_PACKED` refused (the tests build split queues unless they say
/// otherwise; see [`world_packed`]).
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(VirtioModel::new(cfg), BusAddr(0x1000_0000));
    let pci = sim.with_device(|m, _| m.pci_config());
    let mut config = Config::for_pci_config(&pci).expect("virtio id");
    config.transport_features = config.transport_features.without(Features::RING_PACKED);
    let ctrl = attach(&sim, config);
    (sim, ctrl)
}

/// [`world`] accepting `RING_PACKED`, for packed-ring tests.
pub fn world_packed(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(VirtioModel::new(cfg), BusAddr(0x1000_0000));
    let pci = sim.with_device(|m, _| m.pci_config());
    let config = Config::for_pci_config(&pci).expect("virtio id");
    let ctrl = attach(&sim, config);
    (sim, ctrl)
}

/// [`world`] with a caller-tuned `Config`.
pub fn world_with(cfg: ModelConfig, config: &Config) -> (S, Ctrl) {
    let sim = Sim::new(VirtioModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = attach(&sim, *config);
    (sim, ctrl)
}

fn attach(sim: &S, config: Config) -> Ctrl {
    let pci = sim.with_device(|m, _| m.pci_config());
    let layout = discover(&pci)
        .expect("capabilities")
        .expect("modern device");
    let xport =
        Modern::map(&layout, |c| Window::new(sim.mmio(), c.offset as usize)).expect("transport");
    Controller::new(xport, config).expect("controller attaches")
}

/// A simulation around a legacy-transport model and a controller over
/// `Legacy` on the whole BAR.
pub fn legacy_world(cfg: ModelConfig) -> (S, LCtrl) {
    let msix = cfg.legacy_msix;
    let sim = Sim::new(VirtioModel::new(cfg), BusAddr(0x1000_0000));
    let pci = sim.with_device(|m, _| m.pci_config());
    assert_eq!(
        discover(&pci),
        Ok(None),
        "legacy device has no vendor capabilities"
    );
    let config = Config::for_pci_config(&pci).expect("virtio id");
    assert!(config.legacy_possible());
    let ctrl = Controller::new(Legacy::new(sim.mmio(), msix), config).expect("controller attaches");
    (sim, ctrl)
}

/// `virtio_dev_probe()`: reset, negotiate `wanted`, the device type's
/// `validate`, `FEATURES_OK`. Returns the negotiated features.
pub fn bring_up<X: Transport>(sim: &S, ctrl: &mut Controller<X>, backend: Backend) -> Features {
    sim.run(ctrl.reset(sim)).expect("reset");
    let wanted = match backend {
        Backend::Net => net::wanted(ctrl.kind()),
        Backend::Blk => blk::wanted(ctrl.kind()),
        Backend::Gpu => pure_virtio::gpu::wanted(ctrl.kind()),
        Backend::Input => pure_virtio::input::wanted(ctrl.kind()),
        Backend::Console => pure_virtio::console::wanted(ctrl.kind()),
        Backend::Scsi => pure_virtio::scsi::wanted(ctrl.kind()),
        Backend::Rng => pure_virtio::rng::wanted(ctrl.kind()),
        Backend::Balloon => pure_virtio::balloon::wanted(ctrl.kind()),
    };
    ctrl.negotiate(wanted).expect("negotiate");
    if backend == Backend::Net {
        net::validate(ctrl).expect("validate");
    }
    ctrl.features_ok().expect("features ok");
    ctrl.features()
}

/// Ring memory for a split queue of `size` (modern alignment).
pub fn split_ring(sim: &S, size: u16) -> Dma {
    sim.alloc(SplitLayout::size(size, MODERN_ALIGN), 4096)
}

/// A split queue for `index` over fresh DMA, with the controller's
/// negotiated options.
pub fn split_queue(sim: &S, ctrl: &Ctrl, index: u16, size: u16) -> SplitQ {
    let opts = QueueOptions::from_features(ctrl.features());
    split_queue_with(sim, ctrl, index, size, opts)
}

pub fn split_queue_with(sim: &S, ctrl: &Ctrl, index: u16, size: u16, opts: QueueOptions) -> SplitQ {
    let buf = split_ring(sim, size);
    SplitQueue::new(
        size,
        buf,
        MODERN_ALIGN,
        ctrl.notifier(index).expect("notifier"),
        opts,
    )
    .expect("split queue")
}

/// A packed queue for `index` over fresh DMA.
pub fn packed_queue(sim: &S, ctrl: &Ctrl, index: u16, size: u16) -> PackedQ {
    let opts = QueueOptions::from_features(ctrl.features());
    packed_queue_with(sim, ctrl, index, size, opts)
}

pub fn packed_queue_with(
    sim: &S,
    ctrl: &Ctrl,
    index: u16,
    size: u16,
    opts: QueueOptions,
) -> PackedQ {
    let buf = sim.alloc(PackedLayout::size(size), 4096);
    PackedQueue::new(size, buf, ctrl.notifier(index).expect("notifier"), opts)
        .expect("packed queue")
}

/// A split queue on the legacy transport: 4 KiB-aligned `vring_init`
/// layout, size as the device says.
pub fn legacy_queue(sim: &S, ctrl: &LCtrl, index: u16) -> LSplitQ {
    let size = ctrl.queue_max_size(index);
    let buf = sim.alloc(SplitLayout::size(size, LEGACY_ALIGN), LEGACY_ALIGN as u64);
    let opts = QueueOptions::from_features(ctrl.features());
    SplitQueue::new(
        size,
        buf,
        LEGACY_ALIGN,
        ctrl.notifier(index).expect("notifier"),
        opts,
    )
    .expect("legacy queue")
}

/// `setup_queue` for `vq`.
pub fn setup<X: Transport, Q: Virtqueue<u32>>(
    ctrl: &mut Controller<X>,
    vq: &Q,
) -> Result<(), Error> {
    ctrl.setup_queue(vq.index(), vq.size(), &vq.addrs())
}

/// Enable `indices` and set `DRIVER_OK`.
pub fn go_live<X: Transport>(ctrl: &mut Controller<X>, indices: &[u16]) {
    for i in indices {
        ctrl.enable_queue(*i);
    }
    ctrl.driver_ok().expect("driver ok");
}

/// A blk device brought up with one split request queue of `size`, live.
pub struct BlkWorld {
    pub sim: S,
    pub ctrl: Ctrl,
    pub dev: BlkDevice,
    pub vq: SplitQ,
    pub hdrs: Dma,
    pub next_token: u32,
}

impl BlkWorld {
    pub fn new(cfg: ModelConfig, size: u16) -> Self {
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, Backend::Blk);
        let mut vq = split_queue(&sim, &ctrl, 0, size);
        if ctrl.features().contains(Features::RING_INDIRECT_DESC) {
            let pool = sim.alloc(
                pure_virtio::ring::split::IndirectPool::<Dma>::size(size, 34),
                16,
            );
            vq.set_indirect(pool, 34).expect("indirect pool");
        }
        setup(&mut ctrl, &vq).expect("setup queue 0");
        let dev = BlkDevice::probe(&ctrl, size).expect("blk probe");
        go_live(&mut ctrl, &[0]);
        let hdrs = sim.alloc(4096, 64);
        Self {
            sim,
            ctrl,
            dev,
            vq,
            hdrs,
            next_token: 1,
        }
    }

    /// Run one request to completion through `blk::exec`.
    pub fn exec(&mut self, req: Request, data: &[Segment]) -> Result<u32, Error> {
        let token = self.next_token;
        self.next_token += 1;
        let area = ReqBuf {
            offset: (token as usize % 64) * ReqBuf::LEN,
        };
        let t = *self.ctrl.timeouts();
        let xfer = Transfer::new(req, data);
        self.sim.run(blk::exec(
            &self.sim,
            &mut self.vq,
            &xfer,
            &area,
            &mut self.hdrs,
            token,
            &t,
        ))
    }

    /// Write `bytes` (a multiple of 512) at `sector`.
    pub fn write(&mut self, sector: u64, bytes: &[u8]) -> Result<u32, Error> {
        let mut buf = self.sim.alloc(bytes.len(), 512);
        buf.write_bytes(0, bytes);
        let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
        self.exec(Request::Out { sector }, &[seg])
    }

    /// Read `len` bytes at `sector`.
    pub fn read(&mut self, sector: u64, len: usize) -> Result<Vec<u8>, Error> {
        let buf = self.sim.alloc(len, 512);
        let seg = Segment::new(buf.bus_addr(), len as u32);
        self.exec(Request::In { sector }, &[seg])?;
        let mut v = vec![0u8; len];
        buf.read_bytes(0, &mut v);
        Ok(v)
    }
}

/// A net device brought up with rx/tx queues for pair 0 and the control
/// queue, live, with `nbufs` receive buffers of the device's size posted.
pub struct NetWorld {
    pub sim: S,
    pub ctrl: Ctrl,
    pub dev: NetDevice,
    pub rx: SplitQ,
    pub tx: SplitQ,
    pub cvq: Option<SplitQ>,
    pub rx_bufs: Vec<Dma>,
    pub rx_buf_len: u32,
    pub cmd_buf: Dma,
}

impl NetWorld {
    pub fn new(cfg: ModelConfig, size: u16, nbufs: usize) -> Self {
        Self::with_buf_len(cfg, size, nbufs, None)
    }

    /// `buf_len` overrides the device's receive buffer size (to force
    /// mergeable frames over several buffers).
    pub fn with_buf_len(cfg: ModelConfig, size: u16, nbufs: usize, buf_len: Option<u32>) -> Self {
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, Backend::Net);
        let dev = NetDevice::probe(&ctrl).expect("net probe");
        let rx = split_queue(&sim, &ctrl, NetDevice::rx_queue(0), size);
        let mut tx = split_queue(&sim, &ctrl, NetDevice::tx_queue(0), size);
        if ctrl.features().contains(Features::RING_INDIRECT_DESC) {
            let pool = sim.alloc(
                pure_virtio::ring::split::IndirectPool::<Dma>::size(size, 19),
                16,
            );
            tx.set_indirect(pool, 19).expect("indirect pool");
        }
        setup(&mut ctrl, &rx).expect("setup rx");
        setup(&mut ctrl, &tx).expect("setup tx");
        let mut live = vec![rx.index(), tx.index()];
        let cvq = dev.ctrl_queue().map(|i| {
            let q = split_queue_with(
                &sim,
                &ctrl,
                i,
                16,
                QueueOptions::from_features(ctrl.features()).polled(),
            );
            setup(&mut ctrl, &q).expect("setup cvq");
            live.push(i);
            q
        });
        go_live(&mut ctrl, &live);
        let rx_buf_len = buf_len.unwrap_or_else(|| dev.rx_buf_len(size));
        let cmd_buf = sim.alloc(256, 64);
        let mut w = Self {
            sim,
            ctrl,
            dev,
            rx,
            tx,
            cvq,
            rx_bufs: Vec::new(),
            rx_buf_len,
            cmd_buf,
        };
        w.post_rx(nbufs);
        w
    }

    /// Post `n` fresh receive buffers (token = index into `rx_bufs`).
    pub fn post_rx(&mut self, n: usize) {
        for _ in 0..n {
            let buf = self.sim.alloc(self.rx_buf_len as usize, 64);
            let seg = Segment::new(buf.bus_addr(), self.rx_buf_len);
            let token = self.rx_bufs.len() as u32;
            self.rx
                .add(&self.sim, &[], &[seg], token)
                .expect("post rx buffer");
            self.rx_bufs.push(buf);
        }
        self.rx.kick(&self.sim);
    }

    /// Re-post the buffer with `token`.
    pub fn repost(&mut self, token: u32) {
        let buf = &self.rx_bufs[token as usize];
        let seg = Segment::new(buf.bus_addr(), self.rx_buf_len);
        self.rx.add(&self.sim, &[], &[seg], token).expect("repost");
    }

    /// Transmit `frame` with no offload; returns the token.
    pub fn transmit(&mut self, frame: &[u8]) -> u32 {
        let hdr = net::tx::tx_header(net::tx::TxOffload::None).encode();
        let mut hbuf = self.sim.alloc(self.dev.hdr_len() as usize, 16);
        hbuf.write_bytes(0, &hdr[..self.dev.hdr_len() as usize]);
        let mut fbuf = self.sim.alloc(frame.len().max(1), 64);
        fbuf.write_bytes(0, frame);
        let token = 0x1000 + self.tx.num_added() as u32;
        net::tx::transmit(
            &mut self.tx,
            &self.sim,
            Segment::new(hbuf.bus_addr(), self.dev.hdr_len()),
            &[Segment::new(fbuf.bus_addr(), frame.len() as u32)],
            token,
        )
        .expect("transmit");
        self.tx.kick(&self.sim);
        // Keep the buffers alive until reclaimed: the sim never frees.
        core::mem::forget(hbuf);
        core::mem::forget(fbuf);
        token
    }

    /// Inject a frame from the wire and tick.
    pub fn inject(&mut self, frame: &[u8]) -> bool {
        let ok = self.sim.with_device(|m, bus| m.inject_frame(bus, frame));
        self.sim.tick();
        ok
    }

    /// Read the frame of a complete packet out of its buffers.
    pub fn packet_bytes(&self, p: &net::rx::Packet<'_, u32>) -> Vec<u8> {
        let h = self.dev.hdr_len() as usize;
        let mut v = Vec::new();
        for (i, (token, len)) in p.bufs.iter().enumerate() {
            let buf = &self.rx_bufs[*token as usize];
            let mut b = vec![0u8; *len as usize];
            buf.read_bytes(0, &mut b);
            if i == 0 {
                v.extend_from_slice(&b[h.min(b.len())..]);
            } else {
                v.extend_from_slice(&b);
            }
        }
        v
    }

    /// Run a control command.
    pub fn command(&mut self, class: u8, cmd: u8, payload: &[u8]) -> Result<(), Error> {
        let cvq = self.cvq.as_mut().expect("control queue");
        let c = net::ctrl::Command::new(class, cmd, payload);
        let t = *self.ctrl.timeouts();
        self.sim.run(net::ctrl::exec(
            &self.sim,
            cvq,
            &mut self.cmd_buf,
            &c,
            7u32,
            &t,
        ))
    }
}

/// An Ethernet frame: `dst`, `src`, `ethertype`, then `payload`.
pub fn frame(dst: [u8; 6], src: [u8; 6], ethertype: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(14 + payload.len());
    f.extend_from_slice(&dst);
    f.extend_from_slice(&src);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f.extend_from_slice(payload);
    f
}

/// A frame of `len` bytes with a recognisable payload.
pub fn test_frame(len: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..len.saturating_sub(14))
        .map(|i| (i % 251) as u8)
        .collect();
    frame(
        [0x52, 0x54, 0, 0x12, 0x34, 0x56],
        [0x52, 0x55, 0x0a, 0, 2, 2],
        0x0800,
        &payload,
    )
}

/// Bytes of a sector-sized pattern keyed on `seed`.
pub fn pattern(seed: u32, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect()
}

pub fn kind_name(k: Kind) -> &'static str {
    match k {
        Kind::Modern => "modern",
        Kind::Legacy => "legacy",
        Kind::Mmio { .. } => "mmio",
    }
}

#[allow(unused_imports)]
pub use pure_sim::trace::count_writes;

pub fn mmio_word(sim: &S, offset: usize) -> u32 {
    sim.mmio().read32(offset)
}

/// A `Config` for `cfg`'s function with the fast bounds and `RING_PACKED`
/// refused (split queues), for the fault tests.
pub fn fast_config(cfg: &ModelConfig) -> Config {
    let pci = pure_virtio_model::PciConfigModel::new(cfg);
    let mut c = Config::for_pci_config(&pci).expect("virtio id");
    c.timeouts = fast();
    c.transport_features = c.transport_features.without(Features::RING_PACKED);
    c
}
