//! virtio through `halos-virtio` against QEMU's
//! `virtio-blk-pci` and `virtio-net-pci` (modern transport,
//! `disable-legacy=on`), polled, no interrupts.
//!
//! * `virtio_blk_roundtrip`: walk the vendor capabilities in configuration
//!   space, map the four structures, bring the device up (reset, feature
//!   negotiation, `FEATURES_OK`, one split request queue, `DRIVER_OK`), read
//!   the limits, write a pattern to the first sectors, flush, read it back,
//!   compare, check a later range reads as zeros, then reset the device.
//! * `virtio_blk_packed_roundtrip`: the same against a second disk attached
//!   with `packed=on`, through a packed virtqueue.
//! * `virtio_net_arp_roundtrip`: bring up virtio-net with mergeable receive
//!   buffers and the control queue, ARP for the user-net gateway and check
//!   the reply names it.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::{hw, virtio};

use crate::mmio::{Mapped, counted};
use hal_baremetal::{CoherentDma, VolatileMmio};
use halos::pure::drivers::hw::{Bound, wait};
use halos::pure::drivers::hw::{DmaBuffer, PciConfig, Segment, hal::block_on};
use halos::pure::drivers::hw::{PciId, PciKey};
use halos::pure::drivers::virtio::DeviceType;
use halos::pure::drivers::virtio::blk::{self, BlkDevice, ReqBuf, Request, Transfer};
use halos::pure::drivers::virtio::ctrl::{Config, Controller};
use halos::pure::drivers::virtio::error::Wait as VWait;
use halos::pure::drivers::virtio::features::Features;
use halos::pure::drivers::virtio::net::rx::{Reassembler, RxStep};
use halos::pure::drivers::virtio::net::tx::{TxOffload, tx_header};
use halos::pure::drivers::virtio::net::wire::NetHdr;
use halos::pure::drivers::virtio::net::{self, NetDevice, NetFeatures};
use halos::pure::drivers::virtio::pci::Transport;
use halos::pure::drivers::virtio::pci::cap::{self, VirtioCap};
use halos::pure::drivers::virtio::pci::modern::Modern;
use halos::pure::drivers::virtio::ring::layout::{MODERN_ALIGN, PackedLayout, SplitLayout};
use halos::pure::drivers::virtio::ring::packed::PackedQueue;
use halos::pure::drivers::virtio::ring::split::SplitQueue;
use halos::pure::drivers::virtio::ring::{QueueOptions, Virtqueue};

use crate::arp::{GATEWAY_IP, GATEWAY_MAC, MacFmt, OUR_IP, arp_reply, arp_request};
use crate::bus::{Function, FunctionConfig};
use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// `PCI_VENDOR_ID_REDHAT_QUMRANET`.
pub(super) const VENDOR_VIRTIO: u16 = 0x1af4;
/// Modern virtio-net (`0x1040 + VIRTIO_ID_NET`).
const DEVICE_NET: u16 = 0x1041;
/// Modern virtio-blk (`0x1040 + VIRTIO_ID_BLOCK`).
const DEVICE_BLK: u16 = 0x1042;
/// Descriptors per queue; small to keep the DMA footprint low.
pub(super) const RING: u16 = 64;
/// Bytes written and read back.
const XFER_BYTES: usize = 8192;
/// Receive buffers posted.
const RX_BUFS: usize = 16;
/// How long to wait for the device.
const WAIT: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_micros(100);

type Xport = Modern<Mapped>;
pub(super) type Ctrl = Controller<Xport>;
pub(super) type Split = SplitQueue<CoherentDma, Mapped, u32, { RING as usize }>;
type Packed = PackedQueue<CoherentDma, Mapped, u32, { RING as usize }>;

pub(super) fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

pub(super) fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Map one capability's structure out of the function's BAR.
fn map_cap(func: &Function, c: &VirtioCap) -> core::result::Result<Mapped, Failure> {
    let Some((addr, size)) = func
        .bar_mem(usize::from(c.bar))
        .map(|r| (r.start, r.size()))
    else {
        fail!(
            "{} capability names BAR{} which is not a memory BAR",
            func.bdf,
            c.bar
        );
    };
    ensure!(
        c.end() <= size,
        "capability at BAR{}+{:#x} len {:#x} exceeds the BAR ({size:#x})",
        c.bar,
        c.offset,
        c.length
    );
    // SAFETY: the enumerator programmed the BAR to `addr..addr + size`
    // inside the PCIe MMIO window (device memory, MMU off) and enabled
    // decoding; the capability's range is inside it (checked above); each
    // structure is mapped once per scenario and the scenarios run
    // sequentially.
    let regs =
        unsafe { VolatileMmio::new((addr + u64::from(c.offset)) as *mut u8, c.length as usize) };
    // One tag per structure: their offsets each start at 0.
    let tag = match c.cfg_type {
        cap::CAP_COMMON_CFG => "virtio-common",
        cap::CAP_NOTIFY_CFG => "virtio-notify",
        cap::CAP_ISR_CFG => "virtio-isr",
        cap::CAP_DEVICE_CFG => "virtio-device",
        _ => "virtio",
    };
    Ok(counted(tag, regs))
}

/// Discover the modern transport of `func` and attach a controller.
pub(super) fn attach(
    ctx: &Ctx,
    func: &Function,
    packed: bool,
) -> core::result::Result<Ctrl, Failure> {
    let cfgsp = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(mut cfg) = Config::for_pci(PciKey::read_from(&cfgsp)) else {
        fail!("{} is not a function virtio_pci binds", func.bdf);
    };
    if !packed {
        cfg.transport_features = cfg.transport_features.without(Features::RING_PACKED);
    }
    let layout = cap::discover(&cfgsp)
        .map_err(|e| Failure::new(false, format_args!("capabilities: {e:?}")))?;
    let Some(layout) = layout else {
        fail!(
            "{} has no VIRTIO_PCI_CAP_COMMON_CFG (legacy only)",
            func.bdf
        );
    };
    println!(
        "  caps: common bar{}+{:#x}/{:#x}, notify bar{}+{:#x}/{:#x} x{}, isr +{:#x}, device +{:#x}/{:#x}, pci_cfg {}",
        layout.common.bar,
        layout.common.offset,
        layout.common.length,
        layout.notify.bar,
        layout.notify.offset,
        layout.notify.length,
        layout.notify_off_multiplier,
        layout.isr.offset,
        layout.device.map_or(0, |d| d.offset),
        layout.device.map_or(0, |d| d.length),
        layout.pci_cfg.is_some()
    );
    let common = map_cap(func, &layout.common)?;
    let notify = map_cap(func, &layout.notify)?;
    let isr = map_cap(func, &layout.isr)?;
    let device = match layout.device {
        Some(d) => Some((map_cap(func, &d)?, d.length as usize)),
        None => None,
    };
    let xport = Modern::new(
        common,
        layout.common.length as usize,
        notify,
        layout.notify.length as usize,
        layout.notify_off_multiplier,
        isr,
        device,
    )
    .map_err(|e| Failure::new(false, format_args!("transport: {e:?}")))?;
    println!(
        "  config: {} {:?} transitional={} revision {} subsystem {}",
        cfg.pci_id,
        cfg.device_type(),
        cfg.identity.transitional,
        cfg.revision,
        cfgsp.read16(hw::pci::PCI_SUBSYSTEM_ID)
    );
    Controller::new(xport, cfg).map_err(err)
}

/// Reset, negotiate, `FEATURES_OK`; the device type's `validate` for net.
pub(super) fn handshake<X: Transport>(
    ctx: &Ctx,
    ctrl: &mut Controller<X>,
    wanted: Features,
    net: bool,
) -> core::result::Result<Features, Failure> {
    let t0 = ctx.hal.now();
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    let offered = ctrl.device_features();
    let f = ctrl.negotiate(&ctx.hal, wanted).map_err(err)?;
    if net {
        net::validate(ctrl).map_err(err)?;
    }
    ctrl.features_ok(&ctx.hal).map_err(err)?;
    println!(
        "  reset + negotiated in {:?}: offered {:#x}, got {:#x} {:?}; status {:?}, {} queues",
        ctx.hal.now() - t0,
        offered.0,
        f.0,
        f,
        ctrl.status(),
        ctrl.num_queues().unwrap_or(0)
    );
    Ok(f)
}

/// Issue one request synchronously.
fn blk_io<X: Transport, Q: Virtqueue<u32>>(
    ctx: &Ctx,
    ctrl: &Controller<X>,
    vq: &mut Q,
    hdrs: &mut CoherentDma,
    req: Request,
    data: &[Segment],
    token: u32,
) -> core::result::Result<u32, Failure> {
    let area = ReqBuf {
        offset: (token as usize % 16) * ReqBuf::LEN,
    };
    let xfer = Transfer::new(req, data);
    block_on(
        blk::exec(&ctx.hal, vq, &xfer, &area, hdrs, token, ctrl.timeouts()),
        || {},
    )
    .map_err(|e| Failure::new(false, format_args!("{req:?} (token {token}): {e}")))
}

/// Pattern byte at `pos`.
fn pattern(pos: usize) -> u8 {
    ((pos as u32).wrapping_mul(2_654_435_761) >> 24) as u8 ^ (pos / 512) as u8
}

/// The blk round trip over `vq`, once the queue is set up and live.
pub(super) fn blk_roundtrip_on<X: Transport, Q: Virtqueue<u32>>(
    ctx: &mut Ctx,
    ctrl: &mut Controller<X>,
    dev: &BlkDevice,
    vq: &mut Q,
) -> Result {
    let l = dev.limits();
    println!(
        "  limits: {} sectors ({} MiB), block {} B, phys {} B, {} segments of {:#x} B, {} queue(s), ro={} writeback={} discard={} wz={}",
        l.capacity,
        l.capacity / 2048,
        l.logical_block_size,
        l.physical_block_size,
        l.max_segments,
        l.max_segment_size,
        l.num_queues,
        l.read_only,
        l.writeback,
        l.has_discard(),
        l.max_write_zeroes_sectors != 0
    );
    ensure!(
        l.logical_block_size as usize <= XFER_BYTES,
        "block size too large"
    );
    let mut hdrs = alloc(ctx, 4096)?;
    let mut wbuf = alloc(ctx, XFER_BYTES)?;
    let rbuf = alloc(ctx, XFER_BYTES)?;
    let mut chunk = [0u8; 64];
    for off in (0..XFER_BYTES).step_by(chunk.len()) {
        for (i, b) in chunk.iter_mut().enumerate() {
            *b = pattern(off + i);
        }
        wbuf.write_bytes(off, &chunk);
    }
    wbuf.sync_for_device(0, XFER_BYTES);
    // Two segments, so the chain has header + 2 data + status.
    let half = (XFER_BYTES / 2) as u32;
    let wsegs = [
        Segment::new(wbuf.bus_addr(), half),
        Segment::new(wbuf.bus_addr().offset(u64::from(half)), half),
    ];
    let t0 = ctx.hal.now();
    let n = blk_io(
        ctx,
        ctrl,
        vq,
        &mut hdrs,
        Request::Out { sector: 0 },
        &wsegs,
        1,
    )?;
    println!(
        "  wrote {XFER_BYTES} B at sector 0 in {:?} (used len {n})",
        ctx.hal.now() - t0
    );
    let n = blk_io(ctx, ctrl, vq, &mut hdrs, Request::Flush, &[], 2)?;
    println!("  flushed (used len {n})");
    let rsegs = [Segment::new(rbuf.bus_addr(), XFER_BYTES as u32)];
    let t0 = ctx.hal.now();
    let n = blk_io(
        ctx,
        ctrl,
        vq,
        &mut hdrs,
        Request::In { sector: 0 },
        &rsegs,
        3,
    )?;
    rbuf.sync_for_cpu(0, XFER_BYTES);
    println!("  read back in {:?} (used len {n})", ctx.hal.now() - t0);
    ensure!(
        n as usize == XFER_BYTES + 1,
        "device wrote {n} bytes, expected {}",
        XFER_BYTES + 1
    );
    let mut expect = [0u8; 64];
    for off in (0..XFER_BYTES).step_by(chunk.len()) {
        wbuf.read_bytes(off, &mut expect);
        rbuf.read_bytes(off, &mut chunk);
        if expect != chunk {
            let i = expect
                .iter()
                .zip(chunk.iter())
                .position(|(a, b)| a != b)
                .unwrap_or(0);
            fail!(
                "mismatch at byte {}: wrote {:#04x}, read {:#04x}",
                off + i,
                expect[i],
                chunk[i]
            );
        }
    }
    println!("  {XFER_BYTES} bytes compared equal");
    // A later range on the fresh image must be zeros.
    let sector = (XFER_BYTES / 512) as u64;
    blk_io(ctx, ctrl, vq, &mut hdrs, Request::In { sector }, &rsegs, 4)?;
    rbuf.sync_for_cpu(0, XFER_BYTES);
    ensure!(
        rbuf.read_u64_le(0) == 0 && rbuf.read_u64_le(XFER_BYTES - 8) == 0,
        "sector {sector}.. should read as zeros on a fresh image"
    );
    // GET_ID: QEMU answers with the drive's serial (empty here) or zeros.
    let idbuf = alloc(ctx, 4096)?;
    let n = blk_io(
        ctx,
        ctrl,
        vq,
        &mut hdrs,
        Request::GetId,
        &[Segment::new(idbuf.bus_addr(), 20)],
        5,
    )?;
    let mut id = [0u8; 20];
    idbuf.read_bytes(0, &mut id);
    println!(
        "  sector {sector}.. reads as zeros; GET_ID -> {n} B {:?}; {} free descriptors",
        core::str::from_utf8(&id)
            .unwrap_or("?")
            .trim_end_matches('\0'),
        vq.free()
    );
    ensure!(
        vq.free() == RING,
        "descriptors leaked: {} free of {RING}",
        vq.free()
    );
    ensure!(vq.fault().is_none(), "queue broken: {:?}", vq.fault());
    Ok(())
}

/// Find a modern virtio-blk function that does (`packed`) or does not
/// offer `VIRTIO_F_RING_PACKED`.
pub(super) fn find_blk(
    ctx: &Ctx,
    packed: bool,
) -> core::result::Result<Option<(Function, Ctrl)>, Failure> {
    let funcs: [Option<Function>; 4] = {
        let mut a = [None; 4];
        for (slot, f) in a.iter_mut().zip(
            ctx.pci
                .iter()
                .filter(|f| f.id() == PciId::new(VENDOR_VIRTIO, DEVICE_BLK)),
        ) {
            *slot = Some(*f);
        }
        a
    };
    for func in funcs.into_iter().flatten() {
        let ctrl = attach(ctx, &func, packed)?;
        ensure!(
            ctrl.config().device_type() == DeviceType::Block,
            "{} is not virtio-blk",
            func.bdf
        );
        if ctrl.device_features().contains(Features::RING_PACKED) == packed {
            return Ok(Some((func, ctrl)));
        }
    }
    Ok(None)
}

/// Bring up virtio-blk on a split ring, write, read back, compare.
pub fn blk_roundtrip(ctx: &mut Ctx) -> Result {
    let Some((func, mut ctrl)) = find_blk(ctx, false)? else {
        skip!("no modern virtio-blk without packed rings on the bus");
    };
    println!(
        "  {} {:04x}:{:04x} BAR4 {:?}",
        func.bdf,
        func.id().vendor,
        func.id().device,
        func.bar_mem(4)
    );
    let wanted = blk::wanted(ctrl.kind());
    let f = handshake(ctx, &mut ctrl, wanted, false)?;
    ensure!(f.contains(Features::VERSION_1), "VERSION_1 not negotiated");
    ensure!(
        !f.contains(Features::RING_PACKED),
        "RING_PACKED refused but negotiated"
    );
    let ring = alloc(ctx, SplitLayout::size(RING, MODERN_ALIGN))?;
    let opts = QueueOptions::from_features(f).polled();
    let mut vq: Split = SplitQueue::new(
        RING,
        ring,
        MODERN_ALIGN,
        ctrl.notifier(0).map_err(err)?,
        opts,
    )
    .map_err(err)?;
    if opts.indirect {
        let pool = alloc(
            ctx,
            virtio::ring::split::IndirectPool::<CoherentDma>::size(RING, 8),
        )?;
        vq.set_indirect(pool, 8)
            .map_err(|e| Failure::new(false, format_args!("indirect pool: {e:?}")))?;
    }
    ctrl.setup_queue(&ctx.hal, 0, RING, &vq.addrs())
        .map_err(err)?;
    ctrl.set_queue_vector(0, None).map_err(err)?;
    ctrl.set_config_vector(None).map_err(err)?;
    let dev = BlkDevice::identify(&ctrl, RING).map_err(err)?;
    ctrl.enable_queue(0);
    ctrl.driver_ok(&ctx.hal).map_err(err)?;
    println!(
        "  queue 0: {RING} descriptors at {:#x}, notify +{:#x}, indirect={}, event_idx={}; status {:?}",
        vq.addrs().desc.0,
        vq.notifier().offset(),
        opts.indirect,
        opts.event_idx,
        ctrl.status()
    );
    blk_roundtrip_on(ctx, &mut ctrl, &dev, &mut vq)?;
    // Leave the device reset for a re-run.
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    println!("  device reset: status {:?}", ctrl.status());
    Ok(())
}

/// The same on a disk attached with `packed=on`, through a packed queue.
pub fn blk_packed_roundtrip(ctx: &mut Ctx) -> Result {
    let Some((func, mut ctrl)) = find_blk(ctx, true)? else {
        skip!("no virtio-blk offering VIRTIO_F_RING_PACKED (add packed=on)");
    };
    println!(
        "  {} {:04x}:{:04x}",
        func.bdf,
        func.id().vendor,
        func.id().device
    );
    let wanted = blk::wanted(ctrl.kind());
    let f = handshake(ctx, &mut ctrl, wanted, false)?;
    ensure!(
        f.contains(Features::RING_PACKED),
        "RING_PACKED offered but not negotiated"
    );
    let ring = alloc(ctx, PackedLayout::size(RING))?;
    let opts = QueueOptions::from_features(f).polled();
    let mut vq: Packed =
        PackedQueue::new(RING, ring, ctrl.notifier(0).map_err(err)?, opts).map_err(err)?;
    if opts.indirect {
        let pool = alloc(
            ctx,
            virtio::ring::packed::IndirectPool::<CoherentDma>::size(RING, 8),
        )?;
        vq.set_indirect(pool, 8)
            .map_err(|e| Failure::new(false, format_args!("indirect pool: {e:?}")))?;
    }
    ctrl.setup_queue(&ctx.hal, 0, RING, &vq.addrs())
        .map_err(err)?;
    ctrl.set_queue_vector(0, None).map_err(err)?;
    let dev = BlkDevice::identify(&ctrl, RING).map_err(err)?;
    ctrl.enable_queue(0);
    ctrl.driver_ok(&ctx.hal).map_err(err)?;
    println!(
        "  packed queue 0: {RING} descriptors at {:#x}, driver event {:#x}, device event {:#x}; status {:?}",
        vq.addrs().desc.0,
        vq.addrs().driver.0,
        vq.addrs().device.0,
        ctrl.status()
    );
    blk_roundtrip_on(ctx, &mut ctrl, &dev, &mut vq)?;
    println!(
        "  packed indices: next_avail {} wrap {} last_used {:#x}",
        vq.next_avail_idx(),
        vq.avail_wrap_counter(),
        vq.last_used_idx()
    );
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    Ok(())
}

/// Bring up virtio-net, ARP for the gateway, check the reply.
pub fn net_arp_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(PciId::new(VENDOR_VIRTIO, DEVICE_NET)).copied() else {
        skip!("no modern virtio-net on the bus");
    };
    println!(
        "  {} {:04x}:{:04x}",
        func.bdf,
        func.id().vendor,
        func.id().device
    );
    let mut ctrl = attach(ctx, &func, false)?;
    ensure!(
        ctrl.config().device_type() == DeviceType::Net,
        "{} is not virtio-net",
        func.bdf
    );
    let wanted = net::wanted(ctrl.kind());
    let feats = handshake(ctx, &mut ctrl, wanted, true)?;
    let dev = NetDevice::identify(&ctrl).map_err(err)?;
    let Some(mac) = dev.mac() else {
        fail!("device offers no MAC (VIRTIO_NET_F_MAC)");
    };
    println!(
        "  net: mac {}, mtu {}, hdr {} B, {:?}, {} queue pair(s) (max {}), cvq {:?}, link {} {} Mb/s {:?}",
        MacFmt(mac),
        dev.mtu(),
        dev.hdr_len(),
        dev.rx_mode(),
        dev.curr_queue_pairs(),
        dev.max_queue_pairs(),
        dev.ctrl_queue(),
        dev.link_up(),
        dev.speed(),
        dev.duplex()
    );
    let opts = QueueOptions::from_features(feats).polled();
    let rx_i = NetDevice::rx_queue(0);
    let tx_i = NetDevice::tx_queue(0);
    let mut rx: Split = SplitQueue::new(
        RING,
        alloc(ctx, SplitLayout::size(RING, MODERN_ALIGN))?,
        MODERN_ALIGN,
        ctrl.notifier(rx_i).map_err(err)?,
        opts,
    )
    .map_err(err)?;
    let mut tx: Split = SplitQueue::new(
        RING,
        alloc(ctx, SplitLayout::size(RING, MODERN_ALIGN))?,
        MODERN_ALIGN,
        ctrl.notifier(tx_i).map_err(err)?,
        opts,
    )
    .map_err(err)?;
    ctrl.setup_queue(&ctx.hal, rx_i, RING, &rx.addrs())
        .map_err(err)?;
    ctrl.setup_queue(&ctx.hal, tx_i, RING, &tx.addrs())
        .map_err(err)?;
    let mut cvq: Option<Split> = match dev.ctrl_queue() {
        Some(i) => {
            let q: Split = SplitQueue::new(
                RING,
                alloc(ctx, SplitLayout::size(RING, MODERN_ALIGN))?,
                MODERN_ALIGN,
                ctrl.notifier(i).map_err(err)?,
                opts,
            )
            .map_err(err)?;
            ctrl.setup_queue(&ctx.hal, i, RING, &q.addrs())
                .map_err(err)?;
            Some(q)
        }
        None => None,
    };
    for i in 0..dev.num_queues() {
        ctrl.set_queue_vector(i, None).map_err(err)?;
    }
    ctrl.set_config_vector(None).map_err(err)?;
    // Receive buffers: one in-segment each, device-sized.
    let blen = dev.rx_buf_len(RING);
    let pool = alloc(ctx, RX_BUFS * blen as usize)?;
    for i in 0..RX_BUFS {
        let seg = Segment::new(pool.bus_addr().offset((i * blen as usize) as u64), blen);
        rx.add(&ctx.hal, &[], &[seg], i as u32)
            .map_err(|e| Failure::new(false, format_args!("post rx {i}: {e:?}")))?;
    }
    ctrl.enable_queue(rx_i);
    ctrl.enable_queue(tx_i);
    if let Some(q) = &cvq {
        ctrl.enable_queue(q.index());
    }
    ctrl.driver_ok(&ctx.hal).map_err(err)?;
    let kicked = rx.kick(&ctx.hal);
    println!(
        "  live: {RX_BUFS} rx buffers of {blen} B posted (kicked={kicked}), rx/tx/cvq at {:#x}/{:#x}/{:#x}; status {:?}",
        rx.addrs().desc.0,
        tx.addrs().desc.0,
        cvq.as_ref().map_or(0, |q| q.addrs().desc.0),
        ctrl.status()
    );
    // Control queue: tell the device how many pairs we use (virtnet_set_queues)
    // and make sure promiscuous mode is off (virtnet_rx_mode_work).
    if let Some(q) = cvq.as_mut() {
        let mut cbuf = alloc(ctx, 4096)?;
        if dev.features().contains(NetFeatures::MQ) {
            let (p, class, cmd) = net::ctrl::mq_vq_pairs_set(1);
            let c = net::ctrl::Command::new(class, cmd, &p);
            block_on(
                net::ctrl::exec(&ctx.hal, q, &mut cbuf, &c, 1u32, ctrl.timeouts()),
                || {},
            )
            .map_err(err)?;
            println!("  cvq: MQ_VQ_PAIRS_SET(1) ok");
        }
        if dev.features().contains(NetFeatures::CTRL_RX) {
            let (p, class, cmd) = net::ctrl::rx_mode(net::wire::CTRL_RX_PROMISC, false);
            let c = net::ctrl::Command::new(class, cmd, &p);
            block_on(
                net::ctrl::exec(&ctx.hal, q, &mut cbuf, &c, 2u32, ctrl.timeouts()),
                || {},
            )
            .map_err(err)?;
            println!("  cvq: RX_PROMISC(off) ok");
        }
        ensure!(q.free() == RING, "control queue leaked descriptors");
    }
    // ARP who-has 10.0.2.2.
    let request = arp_request(mac, OUR_IP, GATEWAY_IP);
    let mut hbuf = alloc(ctx, 4096)?;
    let hdr = tx_header(TxOffload::None).encode();
    hbuf.write_bytes(0, &hdr[..dev.hdr_len() as usize]);
    hbuf.write_bytes(64, &request);
    hbuf.sync_for_device(0, 64 + request.len());
    let t0 = ctx.hal.now();
    net::tx::transmit(
        &mut tx,
        &ctx.hal,
        Segment::new(hbuf.bus_addr(), dev.hdr_len()),
        &[Segment::new(
            hbuf.bus_addr().offset(64),
            request.len() as u32,
        )],
        77u32,
    )
    .map_err(|e| Failure::new(false, format_args!("transmit: {e:?}")))?;
    let kicked = tx.kick(&ctx.hal);
    let hal = &ctx.hal;
    let used = block_on(
        wait::until(hal, VWait::Request, Bound::new(WAIT, POLL), || {
            tx.poll_used(hal)
        }),
        || {},
    )
    .map_err(|t| Failure::new(false, format_args!("ARP request never completed: {t}")))?;
    ensure!(
        used.token == 77,
        "tx used token {} for token 77",
        used.token
    );
    println!(
        "  ARP request sent (kicked={kicked}) and used after {:?}; tx free {}",
        ctx.hal.now() - t0,
        tx.free()
    );
    // The reply, through the reassembler, ignoring anything else user-net sends.
    let mut re = Reassembler::<u32, 16>::new(dev.hdr_len(), dev.mergeable());
    let t0 = ctx.hal.now();
    let mut others = 0u32;
    let mut frame = [0u8; 2048];
    let (sha, spa) = loop {
        let used = block_on(
            wait::until(hal, VWait::Request, Bound::new(WAIT, POLL), || {
                rx.poll_used(hal)
            }),
            || {},
        )
        .map_err(|t| {
            Failure::new(
                false,
                format_args!("no ARP reply ({others} other frames): {t}"),
            )
        })?;
        let off = used.token as usize * blen as usize;
        pool.sync_for_cpu(off, used.len.min(blen) as usize);
        let hdr_len = dev.hdr_len() as usize;
        let mut found = None;
        let mut reposts: [u32; 16] = [0; 16];
        let mut nrepost = 0;
        let header = || {
            let mut b = [0u8; 12];
            pool.read_bytes(off, &mut b[..hdr_len]);
            NetHdr::decode(&b[..], hdr_len)
        };
        match re.used(used.token, used.len, header) {
            RxStep::Packet(pkt) => {
                let mut n = 0usize;
                for (i, (t, l)) in pkt.bufs.iter().enumerate() {
                    let o = *t as usize * blen as usize;
                    let skip = if i == 0 { hdr_len } else { 0 };
                    let l = (*l as usize).min(blen as usize);
                    let take = l.saturating_sub(skip).min(frame.len() - n);
                    pool.read_bytes(o + skip, &mut frame[n..n + take]);
                    n += take;
                    reposts[nrepost] = *t;
                    nrepost += 1;
                }
                if let Some(r) = arp_reply(&frame[..n], mac, OUR_IP) {
                    found = Some((r, n, pkt.hdr, pkt.bufs.len()));
                } else {
                    others += 1;
                }
            }
            RxStep::Partial => {}
            RxStep::Dropped { reason, bufs } => {
                println!("  rx dropped: {reason:?}");
                for (t, _) in bufs {
                    reposts[nrepost] = *t;
                    nrepost += 1;
                }
            }
        }
        for t in &reposts[..nrepost] {
            let seg = Segment::new(pool.bus_addr().offset(*t as u64 * u64::from(blen)), blen);
            ensure!(
                rx.add(hal, &[], &[seg], *t).is_ok(),
                "rx ring full on re-post"
            );
        }
        if nrepost > 0 {
            rx.kick(hal);
        }
        if let Some(((sha, spa), n, hdr, nbufs)) = found {
            println!(
                "  ARP reply after {:?}: {n} B in {nbufs} buffer(s), hdr flags {:#x} gso {} num_buffers {}",
                ctx.hal.now() - t0,
                hdr.flags,
                hdr.gso_type,
                hdr.num_buffers
            );
            break (sha, spa);
        }
    };
    println!(
        "  gateway {}.{}.{}.{} is at {} ({others} unrelated frames)",
        spa[0],
        spa[1],
        spa[2],
        spa[3],
        MacFmt(sha)
    );
    ensure!(
        spa == GATEWAY_IP,
        "reply names {spa:?}, expected {GATEWAY_IP:?}"
    );
    ensure!(
        sha == GATEWAY_MAC,
        "gateway MAC {} should be {} (QEMU user-net)",
        MacFmt(sha),
        MacFmt(GATEWAY_MAC)
    );
    ensure!(
        rx.fault().is_none() && tx.fault().is_none(),
        "a queue broke"
    );
    // Link status through the configuration space, then reset.
    let mut dev = dev;
    let ev = dev.config_changed(&ctrl).map_err(err)?;
    println!(
        "  config re-read: link {} (changed={}, announce={}); ISR {:?}",
        dev.link_up(),
        ev.changed,
        ev.announce,
        ctrl.irq_handle().take_irq()
    );
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    println!("  device reset: status {:?}", ctrl.status());
    Ok(())
}
