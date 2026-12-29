//! The virtio device classes beyond net and blk,
//! and the virtio-mmio transport, through `halos-virtio` against QEMU's
//! models. Polled, no interrupts.
//!
//! * `virtio_mmio_rng`: scan the 32 virtio-mmio slots of the `virt`
//!   machine, attach `virtio-rng-device` through `MmioTransport` (QEMU's
//!   default `force-legacy=on`, i.e. version 1: `GuestPageSize`,
//!   `QueuePFN`), read entropy.
//! * `virtio_mmio_blk_roundtrip`: `virtio-blk-device` over virtio-mmio,
//!   the same write/flush/read/compare as `virtio_blk_roundtrip`.
//! * `virtio_rng_read`: `virtio-rng-pci`, entropy read.
//! * `virtio_console_write`: `virtio-serial-pci` with a `virtconsole`: the
//!   multiport handshake (`DEVICE_READY`, `PORT_ADD` → `PORT_READY`,
//!   `CONSOLE_PORT` → `PORT_OPEN`), an emergency write, a port write.
//! * `virtio_scsi_roundtrip`: `virtio-scsi-pci` with a `scsi-hd`: TEST UNIT
//!   READY (through the power-on UNIT ATTENTION), INQUIRY, READ CAPACITY
//!   (10), WRITE (10), READ (10), compare.
//! * `virtio_input_probe`: `virtio-keyboard-pci` and `virtio-tablet-pci`:
//!   the configuration queries, posted event buffers, a keyboard LED status
//!   event.
//! * `virtio_balloon_inflate`: `virtio-balloon-pci`: statistics primed,
//!   four pages inflated and deflated, `actual` tracking them.
//! * `virtio_gpu_scanout`: `virtio-gpu-pci`: GET_DISPLAY_INFO, GET_EDID,
//!   a 64×64 resource with guest backing set as scanout 0, transferred and
//!   flushed under a fence, then torn down.

use core::time::Duration;
use halos::pure::drivers::{fb, virtio};

use crate::mmio::{Mapped, counted};
use hal_baremetal::{CoherentDma, VolatileMmio};
use halos::pure::drivers::hw::time::us;
use halos::pure::drivers::hw::{Bound, DmaBuffer, PciId, Segment, hal::block_on, wait};
use halos::pure::drivers::scsi::{Inquiry, PeripheralType, ReadCapacity10, Sense, Status};
use halos::pure::drivers::virtio::balloon::{self, BalloonDevice};
use halos::pure::drivers::virtio::blk::{self, BlkDevice};
use halos::pure::drivers::virtio::console::{self, ConsoleDevice, wire::ControlEvent};
use halos::pure::drivers::virtio::ctrl::{Config, Controller};
use halos::pure::drivers::virtio::error::Wait as VWait;
use halos::pure::drivers::virtio::gpu::wire::{Command as GpuCmd, Rect};
use halos::pure::drivers::virtio::gpu::{self, CmdBuf, Fences, GpuDevice};
use halos::pure::drivers::virtio::input::{self, InputDevice, wire::Event as InputEvent, wire::ev};
use halos::pure::drivers::virtio::mmio::{self as vmmio, MmioInfo, MmioTransport};
use halos::pure::drivers::virtio::pci::Transport;
use halos::pure::drivers::virtio::quirks::DEVICE_ID_MODERN_MIN;
use halos::pure::drivers::virtio::ring::layout::{MODERN_ALIGN, SplitLayout};
use halos::pure::drivers::virtio::ring::split::SplitQueue;
use halos::pure::drivers::virtio::ring::{QueueOptions, Virtqueue};
use halos::pure::drivers::virtio::scsi::{self, ReqBuf, ScsiDevice, wire::Lun};
use halos::pure::drivers::virtio::{DeviceType, rng};

use crate::bus::Function;
use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::virtio::{Ctrl, RING, VENDOR_VIRTIO, alloc, attach, blk_roundtrip_on, err, handshake};
use crate::{ensure, fail, println, skip};

type Res<T> = core::result::Result<T, Failure>;
type Split = SplitQueue<CoherentDma, Mapped, u32, { RING as usize }>;
type MmioCtrl = Controller<MmioTransport<Mapped>>;

/// How long the polled waits outside the driver's own bounds may take.
const WAIT: Duration = Duration::from_secs(5);

// ---------------------------------------------------------------------------
// Shared plumbing
// ---------------------------------------------------------------------------

/// The modern virtio PCI functions of type `ty` (up to four).
fn pci_functions(ctx: &Ctx, ty: DeviceType) -> [Option<Function>; 4] {
    let dev = DEVICE_ID_MODERN_MIN + ty.id();
    let mut a = [None; 4];
    for (slot, f) in a.iter_mut().zip(
        ctx.pci
            .iter()
            .filter(|f| f.id() == PciId::new(VENDOR_VIRTIO, dev)),
    ) {
        *slot = Some(*f);
    }
    a
}

/// Attach the first modern virtio PCI function of type `ty`.
fn attach_pci(ctx: &Ctx, ty: DeviceType) -> Res<Option<Ctrl>> {
    let Some(func) = pci_functions(ctx, ty)[0] else {
        return Ok(None);
    };
    println!(
        "  {} {:04x}:{:04x} {:?}",
        func.bdf,
        func.id().vendor,
        func.id().device,
        ty
    );
    let ctrl = attach(ctx, &func, false)?;
    ensure!(
        ctrl.config().device_type() == ty,
        "{} is not {ty:?}",
        func.bdf
    );
    Ok(Some(ctrl))
}

/// A polled split queue for `index`: `min(QueueNumMax, RING)` descriptors,
/// set up on the device (not yet enabled).
fn queue<X: Transport<Mmio = Mapped>>(
    ctx: &mut Ctx,
    ctrl: &mut Controller<X>,
    index: u16,
    align: usize,
) -> Res<Split> {
    let max = ctrl.queue_max_size(index).map_err(err)?;
    ensure!(max != 0, "queue {index} does not exist");
    let size = max.min(RING);
    let ring = alloc(ctx, SplitLayout::size(size, align))?;
    let opts = QueueOptions::from_features(ctrl.features()).polled();
    let vq = SplitQueue::new(size, ring, align, ctrl.notifier(index).map_err(err)?, opts)
        .map_err(err)?;
    ctrl.setup_queue(&ctx.hal, index, size, &vq.addrs())
        .map_err(err)?;
    ctrl.set_queue_vector(index, None).map_err(err)?;
    Ok(vq)
}

/// Enable `queues` and set `DRIVER_OK`.
fn go_live<X: Transport>(ctx: &Ctx, ctrl: &mut Controller<X>, queues: &[u16]) -> Res<()> {
    ctrl.set_config_vector(None).map_err(err)?;
    for q in queues {
        ctrl.enable_queue(*q);
    }
    ctrl.driver_ok(&ctx.hal).map_err(err)?;
    Ok(())
}

/// Reset the device so a re-run (or the next boot) finds it idle.
fn finish<X: Transport>(ctx: &Ctx, ctrl: &mut Controller<X>) -> Result {
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    Ok(())
}

/// Poll `vq` for any used entry until `WAIT` passes.
fn wait_used<Q: Virtqueue<u32>>(ctx: &Ctx, vq: &mut Q, what: &str) -> Res<(u32, u32)> {
    let hal = &ctx.hal;
    let used = block_on(
        wait::until(hal, VWait::Request, Bound::new(WAIT, us(10)), || {
            vq.fault().map(Err).or_else(|| vq.poll_used(hal).map(Ok))
        }),
        || {},
    )
    .map_err(|e| Failure::new(false, format_args!("{what}: {e}")))?;
    match used {
        Ok(u) => Ok((u.token, u.len)),
        Err(f) => fail!("{what}: queue broken: {f}"),
    }
}

/// Read entropy four times into separate 64-byte chunks and check it looks
/// random enough to be real (not all zero, not constant, chunks differ).
fn entropy<X: Transport, Q: Virtqueue<u32>>(
    ctx: &mut Ctx,
    ctrl: &Controller<X>,
    vq: &mut Q,
) -> Result {
    const CHUNK: usize = rng::LINUX_REQUEST_LEN as usize;
    let buf = alloc(ctx, 4096)?;
    let t0 = ctx.hal.now();
    let mut total = 0;
    for i in 0..4u32 {
        let seg = Segment::new(buf.bus_addr_at(i as usize * CHUNK), CHUNK as u32);
        let n = block_on(rng::read(&ctx.hal, vq, seg, i, ctrl.timeouts()), || {}).map_err(err)?;
        ensure!(n > 0, "request {i}: device delivered no bytes");
        total += n as usize;
    }
    let mut b = [0u8; 4 * CHUNK];
    buf.sync_for_cpu(0, b.len());
    buf.read_bytes(0, &mut b);
    println!(
        "  {total} bytes of entropy in {:?}: {:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}..",
        ctx.hal.now() - t0,
        b[0],
        b[1],
        b[2],
        b[3],
        b[4],
        b[5],
        b[6],
        b[7]
    );
    ensure!(total == b.len(), "short reads: {total} of {}", b.len());
    ensure!(b.iter().any(|&x| x != b[0]), "entropy is a constant byte");
    ensure!(
        b[..CHUNK] != b[CHUNK..2 * CHUNK],
        "two requests returned the same bytes"
    );
    ensure!(vq.free() == vq.size(), "descriptors leaked");
    Ok(())
}

// ---------------------------------------------------------------------------
// virtio-mmio
// ---------------------------------------------------------------------------

/// The register window of virtio-mmio slot `n` of the `virt` machine.
fn mmio_slot(n: usize) -> Mapped {
    let base = vmmio::QEMU_VIRT_BASE as usize + n * vmmio::QEMU_VIRT_SLOT_LEN;
    // SAFETY: the `virt` machine always instantiates
    // `NUM_VIRTIO_TRANSPORTS` = 32 virtio-mmio transports of 0x200 bytes
    // from 0x0a00_0000 (device memory, MMU off); a slot is only accessed by
    // one scenario at a time.
    let regs = unsafe { VolatileMmio::new(base as *mut u8, vmmio::QEMU_VIRT_SLOT_LEN) };
    // Every slot has the same layout: counted together.
    counted("virtio-mmio", regs)
}

/// Scan the slots (`virtio_mmio_probe()` on each DT node) for a device of
/// type `ty`; print the populated ones once.
fn find_mmio(ty: DeviceType) -> Res<Option<(usize, MmioCtrl)>> {
    for n in 0..vmmio::QEMU_VIRT_SLOTS {
        let m = mmio_slot(n);
        let info = MmioInfo::read(&m);
        if info.device_id == 0 || info.check().is_err() {
            continue;
        }
        if info.device_type() != ty {
            continue;
        }
        let xport = MmioTransport::attach(m).map_err(err)?;
        let cfg = Config::for_mmio(&info).map_err(err)?;
        println!(
            "  slot {n} at {:#x}: version {}, device {} ({:?}), vendor {:#x}; config {} revision {}",
            vmmio::QEMU_VIRT_BASE as usize + n * vmmio::QEMU_VIRT_SLOT_LEN,
            info.version,
            info.device_id,
            info.device_type(),
            info.vendor_id,
            cfg.pci_id,
            cfg.revision
        );
        return Ok(Some((n, Controller::new(xport, cfg).map_err(err)?)));
    }
    Ok(None)
}

/// List the populated virtio-mmio slots, then read entropy from a
/// `virtio-rng-device` on one of them.
pub fn mmio_rng(ctx: &mut Ctx) -> Result {
    let mut populated = 0;
    for n in 0..vmmio::QEMU_VIRT_SLOTS {
        let info = MmioInfo::read(&mmio_slot(n));
        ensure!(
            info.magic == vmmio::MAGIC,
            "slot {n}: magic {:#x}, not a virtio-mmio transport",
            info.magic
        );
        if info.device_id != 0 {
            populated += 1;
        }
    }
    println!(
        "  {} virtio-mmio slots, {populated} populated",
        vmmio::QEMU_VIRT_SLOTS
    );
    let Some((_, mut ctrl)) = find_mmio(DeviceType::Rng)? else {
        skip!("no virtio-rng-device on virtio-mmio");
    };
    let wanted = rng::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let mut vq = queue(ctx, &mut ctrl, rng::QUEUE, vmmio::VRING_ALIGN)?;
    go_live(ctx, &mut ctrl, &[rng::QUEUE])?;
    println!(
        "  {:?}: queue 0 of {} at {:#x}; status {:?}",
        ctrl.kind(),
        vq.size(),
        vq.addrs().desc.0,
        ctrl.status()
    );
    entropy(ctx, &ctrl, &mut vq)?;
    finish(ctx, &mut ctrl)
}

/// virtio-blk over virtio-mmio: write, flush, read back, compare.
pub fn mmio_blk_roundtrip(ctx: &mut Ctx) -> Result {
    let Some((_, mut ctrl)) = find_mmio(DeviceType::Block)? else {
        skip!("no virtio-blk-device on virtio-mmio");
    };
    let wanted = blk::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let mut vq = queue(ctx, &mut ctrl, 0, vmmio::VRING_ALIGN)?;
    ensure!(vq.size() == RING, "queue of {} < {RING}", vq.size());
    let dev = BlkDevice::identify(&ctrl, vq.size()).map_err(err)?;
    go_live(ctx, &mut ctrl, &[0])?;
    println!("  {:?}: status {:?}", ctrl.kind(), ctrl.status());
    blk_roundtrip_on(ctx, &mut ctrl, &dev, &mut vq)?;
    finish(ctx, &mut ctrl)
}

// ---------------------------------------------------------------------------
// PCI device classes
// ---------------------------------------------------------------------------

/// virtio-rng-pci: entropy.
pub fn rng_read(ctx: &mut Ctx) -> Result {
    let Some(mut ctrl) = attach_pci(ctx, DeviceType::Rng)? else {
        skip!("no virtio-rng-pci on the bus");
    };
    let wanted = rng::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let mut vq = queue(ctx, &mut ctrl, rng::QUEUE, MODERN_ALIGN)?;
    go_live(ctx, &mut ctrl, &[rng::QUEUE])?;
    entropy(ctx, &ctrl, &mut vq)?;
    finish(ctx, &mut ctrl)
}

/// virtio-serial: the multiport handshake on the control queues and a
/// write to the console port.
pub fn console_write(ctx: &mut Ctx) -> Result {
    const CBUF: usize = 128;
    const CBUFS: u16 = 8;
    let Some(mut ctrl) = attach_pci(ctx, DeviceType::Console)? else {
        skip!("no virtio-serial-pci on the bus");
    };
    let wanted = console::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let dev = ConsoleDevice::identify(&ctrl).map_err(err)?;
    println!(
        "  {:?}, {} ports max, {} queues",
        dev.features(),
        dev.max_nr_ports(),
        dev.num_queues()
    );
    let (Some(crx_i), Some(ctx_i)) = (dev.ctrl_rx_queue(), dev.ctrl_tx_queue()) else {
        skip!("device without MULTIPORT");
    };
    let rx_i = dev.rx_queue(0).map_err(derr)?;
    let tx_i = dev.tx_queue(0).map_err(derr)?;
    let mut rx = queue(ctx, &mut ctrl, rx_i, MODERN_ALIGN)?;
    let mut tx = queue(ctx, &mut ctrl, tx_i, MODERN_ALIGN)?;
    let mut crx = queue(ctx, &mut ctrl, crx_i, MODERN_ALIGN)?;
    let mut ctx_q = queue(ctx, &mut ctrl, ctx_i, MODERN_ALIGN)?;
    // Receive buffers: a few for the port, CBUFS for control messages.
    let rbuf = alloc(ctx, 4 * 256)?;
    for i in 0..4u32 {
        let seg = Segment::new(rbuf.bus_addr_at(i as usize * 256), 256);
        console::control::post_buf(&mut rx, &ctx.hal, seg, i).map_err(derr)?;
    }
    let cbuf = alloc(ctx, usize::from(CBUFS) * CBUF)?;
    for i in 0..u32::from(CBUFS) {
        let seg = Segment::new(cbuf.bus_addr_at(i as usize * CBUF), CBUF as u32);
        console::control::post_buf(&mut crx, &ctx.hal, seg, i).map_err(derr)?;
    }
    go_live(ctx, &mut ctrl, &[rx_i, tx_i, crx_i, ctx_i])?;
    rx.kick(&ctx.hal);
    crx.kick(&ctx.hal);
    for &b in b"halos-virtio: emergency write\n" {
        dev.emergency_write(&ctrl, b).map_err(err)?;
    }
    let mut msg = alloc(ctx, 4096)?;
    let t = *ctrl.timeouts();
    let mut token = 100u32;
    let mut send = |ctx: &Ctx, q: &mut Split, m: &console::wire::Control| -> Res<()> {
        token += 1;
        block_on(
            console::control::send(&ctx.hal, q, &mut msg, 0, m, token, &t),
            || {},
        )
        .map_err(err)
    };
    send(ctx, &mut ctx_q, &console::control::device_ready(true))?;
    // Handle control messages until port 0 is a console we have opened.
    let t0 = ctx.hal.now();
    let mut opened = false;
    let mut seen = 0;
    let mut scratch = [0u8; CBUF];
    while !opened {
        if ctx.hal.now() - t0 > WAIT {
            fail!("console handshake: port 0 never became a console ({seen} messages)");
        }
        let Some(u) = crx.poll_used(&ctx.hal) else {
            continue;
        };
        seen += 1;
        let off = u.token as usize * CBUF;
        let ev = console::control::received(&cbuf, off, u.len, &mut scratch);
        println!("  control <- {ev:?}");
        match ev {
            Some(ControlEvent::PortAdd { port }) => {
                send(ctx, &mut ctx_q, &console::control::port_ready(port, true))?;
            }
            Some(ControlEvent::ConsolePort {
                port: 0,
                is_console: true,
            }) => {
                send(ctx, &mut ctx_q, &console::control::port_open(0, true))?;
                opened = true;
            }
            _ => {}
        }
        let seg = Segment::new(cbuf.bus_addr_at(off), CBUF as u32);
        console::control::post_buf(&mut crx, &ctx.hal, seg, u.token).map_err(derr)?;
        crx.kick(&ctx.hal);
    }
    let text = b"hello from halos-virtio over virtio-console\n";
    let mut out = alloc(ctx, 4096)?;
    out.write_bytes(0, text);
    out.sync_for_device(0, text.len());
    let n = block_on(
        console::port::write_sync(
            &ctx.hal,
            &mut tx,
            &[Segment::new(out.bus_addr(), text.len() as u32)],
            7,
            &t,
        ),
        || {},
    )
    .map_err(err)?;
    println!("  port 0: wrote {n} bytes after {seen} control messages");
    ensure!(n as usize == text.len(), "short write {n}");
    ensure!(tx.free() == tx.size(), "tx descriptors leaked");
    finish(ctx, &mut ctrl)
}

/// virtio-scsi: probe a `scsi-hd`, write and read it back with SCSI CDBs.
#[allow(clippy::many_single_char_names)]
pub fn scsi_roundtrip(ctx: &mut Ctx) -> Result {
    const BLOCKS: u16 = 16;
    let Some(mut ctrl) = attach_pci(ctx, DeviceType::Scsi)? else {
        skip!("no virtio-scsi-pci on the bus");
    };
    let wanted = scsi::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let mut dev = ScsiDevice::identify(&ctrl).map_err(err)?;
    println!(
        "  {} request queue(s), seg_max {}, max_sectors {}, cmd_per_lun {}, max_target {}, max_lun {}",
        dev.num_queues(),
        dev.seg_max(),
        dev.max_sectors(),
        dev.cmd_per_lun(RING),
        dev.num_targets() - 1,
        dev.max_lun()
    );
    let mut cq = queue(ctx, &mut ctrl, scsi::CTRL_QUEUE, MODERN_ALIGN)?;
    let mut eq = queue(ctx, &mut ctrl, scsi::EVENT_QUEUE, MODERN_ALIGN)?;
    let rq_i = dev.req_queue(0).map_err(derr)?;
    let mut rq = queue(ctx, &mut ctrl, rq_i, MODERN_ALIGN)?;
    dev.configure(&ctrl);
    let evbuf = alloc(ctx, 4096)?;
    for i in 0..4u32 {
        let seg = Segment::new(
            evbuf.bus_addr_at(i as usize * scsi::wire::EVENT_LEN),
            scsi::wire::EVENT_LEN as u32,
        );
        scsi::event::post(&mut eq, &ctx.hal, seg, i).map_err(derr)?;
    }
    go_live(ctx, &mut ctrl, &[scsi::CTRL_QUEUE, scsi::EVENT_QUEUE, rq_i])?;
    eq.kick(&ctx.hal);
    let lun = Lun::new(0, 0).map_err(derr)?;
    let mut area_buf = alloc(ctx, 4096)?;
    let data = alloc(ctx, 4096 * 4)?;
    let t = *ctrl.timeouts();
    let mut tag = 0u32;
    // One command: returns (status, sense).
    let mut run = |ctx: &Ctx,
                   rq: &mut Split,
                   cmd: &halos::pure::drivers::scsi::Command,
                   seg: Option<Segment>|
     -> Res<(Status, Option<Sense>)> {
        tag += 1;
        let req = scsi::Request::new(lun, u64::from(tag), cmd.cdb.as_bytes());
        let segs = seg.as_slice();
        let xfer = match cmd.direction {
            halos::pure::drivers::scsi::Direction::None => scsi::Transfer::new(req),
            halos::pure::drivers::scsi::Direction::In => scsi::Transfer::read(req, segs),
            halos::pure::drivers::scsi::Direction::Out => scsi::Transfer::write(req, segs),
        };
        let area = ReqBuf {
            offset: (tag as usize % 8) * ReqBuf::LEN,
        };
        let resp = block_on(
            scsi::exec(&ctx.hal, rq, &area, &mut area_buf, &xfer, tag, &t),
            || {},
        )
        .map_err(|e| Failure::new(false, format_args!("opcode {:#04x}: {e}", cmd.cdb.opcode())))?;
        let status = Status::from_raw(resp.status);
        let mut sb = [0u8; 96];
        let n = area.sense(&area_buf, &resp, &mut sb);
        let sense = if n > 0 {
            Sense::normalize(&sb[..n])
        } else {
            None
        };
        Ok((status, sense))
    };
    // TEST UNIT READY until the power-on UNIT ATTENTION is consumed.
    let mut tries = 0;
    loop {
        tries += 1;
        let (s, sense) = run(
            ctx,
            &mut rq,
            &halos::pure::drivers::scsi::Command::test_unit_ready(),
            None,
        )?;
        if s == Status::Good {
            break;
        }
        println!("  TEST UNIT READY: {s:?} {sense:?}");
        ensure!(tries < 4, "unit never became ready");
    }
    let inq_seg = Segment::new(data.bus_addr(), Inquiry::SIZE as u32);
    let (s, _) = run(
        ctx,
        &mut rq,
        &halos::pure::drivers::scsi::Command::inquiry(Inquiry::SIZE as u16),
        Some(inq_seg),
    )?;
    ensure!(s == Status::Good, "INQUIRY: {s:?}");
    let mut b = [0u8; Inquiry::SIZE];
    data.sync_for_cpu(0, b.len());
    data.read_bytes(0, &mut b);
    let Some(inq) = Inquiry::parse(&b[..]) else {
        fail!("INQUIRY data too short");
    };
    println!(
        "  INQUIRY: {:?} qualifier {} '{}' '{}' '{}' version {}",
        inq.peripheral_type,
        inq.peripheral_qualifier,
        core::str::from_utf8(&inq.vendor).unwrap_or("?").trim_end(),
        core::str::from_utf8(&inq.product).unwrap_or("?").trim_end(),
        core::str::from_utf8(&inq.revision)
            .unwrap_or("?")
            .trim_end(),
        inq.version
    );
    ensure!(
        inq.peripheral_type == PeripheralType::Disk && inq.peripheral_qualifier == 0,
        "LUN 0 is not a connected disk"
    );
    let cap_seg = Segment::new(data.bus_addr(), ReadCapacity10::SIZE as u32);
    let (s, _) = run(
        ctx,
        &mut rq,
        &halos::pure::drivers::scsi::Command::read_capacity10(),
        Some(cap_seg),
    )?;
    ensure!(s == Status::Good, "READ CAPACITY: {s:?}");
    let mut b = [0u8; ReadCapacity10::SIZE];
    data.sync_for_cpu(0, b.len());
    data.read_bytes(0, &mut b);
    let Some(cap) = ReadCapacity10::parse(&b[..]) else {
        fail!("READ CAPACITY data too short");
    };
    println!(
        "  READ CAPACITY (10): last LBA {}, {} B blocks ({} MiB)",
        cap.last_lba,
        cap.block_len,
        ((u64::from(cap.last_lba) + 1) * u64::from(cap.block_len)) >> 20
    );
    ensure!(cap.block_len == 512, "block length {}", cap.block_len);
    ensure!(cap.last_lba >= u32::from(BLOCKS), "disk too small");
    let len = usize::from(BLOCKS) * 512;
    let mut wbuf = alloc(ctx, len)?;
    let rbuf = alloc(ctx, len)?;
    let mut chunk = [0u8; 64];
    for off in (0..len).step_by(64) {
        for (i, c) in chunk.iter_mut().enumerate() {
            *c = ((off + i) as u32).wrapping_mul(0x9e37_79b9).to_be_bytes()[0] ^ 0x5a;
        }
        wbuf.write_bytes(off, &chunk);
    }
    wbuf.sync_for_device(0, len);
    let w = halos::pure::drivers::scsi::Command::write10(0, BLOCKS, false, 512);
    let (s, sense) = run(
        ctx,
        &mut rq,
        &w,
        Some(Segment::new(wbuf.bus_addr(), w.data_len)),
    )?;
    ensure!(s == Status::Good, "WRITE (10): {s:?} {sense:?}");
    let r = halos::pure::drivers::scsi::Command::read10(0, BLOCKS, false, 512);
    let (s, sense) = run(
        ctx,
        &mut rq,
        &r,
        Some(Segment::new(rbuf.bus_addr(), r.data_len)),
    )?;
    ensure!(s == Status::Good, "READ (10): {s:?} {sense:?}");
    rbuf.sync_for_cpu(0, len);
    let mut a = [0u8; 64];
    for off in (0..len).step_by(64) {
        wbuf.read_bytes(off, &mut a);
        rbuf.read_bytes(off, &mut chunk);
        ensure!(a == chunk, "mismatch in bytes {off}..{}", off + 64);
    }
    println!("  wrote and read back {len} bytes at LBA 0");
    // An LBA past the end must come back CHECK CONDITION / ILLEGAL REQUEST.
    let bad = halos::pure::drivers::scsi::Command::read10(cap.last_lba, 2, false, 512);
    let (s, sense) = run(
        ctx,
        &mut rq,
        &bad,
        Some(Segment::new(rbuf.bus_addr(), bad.data_len)),
    )?;
    println!("  READ past the end: {s:?} {sense:?}");
    ensure!(
        s == Status::CheckCondition
            && sense.is_some_and(
                |s| s.sense_key == halos::pure::drivers::scsi::SenseKey::IllegalRequest
            ),
        "READ past the end should be ILLEGAL REQUEST"
    );
    ensure!(rq.free() == rq.size(), "request descriptors leaked");
    ensure!(cq.free() == cq.size(), "control queue used");
    let _ = &mut cq;
    finish(ctx, &mut ctrl)
}

/// virtio-input: probe the keyboard and the tablet, post event buffers,
/// send the keyboard a LED status event.
pub fn input_probe(ctx: &mut Ctx) -> Result {
    let funcs = pci_functions(ctx, DeviceType::Input);
    let (mut keyboard, mut tablet) = (false, false);
    for func in funcs.into_iter().flatten() {
        let mut ctrl = attach(ctx, &func, false)?;
        let wanted = input::wanted(ctrl.kind());
        handshake(ctx, &mut ctrl, wanted, false)?;
        let dev = InputDevice::identify(&ctrl).map_err(err)?;
        let ids = dev.ids();
        let is_kbd = dev.has_type(ev::KEY) && dev.keys().is_set(usize::from(ev::KEY_A));
        let is_tablet = dev.has_type(ev::ABS) && dev.abs().is_set(usize::from(ev::ABS_X));
        println!(
            "  {} '{}' serial '{}' bus {:#x} {:04x}:{:04x} v{}; key={} rel={} abs={} led={} keyboard={is_kbd} tablet={is_tablet}",
            func.bdf,
            dev.name().as_str().unwrap_or("?"),
            dev.serial().as_str().unwrap_or("?"),
            ids.bustype,
            ids.vendor,
            ids.product,
            ids.version,
            dev.keys().iter().count(),
            dev.rel().iter().count(),
            dev.abs().iter().count(),
            dev.led().iter().count()
        );
        if is_tablet {
            let Some(x) = dev.abs_info(&ctrl, ev::ABS_X) else {
                fail!("tablet without ABS_X info");
            };
            println!("  ABS_X: {x:?}");
            ensure!(x.max > x.min, "empty ABS_X range");
        }
        let mut evq = queue(ctx, &mut ctrl, input::EVENT_QUEUE, MODERN_ALIGN)?;
        let mut stq = queue(ctx, &mut ctrl, input::STATUS_QUEUE, MODERN_ALIGN)?;
        let evbuf = alloc(ctx, 4096)?;
        let n = evq.size().min(16);
        for i in 0..u32::from(n) {
            let seg = Segment::new(
                evbuf.bus_addr_at(i as usize * input::wire::EVENT_LEN),
                input::wire::EVENT_LEN as u32,
            );
            input::post_event_buf(&mut evq, &ctx.hal, seg, i).map_err(derr)?;
        }
        go_live(ctx, &mut ctrl, &[input::EVENT_QUEUE, input::STATUS_QUEUE])?;
        evq.kick(&ctx.hal);
        if is_kbd && dev.has_type(ev::LED) {
            // LED_CAPSL on, then off (`virtinput_status()`).
            let mut sbuf = alloc(ctx, 64)?;
            for (i, v) in [1u32, 0].into_iter().enumerate() {
                input::send_status(
                    &mut stq,
                    &ctx.hal,
                    &mut sbuf,
                    i * input::wire::EVENT_LEN,
                    &InputEvent::new(ev::LED, 1, v),
                    i as u32,
                )
                .map_err(derr)?;
            }
            stq.kick(&ctx.hal);
            for _ in 0..2 {
                wait_used(ctx, &mut stq, "LED status")?;
            }
            println!("  LED_CAPSL on/off consumed");
        }
        ensure!(
            evq.free() == evq.size() - n,
            "event buffers: {} free of {}",
            evq.free(),
            evq.size()
        );
        keyboard |= is_kbd;
        tablet |= is_tablet;
        finish(ctx, &mut ctrl)?;
    }
    if !keyboard && !tablet {
        skip!("no virtio-keyboard-pci or virtio-tablet-pci on the bus");
    }
    ensure!(keyboard && tablet, "keyboard={keyboard} tablet={tablet}");
    Ok(())
}

/// virtio-balloon: prime statistics, inflate four pages, deflate them.
pub fn balloon_inflate(ctx: &mut Ctx) -> Result {
    const PAGES: usize = 4;
    let Some(mut ctrl) = attach_pci(ctx, DeviceType::Balloon)? else {
        skip!("no virtio-balloon-pci on the bus");
    };
    let wanted = balloon::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let mut dev = BalloonDevice::identify(&ctrl, 12).map_err(err)?;
    let mut iq = queue(ctx, &mut ctrl, balloon::INFLATE_QUEUE, MODERN_ALIGN)?;
    let mut dq = queue(ctx, &mut ctrl, balloon::DEFLATE_QUEUE, MODERN_ALIGN)?;
    let mut live = [balloon::INFLATE_QUEUE, balloon::DEFLATE_QUEUE, 0];
    let mut nlive = 2;
    let mut sq = match dev.stats_queue() {
        Some(i) => {
            let q = queue(ctx, &mut ctrl, i, MODERN_ALIGN)?;
            live[2] = i;
            nlive = 3;
            Some(q)
        }
        None => None,
    };
    let mut sbuf = alloc(ctx, 4096)?;
    if let Some(q) = sq.as_mut() {
        use halos::pure::drivers::virtio::balloon::wire::{S_MEMFREE, S_MEMTOT, Stat};
        let stats = [
            Stat::new(S_MEMTOT, 512 << 20),
            Stat::new(S_MEMFREE, 256 << 20),
        ];
        balloon::stats::post(q, &ctx.hal, &mut sbuf, 0, &stats, 0).map_err(derr)?;
    }
    go_live(ctx, &mut ctrl, &live[..nlive])?;
    if let Some(q) = sq.as_mut() {
        q.kick(&ctx.hal);
    }
    println!(
        "  {:?}; target {} pages, actual {}",
        dev.features(),
        dev.target(&ctrl).map_err(err)?,
        dev.actual(&ctrl).map_err(err)?
    );
    let pages = alloc(ctx, PAGES * 4096)?;
    let first = (pages.bus_addr().0 >> 12) as u32;
    let mut pfns = [0u32; PAGES];
    for (i, p) in pfns.iter_mut().enumerate() {
        *p = first + i as u32;
    }
    let mut pbuf = alloc(ctx, balloon::PFN_BUF_LEN)?;
    let t = *ctrl.timeouts();
    block_on(
        dev.inflate(&ctx.hal, &mut iq, &mut pbuf, &pfns, 1, &t),
        || {},
    )
    .map_err(err)?;
    dev.update_actual(&ctrl);
    let actual = dev.actual(&ctrl).map_err(err)?;
    let toward = dev.towards_target(&ctrl).map_err(err)?;
    println!(
        "  inflated PFNs {first:#x}..{:#x}: actual {actual}, towards target {toward}",
        first + PAGES as u32
    );
    ensure!(
        actual == PAGES as u32,
        "actual {actual} after inflating {PAGES}"
    );
    block_on(
        dev.deflate(&ctx.hal, &mut dq, &mut pbuf, &pfns, 2, &t),
        || {},
    )
    .map_err(err)?;
    dev.update_actual(&ctrl);
    let actual = dev.actual(&ctrl).map_err(err)?;
    println!("  deflated: actual {actual}");
    ensure!(
        actual == 0 && dev.num_pages() == 0,
        "actual {actual} after deflating"
    );
    ensure!(
        iq.free() == iq.size() && dq.free() == dq.size(),
        "PFN descriptors leaked"
    );
    finish(ctx, &mut ctrl)
}

/// virtio-gpu 2D: display info, EDID, a resource on scanout 0.
pub fn gpu_scanout(ctx: &mut Ctx) -> Result {
    const W: u32 = 64;
    const H: u32 = 64;
    let Some(mut ctrl) = attach_pci(ctx, DeviceType::Gpu)? else {
        skip!("no virtio-gpu-pci on the bus");
    };
    let wanted = gpu::wanted(ctrl.kind());
    handshake(ctx, &mut ctrl, wanted, false)?;
    let dev = GpuDevice::identify(&ctrl).map_err(err)?;
    let mut cq = queue(ctx, &mut ctrl, gpu::CTRL_QUEUE, MODERN_ALIGN)?;
    let curq = queue(ctx, &mut ctrl, gpu::CURSOR_QUEUE, MODERN_ALIGN)?;
    go_live(ctx, &mut ctrl, &[gpu::CTRL_QUEUE, gpu::CURSOR_QUEUE])?;
    println!(
        "  {:?}: {} scanout(s), {} capset(s)",
        dev.features(),
        dev.num_scanouts(),
        dev.num_capsets()
    );
    let cbuf = alloc(ctx, 2 * CmdBuf::LEN.next_multiple_of(4096))?;
    let area = CmdBuf { offset: 0 };
    let t = *ctrl.timeouts();
    let mut g = GpuCmds {
        area,
        buf: cbuf,
        token: 0,
        t,
    };
    g.exec(ctx, &mut cq, &gpu::Transfer::new(GpuCmd::GetDisplayInfo))?;
    let info = area.display_info(&g.buf);
    let Some((scanout, mode)) = info.enabled().next() else {
        fail!("no enabled scanout");
    };
    println!(
        "  scanout {scanout}: {}x{} at {},{}",
        mode.r.width, mode.r.height, mode.r.x, mode.r.y
    );
    if dev.has_edid() {
        g.exec(
            ctx,
            &mut cq,
            &gpu::Transfer::new(GpuCmd::GetEdid { scanout }),
        )?;
        let mut raw = [0u8; gpu::wire::EDID_MAX];
        let edid = area
            .edid_block(&g.buf, &mut raw)
            .map_err(|e| Failure::new(false, format_args!("EDID: {e:?}")))?;
        let (ver, rev) = edid.version();
        let m = edid.manufacturer();
        println!(
            "  EDID {ver}.{rev}: {}{}{} product {:#06x}, preferred {:?}",
            char::from(m[0]),
            char::from(m[1]),
            char::from(m[2]),
            edid.product(),
            edid.preferred_mode()
        );
    }
    let rid = 1;
    let r = Rect::new(0, 0, W, H);
    // What fbcon draws in (`DRM_FORMAT_HOST_XRGB8888`), as virtio-gpu names it.
    let geom = fb::Geometry::packed(W, H, fb::Format::Xrgb8888).map_err(derr)?;
    let Some(format) = gpu::virtio_format(geom.format()) else {
        fail!("no virtio-gpu format for {:?}", geom.format());
    };
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::new(GpuCmd::ResourceCreate2d {
            resource_id: rid,
            format,
            width: W,
            height: H,
        }),
    )?;
    let fb_len = geom.size();
    let mut fb = alloc(ctx, fb_len)?;
    for y in 0..H as usize {
        let mut row = [0u8; W as usize * 4];
        for (x, px) in row.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            px.copy_from_slice(&[(x * 4) as u8, (y * 4) as u8, 0x80, 0xff]);
        }
        fb.write_bytes(y * row.len(), &row);
    }
    fb.sync_for_device(0, fb_len);
    let mut ents = [0u8; 16];
    let n = gpu::encode_mem_entries(&[Segment::new(fb.bus_addr(), fb_len as u32)], &mut ents)
        .map_err(derr)?;
    let mut ebuf = alloc(ctx, 64)?;
    ebuf.write_bytes(0, &ents[..n]);
    ebuf.sync_for_device(0, n);
    let eseg = [Segment::new(ebuf.bus_addr(), n as u32)];
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::with_data(
            GpuCmd::ResourceAttachBacking {
                resource_id: rid,
                nr_entries: 1,
            },
            &eseg,
        ),
    )?;
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::new(GpuCmd::SetScanout {
            r,
            scanout_id: scanout,
            resource_id: rid,
        }),
    )?;
    // The whole surface is damaged: the plane update transfers and flushes it.
    let Some([transfer, flush]) = gpu::damage(&geom, &[geom.bounds()], rid) else {
        fail!("no damage");
    };
    g.exec(ctx, &mut cq, &gpu::Transfer::new(transfer))?;
    let mut fences = Fences::new();
    let flush = gpu::Transfer::new(flush).fenced(&mut fences);
    let resp = g.exec(ctx, &mut cq, &flush)?;
    fences.process(&resp);
    println!(
        "  resource {rid} {W}x{H} attached, on scanout {scanout}, transferred, flushed; fence {} -> {} signalled={}",
        flush.hdr.fence_id,
        resp.fence_id,
        fences.signalled(flush.hdr.fence_id)
    );
    ensure!(
        fences.signalled(flush.hdr.fence_id),
        "fence {} not signalled",
        flush.hdr.fence_id
    );
    // Tear down: scanout off, backing detached, resource gone.
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::new(GpuCmd::SetScanout {
            r: Rect::new(0, 0, 0, 0),
            scanout_id: scanout,
            resource_id: 0,
        }),
    )?;
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::new(GpuCmd::ResourceDetachBacking { resource_id: rid }),
    )?;
    g.exec(
        ctx,
        &mut cq,
        &gpu::Transfer::new(GpuCmd::ResourceUnref { resource_id: rid }),
    )?;
    ensure!(cq.free() == cq.size(), "control descriptors leaked");
    let _ = curq;
    finish(ctx, &mut ctrl)
}

/// The gpu control-command channel of one scenario: one command area,
/// tokens counted up.
struct GpuCmds {
    area: CmdBuf,
    buf: CoherentDma,
    token: u32,
    t: virtio::Timeouts,
}

impl GpuCmds {
    fn exec(
        &mut self,
        ctx: &Ctx,
        cq: &mut Split,
        xfer: &gpu::Transfer<'_>,
    ) -> Res<gpu::wire::CtrlHdr> {
        self.token += 1;
        block_on(
            gpu::exec(
                &ctx.hal,
                cq,
                &self.area,
                &mut self.buf,
                xfer,
                self.token,
                &self.t,
            ),
            || {},
        )
        .map_err(|e| Failure::new(false, format_args!("{:?}: {e}", xfer.cmd)))
    }
}

/// A failure from an error that only has `Debug` (`Invalid`, `AddError`).
fn derr(e: impl core::fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}
