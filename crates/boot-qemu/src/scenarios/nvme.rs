//! Milestone 2: NVMe through `pure-nvme` against QEMU's `-device nvme`.
//!
//! The whole bring-up sequence from the crate docs, polled, no interrupts:
//! enable, identify controller, negotiate queues, identify namespace 1,
//! create one I/O queue pair (no vector), write a pattern to the first LBAs,
//! read it back, compare, then tear the queue pair down and shut the
//! controller down cleanly.

use core::fmt;
use core::time::Duration;

use hal_baremetal::CoherentDma;
use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, hal::block_on};
use pure_nvme::prp::build_contiguous_prps;
use pure_nvme::wire::nvm::ReadWrite;
use pure_nvme::{Completion, Config, Controller, IoQueuePair};

use crate::ctx::{Ctx, DEVICE_QEMU_NVME, VENDOR_REDHAT_QEMU};
use crate::hal::QemuHal;
use crate::pci::FunctionConfig;
use crate::runner::{Failure, Result};
use crate::scenarios::basics::bar0;
use crate::{ensure, fail, println, skip};

/// Namespace QEMU attaches the drive to.
const NSID: u32 = 1;
/// Bytes written and read back: two host pages, so PRP1 and PRP2 are both
/// used without needing a PRP list.
const XFER_BYTES: usize = 8192;
/// Queue depth for the one I/O pair; small to keep the DMA footprint low.
const IO_DEPTH: u32 = 64;
/// How long to wait for an I/O completion from the model.
const IO_WAIT: Duration = Duration::from_secs(5);
const IO_POLL: Duration = Duration::from_micros(50);

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

/// For `pure_nvme::error::Invalid` and `PrpError`, which only implement `Debug`.
fn err_dbg(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Printable form of a space-padded ASCII identify string.
fn ascii(bytes: &[u8]) -> &str {
    core::str::from_utf8(bytes).unwrap_or("?").trim_end()
}

/// Issue `sqe` on `pair` with `cid` and wait for exactly that completion.
fn io(
    ctx: &Ctx,
    pair: &mut IoQueuePair<QemuHal>,
    sqe: pure_nvme::Sqe,
    cid: u16,
) -> core::result::Result<Completion, Failure> {
    let hal = &ctx.hal;
    pair.submit(hal, &sqe.with_cid(cid))
        .map_err(|_| Failure::new(false, format_args!("I/O queue full")))?;
    let got = block_on(
        wait_for(hal, IO_WAIT, IO_POLL, || pair.completions(hal).next()),
        || {},
    )
    .map_err(|t| Failure::new(false, format_args!("no completion for cid {cid}: {t}")))?;
    if got.cid != cid {
        fail!("completion cid {} for a command with cid {cid}", got.cid);
    }
    if !got.status.is_success() {
        fail!("command {cid} failed: {:?}", got.status);
    }
    if pair.is_desynced() {
        fail!("queue pair desynchronised after cid {cid}");
    }
    Ok(got)
}

/// Bring up the controller, write a pattern, read it back.
pub fn io_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME).copied() else {
        skip!("no NVMe controller on the bus");
    };
    let regs = bar0(&func)?;
    let cfg = Config::for_pci_config(&FunctionConfig::new(&ctx.cfg, func.bdf));
    println!(
        "  config: page shift {}, admin depth {}, io depth {}, quirks {:?}",
        cfg.page_shift, cfg.admin_queue_depth, cfg.io_queue_depth, cfg.quirks
    );

    // Admin queues: 32 entries of 64 B (SQ) and 16 B (CQ), each on its own page.
    let admin_sq = alloc(ctx, 4096)?;
    let admin_cq = alloc(ctx, 4096)?;
    let mut idbuf = alloc(ctx, 4096)?;
    let mut ctrl = Controller::<QemuHal>::new(regs, admin_sq, admin_cq, cfg).map_err(err)?;

    let t0 = ctx.hal.now();
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  enabled in {:?}; state {:?}, health {:?}",
        ctx.hal.now() - t0,
        ctrl.state(),
        ctrl.health()
    );

    let id = block_on(ctrl.identify_controller(&ctx.hal, &mut idbuf), || {}).map_err(err)?;
    println!(
        "  identify: sn '{}' mn '{}' fr '{}' vid {:#06x} mdts {} ver {:#x} oacs {:#x}",
        ascii(&id.sn),
        ascii(&id.mn),
        ascii(&id.fr),
        id.vid,
        id.mdts,
        id.ver,
        id.oacs
    );
    ensure!(
        ascii(&id.sn) == "deadbeef",
        "serial should be 'deadbeef' (from -device nvme,serial=)"
    );

    let granted = block_on(ctrl.set_io_queue_count(&ctx.hal, 1), || {}).map_err(err)?;
    println!("  io queue pairs granted: {granted}");
    ensure!(granted >= 1, "controller granted no I/O queues");

    let aen = block_on(ctrl.configure_async_events(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  async events configured ({:#x}), AER outstanding: {}",
        aen.raw(),
        ctrl.aer_outstanding()
    );

    let ns = block_on(ctrl.identify_namespace(&ctx.hal, NSID, &mut idbuf), || {}).map_err(err)?;
    let Some(block_size) = ns.block_size() else {
        fail!(
            "namespace {NSID} has an unsupported LBA format (flbas {:#x})",
            ns.flbas
        );
    };
    println!(
        "  namespace {NSID}: nsze {} ncap {} blocks of {block_size} B ({} MiB), flbas {:#x}, nlbaf {}",
        ns.nsze,
        ns.ncap,
        ns.nsze * block_size / (1024 * 1024),
        ns.flbas,
        ns.nlbaf
    );
    ensure!(ns.is_present(), "namespace {NSID} not present");
    ensure!(
        block_size as usize <= XFER_BYTES,
        "block size {block_size} larger than the transfer"
    );

    // One polled I/O queue pair.
    let geom = ctrl.geometry().with_depth(IO_DEPTH);
    println!(
        "  io geometry: depth {} dstrd {} sqe shift {} (sq {} B, cq {} B)",
        geom.depth,
        geom.dstrd,
        geom.sqe_shift,
        geom.sq_bytes(),
        geom.cq_bytes()
    );
    let sq_buf = alloc(ctx, geom.sq_bytes())?;
    let cq_buf = alloc(ctx, geom.cq_bytes())?;
    let mut pair = IoQueuePair::<QemuHal>::new(1, sq_buf, cq_buf, regs, &geom).map_err(err)?;
    block_on(ctrl.create_io_queue_pair(&ctx.hal, &mut pair, None), || {}).map_err(err)?;
    println!("  io queue pair 1 created (live: {})", pair.is_live());

    // Payload: a pattern that depends on the byte offset and the LBA.
    let nlb = (XFER_BYTES / block_size as usize) as u32;
    let mut wbuf = alloc(ctx, XFER_BYTES)?;
    let rbuf = alloc(ctx, XFER_BYTES)?;
    let mut chunk = [0u8; 64];
    for off in (0..XFER_BYTES).step_by(chunk.len()) {
        for (i, b) in chunk.iter_mut().enumerate() {
            let pos = (off + i) as u32;
            *b = (pos.wrapping_mul(2_654_435_761) >> 24) as u8 ^ (pos / block_size as u32) as u8;
        }
        wbuf.write_bytes(off, &chunk);
    }
    wbuf.sync_for_device(0, XFER_BYTES);
    let page = ctrl.page_size();

    let prps = build_contiguous_prps(page, wbuf.bus_addr(), XFER_BYTES, None::<&mut CoherentDma>)
        .map_err(err_dbg)?;
    let write = prps.apply(ReadWrite::new(NSID, 0, nlb).write().map_err(err_dbg)?);
    let t0 = ctx.hal.now();
    io(ctx, &mut pair, write, 7)?;
    println!(
        "  wrote {nlb} blocks ({XFER_BYTES} B) at LBA 0 in {:?}",
        ctx.hal.now() - t0
    );

    let prps = build_contiguous_prps(page, rbuf.bus_addr(), XFER_BYTES, None::<&mut CoherentDma>)
        .map_err(err_dbg)?;
    let read = prps.apply(ReadWrite::new(NSID, 0, nlb).read().map_err(err_dbg)?);
    let t0 = ctx.hal.now();
    io(ctx, &mut pair, read, 8)?;
    rbuf.sync_for_cpu(0, XFER_BYTES);
    println!("  read back in {:?}", ctx.hal.now() - t0);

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

    // Flush, then a second read of a different LBA range must not match the
    // pattern (the image was created zeroed), proving the compare is real.
    let flush = pure_nvme::wire::nvm::flush(NSID);
    io(ctx, &mut pair, flush, 9)?;
    let prps = build_contiguous_prps(page, rbuf.bus_addr(), XFER_BYTES, None::<&mut CoherentDma>)
        .map_err(err_dbg)?;
    let read2 = prps.apply(
        ReadWrite::new(NSID, u64::from(nlb), nlb)
            .read()
            .map_err(err_dbg)?,
    );
    io(ctx, &mut pair, read2, 10)?;
    rbuf.sync_for_cpu(0, XFER_BYTES);
    ensure!(
        rbuf.read_u64_le(0) == 0 && rbuf.read_u64_le(XFER_BYTES - 8) == 0,
        "LBA {nlb}.. should read as zeros on a fresh image"
    );
    println!(
        "  flush ok; LBA {nlb}..{} reads as zeros; {} in flight",
        2 * nlb,
        pair.in_flight()
    );

    // Teardown the way Linux does: delete queues, then normal shutdown.
    block_on(ctrl.delete_io_queue_pair(&ctx.hal, &mut pair), || {}).map_err(err)?;
    block_on(ctrl.shutdown(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  queue pair deleted, controller shut down: state {:?}",
        ctrl.state()
    );
    // Leave it usable for a re-run of the scenario or a later one.
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(err)?;
    block_on(ctrl.disable(&ctx.hal), || {}).map_err(err)?;
    Ok(())
}
