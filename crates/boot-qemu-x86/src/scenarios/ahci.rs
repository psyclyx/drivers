//! AHCI through `pure-ahci` against the ICH9 AHCI built into QEMU's q35 with an
//! `ide-hd` on port 0 (`-device ide-hd,bus=ide.0`).
//!
//! The bring-up sequence from the crate docs, polled, no interrupts: HBA
//! reset, port init, COMRESET, IDENTIFY (model, serial, capacity), NCQ
//! writes of a pattern on several tags, NCQ reads back, compare, FLUSH.

use core::fmt;
use core::time::Duration;

use hal_baremetal::{CoherentDma, VolatileMmio};
use pure_ahci::ctrl::{Config, Controller, DebounceTiming};
use pure_ahci::port::{Completion, Port, Segment, Slot};
use pure_ahci::quirks::{self, PciId, PciIdentity, Quirks};
use pure_ahci::wire::DeviceClass;
use pure_ahci::wire::ata;
use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, hal::block_on};

use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::pci::{Function, FunctionConfig};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// Intel ICH9 AHCI, what `-device ich9-ahci` presents.
const ICH9: PciId = quirks::QEMU_ICH9;
/// The port QEMU attaches `bus=ahci0.0` to.
const PORT: u8 = 0;
/// Bytes per NCQ command: 16 sectors.
const XFER_BYTES: usize = 8192;
/// Commands in flight at once.
const TAGS: usize = 4;
/// First LBA written.
const LBA0: u64 = 2048;
/// How long to wait for a batch of completions.
const IO_WAIT: Duration = Duration::from_secs(5);
const IO_POLL: Duration = Duration::from_micros(50);

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn err_dbg(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

/// Map memory BAR `n` of a device as a [`VolatileMmio`] (ABAR is BAR5).
fn bar(d: &Function, n: usize) -> core::result::Result<VolatileMmio, Failure> {
    let Some((addr, size)) = d.bar_mem(n) else {
        fail!("{} has no memory BAR{n}", d.bdf);
    };
    // SAFETY: the enumerator programmed BAR`n` to `addr..addr + size` inside
    // the PCIe MMIO window, which is device memory with the MMU off, and
    // enabled memory decoding. The BAR is wrapped once per scenario and the
    // scenarios run sequentially.
    Ok(unsafe { VolatileMmio::new(addr as *mut u8, size as usize) })
}

fn alloc(ctx: &mut Ctx, len: usize, align: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc(len, align).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

fn ascii(bytes: &[u8]) -> &str {
    core::str::from_utf8(bytes).unwrap_or("?")
}

/// Wait until `n` completions arrived (or a port error shows in PxIS).
fn wait_done(
    hal: &QemuHal,
    port: &mut Port<QemuHal>,
    n: usize,
    done: &mut [Option<Completion>; 32],
) -> core::result::Result<(), Failure> {
    let mut got = 0usize;
    let r = block_on(
        wait_for(hal, IO_WAIT, IO_POLL, || {
            let irq = port.irq_status();
            if irq.has_error() {
                return Some(Err(port.error_snapshot()));
            }
            for c in port.completions(hal) {
                done[usize::from(c.slot.0)] = Some(c);
                got += 1;
            }
            (got >= n).then_some(Ok(()))
        }),
        || {},
    );
    match r {
        Ok(Ok(())) => Ok(()),
        Ok(Err(snap)) => {
            let decision = pure_ahci::ctrl::Recovery::analyze(&snap, port.config().quirks);
            fail!(
                "port error: PxIS {:#x} PxSERR {:#x} PxTFD {:#x} -> {decision:?}",
                snap.irq.raw(),
                snap.serror.raw(),
                snap.tfd.raw()
            )
        }
        Err(t) => fail!(
            "{got}/{n} completions after {t}, in flight {:#x}",
            port.in_flight()
        ),
    }
}

/// HBA reset, port init, COMRESET, IDENTIFY, NCQ write/read/compare, FLUSH.
pub fn ncq_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(ICH9.vendor, ICH9.device).copied() else {
        skip!("no ICH9 AHCI controller on the bus");
    };
    let regs = bar(&func, 5)?;
    let cfgsp = FunctionConfig::new(&ctx.cfg, func.bdf);
    let subsystem = PciId::read_subsystem_from(&cfgsp);
    let ident = PciIdentity {
        id: PciId::read_from(&cfgsp),
        class: PciId::read_class_from(&cfgsp),
        subsystem_vendor: subsystem.vendor,
        subsystem_device: subsystem.device,
        revision: PciId::read_revision_from(&cfgsp),
    };
    let class = ident.class;
    let board = quirks::board_for(&ident).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("ahci_pci_tbl does not bind {}", func.bdf),
        )
    })?;
    println!(
        "  board {} quirks {:?}, class {class:#08x} rev {}",
        board.name, board.quirks, func.revision
    );
    let cfg = Config::for_pci_config(&cfgsp).expect("board_for bound it");
    let ctrl = Controller::<VolatileMmio>::new(regs, cfg).map_err(err)?;
    println!(
        "  cap {:#010x} cap2 {:#x} version {}.{:x} ports {:#x} ({} implemented) slots {} 64-bit {}",
        ctrl.cap().raw(),
        ctrl.cap2().raw(),
        ctrl.version() >> 16,
        ctrl.version() & 0xffff,
        ctrl.port_map(),
        ctrl.port_map().count_ones(),
        ctrl.nr_cmd_slots(),
        ctrl.dma_64bit()
    );
    ensure!(ctrl.has_port(PORT), "port {PORT} not implemented");

    let hal = &ctx.hal;
    let t0 = hal.now();
    let handoff = block_on(ctrl.bios_handoff(hal), || {}).map_err(err)?;
    block_on(ctrl.reset(hal), || {}).map_err(err)?;
    println!("  HBA reset in {:?} (handoff {handoff:?})", hal.now() - t0);
    if ctrl.quirks().contains(Quirks::INTEL_PCS_QUIRK) {
        println!(
            "  INTEL_PCS_QUIRK: PCS (config 0x92) fixup is the caller's; QEMU enables every port"
        );
    }

    // Port memory: 1 KiB command list, 256 B FIS area, tables for 16 PRDT entries.
    let pc = ctrl.port_config_with(PORT, 16).map_err(err_dbg)?;
    let layout = pc.layout;
    let cmd_list = alloc(ctx, layout.cmd_list_bytes(), 1024)?;
    let rx_fis = alloc(ctx, layout.rx_fis_bytes(), 256)?;
    let tables = alloc(ctx, layout.cmd_tables_bytes(), 128)?;
    let hal = &ctx.hal;
    let mut port = Port::<QemuHal>::new(pc, regs, cmd_list, rx_fis, tables).map_err(err_dbg)?;
    block_on(port.init(hal), || {}).map_err(err)?;
    println!(
        "  port {PORT} initialised: PxCMD {:#x} PxSSTS {:#x} PxSIG {:#010x}",
        port.cmd().raw(),
        port.sstatus().raw(),
        port.signature()
    );

    let t0 = hal.now();
    let class = block_on(port.reset_link(hal, DebounceTiming::NORMAL), || {}).map_err(err)?;
    println!(
        "  link reset in {:?}: SStatus {:#x}, signature {:#010x} -> {class:?}",
        hal.now() - t0,
        port.sstatus().raw(),
        port.signature()
    );
    ensure!(
        class == DeviceClass::Ata,
        "expected an ATA disk on port {PORT}, found {class:?}"
    );

    let mut idbuf = alloc(ctx, 512, 512)?;
    let hal = &ctx.hal;
    let id = block_on(port.identify(hal, &mut idbuf, class), || {}).map_err(err)?;
    println!(
        "  identify: model '{}' serial '{}' fw '{}' ATA-{}",
        ascii(id.model_str()),
        ascii(id.serial_str()),
        ascii(id.firmware_str()),
        id.major_version
    );
    println!(
        "  {} sectors of {} B ({} MiB), LBA48 {}, NCQ {} depth {}, TRIM {}, FUA {}, SATA gen {}",
        id.sectors,
        id.logical_sector_size,
        id.sectors * u64::from(id.logical_sector_size) / (1024 * 1024),
        id.lba48,
        id.ncq,
        id.queue_depth,
        id.trim,
        id.fua,
        id.sata_gen
    );
    ensure!(
        id.model_str().starts_with(b"QEMU HARDDISK"),
        "model should be QEMU HARDDISK"
    );
    let dev = block_on(port.configure(hal, &id, func.vendor), || {}).map_err(err)?;
    println!(
        "  configured: NCQ {} depth {}, AA {}, FUA {}, FLUSH EXT {}, max {} sectors, xfer {:#x}, dev quirks {:?}",
        dev.ncq,
        dev.queue_depth,
        dev.fpdma_aa,
        dev.fua,
        dev.flush_ext,
        dev.max_sectors,
        dev.xfer_mode,
        dev.quirks
    );
    ensure!(dev.ncq, "QEMU's ide-hd should do NCQ");
    ensure!(
        id.logical_sector_size as usize <= XFER_BYTES,
        "sector size too large"
    );
    let nsect = (XFER_BYTES / id.logical_sector_size as usize) as u32;

    // Pattern buffers: one per tag, LBA-dependent so a misplaced write shows.
    let mut wbufs: [Option<CoherentDma>; TAGS] = [None, None, None, None];
    let mut rbufs: [Option<CoherentDma>; TAGS] = [None, None, None, None];
    for i in 0..TAGS {
        let mut w = alloc(ctx, XFER_BYTES, 4096)?;
        let mut chunk = [0u8; 64];
        for off in (0..XFER_BYTES).step_by(chunk.len()) {
            for (k, b) in chunk.iter_mut().enumerate() {
                let pos = (off + k) as u32;
                *b = (pos.wrapping_mul(2_654_435_761) >> 24) as u8 ^ (i as u8 * 0x31);
            }
            w.write_bytes(off, &chunk);
        }
        w.sync_for_device(0, XFER_BYTES);
        wbufs[i] = Some(w);
        rbufs[i] = Some(alloc(ctx, XFER_BYTES, 4096)?);
    }
    let hal = &ctx.hal;

    // NCQ writes on TAGS tags at once.
    let t0 = hal.now();
    for (i, wbuf) in wbufs.iter().enumerate() {
        let wbuf = wbuf.as_ref().unwrap();
        let cmd = ata::write_fpdma(LBA0 + (i as u64) * u64::from(nsect), nsect, false)
            .map_err(err_dbg)?;
        let Some(slot) = port.reserve() else {
            fail!("no free slot");
        };
        port.issue(
            hal,
            slot,
            &cmd,
            &[Segment::new(wbuf.bus_addr(), XFER_BYTES as u32)],
        )
        .map_err(err_dbg)?;
        ensure!(slot == Slot(i as u8), "tags are handed out in order");
    }
    println!(
        "  issued {TAGS} NCQ writes, PxSACT {:#x} PxCI {:#x}",
        port.ncq_in_flight(),
        port.in_flight()
    );
    let mut done: [Option<Completion>; 32] = [None; 32];
    wait_done(hal, &mut port, TAGS, &mut done)?;
    for c in done.iter().flatten() {
        ensure!(
            c.is_ok(),
            "write tag {} failed: status {:#x} error {:#x}",
            c.slot.0,
            c.status.0,
            c.error.0
        );
    }
    println!("  {TAGS} x {XFER_BYTES} B written in {:?}", hal.now() - t0);

    // Read back on TAGS tags.
    let t0 = hal.now();
    for (i, rbuf) in rbufs.iter().enumerate() {
        let rbuf = rbuf.as_ref().unwrap();
        let cmd = ata::read_fpdma(LBA0 + (i as u64) * u64::from(nsect), nsect).map_err(err_dbg)?;
        let Some(slot) = port.reserve() else {
            fail!("no free slot");
        };
        port.issue(
            hal,
            slot,
            &cmd,
            &[Segment::new(rbuf.bus_addr(), XFER_BYTES as u32)],
        )
        .map_err(err_dbg)?;
    }
    let mut done: [Option<Completion>; 32] = [None; 32];
    wait_done(hal, &mut port, TAGS, &mut done)?;
    for c in done.iter().flatten() {
        ensure!(
            c.is_ok(),
            "read tag {} failed: status {:#x} error {:#x}",
            c.slot.0,
            c.status.0,
            c.error.0
        );
    }
    println!("  read back in {:?}", hal.now() - t0);
    for i in 0..TAGS {
        let wbuf = wbufs[i].as_ref().unwrap();
        let rbuf = rbufs[i].as_ref().unwrap();
        rbuf.sync_for_cpu(0, XFER_BYTES);
        let mut expect = [0u8; 64];
        let mut got = [0u8; 64];
        for off in (0..XFER_BYTES).step_by(64) {
            wbuf.read_bytes(off, &mut expect);
            rbuf.read_bytes(off, &mut got);
            if expect != got {
                let k = expect
                    .iter()
                    .zip(got.iter())
                    .position(|(x, y)| x != y)
                    .unwrap_or(0);
                fail!(
                    "tag {i} mismatch at byte {}: wrote {:#04x}, read {:#04x}",
                    off + k,
                    expect[k],
                    got[k]
                );
            }
        }
    }
    println!(
        "  {} bytes compared equal across {TAGS} tags",
        TAGS * XFER_BYTES
    );

    // FLUSH, on the data path and as the control-path operation.
    let Some(slot) = port.reserve() else {
        fail!("no free slot");
    };
    port.issue(hal, slot, &ata::flush_cache(dev.flush_ext), &[])
        .map_err(err_dbg)?;
    let mut done: [Option<Completion>; 32] = [None; 32];
    wait_done(hal, &mut port, 1, &mut done)?;
    ensure!(
        done[usize::from(slot.0)].is_some_and(|c| c.is_ok()),
        "flush failed"
    );
    block_on(port.flush(hal, dev.flush_ext), || {}).map_err(err)?;
    println!(
        "  flush ok; PxIS {:#x} PxSERR {:#x}",
        port.irq_status().raw(),
        port.serror().raw()
    );
    ensure!(
        port.is_idle(),
        "slots left in flight: {:#x}",
        port.in_flight()
    );

    // A different LBA range on the fresh image must read as zeros, proving
    // the compare is real.
    let rbuf = rbufs[0].as_ref().unwrap();
    let Some(slot) = port.reserve() else {
        fail!("no free slot");
    };
    let far = LBA0 + 64 * u64::from(nsect);
    port.issue(
        hal,
        slot,
        &ata::read_dma(far, nsect, dev.lba48).map_err(err_dbg)?,
        &[Segment::new(rbuf.bus_addr(), XFER_BYTES as u32)],
    )
    .map_err(err_dbg)?;
    let mut done: [Option<Completion>; 32] = [None; 32];
    wait_done(hal, &mut port, 1, &mut done)?;
    rbuf.sync_for_cpu(0, XFER_BYTES);
    ensure!(
        rbuf.read_u64_le(0) == 0 && rbuf.read_u64_le(XFER_BYTES - 8) == 0,
        "LBA {far}.. should read as zeros on a fresh image"
    );
    println!("  LBA {far}.. reads as zeros (READ DMA EXT)");

    // Leave the port quiet for a re-run.
    block_on(port.stop_engine(hal), || {}).map_err(err)?;
    port.start_engine();
    Ok(())
}
