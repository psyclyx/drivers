//! AMD-Vi through `halos-amd-iommu` against QEMU's
//! `-device amd-iommu,dma-remap=on,intremap=off` on q35, polled. QEMU
//! allows one IOMMU per machine and the main x86 run has `intel-iommu`, so
//! this runs in its own QEMU invocation (`scripts/qemu-run-x86.sh`'s
//! second run, feature `amd-iommu`).
//!
//! The crate's "wiring it into a kernel" sequence on real (emulated)
//! hardware, translating one device and leaving every other one alone:
//!
//! 1. find the IOMMU the way a kernel does: the ACPI `IVRS` table (RSDP in
//!    the BIOS area → RSDT → `IVRS`), parsed by `wire::ivrs`, names the
//!    IOMMU's PCI function, its capability and its register base
//!    (`0xfed80000`); the configuration comes from the function's
//!    `PciKey`, the CPU and the table;
//! 2. the capability block (`NpCache`: QEMU is a virtual IOMMU), handoff,
//!    device table, command buffer, event log, enable (with
//!    `INVALIDATE_IOMMU_ALL` and a `COMPLETION_WAIT` store);
//! 3. a domain for the NVMe controller: the harness's whole DMA region
//!    identity-mapped in the largest pages the alignment allows (2 MiB and up; its queues and identify buffers live
//!    there) plus two data buffers at IOVAs far above RAM
//!    (`0x10_0000_0000`), so data can only arrive through the translation;
//!    every other device keeps `V` = 0 and is not translated;
//! 4. NVMe bring-up, a pattern written from one IOVA and read back into
//!    another, compared;
//! 5. a read into an unmapped IOVA: the IOMMU refuses the DMA and logs an
//!    `IO_PAGE_FAULT` (QEMU's NVMe model still completes the command),
//!    popped from the event log and decoded (device = the NVMe function,
//!    the IOVA);
//! 6. teardown: unmap, detach (Linux's blocking entry), flush, disable, so
//!    every later scenario's DMA is untranslated again.

use core::fmt;
use halos::pure::drivers::{amd_iommu, hw, nvme, nvme_spec};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::amd_iommu::regs::{Control, MMIO_WINDOW, Status};
use halos::pure::drivers::amd_iommu::wire::dte::table_bytes;
use halos::pure::drivers::amd_iommu::wire::event::EventKind;
use halos::pure::drivers::amd_iommu::wire::ivrs::{Bdf as Devid, Ivrs, devid};
use halos::pure::drivers::amd_iommu::wire::{Flush, Perms};
use halos::pure::drivers::amd_iommu::{
    CmdBuffer, Config, Controller, Cpu, DeviceTable, Domain, Escalation, EventLog, Popped,
};
use halos::pure::drivers::hw::time::{s, us};
use halos::pure::drivers::hw::{Bound, DmaBuffer, PciId, PciKey, hal::block_on, wait};
use halos::pure::drivers::nvme::prp::build_contiguous_prps;
use halos::pure::drivers::nvme::{Completion, IoQueuePair};
use halos::pure::drivers::nvme_spec::nvm::ReadWrite;

use crate::bus::{FunctionConfig, bar0};
use crate::ctx::{Ctx, DEVICE_QEMU_NVME, VENDOR_REDHAT_QEMU};
use crate::mmio::{Mapped, map};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// Where the data buffers appear to the NVMe controller: far above the
/// 512 MiB of RAM, so untranslated DMA there would go nowhere.
const IOVA_WRITE: u64 = 0x10_0000_0000;
const IOVA_READ: u64 = 0x10_0001_0000;
/// Mapped nowhere: the fault.
const IOVA_UNMAPPED: u64 = 0x20_0000_0000;
const XFER: usize = 8192;
const NSID: u32 = 1;
const DOMID: u16 = 2;
/// Three levels: 39 bits of IOVA, Linux's starting depth.
const MODE: u8 = 3;
const IO_WAIT: Bound = Bound::new(s(5), us(50));

type Pair = IoQueuePair<Mapped, CoherentDma>;
type Cmds = CmdBuffer<Mapped, CoherentDma>;

#[derive(Debug, Clone, Copy)]
struct IoCompletion;
impl hw::Label for IoCompletion {
    const DEVICE: &'static str = nvme::DEVICE;
    fn name(&self) -> &'static str {
        "IoCompletion"
    }
}
impl fmt::Display for IoCompletion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("an I/O completion")
    }
}

fn err(what: &str, e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma
        .alloc_pages(len)
        .ok_or_else(|| Failure::new(false, format_args!("dma: out of memory ({len} bytes)")))
}

/// Read `len` bytes of physical memory.
///
/// # Safety
///
/// `addr..addr + len` must be RAM or firmware tables in the boot crate's
/// identity map, not written concurrently.
unsafe fn phys(addr: u64, len: usize) -> &'static [u8] {
    // SAFETY: forwarded from the caller.
    unsafe { core::slice::from_raw_parts(addr as usize as *const u8, len) }
}

fn sum(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |s, x| s.wrapping_add(*x))
}

/// The ACPI `IVRS` table: the RSDP in the BIOS read-only area
/// (`0xe0000..0x100000`, 16-byte aligned, "RSD PTR "), its RSDT, the entry
/// whose signature is `IVRS`.
fn find_ivrs() -> Option<&'static [u8]> {
    // SAFETY: the BIOS area and the ACPI tables SeaBIOS builds at the top
    // of RAM are inside the boot crate's identity map of the first 4 GiB;
    // nothing writes them.
    unsafe {
        let mut rsdp = None;
        let mut a = 0xe_0000u64;
        while a < 0x10_0000 {
            let p = phys(a, 20);
            if &p[..8] == b"RSD PTR " && sum(p) == 0 {
                rsdp = Some(p);
                break;
            }
            a += 16;
        }
        let rsdp = rsdp?;
        let rsdt = u64::from(u32::from_le_bytes([rsdp[16], rsdp[17], rsdp[18], rsdp[19]]));
        let hdr = phys(rsdt, 36);
        if &hdr[..4] != b"RSDT" {
            return None;
        }
        let len = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]) as usize;
        let t = phys(rsdt, len);
        for e in t[36..].as_chunks::<4>().0 {
            let table = u64::from(u32::from_le_bytes(*e));
            let h = phys(table, 8);
            if &h[..4] == b"IVRS" {
                let l = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
                return Some(phys(table, l));
            }
        }
        None
    }
}

/// The boot CPU's family and model (`cpuid` leaf 1, with the extended
/// fields folded in as Linux's `x86_family()`/`x86_model()` do).
fn cpu() -> Cpu {
    // SAFETY: `cpuid` leaf 1 exists on every x86_64 CPU and has no side
    // effects.
    #[allow(unused_unsafe)]
    let r = unsafe { core::arch::x86_64::__cpuid(1) };
    let base_family = (r.eax >> 8) & 0xf;
    let family = if base_family == 0xf {
        base_family + ((r.eax >> 20) & 0xff)
    } else {
        base_family
    };
    let mut model = (r.eax >> 4) & 0xf;
    if family >= 0x6 {
        model |= ((r.eax >> 16) & 0xf) << 4;
    }
    Cpu {
        family: family as u8,
        model: model as u8,
        zen6: false,
    }
}

fn apply(ctx: &Ctx, cmd: &mut Cmds, f: &Flush) -> core::result::Result<(), Failure> {
    block_on(cmd.invalidate(&ctx.hal, f), || {}).map_err(|e| err("invalidate", e))
}

/// One flush for both, or `a` applied now and `b` returned.
fn merge_or_apply(
    ctx: &Ctx,
    cmd: &mut Cmds,
    a: Flush,
    b: Flush,
) -> core::result::Result<Flush, Failure> {
    if let Some(m) = a.merge(b) {
        Ok(m)
    } else {
        apply(ctx, cmd, &a)?;
        Ok(b)
    }
}

fn io(
    ctx: &Ctx,
    pair: &mut Pair,
    sqe: nvme_spec::Sqe,
    cid: u16,
) -> core::result::Result<Completion, Failure> {
    let hal = &ctx.hal;
    pair.submit(hal, &sqe.with_cid(cid))
        .map_err(|_| Failure::new(false, format_args!("I/O queue full")))?;
    let got = block_on(
        wait::until(hal, IoCompletion, IO_WAIT, || pair.completions(hal).next()),
        || {},
    )
    .map_err(|t| err("I/O", t))?;
    if got.cid != cid {
        fail!("completion cid {} for a command with cid {cid}", got.cid);
    }
    Ok(got)
}

/// Bring the IOMMU up, translate the NVMe controller's DMA through a
/// domain, provoke and decode a fault, turn the IOMMU off again.
pub fn translate_nvme(ctx: &mut Ctx) -> Result {
    let Some(table) = find_ivrs() else {
        skip!("no ACPI IVRS table (QEMU needs -device amd-iommu)");
    };
    let ivrs = Ivrs::parse(table).map_err(|e| err("IVRS", e))?;
    let Some(unit) = ivrs.units().next() else {
        fail!("IVRS table has no IVHD");
    };
    let last = ivrs
        .last_devid(unit.segment)
        .map_err(|e| err("IVRS", e))?
        .unwrap_or(0);
    println!(
        "  IVRS: IVinfo {:#x}, IVHD type {:#x} flags {:#x}: IOMMU {} cap {:#x} at {:#x}, last device {}",
        ivrs.ivinfo(),
        unit.kind,
        unit.flags,
        Devid(unit.devid),
        unit.cap_ptr,
        unit.mmio_base,
        Devid(last)
    );
    let Some(iommu_fn) = ctx
        .pci
        .iter()
        .find(|f| devid(f.bdf.bus, f.bdf.dev, f.bdf.func) == unit.devid)
        .copied()
    else {
        fail!(
            "no PCI function at the IVHD's device id {}",
            Devid(unit.devid)
        );
    };
    let Some(nvme_fn) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME))
        .copied()
    else {
        skip!("no NVMe controller to translate");
    };
    let nvme_id = devid(nvme_fn.bdf.bus, nvme_fn.bdf.dev, nvme_fn.bdf.func);

    let fcfg = FunctionConfig::new(&ctx.cfg, iommu_fn.bdf);
    let key = PciKey::read_from(&fcfg);
    let cpu = cpu();
    let Some(cfg) = Config::for_pci(key, cpu) else {
        fail!(
            "{} (class {:#08x}) is not an IOMMU function",
            Devid(unit.devid),
            key.class
        );
    };
    let cfg = cfg.with_ivrs(&ivrs, &unit).map_err(|e| err("IVRS", e))?;
    // SAFETY: the IVHD's register window, in the boot page tables'
    // uncached identity map (everything from 2 GiB up); only this scenario
    // touches it.
    let regs = unsafe { map("amd-iommu", unit.mmio_base as usize as *mut u8, MMIO_WINDOW) };
    let mut ctrl = Controller::new(regs, cfg).map_err(|e| err("attach", e))?;
    let caps = ctrl
        .init_pci(&ctx.hal, &fcfg, unit.cap_ptr)
        .map_err(|e| err("capability", e))?;
    let feat = ctrl.features();
    let info = ctrl.unit();
    println!(
        "  AMD-Vi {:04x}:{:04x} on CPU family {:#x} model {:#x}: EFR {:#x} (IA {}, PPR {}, GT {}, {:?} host levels), cap {:#x} (NpCache {}, IOTLB {}), {:?}-bit IOVAs, quirks {:?}",
        key.id.vendor,
        key.id.device,
        cpu.family,
        cpu.model,
        feat.raw(),
        feat.invalidate_all(),
        feat.ppr(),
        feat.guest_translation(),
        feat.host_levels(),
        caps.header.0,
        caps.header.np_cache(),
        caps.header.iotlb(),
        info.va_bits,
        cfg.quirks
    );
    block_on(ctrl.handoff(&ctx.hal), || {}).map_err(|e| err("handoff", e))?;

    let force = ctrl.force_max_dev_table();
    let mut dt = DeviceTable::new(
        alloc(ctx, table_bytes(info.last_devid, force))?,
        info.last_devid,
        force,
    )
    .map_err(|e| err("device table", e))?;
    for r in unit.ranges(info.last_devid) {
        dt.apply_acpi(&ctx.hal, &r.map_err(|e| err("IVHD", e))?);
    }
    let mut cmd = CmdBuffer::new(regs, alloc(ctx, 8192)?, alloc(ctx, 4096)?, cfg.timeouts)
        .map_err(|e| err("command buffer", e))?;
    let mut log = EventLog::new(regs, alloc(ctx, 8192)?).map_err(|e| err("event log", e))?;
    block_on(ctrl.enable(&ctx.hal, &dt, &mut cmd, &mut log), || {})
        .map_err(|e| err("enable", e))?;
    ensure!(
        ctrl.control().is_set(Control::IOMMU_EN),
        "CONTROL.IOMMU_EN clear after enable"
    );
    println!(
        "  enabled: device table {:#x} ({} B), command buffer seq {}, state {:?}",
        dt.bus_addr().0,
        dt.len_bytes(),
        cmd.seq(),
        ctrl.state()
    );

    // The NVMe controller's domain: identity over the harness's DMA region
    // (large pages), the data buffers at high IOVAs.
    let mut dom =
        Domain::new(alloc(ctx, 16 * 4096)?, DOMID, MODE, &info).map_err(|e| err("domain", e))?;
    let mut wbuf = alloc(ctx, XFER)?;
    let rbuf = alloc(ctx, XFER)?;
    let two_mb = 2u64 << 20;
    let lo = ctx.dma.start() as u64 & !(two_mb - 1);
    let hi = (ctx.dma.end() as u64).next_multiple_of(two_mb);
    let mut owed = dom
        .map(&ctx.hal, lo, lo, hi - lo, Perms::RW)
        .map_err(|e| err("identity map", e))?;
    for (iova, buf) in [(IOVA_WRITE, &wbuf), (IOVA_READ, &rbuf)] {
        if let Some(more) = dom
            .map(&ctx.hal, iova, buf.bus_addr().0, XFER as u64, Perms::RW)
            .map_err(|e| err("map", e))?
        {
            owed = Some(match owed {
                Some(f) => merge_or_apply(ctx, &mut cmd, f, more)?,
                None => more,
            });
        }
    }
    if let Some(f) = owed {
        apply(ctx, &mut cmd, &f)?;
    }
    println!(
        "  domain {DOMID}: {:#x}..{:#x} identity, {IOVA_WRITE:#x} -> {:#x}, {IOVA_READ:#x} -> {:#x}; {} of {} table pages, {}-bit, page sizes {:#x}",
        lo,
        hi,
        wbuf.bus_addr().0,
        rbuf.bus_addr().0,
        dom.table_pages().0,
        dom.table_pages().1,
        dom.width(),
        dom.page_sizes().0
    );
    let walk = dom
        .translate(IOVA_READ + 0x123)
        .map_err(|e| err("walk", e))?;
    ensure!(
        walk.map(|w| w.pa) == Some(rbuf.bus_addr().0 + 0x123),
        "software walk disagrees: {walk:?}"
    );
    let walk = dom.translate(lo + 0x1234).map_err(|e| err("walk", e))?;
    ensure!(
        walk.is_some_and(|w| w.pa == lo + 0x1234 && w.page_size >= two_mb),
        "identity map not in large pages: {walk:?}"
    );

    let f = dt
        .attach(&ctx.hal, nvme_id, dom.domid(), dom.mode(), dom.root())
        .map_err(|e| err("attach nvme", e))?;
    apply(ctx, &mut cmd, &f)?;
    println!(
        "  {} translated through domain {DOMID}; other devices untranslated (V = 0)",
        Devid(nvme_id)
    );

    let r = nvme_through_domain(
        ctx, &nvme_fn, &mut wbuf, &rbuf, &mut log, &mut ctrl, nvme_id,
    );

    // Teardown even when the I/O failed, so later scenarios run untranslated.
    let first = dom
        .unmap(IOVA_WRITE, XFER as u64)
        .map_err(|e| err("unmap", e))?;
    let second = dom
        .unmap(IOVA_READ, XFER as u64)
        .map_err(|e| err("unmap", e))?;
    let both = merge_or_apply(ctx, &mut cmd, first, second)?;
    apply(ctx, &mut cmd, &both)?;
    let f = dt.detach(&ctx.hal, nvme_id).map_err(|e| err("detach", e))?;
    apply(ctx, &mut cmd, &f)?;
    block_on(ctrl.disable(&ctx.hal), || {}).map_err(|e| err("disable", e))?;
    ensure!(
        !ctrl.control().is_set(Control::IOMMU_EN),
        "CONTROL.IOMMU_EN still set"
    );
    let mut late = 0;
    while let Popped::Event(e) = log.pop(&ctx.hal).map_err(|e| err("event log", e))? {
        println!("  late event: {e}");
        late += 1;
    }
    println!(
        "  IOMMU off; state {:?}, command buffer seq {}, {late} late events",
        ctrl.state(),
        cmd.seq()
    );
    r
}

/// NVMe bring-up and I/O with every DMA address an IOVA of the domain.
fn nvme_through_domain(
    ctx: &mut Ctx,
    func: &crate::bus::Function,
    wbuf: &mut CoherentDma,
    rbuf: &CoherentDma,
    log: &mut EventLog<Mapped, CoherentDma>,
    iommu: &mut Controller<Mapped>,
    id: u16,
) -> Result {
    let regs = bar0(func)?;
    let Some(cfg) =
        nvme::Config::for_pci(PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)))
    else {
        fail!("nvme_id_table does not bind {}", func.bdf);
    };
    let asq = alloc(ctx, 4096)?;
    let acq = alloc(ctx, 4096)?;
    let mut idbuf = alloc(ctx, 4096)?;
    let mut ctrl = nvme::Controller::new(regs, asq, acq, cfg).map_err(|e| err("nvme attach", e))?;
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(|e| err("nvme enable", e))?;
    let ident = block_on(ctrl.identify_controller(&ctx.hal, &mut idbuf), || {})
        .map_err(|e| err("identify", e))?;
    ensure!(&ident.sn[..8] == b"deadbeef", "identify through the domain");
    block_on(ctrl.set_io_queue_count(&ctx.hal, 1), || {}).map_err(|e| err("queues", e))?;
    let geom = ctrl.geometry().with_depth(16);
    let sq = alloc(ctx, geom.sq_bytes())?;
    let cq = alloc(ctx, geom.cq_bytes())?;
    let mut pair = Pair::new(1, sq, cq, regs, &geom).map_err(|e| err("pair", e))?;
    block_on(ctrl.create_io_queue_pair(&ctx.hal, &mut pair, None), || {})
        .map_err(|e| err("create pair", e))?;
    println!("  nvme up behind the IOMMU (admin and I/O queues identity-mapped)");

    for off in (0..XFER).step_by(8) {
        wbuf.write_u64_le(off, 0xa3d1_0000_0000_0000 | (off as u64 * 0x9e37_79b9));
    }
    wbuf.sync_for_device(0, XFER);
    let page = ctrl.page_size();
    let nlb = (XFER / 512) as u32;
    let lba = 96;
    let prps = build_contiguous_prps(
        page,
        hw::BusAddr(IOVA_WRITE),
        XFER,
        None::<&mut CoherentDma>,
    )
    .map_err(|e| err("prps", e))?;
    let w = io(
        ctx,
        &mut pair,
        prps.apply(
            ReadWrite::new(NSID, lba, nlb)
                .write()
                .map_err(|e| err("cmd", e))?,
        ),
        1,
    )?;
    ensure!(
        w.status.is_success(),
        "write via IOVA failed: {:?}",
        w.status
    );
    let prps = build_contiguous_prps(page, hw::BusAddr(IOVA_READ), XFER, None::<&mut CoherentDma>)
        .map_err(|e| err("prps", e))?;
    let r = io(
        ctx,
        &mut pair,
        prps.apply(
            ReadWrite::new(NSID, lba, nlb)
                .read()
                .map_err(|e| err("cmd", e))?,
        ),
        2,
    )?;
    ensure!(
        r.status.is_success(),
        "read via IOVA failed: {:?}",
        r.status
    );
    rbuf.sync_for_cpu(0, XFER);
    for off in (0..XFER).step_by(8) {
        let (a, b) = (wbuf.read_u64_le(off), rbuf.read_u64_le(off));
        if a != b {
            fail!("mismatch at byte {off}: wrote {a:#x}, read {b:#x}");
        }
    }
    println!(
        "  {XFER} bytes written from IOVA {IOVA_WRITE:#x}, read back into IOVA {IOVA_READ:#x}: equal"
    );

    // Nothing the translated I/O did faulted.
    let clean = drain(ctx, log, id)?;
    ensure!(
        clean.n == 0,
        "{} events before the bad read: {:?}",
        clean.n,
        clean.first
    );

    // A read into an IOVA nothing maps: the controller's DMA write faults.
    let prps = build_contiguous_prps(
        page,
        hw::BusAddr(IOVA_UNMAPPED),
        4096,
        None::<&mut CoherentDma>,
    )
    .map_err(|e| err("prps", e))?;
    let bad = io(
        ctx,
        &mut pair,
        prps.apply(
            ReadWrite::new(NSID, lba, 8)
                .read()
                .map_err(|e| err("cmd", e))?,
        ),
        3,
    )?;
    // QEMU's NVMe model completes the command whatever its DMA did; the
    // IOMMU's event log is the evidence.
    println!("  read into {IOVA_UNMAPPED:#x} completed: {:?}", bad.status);
    let got = drain(ctx, log, id)?;
    let Some(first) = got.first else {
        fail!("no event logged for the read into {IOVA_UNMAPPED:#x}");
    };
    println!("  AMD-Vi: {first} (and {} more)", got.n - 1);
    ensure!(
        got.ours == got.n,
        "{} of {} events are not IO_PAGE_FAULTs of {} at {IOVA_UNMAPPED:#x}",
        got.n - got.ours,
        got.n,
        Devid(id)
    );
    // QEMU logs a fault per failed access until the log is full, which
    // stops it: the overflow recovery Linux's interrupt thread runs.
    let irq = iommu.take_irq();
    match iommu.on_irq(&ctx.hal, irq) {
        Escalation::RestartEventLog => {
            let restarted = iommu
                .restart_event_log(&ctx.hal)
                .map_err(|e| err("restart event log", e))?;
            ensure!(restarted, "event log still running after an overflow");
            ensure!(
                iommu.status().is_set(Status::EVT_RUN),
                "event log not running after the restart"
            );
            println!(
                "  event log overflowed ({} events) and was restarted",
                got.n
            );
        }
        Escalation::None => println!("  {} events, no overflow", got.n),
        Escalation::Gone => fail!("IOMMU gone"),
    }

    block_on(ctrl.delete_io_queue_pair(&ctx.hal, &mut pair), || {})
        .map_err(|e| err("delete pair", e))?;
    block_on(ctrl.shutdown(&ctx.hal), || {}).map_err(|e| err("shutdown", e))?;
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(|e| err("re-enable", e))?;
    block_on(ctrl.disable(&ctx.hal), || {}).map_err(|e| err("disable", e))?;
    Ok(())
}

/// What draining the event log found.
struct Drained {
    n: usize,
    /// Events that are `IO_PAGE_FAULT`s of the NVMe function at the
    /// unmapped IOVA.
    ours: usize,
    first: Option<amd_iommu::Event>,
}

fn drain(
    ctx: &Ctx,
    log: &mut EventLog<Mapped, CoherentDma>,
    id: u16,
) -> core::result::Result<Drained, Failure> {
    let mut d = Drained {
        n: 0,
        ours: 0,
        first: None,
    };
    while let Popped::Event(e) = log.pop(&ctx.hal).map_err(|e| err("event log", e))? {
        d.n += 1;
        d.first.get_or_insert(e);
        if let Some(f) = e.fault() {
            // QEMU 11.1 logs the requester's devfn only (`as->devfn`; on bus
            // 0 the whole id) and loses the address (`amdvi_encode_event()`'s
            // `MAKE_64BIT_MASK(64, 64)` is 0), so 0 is accepted for it.
            d.ours += usize::from(
                e.kind == EventKind::IoPageFault
                    && f.device & 0xff == u32::from(id & 0xff)
                    && (f.iova & !0xfff == IOVA_UNMAPPED || f.iova == 0),
            );
        }
    }
    Ok(d)
}
