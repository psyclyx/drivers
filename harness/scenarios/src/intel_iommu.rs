//! Intel VT-d through `halos-intel-iommu` against QEMU's
//! `-device intel-iommu,intremap=off,caching-mode=on` on q35, polled.
//!
//! The crate's "wiring it into a kernel" sequence on real (emulated)
//! hardware, translating one device and leaving every other one working:
//!
//! 1. find the unit the way a kernel does: the ACPI `DMAR` table (RSDP in
//!    the BIOS area → RSDT → `DMAR`), parsed by `wire::dmar`, names the
//!    DRHD register base (`0xfed90000`);
//! 2. handoff, root table, queued invalidation (register-based if the unit
//!    lacks it), the root's flush;
//! 3. a domain for the NVMe controller: the harness's whole DMA region
//!    identity-mapped (its queues and identify buffers live there) plus two
//!    data buffers at IOVAs far above RAM (`0x10_0000_0000`), so data can
//!    only arrive through the translation; every other PCI function gets a
//!    pass-through context entry;
//! 4. translation on; NVMe bring-up, a pattern written from one IOVA and
//!    read back into another, compared;
//! 5. a read into an unmapped IOVA: the unit blocks the DMA and records
//!    a fault (QEMU's NVMe model still completes the command), read back and decoded (source = the NVMe function, the IOVA,
//!    "PTE Write access is not set");
//! 6. teardown: unmap, detach, translation and queued invalidation off, so
//!    every later scenario's DMA is untranslated again.

use core::fmt;
use halos::pure::drivers::{hw, intel_iommu, nvme, nvme_spec};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::time::{s, us};
use halos::pure::drivers::hw::{Bound, DmaBuffer, PciId, PciKey, hal::block_on, wait};
use halos::pure::drivers::intel_iommu::wire::dmar::Dmar;
use halos::pure::drivers::intel_iommu::wire::{ContextEntry, Flush, SourceId};
use halos::pure::drivers::intel_iommu::{Config, Controller, Domain, InvQueue, Perms, RootTable};
use halos::pure::drivers::nvme::prp::build_contiguous_prps;
use halos::pure::drivers::nvme::{Completion, IoQueuePair};
use halos::pure::drivers::nvme_spec::nvm::ReadWrite;

use crate::bus::{FunctionConfig, bar0};
use crate::ctx::{Ctx, DEVICE_QEMU_NVME, VENDOR_REDHAT_QEMU};
use crate::mmio::{Mapped, map};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// The unit's register page.
const REG_LEN: usize = 0x1000;
/// Where the data buffers appear to the NVMe controller: far above the
/// 512 MiB of RAM, so untranslated DMA there would go nowhere.
const IOVA_WRITE: u64 = 0x10_0000_0000;
const IOVA_READ: u64 = 0x10_0001_0000;
/// Mapped nowhere: the fault.
const IOVA_UNMAPPED: u64 = 0x20_0000_0000;
const XFER: usize = 8192;
const NSID: u32 = 1;
const DID: u16 = 2;
const IO_WAIT: Bound = Bound::new(s(5), us(50));

type Pair = IoQueuePair<Mapped, CoherentDma>;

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

/// The ACPI `DMAR` table: the RSDP in the BIOS read-only area
/// (`0xe0000..0x100000`, 16-byte aligned, "RSD PTR "), its RSDT, the entry
/// whose signature is `DMAR`.
fn find_dmar() -> Option<&'static [u8]> {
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
            if &h[..4] == b"DMAR" {
                let l = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
                return Some(phys(table, l));
            }
        }
        None
    }
}

/// The unit's flushes go through the queue when there is one.
fn apply(
    ctx: &Ctx,
    ctrl: &mut Controller<Mapped>,
    q: &mut Option<InvQueue<Mapped, CoherentDma>>,
    f: Flush,
) -> core::result::Result<(), Failure> {
    match q.as_mut() {
        Some(q) => block_on(ctrl.invalidate_queued(&ctx.hal, q, f), || {}),
        None => block_on(ctrl.invalidate(&ctx.hal, f), || {}),
    }
    .map_err(|e| err("invalidate", e))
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

/// Bring the unit up, translate the NVMe controller's DMA through a
/// domain, provoke and decode a fault, turn translation off again.
pub fn translate_nvme(ctx: &mut Ctx) -> Result {
    let Some(table) = find_dmar() else {
        skip!("no ACPI DMAR table (QEMU needs -device intel-iommu)");
    };
    let dmar = Dmar::parse(table).map_err(|e| err("DMAR", e))?;
    let Some(drhd) = dmar.units().next() else {
        fail!("DMAR table has no DRHD");
    };
    println!(
        "  DMAR: host address width {}, flags {:#x}, DRHD {:#x} ({} B, include-all {})",
        dmar.host_address_width(),
        dmar.flags(),
        drhd.address,
        drhd.register_bytes(),
        drhd.include_all()
    );
    let Some(nvme_fn) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME))
        .copied()
    else {
        skip!("no NVMe controller to translate");
    };
    let nvme_sid = SourceId::new(nvme_fn.bdf.bus, nvme_fn.bdf.dev, nvme_fn.bdf.func);

    // SAFETY: the DRHD's register page, in the boot page tables' uncached
    // identity map (everything from 2 GiB up); only this scenario touches it.
    let regs = unsafe { map("intel-iommu", drhd.address as usize as *mut u8, REG_LEN) };
    let keys = ctx
        .pci
        .iter()
        .map(|f| PciKey::read_from(&FunctionConfig::new(&ctx.cfg, f.bdf)));
    let cfg = Config::for_platform(keys);
    let mut ctrl = Controller::new(regs, cfg).map_err(|e| err("attach", e))?;
    let caps = *ctrl.caps();
    println!(
        "  VT-d {}.{}: MGAW {} SAGAW {:#x} -> {} levels, CM {}, QI {}, PT {}, PSI {} (MAMV {}), large pages {:#b}, {} fault records at {:#x}, quirks {:?}",
        caps.version().0,
        caps.version().1,
        caps.mgaw(),
        caps.sagaw(),
        ctrl.agaw().levels(),
        caps.caching_mode(),
        caps.queued_invalidation(),
        caps.pass_through(),
        caps.psi(),
        caps.max_amask(),
        caps.large_pages(),
        caps.num_fault_regs(),
        caps.fault_reg_offset(),
        cfg.quirks
    );
    block_on(ctrl.handoff(&ctx.hal), || {}).map_err(|e| err("handoff", e))?;
    let unit = ctrl.unit();

    let mut root = RootTable::new(alloc(ctx, 4 * 4096)?).map_err(|e| err("root table", e))?;
    let mut q = if caps.queued_invalidation() {
        let ring = alloc(ctx, 4096)?;
        let status = alloc(ctx, 4096)?;
        let mut q =
            InvQueue::new(regs, ring, status, &unit, cfg.timeouts).map_err(|e| err("queue", e))?;
        block_on(ctrl.enable_queue(&ctx.hal, &mut q), || {}).map_err(|e| err("QIE", e))?;
        Some(q)
    } else {
        None
    };
    let f = block_on(ctrl.set_root_table(&ctx.hal, &root), || {}).map_err(|e| err("SRTP", e))?;
    apply(ctx, &mut ctrl, &mut q, f)?;
    println!(
        "  root table at {:#x}, {} invalidation",
        root.bus_addr().0,
        if q.is_some() { "queued" } else { "register" }
    );

    // The NVMe controller's domain: identity over the harness's DMA region
    // (large pages where the unit has them), the data buffers at high IOVAs.
    let mut dom = Domain::new(alloc(ctx, 16 * 4096)?, DID, &unit).map_err(|e| err("domain", e))?;
    let mut wbuf = alloc(ctx, XFER)?;
    let rbuf = alloc(ctx, XFER)?;
    let two_mb = 2u64 << 20;
    let lo = ctx.dma.start() as u64 & !(two_mb - 1);
    let hi = (ctx.dma.end() as u64).next_multiple_of(two_mb);
    let mut f = dom
        .map(&ctx.hal, lo, lo, hi - lo, Perms::RW)
        .map_err(|e| err("identity map", e))?;
    for (iova, buf) in [(IOVA_WRITE, &wbuf), (IOVA_READ, &rbuf)] {
        let g = dom
            .map(&ctx.hal, iova, buf.bus_addr().0, XFER as u64, Perms::RW)
            .map_err(|e| err("map", e))?;
        f = f.merge(g, &caps);
    }
    apply(ctx, &mut ctrl, &mut q, f)?;
    println!(
        "  domain {DID}: {:#x}..{:#x} identity, {IOVA_WRITE:#x} -> {:#x}, {IOVA_READ:#x} -> {:#x}; {} of {} table pages",
        lo,
        hi,
        wbuf.bus_addr().0,
        rbuf.bus_addr().0,
        dom.table_pages().0,
        dom.table_pages().1
    );
    let t = dom
        .translate(IOVA_READ + 0x123)
        .map_err(|e| err("walk", e))?;
    ensure!(
        t.map(|t| t.pa) == Some(rbuf.bus_addr().0 + 0x123),
        "software walk disagrees: {t:?}"
    );

    // Context entries: NVMe into the domain, everything else pass-through.
    let f = root
        .attach(&ctx.hal, &unit, nvme_sid, dom.context_entry())
        .map_err(|e| err("attach nvme", e))?;
    apply(ctx, &mut ctrl, &mut q, f)?;
    let mut others = 0;
    if let Some(max) = caps.max_agaw().filter(|_| caps.pass_through()) {
        let pt = ContextEntry::pass_through(intel_iommu::wire::caps::FLPT_DEFAULT_DID, max);
        let mut f = Flush::NONE;
        for func in ctx.pci.iter() {
            let sid = SourceId::new(func.bdf.bus, func.bdf.dev, func.bdf.func);
            if sid == nvme_sid {
                continue;
            }
            let g = root
                .attach(&ctx.hal, &unit, sid, pt)
                .map_err(|e| err("attach pass-through", e))?;
            f = f.merge(g, &caps);
            others += 1;
        }
        apply(ctx, &mut ctrl, &mut q, f)?;
    }
    println!("  {nvme_sid} translated, {others} other functions pass through");

    block_on(ctrl.enable_translation(&ctx.hal), || {}).map_err(|e| err("TE", e))?;
    ensure!(
        ctrl.gsts().is_set(intel_iommu::regs::Gsts::TES),
        "GSTS.TES clear"
    );
    println!("  translation enabled");

    let r = nvme_through_domain(ctx, &nvme_fn, &mut wbuf, &rbuf, &ctrl, nvme_sid);

    // Teardown even when the I/O failed, so later scenarios run untranslated.
    let mut f = dom
        .unmap(IOVA_WRITE, XFER as u64)
        .map_err(|e| err("unmap", e))?;
    f = f.merge(
        dom.unmap(IOVA_READ, XFER as u64)
            .map_err(|e| err("unmap", e))?,
        &caps,
    );
    f = f.merge(root.detach(nvme_sid).map_err(|e| err("detach", e))?, &caps);
    apply(ctx, &mut ctrl, &mut q, f)?;
    block_on(ctrl.disable_translation(&ctx.hal), || {}).map_err(|e| err("TE off", e))?;
    if q.is_some() {
        block_on(ctrl.disable_queue(&ctx.hal), || {}).map_err(|e| err("QIE off", e))?;
    }
    ensure!(
        !ctrl.gsts().is_set(intel_iommu::regs::Gsts::TES),
        "GSTS.TES still set"
    );
    let stray = ctrl.take_faults();
    for f in stray.faults() {
        println!("  late fault: {f}");
    }
    println!(
        "  translation and queued invalidation off; state {:?}",
        ctrl.state()
    );
    r
}

/// NVMe bring-up and I/O with every DMA address an IOVA of the domain.
fn nvme_through_domain(
    ctx: &mut Ctx,
    func: &crate::bus::Function,
    wbuf: &mut CoherentDma,
    rbuf: &CoherentDma,
    iommu: &Controller<Mapped>,
    sid: SourceId,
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
    let id = block_on(ctrl.identify_controller(&ctx.hal, &mut idbuf), || {})
        .map_err(|e| err("identify", e))?;
    ensure!(&id.sn[..8] == b"deadbeef", "identify through the domain");
    block_on(ctrl.set_io_queue_count(&ctx.hal, 1), || {}).map_err(|e| err("queues", e))?;
    let geom = ctrl.geometry().with_depth(16);
    let sq = alloc(ctx, geom.sq_bytes())?;
    let cq = alloc(ctx, geom.cq_bytes())?;
    let mut pair = Pair::new(1, sq, cq, regs, &geom).map_err(|e| err("pair", e))?;
    block_on(ctrl.create_io_queue_pair(&ctx.hal, &mut pair, None), || {})
        .map_err(|e| err("create pair", e))?;
    println!("  nvme up behind the IOMMU (admin and I/O queues identity-mapped)");

    for off in (0..XFER).step_by(8) {
        wbuf.write_u64_le(off, 0x5a5a_0000_0000_0000 | (off as u64 * 0x9e37_79b9));
    }
    wbuf.sync_for_device(0, XFER);
    let page = ctrl.page_size();
    let nlb = (XFER / 512) as u32;
    let lba = 64;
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
    // unit's fault record is the evidence.
    println!("  read into {IOVA_UNMAPPED:#x} completed: {:?}", bad.status);
    let irq = iommu.take_faults();
    let mut seen = false;
    for f in irq.faults() {
        println!("  DMAR fault: {f}");
        seen |= f.source == sid && f.addr == IOVA_UNMAPPED;
    }
    ensure!(
        seen,
        "no fault recorded for {sid} at {IOVA_UNMAPPED:#x} (FSTS {:#x})",
        irq.status.0
    );
    let (text, _) =
        intel_iommu::wire::fault::fault_reason(intel_iommu::wire::fault::reason::NO_WRITE);
    ensure!(
        irq.faults()
            .any(|f| f.reason == intel_iommu::wire::fault::reason::NO_WRITE),
        "expected reason 0x05 ({text})"
    );

    block_on(ctrl.delete_io_queue_pair(&ctx.hal, &mut pair), || {})
        .map_err(|e| err("delete pair", e))?;
    block_on(ctrl.shutdown(&ctx.hal), || {}).map_err(|e| err("shutdown", e))?;
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(|e| err("re-enable", e))?;
    block_on(ctrl.disable(&ctx.hal), || {}).map_err(|e| err("disable", e))?;
    Ok(())
}
