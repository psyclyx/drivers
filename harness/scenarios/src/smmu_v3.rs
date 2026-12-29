//! The Arm SMMUv3 through `halos-smmu-v3` against QEMU's `-M virt,iommu=smmuv3`.
//!
//! QEMU puts the SMMU (`VIRT_SMMU`, 128 KiB at `0x09050000`) in front of
//! the whole PCIe root complex; it comes out of reset disabled, so every
//! other scenario's DMA passes through untranslated. This scenario:
//!
//! 1. brings the SMMU up the way Linux's `arm_smmu_device_reset()` does,
//!    with a two-level stream table whose level-2 tables (one per PCI bus
//!    on the machine) are all bypass STEs, so every other device keeps
//!    working while translation is on;
//! 2. attaches the NVMe controller's StreamID (its routing id) to a
//!    stage-1 domain, maps every buffer `halos-nvme` uses at IOVAs far from
//!    their physical addresses, and runs `halos-nvme` on those IOVAs:
//!    enable, identify (the serial must read back `deadbeef`), one I/O
//!    queue pair, an 8 KiB write and read back compared byte for byte;
//! 3. unmaps the identify buffer, invalidates its TLB entry, identifies
//!    again: the command fails, and the SMMU's `F_TRANSLATION` record is
//!    popped from the event queue and decoded (StreamID and IOVA checked);
//! 4. puts NVMe's STE back to bypass and disables the SMMU, leaving the
//!    machine as it found it (the NVMe controller disabled, as the `nvme`
//!    scenario leaves it).
//!
//! Polled throughout: the SMMU's wired interrupts are never enabled at the
//! GIC.

use core::fmt;
use halos::pure::drivers::{hw, nvme, nvme_spec, pci, smmu_v3};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::time::{s, us};
use halos::pure::drivers::hw::{Bound, BusAddr, DmaBuffer, Mmio, PciId, PciKey, wait};
use halos::pure::drivers::iommu::Prot;
use halos::pure::drivers::nvme::prp::build_contiguous_prps;
use halos::pure::drivers::nvme::{Completion, IoQueuePair};
use halos::pure::drivers::nvme_spec::nvm::ReadWrite;
use halos::pure::drivers::smmu_v3::wire::ste::S1Dss;
use halos::pure::drivers::smmu_v3::{
    CdTable, CmdQueue, Config, Controller, Domain, DomainConfig, EventId, EventQueue, Firmware,
    Ste, StreamTable,
};

use crate::bus::{FunctionConfig, bar0};
use crate::ctx::{Ctx, DEVICE_QEMU_NVME, VENDOR_REDHAT_QEMU};
use crate::mmio::{Mapped, map};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// `VIRT_SMMU`: base and size (two 64 KiB register pages).
const SMMU_BASE: usize = 0x0905_0000;
const SMMU_LEN: usize = 0x2_0000;
/// Where the NVMe buffers appear to the device: above the 512 MiB of RAM
/// and far from any physical address, so an untranslated access misses.
const IOVA_BASE: u64 = 0x1_0000_0000;
/// Bytes written and read back through the I/O queue pair.
const XFER: usize = 8192;
/// Namespace QEMU attaches the drive to.
const NSID: u32 = 1;
/// An I/O completion's bound.
const IO_WAIT: Bound = Bound::new(s(5), us(50));
/// Level-2 stream tables the scenario can install (one per PCI bus).
const MAX_BUSES: usize = 8;
/// Table pages per domain (root included).
const DOMAIN_PAGES: usize = 8;

type Smmu = Controller<Mapped>;
type Table = StreamTable<CoherentDma, MAX_BUSES>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn alloc(ctx: &mut Ctx, len: usize, align: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc(len, align).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// A buffer the CPU reaches at its physical address and the device at an
/// IOVA: what an embedder hands a driver once it has mapped the buffer.
struct Iova<D> {
    inner: D,
    iova: u64,
}

impl<D: DmaBuffer> DmaBuffer for Iova<D> {
    fn bus_addr(&self) -> BusAddr {
        BusAddr(self.iova)
    }
    fn len(&self) -> usize {
        self.inner.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.inner.read_bytes(offset, dst);
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.inner.write_bytes(offset, src);
    }
    fn sync_for_device(&self, offset: usize, len: usize) {
        self.inner.sync_for_device(offset, len);
    }
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        self.inner.sync_for_cpu(offset, len);
    }
    fn read_u16_le(&self, offset: usize) -> u16 {
        self.inner.read_u16_le(offset)
    }
    fn read_u32_le(&self, offset: usize) -> u32 {
        self.inner.read_u32_le(offset)
    }
    fn read_u64_le(&self, offset: usize) -> u64 {
        self.inner.read_u64_le(offset)
    }
    fn write_u16_le(&mut self, offset: usize, v: u16) {
        self.inner.write_u16_le(offset, v);
    }
    fn write_u32_le(&mut self, offset: usize, v: u32) {
        self.inner.write_u32_le(offset, v);
    }
    fn write_u64_le(&mut self, offset: usize, v: u64) {
        self.inner.write_u64_le(offset, v);
    }
}

/// The IOVA allocator of this scenario: a bump pointer, page granular.
struct IovaSpace {
    next: u64,
}

impl IovaSpace {
    /// Allocate `len` bytes of RAM and map it at the next IOVA.
    fn map(
        &mut self,
        ctx: &mut Ctx,
        dom: &mut Domain<CoherentDma, DOMAIN_PAGES>,
        len: usize,
    ) -> core::result::Result<Iova<CoherentDma>, Failure> {
        let len = len.next_multiple_of(4096);
        let inner = alloc(ctx, len, 4096)?;
        let iova = self.next;
        self.next += len as u64;
        dom.map(
            &ctx.hal,
            iova,
            inner.bus_addr().0,
            len as u64,
            Prot::READ | Prot::WRITE | Prot::CACHE,
        )
        .map_err(err)?;
        Ok(Iova { inner, iova })
    }
}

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
        f.write_str("an I/O completion through the SMMU")
    }
}

type Pair = IoQueuePair<Mapped, Iova<CoherentDma>>;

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
    .map_err(|t| Failure::new(false, format_args!("no completion for cid {cid}: {t}")))?;
    ensure!(got.cid == cid, "completion cid {} for cid {cid}", got.cid);
    ensure!(
        got.status.is_success(),
        "command {cid} failed: {:?}",
        got.status
    );
    Ok(got)
}

/// Bring up, translate NVMe through a stage-1 domain, provoke and decode
/// a translation fault, put everything back.
pub fn translate_nvme(ctx: &mut Ctx) -> Result {
    // SAFETY: VIRT_SMMU is device memory (the MMU is off), this is its
    // only mapping, and the scenarios run one at a time.
    let regs = unsafe { map("smmu-v3", SMMU_BASE as *mut u8, SMMU_LEN) };
    let idr0 = regs.read32(0);
    if idr0 == 0 || idr0 == u32::MAX {
        skip!("no SMMUv3 at {SMMU_BASE:#x} (IDR0 {idr0:#x}): run with -M virt,iommu=smmuv3");
    }
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME))
        .copied()
    else {
        skip!("no NVMe controller to translate");
    };
    let sid = u32::from(func.bdf.rid());

    // Attach. QEMU's virt DT marks the SMMU dma-coherent.
    let cfg = Config::for_firmware(&Firmware {
        coherent: true,
        ..Firmware::default()
    });
    let mut smmu = Smmu::new(regs, cfg).map_err(err)?;
    let caps = *smmu.caps();
    println!(
        "  IDR0 {idr0:#010x} IDR1 {:#010x} IDR3 {:#010x} IDR5 {:#010x} IIDR {:#010x}",
        regs.read32(4),
        regs.read32(0xc),
        regs.read32(0x14),
        regs.read32(0x18)
    );
    println!(
        "  caps: sid {} ssid {} bits, cmdq 2^{} evtq 2^{}, asid {} oas {}, features {:?}",
        caps.sid_bits,
        caps.ssid_bits,
        caps.cmdq_shift,
        caps.evtq_shift,
        caps.asid_bits,
        caps.oas,
        caps.features
    );

    let cmdq_mem = alloc(ctx, 4096, 4096)?;
    let evtq_mem = alloc(ctx, 4096, 4096)?;
    let mut cmdq = CmdQueue::new(regs, cmdq_mem, &caps, cfg.timeouts.sync).map_err(err)?;
    let mut evtq = EventQueue::new(regs, evtq_mem, &caps).map_err(err)?;

    // A two-level stream table: bypass for every bus with a function on it.
    let l1 = alloc(ctx, 2048, 2048)?;
    let mut st = Table::two_level(l1, &caps, caps.sid_bits).map_err(err)?;
    let bypass = Ste::bypass(&caps.stream_opts());
    let mut buses = [false; 256];
    for f in ctx.pci.iter() {
        buses[usize::from(f.bdf.bus)] = true;
    }
    for bus in (0..256u32).filter(|b| buses[*b as usize]) {
        let l2 = alloc(ctx, 16384, 16384)?;
        st.add_l2(&ctx.hal, bus, l2, &bypass).map_err(err)?;
    }

    let t0 = ctx.hal.now();
    block_on(smmu.enable(&ctx.hal, &mut cmdq, &mut evtq, &st), || {}).map_err(err)?;
    println!(
        "  enabled in {:?}: {} StreamID bits, 2-level table, every StreamID bypassed",
        ctx.hal.now() - t0,
        st.log2size()
    );

    let r = translate(ctx, &mut cmdq, &mut evtq, &mut st, &caps, sid, &func);

    // Put everything back even when the translation half failed.
    let back = block_on(st.write_ste(&ctx.hal, &mut cmdq, sid, &bypass), || {});
    let off = block_on(smmu.disable(&ctx.hal), || {});
    println!(
        "  NVMe StreamID back to bypass, SMMU disabled: state {:?}",
        smmu.state()
    );
    r?;
    back.map_err(err)?;
    off.map_err(err)?;
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn translate(
    ctx: &mut Ctx,
    cmdq: &mut CmdQueue<Mapped, CoherentDma>,
    evtq: &mut EventQueue<Mapped, CoherentDma>,
    st: &mut Table,
    caps: &smmu_v3::Caps,
    sid: u32,
    func: &pci::Function,
) -> Result {
    // A stage-1 domain for the NVMe controller.
    let root = alloc(ctx, 4096, 4096)?;
    let mut dom: Domain<CoherentDma, DOMAIN_PAGES> =
        Domain::new(root, DomainConfig::s1(caps, 1).map_err(err)?).map_err(err)?;
    for _ in 1..DOMAIN_PAGES {
        let p = alloc(ctx, 4096, 4096)?;
        if dom.give(p).is_err() {
            fail!("domain refused a table page");
        }
    }
    let mut cdt = CdTable::new(alloc(ctx, 64, 64)?, 0).map_err(err)?;
    block_on(cdt.write_cd(&ctx.hal, cmdq, &[sid], 0, &dom.cd()), || {}).map_err(err)?;
    let ste = Ste::cdtable(cdt.ptr(), S1Dss::Ssid0, false, &caps.stream_opts());
    block_on(st.write_ste(&ctx.hal, cmdq, sid, &ste), || {}).map_err(err)?;
    println!(
        "  {} (StreamID {sid:#x}) attached: ASID 1, TTB0 {:#x}",
        func.bdf,
        dom.ttbr()
    );

    // halos-nvme on IOVAs only.
    let mut space = IovaSpace { next: IOVA_BASE };
    let regs = bar0(func)?;
    let Some(ncfg) =
        nvme::Config::for_pci(PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)))
    else {
        fail!("nvme_id_table does not bind {}", func.bdf);
    };
    let asq = space.map(ctx, &mut dom, 4096)?;
    let acq = space.map(ctx, &mut dom, 4096)?;
    let mut idbuf = space.map(ctx, &mut dom, 4096)?;
    println!(
        "  admin SQ at IOVA {:#x} (PA {:#x}), CQ at {:#x}, identify at {:#x}",
        asq.iova,
        asq.inner.bus_addr().0,
        acq.iova,
        idbuf.iova
    );
    let mut ctrl = nvme::Controller::new(regs, asq, acq, ncfg).map_err(err)?;
    block_on(ctrl.enable(&ctx.hal), || {}).map_err(err)?;
    let id = block_on(ctrl.identify_controller(&ctx.hal, &mut idbuf), || {}).map_err(err)?;
    let sn = core::str::from_utf8(&id.sn).unwrap_or("?").trim_end();
    println!(
        "  identify through the SMMU: serial '{sn}', model '{}'",
        core::str::from_utf8(&id.mn).unwrap_or("?").trim_end()
    );
    ensure!(
        sn == "deadbeef",
        "serial '{sn}' read through the SMMU, want 'deadbeef'"
    );
    block_on(ctrl.set_io_queue_count(&ctx.hal, 1), || {}).map_err(err)?;
    let ns = block_on(ctrl.identify_namespace(&ctx.hal, NSID, &mut idbuf), || {}).map_err(err)?;
    let Some(block) = ns.block_size() else {
        fail!("namespace {NSID} has no usable LBA format");
    };

    let geom = ctrl.geometry().with_depth(64);
    let sq = space.map(ctx, &mut dom, geom.sq_bytes())?;
    let cq = space.map(ctx, &mut dom, geom.cq_bytes())?;
    let mut pair = Pair::new(1, sq, cq, regs, &geom).map_err(err)?;
    block_on(ctrl.create_io_queue_pair(&ctx.hal, &mut pair, None), || {}).map_err(err)?;

    let mut wbuf = space.map(ctx, &mut dom, XFER)?;
    let rbuf = space.map(ctx, &mut dom, XFER)?;
    for off in (0..XFER).step_by(8) {
        wbuf.write_u64_le(
            off,
            (off as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ 0x5a5a,
        );
    }
    wbuf.sync_for_device(0, XFER);
    let nlb = (XFER / block as usize) as u32;
    let page = ctrl.page_size();
    let lba = 64;
    let prps = build_contiguous_prps(page, wbuf.bus_addr(), XFER, None::<&mut CoherentDma>)
        .map_err(err)?;
    io(
        ctx,
        &mut pair,
        prps.apply(ReadWrite::new(NSID, lba, nlb).write().map_err(err)?),
        1,
    )?;
    let prps = build_contiguous_prps(page, rbuf.bus_addr(), XFER, None::<&mut CoherentDma>)
        .map_err(err)?;
    io(
        ctx,
        &mut pair,
        prps.apply(ReadWrite::new(NSID, lba, nlb).read().map_err(err)?),
        2,
    )?;
    rbuf.sync_for_cpu(0, XFER);
    for off in (0..XFER).step_by(8) {
        let (a, b) = (wbuf.read_u64_le(off), rbuf.read_u64_le(off));
        ensure!(
            a == b,
            "byte {off}: wrote {a:#x}, read {b:#x} through the SMMU"
        );
    }
    println!(
        "  wrote and read back {XFER} B at LBA {lba} via IOVAs {:#x}/{:#x}: equal",
        wbuf.iova, rbuf.iova
    );
    ensure!(
        evtq.pop(&ctx.hal).map_err(err)?.is_none(),
        "unexpected SMMU event during clean I/O"
    );

    // Provoke a fault: unmap the identify buffer, invalidate, identify again.
    let f = dom.unmap(idbuf.iova, 4096).map_err(err)?;
    block_on(cmdq.invalidate(&ctx.hal, &f.request), || {}).map_err(err)?;
    dom.flushed(f);
    let r = block_on(ctrl.identify_controller(&ctx.hal, &mut idbuf), || {});
    println!(
        "  identify after unmapping its buffer: {}",
        match &r {
            Ok(_) => "succeeded (!)",
            Err(_) => "failed, as it must",
        }
    );
    ensure!(
        r.is_err(),
        "identify into an unmapped IOVA succeeded: the TLB was not invalidated"
    );
    let mut seen = 0;
    let mut matched = false;
    while let Some(e) = evtq.pop(&ctx.hal).map_err(err)? {
        if seen == 0 {
            println!("  first {e}");
        }
        matched |= e.id == EventId::Translation
            && e.sid == sid
            && e.iova & !0xfff == idbuf.iova
            && !e.read;
        seen += 1;
    }
    println!("  {seen} event records (QEMU reports each 4-byte chunk of the failed write)");
    let lost = evtq.take_overflow();
    ensure!(
        matched,
        "no F_TRANSLATION for StreamID {sid:#x} at IOVA {:#x} ({seen} events)",
        idbuf.iova
    );
    ensure!(!lost, "event queue overflowed");

    // Leave NVMe stopped and its pair torn down, as the nvme scenario does.
    block_on(ctrl.disable(&ctx.hal), || {}).map_err(err)?;
    pair.reset();
    let (_sq, _cq) = pair.into_buffers();
    println!(
        "  NVMe disabled; {} table pages spare, {} stale",
        dom.spare_pages(),
        dom.stale_pages()
    );
    Ok(())
}
