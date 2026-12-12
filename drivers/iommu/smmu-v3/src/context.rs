//! A stage-1 domain with its own context descriptor, attachable through
//! the shared [`iommu::Attach`] contract.
//!
//! Linux gives each master a CD table and writes the domain's CD into
//! descriptor 0 of every attached master's table
//! (`arm_smmu_attach_dev()`, `arm_smmu_write_cd_entry()`). Without
//! SubstreamIDs a master's table holds only that one descriptor, so here
//! the domain carries a one-descriptor table and every STE attached to it
//! points there (an STE's `S1ContextPtr` may be shared, IHI 0070 §5.2).
//! The descriptor never changes after [`S1Context::new`] (the ASID and
//! the tables are fixed), so no `CFGI_CD` is ever owed, and attaching is
//! one STE write. A master that needs substreams, or its own CD table,
//! uses [`CdTable`] and [`StreamTable::write_ste`] directly.

use hw::{Barrier, DmaBuffer, Hal, Mmio};
use iommu::Prot;

use crate::caps::Caps;
use crate::cdtab::CdTable;
use crate::domain::{Domain, Flush};
use crate::error::{Error, Result};
use crate::queue::CmdQueue;
use crate::strtab::StreamTable;
use crate::wire::Ste;
use crate::wire::ste::{S1Dss, StreamOpts};

/// A stage-1 [`Domain`] and the CD table its STEs point at.
#[derive(Debug)]
pub struct S1Context<D, const N: usize> {
    dom: Domain<D, N>,
    cdt: CdTable<D>,
    opts: StreamOpts,
}

impl<D: DmaBuffer, const N: usize> S1Context<D, N> {
    /// Wrap `dom` with a one-descriptor CD table in `cd_mem` (64 bytes,
    /// 64-byte aligned) holding the domain's CD (`arm_smmu_make_s1_cd()`).
    /// No STE points at the table yet, so the descriptor is stored
    /// without invalidation; [`StreamTable::write_ste`]'s fence publishes
    /// it before the first STE that does.
    pub fn new(dom: Domain<D, N>, cd_mem: D, caps: &Caps) -> Result<Self> {
        let mut cdt = CdTable::new(cd_mem, 0)?;
        cdt.preset(0, &dom.cd())?;
        Ok(Self {
            dom,
            cdt,
            opts: caps.stream_opts(),
        })
    }

    /// The domain.
    pub const fn domain(&self) -> &Domain<D, N> {
        &self.dom
    }

    /// The domain, to map and unmap.
    pub fn domain_mut(&mut self) -> &mut Domain<D, N> {
        &mut self.dom
    }

    /// The STE that attaches a StreamID here (`arm_smmu_make_cdtable_ste()`
    /// with `S1DSS = SSID0`, no ATS).
    #[must_use]
    pub fn ste(&self) -> Ste {
        Ste::cdtable(self.cdt.ptr(), S1Dss::Ssid0, false, &self.opts)
    }

    /// Give the domain and the CD table back. No STE may point here any
    /// more.
    pub fn into_parts(self) -> (Domain<D, N>, CdTable<D>) {
        (self.dom, self.cdt)
    }
}

impl<D: DmaBuffer, const N: usize> iommu::Domain for S1Context<D, N> {
    type Error = Error;
    type Flush = Flush;

    #[inline]
    fn page_sizes(&self) -> iommu::PageSizes {
        iommu::Domain::page_sizes(&self.dom)
    }
    #[inline]
    fn iova_bits(&self) -> u8 {
        iommu::Domain::iova_bits(&self.dom)
    }
    #[inline]
    fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        iommu::Domain::map(&mut self.dom, b, iova, pa, len, prot)
    }
    #[inline]
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        self.dom.unmap(iova, len)
    }
    #[inline]
    fn flushed(&mut self, flush: Flush) {
        self.dom.flushed(flush);
    }
    #[inline]
    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        iommu::Domain::iova_to_phys(&self.dom, iova)
    }
}

/// Attach and detach through the stream table: one hitless STE update
/// (`arm_smmu_write_ste()`, `CFGI_STE` + `CMD_SYNC` per step) to the
/// context's STE, or to an abort STE (Linux's blocking domain).
impl<D, D2, M, D3, const L2: usize, const N: usize> iommu::Attach<S1Context<D2, N>, CmdQueue<M, D3>>
    for StreamTable<D, L2>
where
    D: DmaBuffer,
    D2: DmaBuffer,
    M: Mmio,
    D3: DmaBuffer,
{
    /// The StreamID.
    type Device = u32;
    type Error = Error;

    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut CmdQueue<M, D3>,
        sid: u32,
        ctx: &S1Context<D2, N>,
    ) -> Result<()> {
        self.write_ste(hal, q, sid, &ctx.ste()).await
    }

    async fn detach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut CmdQueue<M, D3>,
        sid: u32,
    ) -> Result<()> {
        self.write_ste(hal, q, sid, &Ste::abort()).await
    }
}
