//! SMMUv3 stage-1 domain and context descriptor. Page allocation,
//! transactional map and unmap, and walk-cache retirement are shared
//! with SMMUv2 in [`iommu::arm`]. After unmapping, pass the request to
//! [`crate::CmdQueue::invalidate`] before calling [`Domain::flushed`].
use crate::caps::{Caps, Features};
use crate::error::{Invalid, Result, Unsupported};
use crate::wire::{Cd, Pte};
use hw::{Barrier, DmaBuffer};
use iommu::{Prot, arm};

pub use arm::{Flush, MAX_PAGES};

impl From<arm::Invalid> for Invalid {
    fn from(e: arm::Invalid) -> Self {
        match e {
            arm::Invalid::BufferTooSmall { need, have } => Self::BufferTooSmall { need, have },
            arm::Invalid::BufferMisaligned { align } => Self::BufferMisaligned { align },
            arm::Invalid::Ias { ias } => Self::Ias { ias },
            arm::Invalid::Oas { oas } => Self::Oas { oas },
            arm::Invalid::Unaligned { addr } => Self::Unaligned { addr },
            arm::Invalid::OutOfRange { addr } => Self::OutOfRange { addr },
            arm::Invalid::NoAccess => Self::NoAccess,
            arm::Invalid::Mapped { iova } => Self::Mapped { iova },
            arm::Invalid::NotMapped { iova } => Self::NotMapped { iova },
            arm::Invalid::PartialBlock { iova } => Self::PartialBlock { iova },
            arm::Invalid::NoTablePages { need } => Self::NoTablePages { need },
        }
    }
}

/// What a stage-1 domain is built for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DomainConfig {
    /// The address space id (Linux allocates from 1; 0 is fine too).
    pub asid: u16,
    /// Input (IOVA) address bits.
    pub ias: u8,
    /// Output (physical) address bits.
    pub oas: u8,
    /// The SMMU walks coherently (`ARM_SMMU_FEAT_COHERENCY`): cacheable,
    /// inner-shareable walks.
    pub coherent_walk: bool,
}

impl DomainConfig {
    /// `arm_smmu_domain_finalise()` for a stage-1 domain on `caps` with
    /// `asid` (`IDR0.ASID16` decides how wide it may be).
    pub fn s1(caps: &Caps, asid: u16) -> Result<Self> {
        if !caps.features.contains(Features::TRANS_S1) {
            return Err(Unsupported::NoStage1.into());
        }
        if !caps.has_4k() {
            return Err(Unsupported::NoGranule4K.into());
        }
        if caps.asid_bits < 16 && asid >> caps.asid_bits != 0 {
            return Err(Invalid::Asid { asid }.into());
        }
        Ok(Self {
            asid,
            ias: caps.s1_ias(),
            oas: caps.s1_oas(),
            coherent_walk: caps.features.contains(Features::COHERENCY),
        })
    }
}

/// A stage-1 domain.
#[derive(Debug)]
pub struct Domain<D, const N: usize> {
    cfg: DomainConfig,
    tables: arm::Domain<D, N>,
}
impl<D: DmaBuffer, const N: usize> Domain<D, N> {
    /// An empty domain backed by a 4 KiB page. The root is zeroed here.
    pub fn new(root: D, cfg: DomainConfig) -> Result<Self> {
        let DomainConfig {
            asid,
            ias,
            oas,
            coherent_walk,
        } = cfg;
        let tables = arm::Domain::new(
            root,
            arm::DomainConfig {
                asid,
                ias,
                oas,
                coherent_walk,
            },
        )
        .map_err(Invalid::from)?;
        Ok(Self { cfg, tables })
    }
    /// Supply another table page or get it back on failure.
    pub fn give(&mut self, page: D) -> core::result::Result<(), D> {
        self.tables.give(page)
    }
    /// Pages available for mapping.
    #[must_use]
    pub const fn spare_pages(&self) -> u32 {
        self.tables.spare_pages()
    }
    /// Pages still waiting for an invalidation.
    #[must_use]
    pub const fn stale_pages(&self) -> u32 {
        self.tables.stale_pages()
    }
    /// The domain configuration.
    #[must_use]
    pub const fn config(&self) -> &DomainConfig {
        &self.cfg
    }
    /// The root table's bus address.
    #[must_use]
    pub fn ttbr(&self) -> u64 {
        self.tables.ttbr()
    }
    /// Stage-1 context descriptor (`arm_smmu_make_s1_cd()`).
    #[must_use]
    pub fn cd(&self) -> Cd {
        Cd::s1(
            self.cfg.asid,
            self.tables.tcr(),
            self.ttbr(),
            arm::MAIR,
            false,
        )
    }
    /// Map the whole range atomically using the largest suitable pages.
    pub fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        perms: Prot,
    ) -> Result<()> {
        self.tables
            .map(b, iova, pa, len, perms)
            .map_err(|e| Invalid::from(e).into())
    }
    /// Remove the whole range. Issue the returned invalidation before reuse.
    pub fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        self.tables
            .unmap(iova, len)
            .map_err(|e| Invalid::from(e).into())
    }
    /// Recycle pages after completing the invalidation.
    pub fn flushed(&mut self, flush: Flush) {
        self.tables.flushed(flush);
    }
    /// Translate an IOVA, returning the backing address and leaf.
    #[must_use]
    pub fn iova_to_phys(&self, iova: u64) -> Option<(u64, Pte)> {
        self.tables.iova_to_phys(iova)
    }
    /// Reclaim all pages after detaching and invalidating this ASID.
    pub fn into_buffers(self) -> [Option<D>; N] {
        self.tables.into_buffers()
    }
}

/// The shared domain contract: `map` owes nothing (the SMMU never caches
/// an invalid entry), `unmap` owes its [`Flush`], whose table pages come
/// back with `flushed`.
impl<D: DmaBuffer, const N: usize> iommu::Domain for Domain<D, N> {
    type Error = crate::Error;
    type Flush = Flush;

    /// 4 KiB, 2 MiB, and 1 GiB where the walk has a level-1 table
    /// (`arm_lpae_restrict_pgsizes()` for a 4 KiB granule).
    fn page_sizes(&self) -> iommu::PageSizes {
        self.tables.page_sizes()
    }

    fn iova_bits(&self) -> u8 {
        self.cfg.ias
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
        Domain::map(self, b, iova, pa, len, prot).map(|()| None)
    }

    #[inline]
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        Domain::unmap(self, iova, len)
    }

    #[inline]
    fn flushed(&mut self, flush: Flush) {
        Domain::flushed(self, flush);
    }

    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        Domain::iova_to_phys(self, iova).map(|(pa, _)| pa)
    }
}
