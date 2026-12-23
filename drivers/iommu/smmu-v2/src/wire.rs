//! Identification, stream matching, context images and invalidation operands.
//! linux: arm_smmu_device_cfg_probe, arm_smmu_init_context_bank.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    regs::{CFCFG, CFIE, CFRE, EXIDVALID, SMR_VALID},
};
use iommu::arm::{DomainConfig, Request, Tcr};

/// Raw ID registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ids {
    /// Translation and matching.
    pub id0: u32,
    /// Bank layout.
    pub id1: u32,
    /// Address sizes.
    pub id2: u32,
}

/// Decoded register geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Bytes per register page.
    pub page: usize,
    /// Pages before context bank zero.
    pub pages: usize,
    /// Number of context banks.
    pub banks: u8,
    /// Banks reserved for stage 2 at the low end.
    pub s2: u8,
    /// Number of stream match registers.
    pub slots: u8,
    /// Implemented stream ID bits.
    pub sid_mask: u16,
    /// Validity in S2CR.
    pub extended: bool,
    /// Extended VMID supported.
    pub vmid16: bool,
    /// Hardware address translation instruction supported.
    pub atos: bool,
    /// ID0 coherent walk indication before firmware override.
    pub coherent: bool,
    /// Virtual address width.
    pub ias: u8,
    /// Intermediate address width.
    pub oas: u8,
    /// Physical address width.
    pub pa: u8,
}

fn width(field: u32) -> Result<u8> {
    [32, 36, 40, 42, 44, 48]
        .get((field & 15) as usize)
        .copied()
        .ok_or(Error::Unsupported(Unsupported::Translation))
}
impl Ids {
    /// Verify the complete MMIO aperture before returning any page indices.
    pub fn decode(self, bytes: usize) -> Result<Caps> {
        let Self { id0, id1, id2 } = self;
        if id0 & (1 << 30) == 0 || id2 & (1 << 12) == 0 {
            return Err(Unsupported::Translation.into());
        }
        let slots = id0 as u8;
        if id0 & (1 << 27) == 0 || slots == 0 {
            return Err(Unsupported::Matching.into());
        }
        let page = if id1 >> 31 == 0 { 4096 } else { 65536 };
        let pages = 2usize << ((id1 >> 28) & 7);
        let banks = id1 as u8;
        let s2 = (id1 >> 16) as u8;
        if banks > 128 || banks as usize > pages || s2 >= banks {
            return Err(Unsupported::Banks.into());
        }
        if 2 * pages * page > bytes {
            return Err(Unsupported::Window.into());
        }
        let extended = id0 & (1 << 8) != 0;
        let sid_mask = if extended {
            u16::MAX
        } else {
            ((1_u32 << ((id0 >> 9) & 15)) - 1) as u16
        };
        Ok(Caps {
            page,
            pages,
            banks,
            s2,
            slots,
            sid_mask,
            extended,
            vmid16: id2 & (1 << 15) != 0,
            atos: id0 & (1 << 26) == 0,
            coherent: id0 & (1 << 14) != 0,
            ias: width(id2 >> 8)?,
            oas: width(id2)?,
            pa: width(id2 >> 4)?,
        })
    }
}
impl Caps {
    /// Offset of a context bank. Valid for a probed geometry.
    #[must_use]
    pub const fn bank(self, bank: u8) -> usize {
        (self.pages + bank as usize) * self.page
    }
    /// Address widths and ASID for a stage-1 context. Linux allocates
    /// one static ASID per bank, starting at 1. Firmware may override
    /// cache coherency and restrict the hardware to three table levels.
    pub fn domain(self, bank: u8, three_levels: bool, coherent: bool) -> Result<DomainConfig> {
        if bank < self.s2 || bank >= self.banks {
            return Err(Invalid::Bank.into());
        }
        Ok(DomainConfig {
            asid: u16::from(bank) + 1,
            ias: self.ias.min(if three_levels { 39 } else { 48 }),
            oas: self.oas.min(self.pa),
            coherent_walk: coherent,
        })
    }
    /// Whether an externally switched `bank` may use `asid`. The banks
    /// share a VMID, so they share the ASIDs too: 1 to `banks` are each
    /// static to one bank, as [`Caps::domain`] hands them out.
    /// linux: `arm_smmu_init_asid`.
    #[must_use]
    pub const fn asid_free(self, bank: u8, asid: u16, bits: u8) -> bool {
        let fits = bits >= 16 || asid >> bits == 0;
        fits && (asid == 0 || asid == bank as u16 + 1 || asid > self.banks as u16)
    }
}

/// Stream match key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Incoming StreamID.
    pub id: u16,
    /// Ignored bits, one for each wildcard.
    pub mask: u16,
}

impl Stream {
    /// A single stream.
    #[must_use]
    pub const fn exact(id: u16) -> Self {
        Self { id, mask: 0 }
    }
    /// Ignore ID bits that cannot distinguish two keys.
    #[must_use]
    pub const fn normalized(self) -> Self {
        Self {
            id: self.id & !self.mask,
            mask: self.mask,
        }
    }
    /// True when at least one incoming ID matches both entries.
    #[must_use]
    pub const fn overlaps(self, other: Self) -> bool {
        (self.id ^ other.id) & !(self.mask | other.mask) == 0
    }
    /// Validate implemented SID bits.
    pub fn check(self, caps: Caps) -> Result<Self> {
        if (self.id | self.mask) & !caps.sid_mask != 0 {
            return Err(Invalid::Stream.into());
        }
        Ok(self.normalized())
    }
    /// Stream match register encoding. Extended streams use S2CR.EXIDVALID.
    #[must_use]
    pub const fn encode(self, extended: bool) -> u32 {
        let s = self.normalized();
        s.id as u32 | ((s.mask as u32) << 16) | if extended { 0 } else { SMR_VALID }
    }
}
/// Routing for a matching master.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    /// Stage-1 bank index.
    Translate(u8),
    /// Pass-through entry from firmware.
    Bypass,
    /// Abort all transactions.
    Abort,
}

/// Readback of a live stream entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// Match key.
    pub stream: Stream,
    /// Destination.
    pub route: Route,
    /// Privilege override from S2CR.
    pub privilege: u8,
    /// Owned by firmware.
    pub firmware: bool,
}

impl Mapping {
    /// Decode a valid pair, including an extended wildcard mask.
    pub fn decode(smr: u32, s2cr: u32, caps: Caps, firmware: bool) -> Result<Option<Self>> {
        let extended = caps.extended;
        if (if extended {
            s2cr & EXIDVALID
        } else {
            smr & SMR_VALID
        }) == 0
        {
            return Ok(None);
        }
        let route = match (s2cr >> 16) & 3 {
            0 if (s2cr as u8) < caps.banks => Route::Translate(s2cr as u8),
            1 => Route::Bypass,
            2 => Route::Abort,
            _ => return Err(Fault::Mapping.into()),
        };
        let mask = ((if extended { smr } else { smr & !SMR_VALID }) >> 16) as u16;
        let stream = Stream {
            id: smr as u16,
            mask,
        }
        .check(caps)?;
        Ok(Some(Self {
            stream,
            route,
            privilege: ((s2cr >> 24) & 3) as u8,
            firmware,
        }))
    }
}
/// Memory allocation policy for table walks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Walk {
    /// Use the domain's TCR values.
    Normal,
    /// Force outer shareability.
    Outer,
    /// Outer write-back write-allocate and inner non-cacheable.
    Upstream,
    /// Outer write-back without allocate and inner non-cacheable.
    Llc,
}

/// One Qualcomm v500 auxiliary control setting. Both the rule and
/// the attached master can ignore bits in the stream ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Actlr {
    /// Stream match key.
    pub stream: Stream,
    /// Context bank auxiliary control word.
    pub value: u32,
}

/// Context settings shared by all attached streams.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Optional matched auxiliary control.
    pub actlr: Option<u32>,
    /// Table walk attributes.
    pub walk: Walk,
    /// Cacheable outer-shareable DMA transactions.
    pub coherent: bool,
    /// Answer a refused access with a bus error. Without it reads return
    /// zero and writes vanish, for masters that do not survive an error.
    /// The fault is recorded either way.
    ///
    /// linux (Qualcomm): DOMAIN_ATTR_FAULT_MODEL_NO_CFRE.
    pub abort: bool,
    /// Hold the faulting transaction until a resume.
    pub stall: bool,
    /// Permit hits under a pending fault.
    pub hit_under_fault: bool,
}

impl Policy {
    /// Default to recording faults and aborting transactions.
    pub const DEFAULT: Self = Self {
        actlr: None,
        walk: Walk::Normal,
        coherent: false,
        abort: true,
        stall: false,
        hit_under_fault: false,
    };
    /// Resolve the v500 context policy before attaching a group's first
    /// master. Fold further masters into the returned policy if needed.
    /// Reject conflicting matches even when they come from different
    /// devices or a single stream matches more than one rule.
    ///
    /// linux: arm-smmu-qcom.c, qsmmuv500_device_group and
    /// arm_smmu_fwspec_match_smr.
    pub fn for_group(mut self, caps: Caps, members: &[Stream], rules: &[Actlr]) -> Result<Self> {
        if members.is_empty() {
            return Err(Invalid::Stream.into());
        }
        for &stream in members {
            stream.check(caps)?;
        }
        for rule in rules {
            let key = rule.stream.check(caps)?;
            if members.iter().any(|&s| key.overlaps(s)) {
                if self.actlr.is_some_and(|v| v != rule.value) {
                    return Err(Invalid::Policy.into());
                }
                self.actlr = Some(rule.value);
            }
        }
        self.validate()?;
        Ok(self)
    }

    pub(crate) fn validate(self) -> Result<()> {
        // ACTLR has reserved bits. All ones is the removal sentinel.
        if self.actlr == Some(u32::MAX) {
            return Err(Invalid::Policy.into());
        }
        Ok(())
    }

    /// linux: arm_smmu_write_context_bank.
    #[must_use]
    pub const fn control(self) -> u32 {
        let mut v = 1 << 12 | CFIE | 1 << 2 | 1 << 1 | 1;
        if self.abort {
            v |= CFRE;
        }
        if self.stall {
            v |= CFCFG;
        }
        if self.hit_under_fault {
            v |= 1 << 8;
        }
        v | if self.coherent {
            2 << 26 | 2 << 24 | 1 << 22 | 1 << 20 | 15 << 16
        } else {
            3 << 22
        }
    }
    /// TCR and TCR2 in the order they appear in a combined configuration.
    #[must_use]
    pub const fn control_words(self, fields: Tcr) -> [u32; 2] {
        let (sh, inner, outer) = match self.walk {
            Walk::Normal => (fields.sh, fields.irgn, fields.orgn),
            Walk::Outer => (2, fields.irgn, fields.orgn),
            Walk::Upstream => (2, 0, 1),
            Walk::Llc => (2, 0, 3),
        };
        [
            1 << 23
                | ((sh as u32) << 12)
                | ((outer as u32) << 10)
                | ((inner as u32) << 8)
                | fields.tsz as u32,
            7 << 15 | 1 << 4 | fields.ips as u32,
        ]
    }
}
/// TLB maintenance for one context bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tlbi {
    /// Every entry of the VMID, whatever its ASID. TLBIALL.
    All,
    /// Every entry of one address space. TLBIASID.
    Asid(u16),
    /// Leaf entries only, one TLBIVAL each.
    Leaves {
        /// Address space.
        asid: u16,
        /// First address.
        iova: u64,
        /// Bytes between two entries.
        step: u64,
        /// Number of entries.
        count: u16,
    },
}

impl Tlbi {
    /// Longest run of single invalidations. A longer range costs less as
    /// a whole address space.
    pub const LEAVES: u64 = 512;

    /// The least that satisfies a request. An unlinked table needs the
    /// address space, since TLBIVAL keeps walk caches.
    /// linux: `arm_smmu_tlb_inv_range_s1`, `arm_smmu_tlb_inv_context_s1`.
    #[must_use]
    pub const fn plan(r: &Request, ias: u8) -> Self {
        let step = r.leaf_size;
        if !(r.leaf && r.uniform && matches!(step, 4096 | 0x20_0000 | 0x4000_0000)) {
            return Self::Asid(r.asid);
        }
        let count = r.size / step;
        let aligned = (r.iova | r.size).is_multiple_of(step);
        let end = r.iova.checked_add(r.size);
        match end {
            Some(end) if aligned && count > 0 && count <= Self::LEAVES && end <= 1 << ias => {
                Self::Leaves {
                    asid: r.asid,
                    iova: r.iova,
                    step,
                    count: count as u16,
                }
            }
            _ => Self::Asid(r.asid),
        }
    }
}

/// Operand for an AArch64 address invalidation.
#[inline]
#[must_use]
pub const fn invalidate_va(asid: u16, iova: u64) -> u64 {
    (asid as u64) << 48 | iova >> 12
}
/// Stage-1 physical address result, including the low 12 bits of the input.
pub fn translated(par: u64, va: u64) -> Result<u64> {
    if par == u64::MAX {
        return Err(Error::Gone);
    }
    if par & 1 != 0 {
        return Err(Fault::Translation(par).into());
    }
    Ok((par & 0x0000_ffff_ffff_f000) | (va & 4095))
}
