//! Cache invalidations as values: what a table change requires, encoded
//! for either interface the unit offers (VT-d §6.5).
//!
//! * [`ContextInv`] and [`IotlbInv`] name one invalidation each; they
//!   encode to a queued-invalidation descriptor ([`Desc`], §6.5.2) or to
//!   the register-based form (`CCMD`, `IVA` + `IOTLB`, §6.5.1).
//! * [`Flush`] is what one table change (or a batch of them) owes: a
//!   write-buffer flush, a context-cache invalidation, an IOTLB
//!   invalidation, in that order (§6.5.3.3). Every table operation in
//!   this crate returns one; the caller applies it through the
//!   controller's registers or the invalidation queue.
//!
//! Linux: `qi_flush_context()`, `qi_desc_iotlb()`, `__iommu_flush_context()`,
//! `__iommu_flush_iotlb()`, `calculate_psi_aligned_address()`,
//! `cache_tag_flush_iotlb()`, `context_present_cache_flush()`.

use crate::regs::{Ccmd, Iotlb, Iva};

use super::caps::{Caps, SourceId, VTD_PAGE_SHIFT};

/// `QI_CC_TYPE`.
pub const QI_CC_TYPE: u64 = 0x1;
/// `QI_IOTLB_TYPE`.
pub const QI_IOTLB_TYPE: u64 = 0x2;
/// `QI_DIOTLB_TYPE`.
pub const QI_DIOTLB_TYPE: u64 = 0x3;
/// `QI_IEC_TYPE`.
pub const QI_IEC_TYPE: u64 = 0x4;
/// `QI_IWD_TYPE`.
pub const QI_IWD_TYPE: u64 = 0x5;
/// `QI_IWD_STATUS_WRITE`: the wait descriptor writes its status data.
pub const QI_IWD_STATUS_WRITE: u64 = 1 << 5;
/// `QI_IWD_FENCE`: later descriptors wait for this one.
pub const QI_IWD_FENCE: u64 = 1 << 6;
/// Largest address mask a PSI can carry (`MAX_AGAW_PFN_WIDTH`, which
/// Linux uses to mean "everything").
pub const MAX_AGAW_PFN_WIDTH: u8 = 64 - VTD_PAGE_SHIFT as u8;

/// One 128-bit queued-invalidation descriptor (`struct qi_desc` without
/// the scalable-mode upper half).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// Bits 63:0.
    pub qw0: u64,
    /// Bits 127:64.
    pub qw1: u64,
}

impl Desc {
    /// Size in bytes.
    pub const SIZE: usize = 16;

    /// The descriptor type (bits 3:0; `qi_type_string()`).
    #[must_use]
    pub const fn kind(self) -> u8 {
        (self.qw0 & 0xf) as u8
    }
    /// Little-endian bytes as the queue holds them.
    #[must_use]
    pub fn to_bytes(self) -> [u8; 16] {
        let mut b = [0; 16];
        b[..8].copy_from_slice(&self.qw0.to_le_bytes());
        b[8..].copy_from_slice(&self.qw1.to_le_bytes());
        b
    }
    /// From the queue's bytes.
    #[must_use]
    pub fn from_bytes(b: [u8; 16]) -> Self {
        let mut lo = [0; 8];
        let mut hi = [0; 8];
        lo.copy_from_slice(&b[..8]);
        hi.copy_from_slice(&b[8..]);
        Self {
            qw0: u64::from_le_bytes(lo),
            qw1: u64::from_le_bytes(hi),
        }
    }

    /// An invalidation wait descriptor that writes `data` to the dword at
    /// `status` when every earlier descriptor has completed
    /// (`qi_submit_sync()`'s `wait_desc`: `QI_IWD_STATUS_DATA(data) |
    /// QI_IWD_STATUS_WRITE | QI_IWD_TYPE`, `qw1` the status address).
    #[must_use]
    pub const fn wait(status: u64, data: u32) -> Self {
        Self {
            qw0: ((data as u64) << 32) | QI_IWD_STATUS_WRITE | QI_IWD_TYPE,
            qw1: status & !3,
        }
    }
    /// A fenced wait without a status write: the filler
    /// `qi_drain_remaining_descs()` puts over descriptors the unit rejected.
    #[must_use]
    pub const fn nop() -> Self {
        Self {
            qw0: QI_IWD_FENCE | QI_IWD_TYPE,
            qw1: 0,
        }
    }
    /// A wait descriptor's status data and address, if this is one that
    /// writes status.
    #[must_use]
    pub const fn wait_status(self) -> Option<(u64, u32)> {
        if self.kind() as u64 == QI_IWD_TYPE && self.qw0 & QI_IWD_STATUS_WRITE != 0 {
            Some((self.qw1 & !3, (self.qw0 >> 32) as u32))
        } else {
            None
        }
    }
}

/// A context-cache invalidation and its granularity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContextInv {
    /// Every context entry (`DMA_CCMD_GLOBAL_INVL`).
    Global,
    /// Entries tagged with `did` (`DMA_CCMD_DOMAIN_INVL`).
    Domain {
        /// Domain id.
        did: u16,
    },
    /// The entry of one source (`DMA_CCMD_DEVICE_INVL`), with `fm` low
    /// bits of the function number masked (`DMA_CCMD_MASK_*`).
    Device {
        /// Domain id the entry was (or, under caching mode, 0 for a
        /// formerly not-present one).
        did: u16,
        /// The requester.
        sid: SourceId,
        /// Function mask, 0..=3.
        fm: u8,
    },
}

impl ContextInv {
    /// The granularity field value: 1 global, 2 domain, 3 device.
    #[must_use]
    pub const fn granularity(self) -> u64 {
        match self {
            Self::Global => 1,
            Self::Domain { .. } => 2,
            Self::Device { .. } => 3,
        }
    }
    const fn fields(self) -> (u64, u64, u64) {
        match self {
            Self::Global => (0, 0, 0),
            Self::Domain { did } => (did as u64, 0, 0),
            Self::Device { did, sid, fm } => (did as u64, sid.0 as u64, (fm & 3) as u64),
        }
    }
    /// The queued descriptor (`qi_flush_context()`: `QI_CC_FM(fm) |
    /// QI_CC_SID(sid) | QI_CC_DID(did) | QI_CC_GRAN(type) | QI_CC_TYPE`).
    #[must_use]
    pub const fn desc(self) -> Desc {
        let (did, sid, fm) = self.fields();
        Desc {
            qw0: (fm << 48) | (sid << 32) | (did << 16) | (self.granularity() << 4) | QI_CC_TYPE,
            qw1: 0,
        }
    }
    /// The `CCMD` value that starts it (`__iommu_flush_context()`), `ICC`
    /// set.
    #[must_use]
    pub const fn ccmd(self) -> Ccmd {
        let (did, sid, fm) = self.fields();
        Ccmd((1 << 63) | (self.granularity() << 61) | (fm << 32) | (sid << 16) | did)
    }
}

/// An IOTLB invalidation and its granularity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IotlbInv {
    /// Everything (`DMA_TLB_GLOBAL_FLUSH`).
    Global,
    /// Everything tagged `did` (`DMA_TLB_DSI_FLUSH`).
    Domain {
        /// Domain id.
        did: u16,
    },
    /// `2^am` pages from `addr` (aligned to that size) in `did`
    /// (`DMA_TLB_PSI_FLUSH`). `ih` (invalidation hint) says only leaf
    /// entries changed, so paging-structure caches may stay.
    Pages {
        /// Domain id.
        did: u16,
        /// First byte, aligned to `4 KiB << am`.
        addr: u64,
        /// Address mask: `2^am` pages.
        am: u8,
        /// Only leaves changed.
        ih: bool,
    },
}

/// Drain flags an IOTLB invalidation carries (`cap_read_drain`,
/// `cap_write_drain`; Linux sets them whenever the unit supports them).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Drain {
    /// Drain reads.
    pub read: bool,
    /// Drain writes.
    pub write: bool,
}

impl Drain {
    /// What `caps` supports.
    #[must_use]
    pub fn of(caps: &Caps) -> Self {
        Self {
            read: caps.read_drain(),
            write: caps.write_drain(),
        }
    }
}

impl IotlbInv {
    /// The granularity field value: 1 global, 2 domain, 3 page.
    #[must_use]
    pub const fn granularity(self) -> u64 {
        match self {
            Self::Global => 1,
            Self::Domain { .. } => 2,
            Self::Pages { .. } => 3,
        }
    }
    /// The domain id it names (0 for global).
    #[must_use]
    pub const fn did(self) -> u16 {
        match self {
            Self::Global => 0,
            Self::Domain { did } | Self::Pages { did, .. } => did,
        }
    }
    /// The queued descriptor (`qi_desc_iotlb()`).
    #[must_use]
    pub const fn desc(self, drain: Drain) -> Desc {
        let qw0 = ((self.did() as u64) << 16)
            | ((drain.read as u64) << 7)
            | ((drain.write as u64) << 6)
            | (self.granularity() << 4)
            | QI_IOTLB_TYPE;
        let qw1 = match self {
            Self::Pages { addr, am, ih, .. } => {
                (addr & !0xfff) | ((ih as u64) << 6) | (am as u64 & 0x3f)
            }
            _ => 0,
        };
        Desc { qw0, qw1 }
    }
    /// The register form (`__iommu_flush_iotlb()`): the `IVA` value to
    /// write first (page-selective only) and the `IOTLB` value with `IVT`
    /// set. Linux sets only `DMA_TLB_WRITE_DRAIN` here.
    #[must_use]
    pub const fn regs(self, drain: Drain) -> (Option<Iva>, Iotlb) {
        let iotlb = (1 << 63)
            | (self.granularity() << 60)
            | ((drain.write as u64) << 48)
            | ((self.did() as u64) << 32);
        let iva = match self {
            Self::Pages { addr, am, ih, .. } => Some(Iva((addr & !0xfff)
                | ((ih as u64) << 6)
                | (am as u64 & 0x3f))),
            _ => None,
        };
        (iva, Iotlb(iotlb))
    }

    /// The invalidation for `start..=last` in `did`, as Linux
    /// `cache_tag_flush_iotlb()` picks it: page-selective over the
    /// smallest aligned power-of-two range covering it, or domain-selective
    /// when the unit lacks PSI or the mask exceeds `CAP.MAMV`.
    #[must_use]
    pub fn range(caps: &Caps, did: u16, start: u64, last: u64, ih: bool) -> Self {
        let (addr, am) = psi_aligned(start, last);
        if !caps.psi() || am > caps.max_amask() {
            Self::Domain { did }
        } else {
            Self::Pages { did, addr, am, ih }
        }
    }

    /// One invalidation covering both: the aligned union of two page
    /// ranges in one domain, the domain for anything else in one domain,
    /// global across domains.
    #[must_use]
    pub fn merge(self, other: Self, caps: &Caps) -> Self {
        match (self, other) {
            (Self::Global, _) | (_, Self::Global) => Self::Global,
            (a, b) if a.did() != b.did() => Self::Global,
            (
                Self::Pages {
                    did,
                    addr: a,
                    am: am_a,
                    ih: ih_a,
                },
                Self::Pages {
                    addr: b,
                    am: am_b,
                    ih: ih_b,
                    ..
                },
            ) => {
                let start = a.min(b);
                let last = range_last(a, am_a).max(range_last(b, am_b));
                Self::range(caps, did, start, last, ih_a && ih_b)
            }
            (a, _) => Self::Domain { did: a.did() },
        }
    }
}

/// The last byte a page-selective invalidation at `addr` with mask `am`
/// covers.
#[must_use]
pub const fn range_last(addr: u64, am: u8) -> u64 {
    let shift = VTD_PAGE_SHIFT + am as u32;
    if shift >= 64 {
        u64::MAX
    } else {
        addr | ((1u64 << shift) - 1)
    }
}

/// Linux `calculate_psi_aligned_address()`: the address and mask of the
/// smallest naturally aligned power-of-two range of 4 KiB pages that
/// covers `start..=last` (`start` rounded down to a page). A range that
/// needs the whole 64-bit space is `(0, MAX_AGAW_PFN_WIDTH)`.
#[must_use]
pub const fn psi_aligned(start: u64, last: u64) -> (u64, u8) {
    let start = start & !((1 << VTD_PAGE_SHIFT) - 1);
    let diff = start ^ last;
    // fls_long(): position of the highest set bit, 1-based; 0 for 0.
    let sz_lg2 = if diff == 0 {
        0
    } else {
        64 - diff.leading_zeros()
    };
    if sz_lg2 <= VTD_PAGE_SHIFT {
        return (start, 0);
    }
    if sz_lg2 >= 64 {
        return (0, MAX_AGAW_PFN_WIDTH);
    }
    let mask = !((1u64 << sz_lg2) - 1);
    (start & mask, (sz_lg2 - VTD_PAGE_SHIFT) as u8)
}

/// What a change to the remapping structures owes the unit's caches
/// before the change is guaranteed visible (VT-d §6.5.3.3, §6.8).
///
/// Applied in field order: write buffer, context cache, IOTLB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[must_use = "a table change is not visible to the unit until its flush is applied"]
pub struct Flush {
    /// `GCMD.WBF` (units with `CAP.RWBF`, or Linux's `rwbf_quirk`).
    pub write_buffer: bool,
    /// A context-cache invalidation.
    pub context: Option<ContextInv>,
    /// An IOTLB invalidation (after the context cache).
    pub iotlb: Option<IotlbInv>,
}

impl Flush {
    /// Nothing owed.
    pub const NONE: Self = Self {
        write_buffer: false,
        context: None,
        iotlb: None,
    };

    /// Is anything owed?
    #[must_use]
    pub const fn is_none(&self) -> bool {
        !self.write_buffer && self.context.is_none() && self.iotlb.is_none()
    }

    /// Linux `iommu_set_root_entry()` after `SRTP`, unless `CAP.ESRTPS`:
    /// global context-cache and global IOTLB invalidation.
    pub fn root_table(caps: &Caps) -> Self {
        if caps.esrtps() {
            Self::NONE
        } else {
            Self {
                write_buffer: false,
                context: Some(ContextInv::Global),
                iotlb: Some(IotlbInv::Global),
            }
        }
    }

    /// Linux `context_present_cache_flush()` after a context entry goes
    /// from not present to present: under caching mode the not-present
    /// entry may be cached, tagged with domain 0, so invalidate the
    /// device's context entry (domain 0) and the domain's IOTLB; otherwise
    /// only flush the write buffer (`iommu_flush_write_buffer()`, a no-op
    /// without `RWBF`).
    pub fn context_present(caps: &Caps, did: u16, sid: SourceId, rwbf: bool) -> Self {
        if caps.caching_mode() {
            Self {
                write_buffer: false,
                context: Some(ContextInv::Device { did: 0, sid, fm: 0 }),
                iotlb: Some(IotlbInv::Domain { did }),
            }
        } else {
            Self::write_buffer(rwbf)
        }
    }

    /// Linux `intel_context_flush_no_pasid()` in legacy mode after a context
    /// entry is cleared: the device's context entry, then the domain's IOTLB.
    pub const fn context_cleared(did: u16, sid: SourceId) -> Self {
        Self {
            write_buffer: false,
            context: Some(ContextInv::Device { did, sid, fm: 0 }),
            iotlb: Some(IotlbInv::Domain { did }),
        }
    }

    /// Linux `cache_tag_flush_range_np()` after new leaf entries
    /// (`intel_iommu_iotlb_sync_map()`): under caching mode a
    /// page-selective invalidation of `start..=last`; otherwise a write
    /// buffer flush where one is required.
    pub fn mapped(caps: &Caps, did: u16, start: u64, last: u64, rwbf: bool) -> Self {
        if caps.caching_mode() {
            Self {
                write_buffer: false,
                context: None,
                iotlb: Some(IotlbInv::range(caps, did, start, last, false)),
            }
        } else {
            Self::write_buffer(rwbf)
        }
    }

    /// Linux `cache_tag_flush_range()` after entries were cleared: the
    /// IOTLB for `start..=last`, `IH` clear (paging-structure caches may
    /// hold the cleared entries too).
    pub fn unmapped(caps: &Caps, did: u16, start: u64, last: u64) -> Self {
        Self {
            write_buffer: false,
            context: None,
            iotlb: Some(IotlbInv::range(caps, did, start, last, false)),
        }
    }

    /// Only a write-buffer flush, if `rwbf`.
    pub const fn write_buffer(rwbf: bool) -> Self {
        Self {
            write_buffer: rwbf,
            context: None,
            iotlb: None,
        }
    }

    /// One flush owing everything either owes (for batching several table
    /// changes behind one invalidation).
    pub fn merge(self, other: Self, caps: &Caps) -> Self {
        let context = match (self.context, other.context) {
            (None, c) | (c, None) => c,
            (Some(a), Some(b)) if a == b => Some(a),
            (
                Some(ContextInv::Domain { did: a } | ContextInv::Device { did: a, .. }),
                Some(ContextInv::Domain { did: b } | ContextInv::Device { did: b, .. }),
            ) if a == b => Some(ContextInv::Domain { did: a }),
            _ => Some(ContextInv::Global),
        };
        let iotlb = match (self.iotlb, other.iotlb) {
            (None, i) | (i, None) => i,
            (Some(a), Some(b)) => Some(a.merge(b, caps)),
        };
        Self {
            write_buffer: self.write_buffer || other.write_buffer,
            context,
            iotlb,
        }
    }

    /// The queued descriptors this flush needs (context first), without
    /// the write-buffer flush, which is a register operation. At most two.
    pub fn descriptors(&self, drain: Drain) -> impl Iterator<Item = Desc> + use<> {
        let ctx = self.context.map(ContextInv::desc);
        let tlb = self.iotlb.map(|i| i.desc(drain));
        ctx.into_iter().chain(tlb)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::{Cap, Ecap, Ver};

    #[test]
    fn descriptors_match_linux_macros() {
        let sid = SourceId::new(0, 3, 0);
        let d = ContextInv::Device { did: 7, sid, fm: 0 }.desc();
        // QI_CC_SID(sid) | QI_CC_DID(7) | QI_CC_GRAN(DMA_CCMD_DEVICE_INVL) | QI_CC_TYPE
        assert_eq!(d.qw0, (0x18 << 32) | (7 << 16) | (3 << 4) | 1);
        assert_eq!(ContextInv::Global.desc().qw0, 0x11);
        let i = IotlbInv::Pages {
            did: 2,
            addr: 0x40_0000,
            am: 9,
            ih: true,
        };
        let d = i.desc(Drain {
            read: true,
            write: true,
        });
        assert_eq!(d.qw0, (2 << 16) | (1 << 7) | (1 << 6) | (3 << 4) | 2);
        assert_eq!(d.qw1, 0x40_0000 | (1 << 6) | 9);
        let (iva, reg) = i.regs(Drain::default());
        assert_eq!(iva.unwrap().0, 0x40_0049);
        assert_eq!(reg.0, (1 << 63) | (3 << 60) | (2 << 32));
        assert_eq!(
            IotlbInv::Global.regs(Drain::default()).1.0,
            (1 << 63) | (1 << 60)
        );
        let w = Desc::wait(0x1000_0004, 9);
        assert_eq!(w.qw0, (9 << 32) | (1 << 5) | 5);
        assert_eq!(w.wait_status(), Some((0x1000_0004, 9)));
        assert_eq!(Desc::nop().wait_status(), None);
        assert_eq!(
            ContextInv::Domain { did: 3 }.ccmd().0,
            (1 << 63) | (2 << 61) | 3
        );
    }

    #[test]
    fn psi_alignment_matches_linux() {
        assert_eq!(psi_aligned(0x1000, 0x1fff), (0x1000, 0));
        assert_eq!(psi_aligned(0x1000, 0x2fff), (0, 2));
        assert_eq!(psi_aligned(0x20_0000, 0x3f_ffff), (0x20_0000, 9));
        assert_eq!(psi_aligned(0, u64::MAX), (0, MAX_AGAW_PFN_WIDTH));
        assert_eq!(psi_aligned(0x1234, 0x1234), (0x1000, 0));
    }

    fn caps(cm: bool, psi: bool, mamv: u64) -> Caps {
        let cap = Cap(0)
            .with(Cap::CM, cm as u64)
            .with(Cap::PSI, psi as u64)
            .with(Cap::MAMV, mamv);
        Caps::new(Ver(0x10), cap, Ecap(0))
    }

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn flush_policy() {
        let sid = SourceId::new(0, 2, 0);
        let c = caps(true, true, 18);
        let f = Flush::mapped(&c, 4, 0x1000, 0x1fff, false);
        assert_eq!(
            f.iotlb,
            Some(IotlbInv::Pages {
                did: 4,
                addr: 0x1000,
                am: 0,
                ih: false
            })
        );
        assert!(Flush::mapped(&caps(false, true, 18), 4, 0, 0xfff, false).is_none());
        assert!(Flush::mapped(&caps(false, true, 18), 4, 0, 0xfff, true).write_buffer);
        assert_eq!(
            Flush::unmapped(&caps(false, false, 0), 4, 0, 0xfff).iotlb,
            Some(IotlbInv::Domain { did: 4 })
        );
        assert_eq!(
            Flush::unmapped(&caps(false, true, 2), 4, 0, 0x7fff).iotlb,
            Some(IotlbInv::Domain { did: 4 })
        );
        let p = Flush::context_present(&c, 4, sid, false);
        assert_eq!(p.context, Some(ContextInv::Device { did: 0, sid, fm: 0 }));
        let m = Flush::unmapped(&c, 4, 0, 0xfff).merge(Flush::unmapped(&c, 4, 0x3000, 0x3fff), &c);
        assert_eq!(
            m.iotlb,
            Some(IotlbInv::Pages {
                did: 4,
                addr: 0,
                am: 2,
                ih: false
            })
        );
        let g = Flush::unmapped(&c, 4, 0, 0xfff).merge(Flush::unmapped(&c, 5, 0, 0xfff), &c);
        assert_eq!(g.iotlb, Some(IotlbInv::Global));
        assert_eq!(p.descriptors(Drain::default()).count(), 2);
    }
}
