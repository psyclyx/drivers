//! What a table change owes the IOMMU's caches, as a value (Linux
//! `iommu.c` `device_flush_dte()`, `amd_iommu_flush_tlb_domid()`,
//! `amd_iommu_domain_flush_pages()`, `amd_iommu_iotlb_sync_map()`,
//! `amd_iommu_iotlb_sync()`).
//!
//! A [`Flush`] lists invalidations; the command buffer turns it into
//! commands ([`Flush::commands`]) followed by one `COMPLETION_WAIT`.

use super::cmd::{Cmd, aligned_piece};

/// Pages of one domain to invalidate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Pages {
    /// The domain id.
    pub domid: u16,
    /// First byte.
    pub first: u64,
    /// Last byte (inclusive).
    pub last: u64,
    /// Cached directory entries too (`CMD_INV_IOMMU_PAGES_PDE_MASK`).
    pub pde: bool,
    /// Split into naturally aligned pieces (Linux does so when the IOMMU
    /// caches not-present entries, a virtual IOMMU, so the hypervisor
    /// re-syncs no more than changed).
    pub split: bool,
}

/// The invalidations a change owes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Flush {
    /// A device table entry (`INVALIDATE_DEVTAB_ENTRY`).
    pub dte: Option<u16>,
    /// Every page of a domain a device left (Linux `set_dte_entry()`'s
    /// `amd_iommu_flush_tlb_domid(old_domid)`).
    pub old_domain: Option<u16>,
    /// A page range of one domain (`INVALIDATE_IOMMU_PAGES`).
    pub pages: Option<Pages>,
}

impl Flush {
    /// Nothing owed.
    pub const NONE: Self = Self {
        dte: None,
        old_domain: None,
        pages: None,
    };

    /// A device table entry changed.
    #[must_use]
    pub const fn dte(devid: u16) -> Self {
        Self {
            dte: Some(devid),
            ..Self::NONE
        }
    }

    /// Pages `first..=last` of `domid` changed.
    #[must_use]
    pub const fn pages(domid: u16, first: u64, last: u64, pde: bool, split: bool) -> Self {
        Self {
            pages: Some(Pages {
                domid,
                first,
                last,
                pde,
                split,
            }),
            ..Self::NONE
        }
    }

    /// Every page of `domid` (Linux `amd_iommu_domain_flush_all()`: with
    /// `PDE`, never split).
    #[must_use]
    pub const fn domain(domid: u16) -> Self {
        Self::pages(domid, 0, u64::MAX, true, false)
    }

    /// Owes nothing.
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.dte.is_none() && self.old_domain.is_none() && self.pages.is_none()
    }

    /// One flush doing both, if it can be expressed: page ranges of one
    /// domain are joined (the hull, which may invalidate more), different
    /// devices or domains cannot be, and `None` says to apply them apart.
    #[must_use]
    pub const fn merge(self, other: Self) -> Option<Self> {
        let dte = match (self.dte, other.dte) {
            (Some(a), Some(b)) if a != b => return None,
            (Some(a), _) | (None, Some(a)) => Some(a),
            (None, None) => None,
        };
        let old_domain = match (self.old_domain, other.old_domain) {
            (Some(a), Some(b)) if a != b => return None,
            (Some(a), _) | (None, Some(a)) => Some(a),
            (None, None) => None,
        };
        let pages = match (self.pages, other.pages) {
            (Some(a), Some(b)) => {
                if a.domid != b.domid {
                    return None;
                }
                Some(Pages {
                    domid: a.domid,
                    first: if a.first < b.first { a.first } else { b.first },
                    last: if a.last > b.last { a.last } else { b.last },
                    pde: a.pde || b.pde,
                    split: a.split && b.split,
                })
            }
            (Some(a), None) | (None, Some(a)) => Some(a),
            (None, None) => None,
        };
        Some(Self {
            dte,
            old_domain,
            pages,
        })
    }

    /// The commands, in Linux's order: the device table entry, the old
    /// domain, the pages (split when [`Pages::split`]). No completion wait.
    #[must_use]
    pub fn commands(&self) -> Commands {
        Commands {
            flush: *self,
            stage: 0,
            next: self.pages.map_or(0, |p| p.first),
            done: false,
        }
    }

    /// How many commands [`commands`](Self::commands) yields.
    #[must_use]
    pub fn command_count(&self) -> usize {
        self.commands().count()
    }
}

/// Iterator over a flush's commands ([`Flush::commands`]).
#[derive(Debug, Clone)]
pub struct Commands {
    flush: Flush,
    stage: u8,
    next: u64,
    done: bool,
}

impl Iterator for Commands {
    type Item = Cmd;

    fn next(&mut self) -> Option<Cmd> {
        loop {
            match self.stage {
                0 => {
                    self.stage = 1;
                    if let Some(d) = self.flush.dte {
                        return Some(Cmd::inv_dte(d));
                    }
                }
                1 => {
                    self.stage = 2;
                    if let Some(d) = self.flush.old_domain {
                        return Some(Cmd::inv_iommu_pages(d, 0, u64::MAX, true));
                    }
                }
                2 => {
                    let p = self.flush.pages?;
                    if self.done {
                        return None;
                    }
                    let whole = p.first == 0 && p.last == u64::MAX;
                    if !p.split || whole {
                        self.done = true;
                        return Some(Cmd::inv_iommu_pages(p.domid, p.first, p.last, p.pde));
                    }
                    let a = self.next;
                    let e = aligned_piece(a, p.last);
                    if e >= p.last {
                        self.done = true;
                    } else {
                        self.next = e + 1;
                    }
                    return Some(Cmd::inv_iommu_pages(p.domid, a, e, p.pde));
                }
                _ => return None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmd::{CMD_INV_DEV_ENTRY, CMD_INV_IOMMU_PAGES, decode_inv_address};
    use std::vec::Vec;

    #[test]
    fn commands_in_linux_order() {
        let f = Flush::dte(0x18)
            .merge(Flush {
                old_domain: Some(4),
                ..Flush::NONE
            })
            .unwrap()
            .merge(Flush::pages(2, 0x1000, 0x2fff, false, false))
            .unwrap();
        let c: Vec<_> = f.commands().collect();
        assert_eq!(c.len(), 3);
        assert_eq!(c[0].opcode(), CMD_INV_DEV_ENTRY);
        assert_eq!((c[1].opcode(), c[1].domid()), (CMD_INV_IOMMU_PAGES, 4));
        assert_eq!(decode_inv_address(c[2].address_field()), Some((0, 0x4000)));
        assert!(Flush::dte(1).merge(Flush::dte(2)).is_none());
        assert!(Flush::NONE.is_none() && Flush::NONE.commands().next().is_none());
        let s = Flush::pages(2, 0x1000, 0x6fff, true, true);
        let pieces: Vec<_> = s
            .commands()
            .map(|c| decode_inv_address(c.address_field()).unwrap())
            .collect();
        assert_eq!(
            pieces,
            [
                (0x1000, 0x1000),
                (0x2000, 0x2000),
                (0x4000, 0x2000),
                (0x6000, 0x1000)
            ]
        );
        assert_eq!(Flush::domain(3).command_count(), 1);
    }
}
