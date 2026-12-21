//! LWIS interrupt subscription and capture. One supplied root can
//! represent many leaves. Service passes never allocate or sleep.
//! Linux `lwis_interrupt.c`.
mod map;
mod votes;
use crate::{Block, Controller, Invalid, Result, regs::block};
use hw::{Diag, Mmio};
use lwis::EventId;
pub(crate) use map::validate;
pub use map::{Bank, Kind, Mapping, Registers, Route};
pub use votes::Source;

/// Captured status for one root or leaf bank. Reuse caller storage
/// after passing the issued slice to [`Controller::on_irq`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    bank: usize,
    source: u64,
    overflow: u64,
}
impl Snapshot {
    /// Empty slot to initialize a capture buffer.
    pub const EMPTY: Self = Self {
        bank: usize::MAX,
        source: 0,
        overflow: 0,
    };
    /// Captured bank index.
    #[must_use]
    pub const fn bank(self) -> usize {
        self.bank
    }
    /// Acknowledged source bits.
    #[must_use]
    pub const fn bits(self) -> u64 {
        self.source
    }
    /// Overflow indication for captured sources.
    #[must_use]
    pub const fn overflow(self) -> u64 {
        self.overflow & self.source
    }
}

/// One routed hardware event. Pass `id` and `overflow` together to
/// [`lwis::Broker::emit`] to preserve the consecutive event counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice {
    /// Device-scoped hardware ID.
    pub id: EventId,
    /// A second occurrence was latched in the overflow bank.
    pub overflow: bool,
    /// Escalate this condition to the owning worker.
    pub critical: bool,
}

/// Ordered, filtered IRQ events. Borrows only descriptors and the
/// captured snapshots so masks can be updated between deliveries.
pub struct Events<'a, 's> {
    owner: u16,
    banks: &'a [Bank<'a>],
    snapshots: &'s [Snapshot],
    current: Snapshot,
}
impl Iterator for Events<'_, '_> {
    type Item = Notice;
    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        while self.current.source == 0 {
            let (sample, rest) = self.snapshots.split_first()?;
            self.current = *sample;
            self.snapshots = rest;
        }
        let b = self.current.source.trailing_zeros() as u8;
        self.current.source &= self.current.source - 1;
        let route = self.banks[self.current.bank].mapping.route(b)?;
        Some(Notice {
            id: EventId::irq(self.owner, route.code),
            overflow: self.current.overflow & (1 << b) != 0,
            critical: route.critical,
        })
    }
}

fn read_bank<M: Mmio>(
    blocks: &[Block<M>],
    banks: &[Bank<'_>],
    index: usize,
    check_mask: bool,
) -> Result<Snapshot> {
    let bank = banks[index];
    let mut bits = map::managed(banks, index);
    let Some(r) = bank.registers else {
        return Ok(Snapshot {
            bank: index,
            source: bits,
            overflow: 0,
        });
    };
    let m = block(blocks, r.source.block)?;
    // Interrupt aggregation in lwis_interrupt.c skips inactive leaves.
    // Read the effective mask to avoid borrowing mutable owner state.
    if check_mask {
        let raw = m.read(r.at(r.mask))?;
        if r.physical(raw, bits) == 0 {
            return Ok(Snapshot {
                bank: index,
                source: 0,
                overflow: 0,
            });
        }
    }
    bits &= m.read(r.source)?;
    if let Some(off) = r.reset
        && bits != 0
    {
        m.clear(r.at(off), bits)?;
    }
    let mut overflow = 0;
    if let Some(off) = r.overflow {
        let status = m.read(r.at(off))? & map::managed(banks, index);
        if status != 0 {
            m.clear(r.at(off), status)?;
        }
        overflow = status;
    }
    Ok(Snapshot {
        bank: index,
        source: bits,
        overflow,
    })
}

// An exclusive owner of regular banks can inspect a lost event even
// if the corresponding source disappeared before collection. The broker
// continues to deliver overflow flags only with captured sources.
pub(crate) fn direct<M: Mmio>(
    blocks: &[Block<M>],
    banks: &[Bank<'_>],
    index: usize,
) -> Result<(u64, u64)> {
    if banks.get(index).is_none_or(|b| b.kind != Kind::Regular) {
        return Err(Invalid::Bank(index).into());
    }
    let sample = read_bank(blocks, banks, index, false)?;
    Ok((sample.source, sample.overflow))
}

pub(crate) fn drain<M: Mmio>(blocks: &[Block<M>], banks: &[Bank<'_>]) -> Result<()> {
    for i in 0..banks.len() {
        if banks[i].kind != Kind::Gpio {
            read_bank(blocks, banks, i, false)?;
        }
    }
    Ok(())
}

fn capture<'s, M: Mmio>(
    blocks: &[Block<M>],
    banks: &[Bank<'_>],
    root: usize,
    out: &'s mut [Snapshot],
) -> Result<&'s mut [Snapshot]> {
    let bank = banks.get(root).ok_or(Invalid::Bank(root))?;
    if matches!(bank.kind, Kind::Leaf { .. }) {
        return Err(Invalid::Bank(root).into());
    }
    let aggregate = bank.kind == Kind::Aggregate;
    let leaves = if aggregate {
        banks
            .iter()
            .filter(|b| matches!(b.kind,Kind::Leaf{parent,..} if parent==root))
            .count()
    } else {
        0
    };
    if out.len() <= leaves {
        return Err(Invalid::Storage.into());
    }
    let first = read_bank(blocks, banks, root, false)?;
    let mut n = 0;
    if aggregate && first.source != 0 {
        for (i, bank) in banks.iter().enumerate() {
            if let Kind::Leaf { parent, bit } = bank.kind
                && parent == root
                && first.source & (1 << bit) != 0
            {
                let leaf = read_bank(blocks, banks, i, true)?;
                if leaf.source != 0 {
                    out[n] = leaf;
                    n += 1;
                }
            }
        }
    }
    if first.source != 0 {
        out[n] = first;
        n += 1;
    }
    Ok(&mut out[..n])
}

/// Cloned mapping and immutable IRQ topology for a hard handler.
pub struct IrqHandle<'a, M, const N: usize> {
    blocks: [Block<M>; N],
    banks: &'a [Bank<'a>],
}
impl<M: Mmio, const N: usize> IrqHandle<'_, M, N> {
    pub(crate) fn direct(&self, index: usize) -> Result<(u64, u64)> {
        direct(&self.blocks, self.banks, index)
    }
    /// Capture a root and its selected leaves. Provide space for the
    /// root plus every potential leaf, even those currently masked.
    /// Insufficient storage fails before reading or acknowledging.
    #[inline]
    pub fn take_irq<'s>(&self, root: usize, out: &'s mut [Snapshot]) -> Result<&'s mut [Snapshot]> {
        capture(&self.blocks, self.banks, root, out)
    }
}

impl<'a, M: Mmio, const N: usize> Controller<'a, M, N> {
    /// Clone the hardware views for independent IRQ capture.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<'a, M, N>
    where
        M: Clone,
    {
        IrqHandle {
            blocks: self.blocks.clone(),
            banks: self.cfg.banks,
        }
    }
    /// Filter the observed status against current subscriptions. No
    /// MMIO is required on success. Leaf notifications precede parent
    /// notifications, matching `interrupt_aggregate_isr`.
    #[inline]
    pub fn on_irq<'s, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        result: Result<&'s mut [Snapshot]>,
    ) -> Result<Events<'a, 's>> {
        self.live()?;
        let snapshots = result.map_err(|e| self.fault(h, e))?;
        for sample in &mut *snapshots {
            let enabled = self
                .enabled
                .get(sample.bank)
                .ok_or(Invalid::Bank(sample.bank))?;
            sample.source &= *enabled;
            sample.overflow &= sample.source;
        }
        Ok(Events {
            owner: self.cfg.owner,
            banks: self.cfg.banks,
            snapshots,
            current: Snapshot::EMPTY,
        })
    }
    /// Capture and process from an owner with no separate hard handler.
    pub fn poll<'s, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        root: usize,
        out: &'s mut [Snapshot],
    ) -> Result<Events<'a, 's>> {
        self.live()?;
        self.on_irq(h, capture(&self.blocks, self.cfg.banks, root, out))
    }
}
