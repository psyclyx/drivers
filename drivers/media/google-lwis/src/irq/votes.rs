//! First/last hardware mask transitions from `lwis_interrupt_event_enable`
//! and `lwis_interrupt_write_combined_mask_value`. Aggregate enable bits
//! are shared across direct subscribers and all active children.
use super::{Kind, map};
use crate::{Controller, Error, Fault, Invalid, Result, regs::block};
use hw::{Diag, Mmio};
use lwis::{EventId, Flags};

/// Borrow the serialized controller for [`lwis::Broker`] operations.
pub struct Source<'o, 'a, H: ?Sized, M, const N: usize> {
    hal: &'o H,
    owner: &'o mut Controller<'a, M, N>,
}
impl<H: Diag + ?Sized, M: Mmio, const N: usize> lwis::Source for Source<'_, '_, H, M, N> {
    type Error = Error;
    fn set_enabled(&mut self, id: EventId, enable: bool) -> Result<()> {
        self.owner.set_enabled(self.hal, id, enable)
    }
}

impl<'a, M: Mmio, const N: usize> Controller<'a, M, N> {
    /// Provide the hardware side of an LWIS event broker.
    pub fn source<'o, H: Diag + ?Sized>(&'o mut self, h: &'o H) -> Source<'o, 'a, H, M, N> {
        Source {
            hal: h,
            owner: self,
        }
    }

    fn desired(&self, index: usize) -> u64 {
        let mut bits = self.enabled[index];
        if self.cfg.banks[index].kind == Kind::Aggregate {
            for (i, leaf) in self.cfg.banks.iter().enumerate() {
                if let Kind::Leaf { parent, bit } = leaf.kind
                    && parent == index
                    && self.enabled[i] != 0
                {
                    bits |= 1 << bit;
                }
            }
        }
        bits
    }

    fn mask(&self, index: usize, enabled: u64) -> Result<()> {
        let Some(r) = self.cfg.banks[index].registers else {
            return Ok(());
        };
        let m = block(&self.blocks, r.source.block)?;
        let reg = r.at(r.mask);
        let owned = map::managed(self.cfg.banks, index);
        let want = r.physical(enabled, owned);
        let old = m.read(reg)?;
        if old & owned != want {
            m.write(reg, owned, want)?;
            let value = m.read(reg)?;
            if value & owned != want {
                return Err(Fault::Mask { bank: index, value }.into());
            }
        }
        Ok(())
    }

    // Enable children before the parent. Disable in the reverse order.
    pub(crate) fn apply_masks(&self, restore: bool) -> Result<()> {
        for parent in [!restore, restore] {
            for (i, b) in self.cfg.banks.iter().enumerate() {
                if (b.kind == Kind::Aggregate) == parent {
                    self.mask(i, if restore { self.desired(i) } else { 0 })?;
                }
            }
        }
        Ok(())
    }

    // A dedicated capture controller owns a complete interrupt tree.
    // Leaf subscriptions alone select the exact parent bits required.
    pub(crate) fn exclusive<H: Diag + ?Sized>(&mut self, h: &H, enable: bool) -> Result<()> {
        self.live()?;
        let set = |masks: &mut [u64], on| {
            for (bits, bank) in masks.iter_mut().zip(self.cfg.banks) {
                *bits = if on && bank.kind != Kind::Aggregate {
                    bank.mapping.bits()
                } else {
                    0
                };
            }
        };
        let prior = self.enabled.iter().any(|v| *v != 0);
        set(self.enabled, enable);
        if let Err(e) = self.apply_masks(enable) {
            set(self.enabled, prior);
            return Err(self.fault(h, e));
        }
        Ok(())
    }

    fn change(&self, index: usize, on: bool) -> Result<()> {
        let parent = match self.cfg.banks[index].kind {
            Kind::Leaf { parent, .. } => Some(parent),
            _ => None,
        };
        if !on && let Some(p) = parent {
            self.mask(p, self.desired(p))?;
        }
        self.mask(index, self.desired(index))?;
        if on && let Some(p) = parent {
            self.mask(p, self.desired(p))?;
        }
        Ok(())
    }
    /// Replace the local vote for one event. When using a broker,
    /// change subscriptions through [`Self::source`] exclusively.
    pub fn set_enabled<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        id: EventId,
        enable: bool,
    ) -> Result<()> {
        self.live()?;
        if id.owner() != self.cfg.owner || id.flags() != Flags::IRQ {
            return Err(Invalid::Event(id.code()).into());
        }
        let (i, bit) = self
            .cfg
            .banks
            .iter()
            .enumerate()
            .find_map(|(i, b)| b.mapping.bit(id.code()).map(|bit| (i, bit)))
            .ok_or(Invalid::Event(id.code()))?;
        let old = self.enabled[i];
        self.enabled[i] = if enable {
            old | 1 << bit
        } else {
            old & !(1 << bit)
        };
        if old != self.enabled[i]
            && let Err(e) = self.change(i, enable)
        {
            self.enabled[i] = old;
            return Err(self.fault(h, e));
        }
        Ok(())
    }
    /// Current direct event votes in one bank. Aggregate hardware may
    /// additionally enable parent selectors for subscribed leaves.
    pub fn enabled(&self, index: usize) -> Result<u64> {
        self.enabled
            .get(index)
            .copied()
            .ok_or_else(|| Invalid::Bank(index).into())
    }
}
