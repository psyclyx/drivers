//! MDSS parent interrupt and child dispatch.
//!
//! Register one handler for the MDSS parent. Read the top-level status
//! once and dispatch the selected sources. The parent has no acknowledge
//! register. Each child reads and clears its own status. Service or mask
//! any unassigned line before allowing parent delivery again.
//!
//! linux: sde_irq, sde_hw_intr_get_interrupt_sources, sde_core_irqdomain_map.
use crate::{Result, read, regs::HW_INTR_STATUS};
use hw::Mmio;

hw::flags! {
    /// Bits of HW_INTR_STATUS. A child interrupt specifier gives the
    /// bit position. Keep unnamed bits for additional external blocks.
    pub struct Sources(u32) {
        /// SDE core interrupt banks.
        MDP = 0, "IRQ_SOURCE_MDP";
        /// R3 rotator.
        ROTATOR = 2, "ROTATOR";
        /// First DSI host.
        DSI0 = 4, "IRQ_SOURCE_DSI0";
        /// Second DSI host.
        DSI1 = 5, "IRQ_SOURCE_DSI1";
        /// HDMI transmitter.
        HDMI = 8, "IRQ_SOURCE_HDMI";
        /// Embedded DisplayPort.
        EDP = 12, "IRQ_SOURCE_EDP";
        /// Mobile High-Definition Link.
        MHL = 16, "IRQ_SOURCE_MHL";
    }
}
impl Sources {
    /// Translate a child hardware interrupt number in the 32-line domain.
    #[must_use]
    pub const fn line(index: u32) -> Option<Self> {
        if index < u32::BITS {
            Some(Self(1 << index))
        } else {
            None
        }
    }
    /// Split off the core first, then the highest remaining external bit.
    #[inline]
    #[must_use]
    pub const fn split(self) -> Option<(Self, Self)> {
        if self.is_empty() {
            return None;
        }
        let next = if self.contains(Self::MDP) {
            Self::MDP
        } else {
            Self(1 << self.0.ilog2())
        };
        Some((next, self.without(next)))
    }
}
/// Child interrupts in Linux service order.
pub struct Dispatch(Sources);
impl Iterator for Dispatch {
    type Item = Sources;
    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        let (one, rest) = self.0.split()?;
        self.0 = rest;
        Some(one)
    }
}
impl core::iter::FusedIterator for Dispatch {}
impl IntoIterator for Sources {
    type Item = Self;
    type IntoIter = Dispatch;
    #[inline]
    fn into_iter(self) -> Dispatch {
        Dispatch(self)
    }
}

/// A single parent snapshot. Child acknowledgment can change the live
/// summary while this value continues to describe the original event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use = "dispatch the children and account for unassigned sources"]
pub struct Irq {
    /// Registered children to service.
    pub pending: Sources,
    /// Other asserted children. No status is discarded or cleared.
    pub unassigned: Sources,
}
impl Irq {
    /// Apply a software registration mask to a sampled status.
    #[inline]
    pub const fn decode(status: Sources, registered: Sources) -> Self {
        Self {
            pending: Sources(status.0 & registered.0),
            unassigned: status.without(registered),
        }
    }
}

/// Synchronous read-only view of the MDSS interrupt parent. Replace it
/// under parent synchronization when the set of registered children changes.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mdss: M,
    registered: Sources,
}
impl<M: Mmio> IrqHandle<M> {
    /// Use the same MDSS aperture as the display engine. No register I/O.
    pub const fn new(mdss: M, registered: Sources) -> Self {
        Self { mdss, registered }
    }
    /// Sample HW_INTR_STATUS. This never accesses the child apertures.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        Ok(Irq::decode(
            Sources(read(&self.mdss, HW_INTR_STATUS)?),
            self.registered,
        ))
    }
}
