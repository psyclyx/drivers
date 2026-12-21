//! linux: smp2p_set_irq_type, smp2p_retrigger_irq, qcom_smp2p_notify_in.
use crate::Name;

/// Per-bit interrupt configuration.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Edges {
    /// Report low-to-high changes.
    pub rising: u32,
    /// Report high-to-low changes.
    pub falling: u32,
    /// Deliver only enabled pins.
    pub enabled: u32,
}

impl Edges {
    /// Rising and falling interrupts for selected bits.
    pub const fn both(mask: u32) -> Self {
        Self {
            rising: mask,
            falling: mask,
            enabled: mask,
        }
    }
    /// Active edge mask, including software retriggers at the current level.
    #[inline]
    pub const fn active(self, previous: u32, value: u32, retrigger: u32) -> u32 {
        ((previous ^ value) | retrigger)
            & ((value & self.rising) | (!value & self.falling))
            & self.enabled
    }
}
/// Latched changes and the most recent remote value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Pending bits that met the edge and enable masks.
    pub pins: u32,
    /// Most recent sampled state.
    pub value: u32,
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Watch {
    pub(crate) name: Name,
    pub(crate) edges: Edges,
    pub(crate) value: Option<u32>,
    pub(crate) force: u32,
    pub(crate) pending: u32,
}
impl Watch {
    pub(crate) fn observe(&mut self, value: u32) {
        let active = self
            .edges
            .active(self.value.unwrap_or(0), value, self.force);
        self.force &= !active;
        self.pending |= active;
        self.value = Some(value);
    }
    pub(crate) fn take(&mut self, mask: u32) -> Option<Event> {
        let value = self.value?;
        let pins = self.pending & self.edges.enabled & mask;
        self.pending &= !pins;
        (pins != 0).then_some(Event { pins, value })
    }
}
