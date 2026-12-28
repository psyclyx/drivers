//! Borrow rings with different channel counts for ordered suspend and resume.
use super::{QueueState, Queues, Transfer, available};
use crate::{Channel, Controller, EventRing, Result, row::Row};
use hw::{DmaBuffer, Hal, Mmio};

/// Exclusive borrow of an event ring and all its local GPI/GCI channels.
/// Different channel counts can share one caller-provided slice of
/// groups. No transfer, descriptor, DMA or completion state is detached.
#[must_use]
pub struct Group<'a, 'q, M, D> {
    m: &'a mut M,
    pub(crate) row: &'static Row,
    pub(crate) event: EventRing,
    pub(crate) events: &'a mut D,
    pub(crate) update: Option<&'a mut D>,
    pub(crate) channels: &'a mut [Transfer<'q, D>],
    pub(crate) state: &'a mut QueueState,
    pub(crate) cursor: &'a mut u32,
    pub(crate) outstanding: u32,
}
impl<'q, M: Mmio, D: DmaBuffer, const N: usize> Queues<'q, M, D, N> {
    /// Borrow the whole queue group for retention or resume. Keep all
    /// allocations and mappings live until the channels are released.
    pub fn group(&mut self) -> Group<'_, 'q, M, D> {
        Group {
            m: &mut self.m,
            row: self.row,
            event: self.event,
            events: &mut self.events,
            update: self.update.as_mut(),
            channels: &mut self.channels,
            state: &mut self.state,
            cursor: &mut self.cursor,
            outstanding: self.outstanding,
        }
    }
}
impl<M: Mmio, D: DmaBuffer> Group<'_, '_, M, D> {
    /// Event ring identity and interrupt policy.
    pub const fn event(&self) -> EventRing {
        self.event
    }
    /// Lifecycle shared with the underlying queues.
    pub const fn state(&self) -> QueueState {
        *self.state
    }
    /// Assigned channels in queue order.
    pub fn members(&self) -> impl ExactSizeIterator<Item = Channel> + '_ {
        self.channels.iter().map(|t| t.channel)
    }
    /// True when there are no staged descriptors, all producers are
    /// drained, every receiver has a published buffer and no device
    /// completion is waiting to be serviced. Check after stop to detect
    /// a late packet, leaving all completions and ownership untouched.
    pub fn quiet(&self) -> Result<bool> {
        let n = available(
            self.m,
            self.row.ev.at(4, 4).at(self.event.id as usize, 128),
            self.events,
            self.update.as_deref(),
            *self.cursor,
            self.outstanding,
            *self.state,
        )?;
        Ok(n == 0
            && self.channels.iter().all(|t| {
                !t.ring.needs_doorbell() && t.channel.kind.producer() == t.ring.is_empty()
            }))
    }
    /// Pause all channels, coalescing first, preserving posted buffers.
    /// Resume the same operation after cancellation of a published command.
    pub async fn pause<G: Mmio>(&mut self, c: &mut Controller<G>, h: &impl Hal) -> Result<()> {
        c.stop_group(h, self, false).await
    }
    /// Start or resume all channels, coalescing first.
    pub async fn start<G: Mmio>(&mut self, c: &mut Controller<G>, h: &impl Hal) -> Result<()> {
        c.start_group(h, self).await
    }
}
