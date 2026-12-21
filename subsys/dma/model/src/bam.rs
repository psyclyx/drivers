//! Software BAM queues. The client test retires entries explicitly and
//! supplies actual producer byte counts. Payloads are never dereferenced.
use dma::bam::{Completion, Descriptor, Engine, Flags, Pipe};
use hw::{Barrier, Hal, Kind};
use std::collections::VecDeque;

#[derive(Default)]
struct Queue {
    pending: VecDeque<Descriptor>,
    retired: VecDeque<Completion>,
}
/// Pair with a fixed number of usable entries per pipe.
pub struct Model {
    /// Simulated latency for start and stop.
    pub latency: core::time::Duration,
    capacity: usize,
    queues: [Queue; 2],
    active: bool,
    error: Option<Kind>,
    gone: bool,
}
impl Model {
    /// Empty pair with symmetric FIFO capacities.
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        Self {
            capacity,
            latency: core::time::Duration::ZERO,
            queues: Default::default(),
            active: false,
            error: None,
            gone: false,
        }
    }
    /// Simulate a permanent removal.
    pub const fn vanish(&mut self) {
        self.gone = true;
    }
    /// Fail the next fallible engine operation.
    pub const fn inject(&mut self, e: Kind) {
        self.error = Some(e);
    }
    /// Inspect queued entries that have not retired.
    pub fn pending(&self, pipe: Pipe) -> impl Iterator<Item = Descriptor> + '_ {
        self.queues[pipe.index()].pending.iter().copied()
    }
    /// Complete the next descriptor. Simulate a peripheral-supplied EOT
    /// only on the producer side. Reject impossible lengths.
    pub fn retire(&mut self, pipe: Pipe, bytes: u16, eot: bool) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let q = &mut self.queues[pipe.index()];
        let descriptor = *q.pending.front().ok_or(Kind::Invalid)?;
        if u32::from(bytes) > descriptor.segment.len
            || (pipe == Pipe::Consumer && (eot || u32::from(bytes) != descriptor.segment.len))
        {
            return Err(Kind::Invalid);
        }
        q.pending.pop_front();
        let flags = if eot {
            descriptor.flags | Flags::EOT
        } else {
            descriptor.flags
        };
        q.retired.push_back(Completion {
            descriptor,
            bytes,
            flags,
        });
        Ok(())
    }
    fn check(&mut self) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if let Some(error) = self.error.take() {
            return Err(error);
        }
        Ok(())
    }
}
impl Engine for Model {
    type Error = Kind;
    async fn start<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Kind> {
        hw::wait::delay(h, self.latency).await;
        self.check()?;
        if self.active || self.capacity == 0 {
            return Err(Kind::Invalid);
        }
        self.active = true;
        Ok(())
    }
    fn free(&self, pipe: Pipe) -> usize {
        if !self.active || self.gone {
            return 0;
        }
        let q = &self.queues[pipe.index()];
        self.capacity - q.pending.len() - q.retired.len()
    }
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        _: &B,
        pipe: Pipe,
        descriptors: &[Descriptor],
    ) -> Result<(), Kind> {
        self.check()?;
        if descriptors.is_empty()
            || descriptors.len() > self.free(pipe)
            || descriptors.iter().any(|d| d.validate(pipe).is_err())
        {
            return Err(Kind::Invalid);
        }
        self.queues[pipe.index()].pending.extend(descriptors);
        Ok(())
    }
    fn poll<B: Barrier + ?Sized>(&mut self, _: &B, pipe: Pipe) -> Result<Option<Completion>, Kind> {
        self.check()?;
        if !self.active {
            return Err(Kind::Invalid);
        }
        Ok(self.queues[pipe.index()].retired.pop_front())
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Kind> {
        hw::wait::delay(h, self.latency).await;
        self.check()?;
        self.queues = Default::default();
        self.active = false;
        Ok(())
    }
}
