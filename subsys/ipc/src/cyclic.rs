//! Counter protocol for a mapped, one-way service ring.
//!
//! The host serializes local operations and discards every snapshot on
//! reset. A bus segment identifies storage within a binding, and never
//! grants read or write permission by itself.
use crate::BusError;
use hw::Segment;

/// Ownership of payload publication, relative to the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flow {
    /// Remote producer. The host observes progress without acknowledging.
    Input,
    /// Host producer. The remote can only consume committed data.
    Output,
}

/// Byte counters wrap independently of the physical ring cursor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Provider-assigned identifier within the binding generation.
    /// Distinguishes services that use the same physical storage.
    pub channel: u32,
    /// Provider reset generation. Keep snapshots with one controller.
    pub generation: u64,
    /// Producer identity.
    pub flow: Flow,
    /// Address and extent in the provider's DMA address space.
    pub buffer: Segment,
    /// Producer byte count modulo 2^32.
    pub tx: u32,
    /// Consumer byte count modulo 2^32.
    pub rx: u32,
    /// Host write offset on output, host read offset on input.
    pub cursor: u32,
}
impl Snapshot {
    /// Number of outstanding bytes modulo 2^32. A continuously produced
    /// input can overwrite its oldest data many times.
    pub const fn pending(self) -> u32 {
        self.tx.wrapping_sub(self.rx)
    }
    /// Counter advanced by the other side.
    pub const fn remote(self) -> u32 {
        match self.flow {
            Flow::Input => self.tx,
            Flow::Output => self.rx,
        }
    }
    /// Nonempty buffer, representable end, valid host cursor, and at
    /// most one ring of outstanding output.
    pub const fn valid(self) -> bool {
        self.cursor < self.buffer.len
            && self
                .buffer
                .addr
                .0
                .checked_add(self.buffer.len as u64)
                .is_some()
            && (matches!(self.flow, Flow::Input) || self.pending() <= self.buffer.len)
    }
    /// Writable bytes in this observation. No host writes on input.
    pub const fn writable(self) -> Option<u32> {
        if self.valid() && matches!(self.flow, Flow::Output) {
            Some(self.buffer.len - self.pending())
        } else {
            None
        }
    }
    /// The same live binding and host position, allowing the remote
    /// side to make progress. Replace the generation on reset even if
    /// the service, addresses and initial counters are identical.
    pub fn follows(self, last: Self) -> bool {
        self.valid()
            && last.valid()
            && self.channel == last.channel
            && self.generation == last.generation
            && self.flow == last.flow
            && self.buffer == last.buffer
            && self.cursor == last.cursor
            && match self.flow {
                Flow::Input => self.rx == last.rx,
                Flow::Output => self.tx == last.tx && self.pending() <= last.pending(),
            }
    }
    /// Expected local state after committing a prefix of the free space.
    /// A later observation can report additional remote progress.
    pub const fn advanced(self, bytes: u32) -> Option<Self> {
        if let Some(n) = self.writable()
            && bytes <= n
        {
            let tail = self.buffer.len - self.cursor;
            Some(Self {
                tx: self.tx.wrapping_add(bytes),
                cursor: if bytes >= tail {
                    bytes - tail
                } else {
                    self.cursor + bytes
                },
                ..self
            })
        } else {
            None
        }
    }
}

/// Mapped stream without data copying. Each loan refers to one service
/// and direction. Authorize and bind the actual payload mapping through
/// the provider. Sample frequently enough to avoid missing a full 2^32
/// bytes of peer advancement.
pub trait Cyclic {
    /// Provider failure.
    type Error: BusError;
    /// Acquire a valid cursor and counts, ordering subsequent host reads.
    fn snapshot(&self) -> Result<Snapshot, Self::Error>;
    /// Publish already initialized host output. The provider orders DMA
    /// before the producer update. Require that the current snapshot
    /// [follows](Snapshot::follows) `seen` and `seen.advanced(bytes)`
    /// succeeds. Errors leave the local producer unchanged.
    fn publish(&mut self, seen: Snapshot, bytes: u32) -> Result<(), Self::Error>;
}
impl<C: Cyclic + ?Sized> Cyclic for &mut C {
    type Error = C::Error;
    fn snapshot(&self) -> Result<Snapshot, Self::Error> {
        (**self).snapshot()
    }
    fn publish(&mut self, seen: Snapshot, bytes: u32) -> Result<(), Self::Error> {
        (**self).publish(seen, bytes)
    }
}
