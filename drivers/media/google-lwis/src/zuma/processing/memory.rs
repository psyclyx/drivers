//! Ordered DMA publication with direct registers or indirect pointers.
//!
//! Linux `lwis_io_buffer.c:lwis_io_buffer_write` treats packets as
//! caller-provided bytes. The public kernel interface does not define
//! the private PDMA opcodes. Bind only fields the caller owns.

use super::super::{Pointer, pointer::address};
use crate::{Buffer, Controller, Direction, Entry, Invalid, Register, Result, Span};
use hw::{DmaBuffer, Mmio};

/// Location of full little-endian address words in a caller-supplied
/// packet. Offsets are relative to the packet, in bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Patch {
    /// Low word of the shifted address.
    pub low: usize,
    /// Optional high word, disjoint from the low word.
    pub high: Option<usize>,
    /// Number of implicit zero address bits.
    pub shift: u8,
}
impl Patch {
    fn contains(self, at: usize) -> bool {
        self.low == at || self.high == Some(at)
    }
    fn overlaps(self, other: Self) -> bool {
        self.contains(other.low) || other.high.is_some_and(|i| self.contains(i))
    }
    fn fits(self, len: usize) -> bool {
        let word = |i: usize| i.is_multiple_of(4) && i.checked_add(4).is_some_and(|end| end <= len);
        word(self.low) && self.high.is_none_or(|n| n != self.low && word(n))
    }

    /// Patch both words only if the complete range and address fit.
    pub fn write(self, bytes: &mut [u8], span: Span) -> Result<()> {
        if !self.fits(bytes.len()) {
            return Err(Invalid::Packet.into());
        }
        let [lo, hi] = address(span, self.shift, self.high.is_some())?;
        bytes[self.low..self.low + 4].copy_from_slice(&lo.to_le_bytes());
        if let Some(i) = self.high {
            bytes[i..i + 4].copy_from_slice(&hi.to_le_bytes());
        }
        Ok(())
    }
}

/// Transfer direction and role in a one-shot job.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Read by the hardware.
    Input,
    /// Produced by the hardware.
    Output,
    /// One directly addressed packet read by the command engine.
    Command,
}

/// Destination of this mapping's address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Binding {
    /// Address registers written before issuing the hardware trigger.
    Direct(Pointer),
    /// Address words written into a command packet before DMA handoff.
    Indirect(Patch),
}
impl Binding {
    pub(super) fn contains(self, reg: Register) -> bool {
        matches!(self,Self::Direct(p) if p.contains(reg))
    }
    fn overlaps(self, other: Self) -> bool {
        match (self, other) {
            (Self::Direct(a), Self::Direct(b)) => a.overlaps(b),
            (Self::Indirect(a), Self::Indirect(b)) => a.overlaps(b),
            _ => false,
        }
    }
}

/// An owned mapping covering one image plane, statistics region,
/// command packet or other independently addressed hardware operand.
pub struct Slot<D> {
    pub(super) role: Role,
    pub(super) binding: Binding,
    pub(super) buffer: Buffer<D>,
    pub(super) span: Span,
}
impl<D: DmaBuffer> Slot<D> {
    /// Check the full span and direction before any register access.
    pub fn new(
        role: Role,
        binding: Binding,
        buffer: Buffer<D>,
        offset: usize,
        len: usize,
    ) -> Result<Self> {
        let direction = if role == Role::Output {
            Direction::FromDevice
        } else {
            Direction::ToDevice
        };
        if buffer.active().is_some()
            || !matches!(buffer.direction(), Direction::Bidirectional)
                && buffer.direction() != direction
        {
            return Err(Invalid::Ownership.into());
        }
        let span = buffer.span(offset, len)?;
        match binding {
            Binding::Direct(p) => {
                p.encode(span)?;
            }
            Binding::Indirect(p) => {
                if role == Role::Command || !p.fits(usize::MAX) {
                    return Err(Invalid::Packet.into());
                }
                address(span, p.shift, p.high.is_some())?;
            }
        }
        Ok(Self {
            role,
            binding,
            buffer,
            span,
        })
    }
}
impl<D> Slot<D> {
    /// Direction and purpose.
    #[must_use]
    pub const fn role(&self) -> Role {
        self.role
    }
    /// Direct register or indirect packet binding.
    #[must_use]
    pub const fn binding(&self) -> Binding {
        self.binding
    }
    /// Effective physical range including the caller's displacement.
    #[must_use]
    pub const fn span(&self) -> Span {
        self.span
    }
    /// Retrieve the original enrollment after the hardware is quiescent.
    pub fn into_buffers(self) -> Buffer<D> {
        self.buffer
    }

    pub(super) fn validate<M: Mmio, const N: usize>(
        &self,
        io: &Controller<'_, M, N>,
        packet_len: usize,
    ) -> Result<()> {
        match self.binding {
            Binding::Direct(p) => p.validate(io, self.span),
            Binding::Indirect(p) if p.fits(packet_len) => Ok(()),
            Binding::Indirect(_) => Err(Invalid::Packet.into()),
        }
    }
    pub(super) fn overlaps(&self, other: &Self) -> bool {
        self.span.overlaps(other.span) || self.binding.overlaps(other.binding)
    }
    pub(super) fn prepare(&self, entries: &mut [Entry<'_>; 2], packet: &mut [u8]) -> Result<()> {
        match self.binding {
            Binding::Direct(p) => *entries = p.entries(self.span)?,
            Binding::Indirect(p) => {
                *entries = [Entry::Ignore; 2];
                p.write(packet, self.span)?;
            }
        }
        Ok(())
    }
}
