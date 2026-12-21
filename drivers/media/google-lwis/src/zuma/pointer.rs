//! Trusted pointer register bindings for camera transaction programs.
use crate::{Entry, Invalid, Register, Response, Result, Span, Width};
use hw::Mmio;

/// Location and representation of an externally specified DMA pointer.
/// Registers are dedicated full dwords. `shift` counts address LSBs
/// omitted due to alignment. A value of zero encodes byte addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pointer {
    /// Low dword of the shifted address.
    pub low: Register,
    /// Optional high dword, written after the low dword.
    pub high: Option<Register>,
    /// Number of implicit zero bits.
    pub shift: u8,
}
impl Pointer {
    /// Encode both words without losing significant bits in the first
    /// or last byte address.
    pub fn encode(self, span: Span) -> Result<[u32; 2]> {
        if self.low.width != Width::W32
            || !self.low.offset.is_multiple_of(4)
            || self.high.is_some_and(|r| {
                r.width != Width::W32 || !r.offset.is_multiple_of(4) || r == self.low
            })
        {
            return Err(Invalid::Width.into());
        }
        address(span, self.shift, self.high.is_some())
    }

    pub(super) fn entries(self, span: Span) -> Result<[Entry<'static>; 2]> {
        let [lo, hi] = self.encode(span)?;
        Ok([
            Entry::Write(self.low, u64::from(lo)),
            self.high
                .map_or(Entry::Ignore, |reg| Entry::Write(reg, u64::from(hi))),
        ])
    }
    pub(super) fn contains(self, reg: Register) -> bool {
        reg == self.low || Some(reg) == self.high
    }
    pub(super) fn overlaps(self, other: Self) -> bool {
        self.contains(other.low) || other.high.is_some_and(|reg| self.contains(reg))
    }
    pub(super) fn validate<M: Mmio, const N: usize>(
        self,
        io: &crate::Controller<'_, M, N>,
        span: Span,
    ) -> Result<()> {
        for reg in [Some(self.low), self.high].into_iter().flatten() {
            if crate::regs::block(&io.blocks, reg.block)?.width() != Width::W32 {
                return Err(Invalid::Width.into());
            }
        }
        io.preflight(&self.entries(span)?, &Response::empty(), &(), true)
    }
}

pub(super) fn address(span: Span, shift: u8, high: bool) -> Result<[u32; 2]> {
    let first = span.address().0;
    let last = first + (span.bytes() - 1) as u64;
    if shift > 31
        || !first.is_multiple_of(1u64 << shift)
        || !high && (last >> shift) > u64::from(u32::MAX)
    {
        return Err(Invalid::Span.into());
    }
    let address = first >> shift;
    Ok([address as u32, (address >> 32) as u32])
}
