//! Compose nonoverlapping cells on two physical nonvolatile memories.
use crate::{Reader, Writer};
use hw::{Diag, Kind, Sleep, error::BusError};

/// One nonempty logical interval mapped onto a provider's own address
/// space. Neither endpoint may wrap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    start: u32,
    end: u32,
    local: u32,
}
impl Span {
    /// Map `bytes` beginning at `logical` onto `local` in this provider.
    pub const fn new(logical: u32, local: u32, bytes: u32) -> Option<Self> {
        if bytes == 0 || local.checked_add(bytes - 1).is_none() {
            return None;
        }
        let Some(end) = logical.checked_add(bytes - 1) else {
            return None;
        };
        Some(Self {
            start: logical,
            end,
            local,
        })
    }
    /// Translate one complete transaction without crossing a boundary.
    /// A zero-length request must still start inside the interval.
    pub const fn map(self, offset: u32, len: usize) -> Option<u32> {
        if offset < self.start || offset > self.end || len as u64 > 1 + (self.end - offset) as u64 {
            return None;
        }
        Some(self.local + (offset - self.start))
    }
    /// Whether any logical byte belongs to both spans.
    pub const fn overlaps(self, other: Self) -> bool {
        self.start <= other.end && other.start <= self.end
    }
}
/// One mapped provider. Select its bus within the caller's context.
/// To share an adapter pass the identity function for both providers.
pub struct Port<'a, P: ?Sized, C: ?Sized, B: ?Sized> {
    /// Physical memory.
    pub provider: &'a mut P,
    /// Caller-owned bus selector.
    pub bus: fn(&mut C) -> &mut B,
    /// Address translation.
    pub span: Span,
}
/// Two mapped providers. Each access must fit in one span, including
/// when the spans are adjacent. Reads work with read-only memories.
/// Writes require two writable providers.
pub struct Pair<'a, C: ?Sized, L: ?Sized, A: ?Sized, R: ?Sized, B: ?Sized> {
    left: Port<'a, L, C, A>,
    right: Port<'a, R, C, B>,
}
impl<'a, C: ?Sized, L: ?Sized, A: ?Sized, R: ?Sized, B: ?Sized> Pair<'a, C, L, A, R, B> {
    /// Validate the logical map before any I/O. Check physical span
    /// ownership and provider capacities when binding.
    pub fn new(left: Port<'a, L, C, A>, right: Port<'a, R, C, B>) -> Option<Self> {
        if left.span.overlaps(right.span) {
            None
        } else {
            Some(Self { left, right })
        }
    }
}
impl<C: ?Sized, L: Reader<A> + ?Sized, A: ?Sized, R: Reader<B> + ?Sized, B: ?Sized> Reader<C>
    for Pair<'_, C, L, A, R, B>
{
    type Error = Kind;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut C,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<(), Kind> {
        if let Some(local) = self.left.span.map(offset, out.len()) {
            self.left
                .provider
                .read_at((self.left.bus)(b), h, local, out)
                .await
                .map_err(|e| e.bus_kind())
        } else if let Some(local) = self.right.span.map(offset, out.len()) {
            self.right
                .provider
                .read_at((self.right.bus)(b), h, local, out)
                .await
                .map_err(|e| e.bus_kind())
        } else {
            Err(Kind::Invalid)
        }
    }
}
impl<C: ?Sized, L: Writer<A> + ?Sized, A: ?Sized, R: Writer<B> + ?Sized, B: ?Sized> Writer<C>
    for Pair<'_, C, L, A, R, B>
{
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut C,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> Result<(), Kind> {
        if let Some(local) = self.left.span.map(offset, data.len()) {
            self.left
                .provider
                .write_at((self.left.bus)(b), h, local, data)
                .await
                .map_err(|e| e.bus_kind())
        } else if let Some(local) = self.right.span.map(offset, data.len()) {
            self.right
                .provider
                .write_at((self.right.bus)(b), h, local, data)
                .await
                .map_err(|e| e.bus_kind())
        } else {
            Err(Kind::Invalid)
        }
    }
}
