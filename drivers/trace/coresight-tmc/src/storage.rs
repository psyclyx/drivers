//! Caller-owned storage pinned across a capture.
use crate::{
    Caps, Fault, Invalid, Kind, Result,
    wire::{self, Entry, PAGE},
};
use hw::{DmaBuffer, Segment};

/// Exclusive mappings for the lifetime of a trace session.
/// Only choose `Scatter` on an integration that permits SG walks.
pub enum Storage<'a, D> {
    /// ETB or ETF internal SRAM.
    Internal,
    /// One contiguous ETR data area.
    Flat(D),
    /// Contiguous device aperture owned and consumed by a downstream
    /// peripheral. The host keeps this peer mapping pinned until stop.
    Peer(Segment),
    /// ETR native scatter/gather. Pages are in logical stream order.
    Scatter {
        /// Contiguous storage sized by [`wire::table_size`].
        table: D,
        /// Distinct 4 KiB buffers with 4 KiB alignment.
        pages: &'a mut [D],
    },
}

#[derive(Clone, Copy)]
pub(super) struct Layout {
    pub base: u64,
    pub bytes: usize,
    pub table: bool,
}
fn address<D: DmaBuffer>(b: &D, bits: u8, align: usize, len: usize) -> Result<u64> {
    if b.len() < len {
        return Err(Invalid::Size.into());
    }
    span(b.bus_addr().0, bits, align, len)
}
pub(crate) fn span(addr: u64, bits: u8, align: usize, len: usize) -> Result<u64> {
    if len == 0 || !len.is_multiple_of(align) {
        return Err(Invalid::Size.into());
    }
    if addr & (align as u64 - 1) != 0
        || addr
            .checked_add(len as u64)
            .is_none_or(|end| end > (1u64 << bits))
    {
        return Err(Invalid::Address.into());
    }
    Ok(addr)
}

fn checked_size(bytes: usize) -> Result<usize> {
    if bytes == 0 || bytes & 3 != 0 || bytes / 4 >= u32::MAX as usize {
        return Err(Invalid::Size.into());
    }
    Ok(bytes)
}
fn page_count_bytes(pages: usize) -> Result<usize> {
    checked_size(pages.checked_mul(PAGE).ok_or(Invalid::Size)?)
}

impl<D: DmaBuffer> Storage<'_, D> {
    pub(super) fn layout(&self, caps: Caps, sram: usize) -> Result<Layout> {
        let external = caps.kind == Kind::Etr;
        if external == matches!(self, Self::Internal) {
            return Err(Invalid::Mode.into());
        }
        match self {
            Self::Internal => Ok(Layout {
                base: 0,
                bytes: checked_size(sram)?,
                table: false,
            }),
            Self::Peer(seg) => {
                let bytes = checked_size(seg.len as usize)?;
                let base = span(seg.addr.0, caps.address_bits, caps.alignment(), bytes)?;
                Ok(Layout {
                    base,
                    bytes,
                    table: false,
                })
            }
            Self::Flat(b) => {
                let bytes = checked_size(b.len())?;
                let base = address(b, caps.address_bits, caps.alignment(), bytes)?;
                Ok(Layout {
                    base,
                    bytes,
                    table: false,
                })
            }
            Self::Scatter { table, pages } => {
                if !caps.scatter {
                    return Err(crate::Unsupported::Scatter.into());
                }
                let bytes = page_count_bytes(pages.len())?;
                let space = wire::table_size(pages.len())?;
                let bits = caps.address_bits.min(40);
                let base = address(table, bits, PAGE, space)?;
                // A conflicting descriptor or data page would let a trace
                // write alter the next DMA destination or destroy the ring.
                let mut high = None;
                for (i, page) in pages.iter().enumerate() {
                    if page.len() != PAGE {
                        return Err(Invalid::Size.into());
                    }
                    let addr = address(page, bits, PAGE, PAGE)?;
                    if (base..base + space as u64).contains(&addr)
                        || (high.is_some_and(|last| addr <= last)
                            && pages[..i].iter().any(|p| p.bus_addr().0 == addr))
                    {
                        return Err(Invalid::Overlap.into());
                    }
                    high = Some(high.unwrap_or(0).max(addr));
                }
                Ok(Layout {
                    base,
                    bytes,
                    table: true,
                })
            }
        }
    }
    // linux: tmc_etr_sg_table_populate. Consume the very last table
    // slot for data when the chain ends exactly at that boundary.
    pub(super) fn prepare(&mut self) -> Result<()> {
        match self {
            Self::Internal | Self::Peer(_) => (),
            Self::Flat(b) => hand_off(b),
            Self::Scatter { table, pages } => {
                let space = wire::table_size(pages.len())?;
                table.zero(0, space);
                let mut off = 0;
                let last = pages.len() - 1;
                for (i, p) in pages.iter_mut().enumerate() {
                    if off % PAGE == PAGE - 4 && i != last {
                        let next = table.bus_addr().0 + (off + 4) as u64;
                        table.write_u32_le(off, wire::entry(next, Entry::Link)?);
                        off += 4;
                    }
                    let k = if i == last {
                        Entry::Last
                    } else {
                        Entry::Normal
                    };
                    table.write_u32_le(off, wire::entry(p.bus_addr().0, k)?);
                    hand_off(p);
                    off += 4;
                }
                table.sync_for_device(0, space);
            }
        }
        Ok(())
    }
    pub(super) fn finish(&self) {
        match self {
            Self::Internal | Self::Peer(_) => (),
            Self::Flat(b) => b.sync_for_cpu(0, b.len()),
            Self::Scatter { table, pages } => {
                for p in pages.iter() {
                    p.sync_for_cpu(0, PAGE);
                }
                if let Ok(len) = wire::table_size(pages.len()) {
                    table.sync_for_cpu(0, len);
                }
            }
        }
    }
    pub(super) fn offset(&self, ptr: u64) -> Result<usize> {
        match self {
            Self::Internal | Self::Peer(_) => Err(Invalid::Mode.into()),
            Self::Flat(b) => {
                let off = ptr.wrapping_sub(b.bus_addr().0);
                if off < b.len() as u64 {
                    Ok(off as usize)
                } else {
                    Err(Fault::Pointer.into())
                }
            }
            Self::Scatter { pages, .. } => {
                let lo = (ptr as usize) & (PAGE - 1);
                let base = ptr - lo as u64;
                pages
                    .iter()
                    .position(|p| p.bus_addr().0 == base)
                    .map(|i| i * PAGE + lo)
                    .ok_or_else(|| Fault::Pointer.into())
            }
        }
    }
    // Caller caps the copy to at most one full revolution.
    pub(super) fn copy(&self, at: &mut usize, capacity: usize, mut out: &mut [u8], live: bool) {
        while !out.is_empty() {
            let (p, off) = match self {
                Self::Internal | Self::Peer(_) => return,
                Self::Flat(b) => (b, *at),
                Self::Scatter { pages, .. } => (&pages[*at / PAGE], *at % PAGE),
            };
            let n = out.len().min(p.len() - off);
            // Frozen captures already synchronized the entire buffer.
            // During a live read only take the completed part of each page.
            if live {
                p.sync_for_cpu(off, n);
            }
            p.read_bytes(off, &mut out[..n]);
            if live {
                p.sync_for_device(off, n);
            }
            out = &mut out[n..];
            *at += n;
            if *at == capacity {
                *at = 0;
            }
        }
    }
}
fn hand_off(b: &mut impl DmaBuffer) {
    // Make stale bytes unobservable even if the producer writes a short frame.
    b.zero(0, b.len());
    b.sync_for_device(0, b.len());
}
