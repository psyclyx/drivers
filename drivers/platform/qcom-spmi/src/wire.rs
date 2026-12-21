//! Command fields and the two v5 channel strides.
use spmi::Peripheral;

/// Maximum number of APIDs.
pub const CHANNELS: usize = 512;
/// Parsed entry, including hardware interrupt and write ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Peripheral page.
    pub page: Peripheral,
    /// Execution environment.
    pub owner: u8,
    /// This channel owns the interrupt.
    pub irq: bool,
}
impl Entry {
    /// APID_MAP and OWNERSHIP_TABLE. A zero map word is unused.
    pub const fn decode(map: u32, owner: u32) -> Option<Self> {
        if map == 0 {
            return None;
        }
        match Peripheral::from_id(((map >> 8) & 4095) as u16) {
            Some(page) => Some(Self {
                page,
                owner: (owner & 7) as u8,
                irq: map & (1 << 24) != 0,
            }),
            None => None,
        }
    }
}
/// APID to channel offset. The observer bank is also indexed by EE.
pub const fn offset(apid: u16, ee: u8, read: bool) -> usize {
    let apid = (apid & 511) as usize;
    if read {
        ((ee & 7) as usize) * 65536 + apid * 128
    } else {
        apid * 65536
    }
}
/// Encode an extended-long read or write. Caller validates the span.
pub const fn command(read: bool, reg: u8, len: usize) -> u32 {
    ((read as u32) << 27) | ((reg as u32) << 4) | ((len.wrapping_sub(1) as u32) & 7)
}
pub use spmi::irq::sense;

/// Owner status word index and APID select bit in one execution environment.
#[inline]
#[must_use]
pub const fn summary(apid: u16) -> (usize, u32) {
    (((apid as usize) & (CHANNELS - 1)) >> 5, 1 << (apid & 31))
}
/// Consume the next pending line in the order used by periph_interrupt.
#[inline]
pub(crate) const fn pop(mask: u8) -> Option<(u8, u8)> {
    if mask == 0 {
        None
    } else {
        Some((mask.trailing_zeros() as u8, mask & (mask - 1)))
    }
}
