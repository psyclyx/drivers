//! Flash Memory Protector in key distribution network (KDN) mode.
//!
//! [Provider] establishes MKE=1, DT=0, KE=0 via GSA, SMCCC and HSI2.
//! Only slot indices and data-unit numbers enter the descriptors.
//! Stop submissions and drain I/O before changing a slot.
//!
//! linux: `drivers/ufs/ufs-exynos-crypto.c`, `pixel_ufs_crypto_fill_prdt()`
//! and `include/linux/gsa/gsa_kdn.h`.

use crate::{IssueError, wire::utrd::prdt_entry};
use hw::Segment;
mod provider;
pub use provider::{INITIALIZE, Provider, RESUME, SECURITY, configured};

/// PRDT stride with PRDT-based initialization vectors.
pub const ENTRY_SIZE: usize = 128;
/// One segment holds one data unit for encrypted transfers.
pub const DATA_UNIT: u32 = 4096;
/// Usable wrapped-key indices are 0 through 14.
pub const SLOTS: u8 = gsa::kdn::SLOTS;

/// An externally provisioned keyslot and the first data unit number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Context {
    /// KDN slot.
    pub slot: u8,
    /// Logical data unit number of the first segment.
    pub dun: u64,
}

/// Encode a single entry. The low 18 bits of DES3 still describe the
/// length. The remaining fields are cleared even when a tag moves from
/// an encrypted request to an unencrypted one. FMP consumes IV bytes in
/// reverse order, unlike a standard UFSHCI transfer descriptor.
#[inline]
pub fn entry(
    seg: Segment,
    s64: bool,
    crypto: Option<Context>,
    index: u16,
) -> Result<[u8; ENTRY_SIZE], IssueError> {
    if seg.len > DATA_UNIT {
        return Err(IssueError::SegmentTooLarge);
    }
    let base = prdt_entry(seg.addr, seg.len, s64)?;
    let mut out = [0; ENTRY_SIZE];
    out[..base.len()].copy_from_slice(&base);
    if let Some(Context { slot, dun }) = crypto {
        if seg.len != DATA_UNIT || slot >= SLOTS {
            return Err(IssueError::Crypto);
        }
        let des3 = (DATA_UNIT - 1) | (u32::from(slot) << 18) | (1 << 31);
        let iv = dun
            .checked_add(u64::from(index))
            .ok_or(IssueError::Crypto)?;
        out[12..16].copy_from_slice(&des3.to_le_bytes());
        out[24..32].copy_from_slice(&iv.to_be_bytes());
    }
    Ok(out)
}
