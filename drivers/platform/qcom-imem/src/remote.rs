//! Words about the remote processors.
use crate::{
    Error, Invalid, Result,
    error::{fits, read},
    regs::{NO_TIMEOUT, PARTITION, TIMEOUT},
};
use hw::Mmio;
use scm::memory::Region;

/// Whether to wait without limit for remote processors, because somebody
/// debugs them. linux: qcom_pil_timeouts_disabled.
pub fn timeouts_disabled(m: &impl Mmio, bytes: usize) -> Result<bool> {
    fits(bytes, 4)?;
    Ok(read(m, TIMEOUT)? == NO_TIMEOUT)
}

/// Decode one partition. `None` if the address or the size is zero, or if
/// it leaves the first 4 GiB, which the modem cannot mean.
pub const fn partition(word: u32) -> Option<Region> {
    let (base, size) = ((word as u64 & 0xffff) << 16, (word as u64 >> 16) << 16);
    if base == 0 || size == 0 || base + size > 1 << 32 {
        return None;
    }
    Some(Region { base, size })
}

/// Shared memory partitions that the modem wrote, to add to its crash
/// dump. The modem is not trusted: use only what lies in memory
/// that was assigned to it. linux: add_mpss_dsm_mem_ssr_dump.
pub fn modem_partitions(m: &impl Mmio, bytes: usize) -> Result<[Option<Region>; 4]> {
    if bytes == 0 || bytes > 16 || !bytes.is_multiple_of(4) {
        return Err(Invalid::Window.into());
    }
    let mut out = [None; 4];
    for (i, slot) in out[..bytes / 4].iter_mut().enumerate() {
        // All ones is no partition either.
        match m.read(PARTITION.at(i, 4)) {
            u32::MAX => return Err(Error::Gone),
            w => *slot = partition(w),
        }
    }
    Ok(out)
}
