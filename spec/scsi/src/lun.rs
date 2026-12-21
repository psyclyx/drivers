//! The 8-byte LUN field of SAM-5 (`struct scsi_lun`), as Linux
//! `int_to_scsilun` / `scsilun_to_int` (`drivers/scsi/scsi_common.c`)
//! convert it: level `i` of the integer LUN goes to bytes `2i` and
//! `2i + 1`, most significant first.

/// An 8-byte LUN.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Lun(pub [u8; 8]);

impl Lun {
    /// Linux `int_to_scsilun`.
    #[must_use]
    pub const fn from_u64(mut lun: u64) -> Self {
        let mut b = [0u8; 8];
        let mut i = 0;
        while i < 8 {
            if lun == 0 {
                break;
            }
            b[i] = ((lun >> 8) & 0xff) as u8;
            b[i + 1] = (lun & 0xff) as u8;
            lun >>= 16;
            i += 2;
        }
        Self(b)
    }
    /// Linux `scsilun_to_int`.
    #[must_use]
    pub const fn to_u64(self) -> u64 {
        let mut lun = 0u64;
        let mut i = 0;
        while i < 8 {
            lun |= (((self.0[i] as u64) << 8) | self.0[i + 1] as u64) << (i * 8);
            i += 2;
        }
        lun
    }
}

/// Invalid or incomplete REPORT LUNS result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportError {
    /// Invalid byte count or unrepresentable response length.
    Length,
    /// Device returned fewer bytes than its directory advertises.
    Truncated,
    /// Caller needs this many output entries.
    Capacity(usize),
}

/// Validate the eight-byte header and copy a complete REPORT LUNS list
/// into caller storage. Pass the number of bytes actually transferred
/// so a short transfer cannot expose stale entries in the DMA buffer.
pub fn report<B: hw::ByteSource + ?Sized>(
    src: &B,
    received: usize,
    entries: &mut [Lun],
) -> Result<usize, ReportError> {
    if received > src.len() {
        return Err(ReportError::Length);
    }
    if received < 8 {
        return Err(ReportError::Truncated);
    }
    let len = u32::from_be_bytes(src.array_at(0)) as usize;
    if !len.is_multiple_of(8) {
        return Err(ReportError::Length);
    }
    let count = len / 8;
    if count > entries.len() {
        return Err(ReportError::Capacity(count));
    }
    if len > received - 8 {
        return Err(ReportError::Truncated);
    }
    for (i, out) in entries[..count].iter_mut().enumerate() {
        *out = Lun(src.array_at((i + 1) * 8));
    }
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::Lun;
    use proptest::prelude::*;
    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn roundtrip(l: u64) {
            prop_assert_eq!(Lun::from_u64(l).to_u64(), l);
        }
    }
    #[test]
    fn report_never_uses_untransferred_tail() {
        use super::{ReportError, report};
        let mut b = [0; 24];
        b[3] = 16;
        b[9] = 7;
        b[16] = 0xc1;
        b[17] = 0x44;
        let mut out = [Lun([99; 8]); 3];
        assert_eq!(report(&b, 23, &mut out), Err(ReportError::Truncated));
        assert_eq!(report(&b, 24, &mut out[..1]), Err(ReportError::Capacity(2)));
        assert_eq!(out, [Lun([99; 8]); 3]);
        assert_eq!(report(&b, 24, &mut out), Ok(2));
        assert_eq!([out[0].to_u64(), out[1].to_u64()], [7, 0xc144]);
        assert_eq!(out[2], Lun([99; 8]));
        b[3] = 7;
        assert_eq!(report(&b, 24, &mut out), Err(ReportError::Length));
    }
    #[test]
    fn simple_lun_is_byte_one() {
        assert_eq!(Lun::from_u64(3).0, [0, 3, 0, 0, 0, 0, 0, 0]);
        assert_eq!(Lun::from_u64(0x0102).0, [1, 2, 0, 0, 0, 0, 0, 0]);
    }
}
