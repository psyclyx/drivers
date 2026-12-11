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
    fn simple_lun_is_byte_one() {
        assert_eq!(Lun::from_u64(3).0, [0, 3, 0, 0, 0, 0, 0, 0]);
        assert_eq!(Lun::from_u64(0x0102).0, [1, 2, 0, 0, 0, 0, 0, 0]);
    }
}
