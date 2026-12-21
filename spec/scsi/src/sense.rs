//! Sense data (SPC-4 4.5): keys, the fixed and descriptor formats, and
//! Linux's `scsi_normalize_sense` / `scsi_sense_desc_find`
//! (`drivers/scsi/scsi_common.c`).

use hw::ByteSource;

/// Sense keys (`include/scsi/scsi_proto.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum SenseKey {
    /// NO SENSE.
    #[default]
    NoSense = 0x0,
    /// RECOVERED ERROR.
    RecoveredError = 0x1,
    /// NOT READY.
    NotReady = 0x2,
    /// MEDIUM ERROR.
    MediumError = 0x3,
    /// HARDWARE ERROR.
    HardwareError = 0x4,
    /// ILLEGAL REQUEST.
    IllegalRequest = 0x5,
    /// UNIT ATTENTION.
    UnitAttention = 0x6,
    /// DATA PROTECT.
    DataProtect = 0x7,
    /// BLANK CHECK.
    BlankCheck = 0x8,
    /// VENDOR SPECIFIC.
    VendorSpecific = 0x9,
    /// COPY ABORTED.
    CopyAborted = 0xa,
    /// ABORTED COMMAND.
    AbortedCommand = 0xb,
    /// Reserved (0xc).
    Reserved = 0xc,
    /// VOLUME OVERFLOW.
    VolumeOverflow = 0xd,
    /// MISCOMPARE.
    Miscompare = 0xe,
    /// COMPLETED.
    Completed = 0xf,
}

impl SenseKey {
    /// From the 4-bit field.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0xf {
            0x0 => Self::NoSense,
            0x1 => Self::RecoveredError,
            0x2 => Self::NotReady,
            0x3 => Self::MediumError,
            0x4 => Self::HardwareError,
            0x5 => Self::IllegalRequest,
            0x6 => Self::UnitAttention,
            0x7 => Self::DataProtect,
            0x8 => Self::BlankCheck,
            0x9 => Self::VendorSpecific,
            0xa => Self::CopyAborted,
            0xb => Self::AbortedCommand,
            0xc => Self::Reserved,
            0xd => Self::VolumeOverflow,
            0xe => Self::Miscompare,
            _ => Self::Completed,
        }
    }
    /// The 4-bit field.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        self as u8
    }
}

/// Additional sense codes a transport acts on (`include/scsi/scsi_proto.h`).
pub mod asc {
    /// NO ADDITIONAL SENSE INFORMATION (`NO_ADDITIONAL_SENSE_INFORMATION`).
    pub const NO_ADDITIONAL_SENSE: u16 = 0x0000;
    /// LOGICAL UNIT NOT READY, CAUSE NOT REPORTABLE.
    pub const LUN_NOT_READY: u8 = 0x04;
    /// INVALID COMMAND OPERATION CODE.
    pub const INVALID_OPCODE: u8 = 0x20;
    /// LOGICAL BLOCK ADDRESS OUT OF RANGE.
    pub const LBA_OUT_OF_RANGE: u8 = 0x21;
    /// INVALID FIELD IN CDB.
    pub const INVALID_FIELD_IN_CDB: u8 = 0x24;
    /// Invalid field in a parameter list.
    pub const INVALID_FIELD_IN_PARAMETER_LIST: u8 = 0x26;
    /// LOGICAL UNIT NOT SUPPORTED.
    pub const LUN_NOT_SUPPORTED: u8 = 0x25;
    /// NOT READY TO READY CHANGE, MEDIUM MAY HAVE CHANGED.
    pub const MEDIUM_CHANGED: u8 = 0x28;
    /// POWER ON, RESET, OR BUS DEVICE RESET OCCURRED.
    pub const RESET_OCCURRED: u8 = 0x29;
    /// MEDIUM NOT PRESENT.
    pub const MEDIUM_NOT_PRESENT: u8 = 0x3a;
    /// WRITE PROTECTED.
    pub const WRITE_PROTECTED: u8 = 0x27;
}

/// The normalised view Linux keeps as `struct scsi_sense_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Sense {
    /// Response code with bit 7 (VALID) stripped: 0x70/0x71 fixed,
    /// 0x72/0x73 descriptor.
    pub response_code: u8,
    /// Sense key.
    pub sense_key: SenseKey,
    /// Additional sense code.
    pub asc: u8,
    /// Additional sense code qualifier.
    pub ascq: u8,
    /// Additional sense length (descriptor format only; 0 for fixed, as
    /// Linux leaves it).
    pub additional_length: u8,
}

impl Sense {
    /// Linux `scsi_normalize_sense`: decode whatever fits in `buf`.
    /// `None` when the buffer is empty or the response code is not a sense
    /// format (`scsi_sense_valid`).
    #[must_use]
    pub fn normalize<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        let mut sb_len = buf.len();
        if sb_len == 0 {
            return None;
        }
        let response_code = buf.u8_at(0) & 0x7f;
        if response_code & 0x70 != 0x70 {
            return None;
        }
        let mut s = Self {
            response_code,
            ..Self::default()
        };
        let at = |i: usize| if i < buf.len() { buf.u8_at(i) } else { 0 };
        if response_code >= 0x72 {
            if sb_len > 1 {
                s.sense_key = SenseKey::from_raw(at(1));
            }
            if sb_len > 2 {
                s.asc = at(2);
            }
            if sb_len > 3 {
                s.ascq = at(3);
            }
            if sb_len > 7 {
                s.additional_length = at(7);
            }
        } else {
            if sb_len > 2 {
                s.sense_key = SenseKey::from_raw(at(2));
            }
            if sb_len > 7 {
                sb_len = sb_len.min(usize::from(at(7)) + 8);
                if sb_len > 12 {
                    s.asc = at(12);
                }
                if sb_len > 13 {
                    s.ascq = at(13);
                }
            }
        }
        Some(s)
    }

    /// Is this the descriptor format?
    #[inline]
    #[must_use]
    pub const fn is_descriptor(&self) -> bool {
        self.response_code >= 0x72
    }

    /// Additional sense code and qualifier as one 16-bit value, Linux
    /// `sense_code` (`scsi_sense_code`).
    #[inline]
    #[must_use]
    pub const fn sense_code(&self) -> u16 {
        ((self.asc as u16) << 8) | self.ascq as u16
    }

    /// "Empty" sense: NO SENSE with no additional information, which the
    /// usb-storage auto-sense treats as "everything worked" when the
    /// transport said so (`usb_stor_invoke_transport`).
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        matches!(self.sense_key, SenseKey::NoSense) && self.sense_code() == asc::NO_ADDITIONAL_SENSE
    }
}

/// Linux `scsi_sense_desc_find`: offset of the first descriptor of
/// `desc_type` in a descriptor-format sense buffer, or `None`.
#[must_use]
pub fn desc_find<B: ByteSource + ?Sized>(buf: &B, desc_type: u8) -> Option<usize> {
    let sb_len = buf.len();
    if sb_len < 8 {
        return None;
    }
    let add_sen_len = usize::from(buf.u8_at(7));
    if add_sen_len == 0 {
        return None;
    }
    let rc = buf.u8_at(0);
    if !(0x72..=0x73).contains(&rc) {
        return None;
    }
    let add_sen_len = add_sen_len.min(sb_len - 8);
    let mut descp = 8usize;
    let mut k = 0usize;
    let mut desc_len = 0usize;
    while k < add_sen_len {
        descp += desc_len;
        let add_len: Option<usize> = if k + 1 < add_sen_len {
            Some(usize::from(buf.u8_at(descp + 1)))
        } else {
            None
        };
        desc_len = add_len.map_or(1, |l| l + 2);
        if buf.u8_at(descp) == desc_type {
            return Some(descp);
        }
        let Some(_) = add_len else { break };
        k += desc_len;
    }
    None
}

/// The FILEMARK/ILI bits Linux reads from fixed byte 2 (or the block
/// command descriptor's byte 3) to decide whether empty sense is really
/// empty (`usb_stor_invoke_transport`: `fm_ili`).
#[must_use]
pub fn filemark_ili<B: ByteSource + ?Sized>(buf: &B) -> u8 {
    let v = match desc_find(buf, 4) {
        Some(off) if off + 3 < buf.len() => buf.u8_at(off + 3),
        _ if buf.len() > 2 => buf.u8_at(2),
        _ => 0,
    };
    v & 0xa0
}

/// An 18-byte fixed-format sense block (`usb_stor_sense_invalidCDB` is
/// `fixed_sense(IllegalRequest, 0x24, 0)`).
#[must_use]
pub const fn fixed_sense(key: SenseKey, asc: u8, ascq: u8) -> [u8; 18] {
    let mut b = [0u8; 18];
    b[0] = 0x70;
    b[2] = key.raw();
    b[7] = 0x0a;
    b[12] = asc;
    b[13] = ascq;
    b
}

/// Linux `usb_stor_sense_invalidCDB`: ILLEGAL REQUEST, INVALID FIELD IN
/// CDB, the fake sense a transport returns when the device babbled.
pub const INVALID_CDB: [u8; 18] =
    fixed_sense(SenseKey::IllegalRequest, asc::INVALID_FIELD_IN_CDB, 0);

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn fixed_and_descriptor() {
        let s = Sense::normalize(&INVALID_CDB).unwrap();
        assert_eq!(s.sense_key, SenseKey::IllegalRequest);
        assert_eq!((s.asc, s.ascq), (0x24, 0));
        assert!(!s.is_descriptor());
        assert_eq!(s.sense_code(), 0x2400);
        assert!(!s.is_empty());
        // Descriptor format with a block command descriptor (type 4).
        let d = [0x72u8, 0x06, 0x28, 0x00, 0, 0, 0, 4, 0x04, 0x02, 0x00, 0x20];
        let s = Sense::normalize(&d).unwrap();
        assert!(s.is_descriptor());
        assert_eq!(s.sense_key, SenseKey::UnitAttention);
        assert_eq!(s.asc, 0x28);
        assert_eq!(s.additional_length, 4);
        assert_eq!(desc_find(&d, 4), Some(8));
        assert_eq!(desc_find(&d, 9), None);
        assert_eq!(filemark_ili(&d), 0x20);
        assert_eq!(Sense::normalize(&[0u8; 0]), None);
        assert_eq!(Sense::normalize(&[0x00u8, 0, 0]), None);
        // A short fixed block decodes what it has.
        let s = Sense::normalize(&[0xf0u8, 0, 0x02]).unwrap();
        assert_eq!(s.sense_key, SenseKey::NotReady);
        assert_eq!(s.asc, 0);
        assert!(
            Sense::normalize(&fixed_sense(SenseKey::NoSense, 0, 0))
                .unwrap()
                .is_empty()
        );
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn fixed_roundtrip(key in 0u8..16, asc: u8, ascq: u8) {
            let k = SenseKey::from_raw(key);
            prop_assert_eq!(k.raw(), key);
            let b = fixed_sense(k, asc, ascq);
            let s = Sense::normalize(&b).unwrap();
            prop_assert_eq!(s.sense_key, k);
            prop_assert_eq!((s.asc, s.ascq), (asc, ascq));
            prop_assert_eq!(s.response_code, 0x70);
        }

        /// Normalising never panics on arbitrary bytes and the additional
        /// length clamps the fixed-format ASC/ASCQ reads as Linux's does.
        #[test]
        fn normalize_total(bytes in prop::collection::vec(any::<u8>(), 0..40)) {
            let s = Sense::normalize(&bytes[..]);
            if let Some(s) = s {
                prop_assert_eq!(s.response_code, bytes[0] & 0x7f);
                if !s.is_descriptor() && bytes.len() > 7 && usize::from(bytes[7]) + 8 <= 12 {
                    prop_assert_eq!(s.asc, 0);
                }
            } else {
                prop_assert!(bytes.is_empty() || bytes[0] & 0x70 != 0x70);
            }
            let _ = desc_find(&bytes[..], 4);
            let _ = filemark_ili(&bytes[..]);
        }
    }
}
