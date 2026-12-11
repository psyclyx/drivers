//! USB Mass Storage Class Bulk-Only Transport wrappers (USB MSC BOT 1.0
//! section 5; Linux `include/linux/usb/storage.h`: `struct bulk_cb_wrap`,
//! `struct bulk_cs_wrap`, `US_BULK_*`).
//!
//! A Command Block Wrapper carries a SCSI CDB to the bulk OUT endpoint;
//! the Command Status Wrapper comes back on bulk IN. Both are
//! little-endian.

use pure_hw::ByteSource;

/// `US_BULK_CB_SIGN`: "USBC".
pub const CBW_SIGNATURE: u32 = 0x4342_5355;
/// `US_BULK_CS_SIGN`: "USBS".
pub const CSW_SIGNATURE: u32 = 0x5342_5355;
/// `US_BULK_FLAG_IN`: data stage is device to host.
pub const FLAG_IN: u8 = 1 << 7;
/// `US_BULK_FLAG_OUT`.
pub const FLAG_OUT: u8 = 0;
/// `US_BULK_RESET_REQUEST`: Bulk-Only Mass Storage Reset (class, interface).
pub const RESET_REQUEST: u8 = 0xff;
/// `US_BULK_GET_MAX_LUN` (class, interface, IN, 1 byte).
pub const GET_MAX_LUN: u8 = 0xfe;
/// `US_BULK_MAX_LUN_LIMIT`: the highest LUN Linux believes.
pub const MAX_LUN_LIMIT: u8 = 0x0f;

/// Interface class/subclass/protocol values the storage driver binds
/// (`USB_CLASS_MASS_STORAGE`, `USB_SC_SCSI`, `USB_PR_BULK`).
pub mod class {
    /// `USB_CLASS_MASS_STORAGE`.
    pub const MASS_STORAGE: u8 = 0x08;
    /// `USB_SC_SCSI`: SCSI transparent command set.
    pub const SUBCLASS_SCSI: u8 = 0x06;
    /// `USB_PR_BULK`: Bulk-Only Transport.
    pub const PROTOCOL_BULK: u8 = 0x50;
    /// `USB_PR_UAS`: USB Attached SCSI (not implemented here).
    pub const PROTOCOL_UAS: u8 = 0x62;
}

/// Command Block Wrapper (`struct bulk_cb_wrap`, 31 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cbw {
    /// `Tag`, echoed in the CSW.
    pub tag: u32,
    /// `DataTransferLength`: bytes the host expects to move.
    pub data_length: u32,
    /// Data stage direction is IN (`Flags` bit 7).
    pub data_in: bool,
    /// `Lun` (low 4 bits).
    pub lun: u8,
    /// `Length`: valid CDB bytes, 1..=16.
    pub cdb_len: u8,
    /// `CDB`, zero padded.
    pub cdb: [u8; 16],
}

impl Cbw {
    /// `US_BULK_CB_WRAP_LEN`.
    pub const SIZE: usize = 31;

    /// A CBW for `cdb` (at most 16 bytes; longer is truncated, empty is
    /// `None`), as `usb_stor_Bulk_transport` builds it.
    #[must_use]
    pub fn new(tag: u32, lun: u8, cdb: &[u8], data_length: u32, data_in: bool) -> Option<Self> {
        if cdb.is_empty() || cdb.len() > 16 {
            return None;
        }
        let mut c = [0u8; 16];
        c[..cdb.len()].copy_from_slice(cdb);
        Some(Self {
            tag,
            data_length,
            data_in,
            lun: lun & 0x0f,
            cdb_len: cdb.len() as u8,
            cdb: c,
        })
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0..4].copy_from_slice(&CBW_SIGNATURE.to_le_bytes());
        b[4..8].copy_from_slice(&self.tag.to_le_bytes());
        b[8..12].copy_from_slice(&self.data_length.to_le_bytes());
        b[12] = if self.data_in { FLAG_IN } else { FLAG_OUT };
        b[13] = self.lun & 0x0f;
        b[14] = self.cdb_len & 0x1f;
        b[15..31].copy_from_slice(&self.cdb);
        b
    }

    /// Decode (the device side; a model uses this). `None` unless 31
    /// bytes with the signature, a CDB length of 1..=16 and the reserved
    /// bits clear (BOT 6.2.1 "meaningful CBW").
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() != Self::SIZE || b.u32_at(0) != CBW_SIGNATURE {
            return None;
        }
        let flags = b.u8_at(12);
        let lun = b.u8_at(13);
        let len = b.u8_at(14);
        if flags & 0x7f != 0 || lun & 0xf0 != 0 || len & 0xe0 != 0 || len == 0 || len > 16 {
            return None;
        }
        let mut cdb = [0u8; 16];
        for (i, x) in cdb.iter_mut().enumerate() {
            *x = b.u8_at(15 + i);
        }
        Some(Self {
            tag: b.u32_at(4),
            data_length: b.u32_at(8),
            data_in: flags & FLAG_IN != 0,
            lun,
            cdb_len: len,
            cdb,
        })
    }

    /// The valid CDB bytes.
    #[inline]
    #[must_use]
    pub fn cdb(&self) -> &[u8] {
        &self.cdb[..usize::from(self.cdb_len.min(16))]
    }
}

/// `bCSWStatus` (`US_BULK_STAT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CswStatus {
    /// Command passed (`US_BULK_STAT_OK`).
    Passed,
    /// Command failed: fetch sense (`US_BULK_STAT_FAIL`).
    Failed,
    /// Phase error: reset recovery (`US_BULK_STAT_PHASE`).
    PhaseError,
    /// Anything above 2 ("Bulk logical error").
    Invalid(u8),
}

impl CswStatus {
    /// From the raw byte.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0 => Self::Passed,
            1 => Self::Failed,
            2 => Self::PhaseError,
            x => Self::Invalid(x),
        }
    }
    /// To the raw byte.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Passed => 0,
            Self::Failed => 1,
            Self::PhaseError => 2,
            Self::Invalid(x) => x,
        }
    }
}

/// Command Status Wrapper (`struct bulk_cs_wrap`, 13 bytes). The
/// signature is kept raw: Linux tolerates devices with an odd one as
/// long as they are consistent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Csw {
    /// `Signature` as received.
    pub signature: u32,
    /// `Tag`.
    pub tag: u32,
    /// `Residue`.
    pub residue: u32,
    /// `Status`.
    pub status: CswStatus,
}

impl Csw {
    /// `US_BULK_CS_WRAP_LEN`.
    pub const SIZE: usize = 13;

    /// Decode 13 bytes; `None` if shorter.
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE {
            return None;
        }
        Some(Self {
            signature: b.u32_at(0),
            tag: b.u32_at(4),
            residue: b.u32_at(8),
            status: CswStatus::from_raw(b.u8_at(12)),
        })
    }

    /// Encode (the device side).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0..4].copy_from_slice(&self.signature.to_le_bytes());
        b[4..8].copy_from_slice(&self.tag.to_le_bytes());
        b[8..12].copy_from_slice(&self.residue.to_le_bytes());
        b[12] = self.status.raw();
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn inquiry_cbw_bytes() {
        // INQUIRY, 36 bytes, LUN 0, tag 1: the bytes usb-storage sends.
        let c = Cbw::new(1, 0, &[0x12, 0, 0, 0, 36, 0], 36, true).unwrap();
        let b = c.to_bytes();
        assert_eq!(
            &b[..15],
            &[0x55, 0x53, 0x42, 0x43, 1, 0, 0, 0, 36, 0, 0, 0, 0x80, 0, 6]
        );
        assert_eq!(&b[15..21], &[0x12, 0, 0, 0, 36, 0]);
        assert!(b[21..].iter().all(|&x| x == 0));
        assert_eq!(Cbw::parse(&b[..]), Some(c));
        assert_eq!(c.cdb(), &[0x12, 0, 0, 0, 36, 0]);
        assert!(Cbw::new(1, 0, &[], 0, false).is_none());
        assert!(Cbw::new(1, 0, &[0; 17], 0, false).is_none());
        // Not meaningful: reserved flag bits.
        let mut bad = b;
        bad[12] = 0x81;
        assert_eq!(Cbw::parse(&bad[..]), None);
    }

    #[test]
    fn csw_decode() {
        let raw = [0x55, 0x53, 0x42, 0x53, 7, 0, 0, 0, 0, 2, 0, 0, 1];
        let c = Csw::parse(&raw[..]).unwrap();
        assert_eq!(c.signature, CSW_SIGNATURE);
        assert_eq!(c.tag, 7);
        assert_eq!(c.residue, 512);
        assert_eq!(c.status, CswStatus::Failed);
        assert_eq!(c.to_bytes(), raw);
        assert_eq!(Csw::parse(&raw[..12]), None);
        assert_eq!(CswStatus::from_raw(9), CswStatus::Invalid(9));
    }

    proptest! {
        #[test]
        fn cbw_roundtrip(tag: u32, len: u32, data_in: bool, lun in 0u8..16, cdb in proptest::collection::vec(any::<u8>(), 1..=16)) {
            let c = Cbw::new(tag, lun, &cdb, len, data_in).unwrap();
            let b = c.to_bytes();
            prop_assert_eq!(Cbw::parse(&b[..]), Some(c));
            prop_assert_eq!(c.cdb(), &cdb[..]);
        }

        #[test]
        fn csw_roundtrip(sig: u32, tag: u32, residue: u32, status: u8) {
            let c = Csw { signature: sig, tag, residue, status: CswStatus::from_raw(status) };
            prop_assert_eq!(Csw::parse(&c.to_bytes()[..]), Some(c));
        }

        #[test]
        fn cbw_parse_total(bytes in proptest::collection::vec(any::<u8>(), 0..40)) {
            if let Some(c) = Cbw::parse(&bytes[..]) {
                prop_assert_eq!(&c.to_bytes()[..], &bytes[..]);
            }
        }
    }
}
