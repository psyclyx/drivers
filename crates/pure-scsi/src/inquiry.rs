//! Standard INQUIRY data (SPC-4 6.6.2), the fields `scsi_probe_lun` and
//! `scsi_add_lun` read.

use pure_hw::ByteSource;

/// Peripheral device type (`include/scsi/scsi_proto.h` `TYPE_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PeripheralType {
    /// `TYPE_DISK` (0x00).
    Disk,
    /// `TYPE_ROM` (0x05).
    Rom,
    /// `TYPE_RBC` (0x0e).
    Rbc,
    /// `TYPE_NO_LUN` (0x7f): no device at this LUN.
    NoLun,
    /// Anything else.
    Other(u8),
}

impl PeripheralType {
    /// From the 5-bit field.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 0x1f {
            0x00 => Self::Disk,
            0x05 => Self::Rom,
            0x0e => Self::Rbc,
            0x1f => Self::NoLun,
            v => Self::Other(v),
        }
    }
    /// Is it a direct-access block device Linux's `sd` would bind?
    #[must_use]
    pub const fn is_block(self) -> bool {
        matches!(self, Self::Disk | Self::Rbc)
    }
}

/// The 36 bytes every device returns (`scsi_probe_lun` first asks for 36).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inquiry {
    /// Peripheral device type (byte 0 bits 4:0).
    pub peripheral_type: PeripheralType,
    /// Peripheral qualifier (byte 0 bits 7:5); 0 means connected.
    pub peripheral_qualifier: u8,
    /// RMB: removable medium (byte 1 bit 7).
    pub removable: bool,
    /// VERSION (byte 2).
    pub version: u8,
    /// RESPONSE DATA FORMAT (byte 3 bits 3:0).
    pub response_data_format: u8,
    /// ADDITIONAL LENGTH (byte 4): bytes after it; the full length is
    /// `additional_length + 5`.
    pub additional_length: u8,
    /// T10 vendor identification (bytes 8..16).
    pub vendor: [u8; 8],
    /// Product identification (bytes 16..32).
    pub product: [u8; 16],
    /// Product revision level (bytes 32..36).
    pub revision: [u8; 4],
}

impl Inquiry {
    /// Bytes of standard INQUIRY data Linux asks for first.
    pub const SIZE: usize = 36;

    /// Decode; needs at least 36 bytes (fields beyond `buf.len()` read zero
    /// for shorter replies, as `scsi_probe_lun` zero-fills).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(buf: &B) -> Option<Self> {
        if buf.len() < 5 {
            return None;
        }
        let at = |i: usize| if i < buf.len() { buf.u8_at(i) } else { 0 };
        let mut vendor = [0u8; 8];
        let mut product = [0u8; 16];
        let mut revision = [0u8; 4];
        for (i, v) in vendor.iter_mut().enumerate() {
            *v = at(8 + i);
        }
        for (i, v) in product.iter_mut().enumerate() {
            *v = at(16 + i);
        }
        for (i, v) in revision.iter_mut().enumerate() {
            *v = at(32 + i);
        }
        Some(Self {
            peripheral_type: PeripheralType::from_raw(at(0)),
            peripheral_qualifier: at(0) >> 5,
            removable: at(1) & 0x80 != 0,
            version: at(2),
            response_data_format: at(3) & 0xf,
            additional_length: at(4),
            vendor,
            product,
            revision,
        })
    }

    /// Encode 36 bytes (a model's reply).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0] = (self.peripheral_qualifier << 5)
            | match self.peripheral_type {
                PeripheralType::Disk => 0,
                PeripheralType::Rom => 5,
                PeripheralType::Rbc => 0xe,
                PeripheralType::NoLun => 0x1f,
                PeripheralType::Other(v) => v & 0x1f,
            };
        b[1] = (self.removable as u8) << 7;
        b[2] = self.version;
        b[3] = self.response_data_format & 0xf;
        b[4] = self.additional_length;
        b[8..16].copy_from_slice(&self.vendor);
        b[16..32].copy_from_slice(&self.product);
        b[32..36].copy_from_slice(&self.revision);
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn roundtrip(ty in 0u8..32, qual in 0u8..8, rmb: bool, ver: u8, rdf in 0u8..16, add: u8, vendor: [u8; 8], product: [u8; 16], rev: [u8; 4]) {
            let i = Inquiry { peripheral_type: PeripheralType::from_raw(ty), peripheral_qualifier: qual, removable: rmb, version: ver, response_data_format: rdf, additional_length: add, vendor, product, revision: rev };
            prop_assert_eq!(Inquiry::parse(&i.to_bytes()), Some(i));
            prop_assert_eq!(Inquiry::parse(&i.to_bytes()[..5]).unwrap().additional_length, add);
        }
    }

    #[test]
    fn types() {
        assert!(PeripheralType::from_raw(0).is_block());
        assert!(PeripheralType::from_raw(0x0e).is_block());
        assert!(!PeripheralType::from_raw(0x05).is_block());
        assert_eq!(PeripheralType::from_raw(0x7f), PeripheralType::NoLun);
        assert_eq!(Inquiry::parse(&[0u8; 4]), None);
    }
}
