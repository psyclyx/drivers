//! The HID descriptor (HID over I2C 1.0 §5.1; Linux `struct i2c_hid_desc`
//! in `i2c-hid-core.c`): 30 bytes read from the register the platform
//! names (ACPI `_DSM`, devicetree `hid-descr-addr`), giving every other
//! register address and the device's identity.

use core::fmt;

use hw::ByteSource;

/// `HID_MAX_DESCRIPTOR_SIZE` (`include/uapi/linux/hid.h`): the longest
/// report descriptor `i2c_hid_parse` accepts.
pub const HID_MAX_DESCRIPTOR_SIZE: u16 = hid::HidDescriptor::MAX_REPORT_SIZE;

/// The only `bcdVersion` the spec (and Linux) accepts: 1.00.
pub const BCD_VERSION: u16 = 0x0100;

/// Byte offsets of the fields, as in `struct i2c_hid_desc`.
pub mod off {
    /// `wHIDDescLength`.
    pub const HID_DESC_LENGTH: usize = 0;
    /// `bcdVersion`.
    pub const BCD_VERSION: usize = 2;
    /// `wReportDescLength`.
    pub const REPORT_DESC_LENGTH: usize = 4;
    /// `wReportDescRegister`.
    pub const REPORT_DESC_REGISTER: usize = 6;
    /// `wInputRegister`.
    pub const INPUT_REGISTER: usize = 8;
    /// `wMaxInputLength`.
    pub const MAX_INPUT_LENGTH: usize = 10;
    /// `wOutputRegister`.
    pub const OUTPUT_REGISTER: usize = 12;
    /// `wMaxOutputLength`.
    pub const MAX_OUTPUT_LENGTH: usize = 14;
    /// `wCommandRegister`.
    pub const COMMAND_REGISTER: usize = 16;
    /// `wDataRegister`.
    pub const DATA_REGISTER: usize = 18;
    /// `wVendorID`.
    pub const VENDOR_ID: usize = 20;
    /// `wProductID`.
    pub const PRODUCT_ID: usize = 22;
    /// `wVersionID`.
    pub const VERSION_ID: usize = 24;
    /// `reserved` (4 bytes).
    pub const RESERVED: usize = 26;
}

/// The HID descriptor, every field decoded (`struct i2c_hid_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HidDesc {
    /// `wHIDDescLength`: must be [`HidDesc::SIZE`].
    pub hid_desc_length: u16,
    /// `bcdVersion`: must be [`BCD_VERSION`].
    pub bcd_version: u16,
    /// `wReportDescLength`.
    pub report_desc_length: u16,
    /// `wReportDescRegister`.
    pub report_desc_register: u16,
    /// `wInputRegister`.
    pub input_register: u16,
    /// `wMaxInputLength`: the longest input report including its 2-byte
    /// length field.
    pub max_input_length: u16,
    /// `wOutputRegister`.
    pub output_register: u16,
    /// `wMaxOutputLength` (0: the device takes no output reports through
    /// the output register).
    pub max_output_length: u16,
    /// `wCommandRegister`.
    pub command_register: u16,
    /// `wDataRegister`.
    pub data_register: u16,
    /// `wVendorID`.
    pub vendor_id: u16,
    /// `wProductID`.
    pub product_id: u16,
    /// `wVersionID`.
    pub version_id: u16,
    /// `reserved`.
    pub reserved: u32,
}

/// Why a HID descriptor was rejected (`i2c_hid_fetch_hid_descriptor`,
/// `i2c_hid_parse`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DescError {
    /// `bcdVersion` is not 1.00 ("unexpected HID descriptor bcdVersion").
    Version(u16),
    /// `wHIDDescLength` is not 30 ("weird size of HID descriptor").
    Length(u16),
    /// `wReportDescLength` is 0 or above [`HID_MAX_DESCRIPTOR_SIZE`]
    /// ("weird size of report descriptor").
    ReportDescLength(u16),
}

impl fmt::Display for DescError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Version(v) => write!(f, "unexpected HID descriptor bcdVersion ({v:#06x})"),
            Self::Length(n) => write!(f, "weird size of HID descriptor ({n})"),
            Self::ReportDescLength(n) => write!(f, "weird size of report descriptor ({n})"),
        }
    }
}

impl HidDesc {
    /// `sizeof(struct i2c_hid_desc)`.
    pub const SIZE: usize = 30;

    /// Decode the 30 bytes at the front of `b` (no validation; see
    /// [`validate`](Self::validate)). `None` if `b` is shorter.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE {
            return None;
        }
        Some(Self::from_bytes(&b.array_at::<{ Self::SIZE }>(0)))
    }

    /// Decode exactly 30 bytes (no validation).
    #[inline]
    #[must_use]
    pub fn from_bytes(b: &[u8; Self::SIZE]) -> Self {
        Self {
            hid_desc_length: b.u16_at(off::HID_DESC_LENGTH),
            bcd_version: b.u16_at(off::BCD_VERSION),
            report_desc_length: b.u16_at(off::REPORT_DESC_LENGTH),
            report_desc_register: b.u16_at(off::REPORT_DESC_REGISTER),
            input_register: b.u16_at(off::INPUT_REGISTER),
            max_input_length: b.u16_at(off::MAX_INPUT_LENGTH),
            output_register: b.u16_at(off::OUTPUT_REGISTER),
            max_output_length: b.u16_at(off::MAX_OUTPUT_LENGTH),
            command_register: b.u16_at(off::COMMAND_REGISTER),
            data_register: b.u16_at(off::DATA_REGISTER),
            vendor_id: b.u16_at(off::VENDOR_ID),
            product_id: b.u16_at(off::PRODUCT_ID),
            version_id: b.u16_at(off::VERSION_ID),
            reserved: b.u32_at(off::RESERVED),
        }
    }

    /// The 30 bytes on the wire.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SIZE] {
        let mut o = [0u8; Self::SIZE];
        let w = [
            self.hid_desc_length,
            self.bcd_version,
            self.report_desc_length,
            self.report_desc_register,
            self.input_register,
            self.max_input_length,
            self.output_register,
            self.max_output_length,
            self.command_register,
            self.data_register,
            self.vendor_id,
            self.product_id,
            self.version_id,
        ];
        for (i, v) in w.iter().enumerate() {
            o[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
        }
        o[off::RESERVED..].copy_from_slice(&self.reserved.to_le_bytes());
        o
    }

    /// The checks of `i2c_hid_fetch_hid_descriptor`, in its order:
    /// `bcdVersion` 1.00, then `wHIDDescLength` 30.
    #[inline]
    pub const fn validate(&self) -> Result<(), DescError> {
        if self.bcd_version != BCD_VERSION {
            return Err(DescError::Version(self.bcd_version));
        }
        if self.hid_desc_length as usize != Self::SIZE {
            return Err(DescError::Length(self.hid_desc_length));
        }
        Ok(())
    }

    /// `i2c_hid_parse`'s check on `wReportDescLength`: non-zero and at most
    /// [`HID_MAX_DESCRIPTOR_SIZE`]. Returns the length.
    #[inline]
    pub const fn report_desc_len(&self) -> Result<u16, DescError> {
        let n = self.report_desc_length;
        if n == 0 || n > HID_MAX_DESCRIPTOR_SIZE {
            Err(DescError::ReportDescLength(n))
        } else {
            Ok(n)
        }
    }

    /// A descriptor with the spec's version and length and the given
    /// registers and sizes (for a model or a test).
    #[must_use]
    pub const fn new(vendor_id: u16, product_id: u16) -> Self {
        Self {
            hid_desc_length: Self::SIZE as u16,
            bcd_version: BCD_VERSION,
            report_desc_length: 0,
            report_desc_register: 0,
            input_register: 0,
            max_input_length: 0,
            output_register: 0,
            max_output_length: 0,
            command_register: 0,
            data_register: 0,
            vendor_id,
            product_id,
            version_id: 0,
            reserved: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A descriptor in the layout of the HID over I2C spec's example
    /// (registers 1..6 after the descriptor at 0x0001).
    #[test]
    fn decode_spec_example() {
        let b: [u8; 30] = [
            0x1e, 0x00, 0x00, 0x01, 0x3f, 0x00, 0x02, 0x00, 0x03, 0x00, 0x06, 0x00, 0x04, 0x00,
            0x04, 0x00, 0x05, 0x00, 0x06, 0x00, 0x6d, 0x04, 0x01, 0x00, 0x00, 0x01, 0, 0, 0, 0,
        ];
        let d = HidDesc::decode(&b).unwrap();
        assert_eq!(d.validate(), Ok(()));
        assert_eq!(d.report_desc_length, 0x3f);
        assert_eq!(d.input_register, 3);
        assert_eq!(d.command_register, 5);
        assert_eq!(d.vendor_id, 0x046d);
        assert_eq!(d.encode(), b);
        assert!(HidDesc::decode(&b[..29]).is_none());
    }

    #[test]
    fn validation_order_is_linux() {
        let mut d = HidDesc::new(1, 2);
        d.bcd_version = 0x0200;
        d.hid_desc_length = 0;
        assert_eq!(d.validate(), Err(DescError::Version(0x0200)));
        d.bcd_version = BCD_VERSION;
        assert_eq!(d.validate(), Err(DescError::Length(0)));
        assert_eq!(d.report_desc_len(), Err(DescError::ReportDescLength(0)));
        d.report_desc_length = 4097;
        assert_eq!(d.report_desc_len(), Err(DescError::ReportDescLength(4097)));
        d.report_desc_length = 4096;
        assert_eq!(d.report_desc_len(), Ok(4096));
    }
}
