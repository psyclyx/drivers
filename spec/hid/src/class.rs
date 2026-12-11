//! The class-level vocabulary every transport speaks: the six class
//! requests (HID 1.11 §7.2), the protocol a boot device runs, the
//! class descriptor types (§7.1) and the HID descriptor (§6.2.1).
//!
//! USB carries a request as `bRequest` of a class control transfer;
//! I2C-HID as an opcode in its command register (different numbers, the
//! same meaning); Bluetooth HIDP as a transaction header. [`Request`]
//! is the meaning; each transport maps it to its own code.

use hw::ByteSource;

/// A HID class request (HID 1.11 §7.2; Linux `HID_REQ_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Request {
    /// Read a report on demand (any type).
    GetReport,
    /// Write an output or feature report.
    SetReport,
    /// Read the idle rate of a report.
    GetIdle,
    /// Limit how often an unchanged input report repeats.
    SetIdle,
    /// Read whether the device runs the boot or the report protocol.
    GetProtocol,
    /// Switch between the boot and the report protocol.
    SetProtocol,
}

impl Request {
    /// Every request.
    pub const ALL: [Self; 6] = [
        Self::GetReport,
        Self::SetReport,
        Self::GetIdle,
        Self::SetIdle,
        Self::GetProtocol,
        Self::SetProtocol,
    ];

    /// The USB `bRequest` value (`HID_REQ_GET_REPORT` = 0x01, ..).
    #[inline]
    #[must_use]
    pub const fn usb(self) -> u8 {
        match self {
            Self::GetReport => 0x01,
            Self::GetIdle => 0x02,
            Self::GetProtocol => 0x03,
            Self::SetReport => 0x09,
            Self::SetIdle => 0x0a,
            Self::SetProtocol => 0x0b,
        }
    }

    /// The request with USB `bRequest` value `b`.
    #[inline]
    #[must_use]
    pub const fn from_usb(b: u8) -> Option<Self> {
        Some(match b {
            0x01 => Self::GetReport,
            0x02 => Self::GetIdle,
            0x03 => Self::GetProtocol,
            0x09 => Self::SetReport,
            0x0a => Self::SetIdle,
            0x0b => Self::SetProtocol,
            _ => return None,
        })
    }

    /// Does the device answer with data (a GET)?
    #[inline]
    #[must_use]
    pub const fn reads(self) -> bool {
        matches!(self, Self::GetReport | Self::GetIdle | Self::GetProtocol)
    }
}

/// The protocol a boot-capable device runs (HID 1.11 §7.2.5–6:
/// `SET_PROTOCOL`'s `wValue`, `GET_PROTOCOL`'s byte).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Protocol {
    /// The fixed boot reports of [`crate::boot`].
    Boot = 0,
    /// The reports the report descriptor defines (the default after reset).
    Report = 1,
}

impl Protocol {
    /// From the wire byte; `None` above 1.
    #[inline]
    #[must_use]
    pub const fn from_byte(b: u8) -> Option<Self> {
        match b {
            0 => Some(Self::Boot),
            1 => Some(Self::Report),
            _ => None,
        }
    }
}

/// Class descriptor types (HID 1.11 §7.1, `HID_DT_*`).
pub mod descriptor {
    /// The HID descriptor.
    pub const HID: u8 = 0x21;
    /// A report descriptor.
    pub const REPORT: u8 = 0x22;
    /// A physical descriptor.
    pub const PHYSICAL: u8 = 0x23;
}

/// The HID descriptor's fixed part and its report-descriptor entry (HID
/// 1.11 §6.2.1; Linux `struct hid_descriptor`, what `usbhid_parse` reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct HidDescriptor {
    /// `bcdHID`.
    pub hid_version: u16,
    /// `bCountryCode`.
    pub country_code: u8,
    /// `bNumDescriptors`, after the fix-up.
    pub num_descriptors: u8,
    /// The first class descriptor's type (normally [`descriptor::REPORT`]).
    pub report_type: u8,
    /// Its `wDescriptorLength`.
    pub report_length: u16,
}

impl HidDescriptor {
    /// `sizeof(struct hid_descriptor)`: the header with one class
    /// descriptor entry.
    pub const SIZE: usize = 9;
    /// `sizeof(struct hid_class_descriptor)`.
    pub const CLASS_ENTRY_SIZE: usize = 3;
    /// `HID_MAX_DESCRIPTOR_SIZE`: the longest report descriptor accepted.
    pub const MAX_REPORT_SIZE: u16 = 4096;

    /// Parse as `usbhid_parse` does: type must be HID; `bLength` must be
    /// `9 + 3 * (bNumDescriptors - 1)`, else if `bLength >= 9` the count is
    /// recomputed from the length ("fixing wrong optional hid class
    /// descriptors count"), else the descriptor is invalid. `None` also for
    /// a report length of 0 or above 4096 ("weird size of report
    /// descriptor").
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::HID {
            return None;
        }
        let blen = usize::from(b.u8_at(0));
        let mut num = b.u8_at(5);
        if num == 0 || blen != Self::SIZE + (usize::from(num) - 1) * Self::CLASS_ENTRY_SIZE {
            if blen < Self::SIZE {
                return None;
            }
            num = ((blen - Self::SIZE) / Self::CLASS_ENTRY_SIZE + 1) as u8;
        }
        let report_type = b.u8_at(6);
        let report_length = if report_type == descriptor::REPORT {
            b.u16_at(7)
        } else {
            0
        };
        if report_length == 0 || report_length > Self::MAX_REPORT_SIZE {
            return None;
        }
        Some(Self {
            hid_version: b.u16_at(2),
            country_code: b.u8_at(4),
            num_descriptors: num,
            report_type,
            report_length,
        })
    }

    /// Encode the 9-byte form with one report descriptor entry.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let v = self.hid_version.to_le_bytes();
        let l = self.report_length.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::HID,
            v[0],
            v[1],
            self.country_code,
            1,
            descriptor::REPORT,
            l[0],
            l[1],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requests_and_protocol() {
        for r in Request::ALL {
            assert_eq!(Request::from_usb(r.usb()), Some(r));
        }
        assert_eq!(Request::from_usb(0x04), None);
        assert_eq!(Request::SetIdle.usb(), 0x0a);
        assert!(Request::GetReport.reads() && !Request::SetReport.reads());
        assert_eq!(Protocol::from_byte(0), Some(Protocol::Boot));
        assert_eq!(Protocol::from_byte(2), None);
    }

    #[test]
    fn qemu_keyboard_descriptor_and_fixups() {
        // QEMU usb-kbd: bcdHID 1.11, country 0, one report descriptor of 63 bytes.
        let d = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 63, 0];
        let h = HidDescriptor::parse(&d[..]).unwrap();
        assert_eq!(h.report_length, 63);
        assert_eq!(h.hid_version, 0x0111);
        assert_eq!(h.num_descriptors, 1);
        assert_eq!(h.to_bytes(), d);
        // Wrong bNumDescriptors (says 3, length says 1): recomputed.
        let bad = [9u8, 0x21, 0x11, 0x01, 0x00, 0x03, 0x22, 63, 0];
        assert_eq!(HidDescriptor::parse(&bad[..]).unwrap().num_descriptors, 1);
        // Zero report length is weird; so is one over 4096.
        let zero = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0, 0];
        assert_eq!(HidDescriptor::parse(&zero[..]), None);
        let big = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0x01, 0x10];
        assert_eq!(HidDescriptor::parse(&big[..]), None);
        // Not a HID descriptor, or too short.
        assert_eq!(
            HidDescriptor::parse(&[9u8, 0x22, 0, 0, 0, 1, 0x22, 1, 0][..]),
            None
        );
        assert_eq!(HidDescriptor::parse(&d[..8]), None);
    }
}
