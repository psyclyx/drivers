//! The Get Device ID response (IPMI 2.0 §20.1; Linux `struct ipmi_device_id`
//! and `ipmi_demangle_device_id()` in `include/linux/ipmi_smi.h`) and the
//! Get BT Interface Capabilities response (§22.10; `bt_detect`).

use hw::flags;

flags! {
    /// The Additional Device Support byte of Get Device ID (IPMI 2.0
    /// table 20-2).
    pub struct AdditionalSupport(u8) {
        /// Sensor device.
        SENSOR = 0, "IPMI_DEVICE_SUPPORT_SENSOR";
        /// SDR repository device.
        SDR_REPOSITORY = 1, "IPMI_DEVICE_SUPPORT_SDR";
        /// SEL device.
        SEL = 2, "IPMI_DEVICE_SUPPORT_SEL";
        /// FRU inventory device.
        FRU_INVENTORY = 3, "IPMI_DEVICE_SUPPORT_FRU";
        /// IPMB event receiver.
        IPMB_EVENT_RECEIVER = 4, "IPMI_DEVICE_SUPPORT_EVENT_RECEIVER";
        /// IPMB event generator.
        IPMB_EVENT_GENERATOR = 5, "IPMI_DEVICE_SUPPORT_EVENT_GENERATOR";
        /// Bridge.
        BRIDGE = 6, "IPMI_DEVICE_SUPPORT_BRIDGE";
        /// Chassis device.
        CHASSIS = 7, "IPMI_DEVICE_SUPPORT_CHASSIS";
    }
}

/// Why a Get Device ID response could not be decoded
/// (`ipmi_demangle_device_id` returns `-EINVAL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceIdError {
    /// Fewer than the 6 mandatory bytes after the completion code
    /// (`data_len < 7` counting the code).
    TooShort {
        /// Bytes supplied.
        have: usize,
    },
}

/// `struct ipmi_device_id`: what Get Device ID says about the BMC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DeviceId {
    /// Device ID byte.
    pub device_id: u8,
    /// Device revision: bits 3:0 the revision, bit 7 "provides device SDRs".
    pub device_revision: u8,
    /// Firmware revision 1: bits 6:0 the major revision, bit 7 "device
    /// available" cleared (the device is in firmware update / self-init).
    pub firmware_revision_1: u8,
    /// Firmware revision 2: the minor revision, BCD.
    pub firmware_revision_2: u8,
    /// IPMI version, BCD with the nibbles swapped: `0x02` is 2.0, `0x51` is 1.5.
    pub ipmi_version: u8,
    /// Additional device support.
    pub additional_device_support: AdditionalSupport,
    /// IANA manufacturer id, 20 bits (zero when the response had fewer than 11 bytes).
    pub manufacturer_id: u32,
    /// Product id (zero when the response had fewer than 11 bytes).
    pub product_id: u16,
    /// Auxiliary firmware revision, when the response had 15 bytes
    /// (`aux_firmware_revision_set`).
    pub aux_firmware_revision: Option<[u8; 4]>,
}

/// Length of a Get Device ID response's data without the optional fields.
pub const DEVICE_ID_MIN_LEN: usize = 6;
/// Length with manufacturer and product ids.
pub const DEVICE_ID_IDS_LEN: usize = 11;
/// Length with the auxiliary firmware revision too.
pub const DEVICE_ID_FULL_LEN: usize = 15;

impl DeviceId {
    /// Decode the response data *after* the completion code
    /// (`ipmi_demangle_device_id` past its `data++`).
    pub fn decode(data: &[u8]) -> Result<Self, DeviceIdError> {
        if data.len() < DEVICE_ID_MIN_LEN {
            return Err(DeviceIdError::TooShort { have: data.len() });
        }
        let (manufacturer_id, product_id) = if data.len() >= DEVICE_ID_IDS_LEN {
            (
                u32::from(data[6]) | (u32::from(data[7]) << 8) | (u32::from(data[8]) << 16),
                u16::from(data[9]) | (u16::from(data[10]) << 8),
            )
        } else {
            (0, 0)
        };
        let aux_firmware_revision = if data.len() >= DEVICE_ID_FULL_LEN {
            Some([data[11], data[12], data[13], data[14]])
        } else {
            None
        };
        Ok(Self {
            device_id: data[0],
            device_revision: data[1],
            firmware_revision_1: data[2],
            firmware_revision_2: data[3],
            ipmi_version: data[4],
            additional_device_support: AdditionalSupport(data[5]),
            manufacturer_id,
            product_id,
            aux_firmware_revision,
        })
    }

    /// Encode as response data (what a BMC answers): 15 bytes when the
    /// auxiliary revision is set, else 11. Returns the buffer and the length.
    #[must_use]
    pub fn encode(&self) -> ([u8; DEVICE_ID_FULL_LEN], usize) {
        let mut b = [0u8; DEVICE_ID_FULL_LEN];
        b[0] = self.device_id;
        b[1] = self.device_revision;
        b[2] = self.firmware_revision_1;
        b[3] = self.firmware_revision_2;
        b[4] = self.ipmi_version;
        b[5] = self.additional_device_support.0;
        b[6] = self.manufacturer_id as u8;
        b[7] = (self.manufacturer_id >> 8) as u8;
        b[8] = (self.manufacturer_id >> 16) as u8;
        b[9] = self.product_id as u8;
        b[10] = (self.product_id >> 8) as u8;
        match self.aux_firmware_revision {
            Some(aux) => {
                b[11..15].copy_from_slice(&aux);
                (b, DEVICE_ID_FULL_LEN)
            }
            None => (b, DEVICE_ID_IDS_LEN),
        }
    }

    /// `ipmi_version_major`: the low nibble.
    #[inline]
    #[must_use]
    pub const fn ipmi_major(&self) -> u8 {
        self.ipmi_version & 0x0f
    }
    /// `ipmi_version_minor`: the high nibble.
    #[inline]
    #[must_use]
    pub const fn ipmi_minor(&self) -> u8 {
        self.ipmi_version >> 4
    }
    /// Firmware major revision (bits 6:0 of revision 1).
    #[inline]
    #[must_use]
    pub const fn firmware_major(&self) -> u8 {
        self.firmware_revision_1 & 0x7f
    }
    /// Firmware minor revision, BCD-decoded (`0x12` is 12); `None` when
    /// a nibble is not a decimal digit. Linux decodes nothing: sysfs
    /// `firmware_revision` prints the byte as hex (`"%u.%x"`), which shows
    /// valid BCD as its digits.
    #[inline]
    #[must_use]
    pub const fn firmware_minor(&self) -> Option<u8> {
        let b = self.firmware_revision_2;
        if rtc::bcd_is_valid(b) {
            Some(rtc::bcd2bin(b))
        } else {
            None
        }
    }
    /// Is the device ready (bit 7 of firmware revision 1 clear)?
    #[inline]
    #[must_use]
    pub const fn device_available(&self) -> bool {
        self.firmware_revision_1 & 0x80 == 0
    }
    /// Does the device provide device SDRs (bit 7 of the device revision)?
    #[inline]
    #[must_use]
    pub const fn provides_sdrs(&self) -> bool {
        self.device_revision & 0x80 != 0
    }
    /// Device revision (bits 3:0).
    #[inline]
    #[must_use]
    pub const fn revision(&self) -> u8 {
        self.device_revision & 0x0f
    }
}

/// The Get BT Interface Capabilities response (IPMI 2.0 table 22-20;
/// `bt_detect` reads `BT_CAP[6]` for the timeout and `BT_CAP[7]` for the
/// retries).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BtCapabilities {
    /// Number of outstanding requests the BMC supports.
    pub outstanding_requests: u8,
    /// Input (host-to-BMC) buffer size in bytes.
    pub input_buffer: u8,
    /// Output (BMC-to-host) buffer size in bytes.
    pub output_buffer: u8,
    /// BMC request-to-response time in seconds (`BT_CAP_req2rsp`).
    pub req2rsp_secs: u8,
    /// Recommended retries (`BT_CAP_retries`).
    pub retries: u8,
}

/// Length of the Get BT Interface Capabilities response data.
pub const BT_CAPABILITIES_LEN: usize = 5;

impl BtCapabilities {
    /// Decode the response data after the completion code (`bt_detect`:
    /// "bt cap response too short" below 5 bytes).
    #[must_use]
    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < BT_CAPABILITIES_LEN {
            return None;
        }
        Some(Self {
            outstanding_requests: data[0],
            input_buffer: data[1],
            output_buffer: data[2],
            req2rsp_secs: data[3],
            retries: data[4],
        })
    }

    /// Encode as response data.
    #[must_use]
    pub const fn encode(&self) -> [u8; BT_CAPABILITIES_LEN] {
        [
            self.outstanding_requests,
            self.input_buffer,
            self.output_buffer,
            self.req2rsp_secs,
            self.retries,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn demangle_rules() {
        assert_eq!(
            DeviceId::decode(&[1, 2, 3, 4, 5]),
            Err(DeviceIdError::TooShort { have: 5 })
        );
        let d = DeviceId::decode(&[0x20, 0x81, 0x01, 0x23, 0x02, 0x1f]).unwrap();
        assert_eq!(d.manufacturer_id, 0);
        assert_eq!(d.product_id, 0);
        assert_eq!(d.aux_firmware_revision, None);
        assert_eq!((d.ipmi_major(), d.ipmi_minor()), (2, 0));
        assert_eq!((d.firmware_major(), d.firmware_minor()), (1, Some(23)));
        assert!(d.device_available() && d.provides_sdrs());
        assert_eq!(d.revision(), 1);
        assert!(d.additional_device_support.contains(AdditionalSupport::SEL));
        let d =
            DeviceId::decode(&[0, 0, 0x80, 0xff, 0x51, 0, 0x34, 0x12, 0x05, 0x78, 0x56]).unwrap();
        assert_eq!(d.manufacturer_id, 0x05_1234);
        assert_eq!(d.product_id, 0x5678);
        assert!(!d.device_available());
        assert_eq!((d.ipmi_major(), d.ipmi_minor()), (1, 5));
        assert_eq!(d.firmware_minor(), None, "0xff is not BCD");
        let caps = BtCapabilities::decode(&[1, 64, 64, 5, 2]).unwrap();
        assert_eq!(caps.req2rsp_secs, 5);
        assert_eq!(caps.retries, 2);
        assert_eq!(caps.encode(), [1, 64, 64, 5, 2]);
        assert!(BtCapabilities::decode(&[1, 2, 3, 4]).is_none());
    }

    proptest! {
        #[test]
        fn device_id_roundtrip(device_id: u8, rev: u8, fw1: u8, fw2: u8, ver: u8, add: u8, mfg in 0u32..(1 << 24), prod: u16, aux: Option<[u8; 4]>) {
            let d = DeviceId {
                device_id, device_revision: rev, firmware_revision_1: fw1, firmware_revision_2: fw2,
                ipmi_version: ver, additional_device_support: AdditionalSupport(add),
                manufacturer_id: mfg, product_id: prod, aux_firmware_revision: aux,
            };
            let (bytes, n) = d.encode();
            prop_assert_eq!(n, if aux.is_some() { 15 } else { 11 });
            prop_assert_eq!(DeviceId::decode(&bytes[..n]).unwrap(), d);
            // Truncated to the mandatory part: ids read as zero, aux absent.
            let short = DeviceId::decode(&bytes[..6]).unwrap();
            prop_assert_eq!(short.manufacturer_id, 0);
            prop_assert_eq!(short.product_id, 0);
            prop_assert_eq!(short.aux_firmware_revision, None);
            prop_assert_eq!(short.ipmi_version, ver);
        }

        #[test]
        fn firmware_minor_is_the_bcd_digits(b: u8) {
            let d = DeviceId::decode(&[0, 0, 0, b, 0x02, 0]).unwrap();
            let digits = ((b >> 4) <= 9 && (b & 0xf) <= 9).then(|| (b >> 4) * 10 + (b & 0xf));
            prop_assert_eq!(d.firmware_minor(), digits);
        }
    }
}
