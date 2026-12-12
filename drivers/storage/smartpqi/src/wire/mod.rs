//! What crosses the bus, as pure codecs: SIS mailbox commands and the base
//! struct, PQI information units (admin, RAID path, AIO path, task
//! management, events, vendor general), the error buffer elements and the
//! decisions Linux takes on them, BMIC/CISS discovery data, and the PQI
//! configuration table. Usable on their own (a capture reader, a fuzzer,
//! the model): nothing here touches a register or waits.

pub mod admin;
pub mod bmic;
pub mod config_table;
pub mod error_info;
pub mod iu;
pub mod sis;

pub use admin::{AdminRequest, AdminResponse, DeviceCapability, IoResources, QueueResources};
pub use bmic::{DeviceKind, LunAddr, LunEntry, LunList, ReportFormat};
pub use config_table::{ConfigTable, Features};
pub use error_info::{AioErrorInfo, Host, Outcome, RaidErrorInfo};
pub use iu::{
    Direction, EventResponse, RaidRequest, SgDescriptor, SgList, TmfRequest, TmfResponse,
};
pub use sis::{PqiCapabilities, SisProperties};

use hw::ByteSource;

/// `PQI_REQUEST_HEADER_LENGTH`: the PQI IU header proper (`iu_length`
/// counts the bytes after it).
pub const PQI_REQUEST_HEADER_LENGTH: usize = 4;
/// `sizeof(struct pqi_iu_header)` (the driver-owned `driver_flags` makes
/// it 8).
pub const IU_HEADER_BYTES: usize = 8;

/// `PQI_REQUEST_IU_TASK_MANAGEMENT`.
pub const PQI_REQUEST_IU_TASK_MANAGEMENT: u8 = 0x13;
/// `PQI_REQUEST_IU_RAID_PATH_IO`.
pub const PQI_REQUEST_IU_RAID_PATH_IO: u8 = 0x14;
/// `PQI_REQUEST_IU_AIO_PATH_IO`.
pub const PQI_REQUEST_IU_AIO_PATH_IO: u8 = 0x15;
/// `PQI_REQUEST_IU_AIO_PATH_RAID5_IO`.
pub const PQI_REQUEST_IU_AIO_PATH_RAID5_IO: u8 = 0x18;
/// `PQI_REQUEST_IU_AIO_PATH_RAID6_IO`.
pub const PQI_REQUEST_IU_AIO_PATH_RAID6_IO: u8 = 0x19;
/// `PQI_REQUEST_IU_AIO_PATH_RAID1_IO`.
pub const PQI_REQUEST_IU_AIO_PATH_RAID1_IO: u8 = 0x1a;
/// `PQI_REQUEST_IU_GENERAL_ADMIN`.
pub const PQI_REQUEST_IU_GENERAL_ADMIN: u8 = 0x60;
/// `PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG`.
pub const PQI_REQUEST_IU_REPORT_VENDOR_EVENT_CONFIG: u8 = 0x72;
/// `PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG`.
pub const PQI_REQUEST_IU_SET_VENDOR_EVENT_CONFIG: u8 = 0x73;
/// `PQI_REQUEST_IU_VENDOR_GENERAL`.
pub const PQI_REQUEST_IU_VENDOR_GENERAL: u8 = 0x75;
/// `PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT`.
pub const PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT: u8 = 0xf6;

/// `PQI_RESPONSE_IU_GENERAL_MANAGEMENT`.
pub const PQI_RESPONSE_IU_GENERAL_MANAGEMENT: u8 = 0x81;
/// `PQI_RESPONSE_IU_TASK_MANAGEMENT`.
pub const PQI_RESPONSE_IU_TASK_MANAGEMENT: u8 = 0x93;
/// `PQI_RESPONSE_IU_GENERAL_ADMIN`.
pub const PQI_RESPONSE_IU_GENERAL_ADMIN: u8 = 0xe0;
/// `PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS`.
pub const PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS: u8 = 0xf0;
/// `PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS`.
pub const PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS: u8 = 0xf1;
/// `PQI_RESPONSE_IU_RAID_PATH_IO_ERROR`.
pub const PQI_RESPONSE_IU_RAID_PATH_IO_ERROR: u8 = 0xf2;
/// `PQI_RESPONSE_IU_AIO_PATH_IO_ERROR`.
pub const PQI_RESPONSE_IU_AIO_PATH_IO_ERROR: u8 = 0xf3;
/// `PQI_RESPONSE_IU_AIO_PATH_DISABLED`.
pub const PQI_RESPONSE_IU_AIO_PATH_DISABLED: u8 = 0xf4;
/// `PQI_RESPONSE_IU_VENDOR_EVENT`.
pub const PQI_RESPONSE_IU_VENDOR_EVENT: u8 = 0xf5;
/// `PQI_RESPONSE_IU_VENDOR_GENERAL`.
pub const PQI_RESPONSE_IU_VENDOR_GENERAL: u8 = 0xf7;

/// `PQI_PROTOCOL_SOP`.
pub const PQI_PROTOCOL_SOP: u8 = 0x0;

/// `PQI_OPERATIONAL_IQ_ELEMENT_LENGTH`.
pub const IQ_ELEMENT_BYTES: usize = 128;
/// `PQI_OPERATIONAL_OQ_ELEMENT_LENGTH`.
pub const OQ_ELEMENT_BYTES: usize = 16;
/// `PQI_ADMIN_IQ_ELEMENT_LENGTH`.
pub const ADMIN_IQ_ELEMENT_BYTES: usize = 64;
/// `PQI_ADMIN_OQ_ELEMENT_LENGTH`.
pub const ADMIN_OQ_ELEMENT_BYTES: usize = 64;
/// `PQI_ADMIN_IQ_NUM_ELEMENTS`.
pub const ADMIN_IQ_ELEMENTS: u32 = 8;
/// `PQI_ADMIN_OQ_NUM_ELEMENTS`.
pub const ADMIN_OQ_ELEMENTS: u32 = 20;
/// `PQI_NUM_EVENT_QUEUE_ELEMENTS`.
pub const EVENT_QUEUE_ELEMENTS: u32 = 32;
/// `PQI_EVENT_OQ_ELEMENT_LENGTH` (`sizeof(struct pqi_event_response)`).
pub const EVENT_ELEMENT_BYTES: usize = 32;
/// `PQI_MAX_NUM_ELEMENTS_OPERATIONAL_QUEUE`.
pub const MAX_OPERATIONAL_ELEMENTS: u32 = 65535;
/// `PQI_QUEUE_ELEMENT_ARRAY_ALIGNMENT`.
pub const ELEMENT_ARRAY_ALIGN: usize = 64;
/// `PQI_ADMIN_INDEX_ALIGNMENT` (used for every index here, so each sits
/// on its own cache line).
pub const INDEX_ALIGN: usize = 64;
/// `PQI_ERROR_BUFFER_ELEMENT_LENGTH` (`sizeof(struct pqi_raid_error_info)`).
pub const ERROR_ELEMENT_BYTES: usize = 276;

/// `struct pqi_iu_header` as read back from a response element.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IuHeader {
    /// `iu_type`.
    pub iu_type: u8,
    /// `iu_length`: bytes after the 4-byte PQI header.
    pub iu_length: u16,
    /// `response_queue_id`.
    pub response_queue_id: u16,
    /// `driver_flags`.
    pub driver_flags: u16,
}

impl IuHeader {
    /// Decode the first 8 bytes of an element.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            iu_type: b.u8_at(0),
            iu_length: b.u16_at(2),
            response_queue_id: b.u16_at(4),
            driver_flags: b.u16_at(6),
        }
    }

    /// Encode into the first 8 bytes of `out`.
    #[inline]
    pub fn write(&self, out: &mut [u8]) {
        out[0] = self.iu_type;
        out[1] = 0;
        out[2..4].copy_from_slice(&self.iu_length.to_le_bytes());
        out[4..6].copy_from_slice(&self.response_queue_id.to_le_bytes());
        out[6..8].copy_from_slice(&self.driver_flags.to_le_bytes());
    }

    /// Bytes of the whole IU (`iu_length + PQI_REQUEST_HEADER_LENGTH`).
    #[inline]
    #[must_use]
    pub const fn total(&self) -> usize {
        self.iu_length as usize + PQI_REQUEST_HEADER_LENGTH
    }
}

/// Inbound queue elements one IU of `bytes` occupies
/// (`DIV_ROUND_UP(iu_length, PQI_OPERATIONAL_IQ_ELEMENT_LENGTH)` in
/// `pqi_start_io()`).
#[inline]
#[must_use]
pub const fn elements_for(bytes: usize) -> u32 {
    bytes.div_ceil(IQ_ELEMENT_BYTES) as u32
}

/// `pqi_num_elements_free()`: free elements of a queue of `n` with
/// producer `pi` and consumer `ci` (one element always stays empty).
#[inline]
#[must_use]
pub const fn elements_free(pi: u32, ci: u32, n: u32) -> u32 {
    let used = if pi >= ci { pi - ci } else { n - ci + pi };
    n - used - 1
}

/// Write `v` little-endian at `at`.
#[inline]
pub(crate) fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
/// Write `v` little-endian at `at`.
#[inline]
pub(crate) fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
/// Write `v` little-endian at `at`.
#[inline]
pub(crate) fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn header_round_trips() {
        let h = IuHeader {
            iu_type: PQI_REQUEST_IU_RAID_PATH_IO,
            iu_length: 76,
            response_queue_id: 3,
            driver_flags: 1,
        };
        let mut b = [0u8; 8];
        h.write(&mut b);
        assert_eq!(IuHeader::parse(&b), h);
        assert_eq!(h.total(), 80);
        assert_eq!(elements_for(80), 1);
        assert_eq!(elements_for(129), 2);
    }

    proptest! {
        /// `pqi_num_elements_free()` against a count of occupied slots.
        #[test]
        fn free_matches_a_count(n in 2u32..300, pi in 0u32..300, ci in 0u32..300) {
            prop_assume!(pi < n && ci < n);
            let mut used = 0;
            let mut i = ci;
            while i != pi { used += 1; i = (i + 1) % n; }
            prop_assert_eq!(elements_free(pi, ci, n), n - 1 - used);
        }
    }
}
