//! The legacy SIS interface (`smartpqi_sis.c`): mailbox commands, what
//! they return, and the base struct that switches the controller into PQI
//! mode.

use crate::regs::{
    SIS_BASE_STRUCT_REVISION, SIS_EXTENDED_PROPERTIES_SUPPORTED, SIS_PQI_RESET_QUIESCE_SUPPORTED,
    SIS_REQUIRED_EXTENDED_PROPERTIES,
};
use crate::wire::{ERROR_ELEMENT_BYTES, put32};

/// `sizeof(struct sis_base_struct)`.
pub const BASE_STRUCT_BYTES: usize = 0x18;

/// What `sis_get_ctrl_properties()` decides from mailboxes 1 and 4 of
/// `SIS_CMD_GET_ADAPTER_PROPERTIES`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SisProperties {
    /// Mailbox 1.
    pub properties: u32,
    /// Mailbox 4.
    pub extended: u32,
}

/// Why a controller is not one this driver can put into PQI mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotPqi {
    /// `SIS_EXTENDED_PROPERTIES_SUPPORTED` clear in mailbox 1.
    NoExtendedProperties,
    /// `SIS_REQUIRED_EXTENDED_PROPERTIES` not all set in mailbox 4.
    NoPqiMode,
}

impl SisProperties {
    /// From the mailboxes a successful command returned.
    #[must_use]
    pub const fn from_mailboxes(mb: &[u32; 6]) -> Self {
        Self {
            properties: mb[1],
            extended: mb[4],
        }
    }
    /// `sis_get_ctrl_properties()`'s checks: the controller speaks PQI.
    pub const fn check(&self) -> Result<(), NotPqi> {
        if self.properties & SIS_EXTENDED_PROPERTIES_SUPPORTED == 0 {
            Err(NotPqi::NoExtendedProperties)
        } else if self.extended & SIS_REQUIRED_EXTENDED_PROPERTIES
            != SIS_REQUIRED_EXTENDED_PROPERTIES
        {
            Err(NotPqi::NoPqiMode)
        } else {
            Ok(())
        }
    }
    /// `pqi_reset_quiesce_supported`.
    #[must_use]
    pub const fn reset_quiesce(&self) -> bool {
        self.extended & SIS_PQI_RESET_QUIESCE_SUPPORTED != 0
    }
}

/// `sis_get_pqi_capabilities()`: mailboxes 1..=5 of
/// `SIS_CMD_GET_PQI_CAPABILITIES`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PqiCapabilities {
    /// `max_sg_entries`.
    pub max_sg_entries: u32,
    /// `max_transfer_size` (bytes).
    pub max_transfer_size: u32,
    /// `max_outstanding_requests`.
    pub max_outstanding_requests: u32,
    /// `config_table_offset` (from BAR 0).
    pub config_table_offset: u32,
    /// `config_table_length`.
    pub config_table_length: u32,
}

impl PqiCapabilities {
    /// From the mailboxes a successful command returned.
    #[must_use]
    pub const fn from_mailboxes(mb: &[u32; 6]) -> Self {
        Self {
            max_sg_entries: mb[1],
            max_transfer_size: mb[2],
            max_outstanding_requests: mb[3],
            config_table_offset: mb[4],
            config_table_length: mb[5],
        }
    }
}

/// `struct sis_base_struct` as `sis_init_base_struct_addr()` fills it: the
/// error buffer's bus address and its element count.
#[must_use]
pub fn base_struct(error_buffer: u64, elements: u32) -> [u8; BASE_STRUCT_BYTES] {
    let mut b = [0u8; BASE_STRUCT_BYTES];
    put32(&mut b, 0x0, SIS_BASE_STRUCT_REVISION);
    put32(&mut b, 0x8, error_buffer as u32);
    put32(&mut b, 0xc, (error_buffer >> 32) as u32);
    put32(&mut b, 0x10, ERROR_ELEMENT_BYTES as u32);
    put32(&mut b, 0x14, elements);
    b
}

/// The fields of a base struct, for a model reading one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BaseStruct {
    /// `revision`.
    pub revision: u32,
    /// The error buffer's bus address.
    pub error_buffer: u64,
    /// `error_buffer_element_length`.
    pub element_length: u32,
    /// `error_buffer_num_elements`.
    pub elements: u32,
}

impl BaseStruct {
    /// Decode.
    #[must_use]
    pub fn parse<B: hw::ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            revision: b.u32_at(0),
            error_buffer: u64::from(b.u32_at(8)) | u64::from(b.u32_at(0xc)) << 32,
            element_length: b.u32_at(0x10),
            elements: b.u32_at(0x14),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn properties_checks() {
        let p = SisProperties {
            properties: SIS_EXTENDED_PROPERTIES_SUPPORTED,
            extended: SIS_REQUIRED_EXTENDED_PROPERTIES | SIS_PQI_RESET_QUIESCE_SUPPORTED,
        };
        assert_eq!(p.check(), Ok(()));
        assert!(p.reset_quiesce());
        assert_eq!(
            SisProperties { properties: 0, ..p }.check(),
            Err(NotPqi::NoExtendedProperties)
        );
        assert_eq!(
            SisProperties { extended: 0x2, ..p }.check(),
            Err(NotPqi::NoPqiMode)
        );
    }

    proptest! {
        /// `sis_verify_structures()`'s layout, by round trip.
        #[test]
        fn base_struct_round_trips(addr: u64, n: u32) {
            let b = base_struct(addr, n);
            let s = BaseStruct::parse(&b);
            prop_assert_eq!(s, BaseStruct {
                revision: 9, error_buffer: addr, element_length: 276, elements: n,
            });
            prop_assert_eq!(u32::from_le_bytes(b[4..8].try_into().unwrap()), 0);
        }
    }
}
