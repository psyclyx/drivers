//! General admin IUs (`struct pqi_general_admin_request` /
//! `_response`), the device capability they report, and the arithmetic
//! Linux sizes its queues and I/O limits with
//! (`pqi_calculate_queue_resources()`, `pqi_calculate_io_resources()`).

use hw::{ByteSource, Segment};

use crate::wire::{
    ADMIN_IQ_ELEMENT_BYTES, IQ_ELEMENT_BYTES, IuHeader, OQ_ELEMENT_BYTES,
    PQI_REQUEST_IU_GENERAL_ADMIN, PQI_RESPONSE_IU_GENERAL_ADMIN, put16, put32, put64,
};

/// `PQI_GENERAL_ADMIN_IU_LENGTH`.
pub const PQI_GENERAL_ADMIN_IU_LENGTH: u16 = 0x3c;
/// `PQI_GENERAL_ADMIN_STATUS_SUCCESS`.
pub const PQI_GENERAL_ADMIN_STATUS_SUCCESS: u8 = 0;
/// `PQI_IQ_PROPERTY_IS_AIO_QUEUE`.
pub const PQI_IQ_PROPERTY_IS_AIO_QUEUE: u32 = 0x1;

/// `PQI_GENERAL_ADMIN_FUNCTION_*`.
pub mod function {
    /// `REPORT_DEVICE_CAPABILITY`.
    pub const REPORT_DEVICE_CAPABILITY: u8 = 0x0;
    /// `CREATE_IQ`.
    pub const CREATE_IQ: u8 = 0x10;
    /// `CREATE_OQ`.
    pub const CREATE_OQ: u8 = 0x11;
    /// `DELETE_IQ`.
    pub const DELETE_IQ: u8 = 0x12;
    /// `DELETE_OQ`.
    pub const DELETE_OQ: u8 = 0x13;
    /// `CHANGE_IQ_PROPERTY`.
    pub const CHANGE_IQ_PROPERTY: u8 = 0x14;
}

/// `sizeof(struct pqi_device_capability)`.
pub const DEVICE_CAPABILITY_BYTES: usize = 576;

/// One general admin request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdminRequest {
    /// `REPORT_DEVICE_CAPABILITY` into `buffer`
    /// (`pqi_report_device_capability()`).
    ReportDeviceCapability {
        /// Where the 576-byte capability goes.
        buffer: Segment,
    },
    /// `CREATE_IQ` (`pqi_create_queue_group()`).
    CreateIq {
        /// `queue_id`.
        id: u16,
        /// `element_array_addr`.
        elements: u64,
        /// `ci_addr`: where the firmware writes its consumer index.
        ci: u64,
        /// `num_elements`.
        count: u16,
    },
    /// `CREATE_OQ` (`pqi_create_queue_group()`, `pqi_create_event_queue()`).
    CreateOq {
        /// `queue_id`.
        id: u16,
        /// `element_array_addr`.
        elements: u64,
        /// `pi_addr`: where the firmware writes its producer index.
        pi: u64,
        /// `num_elements`.
        count: u16,
        /// `element_length` in bytes (16 for I/O, 32 for events).
        element_bytes: u16,
        /// `int_msg_num`: the MSI-X vector.
        int_msg_num: u16,
    },
    /// `DELETE_IQ`.
    DeleteIq {
        /// `queue_id`.
        id: u16,
    },
    /// `DELETE_OQ`.
    DeleteOq {
        /// `queue_id`.
        id: u16,
    },
    /// `CHANGE_IQ_PROPERTY` (`PQI_IQ_PROPERTY_IS_AIO_QUEUE`).
    ChangeIqProperty {
        /// `queue_id`.
        id: u16,
        /// `vendor_specific`.
        property: u32,
    },
}

impl AdminRequest {
    /// The function code.
    #[must_use]
    pub const fn function(&self) -> u8 {
        match self {
            Self::ReportDeviceCapability { .. } => function::REPORT_DEVICE_CAPABILITY,
            Self::CreateIq { .. } => function::CREATE_IQ,
            Self::CreateOq { .. } => function::CREATE_OQ,
            Self::DeleteIq { .. } => function::DELETE_IQ,
            Self::DeleteOq { .. } => function::DELETE_OQ,
            Self::ChangeIqProperty { .. } => function::CHANGE_IQ_PROPERTY,
        }
    }

    /// The 64-byte element.
    #[must_use]
    pub fn encode(&self) -> [u8; ADMIN_IQ_ELEMENT_BYTES] {
        let mut b = [0u8; ADMIN_IQ_ELEMENT_BYTES];
        IuHeader {
            iu_type: PQI_REQUEST_IU_GENERAL_ADMIN,
            iu_length: PQI_GENERAL_ADMIN_IU_LENGTH,
            response_queue_id: 0,
            driver_flags: 0,
        }
        .write(&mut b);
        b[10] = self.function();
        match *self {
            Self::ReportDeviceCapability { buffer } => {
                put32(&mut b, 44, buffer.len);
                put64(&mut b, 48, buffer.addr.0);
                put32(&mut b, 56, buffer.len);
                put32(&mut b, 60, crate::wire::iu::CISS_SG_LAST);
            }
            Self::CreateIq {
                id,
                elements,
                ci,
                count,
            } => {
                put16(&mut b, 12, id);
                put64(&mut b, 16, elements);
                put64(&mut b, 24, ci);
                put16(&mut b, 32, count);
                put16(&mut b, 34, (IQ_ELEMENT_BYTES / 16) as u16);
                b[36] = crate::wire::PQI_PROTOCOL_SOP;
            }
            Self::CreateOq {
                id,
                elements,
                pi,
                count,
                element_bytes,
                int_msg_num,
            } => {
                put16(&mut b, 12, id);
                put64(&mut b, 16, elements);
                put64(&mut b, 24, pi);
                put16(&mut b, 32, count);
                put16(&mut b, 34, element_bytes / 16);
                b[36] = crate::wire::PQI_PROTOCOL_SOP;
                put16(&mut b, 40, int_msg_num);
            }
            Self::DeleteIq { id } | Self::DeleteOq { id } => put16(&mut b, 12, id),
            Self::ChangeIqProperty { id, property } => {
                put16(&mut b, 12, id);
                put32(&mut b, 60, property);
            }
        }
        b
    }

    /// Decode an element (for the model). `None` for an IU that is not a
    /// general admin request or an unknown function.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.u8_at(0) != PQI_REQUEST_IU_GENERAL_ADMIN {
            return None;
        }
        let id = b.u16_at(12);
        Some(match b.u8_at(10) {
            function::REPORT_DEVICE_CAPABILITY => Self::ReportDeviceCapability {
                buffer: Segment::new(hw::BusAddr(b.u64_at(48)), b.u32_at(44)),
            },
            function::CREATE_IQ => Self::CreateIq {
                id,
                elements: b.u64_at(16),
                ci: b.u64_at(24),
                count: b.u16_at(32),
            },
            function::CREATE_OQ => Self::CreateOq {
                id,
                elements: b.u64_at(16),
                pi: b.u64_at(24),
                count: b.u16_at(32),
                element_bytes: b.u16_at(34).wrapping_mul(16),
                int_msg_num: b.u16_at(40),
            },
            function::DELETE_IQ => Self::DeleteIq { id },
            function::DELETE_OQ => Self::DeleteOq { id },
            function::CHANGE_IQ_PROPERTY => Self::ChangeIqProperty {
                id,
                property: b.u32_at(60),
            },
            _ => return None,
        })
    }
}

/// `struct pqi_general_admin_response`: what the driver reads of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdminResponse {
    /// `header.iu_type`.
    pub iu_type: u8,
    /// `header.iu_length`.
    pub iu_length: u16,
    /// `function_code`.
    pub function: u8,
    /// `status`.
    pub status: u8,
    /// `iq_pi_offset` / `oq_ci_offset`: the new queue's index register,
    /// from the PQI register base.
    pub index_offset: u64,
}

impl AdminResponse {
    /// Decode a 64-byte admin OQ element.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            iu_type: b.u8_at(0),
            iu_length: b.u16_at(2),
            function: b.u8_at(10),
            status: b.u8_at(11),
            index_offset: b.u64_at(16),
        }
    }
    /// `pqi_validate_admin_response()`: a general admin response of the
    /// right length to `function`, with status success.
    #[must_use]
    pub const fn valid_for(&self, function: u8) -> bool {
        self.iu_type == PQI_RESPONSE_IU_GENERAL_ADMIN
            && self.iu_length == PQI_GENERAL_ADMIN_IU_LENGTH
            && self.function == function
            && self.status == PQI_GENERAL_ADMIN_STATUS_SUCCESS
    }
    /// Encode (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; 64] {
        let mut b = [0u8; 64];
        IuHeader {
            iu_type: self.iu_type,
            iu_length: self.iu_length,
            response_queue_id: 0,
            driver_flags: 0,
        }
        .write(&mut b);
        b[10] = self.function;
        b[11] = self.status;
        put64(&mut b, 16, self.index_offset);
        b
    }
}

/// `struct pqi_device_capability`: the fields Linux reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DeviceCapability {
    /// `max_inbound_queues`.
    pub max_inbound_queues: u16,
    /// `max_elements_per_iq`.
    pub max_elements_per_iq: u16,
    /// `max_iq_element_length`, in bytes (the field is 16-byte units).
    pub max_iq_element_length: u32,
    /// `max_outbound_queues`.
    pub max_outbound_queues: u16,
    /// `max_elements_per_oq`.
    pub max_elements_per_oq: u16,
    /// `max_oq_element_length`, in bytes.
    pub max_oq_element_length: u32,
    /// The SOP IU layer's `max_inbound_iu_length`.
    pub max_inbound_iu_length: u16,
    /// The SOP IU layer's `inbound_spanning_supported`.
    pub inbound_spanning: bool,
    /// The SOP IU layer's `outbound_spanning_supported`.
    pub outbound_spanning: bool,
}

/// Why a capability is one Linux refuses (`pqi_validate_device_capability()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CapabilityError {
    /// `max_iq_element_length` below 128.
    IqElementLength(u32),
    /// `max_oq_element_length` below 16.
    OqElementLength(u32),
    /// `max_inbound_iu_length` below 128.
    InboundIuLength(u16),
    /// No inbound spanning.
    NoInboundSpanning,
    /// Outbound spanning ("this driver does not" support it).
    OutboundSpanning,
}

impl DeviceCapability {
    /// Decode the 576-byte structure.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let sop = 64; // iu_layer_descriptors[PQI_PROTOCOL_SOP]
        Self {
            max_inbound_queues: b.u16_at(16),
            max_elements_per_iq: b.u16_at(18),
            max_iq_element_length: u32::from(b.u16_at(24)) * 16,
            max_outbound_queues: b.u16_at(30),
            max_elements_per_oq: b.u16_at(32),
            max_oq_element_length: u32::from(b.u16_at(36)) * 16,
            max_inbound_iu_length: b.u16_at(sop + 6),
            inbound_spanning: b.u8_at(sop) & 1 != 0,
            outbound_spanning: b.u8_at(sop + 8) & 1 != 0,
        }
    }

    /// Encode (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; DEVICE_CAPABILITY_BYTES] {
        let mut b = [0u8; DEVICE_CAPABILITY_BYTES];
        put16(&mut b, 0, DEVICE_CAPABILITY_BYTES as u16);
        put16(&mut b, 16, self.max_inbound_queues);
        put16(&mut b, 18, self.max_elements_per_iq);
        put16(&mut b, 24, (self.max_iq_element_length / 16) as u16);
        put16(&mut b, 30, self.max_outbound_queues);
        put16(&mut b, 32, self.max_elements_per_oq);
        put16(&mut b, 36, (self.max_oq_element_length / 16) as u16);
        b[64] = u8::from(self.inbound_spanning);
        put16(&mut b, 64 + 6, self.max_inbound_iu_length);
        b[64 + 8] = u8::from(self.outbound_spanning);
        b
    }

    /// `pqi_validate_device_capability()`.
    pub const fn validate(&self) -> Result<(), CapabilityError> {
        if self.max_iq_element_length < IQ_ELEMENT_BYTES as u32 {
            Err(CapabilityError::IqElementLength(self.max_iq_element_length))
        } else if self.max_oq_element_length < OQ_ELEMENT_BYTES as u32 {
            Err(CapabilityError::OqElementLength(self.max_oq_element_length))
        } else if (self.max_inbound_iu_length as usize) < IQ_ELEMENT_BYTES {
            Err(CapabilityError::InboundIuLength(self.max_inbound_iu_length))
        } else if !self.inbound_spanning {
            Err(CapabilityError::NoInboundSpanning)
        } else if self.outbound_spanning {
            Err(CapabilityError::OutboundSpanning)
        } else {
            Ok(())
        }
    }
}

/// `PQI_MAX_EMBEDDED_SG_DESCRIPTORS`.
pub const PQI_MAX_EMBEDDED_SG_DESCRIPTORS: u32 = 4;
/// `PQI_MAX_QUEUE_GROUPS` (`PQI_MAX_MSIX_VECTORS`).
pub const PQI_MAX_QUEUE_GROUPS: u32 = 64;

/// `pqi_calculate_queue_resources()`: the operational queues' geometry
/// from a (validated) capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueueResources {
    /// `max_inbound_iu_length`: the firmware's limit rounded down to whole
    /// inbound elements.
    pub max_inbound_iu_length: u32,
    /// `num_elements_per_iq`: one maximal IU plus the element a queue
    /// keeps empty, capped by the firmware.
    pub iq_elements: u16,
    /// `num_elements_per_oq`: room for the responses to two full IQs.
    pub oq_elements: u16,
    /// `max_sg_per_iu`: descriptors one RAID or AIO IU carries (four in
    /// the first element, eight in each spanned one).
    pub max_sg_per_iu: u32,
    /// Queue groups the firmware's queue counts allow besides this
    /// driver's control group and the event queue (Linux:
    /// `min(max_inbound_queues / 2, max_outbound_queues - 1)` with no
    /// control group), at most [`PQI_MAX_QUEUE_GROUPS`].
    pub max_data_groups: u32,
}

impl QueueResources {
    /// The arithmetic.
    #[must_use]
    pub const fn of(cap: &DeviceCapability) -> Self {
        let elem = IQ_ELEMENT_BYTES as u32;
        let max_iu = (cap.max_inbound_iu_length as u32 / elem) * elem;
        let mut iq = max_iu / elem + 1;
        if iq > cap.max_elements_per_iq as u32 {
            iq = cap.max_elements_per_iq as u32;
        }
        let mut oq = if iq == 0 { 1 } else { (iq - 1) * 2 + 1 };
        if oq > cap.max_elements_per_oq as u32 {
            oq = cap.max_elements_per_oq as u32;
        }
        let sg = if max_iu >= elem {
            (max_iu - elem) / 16 + PQI_MAX_EMBEDDED_SG_DESCRIPTORS
        } else {
            PQI_MAX_EMBEDDED_SG_DESCRIPTORS
        };
        // One IQ and one OQ for the control group, one OQ for events.
        let by_iq = (cap.max_inbound_queues as u32).saturating_sub(1) / 2;
        let by_oq = (cap.max_outbound_queues as u32).saturating_sub(2);
        let mut groups = if by_iq < by_oq { by_iq } else { by_oq };
        if groups > PQI_MAX_QUEUE_GROUPS {
            groups = PQI_MAX_QUEUE_GROUPS;
        }
        Self {
            max_inbound_iu_length: max_iu,
            iq_elements: iq as u16,
            oq_elements: oq as u16,
            max_sg_per_iu: sg,
            max_data_groups: groups,
        }
    }
}

/// `PAGE_SIZE` as Linux's arithmetic assumes it.
pub const PAGE_SIZE: u32 = 4096;
/// `PQI_MAX_TRANSFER_SIZE`.
pub const PQI_MAX_TRANSFER_SIZE: u32 = 1024 * 1024;
/// `PQI_MAX_TRANSFER_SIZE_KDUMP`.
pub const PQI_MAX_TRANSFER_SIZE_KDUMP: u32 = 512 * 1024;
/// `PQI_RESERVED_IO_SLOTS`: request ids Linux keeps for LUN resets, event
/// acknowledgements and synchronous requests.
pub const PQI_RESERVED_IO_SLOTS: u32 = 1 + 7 + 3;

/// `pqi_calculate_io_resources()`: transfer and scatter/gather limits from
/// the SIS capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IoResources {
    /// `sg_tablesize`: descriptors a command may have.
    pub sg_tablesize: u32,
    /// `max_sectors` (512-byte).
    pub max_sectors: u32,
    /// Bytes of SG chain buffer per command (`sg_chain_buffer_length`).
    pub chain_bytes: u32,
    /// `scsi_ml_can_queue`: commands the mid-layer may queue.
    pub can_queue: u32,
}

impl IoResources {
    /// The arithmetic, with `cap` the transfer cap (Linux:
    /// [`PQI_MAX_TRANSFER_SIZE`], or the kdump one).
    #[must_use]
    pub const fn of(
        max_sg_entries: u32,
        max_transfer_size: u32,
        max_outstanding: u32,
        cap: u32,
    ) -> Self {
        let max_transfer = if max_transfer_size < cap {
            max_transfer_size
        } else {
            cap
        };
        let mut sg = max_transfer / PAGE_SIZE + 1;
        if max_sg_entries < sg {
            sg = max_sg_entries;
        }
        let transfer = if sg == 0 { 0 } else { (sg - 1) * PAGE_SIZE };
        Self {
            sg_tablesize: sg,
            max_sectors: transfer / 512,
            chain_bytes: sg.saturating_mul(16).saturating_add(12 * 16),
            can_queue: max_outstanding.saturating_sub(PQI_RESERVED_IO_SLOTS),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use proptest::prelude::*;

    fn cap() -> DeviceCapability {
        DeviceCapability {
            max_inbound_queues: 32,
            max_elements_per_iq: 64,
            max_iq_element_length: 128,
            max_outbound_queues: 32,
            max_elements_per_oq: 128,
            max_oq_element_length: 16,
            max_inbound_iu_length: 1152,
            inbound_spanning: true,
            outbound_spanning: false,
        }
    }

    #[test]
    fn layout_matches_pqi_verify_structures() {
        let r = AdminRequest::CreateOq {
            id: 1,
            elements: 0x1000,
            pi: 0x2000,
            count: 32,
            element_bytes: 32,
            int_msg_num: 3,
        };
        let b = r.encode();
        assert_eq!(b[0], 0x60);
        assert_eq!(u16::from_le_bytes([b[2], b[3]]), 0x3c);
        assert_eq!(b[10], function::CREATE_OQ);
        assert_eq!(u16::from_le_bytes([b[34], b[35]]), 2);
        assert_eq!(u16::from_le_bytes([b[40], b[41]]), 3);
        assert_eq!(AdminRequest::parse(&b), Some(r));
        let c = cap();
        assert_eq!(DeviceCapability::parse(&c.encode()), c);
        assert_eq!(c.validate(), Ok(()));
        assert_eq!(
            DeviceCapability {
                inbound_spanning: false,
                ..c
            }
            .validate(),
            Err(CapabilityError::NoInboundSpanning)
        );
    }

    #[test]
    fn linux_queue_arithmetic() {
        let q = QueueResources::of(&cap());
        assert_eq!(q.max_inbound_iu_length, 1152);
        assert_eq!(q.iq_elements, 10);
        assert_eq!(q.oq_elements, 19);
        assert_eq!(q.max_sg_per_iu, (1152 - 128) / 16 + 4);
        assert_eq!(q.max_data_groups, 15);
        let io = IoResources::of(1024, 4 << 20, 1024, PQI_MAX_TRANSFER_SIZE);
        assert_eq!(io.sg_tablesize, 257);
        assert_eq!(io.max_sectors, 2048);
        assert_eq!(io.can_queue, 1013);
    }

    proptest! {
        #[test]
        fn admin_requests_round_trip(id: u16, a: u64, b2: u64, n: u16, v: u16, p: u32, kind in 0u8..6) {
            let r = match kind {
                0 => AdminRequest::ReportDeviceCapability { buffer: Segment::new(BusAddr(a), p) },
                1 => AdminRequest::CreateIq { id, elements: a, ci: b2, count: n },
                2 => AdminRequest::CreateOq { id, elements: a, pi: b2, count: n, element_bytes: 16, int_msg_num: v },
                3 => AdminRequest::DeleteIq { id },
                4 => AdminRequest::DeleteOq { id },
                _ => AdminRequest::ChangeIqProperty { id, property: p },
            };
            prop_assert_eq!(AdminRequest::parse(&r.encode()), Some(r));
        }

        /// The IQ holds one maximal IU; the OQ the responses of two full
        /// IQs; both within the firmware's caps.
        #[test]
        fn queue_resources_bounds(iu in 128u16.., miq in 2u16.., moq in 2u16..) {
            let c = DeviceCapability { max_inbound_iu_length: iu, max_elements_per_iq: miq, max_elements_per_oq: moq, ..cap() };
            let q = QueueResources::of(&c);
            prop_assert!(q.iq_elements <= miq && q.oq_elements <= moq);
            prop_assert!(q.max_inbound_iu_length <= u32::from(iu));
            prop_assert_eq!(q.max_inbound_iu_length % 128, 0);
            if u32::from(miq) > q.max_inbound_iu_length / 128 {
                prop_assert_eq!(u32::from(q.iq_elements) - 1, q.max_inbound_iu_length / 128);
            }
        }
    }
}
