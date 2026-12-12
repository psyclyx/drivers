//! The messages that travel over the doorbell handshake (`mpi2_ioc.h`):
//! IOC Facts, Port Facts and IOC Init.

use hw::ByteSource;

use super::{IocStatus, ReplyHeader, function, get8, get16, get32, put16, put64};

/// Bytes of an IOC Facts or Port Facts request.
pub const FACTS_REQUEST_BYTES: usize = 0x0c;
/// Bytes of `MPI2_IOC_FACTS_REPLY`.
pub const IOC_FACTS_REPLY_BYTES: usize = 0x44;
/// Bytes of `MPI2_PORT_FACTS_REPLY`.
pub const PORT_FACTS_REPLY_BYTES: usize = 0x1c;
/// Bytes of `MPI2_IOC_INIT_REQUEST`.
pub const IOC_INIT_REQUEST_BYTES: usize = 0x48;
/// Bytes of `MPI2_IOC_INIT_REPLY`.
pub const IOC_INIT_REPLY_BYTES: usize = 0x14;

/// `MPI2_WHOINIT_HOST_DRIVER`.
pub const WHOINIT_HOST_DRIVER: u8 = 0x04;
/// `MPI2_IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE`.
pub const IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE: u8 = 0x01;
/// `MPI26_IOCINIT_CFGFLAGS_COREDUMP_ENABLE`.
pub const IOCINIT_CFGFLAGS_COREDUMP_ENABLE: u16 = 0x0002;
/// `MPI2_HEADER_VERSION` this driver was written against (unit 0x3E).
pub const MPI2_HEADER_VERSION: u16 = 0x3e00;
/// `MPT3SAS_HOST_PAGE_SIZE_4K` (log2 of 4 KiB).
pub const HOST_PAGE_SIZE_4K: u8 = 12;
/// `MPI2_RDPQ_DEPTH_MIN`.
pub const RDPQ_DEPTH_MIN: u16 = 16;

/// `MPI2_IOCFACTS_CAPABILITY_*` this driver reads.
pub mod capability {
    /// `MPI26_IOCFACTS_CAPABILITY_ATOMIC_REQ`.
    pub const ATOMIC_REQ: u32 = 0x0008_0000;
    /// `MPI2_IOCFACTS_CAPABILITY_RDPQ_ARRAY_CAPABLE`.
    pub const RDPQ_ARRAY_CAPABLE: u32 = 0x0004_0000;
    /// `MPI25_IOCFACTS_CAPABILITY_FAST_PATH_CAPABLE`.
    pub const FAST_PATH_CAPABLE: u32 = 0x0002_0000;
    /// `MPI2_IOCFACTS_CAPABILITY_MSI_X_INDEX`.
    pub const MSI_X_INDEX: u32 = 0x0000_8000;
    /// `MPI2_IOCFACTS_CAPABILITY_EVENT_REPLAY`: a message unit reset is
    /// allowed (`_base_send_ioc_reset()`).
    pub const EVENT_REPLAY: u32 = 0x0000_2000;
    /// `MPI2_IOCFACTS_CAPABILITY_INTEGRATED_RAID`.
    pub const INTEGRATED_RAID: u32 = 0x0000_1000;
    /// `MPI2_IOCFACTS_CAPABILITY_TLR`.
    pub const TLR: u32 = 0x0000_0800;
    /// `MPI2_IOCFACTS_CAPABILITY_EEDP`.
    pub const EEDP: u32 = 0x0000_0040;
}

/// `MPI2_IOCFACTS_PROTOCOL_SCSI_INITIATOR`.
pub const PROTOCOL_SCSI_INITIATOR: u16 = 0x0002;

/// An IOC Facts request (`_base_get_ioc_facts()`).
#[must_use]
pub const fn ioc_facts_request() -> [u8; FACTS_REQUEST_BYTES] {
    let mut b = [0u8; FACTS_REQUEST_BYTES];
    b[3] = function::IOC_FACTS;
    b
}

/// A Port Facts request (`_base_get_port_facts()`).
#[must_use]
pub const fn port_facts_request(port: u8) -> [u8; FACTS_REQUEST_BYTES] {
    let mut b = [0u8; FACTS_REQUEST_BYTES];
    b[3] = function::PORT_FACTS;
    b[6] = port;
    b
}

/// `MPI2_IOC_FACTS_REPLY`: what `_base_get_ioc_facts()` keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IocFacts {
    /// `MsgVersion` (0x0200, 0x0205, 0x0206).
    pub msg_version: u16,
    /// `HeaderVersion`.
    pub header_version: u16,
    /// `IOCNumber`.
    pub ioc_number: u8,
    /// `IOCExceptions`.
    pub ioc_exceptions: u16,
    /// `IOCStatus` of the reply.
    pub ioc_status: IocStatus,
    /// `MaxChainDepth`: chain segments one I/O may use.
    pub max_chain_depth: u8,
    /// `WhoInit`.
    pub who_init: u8,
    /// `NumberOfPorts`.
    pub number_of_ports: u8,
    /// `MaxMSIxVectors`.
    pub max_msix_vectors: u8,
    /// `RequestCredit`: requests outstanding at once.
    pub request_credit: u16,
    /// `ProductID`.
    pub product_id: u16,
    /// `IOCCapabilities` ([`capability`]).
    pub ioc_capabilities: u32,
    /// `FWVersion`.
    pub fw_version: u32,
    /// `IOCRequestFrameSize`, in dwords.
    pub ioc_request_frame_size: u16,
    /// `IOCMaxChainSegmentSize`, in 16-byte elements (MPI 2.5+; zero means 8).
    pub ioc_max_chain_segment_size: u16,
    /// `MaxInitiators`.
    pub max_initiators: u16,
    /// `MaxTargets`.
    pub max_targets: u16,
    /// `MaxSasExpanders`.
    pub max_sas_expanders: u16,
    /// `MaxEnclosures`.
    pub max_enclosures: u16,
    /// `ProtocolFlags`.
    pub protocol_flags: u16,
    /// `HighPriorityCredit`.
    pub high_priority_credit: u16,
    /// `MaxReplyDescriptorPostQueueDepth`.
    pub max_reply_descriptor_post_queue_depth: u16,
    /// `ReplyFrameSize`, in dwords.
    pub reply_frame_size: u8,
    /// `MaxVolumes`.
    pub max_volumes: u8,
    /// `MaxDevHandle`.
    pub max_dev_handle: u16,
    /// `MaxPersistentEntries`.
    pub max_persistent_entries: u16,
    /// `MinDevHandle`.
    pub min_dev_handle: u16,
    /// `CurrentHostPageSize` (log2; zero means the IOC has none).
    pub current_host_page_size: u8,
}

impl IocFacts {
    /// Decode a reply (zeros past its end, as a short reply would leave).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            msg_version: get16(b, 0x00),
            header_version: get16(b, 0x04),
            ioc_number: get8(b, 0x06),
            ioc_exceptions: get16(b, 0x0c),
            ioc_status: IocStatus(get16(b, 0x0e)),
            max_chain_depth: get8(b, 0x14),
            who_init: get8(b, 0x15),
            number_of_ports: get8(b, 0x16),
            max_msix_vectors: get8(b, 0x17),
            request_credit: get16(b, 0x18),
            product_id: get16(b, 0x1a),
            ioc_capabilities: get32(b, 0x1c),
            fw_version: get32(b, 0x20),
            ioc_request_frame_size: get16(b, 0x24),
            ioc_max_chain_segment_size: get16(b, 0x26),
            max_initiators: get16(b, 0x28),
            max_targets: get16(b, 0x2a),
            max_sas_expanders: get16(b, 0x2c),
            max_enclosures: get16(b, 0x2e),
            protocol_flags: get16(b, 0x30),
            high_priority_credit: get16(b, 0x32),
            max_reply_descriptor_post_queue_depth: get16(b, 0x34),
            reply_frame_size: get8(b, 0x36),
            max_volumes: get8(b, 0x37),
            max_dev_handle: get16(b, 0x38),
            max_persistent_entries: get16(b, 0x3a),
            min_dev_handle: get16(b, 0x3c),
            current_host_page_size: get8(b, 0x3e),
        }
    }

    /// Encode as an IOC would (for models and tests).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IOC_FACTS_REPLY_BYTES] {
        let mut b = [0u8; IOC_FACTS_REPLY_BYTES];
        put16(&mut b, 0x00, self.msg_version);
        b[0x02] = (IOC_FACTS_REPLY_BYTES / 4) as u8;
        b[0x03] = function::IOC_FACTS;
        put16(&mut b, 0x04, self.header_version);
        b[0x06] = self.ioc_number;
        put16(&mut b, 0x0c, self.ioc_exceptions);
        put16(&mut b, 0x0e, self.ioc_status.0);
        b[0x14] = self.max_chain_depth;
        b[0x15] = self.who_init;
        b[0x16] = self.number_of_ports;
        b[0x17] = self.max_msix_vectors;
        put16(&mut b, 0x18, self.request_credit);
        put16(&mut b, 0x1a, self.product_id);
        b[0x1c..0x20].copy_from_slice(&self.ioc_capabilities.to_le_bytes());
        b[0x20..0x24].copy_from_slice(&self.fw_version.to_le_bytes());
        put16(&mut b, 0x24, self.ioc_request_frame_size);
        put16(&mut b, 0x26, self.ioc_max_chain_segment_size);
        put16(&mut b, 0x28, self.max_initiators);
        put16(&mut b, 0x2a, self.max_targets);
        put16(&mut b, 0x2c, self.max_sas_expanders);
        put16(&mut b, 0x2e, self.max_enclosures);
        put16(&mut b, 0x30, self.protocol_flags);
        put16(&mut b, 0x32, self.high_priority_credit);
        put16(&mut b, 0x34, self.max_reply_descriptor_post_queue_depth);
        b[0x36] = self.reply_frame_size;
        b[0x37] = self.max_volumes;
        put16(&mut b, 0x38, self.max_dev_handle);
        put16(&mut b, 0x3a, self.max_persistent_entries);
        put16(&mut b, 0x3c, self.min_dev_handle);
        b[0x3e] = self.current_host_page_size;
        b
    }

    /// The major MPI version (2 for every IOC this driver binds).
    #[inline]
    #[must_use]
    pub const fn mpi_major(&self) -> u8 {
        (self.msg_version >> 8) as u8
    }
    /// `request_sz`: bytes of one request frame.
    #[inline]
    #[must_use]
    pub const fn request_bytes(&self) -> usize {
        self.ioc_request_frame_size as usize * 4
    }
    /// `reply_sz`: bytes of one reply frame.
    #[inline]
    #[must_use]
    pub const fn reply_bytes(&self) -> usize {
        self.reply_frame_size as usize * 4
    }
    /// Has `capability` ([`capability`]).
    #[inline]
    #[must_use]
    pub const fn has(&self, capability: u32) -> bool {
        self.ioc_capabilities & capability != 0
    }
    /// `ioc->page_size`: the IOC's host page size, 4 KiB when it reports
    /// none (`_base_get_ioc_facts()`).
    #[inline]
    #[must_use]
    pub const fn page_size(&self) -> u32 {
        if self.current_host_page_size == 0 || self.current_host_page_size >= 32 {
            1 << HOST_PAGE_SIZE_4K
        } else {
            1 << self.current_host_page_size
        }
    }
}

/// `MPI2_PORT_FACTS_REPLY`: what `_base_get_port_facts()` keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortFacts {
    /// `PortNumber`.
    pub port_number: u8,
    /// `VP_ID`.
    pub vp_id: u8,
    /// `VF_ID`.
    pub vf_id: u8,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `PortType` (`MPI2_PORTFACTS_PORTTYPE_*`).
    pub port_type: u8,
    /// `MaxPostedCmdBuffers`.
    pub max_posted_cmd_buffers: u16,
}

/// `MPI2_PORTFACTS_PORTTYPE_SAS_PHYSICAL`.
pub const PORTTYPE_SAS_PHYSICAL: u8 = 0x30;

impl PortFacts {
    /// Decode a reply.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            port_number: get8(b, 0x06),
            vp_id: get8(b, 0x08),
            vf_id: get8(b, 0x09),
            ioc_status: IocStatus(get16(b, 0x0e)),
            port_type: get8(b, 0x15),
            max_posted_cmd_buffers: get16(b, 0x18),
        }
    }

    /// Encode as an IOC would.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; PORT_FACTS_REPLY_BYTES] {
        let mut b = [0u8; PORT_FACTS_REPLY_BYTES];
        b[0x02] = (PORT_FACTS_REPLY_BYTES / 4) as u8;
        b[0x03] = function::PORT_FACTS;
        b[0x06] = self.port_number;
        b[0x08] = self.vp_id;
        b[0x09] = self.vf_id;
        put16(&mut b, 0x0e, self.ioc_status.0);
        b[0x15] = self.port_type;
        put16(&mut b, 0x18, self.max_posted_cmd_buffers);
        b
    }
}

/// `MPI2_IOC_INIT_REQUEST` (`_base_send_ioc_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IocInit {
    /// `MsgFlags` ([`IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE`]).
    pub msg_flags: u8,
    /// `MsgVersion` (`hba_mpi_version_belonged`).
    pub msg_version: u16,
    /// `HeaderVersion`.
    pub header_version: u16,
    /// `ConfigurationFlags`.
    pub configuration_flags: u16,
    /// `HostPageSize` (log2).
    pub host_page_size: u8,
    /// `HostMSIxVectors` (zero without MSI-X).
    pub host_msix_vectors: u8,
    /// `SystemRequestFrameSize`, in dwords.
    pub system_request_frame_size: u16,
    /// `ReplyDescriptorPostQueueDepth`.
    pub reply_descriptor_post_queue_depth: u16,
    /// `ReplyFreeQueueDepth`.
    pub reply_free_queue_depth: u16,
    /// `SenseBufferAddressHigh`.
    pub sense_buffer_address_high: u32,
    /// `SystemReplyAddressHigh`.
    pub system_reply_address_high: u32,
    /// `SystemRequestFrameBaseAddress`.
    pub system_request_frame_base_address: u64,
    /// `ReplyDescriptorPostQueueAddress` (or the RDPQ array).
    pub reply_descriptor_post_queue_address: u64,
    /// `ReplyFreeQueueAddress`.
    pub reply_free_queue_address: u64,
    /// `TimeStamp`: milliseconds since the epoch.
    pub time_stamp: u64,
}

impl IocInit {
    /// Encode the request.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IOC_INIT_REQUEST_BYTES] {
        let mut b = [0u8; IOC_INIT_REQUEST_BYTES];
        b[0x00] = WHOINIT_HOST_DRIVER;
        b[0x03] = function::IOC_INIT;
        b[0x07] = self.msg_flags;
        put16(&mut b, 0x0c, self.msg_version);
        put16(&mut b, 0x0e, self.header_version);
        put16(&mut b, 0x14, self.configuration_flags);
        b[0x16] = self.host_page_size;
        b[0x17] = self.host_msix_vectors;
        put16(&mut b, 0x1a, self.system_request_frame_size);
        put16(&mut b, 0x1c, self.reply_descriptor_post_queue_depth);
        put16(&mut b, 0x1e, self.reply_free_queue_depth);
        b[0x20..0x24].copy_from_slice(&self.sense_buffer_address_high.to_le_bytes());
        b[0x24..0x28].copy_from_slice(&self.system_reply_address_high.to_le_bytes());
        put64(&mut b, 0x28, self.system_request_frame_base_address);
        put64(&mut b, 0x30, self.reply_descriptor_post_queue_address);
        put64(&mut b, 0x38, self.reply_free_queue_address);
        put64(&mut b, 0x40, self.time_stamp);
        b
    }

    /// Decode a request (for models).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            msg_flags: get8(b, 0x07),
            msg_version: get16(b, 0x0c),
            header_version: get16(b, 0x0e),
            configuration_flags: get16(b, 0x14),
            host_page_size: get8(b, 0x16),
            host_msix_vectors: get8(b, 0x17),
            system_request_frame_size: get16(b, 0x1a),
            reply_descriptor_post_queue_depth: get16(b, 0x1c),
            reply_free_queue_depth: get16(b, 0x1e),
            sense_buffer_address_high: get32(b, 0x20),
            system_reply_address_high: get32(b, 0x24),
            system_request_frame_base_address: super::get64(b, 0x28),
            reply_descriptor_post_queue_address: super::get64(b, 0x30),
            reply_free_queue_address: super::get64(b, 0x38),
            time_stamp: super::get64(b, 0x40),
        }
    }
}

/// A default reply for `function` (IOC Init, event ack, port enable): what
/// a model sends back.
#[must_use]
pub fn default_reply(function: u8, status: IocStatus, log_info: u32) -> [u8; ReplyHeader::SIZE] {
    let mut b = [0u8; ReplyHeader::SIZE];
    b[0x02] = (ReplyHeader::SIZE / 4) as u8;
    b[0x03] = function;
    put16(&mut b, 0x0e, status.0);
    b[0x10..0x14].copy_from_slice(&log_info.to_le_bytes());
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn requests() {
        assert_eq!(ioc_facts_request(), [0, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(port_facts_request(2)[6], 2);
        assert_eq!(port_facts_request(2)[3], function::PORT_FACTS);
    }

    #[test]
    fn ioc_init_offsets() {
        let i = IocInit {
            msg_version: 0x0205,
            header_version: MPI2_HEADER_VERSION,
            host_page_size: HOST_PAGE_SIZE_4K,
            system_request_frame_size: 32,
            reply_descriptor_post_queue_depth: 0x100,
            reply_free_queue_depth: 0x80,
            system_request_frame_base_address: 0x1122_3344_5566_7788,
            reply_descriptor_post_queue_address: 0xaa00,
            reply_free_queue_address: 0xbb00,
            time_stamp: 7,
            ..IocInit::default()
        };
        let b = i.to_bytes();
        assert_eq!(b[0], WHOINIT_HOST_DRIVER);
        assert_eq!(b[3], function::IOC_INIT);
        assert_eq!(&b[0x0c..0x10], &[0x05, 0x02, 0x00, 0x3e]);
        assert_eq!(b[0x16], 12);
        assert_eq!(&b[0x1a..0x20], &[32, 0, 0, 1, 0x80, 0]);
        assert_eq!(&b[0x28..0x30], &0x1122_3344_5566_7788u64.to_le_bytes());
        assert_eq!(IocInit::parse(&b[..]), i);
    }

    #[test]
    fn facts_page_size() {
        let mut f = IocFacts::default();
        assert_eq!(f.page_size(), 4096);
        f.current_host_page_size = 13;
        assert_eq!(f.page_size(), 8192);
    }

    proptest! {
        #[test]
        fn facts_round_trip(
            v in any::<u16>(), credit in any::<u16>(), caps in any::<u32>(),
            req in any::<u16>(), rep in any::<u8>(), depth in any::<u16>(),
            chain in any::<u8>(), seg in any::<u16>(), msix in any::<u8>(), hp in any::<u16>(),
        ) {
            let f = IocFacts {
                msg_version: v,
                request_credit: credit,
                ioc_capabilities: caps,
                ioc_request_frame_size: req,
                reply_frame_size: rep,
                max_reply_descriptor_post_queue_depth: depth,
                max_chain_depth: chain,
                ioc_max_chain_segment_size: seg,
                max_msix_vectors: msix,
                high_priority_credit: hp,
                ..IocFacts::default()
            };
            prop_assert_eq!(IocFacts::parse(&f.to_bytes()[..]), f);
        }

        #[test]
        fn port_facts_round_trip(port in any::<u8>(), ty in any::<u8>(), max in any::<u16>()) {
            let p = PortFacts { port_number: port, port_type: ty, max_posted_cmd_buffers: max, ..PortFacts::default() };
            prop_assert_eq!(PortFacts::parse(&p.to_bytes()[..]), p);
        }
    }
}
