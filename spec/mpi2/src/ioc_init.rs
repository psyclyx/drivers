//! `MPI2_IOC_INIT_REQUEST` (`mpi2_ioc.h`): the request that hands the IOC
//! the host's frame, reply and sense memory. `halos-mpt3sas` sends it over
//! the doorbell handshake (`_base_send_ioc_init()`); MegaRAID Fusion
//! points an MFI INIT frame at it (`megasas_ioc_init_fusion()`).

use hw::ByteSource;

use crate::function;
use crate::le::{get8, get16, get32, get64, put16, put32, put64};

/// Bytes of `MPI2_IOC_INIT_REQUEST`.
pub const IOC_INIT_REQUEST_BYTES: usize = 0x48;
/// Bytes of `MPI2_IOC_INIT_REPLY`.
pub const IOC_INIT_REPLY_BYTES: usize = 0x14;
/// `sizeof(MPI2_IOC_INIT_RDPQ_ARRAY_ENTRY)`: one reply descriptor post
/// queue's address in the RDPQ array.
pub const RDPQ_ENTRY_BYTES: usize = 16;

/// `MPI2_WHOINIT_HOST_DRIVER`.
pub const WHOINIT_HOST_DRIVER: u8 = 0x04;
/// `MPI2_IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE`: `ReplyDescriptorPostQueueAddress`
/// is an RDPQ array.
pub const IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE: u8 = 0x01;
/// `MPI26_IOCINIT_CFGFLAGS_COREDUMP_ENABLE`.
pub const IOCINIT_CFGFLAGS_COREDUMP_ENABLE: u16 = 0x0002;
/// `MPI2_RDPQ_DEPTH_MIN`.
pub const RDPQ_DEPTH_MIN: u16 = 16;
/// `MPI2_VERSION`: MPI 2.0 (`MsgVersion`).
pub const MPI2_VERSION: u16 = 0x0200;

/// Byte offsets in `MPI2_IOC_INIT_REQUEST`.
pub mod off {
    /// `WhoInit`.
    pub const WHO_INIT: usize = 0x00;
    /// `MsgFlags`.
    pub const MSG_FLAGS: usize = 0x07;
    /// `MsgVersion`.
    pub const MSG_VERSION: usize = 0x0c;
    /// `HeaderVersion`.
    pub const HEADER_VERSION: usize = 0x0e;
    /// `ConfigurationFlags`.
    pub const CONFIGURATION_FLAGS: usize = 0x14;
    /// `HostPageSize`.
    pub const HOST_PAGE_SIZE: usize = 0x16;
    /// `HostMSIxVectors`.
    pub const HOST_MSIX_VECTORS: usize = 0x17;
    /// `SystemRequestFrameSize`.
    pub const SYSTEM_REQUEST_FRAME_SIZE: usize = 0x1a;
    /// `ReplyDescriptorPostQueueDepth`.
    pub const REPLY_DESCRIPTOR_POST_QUEUE_DEPTH: usize = 0x1c;
    /// `ReplyFreeQueueDepth`.
    pub const REPLY_FREE_QUEUE_DEPTH: usize = 0x1e;
    /// `SenseBufferAddressHigh`.
    pub const SENSE_BUFFER_ADDRESS_HIGH: usize = 0x20;
    /// `SystemReplyAddressHigh`.
    pub const SYSTEM_REPLY_ADDRESS_HIGH: usize = 0x24;
    /// `SystemRequestFrameBaseAddress`.
    pub const SYSTEM_REQUEST_FRAME_BASE_ADDRESS: usize = 0x28;
    /// `ReplyDescriptorPostQueueAddress`.
    pub const REPLY_DESCRIPTOR_POST_QUEUE_ADDRESS: usize = 0x30;
    /// `ReplyFreeQueueAddress`.
    pub const REPLY_FREE_QUEUE_ADDRESS: usize = 0x38;
    /// `TimeStamp`.
    pub const TIME_STAMP: usize = 0x40;
}

/// `MPI2_IOC_INIT_REQUEST`, from a host driver (`WhoInit` is always
/// [`WHOINIT_HOST_DRIVER`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IocInit {
    /// `MsgFlags` ([`IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE`]).
    pub msg_flags: u8,
    /// `MsgVersion`.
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
    /// `SystemRequestFrameBaseAddress`: SMID 0's frame.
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
        b[off::WHO_INIT] = WHOINIT_HOST_DRIVER;
        b[crate::hdr::FUNCTION] = function::IOC_INIT;
        b[off::MSG_FLAGS] = self.msg_flags;
        put16(&mut b, off::MSG_VERSION, self.msg_version);
        put16(&mut b, off::HEADER_VERSION, self.header_version);
        put16(&mut b, off::CONFIGURATION_FLAGS, self.configuration_flags);
        b[off::HOST_PAGE_SIZE] = self.host_page_size;
        b[off::HOST_MSIX_VECTORS] = self.host_msix_vectors;
        put16(
            &mut b,
            off::SYSTEM_REQUEST_FRAME_SIZE,
            self.system_request_frame_size,
        );
        put16(
            &mut b,
            off::REPLY_DESCRIPTOR_POST_QUEUE_DEPTH,
            self.reply_descriptor_post_queue_depth,
        );
        put16(
            &mut b,
            off::REPLY_FREE_QUEUE_DEPTH,
            self.reply_free_queue_depth,
        );
        put32(
            &mut b,
            off::SENSE_BUFFER_ADDRESS_HIGH,
            self.sense_buffer_address_high,
        );
        put32(
            &mut b,
            off::SYSTEM_REPLY_ADDRESS_HIGH,
            self.system_reply_address_high,
        );
        put64(
            &mut b,
            off::SYSTEM_REQUEST_FRAME_BASE_ADDRESS,
            self.system_request_frame_base_address,
        );
        put64(
            &mut b,
            off::REPLY_DESCRIPTOR_POST_QUEUE_ADDRESS,
            self.reply_descriptor_post_queue_address,
        );
        put64(
            &mut b,
            off::REPLY_FREE_QUEUE_ADDRESS,
            self.reply_free_queue_address,
        );
        put64(&mut b, off::TIME_STAMP, self.time_stamp);
        b
    }

    /// Decode a request (for models); fields past the end of `b` read as
    /// zero. `WhoInit` and `Function` are not checked: see
    /// [`Self::parse_host`].
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            msg_flags: get8(b, off::MSG_FLAGS),
            msg_version: get16(b, off::MSG_VERSION),
            header_version: get16(b, off::HEADER_VERSION),
            configuration_flags: get16(b, off::CONFIGURATION_FLAGS),
            host_page_size: get8(b, off::HOST_PAGE_SIZE),
            host_msix_vectors: get8(b, off::HOST_MSIX_VECTORS),
            system_request_frame_size: get16(b, off::SYSTEM_REQUEST_FRAME_SIZE),
            reply_descriptor_post_queue_depth: get16(b, off::REPLY_DESCRIPTOR_POST_QUEUE_DEPTH),
            reply_free_queue_depth: get16(b, off::REPLY_FREE_QUEUE_DEPTH),
            sense_buffer_address_high: get32(b, off::SENSE_BUFFER_ADDRESS_HIGH),
            system_reply_address_high: get32(b, off::SYSTEM_REPLY_ADDRESS_HIGH),
            system_request_frame_base_address: get64(b, off::SYSTEM_REQUEST_FRAME_BASE_ADDRESS),
            reply_descriptor_post_queue_address: get64(b, off::REPLY_DESCRIPTOR_POST_QUEUE_ADDRESS),
            reply_free_queue_address: get64(b, off::REPLY_FREE_QUEUE_ADDRESS),
            time_stamp: get64(b, off::TIME_STAMP),
        }
    }

    /// [`Self::parse`], or `None` unless the bytes are an IOC Init from a
    /// host driver (`WhoInit` [`WHOINIT_HOST_DRIVER`], `Function`
    /// `IOC_INIT`).
    #[must_use]
    pub fn parse_host<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if get8(b, off::WHO_INIT) != WHOINIT_HOST_DRIVER
            || get8(b, crate::hdr::FUNCTION) != function::IOC_INIT
        {
            return None;
        }
        Some(Self::parse(b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn ioc_init_offsets() {
        let i = IocInit {
            msg_version: 0x0205,
            header_version: 0x3e00,
            host_page_size: 12,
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
        assert_eq!(IocInit::parse_host(&b[..]), Some(i));
        assert_eq!(
            IocInit::parse_host(&[0u8; IOC_INIT_REQUEST_BYTES][..]),
            None
        );
        // Short buffers read as zeros.
        assert_eq!(IocInit::parse(&b[..0x10]).time_stamp, 0);
    }

    proptest! {
        /// Every field round-trips, and the bytes are always a host IOC Init.
        #[test]
        fn round_trips(
            flags in any::<u8>(), ver in any::<u16>(), hv in any::<u16>(), cfg in any::<u16>(),
            page in any::<u8>(), msix in any::<u8>(), frame in any::<u16>(), depth in any::<u16>(),
            free in any::<u16>(), sense in any::<u32>(), rh in any::<u32>(),
            req in any::<u64>(), rep in any::<u64>(), fq in any::<u64>(), ts in any::<u64>(),
        ) {
            let i = IocInit {
                msg_flags: flags,
                msg_version: ver,
                header_version: hv,
                configuration_flags: cfg,
                host_page_size: page,
                host_msix_vectors: msix,
                system_request_frame_size: frame,
                reply_descriptor_post_queue_depth: depth,
                reply_free_queue_depth: free,
                sense_buffer_address_high: sense,
                system_reply_address_high: rh,
                system_request_frame_base_address: req,
                reply_descriptor_post_queue_address: rep,
                reply_free_queue_address: fq,
                time_stamp: ts,
            };
            prop_assert_eq!(IocInit::parse_host(&i.to_bytes()[..]), Some(i));
        }
    }
}
