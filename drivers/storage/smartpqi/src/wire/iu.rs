//! Operational IUs: the RAID path and AIO path requests with their
//! scatter/gather lists, task management, event configuration and
//! acknowledgement, vendor general (configuration table update), and the
//! responses the outbound queues carry.
//!
//! An IU longer than one 128-byte inbound element spans the next ones
//! (`inbound_spanning_supported`); the queue writes it element by element
//! through [`Iu::chunk`], so no IU is ever built whole on the stack and
//! the descriptor count is bounded only by the firmware's IU length.

use hw::{ByteSource, Segment};
use scsi::Cdb;

use crate::wire::bmic::LunAddr;
use crate::wire::{
    IU_HEADER_BYTES, IuHeader, PQI_REQUEST_HEADER_LENGTH, PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT,
    PQI_REQUEST_IU_AIO_PATH_IO, PQI_REQUEST_IU_RAID_PATH_IO, PQI_REQUEST_IU_TASK_MANAGEMENT,
    PQI_REQUEST_IU_VENDOR_GENERAL, put16, put32, put64,
};

/// `CISS_SG_LAST`.
pub const CISS_SG_LAST: u32 = 0x4000_0000;
/// `CISS_SG_CHAIN`.
pub const CISS_SG_CHAIN: u32 = 0x8000_0000;
/// `sizeof(struct pqi_sg_descriptor)`.
pub const SG_BYTES: usize = 16;
/// `offsetof(struct pqi_raid_path_request, sg_descriptors)` (the AIO
/// request's is the same).
pub const SG_OFFSET: usize = 64;

/// `PQI_DRIVER_NONBLOCKABLE_REQUEST` (`header.driver_flags`).
pub const PQI_DRIVER_NONBLOCKABLE_REQUEST: u16 = 0x1;
/// `SOP_TASK_ATTRIBUTE_SIMPLE`.
pub const SOP_TASK_ATTRIBUTE_SIMPLE: u8 = 0;
/// `SOP_TASK_MANAGEMENT_LUN_RESET`.
pub const SOP_TASK_MANAGEMENT_LUN_RESET: u8 = 0x8;
/// `SOP_TMF_COMPLETE`.
pub const SOP_TMF_COMPLETE: u8 = 0x0;
/// `SOP_TMF_REJECTED`.
pub const SOP_TMF_REJECTED: u8 = 0x4;
/// `SOP_TMF_FUNCTION_SUCCEEDED`.
pub const SOP_TMF_FUNCTION_SUCCEEDED: u8 = 0x8;
/// `SOP_TMF_INCORRECT_LOGICAL_UNIT`.
pub const SOP_TMF_INCORRECT_LOGICAL_UNIT: u8 = 0x9;

/// `PQI_VENDOR_GENERAL_CONFIG_TABLE_UPDATE`.
pub const PQI_VENDOR_GENERAL_CONFIG_TABLE_UPDATE: u16 = 0;

/// `struct pqi_sg_descriptor`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SgDescriptor {
    /// `address`.
    pub address: u64,
    /// `length`.
    pub length: u32,
    /// `flags`: `CISS_SG_LAST`, `CISS_SG_CHAIN`.
    pub flags: u32,
}

impl SgDescriptor {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; SG_BYTES] {
        let mut b = [0u8; SG_BYTES];
        put64(&mut b, 0, self.address);
        put32(&mut b, 8, self.length);
        put32(&mut b, 12, self.flags);
        b
    }
    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, at: usize) -> Self {
        Self {
            address: b.u64_at(at),
            length: b.u32_at(at + 8),
            flags: b.u32_at(at + 12),
        }
    }
}

/// `pqi_build_sg_list()`'s shape for `count` descriptors when an IU takes
/// at most `max_in_iu` (`max_sg_per_iu`): either all of them in the IU,
/// or the first `max_in_iu - 1`, a chain descriptor, and the rest in the
/// command's chain buffer. Linux chains as soon as `count` reaches
/// `max_in_iu` (the last IU slot is kept for the chain marker), and so
/// does this.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SgList {
    /// Data descriptors.
    pub count: u32,
    /// Descriptors the IU carries (`max_sg_per_iu`, at least 2).
    pub max_in_iu: u32,
}

impl SgList {
    /// The shape of `count` descriptors under a limit of `max_in_iu`
    /// (raised to 2: one data descriptor and the chain).
    #[inline]
    #[must_use]
    pub const fn new(count: u32, max_in_iu: u32) -> Self {
        Self {
            count,
            max_in_iu: if max_in_iu < 2 { 2 } else { max_in_iu },
        }
    }
    /// Does the list continue in the chain buffer (`request->partial`)?
    #[inline]
    #[must_use]
    pub const fn chained(&self) -> bool {
        self.count >= self.max_in_iu
    }
    /// `num_sg_in_iu`: descriptors in the IU, the chain descriptor included.
    #[inline]
    #[must_use]
    pub const fn in_iu(&self) -> u32 {
        if self.chained() {
            self.max_in_iu
        } else {
            self.count
        }
    }
    /// Data descriptors in the IU.
    #[inline]
    #[must_use]
    pub const fn data_in_iu(&self) -> u32 {
        if self.chained() {
            self.max_in_iu - 1
        } else {
            self.count
        }
    }
    /// Descriptors in the chain buffer.
    #[inline]
    #[must_use]
    pub const fn in_chain(&self) -> u32 {
        self.count - self.data_in_iu()
    }
    /// The IU's `k`th descriptor (`k < in_iu()`): data `k`, or the chain
    /// descriptor pointing at `chain`.
    #[inline]
    #[must_use]
    pub fn iu_descriptor(&self, segs: &[Segment], k: u32, chain: u64) -> SgDescriptor {
        if self.chained() && k == self.max_in_iu - 1 {
            return SgDescriptor {
                address: chain,
                length: self.in_chain() * SG_BYTES as u32,
                flags: CISS_SG_CHAIN,
            };
        }
        let s = segs[k as usize];
        SgDescriptor {
            address: s.addr.0,
            length: s.len,
            flags: if !self.chained() && k + 1 == self.count {
                CISS_SG_LAST
            } else {
                0
            },
        }
    }
    /// The chain buffer's `j`th descriptor (`j < in_chain()`).
    #[inline]
    #[must_use]
    pub fn chain_descriptor(&self, segs: &[Segment], j: u32) -> SgDescriptor {
        let s = segs[(self.data_in_iu() + j) as usize];
        SgDescriptor {
            address: s.addr.0,
            length: s.len,
            flags: if j + 1 == self.in_chain() {
                CISS_SG_LAST
            } else {
                0
            },
        }
    }
}

/// An IU the inbound queue copies element by element.
pub trait Iu {
    /// Bytes of the whole IU (`iu_length + 4`).
    fn len(&self) -> usize;
    /// Copy bytes `at..at + out.len()` of the IU into `out` (bytes past
    /// the end are zero).
    fn chunk(&self, at: usize, out: &mut [u8]);
    /// The IU has no bytes (never true of a real IU).
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A fixed IU of at most 64 bytes (management, TMF, acknowledgement,
/// vendor general).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedIu {
    /// The bytes.
    pub bytes: [u8; 64],
    /// How many are the IU.
    pub len: usize,
}

impl Iu for FixedIu {
    fn len(&self) -> usize {
        self.len
    }
    fn chunk(&self, at: usize, out: &mut [u8]) {
        for (i, o) in out.iter_mut().enumerate() {
            *o = if at + i < self.len {
                self.bytes[at + i]
            } else {
                0
            };
        }
    }
}

/// A RAID or AIO path IU: a 64-byte head and its scatter/gather list.
#[derive(Debug, Clone, Copy)]
pub struct PathIu<'a> {
    /// The head (`iu_length` already set).
    pub head: [u8; SG_OFFSET],
    /// The data segments.
    pub segs: &'a [Segment],
    /// The list's shape.
    pub list: SgList,
    /// Where the chain buffer is (unused unless chained).
    pub chain: u64,
}

impl Iu for PathIu<'_> {
    fn len(&self) -> usize {
        SG_OFFSET + self.list.in_iu() as usize * SG_BYTES
    }
    fn chunk(&self, at: usize, out: &mut [u8]) {
        let len = self.len();
        let mut done = 0;
        while done < out.len() {
            let pos = at + done;
            if pos < SG_OFFSET {
                let take = (SG_OFFSET - pos).min(out.len() - done);
                out[done..done + take].copy_from_slice(&self.head[pos..pos + take]);
                done += take;
            } else if pos < len {
                let index = (pos - SG_OFFSET) / SG_BYTES;
                let desc = self
                    .list
                    .iu_descriptor(self.segs, index as u32, self.chain)
                    .encode();
                let from = (pos - SG_OFFSET) % SG_BYTES;
                let take = (SG_BYTES - from).min(out.len() - done);
                out[done..done + take].copy_from_slice(&desc[from..from + take]);
                done += take;
            } else {
                out[done] = 0;
                done += 1;
            }
        }
    }
}

/// SOP data direction (`SOP_*_FLAG`), from the host's point of view on
/// the RAID path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// `SOP_NO_DIRECTION_FLAG`.
    None = 0,
    /// `SOP_WRITE_FLAG`: the host writes the Data-Out buffer (to the device).
    Write = 1,
    /// `SOP_READ_FLAG`: the host receives Data-In.
    Read = 2,
    /// `SOP_BIDIRECTIONAL`.
    Both = 3,
}

impl Direction {
    /// The RAID path's flag for a SCSI direction (`pqi_raid_submit_io()`).
    #[inline]
    #[must_use]
    pub const fn raid(d: scsi::Direction) -> Self {
        match d {
            scsi::Direction::None => Self::None,
            scsi::Direction::In => Self::Read,
            scsi::Direction::Out => Self::Write,
        }
    }
    /// The AIO path's flag (`pqi_aio_submit_io()`): the device's point of
    /// view, so `DMA_TO_DEVICE` is `SOP_READ_FLAG`.
    #[inline]
    #[must_use]
    pub const fn aio(d: scsi::Direction) -> Self {
        match d {
            scsi::Direction::None => Self::None,
            scsi::Direction::In => Self::Write,
            scsi::Direction::Out => Self::Read,
        }
    }
    /// From the two-bit field.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u8) -> Self {
        match b & 3 {
            0 => Self::None,
            1 => Self::Write,
            2 => Self::Read,
            _ => Self::Both,
        }
    }
}

/// `ADJUST_SECS_TIMEOUT_VALUE()`: the firmware's timeout for a physical
/// device's command, three seconds inside the host's from eight seconds up.
#[inline]
#[must_use]
pub const fn adjust_timeout(secs: u32) -> u32 {
    if secs >= 8 { secs - 3 } else { secs }
}

/// `struct pqi_raid_path_request`'s fields (`pqi_raid_submit_io()`,
/// `pqi_build_raid_path_request()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RaidRequest {
    /// `lun_number`: the device's 8-byte CISS address.
    pub lun: LunAddr,
    /// `ml_device_lun_number`: the LUN within a multi-LUN device.
    pub ml_lun: u8,
    /// The CDB (at most 16 bytes: `SOP_ADDITIONAL_CDB_BYTES_0`).
    pub cdb: Cdb,
    /// `data_direction`.
    pub direction: Direction,
    /// `buffer_length`.
    pub buffer_length: u32,
    /// `command_priority`.
    pub high_priority: bool,
    /// `timeout` in seconds (physical devices; 0 = none).
    pub timeout: u32,
    /// `header.driver_flags`.
    pub driver_flags: u16,
}

impl RaidRequest {
    /// The 64-byte head with `request_id` (also the `error_index`), the
    /// response queue and the SG list's shape.
    #[must_use]
    pub fn head(&self, request_id: u16, oq: u16, list: SgList) -> [u8; SG_OFFSET] {
        let mut b = [0u8; SG_OFFSET];
        let iu_len = SG_OFFSET + list.in_iu() as usize * SG_BYTES;
        IuHeader {
            iu_type: PQI_REQUEST_IU_RAID_PATH_IO,
            iu_length: (iu_len - PQI_REQUEST_HEADER_LENGTH) as u16,
            response_queue_id: oq,
            driver_flags: self.driver_flags,
        }
        .write(&mut b);
        put16(&mut b, 8, request_id);
        put32(&mut b, 12, self.buffer_length);
        b[16..24].copy_from_slice(&self.lun.0);
        b[26] = self.direction as u8 | u8::from(list.chained()) << 2;
        put16(&mut b, 27, request_id);
        b[30] = SOP_TASK_ATTRIBUTE_SIMPLE | u8::from(self.high_priority) << 3;
        b[31] = 0; // SOP_ADDITIONAL_CDB_BYTES_0 << 2
        let n = usize::from(self.cdb.len.min(16));
        b[32..32 + n].copy_from_slice(&self.cdb.bytes[..n]);
        b[59] = self.ml_lun;
        put32(&mut b, 60, self.timeout);
        b
    }

    /// Decode a head (for the model): the request and its id, response
    /// queue, `partial` flag and descriptor count.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> (Self, ParsedHead) {
        let h = IuHeader::parse(b);
        let mut lun = [0u8; 8];
        b.read_into(16, &mut lun);
        let cdb: [u8; 16] = b.array_at(32);
        let r = Self {
            lun: LunAddr(lun),
            ml_lun: b.u8_at(59),
            cdb: Cdb {
                bytes: cdb,
                len: 16,
            },
            direction: Direction::from_bits(b.u8_at(26)),
            buffer_length: b.u32_at(12),
            high_priority: (b.u8_at(30) >> 3) & 0xf != 0,
            timeout: b.u32_at(60),
            driver_flags: h.driver_flags,
        };
        (
            r,
            ParsedHead {
                request_id: b.u16_at(8),
                error_index: b.u16_at(27),
                response_queue: h.response_queue_id,
                partial: b.u8_at(26) & 4 != 0,
                descriptors: (h.total().saturating_sub(SG_OFFSET) / SG_BYTES) as u32,
            },
        )
    }
}

/// What a model needs from a RAID or AIO head besides the request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParsedHead {
    /// `request_id`.
    pub request_id: u16,
    /// `error_index`.
    pub error_index: u16,
    /// `header.response_queue_id`.
    pub response_queue: u16,
    /// `partial`: the list continues in a chain buffer.
    pub partial: bool,
    /// Descriptors in the IU.
    pub descriptors: u32,
}

/// `pqi_encryption_info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encryption {
    /// `data_encryption_key_index`.
    pub key_index: u16,
    /// `encrypt_tweak_lower`.
    pub tweak_lower: u32,
    /// `encrypt_tweak_upper`.
    pub tweak_upper: u32,
}

/// `struct pqi_aio_path_request`'s fields (`pqi_aio_submit_io()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AioRequest {
    /// `nexus_id`: the drive's AIO handle.
    pub handle: u32,
    /// `lun_number` (`scmd->device->lun << 8` on a multi-LUN device, else 0).
    pub lun: u64,
    /// The CDB (`cdb_length` its length, at most 16).
    pub cdb: Cdb,
    /// `data_direction` (the AIO convention, [`Direction::aio`]).
    pub direction: Direction,
    /// `buffer_length`.
    pub buffer_length: u32,
    /// `command_priority`.
    pub high_priority: bool,
    /// Encryption, for a RAID bypass of an encrypted volume.
    pub encryption: Option<Encryption>,
}

impl AioRequest {
    /// The 64-byte head.
    #[must_use]
    pub fn head(&self, request_id: u16, oq: u16, list: SgList) -> [u8; SG_OFFSET] {
        let mut b = [0u8; SG_OFFSET];
        let iu_len = SG_OFFSET + list.in_iu() as usize * SG_BYTES;
        IuHeader {
            iu_type: PQI_REQUEST_IU_AIO_PATH_IO,
            iu_length: (iu_len - PQI_REQUEST_HEADER_LENGTH) as u16,
            response_queue_id: oq,
            driver_flags: 0,
        }
        .write(&mut b);
        put16(&mut b, 8, request_id);
        put32(&mut b, 12, self.handle);
        put32(&mut b, 16, self.buffer_length);
        b[20] = self.direction as u8
            | u8::from(list.chained()) << 2
            | u8::from(self.encryption.is_some()) << 5;
        b[21] = SOP_TASK_ATTRIBUTE_SIMPLE | u8::from(self.high_priority) << 3;
        if let Some(e) = self.encryption {
            put16(&mut b, 22, e.key_index);
            put32(&mut b, 24, e.tweak_lower);
            put32(&mut b, 28, e.tweak_upper);
        }
        let n = usize::from(self.cdb.len.min(16));
        b[32..32 + n].copy_from_slice(&self.cdb.bytes[..n]);
        put16(&mut b, 48, request_id);
        b[50] = list.in_iu() as u8;
        b[51] = n as u8;
        put64(&mut b, 52, self.lun);
        b
    }

    /// Decode a head (for the model).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> (Self, ParsedHead) {
        let h = IuHeader::parse(b);
        let len = b.u8_at(51).min(16);
        let cdb: [u8; 16] = b.array_at(32);
        let enc = b.u8_at(20) & 0x20 != 0;
        let r = Self {
            handle: b.u32_at(12),
            lun: b.u64_at(52),
            cdb: Cdb::from_bytes(&cdb[..usize::from(len)]),
            direction: Direction::from_bits(b.u8_at(20)),
            buffer_length: b.u32_at(16),
            high_priority: (b.u8_at(21) >> 3) & 0xf != 0,
            encryption: enc.then(|| Encryption {
                key_index: b.u16_at(22),
                tweak_lower: b.u32_at(24),
                tweak_upper: b.u32_at(28),
            }),
        };
        (
            r,
            ParsedHead {
                request_id: b.u16_at(8),
                error_index: b.u16_at(48),
                response_queue: h.response_queue_id,
                partial: b.u8_at(20) & 4 != 0,
                descriptors: u32::from(b.u8_at(50)),
            },
        )
    }
}

/// `struct pqi_task_management_request` (`pqi_lun_reset()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TmfRequest {
    /// `lun_number`.
    pub lun: LunAddr,
    /// `ml_device_lun_number` (multi-LUN physical devices).
    pub ml_lun: u8,
    /// `timeout` in seconds (`tmf_iu_timeout_supported`), else 0.
    pub timeout: u16,
    /// `task_management_function`.
    pub function: u8,
}

impl TmfRequest {
    /// The 32-byte IU.
    #[must_use]
    pub fn encode(&self, request_id: u16, oq: u16) -> FixedIu {
        let mut b = [0u8; 64];
        IuHeader {
            iu_type: PQI_REQUEST_IU_TASK_MANAGEMENT,
            iu_length: (32 - PQI_REQUEST_HEADER_LENGTH) as u16,
            response_queue_id: oq,
            driver_flags: 0,
        }
        .write(&mut b);
        put16(&mut b, 8, request_id);
        b[13] = self.ml_lun;
        put16(&mut b, 14, self.timeout);
        b[16..24].copy_from_slice(&self.lun.0);
        b[30] = self.function;
        FixedIu { bytes: b, len: 32 }
    }
    /// Decode (for the model): the request and its id.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> (Self, u16) {
        let mut lun = [0u8; 8];
        b.read_into(16, &mut lun);
        (
            Self {
                lun: LunAddr(lun),
                ml_lun: b.u8_at(13),
                timeout: b.u16_at(14),
                function: b.u8_at(30),
            },
            b.u16_at(8),
        )
    }
}

/// `struct pqi_task_management_response`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TmfResponse {
    /// `response_code`.
    pub code: u8,
}

/// What a TMF response means (`pqi_interpret_task_management_response()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TmfResult {
    /// `SOP_TMF_COMPLETE`, `SOP_TMF_FUNCTION_SUCCEEDED`.
    Done,
    /// `SOP_TMF_REJECTED` (`-EAGAIN`).
    Rejected,
    /// `SOP_TMF_INCORRECT_LOGICAL_UNIT` (`-ENODEV`).
    NoLun,
    /// Anything else (`-EIO`).
    Failed(u8),
}

impl TmfResponse {
    /// The decision.
    #[must_use]
    pub const fn result(&self) -> TmfResult {
        match self.code {
            SOP_TMF_COMPLETE | SOP_TMF_FUNCTION_SUCCEEDED => TmfResult::Done,
            SOP_TMF_REJECTED => TmfResult::Rejected,
            SOP_TMF_INCORRECT_LOGICAL_UNIT => TmfResult::NoLun,
            c => TmfResult::Failed(c),
        }
    }
}

/// `PQI_REPORT_EVENT_CONFIG_BUFFER_LENGTH`: a `struct pqi_event_config`
/// with `PQI_MAX_EVENT_DESCRIPTORS` descriptors.
pub const EVENT_CONFIG_BYTES: usize = 4 + 255 * 4;

/// A REPORT or SET VENDOR EVENT CONFIG IU (`pqi_configure_events()`):
/// one descriptor pointing at the event configuration buffer.
#[must_use]
pub fn event_config_iu(iu_type: u8, request_id: u16, oq: u16, buffer: Segment) -> FixedIu {
    let mut b = [0u8; 64];
    IuHeader {
        iu_type,
        // offsetof(.., data.report_event_configuration.sg_descriptors[1]) - 4
        iu_length: (32 - PQI_REQUEST_HEADER_LENGTH) as u16,
        response_queue_id: oq,
        driver_flags: 0,
    }
    .write(&mut b);
    put16(&mut b, 8, request_id);
    put32(&mut b, 12, buffer.len);
    let d = SgDescriptor {
        address: buffer.addr.0,
        length: buffer.len,
        flags: CISS_SG_LAST,
    };
    b[16..32].copy_from_slice(&d.encode());
    FixedIu { bytes: b, len: 32 }
}

/// `PQI_EVENT_TYPE_*` Linux handles (`pqi_supported_event_types[]`), in
/// its order: an event's index is its position here.
pub const SUPPORTED_EVENTS: [u8; 7] = [
    PQI_EVENT_TYPE_HOTPLUG,
    PQI_EVENT_TYPE_HARDWARE,
    PQI_EVENT_TYPE_PHYSICAL_DEVICE,
    PQI_EVENT_TYPE_LOGICAL_DEVICE,
    PQI_EVENT_TYPE_OFA,
    PQI_EVENT_TYPE_AIO_STATE_CHANGE,
    PQI_EVENT_TYPE_AIO_CONFIG_CHANGE,
];
/// `PQI_EVENT_TYPE_HOTPLUG`.
pub const PQI_EVENT_TYPE_HOTPLUG: u8 = 0x1;
/// `PQI_EVENT_TYPE_HARDWARE`.
pub const PQI_EVENT_TYPE_HARDWARE: u8 = 0x2;
/// `PQI_EVENT_TYPE_PHYSICAL_DEVICE`.
pub const PQI_EVENT_TYPE_PHYSICAL_DEVICE: u8 = 0x4;
/// `PQI_EVENT_TYPE_LOGICAL_DEVICE`.
pub const PQI_EVENT_TYPE_LOGICAL_DEVICE: u8 = 0x5;
/// `PQI_EVENT_TYPE_OFA`.
pub const PQI_EVENT_TYPE_OFA: u8 = 0xfb;
/// `PQI_EVENT_TYPE_AIO_STATE_CHANGE`.
pub const PQI_EVENT_TYPE_AIO_STATE_CHANGE: u8 = 0xfd;
/// `PQI_EVENT_TYPE_AIO_CONFIG_CHANGE`.
pub const PQI_EVENT_TYPE_AIO_CONFIG_CHANGE: u8 = 0xfe;

/// `pqi_event_type_to_event_index()`.
#[inline]
#[must_use]
pub const fn event_index(event_type: u8) -> Option<usize> {
    let mut i = 0;
    while i < 7 {
        if SUPPORTED_EVENTS[i] == event_type {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// Route the event configuration in `buf` (as REPORT returned it) for
/// SET: every supported event to `oq`, every other to queue 0
/// (`pqi_configure_events()`'s loop). Returns the descriptors routed to
/// `oq`. A buffer shorter than its descriptor count is treated as holding
/// only the descriptors that fit.
pub fn route_events(buf: &mut [u8], oq: u16, enable: bool) -> u32 {
    if buf.len() < 4 {
        return 0;
    }
    let n = usize::from(buf[2]).min((buf.len() - 4) / 4);
    let mut routed = 0;
    for i in 0..n {
        let d = 4 + i * 4;
        let to = if enable && event_index(buf[d]).is_some() {
            routed += 1;
            oq
        } else {
            0
        };
        put16(buf, d + 2, to);
    }
    routed
}

/// `struct pqi_event_response`: what `pqi_process_event_intr()` reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventResponse {
    /// `event_type`.
    pub event_type: u8,
    /// `request_acknowledge`.
    pub ack: bool,
    /// `event_id`.
    pub event_id: u16,
    /// `additional_event_id`.
    pub additional: u32,
    /// The first dword of `data` (OFA `bytes_requested` / cancel `reason`).
    pub data: u32,
}

impl EventResponse {
    /// Decode a 32-byte event queue element.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            event_type: b.u8_at(8),
            ack: b.u8_at(9) & 0x80 != 0,
            event_id: b.u16_at(10),
            additional: b.u32_at(12),
            data: b.u32_at(16),
        }
    }
    /// Encode (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; 32] {
        let mut b = [0u8; 32];
        IuHeader {
            iu_type: crate::wire::PQI_RESPONSE_IU_VENDOR_EVENT,
            iu_length: 28,
            response_queue_id: 0,
            driver_flags: 0,
        }
        .write(&mut b);
        b[8] = self.event_type;
        b[9] = if self.ack { 0x80 } else { 0 };
        put16(&mut b, 10, self.event_id);
        put32(&mut b, 12, self.additional);
        put32(&mut b, 16, self.data);
        b
    }
    /// `pqi_acknowledge_event()`'s IU.
    #[must_use]
    pub fn ack_iu(&self, oq: u16) -> FixedIu {
        let mut b = [0u8; 64];
        IuHeader {
            iu_type: PQI_REQUEST_IU_ACKNOWLEDGE_VENDOR_EVENT,
            iu_length: (16 - PQI_REQUEST_HEADER_LENGTH) as u16,
            response_queue_id: oq,
            driver_flags: 0,
        }
        .write(&mut b);
        b[8] = self.event_type;
        put16(&mut b, 10, self.event_id);
        put32(&mut b, 12, self.additional);
        FixedIu { bytes: b, len: 16 }
    }
}

/// `pqi_config_table_update()`'s VENDOR GENERAL IU.
#[must_use]
pub fn config_table_update_iu(request_id: u16, oq: u16, first: u16, last: u16) -> FixedIu {
    let mut b = [0u8; 64];
    IuHeader {
        iu_type: PQI_REQUEST_IU_VENDOR_GENERAL,
        iu_length: (64 - PQI_REQUEST_HEADER_LENGTH) as u16,
        response_queue_id: oq,
        driver_flags: 0,
    }
    .write(&mut b);
    put16(&mut b, 8, request_id);
    put16(&mut b, 10, PQI_VENDOR_GENERAL_CONFIG_TABLE_UPDATE);
    put16(&mut b, 12, first);
    put16(&mut b, 14, last);
    FixedIu { bytes: b, len: 64 }
}

/// A 16-byte outbound element: the common response shape
/// (`struct pqi_io_response`, `pqi_task_management_response`,
/// `pqi_vendor_general_response`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// `header.iu_type`.
    pub iu_type: u8,
    /// `request_id`.
    pub request_id: u16,
    /// `error_index` (I/O), `nexus_id` (TMF), `function_code` (vendor).
    pub word10: u16,
    /// Bytes 12..16: a vendor response's `status` in the low half, a TMF
    /// response's `response_code` in the top byte.
    pub tail: u32,
}

impl Response {
    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            iu_type: b.u8_at(0),
            request_id: b.u16_at(8),
            word10: b.u16_at(10),
            tail: b.u32_at(12),
        }
    }
    /// Encode (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        IuHeader {
            iu_type: self.iu_type,
            iu_length: (16 - PQI_REQUEST_HEADER_LENGTH) as u16,
            response_queue_id: 0,
            driver_flags: 0,
        }
        .write(&mut b);
        put16(&mut b, 8, self.request_id);
        put16(&mut b, 10, self.word10);
        put32(&mut b, 12, self.tail);
        b
    }
    /// A TMF response's code.
    #[must_use]
    pub const fn tmf(&self) -> TmfResponse {
        TmfResponse {
            code: (self.tail >> 24) as u8,
        }
    }
    /// A vendor general response's status.
    #[must_use]
    pub const fn vendor_status(&self) -> u16 {
        self.tail as u16
    }
}

const _: () = assert!(IU_HEADER_BYTES == 8);

#[cfg(test)]
#[allow(clippy::many_single_char_names)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn segs(n: usize) -> Vec<Segment> {
        (0..n)
            .map(|i| Segment::new(BusAddr(0x1000 * (i as u64 + 1)), 512 + i as u32))
            .collect()
    }

    /// Linux's `pqi_build_sg_list()` transcribed loop for loop.
    fn linux(
        segs: &[Segment],
        max: u32,
        chain: u64,
    ) -> (Vec<SgDescriptor>, Vec<SgDescriptor>, u32, bool) {
        let mut iu = Vec::new();
        let mut ch = Vec::new();
        let mut chained = false;
        let mut num = 0u32;
        let max = max - 1;
        let mut i = 0;
        let count = segs.len() as u32;
        loop {
            let d = SgDescriptor {
                address: segs[i as usize].addr.0,
                length: segs[i as usize].len,
                flags: 0,
            };
            if chained {
                ch.push(d);
            } else {
                iu.push(d);
            }
            if !chained {
                num += 1;
            }
            i += 1;
            if i == count {
                break;
            }
            if i == max {
                iu.push(SgDescriptor {
                    address: chain,
                    length: (count - num) * 16,
                    flags: CISS_SG_CHAIN,
                });
                chained = true;
                num += 1;
            }
        }
        let last = if chained {
            ch.last_mut()
        } else {
            iu.last_mut()
        };
        last.unwrap().flags = CISS_SG_LAST;
        (iu, ch, num, chained)
    }

    proptest! {
        #[test]
        fn sg_list_is_linuxs(n in 1usize..40, max in 2u32..12) {
            let s = segs(n);
            let l = SgList::new(n as u32, max);
            let (iu, ch, num, chained) = linux(&s, max, 0xc000);
            prop_assert_eq!(l.chained(), chained);
            prop_assert_eq!(l.in_iu(), num);
            let mine: Vec<_> = (0..l.in_iu()).map(|k| l.iu_descriptor(&s, k, 0xc000)).collect();
            let mine_ch: Vec<_> = (0..l.in_chain()).map(|j| l.chain_descriptor(&s, j)).collect();
            prop_assert_eq!(mine, iu);
            prop_assert_eq!(mine_ch, ch);
        }

        /// Chunked output of a path IU is the same at any chunk size.
        #[test]
        fn chunks_compose(n in 0usize..20, step in 1usize..130) {
            let s = segs(n);
            let req = RaidRequest {
                lun: LunAddr([0, 0, 0, 0x40, 0, 0, 0, 0]),
                ml_lun: 0,
                cdb: scsi::Command::read10(5, 1, false, 512).cdb,
                direction: Direction::Read,
                buffer_length: 512,
                high_priority: false,
                timeout: 0,
                driver_flags: 0,
            };
            let list = SgList::new(n as u32, 8);
            let iu = PathIu { head: req.head(7, 2, list), segs: &s, list, chain: 0x9000 };
            let mut whole = std::vec![0u8; iu.len()];
            iu.chunk(0, &mut whole);
            let mut pieces = std::vec![0u8; iu.len()];
            let mut at = 0;
            while at < iu.len() {
                let n = step.min(iu.len() - at);
                iu.chunk(at, &mut pieces[at..at + n]);
                at += n;
            }
            prop_assert_eq!(&whole, &pieces);
            let (back, h) = RaidRequest::parse(&whole[..]);
            prop_assert_eq!(back.lun, req.lun);
            prop_assert_eq!(h.request_id, 7);
            prop_assert_eq!(h.error_index, 7);
            prop_assert_eq!(h.descriptors, list.in_iu());
            prop_assert_eq!(h.partial, list.chained());
        }

        #[test]
        fn aio_head_round_trips(handle: u32, lun: u64, len: u32, id: u16, prio: bool, n in 0u32..10) {
            let cdb = scsi::Command::write16(9, 3, false, 512).cdb;
            let r = AioRequest { handle, lun, cdb, direction: Direction::aio(scsi::Direction::Out), buffer_length: len, high_priority: prio, encryption: None };
            let list = SgList::new(n, 4);
            let b = r.head(id, 3, list);
            let (back, h) = AioRequest::parse(&b[..]);
            prop_assert_eq!(back, r);
            prop_assert_eq!(h.request_id, id);
            prop_assert_eq!(h.descriptors, list.in_iu());
            prop_assert_eq!(back.direction, Direction::Read);
        }

        #[test]
        fn route_events_routes_only_supported(types in proptest::collection::vec(any::<u8>(), 0..20), en: bool) {
            let mut buf = std::vec![0u8; EVENT_CONFIG_BYTES];
            buf[2] = types.len() as u8;
            for (i, t) in types.iter().enumerate() { buf[4 + i * 4] = *t; buf[6 + i * 4] = 0xaa; }
            let r = route_events(&mut buf, 1, en);
            let want = if en { types.iter().filter(|t| event_index(**t).is_some()).count() } else { 0 };
            prop_assert_eq!(r as usize, want);
            for (i, t) in types.iter().enumerate() {
                let oq = u16::from_le_bytes([buf[6 + i * 4], buf[7 + i * 4]]);
                prop_assert_eq!(oq, u16::from(en && event_index(*t).is_some()));
            }
        }
    }

    #[test]
    fn layouts_match_pqi_verify_structures() {
        let t = TmfRequest {
            lun: LunAddr([1, 2, 3, 4, 5, 6, 7, 8]),
            ml_lun: 2,
            timeout: 30,
            function: SOP_TASK_MANAGEMENT_LUN_RESET,
        };
        let b = t.encode(9, 2);
        assert_eq!(b.len, 32);
        assert_eq!(b.bytes[0], 0x13);
        assert_eq!(b.bytes[30], 8);
        assert_eq!(TmfRequest::parse(&b.bytes[..]), (t, 9));
        let e = EventResponse {
            event_type: PQI_EVENT_TYPE_LOGICAL_DEVICE,
            ack: true,
            event_id: 3,
            additional: 7,
            data: 0,
        };
        assert_eq!(EventResponse::parse(&e.encode()[..]), e);
        let a = e.ack_iu(2);
        assert_eq!(a.len, 16);
        assert_eq!(a.bytes[0], 0xf6);
        let r = Response {
            iu_type: crate::wire::PQI_RESPONSE_IU_TASK_MANAGEMENT,
            request_id: 4,
            word10: 0,
            tail: u32::from(SOP_TMF_FUNCTION_SUCCEEDED) << 24,
        };
        assert_eq!(Response::parse(&r.encode()[..]), r);
        assert_eq!(r.tmf().result(), TmfResult::Done);
        assert_eq!(event_index(PQI_EVENT_TYPE_AIO_CONFIG_CHANGE), Some(6));
        assert_eq!(event_index(0x3), None);
        assert_eq!(adjust_timeout(30), 27);
        assert_eq!(adjust_timeout(7), 7);
    }
}
