//! UTP Protocol Information Units (UFS 3.1/4.0 §10.5; Linux
//! `include/uapi/scsi/scsi_bsg_ufs.h`, `include/ufs/ufs.h`).
//!
//! Every UPIU starts with the same 12-byte header; multi-byte UPIU fields
//! are **big-endian** (unlike the UFSHCI descriptors around them, which are
//! little-endian). Builders return the bytes the controller fetches from
//! the command descriptor; parsers read through [`ByteSource`] so they run
//! over a `DmaBuffer` the device wrote and over a `&[u8]` alike.

use hw::ByteSource;

/// Bytes in a UPIU header (`sizeof(struct utp_upiu_header)`).
pub const HEADER_SIZE: usize = 12;
/// Bytes in a request UPIU without data segment
/// (`GENERAL_UPIU_REQUEST_SIZE`, `sizeof(struct utp_upiu_req)`). A query
/// response's data segment starts here.
pub const GENERAL_UPIU_REQUEST_SIZE: usize = 32;
/// Bytes of a RESPONSE UPIU Linux zeroes before issue and parses after
/// (`sizeof(struct utp_upiu_rsp)`: header + `struct utp_cmd_rsp`).
pub const RESPONSE_UPIU_SIZE: usize = HEADER_SIZE + 40;
/// `UFS_CDB_SIZE`.
pub const CDB_SIZE: usize = 16;
/// `UFS_SENSE_SIZE`.
pub const SENSE_SIZE: usize = 18;
/// Offset of the sense data length in a RESPONSE UPIU.
pub const SENSE_LEN_OFFSET: usize = 32;
/// Offset of the sense data in a RESPONSE UPIU.
pub const SENSE_OFFSET: usize = 34;

/// Transaction codes (`enum upiu_request_transaction`,
/// `enum upiu_response_transaction`).
pub mod trans {
    /// `UPIU_TRANSACTION_NOP_OUT`.
    pub const NOP_OUT: u8 = 0x00;
    /// `UPIU_TRANSACTION_COMMAND`.
    pub const COMMAND: u8 = 0x01;
    /// `UPIU_TRANSACTION_DATA_OUT`.
    pub const DATA_OUT: u8 = 0x02;
    /// `UPIU_TRANSACTION_TASK_REQ`.
    pub const TASK_REQ: u8 = 0x04;
    /// `UPIU_TRANSACTION_QUERY_REQ`.
    pub const QUERY_REQ: u8 = 0x16;
    /// `UPIU_TRANSACTION_NOP_IN`.
    pub const NOP_IN: u8 = 0x20;
    /// `UPIU_TRANSACTION_RESPONSE`.
    pub const RESPONSE: u8 = 0x21;
    /// `UPIU_TRANSACTION_DATA_IN`.
    pub const DATA_IN: u8 = 0x22;
    /// `UPIU_TRANSACTION_TASK_RSP`.
    pub const TASK_RSP: u8 = 0x24;
    /// `UPIU_TRANSACTION_READY_XFER`.
    pub const READY_XFER: u8 = 0x31;
    /// `UPIU_TRANSACTION_QUERY_RSP`.
    pub const QUERY_RSP: u8 = 0x36;
    /// `UPIU_TRANSACTION_REJECT_UPIU`.
    pub const REJECT_UPIU: u8 = 0x3F;
}

/// Command UPIU flags (`UPIU_CMD_FLAGS_*`) and response flags
/// (`UPIU_RSP_FLAG_*`).
pub mod flags {
    /// `UPIU_CMD_FLAGS_NONE`.
    pub const NONE: u8 = 0x00;
    /// `UPIU_CMD_FLAGS_CP`: command priority (Linux sets it for
    /// `IOPRIO_CLASS_RT`).
    pub const CP: u8 = 0x04;
    /// `UPIU_CMD_FLAGS_WRITE`.
    pub const WRITE: u8 = 0x20;
    /// `UPIU_CMD_FLAGS_READ`.
    pub const READ: u8 = 0x40;
    /// `UPIU_RSP_FLAG_UNDERFLOW`.
    pub const UNDERFLOW: u8 = 0x20;
    /// `UPIU_RSP_FLAG_OVERFLOW`.
    pub const OVERFLOW: u8 = 0x40;
}

/// Command set types (`UPIU_COMMAND_SET_TYPE_*`).
pub mod command_set {
    /// `UPIU_COMMAND_SET_TYPE_SCSI`.
    pub const SCSI: u8 = 0x0;
    /// `UPIU_COMMAND_SET_TYPE_UFS`.
    pub const UFS: u8 = 0x1;
    /// `UPIU_COMMAND_SET_TYPE_QUERY`.
    pub const QUERY: u8 = 0x2;
}

/// Task management functions (`UFS_ABORT_TASK` ...).
pub mod tm_function {
    /// `UFS_ABORT_TASK`.
    pub const ABORT_TASK: u8 = 0x01;
    /// `UFS_ABORT_TASK_SET`.
    pub const ABORT_TASK_SET: u8 = 0x02;
    /// `UFS_CLEAR_TASK_SET`.
    pub const CLEAR_TASK_SET: u8 = 0x04;
    /// `UFS_LOGICAL_RESET`.
    pub const LOGICAL_RESET: u8 = 0x08;
    /// `UFS_QUERY_TASK`.
    pub const QUERY_TASK: u8 = 0x80;
    /// `UFS_QUERY_TASK_SET`.
    pub const QUERY_TASK_SET: u8 = 0x81;
}

/// Task management service responses (`UPIU_TASK_MANAGEMENT_FUNC_*`).
pub mod tm_response {
    /// `UPIU_TASK_MANAGEMENT_FUNC_COMPL`.
    pub const COMPL: u8 = 0x00;
    /// `UPIU_TASK_MANAGEMENT_FUNC_NOT_SUPPORTED`.
    pub const NOT_SUPPORTED: u8 = 0x04;
    /// `UPIU_TASK_MANAGEMENT_FUNC_FAILED`.
    pub const FAILED: u8 = 0x05;
    /// `UPIU_TASK_MANAGEMENT_FUNC_SUCCEEDED`.
    pub const SUCCEEDED: u8 = 0x08;
    /// `UPIU_INCORRECT_LOGICAL_UNIT_NO`.
    pub const INCORRECT_LOGICAL_UNIT_NO: u8 = 0x09;
}

/// Well-known logical units in the UPIU LUN field.
pub mod wlun {
    /// `UFS_UPIU_REPORT_LUNS_WLUN`.
    pub const REPORT_LUNS: u8 = 0x81;
    /// `UFS_UPIU_UFS_DEVICE_WLUN`.
    pub const UFS_DEVICE: u8 = 0xD0;
    /// `UFS_UPIU_BOOT_WLUN`.
    pub const BOOT: u8 = 0xB0;
    /// `UFS_UPIU_RPMB_WLUN`.
    pub const RPMB: u8 = 0xC4;
    /// `UFS_UPIU_WLUN_ID`: the bit that marks a well-known LUN.
    pub const WLUN_ID: u8 = 1 << 7;
    /// `UFS_UPIU_MAX_UNIT_NUM_ID`.
    pub const MAX_UNIT_NUM_ID: u8 = 0x7F;

    /// `ufshcd_upiu_wlun_to_scsi_wlun()`: the SCSI W-LUN (0xc1xx) for a
    /// UPIU W-LUN id.
    #[inline]
    #[must_use]
    pub const fn to_scsi_wlun(upiu: u8) -> u16 {
        (upiu & !WLUN_ID) as u16 | 0xc100
    }
}

/// The 12-byte header every UPIU starts with (`struct utp_upiu_header`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Header {
    /// Transaction code ([`trans`]).
    pub transaction_code: u8,
    /// Flags ([`flags`]).
    pub flags: u8,
    /// Logical unit number.
    pub lun: u8,
    /// Task tag.
    pub task_tag: u8,
    /// Initiator id (4 bits).
    pub iid: u8,
    /// Command set type (4 bits, [`command_set`]).
    pub command_set_type: u8,
    /// Task management function or query function, depending on the
    /// transaction.
    pub function: u8,
    /// Response (0 success; a query result code in a QUERY RESPONSE).
    pub response: u8,
    /// SCSI status in a RESPONSE UPIU.
    pub status: u8,
    /// EHS length, in 32-byte units.
    pub ehs_length: u8,
    /// Device information (bit 0: exception event pending).
    pub device_information: u8,
    /// Data segment length, bytes.
    pub data_segment_length: u16,
}

impl Header {
    /// Encode (`struct utp_upiu_header` in wire order).
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; HEADER_SIZE] {
        let dsl = self.data_segment_length.to_be_bytes();
        [
            self.transaction_code,
            self.flags,
            self.lun,
            self.task_tag,
            ((self.iid & 0xf) << 4) | (self.command_set_type & 0xf),
            self.function,
            self.response,
            self.status,
            self.ehs_length,
            self.device_information,
            dsl[0],
            dsl[1],
        ]
    }

    /// Decode from `src` at `off`.
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        let b: [u8; HEADER_SIZE] = src.array_at(off);
        Self::decode(&b)
    }

    /// Decode 12 bytes.
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; HEADER_SIZE]) -> Self {
        Self {
            transaction_code: b[0],
            flags: b[1],
            lun: b[2],
            task_tag: b[3],
            iid: b[4] >> 4,
            command_set_type: b[4] & 0xf,
            function: b[5],
            response: b[6],
            status: b[7],
            ehs_length: b[8],
            device_information: b[9],
            data_segment_length: u16::from_be_bytes([b[10], b[11]]),
        }
    }

    /// Did the device raise an exception event (`ufshcd_is_exception_event()`)?
    #[inline]
    #[must_use]
    pub const fn exception_event(&self) -> bool {
        self.device_information & 1 != 0
    }
}

/// A request UPIU as the controller fetches it: the 32-byte general part
/// (`struct utp_upiu_req`).
pub type RequestUpiu = [u8; GENERAL_UPIU_REQUEST_SIZE];

/// The COMMAND UPIU for a SCSI command
/// (`ufshcd_prepare_utp_scsi_cmd_upiu()`): header, expected data transfer
/// length (big-endian), CDB (truncated to 16 bytes, zero padded).
#[inline]
#[must_use]
pub fn command(lun: u8, task_tag: u8, flags: u8, exp_len: u32, cdb: &[u8]) -> RequestUpiu {
    let h = Header {
        transaction_code: trans::COMMAND,
        flags,
        lun,
        task_tag,
        command_set_type: command_set::SCSI,
        ..Header::default()
    };
    let mut b = [0u8; GENERAL_UPIU_REQUEST_SIZE];
    b[..HEADER_SIZE].copy_from_slice(&h.encode());
    b[12..16].copy_from_slice(&exp_len.to_be_bytes());
    let n = cdb.len().min(CDB_SIZE);
    b[16..16 + n].copy_from_slice(&cdb[..n]);
    b
}

/// The NOP OUT UPIU (`ufshcd_prepare_utp_nop_upiu()`): a header with only
/// the transaction code and the tag.
#[inline]
#[must_use]
pub const fn nop_out(task_tag: u8) -> RequestUpiu {
    let mut b = [0u8; GENERAL_UPIU_REQUEST_SIZE];
    b[0] = trans::NOP_OUT;
    b[3] = task_tag;
    b
}

/// Expected data transfer length of a COMMAND UPIU.
#[inline]
#[must_use]
pub fn command_exp_len<B: ByteSource + ?Sized>(src: &B, off: usize) -> u32 {
    u32::from_be_bytes(src.array_at(off + 12))
}

/// The CDB of a COMMAND UPIU.
#[inline]
#[must_use]
pub fn command_cdb<B: ByteSource + ?Sized>(src: &B, off: usize) -> [u8; CDB_SIZE] {
    src.array_at(off + 16)
}

/// The transaction-specific fields of a QUERY REQUEST / RESPONSE UPIU
/// (`struct utp_upiu_query`, bytes 12..32).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Query {
    /// Query opcode (`enum query_opcode`, [`super::desc::query_opcode`]).
    pub opcode: u8,
    /// Descriptor, attribute or flag id.
    pub idn: u8,
    /// Index.
    pub index: u8,
    /// Selector.
    pub selector: u8,
    /// Descriptor length (read or write).
    pub length: u16,
    /// Attribute value / flag value.
    pub value: u32,
}

impl Query {
    /// The 20 bytes after the header (`QUERY_OSF_SIZE`).
    #[inline]
    #[must_use]
    pub const fn encode_fields(&self) -> [u8; 20] {
        let l = self.length.to_be_bytes();
        let v = self.value.to_be_bytes();
        [
            self.opcode,
            self.idn,
            self.index,
            self.selector,
            0,
            0,
            l[0],
            l[1],
            v[0],
            v[1],
            v[2],
            v[3],
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ]
    }

    /// Read the fields of a QUERY UPIU starting at `off` (the UPIU, not
    /// the fields).
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        let b: [u8; 12] = src.array_at(off + HEADER_SIZE);
        Self {
            opcode: b[0],
            idn: b[1],
            index: b[2],
            selector: b[3],
            length: u16::from_be_bytes([b[6], b[7]]),
            value: u32::from_be_bytes([b[8], b[9], b[10], b[11]]),
        }
    }
}

/// UFS 4.0 64-bit attribute request. The value starts at OSF3,
/// UPIU byte 16, and overlaps the usual descriptor length and
/// 32-bit attribute fields. See Linux `ufshcd_query_attr_qword`.
#[must_use]
pub fn query_qword(task_tag: u8, query: &Query, value: u64) -> RequestUpiu {
    let mut request = query_request(
        task_tag,
        super::desc::query_function::for_opcode(query.opcode),
        query,
    );
    request[16..24].copy_from_slice(&value.to_be_bytes());
    request
}

/// Decode a quad-word attribute value from a complete QUERY UPIU.
#[must_use]
pub fn qword_value(upiu: &RequestUpiu) -> u64 {
    let mut b = [0; 8];
    b.copy_from_slice(&upiu[16..24]);
    u64::from_be_bytes(b)
}

/// The QUERY REQUEST UPIU (`ufshcd_prepare_utp_query_req_upiu()`). The
/// data segment length is the descriptor length for a WRITE DESCRIPTOR
/// and zero otherwise; the descriptor itself follows the 32 bytes.
#[inline]
#[must_use]
pub const fn query_request(task_tag: u8, function: u8, query: &Query) -> RequestUpiu {
    let dsl = if query.opcode == super::desc::query_opcode::WRITE_DESC {
        query.length
    } else {
        0
    };
    let h = Header {
        transaction_code: trans::QUERY_REQ,
        flags: flags::NONE,
        lun: 0,
        task_tag,
        iid: 0,
        command_set_type: 0,
        function,
        response: 0,
        status: 0,
        ehs_length: 0,
        device_information: 0,
        data_segment_length: dsl,
    };
    let hb = h.encode();
    let fb = query.encode_fields();
    let mut b = [0u8; GENERAL_UPIU_REQUEST_SIZE];
    let mut i = 0;
    while i < HEADER_SIZE {
        b[i] = hb[i];
        i += 1;
    }
    let mut j = 0;
    while j < 20 {
        b[HEADER_SIZE + j] = fb[j];
        j += 1;
    }
    b
}

/// What a RESPONSE UPIU says about a SCSI command
/// (`ufshcd_transfer_rsp_status()` inputs).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Response {
    /// The header.
    pub header: Header,
    /// Residual transfer count (big-endian on the wire).
    pub residual: u32,
    /// Sense data length.
    pub sense_len: u16,
}

impl Response {
    /// Read a RESPONSE (or any) UPIU's header and the SCSI response fields
    /// at `off`.
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        Self {
            header: Header::read(src, off),
            residual: u32::from_be_bytes(src.array_at(off + 12)),
            sense_len: u16::from_be_bytes(src.array_at(off + SENSE_LEN_OFFSET)),
        }
    }

    /// The residual Linux reports (`scsi_set_resid`): nonzero and the
    /// overflow flag clear ("support UFS devices that do not set either
    /// flag").
    #[inline]
    #[must_use]
    pub const fn resid(&self) -> u32 {
        if self.residual != 0 && self.header.flags & flags::OVERFLOW == 0 {
            self.residual
        } else {
            0
        }
    }

    /// How many sense bytes Linux copies (`ufshcd_copy_sense_data()`):
    /// none without a data segment, else `min(sense_len, 18)`.
    #[inline]
    #[must_use]
    pub const fn sense_copy_len(&self) -> usize {
        if self.header.data_segment_length == 0 {
            0
        } else if (self.sense_len as usize) < SENSE_SIZE {
            self.sense_len as usize
        } else {
            SENSE_SIZE
        }
    }
}

/// Encode a RESPONSE UPIU (the device side; used by models and tests).
#[must_use]
pub fn response(h: &Header, residual: u32, sense: &[u8]) -> [u8; RESPONSE_UPIU_SIZE] {
    let mut b = [0u8; RESPONSE_UPIU_SIZE];
    b[..HEADER_SIZE].copy_from_slice(&h.encode());
    b[12..16].copy_from_slice(&residual.to_be_bytes());
    let n = sense.len().min(SENSE_SIZE);
    b[SENSE_LEN_OFFSET..SENSE_LEN_OFFSET + 2].copy_from_slice(&(n as u16).to_be_bytes());
    b[SENSE_OFFSET..SENSE_OFFSET + n].copy_from_slice(&sense[..n]);
    b
}

/// A task management request UPIU as it sits in a UTMRD
/// (`ufshcd_issue_tm_cmd()`): the header with LUN, tag and function, and
/// the input parameters (LUN and the task tag to act on).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TaskRequest {
    /// LUN the function applies to (also input parameter 1: "The host
    /// shall provide the same value for LUN field in the basic header and
    /// for Input Parameter").
    pub lun: u8,
    /// Tag of the task management request itself.
    pub task_tag: u8,
    /// Function ([`tm_function`]).
    pub function: u8,
    /// Input parameter 2: the task tag the function acts on.
    pub target_tag: u32,
    /// Input parameter 3.
    pub param3: u32,
}

/// Bytes of the request UPIU in a UTMRD (`TASK_REQ_UPIU_SIZE_DWORDS * 4`).
pub const TASK_UPIU_SIZE: usize = 32;

impl TaskRequest {
    /// Encode the 32-byte request part.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; TASK_UPIU_SIZE] {
        let h = Header {
            transaction_code: trans::TASK_REQ,
            lun: self.lun,
            task_tag: self.task_tag,
            function: self.function,
            ..Header::default()
        };
        let mut b = [0u8; TASK_UPIU_SIZE];
        b[..HEADER_SIZE].copy_from_slice(&h.encode());
        b[12..16].copy_from_slice(&u32::from(self.lun).to_be_bytes());
        b[16..20].copy_from_slice(&self.target_tag.to_be_bytes());
        b[20..24].copy_from_slice(&self.param3.to_be_bytes());
        b
    }

    /// Decode (the device side).
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        let h = Header::read(src, off);
        Self {
            lun: h.lun,
            task_tag: h.task_tag,
            function: h.function,
            target_tag: u32::from_be_bytes(src.array_at(off + 16)),
            param3: u32::from_be_bytes(src.array_at(off + 20)),
        }
    }
}

/// A task management response UPIU.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TaskResponse {
    /// The header.
    pub header: Header,
    /// Output parameter 1: the service response in its low byte
    /// (`MASK_TM_SERVICE_RESP`).
    pub output1: u32,
    /// Output parameter 2.
    pub output2: u32,
}

impl TaskResponse {
    /// The service response ([`tm_response`]).
    #[inline]
    #[must_use]
    pub const fn service_response(&self) -> u8 {
        (self.output1 & 0xFF) as u8
    }

    /// Encode the 32-byte response part (the device side).
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; TASK_UPIU_SIZE] {
        let mut b = [0u8; TASK_UPIU_SIZE];
        b[..HEADER_SIZE].copy_from_slice(&self.header.encode());
        b[12..16].copy_from_slice(&self.output1.to_be_bytes());
        b[16..20].copy_from_slice(&self.output2.to_be_bytes());
        b
    }

    /// Decode.
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        Self {
            header: Header::read(src, off),
            output1: u32::from_be_bytes(src.array_at(off + 12)),
            output2: u32::from_be_bytes(src.array_at(off + 16)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn any_header() -> impl Strategy<Value = Header> {
        (
            any::<[u8; 4]>(),
            0u8..16,
            0u8..16,
            any::<[u8; 5]>(),
            any::<u16>(),
        )
            .prop_map(|(a, iid, cst, b, dsl)| Header {
                transaction_code: a[0],
                flags: a[1],
                lun: a[2],
                task_tag: a[3],
                iid,
                command_set_type: cst,
                function: b[0],
                response: b[1],
                status: b[2],
                ehs_length: b[3],
                device_information: b[4],
                data_segment_length: dsl,
            })
    }

    #[test]
    fn header_layout_matches_struct() {
        let h = Header {
            transaction_code: 0x21,
            iid: 0x3,
            command_set_type: 0x1,
            data_segment_length: 0x0102,
            ..Header::default()
        };
        let b = h.encode();
        assert_eq!(b[0], 0x21);
        assert_eq!(b[4], 0x31);
        assert_eq!(&b[10..], &[1, 2]);
    }

    #[test]
    fn command_upiu_layout() {
        let cdb = [0x28u8, 0, 0, 0, 0x10, 0, 0, 0, 8, 0];
        let b = command(3, 7, flags::READ, 4096, &cdb);
        assert_eq!(&b[..4], &[trans::COMMAND, flags::READ, 3, 7]);
        assert_eq!(&b[12..16], &4096u32.to_be_bytes());
        assert_eq!(&b[16..26], &cdb);
        assert_eq!(&b[26..], &[0; 6]);
        assert_eq!(command_exp_len(&b[..], 0), 4096);
        assert_eq!(command_cdb(&b[..], 0)[..10], cdb);
        // CDBs longer than 16 bytes are truncated (min(cmd_len, UFS_CDB_SIZE)).
        let long = [0xAAu8; 20];
        assert_eq!(command(0, 0, 0, 0, &long)[16..], [0xAA; 16]);
    }

    #[test]
    fn query_upiu_layout() {
        let q = Query {
            opcode: crate::wire::desc::query_opcode::READ_DESC,
            idn: 0,
            index: 0,
            selector: 0,
            length: 255,
            value: 0,
        };
        let b = query_request(0, crate::wire::desc::query_function::STANDARD_READ, &q);
        assert_eq!(b[0], trans::QUERY_REQ);
        assert_eq!(b[5], 0x01);
        assert_eq!(&b[10..12], &[0, 0], "no data segment for a read");
        assert_eq!(&b[18..20], &255u16.to_be_bytes());
        let w = Query {
            opcode: crate::wire::desc::query_opcode::WRITE_DESC,
            ..q
        };
        assert_eq!(&query_request(0, 0x81, &w)[10..12], &255u16.to_be_bytes());
    }

    #[test]
    fn response_helpers() {
        let mut h = Header {
            transaction_code: trans::RESPONSE,
            status: 2,
            data_segment_length: 20,
            ..Header::default()
        };
        let sense = [
            0x70u8, 0, 5, 0, 0, 0, 0, 10, 0, 0, 0, 0, 0x24, 0, 0, 0, 0, 0,
        ];
        let b = response(&h, 512, &sense);
        let r = Response::read(&b[..], 0);
        assert_eq!(r.header, h);
        assert_eq!(r.resid(), 512);
        assert_eq!(r.sense_copy_len(), 18);
        assert_eq!(&b[SENSE_OFFSET..SENSE_OFFSET + 18], &sense);
        h.flags = flags::OVERFLOW;
        let r = Response::read(&response(&h, 512, &[])[..], 0);
        assert_eq!(r.resid(), 0);
        h.data_segment_length = 0;
        assert_eq!(
            Response::read(&response(&h, 0, &sense)[..], 0).sense_copy_len(),
            0
        );
    }

    proptest! {
        #[test]
        fn header_roundtrip(h in any_header()) {
            prop_assert_eq!(Header::decode(&h.encode()), h);
            prop_assert_eq!(Header::read(&h.encode()[..], 0), h);
        }

        #[test]
        fn query_roundtrip(opcode: u8, idn: u8, index: u8, selector: u8, length: u16, value: u32, tag: u8, f: u8) {
            let q = Query { opcode, idn, index, selector, length, value };
            let b = query_request(tag, f, &q);
            prop_assert_eq!(Query::read(&b[..], 0), q);
            let h = Header::read(&b[..], 0);
            prop_assert_eq!(h.task_tag, tag);
            prop_assert_eq!(h.function, f);
        }

        #[test]
        fn task_roundtrip(lun: u8, tag: u8, function: u8, target: u32, p3: u32, o1: u32, o2: u32) {
            let t = TaskRequest { lun, task_tag: tag, function, target_tag: target, param3: p3 };
            let b = t.encode();
            prop_assert_eq!(TaskRequest::read(&b[..], 0), t);
            prop_assert_eq!(u32::from_be_bytes(b[12..16].try_into().unwrap()), u32::from(lun));
            let r = TaskResponse { header: Header { transaction_code: trans::TASK_RSP, ..Header::default() }, output1: o1, output2: o2 };
            prop_assert_eq!(TaskResponse::read(&r.encode()[..], 0), r);
        }

        #[test]
        fn command_roundtrip(lun: u8, tag: u8, fl: u8, len: u32, cdb in proptest::collection::vec(any::<u8>(), 0..=16)) {
            let b = command(lun, tag, fl, len, &cdb);
            let h = Header::read(&b[..], 0);
            prop_assert_eq!((h.lun, h.task_tag, h.flags, h.transaction_code), (lun, tag, fl, trans::COMMAND));
            prop_assert_eq!(command_exp_len(&b[..], 0), len);
            prop_assert_eq!(&command_cdb(&b[..], 0)[..cdb.len()], &cdb[..]);
        }
    }
}
