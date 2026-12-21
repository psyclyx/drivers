//! UFSHCI host memory structures (UFSHCI 4.0 §6; Linux
//! `include/ufs/ufshci.h`): the UTP Transfer Request Descriptor (UTRD,
//! also the MCQ submission queue entry), the PRDT entry, the MCQ
//! completion queue entry, and the UTP Task Management Request Descriptor
//! (UTMRD). All little-endian.

use hw::{BusAddr, ByteSource};

use super::upiu::{TASK_UPIU_SIZE, TaskRequest, TaskResponse};

/// Bytes in a UTRD / MCQ SQ entry (`sizeof(struct utp_transfer_req_desc)`).
pub const UTRD_SIZE: usize = 32;
/// Bytes in a PRDT entry (`sizeof(struct ufshcd_sg_entry)`).
pub const PRDT_ENTRY_SIZE: usize = 16;
/// Bytes in an MCQ CQ entry (`sizeof(struct cq_entry)`).
pub const CQE_SIZE: usize = 32;
/// Bytes in a UTMRD (`sizeof(struct utp_task_req_desc)`).
pub const UTMRD_SIZE: usize = 80;
/// UTRL / UTMRL base alignment ("UFSHCI requires 1KB alignment of UTRD").
pub const LIST_ALIGN: u64 = 1024;
/// UCD alignment ("UFSHCI requires UTP command descriptor to be 128 byte
/// aligned").
pub const UCD_ALIGN: u64 = 128;
/// `PRDT_DATA_BYTE_COUNT_MAX`: one PRDT entry moves at most 256 KiB.
pub const PRDT_DATA_BYTE_COUNT_MAX: u32 = 256 * 1024;
/// `PRDT_DATA_BYTE_COUNT_PAD`: the byte count has dword granularity.
pub const PRDT_DATA_BYTE_COUNT_PAD: u32 = 4;

/// `UTP_CMD_TYPE_UFS_STORAGE`: the UTRD command type for UFS 2.0+.
pub const UTP_CMD_TYPE_UFS_STORAGE: u8 = 0x1;
/// Command type value that makes the controller skip an SQE
/// (`ufshcd_mcq_nullify_sqe()`).
pub const UTP_CMD_TYPE_NULLIFIED: u8 = 0xf;

/// UTRD data direction (`enum utp_data_direction`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum DataDirection {
    /// `UTP_NO_DATA_TRANSFER`.
    #[default]
    None = 0,
    /// `UTP_HOST_TO_DEVICE`.
    HostToDevice = 1,
    /// `UTP_DEVICE_TO_HOST`.
    DeviceToHost = 2,
}

impl DataDirection {
    /// From the 2-bit field (3 is reserved and decodes as `None`).
    #[inline]
    #[must_use]
    pub const fn from_bits(v: u8) -> Self {
        match v & 3 {
            1 => Self::HostToDevice,
            2 => Self::DeviceToHost,
            _ => Self::None,
        }
    }
    /// The UPIU flags Linux pairs with the direction
    /// (`ufshcd_prepare_req_desc_hdr()`).
    #[inline]
    #[must_use]
    pub const fn upiu_flags(self) -> u8 {
        match self {
            Self::None => super::upiu::flags::NONE,
            Self::HostToDevice => super::upiu::flags::WRITE,
            Self::DeviceToHost => super::upiu::flags::READ,
        }
    }
    /// From a SCSI data direction.
    #[inline]
    #[must_use]
    pub const fn from_scsi(d: scsi::Direction) -> Self {
        match d {
            scsi::Direction::None => Self::None,
            scsi::Direction::In => Self::DeviceToHost,
            scsi::Direction::Out => Self::HostToDevice,
        }
    }
}

/// Overall Command Status (`enum utp_ocs`).
pub mod ocs {
    /// `OCS_SUCCESS`.
    pub const SUCCESS: u8 = 0x0;
    /// `OCS_INVALID_CMD_TABLE_ATTR`.
    pub const INVALID_CMD_TABLE_ATTR: u8 = 0x1;
    /// `OCS_INVALID_PRDT_ATTR`.
    pub const INVALID_PRDT_ATTR: u8 = 0x2;
    /// `OCS_MISMATCH_DATA_BUF_SIZE`.
    pub const MISMATCH_DATA_BUF_SIZE: u8 = 0x3;
    /// `OCS_MISMATCH_RESP_UPIU_SIZE`.
    pub const MISMATCH_RESP_UPIU_SIZE: u8 = 0x4;
    /// `OCS_PEER_COMM_FAILURE`.
    pub const PEER_COMM_FAILURE: u8 = 0x5;
    /// `OCS_ABORTED`.
    pub const ABORTED: u8 = 0x6;
    /// `OCS_FATAL_ERROR`.
    pub const FATAL_ERROR: u8 = 0x7;
    /// `OCS_DEVICE_FATAL_ERROR`.
    pub const DEVICE_FATAL_ERROR: u8 = 0x8;
    /// `OCS_INVALID_CRYPTO_CONFIG`.
    pub const INVALID_CRYPTO_CONFIG: u8 = 0x9;
    /// `OCS_GENERAL_CRYPTO_ERROR`.
    pub const GENERAL_CRYPTO_ERROR: u8 = 0xA;
    /// `OCS_INVALID_COMMAND_STATUS`: what the host writes before issue, so
    /// an untouched descriptor is recognisable.
    pub const INVALID_COMMAND_STATUS: u8 = 0x0F;
    /// `MASK_OCS`.
    pub const MASK: u8 = 0x0F;

    /// Linux's name for an OCS value.
    #[must_use]
    pub const fn name(v: u8) -> &'static str {
        match v & MASK {
            SUCCESS => "OCS_SUCCESS",
            INVALID_CMD_TABLE_ATTR => "OCS_INVALID_CMD_TABLE_ATTR",
            INVALID_PRDT_ATTR => "OCS_INVALID_PRDT_ATTR",
            MISMATCH_DATA_BUF_SIZE => "OCS_MISMATCH_DATA_BUF_SIZE",
            MISMATCH_RESP_UPIU_SIZE => "OCS_MISMATCH_RESP_UPIU_SIZE",
            PEER_COMM_FAILURE => "OCS_PEER_COMM_FAILURE",
            ABORTED => "OCS_ABORTED",
            FATAL_ERROR => "OCS_FATAL_ERROR",
            DEVICE_FATAL_ERROR => "OCS_DEVICE_FATAL_ERROR",
            INVALID_CRYPTO_CONFIG => "OCS_INVALID_CRYPTO_CONFIG",
            GENERAL_CRYPTO_ERROR => "OCS_GENERAL_CRYPTO_ERROR",
            INVALID_COMMAND_STATUS => "OCS_INVALID_COMMAND_STATUS",
            _ => "OCS_RESERVED",
        }
    }
}

/// Byte offset of the OCS within a UTRD / UTMRD (`header.ocs`).
pub const OCS_OFFSET: usize = 8;

/// The 16-byte request descriptor header shared by UTRD and UTMRD
/// (`struct request_desc_header`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RequestHeader {
    /// Crypto configuration index.
    pub cci: u8,
    /// Extra header segment length (32-byte units).
    pub ehs_length: u8,
    /// Crypto enable.
    pub enable_crypto: bool,
    /// Interrupt on completion (`I`).
    pub interrupt: bool,
    /// Data direction (`DD`).
    pub data_direction: DataDirection,
    /// Command type (`CT`, 4 bits).
    pub command_type: u8,
    /// Data unit number, low 32 bits (crypto).
    pub dunl: u32,
    /// Overall command status.
    pub ocs: u8,
    /// Command descriptor status (UFSHCI 4.0).
    pub cds: u8,
    /// LDBC.
    pub ldbc: u16,
    /// Data unit number, high 32 bits.
    pub dunu: u32,
}

impl RequestHeader {
    /// The header Linux writes before issue (`ufshcd_prepare_req_desc_hdr()`):
    /// UFS storage command type, the direction, the interrupt bit, and
    /// `OCS_INVALID_COMMAND_STATUS`.
    #[inline]
    #[must_use]
    pub const fn for_issue(dir: DataDirection, interrupt: bool) -> Self {
        Self {
            cci: 0,
            ehs_length: 0,
            enable_crypto: false,
            interrupt,
            data_direction: dir,
            command_type: UTP_CMD_TYPE_UFS_STORAGE,
            dunl: 0,
            ocs: ocs::INVALID_COMMAND_STATUS,
            cds: 0,
            ldbc: 0,
            dunu: 0,
        }
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; 16] {
        let b2 = (self.enable_crypto as u8) << 7;
        let b3 = (self.interrupt as u8)
            | ((self.data_direction as u8 & 3) << 1)
            | ((self.command_type & 0xf) << 4);
        let dl = self.dunl.to_le_bytes();
        let ld = self.ldbc.to_le_bytes();
        let du = self.dunu.to_le_bytes();
        [
            self.cci,
            self.ehs_length,
            b2,
            b3,
            dl[0],
            dl[1],
            dl[2],
            dl[3],
            self.ocs,
            self.cds,
            ld[0],
            ld[1],
            du[0],
            du[1],
            du[2],
            du[3],
        ]
    }

    /// Decode.
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; 16]) -> Self {
        Self {
            cci: b[0],
            ehs_length: b[1],
            enable_crypto: b[2] & 0x80 != 0,
            interrupt: b[3] & 1 != 0,
            data_direction: DataDirection::from_bits(b[3] >> 1),
            command_type: b[3] >> 4,
            dunl: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            ocs: b[8],
            cds: b[9],
            ldbc: u16::from_le_bytes([b[10], b[11]]),
            dunu: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
        }
    }
}

/// A UTP Transfer Request Descriptor (`struct utp_transfer_req_desc`).
/// Offsets and lengths are in dwords unless the controller has
/// `UFSHCD_QUIRK_PRDT_BYTE_GRAN`, in which case bytes; [`Utrd::new`] takes
/// byte values and converts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Utrd {
    /// DW 0-3.
    pub header: RequestHeader,
    /// UCD base address (128-byte aligned; in an MCQ CQE the low bits
    /// carry the SQ id).
    pub ucd_base: u64,
    /// Response UPIU length (dwords, or bytes with byte granularity).
    pub response_upiu_length: u16,
    /// Response UPIU offset within the UCD.
    pub response_upiu_offset: u16,
    /// PRDT length (entries, or bytes with byte granularity).
    pub prd_table_length: u16,
    /// PRDT offset within the UCD.
    pub prd_table_offset: u16,
}

/// Where the parts of a UTP Command Descriptor are, in bytes
/// (`struct utp_transfer_cmd_desc`: command UPIU, response UPIU, PRDT).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct UcdLayout {
    /// Response UPIU offset (`offsetof(.., response_upiu)`).
    pub response_offset: u16,
    /// Response UPIU area length.
    pub response_len: u16,
    /// PRDT offset (`offsetof(.., prd_table)`).
    pub prdt_offset: u16,
}

impl UcdLayout {
    /// Linux's layout: 512-byte command area (`ALIGNED_UPIU_SIZE`), then a
    /// 512-byte response area, then the PRDT.
    pub const LINUX: Self = Self {
        response_offset: 512,
        response_len: 512,
        prdt_offset: 1024,
    };
}

impl Utrd {
    /// A UTRD pointing at a UCD at `ucd` with `layout`, carrying
    /// `prdt_entries` PRDT entries (`ufshcd_host_memory_configure()` +
    /// `ufshcd_sgl_to_prdt()`). With `byte_gran` (`PRDT_BYTE_GRAN`) the
    /// offsets and lengths are bytes; otherwise dwords and the PRDT length
    /// is an entry count.
    #[inline]
    #[must_use]
    pub const fn new(
        header: RequestHeader,
        ucd: BusAddr,
        layout: UcdLayout,
        prdt_entries: u16,
        byte_gran: bool,
    ) -> Self {
        let (rl, ro, po, pl) = if byte_gran {
            (
                layout.response_len,
                layout.response_offset,
                layout.prdt_offset,
                prdt_entries.wrapping_mul(PRDT_ENTRY_SIZE as u16),
            )
        } else {
            (
                layout.response_len >> 2,
                layout.response_offset >> 2,
                layout.prdt_offset >> 2,
                prdt_entries,
            )
        };
        Self {
            header,
            ucd_base: ucd.0,
            response_upiu_length: rl,
            response_upiu_offset: ro,
            prd_table_length: pl,
            prd_table_offset: po,
        }
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; UTRD_SIZE] {
        let h = self.header.encode();
        let a = self.ucd_base.to_le_bytes();
        let rl = self.response_upiu_length.to_le_bytes();
        let ro = self.response_upiu_offset.to_le_bytes();
        let pl = self.prd_table_length.to_le_bytes();
        let po = self.prd_table_offset.to_le_bytes();
        [
            h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8], h[9], h[10], h[11], h[12], h[13],
            h[14], h[15], a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], rl[0], rl[1], ro[0],
            ro[1], pl[0], pl[1], po[0], po[1],
        ]
    }

    /// Decode from `src` at `off`.
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        let b: [u8; UTRD_SIZE] = src.array_at(off);
        Self::decode(&b)
    }

    /// Decode.
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; UTRD_SIZE]) -> Self {
        let h = [
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13],
            b[14], b[15],
        ];
        Self {
            header: RequestHeader::decode(&h),
            ucd_base: u64::from_le_bytes([b[16], b[17], b[18], b[19], b[20], b[21], b[22], b[23]]),
            response_upiu_length: u16::from_le_bytes([b[24], b[25]]),
            response_upiu_offset: u16::from_le_bytes([b[26], b[27]]),
            prd_table_length: u16::from_le_bytes([b[28], b[29]]),
            prd_table_offset: u16::from_le_bytes([b[30], b[31]]),
        }
    }
}

/// Why a scatter element cannot be a PRDT entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PrdtError {
    /// Zero bytes, more than 256 KiB, or not a multiple of 4 ("Bits 1:0
    /// of this field shall be 11b to indicate Dword granularity").
    Length(u32),
    /// The address is not dword aligned (bits 1:0 are reserved).
    Misaligned(u64),
    /// The address needs more than 32 bits and the controller lacks
    /// `CAP.64AS`.
    Above4G(u64),
    /// The segment wraps past the last 64-bit bus address.
    Overflow(u64),
}

/// One PRDT entry (`struct ufshcd_sg_entry`): address, reserved, `DBC`
/// (byte count minus one).
#[inline]
pub const fn prdt_entry(
    addr: BusAddr,
    len: u32,
    s64: bool,
) -> Result<[u8; PRDT_ENTRY_SIZE], PrdtError> {
    if len == 0 || len > PRDT_DATA_BYTE_COUNT_MAX || !len.is_multiple_of(PRDT_DATA_BYTE_COUNT_PAD) {
        return Err(PrdtError::Length(len));
    }
    if addr.0 & 3 != 0 {
        return Err(PrdtError::Misaligned(addr.0));
    }
    if !s64 && addr.0.saturating_add(len as u64) > 1 << 32 {
        return Err(PrdtError::Above4G(addr.0));
    }
    if addr.0.checked_add((len - 1) as u64).is_none() {
        return Err(PrdtError::Overflow(addr.0));
    }
    let a = addr.0.to_le_bytes();
    let d = (len - 1).to_le_bytes();
    Ok([
        a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], 0, 0, 0, 0, d[0], d[1], d[2], d[3],
    ])
}

/// Decode a PRDT entry into `(address, byte count)`. The byte count is
/// `DBC + 1` with `DBC`'s reserved high bits ignored (18 bits: 256 KiB).
#[inline]
#[must_use]
pub fn read_prdt_entry<B: ByteSource + ?Sized>(src: &B, off: usize) -> (BusAddr, u32) {
    let addr = src.u64_at(off);
    let dbc = src.u32_at(off + 12) & 0x3_FFFF;
    (BusAddr(addr), dbc + 1)
}

/// `CQE_UCD_BA`: bits 63:7 of a CQE's first quadword are the UCD base.
pub const CQE_UCD_BA: u64 = !0x7F;

/// An MCQ completion queue entry (`struct cq_entry`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct CqEntry {
    /// UCD base address (bits 63:7) and SQ id (bits 4:0).
    pub command_desc_base_addr: u64,
    /// Response UPIU length.
    pub response_upiu_length: u16,
    /// Response UPIU offset.
    pub response_upiu_offset: u16,
    /// PRDT length.
    pub prd_table_length: u16,
    /// PRDT offset.
    pub prd_table_offset: u16,
    /// Overall command status (low 4 bits).
    pub overall_status: u8,
    /// Extended error code.
    pub extended_error_code: u8,
    /// Task tag (valid from UFSHCI 4.1).
    pub task_tag: u8,
    /// LUN.
    pub lun: u8,
    /// Initiator id.
    pub iid: u8,
    /// Extended initiator id.
    pub ext_iid: u8,
}

impl CqEntry {
    /// The UCD base address (`addr & CQE_UCD_BA`).
    #[inline]
    #[must_use]
    pub const fn ucd_base(&self) -> u64 {
        self.command_desc_base_addr & CQE_UCD_BA
    }
    /// The SQ the entry came from (bits 4:0).
    #[inline]
    #[must_use]
    pub const fn sq_id(&self) -> u8 {
        (self.command_desc_base_addr & 0x1F) as u8
    }
    /// OCS (`overall_status & MASK_OCS`).
    #[inline]
    #[must_use]
    pub const fn ocs(&self) -> u8 {
        self.overall_status & ocs::MASK
    }

    /// Encode (the controller side).
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; CQE_SIZE] {
        let a = self.command_desc_base_addr.to_le_bytes();
        let rl = self.response_upiu_length.to_le_bytes();
        let ro = self.response_upiu_offset.to_le_bytes();
        let pl = self.prd_table_length.to_le_bytes();
        let po = self.prd_table_offset.to_le_bytes();
        [
            a[0],
            a[1],
            a[2],
            a[3],
            a[4],
            a[5],
            a[6],
            a[7],
            rl[0],
            rl[1],
            ro[0],
            ro[1],
            pl[0],
            pl[1],
            po[0],
            po[1],
            self.overall_status,
            self.extended_error_code,
            0,
            0,
            self.task_tag,
            self.lun,
            (self.iid & 0xf) | (self.ext_iid << 4),
            0,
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

    /// Decode from `src` at `off`.
    #[inline]
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(src: &B, off: usize) -> Self {
        let b: [u8; 24] = src.array_at(off);
        Self {
            command_desc_base_addr: u64::from_le_bytes([
                b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
            ]),
            response_upiu_length: u16::from_le_bytes([b[8], b[9]]),
            response_upiu_offset: u16::from_le_bytes([b[10], b[11]]),
            prd_table_length: u16::from_le_bytes([b[12], b[13]]),
            prd_table_offset: u16::from_le_bytes([b[14], b[15]]),
            overall_status: b[16],
            extended_error_code: b[17],
            task_tag: b[20],
            lun: b[21],
            iid: b[22] & 0xf,
            ext_iid: b[22] >> 4,
        }
    }
}

/// Offset of the request UPIU in a UTMRD.
pub const UTMRD_REQ_OFFSET: usize = 16;
/// Offset of the response UPIU in a UTMRD.
pub const UTMRD_RSP_OFFSET: usize = 16 + TASK_UPIU_SIZE;

/// Encode a UTMRD (`ufshcd_issue_tm_cmd()`: interrupt set, OCS invalid,
/// the request UPIU, a zeroed response area).
#[inline]
#[must_use]
pub fn utmrd(req: &TaskRequest) -> [u8; UTMRD_SIZE] {
    let mut h = RequestHeader::for_issue(DataDirection::None, true);
    h.command_type = 0;
    let mut b = [0u8; UTMRD_SIZE];
    b[..16].copy_from_slice(&h.encode());
    b[UTMRD_REQ_OFFSET..UTMRD_RSP_OFFSET].copy_from_slice(&req.encode());
    b
}

/// Decode a completed UTMRD: `(OCS, response)`.
#[inline]
#[must_use]
pub fn read_utmrd<B: ByteSource + ?Sized>(src: &B, off: usize) -> (u8, TaskResponse) {
    (
        src.u8_at(off + OCS_OFFSET) & ocs::MASK,
        TaskResponse::read(src, off + UTMRD_RSP_OFFSET),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn header_bits_match_linux_little_endian_layout() {
        let h = RequestHeader::for_issue(DataDirection::DeviceToHost, true);
        let b = h.encode();
        // DW0 bits: CT 31:28 = 1, DD 26:25 = 2, I 24 = 1.
        assert_eq!(u32::from_le_bytes([b[0], b[1], b[2], b[3]]), 0x1500_0000);
        assert_eq!(b[OCS_OFFSET], 0x0F);
        assert_eq!(RequestHeader::decode(&b), h);
    }

    #[test]
    fn utrd_linux_offsets() {
        let u = Utrd::new(
            RequestHeader::for_issue(DataDirection::None, false),
            BusAddr(0x1234_0080),
            UcdLayout::LINUX,
            3,
            false,
        );
        let b = u.encode();
        assert_eq!(
            u64::from_le_bytes(b[16..24].try_into().unwrap()),
            0x1234_0080
        );
        assert_eq!(u16::from_le_bytes([b[24], b[25]]), 128);
        assert_eq!(u16::from_le_bytes([b[26], b[27]]), 128);
        assert_eq!(u16::from_le_bytes([b[28], b[29]]), 3);
        assert_eq!(u16::from_le_bytes([b[30], b[31]]), 256);
        let g = Utrd::new(u.header, BusAddr(0), UcdLayout::LINUX, 3, true);
        assert_eq!((g.prd_table_length, g.prd_table_offset), (48, 1024));
    }

    #[test]
    fn prdt_rules() {
        let e = prdt_entry(BusAddr(0x1000), 4096, true).unwrap();
        assert_eq!(u32::from_le_bytes(e[12..].try_into().unwrap()), 4095);
        assert_eq!(read_prdt_entry(&e[..], 0), (BusAddr(0x1000), 4096));
        assert_eq!(prdt_entry(BusAddr(0), 0, true), Err(PrdtError::Length(0)));
        assert_eq!(prdt_entry(BusAddr(0), 6, true), Err(PrdtError::Length(6)));
        assert_eq!(
            prdt_entry(BusAddr(0), 256 * 1024 + 4, true),
            Err(PrdtError::Length(256 * 1024 + 4))
        );
        assert!(prdt_entry(BusAddr(0), 256 * 1024, true).is_ok());
        assert_eq!(
            prdt_entry(BusAddr(2), 4, true),
            Err(PrdtError::Misaligned(2))
        );
        assert_eq!(
            prdt_entry(BusAddr(0xFFFF_F000), 8192, false),
            Err(PrdtError::Above4G(0xFFFF_F000))
        );
        assert!(prdt_entry(BusAddr(0xFFFF_F000), 4096, false).is_ok());
    }

    #[test]
    fn utmrd_layout() {
        let r = TaskRequest {
            lun: 2,
            task_tag: 1,
            function: crate::wire::upiu::tm_function::QUERY_TASK,
            target_tag: 9,
            param3: 0,
        };
        let b = utmrd(&r);
        assert_eq!(b[3], 1, "interrupt bit, command type 0");
        assert_eq!(b[OCS_OFFSET], ocs::INVALID_COMMAND_STATUS);
        assert_eq!(b[16], crate::wire::upiu::trans::TASK_REQ);
        assert_eq!(&b[UTMRD_RSP_OFFSET..], &[0; 32]);
        assert_eq!(TaskRequest::read(&b[..], UTMRD_REQ_OFFSET), r);
    }

    proptest! {
        #[test]
        fn header_roundtrip(cci: u8, ehs: u8, ce: bool, i: bool, dd in 0u8..3, ct in 0u8..16, dunl: u32, o: u8, cds: u8, ldbc: u16, dunu: u32) {
            let h = RequestHeader { cci, ehs_length: ehs, enable_crypto: ce, interrupt: i, data_direction: DataDirection::from_bits(dd), command_type: ct, dunl, ocs: o, cds, ldbc, dunu };
            prop_assert_eq!(RequestHeader::decode(&h.encode()), h);
        }

        #[test]
        fn utrd_roundtrip(base in any::<u64>().prop_map(|a| a & !0x7f), n: u16, gran: bool, dd in 0u8..3) {
            let u = Utrd::new(RequestHeader::for_issue(DataDirection::from_bits(dd), gran), BusAddr(base), UcdLayout::LINUX, n, gran);
            prop_assert_eq!(Utrd::decode(&u.encode()), u);
            prop_assert_eq!(Utrd::read(&u.encode()[..], 0), u);
        }

        #[test]
        fn prdt_model(addr: u64, len: u32, s64: bool) {
            let r = prdt_entry(BusAddr(addr), len, s64);
            let ok = len != 0 && len <= PRDT_DATA_BYTE_COUNT_MAX && len % 4 == 0 && addr % 4 == 0
                && u128::from(addr) + u128::from(len) <= if s64 { 1<<64 } else { 1<<32 };
            prop_assert_eq!(r.is_ok(), ok);
            if let Ok(e) = r {
                prop_assert_eq!(read_prdt_entry(&e[..], 0), (BusAddr(addr), len));
            }
        }

        #[test]
        fn cqe_roundtrip(a: u64, rl: u16, ro: u16, pl: u16, po: u16, os: u8, ee: u8, tag: u8, lun: u8, iid in 0u8..16, ext in 0u8..16) {
            let c = CqEntry { command_desc_base_addr: a, response_upiu_length: rl, response_upiu_offset: ro, prd_table_length: pl, prd_table_offset: po, overall_status: os, extended_error_code: ee, task_tag: tag, lun, iid, ext_iid: ext };
            prop_assert_eq!(CqEntry::read(&c.encode()[..], 0), c);
            prop_assert_eq!(c.ucd_base() | u64::from(c.sq_id()) | (a & 0x60), a);
        }
    }
}
