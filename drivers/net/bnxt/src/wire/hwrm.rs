//! The HWRM envelope (`include/linux/bnxt/hsi.h`: `struct input`,
//! `struct output`, `struct hwrm_short_input`, `HWRM_ERR_CODE_*`,
//! `HWRM_*` request types; `bnxt_hwrm.c` `__hwrm_send()`).
//!
//! Every request starts with the same 16 bytes (type, completion ring,
//! sequence number, target, response address) and every response with
//! the same 8 (error code, type, sequence number, length). The last byte
//! of a response (`resp_len - 1`) is its valid byte: the firmware writes
//! it last, so a host that sees it set sees the whole response. Every
//! field is little-endian.

use core::fmt;

use hw::ByteSource;

/// Offsets of the request header (`struct input`).
pub mod req {
    /// `req_type`.
    pub const REQ_TYPE: usize = 0x0;
    /// `cmpl_ring`: [`NO_CMPL_RING`](super::NO_CMPL_RING) for a polled request.
    pub const CMPL_RING: usize = 0x2;
    /// `seq_id`.
    pub const SEQ_ID: usize = 0x4;
    /// `target_id`: [`TARGET_SELF`](super::TARGET_SELF).
    pub const TARGET_ID: usize = 0x6;
    /// `resp_addr`.
    pub const RESP_ADDR: usize = 0x8;
    /// Bytes of the header; a request's own fields follow.
    pub const LEN: usize = 0x10;
}

/// Offsets of the response header (`struct output`).
pub mod resp {
    /// `error_code`.
    pub const ERROR_CODE: usize = 0x0;
    /// `req_type`.
    pub const REQ_TYPE: usize = 0x2;
    /// `seq_id`.
    pub const SEQ_ID: usize = 0x4;
    /// `resp_len`, including the valid byte.
    pub const RESP_LEN: usize = 0x6;
    /// Bytes of the header.
    pub const LEN: usize = 0x8;
}

/// `BNXT_HWRM_NO_CMPL_RING`: the response is polled, not completed on a ring.
pub const NO_CMPL_RING: u16 = 0xffff;
/// `BNXT_HWRM_TARGET`: the function itself.
pub const TARGET_SELF: u16 = 0xffff;
/// `HWRM_MAX_REQ_LEN`: the request window before VER_GET says otherwise.
pub const MAX_REQ_LEN: usize = 128;
/// `HWRM_MAX_RESP_LEN`.
pub const MAX_RESP_LEN: usize = 704;
/// `HWRM_VERSION_MAJOR.MINOR.UPDATE`: the interface this driver speaks.
pub const VERSION: (u8, u8, u8) = (1, 10, 3);
/// `SHORT_REQ_SIGNATURE_SHORT_CMD`.
pub const SHORT_REQ_SIGNATURE: u16 = 0x4321;
/// `sizeof(struct hwrm_short_input)`.
pub const SHORT_INPUT_LEN: usize = 16;

/// A short request (`struct hwrm_short_input`): what goes through the
/// window when the request itself is in host memory (`SHORT_CMD`
/// firmware, or a request longer than the window).
#[must_use]
pub const fn short_input(req_type: u16, size: u16, req_addr: u64) -> [u8; SHORT_INPUT_LEN] {
    let t = req_type.to_le_bytes();
    let s = SHORT_REQ_SIGNATURE.to_le_bytes();
    let z = size.to_le_bytes();
    let a = req_addr.to_le_bytes();
    // target_id 0: the short form has no target of its own (Linux leaves it zero).
    [
        t[0], t[1], s[0], s[1], 0, 0, z[0], z[1], a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7],
    ]
}

/// Write the common header into the first [`req::LEN`] bytes of `buf`
/// (`__hwrm_req_init()` plus the sequence number `__hwrm_send()` adds).
pub fn put_header(buf: &mut [u8], req_type: u16, seq: u16, resp_addr: u64) {
    buf[req::REQ_TYPE..req::REQ_TYPE + 2].copy_from_slice(&req_type.to_le_bytes());
    buf[req::CMPL_RING..req::CMPL_RING + 2].copy_from_slice(&NO_CMPL_RING.to_le_bytes());
    buf[req::SEQ_ID..req::SEQ_ID + 2].copy_from_slice(&seq.to_le_bytes());
    buf[req::TARGET_ID..req::TARGET_ID + 2].copy_from_slice(&TARGET_SELF.to_le_bytes());
    buf[req::RESP_ADDR..req::RESP_ADDR + 8].copy_from_slice(&resp_addr.to_le_bytes());
}

/// The response header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RespHeader {
    /// `error_code`.
    pub error_code: HwrmErr,
    /// `req_type`.
    pub req_type: u16,
    /// `seq_id`.
    pub seq_id: u16,
    /// `resp_len`.
    pub resp_len: u16,
}

impl RespHeader {
    /// Decode the first eight bytes of `src`.
    pub fn read(src: &impl ByteSource) -> Self {
        Self {
            error_code: HwrmErr(src.u16_at(resp::ERROR_CODE)),
            req_type: src.u16_at(resp::REQ_TYPE),
            seq_id: src.u16_at(resp::SEQ_ID),
            resp_len: src.u16_at(resp::RESP_LEN),
        }
    }
}

/// Where a polled response stands, from its header and valid byte
/// (`__hwrm_send()`'s polling loop, minus the clock).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// `resp_len` is still zero: nothing written yet.
    Empty,
    /// A response for another sequence number ("Discarding out of seq
    /// response"): keep waiting.
    OutOfSeq {
        /// Its sequence number.
        seq: u16,
    },
    /// Ours, but the valid byte is not set yet.
    Partial,
    /// Ours and complete.
    Done,
    /// Ours, with a length no response can have (shorter than its header
    /// or past the response buffer): the firmware wrote garbage.
    BadLen,
}

/// Classify a response (pure; the caller read `hdr` and, when the length
/// is plausible, the byte at `resp_len - 1`).
#[must_use]
pub const fn progress(hdr: &RespHeader, want_seq: u16, valid: u8, area: usize) -> Progress {
    let len = hdr.resp_len as usize;
    if len == 0 {
        return Progress::Empty;
    }
    if hdr.seq_id != want_seq {
        return Progress::OutOfSeq { seq: hdr.seq_id };
    }
    if len < resp::LEN || len > area {
        return Progress::BadLen;
    }
    if valid == 0 {
        Progress::Partial
    } else {
        Progress::Done
    }
}

/// Request types (`HWRM_*` in `hsi.h`), for the commands this driver sends.
pub mod req_type {
    /// `HWRM_VER_GET`.
    pub const VER_GET: u16 = 0x0;
    /// `HWRM_ERROR_RECOVERY_QCFG`.
    pub const ERROR_RECOVERY_QCFG: u16 = 0xc;
    /// `HWRM_FUNC_RESET`.
    pub const FUNC_RESET: u16 = 0x11;
    /// `HWRM_FUNC_QCAPS`.
    pub const FUNC_QCAPS: u16 = 0x15;
    /// `HWRM_FUNC_QCFG`.
    pub const FUNC_QCFG: u16 = 0x16;
    /// `HWRM_FUNC_CFG`.
    pub const FUNC_CFG: u16 = 0x17;
    /// `HWRM_FUNC_DRV_UNRGTR`.
    pub const FUNC_DRV_UNRGTR: u16 = 0x1a;
    /// `HWRM_FUNC_DRV_RGTR`.
    pub const FUNC_DRV_RGTR: u16 = 0x1d;
    /// `HWRM_PORT_PHY_QCFG`.
    pub const PORT_PHY_QCFG: u16 = 0x27;
    /// `HWRM_QUEUE_QPORTCFG`.
    pub const QUEUE_QPORTCFG: u16 = 0x30;
    /// `HWRM_VNIC_ALLOC`.
    pub const VNIC_ALLOC: u16 = 0x40;
    /// `HWRM_VNIC_FREE`.
    pub const VNIC_FREE: u16 = 0x41;
    /// `HWRM_VNIC_CFG`.
    pub const VNIC_CFG: u16 = 0x42;
    /// `HWRM_RING_ALLOC`.
    pub const RING_ALLOC: u16 = 0x50;
    /// `HWRM_RING_FREE`.
    pub const RING_FREE: u16 = 0x51;
    /// `HWRM_RING_GRP_ALLOC`.
    pub const RING_GRP_ALLOC: u16 = 0x60;
    /// `HWRM_RING_GRP_FREE`.
    pub const RING_GRP_FREE: u16 = 0x61;
    /// `HWRM_CFA_L2_FILTER_ALLOC`.
    pub const CFA_L2_FILTER_ALLOC: u16 = 0x90;
    /// `HWRM_CFA_L2_FILTER_FREE`.
    pub const CFA_L2_FILTER_FREE: u16 = 0x91;
    /// `HWRM_CFA_L2_SET_RX_MASK`.
    pub const CFA_L2_SET_RX_MASK: u16 = 0x93;
    /// `HWRM_STAT_CTX_ALLOC`.
    pub const STAT_CTX_ALLOC: u16 = 0xb0;
    /// `HWRM_STAT_CTX_FREE`.
    pub const STAT_CTX_FREE: u16 = 0xb1;
    /// `HWRM_FUNC_RESOURCE_QCAPS`.
    pub const FUNC_RESOURCE_QCAPS: u16 = 0x190;
    /// `HWRM_FUNC_BACKING_STORE_QCAPS`.
    pub const FUNC_BACKING_STORE_QCAPS: u16 = 0x192;
    /// `HWRM_FUNC_BACKING_STORE_CFG`.
    pub const FUNC_BACKING_STORE_CFG: u16 = 0x193;
    /// `HWRM_FUNC_BACKING_STORE_CFG_V2`.
    pub const FUNC_BACKING_STORE_CFG_V2: u16 = 0x1a3;
    /// `HWRM_FUNC_BACKING_STORE_QCAPS_V2`.
    pub const FUNC_BACKING_STORE_QCAPS_V2: u16 = 0x1a8;
}

/// A firmware status (`HWRM_ERR_CODE_*`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HwrmErr(pub u16);

impl HwrmErr {
    /// `HWRM_ERR_CODE_SUCCESS`.
    pub const SUCCESS: Self = Self(0x0);
    /// `HWRM_ERR_CODE_FAIL`.
    pub const FAIL: Self = Self(0x1);
    /// `HWRM_ERR_CODE_INVALID_PARAMS`.
    pub const INVALID_PARAMS: Self = Self(0x2);
    /// `HWRM_ERR_CODE_RESOURCE_ACCESS_DENIED`.
    pub const RESOURCE_ACCESS_DENIED: Self = Self(0x3);
    /// `HWRM_ERR_CODE_RESOURCE_ALLOC_ERROR`.
    pub const RESOURCE_ALLOC_ERROR: Self = Self(0x4);
    /// `HWRM_ERR_CODE_INVALID_FLAGS`.
    pub const INVALID_FLAGS: Self = Self(0x5);
    /// `HWRM_ERR_CODE_INVALID_ENABLES`.
    pub const INVALID_ENABLES: Self = Self(0x6);
    /// `HWRM_ERR_CODE_UNSUPPORTED_TLV`.
    pub const UNSUPPORTED_TLV: Self = Self(0x7);
    /// `HWRM_ERR_CODE_NO_BUFFER`.
    pub const NO_BUFFER: Self = Self(0x8);
    /// `HWRM_ERR_CODE_UNSUPPORTED_OPTION_ERR`.
    pub const UNSUPPORTED_OPTION_ERR: Self = Self(0x9);
    /// `HWRM_ERR_CODE_HOT_RESET_PROGRESS`.
    pub const HOT_RESET_PROGRESS: Self = Self(0xa);
    /// `HWRM_ERR_CODE_HOT_RESET_FAIL`.
    pub const HOT_RESET_FAIL: Self = Self(0xb);
    /// `HWRM_ERR_CODE_HWRM_ERROR`.
    pub const HWRM_ERROR: Self = Self(0xf);
    /// `HWRM_ERR_CODE_BUSY`.
    pub const BUSY: Self = Self(0x10);
    /// `HWRM_ERR_CODE_RESOURCE_LOCKED`.
    pub const RESOURCE_LOCKED: Self = Self(0x11);
    /// `HWRM_ERR_CODE_PF_UNAVAILABLE`.
    pub const PF_UNAVAILABLE: Self = Self(0x12);
    /// `HWRM_ERR_CODE_ENTITY_NOT_PRESENT`.
    pub const ENTITY_NOT_PRESENT: Self = Self(0x13);
    /// `HWRM_ERR_CODE_UNKNOWN_ERR`.
    pub const UNKNOWN_ERR: Self = Self(0xfffe);
    /// `HWRM_ERR_CODE_CMD_NOT_SUPPORTED`.
    pub const CMD_NOT_SUPPORTED: Self = Self(0xffff);

    /// Is it success?
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// How Linux classifies it (`__hwrm_to_stderr()`), as a class instead
    /// of an errno.
    #[must_use]
    pub const fn class(self) -> ErrClass {
        match self.0 {
            0x0 => ErrClass::Ok,
            0x11 => ErrClass::ReadOnly,
            0x3 => ErrClass::AccessDenied,
            0x4 => ErrClass::NoSpace,
            0x2 | 0x5 | 0x6 | 0x7 | 0x9 => ErrClass::Invalid,
            0x8 => ErrClass::NoMemory,
            0xa | 0x10 => ErrClass::Retry,
            0xffff => ErrClass::NotSupported,
            0x12 => ErrClass::NoDevice,
            _ => ErrClass::Io,
        }
    }

    /// The `HWRM_ERR_CODE_*` name, or `None` for a code this driver does
    /// not name.
    #[must_use]
    pub const fn name(self) -> Option<&'static str> {
        Some(match self.0 {
            0x0 => "SUCCESS",
            0x1 => "FAIL",
            0x2 => "INVALID_PARAMS",
            0x3 => "RESOURCE_ACCESS_DENIED",
            0x4 => "RESOURCE_ALLOC_ERROR",
            0x5 => "INVALID_FLAGS",
            0x6 => "INVALID_ENABLES",
            0x7 => "UNSUPPORTED_TLV",
            0x8 => "NO_BUFFER",
            0x9 => "UNSUPPORTED_OPTION_ERR",
            0xa => "HOT_RESET_PROGRESS",
            0xb => "HOT_RESET_FAIL",
            0xc => "NO_FLOW_COUNTER_DURING_ALLOC",
            0xd => "KEY_HASH_COLLISION",
            0xe => "KEY_ALREADY_EXISTS",
            0xf => "HWRM_ERROR",
            0x10 => "BUSY",
            0x11 => "RESOURCE_LOCKED",
            0x12 => "PF_UNAVAILABLE",
            0x13 => "ENTITY_NOT_PRESENT",
            0x14 => "SECURE_SOC_ERROR",
            0x8000 => "TLV_ENCAPSULATED_RESPONSE",
            0xfffe => "UNKNOWN_ERR",
            0xffff => "CMD_NOT_SUPPORTED",
            _ => return None,
        })
    }
}

impl fmt::Debug for HwrmErr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl fmt::Display for HwrmErr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.name() {
            Some(n) => write!(f, "{n} ({:#x})", self.0),
            None => write!(f, "{:#x}", self.0),
        }
    }
}

/// What a firmware status means to a caller (`__hwrm_to_stderr()`'s
/// errno, named).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErrClass {
    /// Success.
    Ok,
    /// `-EROFS`: the resource is locked.
    ReadOnly,
    /// `-EACCES`.
    AccessDenied,
    /// `-ENOSPC`: out of rings, filters, contexts.
    NoSpace,
    /// `-EINVAL`: a bad parameter, flag or enable.
    Invalid,
    /// `-ENOMEM`.
    NoMemory,
    /// `-EAGAIN`: busy or a hot reset in progress.
    Retry,
    /// `-EOPNOTSUPP`.
    NotSupported,
    /// `-ENODEV`: the PF is unavailable.
    NoDevice,
    /// `-EIO`: anything else.
    Io,
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    #[test]
    fn header_and_short_input_match_hsi_h() {
        let mut b = [0u8; 24];
        put_header(&mut b, req_type::FUNC_QCAPS, 7, 0x1122_3344_5566_7788);
        assert_eq!(&b[..8], &[0x15, 0, 0xff, 0xff, 7, 0, 0xff, 0xff]);
        assert_eq!(&b[8..16], &0x1122_3344_5566_7788u64.to_le_bytes());
        let s = short_input(0x50, 0x60, 0xdead_0000);
        assert_eq!(&s[..8], &[0x50, 0, 0x21, 0x43, 0, 0, 0x60, 0]);
        assert_eq!(u64::from_le_bytes(s[8..].try_into().unwrap()), 0xdead_0000);
    }

    #[test]
    fn progress_follows_hwrm_send() {
        let h = |len, seq| RespHeader {
            error_code: HwrmErr(0),
            req_type: 0,
            seq_id: seq,
            resp_len: len,
        };
        assert_eq!(progress(&h(0, 3), 3, 1, 1024), Progress::Empty);
        assert_eq!(
            progress(&h(16, 2), 3, 1, 1024),
            Progress::OutOfSeq { seq: 2 }
        );
        assert_eq!(progress(&h(16, 3), 3, 0, 1024), Progress::Partial);
        assert_eq!(progress(&h(16, 3), 3, 1, 1024), Progress::Done);
        assert_eq!(progress(&h(4, 3), 3, 1, 1024), Progress::BadLen);
        assert_eq!(progress(&h(2000, 3), 3, 1, 1024), Progress::BadLen);
    }

    #[test]
    fn errors_classify_like_hwrm_to_stderr() {
        use std::string::ToString;
        assert_eq!(HwrmErr::BUSY.class(), ErrClass::Retry);
        assert_eq!(HwrmErr::INVALID_ENABLES.class(), ErrClass::Invalid);
        assert_eq!(HwrmErr::CMD_NOT_SUPPORTED.class(), ErrClass::NotSupported);
        assert_eq!(HwrmErr(0x42).class(), ErrClass::Io);
        assert_eq!(HwrmErr(0x4).to_string(), "RESOURCE_ALLOC_ERROR (0x4)");
    }
}
