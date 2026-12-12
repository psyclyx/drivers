//! NVMe/TCP PDUs (NVMe/TCP transport specification §3.6; Linux
//! `include/linux/nvme-tcp.h`).
//!
//! Every PDU starts with the 8-byte common header ([`Header`]): type,
//! flags, header length (`HLEN`), data offset (`PDO`) and total length
//! (`PLEN`). A header digest (4 bytes, CRC32C of the header) may follow the
//! header, the data starts at `PDO`, and a data digest (4 bytes, CRC32C of
//! the data) may follow the data:
//!
//! ```text
//! | CH (8) | PSH (HLEN - 8) | HDGST (4)? | pad | DATA | DDGST (4)? |
//! 0                         HLEN               PDO          PLEN
//! ```
//!
//! | PDU | Direction | HLEN | Here |
//! |-----|-----------|------|------|
//! | ICReq | host → controller | 128 | [`IcReq`] |
//! | ICResp | controller → host | 128 | [`IcResp`] |
//! | H2CTermReq / C2HTermReq | either | 24 | [`TermReq`] |
//! | CapsuleCmd | host → controller | 72 (8 + SQE) | [`capsule_cmd_header`] |
//! | CapsuleResp | controller → host | 24 (8 + CQE) | [`RSP_HLEN`] |
//! | H2CData / C2HData | either | 24 | [`DataPdu`], [`h2c_data_header`] |
//! | R2T | controller → host | 24 | [`R2t`] |
//!
//! Everything here is pure encode/decode over byte arrays; [`layout`]
//! validates a received header's lengths. A capture decoder, a fuzzer or a
//! target model can use these without the queue state machine.

/// PDU types (`enum nvme_tcp_pdu_type`).
pub mod pdu_type {
    /// Initialize Connection Request (`nvme_tcp_icreq`).
    pub const ICREQ: u8 = 0x0;
    /// Initialize Connection Response (`nvme_tcp_icresp`).
    pub const ICRESP: u8 = 0x1;
    /// Host to Controller Terminate Connection Request (`nvme_tcp_h2c_term`).
    pub const H2C_TERM: u8 = 0x2;
    /// Controller to Host Terminate Connection Request (`nvme_tcp_c2h_term`).
    pub const C2H_TERM: u8 = 0x3;
    /// Command Capsule (`nvme_tcp_cmd`).
    pub const CMD: u8 = 0x4;
    /// Response Capsule (`nvme_tcp_rsp`).
    pub const RSP: u8 = 0x5;
    /// Host to Controller Data (`nvme_tcp_h2c_data`).
    pub const H2C_DATA: u8 = 0x6;
    /// Controller to Host Data (`nvme_tcp_c2h_data`).
    pub const C2H_DATA: u8 = 0x7;
    /// Ready to Transfer (`nvme_tcp_r2t`).
    pub const R2T: u8 = 0x9;
}

/// Common header flags (`enum nvme_tcp_pdu_flags`).
pub mod flags {
    /// A header digest follows the header (`NVME_TCP_F_HDGST`).
    pub const HDGST: u8 = 1 << 0;
    /// A data digest follows the data (`NVME_TCP_F_DDGST`).
    pub const DDGST: u8 = 1 << 1;
    /// The last data PDU of a transfer (`NVME_TCP_F_DATA_LAST`).
    pub const DATA_LAST: u8 = 1 << 2;
    /// C2HData only: the command completed successfully, no CapsuleResp
    /// follows (`NVME_TCP_F_DATA_SUCCESS`).
    pub const DATA_SUCCESS: u8 = 1 << 3;
}

/// ICReq/ICResp `DGST` bits (`enum nvme_tcp_digest_option`).
pub mod digest_option {
    /// Header digests on (`NVME_TCP_HDR_DIGEST_ENABLE`).
    pub const HEADER: u8 = 1 << 0;
    /// Data digests on (`NVME_TCP_DATA_DIGEST_ENABLE`).
    pub const DATA: u8 = 1 << 1;
}

/// Fatal Error Status of a termination request (`enum
/// nvme_tcp_fatal_error_status`).
pub mod fes {
    /// Invalid PDU Header Field (`NVME_TCP_FES_INVALID_PDU_HDR`).
    pub const INVALID_PDU_HDR: u16 = 0x01;
    /// PDU Sequence Error (`NVME_TCP_FES_PDU_SEQ_ERR`).
    pub const PDU_SEQ_ERR: u16 = 0x02;
    /// Header Digest Error (`NVME_TCP_FES_HDR_DIGEST_ERR`).
    pub const HDR_DIGEST_ERR: u16 = 0x03;
    /// Data Transfer Out of Range (`NVME_TCP_FES_DATA_OUT_OF_RANGE`).
    pub const DATA_OUT_OF_RANGE: u16 = 0x04;
    /// Data Transfer Limit Exceeded (`NVME_TCP_FES_DATA_LIMIT_EXCEEDED`).
    pub const DATA_LIMIT_EXCEEDED: u16 = 0x05;
    /// Unsupported Parameter (`NVME_TCP_FES_UNSUPPORTED_PARAM`).
    pub const UNSUPPORTED_PARAM: u16 = 0x06;

    /// Linux `nvme_tcp_handle_c2h_term()`'s message for `fes`.
    #[must_use]
    pub const fn name(fes: u16) -> &'static str {
        match fes {
            INVALID_PDU_HDR => "Invalid PDU Header Field",
            PDU_SEQ_ERR => "PDU Sequence Error",
            HDR_DIGEST_ERR => "Header Digest Error",
            DATA_OUT_OF_RANGE => "Data Transfer Out Of Range",
            DATA_LIMIT_EXCEEDED => "Data Transfer Limit Exceeded",
            UNSUPPORTED_PARAM => "Unsupported Parameter",
            _ => "Unknown",
        }
    }
}

/// PDU Format Version 1.0 (`NVME_TCP_PFV_1_0`).
pub const PFV_1_0: u16 = 0;
/// The common header's size.
pub const CH_LEN: usize = 8;
/// ICReq and ICResp are 128 bytes, header only.
pub const IC_LEN: usize = 128;
/// CapsuleCmd header: common header + 64-byte SQE.
pub const CMD_HLEN: usize = 72;
/// CapsuleResp header: common header + 16-byte CQE.
pub const RSP_HLEN: usize = 24;
/// H2CData/C2HData header.
pub const DATA_HLEN: usize = 24;
/// R2T header.
pub const R2T_HLEN: usize = 24;
/// H2CTermReq/C2HTermReq header.
pub const TERM_HLEN: usize = 24;
/// Size of a header or data digest (`NVME_TCP_DIGEST_LENGTH`).
pub const DIGEST_LEN: usize = 4;
/// The smallest `MAXH2CDATA` a controller may report
/// (`NVME_TCP_MIN_MAXH2CDATA`).
pub const MIN_MAXH2CDATA: u32 = 4096;
/// In-capsule data a fabrics or admin command may carry
/// (`NVME_TCP_ADMIN_CCSZ`, 8 KiB).
pub const ADMIN_CCSZ: u32 = 8192;
/// Shortest C2HTermReq (`NVME_TCP_MIN_C2HTERM_PLEN`).
pub const MIN_C2HTERM_PLEN: u32 = 24;
/// Longest C2HTermReq (`NVME_TCP_MAX_C2HTERM_PLEN`).
pub const MAX_C2HTERM_PLEN: u32 = 152;
/// The discovery service's well-known port (`NVME_TCP_DISC_PORT`).
pub const DISC_PORT: u16 = 8009;

/// A received PDU a host cannot accept: the wire-level reasons, which the
/// queue turns into a connection failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PduError {
    /// A PDU type a host never receives, or receives only during the
    /// handshake.
    Type(u8),
    /// A header length other than the type's.
    HeaderLength {
        /// The PDU type.
        kind: u8,
        /// The `HLEN` received.
        hlen: u8,
    },
    /// `PDO` does not point just past the header (and its digest), or
    /// `PLEN` does not match the header, data and digests.
    Length {
        /// The PDU type.
        kind: u8,
        /// `PDO` received.
        pdo: u8,
        /// `PLEN` received.
        plen: u32,
    },
    /// Digests are on but the PDU's `HDGST` (or, with data, `DDGST`) flag
    /// is clear (Linux: "header digest flag is cleared").
    DigestFlag {
        /// The PDU type.
        kind: u8,
    },
}

impl core::fmt::Display for PduError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::Type(t) => write!(f, "unexpected pdu type {t:#x}"),
            Self::HeaderLength { kind, hlen } => {
                write!(f, "pdu type {kind:#x} has unexpected header length {hlen}")
            }
            Self::Length { kind, pdo, plen } => {
                write!(
                    f,
                    "pdu type {kind:#x}: pdo {pdo} / plen {plen} inconsistent"
                )
            }
            Self::DigestFlag { kind } => write!(f, "pdu type {kind:#x}: digest flag is cleared"),
        }
    }
}

/// Which digests a connection uses (negotiated in ICReq/ICResp; Linux
/// `queue->hdr_digest`, `queue->data_digest`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Digests {
    /// Header digests.
    pub header: bool,
    /// Data digests.
    pub data: bool,
}

impl Digests {
    /// No digests (Linux's default).
    pub const NONE: Self = Self {
        header: false,
        data: false,
    };
    /// Both digests.
    pub const BOTH: Self = Self {
        header: true,
        data: true,
    };
    /// The ICReq/ICResp `DGST` byte.
    #[must_use]
    pub const fn to_bits(self) -> u8 {
        (if self.header {
            digest_option::HEADER
        } else {
            0
        }) | (if self.data { digest_option::DATA } else { 0 })
    }
    /// From the `DGST` byte (other bits ignored).
    #[must_use]
    pub const fn from_bits(b: u8) -> Self {
        Self {
            header: b & digest_option::HEADER != 0,
            data: b & digest_option::DATA != 0,
        }
    }
    /// Bytes of header digest after each header that has one
    /// (`nvme_tcp_hdgst_len()`).
    #[must_use]
    pub const fn header_len(self) -> u32 {
        if self.header { DIGEST_LEN as u32 } else { 0 }
    }
    /// Bytes of data digest after each data section (`nvme_tcp_ddgst_len()`).
    #[must_use]
    pub const fn data_len(self) -> u32 {
        if self.data { DIGEST_LEN as u32 } else { 0 }
    }
}

/// The common header (`struct nvme_tcp_hdr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// PDU type ([`pdu_type`]).
    pub kind: u8,
    /// Flags ([`flags`]).
    pub flags: u8,
    /// Header length, excluding the header digest.
    pub hlen: u8,
    /// Data offset: where the data starts (0 if there is none).
    pub pdo: u8,
    /// Total PDU length including digests and data.
    pub plen: u32,
}

impl Header {
    /// Encode.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; CH_LEN] {
        let p = self.plen.to_le_bytes();
        [
            self.kind, self.flags, self.hlen, self.pdo, p[0], p[1], p[2], p[3],
        ]
    }
    /// Decode the first 8 bytes.
    #[must_use]
    pub const fn from_bytes(b: &[u8; CH_LEN]) -> Self {
        Self {
            kind: b[0],
            flags: b[1],
            hlen: b[2],
            pdo: b[3],
            plen: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        }
    }
    /// Decode the first 8 bytes of a slice (`None` if shorter).
    #[must_use]
    pub fn from_slice(b: &[u8]) -> Option<Self> {
        let h: &[u8; CH_LEN] = b.get(..CH_LEN)?.try_into().ok()?;
        Some(Self::from_bytes(h))
    }
    /// Does the header carry `flag`?
    #[must_use]
    pub const fn has(&self, flag: u8) -> bool {
        self.flags & flag != 0
    }
}

/// Where the data of a received PDU is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Bytes of data in the PDU.
    pub data_len: u32,
    /// Whether a data digest follows the data.
    pub data_digest: bool,
}

/// Validate a received header against the connection's digests and give
/// the length of its data (Linux `nvme_tcp_recv_pdu()`,
/// `nvme_tcp_verify_hdgst()`, `nvme_tcp_check_ddgst()`, made strict about
/// `PDO` and `PLEN` since the connection negotiated `CPDA = 0`).
///
/// `expected_hlen` is the type's header length. A header with data must
/// have `PDO = HLEN + HDGST` and `PLEN = PDO + data + DDGST`; one without
/// data has `PLEN = HLEN + HDGST`. The `HDGST` flag must match the
/// negotiated header digest, and with data digests on `DDGST` must be set
/// whenever there is data.
pub const fn layout(h: &Header, expected_hlen: usize, d: Digests) -> Result<Layout, PduError> {
    if h.hlen as usize != expected_hlen {
        return Err(PduError::HeaderLength {
            kind: h.kind,
            hlen: h.hlen,
        });
    }
    // The flag must say what was negotiated: a digest the host does not
    // expect would be read as the next header.
    if d.header != h.has(flags::HDGST) {
        return Err(PduError::DigestFlag { kind: h.kind });
    }
    let hdgst = if h.has(flags::HDGST) {
        DIGEST_LEN as u32
    } else {
        0
    };
    let head = h.hlen as u32 + hdgst;
    let bad = PduError::Length {
        kind: h.kind,
        pdo: h.pdo,
        plen: h.plen,
    };
    if h.plen < head {
        return Err(bad);
    }
    let rest = h.plen - head;
    if rest == 0 {
        // No data. A non-zero PDO is tolerated (Linux ignores it).
        return Ok(Layout {
            data_len: 0,
            data_digest: false,
        });
    }
    if h.pdo as u32 != head {
        return Err(bad);
    }
    let ddgst = h.has(flags::DDGST);
    if d.data && !ddgst {
        return Err(PduError::DigestFlag { kind: h.kind });
    }
    let dlen = if ddgst { DIGEST_LEN as u32 } else { 0 };
    if rest <= dlen {
        return Err(bad);
    }
    Ok(Layout {
        data_len: rest - dlen,
        data_digest: ddgst,
    })
}

/// The header of a CapsuleCmd carrying `inline_len` bytes of in-capsule
/// data (Linux `nvme_tcp_setup_cmd_pdu()`): `HDGST` with header digests,
/// `DDGST` only when there is data, `PDO` just past the header and digest
/// when there is data and 0 otherwise.
#[must_use]
pub const fn capsule_cmd_header(d: Digests, inline_len: u32) -> Header {
    let hdgst = d.header_len();
    let ddgst = if d.data && inline_len != 0 {
        DIGEST_LEN as u32
    } else {
        0
    };
    let mut f = 0;
    if d.header {
        f |= flags::HDGST;
    }
    if ddgst != 0 {
        f |= flags::DDGST;
    }
    Header {
        kind: pdu_type::CMD,
        flags: f,
        hlen: CMD_HLEN as u8,
        pdo: if inline_len != 0 {
            (CMD_HLEN as u32 + hdgst) as u8
        } else {
            0
        },
        plen: CMD_HLEN as u32 + hdgst + inline_len + ddgst,
    }
}

/// The header of an H2CData PDU carrying `len` bytes (Linux
/// `nvme_tcp_setup_h2c_data_pdu()`): `DATA_LAST` on the last PDU of an
/// R2T's window, digests as negotiated.
#[must_use]
pub const fn h2c_data_header(d: Digests, len: u32, last: bool) -> Header {
    let hdgst = d.header_len();
    let ddgst = d.data_len();
    let mut f = 0;
    if last {
        f |= flags::DATA_LAST;
    }
    if d.header {
        f |= flags::HDGST;
    }
    if d.data {
        f |= flags::DDGST;
    }
    Header {
        kind: pdu_type::H2C_DATA,
        flags: f,
        hlen: DATA_HLEN as u8,
        pdo: (DATA_HLEN as u32 + hdgst) as u8,
        plen: DATA_HLEN as u32 + hdgst + len + ddgst,
    }
}

fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// ICReq (`struct nvme_tcp_icreq_pdu`), 128 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IcReq {
    /// PDU format version ([`PFV_1_0`]).
    pub pfv: u16,
    /// Host PDU data alignment (Linux 0: "no alignment constraint").
    pub hpda: u8,
    /// Digests the host asks for.
    pub digests: Digests,
    /// Maximum outstanding R2Ts per command, 0's based (Linux 0: "single
    /// inflight r2t supported").
    pub maxr2t: u32,
}

impl IcReq {
    /// What Linux `nvme_tcp_init_connection()` sends.
    #[must_use]
    pub const fn linux(digests: Digests) -> Self {
        Self {
            pfv: PFV_1_0,
            hpda: 0,
            digests,
            maxr2t: 0,
        }
    }
    /// Encode, header included.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IC_LEN] {
        let mut b = [0; IC_LEN];
        b[..CH_LEN].copy_from_slice(
            &Header {
                kind: pdu_type::ICREQ,
                flags: 0,
                hlen: IC_LEN as u8,
                pdo: 0,
                plen: IC_LEN as u32,
            }
            .to_bytes(),
        );
        b[8..10].copy_from_slice(&self.pfv.to_le_bytes());
        b[10] = self.hpda;
        b[11] = self.digests.to_bits();
        b[12..16].copy_from_slice(&self.maxr2t.to_le_bytes());
        b
    }
    /// Decode the body of a 128-byte ICReq (header not checked).
    #[must_use]
    pub fn from_bytes(b: &[u8; IC_LEN]) -> Self {
        Self {
            pfv: le16(b, 8),
            hpda: b[10],
            digests: Digests::from_bits(b[11]),
            maxr2t: le32(b, 12),
        }
    }
}

/// ICResp (`struct nvme_tcp_icresp_pdu`), 128 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IcResp {
    /// PDU format version.
    pub pfv: u16,
    /// Controller PDU data alignment.
    pub cpda: u8,
    /// Digests the controller enabled.
    pub digests: Digests,
    /// Largest H2CData payload the controller accepts (`MAXH2CDATA`).
    pub maxh2cdata: u32,
}

impl IcResp {
    /// Encode, header included (for target models and tests).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IC_LEN] {
        let mut b = [0; IC_LEN];
        b[..CH_LEN].copy_from_slice(
            &Header {
                kind: pdu_type::ICRESP,
                flags: 0,
                hlen: IC_LEN as u8,
                pdo: 0,
                plen: IC_LEN as u32,
            }
            .to_bytes(),
        );
        b[8..10].copy_from_slice(&self.pfv.to_le_bytes());
        b[10] = self.cpda;
        b[11] = self.digests.to_bits();
        b[12..16].copy_from_slice(&self.maxh2cdata.to_le_bytes());
        b
    }
    /// Decode the body of a 128-byte ICResp (header not checked).
    #[must_use]
    pub fn from_bytes(b: &[u8; IC_LEN]) -> Self {
        Self {
            pfv: le16(b, 8),
            cpda: b[10],
            digests: Digests::from_bits(b[11]),
            maxh2cdata: le32(b, 12),
        }
    }
    /// Is `MAXH2CDATA` acceptable: a multiple of 4, at least
    /// [`MIN_MAXH2CDATA`] (Linux `nvme_tcp_init_connection()`)?
    #[must_use]
    pub const fn maxh2cdata_valid(&self) -> bool {
        self.maxh2cdata.is_multiple_of(4) && self.maxh2cdata >= MIN_MAXH2CDATA
    }
}

/// The 16 bytes after the common header of H2CData and C2HData
/// (`struct nvme_tcp_data_pdu`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataPdu {
    /// Command identifier.
    pub cid: u16,
    /// Transfer tag from the R2T (H2CData), 0 on C2HData.
    pub ttag: u16,
    /// Byte offset of this PDU's data within the command's data.
    pub offset: u32,
    /// Bytes of data in this PDU.
    pub length: u32,
}

impl DataPdu {
    /// Encode the 16 bytes after the common header.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 16] {
        let c = self.cid.to_le_bytes();
        let t = self.ttag.to_le_bytes();
        let o = self.offset.to_le_bytes();
        let l = self.length.to_le_bytes();
        [
            c[0], c[1], t[0], t[1], o[0], o[1], o[2], o[3], l[0], l[1], l[2], l[3], 0, 0, 0, 0,
        ]
    }
    /// Decode the 16 bytes after the common header.
    #[must_use]
    pub const fn from_bytes(b: &[u8; 16]) -> Self {
        Self {
            cid: u16::from_le_bytes([b[0], b[1]]),
            ttag: u16::from_le_bytes([b[2], b[3]]),
            offset: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            length: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        }
    }
}

/// The 16 bytes after the common header of an R2T (`struct
/// nvme_tcp_r2t_pdu`): the same layout as [`DataPdu`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct R2t {
    /// Command identifier.
    pub cid: u16,
    /// Transfer tag the H2CData PDUs must echo.
    pub ttag: u16,
    /// Offset of the requested data.
    pub offset: u32,
    /// Bytes requested.
    pub length: u32,
}

impl R2t {
    /// Encode (for target models).
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 16] {
        DataPdu {
            cid: self.cid,
            ttag: self.ttag,
            offset: self.offset,
            length: self.length,
        }
        .to_bytes()
    }
    /// Decode.
    #[must_use]
    pub const fn from_bytes(b: &[u8; 16]) -> Self {
        let d = DataPdu::from_bytes(b);
        Self {
            cid: d.cid,
            ttag: d.ttag,
            offset: d.offset,
            length: d.length,
        }
    }
}

/// The 16 bytes after the common header of a termination request (`struct
/// nvme_tcp_term_pdu`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TermReq {
    /// Fatal Error Status ([`fes`]).
    pub fes: u16,
    /// Fatal Error Information (`FEIL | FEIU << 16`): the offending byte
    /// offset or parameter.
    pub fei: u32,
}

impl TermReq {
    /// Encode the 16 bytes after the common header.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 16] {
        let f = self.fes.to_le_bytes();
        let i = self.fei.to_le_bytes();
        [
            f[0], f[1], i[0], i[1], i[2], i[3], 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ]
    }
    /// Decode.
    #[must_use]
    pub const fn from_bytes(b: &[u8; 16]) -> Self {
        Self {
            fes: u16::from_le_bytes([b[0], b[1]]),
            fei: u32::from_le_bytes([b[2], b[3], b[4], b[5]]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn icreq_matches_linux() {
        // nvme_tcp_init_connection(): hlen = plen = 128, pfv 0, maxr2t 0,
        // hpda 0, digest bits as configured.
        let b = IcReq::linux(Digests::BOTH).to_bytes();
        assert_eq!(&b[..8], &[0, 0, 128, 0, 128, 0, 0, 0]);
        assert_eq!(&b[8..16], &[0, 0, 0, 3, 0, 0, 0, 0]);
        assert!(b[16..].iter().all(|&x| x == 0));
        assert_eq!(IcReq::from_bytes(&b), IcReq::linux(Digests::BOTH));
    }

    #[test]
    fn capsule_header_matches_linux() {
        // No digests, no data: hlen 72, pdo 0, plen 72.
        let h = capsule_cmd_header(Digests::NONE, 0);
        assert_eq!(h.to_bytes(), [4, 0, 72, 0, 72, 0, 0, 0]);
        // Both digests, 512 bytes in capsule: pdo 76, plen 72+4+512+4.
        let h = capsule_cmd_header(Digests::BOTH, 512);
        assert_eq!((h.flags, h.pdo, h.plen), (3, 76, 592));
        // Data digest on but no data: DDGST clear.
        let h = capsule_cmd_header(Digests::BOTH, 0);
        assert_eq!((h.flags, h.pdo, h.plen), (1, 0, 76));
        let h = h2c_data_header(Digests::NONE, 4096, true);
        assert_eq!(h.to_bytes()[..4], [6, flags::DATA_LAST, 24, 24]);
        assert_eq!(h.plen, 24 + 4096);
    }

    #[test]
    fn layout_rules() {
        let d = Digests::BOTH;
        let rsp = Header {
            kind: pdu_type::RSP,
            flags: flags::HDGST,
            hlen: 24,
            pdo: 0,
            plen: 28,
        };
        assert_eq!(
            layout(&rsp, RSP_HLEN, d),
            Ok(Layout {
                data_len: 0,
                data_digest: false
            })
        );
        assert_eq!(
            layout(&Header { flags: 0, ..rsp }, RSP_HLEN, d),
            Err(PduError::DigestFlag { kind: 5 })
        );
        assert_eq!(
            layout(&Header { hlen: 72, ..rsp }, RSP_HLEN, d),
            Err(PduError::HeaderLength { kind: 5, hlen: 72 })
        );
        let c2h = Header {
            kind: pdu_type::C2H_DATA,
            flags: flags::HDGST | flags::DDGST | flags::DATA_LAST,
            hlen: 24,
            pdo: 28,
            plen: 28 + 100 + 4,
        };
        assert_eq!(
            layout(&c2h, DATA_HLEN, d),
            Ok(Layout {
                data_len: 100,
                data_digest: true
            })
        );
        assert!(layout(&Header { pdo: 32, ..c2h }, DATA_HLEN, d).is_err());
        assert!(layout(&Header { plen: 31, ..c2h }, DATA_HLEN, d).is_err());
        assert!(
            layout(
                &Header {
                    flags: flags::HDGST,
                    ..c2h
                },
                DATA_HLEN,
                d
            )
            .is_err()
        );
    }

    #[test]
    fn fes_names() {
        assert_eq!(fes::name(fes::HDR_DIGEST_ERR), "Header Digest Error");
        assert_eq!(fes::name(0x99), "Unknown");
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn header_roundtrip(kind: u8, flags: u8, hlen: u8, pdo: u8, plen: u32) {
            let h = Header { kind, flags, hlen, pdo, plen };
            prop_assert_eq!(Header::from_bytes(&h.to_bytes()), h);
        }
        #[test]
        fn bodies_roundtrip(cid: u16, ttag: u16, offset: u32, length: u32, fes: u16, fei: u32,
                            pfv: u16, a: u8, dg in 0u8..4, max: u32) {
            let d = DataPdu { cid, ttag, offset, length };
            prop_assert_eq!(DataPdu::from_bytes(&d.to_bytes()), d);
            let r = R2t { cid, ttag, offset, length };
            prop_assert_eq!(R2t::from_bytes(&r.to_bytes()), r);
            let t = TermReq { fes, fei };
            prop_assert_eq!(TermReq::from_bytes(&t.to_bytes()), t);
            let q = IcReq { pfv, hpda: a, digests: Digests::from_bits(dg), maxr2t: max };
            prop_assert_eq!(IcReq::from_bytes(&q.to_bytes()), q);
            let s = IcResp { pfv, cpda: a, digests: Digests::from_bits(dg), maxh2cdata: max };
            prop_assert_eq!(IcResp::from_bytes(&s.to_bytes()), s);
        }
        /// What the host builds, it accepts: every capsule and H2CData
        /// header lays out the data it carries.
        #[test]
        fn built_headers_validate(h: bool, dd: bool, len in 0u32..(1 << 24), last: bool) {
            let d = Digests { header: h, data: dd };
            let c = capsule_cmd_header(d, len);
            prop_assert_eq!(layout(&c, CMD_HLEN, d), Ok(Layout { data_len: len, data_digest: dd && len != 0 }));
            let x = h2c_data_header(d, len, last);
            if len != 0 {
                prop_assert_eq!(layout(&x, DATA_HLEN, d), Ok(Layout { data_len: len, data_digest: dd }));
            }
        }
    }
}
