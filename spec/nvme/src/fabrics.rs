//! Fabrics commands (NVMe over Fabrics specification §3; Linux
//! `include/linux/nvme.h` `struct nvmf_connect_command`,
//! `struct nvmf_connect_data`, `struct nvmf_property_{get,set}_command`,
//! and `drivers/nvme/host/fabrics.c`).
//!
//! A fabrics host has no registers and no queue-creation commands. It
//! creates each queue with a Connect command (the admin queue's Connect
//! also allocates the controller), and reads and writes the controller's
//! [properties](crate::property) with Property Get and Property Set. All
//! three are opcode `0x7f` with a Fabrics Command Type in byte 4.
//!
//! Every builder returns an [`Sqe`] with every field but the command id and
//! the data pointer filled in (the transport chooses the SGL); every
//! `decode` is the inverse a target model uses.
//!
//! | Bytes of the SQE | Connect | Property Get / Set |
//! |------------------|---------|--------------------|
//! | 0      | opcode `0x7f` | opcode `0x7f` |
//! | 4      | FCTYPE `0x01` | FCTYPE `0x04` / `0x00` |
//! | 24..40 | SGL for the 1024-byte [`ConnectData`] | unused |
//! | 40..42 | RECFMT | ATTRIB (byte 40, bit 0: 8-byte property) |
//! | 42..44 | QID | |
//! | 44..46 | SQSIZE (0's based) | OFST (44..48) |
//! | 46     | CATTR | |
//! | 48..52 | KATO (ms) | VALUE (48..56, Set only) |

use crate::Invalid;
use crate::sqe::Sqe;

/// The opcode of every fabrics command (`nvme_fabrics_command`).
pub const OPCODE: u8 = 0x7f;

/// Fabrics Command Types (`enum nvmf_capsule_command`).
pub mod fctype {
    /// Property Set (`nvme_fabrics_type_property_set`).
    pub const PROPERTY_SET: u8 = 0x00;
    /// Connect (`nvme_fabrics_type_connect`).
    pub const CONNECT: u8 = 0x01;
    /// Property Get (`nvme_fabrics_type_property_get`).
    pub const PROPERTY_GET: u8 = 0x04;
    /// Authentication Send (`nvme_fabrics_type_auth_send`).
    pub const AUTH_SEND: u8 = 0x05;
    /// Authentication Receive (`nvme_fabrics_type_auth_receive`).
    pub const AUTH_RECEIVE: u8 = 0x06;
}

/// Byte offsets of the fabrics fields within the 64-byte SQE.
pub mod offset {
    /// Fabrics Command Type.
    pub const FCTYPE: usize = 4;
    /// Connect: Record Format.
    pub const RECFMT: usize = 40;
    /// Connect: Queue ID.
    pub const QID: usize = 42;
    /// Connect: Submission Queue Size, 0's based.
    pub const SQSIZE: usize = 44;
    /// Connect: Connect Attributes.
    pub const CATTR: usize = 46;
    /// Connect: Keep Alive Timeout, milliseconds.
    pub const KATO: usize = 48;
    /// Property Get/Set: Attributes (bit 0: size is 8 bytes).
    pub const ATTRIB: usize = 40;
    /// Property Get/Set: Offset.
    pub const OFST: usize = 44;
    /// Property Set: Value.
    pub const VALUE: usize = 48;
}

/// The Fabrics Command Type of a fabrics command; `None` for any other
/// opcode (Linux `nvme_is_fabrics()`).
#[must_use]
pub const fn fctype_of(s: &Sqe) -> Option<u8> {
    if s.opcode() == OPCODE {
        Some(s.as_bytes()[offset::FCTYPE])
    } else {
        None
    }
}

/// Name of a fabrics command type, for diagnostics (Linux
/// `nvme_fabrics_type_name`).
#[must_use]
pub const fn fctype_name(t: u8) -> &'static str {
    match t {
        fctype::PROPERTY_SET => "Property Set",
        fctype::CONNECT => "Connect",
        fctype::PROPERTY_GET => "Property Get",
        fctype::AUTH_SEND => "Authentication Send",
        fctype::AUTH_RECEIVE => "Authentication Receive",
        _ => "unknown fabrics command",
    }
}

/// The lowest controller id a target hands out (`NVME_CNTLID_MIN`).
pub const CNTLID_MIN: u16 = 1;
/// The highest controller id a target hands out (`NVME_CNTLID_MAX`).
pub const CNTLID_MAX: u16 = 0xffef;
/// "Allocate any controller": the admin queue Connect's `CNTLID` in the
/// dynamic controller model (`NVME_CNTLID_DYNAMIC`).
pub const CNTLID_DYNAMIC: u16 = 0xffff;

/// Connect Attributes bits (`CATTR`).
pub mod cattr {
    /// Disable SQ flow control (`NVME_CONNECT_DISABLE_SQFLOW`).
    pub const DISABLE_SQFLOW: u8 = 1 << 2;
}

/// Connect response DW0 bits (`NVME_CONNECT_AUTHREQ_*`).
pub mod authreq {
    /// Authentication Transaction Required (`NVME_CONNECT_AUTHREQ_ATR`).
    pub const ATR: u32 = 1 << 17;
    /// Secure Channel Concatenation Required (`NVME_CONNECT_AUTHREQ_ASCR`).
    pub const ASCR: u32 = 1 << 18;
}

const fn put_u16(s: Sqe, off: usize, v: u16) -> Sqe {
    let mut b = s.0;
    let x = v.to_le_bytes();
    b[off] = x[0];
    b[off + 1] = x[1];
    Sqe(b)
}

const fn put_u32(s: Sqe, off: usize, v: u32) -> Sqe {
    let s = put_u16(s, off, v as u16);
    put_u16(s, off + 2, (v >> 16) as u16)
}

const fn put_u64(s: Sqe, off: usize, v: u64) -> Sqe {
    let s = put_u32(s, off, v as u32);
    put_u32(s, off + 4, (v >> 32) as u32)
}

const fn get_u16(s: &Sqe, off: usize) -> u16 {
    u16::from_le_bytes([s.0[off], s.0[off + 1]])
}

const fn get_u32(s: &Sqe, off: usize) -> u32 {
    (get_u16(s, off) as u32) | ((get_u16(s, off + 2) as u32) << 16)
}

const fn get_u64(s: &Sqe, off: usize) -> u64 {
    (get_u32(s, off) as u64) | ((get_u32(s, off + 4) as u64) << 32)
}

const fn fabrics(t: u8) -> Sqe {
    let mut b = Sqe::new(OPCODE).0;
    b[offset::FCTYPE] = t;
    Sqe(b)
}

/// Connect (§3.3): create queue `qid` on the controller (Linux
/// `nvmf_connect_cmd_prep()`). The 1024-byte [`ConnectData`] travels as
/// the command's data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Connect {
    /// Record Format, 0.
    pub recfmt: u16,
    /// Queue to create: 0 for the admin queue.
    pub qid: u16,
    /// Submission queue size, 0's based (Linux: `NVME_AQ_DEPTH - 1` for
    /// the admin queue, `ctrl->sqsize` for I/O queues).
    pub sqsize: u16,
    /// Connect Attributes ([`cattr`]).
    pub cattr: u8,
    /// Keep Alive Timeout in milliseconds; admin queue only (Linux
    /// `ctrl->kato * 1000`), zero on I/O queues.
    pub kato_ms: u32,
}

impl Connect {
    /// The admin queue's Connect: `sqsize` (0's based) and the keep-alive
    /// timeout in milliseconds.
    #[must_use]
    pub const fn admin(sqsize: u16, kato_ms: u32) -> Self {
        Self {
            recfmt: 0,
            qid: 0,
            sqsize,
            cattr: 0,
            kato_ms,
        }
    }
    /// An I/O queue's Connect (no keep-alive timeout: Linux sets `kato`
    /// only for `qid == 0`).
    #[must_use]
    pub const fn io(qid: u16, sqsize: u16) -> Self {
        Self {
            recfmt: 0,
            qid,
            sqsize,
            cattr: 0,
            kato_ms: 0,
        }
    }
    /// Encode (data pointer left for the transport).
    #[must_use]
    pub const fn encode(self) -> Sqe {
        let mut s = fabrics(fctype::CONNECT);
        s = put_u16(s, offset::RECFMT, self.recfmt);
        s = put_u16(s, offset::QID, self.qid);
        s = put_u16(s, offset::SQSIZE, self.sqsize);
        s.0[offset::CATTR] = self.cattr;
        put_u32(s, offset::KATO, self.kato_ms)
    }
    /// Decode; `None` if not a Connect.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match fctype_of(s) {
            Some(fctype::CONNECT) => Some(Self {
                recfmt: get_u16(s, offset::RECFMT),
                qid: get_u16(s, offset::QID),
                sqsize: get_u16(s, offset::SQSIZE),
                cattr: s.0[offset::CATTR],
                kato_ms: get_u32(s, offset::KATO),
            }),
            _ => None,
        }
    }
}

/// What a successful Connect's DW0 says (Linux `nvmf_connect_admin_queue()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnectResult {
    /// The controller id the target allocated (admin queue Connect).
    pub cntlid: u16,
    /// Authentication required ([`authreq::ATR`]).
    pub auth_required: bool,
    /// Secure channel concatenation required ([`authreq::ASCR`]).
    pub secure_concat_required: bool,
}

impl ConnectResult {
    /// Decode a Connect completion's DW0.
    #[must_use]
    pub const fn from_result(dw0: u32) -> Self {
        Self {
            cntlid: dw0 as u16,
            auth_required: dw0 & authreq::ATR != 0,
            secure_concat_required: dw0 & authreq::ASCR != 0,
        }
    }
    /// Encode (for target models).
    #[must_use]
    pub const fn to_result(self) -> u32 {
        self.cntlid as u32
            | if self.auth_required { authreq::ATR } else { 0 }
            | if self.secure_concat_required {
                authreq::ASCR
            } else {
                0
            }
    }
}

/// Where a `CONNECT_INVALID_PARAM` completion says the bad field is (Linux
/// `nvmf_log_connect_error()`): DW0 bits 15:0 are the byte offset, bit 16
/// says whether it is in the [`ConnectData`] or the SQE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InvalidParam {
    /// A byte of the command's SQE (`offset` 42 is `QID`).
    Sqe {
        /// Byte offset within the SQE.
        offset: u16,
    },
    /// A byte of the Connect data (16 is `CNTLID`, 256 `SUBNQN`, 512 `HOSTNQN`).
    Data {
        /// Byte offset within the [`ConnectData`].
        offset: u16,
    },
}

impl InvalidParam {
    /// Decode the DW0 of a `CONNECT_INVALID_PARAM` completion.
    #[must_use]
    pub const fn from_result(dw0: u32) -> Self {
        if dw0 >> 16 != 0 {
            Self::Data { offset: dw0 as u16 }
        } else {
            Self::Sqe { offset: dw0 as u16 }
        }
    }
    /// Encode (for target models).
    #[must_use]
    pub const fn to_result(self) -> u32 {
        match self {
            Self::Sqe { offset } => offset as u32,
            Self::Data { offset } => (1 << 16) | offset as u32,
        }
    }
}

/// An NVMe Qualified Name (NVMe base spec §4.7): at most
/// [`Nqn::MAX`] bytes of UTF-8, NUL padded in a 256-byte field.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Nqn {
    bytes: [u8; Nqn::MAX],
    len: u8,
}

impl Nqn {
    /// Longest NQN (`NVMF_NQN_SIZE`).
    pub const MAX: usize = 223;
    /// The size of an NQN field in a structure (`NVMF_NQN_FIELD_LEN`).
    pub const FIELD: usize = 256;
    /// The well-known discovery subsystem (`NVME_DISC_SUBSYS_NAME`).
    pub const DISCOVERY: &'static str = "nqn.2014-08.org.nvmexpress.discovery";

    /// An NQN from its text; [`Invalid::NqnLength`] if empty, longer than
    /// [`Nqn::MAX`] or containing a NUL.
    pub const fn new(text: &[u8]) -> Result<Self, Invalid> {
        if text.is_empty() || text.len() > Self::MAX {
            return Err(Invalid::NqnLength(text.len()));
        }
        let mut bytes = [0; Self::MAX];
        let mut i = 0;
        while i < text.len() {
            if text[i] == 0 {
                return Err(Invalid::NqnLength(i));
            }
            bytes[i] = text[i];
            i += 1;
        }
        Ok(Self {
            bytes,
            len: text.len() as u8,
        })
    }
    /// Read the NUL-terminated name in a 256-byte field.
    pub fn from_field(field: &[u8]) -> Result<Self, Invalid> {
        let end = field.iter().position(|&b| b == 0).unwrap_or(field.len());
        Self::new(&field[..end])
    }
    /// The name.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
    /// The 256-byte NUL-padded field (Linux `strscpy(.., NVMF_NQN_SIZE)`).
    #[must_use]
    pub fn to_field(&self) -> [u8; Self::FIELD] {
        let mut f = [0; Self::FIELD];
        f[..self.len as usize].copy_from_slice(self.as_bytes());
        f
    }
}

impl core::fmt::Debug for Nqn {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match core::str::from_utf8(self.as_bytes()) {
            Ok(s) => write!(f, "Nqn({s:?})"),
            Err(_) => write!(f, "Nqn({:?})", self.as_bytes()),
        }
    }
}

/// The data of a Connect command (`struct nvmf_connect_data`, 1024 bytes;
/// Linux `nvmf_connect_data_prep()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnectData {
    /// Host Identifier (a UUID; Linux `opts->host->id`).
    pub hostid: [u8; 16],
    /// Controller id: [`CNTLID_DYNAMIC`] on the admin queue, the id the
    /// admin Connect returned on I/O queues.
    pub cntlid: u16,
    /// The subsystem to connect to.
    pub subsysnqn: Nqn,
    /// This host's name.
    pub hostnqn: Nqn,
}

/// Byte offsets of [`ConnectData`] fields.
pub mod data_offset {
    /// Host Identifier, 16 bytes.
    pub const HOSTID: usize = 0;
    /// Controller id.
    pub const CNTLID: usize = 16;
    /// Subsystem NQN, 256 bytes.
    pub const SUBSYSNQN: usize = 256;
    /// Host NQN, 256 bytes.
    pub const HOSTNQN: usize = 512;
}

impl ConnectData {
    /// Size of the structure.
    pub const SIZE: usize = 1024;

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0; Self::SIZE];
        b[data_offset::HOSTID..data_offset::HOSTID + 16].copy_from_slice(&self.hostid);
        b[data_offset::CNTLID..data_offset::CNTLID + 2].copy_from_slice(&self.cntlid.to_le_bytes());
        b[data_offset::SUBSYSNQN..data_offset::SUBSYSNQN + Nqn::FIELD]
            .copy_from_slice(&self.subsysnqn.to_field());
        b[data_offset::HOSTNQN..data_offset::HOSTNQN + Nqn::FIELD]
            .copy_from_slice(&self.hostnqn.to_field());
        b
    }
    /// Decode the first 1024 bytes of `b`.
    pub fn from_bytes(b: &[u8]) -> Result<Self, Invalid> {
        if b.len() < Self::SIZE {
            return Err(Invalid::BufferTooSmall {
                need: Self::SIZE,
                have: b.len(),
            });
        }
        let mut hostid = [0; 16];
        hostid.copy_from_slice(&b[..16]);
        Ok(Self {
            hostid,
            cntlid: u16::from_le_bytes([b[data_offset::CNTLID], b[data_offset::CNTLID + 1]]),
            subsysnqn: Nqn::from_field(
                &b[data_offset::SUBSYSNQN..data_offset::SUBSYSNQN + Nqn::FIELD],
            )?,
            hostnqn: Nqn::from_field(&b[data_offset::HOSTNQN..data_offset::HOSTNQN + Nqn::FIELD])?,
        })
    }
}

/// Property Get (§3.5): read the property at `offset` (Linux
/// `nvmf_reg_read32()`, `nvmf_reg_read64()`). The value comes back in the
/// completion's DW0 and DW1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PropertyGet {
    /// Property offset ([`crate::property::offset`]).
    pub offset: u32,
    /// An 8-byte property (`attrib = 1`).
    pub wide: bool,
}

impl PropertyGet {
    /// Read the property at `offset` with the width it has
    /// ([`crate::property::is_64bit`]).
    #[must_use]
    pub const fn of(offset: u32) -> Self {
        Self {
            offset,
            wide: crate::property::is_64bit(offset),
        }
    }
    /// Encode.
    #[must_use]
    pub const fn encode(self) -> Sqe {
        let mut s = fabrics(fctype::PROPERTY_GET);
        s.0[offset::ATTRIB] = self.wide as u8;
        put_u32(s, offset::OFST, self.offset)
    }
    /// Decode; `None` if not a Property Get.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match fctype_of(s) {
            Some(fctype::PROPERTY_GET) => Some(Self {
                offset: get_u32(s, offset::OFST),
                wide: s.0[offset::ATTRIB] & 1 != 0,
            }),
            _ => None,
        }
    }
}

/// Property Set (§3.6): write `value` to the property at `offset` (Linux
/// `nvmf_reg_write32()`, which always writes 4 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PropertySet {
    /// Property offset ([`crate::property::offset`]).
    pub offset: u32,
    /// An 8-byte property (`attrib = 1`).
    pub wide: bool,
    /// The value (the low 4 bytes for a 4-byte property).
    pub value: u64,
}

impl PropertySet {
    /// Write a 4-byte property, as Linux does.
    #[must_use]
    pub const fn u32(offset: u32, value: u32) -> Self {
        Self {
            offset,
            wide: false,
            value: value as u64,
        }
    }
    /// Encode.
    #[must_use]
    pub const fn encode(self) -> Sqe {
        let mut s = fabrics(fctype::PROPERTY_SET);
        s.0[offset::ATTRIB] = self.wide as u8;
        s = put_u32(s, offset::OFST, self.offset);
        put_u64(s, offset::VALUE, self.value)
    }
    /// Decode; `None` if not a Property Set.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match fctype_of(s) {
            Some(fctype::PROPERTY_SET) => Some(Self {
                offset: get_u32(s, offset::OFST),
                wide: s.0[offset::ATTRIB] & 1 != 0,
                value: get_u64(s, offset::VALUE),
            }),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::property;
    use proptest::prelude::*;

    #[test]
    fn connect_matches_linux_layout() {
        // nvmf_connect_cmd_prep(ctrl, 0): sqsize = NVME_AQ_DEPTH - 1, kato = 5 s
        let s = Connect::admin(31, 5000).encode().with_cid(7);
        let b = s.as_bytes();
        assert_eq!(b[0], 0x7f);
        assert_eq!(b[4], 0x01);
        assert_eq!(&b[2..4], &7u16.to_le_bytes());
        assert_eq!(&b[42..44], &0u16.to_le_bytes());
        assert_eq!(&b[44..46], &31u16.to_le_bytes());
        assert_eq!(&b[48..52], &5000u32.to_le_bytes());
        assert_eq!(fctype_of(&s), Some(fctype::CONNECT));
        assert_eq!(fctype_of(&Sqe::new(0x06)), None);
        let io = Connect::io(3, 127).encode();
        assert_eq!(&io.as_bytes()[42..44], &3u16.to_le_bytes());
        assert_eq!(&io.as_bytes()[48..52], &[0; 4]);
    }

    #[test]
    fn property_commands_match_linux_layout() {
        // nvmf_reg_read64(ctrl, NVME_REG_CAP): attrib = 1
        let g = PropertyGet::of(property::offset::CAP).encode();
        assert_eq!(g.as_bytes()[4], fctype::PROPERTY_GET);
        assert_eq!(g.as_bytes()[40], 1);
        assert_eq!(&g.as_bytes()[44..48], &0u32.to_le_bytes());
        let g = PropertyGet::of(property::offset::CSTS).encode();
        assert_eq!(g.as_bytes()[40], 0);
        assert_eq!(&g.as_bytes()[44..48], &0x1cu32.to_le_bytes());
        // nvmf_reg_write32(ctrl, NVME_REG_CC, 0x460001)
        let s = PropertySet::u32(property::offset::CC, 0x46_0001).encode();
        assert_eq!(s.as_bytes()[4], fctype::PROPERTY_SET);
        assert_eq!(s.as_bytes()[40], 0);
        assert_eq!(&s.as_bytes()[44..48], &0x14u32.to_le_bytes());
        assert_eq!(&s.as_bytes()[48..56], &0x46_0001u64.to_le_bytes());
    }

    #[test]
    fn connect_data_layout() {
        let d = ConnectData {
            hostid: [0xab; 16],
            cntlid: CNTLID_DYNAMIC,
            subsysnqn: Nqn::new(b"nqn.2024-01.io.example:disk").unwrap(),
            hostnqn: Nqn::new(b"nqn.2014-08.org.nvmexpress:uuid:1").unwrap(),
        };
        let b = d.to_bytes();
        assert_eq!(&b[..16], &[0xab; 16]);
        assert_eq!(&b[16..18], &[0xff, 0xff]);
        assert_eq!(&b[256..283], b"nqn.2024-01.io.example:disk");
        assert_eq!(b[283], 0);
        assert_eq!(&b[512..545], b"nqn.2014-08.org.nvmexpress:uuid:1");
        assert_eq!(ConnectData::from_bytes(&b), Ok(d));
        assert!(ConnectData::from_bytes(&b[..1000]).is_err());
    }

    #[test]
    fn nqn_limits() {
        assert!(Nqn::new(&[b'a'; Nqn::MAX]).is_ok());
        assert_eq!(Nqn::new(&[b'a'; 224]), Err(Invalid::NqnLength(224)));
        assert_eq!(Nqn::new(b""), Err(Invalid::NqnLength(0)));
        assert_eq!(Nqn::new(b"a\0b"), Err(Invalid::NqnLength(1)));
        assert_eq!(
            Nqn::new(Nqn::DISCOVERY.as_bytes()).unwrap().as_bytes(),
            Nqn::DISCOVERY.as_bytes()
        );
    }

    #[test]
    fn connect_results() {
        let r = ConnectResult::from_result(0x0002_0005);
        assert_eq!(r.cntlid, 5);
        assert!(r.auth_required && !r.secure_concat_required);
        assert_eq!(
            InvalidParam::from_result(42),
            InvalidParam::Sqe { offset: 42 }
        );
        assert_eq!(
            InvalidParam::from_result(0x1_0200),
            InvalidParam::Data { offset: 512 }
        );
        assert_eq!(fctype_name(fctype::CONNECT), "Connect");
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn connect_roundtrip(recfmt: u16, qid: u16, sqsize: u16, cattr: u8, kato_ms: u32, cid: u16) {
            let c = Connect { recfmt, qid, sqsize, cattr, kato_ms };
            let s = c.encode().with_cid(cid);
            prop_assert_eq!(Connect::decode(&s), Some(c));
            prop_assert_eq!(s.cid(), cid);
            prop_assert_eq!(PropertyGet::decode(&s), None);
        }
        #[test]
        fn property_roundtrip(offset: u32, wide: bool, value: u64) {
            let g = PropertyGet { offset, wide };
            prop_assert_eq!(PropertyGet::decode(&g.encode()), Some(g));
            let p = PropertySet { offset, wide, value };
            prop_assert_eq!(PropertySet::decode(&p.encode()), Some(p));
            prop_assert_eq!(Connect::decode(&p.encode()), None);
        }
        #[test]
        fn connect_result_roundtrip(cntlid: u16, a: bool, s: bool, off: u16, data: bool) {
            let r = ConnectResult { cntlid, auth_required: a, secure_concat_required: s };
            prop_assert_eq!(ConnectResult::from_result(r.to_result()), r);
            let p = if data { InvalidParam::Data { offset: off } } else { InvalidParam::Sqe { offset: off } };
            prop_assert_eq!(InvalidParam::from_result(p.to_result()), p);
        }
        #[test]
        fn connect_data_roundtrip(hostid: [u8; 16], cntlid: u16,
                                  sub in proptest::collection::vec(1u8..=255, 1..=223),
                                  host in proptest::collection::vec(1u8..=255, 1..=223)) {
            let d = ConnectData { hostid, cntlid, subsysnqn: Nqn::new(&sub).unwrap(), hostnqn: Nqn::new(&host).unwrap() };
            prop_assert_eq!(ConnectData::from_bytes(&d.to_bytes()), Ok(d));
        }
    }
}
