//! Information Units (UAS 1.0 6.2; Linux `struct command_iu`,
//! `struct task_mgmt_iu`, `struct sense_iu`, `struct response_iu`).
//!
//! Host-to-device IUs ([`CommandIu`], [`TaskManagementIu`]) encode to
//! fixed arrays and decode with [`HostIu::parse`] (what a device model
//! does). Device-to-host IUs arrive on the status pipe and decode with
//! [`StatusIu::parse`], which is total: it reads bytes past the
//! transfer's actual length as zero, exactly what Linux sees in its
//! zero-filled `kzalloc` buffer, and never fails.

use pure_hw::ByteSource;
use pure_scsi::{Cdb, Lun};

use super::{SENSE_BUFFERSIZE, iu_id};

/// Why a host IU did not decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IuError {
    /// Fewer bytes than the IU's fixed part.
    Short {
        /// Bytes needed.
        need: usize,
        /// Bytes given.
        have: usize,
    },
    /// An IU id this decoder does not take.
    UnknownId(u8),
}

/// The task attribute of a command (UAS 6.2.2 TASK ATTRIBUTE; Linux
/// `UAS_SIMPLE_TAG` ..).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TaskAttribute {
    /// SIMPLE (what Linux always sends).
    Simple,
    /// HEAD OF QUEUE.
    HeadOfQueue,
    /// ORDERED.
    Ordered,
    /// ACA.
    Aca,
    /// A reserved value (3, 5, 6, 7).
    Reserved(u8),
}

impl TaskAttribute {
    /// From the 3-bit field.
    #[inline]
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v & 7 {
            0 => Self::Simple,
            1 => Self::HeadOfQueue,
            2 => Self::Ordered,
            4 => Self::Aca,
            v => Self::Reserved(v),
        }
    }
    /// The 3-bit field.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Simple => 0,
            Self::HeadOfQueue => 1,
            Self::Ordered => 2,
            Self::Aca => 4,
            Self::Reserved(v) => v & 7,
        }
    }
}

/// Command IU (UAS 6.2.2): 32 bytes plus `add_cdb_len` bytes of CDB
/// beyond 16.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CommandIu {
    /// TAG (1-based; equals the stream ID when streams are in use).
    pub tag: u16,
    /// COMMAND PRIORITY (4 bits).
    pub priority: u8,
    /// TASK ATTRIBUTE.
    pub attribute: TaskAttribute,
    /// ADDITIONAL CDB LENGTH in bytes (a multiple of 4; Linux writes
    /// `ALIGN(cmd_len - 16, 4)` into byte 6, which is the dword count in
    /// bits 7:2).
    pub add_cdb_len: u8,
    /// LOGICAL UNIT NUMBER.
    pub lun: Lun,
    /// CDB, zero-padded to 16 bytes.
    pub cdb: [u8; 16],
}

impl CommandIu {
    /// Size without additional CDB bytes (`sizeof(struct command_iu)`).
    pub const SIZE: usize = 32;

    /// Linux `uas_alloc_cmd_urb` for a CDB of at most 16 bytes: SIMPLE
    /// attribute, priority 0, no additional CDB.
    #[inline]
    #[must_use]
    pub fn new(tag: u16, lun: Lun, cdb: &Cdb) -> Self {
        let mut c = [0u8; 16];
        let b = cdb.as_bytes();
        c[..b.len()].copy_from_slice(b);
        Self {
            tag,
            priority: 0,
            attribute: TaskAttribute::Simple,
            add_cdb_len: 0,
            lun,
            cdb: c,
        }
    }

    /// The 32 fixed bytes.
    #[inline]
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0] = iu_id::COMMAND;
        b[2..4].copy_from_slice(&self.tag.to_be_bytes());
        b[4] = ((self.priority & 0xf) << 3) | self.attribute.raw();
        b[6] = self.add_cdb_len & 0xfc;
        b[8..16].copy_from_slice(&self.lun.0);
        b[16..32].copy_from_slice(&self.cdb);
        b
    }

    /// Bytes the IU occupies on the wire.
    #[inline]
    #[must_use]
    pub const fn wire_len(&self) -> usize {
        Self::SIZE + (self.add_cdb_len & 0xfc) as usize
    }
}

/// Task management functions (UAS 6.2.6; Linux `TMF_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TmFunction {
    /// ABORT TASK.
    AbortTask,
    /// ABORT TASK SET.
    AbortTaskSet,
    /// CLEAR TASK SET.
    ClearTaskSet,
    /// LOGICAL UNIT RESET.
    LogicalUnitReset,
    /// I_T NEXUS RESET.
    ItNexusReset,
    /// CLEAR ACA.
    ClearAca,
    /// QUERY TASK.
    QueryTask,
    /// QUERY TASK SET.
    QueryTaskSet,
    /// QUERY ASYNCHRONOUS EVENT.
    QueryAsyncEvent,
    /// Any other code.
    Other(u8),
}

impl TmFunction {
    /// From the byte.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0x01 => Self::AbortTask,
            0x02 => Self::AbortTaskSet,
            0x04 => Self::ClearTaskSet,
            0x08 => Self::LogicalUnitReset,
            0x10 => Self::ItNexusReset,
            0x40 => Self::ClearAca,
            0x80 => Self::QueryTask,
            0x81 => Self::QueryTaskSet,
            0x82 => Self::QueryAsyncEvent,
            v => Self::Other(v),
        }
    }
    /// The byte.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::AbortTask => 0x01,
            Self::AbortTaskSet => 0x02,
            Self::ClearTaskSet => 0x04,
            Self::LogicalUnitReset => 0x08,
            Self::ItNexusReset => 0x10,
            Self::ClearAca => 0x40,
            Self::QueryTask => 0x80,
            Self::QueryTaskSet => 0x81,
            Self::QueryAsyncEvent => 0x82,
            Self::Other(v) => v,
        }
    }
}

/// Task Management IU (UAS 6.2.6): 16 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TaskManagementIu {
    /// TAG of this IU (must not collide with a command in flight).
    pub tag: u16,
    /// TASK MANAGEMENT FUNCTION.
    pub function: TmFunction,
    /// TAG OF TASK TO BE MANAGED (ABORT TASK, QUERY TASK).
    pub task_tag: u16,
    /// LOGICAL UNIT NUMBER.
    pub lun: Lun,
}

impl TaskManagementIu {
    /// Size (`sizeof(struct task_mgmt_iu)`).
    pub const SIZE: usize = 16;

    /// Encode.
    #[inline]
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0] = iu_id::TASK_MGMT;
        b[2..4].copy_from_slice(&self.tag.to_be_bytes());
        b[4] = self.function.raw();
        b[6..8].copy_from_slice(&self.task_tag.to_be_bytes());
        b[8..16].copy_from_slice(&self.lun.0);
        b
    }
}

/// What the command pipe carries, decoded (the device's side).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HostIu {
    /// A Command IU.
    Command(CommandIu),
    /// A Task Management IU.
    TaskManagement(TaskManagementIu),
}

impl HostIu {
    /// Decode a command-pipe transfer of `b.len()` bytes.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, IuError> {
        let have = b.len();
        if have < 4 {
            return Err(IuError::Short { need: 4, have });
        }
        let tag = u16::from_be_bytes(b.array_at(2));
        match b.u8_at(0) {
            iu_id::COMMAND => {
                if have < CommandIu::SIZE {
                    return Err(IuError::Short {
                        need: CommandIu::SIZE,
                        have,
                    });
                }
                let pa = b.u8_at(4);
                Ok(Self::Command(CommandIu {
                    tag,
                    priority: (pa >> 3) & 0xf,
                    attribute: TaskAttribute::from_raw(pa),
                    add_cdb_len: b.u8_at(6) & 0xfc,
                    lun: Lun(b.array_at(8)),
                    cdb: b.array_at(16),
                }))
            }
            iu_id::TASK_MGMT => {
                if have < TaskManagementIu::SIZE {
                    return Err(IuError::Short {
                        need: TaskManagementIu::SIZE,
                        have,
                    });
                }
                Ok(Self::TaskManagement(TaskManagementIu {
                    tag,
                    function: TmFunction::from_raw(b.u8_at(4)),
                    task_tag: u16::from_be_bytes(b.array_at(6)),
                    lun: Lun(b.array_at(8)),
                }))
            }
            id => Err(IuError::UnknownId(id)),
        }
    }
}

/// Response codes (UAS 6.2.5; Linux `RC_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ResponseCode {
    /// TASK MANAGEMENT FUNCTION COMPLETE.
    TmfComplete,
    /// INVALID INFORMATION UNIT.
    InvalidInfoUnit,
    /// TASK MANAGEMENT FUNCTION NOT SUPPORTED.
    TmfNotSupported,
    /// TASK MANAGEMENT FUNCTION FAILED.
    TmfFailed,
    /// TASK MANAGEMENT FUNCTION SUCCEEDED.
    TmfSucceeded,
    /// INCORRECT LOGICAL UNIT NUMBER.
    IncorrectLun,
    /// OVERLAPPED TAG ATTEMPTED.
    OverlappedTag,
    /// A reserved code.
    Other(u8),
}

impl ResponseCode {
    /// From the byte.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0x00 => Self::TmfComplete,
            0x02 => Self::InvalidInfoUnit,
            0x04 => Self::TmfNotSupported,
            0x05 => Self::TmfFailed,
            0x08 => Self::TmfSucceeded,
            0x09 => Self::IncorrectLun,
            0x0a => Self::OverlappedTag,
            v => Self::Other(v),
        }
    }
    /// The byte.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::TmfComplete => 0x00,
            Self::InvalidInfoUnit => 0x02,
            Self::TmfNotSupported => 0x04,
            Self::TmfFailed => 0x05,
            Self::TmfSucceeded => 0x08,
            Self::IncorrectLun => 0x09,
            Self::OverlappedTag => 0x0a,
            Self::Other(v) => v,
        }
    }
    /// Did a task management function do what was asked (UAS 6.2.5:
    /// COMPLETE or SUCCEEDED)? Linux `uas_evaluate_response_iu` counts
    /// only SUCCEEDED as success for a *command* answered with a Response
    /// IU; for a TMF both mean done.
    #[must_use]
    pub const fn tmf_done(self) -> bool {
        matches!(self, Self::TmfComplete | Self::TmfSucceeded)
    }
}

/// Response IU (UAS 6.2.5): 8 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ResponseIu {
    /// TAG.
    pub tag: u16,
    /// ADDITIONAL RESPONSE INFORMATION.
    pub additional: [u8; 3],
    /// RESPONSE CODE.
    pub code: ResponseCode,
}

impl ResponseIu {
    /// Size (`sizeof(struct response_iu)`).
    pub const SIZE: usize = 8;
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let t = self.tag.to_be_bytes();
        let a = self.additional;
        [
            iu_id::RESPONSE,
            0,
            t[0],
            t[1],
            a[0],
            a[1],
            a[2],
            self.code.raw(),
        ]
    }
}

/// The fixed part of a Sense IU (UAS 6.2.4): what precedes the sense data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SenseIu {
    /// TAG.
    pub tag: u16,
    /// STATUS QUALIFIER.
    pub status_qualifier: u16,
    /// STATUS (SAM status byte; Linux puts it in `cmnd->result` as is).
    pub status: u8,
    /// LENGTH of the sense data that follows.
    pub length: u16,
}

impl SenseIu {
    /// Size of the fixed part.
    pub const HEADER: usize = 16;
    /// `sizeof(struct sense_iu)`: the status buffer Linux reads into.
    pub const MAX: usize = Self::HEADER + SENSE_BUFFERSIZE;

    /// The 16 header bytes.
    #[must_use]
    pub fn header(&self) -> [u8; Self::HEADER] {
        let mut b = [0u8; Self::HEADER];
        b[0] = iu_id::STATUS;
        b[2..4].copy_from_slice(&self.tag.to_be_bytes());
        b[4..6].copy_from_slice(&self.status_qualifier.to_be_bytes());
        b[6] = self.status;
        b[14..16].copy_from_slice(&self.length.to_be_bytes());
        b
    }

    /// Linux `uas_sense`: how many sense bytes to take from a status
    /// transfer that moved `actual` bytes. Nothing unless more than the
    /// header arrived; otherwise the IU's LENGTH, unless it disagrees with
    /// what arrived, in which case `min(LENGTH + 16, actual) - 16`
    /// ("urb length disagrees with IU sense data length"); never more
    /// than the sense buffer.
    #[inline]
    #[must_use]
    pub const fn sense_len(&self, actual: usize) -> usize {
        if actual <= Self::HEADER {
            return 0;
        }
        let len = self.length as usize;
        let len = if len + Self::HEADER == actual {
            len
        } else {
            let a = if len + Self::HEADER < actual {
                len + Self::HEADER
            } else {
                actual
            };
            a - Self::HEADER
        };
        if len > SENSE_BUFFERSIZE {
            SENSE_BUFFERSIZE
        } else {
            len
        }
    }
}

/// A status-pipe IU, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StatusIu {
    /// Sense IU: the command finished with `status` (and sense data when
    /// `sense_len > 0`, starting at byte 16).
    Sense(SenseIu),
    /// Response IU: a task management function finished, or the device
    /// refused a command (invalid IU, overlapped tag, wrong LUN).
    Response(ResponseIu),
    /// Read Ready: the device will send data for `tag` on the data-in
    /// pipe (USB 2 operation).
    ReadReady {
        /// TAG.
        tag: u16,
    },
    /// Write Ready: the device wants data for `tag` on the data-out pipe.
    WriteReady {
        /// TAG.
        tag: u16,
    },
    /// Any other IU id (Linux: "bogus IU").
    Unknown {
        /// IU ID.
        id: u8,
        /// TAG.
        tag: u16,
    },
}

impl StatusIu {
    /// Decode a status-pipe transfer that moved `actual` bytes into `b`.
    /// Bytes at or past `actual` (or past `b.len()`) read as zero. Total.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, actual: usize) -> Self {
        let n = actual.min(b.len());
        let mut h = [0u8; SenseIu::HEADER];
        let k = n.min(SenseIu::HEADER);
        b.read_into(0, &mut h[..k]);
        Self::from_header(&h)
    }

    /// Decode from the first 16 bytes (zero-padded).
    #[inline]
    #[must_use]
    pub fn from_header(h: &[u8; SenseIu::HEADER]) -> Self {
        let tag = u16::from_be_bytes([h[2], h[3]]);
        match h[0] {
            iu_id::STATUS => Self::Sense(SenseIu {
                tag,
                status_qualifier: u16::from_be_bytes([h[4], h[5]]),
                status: h[6],
                length: u16::from_be_bytes([h[14], h[15]]),
            }),
            iu_id::RESPONSE => Self::Response(ResponseIu {
                tag,
                additional: [h[4], h[5], h[6]],
                code: ResponseCode::from_raw(h[7]),
            }),
            iu_id::READ_READY => Self::ReadReady { tag },
            iu_id::WRITE_READY => Self::WriteReady { tag },
            id => Self::Unknown { id, tag },
        }
    }

    /// The IU's tag.
    #[inline]
    #[must_use]
    pub const fn tag(&self) -> u16 {
        match *self {
            Self::Sense(s) => s.tag,
            Self::Response(r) => r.tag,
            Self::ReadReady { tag } | Self::WriteReady { tag } | Self::Unknown { tag, .. } => tag,
        }
    }

    /// A Read/Write Ready IU (4 bytes).
    #[must_use]
    pub const fn ready_bytes(write: bool, tag: u16) -> [u8; 4] {
        let t = tag.to_be_bytes();
        [
            if write {
                iu_id::WRITE_READY
            } else {
                iu_id::READ_READY
            },
            0,
            t[0],
            t[1],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn any_lun() -> impl Strategy<Value = Lun> {
        any::<[u8; 8]>().prop_map(Lun)
    }

    #[test]
    fn command_iu_layout_matches_struct_command_iu() {
        let cdb = pure_scsi::Command::read10(0x0102_0304, 8, false, 512).cdb;
        let iu = CommandIu::new(0x0102, Lun::from_u64(3), &cdb);
        let b = iu.to_bytes();
        assert_eq!(&b[..8], &[1, 0, 1, 2, 0, 0, 0, 0]);
        assert_eq!(&b[8..16], &[0, 3, 0, 0, 0, 0, 0, 0]);
        assert_eq!(&b[16..26], cdb.as_bytes());
        assert!(b[26..].iter().all(|&x| x == 0));
        assert_eq!(iu.wire_len(), 32);
    }

    #[test]
    fn sense_len_follows_uas_sense() {
        let s = |len| SenseIu {
            tag: 1,
            status_qualifier: 0,
            status: 2,
            length: len,
        };
        // Header only or less: no sense.
        assert_eq!(s(18).sense_len(16), 0);
        assert_eq!(s(18).sense_len(3), 0);
        // Agreeing lengths.
        assert_eq!(s(18).sense_len(34), 18);
        // IU says more than arrived: what arrived.
        assert_eq!(s(96).sense_len(20), 4);
        // IU says less than arrived: the IU's length.
        assert_eq!(s(2).sense_len(40), 2);
        // Never more than the buffer.
        assert_eq!(s(500).sense_len(1000), SENSE_BUFFERSIZE);
    }

    #[test]
    fn short_status_reads_zero() {
        // A 4-byte transfer into a buffer holding a stale Sense IU: the
        // stale status byte must not be seen.
        let mut b = [0u8; 16];
        b[0] = 3;
        b[6] = 2;
        b[2..4].copy_from_slice(&5u16.to_be_bytes());
        match StatusIu::parse(&b, 4) {
            StatusIu::Sense(s) => assert_eq!((s.tag, s.status), (5, 0)),
            other => panic!("{other:?}"),
        }
        assert_eq!(StatusIu::parse(&b, 0), StatusIu::Unknown { id: 0, tag: 0 });
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 512 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn command_iu_roundtrip(tag: u16, prio in 0u8..16, attr in 0u8..8, add in 0u8..64, lun in any_lun(), cdb: [u8; 16]) {
            let iu = CommandIu { tag, priority: prio, attribute: TaskAttribute::from_raw(attr), add_cdb_len: add * 4, lun, cdb };
            let b = iu.to_bytes();
            prop_assert_eq!(HostIu::parse(&b), Ok(HostIu::Command(iu)));
        }

        #[test]
        fn tm_iu_roundtrip(tag: u16, f: u8, task: u16, lun in any_lun()) {
            let iu = TaskManagementIu { tag, function: TmFunction::from_raw(f), task_tag: task, lun };
            prop_assert_eq!(HostIu::parse(&iu.to_bytes()), Ok(HostIu::TaskManagement(iu)));
            prop_assert_eq!(TmFunction::from_raw(f).raw(), f);
        }

        #[test]
        fn host_iu_parse_is_total(b in proptest::collection::vec(any::<u8>(), 0..48)) {
            match HostIu::parse(&b[..]) {
                Ok(HostIu::Command(c)) => {
                    prop_assert!(b.len() >= 32 && b[0] == 1);
                    prop_assert_eq!(&c.to_bytes()[16..], &b[16..32]);
                }
                Ok(HostIu::TaskManagement(_)) => prop_assert!(b.len() >= 16 && b[0] == 5),
                Err(IuError::Short { need, have }) => prop_assert!(have < need),
                Err(IuError::UnknownId(id)) => prop_assert!(id != 1 && id != 5),
            }
        }

        #[test]
        fn status_iu_roundtrips(tag: u16, q: u16, st: u8, len: u16, add: [u8; 3], rc: u8, write: bool) {
            let s = SenseIu { tag, status_qualifier: q, status: st, length: len };
            prop_assert_eq!(StatusIu::parse(&s.header(), 16), StatusIu::Sense(s));
            let r = ResponseIu { tag, additional: add, code: ResponseCode::from_raw(rc) };
            prop_assert_eq!(StatusIu::parse(&r.to_bytes(), 8), StatusIu::Response(r));
            prop_assert_eq!(ResponseCode::from_raw(rc).raw(), rc);
            let rr = StatusIu::parse(&StatusIu::ready_bytes(write, tag), 4);
            prop_assert_eq!(rr, if write { StatusIu::WriteReady { tag } } else { StatusIu::ReadReady { tag } });
            prop_assert_eq!(rr.tag(), tag);
        }

        #[test]
        fn status_parse_is_total(b in proptest::collection::vec(any::<u8>(), 0..128), actual in 0usize..200) {
            let iu = StatusIu::parse(&b[..], actual);
            if let StatusIu::Sense(s) = iu {
                let n = s.sense_len(actual);
                prop_assert!(n <= SENSE_BUFFERSIZE);
                prop_assert!(n == 0 || n + 16 <= actual);
            }
        }
    }
}
