//! virtio-scsi on-the-wire structures (`include/uapi/linux/virtio_scsi.h`):
//! the request and response of the request queues, the task-management and
//! asynchronous-notification messages of the control queue, the event,
//! LUN addressing, configuration offsets. Pure codecs over bytes.

use pure_hw::ByteSource;

use crate::error::Invalid;

/// `VIRTIO_SCSI_CDB_DEFAULT_SIZE`: what Linux writes to `cdb_size`.
pub const CDB_SIZE: usize = 32;
/// `VIRTIO_SCSI_SENSE_DEFAULT_SIZE`: what Linux writes to `sense_size`.
pub const SENSE_SIZE: usize = 96;
/// `VIRTIO_SCSI_F_INOUT`: a request may have both data-out and data-in.
pub const F_INOUT: u32 = 0;
/// `VIRTIO_SCSI_F_HOTPLUG`: transport reset events for hot plug.
pub const F_HOTPLUG: u32 = 1;
/// `VIRTIO_SCSI_F_CHANGE`: parameter change events.
pub const F_CHANGE: u32 = 2;
/// `VIRTIO_SCSI_F_T10_PI`: protection information.
pub const F_T10_PI: u32 = 3;
/// `VIRTIO_SCSI_S_OK`.
pub const S_OK: u8 = 0;
/// `VIRTIO_SCSI_S_OVERRUN`.
pub const S_OVERRUN: u8 = 1;
/// `VIRTIO_SCSI_S_ABORTED`.
pub const S_ABORTED: u8 = 2;
/// `VIRTIO_SCSI_S_BAD_TARGET`.
pub const S_BAD_TARGET: u8 = 3;
/// `VIRTIO_SCSI_S_RESET`.
pub const S_RESET: u8 = 4;
/// `VIRTIO_SCSI_S_BUSY`.
pub const S_BUSY: u8 = 5;
/// `VIRTIO_SCSI_S_TRANSPORT_FAILURE`.
pub const S_TRANSPORT_FAILURE: u8 = 6;
/// `VIRTIO_SCSI_S_TARGET_FAILURE`.
pub const S_TARGET_FAILURE: u8 = 7;
/// `VIRTIO_SCSI_S_NEXUS_FAILURE`.
pub const S_NEXUS_FAILURE: u8 = 8;
/// `VIRTIO_SCSI_S_FAILURE`.
pub const S_FAILURE: u8 = 9;
/// `VIRTIO_SCSI_S_FUNCTION_SUCCEEDED` (TMF).
pub const S_FUNCTION_SUCCEEDED: u8 = 10;
/// `VIRTIO_SCSI_S_FUNCTION_REJECTED` (TMF).
pub const S_FUNCTION_REJECTED: u8 = 11;
/// `VIRTIO_SCSI_S_INCORRECT_LUN`.
pub const S_INCORRECT_LUN: u8 = 12;
/// `VIRTIO_SCSI_T_TMF`.
pub const T_TMF: u32 = 0;
/// `VIRTIO_SCSI_T_AN_QUERY`.
pub const T_AN_QUERY: u32 = 1;
/// `VIRTIO_SCSI_T_AN_SUBSCRIBE`.
pub const T_AN_SUBSCRIBE: u32 = 2;
/// `VIRTIO_SCSI_T_TMF_ABORT_TASK`.
pub const TMF_ABORT_TASK: u32 = 0;
/// `VIRTIO_SCSI_T_TMF_ABORT_TASK_SET`.
pub const TMF_ABORT_TASK_SET: u32 = 1;
/// `VIRTIO_SCSI_T_TMF_CLEAR_ACA`.
pub const TMF_CLEAR_ACA: u32 = 2;
/// `VIRTIO_SCSI_T_TMF_CLEAR_TASK_SET`.
pub const TMF_CLEAR_TASK_SET: u32 = 3;
/// `VIRTIO_SCSI_T_TMF_I_T_NEXUS_RESET`.
pub const TMF_I_T_NEXUS_RESET: u32 = 4;
/// `VIRTIO_SCSI_T_TMF_LOGICAL_UNIT_RESET` (`virtscsi_device_reset()`).
pub const TMF_LOGICAL_UNIT_RESET: u32 = 5;
/// `VIRTIO_SCSI_T_TMF_QUERY_TASK`.
pub const TMF_QUERY_TASK: u32 = 6;
/// `VIRTIO_SCSI_T_TMF_QUERY_TASK_SET`.
pub const TMF_QUERY_TASK_SET: u32 = 7;
/// `VIRTIO_SCSI_T_EVENTS_MISSED`: or'ed into `event`.
pub const T_EVENTS_MISSED: u32 = 0x8000_0000;
/// `VIRTIO_SCSI_T_NO_EVENT`.
pub const T_NO_EVENT: u32 = 0;
/// `VIRTIO_SCSI_T_TRANSPORT_RESET`.
pub const T_TRANSPORT_RESET: u32 = 1;
/// `VIRTIO_SCSI_T_ASYNC_NOTIFY`.
pub const T_ASYNC_NOTIFY: u32 = 2;
/// `VIRTIO_SCSI_T_PARAM_CHANGE`.
pub const T_PARAM_CHANGE: u32 = 3;
/// `VIRTIO_SCSI_EVT_RESET_HARD`.
pub const EVT_RESET_HARD: u32 = 0;
/// `VIRTIO_SCSI_EVT_RESET_RESCAN`: a LUN appeared.
pub const EVT_RESET_RESCAN: u32 = 1;
/// `VIRTIO_SCSI_EVT_RESET_REMOVED`: a LUN went away.
pub const EVT_RESET_REMOVED: u32 = 2;
/// `VIRTIO_SCSI_S_SIMPLE` task attribute.
pub const ATTR_SIMPLE: u8 = 0;
/// `VIRTIO_SCSI_S_ORDERED`.
pub const ATTR_ORDERED: u8 = 1;
/// `VIRTIO_SCSI_S_HEAD`.
pub const ATTR_HEAD: u8 = 2;
/// `VIRTIO_SCSI_S_ACA`.
pub const ATTR_ACA: u8 = 3;
/// Bytes of `virtio_scsi_cmd_req` before the CDB.
pub const REQ_HDR_LEN: usize = 19;
/// `sizeof(struct virtio_scsi_cmd_req)` with the default CDB size.
pub const REQ_LEN: usize = REQ_HDR_LEN + CDB_SIZE;
/// Bytes of `virtio_scsi_cmd_resp` before the sense data.
pub const RESP_HDR_LEN: usize = 12;
/// `sizeof(struct virtio_scsi_cmd_resp)` with the default sense size.
pub const RESP_LEN: usize = RESP_HDR_LEN + SENSE_SIZE;
/// `sizeof(struct virtio_scsi_ctrl_tmf_req)`.
pub const TMF_REQ_LEN: usize = 24;
/// `sizeof(struct virtio_scsi_ctrl_tmf_resp)`.
pub const TMF_RESP_LEN: usize = 1;
/// `sizeof(struct virtio_scsi_ctrl_an_req)`.
pub const AN_REQ_LEN: usize = 16;
/// `sizeof(struct virtio_scsi_ctrl_an_resp)`.
pub const AN_RESP_LEN: usize = 5;
/// `sizeof(struct virtio_scsi_event)`.
pub const EVENT_LEN: usize = 16;
/// The largest LUN the single-level addressing carries (`0x40 | (lun >> 8)`
/// leaves 14 bits).
pub const MAX_LUN: u16 = 0x3fff;

/// `struct virtio_scsi_config` field offsets.
pub mod config {
    /// `num_queues` (u32): request queues.
    pub const NUM_QUEUES: usize = 0;
    /// `seg_max` (u32).
    pub const SEG_MAX: usize = 4;
    /// `max_sectors` (u32).
    pub const MAX_SECTORS: usize = 8;
    /// `cmd_per_lun` (u32).
    pub const CMD_PER_LUN: usize = 12;
    /// `event_info_size` (u32).
    pub const EVENT_INFO_SIZE: usize = 16;
    /// `sense_size` (u32, rw).
    pub const SENSE_SIZE: usize = 20;
    /// `cdb_size` (u32, rw).
    pub const CDB_SIZE: usize = 24;
    /// `max_channel` (u16).
    pub const MAX_CHANNEL: usize = 28;
    /// `max_target` (u16).
    pub const MAX_TARGET: usize = 30;
    /// `max_lun` (u32).
    pub const MAX_LUN: usize = 32;
    /// Bytes.
    pub const LEN: usize = 36;
}

/// The 8-byte LUN field, in the single-level format
/// `virtio_scsi_init_hdr()` writes: `[1, target, 0x40 | lun >> 8, lun, 0,
/// 0, 0, 0]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Lun(pub [u8; 8]);

impl Lun {
    /// Address `lun` of `target` (`lun <= MAX_LUN`).
    pub const fn new(target: u8, lun: u16) -> Result<Self, Invalid> {
        if lun > MAX_LUN {
            return Err(Invalid::Lun(lun));
        }
        Ok(Self([
            1,
            target,
            (lun >> 8) as u8 | 0x40,
            lun as u8,
            0,
            0,
            0,
            0,
        ]))
    }
    /// The target and LUN, as `virtscsi_handle_transport_reset()` reads
    /// them (`lun[1]`, `lun[2] << 8 | lun[3]`; the top two bits of byte 2
    /// are the address method).
    #[must_use]
    pub const fn decode(&self) -> (u8, u16) {
        (
            self.0[1],
            ((self.0[2] & 0x3f) as u16) << 8 | self.0[3] as u16,
        )
    }
    /// Is this the single-level format this driver writes?
    #[must_use]
    pub const fn is_single_level(&self) -> bool {
        self.0[0] == 1 && self.0[2] & 0xc0 == 0x40
    }
}

/// `struct virtio_scsi_cmd_req` without its CDB.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CmdReq {
    /// The LUN.
    pub lun: Lun,
    /// Command identifier, echoed nowhere by the device (Linux puts the
    /// `scsi_cmnd` pointer here); free for the driver.
    pub tag: u64,
    /// `VIRTIO_SCSI_S_SIMPLE` etc.
    pub task_attr: u8,
    /// SAM priority.
    pub prio: u8,
    /// Command reference number.
    pub crn: u8,
}

impl CmdReq {
    /// Encode with `cdb` into `REQ_LEN` bytes (the CDB zero-padded to
    /// `CDB_SIZE`; a longer CDB is `Invalid::Length`).
    pub fn encode(&self, cdb: &[u8]) -> Result<[u8; REQ_LEN], Invalid> {
        if cdb.len() > CDB_SIZE {
            return Err(Invalid::Length(cdb.len() as u32));
        }
        let mut b = [0u8; REQ_LEN];
        b[0..8].copy_from_slice(&self.lun.0);
        b[8..16].copy_from_slice(&self.tag.to_le_bytes());
        b[16] = self.task_attr;
        b[17] = self.prio;
        b[18] = self.crn;
        b[REQ_HDR_LEN..REQ_HDR_LEN + cdb.len()].copy_from_slice(cdb);
        Ok(b)
    }
    /// Decode the header; the CDB follows at `REQ_HDR_LEN`.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            lun: Lun(b.array_at(0)),
            tag: b.u64_at(8),
            task_attr: b.u8_at(16),
            prio: b.u8_at(17),
            crn: b.u8_at(18),
        }
    }
}

/// `struct virtio_scsi_cmd_resp` without its sense bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CmdResp {
    /// Bytes of sense data that follow.
    pub sense_len: u32,
    /// Residual data bytes.
    pub resid: u32,
    /// Status qualifier.
    pub status_qualifier: u16,
    /// SCSI status (`SAM_STAT_*`).
    pub status: u8,
    /// `VIRTIO_SCSI_S_*`.
    pub response: u8,
}

impl CmdResp {
    /// Encode the header (sense excluded).
    #[must_use]
    pub fn encode(&self) -> [u8; RESP_HDR_LEN] {
        let mut b = [0u8; RESP_HDR_LEN];
        b[0..4].copy_from_slice(&self.sense_len.to_le_bytes());
        b[4..8].copy_from_slice(&self.resid.to_le_bytes());
        b[8..10].copy_from_slice(&self.status_qualifier.to_le_bytes());
        b[10] = self.status;
        b[11] = self.response;
        b
    }
    /// Decode the header; the sense bytes follow at `RESP_HDR_LEN`.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            sense_len: b.u32_at(0),
            resid: b.u32_at(4),
            status_qualifier: b.u16_at(8),
            status: b.u8_at(10),
            response: b.u8_at(11),
        }
    }
    /// The response code.
    #[inline]
    #[must_use]
    pub const fn response(&self) -> Response {
        Response::from_u8(self.response)
    }
    /// Bytes of sense data present (`min(sense_len, SENSE_SIZE)`, as
    /// `virtscsi_complete_cmd()` copies).
    #[must_use]
    pub const fn sense_bytes(&self) -> usize {
        if self.sense_len as usize > SENSE_SIZE {
            SENSE_SIZE
        } else {
            self.sense_len as usize
        }
    }
}

/// A `VIRTIO_SCSI_S_*` response code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// `OK`.
    Ok,
    /// `OVERRUN` (`DID_ERROR`).
    Overrun,
    /// `ABORTED` (`DID_ABORT`).
    Aborted,
    /// `BAD_TARGET` (`DID_BAD_TARGET`).
    BadTarget,
    /// `RESET` (`DID_RESET`).
    Reset,
    /// `BUSY` (`DID_BUS_BUSY`).
    Busy,
    /// `TRANSPORT_FAILURE` (`DID_TRANSPORT_DISRUPTED`).
    TransportFailure,
    /// `TARGET_FAILURE` (`DID_BAD_TARGET`).
    TargetFailure,
    /// `NEXUS_FAILURE` (`SAM_STAT_RESERVATION_CONFLICT`).
    NexusFailure,
    /// `FAILURE` (`DID_ERROR`).
    Failure,
    /// `FUNCTION_SUCCEEDED` (a TMF did its job).
    FunctionSucceeded,
    /// `FUNCTION_REJECTED`.
    FunctionRejected,
    /// `INCORRECT_LUN`.
    IncorrectLun,
    /// Anything else ("Unknown response", treated as `FAILURE`).
    Other(u8),
}

impl Response {
    /// Decode.
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            S_OK => Self::Ok,
            S_OVERRUN => Self::Overrun,
            S_ABORTED => Self::Aborted,
            S_BAD_TARGET => Self::BadTarget,
            S_RESET => Self::Reset,
            S_BUSY => Self::Busy,
            S_TRANSPORT_FAILURE => Self::TransportFailure,
            S_TARGET_FAILURE => Self::TargetFailure,
            S_NEXUS_FAILURE => Self::NexusFailure,
            S_FAILURE => Self::Failure,
            S_FUNCTION_SUCCEEDED => Self::FunctionSucceeded,
            S_FUNCTION_REJECTED => Self::FunctionRejected,
            S_INCORRECT_LUN => Self::IncorrectLun,
            o => Self::Other(o),
        }
    }
    /// The code.
    #[must_use]
    pub const fn to_u8(self) -> u8 {
        match self {
            Self::Ok => S_OK,
            Self::Overrun => S_OVERRUN,
            Self::Aborted => S_ABORTED,
            Self::BadTarget => S_BAD_TARGET,
            Self::Reset => S_RESET,
            Self::Busy => S_BUSY,
            Self::TransportFailure => S_TRANSPORT_FAILURE,
            Self::TargetFailure => S_TARGET_FAILURE,
            Self::NexusFailure => S_NEXUS_FAILURE,
            Self::Failure => S_FAILURE,
            Self::FunctionSucceeded => S_FUNCTION_SUCCEEDED,
            Self::FunctionRejected => S_FUNCTION_REJECTED,
            Self::IncorrectLun => S_INCORRECT_LUN,
            Self::Other(o) => o,
        }
    }
    /// Did a request complete (`virtscsi_complete_cmd()`: `DID_OK`)?
    #[must_use]
    pub const fn is_ok(self) -> bool {
        matches!(self, Self::Ok)
    }
    /// Did a task management function succeed (`virtscsi_tmf()`: `OK` or
    /// `FUNCTION_SUCCEEDED`)?
    #[must_use]
    pub const fn tmf_succeeded(self) -> bool {
        matches!(self, Self::Ok | Self::FunctionSucceeded)
    }
}

/// `struct virtio_scsi_ctrl_tmf_req` (`type` is always `T_TMF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TmfReq {
    /// `VIRTIO_SCSI_T_TMF_*`.
    pub subtype: u32,
    /// The LUN.
    pub lun: Lun,
    /// The tag of the task (`ABORT_TASK`, `QUERY_TASK`).
    pub tag: u64,
}

impl TmfReq {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; TMF_REQ_LEN] {
        let mut b = [0u8; TMF_REQ_LEN];
        b[0..4].copy_from_slice(&T_TMF.to_le_bytes());
        b[4..8].copy_from_slice(&self.subtype.to_le_bytes());
        b[8..16].copy_from_slice(&self.lun.0);
        b[16..24].copy_from_slice(&self.tag.to_le_bytes());
        b
    }
    /// Decode; `None` unless `type` is `T_TMF`.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.u32_at(0) != T_TMF {
            return None;
        }
        Some(Self {
            subtype: b.u32_at(4),
            lun: Lun(b.array_at(8)),
            tag: b.u64_at(16),
        })
    }
}

/// `struct virtio_scsi_ctrl_an_req`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AnReq {
    /// `T_AN_SUBSCRIBE` (true) or `T_AN_QUERY`.
    pub subscribe: bool,
    /// The LUN.
    pub lun: Lun,
    /// The events wanted.
    pub event_requested: u32,
}

impl AnReq {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; AN_REQ_LEN] {
        let mut b = [0u8; AN_REQ_LEN];
        let t = if self.subscribe {
            T_AN_SUBSCRIBE
        } else {
            T_AN_QUERY
        };
        b[0..4].copy_from_slice(&t.to_le_bytes());
        b[4..12].copy_from_slice(&self.lun.0);
        b[12..16].copy_from_slice(&self.event_requested.to_le_bytes());
        b
    }
    /// Decode; `None` unless `type` is `T_AN_QUERY` or `T_AN_SUBSCRIBE`.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        let subscribe = match b.u32_at(0) {
            T_AN_QUERY => false,
            T_AN_SUBSCRIBE => true,
            _ => return None,
        };
        Some(Self {
            subscribe,
            lun: Lun(b.array_at(4)),
            event_requested: b.u32_at(12),
        })
    }
}

/// `struct virtio_scsi_ctrl_an_resp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AnResp {
    /// The events the device will send.
    pub event_actual: u32,
    /// `VIRTIO_SCSI_S_*`.
    pub response: u8,
}

impl AnResp {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; AN_RESP_LEN] {
        let mut b = [0u8; AN_RESP_LEN];
        b[0..4].copy_from_slice(&self.event_actual.to_le_bytes());
        b[4] = self.response;
        b
    }
    /// Decode.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            event_actual: b.u32_at(0),
            response: b.u8_at(4),
        }
    }
}

/// `struct virtio_scsi_event`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Event {
    /// `VIRTIO_SCSI_T_*`, possibly with `T_EVENTS_MISSED`.
    pub event: u32,
    /// The LUN concerned.
    pub lun: Lun,
    /// Event-specific (`VIRTIO_SCSI_EVT_RESET_*`; for a parameter change
    /// the sense `asc | ascq << 8`).
    pub reason: u32,
}

impl Event {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; EVENT_LEN] {
        let mut b = [0u8; EVENT_LEN];
        b[0..4].copy_from_slice(&self.event.to_le_bytes());
        b[4..12].copy_from_slice(&self.lun.0);
        b[12..16].copy_from_slice(&self.reason.to_le_bytes());
        b
    }
    /// Decode.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            event: b.u32_at(0),
            lun: Lun(b.array_at(4)),
            reason: b.u32_at(12),
        }
    }
    /// `VIRTIO_SCSI_T_EVENTS_MISSED`: the device dropped events; rescan
    /// (`virtscsi_handle_event()`).
    #[must_use]
    pub const fn events_missed(&self) -> bool {
        self.event & T_EVENTS_MISSED != 0
    }
    /// What happened (`virtscsi_handle_event()`'s switch).
    #[must_use]
    pub const fn kind(&self) -> EventKind {
        match self.event & !T_EVENTS_MISSED {
            T_NO_EVENT => EventKind::NoEvent,
            T_TRANSPORT_RESET => EventKind::TransportReset {
                reason: self.reason,
            },
            T_ASYNC_NOTIFY => EventKind::AsyncNotify,
            T_PARAM_CHANGE => EventKind::ParamChange {
                asc: self.reason as u8,
                ascq: (self.reason >> 8) as u8,
            },
            other => EventKind::Unknown(other),
        }
    }
}

/// A decoded [`Event`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    /// `T_NO_EVENT`: only `EVENTS_MISSED` was set.
    NoEvent,
    /// `T_TRANSPORT_RESET` with `VIRTIO_SCSI_EVT_RESET_*`
    /// (`virtscsi_handle_transport_reset()`: `RESCAN` adds the LUN,
    /// `REMOVED` removes it).
    TransportReset {
        /// `VIRTIO_SCSI_EVT_RESET_*`.
        reason: u32,
    },
    /// `T_ASYNC_NOTIFY`.
    AsyncNotify,
    /// `T_PARAM_CHANGE` (`virtscsi_handle_param_change()`: `asc == 0x2a`
    /// with `ascq` 0, 1 or 9 means "rescan").
    ParamChange {
        /// Additional sense code.
        asc: u8,
        /// Additional sense code qualifier.
        ascq: u8,
    },
    /// Anything else.
    Unknown(u32),
}

impl EventKind {
    /// Does `virtscsi_handle_param_change()` rescan for this change
    /// ("Parameters changed", "Mode parameters changed", "Capacity data has
    /// changed")?
    #[must_use]
    pub const fn rescans(&self) -> bool {
        matches!(
            self,
            EventKind::ParamChange {
                asc: 0x2a,
                ascq: 0x00 | 0x01 | 0x09
            } | EventKind::TransportReset {
                reason: EVT_RESET_RESCAN
            }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        assert_eq!(REQ_LEN, 51);
        assert_eq!(RESP_LEN, 108);
        assert_eq!(config::MAX_LUN, 32);
        let lun = Lun::new(3, 0x123).unwrap();
        assert_eq!(lun.0, [1, 3, 0x41, 0x23, 0, 0, 0, 0]);
        assert_eq!(lun.decode(), (3, 0x123));
        assert!(lun.is_single_level());
        assert_eq!(Lun::new(0, 0x4000), Err(Invalid::Lun(0x4000)));
        let r = CmdReq {
            lun,
            tag: 0x1122,
            task_attr: ATTR_SIMPLE,
            prio: 0,
            crn: 0,
        };
        let b = r.encode(&[0x12, 0, 0, 0, 36, 0]).unwrap();
        assert_eq!(&b[..8], &lun.0);
        assert_eq!(b[19], 0x12);
        assert_eq!(b[23], 36);
        assert_eq!(CmdReq::decode(&b), r);
        assert!(r.encode(&[0u8; 33]).is_err());
        let resp = CmdResp {
            sense_len: 200,
            resid: 0,
            status_qualifier: 0,
            status: 2,
            response: S_OK,
        };
        assert_eq!(resp.sense_bytes(), SENSE_SIZE);
        assert!(resp.response().is_ok());
        assert!(Response::FunctionSucceeded.tmf_succeeded() && !Response::Failure.tmf_succeeded());
        let e = Event {
            event: T_TRANSPORT_RESET | T_EVENTS_MISSED,
            lun,
            reason: EVT_RESET_RESCAN,
        };
        assert!(e.events_missed());
        assert_eq!(
            e.kind(),
            EventKind::TransportReset {
                reason: EVT_RESET_RESCAN
            }
        );
        assert!(e.kind().rescans());
        let p = Event {
            event: T_PARAM_CHANGE,
            lun,
            reason: 0x2a | (0x09 << 8),
        };
        assert_eq!(p.kind(), EventKind::ParamChange { asc: 0x2a, ascq: 9 });
        assert!(p.kind().rescans());
        assert!(
            !Event {
                reason: 0x2a | (2 << 8),
                ..p
            }
            .kind()
            .rescans()
        );
        assert_eq!(Event { event: 7, ..p }.kind(), EventKind::Unknown(7));
        assert_eq!(TmfReq::decode(&[1u8; 24]), None);
        assert_eq!(AnReq::decode(&[9u8; 16]), None);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_roundtrip(target: u8, lun in 0u16..=MAX_LUN, tag: u64, attr: u8, cdb in prop::collection::vec(any::<u8>(), 0..=32),
                            sl: u32, resid: u32, sq: u16, st: u8, rc: u8, sub: u32, ev: u32, reason: u32, actual: u32, subscribe: bool) {
            let l = Lun::new(target, lun).unwrap();
            prop_assert_eq!(l.decode(), (target, lun));
            let r = CmdReq { lun: l, tag, task_attr: attr, prio: 1, crn: 2 };
            let b = r.encode(&cdb).unwrap();
            prop_assert_eq!(CmdReq::decode(&b), r);
            prop_assert_eq!(&b[REQ_HDR_LEN..REQ_HDR_LEN + cdb.len()], &cdb[..]);
            let c = CmdResp { sense_len: sl, resid, status_qualifier: sq, status: st, response: rc };
            prop_assert_eq!(CmdResp::decode(&c.encode()), c);
            prop_assert_eq!(Response::from_u8(rc).to_u8(), rc);
            let t = TmfReq { subtype: sub, lun: l, tag };
            prop_assert_eq!(TmfReq::decode(&t.encode()), Some(t));
            let a = AnReq { subscribe, lun: l, event_requested: ev };
            prop_assert_eq!(AnReq::decode(&a.encode()), Some(a));
            let ar = AnResp { event_actual: actual, response: rc };
            prop_assert_eq!(AnResp::decode(&ar.encode()), ar);
            let e = Event { event: ev, lun: l, reason };
            prop_assert_eq!(Event::decode(&e.encode()), e);
        }
    }
}
