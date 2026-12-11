//! Per-command state: what Linux keeps in `struct uas_cmd_info`'s
//! `state` bit word, as typed values ([`Cmd`]: a [`CmdPhase`], a
//! [`DataPhase`] and the transfers still to hand to the host, in order),
//! the transfer token that ties a host completion back to a tag, and what
//! a finished command reports (`cmnd->result`, sense, residue).
//!
//! | Linux `cmdinfo->state` bit | Here |
//! |----------------------------|------|
//! | `SUBMIT_CMD_URB` | [`CmdPhase::Queued`] ([`Action::Command`] pending) |
//! | `COMMAND_INFLIGHT` | [`CmdPhase::Issued`] |
//! | `COMMAND_ABORTED` | [`CmdPhase::Aborted`] |
//! | `SUBMIT_STATUS_URB` | [`Cmd::status_read`] ([`Action::StatusRead`] pending) |
//! | `SUBMIT_DATA_{IN,OUT}_URB` | [`DataPhase::Submit`] ([`Action::Data`] pending; the direction is the request's) |
//! | `DATA_{IN,OUT}_URB_INFLIGHT` | [`DataPhase::InFlight`] |
//! | `IS_IN_WORK_LIST` | [`Cmd::retry`] |
//! | `ALLOC_*_URB` | — (nothing is allocated) |
//! | (the Command IU URB, freed untracked by `uas_cmd_cmplt`) | [`Cmd::command_urb`]: its IU buffer is the tag's, so the tag waits for it |
//! | (`usb_unlink_urb` on the data URB after an error status) | [`DataPhase::Unlink`] |

use hw::Segment;
use scsi::{Lun, Sense, Status};
use usb::Data;

use crate::wire::ResponseCode;

/// Where a command is in its exchange with the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CmdPhase {
    /// The tag is taken; the Command IU is not yet with the host.
    Queued,
    /// The Command IU was handed to the host; its Sense or Response IU
    /// has not arrived (`COMMAND_INFLIGHT`).
    Issued,
    /// Its final IU arrived, or its Command IU failed: the command waits
    /// only for its transfers to come back from the host.
    Ended,
    /// Aborted by the error handler (`COMMAND_ABORTED`): dropped, never
    /// reported by the transport.
    Aborted,
}

impl CmdPhase {
    /// Does the command still expect its final IU (it counts towards the
    /// status reads USB 2 operation keeps posted)?
    #[inline]
    #[must_use]
    pub const fn expects_iu(self) -> bool {
        matches!(self, Self::Queued | Self::Issued)
    }
}

/// The command's data transfer (one direction, the request's).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataPhase {
    /// Not with the host and not due: no data stage, done, or (without
    /// streams) waiting for the device's Read/Write Ready IU.
    Idle,
    /// Due for submission (`SUBMIT_DATA_*_URB`).
    Submit,
    /// With the host (`DATA_*_URB_INFLIGHT`).
    InFlight,
    /// With the host and to be cancelled: the command ended with an
    /// error before its data completed ("cancel data transfers on
    /// error"); [`Uas::recover`](crate::Uas::recover) unlinks it.
    Unlink,
}

impl DataPhase {
    /// Is the transfer with the host?
    #[inline]
    #[must_use]
    pub const fn with_host(self) -> bool {
        matches!(self, Self::InFlight | Self::Unlink)
    }
}

/// One transfer still to hand to the host, in Linux's `uas_submit_urbs`
/// order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Action {
    /// A status read for this command.
    StatusRead,
    /// Its data transfer.
    Data,
    /// Its Command IU.
    Command,
}

/// One command's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cmd {
    /// Where the exchange is.
    pub phase: CmdPhase,
    /// The data transfer.
    pub data: DataPhase,
    /// A status read is still to be submitted for this command.
    pub status_read: bool,
    /// The Command IU transfer is with the host.
    pub command_urb: bool,
    /// A submission failed and [`Uas::do_work`](crate::Uas::do_work)
    /// retries it (`IS_IN_WORK_LIST`).
    pub retry: bool,
}

impl Cmd {
    /// A fresh command: status read, data (with streams) and Command IU
    /// all due.
    #[inline]
    #[must_use]
    pub const fn new(data_now: bool) -> Self {
        Self {
            phase: CmdPhase::Queued,
            data: if data_now {
                DataPhase::Submit
            } else {
                DataPhase::Idle
            },
            status_read: true,
            command_urb: false,
            retry: false,
        }
    }

    /// The transfers still to hand to the host, in submission order.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> Pending {
        let mut p = [None; 3];
        let mut n = 0;
        if self.status_read {
            p[n] = Some(Action::StatusRead);
            n += 1;
        }
        if matches!(self.data, DataPhase::Submit) {
            p[n] = Some(Action::Data);
            n += 1;
        }
        if matches!(self.phase, CmdPhase::Queued) {
            p[n] = Some(Action::Command);
        }
        Pending(p, 0)
    }

    /// Is anything of the command still outstanding (`uas_try_complete`
    /// would not report it)?
    #[inline]
    #[must_use]
    pub const fn busy(&self) -> bool {
        !matches!(self.phase, CmdPhase::Ended)
            || !matches!(self.data, DataPhase::Idle)
            || self.command_urb
            || self.status_read
    }
}

/// The pending-action list of a [`Cmd`], in submission order.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Pending([Option<Action>; 3], usize);

impl Pending {
    /// Nothing pending?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.0[0].is_none()
    }
}

impl Iterator for Pending {
    type Item = Action;
    #[inline]
    fn next(&mut self) -> Option<Action> {
        let a = *self.0.get(self.1)?;
        self.1 += 1;
        a
    }
}

/// Which transfer of a command a completion belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// The Command IU on the command pipe (index: tag).
    Command = 1,
    /// A status read (index: status slot).
    Status = 2,
    /// Data-in (index: tag).
    DataIn = 3,
    /// Data-out (index: tag).
    DataOut = 4,
    /// The Task Management IU on the command pipe (index: TMF tag).
    TaskManagement = 5,
}

/// High byte of every token this crate issues, so a completion for some
/// other user of the device is not mistaken for one of ours.
pub const TOKEN_MAGIC: u32 = 0x55 << 24;
/// Largest index a token carries.
pub const TOKEN_INDEX_MAX: u16 = 0x3ff;

/// The transfer token: magic, 10-bit index, 4-bit kind.
#[inline]
#[must_use]
pub const fn token(kind: Kind, index: u16) -> u32 {
    TOKEN_MAGIC | (((index & TOKEN_INDEX_MAX) as u32) << 4) | kind as u32
}

/// Undo [`token`]; `None` for a token this crate did not issue.
#[inline]
#[must_use]
pub const fn decode_token(t: u32) -> Option<(Kind, u16)> {
    if t & 0xff00_0000 != TOKEN_MAGIC || t & 0x00ff_c000 != 0 {
        return None;
    }
    let kind = match t & 0xf {
        1 => Kind::Command,
        2 => Kind::Status,
        3 => Kind::DataIn,
        4 => Kind::DataOut,
        5 => Kind::TaskManagement,
        _ => return None,
    };
    Some((kind, ((t >> 4) & TOKEN_INDEX_MAX as u32) as u16))
}

/// The transport's verdict, Linux's host byte of `cmnd->result`
/// (`DID_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HostByte {
    /// `DID_OK`: the status byte says how the command went.
    Ok,
    /// `DID_ERROR`: a transfer failed, or the device answered the
    /// command with a Response IU other than SUCCEEDED.
    Error,
    /// `DID_BAD_TARGET`: INCORRECT LUN or TMF NOT SUPPORTED.
    BadTarget,
    /// `DID_NO_CONNECT`: the device went away.
    NoConnect,
    /// `DID_RESET`: dropped by a reset.
    Reset,
}

/// A command that is done (`scsi_done`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Finished {
    /// Its tag.
    pub tag: u16,
    /// The transport's verdict.
    pub host: HostByte,
    /// The SCSI status from the Sense IU (`Good` when none arrived).
    pub status: Status,
    /// Sense data, normalised (`scsi_normalize_sense`), when the Sense IU
    /// carried any.
    pub sense: Option<Sense>,
    /// The first 18 sense bytes as received (zero-padded).
    pub sense_bytes: [u8; 18],
    /// Sense bytes the IU carried (after `uas_sense`'s length rule).
    pub sense_len: u8,
    /// The Response IU code when the device answered with one.
    pub response: Option<ResponseCode>,
    /// Data bytes moved.
    pub transferred: u32,
    /// Data bytes not moved (`scsi_get_resid`).
    pub residue: u32,
}

impl Finished {
    /// Did the command succeed (host OK, status GOOD)?
    #[inline]
    #[must_use]
    pub fn is_good(&self) -> bool {
        self.host == HostByte::Ok && self.status == Status::Good
    }
    /// A result with no device involvement.
    #[must_use]
    pub const fn local(tag: u16, host: HostByte, residue: u32) -> Self {
        Self {
            tag,
            host,
            status: Status::Good,
            sense: None,
            sense_bytes: [0; 18],
            sense_len: 0,
            response: None,
            transferred: 0,
            residue,
        }
    }
}

/// One tag's slot in the table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Entry {
    pub(crate) live: bool,
    pub(crate) cmd: Cmd,
    pub(crate) lun: Lun,
    pub(crate) data: Data,
    pub(crate) result: Finished,
    /// This slot's status buffer is with the host.
    pub(crate) status_busy: bool,
}

impl Entry {
    pub(crate) const EMPTY: Self = Self {
        live: false,
        cmd: Cmd {
            phase: CmdPhase::Ended,
            data: DataPhase::Idle,
            status_read: false,
            command_urb: false,
            retry: false,
        },
        lun: Lun([0; 8]),
        data: Data::None,
        result: Finished::local(0, HostByte::Ok, 0),
        status_busy: false,
    };

    /// The data segment and whether it is IN.
    #[inline]
    pub(crate) const fn segment(&self) -> Option<(Segment, bool)> {
        match self.data {
            Data::None => None,
            Data::In(s) => Some((s, true)),
            Data::Out(s) => Some((s, false)),
        }
    }
}

/// `scsi_set_resid(cmnd, sdb->length - urb->actual_length)`, clamped.
#[inline]
#[must_use]
pub const fn residue(len: u32, actual: u32) -> u32 {
    len.saturating_sub(actual)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 1024 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn token_roundtrip(k in 1u8..=5, i in 0u16..=TOKEN_INDEX_MAX) {
            let kind = match k { 1 => Kind::Command, 2 => Kind::Status, 3 => Kind::DataIn, 4 => Kind::DataOut, _ => Kind::TaskManagement };
            prop_assert_eq!(decode_token(token(kind, i)), Some((kind, i)));
        }
        #[test]
        fn pending_list_is_ordered_and_exact(p in 0u8..4, d in 0u8..4, s: bool, u: bool) {
            let phase = [CmdPhase::Queued, CmdPhase::Issued, CmdPhase::Ended, CmdPhase::Aborted][usize::from(p)];
            let data = [DataPhase::Idle, DataPhase::Submit, DataPhase::InFlight, DataPhase::Unlink][usize::from(d)];
            let c = Cmd { phase, data, status_read: s, command_urb: u, retry: false };
            let got: std::vec::Vec<Action> = c.pending().collect();
            let mut want = std::vec::Vec::new();
            if s { want.push(Action::StatusRead) }
            if data == DataPhase::Submit { want.push(Action::Data) }
            if phase == CmdPhase::Queued { want.push(Action::Command) }
            prop_assert_eq!(&got, &want);
            prop_assert_eq!(c.busy(), phase != CmdPhase::Ended || data != DataPhase::Idle || s || u);
        }
        #[test]
        fn decode_is_total_and_injective(t: u32) {
            if let Some((k, i)) = decode_token(t) {
                prop_assert_eq!(token(k, i), t);
            }
        }
    }
}
