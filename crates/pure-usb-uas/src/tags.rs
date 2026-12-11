//! Per-command state: Linux's `struct uas_cmd_info` `state` bits, the
//! transfer token that ties a host completion back to a tag, and what a
//! finished command reports (`cmnd->result`, sense, residue).

use pure_hw::{Segment, flags};
use pure_scsi::{Lun, Sense, Status};
use pure_usb::Data;

use crate::wire::ResponseCode;

flags! {
    /// `cmdinfo->state` (`uas.c`), with Linux's bit numbers. The
    /// `ALLOC_*_URB` bits (2, 4, 6) have no counterpart: nothing is
    /// allocated here. Bits 13..=15 are this crate's own.
    pub struct CmdState(u16) {
        /// A status read is still to be submitted for this command.
        SUBMIT_STATUS_URB = 1, "SUBMIT_STATUS_URB";
        /// The data-in transfer is still to be submitted.
        SUBMIT_DATA_IN_URB = 3, "SUBMIT_DATA_IN_URB";
        /// The data-out transfer is still to be submitted.
        SUBMIT_DATA_OUT_URB = 5, "SUBMIT_DATA_OUT_URB";
        /// The Command IU is still to be submitted.
        SUBMIT_CMD_URB = 7, "SUBMIT_CMD_URB";
        /// The Command IU was sent; its Sense/Response IU has not arrived.
        COMMAND_INFLIGHT = 8, "COMMAND_INFLIGHT";
        /// The data-in transfer is with the host.
        DATA_IN_URB_INFLIGHT = 9, "DATA_IN_URB_INFLIGHT";
        /// The data-out transfer is with the host.
        DATA_OUT_URB_INFLIGHT = 10, "DATA_OUT_URB_INFLIGHT";
        /// Aborted by the error handler: never reported.
        COMMAND_ABORTED = 11, "COMMAND_ABORTED";
        /// Something failed to submit; `do_work` retries it.
        IS_IN_WORK_LIST = 12, "IS_IN_WORK_LIST";
        /// The Command IU transfer itself is with the host (Linux frees
        /// the URB in `uas_cmd_cmplt` without tracking it; here its IU
        /// buffer is the tag's, so the tag waits for it).
        CMD_URB_INFLIGHT = 13, "-";
        /// The command still expects its final IU (counts towards the
        /// status reads USB 2 operation keeps posted).
        EXPECT_IU = 14, "-";
        /// The command ended while a data transfer is still with the
        /// host: Linux `usb_unlink_urb`s it; here the control path's
        /// `recover` cancels and requeues (the host cancels per endpoint).
        UNLINK_DATA = 15, "-";
    }
}

impl CmdState {
    /// What `uas_try_complete` waits for, plus this crate's own
    /// in-flight bits and anything not yet submitted.
    pub const BUSY: Self = Self(
        Self::COMMAND_INFLIGHT.0
            | Self::DATA_IN_URB_INFLIGHT.0
            | Self::DATA_OUT_URB_INFLIGHT.0
            | Self::COMMAND_ABORTED.0
            | Self::CMD_URB_INFLIGHT.0
            | Self::UNLINK_DATA.0
            | Self::SUBMIT_STATUS_URB.0
            | Self::SUBMIT_DATA_IN_URB.0
            | Self::SUBMIT_DATA_OUT_URB.0
            | Self::SUBMIT_CMD_URB.0,
    );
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
    pub(crate) state: CmdState,
    pub(crate) lun: Lun,
    pub(crate) data: Data,
    pub(crate) result: Finished,
    /// This slot's status buffer is with the host.
    pub(crate) status_busy: bool,
}

impl Entry {
    pub(crate) const EMPTY: Self = Self {
        live: false,
        state: CmdState::NONE,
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
        fn decode_is_total_and_injective(t: u32) {
            if let Some((k, i)) = decode_token(t) {
                prop_assert_eq!(token(k, i), t);
            }
        }
    }
}
