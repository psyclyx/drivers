//! What the legacy transfer request list and an MCQ hardware queue have
//! in common: tags, completions, the SCSI outcome of a completion, the
//! [`Queue`] trait the control path issues through, and the
//! [`DevCmdSlot`] device-management requests live in.
//!
//! ## Tags
//!
//! A task tag is 8 bits on the wire and must be unique across everything
//! outstanding to the device. The legacy list owns tags `0..nutrs`; each
//! MCQ hardware queue owns a caller-chosen disjoint range
//! `base..base + depth`, so queues never coordinate. The first tag of
//! every queue ([`Queue::dev_tag`]) is reserved for device management
//! (Linux `UFSHCD_NUM_RESERVED`): [`Queue::reserve`] never hands it out
//! (the free set is a [`hw::tags::TagSet`] without it), and only
//! [`Queue::submit_dev`] issues on it.
//!
//! ## Device management
//!
//! A NOP OUT or query request lives in a [`DevCmdSlot`]: its own command
//! descriptor (Linux's dedicated `devman_ucd`), split from the transfer
//! list's pool, so the response is read from the slot and not from the
//! queue. The sync pair [`Queue::submit_dev`] / [`Queue::take_dev`] borrows
//! the queue for one call each; the `async` query methods on the
//! controller are thin wrappers that poll `take_dev` under the
//! [`Timeouts`] bound.

use core::future::Future;

use hw::tags::Drain;
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Segment, Sleep};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, IssueError};
use crate::quirks::Quirks;
use crate::ucd::UcdPool;
use crate::wire::upiu::{Header, RequestUpiu, trans};
use crate::wire::utrd::{DataDirection, UTRD_SIZE, ocs};

/// A task tag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct Tag(pub u8);

/// A set of tags of one queue: `base + i` for every bit `i` of `mask`
/// (what was outstanding, what an abort dropped).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Tags {
    /// The queue's first tag.
    pub base: u8,
    /// Bit `i` set: tag `base + i` is in the set.
    pub mask: u64,
}

impl Tags {
    /// Is the set empty?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.mask == 0
    }
    /// Number of tags.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.mask.count_ones()
    }
    /// Is `tag` in the set?
    #[inline(always)]
    #[must_use]
    pub const fn contains(&self, tag: Tag) -> bool {
        let Some(i) = tag.0.checked_sub(self.base) else {
            return false;
        };
        i < 64 && self.mask & (1 << i) != 0
    }
}

impl IntoIterator for Tags {
    type Item = Tag;
    type IntoIter = TagIter;
    #[inline]
    fn into_iter(self) -> TagIter {
        TagIter {
            base: self.base,
            bits: Drain::of(self.mask),
        }
    }
}

/// The tags of a [`Tags`], ascending.
#[derive(Debug, Clone)]
pub struct TagIter {
    base: u8,
    bits: Drain<u64>,
}

impl Iterator for TagIter {
    type Item = Tag;
    #[inline]
    fn next(&mut self) -> Option<Tag> {
        self.bits.next().map(|i| Tag(self.base.wrapping_add(i)))
    }
}

/// A finished request: its tag, the Overall Command Status the controller
/// reported, and the response UPIU's header and residual count.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Completion {
    /// The tag.
    pub tag: Tag,
    /// OCS (from the UTRD in legacy mode, the CQE in MCQ mode).
    pub ocs: u8,
    /// The response UPIU header.
    pub header: Header,
    /// The residual transfer count (big-endian on the wire).
    pub residual: u32,
}

/// What a SCSI completion means (`ufshcd_transfer_rsp_status()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Outcome {
    /// `DID_OK` with this SAM status. For CHECK CONDITION, TASK SET FULL,
    /// BUSY and TASK ABORTED Linux copies the sense data
    /// (`sense` is true; read it with the queue's `sense`).
    Status {
        /// The SAM status byte.
        status: scsi::Status,
        /// Sense data is worth reading.
        sense: bool,
        /// The device raised an exception event (Linux schedules
        /// `eeh_work`).
        exception: bool,
    },
    /// `DID_REQUEUE`: the controller aborted the request or never touched
    /// its descriptor (`OCS_ABORTED`, `OCS_INVALID_COMMAND_STATUS`).
    Requeue {
        /// The OCS.
        ocs: u8,
    },
    /// `DID_ERROR`: any other OCS, a REJECT UPIU, an unexpected response,
    /// or a status Linux does not pass through.
    Error {
        /// The OCS.
        ocs: u8,
        /// The response transaction code.
        transaction_code: u8,
    },
}

impl Outcome {
    /// Is this `DID_OK` with GOOD status?
    #[inline]
    #[must_use]
    pub const fn is_good(&self) -> bool {
        matches!(
            self,
            Outcome::Status {
                status: scsi::Status::Good,
                ..
            }
        )
    }
}

/// `ufshcd_transfer_rsp_status()` + `ufshcd_scsi_cmd_status()` as a pure
/// function of the OCS, the response header and the quirks.
#[inline]
#[must_use]
pub const fn outcome(raw_ocs: u8, h: &Header, quirks: Quirks) -> Outcome {
    let mut o = raw_ocs & ocs::MASK;
    if quirks.contains(Quirks::BROKEN_OCS_FATAL_ERROR) && (h.response != 0 || h.status != 0) {
        o = ocs::SUCCESS;
    }
    match o {
        ocs::SUCCESS => {
            if h.transaction_code != trans::RESPONSE {
                return Outcome::Error {
                    ocs: o,
                    transaction_code: h.transaction_code,
                };
            }
            let status = scsi::Status::from_raw(h.status);
            let sense = match status {
                scsi::Status::Good => false,
                scsi::Status::CheckCondition
                | scsi::Status::TaskSetFull
                | scsi::Status::Busy
                | scsi::Status::TaskAborted => true,
                _ => {
                    return Outcome::Error {
                        ocs: o,
                        transaction_code: h.transaction_code,
                    };
                }
            };
            Outcome::Status {
                status,
                sense,
                exception: h.exception_event(),
            }
        }
        ocs::ABORTED | ocs::INVALID_COMMAND_STATUS => Outcome::Requeue { ocs: o },
        _ => Outcome::Error {
            ocs: o,
            transaction_code: h.transaction_code,
        },
    }
}

impl Completion {
    /// The SCSI outcome ([`outcome`]).
    #[inline]
    #[must_use]
    pub const fn outcome(&self, quirks: Quirks) -> Outcome {
        outcome(self.ocs, &self.header, quirks)
    }
    /// The residual Linux reports (nonzero and overflow clear).
    #[inline]
    #[must_use]
    pub const fn resid(&self) -> u32 {
        if self.residual != 0 && self.header.flags & crate::wire::upiu::flags::OVERFLOW == 0 {
            self.residual
        } else {
            0
        }
    }
}

/// The operations the control path needs from wherever requests go: the
/// legacy [`TransferList`](crate::list::TransferList) or an MCQ
/// [`HwQueue`](crate::mcq::HwQueue). Each method takes only what it
/// touches: a fence for the doorbell and completion paths, a clock and
/// sleep for [`clear`](Self::clear).
pub trait Queue {
    /// The tags this queue owns (the device-management tag included).
    fn tags(&self) -> core::ops::Range<u16>;
    /// The device-management tag (the queue's first).
    fn dev_tag(&self) -> Tag;
    /// Claim a free data-path tag (never the device-management tag).
    fn reserve(&mut self) -> Option<Tag>;
    /// Give back a reserved tag that is not outstanding.
    fn release(&mut self, tag: Tag);
    /// Write `upiu` (and `data` after it) into `tag`'s command
    /// descriptor with a PRDT for `segments`, and hand it to the
    /// controller: fence, doorbell.
    fn issue_upiu<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[Segment],
    ) -> Result<(), IssueError>;
    /// If `tag` has completed, consume and return its completion; other
    /// completions stay pending for the data path.
    fn take<B: Barrier + ?Sized>(&mut self, b: &B, tag: Tag) -> Option<Completion>;
    /// The LUN `tag`'s command was addressed to.
    fn lun(&self, tag: Tag) -> u8;
    /// Data-path tags issued and not yet completed.
    fn outstanding(&self) -> Tags;
    /// Stop an unfetched MCQ entry before sending task management.
    /// Returns true if the SQ entry was nullified. The issuer then
    /// releases the tag. Legacy controllers have no software SQ.
    fn try_nullify<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        _hal: &H,
        _timeouts: &Timeouts,
        _tag: Tag,
    ) -> impl Future<Output = Result<bool, Error>> {
        core::future::ready(Ok(false))
    }
    /// Remove `tag` from the controller without a completion
    /// (`ufshcd_clear_cmd()`: `UTRLCLR` in legacy mode, SQ cleanup in
    /// MCQ mode) and forget it. The tag stays reserved. On failure
    /// keep the descriptor and all DMA mappings until successful
    /// cleanup or controller reset. Use `Controller::abort_task` or
    /// `Controller::clear_device_command` to handle unfetched SQEs.
    fn clear<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> impl Future<Output = Result<(), Error>>;
    /// Forget everything outstanding (after the controller was stopped or
    /// reset, which drops every request); returns what was outstanding so
    /// the caller can requeue it. An in-flight device-management request
    /// is forgotten too.
    fn abort_all(&mut self) -> Tags;
    /// Issue the device-management request in `slot` on
    /// [`dev_tag`](Self::dev_tag): `upiu` (built for that tag) and `data`
    /// into the slot's descriptor, a UTRD pointing at it, fence, doorbell
    /// (`ufshcd_issue_dev_cmd()`).
    fn submit_dev<B: Barrier + ?Sized, D: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D>,
        upiu: &RequestUpiu,
        data: &[u8],
    ) -> Result<Tag, IssueError>;
    /// If the device-management request has completed, consume it: its
    /// OCS and the response header from `slot`.
    fn take_dev<B: Barrier + ?Sized, D: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D>,
    ) -> Option<Completion>;
}

/// The command descriptor device-management requests (NOP OUT, query)
/// live in: Linux's `devman_ucd`, outside the transfer list's pool.
/// Create it with [`Controller::dev_cmd_slot`](crate::ctrl::Controller::dev_cmd_slot)
/// over [`DevCmdSlot::BYTES`] of 128-byte aligned memory; it pairs with
/// whichever queue carries device management.
#[derive(Debug)]
pub struct DevCmdSlot<D> {
    ucd: UcdPool<D>,
    pending: Option<Tag>,
}

impl<D: DmaBuffer> DevCmdSlot<D> {
    /// Bytes of descriptor memory: one command descriptor with no PRDT.
    pub const BYTES: usize = crate::ucd::ucd_size(0);

    /// A slot over `buf` (at least [`BYTES`](Self::BYTES), 128-byte
    /// aligned). `quirks` and `s64` are the controller's.
    pub fn new(buf: D, quirks: Quirks, s64: bool) -> Result<Self, Invalid> {
        Ok(Self {
            ucd: UcdPool::new(buf, 1, 0, quirks.contains(Quirks::PRDT_BYTE_GRAN), s64)?,
            pending: None,
        })
    }
    /// The tag of the request in flight, if any.
    #[inline]
    #[must_use]
    pub const fn pending(&self) -> Option<Tag> {
        self.pending
    }
    /// Bus address of the descriptor (what a UTRD or CQE names).
    #[inline]
    #[must_use]
    pub fn addr(&self) -> BusAddr {
        self.ucd.addr(0)
    }
    /// Copy bytes of the last response UPIU starting at `off`.
    #[inline]
    pub fn read_response(&self, off: usize, dst: &mut [u8]) {
        self.ucd.read_response(0, off, dst);
    }
    /// The descriptor memory back after DMA has stopped. Never use
    /// while a command is pending. A cancelled future leaves the
    /// command live until completion, explicit cleanup or reset.
    pub fn into_buffer(self) -> D {
        self.ucd.into_buffer()
    }

    /// Write the request and return its UTRD for `tag`.
    #[inline]
    pub(crate) fn prepare(
        &mut self,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        interrupt: bool,
    ) -> Result<[u8; UTRD_SIZE], IssueError> {
        if self.pending.is_some() {
            return Err(IssueError::TagBusy);
        }
        self.ucd.prepare(0, upiu, data, &[])?;
        self.pending = Some(tag);
        Ok(self.ucd.utrd(0, DataDirection::None, interrupt, 0))
    }
    /// The request finished with `ocs`: its completion.
    #[inline]
    pub(crate) fn finish(&mut self, ocs: u8) -> Option<Completion> {
        let tag = self.pending.take()?;
        let (header, residual) = self.ucd.response(0);
        Some(Completion {
            tag,
            ocs,
            header,
            residual,
        })
    }
    /// Forget the request in flight (it was cleared or dropped).
    #[inline]
    pub(crate) fn forget(&mut self) {
        self.pending = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn hdr(tc: u8, status: u8) -> Header {
        Header {
            transaction_code: tc,
            status,
            ..Header::default()
        }
    }

    #[test]
    fn outcomes_follow_linux() {
        let q = Quirks::NONE;
        assert!(outcome(0, &hdr(trans::RESPONSE, 0), q).is_good());
        assert_eq!(
            outcome(0, &hdr(trans::RESPONSE, 2), q),
            Outcome::Status {
                status: scsi::Status::CheckCondition,
                sense: true,
                exception: false
            }
        );
        assert!(matches!(
            outcome(0, &hdr(trans::RESPONSE, 0x18), q),
            Outcome::Error { .. }
        ));
        assert!(matches!(
            outcome(0, &hdr(trans::REJECT_UPIU, 0), q),
            Outcome::Error {
                transaction_code: 0x3f,
                ..
            }
        ));
        assert_eq!(
            outcome(ocs::ABORTED, &hdr(0, 0), q),
            Outcome::Requeue { ocs: 6 }
        );
        assert_eq!(outcome(0xFF, &hdr(0, 0), q), Outcome::Requeue { ocs: 0xF });
        assert!(matches!(
            outcome(ocs::FATAL_ERROR, &hdr(trans::RESPONSE, 2), q),
            Outcome::Error { .. }
        ));
        assert!(matches!(
            outcome(
                ocs::FATAL_ERROR,
                &hdr(trans::RESPONSE, 2),
                Quirks::BROKEN_OCS_FATAL_ERROR
            ),
            Outcome::Status { sense: true, .. }
        ));
    }

    #[test]
    fn tag_sets() {
        let s = Tags {
            base: 10,
            mask: 0b1011,
        };
        assert_eq!(
            s.into_iter().collect::<Vec<_>>(),
            [Tag(10), Tag(11), Tag(13)]
        );
        assert!(s.contains(Tag(13)) && !s.contains(Tag(12)) && !s.contains(Tag(9)));
        assert_eq!(s.len(), 3);
        assert!(Tags::default().is_empty());
    }
}
