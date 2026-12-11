//! What the legacy transfer request list and an MCQ hardware queue have
//! in common: tags, completions, the SCSI outcome of a completion, and the
//! [`Queue`] trait the control path issues device management requests
//! through.
//!
//! ## Tags
//!
//! A task tag is 8 bits on the wire and must be unique across everything
//! outstanding to the device. The legacy list owns tags `0..nutrs`; each
//! MCQ hardware queue owns a caller-chosen disjoint range
//! `base..base + depth`, so queues never coordinate. The first tag of
//! every queue is reserved for device management (Linux
//! `UFSHCD_NUM_RESERVED`): [`Queue::reserve`] never hands it out,
//! [`Queue::reserve_devman`] hands out nothing else.

use core::future::Future;

use pure_hw::{Hal, Segment};

use crate::ctrl::Timeouts;
use crate::error::{Error, IssueError};
use crate::quirks::Quirks;
use crate::wire::upiu::{Header, RequestUpiu, trans};
use crate::wire::utrd::{DataDirection, ocs};

/// A task tag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct Tag(pub u8);

/// A set of tags of one queue: `base + i` for every bit `i` of `mask`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TagSet {
    /// The queue's first tag.
    pub base: u8,
    /// Bit `i` set: tag `base + i` is in the set.
    pub mask: u64,
}

impl TagSet {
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

impl IntoIterator for TagSet {
    type Item = Tag;
    type IntoIter = TagIter;
    #[inline]
    fn into_iter(self) -> TagIter {
        TagIter(self)
    }
}

/// The tags of a [`TagSet`], ascending.
#[derive(Debug, Clone)]
pub struct TagIter(TagSet);

impl Iterator for TagIter {
    type Item = Tag;
    #[inline]
    fn next(&mut self) -> Option<Tag> {
        let s = &mut self.0;
        if s.mask == 0 {
            return None;
        }
        let i = s.mask.trailing_zeros();
        s.mask &= s.mask - 1;
        Some(Tag(s.base.wrapping_add(i as u8)))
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
        status: pure_scsi::Status,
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
                status: pure_scsi::Status::Good,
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
            let status = pure_scsi::Status::from_raw(h.status);
            let sense = match status {
                pure_scsi::Status::Good => false,
                pure_scsi::Status::CheckCondition
                | pure_scsi::Status::TaskSetFull
                | pure_scsi::Status::Busy
                | pure_scsi::Status::TaskAborted => true,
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
/// [`HwQueue`](crate::mcq::HwQueue).
pub trait Queue<H: Hal> {
    /// The tags this queue owns.
    fn tags(&self) -> core::ops::Range<u16>;
    /// Claim a free data-path tag (never the device-management tag).
    fn reserve(&mut self) -> Option<Tag>;
    /// Claim the device-management tag if it is free.
    fn reserve_devman(&mut self) -> Option<Tag>;
    /// Give back a reserved tag that is not outstanding.
    fn release(&mut self, tag: Tag);
    /// Write `upiu` (and `data` after it) into `tag`'s command
    /// descriptor with a PRDT for `segments`, and hand it to the
    /// controller: fence, doorbell.
    fn issue_upiu(
        &mut self,
        hal: &H,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[Segment],
    ) -> Result<(), IssueError>;
    /// If `tag` has completed, consume and return its completion; other
    /// completions stay pending for the data path.
    fn take(&mut self, hal: &H, tag: Tag) -> Option<Completion>;
    /// Copy bytes of `tag`'s response UPIU starting at `off`.
    fn read_response(&self, tag: Tag, off: usize, dst: &mut [u8]);
    /// The LUN `tag`'s command was addressed to.
    fn lun(&self, tag: Tag) -> u8;
    /// Tags issued and not yet completed.
    fn outstanding(&self) -> TagSet;
    /// Remove `tag` from the controller without a completion
    /// (`ufshcd_clear_cmd()`: `UTRLCLR` in legacy mode, SQ cleanup in
    /// MCQ mode) and forget it. The tag stays reserved.
    fn clear(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> impl Future<Output = Result<(), Error>>;
    /// Forget everything outstanding (after the controller was stopped or
    /// reset, which drops every request); returns what was outstanding so
    /// the caller can requeue it.
    fn abort_all(&mut self) -> TagSet;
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
                status: pure_scsi::Status::CheckCondition,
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
        let s = TagSet {
            base: 10,
            mask: 0b1011,
        };
        assert_eq!(
            s.into_iter().collect::<Vec<_>>(),
            [Tag(10), Tag(11), Tag(13)]
        );
        assert!(s.contains(Tag(13)) && !s.contains(Tag(12)) && !s.contains(Tag(9)));
        assert_eq!(s.len(), 3);
        assert!(TagSet::default().is_empty());
    }
}
