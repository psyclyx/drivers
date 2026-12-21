//! Approved storage objects, sector dispatch and completion contracts.
use crate::Window;
use core::num::NonZeroU8;
use hw::Hal;
use qmi::rmtfs::{Direction, Entry, SECTOR};

/// Caller-owned sector staging, outside the remote memory window.
pub type Sector = [u8; SECTOR];
/// A backing device can return an implementation-specific nonzero byte
/// for the RMTFS GET_DEV_ERROR query.
pub type Completion = core::result::Result<(), NonZeroU8>;

/// Backing authorization. The host restricts its actual storage calls
/// to each corresponding dedicated region as well.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// Read sectors only.
    ReadOnly,
    /// Read and write sectors.
    ReadWrite,
}

/// One approved identifier and the exact capacity of its logical volume.
/// A caller ID is the slot's index. No path handling is performed.
pub struct Slot<'a> {
    pub(crate) name: &'a [u8],
    sectors: u64,
    access: Access,
    pub(crate) opened: bool,
    pub(crate) bytes: Option<u32>,
    pub(crate) error: u8,
}
impl<'a> Slot<'a> {
    /// Define a closed volume in the service table.
    pub const fn new(name: &'a [u8], sectors: u64, access: Access) -> Self {
        Self {
            name,
            sectors,
            access,
            opened: false,
            bytes: None,
            error: 0,
        }
    }
    /// Whether the modem has opened this volume.
    pub const fn opened(&self) -> bool {
        self.opened
    }
    /// Last successful allocation request for this caller.
    pub const fn allocated(&self) -> Option<u32> {
        self.bytes
    }
    /// Last sector operation status.
    pub const fn status(&self) -> u8 {
        self.error
    }
    pub(crate) fn close(&mut self) {
        self.opened = false;
        self.bytes = None;
        self.error = 0;
    }
    pub(crate) fn valid(&self) -> bool {
        !self.opened
            && qmi::rmtfs::valid_name(self.name)
            && (1..=1u64 << 32).contains(&self.sectors)
    }
    pub(crate) fn permits(&self, direction: Direction) -> bool {
        self.opened && (direction == Direction::Read || self.access == Access::ReadWrite)
    }
    pub(crate) fn check(&self, window: Window, visible: u32, e: Entry) -> bool {
        u64::from(e.sector) + u64::from(e.count) <= self.sectors
            && window.locate(e, visible).is_some()
    }
}

/// Operation on one authorized storage object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Fill the entire sector. Zero-fill any permitted short tail.
    Read(u32),
    /// Persist one complete sector supplied by the remote.
    Write(u32),
    /// Commit prior writes. Also used for explicit synchronization.
    Sync,
}

/// One in-flight operation, returned unchanged to
/// [`Controller::complete`](crate::Controller::complete).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job {
    /// Authorized slot index.
    pub caller: u32,
    /// Storage operation and relative sector.
    pub operation: Operation,
    /// QMI transaction.
    pub transaction: u16,
    /// Peer requested forced synchronization.
    pub force: bool,
    pub(crate) ticket: u64,
}

/// Optional adapter for [`Controller::service`](crate::Controller::service).
/// Implement on a holder of dedicated, caller-approved volumes. The driver
/// processes one sector at a time, in vector order. All writes are followed
/// by synchronization, including after a partially completed vector.
pub trait Storage {
    /// Complete this precise job. Do not retain references to the buffer.
    /// If cancelled after submission, recover the actual outcome and
    /// pass it to [`Controller::complete`](crate::Controller::complete)
    /// with the original job. Never replay an uncertain operation.
    fn perform<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        job: Job,
        sector: &mut Sector,
    ) -> impl Future<Output = Completion>;
}
