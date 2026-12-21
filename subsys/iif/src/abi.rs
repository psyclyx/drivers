//! Direct fence identifiers, wait masks, timeline points and signal words.
use crate::{Fault, Invalid, Result};
use hw::ByteSource;

/// Number of fence entries in each producer bank.
pub const IDS: u16 = 1024;
/// Maximum synchronization points per reusable fence.
pub const POINTS: usize = 3;
pub(crate) const ENTRY: usize = 8;
/// Each DMA table reserves 16 producer banks, including unused banks.
pub const TABLE_BYTES: usize = 16 * IDS as usize * ENTRY;

/// Supported processor banks. Numeric values follow iif_ip_type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ip {
    /// Signal processor.
    Dsp = 0,
    /// Tensor processor.
    Tpu = 1,
    /// Application processor.
    Host = 3,
    /// First image processor.
    Iris0 = 4,
    /// Always-on coprocessor.
    Aoc = 5,
    /// Second image processor.
    Iris1 = 6,
}
impl Ip {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u8) -> Option<Self> {
        Some(match value {
            0 => Self::Dsp,
            1 => Self::Tpu,
            3 => Self::Host,
            4 => Self::Iris0,
            5 => Self::Aoc,
            6 => Self::Iris1,
            _ => return None,
        })
    }
    /// Wait-table bit corresponding to this processor.
    #[inline]
    pub const fn mask(self) -> Mask {
        Mask(1 << (self as u8))
    }
    /// First ID in the processor bank.
    #[inline]
    pub const fn base(self) -> u16 {
        self as u16 * IDS
    }
}

hw::flags! {
    /// Processor set in a wait-table entry.
    pub struct Mask(u8) {
        /// Signal processor.
        DSP=0,"IIF_IP_DSP";
        /// Tensor processor.
        TPU=1,"IIF_IP_TPU";
        /// Application processor.
        HOST=3,"IIF_IP_AP";
        /// First image processor.
        IRIS0=4,"IIF_IP_IRIS_CORE_0";
        /// Always-on coprocessor.
        AOC=5,"IIF_IP_AOC";
        /// Second image processor.
        IRIS1=6,"IIF_IP_IRIS_CORE_1";
    }
}

/// Canonical nonzero signal status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Failure {
    /// Cancelled by the owner.
    Cancelled = 1,
    /// Cause was unspecified.
    Unknown = 2,
    /// An argument was rejected.
    InvalidArgument = 3,
    /// The timeline or command deadline expired.
    Deadline = 4,
    /// Resource could not be found.
    NotFound = 5,
    /// Conflicting resource.
    AlreadyExists = 6,
    /// Permission check failed.
    PermissionDenied = 7,
    /// Capacity exhausted.
    ResourceExhausted = 8,
    /// Prerequisite failed.
    Precondition = 9,
    /// Processor or transfer was aborted.
    Aborted = 10,
    /// Value outside the supported range.
    OutOfRange = 11,
    /// Unsupported command.
    Unimplemented = 12,
    /// Internal processor error.
    Internal = 13,
    /// Temporarily unavailable.
    Unavailable = 14,
    /// Unrecoverable data loss.
    DataLoss = 15,
    /// Client authentication failed.
    Unauthenticated = 16,
}
impl Failure {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u8) -> Option<Self> {
        Some(match value {
            1 => Self::Cancelled,
            2 => Self::Unknown,
            3 => Self::InvalidArgument,
            4 => Self::Deadline,
            5 => Self::NotFound,
            6 => Self::AlreadyExists,
            7 => Self::PermissionDenied,
            8 => Self::ResourceExhausted,
            9 => Self::Precondition,
            10 => Self::Aborted,
            11 => Self::OutOfRange,
            12 => Self::Unimplemented,
            13 => Self::Internal,
            14 => Self::Unavailable,
            15 => Self::DataLoss,
            16 => Self::Unauthenticated,
            _ => return None,
        })
    }
}

/// A timeline event interval. Count 255 selects all remaining values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// First nonzero timeline value.
    pub start: u8,
    /// Number of consecutive values.
    pub count: u8,
}
impl Point {
    /// Notify on every advance from `start` onwards.
    pub const fn onward(start: u8) -> Self {
        Self { start, count: 255 }
    }
    /// Does the interval intersect the forward progress `(old, new]`?
    #[inline]
    pub const fn crossed(self, old: u8, new: u8) -> bool {
        self.start != 0
            && self.count != 0
            && old < new
            && new >= self.start
            && (self.count == 255 || old < self.start.saturating_add(self.count - 1))
    }
}

/// Direct table mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Decrement a 16-bit count to zero.
    Single,
    /// Advance the 8-bit timeline until the timeout value.
    Reusable {
        /// Advancing to or beyond this value signals deadline exceeded.
        timeout: u8,
    },
}
/// Initial fence metadata. Host-created software signals use [Ip::Host].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Definition {
    /// Producer bank and normal signal-table writer.
    pub producer: Ip,
    /// Number of producer submissions expected.
    pub signalers: u16,
    /// Initial receivers. More may be registered by subsequent submissions.
    pub waiters: Mask,
    /// Signal word interpretation.
    pub kind: Kind,
}
impl Definition {
    /// Single-shot fence without predeclared waiters.
    pub const fn single(producer: Ip, signalers: u16) -> Self {
        Self {
            producer,
            signalers,
            waiters: Mask::NONE,
            kind: Kind::Single,
        }
    }
    /// Reusable fence with the supplied timeout threshold.
    pub const fn reusable(producer: Ip, signalers: u16, timeout: u8) -> Self {
        Self {
            kind: Kind::Reusable { timeout },
            ..Self::single(producer, signalers)
        }
    }
    pub(crate) fn initial(self) -> Result<Sample> {
        if self.signalers == 0 || self.waiters.0 & !0x7b != 0 {
            return Err(Invalid::Config.into());
        }
        let progress = match self.kind {
            Kind::Single => Progress::Remaining(self.signalers),
            Kind::Reusable { timeout: 0 } => return Err(Invalid::Timeline.into()),
            Kind::Reusable { .. } => Progress::Timeline(0),
        };
        Ok(Sample {
            progress,
            error: None,
        })
    }
}

/// Progress in the signal table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// Number of single-shot producers that have yet to signal.
    Remaining(u16),
    /// Number of advance operations observed on a reusable timeline.
    Timeline(u8),
}
/// Monotonic fence state, including the first recorded failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Current progress word.
    pub progress: Progress,
    /// First nonzero error.
    pub error: Option<Failure>,
}
impl Sample {
    /// Single-shot waiters unblock when all producers have signalled.
    /// A reusable waiter at N unblocks after N, or on any error.
    #[inline]
    pub const fn ready(self, timeline: u8) -> bool {
        match self.progress {
            Progress::Remaining(n) => n == 0,
            Progress::Timeline(n) => n > timeline || self.error.is_some(),
        }
    }
    pub(crate) fn initial_words(def: Definition) -> ([u8; ENTRY], [u8; ENTRY]) {
        let mut wait = [0; ENTRY];
        let mut signal = [0; ENTRY];
        wait[0] = def.waiters.0;
        if let Kind::Reusable { timeout } = def.kind {
            wait[1] = 1;
            signal[3] = timeout;
        } else {
            signal[..2].copy_from_slice(&def.signalers.to_le_bytes());
        }
        (wait, signal)
    }
    pub(crate) fn observe(self, raw: [u8; ENTRY], kind: Kind) -> Result<Self> {
        let progress = match (kind, self.progress) {
            (Kind::Single, Progress::Remaining(old)) => {
                let n = raw.u16_at(0);
                if n > old {
                    return Err(Fault::Regression.into());
                }
                Progress::Remaining(n)
            }
            (Kind::Reusable { timeout }, Progress::Timeline(old)) => {
                if raw[3] != timeout {
                    return Err(Fault::Data.into());
                }
                if raw[0] < old {
                    return Err(Fault::Regression.into());
                }
                Progress::Timeline(raw[0])
            }
            _ => return Err(Fault::Data.into()),
        };
        let error = if raw[2] & 1 != 0 {
            Some(match raw[4] {
                0 => Failure::Cancelled,
                v => Failure::from_raw(v).unwrap_or(Failure::Unknown),
            })
        } else {
            None
        };
        Ok(Self {
            progress,
            error: self.error.or(error),
        })
    }
    pub(crate) fn step(self, kind: Kind, error: Option<Failure>) -> Result<Self> {
        let mut error = self.error.or(error);
        let progress = match (kind, self.progress) {
            (Kind::Single, Progress::Remaining(n)) => {
                Progress::Remaining(n.checked_sub(1).ok_or(Invalid::Producer)?)
            }
            (Kind::Reusable { timeout }, Progress::Timeline(n)) => {
                let next = n.saturating_add(1);
                if next >= timeout {
                    error = error.or(Some(Failure::Deadline));
                }
                Progress::Timeline(next)
            }
            _ => return Err(Fault::Data.into()),
        };
        Ok(Self { progress, error })
    }
}
