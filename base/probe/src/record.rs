//! The one record type every adapter emits and every analyser reads.

use core::fmt;
use core::time::Duration;

use hw::event::{Event, Outcome};
use hw::regmap::Width;
use hw::wait::Bound;
use hw::{BusAddr, Fence, Instant, Level, Stage};

/// Names the register block, port range or buffer a record is about
/// (`"nvme0"`, `"asq"`). Chosen by whoever wraps the effect; a decoded
/// trace prints it.
pub type Tag = &'static str;

/// Direction of an access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dir {
    /// The CPU read.
    Read,
    /// The CPU wrote.
    Write,
}

/// One register (MMIO) or port access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Io {
    /// The region the access went through.
    pub tag: Tag,
    /// Read or write.
    pub dir: Dir,
    /// Byte offset in the region (the port, relative to the region, for
    /// port I/O).
    pub offset: usize,
    /// Access width.
    pub width: Width,
    /// The value read or written, in the low bits.
    pub value: u64,
}

impl Io {
    /// Is this a write?
    #[must_use]
    pub const fn is_write(&self) -> bool {
        matches!(self.dir, Dir::Write)
    }
}

/// What a CPU did to device-shared memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DmaOp {
    /// The CPU wrote the range.
    Write,
    /// The CPU read the range.
    Read,
    /// `sync_for_device` over the range: CPU writes become visible to the
    /// device.
    SyncForDevice,
    /// `sync_for_cpu` over the range: device writes become visible to the
    /// CPU.
    SyncForCpu,
}

/// One access to, or sync of, a range of a DMA buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Dma {
    /// The buffer.
    pub tag: Tag,
    /// What happened.
    pub op: DmaOp,
    /// Bus address of the buffer's byte 0.
    pub base: BusAddr,
    /// Offset of the range in the buffer.
    pub offset: usize,
    /// Length of the range in bytes.
    pub len: usize,
    /// For a read or write of at most 8 bytes, the bytes as a little-endian
    /// value.
    pub value: Option<u64>,
}

impl Dma {
    /// Bus address of the first byte of the range.
    #[must_use]
    pub const fn addr(&self) -> u64 {
        self.base.0.wrapping_add(self.offset as u64)
    }
    /// One past the bus address of the last byte (saturating).
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.addr().saturating_add(self.len as u64)
    }
    /// `bytes` as a little-endian value if it is at most 8 bytes long.
    #[must_use]
    pub fn small_value(bytes: &[u8]) -> Option<u64> {
        (bytes.len() <= 8).then(|| {
            let mut b = [0u8; 8];
            b[..bytes.len()].copy_from_slice(bytes);
            u64::from_le_bytes(b)
        })
    }
}

/// Something a driver did, as an adapter saw it.
///
/// `Copy` and allocation-free, so a ring of them lives in a static or on a
/// stack; every name is `&'static str`. A log line keeps its level and
/// device but not its text (the text is gone once the call returns; a
/// [`LogSink`](crate::sink::LogSink) or the caller's own `Diag` prints
/// it).
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Record {
    /// A register access through [`Traced`](crate::Traced) (or `sim`).
    Mmio(Io),
    /// A port access through [`Traced`](crate::Traced).
    Port(Io),
    /// `Barrier::fence`.
    Fence(Fence),
    /// A DMA buffer access or sync.
    Dma(Dma),
    /// `Sleep::sleep` for this long.
    Sleep(Duration),
    /// [`Event::Waited`]: a bounded wait ended.
    Waited {
        /// The waiting driver's `DEVICE`.
        device: &'static str,
        /// The wait's label.
        what: &'static str,
        /// Its bound.
        bound: Bound,
        /// How long it took.
        elapsed: Duration,
        /// How it ended.
        outcome: Outcome,
    },
    /// [`Event::Entered`]: a lifecycle transition.
    Entered {
        /// The driver's `DEVICE`.
        device: &'static str,
        /// The state left.
        from: &'static str,
        /// The state entered.
        to: &'static str,
        /// The stage `to` belongs to.
        stage: Stage,
    },
    /// [`Event::Ignored`]: a discarded failure (the error text is not kept).
    Ignored {
        /// The driver's `DEVICE`.
        device: &'static str,
        /// What failed.
        what: &'static str,
    },
    /// A log line (level and device only).
    Log {
        /// Its level.
        level: Level,
        /// The emitting crate's `DEVICE`.
        device: &'static str,
    },
}

impl Record {
    /// The record of an `hw` event, or `None` for an event kind this
    /// version of `probe` does not know.
    #[must_use]
    pub fn from_event(e: &Event<'_>) -> Option<Self> {
        Some(match *e {
            Event::Waited {
                device,
                what,
                bound,
                elapsed,
                outcome,
            } => Record::Waited {
                device,
                what,
                bound,
                elapsed,
                outcome,
            },
            Event::Entered {
                device,
                from,
                to,
                stage,
            } => Record::Entered {
                device,
                from,
                to,
                stage,
            },
            Event::Ignored { device, what, .. } => Record::Ignored { device, what },
            _ => return None,
        })
    }

    /// The register or port access, if this is one.
    #[must_use]
    pub const fn io(&self) -> Option<&Io> {
        match self {
            Record::Mmio(io) | Record::Port(io) => Some(io),
            _ => None,
        }
    }
    /// The DMA access or sync, if this is one.
    #[must_use]
    pub const fn dma(&self) -> Option<&Dma> {
        match self {
            Record::Dma(d) => Some(d),
            _ => None,
        }
    }
    /// Is this a register or port write at exactly `offset`?
    #[must_use]
    pub fn is_write_to(&self, offset: usize) -> bool {
        self.io()
            .is_some_and(|io| io.is_write() && io.offset == offset)
    }
    /// Is this a register or port read at exactly `offset`?
    #[must_use]
    pub fn is_read_of(&self, offset: usize) -> bool {
        self.io()
            .is_some_and(|io| !io.is_write() && io.offset == offset)
    }
    /// Is this a fence that orders prior memory writes before later
    /// register writes (`DmaWrite` or `Full`)?
    #[must_use]
    pub const fn is_write_fence(&self) -> bool {
        matches!(self, Record::Fence(Fence::DmaWrite | Fence::Full))
    }
}

/// The mask of a `width`-wide value.
#[must_use]
pub const fn width_mask(width: Width) -> u64 {
    match width {
        Width::W64 => u64::MAX,
        w => (1u64 << (w.bytes() * 8)) - 1,
    }
}

/// `width` in bits.
#[must_use]
pub const fn bits(width: Width) -> usize {
    width.bytes() * 8
}

impl fmt::Display for Record {
    /// One line: `wr32 nvme0+0x0014 <- 0x460001`, `fence DmaWrite`,
    /// `dma wr asq+0x40 [64]`, `nvme: wait Ready ready after 1ms (…)`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Record::Mmio(io) => {
                let (op, arrow) = match io.dir {
                    Dir::Read => ("rd", "->"),
                    Dir::Write => ("wr", "<-"),
                };
                write!(
                    f,
                    "{op}{} {}+{:#06x} {arrow} {:#x}",
                    bits(io.width),
                    io.tag,
                    io.offset,
                    io.value
                )
            }
            Record::Port(io) => {
                let (op, arrow) = match io.dir {
                    Dir::Read => ("in", "->"),
                    Dir::Write => ("out", "<-"),
                };
                write!(
                    f,
                    "{op}{} {}+{:#06x} {arrow} {:#x}",
                    bits(io.width),
                    io.tag,
                    io.offset,
                    io.value
                )
            }
            Record::Fence(k) => write!(f, "fence {k:?}"),
            Record::Dma(d) => {
                let op = match d.op {
                    DmaOp::Write => "wr",
                    DmaOp::Read => "rd",
                    DmaOp::SyncForDevice => "sync-for-device",
                    DmaOp::SyncForCpu => "sync-for-cpu",
                };
                write!(
                    f,
                    "dma {op} {}+{:#x} [{}] @{:#x}",
                    d.tag,
                    d.offset,
                    d.len,
                    d.addr()
                )?;
                match d.value {
                    Some(v) => write!(f, " = {v:#x}"),
                    None => Ok(()),
                }
            }
            Record::Sleep(d) => write!(f, "sleep {d:?}"),
            Record::Waited {
                device,
                what,
                bound,
                elapsed,
                outcome,
            } => Event::Waited {
                device,
                what,
                bound: *bound,
                elapsed: *elapsed,
                outcome: *outcome,
            }
            .fmt(f),
            Record::Entered {
                device,
                from,
                to,
                stage,
            } => Event::Entered {
                device,
                from,
                to,
                stage: *stage,
            }
            .fmt(f),
            Record::Ignored { device, what } => write!(f, "{device}: ignored {what}"),
            Record::Log { level, device } => write!(f, "{device}: log {level:?}"),
        }
    }
}

/// A [`Record`] and when it happened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stamped {
    /// When, on the adapter's clock ([`Instant::ZERO`] when it has none).
    pub at: Instant,
    /// What.
    pub record: Record,
}

impl Stamped {
    /// A placeholder (a zero-length sleep at time zero), for initialising
    /// arrays a ring is copied into.
    pub const EMPTY: Self = Self {
        at: Instant::ZERO,
        record: Record::Sleep(Duration::ZERO),
    };
}

impl fmt::Display for Stamped {
    /// `   0.001250 wr32 nvme0+0x0014 <- 0x460001` (seconds.microseconds).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ns = self.at.as_nanos();
        write!(
            f,
            "{:>4}.{:06} {}",
            ns / 1_000_000_000,
            (ns / 1_000) % 1_000_000,
            self.record
        )
    }
}

/// Anything an analyser can read as a [`Record`]: a `Record`, a
/// [`Stamped`] (what a ring holds), or a test harness's own access type
/// (`sim::Access`). Every analyser takes `&[T]` for any `T: AsRecord`.
pub trait AsRecord {
    /// The record.
    fn as_record(&self) -> Record;
}

impl AsRecord for Record {
    #[inline]
    fn as_record(&self) -> Record {
        *self
    }
}

impl AsRecord for Stamped {
    #[inline]
    fn as_record(&self) -> Record {
        self.record
    }
}

impl<T: AsRecord + ?Sized> AsRecord for &T {
    #[inline]
    fn as_record(&self) -> Record {
        (**self).as_record()
    }
}
