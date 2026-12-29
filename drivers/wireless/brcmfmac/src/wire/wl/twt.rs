//! Station target wake time negotiation and report formats.
//! linux: `wl_cfgtwt.c` wl_cfgtwt_cap, wl_cfgtwt_get_range,
//! wl_cfgtwt_session_setup_update, wl_cfgtwt_session_teardown,
//! wl_cfgtwt_stats and wl_cfgtwt_session_suspend/resume.
//! `include/wlioctl.h` wl_twt_config_t and associated records.
//!
//! Firmware commands are 32-bit-aligned XTLVs inside `twt`. Queries
//! return an unwrapped record. Setters complete asynchronously on
//! [`Kind::TWT`](super::event::Kind::TWT).
use super::{
    Request, mlo,
    scan::{half, word},
};
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;

mod event;
pub use event::{Agreement, Detail, Notice};

/// Maximum size of a request XTLV.
pub const REQUEST_BYTES: usize = 64;
/// Maximum number of individual plus broadcast schedules.
pub const SCHEDULES: usize = 8;
const RECORD: usize = 76;
/// V2 header and maximum peer statistics array.
pub const STATS_BYTES: usize = 8 + SCHEDULES * RECORD;

/// Capability bits shared by local and peer reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features(pub u16);
impl Features {
    /// Can request an agreement.
    #[must_use]
    pub const fn request(self) -> bool {
        self.0 & 1 != 0
    }
    /// Can respond to an agreement request.
    #[must_use]
    pub const fn respond(self) -> bool {
        self.0 & 2 != 0
    }
    /// Broadcast target wake time.
    #[must_use]
    pub const fn broadcast(self) -> bool {
        self.0 & 4 != 0
    }
    /// Flexible scheduling.
    #[must_use]
    pub const fn flexible(self) -> bool {
        self.0 & 8 != 0
    }
    /// Target wake time required by the station.
    #[must_use]
    pub const fn required(self) -> bool {
        self.0 & 16 != 0
    }
}
/// Device and associated peer capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// Device features.
    pub device: Features,
    /// Advertised peer features.
    pub peer: Features,
}
fn record(data: &[u8], version: u16, size: usize) -> Result<()> {
    if whole(data, version, size) {
        Ok(())
    } else {
        Err(Invalid::Event.into())
    }
}
fn whole(data: &[u8], version: u16, size: usize) -> bool {
    if data.len() < size || data.u16_at(0) != version {
        return false;
    }
    let declared = usize::from(data.u16_at(2));
    // Require the complete known record. Query replies in this family
    // may count or omit the four-byte version and length prefix.
    declared == size || declared + 4 == size
}
impl Capabilities {
    /// Decode a `WL_TWT_CMD_CAP` v1 response.
    pub fn parse(data: &[u8]) -> Result<Self> {
        record(data, 1, 8)?;
        Ok(Self {
            device: Features(data.u16_at(4)),
            peer: Features(data.u16_at(6)),
        })
    }
}

/// Inclusive service period or wake interval limits, in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// Earliest or shortest value.
    pub min: u32,
    /// Latest or longest value.
    pub max: u32,
}
impl Range {
    /// Select the midpoint within firmware limits. Equal endpoints
    /// request one exact value. Preserve the all-ones sentinel.
    pub fn select(self, requested: Self) -> Result<u32> {
        if requested.min == 0
            || requested.max == u32::MAX
            || requested.min > requested.max
            || requested.min < self.min
            || requested.max > self.max
        {
            return Err(Invalid::Command.into());
        }
        Ok(requested.min.midpoint(requested.max))
    }
}
/// Wake duration and interval limits in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Time awake during one service period.
    pub duration: Range,
    /// Time between successive service periods.
    pub interval: Range,
}
impl Limits {
    /// Decode a `WL_TWT_CMD_RANGE` v1 reply.
    pub fn parse(data: &[u8]) -> Result<Self> {
        record(data, 1, 20)?;
        let range = |start| Range {
            min: data.u32_at(start),
            max: data.u32_at(start + 4),
        };
        let result = Self {
            duration: range(4),
            interval: range(12),
        };
        for r in [result.duration, result.interval] {
            if r.min > r.max {
                return Err(Invalid::Event.into());
            }
        }
        Ok(result)
    }
}

/// Firmware configuration ID. Byte 255 requests automatic allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id(u8);
impl Id {
    /// A previously assigned schedule.
    #[must_use]
    pub const fn new(value: u8) -> Option<Self> {
        if value == 255 {
            None
        } else {
            Some(Self(value))
        }
    }
    /// Raw wire ID.
    #[must_use]
    pub const fn raw(self) -> u8 {
        self.0
    }
}

/// Configure an individual target wake time agreement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Existing agreement to modify, or `None` to allocate.
    pub session: Option<Id>,
    /// Negotiation bounds selected by the host.
    pub requested: Limits,
    /// Capabilities from the current `Range` query.
    pub limits: Limits,
    /// Selected operative MLO link or `None` for the association link.
    pub link: Option<Link>,
}
/// Firmware-local link index and over-the-air ID. Derive this pair
/// from the current multi-link status or event snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Local configuration slot.
    pub index: u8,
    /// AP-assigned ID carried in completion events.
    pub id: u8,
}
impl From<&mlo::Link> for Link {
    fn from(link: &mlo::Link) -> Self {
        Self {
            index: link.index,
            id: link.id,
        }
    }
}
impl Config {
    fn encode(self, body: &mut [u8]) -> Result<()> {
        let r = self.requested;
        let duration = self.limits.duration.select(r.duration)?;
        let interval = self.limits.interval.select(r.interval)?;
        if duration > interval
            || self
                .link
                .is_some_and(|l| usize::from(l.index) >= mlo::LINKS || l.id > 15)
        {
            return Err(Invalid::Command.into());
        }
        // DHD initializes wl_twt_cdesc_t to zero, including nested
        // version and length fields. The outer version selects this ABI.
        let desc = &mut body[12..];
        desc[5] = self.session.map_or(255, Id::raw);
        word(desc, 16, duration);
        word(desc, 20, interval);
        word(desc, 24, r.interval.max);
        word(desc, 28, r.interval.min);
        word(desc, 32, r.duration.min);
        word(desc, 36, r.duration.max);
        desc[40..48].fill(255);
        Ok(())
    }
}

/// One command issued on the selected station interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Local and associated peer capability flags.
    Capabilities,
    /// Wake duration and interval bounds.
    Range,
    /// Configure or update an agreement. Wait for a setup event.
    Configure(Config),
    /// Suspend the selected agreement. Wait for an info event.
    Suspend(Id),
    /// Resume the selected agreement. Wait for an info event.
    Resume(Id),
    /// Remove one agreement. Wait for a teardown event.
    Teardown(Id),
    /// Read or read-and-clear the indicated counters.
    Stats {
        /// Existing schedule.
        session: Id,
        /// Clear counters after snapshot.
        clear: bool,
    },
}
impl Command {
    /// Response capacity for this command. Zero indicates a setter.
    #[must_use]
    pub const fn response_bytes(self) -> usize {
        match self {
            Self::Capabilities => 8,
            Self::Range => 20,
            Self::Stats { .. } => STATS_BYTES,
            _ => 0,
        }
    }
    fn header(self) -> (u16, u16, u16) {
        match self {
            Self::Capabilities => (9, 1, 12),
            Self::Range => (13, 1, 28),
            Self::Configure(_) => (11, 0, 60),
            Self::Suspend(_) | Self::Resume(_) => (3, 0, 44),
            Self::Teardown(_) => (2, 0, 18),
            Self::Stats { .. } => (5, 1, 24),
        }
    }
    /// Build the aligned query or setter, selecting `link:twt` only
    /// when firmware assigned a nonzero local configuration index.
    pub fn request(self, out: &mut [u8]) -> Result<Request<'_>> {
        let (tag, version, len) = self.header();
        let end = 4 + usize::from(len).next_multiple_of(4);
        let out = out.get_mut(..end).ok_or(Invalid::Command)?;
        out.fill(0);
        half(out, 0, tag);
        half(out, 2, len);
        let body = &mut out[4..];
        half(body, 0, version);
        half(body, 2, len - 4);
        match self {
            Self::Capabilities | Self::Range => {}
            Self::Stats { session, clear } => {
                body[10] = session.raw();
                half(body, 12, clear.into());
                body[14..16].fill(255);
            }
            Self::Configure(config) => {
                config.encode(body)?;
                if let Some(link) = config.link
                    && link.index != 0
                {
                    return Ok(Request::set("twt", out).on_link(link.index));
                }
            }
            Self::Teardown(id) => {
                body[11..13].fill(255);
                body[17] = id.raw();
            }
            Self::Suspend(id) | Self::Resume(id) => {
                body[10] = id.raw();
                body[13] = 255;
                if matches!(self, Self::Resume(_)) {
                    body[12] = 2;
                    // TWT_INFO_DESC_RESUME_TIME_IMMEDIATE.
                    word(body, 20, 1000);
                }
            }
        }
        if self.response_bytes() == 0 {
            Ok(Request::set("twt", out))
        } else {
            Ok(Request::get("twt", out))
        }
    }
}

/// Per-service-period unicast packet counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packets {
    /// Total unicast packets.
    pub total: u32,
    /// Lowest per-period count.
    pub minimum: u32,
    /// Highest per-period count.
    pub maximum: u32,
    /// Average per-period count.
    pub average: u32,
    /// Average packet size in bytes.
    pub bytes: u32,
}
/// One peer statistics v2 record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Peer address.
    pub peer: MacAddr,
    /// Firmware configuration.
    pub session: Id,
    /// Flow identifier.
    pub flow: u8,
    /// Flow flags.
    pub flags: u8,
    /// MLO link ID if applicable.
    pub link: Option<u8>,
    /// Sequence of the service period.
    pub sequence: u32,
    /// Transmit counters.
    pub tx: Packets,
    /// Failed transmissions.
    pub failed: u32,
    /// Receive counters.
    pub rx: Packets,
    /// Received retries.
    pub retries: u32,
    /// Average duration in microseconds for early termination.
    pub early_duration: u32,
    /// Count of early terminations.
    pub early_count: u32,
}

fn link(raw: u8) -> Result<Option<u8>> {
    match raw {
        255 => Ok(None),
        0..=15 => Ok(Some(raw)),
        _ => Err(Invalid::Event.into()),
    }
}
/// A prevalidated set of statistics records, bounded by both the
/// firmware count and the available data.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stats<'a>(&'a [u8]);
impl<'a> Stats<'a> {
    /// Validate all records before exposing the first. Statistics
    /// queries target one configuration ID.
    pub fn parse(data: &'a [u8], session: Id) -> Result<Self> {
        let records = Self::records(data, session).ok_or(Invalid::Event)?;
        Ok(Self(records))
    }
    fn records(data: &'a [u8], session: Id) -> Option<&'a [u8]> {
        if data.len() < 8 || data.u32_at(4) > SCHEDULES as u32 {
            return None;
        }
        let bytes = 8 + data.u32_at(4) as usize * RECORD;
        if !whole(data, 2, bytes) {
            return None;
        }
        let records = &data[8..bytes];
        let valid =
            |r: &[u8; RECORD]| whole(r, 2, RECORD) && r[12] == session.raw() && link(r[13]).is_ok();
        let all = records.as_chunks::<RECORD>().0.iter().all(valid);
        all.then_some(records)
    }
}
impl Iterator for Stats<'_> {
    type Item = Snapshot;
    fn next(&mut self) -> Option<Self::Item> {
        let (d, tail) = self.0.split_at_checked(RECORD)?;
        self.0 = tail;
        let packets = |at: usize, size| Packets {
            total: d.u32_at(at),
            minimum: d.u32_at(at + 4),
            maximum: d.u32_at(at + 8),
            average: d.u32_at(at + 12),
            bytes: d.u32_at(size),
        };
        Some(Snapshot {
            peer: MacAddr(d.array_at(4)),
            session: Id(d[12]),
            flow: d[10],
            flags: d[11],
            link: (d[13] != 255).then_some(d[13]),
            sequence: d.u32_at(16),
            tx: packets(20, 60),
            failed: d.u32_at(36),
            rx: packets(40, 64),
            retries: d.u32_at(56),
            early_duration: d.u32_at(68),
            early_count: d.u32_at(72),
        })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.0.len() / RECORD;
        (n, Some(n))
    }
}
impl ExactSizeIterator for Stats<'_> {}
