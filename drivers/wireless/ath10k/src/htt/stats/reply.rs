//! Counter confirmations, continuation and reassembly.
//! linux: fw-api/fw/htt.h HTT_T2H_STATS_CONF_TLV and
//! HTT_T2H_EXT_STATS_CONF_TLV.
use super::{Counter, Family, Result};
use crate::{Error, Fault, Invalid, htt::Event};
use hw::ByteSource;

const BASIC: Error = Error::Device(Fault::Htt(9));
const EXTENDED: Error = Error::Device(Fault::Htt(0x1c));
/// Status of one counter type within a report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Complete data, including the final piece of a split response.
    Present,
    /// More data for this type is pending.
    Partial,
    /// Target was unable to supply this counter.
    Error,
    /// Counter type unavailable on this target.
    Invalid,
}
impl Status {
    fn decode(code: u8, fault: Error) -> Result<Self> {
        match code {
            0 => Ok(Self::Present),
            1 => Ok(Self::Partial),
            2 => Ok(Self::Error),
            3 => Ok(Self::Invalid),
            _ => Err(fault),
        }
    }
}
/// Legacy statistics entry. The payload excludes alignment bytes and
/// may be a fragment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Block<'a> {
    /// Counter number.
    pub counter: u8,
    /// Per-counter status.
    pub status: Status,
    /// Target-specific data.
    pub data: &'a [u8],
}
/// STATS_CONF with validated entry lengths and a final SERIES_DONE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Confirmation<'a> {
    /// Corresponding host cookie.
    pub cookie: u64,
    entries: &'a [u8],
}
fn block<'a>(bytes: &mut &'a [u8]) -> Result<Block<'a>> {
    let b = *bytes;
    if b.len() < 4 {
        return Err(BASIC);
    }
    let len = usize::from(b.u16_at(2));
    let status = Status::decode(b[0] >> 5, BASIC)?;
    *bytes = b.get(4 + len.next_multiple_of(4)..).ok_or(BASIC)?;
    Ok(Block {
        counter: b[0] & 31,
        status,
        data: &b[4..4 + len],
    })
}
impl<'a> Confirmation<'a> {
    pub(in crate::htt) fn parse(b: &'a [u8]) -> Result<Self> {
        let (_, tail) = b.split_last_chunk::<4>().ok_or(BASIC)?;
        if b.first() != Some(&9) || tail[0] >> 5 != 7 {
            return Err(BASIC);
        }
        let entries = b.get(12..b.len() - 4).ok_or(BASIC)?;
        let mut stream = entries;
        while !stream.is_empty() {
            block(&mut stream)?;
        }
        Ok(Self {
            cookie: b.u64_at(4),
            entries,
        })
    }
    /// Counter fragments in wire order.
    pub fn blocks(mut self) -> impl Iterator<Item = Block<'a>> + 'a {
        core::iter::from_fn(move || block(&mut self.entries).ok())
    }
}
/// EXT_STATS_CONF. The payload can split an embedded TLV. Use
/// [`Collector`] before parsing the complete payload as [`super::Elements`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Extended<'a> {
    /// Corresponding host cookie.
    pub cookie: u64,
    /// Counter family number.
    pub family: u8,
    /// Response status.
    pub status: Status,
    /// Last fragment of this response.
    pub done: bool,
    /// Unpadded payload.
    pub data: &'a [u8],
}
impl<'a> Extended<'a> {
    pub(in crate::htt) fn parse(b: &'a [u8]) -> Result<Self> {
        let rest = b.get(16..).ok_or(EXTENDED)?;
        let n = usize::from(b.u16_at(14));
        if b[0] != 0x1c || rest.len() < n || rest.len() > n.next_multiple_of(4) {
            return Err(EXTENDED);
        }
        Ok(Self {
            cookie: b.u64_at(4),
            family: b[12],
            status: Status::decode(b[13] & 7, EXTENDED)?,
            done: b[13] & 8 != 0,
            data: &rest[..n],
        })
    }
}
#[derive(Debug, Clone, Copy)]
enum Select {
    Basic(Counter),
    Extended(Family),
}
/// Caller-owned bounded collection of one requested counter. Handles
/// unrelated traffic without consuming it. A rejected page leaves the
/// previous prefix unchanged. Reuse requires a new collector.
pub struct Collector<'a> {
    cookie: u64,
    select: Select,
    dst: &'a mut [u8],
    size: usize,
    status: Option<Status>,
}
impl<'a> Collector<'a> {
    /// Select one STATS_REQ bit and cookie.
    pub fn counter(cookie: u64, counter: Counter, dst: &'a mut [u8]) -> Self {
        Self {
            cookie,
            select: Select::Basic(counter),
            dst,
            size: 0,
            status: None,
        }
    }
    /// Select one EXT_STATS_REQ family and cookie.
    pub fn extended(cookie: u64, family: Family, dst: &'a mut [u8]) -> Self {
        Self {
            cookie,
            select: Select::Extended(family),
            dst,
            size: 0,
            status: None,
        }
    }
    /// Final status. Check this before accessing the complete response.
    #[must_use]
    pub const fn status(&self) -> Option<Status> {
        self.status
    }
    /// Expose only complete and successful results.
    #[must_use]
    pub fn data(&self) -> Option<&[u8]> {
        (self.status == Some(Status::Present)).then(|| &self.dst[..self.size])
    }
    /// Append matching fragments in arrival order. Returns false for
    /// traffic belonging to other queries or target services.
    pub fn accept(&mut self, event: Event<'_>) -> Result<bool> {
        match (self.select, event) {
            (Select::Basic(counter), Event::Statistics(s)) if s.cookie == self.cookie => {
                let matches = || s.blocks().filter(|v| v.counter == counter as u8);
                let mut next = self.size;
                let mut status = self.status;
                let mut found = false;
                for item in matches() {
                    if status.is_some() {
                        return Err(BASIC);
                    }
                    next = next
                        .checked_add(item.data.len())
                        .filter(|&n| n <= self.dst.len())
                        .ok_or(Invalid::Space)?;
                    if item.status != Status::Partial {
                        status = Some(item.status);
                    }
                    found = true;
                }
                for item in matches() {
                    self.append(item.data);
                }
                self.status = status;
                Ok(found)
            }
            (Select::Extended(family), Event::Extended(s))
                if s.cookie == self.cookie && family as u8 == s.family =>
            {
                if self.status.is_some() {
                    return Err(EXTENDED);
                }
                if s.data.len() > self.dst.len() - self.size {
                    return Err(Invalid::Space.into());
                }
                if s.done || matches!(s.status, Status::Invalid | Status::Error) {
                    self.status = Some(s.status);
                }
                self.append(s.data);
                Ok(true)
            }
            _ => Ok(false),
        }
    }
    fn append(&mut self, bytes: &[u8]) {
        let n = self.size + bytes.len();
        self.dst[self.size..n].copy_from_slice(bytes);
        self.size = n;
    }
}
