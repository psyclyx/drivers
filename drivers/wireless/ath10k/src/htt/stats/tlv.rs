//! PPDU indications and HTT statistics TLV encoding.
//! linux: fw-api/fw/htt.h and htt_ppdu_stats.h.
use super::Result;
use crate::{Error, Fault, error::PROTOCOL};
use hw::ByteSource;

/// HTT packet-log event. Some targets deliver packet records on HTT
/// while others negotiate the separate HTC log service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Log<'a> {
    /// Target MAC index on HTT 3.46+.
    pub mac: u8,
    /// Radio ID on HTT 3.48+.
    pub radio: u8,
    /// Pass to [`crate::wmi::diag::Packet::parse`] with the negotiated layout.
    pub bytes: &'a [u8],
}
impl<'a> Log<'a> {
    pub(in crate::htt) fn parse(b: &'a [u8]) -> Result<Self> {
        let fault = Fault::Htt(8);
        let payload = b.get(4..).ok_or(fault)?;
        let n = usize::from(b.u16_at(2));
        let n = if n == 0 { payload.len() } else { n };
        if n < 4 || payload.len() < n || payload.len() > n.next_multiple_of(4) {
            return Err(fault.into());
        }
        Ok(Self {
            mac: b[1] & 3,
            radio: b[1] >> 2 & 3,
            bytes: &payload[..n],
        })
    }
}
/// One HTT statistics TLV.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Element<'a> {
    /// 12-bit tag.
    pub tag: u16,
    /// Tag-specific bytes.
    pub payload: &'a [u8],
}
fn next<'a>(bytes: &mut &'a [u8]) -> Result<Element<'a>> {
    let b = *bytes;
    if b.len() < 4 {
        return Err(PROTOCOL);
    }
    let word = b.u32_at(0);
    let n = ((word >> 12) & 0xfff) as usize;
    *bytes = b.get(4 + n.next_multiple_of(4)..).ok_or(PROTOCOL)?;
    Ok(Element {
        tag: (word & 0xfff) as u16,
        payload: &b[4..4 + n],
    })
}
/// Validated sequence of HTT statistics TLVs. Tags and lengths are
/// packed in two consecutive 12-bit fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Elements<'a>(&'a [u8]);
impl<'a> Elements<'a> {
    /// Validate all TLVs including padding to a 32-bit boundary.
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        let mut stream = b;
        while !stream.is_empty() {
            next(&mut stream)?;
        }
        Ok(Self(b))
    }
    /// All elements in wire order.
    pub fn records(mut self) -> impl Iterator<Item = Element<'a>> + 'a {
        core::iter::from_fn(move || next(&mut self.0).ok())
    }
}
/// TX PPDU result. Optional additional fields stay in the TLV for
/// targets with a larger report layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tx<'a> {
    /// Peer table index.
    pub peer: u16,
    /// Successful, retried and failed bytes.
    pub bytes: [u32; 3],
    /// Successful, retried and failed MSDUs.
    pub msdus: [u16; 3],
    /// TX duration in microseconds.
    pub duration: u16,
    /// Target rate code.
    pub rate: u8,
    /// Aggregate PPDU.
    pub aggregate: bool,
    /// Number of failed BA or ACK attempts.
    pub failures: u8,
    /// Bandwidth code, 0 through 3 for 20 through 160 or 80+80 MHz.
    pub bandwidth: u8,
    /// Short guard interval.
    pub short_guard: bool,
    /// Skipped rate control.
    pub skipped: bool,
    /// Optional validity bitmaps and additional TX information.
    pub extension: &'a [u8],
}
impl<'a> Tx<'a> {
    fn parse(b: &'a [u8]) -> Result<Self> {
        let extension = b.get(24..).ok_or(PROTOCOL)?;
        let flags = b[13];
        Ok(Self {
            peer: b.u16_at(14),
            bytes: [b.u32_at(0), b.u32_at(4), b.u32_at(8)],
            msdus: [b.u16_at(16), b.u16_at(18), b.u16_at(20)],
            duration: b.u16_at(22),
            rate: b[12],
            aggregate: flags & 1 != 0,
            failures: flags >> 1 & 3,
            bandwidth: flags >> 3 & 7,
            short_guard: flags & 64 != 0,
            skipped: flags & 128 != 0,
            extension,
        })
    }
}
/// A PPDU event from configured telemetry. Autonomous PEER_STATS_IND
/// messages have no PPDU identity, timestamp or radio header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ppdu<'a> {
    /// Target MAC instance.
    pub mac: Option<u8>,
    /// Radio ID on HTT 3.48+.
    pub radio: Option<u8>,
    /// 24-bit PPDU identifier.
    pub id: Option<u32>,
    /// Firmware timestamp in microseconds.
    pub time: Option<u32>,
    elements: Elements<'a>,
}
impl<'a> Ppdu<'a> {
    pub(in crate::htt) fn parse(b: &'a [u8]) -> Result<Self> {
        let tag = b.first().copied().ok_or(PROTOCOL)?;
        let fault = Error::Device(Fault::Htt(tag));
        let configured = tag == 0x1d;
        let payload = b.get(if configured { 16.. } else { 4.. }).ok_or(fault)?;
        if configured && payload.len() != usize::from(b.u16_at(2))
            || !configured && payload.is_empty()
        {
            return Err(fault);
        }
        let elements = Elements::parse(payload).map_err(|_| fault)?;
        for e in elements.records() {
            if e.tag == 12 {
                Tx::parse(e.payload).map_err(|_| fault)?;
            } else if !configured {
                return Err(fault);
            }
        }
        Ok(Self {
            mac: configured.then_some(b[1] & 3),
            radio: configured.then_some(b[1] >> 2 & 3),
            id: configured.then(|| b.u32_at(4) & 0xff_ffff),
            time: configured.then(|| b.u32_at(8)),
            elements,
        })
    }
    /// All TLVs, including future extension types.
    #[must_use]
    pub const fn elements(self) -> Elements<'a> {
        self.elements
    }
    /// HTT_PPDU_STATS_INFO_TLV records.
    pub fn transmissions(self) -> impl Iterator<Item = Tx<'a>> + 'a {
        self.elements
            .records()
            .filter(|v| v.tag == 12)
            .filter_map(|v| Tx::parse(v.payload).ok())
    }
}
