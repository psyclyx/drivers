//! Firmware regulatory database, cellular coexistence, country discovery
//! and specific absorption rate (SAR) limits.
//!
//! The host supplies its approved country and limits. A successful country
//! command submission does not authorize a channel. Wait for the corresponding
//! [`super::Event::Country`] update, check its status and apply the host's
//! own regulatory policy before rebuilding the scan list or starting a BSS.
//! A country discovered on the air is advisory only.
//!
//! linux: qca-wifi-host-cmn/wmi/src/wmi_unified_tlv.c,
//! send_set_country_cmd_tlv, send_user_country_code_cmd_tlv,
//! send_start_11d_scan_cmd_tlv and extract_reg_chan_list_update_event_tlv.
use super::{
    Command, Message, PARAM, checked_vdev,
    ids::{cmd, tag},
    single,
};
use crate::{Result, error::PROTOCOL};
use hw::ByteSource;
use qca_fw::wmi::{Tlvs, tag::ARRAY_STRUCT};

mod rules;
mod sar;
pub use rules::{Country, Fcc, Restriction, Rule};
pub use sar::{Band, Limit, Limits, MAX_LIMITS, Measurement, Modulation, Sar};

/// Initial selector for the dual-band regulatory database.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Code {
    /// ISO alpha-2 and an optional environment byte.
    Alpha([u8; 3]),
    /// Country identifier.
    Country(u16),
    /// A pair of 2.4 and 5 GHz regulatory domains.
    Domain(u16),
}
fn alpha([a, b, c]: [u8; 3]) -> Result<u32> {
    if !(a.is_ascii_uppercase() && b.is_ascii_uppercase() || [a, b] == *b"00")
        || !matches!(c, 0 | b' ' | b'I' | b'O' | b'X')
    {
        return Err(PARAM);
    }
    Ok(u32::from_le_bytes([a, b, c, 0]))
}
/// IEEE 802.11d country discovery settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Discovery {
    /// Delay before the first scan, milliseconds.
    pub delay: u32,
    /// Milliseconds between scans.
    pub period: u32,
}
/// One transaction. Radio IDs use the target namespace. Regulatory reports
/// and channel-avoidance lists are asynchronous and may also be unsolicited.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation<'a> {
    /// Select an initial country or domain on one radio.
    Initial(u8, Code),
    /// Apply a new country to one radio.
    Current(u8, [u8; 3]),
    /// Begin or end discovery on a station vdev.
    Discover(u8, Option<Discovery>),
    /// Relay cellular modem power.
    Modem(bool),
    /// Subscribe to channel avoidance reports.
    Avoidance(bool),
    /// Request the current frequency exclusions.
    QueryAvoidance,
    /// Commit an approved set of SAR limits.
    Set(Sar<'a>),
    /// Request a report of current limits.
    Query,
}
impl Operation<'_> {
    /// Encode a command without changing owner state.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        match self {
            Self::Initial(radio, selector) => {
                let (kind, value) = match selector {
                    Code::Alpha(a) => (0, alpha(a)?),
                    Code::Country(id) => (1, u32::from(id)),
                    Code::Domain(id) => (2, u32::from(id)),
                };
                single(
                    out,
                    cmd::SET_INIT_COUNTRY,
                    tag::SET_INIT_COUNTRY_CMD,
                    &[u32::from(radio), kind, value],
                )
            }
            Self::Current(radio, code) => single(
                out,
                cmd::SET_CURRENT_COUNTRY,
                tag::SET_CURRENT_COUNTRY_CMD,
                &[u32::from(radio), alpha(code)?],
            ),
            Self::Discover(i, Some(scan)) => {
                if scan.period == 0 {
                    return Err(PARAM);
                }
                single(
                    out,
                    cmd::DOT11D_SCAN_START,
                    tag::DOT11D_SCAN_START_CMD,
                    &[checked_vdev(i)?, scan.period, scan.delay],
                )
            }
            Self::Discover(i, None) => single(
                out,
                cmd::DOT11D_SCAN_STOP,
                tag::DOT11D_SCAN_STOP_CMD,
                &[checked_vdev(i)?],
            ),
            Self::Modem(on) => single(
                out,
                cmd::MODEM_POWER_STATE,
                tag::MODEM_POWER_STATE_CMD,
                &[u32::from(on)],
            ),
            Self::Avoidance(on) => single(
                out,
                cmd::CHAN_AVOID_RPT_ALLOW,
                tag::CHAN_AVOID_RPT_ALLOW_CMD,
                &[u32::from(on)],
            ),
            Self::QueryAvoidance => {
                single(out, cmd::CHAN_AVOID_UPDATE, tag::CHAN_AVOID_UPDATE_CMD, &[])
            }
            Self::Set(limits) => limits.encode(out),
            Self::Query => single(out, cmd::SAR_GET_LIMITS, tag::SAR_GET_LIMITS_CMD, &[0]),
        }
    }
}

// Each nested table contains fixed-size TLVs. Check every embedded header
// before returning a view, including its length and the outer count.
fn table(m: Message<'_>, index: usize, count: Option<u32>, tag: u16, size: usize) -> Result<&[u8]> {
    let mut arrays = Tlvs::new(m.body)
        .flatten()
        .filter(|tlv| tlv.tag == ARRAY_STRUCT);
    let a = arrays.nth(index).map_or(&[][..], |tlv| tlv.value);
    if !a.len().is_multiple_of(size)
        || count.is_some_and(|n| n as usize != a.len() / size)
        || a.chunks_exact(size)
            .any(|v| v.u16_at(2) != tag || usize::from(v.u16_at(0)) != size - 4)
    {
        return Err(PROTOCOL);
    }
    Ok(a)
}

/// Cellular coexistence frequency exclusions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Avoidance<'a>(&'a [u8]);
impl<'a> Avoidance<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let n = m.value(tag::AVOID_FREQ_RANGES_EVENT, 4)?.u32_at(0);
        let v = Self(table(m, 0, Some(n), tag::AVOID_FREQ_RANGE_DESC, 12)?);
        if v.ranges().any(|[lo, hi]| lo > hi) {
            return Err(PROTOCOL);
        }
        Ok(v)
    }
    /// Start and end of each affected range in MHz. No ranges clears
    /// all exclusions.
    pub fn ranges(self) -> impl ExactSizeIterator<Item = [u32; 2]> + 'a {
        self.0
            .as_chunks::<12>()
            .0
            .iter()
            .map(|r| [r.u32_at(4), r.u32_at(8)])
    }
}
