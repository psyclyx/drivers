//! WLC_E_PROXD, as consumed by dhd_rtt_event_handler,
//! rtt_unpack_xtlv_cbfn and dhd_rtt_convert_results_to_host_v{1,2,3}.
//! The enclosing Ethernet event is big endian. PROXD is little endian.
use super::{
    super::{
        event::{Event, Kind},
        xtlv::xtlv,
    },
    Api, METHOD,
};
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;

/// An exact time measurement, including sub-nanosecond samples.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interval(u128);
impl Interval {
    /// Resolve wl_proxd_intvl_t. A TU is 1,024 microseconds.
    pub const fn decode(count: u32, unit: u16) -> Option<Self> {
        let ps: u64 = match unit {
            0 => 1_024_000_000,
            1 => 1_000_000_000_000,
            2 => 1_000_000_000,
            3 => 1_000_000,
            4 => 1000,
            5 => 1,
            _ => return None,
        };
        Some(Self(count as u128 * ps as u128))
    }
    /// Duration in picoseconds.
    pub const fn picoseconds(self) -> u128 {
        self.0
    }
}

/// One measurement or the mean of a burst.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// Zero for the average.
    pub id: u8,
    /// Firmware sample flags.
    pub flags: u8,
    /// RSSI in dBm.
    pub rssi: i16,
    /// Fine timing interval.
    pub rtt: Interval,
    /// Firmware transmit rate.
    pub ratespec: u32,
    /// Raw measurement status, zero on success.
    pub status: i32,
    /// Channel in the extended sample formats.
    pub channel: Option<u32>,
}

fn sample(version: u16, bytes: &[u8]) -> Option<Sample> {
    let at = if version == 1 {
        0
    } else {
        if bytes.u16_at(0) != version || usize::from(bytes.u16_at(2)) != bytes.len() {
            return None;
        }
        4
    };
    let v = &bytes[at..];
    Some(Sample {
        id: v[0],
        flags: v[1],
        rssi: v.u16_at(2).cast_signed(),
        rtt: Interval::decode(v.u32_at(4), v.u16_at(8))?,
        ratespec: v.u32_at(12),
        status: v.u32_at(20).cast_signed(),
        channel: (version != 1).then(|| v.u32_at(44)),
    })
}

/// Fixed metadata that can outlive the event buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report {
    /// Receiver of the firmware measurement request.
    pub peer: MacAddr,
    /// Session identifier in the result.
    pub id: u16,
    /// Firmware flags.
    pub flags: u16,
    /// Signed WL_PROXD_E_* result.
    pub status: i32,
    /// Current firmware state.
    pub state: i16,
    /// Burst index.
    pub number: u16,
    /// Count of valid measurements.
    pub valid: u8,
    /// Configured frame count.
    pub frames: u8,
    /// On-air measurement count.
    pub measured: u16,
    /// RTT standard deviation in tenths of a nanosecond.
    pub deviation: u16,
    /// Firmware distance in units of 1/256 metre. All ones means invalid.
    pub distance: u32,
    /// Average record when the firmware supplies one.
    pub mean: Option<Sample>,
}
impl Report {
    /// Millimetres, truncated as in DHD. No distance on error or
    /// when the firmware has no successful timing sample.
    pub const fn millimetres(self) -> Option<u64> {
        if self.distance == u32::MAX || self.status != 0 || self.valid == 0 {
            return None;
        }
        Some(self.distance as u64 * 1000 / 256)
    }
}

/// A validated result and its optional measurement array.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Burst<'a> {
    /// Summary and average measurement.
    pub report: Report,
    version: u16,
    stride: usize,
    details: &'a [u8],
}
impl<'a> Burst<'a> {
    /// Per-frame records. The average is always separate.
    pub fn samples(self) -> impl Iterator<Item = Sample> + 'a {
        self.details
            .chunks_exact(self.stride)
            .filter_map(move |v| sample(self.version, v))
    }

    fn parse(data: &'a [u8], version: u16) -> Option<Self> {
        let (base, offset, header, stride) = match version {
            1 => (0, 68, 84, 44),
            2 => (4, 28, 44, 52),
            3 => (4, 28, 44, 56),
            _ => return None,
        };
        let (fixed, tail) = data.split_at_checked(header)?;
        let count = usize::from(fixed.u16_at(offset + 10));
        let stats = &fixed[offset..];
        // V1 has an inline average. V2 and V3 put it before the
        // optional detail records, outside the declared header size.
        let (avg, details) = if version == 1 {
            (Some(&fixed[24..68]), tail)
        } else {
            if fixed.u16_at(0) != version || usize::from(fixed.u16_at(2)) != header {
                return None;
            }
            if tail.is_empty() && stats[6] == 0 {
                (None, tail)
            } else {
                let (v, rest) = tail.split_at_checked(stride)?;
                (Some(v), rest)
            }
        };
        if details.len() != count * stride {
            return None;
        }
        let mean = match avg {
            Some(v) => Some(sample(version, v)?),
            None => None,
        };
        for v in details.chunks_exact(stride) {
            sample(version, v)?;
        }
        let report = Report {
            id: fixed.u16_at(base),
            flags: fixed.u16_at(base + 2),
            status: fixed.u32_at(base + 4).cast_signed(),
            peer: MacAddr(fixed.array_at(base + 8)),
            state: fixed.u16_at(base + 14).cast_signed(),
            distance: stats.u32_at(0),
            deviation: stats.u16_at(4),
            valid: stats[6],
            frames: stats[7],
            number: stats.u16_at(8),
            measured: stats.u16_at(12),
            mean,
        };
        Some(Self {
            report,
            version,
            stride,
            details,
        })
    }
}

/// WL_PROXD_TLV_ID_SESSION_STATUS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Firmware state.
    pub state: i16,
    /// Terminal result code.
    pub code: i32,
    /// Completed burst.
    pub number: u16,
    /// Firmware core metadata.
    pub core: u16,
}

/// Borrowed PROXD result. Parse before recycling the event DMA buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice<'a> {
    /// Logical interface.
    pub interface: u8,
    /// BSS configuration index.
    pub bss: u8,
    /// API revision.
    pub api: Api,
    /// Session named by the event.
    pub id: u16,
    /// True for SESSION_END, false for BURST_END.
    pub ended: bool,
    /// Result, when present.
    pub burst: Option<Burst<'a>>,
    /// Optional session termination information.
    pub status: Option<Status>,
    /// Address in the enclosing WLC notification, sometimes zero.
    pub peer: MacAddr,
}

impl<'a> Notice<'a> {
    /// Decode burst and session notifications. Leave other event types,
    /// methods and the global ranging summary for their owners.
    pub fn parse(event: Event<'a>) -> Result<Option<Self>> {
        if event.kind != Kind::PROXD {
            return Ok(None);
        }
        let d = event.data;
        if d.len() < 12 || usize::from(d.u16_at(2)) != d.len() {
            return Err(Invalid::Event.into());
        }
        let kind = d.u16_at(4);
        if d.u16_at(6) != METHOD || !matches!(kind, 5 | 6) {
            return Ok(None);
        }
        let api = match d.u16_at(0) {
            0x0300 => Api::V3,
            0x0400 => Api::V4,
            _ => return Err(Invalid::Event.into()),
        };
        if event.status != 0 || d.u16_at(10) != 0 {
            return Err(Invalid::Event.into());
        }
        let id = d.u16_at(8);
        let mut burst = None;
        let mut status = None;
        let mut rest = &d[12..];
        while !rest.is_empty() {
            let (tag, value, tail) = xtlv(rest, true).ok_or(Invalid::Event)?;
            match tag {
                515 | 520 | 521 => {
                    let version = match tag {
                        515 => 1,
                        520 => 2,
                        _ => 3,
                    };
                    let record = Burst::parse(value, version).ok_or(Invalid::Event)?;
                    if burst.is_some()
                        || record.report.id != id
                        || (!event.peer.is_zero() && event.peer != record.report.peer)
                    {
                        return Err(Invalid::Event.into());
                    }
                    burst = Some(record);
                }
                518 => {
                    if status.is_some() || value.len() != 12 || value.u16_at(0) != id {
                        return Err(Invalid::Event.into());
                    }
                    status = Some(Status {
                        state: value.u16_at(2).cast_signed(),
                        code: value.u32_at(4).cast_signed(),
                        number: value.u16_at(8),
                        core: value.u16_at(10),
                    });
                }
                _ => {}
            }
            rest = tail;
        }
        if kind == 5 && burst.is_none() {
            return Err(Invalid::Event.into());
        }
        Ok(Some(Self {
            interface: event.interface,
            bss: event.bss,
            api,
            id,
            ended: kind == 6,
            burst,
            status,
            peer: event.peer,
        }))
    }
}
