//! Per-frame receive diagnostics from ANDROID_RANGE_DIAGNOSTICS_NTF.
//!
//! AOSP `uci_packets.pdl` AndroidRangeDiagnosticsNtf and FrameReportTlv.
//! Keep reported time, distance and signal fields in their wire units.
//! The controller determines sample packing. This module validates all
//! frame, metric and CIR lengths before exposing any measurements.
use crate::{Cursor, Error, Result};

/// One ranging exchange, potentially containing several received frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Session ID or handle.
    pub token: u32,
    /// Matching ranging sequence.
    pub sequence: u32,
    records: &'a [u8],
}
impl<'a> Report<'a> {
    /// Parse a complete notification payload, after reassembly.
    pub fn parse(payload: &'a [u8]) -> Result<Self> {
        let mut c = Cursor(payload);
        let token = c.u32()?;
        let sequence = c.u32()?;
        let n = c.u8()?;
        let records = c.0;
        for _ in 0..n {
            frame(&mut c)?;
        }
        c.finish()?;
        Ok(Self {
            token,
            sequence,
            records,
        })
    }
    /// Reported frames in their original order.
    pub fn frames(self) -> impl Iterator<Item = Capture<'a>> {
        let mut c = Cursor(self.records);
        core::iter::from_fn(move || frame(&mut c).ok())
    }
}
/// One received frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture<'a> {
    /// UWB message identifier.
    pub message: u8,
    /// UWB action.
    pub action: u8,
    /// Selected antenna set.
    pub antennas: u8,
    metrics: &'a [u8],
}
impl<'a> Capture<'a> {
    /// Metrics for this capture. Unknown types retain their data.
    pub fn metrics(self) -> impl Iterator<Item = Metric<'a>> {
        let mut c = Cursor(self.metrics);
        core::iter::from_fn(move || metric(&mut c).ok())
    }
}
fn frame<'a>(c: &mut Cursor<'a>) -> Result<Capture<'a>> {
    let [message, action, antennas, n] = c.array()?;
    let head = c.0;
    for _ in 0..n {
        metric(c)?;
    }
    Ok(Capture {
        message,
        action,
        antennas,
        metrics: &head[..head.len() - c.0.len()],
    })
}

/// Native measurement in a report TLV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Metric<'a> {
    /// Receiver signal strengths.
    Rssi(&'a [u8]),
    /// Angle measurements.
    Angles(Angles<'a>),
    /// Channel impulse responses.
    Impulses(Impulses<'a>),
    /// First and peak path estimates by segment and receiver.
    Segments(Segments<'a>),
    /// Controller-specific TLV.
    Raw(u8, &'a [u8]),
}
fn metric<'a>(c: &mut Cursor<'a>) -> Result<Metric<'a>> {
    let tag = c.u8()?;
    let n = usize::from(c.u16()?);
    let data = c.take(n)?;
    match tag {
        0 => Ok(Metric::Rssi(data)),
        1 => {
            let (angles, rest) = data.as_chunks::<8>();
            if !rest.is_empty() {
                return Err(Error::Length);
            }
            Ok(Metric::Angles(Angles(angles)))
        }
        2 => {
            let mut p = Cursor(data);
            let count = p.u8()?;
            let values = p.0;
            for _ in 0..count {
                window(&mut p)?;
            }
            p.finish()?;
            Ok(Metric::Impulses(Impulses(values)))
        }
        6 => {
            let (rows, rest) = data.as_chunks::<17>();
            if !rest.is_empty() {
                return Err(Error::Length);
            }
            if rows.iter().any(|r| r[0] & 7 > 4) {
                return Err(Error::Field);
            }
            Ok(Metric::Segments(Segments(rows)))
        }
        _ => Ok(Metric::Raw(tag, data)),
    }
}
/// A validated list of angles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Angles<'a>(&'a [[u8; 8]]);
/// Time, phase and angle of arrival.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Angle {
    /// Time difference.
    pub tdoa: i16,
    /// Phase difference.
    pub pdoa: i16,
    /// Angle.
    pub aoa: i16,
    /// Figure of merit.
    pub fom: u8,
    /// Measurement type.
    pub kind: u8,
}
impl Angles<'_> {
    /// Angle rows.
    pub fn measurements(self) -> impl ExactSizeIterator<Item = Angle> {
        self.0.iter().map(|r| Angle {
            tdoa: i16::from_le_bytes([r[0], r[1]]),
            pdoa: i16::from_le_bytes([r[2], r[3]]),
            aoa: i16::from_le_bytes([r[4], r[5]]),
            fom: r[6],
            kind: r[7],
        })
    }
}
/// Channel impulse response records.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Impulses<'a>(&'a [u8]);
impl<'a> Impulses<'a> {
    /// One sample window per reported CIR.
    pub fn windows(self) -> impl Iterator<Item = Window<'a>> {
        let mut c = Cursor(self.0);
        core::iter::from_fn(move || window(&mut c).ok())
    }
}
/// Native sample window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window<'a> {
    /// Earliest path.
    pub first: Path,
    /// Peak path.
    pub peak: Path,
    /// Offset relative to the first path.
    pub offset: u8,
    /// Number of samples, independent of byte length.
    pub samples: u8,
    /// Packed samples.
    pub data: &'a [u8],
}
fn window<'a>(c: &mut Cursor<'a>) -> Result<Window<'a>> {
    let first = path(c.array()?);
    let peak = path(c.array()?);
    let offset = c.u8()?;
    let samples = c.u8()?;
    let n = usize::from(c.u16()?);
    Ok(Window {
        first,
        peak,
        offset,
        samples,
        data: c.take(n)?,
    })
}
/// One propagation path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Path {
    /// Sample index.
    pub index: u16,
    /// CIR SNR or segment received signal level (Q8.8).
    pub level: u16,
    /// Arrival in device units, Q6.9 ns in segment metrics.
    pub time: u16,
}
fn path([i0, i1, l0, l1, t0, t1]: [u8; 6]) -> Path {
    Path {
        index: u16::from_le_bytes([i0, i1]),
        level: u16::from_le_bytes([l0, l1]),
        time: u16::from_le_bytes([t0, t1]),
    }
}
/// Per-segment path metrics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segments<'a>(&'a [[u8; 17]]);
/// Segment and receiver fields and two measured paths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    /// Zero for Ipatov and 1 through 4 for STS0 through STS3.
    pub segment: u8,
    /// Receiver side flag.
    pub controller: bool,
    /// Receiver index.
    pub receiver: u8,
    /// RF noise floor.
    pub noise: u16,
    /// Segment RSL.
    pub level: u16,
    /// First received path.
    pub first: Path,
    /// Peak path.
    pub peak: Path,
}
impl Segments<'_> {
    /// Decoded path metrics in report order.
    pub fn measurements(self) -> impl ExactSizeIterator<Item = Segment> {
        self.0.iter().map(|r| Segment {
            segment: r[0] & 7,
            controller: r[0] & 8 != 0,
            receiver: r[0] >> 4,
            noise: u16::from_le_bytes([r[1], r[2]]),
            level: u16::from_le_bytes([r[3], r[4]]),
            first: path([r[5], r[6], r[7], r[8], r[9], r[10]]),
            peak: path([r[11], r[12], r[13], r[14], r[15], r[16]]),
        })
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn diagnostic_impulses() {
    diagnostic_measurements(2);
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn diagnostic_segments() {
    diagnostic_measurements(6);
}
#[cfg(kani)]
fn diagnostic_measurements(tag: u8) {
    let mut b = [0; 20];
    b[0] = tag;
    b[1] = 17;
    b[3] = kani::any();
    b[18] = kani::any();
    b[19] = kani::any();
    let mut c = Cursor(&b);
    let result = metric(&mut c);
    if tag == 2 {
        assert_eq!(result.is_ok(), b[3] == 1 && b[18] == 0 && b[19] == 0);
    } else {
        assert_eq!(result.is_ok(), b[3] & 7 < 5);
    }
    if let Ok(m) = result {
        assert!(c.0.is_empty());
        match m {
            Metric::Impulses(i) => assert!(i.windows().next().unwrap().data.is_empty()),
            Metric::Segments(s) => assert_eq!(s.measurements().next().unwrap().receiver, b[3] >> 4),
            _ => unreachable!(),
        }
    }
}
