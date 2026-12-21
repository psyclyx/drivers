//! Exact rational coordinate conversions and bounded sentence parsing.
use crate::{Error, Fault, Invalid, Result, error::CONFIG};
use binary32::Binary32;
use binary64::Binary64;
use qmi::loc::{batch, fix};

const SCALE: u32 = 1_000_000_000;
const COORDINATE: Error = Error::Invalid(Invalid::Coordinate);
const SENTENCE: Error = Error::Device(Fault::Sentence);

/// Geodetic coordinates, stored as signed nanodegrees.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Coordinates {
    latitude: i64,
    longitude: i64,
}
impl Coordinates {
    /// Validate a latitude in ±90 degrees and a longitude in ±180 degrees.
    pub const fn new(latitude: i64, longitude: i64) -> Option<Self> {
        if latitude.unsigned_abs() > 90_000_000_000 || longitude.unsigned_abs() > 180_000_000_000 {
            return None;
        }
        Some(Self {
            latitude,
            longitude,
        })
    }
    /// Decode raw IEEE 754 coordinates. Check the original range before
    /// rounding, including values within half a nanodegree of the limit.
    pub fn from_bits(latitude: u64, longitude: u64) -> Option<Self> {
        const MAGNITUDE: u64 = u64::MAX >> 1;
        if latitude & MAGNITUDE > 0x4056_8000_0000_0000
            || longitude & MAGNITUDE > 0x4066_8000_0000_0000
        {
            return None;
        }
        Self::new(
            Binary64::from_bits(latitude).scaled(SCALE)?,
            Binary64::from_bits(longitude).scaled(SCALE)?,
        )
    }
    /// Nanodegrees north of the equator.
    pub const fn latitude(self) -> i64 {
        self.latitude
    }
    /// Nanodegrees east of the prime meridian.
    pub const fn longitude(self) -> i64 {
        self.longitude
    }
    /// Encode latitude and longitude for requests to the location engine.
    pub fn bits(self) -> (u64, u64) {
        // Both ratios have a nonzero denominator and a bounded magnitude.
        (
            Binary64::from_scaled(self.latitude, SCALE)
                .unwrap_or_default()
                .to_bits(),
            Binary64::from_scaled(self.longitude, SCALE)
                .unwrap_or_default()
                .to_bits(),
        )
    }
    /// Construct an assistance request. Supply an explicit uncertainty and
    /// optional Unix timestamp in milliseconds.
    pub fn assistance(self, radius_mm: u32, utc: Option<u64>) -> Result<fix::Injected<'static>> {
        if radius_mm == 0 {
            return Err(CONFIG);
        }
        let (latitude, longitude) = self.bits();
        let radius = Binary32::from_scaled(i64::from(radius_mm), 1000).ok_or(COORDINATE)?;
        Ok(fix::Injected {
            latitude: Some(latitude),
            longitude: Some(longitude),
            radius: Some(radius.to_bits()),
            utc,
            ..Default::default()
        })
    }
}

fn scaled(bits: Option<u32>, units: u32, unsigned: bool) -> Result<Option<i64>> {
    let Some(raw) = bits else { return Ok(None) };
    let f = Binary32::from_bits(raw);
    if unsigned && f.sign_bit() && !f.is_zero() {
        return Err(COORDINATE);
    }
    f.scaled(units).ok_or(COORDINATE).map(Some)
}
/// A subset of position fields in integer physical units. Each absent
/// field stays absent. The original wire report retains all metadata.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Fix {
    /// Latitude and longitude.
    pub coordinates: Coordinates,
    /// Unix timestamp in milliseconds.
    pub utc: Option<u64>,
    /// Ellipsoid altitude in millimetres.
    pub height_mm: Option<i64>,
    /// Horizontal uncertainty radius in millimetres.
    pub radius_mm: Option<i64>,
    /// Horizontal speed in millimetres per second.
    pub speed_mm_s: Option<i64>,
    /// Heading in microdegrees.
    pub heading_udeg: Option<i64>,
}
impl Fix {
    /// Convert one successful or intermediate fix. An event without
    /// coordinates, including a failed fix, yields `Ok(None)`.
    pub fn from_report(report: &fix::Report<'_>) -> Result<Option<Self>> {
        if report.status > qmi::loc::IN_PROGRESS {
            return Ok(None);
        }
        let coordinates = match (report.latitude, report.longitude) {
            (None, None) => return Ok(None),
            (Some(lat), Some(lon)) => Coordinates::from_bits(lat, lon).ok_or(COORDINATE)?,
            _ => return Err(COORDINATE),
        };
        let heading_udeg = scaled(report.heading, 1_000_000, true)?;
        if heading_udeg.is_some_and(|v| v > 360_000_000) {
            return Err(COORDINATE);
        }
        Ok(Some(Self {
            coordinates,
            utc: report.utc,
            height_mm: scaled(report.height, 1000, false)?,
            radius_mm: scaled(report.radius, 1000, true)?,
            speed_mm_s: scaled(report.speed, 1000, true)?,
            heading_udeg,
        }))
    }
    /// Convert a stored position, observing the batch validity bitmap.
    pub fn from_record(row: &batch::Record) -> Result<Option<Self>> {
        let valid = |bit: u32| row.valid & (1u64 << bit) != 0;
        Self::from_report(&fix::Report {
            latitude: valid(0).then_some(row.latitude),
            longitude: valid(1).then_some(row.longitude),
            radius: valid(2).then_some(row.radius),
            speed: valid(3).then_some(row.speed),
            height: valid(5).then_some(row.height),
            heading: valid(7).then_some(row.heading),
            utc: valid(10).then_some(row.utc),
            ..Default::default()
        })
    }
    /// Convert a last-known fix returned by the engine.
    pub fn from_best(row: &fix::Best<'_>) -> Result<Option<Self>> {
        if row.status != 0 {
            return Ok(None);
        }
        Self::from_report(&fix::Report {
            latitude: row.latitude,
            longitude: row.longitude,
            utc: row.utc,
            height: row.height,
            radius: row.radius,
            speed: row.speed,
            heading: row.heading,
            ..Default::default()
        })
    }
}
/// Borrowed NMEA 0183 sentence with a checked optional checksum.
#[derive(Clone, Copy)]
pub struct Sentence<'a> {
    body: &'a [u8],
    checked: bool,
}
fn hex(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'A'..=b'F' => Some(b - b'A' + 10),
        b'a'..=b'f' => Some(b - b'a' + 10),
        _ => None,
    }
}
impl<'a> Sentence<'a> {
    /// Check one ordinary sentence. Extended tag blocks and multiple
    /// sentences remain available through [`crate::Event::Nmea`].
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let bytes = bytes.strip_suffix(&[0]).unwrap_or(bytes);
        let bytes = bytes.strip_suffix(b"\n").unwrap_or(bytes);
        let bytes = bytes.strip_suffix(b"\r").unwrap_or(bytes);
        let [b'$' | b'!', body @ ..] = bytes else {
            return Err(SENTENCE);
        };
        let (body, checked) = if let [prefix @ .., b'*', hi, lo] = body {
            let sum = hex(*hi).ok_or(SENTENCE)? << 4 | hex(*lo).ok_or(SENTENCE)?;
            if prefix.iter().fold(0, |x, &b| x ^ b) != sum {
                return Err(SENTENCE);
            }
            (prefix, true)
        } else {
            (body, false)
        };
        if body.is_empty()
            || body[0] == b','
            || body
                .iter()
                .any(|b| !matches!(*b, 32..=126) || matches!(*b, b'$' | b'!' | b'*'))
        {
            return Err(SENTENCE);
        }
        Ok(Self { body, checked })
    }
    /// A checksum was present and verified.
    pub const fn checked(self) -> bool {
        self.checked
    }
    /// Formatter and fields. Empty elements are significant.
    pub fn fields(self) -> impl Iterator<Item = &'a [u8]> {
        self.body.split(|b| *b == b',')
    }
}
