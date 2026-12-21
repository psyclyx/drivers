//! SESSION_INFO ranging results.
//!
//! AOSP `uci_packets.pdl` SessionInfoNtf and `src/lib.rs`
//! DlTdoaRangingMeasurement. Reserved bytes are skipped. All times,
//! angles and quality indicators retain their on-wire representation.
use crate::{Cursor, Error, Result};

/// Ranging measurement format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Two-way ranging.
    TwoWay,
    /// One-way angle of arrival.
    Aoa,
    /// Downlink time difference of arrival.
    DlTdoa,
}
/// Peer address length and value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Address {
    /// Short address.
    Short(u16),
    /// Extended MAC address.
    Extended(u64),
}
/// One angle and figure of merit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Angle {
    /// Signed fixed-point value.
    pub value: i16,
    /// Figure of merit.
    pub fom: u8,
}
impl Angle {
    fn parse(c: &mut Cursor<'_>) -> Result<Self> {
        Ok(Self {
            value: i16::from_le_bytes(c.array()?),
            fom: c.u8()?,
        })
    }
}
/// Pair of azimuth and elevation angles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Direction {
    /// Azimuth angle.
    pub azimuth: Angle,
    /// Elevation angle.
    pub elevation: Angle,
}
impl Direction {
    fn parse(c: &mut Cursor<'_>) -> Result<Self> {
        Ok(Self {
            azimuth: Angle::parse(c)?,
            elevation: Angle::parse(c)?,
        })
    }
}
/// Two-way measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TwoWay {
    /// Distance field including any invalid sentinel.
    pub distance: u16,
    /// Local angles.
    pub local: Direction,
    /// Destination angles.
    pub destination: Direction,
    /// Ranging slot.
    pub slot: u8,
    /// Signal strength.
    pub rssi: u8,
}
/// One-way angle of arrival measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aoa {
    /// Frame sequence number.
    pub sequence: u8,
    /// Block index.
    pub block: u16,
    /// Local angles.
    pub local: Direction,
}
/// Downlink time difference of arrival record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DlTdoa<'a> {
    /// Message type.
    pub kind: u8,
    /// Message control field.
    pub control: u16,
    /// Block index.
    pub block: u16,
    /// Round index.
    pub round: u8,
    /// Local angles.
    pub local: Direction,
    /// Signal strength.
    pub rssi: u8,
    /// Transmit timestamp.
    pub tx: u64,
    /// Receive timestamp.
    pub rx: u64,
    /// Anchor carrier frequency offset.
    pub anchor_cfo: u16,
    /// Carrier frequency offset.
    pub cfo: u16,
    /// Initiator reply time.
    pub initiator: u32,
    /// Responder reply time.
    pub responder: u32,
    /// Initiator-responder time of flight.
    pub tof: u16,
    /// Anchor location, either absent, WGS84 or relative.
    pub location: &'a [u8],
    /// Active ranging round indices.
    pub rounds: &'a [u8],
}
/// Payload specific to the ranging mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value<'a> {
    /// Two-way ranging.
    TwoWay(TwoWay),
    /// One-way ranging.
    Aoa(Aoa),
    /// Downlink TDoA.
    DlTdoa(DlTdoa<'a>),
}
/// One peer measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measurement<'a> {
    /// Reporting peer.
    pub address: Address,
    /// Measurement result status.
    pub status: u8,
    /// Non-line-of-sight indicator.
    pub nlos: u8,
    /// Mode-specific fields.
    pub value: Value<'a>,
}
fn timestamp(c: &mut Cursor<'_>, wide: bool) -> Result<u64> {
    if wide {
        return c.u64();
    }
    let mut value = [0; 8];
    value[..5].copy_from_slice(c.take(5)?);
    Ok(u64::from_le_bytes(value))
}
fn measure<'a>(c: &mut Cursor<'a>, format: Format, extended: bool) -> Result<Measurement<'a>> {
    let address = if extended {
        Address::Extended(c.u64()?)
    } else {
        Address::Short(c.u16()?)
    };
    let status = c.u8()?;
    let (nlos, value) = match format {
        Format::TwoWay => {
            let nlos = c.u8()?;
            let v = TwoWay {
                distance: c.u16()?,
                local: Direction::parse(c)?,
                destination: Direction::parse(c)?,
                slot: c.u8()?,
                rssi: c.u8()?,
            };
            c.take(if extended { 5 } else { 11 })?;
            (nlos, Value::TwoWay(v))
        }
        Format::Aoa => {
            let nlos = c.u8()?;
            let v = Aoa {
                sequence: c.u8()?,
                block: c.u16()?,
                local: Direction::parse(c)?,
            };
            (nlos, Value::Aoa(v))
        }
        Format::DlTdoa => {
            let kind = c.u8()?;
            let control = c.u16()?;
            let block = c.u16()?;
            let round = c.u8()?;
            let nlos = c.u8()?;
            let location = match (control >> 5) & 3 {
                0 => 0,
                1 => 12,
                2 => 10,
                _ => return Err(Error::Field),
            };
            let v = DlTdoa {
                kind,
                control,
                block,
                round,
                local: Direction::parse(c)?,
                rssi: c.u8()?,
                tx: timestamp(c, control & 2 != 0)?,
                rx: timestamp(c, control & 8 != 0)?,
                anchor_cfo: c.u16()?,
                cfo: c.u16()?,
                initiator: c.u32()?,
                responder: c.u32()?,
                tof: c.u16()?,
                location: c.take(location)?,
                rounds: c.take(usize::from((control >> 7) & 15))?,
            };
            (nlos, Value::DlTdoa(v))
        }
    };
    Ok(Measurement {
        address,
        status,
        nlos,
        value,
    })
}
/// Complete report. [`Self::measurements`] replays only the validated
/// portion of the report, excluding vendor extensions.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Report sequence number.
    pub sequence: u32,
    /// Session token.
    pub token: u32,
    /// Ranging control request indicator.
    pub rcr: u8,
    /// Current ranging interval.
    pub interval: u32,
    /// Hybrid primary session ID.
    pub primary: u32,
    /// Uninterpreted bytes after the measurements.
    pub vendor: &'a [u8],
    records: Measurements<'a>,
}
impl<'a> Report<'a> {
    /// Parse and validate every measurement including variable-width
    /// timestamp and location fields.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let mut c = Cursor(bytes);
        let sequence = c.u32()?;
        let token = c.u32()?;
        let rcr = c.u8()?;
        let interval = c.u32()?;
        let format = match c.u8()? {
            1 => Format::TwoWay,
            2 => Format::DlTdoa,
            3 => Format::Aoa,
            _ => return Err(Error::Field),
        };
        c.take(1)?;
        let extended = match c.u8()? {
            0 => false,
            1 => true,
            _ => return Err(Error::Field),
        };
        let primary = c.u32()?;
        c.take(4)?;
        let left = c.u8()?;
        let start = c.0;
        for _ in 0..left {
            measure(&mut c, format, extended)?;
        }
        let records = Measurements {
            format,
            extended,
            bytes: &start[..start.len() - c.0.len()],
            left,
        };
        Ok(Self {
            sequence,
            token,
            rcr,
            interval,
            primary,
            vendor: c.0,
            records,
        })
    }
    /// Format shared by every record.
    pub const fn format(&self) -> Format {
        self.records.format
    }
    /// Iterate in report order.
    pub fn measurements(&self) -> Measurements<'a> {
        self.records.clone()
    }
}
/// Prevalidated measurement sequence.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Measurements<'a> {
    format: Format,
    extended: bool,
    bytes: &'a [u8],
    left: u8,
}
impl<'a> Iterator for Measurements<'a> {
    type Item = Measurement<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.left == 0 {
            return None;
        }
        let mut c = Cursor(self.bytes);
        let m = measure(&mut c, self.format, self.extended).ok()?;
        self.left -= 1;
        self.bytes = c.0;
        Some(m)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.left);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Measurements<'_> {}
impl core::iter::FusedIterator for Measurements<'_> {}
