//! Position reports and externally supplied fixes. Angles and
//! measurements use raw IEEE 754 binary32 unless otherwise specified.
//! No coordinate or application identifier implements Debug.
use crate::{
    Error, ServiceResult,
    packed::{Element, Reader, Sequence, Writer},
    radio::{Octets, fields, structure},
};

structure! {
    /// Request origin.
    #[derive(Default)]
    Application<'a> {
        provider: Octets<'a, 24> => "Provider name.",
        name: Octets<'a, 32> => "Application name.",
        version_valid: bool => "Version present.",
        version: Octets<'a, 8> => "Version bytes.",
    }
}

fields! {
    /// Session settings.
    #[derive(Default)]
    Criteria<'a> {
        required { 0x01 session: u8 => "Client session number." }
        optional {
            0x10 recurrence: u32 => "Periodic or single fix.",
            0x11 accuracy: u32 => "Horizontal accuracy class.",
            0x12 intermediate: u32 => "Intermediate reporting mode.",
            0x13 interval: u32 => "Minimum final report interval in milliseconds.",
            0x14 application: Application<'a> => "Application identifier.",
            0x15 altitude: u32 => "Altitude assumption reports.",
            0x16 period: u32 => "Minimum intermediate interval in milliseconds.",
            0x17 timeout: u32 => "Maximum fix time in milliseconds.",
            0x18 share: bool => "Allow other clients to see fixes.",
        }
    }
}

fields! {
    /// Active session settings.
    #[derive(Default)]
    CriteriaReport<'a> {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 accuracy: u32 => "Horizontal accuracy class.",
            0x11 intermediate: u32 => "Intermediate reporting mode.",
            0x12 interval: u32 => "Minimum final report interval in milliseconds.",
            0x13 application: Application<'a> => "Application identifier.",
            0x14 altitude: u32 => "Altitude assumption reports.",
            0x15 period: u32 => "Minimum intermediate interval in milliseconds.",
            0x16 timeout: u32 => "Maximum fix time in milliseconds.",
            0x17 share: bool => "Allow other clients to see fixes.",
        }
    }
}

fields! {
    /// One client fix session.
    #[derive(Debug, PartialEq, Eq)]
    Session {
        required { 0x01 session: u8 => "Client session number." }
        optional {}
    }
}

fields! {
    /// Fix session boundary.
    #[derive(Debug, PartialEq, Eq)]
    SessionState {
        required { 0x01 state: u32 => "Started or finished." }
        optional { 0x10 session: u8 => "Client session number if identifiable." }
    }
}

fields! {
    /// Alternate recurrence-only indication layout.
    #[derive(Debug, Default)]
    Recurrence {
        required {}
        optional { 0x10 recurrence: u32 => "Periodic or single fix." }
    }
}

structure! {
    /// GNSS timestamp.
    #[derive(Debug,Default,PartialEq,Eq)]
    GpsTime {
        week: u16 => "GPS week.",
        millis: u32 => "Milliseconds into the week.",
    }
}

structure! {
    /// Geometric uncertainty factors.
    #[derive(Debug,Default,PartialEq,Eq)]
    Dilution {
        position: u32 => "Position.",
        horizontal: u32 => "Horizontal.",
        vertical: u32 => "Vertical.",
    }
}

structure! {
    /// Sensor participation.
    #[derive(Debug,Default,PartialEq,Eq)]
    Usage {
        sensors: u32 => "Sensors used.",
        aiding: u32 => "Aiding indicators.",
    }
}

fields! {
    /// Final or intermediate position report.
    #[derive(Default)]
    Report<'a> {
        required {
            0x01 status: u32 => "Fix status.",
            0x02 session: u8 => "Session number.",
        }
        optional {
            0x10 latitude: u64 => "Geodetic latitude in degrees (binary64).",
            0x11 longitude: u64 => "Geodetic longitude in degrees (binary64).",
            0x12 radius: u32 => "Horizontal uncertainty radius in metres.",
            0x13 minor: u32 => "Semi-minor horizontal uncertainty in metres.",
            0x14 major: u32 => "Semi-major horizontal uncertainty in metres.",
            0x15 azimuth: u32 => "Ellipse azimuth in degrees.",
            0x16 confidence: u8 => "Horizontal confidence percent.",
            0x17 reliability: u32 => "Horizontal reliability.",
            0x18 speed: u32 => "Horizontal speed in metres per second.",
            0x19 speed_error: u32 => "Horizontal speed uncertainty in metres per second.",
            0x1a height: u32 => "Altitude above ellipsoid in metres.",
            0x1b altitude: u32 => "Altitude above mean sea level in metres.",
            0x1c vertical_error: u32 => "Vertical uncertainty in metres.",
            0x1d vertical_confidence: u8 => "Vertical confidence percent.",
            0x1e vertical_reliability: u32 => "Vertical reliability.",
            0x1f climb: u32 => "Vertical speed in metres per second.",
            0x20 heading: u32 => "Heading in degrees.",
            0x21 heading_error: u32 => "Heading uncertainty in degrees.",
            0x22 declination: u32 => "Magnetic deviation in degrees.",
            0x23 technologies: u32 => "Positioning technologies.",
            0x24 dop: Dilution => "Precision dilution factors.",
            0x25 utc: u64 => "Unix timestamp in milliseconds.",
            0x26 leap_seconds: u8 => "Leap second adjustment.",
            0x27 gps: GpsTime => "GPS timestamp.",
            0x28 time_error: u32 => "Time uncertainty in milliseconds.",
            0x29 time_source: u32 => "Time reference.",
            0x2a sensor_usage: Usage => "Sensor and aiding masks.",
            0x2b fix: u32 => "Session fix number.",
            0x2c used: Sequence<'a, u16> => "Satellite IDs used.",
            0x2d assumed: bool => "Altitude assumed.",
        }
    }
}

fields! {
    /// Best available position with echoed token.
    #[derive(Default)]
    Best<'a> {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 token: u32 => "Caller token.",
            0x11 latitude: u64 => "Geodetic latitude in degrees (binary64).",
            0x12 longitude: u64 => "Geodetic longitude in degrees (binary64).",
            0x13 radius: u32 => "Horizontal uncertainty radius in metres.",
            0x14 height: u32 => "Altitude above ellipsoid in metres.",
            0x15 vertical_error: u32 => "Vertical uncertainty in metres.",
            0x16 utc: u64 => "Unix timestamp in milliseconds.",
            0x17 time_error: u32 => "Time uncertainty in milliseconds.",
            0x18 minor: u32 => "Semi-minor horizontal uncertainty in metres.",
            0x19 major: u32 => "Semi-major horizontal uncertainty in metres.",
            0x1a azimuth: u32 => "Ellipse azimuth in degrees.",
            0x1b confidence: u8 => "Horizontal confidence percent.",
            0x1c elliptical_confidence: u8 => "Horizontal ellipse confidence percent.",
            0x1d reliability: u32 => "Horizontal reliability.",
            0x1e speed: u32 => "Horizontal speed in metres per second.",
            0x1f speed_error: u32 => "Horizontal speed uncertainty in metres per second.",
            0x20 altitude: u32 => "Altitude above mean sea level in metres.",
            0x21 vertical_confidence: u8 => "Vertical confidence percent.",
            0x22 vertical_reliability: u32 => "Vertical reliability.",
            0x23 climb: u32 => "Vertical speed in metres per second.",
            0x24 climb_error: u32 => "Vertical speed uncertainty in metres per second.",
            0x25 heading: u32 => "Heading in degrees.",
            0x26 heading_error: u32 => "Heading uncertainty in degrees.",
            0x27 declination: u32 => "Magnetic deviation in degrees.",
            0x28 technologies: u32 => "Positioning technologies.",
            0x29 dop: Dilution => "Precision dilution factors.",
            0x2a gps: GpsTime => "GPS timestamp.",
            0x2b time_source: u32 => "Time reference.",
            0x2c sensor_usage: Usage => "Sensor and aiding masks.",
            0x2d used: Sequence<'a, u16> => "Satellite IDs used.",
        }
    }
}

fields! {
    /// Assistance requested around one coarse fix.
    #[derive(Default)]
    PositionRequest {
        required {
            0x01 latitude: u64 => "Geodetic latitude in degrees (binary64).",
            0x02 longitude: u64 => "Geodetic longitude in degrees (binary64).",
            0x03 radius: u32 => "Horizontal uncertainty radius in metres.",
            0x04 utc: u64 => "Unix timestamp in milliseconds.",
        }
        optional {}
    }
}

structure! {
    /// Injected altitude classification.
    #[derive(Debug,Default)]
    AltitudeSource {
        source: u32 => "Source.",
        dependency: u32 => "Link to horizontal fix.",
        coverage: u32 => "Uncertainty coverage.",
    }
}

structure! {
    /// East, north and up components in metres per second.
    #[derive(Debug,Default)]
    Velocity {
        east: u32 => "East.",
        north: u32 => "North.",
        up: u32 => "Up.",
    }
}

/// Satellite list with a four-byte count, as used by position injection.
#[derive(Clone, Copy)]
pub struct Used<'a>(pub Sequence<'a, u16>);
impl<'a> Element<'a> for Used<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        let count = usize::try_from(r.u32()?).map_err(|_| Error::Length)?;
        Ok(Self(Sequence::take_entries(r, count)?))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.u32(u32::try_from(self.0.len()).map_err(|_| Error::Length)?)?;
        self.0.put_entries(w)
    }
}
fields! {
    /// Position assistance with optional velocity and satellite details.
    #[derive(Default)]
    Injected<'a> {
        required {}
        optional {
            0x10 latitude: u64 => "Geodetic latitude in degrees (binary64).",
            0x11 longitude: u64 => "Geodetic longitude in degrees (binary64).",
            0x12 radius: u32 => "Horizontal uncertainty radius in metres.",
            0x13 confidence: u8 => "Horizontal confidence percent.",
            0x14 reliability: u32 => "Horizontal reliability.",
            0x15 height: u32 => "Altitude above ellipsoid in metres.",
            0x16 altitude: u32 => "Altitude above mean sea level in metres.",
            0x17 vertical_error: u32 => "Vertical uncertainty in metres.",
            0x18 vertical_confidence: u8 => "Vertical confidence percent.",
            0x19 vertical_reliability: u32 => "Vertical reliability.",
            0x1a source: AltitudeSource => "Altitude provenance.",
            0x1b utc: u64 => "Unix timestamp in milliseconds.",
            0x1c age: u32 => "Fix age in milliseconds.",
            0x1d origin: u32 => "Position source.",
            0x1e raw_radius: u32 => "Raw horizontal uncertainty in metres.",
            0x1f raw_confidence: u8 => "Raw horizontal confidence percent.",
            0x20 requested: bool => "Engine requested this injection.",
            0x21 provider: u32 => "Source provider.",
            0x22 gps: GpsTime => "GPS timestamp.",
            0x23 time_error: u32 => "Time uncertainty in milliseconds.",
            0x24 velocity: Velocity => "Velocity in the local frame.",
            0x25 uncertainty: Velocity => "Velocity uncertainties.",
            0x26 used: Used<'a> => "Satellite IDs used.",
            0x27 satellites: u8 => "Number of satellites used.",
        }
    }
}
