//! Deferred fix collection and movement-based reports.
use super::fix::{Dilution, GpsTime};
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

fields! {
    /// Request a batch buffer.
    #[derive(Debug)]
    Capacity {
        required {
            0x01 token: u32 => "Caller token.",
            0x02 count: u32 => "Desired fix capacity.",
        }
        optional {}
    }
}

fields! {
    /// Batch buffer reservation.
    #[derive(Debug)]
    Reserved {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 token: u32 => "Caller token.",
            0x03 count: u32 => "Available fixes.",
        }
        optional {}
    }
}

fields! {
    /// Batch settings.
    #[derive(Debug, Default)]
    Options {
        required {}
        optional {
            0x10 period: u32 => "Minimum interval in milliseconds.",
            0x11 accuracy: u32 => "Accuracy class.",
            0x12 timeout: u32 => "Fix timeout in milliseconds.",
            0x13 distance: u32 => "Minimum distance.",
            0x14 all: bool => "Batch all positions.",
            0x15 request: u32 => "Request ID.",
        }
    }
}

fields! {
    /// Batch activation.
    #[derive(Debug)]
    Started {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 request: u32 => "Request ID." }
    }
}

fields! {
    /// Batch threshold.
    #[derive(Debug)]
    Filled {
        required { 0x01 count: u32 => "Entries ready." }
        optional {}
    }
}

structure! {
    /// Buffered fix with a validity bitmap.
    #[derive(Default)]
    Record {
        fix: u32 => "Fix number.",
        valid: u64 => "Valid fields after the mask, least significant first.",
        latitude: u64 => "Latitude in degrees (binary64).",
        longitude: u64 => "Longitude in degrees (binary64).",
        radius: u32 => "Horizontal uncertainty (binary32).",
        speed: u32 => "Horizontal speed (binary32).",
        speed_error: u32 => "Horizontal speed uncertainty (binary32).",
        height: u32 => "Ellipsoid altitude (binary32).",
        climb: u32 => "Vertical speed (binary32).",
        heading: u32 => "Heading (binary32).",
        heading_error: u32 => "Heading uncertainty (binary32).",
        technologies: u32 => "Positioning technology mask.",
        utc: u64 => "Unix timestamp in milliseconds.",
        time_error: u32 => "Time uncertainty (binary32).",
        declination: u32 => "Magnetic deviation (binary32).",
        vertical_error: u32 => "Vertical uncertainty (binary32).",
        confidence: u8 => "Horizontal confidence percent.",
        gps: GpsTime => "Satellite time.",
    }
}

fields! {
    /// One live batch report.
    #[derive(Default)]
    Live {
        required { 0x01 record: Record => "Fix." }
        optional {}
    }
}

fields! {
    /// Read up to five batch entries.
    #[derive(Debug)]
    Read {
        required {
            0x01 count: u32 => "Entry limit.",
            0x02 token: u32 => "Caller token.",
        }
        optional {}
    }
}

fields! {
    /// Batch contents.
    #[derive(Default)]
    Records<'a> {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 token: u32 => "Caller token.",
        }
        optional {
            0x10 count: u32 => "Entries returned.",
            0x11 records: Sequence<'a, Record> => "Buffered fixes.",
        }
    }
}

fields! {
    /// Stop collecting fixes.
    #[derive(Debug)]
    Halt {
        required { 0x01 token: u32 => "Caller token." }
        optional { 0x10 request: u32 => "Request ID." }
    }
}

fields! {
    /// Batch stop result.
    #[derive(Debug)]
    Stopped {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 token: u32 => "Caller token.",
        }
        optional { 0x10 request: u32 => "Request ID." }
    }
}

fields! {
    /// Batch release result.
    #[derive(Debug)]
    Released {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 token: u32 => "Caller token.",
        }
        optional {}
    }
}

fields! {
    /// Distance-based tracking request.
    #[derive(Debug)]
    Distance {
        required {
            0x01 request: u8 => "Request ID.",
            0x02 distance: u32 => "Minimum distance.",
            0x03 kind: u32 => "Distance type.",
            0x04 origin: bool => "Request starting point.",
        }
        optional {
            0x10 latency: u32 => "Maximum delivery latency.",
            0x11 usage: u32 => "Usage type.",
        }
    }
}

fields! {
    /// Distance request number.
    #[derive(Debug)]
    Id {
        required { 0x01 request: u8 => "Request ID." }
        optional {}
    }
}

fields! {
    /// Distance-based tracking status.
    #[derive(Debug)]
    Progress {
        required { 0x01 status: u32 => "Operation or session status." }
        optional { 0x10 request: u8 => "Request ID." }
    }
}

structure! {
    /// Distance or fence position with explicit validity flags.
    #[derive(Default)]
    Point {
        utc: u64 => "Unix timestamp in milliseconds.",
        latitude: u64 => "Latitude in degrees (binary64).",
        longitude: u64 => "Longitude in degrees (binary64).",
        minor: u32 => "Semi-minor axis (binary32).",
        major: u32 => "Semi-major axis (binary32).",
        azimuth: u32 => "Ellipse orientation (binary32).",
        speed_valid: u8 => "Speed present.",
        speed: u32 => "Horizontal speed (binary32).",
        height_valid: u8 => "Height present.",
        height: u32 => "Height above ellipsoid (binary32).",
        error_valid: u8 => "Uncertainty present.",
        error: u32 => "Vertical uncertainty (binary32).",
        climb_valid: u8 => "Vertical speed present.",
        climb: u32 => "Vertical speed (binary32).",
        heading_valid: u8 => "Heading present.",
        heading: u32 => "Heading (binary32).",
    }
}

fields! {
    /// Movement-triggered fix.
    #[derive(Default)]
    Travel<'a> {
        required {
            0x01 request: u8 => "Session ID.",
            0x02 point: Point => "Fix.",
            0x03 kind: u32 => "Position type.",
        }
        optional {
            0x10 heading_error: u32 => "Heading uncertainty (binary32).",
            0x11 speed_error: u32 => "Speed uncertainty (binary32).",
            0x12 confidence: u8 => "Horizontal confidence.",
            0x13 vertical_confidence: u8 => "Vertical confidence.",
            0x14 dop: Dilution => "Precision dilution factors.",
            0x15 used: Sequence<'a, u16> => "Satellites used.",
            0x16 source: u32 => "Position source.",
        }
    }
}
