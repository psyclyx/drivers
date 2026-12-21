//! Circular geofence operations and notifications.
use super::{batch::Point, fix::Dilution};
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

structure! {
    /// Horizontal region.
    #[derive(Default)]
    Circle {
        latitude: u64 => "Latitude in degrees (binary64).",
        longitude: u64 => "Longitude in degrees (binary64).",
        radius: u32 => "Radius in metres.",
    }
}

fields! {
    /// New circular region.
    #[derive(Default)]
    Add {
        required {
            0x01 token: u32 => "Caller token.",
            0x02 area: Circle => "Geometry.",
            0x03 breaches: u8 => "Breach mask.",
            0x04 include: bool => "Include fix with event.",
        }
        optional {
            0x10 responsiveness: u32 => "Responsiveness class.",
            0x11 confidence: u32 => "Confidence class.",
            0x12 interval: u32 => "Custom detection interval in seconds.",
            0x13 dwell: u32 => "Dwell interval in seconds.",
            0x14 dwell_types: u8 => "Dwell mask.",
        }
    }
}

fields! {
    /// Addition result.
    #[derive(Debug)]
    Added {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 token: u32 => "Caller token.",
            0x11 id: u32 => "New region.",
        }
    }
}

fields! {
    /// Select region.
    #[derive(Debug)]
    Region {
        required {
            0x01 id: u32 => "Region.",
            0x02 token: u32 => "Caller token.",
        }
        optional {}
    }
}

fields! {
    /// Deletion result.
    #[derive(Debug)]
    Deleted {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 id: u32 => "Region.",
            0x11 token: u32 => "Caller token.",
        }
    }
}

fields! {
    /// Current region.
    #[derive(Default)]
    Info {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 id: u32 => "Region.",
            0x11 token: u32 => "Caller token.",
            0x12 origin: u32 => "Origin.",
            0x13 relative: u32 => "Relative position.",
            0x14 area: Circle => "Geometry.",
            0x15 state: u32 => "Monitoring state.",
        }
    }
}

fields! {
    /// Change requested monitoring.
    #[derive(Debug)]
    Update {
        required {
            0x01 id: u32 => "Region.",
            0x02 token: u32 => "Caller token.",
        }
        optional {
            0x10 state: u32 => "Monitoring state.",
            0x11 breaches: u8 => "Breach mask.",
            0x12 responsiveness: u32 => "Responsiveness class.",
        }
    }
}

fields! {
    /// Edit result.
    #[derive(Debug)]
    Updated {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 id: u32 => "Region.",
            0x11 token: u32 => "Caller token.",
            0x12 failed: u32 => "Failed changes.",
        }
    }
}

fields! {
    /// Network region notice.
    #[derive(Debug)]
    Network {
        required {
            0x01 id: u32 => "Region.",
            0x02 operation: u32 => "Operation.",
        }
        optional {}
    }
}

fields! {
    /// Single boundary event.
    #[derive(Default)]
    Crossing {
        required {
            0x01 id: u32 => "Region.",
            0x02 kind: u32 => "Breach type.",
        }
        optional {
            0x10 point: Point => "Location.",
            0x11 confidence: u32 => "Confidence.",
        }
    }
}

structure! {
    /// Consecutive region IDs.
    #[derive(Debug)]
    Interval {
        first: u32 => "Lowest ID.",
        last: u32 => "Highest ID.",
    }
}

fields! {
    /// Multiple boundary events.
    #[derive(Default)]
    Crossings<'a> {
        required { 0x01 kind: u32 => "Breach type." }
        optional {
            0x10 intervals: Sequence<'a, Interval> => "Continuous region ranges.",
            0x11 ids: Sequence<'a, u32> => "Discrete region IDs.",
            0x12 point: Point => "Fix.",
            0x13 confidence: u32 => "Breach confidence.",
            0x14 heading_error: u32 => "Heading uncertainty (binary32).",
            0x15 vertical_error: u32 => "Vertical uncertainty (binary32).",
            0x16 speed_error: u32 => "Speed uncertainty (binary32).",
            0x17 horizontal: u8 => "Horizontal confidence.",
            0x18 vertical: u8 => "Vertical confidence.",
            0x19 dop: Dilution => "Precision dilution factors.",
            0x1a used: Sequence<'a, u16> => "Satellites used.",
        }
    }
}

fields! {
    /// Dwell notification.
    #[derive(Default)]
    Dwell<'a> {
        required { 0x01 kind: u32 => "Dwell type." }
        optional {
            0x10 intervals: Sequence<'a, Interval> => "Continuous region ranges.",
            0x11 ids: Sequence<'a, u32> => "Discrete region IDs.",
            0x12 point: Point => "Fix.",
            0x13 heading_error: u32 => "Heading uncertainty (binary32).",
            0x14 vertical_error: u32 => "Vertical uncertainty (binary32).",
            0x15 speed_error: u32 => "Speed uncertainty (binary32).",
            0x16 horizontal: u8 => "Horizontal confidence.",
            0x17 vertical: u8 => "Vertical confidence.",
            0x18 dop: Dilution => "Precision dilution factors.",
            0x19 used: Sequence<'a, u16> => "Satellites used.",
        }
    }
}

fields! {
    /// Proximity notification.
    #[derive(Debug)]
    Proximity {
        required {
            0x01 kind: u32 => "Proximity type.",
            0x02 id: u32 => "Region.",
        }
        optional { 0x10 context: u32 => "Context ID." }
    }
}
