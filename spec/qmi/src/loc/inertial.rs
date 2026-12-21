//! Sensor timing and samples delivered to the position engine.
//! Fractional fields use raw binary32 bits.
use crate::{
    packed::Sequence,
    radio::{fields, structure},
};

structure! {
    /// Sample rate.
    #[derive(Debug)]
    Rate {
        samples: u16 => "Samples per batch.",
        batches: u16 => "Batches per second.",
    }
}

structure! {
    /// Sensor delivery request.
    #[derive(Debug)]
    Source {
        enabled: u8 => "Enable injection.",
        rate: Rate => "Requested rate.",
    }
}

fields! {
    /// Sensor streaming requirements.
    #[derive(Debug, Default)]
    Streams {
        required {}
        optional {
            0x10 acceleration: Source => "Accelerometer.",
            0x11 rotation: Source => "Gyroscope.",
            0x12 acceleration_temp: Source => "Accelerometer temperature.",
            0x13 rotation_temp: Source => "Gyroscope temperature.",
            0x14 field: Source => "Calibrated magnetometer.",
            0x15 raw_field: Source => "Uncalibrated magnetometer.",
        }
    }
}

fields! {
    /// Timestamp exchange.
    #[derive(Debug)]
    Sync {
        required {
            0x01 counter: u32 => "Reference count.",
            0x02 received: u32 => "Sensor processor receive time.",
            0x03 sent: u32 => "Sensor processor send time.",
        }
        optional {}
    }
}

fields! {
    /// Stationary position indicator.
    #[derive(Debug)]
    Stationary {
        required { 0x01 stationary: bool => "Stationary." }
        optional { 0x10 confidence: u8 => "Confidence." }
    }
}

structure! {
    /// Three-axis sample.
    #[derive(Default)]
    Sample {
        offset: u16 => "Time offset.",
        x: u32 => "X.",
        y: u32 => "Y.",
        z: u32 => "Z.",
    }
}

structure! {
    /// One sensor burst.
    Vector<'a> {
        first: u32 => "Time of first sample.",
        flags: u8 => "Calibration, time and direction flags.",
        samples: Sequence<'a, Sample> => "Sample list.",
    }
}

structure! {
    /// Temperature sample.
    #[derive(Default)]
    Reading {
        offset: u16 => "Time offset.",
        value: u32 => "Sensor temperature.",
    }
}

structure! {
    /// Temperature burst.
    Temperatures<'a> {
        source: u32 => "Clock source.",
        first: u32 => "Time of first sample.",
        samples: Sequence<'a, Reading> => "Temperature samples.",
    }
}

fields! {
    /// Sensor data injection.
    #[derive(Default)]
    Sensors<'a> {
        required {}
        optional {
            0x10 token: u32 => "Caller identifier.",
            0x11 acceleration: Vector<'a> => "Accelerometer.",
            0x12 rotation: Vector<'a> => "Gyroscope.",
            0x13 acceleration_source: u32 => "Accelerometer clock.",
            0x14 rotation_source: u32 => "Gyroscope clock.",
            0x15 acceleration_temp: Temperatures<'a> => "Accelerometer temperature.",
            0x16 rotation_temp: Temperatures<'a> => "Gyroscope temperature.",
            0x17 field: Vector<'a> => "Magnetometer.",
            0x18 field_source: u32 => "Magnetometer clock.",
        }
    }
}

fields! {
    /// Accepted samples.
    #[derive(Debug)]
    Accepted {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 token: u32 => "Caller identifier.",
            0x11 acceleration: u8 => "Accelerometer count.",
            0x12 rotation: u8 => "Gyroscope count.",
            0x13 acceleration_temp: u8 => "Accelerometer temperature count.",
            0x14 rotation_temp: u8 => "Gyroscope temperature count.",
            0x15 field: u8 => "Magnetometer count.",
        }
    }
}

fields! {
    /// Sensor stream configuration.
    #[derive(Debug, Default)]
    Options {
        required {}
        optional {
            0x10 usage: u32 => "Sensor usage.",
            0x11 provider: u32 => "Sensor provider.",
        }
    }
}

fields! {
    /// Active sensor streams.
    #[derive(Debug)]
    Settings {
        required { 0x01 status: u32 => "Completion code." }
        optional {
            0x10 usage: u32 => "Sensor usage.",
            0x11 provider: u32 => "Sensor provider.",
        }
    }
}

structure! {
    /// Movement classification.
    #[derive(Default)]
    Motion {
        state: u32 => "Motion state.",
        mode: u32 => "Motion mode.",
        probability: u32 => "Probability of state.",
        age: u16 => "Age in milliseconds.",
        timeout: u16 => "Validity in milliseconds.",
    }
}

fields! {
    /// Motion injection.
    #[derive(Default)]
    Movement {
        required { 0x01 motion: Motion => "Motion data." }
        optional {}
    }
}

fields! {
    /// Step request.
    #[derive(Debug)]
    Pedometer {
        required { 0x01 enabled: bool => "Report steps." }
        optional {
            0x10 clear: bool => "Reset count.",
            0x11 threshold: u32 => "Count threshold.",
        }
    }
}

fields! {
    /// Pedometer data.
    #[derive(Default)]
    Steps {
        required {
            0x01 source: u32 => "Clock source.",
            0x02 timestamp: u32 => "Timestamp.",
            0x03 interval: u32 => "Interval in milliseconds.",
            0x04 count: u32 => "Steps.",
        }
        optional {
            0x10 confidence: u8 => "Confidence.",
            0x11 error: u32 => "Step uncertainty.",
            0x12 rate: u32 => "Steps per second.",
        }
    }
}
