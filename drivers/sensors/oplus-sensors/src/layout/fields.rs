//! Word indices in the hardware tuning arrays. Sensor-specific policies
//! and calibration values remain with the caller.
/// Proximity feature words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum ProximityFeature {
    /// Sensor type.
    Type = 0,
    /// Saturation.
    Saturation = 1,
    /// Disable detector.
    CloseDetector = 2,
    /// Factory calibration maximum.
    FactoryMaximum = 3,
}

/// Proximity parameter words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum ProximityParameter {
    /// Low step.
    LowStep = 0,
    /// High step.
    HighStep = 1,
    /// Low limit.
    LowLimit = 2,
    /// High limit.
    HighLimit = 3,
    /// Dirty low step.
    DirtyLowStep = 4,
    /// Dirty high step.
    DirtyHighStep = 5,
    /// Dirty limit.
    DirtyLimit = 6,
    /// Infrared limit.
    InfraredLimit = 7,
    /// Minimum adjustment.
    AdjustMinimum = 8,
    /// Maximum adjustment.
    AdjustMaximum = 9,
    /// Sampling count.
    Samples = 10,
    /// Maximum step.
    MaximumStep = 11,
    /// Minimum step.
    MinimumStep = 12,
    /// Step divisor.
    StepDivisor = 13,
    /// Anti-shake delta.
    AntiShake = 14,
    /// Dynamic calibration maximum.
    DynamicMaximum = 15,
    /// Raw-to-offset ratio.
    RawToOffset = 16,
    /// Maximum offset.
    MaximumOffset = 17,
    /// Minimum offset range.
    RangeMinimum = 18,
    /// Maximum offset range.
    RangeMaximum = 19,
    /// Forced calibration limit.
    ForcedLimit = 20,
    /// Calibration jitter limit.
    JitterLimit = 21,
    /// Offset margin.
    Margin = 22,
}

/// Ambient light feature words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum LightFeature {
    /// Light sensor type.
    Type = 0,
    /// Unit device.
    Unit = 1,
    /// Interrupt-driven reporting.
    Interrupt = 2,
    /// Light factor.
    Factor = 3,
    /// Initial state.
    Initialized = 4,
    /// Buffer length.
    BufferLength = 5,
    /// Normalization coefficient.
    Normalization = 6,
    /// Low brightness algorithm.
    LowBrightness = 7,
    /// Parameter matrix.
    Matrix = 8,
}

/// Color temperature feature words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum ColorFeature {
    /// Decoupled operation.
    Decoupled = 0,
    /// Published sensors.
    Publish = 1,
    /// Interrupt-driven channels.
    Interrupt = 2,
    /// Timer size.
    TimerSize = 3,
    /// Factory calibration sensor.
    CalibrationSensor = 4,
}

/// Color temperature parameter words.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum ColorParameter {
    /// Parameter matrix.
    Matrix = 0,
    /// Integration time.
    Integration = 1,
    /// Initial integration time.
    FirstIntegration = 2,
    /// Calibration integration time.
    CalibrationIntegration = 3,
    /// Initial gain.
    FirstGain = 4,
    /// Calibration gain.
    CalibrationGain = 5,
    /// Flicker detection time.
    FlickerTime = 6,
    /// Factory flicker detection time.
    CalibrationFlickerTime = 7,
    /// Initial flicker gain.
    FirstFlickerGain = 8,
    /// Factory flicker gain.
    CalibrationFlickerGain = 9,
}
