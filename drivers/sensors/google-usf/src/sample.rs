//! Packed compact sensor reports. Large reports begin at an odd offset.
use crate::{Binary32, Error, Fault, Result, Unsupported};
use hw::ByteSource;

/// Stable USF type numbers. Preserve unknown types when enumerating.
pub mod kind {
    /// Acceleration.
    pub const ACCELEROMETER: u32 = 1;
    /// Angular velocity.
    pub const GYROSCOPE: u32 = 2;
    /// Proximity.
    pub const PROXIMITY: u32 = 3;
    /// Barometer.
    pub const PRESSURE: u32 = 4;
    /// Barometer temperature.
    pub const PRESSURE_TEMPERATURE: u32 = 5;
    /// Magnetic field.
    pub const MAGNETOMETER: u32 = 6;
    /// Magnetometer temperature.
    pub const MAGNETOMETER_TEMPERATURE: u32 = 7;
    /// IMU temperature.
    pub const IMU_TEMPERATURE: u32 = 8;
    /// Ambient light.
    pub const LIGHT: u32 = 9;
    /// Light spectrum.
    pub const SPECTRAL: u32 = 12;
    /// Light flicker.
    pub const FLICKER: u32 = 13;
    /// Binned brightness.
    pub const BINNED_BRIGHTNESS: u32 = 14;
    /// Device orientation.
    pub const DEVICE_ORIENTATION: u32 = 16;
    /// Pickup gesture.
    pub const PICKUP: u32 = 17;
    /// Game rotation vector.
    pub const GAME_ROTATION: u32 = 20;
    /// Geomagnetic rotation vector.
    pub const GEOMAGNETIC_ROTATION: u32 = 21;
    /// Gravity.
    pub const GRAVITY: u32 = 22;
    /// Linear acceleration.
    pub const LINEAR_ACCELERATION: u32 = 23;
    /// Orientation.
    pub const ORIENTATION: u32 = 24;
    /// Rotation vector.
    pub const ROTATION: u32 = 27;
    /// Significant motion.
    pub const SIGNIFICANT_MOTION: u32 = 28;
    /// Steps.
    pub const STEP_DETECTOR: u32 = 29;
    /// Cumulative steps.
    pub const STEP_COUNTER: u32 = 30;
    /// Tilt detection.
    pub const TILT: u32 = 31;
    /// Motion detection.
    pub const MOTION: u32 = 32;
    /// Stationary detection.
    pub const STATIONARY: u32 = 33;
    /// Hall effect.
    pub const HALL: u32 = 45;
    /// Hinge angle.
    pub const HINGE: u32 = 53;
}
/// Accuracy nibble from one row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Accuracy {
    /// Firmware default.
    Default,
    /// Unreliable.
    Unreliable,
    /// Low.
    Low,
    /// Medium.
    Medium,
    /// High.
    High,
    /// Vendor value.
    Other(u8),
}

impl Accuracy {
    fn from_code(code: u8) -> Self {
        match code {
            0 => Self::Default,
            1 => Self::Unreliable,
            2 => Self::Low,
            3 => Self::Medium,
            4 => Self::High,
            x => Self::Other(x),
        }
    }
}
/// One validated compact sample row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample<'a> {
    /// Nanoseconds in the configured clock domain.
    pub timestamp: u64,
    /// Firmware accuracy code.
    pub accuracy: Accuracy,
    data: &'a [u8],
}
impl<'a> Sample<'a> {
    /// Components in firmware order, including requested bias terms.
    pub fn values(self) -> impl ExactSizeIterator<Item = Binary32> + 'a {
        self.data
            .as_chunks::<4>()
            .0
            .iter()
            .map(|word| Binary32::from_bits(u32::from_le_bytes(*word)))
    }
    /// Selected component without decoding the preceding values.
    pub fn value(self, index: usize) -> Option<Binary32> {
        self.values().nth(index)
    }
}
/// Borrowed type 9 message, with checked row and column extents.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Compact<'a> {
    /// Low 32 bits of the client token.
    pub client: u32,
    /// Hub-assigned reporter identifier.
    pub id: u32,
    /// USF sensor type.
    pub kind: u16,
    stride: usize,
    data: &'a [u8],
}
impl<'a> Compact<'a> {
    /// Decode format 1 or 2. Neither header nor rows need natural alignment.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        const BAD: Error = Error::Device(Fault::Compact);
        if bytes.len() < 16 {
            return Err(BAD);
        }
        let id = bytes.u32_at(8);
        if id == 0 {
            return Err(BAD);
        }
        let word = bytes.u32_at(12);
        let (header, upper) = match bytes.u32_at(0) {
            1 => (16, 0),
            2 => (17, u32::from(*bytes.get(16).ok_or(BAD)? & 15) << 6),
            v => return Err(Error::Unsupported(Unsupported::Format(v))),
        };
        let width = (word >> 26) | upper;
        let stride = 8 + 4 * width as usize;
        let count = ((word >> 16) & 1023) as usize;
        // Both dimensions are ten bits. Even the largest packet fits u32.
        let data = &bytes[header..];
        if data.len() != count * stride {
            return Err(BAD);
        }
        Ok(Self {
            client: bytes.u32_at(4),
            id,
            kind: word as u16,
            stride,
            data,
        })
    }
    /// Number of rows.
    pub const fn len(self) -> usize {
        self.data.len() / self.stride
    }
    /// Whether the report contains zero rows.
    pub const fn is_empty(self) -> bool {
        self.data.is_empty()
    }
    /// Number of binary32 components per row.
    pub const fn width(self) -> usize {
        (self.stride - 8) / 4
    }
    /// Walk the sample records in wire order.
    pub fn samples(self) -> impl DoubleEndedIterator<Item = Sample<'a>> + ExactSizeIterator + 'a {
        self.data.chunks_exact(self.stride).map(|row| {
            let stamp = row.u64_at(0);
            Sample {
                timestamp: stamp & ((1 << 60) - 1),
                accuracy: Accuracy::from_code((stamp >> 60) as u8),
                data: &row[8..],
            }
        })
    }
}
/// One observed correlation between boot and hub clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockPair {
    /// Host boottime in nanoseconds.
    pub host_ns: u64,
    /// Sensor core clock in nanoseconds.
    pub hub_ns: u64,
}

impl ClockPair {
    /// Convert a live AoC correlation with the USF firmware's 24.576 MHz
    /// fixed-point conversion. Use only for this frequency and coefficient.
    /// For other firmware, use [`Self::midpoint`] with a GetTime reply.
    pub fn from_aoc_24m576(stamp: aoc_command::clock::Stamp) -> Option<Self> {
        let ns = (u128::from(stamp.ticks) * 2_666_667 + 0x8000) >> 16;
        Some(Self {
            host_ns: stamp.host_ns,
            hub_ns: u64::try_from(ns).ok()?,
        })
    }
    /// Associate a hub reply with the midpoint of a host interval.
    pub fn midpoint(before: u64, hub_ns: u64, after: u64) -> Option<Self> {
        Some(Self {
            host_ns: before + after.checked_sub(before)? / 2,
            hub_ns,
        })
    }
    /// Translate a hub timestamp to host boottime, rejecting underflow
    /// and overflow. Use only for reports in the sensor-core domain.
    pub fn to_host(self, stamp: u64) -> Option<u64> {
        if stamp >= self.hub_ns {
            self.host_ns.checked_add(stamp - self.hub_ns)
        } else {
            self.host_ns.checked_sub(self.hub_ns - stamp)
        }
    }
}
