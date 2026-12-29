//! Sensor feedback SMEM records. linux: sensor_feedback.h,
//! parse_shr_info and procce_special_event_id.
use crate::{Error, Fault, Result};
use hw::ByteSource;
/// Global SMEM feedback item.
pub const ITEM: u16 = 128;
/// Maximum published events.
pub const CAPACITY: usize = 109;
/// One sns_fb_event, including two bytes of alignment after the ID.
pub const EVENT_BYTES: usize = 20;
/// Complete fb_event_smem image.
pub const BYTES: usize = CAPACITY * EVENT_BYTES;
/// Checked number of published bytes.
pub const fn span(count: usize) -> Result<usize> {
    if count > CAPACITY {
        Err(Error::Device(Fault::Count(count)))
    } else {
        Ok(count * EVENT_BYTES)
    }
}
/// Feedback record of either chip.
pub trait Record: Copy {
    /// Bytes in the item, with padding.
    const BYTES: usize;
    /// Read an entry from an already synchronized feedback image.
    fn read<B: ByteSource + ?Sized>(src: &B, index: usize) -> Option<Self>;
}
impl Record for Event {
    const BYTES: usize = EVENT_BYTES;
    #[inline]
    fn read<B: ByteSource + ?Sized>(src: &B, index: usize) -> Option<Self> {
        Self::parse(src, index)
    }
}
/// One feedback observation with signed detail fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    /// Event ID.
    pub id: u16,
    /// Recorded event count.
    pub count: u32,
    /// Sensor- or subsystem-specific words.
    pub details: [i32; 3],
}

/// Reporting sensor category.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Device {
    /// Proximity.
    Proximity,
    /// Ambient light.
    Light,
    /// Accelerometer.
    Accelerometer,
    /// Gyroscope.
    Gyroscope,
    /// Magnetic field.
    Magnetic,
    /// SAR.
    Sar,
    /// Wise light.
    WiseLight,
}

/// Device-level condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// Initialization failed.
    Initialization,
    /// I²C error.
    Bus,
    /// Allocation failed.
    Memory,
    /// Electrostatic discharge reset.
    Reset,
    /// Missing interrupt.
    Interrupt,
    /// Initial report delay.
    Delay,
    /// Raw reading dropped to zero.
    Zero,
    /// Calibration record.
    Calibration,
}

/// Double-tap outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gesture {
    /// Reported.
    Reported,
    /// Suppressed by proximity.
    Near,
    /// Suppressed by attitude.
    Attitude,
    /// Suppressed by vertical acceleration.
    FreeFall,
    /// Suppressed by slope.
    Slope,
}

/// Host-side condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Host {
    /// No sensor found.
    Missing,
    /// QMI failure.
    Qmi,
    /// Timestamp error.
    Timestamp,
}

/// Processor identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Processor {
    /// Sensor processor.
    Sensor,
    /// Host processor.
    Apps,
    /// Audio DSP.
    Audio,
    /// Modem DSP.
    Modem,
    /// Compute DSP.
    Compute,
    /// Unassigned code.
    Other(u8),
}

/// Event delivery preference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    /// Wake the recipient.
    Wake,
    /// Deliver without waking.
    Defer,
    /// Unassigned code.
    Other(u8),
}

/// One packed subscription in a power report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Client {
    /// Receiving subsystem.
    pub processor: Processor,
    /// Wake policy.
    pub delivery: Delivery,
}

impl Client {
    pub(crate) const fn unpack(processors: u32, delivery: u32, shift: usize) -> Self {
        let processor = match ((processors >> shift) & 7) as u8 {
            0 => Processor::Sensor,
            1 => Processor::Apps,
            2 => Processor::Audio,
            3 => Processor::Modem,
            4 => Processor::Compute,
            other => Processor::Other(other),
        };
        let delivery = match ((delivery >> shift) & 7) as u8 {
            0 => Delivery::Wake,
            1 => Delivery::Defer,
            other => Delivery::Other(other),
        };
        Self {
            processor,
            delivery,
        }
    }
}
hw::flags! {
    /// Sensor power state bitmap.
    pub struct Active(u32) {
        /// Proximity.
        PROXIMITY = 0, "proximity";
        /// Wise light.
        WISE_LIGHT = 1, "wise_light";
        /// Ambient light.
        LIGHT = 2, "ambient_light";
        /// Accelerometer.
        ACCELEROMETER = 3, "accel";
        /// Gyroscope.
        GYROSCOPE = 4, "gyro";
        /// Magnetic field.
        MAGNETIC = 5, "mag";
    }
}

/// Sensor availability bitmaps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct List {
    /// Virtual sensors.
    pub virtuals: u32,
    /// Physical sensors.
    pub physical: u32,
}

/// Eight packed clients for a sensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Reporting sensor.
    pub device: Device,
    /// Processor triple bits.
    pub processors: u32,
    /// Delivery triple bits.
    pub delivery: u32,
    /// Sensor wake rate.
    pub wake_rate: i32,
}

impl Power {
    /// Extract one of the eight client slots. Unknown selectors are kept
    /// as raw fields and never used to index a table.
    pub const fn client(self, index: usize) -> Option<Client> {
        if index >= 8 {
            return None;
        }
        let shift = index * 3;
        Some(Client::unpack(self.processors, self.delivery, shift))
    }
}
/// Event meaning. The raw record always remains available.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    /// Physical sensor diagnostic.
    Device(Device, Reason),
    /// Powered sensors.
    Active(Active),
    /// Packed wake configuration.
    Power(Power),
    /// Normal and island mode wake rates.
    Rates(i32, i32),
    /// Audio DSP sleep ratio record.
    SleepRatio,
    /// Tap result.
    Gesture(Gesture),
    /// Supported sensor bitmaps.
    Available(List),
    /// Host service event.
    Host(Host),
    /// Unrecognized identifier.
    Other(u16),
}

/// The device of a hundred of IDs.
pub(crate) const fn origin(id: u16) -> Device {
    match id / 100 {
        0 => Device::Proximity,
        1 => Device::Light,
        2 => Device::Accelerometer,
        3 => Device::Gyroscope,
        4 => Device::Magnetic,
        _ => Device::Sar,
    }
}
/// The first eight conditions of each device.
pub(crate) const fn condition(id: u16) -> (Device, Reason) {
    let index = if id < 100 { id - 1 } else { id % 100 };
    let reason = match index {
        0 => Reason::Initialization,
        1 => Reason::Bus,
        2 => Reason::Memory,
        3 => Reason::Reset,
        4 => Reason::Interrupt,
        5 => Reason::Delay,
        6 => Reason::Zero,
        _ => Reason::Calibration,
    };
    (origin(id), reason)
}
pub(crate) const fn gesture(index: u16) -> Gesture {
    match index {
        0 => Gesture::Reported,
        1 => Gesture::Near,
        2 => Gesture::Attitude,
        3 => Gesture::FreeFall,
        _ => Gesture::Slope,
    }
}
pub(crate) const fn host(id: u16) -> Host {
    match id {
        10000 => Host::Missing,
        10001 => Host::Qmi,
        _ => Host::Timestamp,
    }
}
impl Event {
    /// Read an entry from an already synchronized feedback image.
    #[inline]
    pub fn parse<B: ByteSource + ?Sized>(src: &B, index: usize) -> Option<Self> {
        if index >= CAPACITY {
            return None;
        }
        let off = index * EVENT_BYTES;
        if src.len() < off + EVENT_BYTES {
            return None;
        }
        Some(Self {
            id: src.u16_at(off),
            count: src.u32_at(off + 4),
            details: [
                src.u32_at(off + 8).cast_signed(),
                src.u32_at(off + 12).cast_signed(),
                src.u32_at(off + 16).cast_signed(),
            ],
        })
    }
    /// Interpret the reporting group and any packed auxiliary fields.
    pub const fn report(self) -> Report {
        let [a, b, c] = self.details;
        match self.id {
            1..=8 | 100..=107 | 200..=207 | 300..=307 | 400..=407 | 500..=507 => {
                let (dev, reason) = condition(self.id);
                Report::Device(dev, reason)
            }
            600 => Report::Active(Active(b.cast_unsigned())),
            601..=606 => {
                let device = match self.id {
                    601 => Device::Accelerometer,
                    602 => Device::Gyroscope,
                    603 => Device::Magnetic,
                    604 => Device::Proximity,
                    605 => Device::Light,
                    _ => Device::WiseLight,
                };
                Report::Power(Power {
                    device,
                    processors: a.cast_unsigned(),
                    delivery: b.cast_unsigned(),
                    wake_rate: c,
                })
            }
            607 => Report::Rates(a, b),
            608 => Report::SleepRatio,
            701..=705 => Report::Gesture(gesture(self.id - 701)),
            1000 => Report::Available(List {
                virtuals: a.cast_unsigned(),
                physical: b.cast_unsigned(),
            }),
            10000..=10002 => Report::Host(host(self.id)),
            other => Report::Other(other),
        }
    }
}
