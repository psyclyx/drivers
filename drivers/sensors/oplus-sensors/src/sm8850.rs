//! The same items on SM8850 (OnePlus 15). The table has more slots and
//! words, a feedback record more details and other IDs, and a display frame
//! more kinds.
//!
//! linux: oplus/sensor/kernel/qcom/sensor/{oplus_sensor_devinfo.h,
//! oplus_sensor_feedback/sensor_feedback.h,oplus_ssc_interact} in the
//! vendor modules. The SMEM items are still [`layout::ITEM`] and
//! [`feedback::ITEM`].
pub use crate::layout::{Algorithm, Sensor, Source, Virtual};
use crate::{
    Error, Invalid, Result, Unsupported,
    error::{MEMORY, SLOT},
    feedback::{self, Client, Gesture, Host, List, Reason},
    layout::{self, ALGORITHM_BYTES, REGISTERS, REGISTRY, distinct, words},
};
use hw::{ByteSource, DmaBuffer};

/// Physical sensor categories.
pub const SENSORS: usize = 13;
/// Hardware sources per category.
pub const SOURCES: usize = 3;
/// Algorithm categories.
pub const ALGORITHMS: usize = 10;
/// Parameter words per physical source.
pub const PARAMETERS: usize = 33;
/// Feature words per physical source.
pub const FEATURES: usize = 14;
/// One source.
pub const HARDWARE_BYTES: usize = 4 + 4 * (REGISTERS + PARAMETERS + FEATURES);
/// One sensor_vector.
pub const VECTOR_BYTES: usize = 4 + SOURCES * HARDWARE_BYTES;
/// Offset of virtual sensors.
pub const ALGORITHM_BASE: usize = 4 + SENSORS * VECTOR_BYTES;
/// Complete descriptor table.
pub const BYTES: usize = ALGORITHM_BASE + ALGORITHMS * ALGORITHM_BYTES;

/// Words that SM4350 does not have. The others are in [`layout`].
pub mod word {
    /// Proximity feature: milliseconds from off to idle.
    pub const PROXIMITY_OFF_TO_IDLE: usize = 4;
    /// Proximity parameter: interrupt-driven reporting.
    pub const PROXIMITY_INTERRUPT: usize = 23;
    /// Light feature: ratio type.
    pub const LIGHT_RATIO: usize = 9;
    /// Light feature: has a remote processor.
    pub const LIGHT_REMOTE: usize = 10;
    /// Light feature: polling timer.
    pub const LIGHT_POLLING: usize = 11;
    /// Light feature: parameters differ between screens.
    pub const LIGHT_SCREENS: usize = 12;
    /// Light feature: stage of the panel.
    pub const LIGHT_PANEL_STAGE: usize = 13;
    /// Color feature: which of the two panels is built in.
    pub const COLOR_PANEL: usize = 5;
    /// Accelerometer feature: used for image stabilization.
    pub const ACCELEROMETER_OIS: usize = 0;
    /// Magnetic fusion feature: folding device.
    pub const FUSION_FOLD: usize = 1;
    /// Magnetic fusion feature: drop readings of zero.
    pub const FUSION_DROP_ZERO: usize = 2;
}

/// Offset of one hardware entry.
pub const fn offset(sensor: Sensor, source: Source) -> usize {
    4 + sensor as usize * VECTOR_BYTES + 4 + source as usize * HARDWARE_BYTES
}
/// Offset of the algorithm entry including the category number.
pub const fn algorithm(kind: Algorithm) -> usize {
    ALGORITHM_BASE + kind as usize * ALGORITHM_BYTES
}
/// Physical device description and sensor-specific tuning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hardware {
    /// Firmware device bitmap.
    pub name: u8,
    /// Firmware bus index or registry sentinel.
    pub bus: u8,
    /// Sensor orientation code or registry sentinel.
    pub direction: u8,
    /// Firmware interrupt number or registry sentinel.
    pub irq: u8,
    /// Register data or DC limits.
    pub registers: [i32; REGISTERS],
    /// Sensor-specific parameters.
    pub parameters: [i32; PARAMETERS],
    /// Feature selectors.
    pub features: [i32; FEATURES],
}
impl Hardware {
    /// Resolve physical location through the registry, with all words clear.
    pub const fn registry(name: u8) -> Self {
        Self {
            name,
            bus: REGISTRY,
            direction: REGISTRY,
            irq: REGISTRY,
            registers: [0; REGISTERS],
            parameters: [0; PARAMETERS],
            features: [0; FEATURES],
        }
    }
    fn write(&self, dst: &mut (impl DmaBuffer + ?Sized), at: usize) {
        dst.write_bytes(at, &[self.name, self.bus, self.direction, self.irq]);
        let off = words(dst, at + 4, &self.registers);
        let off = words(dst, off, &self.parameters);
        words(dst, off, &self.features);
    }
}
impl From<layout::Hardware> for Hardware {
    /// The words keep their numbers, so what the register helpers of
    /// [`layout::Hardware`] prepare can be used here.
    fn from(old: layout::Hardware) -> Self {
        let mut new = Self::registry(old.name);
        (new.bus, new.direction, new.irq) = (old.bus, old.direction, old.irq);
        new.registers = old.registers;
        new.parameters[..old.parameters.len()].copy_from_slice(&old.parameters);
        new.features[..old.features.len()].copy_from_slice(&old.features);
        new
    }
}
/// An occupied physical slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device {
    /// Category.
    pub sensor: Sensor,
    /// Source within the vector.
    pub source: Source,
    /// Source attributes.
    pub hardware: Hardware,
}
/// Sparse profile. All unspecified entries are zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Physical sources.
    pub devices: &'a [Device],
    /// Virtual sensors.
    pub algorithms: &'a [Virtual],
}
impl Profile<'_> {
    /// Reject duplicate slots.
    pub fn validate(self) -> Result<()> {
        let mut seen = 0u64;
        for d in self.devices {
            let bit = 1u64 << (d.sensor as usize * SOURCES + d.source as usize);
            if seen & bit != 0 {
                return Err(SLOT);
            }
            seen |= bit;
        }
        distinct(self.algorithms, ALGORITHMS)
    }
    pub(crate) fn write(self, dst: &mut (impl DmaBuffer + ?Sized)) -> Result<()> {
        self.validate()?;
        if dst.len() < BYTES {
            return Err(MEMORY);
        }
        dst.zero(0, BYTES);
        for d in self.devices {
            let vector = 4 + d.sensor as usize * VECTOR_BYTES;
            dst.write_u32_le(vector, d.sensor as u32);
            d.hardware.write(dst, offset(d.sensor, d.source));
        }
        for a in self.algorithms {
            a.write(dst, algorithm(a.algorithm));
        }
        Ok(())
    }
}

/// One sns_fb_event with its padding.
pub const EVENT_BYTES: usize = 32;
/// Complete fb_event_smem image.
pub const FEEDBACK_BYTES: usize = feedback::CAPACITY * EVENT_BYTES;
/// One feedback observation with signed detail fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    /// Event ID.
    pub id: u16,
    /// Recorded event count.
    pub count: u32,
    /// Device that reports, as in [`Hardware::name`].
    pub name: u32,
    /// Sensor- or subsystem-specific words.
    pub details: [i32; 5],
}
impl feedback::Record for Event {
    const BYTES: usize = EVENT_BYTES;
    fn read<B: ByteSource + ?Sized>(src: &B, index: usize) -> Option<Self> {
        if index >= feedback::CAPACITY {
            return None;
        }
        let off = index * EVENT_BYTES;
        if src.len() < off + EVENT_BYTES {
            return None;
        }
        Some(Self {
            id: src.u16_at(off),
            count: src.u32_at(off + 4),
            name: src.u32_at(off + 8),
            details: core::array::from_fn(|i| src.u32_at(off + 12 + 4 * i).cast_signed()),
        })
    }
}
/// Requests for one sensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Place in the list that `POWER_ACCEL_INFO_ID` begins and
    /// `POWER_CHOP_INFO_ID` ends.
    pub sensor: u8,
    /// Processor of each request, three bits.
    pub processors: u32,
    /// Delivery of each request, three bits.
    pub delivery: u32,
    /// Message of each request, three bits.
    pub messages: u32,
    /// Sensor wake rate.
    pub wake_rate: i32,
    /// Number of requests.
    pub count: i32,
}
impl Power {
    /// One request with its message: 0 is 513, 1 is 514, 2 any other.
    /// Processor code 5 is NCS. A word has room for ten.
    pub const fn client(self, index: usize) -> Option<(Client, u8)> {
        if index >= 10 || self.count <= 0 || index >= self.count.cast_unsigned() as usize {
            return None;
        }
        let shift = index * 3;
        let message = ((self.messages >> shift) & 7) as u8;
        let client = Client::unpack(self.processors, self.delivery, shift);
        Some((client, message))
    }
}
/// Event meaning. The raw record always remains available.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    /// Condition that every device has.
    Device(feedback::Device, Reason),
    /// Condition of its own, by the ID.
    Special(feedback::Device, u16),
    /// Sensors that are on, and those of them in island mode.
    Active {
        /// All.
        on: List,
        /// In island mode.
        island: List,
    },
    /// Wake rates and load.
    Rates {
        /// Normal wake rate.
        normal: i32,
        /// Wake rate in island mode.
        island: i32,
        /// Load in MCPS.
        load: i32,
        /// Latency.
        latency: i32,
    },
    /// Audio DSP sleep ratio record.
    SleepRatio,
    /// Audio DSP sleep statistics record.
    SleepStatistics,
    /// Exits from island mode in five minutes.
    IslandExits(i32),
    /// Requests for one sensor.
    Power(Power),
    /// Tap result.
    Gesture(Gesture),
    /// Supported sensor bitmaps.
    Available(List),
    /// Host service event.
    Host(Host),
    /// Any other identifier.
    Other(u16),
}
impl Event {
    const fn list(self, at: usize) -> List {
        List {
            virtuals: self.details[at].cast_unsigned(),
            physical: self.details[at + 1].cast_unsigned(),
        }
    }
    /// Interpret the ID and the details.
    /// linux: enum sensor_fb_event_id, procce_special_event_id
    pub const fn report(self) -> Report {
        let details = self.details;
        match self.id {
            1..=8 | 100..=107 | 200..=207 | 300..=307 | 400..=407 | 500..=507 => {
                let (device, reason) = feedback::condition(self.id);
                Report::Device(device, reason)
            }
            9..=14
            | 108
            | 111..=112
            | 208..=214
            | 251
            | 253
            | 259
            | 308..=313
            | 353
            | 358..=359
            | 408..=411 => Report::Special(feedback::origin(self.id), self.id),
            800 => Report::Active {
                on: self.list(0),
                island: self.list(2),
            },
            801 => Report::Rates {
                normal: details[0],
                island: details[1],
                load: details[2],
                latency: details[3],
            },
            802 => Report::SleepRatio,
            803 => Report::SleepStatistics,
            804 => Report::IslandExits(details[0]),
            810..=844 => Report::Power(Power {
                sensor: (self.id - 810) as u8,
                processors: details[0].cast_unsigned(),
                delivery: details[1].cast_unsigned(),
                messages: details[2].cast_unsigned(),
                wake_rate: details[3],
                count: details[4],
            }),
            901..=905 => Report::Gesture(feedback::gesture(self.id - 901)),
            1000 => Report::Available(self.list(0)),
            10000..=10002 => Report::Host(feedback::host(self.id)),
            other => Report::Other(other),
        }
    }
}

/// Bytes of a display frame. The kernel of the phone is built with
/// `CONFIG_OPLUS_SENSOR_USE_SCREENSHOT_INFO`, so each has room for one.
pub const FRAME_BYTES: usize = 32;
/// Display state with a 16-bit value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Panel {
    /// Dimming control.
    DcMode = 1,
    /// Quantized backlight level.
    Brightness = 2,
    /// The same of a second panel.
    SecondBrightness = 3,
    /// Power mode.
    Power = 4,
    /// The same of a second panel.
    SecondPower = 5,
    /// Fast pulse width modulation.
    PwmTurbo = 6,
    /// Lowest refresh rate.
    MinimumRate = 7,
    /// High brightness, for a sensor that integrates long.
    LongHighBrightness = 8,
    /// High brightness, for a sensor that integrates briefly.
    ShortHighBrightness = 9,
    /// Blank mode.
    Blank = 0x0a,
    /// The same of a second panel.
    SecondBlank = 0x0b,
    /// Pulse mode.
    Pulse = 0x11,
}
/// A picture of the screen that corrects a light reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Screenshot {
    /// Begin.
    pub start: i64,
    /// End.
    pub end: i64,
    /// Number of the picture.
    pub index: i32,
    /// Kind of information.
    pub kind: i32,
}
/// Display change for the host's SSC service.
/// linux: struct fifo_frame
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frame {
    /// Panel state.
    Panel(Panel, u16),
    /// Screenshot.
    Screenshot(Screenshot),
}
impl Frame {
    const SCREENSHOT: u8 = 0x10;
    /// C ABI with its padding clear.
    pub fn encode(self) -> [u8; FRAME_BYTES] {
        let mut b = [0; FRAME_BYTES];
        match self {
            Self::Panel(kind, value) => {
                b[0] = kind as u8;
                b[2..4].copy_from_slice(&value.to_le_bytes());
            }
            Self::Screenshot(s) => {
                b[0] = Self::SCREENSHOT;
                b[8..16].copy_from_slice(&s.start.to_le_bytes());
                b[16..24].copy_from_slice(&s.end.to_le_bytes());
                b[24..28].copy_from_slice(&s.index.to_le_bytes());
                b[28..].copy_from_slice(&s.kind.to_le_bytes());
            }
        }
        b
    }
    /// Read one complete frame. Ignore what its kind does not use.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != FRAME_BYTES {
            return Err(Error::Invalid(Invalid::Frame));
        }
        let kind = match bytes[0] {
            1 => Panel::DcMode,
            2 => Panel::Brightness,
            3 => Panel::SecondBrightness,
            4 => Panel::Power,
            5 => Panel::SecondPower,
            6 => Panel::PwmTurbo,
            7 => Panel::MinimumRate,
            8 => Panel::LongHighBrightness,
            9 => Panel::ShortHighBrightness,
            0x0a => Panel::Blank,
            0x0b => Panel::SecondBlank,
            Self::SCREENSHOT => {
                return Ok(Self::Screenshot(Screenshot {
                    start: bytes.u64_at(8).cast_signed(),
                    end: bytes.u64_at(16).cast_signed(),
                    index: bytes.u32_at(24).cast_signed(),
                    kind: bytes.u32_at(28).cast_signed(),
                }));
            }
            0x11 => Panel::Pulse,
            other => return Err(Error::Unsupported(Unsupported::Panel(other))),
        };
        Ok(Self::Panel(kind, bytes.u16_at(2)))
    }
}
/// Brightness steps from `brl_thrd` and `brl_l2h_thrd` of the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bands<'a> {
    edges: &'a [u16],
    high: u16,
}
impl<'a> Bands<'a> {
    /// One to seven rising edges. Levels above `high` are passed on as they
    /// are, unless it is zero.
    pub fn new(edges: &'a [u16], high: u16) -> Result<Self> {
        let rising = edges.windows(2).all(|w| w[0] < w[1]);
        if !(1..=7).contains(&edges.len()) || edges[0] == 0 || !rising {
            return Err(Error::Invalid(Invalid::Bands));
        }
        Ok(Self { edges, high })
    }
    /// The level to send. Send the value itself while PWM turbo or the
    /// long high brightness mode is on.
    /// linux: ssc_interactive_set_brightness
    pub fn quantize(self, value: u16) -> u16 {
        if self.high != 0 && value > self.high {
            return value;
        }
        match self.edges.iter().find(|&&edge| value <= edge) {
            Some(edge) => edge - 1,
            None => self.edges[self.edges.len() - 1].saturating_add(1),
        }
    }
}
