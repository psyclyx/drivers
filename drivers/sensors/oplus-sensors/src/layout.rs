//! SMEM sensor_info, sensor_vector and sensor_algorithm C ABI from
//! oplus_sensor_devinfo.h. Arrays are serialized as little-endian i32s.
mod fields;
use crate::{
    Result,
    error::{CATEGORY, MEMORY, REGISTER, SLOT},
};
pub use fields::{
    ColorFeature, ColorParameter, LightFeature, ProximityFeature, ProximityParameter,
};
use hw::DmaBuffer;

/// Global SMEM item for sensor_info.
pub const ITEM: u16 = 130;
/// Physical sensor categories.
pub const SENSORS: usize = 11;
/// Hardware sources per category.
pub const SOURCES: usize = 2;
/// Algorithm categories.
pub const ALGORITHMS: usize = 7;
/// Register words per physical source.
pub const REGISTERS: usize = 10;
/// Parameter words per physical source.
pub const PARAMETERS: usize = 25;
/// Feature words per physical source.
pub const FEATURES: usize = 10;
/// Virtual sensor parameter words.
pub const ALGO_PARAMETERS: usize = 15;
/// Virtual sensor feature words.
pub const ALGO_FEATURES: usize = 5;
/// One source.
pub const HARDWARE_BYTES: usize = 4 + 4 * (REGISTERS + PARAMETERS + FEATURES);
/// One sensor_vector.
pub const VECTOR_BYTES: usize = 4 + SOURCES * HARDWARE_BYTES;
/// One virtual sensor.
pub const ALGORITHM_BYTES: usize = 4 + 4 * (ALGO_PARAMETERS + ALGO_FEATURES);
/// Offset of virtual sensors.
pub const ALGORITHM_BASE: usize = 4 + SENSORS * VECTOR_BYTES;
/// Complete descriptor table.
pub const BYTES: usize = ALGORITHM_BASE + ALGORITHMS * ALGORITHM_BYTES;
/// Resolve the corresponding hardware field through firmware registry.
pub const REGISTRY: u8 = 0xff;

/// Physical category in the sensor vector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Sensor {
    /// Accelerometer.
    Accelerometer = 0,
    /// Gyroscope.
    Gyroscope = 1,
    /// Magnetic field.
    Magnetic = 2,
    /// Ambient light.
    Light = 3,
    /// Proximity.
    Proximity = 4,
    /// SAR.
    Sar = 5,
    /// Color temperature.
    Color = 6,
    /// Rear color temperature.
    RearColor = 7,
    /// Barometer.
    Pressure = 8,
    /// Additional SAR.
    SecondSar = 9,
    /// Rear ambient light.
    RearLight = 10,
    /// Light sensor of a tablet. Not on SM4350.
    PadLight = 11,
    /// Flicker. Not on SM4350.
    Flicker = 12,
}

/// Alternative hardware source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// First source.
    First = 0,
    /// Second source.
    Second = 1,
    /// Third source. Not on SM4350.
    Third = 2,
}

/// Virtual sensor slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Algorithm {
    /// Pickup detection.
    Pickup = 0,
    /// Ambient display brightness.
    AmbientDisplay = 1,
    /// Touch gesture.
    Gesture = 2,
    /// Fingerprint display.
    Fingerprint = 3,
    /// Free fall.
    FreeFall = 4,
    /// Camera protection.
    Camera = 5,
    /// Magnetic fusion.
    Fusion = 6,
    /// Measurement. Not on SM4350.
    Measurement = 7,
    /// GPIO expander. Not on SM4350.
    ExpandGpio = 8,
    /// Data log. Not on SM4350.
    DataLog = 9,
}

impl Sensor {
    /// Offset of the physical vector including the category number.
    pub const fn offset(self) -> usize {
        4 + self as usize * VECTOR_BYTES
    }
    /// Offset of one hardware entry.
    pub const fn source(self, source: Source) -> usize {
        self.offset() + 4 + source as usize * HARDWARE_BYTES
    }
}
impl Algorithm {
    /// Offset of the algorithm entry including the category number.
    pub const fn offset(self) -> usize {
        ALGORITHM_BASE + self as usize * ALGORITHM_BYTES
    }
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
    /// Resolve physical location through the registry, leaving optional
    /// register, tuning and feature words clear.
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
    /// Encode proximity register pairs with their leading word count.
    /// linux: parse_proximity_sensor_dts.
    pub fn proximity_registers(&mut self, pairs: &[(i32, i32)]) -> Result<()> {
        if pairs.len() > (REGISTERS - 1) / 2 {
            return Err(REGISTER);
        }
        self.registers.fill(0);
        self.registers[0] = i32::try_from(pairs.len() * 2).map_err(|_| REGISTER)?;
        for (words, &(addr, val)) in self.registers[1..]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(pairs)
        {
            *words = [addr, val];
        }
        Ok(())
    }
    /// SAR register pairs occupy the parameter array. The DC limits use
    /// separate low and high halves of the register array.
    pub fn sar_registers(&mut self, pairs: &[(i32, i32)]) -> Result<()> {
        if pairs.len() > PARAMETERS / 2 {
            return Err(REGISTER);
        }
        self.parameters.fill(0);
        for (words, &(addr, val)) in self.parameters.as_chunks_mut::<2>().0.iter_mut().zip(pairs) {
            *words = [addr, val];
        }
        Ok(())
    }
    /// Program up to five pairs of SAR offset limits.
    pub fn sar_offsets(&mut self, limits: &[(i32, i32)]) -> Result<()> {
        const BANK: usize = REGISTERS / 2;
        if limits.len() > BANK {
            return Err(REGISTER);
        }
        self.registers.fill(0);
        for (index, &(lo, hi)) in limits.iter().enumerate() {
            self.registers[index] = lo;
            self.registers[index + BANK] = hi;
        }
        Ok(())
    }
    fn write(&self, dst: &mut (impl DmaBuffer + ?Sized), at: usize) {
        dst.write_bytes(at, &[self.name, self.bus, self.direction, self.irq]);
        let off = words(dst, at + 4, &self.registers);
        let off = words(dst, off, &self.parameters);
        words(dst, off, &self.features);
    }
}
pub(crate) fn words(dst: &mut (impl DmaBuffer + ?Sized), mut at: usize, values: &[i32]) -> usize {
    for n in values {
        dst.write_u32_le(at, n.cast_unsigned());
        at += 4;
    }
    at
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

/// An occupied virtual slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Virtual {
    /// Category.
    pub algorithm: Algorithm,
    /// Algorithm parameters.
    pub parameters: [i32; ALGO_PARAMETERS],
    /// Feature selectors.
    pub features: [i32; ALGO_FEATURES],
}

impl Virtual {
    pub(crate) fn write(&self, dst: &mut (impl DmaBuffer + ?Sized), at: usize) {
        dst.write_u32_le(at, self.algorithm as u32);
        let off = words(dst, at + 4, &self.parameters);
        words(dst, off, &self.features);
    }
    /// Clear optional words.
    pub const fn new(algorithm: Algorithm) -> Self {
        Self {
            algorithm,
            parameters: [0; ALGO_PARAMETERS],
            features: [0; ALGO_FEATURES],
        }
    }
    /// Pickup detection's proximity input.
    pub const fn pickup(required: bool, kind: i32) -> Self {
        let mut value = Self::new(Algorithm::Pickup);
        value.features[0] = required as i32;
        value.parameters[0] = kind;
        value
    }
    /// Ambient display lux thresholds and light sensor type.
    pub const fn ambient(low: i32, high: i32, light: i32) -> Self {
        let mut value = Self::new(Algorithm::AmbientDisplay);
        value.parameters[0] = low;
        value.parameters[1] = high;
        value.parameters[2] = light;
        value
    }
    /// Fingerprint display proximity type.
    pub const fn fingerprint(proximity: i32) -> Self {
        let mut value = Self::new(Algorithm::Fingerprint);
        value.parameters[0] = proximity;
        value
    }
    /// Magnetic fusion type.
    pub const fn fusion(kind: i32) -> Self {
        let mut value = Self::new(Algorithm::Fusion);
        value.features[0] = kind;
        value
    }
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
    /// Reject duplicate slots, including conflicting hardware definitions.
    pub fn validate(self) -> Result<()> {
        let mut hardware = 0u32;
        for d in self.devices {
            if d.sensor as usize >= SENSORS || d.source as usize >= SOURCES {
                return Err(CATEGORY);
            }
            let bit = 1u32 << (d.sensor as usize * SOURCES + d.source as usize);
            if hardware & bit != 0 {
                return Err(SLOT);
            }
            hardware |= bit;
        }
        distinct(self.algorithms, ALGORITHMS)
    }
    pub(crate) fn write(self, dst: &mut (impl DmaBuffer + ?Sized)) -> Result<()> {
        self.validate()?;
        if dst.len() < BYTES {
            return Err(MEMORY);
        }
        // oplus_devinfo_probe zeros the entire table, including magic_num.
        dst.zero(0, BYTES);
        for d in self.devices {
            dst.write_u32_le(d.sensor.offset(), d.sensor as u32);
            d.hardware.write(dst, d.sensor.source(d.source));
        }
        for a in self.algorithms {
            a.write(dst, a.algorithm.offset());
        }
        Ok(())
    }
}
/// Each virtual sensor at most once, and only those the table has.
pub(crate) fn distinct(list: &[Virtual], limit: usize) -> Result<()> {
    let mut seen = 0u32;
    for a in list {
        let bit = 1u32 << (a.algorithm as usize);
        if a.algorithm as usize >= limit {
            return Err(CATEGORY);
        }
        if seen & bit != 0 {
            return Err(SLOT);
        }
        seen |= bit;
    }
    Ok(())
}
