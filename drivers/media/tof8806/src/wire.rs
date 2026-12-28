//! Registers, records and pages of the ROM measurement application.
//! linux: camera_extension cam_tof8806/tmf8806.h, tmf8806.c and
//! include/tmf8806_regs.h.
use crate::{Error, Invalid, Result};

/// Running application.
pub const APP_ID: u8 = 0x00;
/// Request to change the application.
pub const REQ_APP: u8 = 0x02;
/// Application command, its parameters end just below.
pub const COMMAND: u8 = 0x10;
/// Command taken last.
pub const PREVIOUS: u8 = 0x11;
/// Application minor version, then its patch.
pub const VERSION_MINOR: u8 = 0x12;
/// Application state, status, page content and transaction.
pub const STATE: u8 = 0x1c;
/// What the page from 0x20 holds.
pub const CONTENT: u8 = 0x1e;
/// Page data. Calibration and algorithm state are loaded here.
pub const PAGE: u8 = 0x20;
/// Processor and power state.
pub const ENABLE: u8 = 0xe0;
/// Interrupt causes, written with ones to clear.
pub const INT_STATUS: u8 = 0xe1;
/// Causes that drive the interrupt line.
pub const INT_ENABLE: u8 = 0xe2;
/// Chip identifier, then revision.
pub const ID: u8 = 0xe3;

/// ENABLE: oscillator on.
pub const PON: u8 = 1 << 0;
/// ENABLE: processor ready.
pub const CPU_READY: u8 = 1 << 6;
/// Result interrupt.
pub const INT_RESULT: u8 = 1 << 0;
/// The measurement application.
pub const APPLICATION: u8 = 0xc0;
/// linux: tof_pdrv.h TOF8806_CHIP_ID. The field has six bits.
pub const CHIP_ID: u8 = 0x09;
/// Application state after a failed command.
pub const STATE_ERROR: u8 = 2;

/// Start measuring.
pub const CMD_MEASURE: u8 = 0x02;
/// Write the interrupt thresholds.
pub const CMD_WRITE_CONFIG: u8 = 0x08;
/// Read the interrupt thresholds.
pub const CMD_READ_CONFIG: u8 = 0x09;
/// Measure the crosstalk of the module.
pub const CMD_CALIBRATE: u8 = 0x0a;
/// Read the serial number.
pub const CMD_SERIAL: u8 = 0x47;
/// Stop measuring.
pub const CMD_STOP: u8 = 0xff;
/// CONTENT of a result page.
pub const CONTENT_RESULT: u8 = 0x55;

/// Bytes of a result page, read from STATE.
pub const FRAME_BYTES: usize = 0x3e - 0x1c;
/// Bytes of the calibration record.
pub const CALIBRATION_BYTES: usize = 14;
/// Bytes of the algorithm state record.
pub const STATE_BYTES: usize = 11;
/// Bytes of a measurement command.
pub const MEASURE_BYTES: usize = 11;
/// First parameter byte of a measurement command.
pub const MEASURE: u8 = COMMAND + 1 - 11;

const fn le16(lo: u8, hi: u8) -> u16 {
    u16::from_le_bytes([lo, hi])
}

/// Which receiver cells to use.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Spads {
    /// All of them.
    All = 0,
    /// The best 40.
    #[default]
    Best40 = 1,
    /// The best 20.
    Best20 = 2,
    /// Attenuated cells.
    Attenuated = 3,
}

/// Algorithm switches.
/// linux: tmf8806_regs.h _tmf8806MeasureCmdAlgoSettings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools, reason = "independent hardware bits")]
pub struct Algorithm {
    /// Run the distance algorithm as well as the proximity one.
    pub distance: bool,
    /// Halve the laser clock to 18.8 MHz.
    pub half_clock: bool,
    /// Range to 4 m. Only takes effect at the halved clock.
    pub far: bool,
    /// Stay ready between measurements instead of going to standby.
    pub keep_ready: bool,
}

/// One measurement configuration.
/// linux: tmf8806_regs.h _tmf8806MeasureCmdConfig.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Measure {
    /// Algorithm switches.
    pub algorithm: Algorithm,
    /// Receiver cells.
    pub spads: Spads,
    /// Receiver dead time, 0 (longest) to 7 (shortest).
    pub dead_time: u8,
    /// Signal to noise threshold, 0 to 63. Zero uses the default of 6.
    pub threshold: u8,
    /// Laser clock jitter, 0 to 3.
    pub clock_jitter: u8,
    /// Raw spread spectrum byte of the receiver charge pump.
    pub spad_pump: u8,
    /// Raw spread spectrum byte of the laser charge pump.
    pub laser_pump: u8,
    /// Raw functions of GPIO1 (high nibble) and GPIO0 (low nibble).
    pub gpio: u8,
    /// Delay of the GPIO synchronization in units of 100 µs.
    pub sync_delay: u8,
    /// Period in ms, 5 to 201, or 0 for a single measurement.
    pub period_ms: u8,
    /// Integration in units of 1000 iterations. 0xffff uses the default.
    pub kilo_iterations: u16,
}
impl Measure {
    /// linux: tmf8806.c defaultConfig.
    pub const LINUX: Self = Self {
        algorithm: Algorithm {
            distance: true,
            half_clock: true,
            far: true,
            keep_ready: false,
        },
        spads: Spads::Best40,
        dead_time: 0,
        threshold: 6,
        clock_jitter: 0,
        spad_pump: 0,
        laser_pump: 0,
        gpio: 0,
        sync_delay: 0,
        period_ms: 66,
        kilo_iterations: 900,
    };

    /// Reject values that do not fit their fields.
    pub const fn check(&self) -> core::result::Result<(), Invalid> {
        if !matches!(self.period_ms, 0 | 5..=201) {
            return Err(Invalid::Period(self.period_ms));
        }
        if self.dead_time > 7
            || self.threshold > 0x3f
            || self.clock_jitter > 3
            || self.spad_pump & 0xc0 != 0
            || self.laser_pump & 0x80 != 0
        {
            return Err(Invalid::Field);
        }
        Ok(())
    }

    /// The command as sent to [`MEASURE`]. `loaded` says that both
    /// records were written to the page before.
    /// linux: tmf8806SerializeConfiguration().
    #[must_use]
    pub fn encode(&self, command: u8, kilo_iterations: u16, loaded: bool) -> [u8; MEASURE_BYTES] {
        let a = &self.algorithm;
        let [lo, hi] = kilo_iterations.to_le_bytes();
        [
            self.spad_pump,
            self.laser_pump,
            (if loaded { 3 } else { 0 }) | (self.dead_time << 3) | ((self.spads as u8) << 6),
            (u8::from(a.distance) << 1)
                | (u8::from(a.half_clock) << 2)
                | (u8::from(a.far) << 3)
                | (u8::from(a.keep_ready) << 7),
            self.gpio,
            self.sync_delay,
            self.threshold | (self.clock_jitter << 6),
            self.period_ms,
            lo,
            hi,
            command,
        ]
    }
}

/// Crosstalk calibration of one module, as the chip reports and loads
/// it. Keep it with the module. linux: _tmf8806FactoryCalibData.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Calibration([u8; CALIBRATION_BYTES]);
impl Calibration {
    /// No crosstalk. linux: tmf8806.c defaultFactoryCalib.
    pub const NONE: Self = Self([2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    /// Accept a stored record. The application discards any other
    /// identifier silently.
    pub const fn from_bytes(raw: [u8; CALIBRATION_BYTES]) -> core::result::Result<Self, Invalid> {
        if raw[0] & 0x0f != 2 {
            return Err(Invalid::Record(raw[0] & 0x0f));
        }
        Ok(Self(raw))
    }
    /// The record to keep.
    #[must_use]
    pub const fn bytes(&self) -> &[u8; CALIBRATION_BYTES] {
        &self.0
    }
    /// Intensity of the crosstalk peak, 20 bits.
    #[must_use]
    pub const fn crosstalk(&self) -> u32 {
        u32::from_le_bytes([self.0[0], self.0[1], self.0[2], 0]) >> 4
    }
}

/// Algorithm state, carried from one measurement to the next.
/// linux: _tmf8806StateData.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateData([u8; STATE_BYTES]);
impl StateData {
    /// State before the first measurement: 60 as breakdown voltage and
    /// unset temperatures. linux: tmf8806.c defaultStateData.
    pub const FIRST: Self = Self([2, 60, 0, 0, 127, 127, 0, 0, 0, 0, 0]);
    /// Accept a stored record.
    pub const fn from_bytes(raw: [u8; STATE_BYTES]) -> core::result::Result<Self, Invalid> {
        if raw[0] & 0x0f != 2 {
            return Err(Invalid::Record(raw[0] & 0x0f));
        }
        Ok(Self(raw))
    }
    /// The record.
    #[must_use]
    pub const fn bytes(&self) -> &[u8; STATE_BYTES] {
        &self.0
    }
}

/// Distances that raise the result interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thresholds {
    /// Results in range before an interrupt. Zero reports every result.
    pub persistence: u8,
    /// Nearest distance in mm.
    pub low_mm: u16,
    /// Farthest distance in mm.
    pub high_mm: u16,
}
impl Thresholds {
    /// The write command with its parameters.
    /// linux: tmf8806SetThresholds().
    #[must_use]
    pub const fn encode(&self) -> [u8; 6] {
        let [a, b] = self.low_mm.to_le_bytes();
        let [c, d] = self.high_mm.to_le_bytes();
        [self.persistence, a, b, c, d, CMD_WRITE_CONFIG]
    }
    /// Parameters as read back.
    #[must_use]
    pub const fn decode(raw: [u8; 5]) -> Self {
        Self {
            persistence: raw[0],
            low_mm: le16(raw[1], raw[2]),
            high_mm: le16(raw[3], raw[4]),
        }
    }
}

/// One result page. linux: _tmf8806DistanceResultFrame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Counts unique results.
    pub number: u8,
    /// Reliability of the object, 0 (none) to 63.
    pub reliability: u8,
    /// Raw two-bit status.
    pub status: u8,
    /// Distance in mm. Corrected when returned by the controller.
    pub distance_mm: u16,
    /// Chip clock in units of about 0.2 µs. The lowest bit says that the
    /// value is valid.
    pub ticks: u32,
    /// Algorithm state for the next measurement.
    pub state: [u8; STATE_BYTES],
    /// Chip temperature in °C.
    pub temperature: i8,
    /// Counts of the reference cells.
    pub reference_hits: u32,
    /// Counts of the object cells.
    pub object_hits: u32,
    /// Crosstalk peak.
    pub crosstalk: u16,
}
impl Frame {
    /// Decode a page read from [`STATE`]. `Err` holds another content.
    /// linux: tmf8806ReadResult(), tmf8806DeserializeResultFrame().
    pub fn parse(raw: &[u8; FRAME_BYTES]) -> core::result::Result<Self, u8> {
        let content = raw[usize::from(CONTENT - STATE)];
        if content != CONTENT_RESULT {
            return Err(content);
        }
        let [
            _,
            _,
            _,
            _,
            number,
            quality,
            d0,
            d1,
            t0,
            t1,
            t2,
            t3,
            state @ ..,
            temperature,
            r0,
            r1,
            r2,
            r3,
            o0,
            o1,
            o2,
            o3,
            x0,
            x1,
        ] = *raw;
        Ok(Self {
            number,
            reliability: quality & 0x3f,
            status: quality >> 6,
            distance_mm: le16(d0, d1),
            ticks: u32::from_le_bytes([t0, t1, t2, t3]),
            state,
            temperature: i8::from_le_bytes([temperature]),
            reference_hits: u32::from_le_bytes([r0, r1, r2, r3]),
            object_hits: u32::from_le_bytes([o0, o1, o2, o3]),
            crosstalk: le16(x0, x1),
        })
    }
}

/// Correction of the chip's oscillator against the caller's clock.
/// The distance scales with the laser clock.
/// linux: tmf8806ClockCorrectionAddPair(), tmf8806CalcClkRatioUQ16(),
/// tmf8806CorrectDistance().
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockRatio {
    q15: u16,
    last: Option<(u32, u32)>,
}
impl Default for ClockRatio {
    fn default() -> Self {
        Self::new()
    }
}
impl ClockRatio {
    /// No correction yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            q15: 1 << 15,
            last: None,
        }
    }
    /// The ratio with 15 fractional bits, 0x4000 to 0xc000.
    #[must_use]
    pub const fn q15(&self) -> u16 {
        self.q15
    }
    /// Take a pair of host microseconds and chip ticks. Ticks without
    /// the valid bit are skipped, and so are intervals below 10 µs or
    /// implausible ratios.
    pub fn add(&mut self, host_us: u32, ticks: u32) {
        if ticks & 1 == 0 {
            return;
        }
        if let Some((h0, t0)) = self.last {
            let host = u64::from(host_us.wrapping_sub(h0));
            let chip = u64::from(ticks.wrapping_sub(t0));
            // The chip counts 4.7 ticks per host microsecond.
            if host >= 10 && chip >= 47 && host < chip {
                let den = chip * 10;
                let q15 = (host * 47 * (1 << 15) + den / 2) / den;
                if let Ok(q15 @ 0x4000..=0xc000) = u16::try_from(q15) {
                    self.q15 = q15;
                }
            }
        }
        self.last = Some((host_us, ticks));
    }
    /// Scale a raw distance, saturating.
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "limited just before")]
    pub const fn correct(&self, mm: u16) -> u16 {
        let v = (self.q15 as u32 * mm as u32 + (1 << 14)) >> 15;
        if v > 0xffff { 0xffff } else { v as u16 }
    }
}

/// The page content a command must leave.
pub(crate) fn expect(content: u8, want: u8) -> Result<()> {
    if content == want {
        Ok(())
    } else {
        Err(Error::from(crate::Fault::Content(content)))
    }
}
