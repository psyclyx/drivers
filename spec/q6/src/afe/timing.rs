//! AFE reference timer and interface clock adjustment.
//! linux: q6afe.c afe_get_av_dev_drift and afe_set_pll_clk_drift.
use super::{AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_MODULE_CLOCK_SET, Port};
use crate::{
    Command, Direction, Encoded, Error, Get, Id, Layout, Result, Target, avcs,
    wire::{get32, get64},
};

/// Device timing statistics.
pub const DEVICE_TIMING: Id = Id::new(AFE_MODULE_AUDIO_DEV_INTERFACE, 0x0001_02ad);
/// AFE service PLL correction.
pub const CLOCK_ADJUST: Id = Id::new(AFE_MODULE_CLOCK_SET, 0x0001_02c6);

/// One device timing sample against the AV timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Source or sink role.
    pub direction: Direction,
    /// True on the first reply after this endpoint started.
    pub resync: bool,
    /// Accumulated drift in microseconds. Positive means AV timer
    /// advances faster than the device.
    pub drift: i32,
    /// Absolute AV timer value in microseconds at the last update.
    pub timestamp: u64,
}

impl Timing {
    /// Read the 24-byte parameter on one endpoint.
    pub const fn request(port: Port, layout: Layout) -> Get {
        Get {
            target: port.target(),
            layout,
            id: DEVICE_TIMING,
            max_bytes: 24,
        }
    }
    /// Check the timing version, timer type, direction and reset flag.
    pub fn parse(b: &[u8]) -> Result<Self> {
        if b.len() != 24 {
            return Err(Error::Length);
        }
        if get32(b, 0)? != 1 {
            return Err(Error::Version);
        }
        // Upper halfword selects the AV timer (zero).
        let direction = match get32(b, 4)? {
            0 => Direction::Playback,
            1 => Direction::Capture,
            _ => return Err(Error::Field),
        };
        let resync = match get32(b, 8)? {
            0 => false,
            1 => true,
            _ => return Err(Error::Field),
        };
        Ok(Self {
            direction,
            resync,
            drift: get32(b, 12)?.cast_signed(),
            timestamp: get64(b, 16)?,
        })
    }
}

/// Shared PLL control. The owner selects a source, coordinates every
/// endpoint using it and verifies the hardware correction range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adjust<'a> {
    /// Negotiated parameter layout.
    pub layout: Layout,
    /// Firmware clock name, 1 through 31 printable non-space ASCII bytes.
    pub source: &'a str,
    /// Signed parts per billion. None resets the PLL.
    pub correction: Option<i32>,
}
impl Adjust<'_> {
    /// Version gate used by the downstream AFE driver.
    pub const fn supported(build: avcs::Build, afe: u32) -> bool {
        build.major == 2 && build.minor == 9 && build.branch == 3 && afe >= 10
    }
}
impl Command for Adjust<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<Encoded> {
        if !(1..32).contains(&self.source.len())
            || !self.source.as_bytes().iter().all(u8::is_ascii_graphic)
        {
            return Err(Error::Field);
        }
        Target::Afe.one(self.layout, dst, CLOCK_ADJUST, |w| {
            w.u32(self.correction.unwrap_or(0).cast_unsigned())?;
            w.u32(u32::from(self.correction.is_none()))?;
            w.bytes(self.source.as_bytes())?;
            w.zero(32 - self.source.len())
        })
    }
}
#[cfg(kani)]
#[kani::proof]
fn timing_only_av_timer() {
    let b: [u8; 24] = kani::any();
    if let Ok(t) = Timing::parse(&b) {
        assert_eq!(get32(&b, 0).unwrap(), 1);
        assert_eq!(
            get32(&b, 4).unwrap(),
            u32::from(t.direction == Direction::Capture)
        );
        assert_eq!(get32(&b, 8).unwrap(), u32::from(t.resync));
        assert_eq!(get32(&b, 12).unwrap(), t.drift.cast_unsigned());
        assert_eq!(get64(&b, 16).unwrap(), t.timestamp);
    }
}
