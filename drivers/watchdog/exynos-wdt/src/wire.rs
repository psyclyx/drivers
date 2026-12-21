//! Watchdog prescalers, refresh window and counter snapshots.
//! linux: s3c2410wdt_set_heartbeat, s3c2410wdt_multistage_set_heartbeat.
use crate::{
    Invalid, Result,
    regs::{
        EXYNOS_WTCON_DBGACK_MASK, EXYNOS_WTCON_WINDOWED_WD, S3C2410_WTCNT_MAXCNT,
        S3C2410_WTCON_DIV128, S3C2410_WTCON_ENABLE, S3C2410_WTCON_INTEN,
        S3C2410_WTCON_PRESCALE_MASK, S3C2410_WTCON_RSTEN, WINDOW_MULTIPLIER,
    },
};
use core::time::Duration;
/// Expiration behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Reset the system.
    Reset,
    /// Interrupt without reset.
    Interrupt,
    /// Interrupt and reset.
    Both,
}

impl Mode {
    /// Control fields for the selected mode.
    pub const fn bits(self) -> u32 {
        match self {
            Self::Reset => S3C2410_WTCON_RSTEN,
            Self::Interrupt => S3C2410_WTCON_INTEN,
            Self::Both => S3C2410_WTCON_RSTEN | S3C2410_WTCON_INTEN,
        }
    }
}
/// A nonzero 16-bit reload and a prescaler of 1 to 256. Normal
/// countdown uses divide-by-128. Restart uses divide-by-16.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    value: u16,
    prescale: u8,
    divider: u8,
}
impl Counter {
    /// Short reset sequence from s3c2410wdt_restart.
    pub const RESTART: Self = Self {
        value: 0x80,
        prescale: 0x20,
        divider: 0,
    };
    /// Round each division upward. Reject out-of-range requests instead
    /// of truncating a reload into the 16-bit hardware field.
    pub fn new(hz: u32, seconds: u32) -> Result<Self> {
        let raw = u64::from(hz.div_ceil(128)) * u64::from(seconds);
        let divider = raw.div_ceil(u64::from(S3C2410_WTCNT_MAXCNT));
        if !(1..=256).contains(&divider) {
            return Err(Invalid::Timing.into());
        }
        Ok(Self {
            value: raw.div_ceil(divider) as u16,
            prescale: (divider - 1) as u8,
            divider: 3,
        })
    }
    /// Derive a pretimeout using the same source and divider.
    pub fn warning(self, percent: u8) -> Result<Self> {
        if !(1..100).contains(&percent) {
            return Err(Invalid::Ratio.into());
        }
        let value = (u32::from(self.value) * u32::from(percent) / 100) as u16;
        if value == 0 {
            return Err(Invalid::Ratio.into());
        }
        Ok(Self { value, ..self })
    }
    /// Reload register.
    pub const fn count(self) -> u16 {
        self.value
    }
    /// Upper window edge. linux: WINDOW_MULTIPLIER.
    pub const fn window(self) -> u32 {
        self.value as u32 * WINDOW_MULTIPLIER
    }
    /// Rate clock cycles per decrement.
    pub const fn divisor(self) -> u32 {
        (self.prescale as u32 + 1) * (16 << self.divider)
    }
    /// Effective timeout, including rounding at both dividers.
    pub const fn duration(self, hz: u32) -> Option<Duration> {
        watchdog::duration(self.value as u32 * self.divisor(), hz)
    }
    /// Compose WTCON without changing unrelated bits.
    pub const fn control(self, old: u32, mode: Mode, mask_debug: bool) -> u32 {
        let mask = S3C2410_WTCON_PRESCALE_MASK
            | S3C2410_WTCON_DIV128
            | EXYNOS_WTCON_DBGACK_MASK
            | S3C2410_WTCON_RSTEN
            | S3C2410_WTCON_INTEN;
        let debug = if mask_debug {
            EXYNOS_WTCON_DBGACK_MASK
        } else {
            0
        };
        (old & !mask)
            | mode.bits()
            | EXYNOS_WTCON_WINDOWED_WD
            | S3C2410_WTCON_ENABLE
            | debug
            | ((self.prescale as u32) << 8)
            | ((self.divider as u32) << 3)
    }
}
/// Hardware timer registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// WTCON.
    pub control: u32,
    /// WTDAT.
    pub reload: u16,
    /// WTCNT.
    pub remaining: u16,
    /// WTMINCNT.
    pub window: u32,
}

impl Snapshot {
    /// Counter enabled.
    pub const fn running(self) -> bool {
        self.control & S3C2410_WTCON_ENABLE != 0
    }
    /// Estimated time remaining. A stopped timer has no deadline.
    pub const fn time_left(self, hz: u32) -> Option<Duration> {
        if !self.running() {
            return None;
        }
        let counter = Counter {
            value: self.remaining,
            prescale: (self.control >> 8) as u8,
            divider: ((self.control >> 3) & 3) as u8,
        };
        counter.duration(hz)
    }
}
