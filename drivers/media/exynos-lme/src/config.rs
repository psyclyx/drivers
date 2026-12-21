//! Resources, search parameters and fixed register-set selection.
use crate::{Invalid, Result, regs};
use hw::{
    Bound, Diag, Kind, Reg, Sleep,
    time::{ms, us},
};

/// Absolute resource requests. After an interrupted transition the
/// provider must accept another request, including [Vote::Off].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Vote {
    /// Drop the clock, power and any DMA grant after quiescence.
    #[default]
    Off,
    /// Enable register access for the initial handoff.
    Registers,
    /// Reestablish non-secure DMA attribution after a software reset.
    Dma,
}
/// Platform clocks, reset domain and secure master attribution.
/// The platform supplies any monitor command and resource identifier.
pub trait Resources {
    /// Apply the desired state and wait for acknowledgement.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl core::future::Future<Output = core::result::Result<(), Kind>>;
}

/// COREX shadow set to fill before queueing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Bank {
    /// First register set.
    A = 0,
    /// Second register set.
    B = 1,
    /// Third register set.
    C = 2,
    /// Fourth register set.
    D = 3,
}
impl Bank {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::A,
            1 => Self::B,
            2 => Self::C,
            3 => Self::D,
            _ => return None,
        })
    }

    /// Translate a register from the first shadow set.
    #[must_use]
    pub const fn reg(self, reg: Reg<u32>) -> Reg<u32> {
        reg.at(self as usize, regs::BANK)
    }
}

/// Operation deadlines and polling intervals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Software reset and COREX copy.
    pub reset: Bound,
    /// Handing off an idle engine.
    pub idle: Bound,
    /// Motion estimation and DMA completion.
    pub frame: Bound,
}
impl Timeouts {
    /// Linux polls COREX at one microsecond and idle at three.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(20), us(1)),
        idle: Bound::new(ms(60), us(3)),
        frame: Bound::new(ms(1000), us(100)),
    };
}
/// Immutable hardware configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// One of the four hardware shadow sets.
    pub bank: Bank,
    /// AXI CRC seed for both directions.
    pub crc_seed: u16,
    /// Time limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Defaults from `is-hw-lme-v2.c` and `lme_hw_s_block_crc`.
    pub const LINUX: Self = Self {
        bank: Bank::A,
        crc_seed: 0x37,
        timeouts: Timeouts::LINUX,
    };
    pub(crate) const fn validate(self) -> Result<()> {
        if self.timeouts.reset.poll.is_zero()
            || self.timeouts.idle.poll.is_zero()
            || self.timeouts.frame.poll.is_zero()
        {
            return Err(crate::Error::Invalid(Invalid::Bound));
        }
        Ok(())
    }
}
hw::flags! {
    /// Motion comparison cost functions.
    pub struct Metrics(u8) {
        /// Absolute difference.
        AD=0,"USE_AD";
        /// Sum of absolute differences.
        SAD=1,"USE_SAD";
        /// Census transform.
        CT=2,"USE_CT";
        /// Zero-mean sum of absolute differences.
        ZSAD=3,"USE_ZSAD";
    }
}

/// Motion estimator controls. The weights use four-bit fields, in
/// the hardware order of CT, AD, SAD and ZSAD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tuning {
    /// Horizontal and vertical search ranges from 16 to 128 pixels.
    pub search: [u8; 2],
    /// Enabled comparison functions.
    pub metrics: Metrics,
    /// CT, AD, SAD and ZSAD weights.
    pub weights: [u8; 4],
    /// Seven-bit noise threshold.
    pub noise: u8,
    /// Select the forward-frame-only search.
    pub forward_only: bool,
}
impl Tuning {
    /// Samsung's 2.1 open-driver profile.
    pub const V21: Self = Self {
        search: [128, 128],
        metrics: Metrics::AD.with(Metrics::CT).with(Metrics::ZSAD),
        weights: [1, 5, 1, 1],
        noise: 3,
        forward_only: false,
    };
    /// The 2.20 programming profile disables census transform.
    pub const V220: Self = Self {
        metrics: Metrics::AD.with(Metrics::ZSAD),
        weights: [0, 5, 1, 1],
        ..Self::V21
    };
    /// Validate fields before touching a live register set.
    pub fn validate(self) -> Result<()> {
        if self.search.iter().any(|v| !(16..=128).contains(v))
            || self.noise > 127
            || self.weights.iter().any(|&v| v > 15)
            || self.metrics.0 & !15 != 0
            || ![Metrics::CT, Metrics::AD, Metrics::SAD, Metrics::ZSAD]
                .into_iter()
                .zip(self.weights)
                .any(|(flag, w)| w != 0 && self.metrics.contains(flag))
        {
            return Err(Invalid::Search.into());
        }
        Ok(())
    }
    pub(crate) const fn weight(self) -> u32 {
        let [ct, ad, sad, zsad] = self.weights;
        (ct as u32)
            | ((ad as u32) << 4)
            | ((sad as u32) << 8)
            | ((zsad as u32) << 12)
            | ((self.noise as u32) << 16)
    }
    pub(crate) const fn radius(self) -> u32 {
        (self.search[0] as u32) | ((self.search[1] as u32) << 8)
    }
}
