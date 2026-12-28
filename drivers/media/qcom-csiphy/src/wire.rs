//! Lane assignment, shared clock ownership and rate selection. Linux
//! `cam_csiphy_get_lane_enable`, `cam_csiphy_sanitize_lane_cnt`,
//! `cam_csiphy_config_dev` and `cam_csiphy_cphy_data_rate_config`.

use crate::{Invalid, Result, Unsupported, regs};
use core::time::Duration;
use csi2::{Lanes, Link, Phy};
use hw::{Bound, time::us};

/// Three analogue C-PHY tuning points in `data_rate_delta_table_1_2_5`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    /// Up to 2.5 Gsymbols/s per trio.
    Low,
    /// Up to 3.5 Gsymbols/s per trio.
    Medium,
    /// Up to 4.5 Gsymbols/s per trio.
    High,
}
impl Band {
    /// Select a tuning point by the techpack's rounded per-trio bit rate.
    #[inline]
    pub fn for_rate(rate: u64) -> Result<Self> {
        match rate {
            0 => Err(Invalid::Rate.into()),
            1..=5_700_000_000 => Ok(Self::Low),
            5_700_000_001..=7_980_000_000 => Ok(Self::Medium),
            7_980_000_001..=10_260_000_000 => Ok(Self::High),
            _ => Err(Unsupported::Rate(rate).into()),
        }
    }

    /// Final analogue divider code.
    #[must_use]
    pub const fn divider(self) -> u8 {
        match self {
            Self::Low => 3,
            Self::Medium => 2,
            Self::High => 1,
        }
    }
}

/// One camera source, independent of decoder and capture-engine topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Input {
    /// Physical data lanes in transmitter order.
    pub lanes: Lanes,
    /// Per-lane data rate as in `cam_csiphy_info`. C-PHY uses the
    /// vendor's 2.28 multiplier on symbol rate for band selection.
    pub data_rate: u64,
    /// Register-ready settle count. D-PHY uses 8 bits, C-PHY 16.
    pub settle: u16,
}
impl Input {
    /// Convert a line rate to the receiver's tuning-table convention.
    pub fn from_link(link: Link, settle: u16) -> Result<Self> {
        let lanes = link.lanes();
        let data_rate = match lanes.phy() {
            Phy::Dphy => link.rate(),
            Phy::Cphy => u64::try_from((u128::from(link.rate()) * 228).div_ceil(100))
                .map_err(|_| Unsupported::Rate(link.rate()))?,
        };
        let input = Self {
            lanes,
            data_rate,
            settle,
        };
        input.validate()?;
        Ok(input)
    }

    /// Accept the two raw numeric fields from `cam_csiphy_info`. The
    /// division mirrors Linux and rejects high-bit truncation.
    pub fn from_techpack(lanes: Lanes, data_rate: u64, settle_time: u64) -> Result<Self> {
        let count = settle_time / 200_000_000;
        let settle = u16::try_from(count).map_err(|_| Invalid::Settle(count))?;
        let input = Self {
            lanes,
            data_rate,
            settle,
        };
        input.validate()?;
        Ok(input)
    }

    fn validate(self) -> Result<()> {
        if self.data_rate == 0 {
            return Err(Invalid::Rate.into());
        }
        match self.lanes.phy() {
            Phy::Dphy if self.settle > 255 => {
                return Err(Invalid::Settle(u64::from(self.settle)).into());
            }
            Phy::Cphy => {
                Band::for_rate(self.data_rate)?;
            }
            Phy::Dphy => {}
        }
        Ok(())
    }

    /// Derive the physical enable bits, including the selected D-PHY clock.
    #[inline]
    pub fn enable(self, split: bool) -> Result<u8> {
        self.validate()?;
        self.lane_bits(split)
    }

    /// Enable bits without the revision's rate limit.
    pub(crate) fn lane_bits(self, split: bool) -> Result<u8> {
        if self.lanes.phy() == Phy::Dphy && self.settle > 255 {
            return Err(Invalid::Settle(u64::from(self.settle)).into());
        }
        let mask = self.lanes.mask();
        let mut enable = match (self.lanes.phy(), split) {
            (Phy::Cphy, false) => 0,
            (Phy::Cphy, true) if self.lanes.count() == 1 => 0,
            (Phy::Dphy, false) => regs::CLOCK,
            (Phy::Dphy, true) if mask <= 3 => regs::CLOCK,
            (Phy::Dphy, true) if mask == 4 => regs::SPLIT_CLOCK,
            _ => return Err(Invalid::Mapping(mask).into()),
        };
        let phase = u8::from(self.lanes.phy() == Phy::Cphy);
        for physical in 0..4 {
            if mask & (1 << physical) != 0 {
                enable |= 1 << (physical * 2 + phase);
            }
        }
        Ok(enable)
    }
}

/// Fixed hardware delays and a bounded readback.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Allow disabled lanes to drain before common reset.
    pub drain: Duration,
    /// Minimum common reset high time.
    pub reset: Duration,
    /// C-PHY divider settle time per active trio.
    pub tune: Duration,
    /// Lane-enable readback after writes.
    pub enable: Bound,
}
impl Timeouts {
    /// Reset, power and tuning delays from the v1.2.5 hardware tables.
    /// Linux performs direct access, so readback is immediate by default.
    pub const LINUX: Self = Self {
        drain: us(5),
        reset: us(1),
        tune: us(10),
        enable: Bound::new(us(0), us(0)),
    };
}

/// One PHY can receive one multi-lane input, two independent D-PHY
/// inputs, or up to three independent single-trio C-PHY inputs.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Sources, starting at index zero.
    pub first: Input,
    /// Optional additional inputs. Slot zero is source 1.
    pub additional: [Option<Input>; 2],
    /// Per-bank diagnostic enables. Reserved bits are always masked out.
    pub irqs: [u8; 11],
    /// Delays and readback bound.
    pub timeouts: Timeouts,
}

impl Config {
    /// Single sensor using the ordinary clock lane.
    #[must_use]
    pub const fn new(first: Input) -> Self {
        Self {
            first,
            additional: [None; 2],
            irqs: regs::MASK,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Check all sources for lane and clock conflicts before any access.
    pub fn plan(self) -> Result<Plan> {
        if !self.timeouts.enable.limit.is_zero() && self.timeouts.enable.poll.is_zero() {
            return Err(Invalid::Interval.into());
        }
        let split = self.additional.iter().any(Option::is_some);
        let mut plan = Plan {
            split,
            enable: [0; 3],
            all: 0,
            settle: [self.first.settle; 8],
            bands: [None; 3],
        };
        let mut owned = 0;
        for (i, input) in [Some(self.first), self.additional[0], self.additional[1]]
            .into_iter()
            .enumerate()
        {
            let Some(input) = input else {
                continue;
            };
            if input.lanes.phy() != self.first.lanes.phy() {
                return Err(Unsupported::Mixed.into());
            }
            let bits = input.enable(split)?;
            if owned & bits != 0 {
                return Err(Invalid::Mapping(owned & bits).into());
            }
            owned |= bits;
            plan.enable[i] = bits;
            plan.all |= 1 << i;
            for (bank, count) in plan.settle.iter_mut().enumerate() {
                if (bits >> bank) & 1 != 0 {
                    *count = input.settle;
                }
            }
            if input.lanes.phy() == Phy::Cphy {
                for (trio, setting) in plan.bands.iter_mut().enumerate() {
                    if (input.lanes.mask() >> trio) & 1 != 0 {
                        *setting = Some(Band::for_rate(input.data_rate)?);
                    }
                }
            }
        }
        Ok(plan)
    }
}

/// Non-overlapping bank assignments and per-trio tuning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    pub(crate) split: bool,
    enable: [u8; 3],
    all: u8,
    pub(crate) settle: [u16; 8],
    pub(crate) bands: [Option<Band>; 3],
}
impl Plan {
    /// Bitmap of configured source slots.
    #[must_use]
    pub const fn sources(self) -> u8 {
        self.all
    }
    /// Combined lane enables for any subset of sources.
    #[inline]
    pub fn lanes(self, active: u8) -> Result<u8> {
        if active & !self.all != 0 {
            return Err(Invalid::Active(active).into());
        }
        let mut lanes = 0;
        for (i, en) in self.enable.into_iter().enumerate() {
            if active & (1 << i) != 0 {
                lanes |= en;
            }
        }
        Ok(lanes)
    }
    /// Rate-dependent tuning of each physical C-PHY trio.
    #[must_use]
    pub const fn bands(self) -> [Option<Band>; 3] {
        self.bands
    }
    /// Count by physical bank, including clock lanes.
    #[must_use]
    pub const fn settle(self) -> [u16; 8] {
        self.settle
    }
}
