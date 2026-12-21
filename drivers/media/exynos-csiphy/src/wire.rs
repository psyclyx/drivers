//! Receiver layouts and timing selection. Linux `phy-exynos-mipi.c`
//! and `is_hw_find_settle`. Use an explicit table or supplied settle
//! count. A receiver revision alone does not identify process timing.
use crate::{Invalid, Result, Unsupported};
use csi2::{Link, Phy};

/// Hardware layouts selected by the integration layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// Supply isolation only. A different owner programs this aperture.
    External,
    /// Sparse 0x400-byte D-PHY slices.
    D51,
    /// D-PHY 5.2 steppings zero through three.
    D52 {
        /// Steppings 1 and 3 put the clock slice last.
        stepping: u8,
        /// The first three data lanes share analog circuitry with trios.
        combo: bool,
    },
    /// GS 5.4 D-PHY register sequence for steppings zero and one.
    Gs54,
    /// GS 5.4 stepping two with two data lanes followed by a clock slice.
    Gs54Split,
    /// Dual-mode 5.4 with the Exynos 5.4.0 analog settings.
    Dc54,
    /// Dual-mode 5.4 with the Exynos 5.4.2 analog settings.
    Dc54R2,
    /// Dual-mode 8.0.
    Dc80,
}
impl Profile {
    /// Clock and first data offsets for a contiguous receiver mapping.
    #[must_use]
    pub const fn origins(self) -> (usize, usize) {
        match self {
            Self::External => (0, 0),
            Self::D51 => (0, 0x400),
            Self::D52 {
                stepping: 1 | 3, ..
            } => (0x500, 0),
            Self::Gs54Split => (0x200, 0),
            _ => (0, 0x100),
        }
    }
    /// Data slice stride.
    #[must_use]
    pub const fn stride(self) -> usize {
        if matches!(self, Self::D51) {
            0x400
        } else {
            0x100
        }
    }
    /// Analog reset uses two 200 microsecond settling intervals.
    #[must_use]
    pub const fn delayed(self) -> bool {
        !matches!(self, Self::External | Self::D51 | Self::D52 { .. })
    }
    /// Hardware supports trio mode with a known programming sequence.
    #[must_use]
    pub const fn cphy(self) -> bool {
        matches!(self, Self::Dc54 | Self::Dc54R2 | Self::Dc80)
    }

    pub(crate) fn validate(self) -> Result<()> {
        if let Self::D52 { stepping, .. } = self
            && stepping > 3
        {
            return Err(Unsupported::Revision(stepping).into());
        }
        Ok(())
    }
}

/// Per-link analog settling policy. Overrides permit finer calibration
/// than the nominal Linux process tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Settle {
    /// A precomputed register count.
    Cycles(u8),
    /// Four-nanometer LPE receiver table.
    Lpe4,
    /// Five-nanometer LPE receiver table.
    Lpe5,
    /// Five-nanometer LPP receiver table.
    Lpp5,
}
impl Settle {
    /// Look up whole megabits or megasymbols per second. Round to the
    /// next published 10-unit entry. The integer formulas encode exactly
    /// the tabulated D-PHY counts at those rates, including the isolated
    /// 1210 entry in the 5 nm LPP table. Reject out-of-table requests.
    #[inline]
    pub fn cycles(self, phy: Phy, rate: u16) -> Result<u8> {
        if rate == 0 {
            return Err(Invalid::Rate.into());
        }
        if let Self::Cycles(c) = self {
            return Ok(c);
        }
        let r = u32::from(rate).div_ceil(10) * 10;
        let max = match (phy, self) {
            (Phy::Dphy, _) => 6500,
            (_, Self::Lpe4) => 6000,
            _ => 4500,
        };
        if !(80..=max).contains(&u32::from(rate)) {
            return Err(Invalid::Rate.into());
        }
        if phy == Phy::Cphy {
            let base = match self {
                Self::Lpe4 => 7,
                Self::Lpp5 => 4,
                _ => 1,
            };
            return Ok(base + u8::from(r < 1000));
        }
        let count = match self {
            Self::Lpe5 if r < 1500 => (r * 5 + 208) / 104,
            Self::Lpe5 => (r * 3 - 751) / 499,
            Self::Lpp5 if r == 1210 => 69,
            _ if r < 1500 => (r * 12 + 494) / 251,
            _ => (r * 5 - 1264) / 837,
        };
        Ok(count as u8)
    }
}

/// Derived configuration fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// Bits or symbols per second per physical channel, in millions.
    pub rate: u16,
    /// Receiver settle counter.
    pub cycles: u8,
    /// Select the low-speed settle clock.
    pub slow: bool,
    /// Data slice skew delay selector.
    pub delay: u8,
    /// Enable deskew training.
    pub deskew: bool,
    /// Clock lane divider in D-PHY 5.2 steppings 2 and 3.
    pub divider: u8,
}
impl Timing {
    /// Derive rate thresholds from `PHY_REF_SPEED` and `CPHY_REF_SPEED`.
    #[inline]
    pub fn new(profile: Profile, phy: Phy, rate: u16, settle: Settle) -> Result<Self> {
        profile.validate()?;
        if profile == Profile::External || phy == Phy::Cphy && !profile.cphy() {
            return Err(Unsupported::Mode.into());
        }
        let cycles = settle.cycles(phy, rate)?;
        let slow = rate < if phy == Phy::Cphy { 500 } else { 1500 };
        let delay = match rate {
            _ if phy == Phy::Cphy => 0,
            1500..=1999 => 3,
            2000..=2999 => 2,
            3000..=3999 => 1,
            4000.. if profile == Profile::D51 => 1,
            _ => 0,
        };
        let deskew = phy == Phy::Dphy && (profile.delayed() || !slow);
        // t_CLK-MISS = 3, 26 MHz reference. The field is two bits.
        let divider = if matches!(
            profile,
            Profile::D52 {
                stepping: 2 | 3,
                ..
            }
        ) {
            (5u16.saturating_sub((rate / 2).div_ceil(26)) & 3) as u8
        } else {
            0
        };
        Ok(Self {
            rate,
            cycles,
            slow,
            delay,
            deskew,
            divider,
        })
    }
    /// Low nine bits of the receiver timing word.
    #[must_use]
    pub const fn word(self) -> u32 {
        self.cycles as u32 | ((self.slow as u32) << 8)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Bias {
    V54,
    V54Trio,
    V80,
    V80Trio,
}
impl Bias {
    /// A 5.4 D-PHY only requests the common words. A trio also needs
    /// the C-PHY bias bit, with no changes to those words.
    pub(crate) const fn compatible(self, other: Self) -> bool {
        matches!(
            (self, other),
            (Self::V54 | Self::V54Trio, Self::V54 | Self::V54Trio)
                | (Self::V80, Self::V80)
                | (Self::V80Trio, Self::V80Trio)
        )
    }
}

/// Validated native-order link and its register fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Runtime-selected receiver implementation.
    pub profile: Profile,
    /// Validated physical channel set.
    pub link: Link,
    /// Rate-dependent setup.
    pub timing: Timing,
}
impl Plan {
    /// Validate the receiver, physical channel order, count, rate and timing.
    pub fn new(profile: Profile, link: Link, settle: Settle) -> Result<Self> {
        let l = link.lanes();
        if !l.is_identity() || (profile == Profile::Gs54Split && l.count() > 2) {
            return Err(Invalid::Lanes.into());
        }
        let rate = u16::try_from(link.rate().div_ceil(1_000_000)).map_err(|_| Invalid::Rate)?;
        let timing = Timing::new(profile, l.phy(), rate, settle)?;
        Ok(Self {
            profile,
            link,
            timing,
        })
    }
    /// A separate differential clock lane is present.
    #[must_use]
    pub const fn clock(self) -> bool {
        matches!(self.link.lanes().phy(), Phy::Dphy)
    }
    pub(crate) const fn bias(self) -> Option<Bias> {
        if !self.profile.delayed() {
            return None;
        }
        Some(match (self.profile, self.clock()) {
            (Profile::Dc80, true) => Bias::V80,
            (Profile::Dc80, false) => Bias::V80Trio,
            (_, true) => Bias::V54,
            (_, false) => Bias::V54Trio,
        })
    }
}
