//! CSI-2 lane and rate descriptions. The D-PHY timing interval follows
//! Linux `phy_mipi_dphy_config_validate` and MIPI D-PHY v1.2 section 6.9.
//! C-PHY uses the 16-bit, seven-symbol coding mode.

/// Physical signaling selected by the sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phy {
    /// Clock pair plus differential data pairs.
    Dphy,
    /// Three-wire trios with embedded clock.
    Cphy,
}
impl Phy {
    /// Largest lane count represented by [`Lanes`].
    #[must_use]
    pub const fn limit(self) -> u8 {
        match self {
            Self::Dphy => 4,
            Self::Cphy => 3,
        }
    }
}

/// Physical data lane numbers in transmitter order. The clock pair is
/// separate. This matches the zero-based convention in Qualcomm camera
/// `cam_csiphy_get_lane_enable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lanes {
    phy: Phy,
    count: u8,
    mask: u8,
    assignment: u16,
}

impl Lanes {
    /// Validate a nonempty list of distinct data lanes or trios.
    #[must_use]
    pub const fn new(phy: Phy, order: &[u8]) -> Option<Self> {
        if order.is_empty() || order.len() > phy.limit() as usize {
            return None;
        }
        let mut mask = 0;
        let mut assignment = 0;
        let mut i = 0;
        while i < order.len() {
            let n = order[i];
            if n >= phy.limit() || mask & (1 << n) != 0 {
                return None;
            }
            mask |= 1 << n;
            assignment |= (n as u16) << (4 * i);
            i += 1;
        }
        Some(Self {
            phy,
            count: order.len() as u8,
            mask,
            assignment,
        })
    }

    /// Physical layer.
    #[must_use]
    pub const fn phy(self) -> Phy {
        self.phy
    }
    /// Number of active pairs or trios.
    #[must_use]
    pub const fn count(self) -> u8 {
        self.count
    }
    /// One bit per active physical data lane.
    #[must_use]
    pub const fn mask(self) -> u8 {
        self.mask
    }
    /// Physical number in each four-bit field, logical lane zero first.
    #[must_use]
    pub const fn assignment(self) -> u16 {
        self.assignment
    }
    /// Physical lane corresponding to one logical lane.
    #[must_use]
    pub const fn physical(self, logical: u8) -> Option<u8> {
        if logical >= self.count {
            None
        } else {
            Some(((self.assignment >> (4 * logical)) & 15) as u8)
        }
    }
    /// True when logical lane `i` uses physical lane `i` for every lane.
    #[must_use]
    pub const fn is_identity(self) -> bool {
        let expected = [0, 0, 0x10, 0x210, 0x3210];
        self.assignment == expected[self.count as usize]
    }

    /// Minimum lane rate for the specified aggregate bits per second.
    /// Account for packet overhead, line blanking and margin at the caller.
    #[must_use]
    pub fn required(self, bits_per_second: u64) -> Option<Link> {
        let n = u128::from(self.count);
        let bits = u128::from(bits_per_second);
        let rate = match self.phy {
            Phy::Dphy => bits.div_ceil(n),
            Phy::Cphy => (bits * 7).div_ceil(16 * n),
        };
        Link::new(self, u64::try_from(rate).ok()?)
    }
}

/// Data lane order and positive line rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    lanes: Lanes,
    rate: u64,
}
impl Link {
    /// Supply bits per second per D-PHY lane or symbols per second per
    /// C-PHY trio. Reject zero rate and unrepresentable aggregate rates.
    #[must_use]
    pub const fn new(lanes: Lanes, rate: u64) -> Option<Self> {
        let link = Self { lanes, rate };
        if rate == 0 || link.capacity() > u64::MAX as u128 {
            return None;
        }
        Some(link)
    }
    /// Lane mapping.
    #[must_use]
    pub const fn lanes(self) -> Lanes {
        self.lanes
    }
    /// Per-lane line rate in bits/s or symbols/s.
    #[must_use]
    pub const fn rate(self) -> u64 {
        self.rate
    }

    const fn capacity(self) -> u128 {
        let gross = self.rate as u128 * self.lanes.count as u128;
        match self.lanes.phy {
            Phy::Dphy => gross,
            Phy::Cphy => gross * 16 / 7,
        }
    }
    /// Aggregate bits per second before packet overhead.
    #[must_use]
    pub const fn bits_per_second(self) -> u64 {
        self.capacity() as u64
    }

    /// Valid D-PHY data-lane receiver settle time in whole picoseconds.
    /// Rounds inward to respect both bounds. C-PHY has separate timing.
    #[must_use]
    pub const fn hs_settle(self) -> Option<Settle> {
        if matches!(self.lanes.phy, Phy::Cphy) {
            return None;
        }
        let min_ps = 85_000 + 6_000_000_000_000u64.div_ceil(self.rate);
        let max_ps = 145_000 + 10_000_000_000_000u64 / self.rate;
        Some(Settle { min_ps, max_ps })
    }
}

/// D-PHY HS-SETTLE range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settle {
    /// Inclusive minimum in ps.
    pub min_ps: u64,
    /// Inclusive maximum in ps.
    pub max_ps: u64,
}
impl Settle {
    /// Check an interval in picoseconds.
    #[must_use]
    pub const fn contains(self, ps: u64) -> bool {
        ps >= self.min_ps && ps <= self.max_ps
    }
    /// Choose a valid counter near the interval midpoint, before
    /// subtracting any PHY-specific fixed cycles.
    #[must_use]
    pub fn cycles(self, clock_hz: u32) -> Option<u32> {
        if clock_hz == 0 {
            return None;
        }
        let scale = u128::from(clock_hz);
        let lo = (u128::from(self.min_ps) * scale).div_ceil(1_000_000_000_000);
        let hi = u128::from(self.max_ps) * scale / 1_000_000_000_000;
        if lo > hi {
            return None;
        }
        u32::try_from(u128::midpoint(lo, hi)).ok()
    }
}
