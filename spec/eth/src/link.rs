//! Link speed and duplex (Linux `include/uapi/linux/ethtool.h`
//! `SPEED_*`, `DUPLEX_*`).

/// A link speed a twisted-pair or backplane PHY resolves to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Speed {
    /// 10 Mb/s (`SPEED_10`).
    M10,
    /// 100 Mb/s (`SPEED_100`).
    M100,
    /// 1000 Mb/s (`SPEED_1000`).
    M1000,
    /// 2500 Mb/s (`SPEED_2500`).
    M2500,
    /// 5000 Mb/s (`SPEED_5000`).
    M5000,
    /// 10000 Mb/s (`SPEED_10000`).
    M10000,
}

impl Speed {
    /// Megabits per second, as ethtool reports it.
    #[inline]
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Self::M10 => 10,
            Self::M100 => 100,
            Self::M1000 => 1000,
            Self::M2500 => 2500,
            Self::M5000 => 5000,
            Self::M10000 => 10_000,
        }
    }

    /// The speed for an ethtool `SPEED_*` value.
    #[inline]
    #[must_use]
    pub const fn from_mbps(mbps: u32) -> Option<Self> {
        Some(match mbps {
            10 => Self::M10,
            100 => Self::M100,
            1000 => Self::M1000,
            2500 => Self::M2500,
            5000 => Self::M5000,
            10_000 => Self::M10000,
            _ => return None,
        })
    }
}

/// Link duplex (`DUPLEX_HALF`, `DUPLEX_FULL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Duplex {
    /// Half duplex (CSMA/CD).
    Half,
    /// Full duplex.
    Full,
}

impl core::fmt::Display for Speed {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{} Mb/s", self.mbps())
    }
}

impl core::fmt::Display for Duplex {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Half => "half duplex",
            Self::Full => "full duplex",
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mbps_roundtrip() {
        for s in [
            Speed::M10,
            Speed::M100,
            Speed::M1000,
            Speed::M2500,
            Speed::M5000,
            Speed::M10000,
        ] {
            assert_eq!(Speed::from_mbps(s.mbps()), Some(s));
        }
        assert_eq!(Speed::from_mbps(40_000), None);
        assert!(Speed::M100 < Speed::M1000);
    }
}
