//! DP_TRAINING_PATTERN_SET, DP_TRAINING_LANEn_SET and the six-byte
//! link status block. The caller chooses retry and fallback policy.
use crate::{Error, Lanes, Result};

/// Training pattern and associated scrambling setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pattern {
    /// Scrambled stream.
    Normal,
    /// Clock recovery.
    Tps1,
    /// Channel equalization.
    Tps2,
    /// Channel equalization using pattern 3.
    Tps3,
    /// Channel equalization using scrambled pattern 4.
    Tps4,
}
impl Pattern {
    /// DP_TRAINING_PATTERN_SET byte including LINK_SCRAMBLING_DISABLE.
    #[must_use]
    pub const fn encode(self) -> u8 {
        match self {
            Self::Normal => 0,
            Self::Tps1 => 0x21,
            Self::Tps2 => 0x22,
            Self::Tps3 => 0x23,
            Self::Tps4 => 7,
        }
    }
}

/// Legal combination of voltage swing and pre-emphasis, each on a
/// four-level scale and with a combined maximum of three steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drive {
    swing: u8,
    pre: u8,
}
impl Drive {
    /// Initial drive.
    pub const ZERO: Self = Self { swing: 0, pre: 0 };
    /// Validate an exact pair.
    #[must_use]
    pub const fn new(swing: u8, pre: u8) -> Option<Self> {
        if swing > 3 || pre > 3 - swing {
            None
        } else {
            Some(Self { swing, pre })
        }
    }
    /// Decode one adjustment nibble. Limit excess pre-emphasis to the
    /// remaining drive budget when a sink requests an impossible pair.
    #[must_use]
    pub const fn request(nibble: u8) -> Self {
        let swing = nibble & 3;
        let pre = (nibble >> 2) & 3;
        Self {
            swing,
            pre: if pre > 3 - swing { 3 - swing } else { pre },
        }
    }
    /// Voltage swing level, 0 through 3.
    #[must_use]
    pub const fn swing(self) -> u8 {
        self.swing
    }
    /// Pre-emphasis level, 0 through 3.
    #[must_use]
    pub const fn pre(self) -> u8 {
        self.pre
    }
    /// DP_TRAINING_LANEn_SET with maximum swing and pre-emphasis bits.
    #[must_use]
    pub const fn encode(self) -> u8 {
        self.swing
            | ((self.swing == 3) as u8) << 2
            | self.pre << 3
            | ((self.pre == 3 - self.swing) as u8) << 5
    }
}

/// Six bytes beginning at DP_LANE0_1_STATUS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status(pub [u8; 6]);
impl Status {
    /// Decode the first six bytes.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        Ok(Self(*bytes.first_chunk().ok_or(Error::Short)?))
    }
    /// Each lane's three status bits, in logical source order.
    #[must_use]
    pub const fn lanes(self) -> [u8; 4] {
        [
            self.0[0] & 7,
            (self.0[0] >> 4) & 7,
            self.0[1] & 7,
            (self.0[1] >> 4) & 7,
        ]
    }
    /// All active lanes recovered their clocks.
    #[must_use]
    pub fn clock_recovered(self, n: Lanes) -> bool {
        self.lanes()[..n.count()].iter().all(|v| v & 1 != 0)
    }
    /// Symbol lock, channel equalization, clock recovery and interlane alignment.
    #[must_use]
    pub fn equalized(self, n: Lanes) -> bool {
        self.0[2] & 1 != 0 && self.lanes()[..n.count()].iter().all(|&v| v == 7)
    }
    /// At least one downstream port changed state.
    #[must_use]
    pub const fn port_changed(self) -> bool {
        self.0[2] & 64 != 0
    }
    /// The link status changed.
    #[must_use]
    pub const fn updated(self) -> bool {
        self.0[2] & 128 != 0
    }
    /// Per-lane voltage and pre-emphasis requests. Unused lanes stay at zero.
    #[must_use]
    pub fn requests(self, n: Lanes) -> [Drive; 4] {
        let mut lanes = [Drive::ZERO; 4];
        for (i, drive) in lanes[..n.count()].iter_mut().enumerate() {
            *drive = Drive::request(self.0[4 + i / 2] >> (4 * (i % 2)));
        }
        lanes
    }
}
