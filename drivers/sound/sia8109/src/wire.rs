//! SIA8109 register and OWI formats. linux: sia8109_regs.h, sia81xx.c.

/// First writable register (SYSCTRL).
pub const SYSCTRL: u8 = 0;
/// Boost control.
pub const BOOST_CFG: u8 = 2;
/// Excursion control register two.
pub const EXCUR_CTRL_2: u8 = 11;
/// Excursion filter enable.
pub const XFILTER: u8 = 0x10;
/// Product identification register.
pub const CHIP_ID: u8 = 0x41;
/// SIA8109 revision supported by sia8109_check_chip_id.
pub const V0_1: u8 = 9;

/// Hardware gain mode selected by a train of rising edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mode(u8);
impl Mode {
    /// One through sixteen positive pulses. The final one stays high.
    pub const fn new(pulses: u8) -> Option<Self> {
        if pulses >= 1 && pulses <= 16 {
            Some(Self(pulses))
        } else {
            None
        }
    }
    /// Transitions after the initial reset. Even indices drive active.
    /// linux: __sia81xx_owi_write_mode.
    #[inline]
    pub const fn edges(self) -> u8 {
        2 * self.0 - 1
    }
}
/// Register profile from sia8109_reg_default_val.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    /// Media.
    Playback,
    /// Voice loudspeaker.
    Voice,
    /// Ear receiver.
    Receiver,
}

impl Scene {
    /// First byte is the register address. Both channels have identical
    /// chip defaults. linux: sia8109_regs.c, sia81xx_regmap_defaults.
    #[inline]
    pub const fn message(self) -> [u8; 15] {
        match self {
            Self::Playback | Self::Voice => [
                SYSCTRL, 7, 0x80, 0xcc, 0x19, 0x26, 10, 2, 0x28, 5, 0x8a, 0, 0, 0, 0,
            ],
            Self::Receiver => [
                SYSCTRL, 6, 0xff, 0xce, 9, 0x26, 10, 2, 0x28, 3, 0x50, 0, 0, 0, 0,
            ],
        }
    }
}
/// Distinct values from sia81xx_volme_boost_set and the receiver scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Boost {
    /// Speaker scene default.
    V8_5 = 0xcc,
    /// Seven volts.
    V7 = 0xc8,
    /// Six and a half volts.
    V6_5 = 0xc6,
    /// Receiver scene default.
    Receiver = 0xce,
}

impl Boost {
    /// Decode the register without assuming the applied scene.
    #[inline]
    pub const fn decode(byte: u8) -> Option<Self> {
        match byte {
            0xcc => Some(Self::V8_5),
            0xc8 => Some(Self::V7),
            0xc6 => Some(Self::V6_5),
            0xce => Some(Self::Receiver),
            _ => None,
        }
    }
}

/// Register scene and boost selector applied together on startup.
/// Supply the appropriate setting for the attached transducer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    /// AGC, limiter, class-D and excursion defaults.
    pub scene: Scene,
    /// Selector to send in the original register burst.
    pub boost: Boost,
}
impl Scene {
    /// Use a particular boost selector from the very first scene write.
    pub const fn with_boost(self, boost: Boost) -> Profile {
        Profile { scene: self, boost }
    }
}
impl From<Scene> for Profile {
    fn from(scene: Scene) -> Self {
        let boost = match scene {
            Scene::Playback | Scene::Voice => Boost::V8_5,
            Scene::Receiver => Boost::Receiver,
        };
        Self { scene, boost }
    }
}
impl Profile {
    /// Scene burst including the initial register address. The separate
    /// excursion filter write follows the burst after settling.
    pub const fn message(self) -> [u8; 15] {
        let mut msg = self.scene.message();
        msg[1 + BOOST_CFG as usize] = self.boost as u8;
        msg
    }
    /// First register that disagrees with the requested profile.
    pub fn mismatch(self, filter: bool, registers: &[u8; 14]) -> Option<u8> {
        let mut expected = self.message();
        if filter {
            expected[1 + EXCUR_CTRL_2 as usize] |= XFILTER;
        }
        registers
            .iter()
            .zip(&expected[1..])
            .position(|(a, b)| a != b)
            .map(|n| n as u8)
    }
}
