//! Canoe clock resources and bindings. linux: canoe_rpmh_clocks in
//! drivers/clk/qcom/clk-rpmh.c and include/dt-bindings/clock/qcom,rpmh.h.
use crate::{Invalid, Result};
use clock::Demand;
use rpmh::bcm::Vote;

/// Physical resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Clock {
    /// Crystal oscillator. The pad clock and its half share this vote.
    Xo,
    /// PMIC buffer 1, RF.
    C1a,
    /// PMIC buffer 2, RF.
    C2a,
    /// PMIC buffer 3, RF.
    C3a,
    /// PMIC buffer 4, RF.
    C4a,
    /// PMIC buffer 5, RF.
    C5a,
    /// PMIC buffer 6, low noise baseband.
    C6a,
    /// PMIC buffer 7, low noise baseband.
    C7a,
    /// PMIC buffer 8, low noise baseband.
    C8a,
    /// PMIC buffer 9, low noise baseband.
    C9a,
    /// PMIC buffer 11, divided output.
    C11a,
    /// IP accelerator, a bus clock manager.
    Ipa,
}
impl Clock {
    /// All resources.
    pub const ALL: [Self; 12] = [
        Self::Xo,
        Self::C1a,
        Self::C2a,
        Self::C3a,
        Self::C4a,
        Self::C5a,
        Self::C6a,
        Self::C7a,
        Self::C8a,
        Self::C9a,
        Self::C11a,
        Self::Ipa,
    ];
    /// Name in the command database.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Xo => "xo.lvl",
            Self::C1a => "C1A_E0",
            Self::C2a => "C2A_E0",
            Self::C3a => "C3A_E0",
            Self::C4a => "C4A_E0",
            Self::C5a => "C5A_E0",
            Self::C6a => "C6A_E0",
            Self::C7a => "C7A_E0",
            Self::C8a => "C8A_E0",
            Self::C9a => "C9A_E0",
            Self::C11a => "C11A_E0",
            Self::Ipa => "IP0",
        }
    }
    /// Enable register relative to the resource address.
    /// linux: CLK_RPMH_ARC_EN_OFFSET, CLK_RPMH_VRM_EN_OFFSET.
    pub const fn offset(self) -> u32 {
        match self {
            Self::Xo | Self::Ipa => 0,
            _ => 4,
        }
    }
    /// Value that turns a fixed clock on.
    pub const fn on(self) -> u32 {
        match self {
            Self::Xo => 3,
            _ => 1,
        }
    }
    /// The rate can be chosen.
    pub const fn scales(self) -> bool {
        matches!(self, Self::Ipa)
    }
    /// The controller cannot start without it. linux: the `optional` flag.
    pub const fn required(self) -> bool {
        matches!(self, Self::Xo | Self::Ipa)
    }
}

/// One clock binding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Resource it votes for.
    pub clock: Clock,
    /// The vote does not hold while the processors sleep.
    pub active_only: bool,
    /// Divider from the 76.8 MHz crystal. Zero on a clock with a rate.
    pub div: u8,
}
/// Number of bindings.
pub(crate) const BINDINGS: usize = 33;
impl Output {
    /// Decode a specifier of `qcom,canoe-rpmh-clk`.
    pub fn decode(id: u16) -> Result<Self> {
        // The numbering lost its parity at the IPA clock.
        let (clock, base, div) = match id {
            0 | 1 => (Clock::Xo, 0, 4),
            2 | 3 => (Clock::C7a, 2, 2),
            4 | 5 => (Clock::C8a, 4, 2),
            6 | 7 => (Clock::C1a, 6, 1),
            8 | 9 => (Clock::C2a, 8, 1),
            10 | 11 => (Clock::C3a, 10, 2),
            12 => (Clock::Ipa, 12, 0),
            13 | 14 => (Clock::C6a, 13, 2),
            17 | 18 => (Clock::C11a, 17, 4),
            19 | 20 => (Clock::C4a, 19, 2),
            21 | 22 => (Clock::C5a, 21, 2),
            27 | 28 => (Clock::Xo, 27, 2),
            31 | 32 => (Clock::C9a, 31, 2),
            _ => return Err(Invalid::Id(id).into()),
        };
        Ok(Self {
            clock,
            active_only: id != base,
            div,
        })
    }
    /// Fixed rate for a crystal of `xo` hertz.
    pub const fn rate(self, xo: u32) -> Option<u32> {
        match self.div {
            0 => None,
            d => Some(xo / d as u32),
        }
    }
}

/// Values for both power sets. The wake set follows the active one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Votes {
    /// While the processors run.
    pub active: u32,
    /// While they sleep. `None` leaves the sleep set alone.
    pub sleep: Option<u32>,
}

/// Vote of a fixed clock. linux: clk_rpmh_send_aggregate_command.
pub const fn gate(clock: Clock, normal: bool, active: bool) -> Votes {
    let on = clock.on();
    Votes {
        active: if normal || active { on } else { 0 },
        sleep: Some(if normal { on } else { 0 }),
    }
}
/// Vote for a rate in units of `unit` hertz. Rounds up, where Linux rounds
/// down, so that the clock is never slower than asked. A gate request and
/// a rate below one unit vote for one unit. There is no sleep vote: the
/// active one holds until a sleep vote exists.
/// linux: clk_rpmh_bcm_send_cmd.
pub fn scale(demand: Demand, unit: u64) -> Result<Votes> {
    let steps = match demand {
        Demand::Off => 0,
        Demand::Gate => 1,
        Demand::Rate(0) => return Err(Invalid::Rate.into()),
        Demand::Rate(hz) => hz.div_ceil(unit.max(1)),
    };
    let vote = Vote { x: 0, y: steps };
    Ok(Votes {
        active: vote.encode(true),
        sleep: None,
    })
}
