//! Demand of a display path and its votes.
//! linux: sde_cesta_clk_bw_check, sde_cesta_clk_bw_update.
use crate::{Invalid, Result};
use interconnect::Bandwidth;

/// Rates of the display clock in Hz.
/// linux: ftbl_disp_cc_mdss_mdp_clk_src of dispcc-canoe.c.
pub const RATES: [u32; 10] = [
    19_200_000,
    85_714_286,
    100_000_000,
    156_000_000,
    207_000_000,
    337_000_000,
    417_000_000,
    532_000_000,
    600_000_000,
    650_000_000,
];
/// Highest rate.
pub const MAX_RATE: u32 = RATES[9];
/// Rate of an idle client. linux: XO_VOTE_EXIT_FREQ_THRESHOLD adds
/// 1 kHz, which the vote in whole MHz drops again.
pub(crate) const IDLE: Clock = Clock {
    average: 0,
    peak: 19,
};
/// Bandwidth limit in B/s. linux: qcom,sde-max-bw-high-kbps.
pub const MAX_BANDWIDTH: u64 = 30_200_000_000;
/// linux: qcom,sde-dram-channels.
const CHANNELS: u64 = 4;
/// Percent. linux: DEFAULT_DRAM_EFFICIENCY.
const EFFICIENCY: u64 = 64;

/// What a frame needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demand {
    /// Highest clock and bandwidth. Linux uses this when a frame brings no
    /// numbers.
    Most,
    /// Exact needs.
    Frame {
        /// Clock cycles per second that add up over all clients, in Hz.
        sum: u32,
        /// Clock rate this client needs whatever others do, in Hz.
        clock: u32,
        /// Memory throughput in B/s. The peak follows from the sum over all
        /// clients.
        bandwidth: u64,
    },
}
impl Demand {
    pub(crate) const fn share(self) -> (u32, u32, u64) {
        match self {
            Self::Most => (0, MAX_RATE, 0),
            Self::Frame {
                sum,
                clock,
                bandwidth,
            } => (sum, clock, bandwidth),
        }
    }
}

/// Clock vote in MHz.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Clock {
    pub average: u16,
    pub peak: u16,
}
impl Clock {
    pub(crate) fn encode(self) -> u32 {
        rpmh::bcm::Vote {
            x: self.average.into(),
            y: self.peak.into(),
        }
        .arbitrated()
    }
}
/// Next available rate in whole MHz. linux: clk_round_rate and
/// clk_rcg2_crmb_set_crmb_rate.
pub(crate) fn round(hz: u32) -> Result<u16> {
    let mut i = 0;
    while i < RATES.len() {
        if RATES[i] >= hz {
            return Ok((RATES[i] / 1_000_000) as u16);
        }
        i += 1;
    }
    Err(Invalid::Rate.into())
}

/// Votes of one client for one power state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Votes {
    pub clock: Clock,
    pub path: Bandwidth,
}
impl Votes {
    /// Votes for `mine` beside the demands of the other active clients.
    pub(crate) fn calculate(mine: Demand, others: impl Iterator<Item = Demand>) -> Result<Self> {
        let (sum, clock, own) = mine.share();
        let (mut cycles, mut top, mut bytes) = (u64::from(sum), clock, own);
        for (s, c, b) in others.map(Demand::share) {
            cycles += u64::from(s);
            top = top.max(c);
            bytes = bytes.saturating_add(b);
        }
        if cycles > MAX_RATE.into() || top > MAX_RATE {
            return Err(Invalid::Rate.into());
        }
        if bytes > MAX_BANDWIDTH {
            return Err(Invalid::Bandwidth.into());
        }
        let peak = match mine {
            Demand::Most => MAX_BANDWIDTH,
            Demand::Frame { .. } => bytes / CHANNELS * 100 / EFFICIENCY,
        };
        Ok(Self {
            clock: Clock {
                average: round(sum)?,
                peak: round(clock)?,
            },
            path: Bandwidth { average: own, peak },
        })
    }
    /// Enough for a frame with either of the two.
    pub(crate) fn both(self, o: Self) -> Self {
        Self {
            clock: Clock {
                average: self.clock.average.max(o.clock.average),
                peak: self.clock.peak.max(o.clock.peak),
            },
            path: Bandwidth {
                average: self.path.average.max(o.path.average),
                peak: self.path.peak.max(o.path.peak),
            },
        }
    }
}
/// How the votes of a frame relate to those of the frame before.
/// linux: enum sde_cesta_vote_state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Change {
    Same,
    /// All that change rise.
    Up,
    /// All that change fall. They wait for the end of the frame.
    Down,
    /// The rising ones change first.
    Mixed,
}
impl Change {
    pub(crate) fn between(old: Votes, new: Votes) -> Self {
        let both = old.both(new);
        if old == new {
            Self::Same
        } else if both == new {
            Self::Up
        } else if both == old {
            Self::Down
        } else {
            Self::Mixed
        }
    }
}
