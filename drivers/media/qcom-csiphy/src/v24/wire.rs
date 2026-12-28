//! Sources, boards and the C-PHY rate rows of CSIPHY 2.4.0.

use crate::{Input, Invalid, Result, Unsupported};
use core::time::Duration;
use csi2::Phy;
use hw::{
    Bound,
    time::{ms, us},
};

/// Which analogue tuning a PHY carries. The compatible string names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    /// `qcom,csiphy-v2.4.0`.
    Reference,
    /// `qcom,csiphy-infinitimain`, the main camera of the OnePlus 15.
    InfinitiMain,
    /// `qcom,csiphy-infinititele`, its tele camera.
    InfinitiTele,
}
impl Board {
    /// Resolve the first compatible string of the node.
    // linux: cam_csiphy_parse_dt_info()
    #[must_use]
    pub fn for_compatible(name: &str) -> Option<Self> {
        match name {
            "qcom,csiphy-v2.4.0" => Some(Self::Reference),
            "qcom,csiphy-infinitimain" => Some(Self::InfinitiMain),
            "qcom,csiphy-infinititele" => Some(Self::InfinitiTele),
            _ => None,
        }
    }
}

/// The words of a `datarate_240_*` table that differ between rows. The
/// names are descriptive: the vendor header calls them AFE settings and
/// documents only the clock recovery word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tuning {
    /// Lane word 0x6c.
    pub equalizer: u8,
    /// Lane word 0x70.
    pub boost: u8,
    /// Lane word 0x78, `CSIPHY_CDR_LN_SETTINGS`.
    pub cdr: u8,
    /// Lane word 0x8c.
    pub gain: u8,
    /// Lane word 0x14.
    pub pulse: u8,
}

const fn row(limit: u64, w: [u8; 5]) -> (u64, Tuning) {
    let [equalizer, boost, cdr, gain, pulse] = w;
    (
        limit,
        Tuning {
            equalizer,
            boost,
            cdr,
            gain,
            pulse,
        },
    )
}

/// `data_rate_settings_2_4_0` with neighbouring equal rows folded. The
/// limit is the row's `bandwidth` in the vendor's bits per second.
const ROWS: [(u64, Tuning); 13] = [
    row(228_000_000, [0x38, 0, 0x5f, 0x77, 0x6b]),
    row(456_000_000, [0x38, 0, 0x5f, 0x77, 0x33]),
    row(1_596_000_000, [0x38, 0, 0x5f, 0x77, 0x20]),
    row(2_280_000_000, [0x38, 0, 0x5f, 0x77, 0x09]),
    row(3_420_000_000, [0x38, 0, 0x3f, 0x77, 0x09]),
    row(3_876_000_000, [0x1d, 0, 0x26, 0x03, 0x09]),
    row(4_560_000_000, [0x1d, 0, 0x26, 0x03, 0x00]),
    row(6_840_000_000, [0x1d, 0, 0x1c, 0x03, 0x00]),
    row(7_980_000_000, [0x1d, 0, 0x0f, 0x03, 0x00]),
    row(9_120_000_000, [0x1d, 1, 0x0c, 0x75, 0x00]),
    row(10_260_000_000, [0x1d, 1, 0x09, 0x75, 0x00]),
    row(12_540_000_000, [0x3d, 1, 0x08, 0x75, 0x00]),
    row(MAX_TRIO_RATE, [0x1b, 2, 0x07, 0x77, 0x00]),
];
/// Bandwidth of the last row, 6 Gsymbols/s on each trio.
pub const MAX_TRIO_RATE: u64 = 13_680_000_000;

impl Tuning {
    /// The first row whose bandwidth covers `rate`. Linux falls back to the
    /// last row above it; that rate is refused here.
    // linux: cam_csiphy_cphy_data_rate_config()
    pub fn for_rate(board: Board, rate: u64) -> Result<Self> {
        if rate == 0 {
            return Err(Invalid::Rate.into());
        }
        let (_, t) = ROWS
            .into_iter()
            .find(|(limit, _)| rate <= *limit)
            .ok_or(Unsupported::Rate(rate))?;
        let (equalizer, cdr, gain) = match board {
            Board::Reference => (t.equalizer, t.cdr, t.gain),
            Board::InfinitiMain => (0x18, 0x20, 0x65),
            Board::InfinitiTele => (0x26, 0x3f, 0xc7),
        };
        Ok(Self {
            equalizer,
            cdr,
            gain,
            ..t
        })
    }
}

/// `SETTLE_CNT_ADJUSTMENT_OFFSET`.
const SETTLE_OFFSET: u64 = 10;
const NS: u64 = 1_000_000_000;

fn count(ns: u64, timer: u64) -> Option<u16> {
    let ticks = ns.checked_mul(timer)? / NS;
    u16::try_from(ticks.saturating_sub(SETTLE_OFFSET)).ok()
}

/// D-PHY settle count when the sensor's settings leave it out, from the
/// lane rate and the PHY timer clock in Hz.
// linux: cam_csiphy_get_settle_count()
#[must_use]
pub fn dphy_settle(rate: u64, timer: u64) -> Option<u16> {
    count(85 + (6 * NS).checked_div(rate)?, timer).filter(|c| *c <= 0xff)
}

/// C-PHY settle count from the sensor's prepare and preamble times in ns.
// linux: cam_csiphy_get_settle_count()
#[must_use]
pub fn cphy_settle(prepare: u32, preamble: u32, timer: u64) -> Option<u16> {
    count(u64::from(prepare) + u64::from(preamble / 3), timer)
}

/// One sensor on this PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Source {
    /// Lanes, rate and settle count. The C-PHY rate may reach
    /// [`MAX_TRIO_RATE`].
    pub input: Input,
    /// Run the skew calibration (`mipi_flags`), D-PHY only.
    pub skew: bool,
}

/// Delays of the register tables and the reference generator's deadline.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// After asserting reset.
    pub reset: Duration,
    /// `CSIPHY_POLL_TIMEOUT_US`, `CSIPHY_POLL_DELAY_US`.
    pub refgen: Bound,
    /// After selecting the common phase mode.
    pub common: Duration,
    /// After powering a differential lane's front end.
    pub pair: Duration,
    /// After powering a trio's front end.
    pub trio: Duration,
    /// After unmasking the last status bank.
    pub irq: Duration,
    /// After releasing reset.
    pub release: Duration,
}
impl Timeouts {
    /// The third column of the vendor's register tables.
    pub const LINUX: Self = Self {
        reset: us(0x14),
        refgen: Bound::new(ms(10), us(500)),
        common: us(1),
        pair: us(0xd1),
        trio: us(0xd3),
        irq: us(0x64),
        release: us(0x0a),
    };
}

/// One sensor, or two D-PHY sensors sharing the lanes.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Source 0.
    pub first: Source,
    /// Source 1. D-PHY only: the table has no reset release for split C-PHY
    /// or for C-PHY beside D-PHY.
    pub second: Option<Source>,
    /// Analogue tuning.
    pub board: Board,
    /// Diagnostic enables, limited to the implemented bits.
    pub irqs: [u8; 11],
    /// Delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// A single sensor.
    #[must_use]
    pub const fn new(board: Board, first: Source) -> Self {
        Self {
            first,
            second: None,
            board,
            irqs: crate::regs::MASK,
            timeouts: Timeouts::LINUX,
        }
    }

    /// Resolve lanes and tuning before touching the device.
    pub fn plan(&self) -> Result<Plan> {
        if !self.timeouts.refgen.is_paced() {
            return Err(Invalid::Interval.into());
        }
        let split = self.second.is_some();
        let phy = self.first.input.lanes.phy();
        let mut plan = Plan {
            phy,
            split,
            sources: [None; 2],
        };
        let mut owned = 0;
        for (slot, source) in plan.sources.iter_mut().zip([Some(self.first), self.second]) {
            let Some(source) = source else { continue };
            let input = source.input;
            if input.lanes.phy() != phy || (split && phy == Phy::Cphy) {
                return Err(Unsupported::Mixed.into());
            }
            let enable = input.lane_bits(split)?;
            if owned & enable != 0 {
                return Err(Invalid::Mapping(owned & enable).into());
            }
            owned |= enable;
            let tuning = match phy {
                Phy::Cphy => Some(Tuning::for_rate(self.board, input.data_rate)?),
                Phy::Dphy => None,
            };
            *slot = Some(Program {
                source,
                enable,
                tuning,
            });
        }
        Ok(plan)
    }
}

/// One source's resolved program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Program {
    pub(super) source: Source,
    pub(super) enable: u8,
    pub(super) tuning: Option<Tuning>,
}

/// Checked lane ownership and tuning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    pub(super) phy: Phy,
    pub(super) split: bool,
    pub(super) sources: [Option<Program>; 2],
}
impl Plan {
    /// Bitmap of configured sources.
    #[must_use]
    pub fn all(&self) -> u8 {
        u8::from(self.sources[0].is_some()) | (u8::from(self.sources[1].is_some()) << 1)
    }
    /// Lane enables for a set of sources.
    pub fn lanes(&self, active: u8) -> Result<u8> {
        if active & !self.all() != 0 {
            return Err(Invalid::Active(active).into());
        }
        Ok(self
            .sources
            .iter()
            .enumerate()
            .filter(|(i, _)| active & (1 << i) != 0)
            .filter_map(|(_, s)| s.as_ref())
            .fold(0, |bits, s| bits | s.enable))
    }
    /// The rate row of a C-PHY source.
    #[must_use]
    pub fn tuning(&self, source: usize) -> Option<Tuning> {
        self.sources.get(source).copied().flatten()?.tuning
    }
    /// `csiphy_reset_exit_reg_2_4_0`: the code that releases reset.
    #[must_use]
    pub const fn release(&self) -> u32 {
        match (self.phy, self.split) {
            (Phy::Dphy, false) => 2,
            (Phy::Dphy, true) => 0,
            (Phy::Cphy, _) => 0x0e,
        }
    }
}
