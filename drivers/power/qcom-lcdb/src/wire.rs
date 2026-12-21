//! Piecewise bias DACs and boost headroom.
//! linux: qpnp_lcdb_set_voltage, qpnp_lcdb_get_voltage, qpnp_lcdb_set_bst_voltage.
use crate::{
    Invalid, Result,
    regs::{
        BST_OUTPUT_VOLTAGE_MASK, EN_NCP_VOUT_SYMMETRY_BIT, LDO_VREG_OK_BIT, NCP_VREG_OK_BIT,
        SC_ERROR_RT_STS_BIT, SET_OUTPUT_VOLTAGE_MASK, VREG_OK_RT_STS_BIT,
    },
};
use regulator::{LinearRange, Selection};
/// The first ten selectors span 4.0 to 4.9 V, then the step halves.
pub const BIAS: [LinearRange; 2] = [
    LinearRange::new(4_000_000, 0, 9, 100_000),
    LinearRange::new(4_950_000, 10, 31, 50_000),
];
/// The boost has a separate 25 mV step.
pub const BOOST: LinearRange = LinearRange::new(4_700_000, 0, 63, 25_000);
/// Highest boost voltage.
pub const MAX_BOOST: u32 = 6_275_000;
/// One software ramp step.
pub const STEP: u32 = 500_000;
/// Initial voltage cap during startup.
pub const START: u32 = 4_500_000;
/// Output polarity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// Positive rail.
    Ldo,
    /// Negative rail.
    Ncp,
}

/// Select the lowest representable voltage magnitude in the interval.
pub fn output(min_uv: u32, max_uv: u32) -> Option<Selection> {
    BIAS[0]
        .map(min_uv, max_uv)
        .or_else(|| BIAS[1].map(min_uv, max_uv))
}
/// Decode the five-bit field on either bias rail.
pub const fn bias_uv(raw: u8) -> u32 {
    let n = (raw & SET_OUTPUT_VOLTAGE_MASK) as u32;
    if n < 10 {
        4_000_000 + 100_000 * n
    } else {
        4_950_000 + 50_000 * (n - 10)
    }
}
/// Two requested setpoints in µV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outputs {
    /// Positive bias.
    pub ldo: u32,
    /// Absolute value of negative bias.
    pub ncp: u32,
}

impl Outputs {
    /// Initial stepped startup values.
    pub fn start(self) -> Self {
        Self {
            ldo: self.ldo.min(START),
            ncp: self.ncp.min(START),
        }
    }
    /// One bounded step in either direction. Round down-steps upward at
    /// the change of DAC pitch so neither rail moves by more than 500 mV.
    pub fn step(self, target: Self) -> Result<Self> {
        let advance = |old: u32, new: u32| {
            let uv = new.clamp(old.saturating_sub(STEP), old.saturating_add(STEP));
            output(uv, old.max(new))
                .map(|v| v.uv)
                .ok_or(Invalid::Voltage)
        };
        Ok(Self {
            ldo: advance(self.ldo, target.ldo)?,
            ncp: advance(self.ncp, target.ncp)?,
        })
    }
    /// Compute the minimum boost voltage for this output pair.
    pub fn voltages(self, headroom_uv: u32) -> Result<Voltages> {
        let needed = self
            .ldo
            .max(self.ncp)
            .checked_add(headroom_uv)
            .ok_or(Invalid::Voltage)?;
        let boost = BOOST.map(needed, MAX_BOOST).ok_or(Invalid::Voltage)?.uv;
        let values = Voltages {
            outputs: self,
            boost,
        };
        values.codes()?;
        Ok(values)
    }
}
/// Complete converter setpoints in µV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Voltages {
    /// Bias setpoints.
    pub outputs: Outputs,
    /// Boost output.
    pub boost: u32,
}

impl Voltages {
    /// Decode BST, LDO and NCP, observing hardware symmetry.
    pub const fn decode(bst: u8, ldo: u8, ncp: u8) -> Self {
        let boost = 4_700_000 + (bst & BST_OUTPUT_VOLTAGE_MASK) as u32 * 25_000;
        let ldo = bias_uv(ldo);
        let ncp = if ncp & EN_NCP_VOUT_SYMMETRY_BIT != 0 {
            ldo
        } else {
            bias_uv(ncp)
        };
        Self {
            boost,
            outputs: Outputs { ldo, ncp },
        }
    }
    /// Exact selector codes in BST, LDO and NCP order.
    pub fn codes(self) -> Result<[u8; 3]> {
        let exact = |uv| {
            output(uv, uv)
                .map(|s| s.selector as u8)
                .ok_or(Invalid::Voltage)
        };
        Ok([
            BOOST.exact(self.boost).ok_or(Invalid::Voltage)? as u8,
            exact(self.outputs.ldo)?,
            exact(self.outputs.ncp)?,
        ])
    }
}
/// Output and fault snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Bias outputs in regulation.
    pub ready: bool,
    /// Active short-circuit signal.
    pub short: bool,
    /// Positive bias in regulation.
    pub ldo_ready: bool,
    /// Negative bias in regulation.
    pub ncp_ready: bool,
    /// STS1 through STS6.
    pub raw: [u8; 6],
}

impl Status {
    /// Decode live interrupt and status bytes.
    pub const fn decode(rt: u8, raw: [u8; 6]) -> Self {
        Self {
            ready: rt & VREG_OK_RT_STS_BIT != 0,
            short: rt & SC_ERROR_RT_STS_BIT != 0,
            ldo_ready: raw[2] & LDO_VREG_OK_BIT != 0,
            ncp_ready: raw[3] & NCP_VREG_OK_BIT != 0,
            raw,
        }
    }
}
