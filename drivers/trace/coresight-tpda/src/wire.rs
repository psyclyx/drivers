//! TPDA control and data element encodings.
use crate::{
    Invalid, Result,
    regs::{EN, SHARED},
};
use coresight::{PortError, TraceId};
use hw::AmbaId;

/// Width of basic counter, tenure counter and DSB elements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    /// 32-bit elements.
    Bits32,
    /// 64-bit elements.
    Bits64,
}

/// Continuous multi-bit signal width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Combined {
    /// Eight-bit elements.
    Bits8,
    /// 32-bit elements.
    Bits32,
    /// 64-bit elements.
    Bits64,
}

/// Data set sizes for one aggregator input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// Basic counters.
    pub bc: Option<Width>,
    /// Tenure counters.
    pub tc: Option<Width>,
    /// Discrete single-bit signals.
    pub dsb: Option<Width>,
    /// Continuous multi-bit signals.
    pub cmb: Combined,
}

impl Format {
    /// No counter or DSB size override, 8-bit CMB.
    pub const DEFAULT: Self = Self {
        bc: None,
        tc: None,
        dsb: None,
        cmb: Combined::Bits8,
    };
    /// linux: __tpda_enable_port. Preserve unassigned data set sizes.
    #[must_use]
    pub fn control(self, old: u32, enabled: bool) -> u32 {
        let mut word = (old & !0xcf) | (5 << 1) | ((self.cmb as u32) << 6);
        for (kind, bit) in [(self.bc, 4), (self.tc, 5), (self.dsb, 8)] {
            match kind {
                Some(Width::Bits32) => word &= !(1 << bit),
                Some(Width::Bits64) => word |= 1 << bit,
                None => (),
            }
        }
        if enabled { word | EN } else { word }
    }
}

hw::flags! {
    /// Shared control features. Bit positions match TPDA_CR.
    pub struct Mode(u32){
        /// Include a timestamp in frequency packets.
        FREQ_TS=2,"freq-ts";
        /// Request a frequency packet on trigger.
        TRIG_FREQ=3,"trig-freq";
        /// Timestamp trigger flag packets.
        TRIG_FLAG_TS=4,"trig-flag-ts";
        /// Request asynchronous synchronization on trigger.
        TRIG_ASYNC=5,"trig-async";
        /// CMB channel mode.
        CMB_CHANNEL=20,"cmb-channel";
    }
}
/// ATB output and optional per-port connection information.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Reserved source ID.
    pub id: TraceId,
    /// One format per connected input.
    pub inputs: [Option<Format>; 32],
    /// Trigger and timestamp options.
    pub mode: Mode,
    /// Frequency value and initial frequency request.
    pub frequency: Option<u32>,
    /// Optional firmware-supplied AMBA ID.
    pub identity: Option<AmbaId>,
}

impl Config {
    /// linux: tpda_init_default_data. Assign at least one input.
    #[must_use]
    pub const fn new(id: TraceId) -> Self {
        Self {
            id,
            inputs: [None; 32],
            mode: Mode::FREQ_TS,
            frequency: None,
            identity: None,
        }
    }
    /// Supply an input format by hardware port number.
    pub fn connect(&mut self, port: u8, format: Format) -> Result<()> {
        let slot = self
            .inputs
            .get_mut(usize::from(port))
            .ok_or(Invalid::Port(PortError::Port(port)))?;
        *slot = Some(format);
        Ok(())
    }
    /// Connected port bitmap.
    #[must_use]
    pub fn mask(&self) -> u32 {
        self.inputs
            .iter()
            .enumerate()
            .fold(0, |mask, (i, p)| mask | (u32::from(p.is_some()) << i))
    }
    /// linux: __tpda_enable_pre_port. Clear the secondary ID field.
    pub fn control(&self, old: u32) -> Result<u32> {
        if self.mode.0 & !0x0010_003c != 0 {
            return Err(Invalid::Mode.into());
        }
        Ok((old & !SHARED) | (u32::from(self.id.get()) << 6) | self.mode.0)
    }
}
/// Nonblocking request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flush {
    /// All active inputs.
    All,
    /// A nonempty subset of the active port mask.
    Ports(u32),
}

/// Flush register sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Global flush request.
    pub global: bool,
    /// Per-port requests.
    pub ports: u32,
    /// Raw flush status.
    pub status: u32,
    /// Raw flush error flags.
    pub errors: u32,
}

/// linux: coresight_authstatus_enabled. A disabled implementation
/// in any of the four two-bit authorization fields rejects the device.
#[must_use]
pub fn authorized(auth: u32) -> bool {
    (0..4).all(|i| auth >> (2 * i) & 3 != 2)
}
