//! Hardware capability and counter selectors. linux: tpdm_probe.
use crate::{Invalid, Result, Unsupported};
use hw::{AmbaId, Bits};

hw::flags! {
    /// PIDR0 data set bitmap.
    pub struct Datasets(u8){
        /// Implementation-defined signals.
        IMPLDEF=0,"impldef";
        /// Discrete single-bit.
        DSB=1,"dsb";
        /// Continuous multi-bit.
        CMB=2,"cmb";
        /// Tenure counts.
        TC=3,"tc";
        /// Basic counts.
        BC=4,"bc";
        /// General-purpose registers.
        GPR=5,"gpr";
        /// Multi-lane CMB.
        MCMB=6,"mcmb";
    }
}
hw::flags! {
    /// Integration features supplied with the resource.
    pub struct Options(u8){
        /// Explicit clock register at offset 0x220.
        CLOCK=0,"clk-enable";
        /// Program DSB MSRs after enabling the data set.
        DSB_LATE=1,"msr-fix-req";
        /// Do not access the single-lane CMB MSR bank.
        CMB_SKIP=2,"cmb-msr-skip";
    }
}
/// Fixed wiring of one monitor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Integration {
    /// Firmware-assigned AMBA identity when PIDR0 contains a variable data set mask.
    pub identity: Option<AmbaId>,
    /// Integration flags.
    pub options: Options,
}

/// Generation of the monitor, from its AMBA part number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// Part `b968`, as in SM4350.
    First,
    /// Part `f0e`, as in SM8850. Linux drives only the discrete and
    /// continuous data sets, and never touches the claim tags.
    Second,
}

impl Part {
    /// linux: tpdm_ids, of both generations. PIDR0 holds the data sets of
    /// the second.
    pub fn decode(id: AmbaId) -> Result<Self> {
        if id.matches(0x0003_b968, 0x0003_ffff) {
            Ok(Self::First)
        } else if id.matches(0x000f_0e00, 0x000f_ff00) {
            Ok(Self::Second)
        } else {
            Err(Unsupported::Identity.into())
        }
    }
}

/// Implemented mode-specific registers of each data set.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Msrs {
    /// Discrete words, at most 32. Devicetree `qcom,dsb-msrs-num`.
    pub discrete: u8,
    /// Continuous words, at most 32. Devicetree `qcom,cmb-msrs-num`.
    pub continuous: u8,
}

impl Msrs {
    /// linux: TPDM_DSB_MAX_MSR and TPDM_CMB_MAX_MSR.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.discrete <= 32 && self.continuous <= 32
    }
}

/// Optional trigger and ganging resources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Support {
    /// All implemented counters or trigger slots.
    Full,
    /// Reduced hardware resources.
    Partial,
    /// Facility absent.
    None,
}

impl Support {
    /// Decode the two-bit DEVID field, treating reserved encodings as absent.
    #[must_use]
    pub const fn decode(field: u32) -> Self {
        match field & 3 {
            0 => Self::Full,
            1 => Self::Partial,
            _ => Self::None,
        }
    }
    /// Number of programmable trigger words.
    #[must_use]
    pub const fn triggers(self, full: u8) -> u8 {
        match self {
            Self::Full => full,
            Self::Partial => 1,
            Self::None => 0,
        }
    }
}
/// Monitor capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Register generation.
    pub part: Part,
    /// Mode-specific registers of the discrete and continuous data sets.
    pub msrs: Msrs,
    /// PIDR2 revision.
    pub revision: u8,
    /// PIDR0 data set flags.
    pub datasets: Datasets,
    /// Basic count units.
    pub basic: u8,
    /// Tenure count units.
    pub tenure: u8,
    /// Basic counter trigger support.
    pub basic_trigger: Support,
    /// Tenure trigger support.
    pub tenure_trigger: Support,
    /// Ganging capability.
    pub gang: Support,
}

impl Caps {
    /// linux: tpdm_probe. Counter counts are encoded as count minus one.
    #[must_use]
    pub const fn decode(pid0: u8, pid2: u8, devid: u32) -> Self {
        let revision = pid2 >> 4;
        Self {
            part: Part::First,
            msrs: if revision == 0 {
                Msrs {
                    discrete: 0,
                    continuous: 0,
                }
            } else {
                Msrs {
                    discrete: 32,
                    continuous: 128,
                }
            },
            revision,
            datasets: Datasets(pid0 & 0x7f),
            basic: ((devid >> 6) & 31) as u8 + 1,
            tenure: ((devid >> 4) & 3) as u8 + 1,
            basic_trigger: Support::decode(devid >> 25),
            tenure_trigger: Support::decode(devid >> 27),
            gang: Support::decode(devid >> 23),
        }
    }
    /// Capabilities of [`Part::Second`]. The register counts come from the
    /// firmware description, whatever the revision. linux: tpdm_datasets_setup
    /// and tpdm_probe of SM8850.
    #[must_use]
    pub const fn second(pid0: u8, pid2: u8, msrs: Msrs) -> Self {
        let mut caps = Self::decode(pid0, pid2, 0);
        caps.part = Part::Second;
        caps.msrs = msrs;
        caps.datasets = Datasets(pid0 & 0x46);
        caps
    }
    /// Implemented count mask.
    #[must_use]
    pub fn mask(self, bank: Bank) -> u32 {
        u32::low_mask(u32::from(match bank {
            Bank::Basic => self.basic,
            Bank::Tenure => self.tenure,
        }))
    }
}
/// Counter data set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bank {
    /// Basic counts.
    Basic,
    /// Tenure counts.
    Tenure,
}

impl Bank {
    /// Required PIDR0 feature.
    #[must_use]
    pub const fn dataset(self) -> Datasets {
        match self {
            Self::Basic => Datasets::BC,
            Self::Tenure => Datasets::TC,
        }
    }
}
/// Counter selector and optional tenure metric field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selector {
    /// Basic counter index.
    Basic(u8),
    /// Tenure count unit and its implementation-defined low selector bits.
    Tenure {
        /// Count unit.
        unit: u8,
        /// Low eleven selector bits.
        metric: u16,
    },
}
impl Selector {
    /// linux: bc_count_val_lo_store, tc_count_val_lo_store.
    pub fn encode(self, caps: Caps) -> Result<(Bank, u8, u32)> {
        match self {
            Self::Basic(n) if n < caps.basic && n < 32 => Ok((Bank::Basic, n, u32::from(n))),
            Self::Tenure { unit, metric } if unit < caps.tenure && unit < 4 && metric < 2048 => {
                Ok((
                    Bank::Tenure,
                    unit,
                    u32::from(unit) << 11 | u32::from(metric),
                ))
            }
            _ => Err(Invalid::Counter.into()),
        }
    }
}
/// Hardware overflow status words.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Overflow {
    /// Basic counts.
    pub basic: u32,
    /// General-purpose tenure counts.
    pub tenure: u32,
    /// Implementation-specific tenure counts.
    pub implementation: u32,
}

/// APB read selection for CMB or MCMB, using lane bits 3 through 1.
pub fn cmb_selector(multi: bool, lane: u8, high: bool) -> Result<u32> {
    if lane >= 8 || !multi && lane != 0 {
        return Err(Invalid::Lane.into());
    }
    Ok(u32::from(lane) << 1 | u32::from(high))
}
