//! Borrowed data set programming and validation.
use crate::{
    Bank, Caps, Datasets, Integration, Invalid, Options, Part, Result, Support, Unsupported,
};
/// One explicitly assigned general-purpose register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct General {
    /// Register number, below 160.
    pub index: u8,
    /// Data word.
    pub value: u32,
}

/// Counter enable and retrieval policy.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// Enabled units.
    pub enabled: u32,
    /// Enable mask for routed overflow events.
    pub interrupts: u32,
    /// Retrieve using the APB shadow registers.
    pub apb: bool,
}

/// Basic count configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Basic {
    /// Capture controls.
    pub counters: Counters,
    /// Saturation instead of rollover, by unit.
    pub saturation: u32,
    /// Trigger values indexed by counter.
    pub trigger: [u64; 32],
    /// Ganging controls.
    pub gang: u32,
    /// Overflow values.
    pub overflow: [u32; 6],
    /// Mode-specific register image.
    pub msr: [u32; 4],
}

/// Tenure trigger.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trigger {
    /// Trigger selector.
    pub select: u32,
    /// Comparison value.
    pub value: u64,
}

/// Tenure count configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Tenure {
    /// Capture controls.
    pub counters: Counters,
    /// Select saturation for all units.
    pub saturation: bool,
    /// Trigger comparators.
    pub trigger: [Trigger; 8],
    /// Mode-specific register image.
    pub msr: [u32; 6],
}

/// Discrete single-bit signal controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Discrete {
    /// Cycle accuracy selector.
    pub cycle: u8,
    /// Performance mode.
    pub performance: bool,
    /// High-performance byte selection.
    pub byte: u8,
    /// Two-bit edge fields, values zero through two.
    pub edge: [u32; 16],
    /// One edge mask bit per input.
    pub edge_mask: [u32; 8],
    /// Timestamp pattern.
    pub pattern: [u32; 8],
    /// Timestamp mask.
    pub mask: [u32; 8],
    /// Trigger pattern.
    pub trigger: [u32; 8],
    /// Trigger mask.
    pub trigger_mask: [u32; 8],
    /// Timestamp a pattern match.
    pub pattern_timestamp: bool,
    /// Select the alternate pattern type.
    pub pattern_type: bool,
    /// Timestamp a trigger.
    pub trigger_timestamp: bool,
    /// Select the alternate trigger type.
    pub trigger_type: bool,
    /// Cycle-accurate input selection.
    pub select: [u32; 8],
    /// Mode-specific register image.
    pub msr: [u32; 32],
}

impl Default for Discrete {
    fn default() -> Self {
        Self {
            cycle: 0,
            performance: false,
            byte: 0,
            edge: [0; 16],
            edge_mask: [0; 8],
            pattern: [0; 8],
            mask: [0; 8],
            trigger: [0; 8],
            trigger_mask: [0; 8],
            pattern_timestamp: false,
            pattern_type: false,
            trigger_timestamp: true,
            trigger_type: false,
            select: [0; 8],
            msr: [0; 32],
        }
    }
}
impl Discrete {
    /// Update a closed range of signal lines. linux: dsb_edge_ctrl_store,
    /// dsb_edge_ctrl_mask_store and dsb_select_val_store.
    pub fn lines(&mut self, first: u8, last: u8, edge: u8, mask: bool, select: bool) -> Result<()> {
        if first > last || edge > 2 {
            return Err(Invalid::Range.into());
        }
        for index in usize::from(first)..=usize::from(last) {
            let shift = (index % 16) * 2;
            let slot = &mut self.edge[index / 16];
            *slot = (*slot & !(3 << shift)) | (u32::from(edge) << shift);
            let bit = 1 << (index % 32);
            let slot = &mut self.edge_mask[index / 32];
            *slot = if mask { *slot | bit } else { *slot & !bit };
            let slot = &mut self.select[index / 32];
            *slot = if select { *slot | bit } else { *slot & !bit };
        }
        Ok(())
    }
    /// Program DSB_CR excluding enable. linux: __tpdm_enable_dsb.
    pub fn control(&self, old: u32) -> Result<u32> {
        if self.cycle > 7 || self.byte > 31 {
            return Err(Invalid::Mode.into());
        }
        Ok((old & !0x1e7f)
            | (u32::from(self.trigger_type) << 12)
            | (u32::from(self.cycle) << 9)
            | (u32::from(self.byte) << 2)
            | (u32::from(self.performance) << 1))
    }
    /// Timestamp insertion controls. Preserve the pattern type while disabled.
    #[must_use]
    pub fn timestamps(&self, old: u32) -> u32 {
        let mut v = (old & !3)
            | u32::from(self.pattern_timestamp)
            | (u32::from(self.trigger_timestamp) << 1);
        if self.pattern_timestamp {
            v = (v & !4) | (u32::from(self.pattern_type) << 2);
        }
        v
    }
}
/// Multi-lane continuous signal routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lanes {
    /// Active lane bitmap.
    pub select: u8,
    /// Trigger lane below eight.
    pub trigger: u8,
}

/// Continuous multi-bit data set, single or multi-lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Continuous {
    /// Alternate collection mode.
    pub trace_mode: bool,
    /// Two-bit cycle accuracy selector.
    pub cycle: u8,
    /// Timestamp match value.
    pub pattern: u64,
    /// Timestamp match mask.
    pub mask: u64,
    /// Trigger match value.
    pub trigger: u64,
    /// Trigger match mask.
    pub trigger_mask: u64,
    /// Timestamp pattern matches.
    pub pattern_timestamp: bool,
    /// Timestamp triggers.
    pub trigger_timestamp: bool,
    /// Timestamp all packets.
    pub all: bool,
    /// Select MCMB instead of CMB.
    pub lanes: Option<Lanes>,
    /// Mode-specific register image.
    pub msr: [u32; 128],
}

impl Default for Continuous {
    fn default() -> Self {
        Self {
            trace_mode: false,
            cycle: 0,
            pattern: 0,
            mask: 0,
            trigger: 0,
            trigger_mask: 0,
            pattern_timestamp: false,
            trigger_timestamp: true,
            all: false,
            lanes: None,
            msr: [0; 128],
        }
    }
}
impl Continuous {
    /// Program CMB_CR excluding enable. linux: __tpdm_enable_cmb,
    /// __tpdm_enable_mcmb.
    pub fn control(&self, old: u32) -> Result<u32> {
        if self.cycle > 3 {
            return Err(Invalid::Mode.into());
        }
        let mut v =
            (old & !0x307) | (u32::from(self.trace_mode) << 1) | (u32::from(self.cycle) << 8);
        if let Some(l) = self.lanes {
            if l.trigger >= 8 {
                return Err(Invalid::Lane.into());
            }
            v = (v & !0x001f_fc00) | (u32::from(l.trigger) << 18) | (u32::from(l.select) << 10);
        }
        Ok(v)
    }
    /// Program CMB_TIER.
    #[must_use]
    pub fn timestamps(&self, old: u32) -> u32 {
        (old & !7)
            | u32::from(self.pattern_timestamp)
            | (u32::from(self.trigger_timestamp) << 1)
            | (u32::from(self.all) << 2)
    }
}
/// A launch borrows the data set image only while programming it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Program<'a> {
    /// Explicit general-purpose assignments.
    pub general: &'a [General],
    /// Basic count bank.
    pub basic: Option<&'a Basic>,
    /// Tenure count bank.
    pub tenure: Option<&'a Tenure>,
    /// Discrete signals.
    pub discrete: Option<&'a Discrete>,
    /// Single or multi-lane signal collection.
    pub continuous: Option<&'a Continuous>,
}
fn msr(values: &[u32], count: usize) -> Result<()> {
    if values.iter().skip(count).any(|v| *v != 0) {
        return Err(Unsupported::Msr.into());
    }
    Ok(())
}
impl Program<'_> {
    /// Active PIDR0 feature bits.
    #[must_use]
    pub fn datasets(&self) -> Datasets {
        let mut mask = Datasets::NONE;
        if !self.general.is_empty() {
            mask |= Datasets::GPR;
        }
        if self.basic.is_some() {
            mask |= Datasets::BC;
        }
        if self.tenure.is_some() {
            mask |= Datasets::TC;
        }
        if self.discrete.is_some() {
            mask |= Datasets::DSB;
        }
        if let Some(c) = self.continuous {
            mask |= if c.lanes.is_some() {
                Datasets::MCMB
            } else {
                Datasets::CMB
            };
        }
        mask
    }
    /// Reject unsupported fields before claiming or programming hardware.
    pub fn validate(&self, caps: Caps, io: Integration) -> Result<Datasets> {
        let selected = self.datasets();
        if io.options.0 & !7 != 0 {
            return Err(Invalid::Mode.into());
        }
        if selected.is_empty() {
            return Err(Invalid::Dataset.into());
        }
        if !caps.datasets.contains(selected) {
            return Err(Unsupported::Dataset.into());
        }
        let mut dirty = [0u32; 5];
        for g in self.general {
            let i = usize::from(g.index) / 32;
            let bit = 1u32 << (g.index % 32);
            if g.index >= 160
                || g.index == 136 && io.options.contains(Options::CLOCK)
                || dirty[i] & bit != 0
            {
                return Err(Invalid::Register(g.index).into());
            }
            dirty[i] |= bit;
        }
        let words = |n: usize| if caps.revision != 0 { n } else { 0 };
        let second = caps.part == Part::Second;
        if second && io.options != Options::NONE {
            return Err(Invalid::Mode.into());
        }
        if let Some(b) = self.basic {
            if (b.counters.enabled | b.counters.interrupts | b.saturation | b.gang)
                & !caps.mask(Bank::Basic)
                != 0
            {
                return Err(Invalid::Counter.into());
            }
            if b.gang != 0 && caps.gang == Support::None {
                return Err(Unsupported::Ganging.into());
            }
            let count = caps.basic_trigger.triggers(caps.basic);
            if b.trigger.iter().skip(usize::from(count)).any(|v| *v != 0) {
                return Err(Invalid::Trigger.into());
            }
            msr(&b.msr, words(4))?;
        }
        if let Some(t) = self.tenure {
            if (t.counters.enabled | t.counters.interrupts) & !caps.mask(Bank::Tenure) != 0 {
                return Err(Invalid::Counter.into());
            }
            let count = caps.tenure_trigger.triggers(8);
            if t.trigger
                .iter()
                .skip(usize::from(count))
                .any(|v| *v != Trigger::default())
            {
                return Err(Invalid::Trigger.into());
            }
            msr(&t.msr, words(6))?;
        }
        if let Some(d) = self.discrete {
            d.control(0)?;
            if d.edge
                .iter()
                .any(|word| word & (word >> 1) & 0x5555_5555 != 0)
            {
                return Err(Invalid::Range.into());
            }
            // Two bits of test mode, and no selection of cycle-accurate inputs.
            if second && (d.cycle > 3 || d.select != [0; 8]) {
                return Err(Unsupported::Register.into());
            }
            msr(&d.msr, usize::from(caps.msrs.discrete))?;
        }
        if let Some(c) = self.continuous {
            c.control(0)?;
            if second && c.cycle != 0 {
                return Err(Unsupported::Register.into());
            }
            let skip = c.lanes.is_none() && io.options.contains(Options::CMB_SKIP);
            let count = if skip { 0 } else { caps.msrs.continuous };
            msr(&c.msr, usize::from(count))?;
        }
        Ok(selected)
    }
}
