//! One TPDM, with a borrowed data set image.
use crate::{
    Basic, Caps, Continuous, Counters, Datasets, Discrete, Fault, Integration, Invalid, Msrs,
    Options, Part, Program, Result, Support, Tenure,
    error::access,
    regs::{
        APB, ENABLE, TPDM_BC_CNTENCLR, TPDM_BC_CNTENSET, TPDM_BC_CR, TPDM_BC_GANG,
        TPDM_BC_INTENCLR, TPDM_BC_INTENSET, TPDM_BC_MSR, TPDM_BC_OVERFLOW, TPDM_BC_SATROLL,
        TPDM_BC_TRIG_HI, TPDM_BC_TRIG_LO, TPDM_CLK_CTRL, TPDM_CMB_CR, TPDM_CMB_MSR, TPDM_CMB_TIER,
        TPDM_CMB_TPMR, TPDM_CMB_TPR, TPDM_CMB_XPMR, TPDM_CMB_XPR, TPDM_DSB_CA_SELECT, TPDM_DSB_CR,
        TPDM_DSB_EDCMR, TPDM_DSB_EDCR, TPDM_DSB_MSR, TPDM_DSB_TIER, TPDM_DSB_TPMR, TPDM_DSB_TPR,
        TPDM_DSB_XPMR, TPDM_DSB_XPR, TPDM_GPR_CR, TPDM_TC_CNTENCLR, TPDM_TC_CNTENSET, TPDM_TC_CR,
        TPDM_TC_INTENCLR, TPDM_TC_INTENSET, TPDM_TC_MSR, TPDM_TC_TRIG_HI, TPDM_TC_TRIG_LO,
        TPDM_TC_TRIG_SEL,
    },
};
use coresight::{
    Component, checked, read,
    regs::{DEVID, PERIPH_ID},
};
use hw::{AmbaId, Barrier, Diag, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapping supplied.
    Attached,
    /// Validating hardware and applying the program.
    Starting,
    /// Selected data sets active.
    Running,
    /// Retry stop before releasing the mapping.
    Failed,
    /// Monitor disabled and claim released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Trace monitor with no retained borrow of the program.
pub struct Controller<M> {
    pub(crate) block: Component<M>,
    integration: Integration,
    msrs: Msrs,
    caps: Option<Caps>,
    datasets: Datasets,
    clock: bool,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Bind the 4 KiB monitor and its integration flags.
    pub fn new(m: M, integration: Integration) -> Self {
        Self {
            block: Component::new(m),
            integration,
            msrs: Msrs::default(),
            caps: None,
            datasets: Datasets::NONE,
            clock: false,
            state: State::Attached,
        }
    }
    /// Count of the mode-specific registers of a [`Part::Second`] monitor,
    /// which has none by default. The first part ignores it.
    pub fn with_msrs(mut self, msrs: Msrs) -> Result<Self> {
        if !msrs.valid() {
            return Err(Invalid::Mode.into());
        }
        self.msrs = msrs;
        Ok(self)
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active data sets, including any still requiring shutdown.
    pub const fn datasets(&self) -> Datasets {
        self.datasets
    }
    /// Identify through the AMBA binding, then use the live PIDR0,
    /// PIDR2 and DEVID for implementation features. linux: tpdm_probe.
    pub fn identify(&self) -> Result<Caps> {
        let m = self.block.regs();
        let id = match self.integration.identity {
            Some(v) => v,
            None => AmbaId::identify(m)?,
        };
        let part = Part::decode(id)?;
        let pid0 = read(m, PERIPH_ID).map_err(access)? as u8;
        let pid2 = read(m, PERIPH_ID.at(2, 4)).map_err(access)? as u8;
        if part == Part::Second {
            return Ok(Caps::second(pid0, pid2, self.msrs));
        }
        let devid = read(m, DEVID).map_err(access)?;
        Ok(Caps::decode(pid0, pid2, devid))
    }
    /// Validate against this revision and program in data set order.
    pub fn start(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        program: &Program<'_>,
    ) -> Result<Caps> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.open(h, program);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    fn open(&mut self, h: &(impl Barrier + ?Sized), p: &Program<'_>) -> Result<Caps> {
        let caps = self.identify()?;
        let options = self.integration.options;
        let selected = p.validate(caps, self.integration)?;
        if caps.part == Part::Second {
            self.block.exclusive().map_err(access)?;
        }
        self.block.claim(h).map_err(access)?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if options.contains(Options::CLOCK) && read(m, TPDM_CLK_CTRL).map_err(access)? & 1 == 0 {
            self.clock = true;
            checked(m, TPDM_CLK_CTRL, 1, 1).map_err(access)?;
        }
        for (set, r) in CONTROLS {
            if selected.intersects(set) && read(m, r).map_err(access)? & ENABLE != 0 {
                return Err(Fault::Busy.into());
            }
        }
        self.datasets = selected;
        self.caps = Some(caps);
        // linux: __tpdm_enable.
        for item in p.general {
            m.write(TPDM_GPR_CR.at(usize::from(item.index), 4), item.value);
        }
        if let Some(b) = p.basic {
            basic(m, caps, b)?;
        }
        if let Some(t) = p.tenure {
            tenure(m, caps, t)?;
        }
        if let Some(d) = p.discrete {
            discrete(m, caps, options, d)?;
        }
        if let Some(c) = p.continuous {
            continuous(m, caps, options, c)?;
        }
        g.verify().map_err(access)?;
        Ok(caps)
    }
    pub(crate) fn active(&self, required: Datasets) -> Result<Caps> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !self.datasets.intersects(required) {
            return Err(Invalid::Dataset.into());
        }
        self.caps.ok_or_else(|| Invalid::State.into())
    }
    /// Stop all requested data sets. A failed launch may already have
    /// enabled an earlier bank. Close it before returning the claim.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        let result = self.close(h);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    fn close(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if !self.datasets.is_empty() || self.clock {
            let g = self.block.access(h).map_err(access)?;
            let m = g.regs();
            for (set, r) in CONTROLS {
                if self.datasets.intersects(set) {
                    let cr = read(m, r).map_err(access)?;
                    checked(m, r, cr & !ENABLE, ENABLE).map_err(access)?;
                }
            }
            if self.clock {
                checked(m, TPDM_CLK_CTRL, 0, 1).map_err(access)?;
                self.clock = false;
            }
            g.verify().map_err(access)?;
            self.datasets = Datasets::NONE;
            self.caps = None;
        }
        self.block.release(h).map_err(access)
    }
}
const CONTROLS: [(Datasets, Reg<u32>); 4] = [
    (Datasets::BC, TPDM_BC_CR),
    (Datasets::TC, TPDM_TC_CR),
    (Datasets::DSB, TPDM_DSB_CR),
    (Datasets::CMB.with(Datasets::MCMB), TPDM_CMB_CR),
];
fn bank(m: &impl Mmio, r: Reg<u32>, words: &[u32]) {
    for (i, &v) in words.iter().enumerate() {
        m.write(r.at(i, 4), v);
    }
}
fn start(m: &impl Mmio, r: Reg<u32>, value: u32, mask: u32) -> Result<()> {
    checked(m, r, value & !ENABLE, mask | ENABLE).map_err(access)?;
    checked(m, r, value | ENABLE, mask | ENABLE).map_err(access)
}
fn counters(
    m: &impl Mmio,
    c: Counters,
    set: Reg<u32>,
    clear: Reg<u32>,
    events: Reg<u32>,
    disable: Reg<u32>,
    mask: u32,
) {
    // Clear stale enables even when this program requests no active units.
    m.write(clear, mask);
    if c.enabled != 0 {
        m.write(set, c.enabled);
    }
    m.write(disable, mask);
    if c.interrupts != 0 {
        m.write(events, c.interrupts);
    }
}
fn basic(m: &impl Mmio, caps: Caps, b: &Basic) -> Result<()> {
    // linux: __tpdm_enable_bc.
    m.write(TPDM_BC_SATROLL, b.saturation);
    counters(
        m,
        b.counters,
        TPDM_BC_CNTENSET,
        TPDM_BC_CNTENCLR,
        TPDM_BC_INTENSET,
        TPDM_BC_INTENCLR,
        u32::MAX,
    );
    for (i, &v) in b
        .trigger
        .iter()
        .take(usize::from(caps.basic_trigger.triggers(caps.basic)))
        .enumerate()
    {
        m.write(TPDM_BC_TRIG_LO.at(i, 4), v as u32);
        m.write(TPDM_BC_TRIG_HI.at(i, 4), (v >> 32) as u32);
    }
    if caps.gang != Support::None {
        m.write(TPDM_BC_GANG, b.gang);
    }
    bank(m, TPDM_BC_OVERFLOW, &b.overflow);
    if caps.revision != 0 {
        bank(m, TPDM_BC_MSR, &b.msr);
    }
    let cr = read(m, TPDM_BC_CR).map_err(access)?;
    start(
        m,
        TPDM_BC_CR,
        (cr & !APB) | (u32::from(b.counters.apb) << 2),
        APB,
    )
}
fn tenure(m: &impl Mmio, caps: Caps, t: &Tenure) -> Result<()> {
    // linux: __tpdm_enable_tc.
    counters(
        m,
        t.counters,
        TPDM_TC_CNTENSET,
        TPDM_TC_CNTENCLR,
        TPDM_TC_INTENSET,
        TPDM_TC_INTENCLR,
        15,
    );
    for (i, v) in t
        .trigger
        .iter()
        .take(usize::from(caps.tenure_trigger.triggers(8)))
        .enumerate()
    {
        m.write(TPDM_TC_TRIG_SEL.at(i, 4), v.select);
        m.write(TPDM_TC_TRIG_LO.at(i, 4), v.value as u32);
        m.write(TPDM_TC_TRIG_HI.at(i, 4), (v.value >> 32) as u32);
    }
    if caps.revision != 0 {
        bank(m, TPDM_TC_MSR, &t.msr);
    }
    let cr = read(m, TPDM_TC_CR).map_err(access)?;
    start(
        m,
        TPDM_TC_CR,
        (cr & !0x14) | (u32::from(t.counters.apb) << 2) | (u32::from(t.saturation) << 4),
        0x14,
    )
}
fn discrete(m: &impl Mmio, caps: Caps, options: Options, d: &Discrete) -> Result<()> {
    // linux: __tpdm_enable_dsb.
    bank(m, TPDM_DSB_EDCR, &d.edge);
    bank(m, TPDM_DSB_EDCMR, &d.edge_mask);
    for i in 0..8 {
        m.write(TPDM_DSB_TPR.at(i, 4), d.pattern[i]);
        m.write(TPDM_DSB_TPMR.at(i, 4), d.mask[i]);
    }
    for i in 0..8 {
        m.write(TPDM_DSB_XPR.at(i, 4), d.trigger[i]);
        m.write(TPDM_DSB_XPMR.at(i, 4), d.trigger_mask[i]);
    }
    let second = caps.part == Part::Second;
    if !second {
        bank(m, TPDM_DSB_CA_SELECT, &d.select);
    }
    let words = &d.msr[..usize::from(caps.msrs.discrete)];
    let ts = read(m, TPDM_DSB_TIER).map_err(access)?;
    checked(m, TPDM_DSB_TIER, d.timestamps(ts), 7).map_err(access)?;
    let late = options.contains(Options::DSB_LATE);
    if !late {
        bank(m, TPDM_DSB_MSR, words);
    }
    let cr = read(m, TPDM_DSB_CR).map_err(access)?;
    let mask = if second { 0x167f } else { 0x1e7f };
    start(m, TPDM_DSB_CR, (d.control(cr)? & mask) | (cr & !mask), mask)?;
    if late {
        bank(m, TPDM_DSB_MSR, words);
    }
    Ok(())
}
fn continuous(m: &impl Mmio, caps: Caps, options: Options, c: &Continuous) -> Result<()> {
    // linux: __tpdm_enable_cmb, __tpdm_enable_mcmb.
    for i in 0..2 {
        for (r, v) in [
            (TPDM_CMB_TPR, c.pattern),
            (TPDM_CMB_TPMR, c.mask),
            (TPDM_CMB_XPR, c.trigger),
            (TPDM_CMB_XPMR, c.trigger_mask),
        ] {
            m.write(r.at(i, 4), (v >> (32 * i)) as u32);
        }
    }
    let ts = read(m, TPDM_CMB_TIER).map_err(access)?;
    checked(m, TPDM_CMB_TIER, c.timestamps(ts), 7).map_err(access)?;
    if c.lanes.is_some() || !options.contains(Options::CMB_SKIP) {
        bank(m, TPDM_CMB_MSR, &c.msr[..usize::from(caps.msrs.continuous)]);
    }
    let cr = read(m, TPDM_CMB_CR).map_err(access)?;
    let mut mask = if c.lanes.is_some() {
        0x001f_ff07
    } else {
        0x307
    };
    if caps.part == Part::Second {
        // linux: tpdm_enable_cmb of SM8850 leaves bits 2, 8 and 9 alone.
        mask &= !0x304;
    }
    start(m, TPDM_CMB_CR, (c.control(cr)? & mask) | (cr & !mask), mask)
}
