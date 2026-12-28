//! A complete proposal in fixed storage. Resolve leaf requests before
//! their parents, then propagate the actual rounded frequencies back down.
use crate::{
    Edit, Error, Fault, Inputs, Invalid, Result, Unsupported,
    hardware::Hardware,
    tree::{Frequency, Kind, Layout, Mode, Rail, Root, Selector, Source},
};
use clock::Demand;
use hw::Mmio;
pub(crate) const COUNT: usize = crate::gcc::CLOCKS.len();
// One slot per root or selector of the largest table, canoe's GCC.
const ROOTS: usize = 51;
const DIVIDERS: usize = 2;
/// No parent chosen: keep the one in hardware.
pub(crate) const ANY: u8 = u8::MAX;
// Client slots retain exact requests. In the dependency workspace
// use 1 for an unquantified gate, below every realizable frequency.
const GATE: u32 = 1;
const CLIENT_GATE: u32 = u32::MAX;
const BAD: Error = Error::Invalid(Invalid::Rate);
/// Firmware enables, critical gates and caller-protected clock sets.
#[derive(Clone, Copy, Default)]
pub(crate) struct Mask([u32; COUNT.div_ceil(32)]);
impl Mask {
    pub(crate) fn set(&mut self, id: u16) {
        self.0[usize::from(id) / 32] |= 1 << (id % 32);
    }
    pub(crate) fn is_empty(&self) -> bool {
        self.0 == [0; COUNT.div_ceil(32)]
    }
    pub(crate) fn contains(&self, id: u16) -> bool {
        self.0[usize::from(id) / 32] & (1 << (id % 32)) != 0
    }
    pub(crate) fn combine(self, other: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] | other.0[i]))
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Setting {
    pub f: Frequency,
    pub dfs: Option<u8>,
    pub duty: (u16, u16),
}
impl Setting {
    pub(crate) const IDLE: Self = Self {
        f: Frequency::XO,
        dfs: None,
        duty: (1, 2),
    };
}
/// The two controller-owned plans are swapped on commit.
pub(crate) struct Plan {
    pub clients: [u32; COUNT],
    pub hz: [u32; COUNT],
    pub settings: [Setting; ROOTS],
    pub dividers: [u32; DIVIDERS],
    pub levels: [u16; Rail::COUNT],
    /// Mux values the consumers asked for, by root slot.
    pub choices: [u8; ROOTS],
}
impl Plan {
    pub(crate) const OFF: Self = Self {
        clients: [0; COUNT],
        hz: [0; COUNT],
        settings: [Setting::IDLE; ROOTS],
        dividers: [2; DIVIDERS],
        levels: [0; Rail::COUNT],
        choices: [ANY; ROOTS],
    };
    pub(crate) fn demand(&self, id: u16) -> Demand {
        match self.clients[usize::from(id)] {
            0 => Demand::Off,
            CLIENT_GATE => Demand::Gate,
            v => Demand::Rate(u64::from(v)),
        }
    }
    pub(crate) fn rate(&self, id: u16) -> u32 {
        self.hz[usize::from(id)]
    }
    pub(crate) fn setting(&self, r: Root) -> Setting {
        self.settings[usize::from(r.slot)]
    }
    /// The divider planned for one writable binding.
    pub(crate) fn divider(&self, block: crate::Block, id: u16) -> u32 {
        self.dividers[slot(block, id)]
    }
    pub(crate) fn choice(&self, slot: u8) -> Option<u8> {
        match self.choices[usize::from(slot)] {
            ANY => None,
            sel => Some(sel),
        }
    }
    fn require(&mut self, id: u16, min: u32) {
        let slot = &mut self.hz[usize::from(id)];
        *slot = (*slot).max(min);
    }
    pub(crate) fn edit(&mut self, hw: &Hardware<impl Mmio>, edits: &[Edit]) -> Result<()> {
        let mut used = Mask::default();
        for e in edits {
            hw.block.clock(e.id)?;
            if used.contains(e.id) {
                return Err(Error::Invalid(Invalid::Owner));
            }
            used.set(e.id);
            self.clients[usize::from(e.id)] = match e.demand {
                Demand::Off => 0,
                Demand::Gate => CLIENT_GATE,
                Demand::Rate(0) => return Err(BAD),
                Demand::Rate(r) if r < u64::from(CLIENT_GATE) => r as u32,
                Demand::Rate(_) => return Err(BAD),
            };
        }
        Ok(())
    }
    fn select(
        hw: &Hardware<impl Mmio>,
        inputs: Inputs,
        r: Root,
        id: u16,
        minimum: u32,
        old: &Self,
        choice: Option<u8>,
    ) -> Result<Setting> {
        let prior = old.setting(r);
        let follow = minimum == GATE;
        let (f, dfs) = if let Some(level) = hw.dfs(r)? {
            if follow {
                (hw.frequency(r, inputs, Some(level))?, Some(level))
            } else {
                let mut found = None;
                for i in 0..8 {
                    let f = hw.frequency(r, inputs, Some(i))?;
                    if f.hz >= minimum
                        && found.is_none_or(|(other, _): (Frequency, u8)| other.hz > f.hz)
                    {
                        found = Some((f, i));
                    }
                }
                let (f, i) = found.ok_or(Error::Unsupported(Unsupported::Rate(id)))?;
                (f, Some(i))
            }
        } else if follow {
            let mut f = if old.rate(id) != 0 && prior.dfs.is_none() {
                prior.f
            } else {
                hw.frequency(r, inputs, None)?
            };
            if let Some(sel) = choice
                && sel != f.sel
            {
                f.sel = sel;
                f.hz = f.output(hw.source(inputs, r.parent(sel)?)?)?;
            }
            (f, None)
        } else {
            let sel = match choice {
                Some(sel) => sel,
                // The only PHY input the Holi muxes have.
                None if !hw.block.profile().canoe => 1,
                None if r.mode == Mode::Table => 0,
                None => hw.programmed(r)?,
            };
            let f = r.select_from(minimum, sel, inputs).map_err(|e| {
                if e == BAD {
                    Error::Unsupported(Unsupported::Rate(id))
                } else {
                    e
                }
            })?;
            (f, None)
        };
        let duty = if old.rate(id) != 0 && prior.f == f {
            prior.duty
        } else {
            (1, 2)
        };
        r.counters(f, duty.0, duty.1)?;
        Ok(Setting { f, dfs, duty })
    }
    // Record an exact parent dependency independently of direct consumer
    // minima.
    fn roots(
        &mut self,
        hw: &Hardware<impl Mmio>,
        inputs: Inputs,
        old: &Self,
        exact: &mut [u32; COUNT],
    ) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Root(r) = d.kind else { continue };
            let req = self.rate(d.id);
            if req == 0 {
                continue;
            }
            if hw.block.managed(d.id) {
                // Its gates may open. The rate is a vote made elsewhere.
                if req > GATE {
                    return Err(Error::Unsupported(Unsupported::Managed(d.id)));
                }
                continue;
            }
            let chosen = self.choice(r.slot);
            let choice = Self::select(hw, inputs, r, d.id, req, old, chosen)?;
            let f = choice.f;
            match r.parent(f.sel)? {
                Source::Input(src) => {
                    let actual = f.output(inputs.rate(src)?)?;
                    if actual.abs_diff(f.hz) > 500 {
                        return Err(Error::Invalid(Invalid::Input));
                    }
                }
                Source::Local(idx) => {
                    let (parent, div) = match hw.block.clock(idx)?.kind {
                        Kind::Pll(_) => (idx, 1),
                        Kind::Post(p) => {
                            let divisor = hw.post_div(p)?;
                            if req != GATE && divisor != u32::from(p.div) {
                                return Err(Error::Device(Fault::Divider));
                            }
                            self.require(idx, GATE);
                            (p.parent, divisor)
                        }
                        _ => return Err(Error::Device(Fault::Parent)),
                    };
                    let Kind::Pll(pll) = hw.block.clock(parent)?.kind else {
                        return Err(Error::Device(Fault::Parent));
                    };
                    let needed = if req == GATE || choice.dfs.is_some() {
                        if old.rate(parent) > GATE {
                            old.rate(parent)
                        } else {
                            hw.pll_rate(pll)?
                        }
                    } else if r.propagate && pll.variable {
                        f.parent_rate()?.checked_mul(div).ok_or(BAD)?
                    } else {
                        pll.nominal
                    };
                    // The label of the Pongo output assumes a faster sleep
                    // clock than the board's.
                    if !matches!(pll.layout, Layout::Pongo(_))
                        && f.output(needed.div_ceil(div))?.abs_diff(f.hz) > 500
                    {
                        return Err(Error::Invalid(Invalid::Conflict));
                    }
                    let target = &mut exact[usize::from(parent)];
                    if *target != 0 && target.abs_diff(needed) > 500 {
                        return Err(Error::Invalid(Invalid::Conflict));
                    }
                    *target = (*target).max(needed);
                    self.require(parent, GATE);
                }
            }
            self.hz[usize::from(d.id)] = f.hz;
            self.settings[usize::from(r.slot)] = choice;
        }
        Ok(())
    }
    fn parents(&mut self, hw: &Hardware<impl Mmio>, exact: &[u32; COUNT]) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Post(p) = d.kind else { continue };
            let min = self.rate(d.id);
            if min > 0 {
                let div = hw.post_div(p)?;
                self.require(p.parent, scaled(min, div)?);
            }
        }
        for d in hw.block.clocks() {
            let Kind::Pll(p) = d.kind else { continue };
            let min = self.rate(d.id);
            if min == 0 {
                continue;
            }
            if let Layout::Pongo(_) = p.layout {
                self.hz[usize::from(d.id)] = p.nominal;
                continue;
            }
            let required = exact[usize::from(d.id)];
            let hz = if required != 0 {
                if min > required {
                    return Err(Error::Invalid(Invalid::Conflict));
                }
                required
            } else if min == GATE || !p.variable {
                let current = hw.pll_rate(p)?;
                let rounded = if current.abs_diff(p.nominal) <= 500 {
                    p.nominal
                } else {
                    current
                };
                if rounded < min {
                    return Err(Error::Unsupported(Unsupported::Rate(d.id)));
                }
                rounded
            } else {
                min
            };
            if p.variable {
                p.multiplier(hz)?;
            } else if hw.pll_rate(p)?.abs_diff(hz) > 500 {
                return Err(Error::Device(Fault::Pll));
            }
            self.hz[usize::from(d.id)] = hz;
        }
        Ok(())
    }
    /// A chosen input holds. Otherwise a rate takes the nearest input and a
    /// gate leaves the mux as it is.
    fn selectors(&mut self, hw: &Hardware<impl Mmio>, inputs: Inputs, old: &Self) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Mux(s) = d.kind else { continue };
            let req = self.rate(d.id);
            if req == 0 {
                continue;
            }
            let at = usize::from(s.slot);
            let sel = match self.choice(s.slot) {
                Some(sel) => sel,
                None if req > GATE => nearest(s, inputs, req).ok_or(BAD)?,
                None if old.rate(d.id) != 0 => old.settings[at].f.sel,
                None => hw.chosen(s)?,
            };
            let Source::Input(input) = s.parent(sel)? else {
                return Err(Error::Device(Fault::Parent));
            };
            let hz = match inputs.rate(input) {
                Ok(hz) => hz,
                Err(_) if req == GATE => GATE,
                Err(e) => return Err(e),
            };
            self.hz[usize::from(d.id)] = hz;
            self.settings[at].f = Frequency::new(hz, sel, 1, 0, 0);
        }
        Ok(())
    }
    fn propagate(
        &mut self,
        hw: &Hardware<impl Mmio>,
        inputs: Inputs,
        old: &Self,
        held: Mask,
    ) -> Result<()> {
        for d in hw.block.clocks() {
            if held.contains(d.id) {
                self.require(d.id, GATE);
            }
            if let Kind::Branch(g) = d.kind {
                let min = self.rate(d.id);
                if let Some(parent) = g.parent {
                    self.require(parent, min);
                } else if min > GATE {
                    return Err(Error::Unsupported(Unsupported::Gate(d.id)));
                }
            }
        }
        for d in hw.block.clocks() {
            let Kind::Divider(div) = d.kind else { continue };
            let req = self.rate(d.id);
            if req == 0 {
                continue;
            }
            let divider = if div.read_only {
                hw.divisor(div)?
            } else {
                let at = slot(hw.block, d.id);
                self.dividers[at] = if req == GATE {
                    hw.divisor(div)?
                } else {
                    // A root may be about to change along with its divider.
                    let parent = match hw.block.clock(div.parent)?.kind {
                        Kind::Root(_) if self.rate(div.parent) > GATE => self.rate(div.parent),
                        Kind::Root(_) if old.rate(div.parent) > GATE => old.rate(div.parent),
                        _ => hw.rate(div.parent, inputs)?,
                    };
                    (parent / req).clamp(1, 1 << div.width)
                };
                self.dividers[at]
            };
            self.require(div.parent, scaled(req, divider)?);
        }
        Ok(())
    }
    fn round(&mut self, hw: &Hardware<impl Mmio>) -> Result<()> {
        for d in hw.block.clocks() {
            if self.rate(d.id) == 0 {
                continue;
            }
            let hz = match d.kind {
                Kind::Post(p) => self.rate(p.parent).div_ceil(hw.post_div(p)?),
                Kind::Divider(div) => {
                    let divisor = if div.read_only {
                        hw.divisor(div)?
                    } else {
                        self.divider(hw.block, d.id)
                    };
                    self.rate(div.parent).div_ceil(divisor)
                }
                _ => continue,
            };
            self.hz[usize::from(d.id)] = hz;
        }
        for d in hw.block.clocks() {
            if self.rate(d.id) == 0 {
                continue;
            }
            if let Kind::Branch(g) = d.kind
                && let Some(parent) = g.parent
            {
                self.hz[usize::from(d.id)] = self.rate(parent);
            }
            if hw.block.managed(d.id) {
                // The resource manager raises the rails with the clock.
                continue;
            }
            let hz = self.rate(d.id);
            let want = d
                .limits
                .select(hz)
                .ok_or(Error::Unsupported(Unsupported::Rate(d.id)))?;
            for rail in d.limits.rails() {
                let level = &mut self.levels[rail as usize];
                *level = (*level).max(want);
            }
        }
        Ok(())
    }
    pub(crate) fn resolve(
        &mut self,
        hw: &Hardware<impl Mmio>,
        inputs: Inputs,
        old: &Self,
        held: Mask,
    ) -> Result<()> {
        for (slot, &raw) in self.hz.iter_mut().zip(&self.clients) {
            *slot = match raw {
                0 => 0,
                CLIENT_GATE => GATE,
                hz => hz.max(2),
            };
        }
        self.settings.fill(Setting::IDLE);
        self.dividers = old.dividers;
        self.levels = [0; Rail::COUNT];
        for (d, &hz) in hw.block.clocks().iter().zip(&self.hz) {
            // Only a root of the resource manager has gates to open here.
            if hz != 0 && hw.block.managed(d.id) && !matches!(d.kind, Kind::Root(_)) {
                return Err(Error::Unsupported(Unsupported::Managed(d.id)));
            }
        }
        self.propagate(hw, inputs, old, held)?;
        self.selectors(hw, inputs, old)?;
        let mut exact = [0; COUNT];
        self.roots(hw, inputs, old, &mut exact)?;
        self.parents(hw, &exact)?;
        self.round(hw)
    }
}
/// Where the plan keeps a writable divider: their order in the table.
fn slot(block: crate::Block, id: u16) -> usize {
    let writable = |d: &&crate::tree::Descriptor| match d.kind {
        Kind::Divider(v) => !v.read_only && d.id < id,
        _ => false,
    };
    block.clocks().iter().filter(writable).count()
}
/// linux: __clk_mux_determine_rate_closest().
fn nearest(s: Selector, inputs: Inputs, hz: u32) -> Option<u8> {
    let rate = |source| match source {
        Source::Input(input) => inputs.rate(input).ok(),
        Source::Local(_) => None,
    };
    s.mux
        .iter()
        .filter_map(|m| Some((m.0, rate(m.1)?.abs_diff(hz))))
        .min_by_key(|m| m.1)
        .map(|m| m.0)
}
fn scaled(hz: u32, div: u32) -> Result<u32> {
    if hz <= GATE {
        Ok(hz)
    } else {
        hz.checked_mul(div).ok_or(BAD)
    }
}
