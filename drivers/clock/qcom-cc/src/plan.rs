//! A complete proposal in fixed storage. Resolve leaf requests before
//! their parents, then propagate the actual rounded frequencies back down.
use crate::{
    Edit, Error, Fault, Inputs, Invalid, Result, Unsupported,
    hardware::Hardware,
    tree::{Frequency, Kind, Root, Source},
};
use clock::Demand;
use hw::Mmio;
pub(crate) const COUNT: usize = crate::gcc::CLOCKS.len();
const ROOTS: usize = 50;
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
    pub display_divisor: u32,
    pub levels: [u16; 2],
}
impl Plan {
    pub(crate) const OFF: Self = Self {
        clients: [0; COUNT],
        hz: [0; COUNT],
        settings: [Setting::IDLE; ROOTS],
        display_divisor: 2,
        levels: [0, 0],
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
            if old.rate(id) != 0 && prior.dfs.is_none() {
                (prior.f, None)
            } else {
                (hw.frequency(r, inputs, None)?, None)
            }
        } else {
            let f = r.select(minimum, inputs).map_err(|e| {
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
        f.counters(r.mnd, duty.0, duty.1)?;
        Ok(Setting { f, dfs, duty })
    }
    // Holi PLL bindings occupy 0..=20. Record an exact parent dependency
    // independently of direct consumer minima.
    fn roots(
        &mut self,
        hw: &Hardware<impl Mmio>,
        inputs: Inputs,
        old: &Self,
        exact: &mut [u32; 21],
    ) -> Result<()> {
        for d in hw.block.clocks() {
            let Kind::Root(r) = d.kind else { continue };
            let req = self.rate(d.id);
            if req == 0 {
                continue;
            }
            let choice = Self::select(hw, inputs, r, d.id, req, old)?;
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
                            hw.factor(pll)?.rate()?
                        }
                    } else if r.propagate && pll.variable {
                        f.parent_rate()?.checked_mul(div).ok_or(BAD)?
                    } else {
                        pll.nominal
                    };
                    if f.output(needed.div_ceil(div))?.abs_diff(f.hz) > 500 {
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
    fn parents(&mut self, hw: &Hardware<impl Mmio>, exact: &[u32; 21]) -> Result<()> {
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
            let required = exact[usize::from(d.id)];
            let hz = if required != 0 {
                if min > required {
                    return Err(Error::Invalid(Invalid::Conflict));
                }
                required
            } else if min == GATE || !p.variable {
                let current = hw.factor(p)?.rate()?;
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
            } else if hw.factor(p)?.rate()?.abs_diff(hz) > 500 {
                return Err(Error::Device(Fault::Pll));
            }
            self.hz[usize::from(d.id)] = hz;
        }
        Ok(())
    }
    fn propagate(&mut self, hw: &Hardware<impl Mmio>, held: Mask) -> Result<()> {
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
                let parent = hw.rate(div.parent, Inputs::default())?;
                self.display_divisor = if req == GATE {
                    hw.divisor(div)?
                } else {
                    (parent / req).clamp(1, 1 << div.width)
                };
                self.display_divisor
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
                        self.display_divisor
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
            let hz = self.rate(d.id);
            let want = d
                .limits
                .select(hz)
                .ok_or(Error::Unsupported(Unsupported::Rate(d.id)))?;
            let level = &mut self.levels[d.limits.supply as usize];
            *level = (*level).max(want);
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
        self.display_divisor = old.display_divisor;
        self.levels = [0, 0];
        self.propagate(hw, held)?;
        let mut exact = [0; 21];
        self.roots(hw, inputs, old, &mut exact)?;
        self.parents(hw, &exact)?;
        self.round(hw)
    }
}
fn scaled(hz: u32, div: u32) -> Result<u32> {
    if hz <= GATE {
        Ok(hz)
    } else {
        hz.checked_mul(div).ok_or(BAD)
    }
}
