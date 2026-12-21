//! Current rates and transition planning. Rate selection does not
//! mutate hardware. A caller can inspect a plan's frequency before use.
use crate::{
    Address, Clock, Controller, Error, Fault, Invalid, Result, Step, Unsupported,
    regs::BUSY,
    tree::{Control, Output, Source},
    wire,
};
use hw::{Bits, Mmio};

#[derive(Clone, Copy)]
pub(crate) struct Choice {
    pub hz: u64,
    pub divider: Option<(Control, u32)>,
    pub selector: Option<(Control, u32)>,
}
impl Choice {
    const fn fixed(hz: u64) -> Self {
        Self {
            hz,
            divider: None,
            selector: None,
        }
    }
}
impl<M: Mmio> Controller<'_, M> {
    pub(crate) fn word(&self, a: Address) -> Result<u32> {
        match self.mmio(a.unit)?.read(a.reg) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    pub(crate) fn control(&self, c: Control) -> Result<u32> {
        let word = self.word(c.address)?;
        if word.is_set(BUSY) {
            return Err(Fault::Busy.into());
        }
        Ok(word.get(c.bits))
    }
    pub(crate) fn source_rate(&self, mut src: &Source) -> Result<u64> {
        // Divisors commute under successive integer division. The
        // immutable graph is acyclic and has at most ten nodes per path.
        let mut ratio = 1u64;
        let freq = loop {
            match src {
                Source::Osc => break u64::from(self.cfg.oscillator),
                Source::Tcxo => break u64::from(self.cfg.tcxo),
                Source::Fixed(hz) => break u64::from(*hz),
                Source::Pll(a) => {
                    break wire::pll_rate(self.cfg.oscillator, self.word(*a)?).ok_or(Fault::Pll)?;
                }
                Source::Mux(c, p) => src = p[self.control(*c)? as usize],
                Source::Div(c, p) => {
                    ratio = ratio
                        .checked_mul(u64::from(self.control(*c)?) + 1)
                        .ok_or(Fault::Pll)?;
                    src = p;
                }
            }
        };
        Ok(freq / ratio)
    }
    /// Measure the live selected frequency, including bypasses. This
    /// reports the parent rate of a gated clock even if it is disabled.
    pub fn rate(&self, id: Clock) -> Result<u64> {
        self.ready()?;
        let root = id.parent().unwrap_or(id).output();
        if matches!(root, Output::Pad(_)) {
            return Ok(u64::from(self.cfg.tcxo));
        }
        self.source_rate(root.source().ok_or(Unsupported::Rate)?)
    }
    /// The hardware selector on this output or its immediate upstream
    /// mux. Use for checking a bootloader clock tree before switching.
    pub fn parent_index(&self, id: Clock) -> Result<u8> {
        let (c, _) = self.selector(id)?;
        Ok(self.control(c)? as u8)
    }
    pub(crate) fn selector(&self, id: Clock) -> Result<(Control, &'static [&'static Source])> {
        self.ready()?;
        let src = id.output().source().ok_or(Unsupported::Control)?;
        let mux = match src {
            Source::Div(_, parent) => parent,
            _ => src,
        };
        match mux {
            Source::Mux(c, p) => Ok((*c, p)),
            _ => Err(Unsupported::Control.into()),
        }
    }
    /// Linux-compatible rounding. Serial clocks use their nominal
    /// lookup tables, other muxes and dividers use nearest rates.
    /// The returned frequency is the actual selected frequency in Hz.
    pub fn round_rate(&self, id: Clock, hz: u64) -> Result<u64> {
        Ok(self.choose(id, hz, false)?.hz)
    }
    pub(crate) fn choose(&self, id: Clock, hz: u64, minimum: bool) -> Result<Choice> {
        self.ready()?;
        if hz == 0 {
            return Err(Invalid::Rate.into());
        }
        match id.output() {
            Output::Divide(Source::Div(c, p)) => {
                let parent = self.source_rate(p)?;
                let ratio = wire::divider(parent, hz, (c.bits.max() + 1) as u16, minimum)
                    .ok_or(Unsupported::Rate)?;
                Ok(Choice {
                    hz: parent / u64::from(ratio),
                    divider: Some((*c, u32::from(ratio - 1))),
                    selector: None,
                })
            }
            Output::User(Source::Mux(c, parents)) | Output::Select(Source::Mux(c, parents)) => {
                let mut best = None;
                for (i, p) in parents.iter().enumerate() {
                    let rate = self.source_rate(p)?;
                    if minimum && rate < hz {
                        continue;
                    }
                    if best.is_none_or(|prev: Choice| rate.abs_diff(hz) < prev.hz.abs_diff(hz)) {
                        best = Some(Choice {
                            hz: rate,
                            selector: Some((*c, i as u32)),
                            divider: None,
                        });
                        if rate == hz {
                            break;
                        }
                    }
                }
                best.ok_or(Unsupported::Rate.into())
            }
            Output::Serial(Source::Div(c, p), steps) => self.serial(*c, p, steps, hz, minimum),
            _ if minimum => {
                let rate = self.rate(id)?;
                if rate < hz {
                    return Err(Unsupported::Rate.into());
                }
                Ok(Choice::fixed(rate))
            }
            _ => Err(Unsupported::Control.into()),
        }
    }
    fn serial(
        &self,
        divider: Control,
        src: &Source,
        steps: &[Step],
        hz: u64,
        minimum: bool,
    ) -> Result<Choice> {
        let mut cached = [None; 2];
        let mut plan = |step: Step| -> Result<Choice> {
            let (parent, selector, key) = if let Some(index) = step.parent {
                let Source::Mux(c, parents) = src else {
                    return Err(Unsupported::Control.into());
                };
                (
                    parents[usize::from(index)],
                    Some((*c, u32::from(index))),
                    usize::from(index),
                )
            } else {
                (src, None, 0)
            };
            let input = if let Some(v) = cached[key] {
                v
            } else {
                let v = self.source_rate(parent)?;
                cached[key] = Some(v);
                v
            };
            Ok(Choice {
                hz: input / u64::from(step.ratio),
                divider: Some((divider, u32::from(step.ratio - 1))),
                selector,
            })
        };
        if !minimum {
            return plan(wire::lookup(steps, hz).ok_or(Unsupported::Rate)?);
        }
        // Test achieved rates. Some firmware table labels round the
        // reference oscillator to an integral number of MHz.
        for &step in steps.iter().rev() {
            let chosen = plan(step)?;
            if chosen.hz >= hz {
                return Ok(chosen);
            }
        }
        Err(Unsupported::Rate.into())
    }
}
