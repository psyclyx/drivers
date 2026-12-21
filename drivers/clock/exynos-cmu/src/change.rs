//! Each request is either a single gate or pad change, or at most
//! two ordered field updates. The previous field values stay with the
//! controller until the last hardware acknowledgement.
use crate::{
    Address, Controller, Error, Fault, Invalid, Result, State, Wait,
    error::system,
    rate::Choice,
    regs::{BUSY, CLKOUT, CLKOUT_DISABLE, CLKOUT_SELECT},
    tree::Control,
};
use hw::{Bits, Diag, Mmio, Reg, Sleep, lifecycle::enter, wait};
use syscon::Syscon;
#[derive(Clone, Copy)]
enum Target {
    Control(Address),
    Gate(Address),
    Pad(Reg<u32>),
}
#[derive(Clone, Copy)]
struct Edit {
    target: Target,
    mask: u32,
    before: u32,
    after: u32,
}
#[derive(Clone, Copy, Default)]
pub(crate) struct Changes {
    entries: [Option<Edit>; 2],
    started: u8,
}
impl Changes {
    fn single(e: Edit) -> Self {
        Self {
            entries: [Some(e), None],
            started: 0,
        }
    }
    pub(crate) fn pad(p: &impl Syscon, index: u8, on: bool) -> Result<Self> {
        let r = CLKOUT.at(usize::from(index), 4);
        let mask = if on {
            CLKOUT_SELECT | CLKOUT_DISABLE
        } else {
            CLKOUT_DISABLE
        };
        let before = p.status(r).map_err(system)? & mask;
        Ok(Self::single(Edit {
            target: Target::Pad(r),
            mask,
            before,
            after: if on { 0 } else { CLKOUT_DISABLE },
        }))
    }
    pub(crate) fn gate(a: Address, word: u32, mask: u32, on: bool) -> Self {
        Self::single(Edit {
            target: Target::Gate(a),
            mask,
            before: word & mask,
            after: if on { mask } else { 0 },
        })
    }
}
// linux: ra_enable_clkout. A protected selector update can take
// several calls. Gate the pad across those calls so a partial update
// cannot become the signal at the pin. The NFC vote shares this word.
fn drive_pad(p: &mut impl Syscon, r: Reg<u32>, mask: u32, bits: u32) -> Result<u32> {
    let mut word = p.status(r).map_err(system)?;
    if word & mask == bits {
        return Ok(word);
    }
    if word & CLKOUT_DISABLE == 0 {
        p.update(r, CLKOUT_DISABLE, CLKOUT_DISABLE)
            .map_err(system)?;
        word = p.status(r).map_err(system)?;
        if word & CLKOUT_DISABLE == 0 {
            return Err(Fault::Verify.into());
        }
    }
    let source = mask & CLKOUT_SELECT;
    if (word ^ bits) & source != 0 {
        p.update(r, source, bits).map_err(system)?;
        word = p.status(r).map_err(system)?;
        if (word ^ bits) & source != 0 || word & CLKOUT_DISABLE == 0 {
            return Err(Fault::Verify.into());
        }
    }
    if bits & CLKOUT_DISABLE == 0 {
        p.update(r, CLKOUT_DISABLE, 0).map_err(system)?;
        word = p.status(r).map_err(system)?;
    }
    Ok(word)
}

impl<M: Mmio> Controller<'_, M> {
    fn field(&self, (c, value): (Control, u32)) -> Result<Edit> {
        if value > c.bits.max() {
            return Err(Invalid::Parent.into());
        }
        Ok(Edit {
            target: Target::Control(c.address),
            mask: c.bits.mask(),
            before: self.control(c)? << c.bits.shift,
            after: value << c.bits.shift,
        })
    }
    pub(crate) fn plan(&self, choice: Choice) -> Result<Changes> {
        let divider = choice.divider.map(|d| self.field(d)).transpose()?;
        let selector = choice.selector.map(|m| self.field(m)).transpose()?;
        // linux: vclk.c transition(). Raise the divisor before
        // selecting the new source. Lower it only after the switch.
        let entries = if divider.is_some_and(|d| d.after > d.before) {
            [divider, selector]
        } else {
            [selector, divider]
        };
        Ok(Changes {
            entries,
            started: 0,
        })
    }
    pub(crate) fn select(&self, c: Control, code: u32) -> Result<Changes> {
        Ok(Changes::single(self.field((c, code))?))
    }
    async fn idle<H: Sleep + Diag + ?Sized>(&self, h: &H, a: Address) -> Result<u32> {
        Ok(wait::bit(
            h,
            Wait::Update,
            self.mmio(a.unit)?,
            a.reg,
            BUSY,
            false,
            self.cfg.timeouts.update,
        )
        .await?)
    }
    async fn change<H: Sleep + Diag + ?Sized>(
        &self,
        p: &mut impl Syscon,
        h: &H,
        e: Edit,
        undo: bool,
    ) -> Result<()> {
        let bits = if undo { e.before } else { e.after };
        let readback = match e.target {
            Target::Pad(r) => drive_pad(p, r, e.mask, bits)?,
            Target::Gate(a) | Target::Control(a) => {
                let switching = matches!(e.target, Target::Control(_));
                let word = if switching && undo {
                    self.idle(h, a).await?
                } else {
                    self.word(a)?
                };
                if switching && word.is_set(BUSY) {
                    return Err(Fault::Busy.into());
                }
                if word & e.mask == bits {
                    return Ok(());
                }
                self.mmio(a.unit)?
                    .write(a.reg, syscon::merge(word, e.mask, bits));
                if switching {
                    self.idle(h, a).await?
                } else {
                    self.word(a)?
                }
            }
        };
        if readback & e.mask == bits {
            Ok(())
        } else {
            Err(Fault::Verify.into())
        }
    }
    pub(crate) async fn commit<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Syscon,
        h: &H,
        edits: Changes,
    ) -> Result<()> {
        self.pending = edits;
        enter(h, &mut self.state, State::Changing);
        for (i, e) in edits.entries.into_iter().enumerate() {
            if let Some(e) = e
                && e.before != e.after
            {
                self.pending.started = (i + 1) as u8;
                if let Err(error) = self.change(p, h, e, false).await {
                    enter(h, &mut self.state, State::Failed);
                    return Err(error);
                }
            }
        }
        self.pending = Changes::default();
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Restore the previous fields in reverse order after a failed
    /// or cancelled change. A failed restoration may itself be retried.
    pub async fn recover<H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut impl Syscon,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Changing | State::Failed) {
            return Err(Error::Invalid(Invalid::State));
        }
        while self.pending.started != 0 {
            let i = usize::from(self.pending.started - 1);
            if let Some(e) = self.pending.entries[i]
                && e.before != e.after
            {
                self.change(p, h, e, true).await?;
            }
            self.pending.started -= 1;
        }
        self.pending = Changes::default();
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
