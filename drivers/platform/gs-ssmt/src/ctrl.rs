//! Serialized routing, snapshot and restoration.
use crate::{
    Aperture, Config, Coverage, Error, Fault, Field, Invalid, Mode, Policy, Result, Rule, Setting,
    Unsupported, regs, stream,
};
use hw::{Barrier, Diag, Fence, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle. No hardware operation suspends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated MMIO layout and stream ownership.
    Attached,
    /// Applying a checked selection.
    Updating,
    /// Source IP may use the configured routes.
    Running,
    /// Every touched field has been restored.
    Stopped,
    /// Some fields may have changed. Retry [`Controller::stop`].
    Failed,
    /// Registers read as removed. Use external isolation.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Updating=>Configured,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// One SSMT window. `N` is the highest addressable stream index plus one,
/// at most 128. Untouched words are never read or written.
pub struct Controller<M, const N: usize = 128> {
    regs: M,
    cfg: Config,
    state: State,
    mode: Option<Mode>,
    owned: Coverage,
    original: [[u32; N]; 7],
}
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
fn write(m: &impl Mmio, r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    if read(m, r)? != v {
        return Err(Fault::Write(r.offset).into());
    }
    Ok(())
}
fn each(mut mask: u128, mut f: impl FnMut(u8) -> Result<()>) -> Result<()> {
    while mask != 0 {
        f(mask.trailing_zeros() as u8)?;
        mask &= mask - 1;
    }
    Ok(())
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Validate the supplied aperture without reading it.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        cfg.validate::<N>()?;
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
            mode: None,
            owned: Coverage::NONE,
            original: [[0; N]; 7],
        })
    }
    /// Original ownership and permitted ID masks.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current indexing mode, absent for cache-only windows.
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }
    /// Fields with saved original words. Includes partially written changes.
    pub const fn owned(&self) -> Coverage {
        self.owned
    }
    /// Preflight selected fields. When attached to a full window,
    /// `start` also checks the mode against hardware.
    pub fn check(&self, rules: &[Rule]) -> Result<Coverage> {
        self.cfg.check(self.mode, rules)
    }
    fn verify_mode(&self) -> Result<Option<Mode>> {
        let mode = match self.cfg.aperture {
            Aperture::Full => Some(Mode::decode(read(&self.regs, regs::CFG)?)?),
            Aperture::Identity(m) => Some(m),
            Aperture::Cache => None,
        };
        if self.mode.is_some() && self.mode != mode {
            return Err(Fault::Changed.into());
        }
        Ok(mode)
    }
    fn register(&self, f: Field, i: u8) -> Result<Reg<u32>> {
        f.reg(self.cfg.aperture, i)
            .ok_or_else(|| Unsupported::Aperture.into())
    }
    fn snapshot(&mut self, cells: Coverage) -> Result<()> {
        for field in Field::ALL {
            each(cells.streams(field), |i| {
                let v = read(&self.regs, self.register(field, i)?)?;
                self.original[field as usize][usize::from(i)] = v;
                Ok(())
            })?;
        }
        Ok(())
    }
    fn restore(&self, cells: Coverage) -> Result<()> {
        for field in Field::ALL.into_iter().rev() {
            each(cells.streams(field), |i| {
                write(
                    &self.regs,
                    self.register(field, i)?,
                    self.original[field as usize][usize::from(i)],
                )
            })?;
        }
        Ok(())
    }
    fn program(&self, rules: &[Rule]) -> Result<()> {
        for r in rules {
            for field in Field::ALL {
                if let Some(word) = r.policy.get(field).word() {
                    each(r.streams, |i| {
                        write(&self.regs, self.register(field, i)?, word)
                    })?;
                }
            }
        }
        Ok(())
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if error == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        error
    }
    fn update<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        rules: &[Rule],
        extend: bool,
    ) -> Result<()> {
        let changes = self.check(rules)?;
        let mode = self.verify_mode().map_err(|e| self.fail(h, e))?;
        if self.mode != mode {
            self.cfg.check(mode, rules)?;
        }
        self.mode = mode;
        enter(h, &mut self.state, State::Updating);
        let next = if extend {
            self.owned.union(changes)
        } else {
            changes
        };
        self.snapshot(next.without(self.owned))
            .map_err(|e| self.fail(h, e))?;
        let removed = self.owned.without(next);
        // Once a write can reach hardware, retain every rollback word
        // until the entire replacement has been verified.
        self.owned = self.owned.union(next);
        let result = self.restore(removed).and_then(|()| self.program(rules));
        h.fence(Fence::Full);
        result.map_err(|e| self.fail(h, e))?;
        self.owned = next;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Discover the index mode and apply an initial profile. Empty rules
    /// are permitted when only the operating mode is needed.
    pub fn start<H: Diag + Barrier + ?Sized>(&mut self, h: &H, rules: &[Rule]) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => self.update(h, rules, false),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    fn running(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Replace the complete active table. Removed fields revert to the
    /// values captured before their first override. This also replays
    /// a known profile after an externally managed power transition.
    pub fn replace<H: Diag + Barrier + ?Sized>(&mut self, h: &H, rules: &[Rule]) -> Result<()> {
        self.running()?;
        self.update(h, rules, false)
    }
    /// Update only the supplied fields, preserving other active routes.
    pub fn patch<H: Diag + Barrier + ?Sized>(&mut self, h: &H, rules: &[Rule]) -> Result<()> {
        self.running()?;
        self.update(h, rules, true)
    }
    /// Map one client context to the same virtual ID, or return it to
    /// domain zero. This operation is unavailable in clamped mode.
    pub fn context<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        index: u8,
        active: bool,
    ) -> Result<()> {
        self.running()?;
        if self.mode != Some(Mode::Client) {
            return Err(Unsupported::Policy.into());
        }
        let setting = Setting::Fixed(if active { index } else { 0 });
        self.patch(h, &[Rule::new(stream(index), Policy::identity(setting))])
    }
    /// Restore every touched field. Quiesce all issuing clients first.
    /// A failed readback retains the full snapshot for another attempt.
    pub fn stop<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Stopped => return Ok(()),
            _ => {}
        }
        if self.owned != Coverage::NONE {
            self.verify_mode().map_err(|e| self.fail(h, e))?;
            let result = self.restore(self.owned);
            h.fence(Fence::Full);
            result.map_err(|e| self.fail(h, e))?;
            self.owned = Coverage::NONE;
        }
        self.mode = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
