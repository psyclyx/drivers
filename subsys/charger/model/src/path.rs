//! Switch and converter operations in a shared transaction log.
use charger::{Cycle, Envelope, GateMode, Mode, Point, Reduction, Route, Step};
use hw::{Diag, Kind, Sleep};
use std::collections::VecDeque;

/// One attempted component action.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Program primary charger.
    Route(Route),
    /// Verify primary charger.
    Buck,
    /// Program source.
    Set(Mode),
    /// Verify source.
    Check,
    /// Arm converter.
    Prepare(Envelope, Cycle),
    /// Enable converter.
    Enable(Point),
    /// Run converter.
    Step(Point),
    /// Ramp down for orderly shutdown.
    Reduce(Point),
    /// Stop converter.
    Stop,
    /// Connector gating.
    Gate(GateMode),
    /// Read plug detect.
    Detect,
}
/// Shared host context with a failure script.
#[derive(Default)]
pub struct Log {
    /// Actions, including failed attempts.
    pub actions: Vec<Action>,
    /// One-based failure injection.
    pub fail: Option<(usize, Kind)>,
    /// Persistent removal.
    pub gone: bool,
}
impl Log {
    /// Record one operation and apply any configured fault.
    pub fn push(&mut self, a: Action) -> Result<(), Kind> {
        self.actions.push(a);
        if let Some((n, k)) = self.fail
            && self.actions.len() == n
        {
            self.gone |= k == Kind::Gone;
            return Err(k);
        }
        if self.gone { Err(Kind::Gone) } else { Ok(()) }
    }
}
/// Synthetic programmable source.
pub struct Source {
    /// Programming capability.
    pub envelope: Envelope,
    /// Fixed output.
    pub fixed: Point,
    /// Present supply setting.
    pub point: Point,
}
impl charger::Source<Log> for Source {
    type Error = Kind;
    fn envelope(&self) -> Result<Envelope, Kind> {
        Ok(self.envelope)
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        mode: Mode,
    ) -> Result<Point, Kind> {
        b.push(Action::Set(mode))?;
        self.point = match mode {
            Mode::Fixed => self.fixed,
            Mode::Programmable(p) if self.envelope.allows(p) => p,
            Mode::Programmable(_) => return Err(Kind::Invalid),
        };
        Ok(self.point)
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, _: &H) -> Result<Point, Kind> {
        b.push(Action::Check)?;
        Ok(self.point)
    }
}
/// Synthetic primary path.
pub struct Buck(pub Route);
impl charger::Buck<Log> for Buck {
    type Error = Kind;
    async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        r: Route,
    ) -> Result<(), Kind> {
        b.push(Action::Route(r))?;
        self.0 = r;
        Ok(())
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, _: &H) -> Result<(), Kind> {
        b.push(Action::Buck)
    }
}
/// Scripted feedback converter.
pub struct Pump {
    /// Initial source point.
    pub preset: Point,
    /// Pending feedback responses.
    pub steps: VecDeque<Step>,
    /// Scripted ramp before shutdown.
    pub reductions: VecDeque<Reduction>,
    /// Last required source confirmation.
    pub expected: Option<Point>,
    /// Current switching state.
    pub on: bool,
}
impl charger::Pump<Log> for Pump {
    type Error = Kind;
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        source: Envelope,
        target: Cycle,
    ) -> Result<Point, Kind> {
        b.push(Action::Prepare(source, target))?;
        if self.on {
            return Err(Kind::Invalid);
        }
        self.expected = Some(self.preset);
        Ok(self.preset)
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        confirmed: Point,
    ) -> Result<(), Kind> {
        b.push(Action::Enable(confirmed))?;
        if self.on || self.expected != Some(confirmed) {
            return Err(Kind::Invalid);
        }
        self.on = true;
        Ok(())
    }
    async fn step<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        confirmed: Point,
    ) -> Result<Step, Kind> {
        b.push(Action::Step(confirmed))?;
        if !self.on || self.expected != Some(confirmed) {
            return Err(Kind::Invalid);
        }
        let step = self.steps.pop_front().ok_or(Kind::Device)?;
        self.expected = Some(step.point);
        Ok(step)
    }
    async fn reduce<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        confirmed: Point,
    ) -> Result<Option<Reduction>, Kind> {
        b.push(Action::Reduce(confirmed))?;
        if !self.on || self.expected != Some(confirmed) {
            return Err(Kind::Invalid);
        }
        let reduction = self.reductions.pop_front();
        self.expected = reduction.map(|s| s.point);
        Ok(reduction)
    }
    async fn stop<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, _: &H) -> Result<(), Kind> {
        b.push(Action::Stop)?;
        self.expected = None;
        self.on = false;
        Ok(())
    }
}
/// Connector with externally supplied physical presence.
pub struct Gate {
    /// Last applied mode.
    pub mode: GateMode,
    /// State of attachment even while gated.
    pub plugged: bool,
}
impl charger::Gate<Log> for Gate {
    type Error = Kind;
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
        mode: GateMode,
    ) -> Result<(), Kind> {
        b.push(Action::Gate(mode))?;
        self.mode = mode;
        Ok(())
    }
    async fn plugged<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        _: &H,
    ) -> Result<bool, Kind> {
        b.push(Action::Detect)?;
        Ok(self.plugged)
    }
}
