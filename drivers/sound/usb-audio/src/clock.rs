//! The UAC2 clock domain (`sound/usb/clock.c`): the clock entities of an
//! AudioControl interface as a fixed-capacity graph, and Linux's walk from
//! a terminal's clock to the clock source that drives it
//! (`__uac_clock_find_source`) as a state machine.
//!
//! Linux's walk is recursive and issues control requests as it goes
//! (selector GET_CUR, selector SET_CUR with read-back, CLOCK_VALID). Here
//! the walk is pure: [`Walk::next`] returns the [`Action`] it needs
//! answered and is fed the [`Answer`]; the control path
//! (`crate::ctrl`) performs the requests. The walk keeps Linux's
//! `visited` bitmap, so it is cycle-safe and visits each entity id at
//! most once, and its explicit stack is bounded by [`MAX_DEPTH`].

use crate::wire::ac::{
    CX_CLOCK_SELECTOR, ClockMultiplier, ClockSelector, ClockSource, control_readable,
    control_writeable, cs,
};

/// Clock entities a graph keeps.
pub const MAX_CLOCK_ENTITIES: usize = 16;
/// Selectors that may be nested on one path.
pub const MAX_DEPTH: usize = 8;

/// One clock entity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClockEntity {
    /// A clock source.
    Source(ClockSource),
    /// A clock selector.
    Selector(ClockSelector),
    /// A clock multiplier (a pass-through for Linux: "multipliers only act
    /// as pass-thru element for now").
    Multiplier(ClockMultiplier),
}

impl ClockEntity {
    /// bClockID.
    #[must_use]
    pub const fn id(&self) -> u8 {
        match self {
            Self::Source(s) => s.clock_id,
            Self::Selector(s) => s.clock_id,
            Self::Multiplier(m) => m.clock_id,
        }
    }
}

/// The clock entities of one AudioControl interface, in descriptor order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockGraph {
    entities: [Option<ClockEntity>; MAX_CLOCK_ENTITIES],
    n: u8,
    /// Entities that did not fit.
    pub dropped: u8,
}

impl Default for ClockGraph {
    fn default() -> Self {
        Self::new()
    }
}

impl ClockGraph {
    /// An empty graph.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            entities: [None; MAX_CLOCK_ENTITIES],
            n: 0,
            dropped: 0,
        }
    }

    /// Add an entity (dropped and counted when full).
    pub fn push(&mut self, e: ClockEntity) {
        if usize::from(self.n) < MAX_CLOCK_ENTITIES {
            self.entities[usize::from(self.n)] = Some(e);
            self.n += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// The entities.
    pub fn entities(&self) -> impl Iterator<Item = &ClockEntity> {
        self.entities[..usize::from(self.n)].iter().flatten()
    }

    /// `snd_usb_find_clock_source`: the first source with this id.
    #[must_use]
    pub fn source(&self, id: u8) -> Option<ClockSource> {
        self.entities().find_map(|e| match e {
            ClockEntity::Source(s) if s.clock_id == id => Some(*s),
            _ => None,
        })
    }

    /// `snd_usb_find_clock_selector`.
    #[must_use]
    pub fn selector(&self, id: u8) -> Option<ClockSelector> {
        self.entities().find_map(|e| match e {
            ClockEntity::Selector(s) if s.clock_id == id => Some(*s),
            _ => None,
        })
    }

    /// `snd_usb_find_clock_multiplier`.
    #[must_use]
    pub fn multiplier(&self, id: u8) -> Option<ClockMultiplier> {
        self.entities().find_map(|e| match e {
            ClockEntity::Multiplier(m) if m.clock_id == id => Some(*m),
            _ => None,
        })
    }
}

/// Why no clock source was found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClockError {
    /// "recursive clock topology detected": the id was already visited.
    Recursive(u8),
    /// The id names no clock entity (`-EINVAL`).
    NotFound(u8),
    /// "clock source %d is not valid, cannot use" (`-ENXIO`).
    NotValid(u8),
    /// The selector could not be read and automatic selection is off.
    SelectorRead(u8),
    /// "selector reported illegal value" and automatic selection is off.
    SelectorValue(u8),
    /// Setting the selector failed (or read back another pin).
    SelectorWrite(u8),
    /// No input of the selector leads to a valid source (`-ENXIO`).
    NoValidSource(u8),
    /// The selectors nest deeper than [`MAX_DEPTH`].
    TooDeep,
}

impl core::fmt::Display for ClockError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Recursive(id) => write!(f, "recursive clock topology at id {id}"),
            Self::NotFound(id) => write!(f, "no clock entity {id}"),
            Self::NotValid(id) => write!(f, "clock source {id} is not valid"),
            Self::SelectorRead(id) => write!(f, "clock selector {id} unreadable"),
            Self::SelectorValue(id) => write!(f, "clock selector {id} reported an illegal value"),
            Self::SelectorWrite(id) => write!(f, "setting clock selector {id} failed"),
            Self::NoValidSource(id) => write!(f, "no valid source behind clock selector {id}"),
            Self::TooDeep => f.write_str("clock selectors nest too deep"),
        }
    }
}

/// What the walk needs done.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Action {
    /// GET_CUR(CX_CLOCK_SELECTOR) of `selector` (`uac_clock_selector_get_val`);
    /// answer [`Answer::Selector`].
    GetSelector {
        /// Selector id.
        selector: u8,
    },
    /// SET_CUR(CX_CLOCK_SELECTOR) = `pin` and read it back
    /// (`uac_clock_selector_set_val`); answer [`Answer::Set`].
    SetSelector {
        /// Selector id.
        selector: u8,
        /// 1-based pin.
        pin: u8,
    },
    /// GET_CUR(CLOCK_VALID) of `source` (`uac_clock_source_is_valid`);
    /// answer [`Answer::Valid`].
    CheckValid {
        /// Source id.
        source: u8,
    },
    /// The walk is over.
    Done(Result<u8, ClockError>),
}

/// The outcome of an [`Action`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Answer {
    /// Nothing yet (the first call).
    Start,
    /// The selector's value, or `None` when the request failed.
    Selector(Option<u8>),
    /// Whether SET_CUR succeeded and read back the pin.
    Set(bool),
    /// CLOCK_VALID, or `None` when the request failed.
    Valid(Option<bool>),
}

/// How the walk behaves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct WalkPolicy {
    /// Check sources with CLOCK_VALID (`validate`).
    pub validate: bool,
    /// Linux's `autoclock` module parameter (default on): try the other
    /// inputs of a selector when the current one is not valid.
    pub autoclock: bool,
    /// `QUIRK_FLAG_SKIP_CLOCK_SELECTOR`: never write a selector.
    pub skip_selector: bool,
    /// The format lists exactly one rate (`fmt->nr_rates == 1`), for the
    /// Denon fallback in `uac_clock_source_is_valid_quirk`.
    pub single_rate: bool,
    /// The terminal's clock id (`fmt->clock`), for the same fallback.
    pub terminal_clock: u8,
}

impl WalkPolicy {
    /// Linux's defaults for a format whose terminal names `clock`.
    #[must_use]
    pub const fn linux(validate: bool, terminal_clock: u8) -> Self {
        Self {
            validate,
            autoclock: true,
            skip_selector: false,
            single_rate: false,
            terminal_clock,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Following the selector's current pin.
    Main,
    /// Trying pin `i` after the current one failed (`find_others`).
    Others(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Frame {
    sel: ClockSelector,
    validate: bool,
    cur: u8,
    phase: Phase,
}

const EMPTY_FRAME: Frame = Frame {
    sel: ClockSelector {
        clock_id: 0,
        nr_in_pins: 0,
        sources: [0; crate::wire::ac::MAX_PINS],
        controls: 0,
        name: 0,
    },
    validate: false,
    cur: 0,
    phase: Phase::Main,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Enter { id: u8, validate: bool },
    AwaitValid { id: u8, external: bool },
    AwaitGet,
    AwaitSet { r: Result<u8, ClockError> },
    AwaitOtherSet { r: Result<u8, ClockError> },
    Return(Result<u8, ClockError>),
    NextOther,
    Done(Result<u8, ClockError>),
}

/// `snd_usb_clock_find_source` as a resumable walk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Walk {
    visited: [u64; 4],
    stack: [Frame; MAX_DEPTH],
    depth: u8,
    state: State,
    policy: WalkPolicy,
}

const fn success(r: Result<u8, ClockError>) -> bool {
    matches!(r, Ok(v) if v > 0)
}

impl Walk {
    /// Start at clock entity `start` (the terminal's `bCSourceID`).
    #[must_use]
    pub const fn new(start: u8, policy: WalkPolicy) -> Self {
        Self {
            visited: [0; 4],
            stack: [EMPTY_FRAME; MAX_DEPTH],
            depth: 0,
            state: State::Enter {
                id: start,
                validate: policy.validate,
            },
            policy,
        }
    }

    /// The selectors currently open on the walk's stack.
    #[must_use]
    pub const fn depth(&self) -> usize {
        self.depth as usize
    }

    fn top(&mut self) -> &mut Frame {
        let d = usize::from(self.depth).saturating_sub(1);
        &mut self.stack[d]
    }

    fn pop_return(&mut self, r: Result<u8, ClockError>) {
        self.depth = self.depth.saturating_sub(1);
        self.state = State::Return(r);
    }

    fn find_others(&mut self) {
        let f = *self.top();
        if control_writeable(u32::from(f.sel.controls), CX_CLOCK_SELECTOR) {
            self.top().phase = Phase::Others(0);
            self.state = State::NextOther;
        } else {
            self.pop_return(Err(ClockError::NoValidSource(f.sel.clock_id)));
        }
    }

    /// Feed the answer to the last [`Action`] (or [`Answer::Start`]) and
    /// run until the next action. Once [`Action::Done`] is returned it is
    /// returned again on every call.
    pub fn next(&mut self, graph: &ClockGraph, answer: Answer) -> Action {
        self.absorb(answer);
        // Each turn either returns an action, pops a frame, enters a new
        // (never visited) id or advances a selector's pin cursor, so the
        // loop is bounded; the bound below is a belt for that argument.
        for _ in 0..(256 * 4 + MAX_DEPTH * 260) {
            if let Some(action) = self.turn(graph) {
                return action;
            }
        }
        self.state = State::Done(Err(ClockError::TooDeep));
        Action::Done(Err(ClockError::TooDeep))
    }

    /// One turn: the action to wait for, or a move to the next state.
    fn turn(&mut self, graph: &ClockGraph) -> Option<Action> {
        match self.state {
            State::Done(r) => return Some(Action::Done(r)),
            State::AwaitValid { id, .. } => return Some(Action::CheckValid { source: id }),
            State::AwaitGet => {
                let selector = self.top().sel.clock_id;
                return Some(Action::GetSelector { selector });
            }
            State::AwaitSet { .. } => {
                let f = *self.top();
                return Some(Action::SetSelector {
                    selector: f.sel.clock_id,
                    pin: f.cur,
                });
            }
            State::AwaitOtherSet { .. } => {
                let f = *self.top();
                if let Phase::Others(pin) = f.phase {
                    return Some(Action::SetSelector {
                        selector: f.sel.clock_id,
                        pin,
                    });
                }
                self.state = State::Done(Err(ClockError::TooDeep));
            }
            State::Enter { id, validate } => self.enter(graph, id, validate),
            State::Return(r) => self.ret(r),
            State::NextOther => self.next_other(),
        }
        None
    }

    fn absorb(&mut self, answer: Answer) {
        match (self.state, answer) {
            (State::AwaitValid { id, external }, Answer::Valid(v)) => {
                let ok = match v {
                    Some(true) => true,
                    // uac_clock_source_is_valid_quirk: a single-rate,
                    // directly connected, internal clock is trusted.
                    Some(false) => {
                        self.policy.single_rate && self.policy.terminal_clock == id && !external
                    }
                    None => false,
                };
                self.state = State::Return(if ok {
                    Ok(id)
                } else {
                    Err(ClockError::NotValid(id))
                });
            }
            (State::AwaitGet, Answer::Selector(v)) => {
                let f = *self.top();
                let pins = f.sel.nr_in_pins;
                match v {
                    Some(v) if v >= 1 && v <= pins => {
                        self.top().cur = v;
                        self.state = State::Enter {
                            id: f.sel.source(v).unwrap_or(0),
                            validate: f.validate,
                        };
                        if f.sel.source(v).is_none() {
                            // A pin beyond the ones kept: no entity.
                            self.state = State::Return(Err(ClockError::NotFound(0)));
                        }
                    }
                    other => {
                        if self.policy.autoclock {
                            self.find_others();
                        } else {
                            let id = f.sel.clock_id;
                            self.pop_return(Err(if other.is_none() {
                                ClockError::SelectorRead(id)
                            } else {
                                ClockError::SelectorValue(id)
                            }));
                        }
                    }
                }
            }
            (State::AwaitSet { r }, Answer::Set(ok)) => {
                let f = *self.top();
                if ok || f.sel.nr_in_pins == 1 {
                    // "selector returned an error, assuming a firmware bug"
                    // for a single-pin selector.
                    self.pop_return(r);
                } else {
                    self.pop_return(Err(ClockError::SelectorWrite(f.sel.clock_id)));
                }
            }
            (State::AwaitOtherSet { r }, Answer::Set(ok)) => {
                if ok {
                    self.pop_return(r);
                } else {
                    self.state = State::NextOther;
                }
            }
            // An answer that does not fit the question is ignored; the walk
            // asks again.
            _ => {}
        }
    }

    fn enter(&mut self, graph: &ClockGraph, id: u8, validate: bool) {
        let (w, b) = (usize::from(id >> 6), id & 63);
        if self.visited[w] & (1 << b) != 0 {
            self.state = State::Return(Err(ClockError::Recursive(id)));
            return;
        }
        self.visited[w] |= 1 << b;
        if let Some(src) = graph.source(id) {
            self.state = if validate && control_readable(u32::from(src.controls), cs::CLOCK_VALID) {
                State::AwaitValid {
                    id,
                    external: src.is_external(),
                }
            } else {
                // "If a clock source can't tell us whether it's valid, we
                // assume it is".
                State::Return(Ok(id))
            };
            return;
        }
        if let Some(sel) = graph.selector(id) {
            if usize::from(self.depth) >= MAX_DEPTH {
                self.state = State::Return(Err(ClockError::TooDeep));
                return;
            }
            self.stack[usize::from(self.depth)] = Frame {
                sel,
                validate,
                cur: 0,
                phase: Phase::Main,
            };
            self.depth += 1;
            if sel.nr_in_pins == 1 {
                self.top().cur = 1;
                self.state = match sel.source(1) {
                    Some(child) => State::Enter {
                        id: child,
                        validate,
                    },
                    None => State::Return(Err(ClockError::NotFound(0))),
                };
            } else {
                self.state = State::AwaitGet;
            }
            return;
        }
        if let Some(m) = graph.multiplier(id) {
            self.state = State::Enter {
                id: m.source_id,
                validate,
            };
            return;
        }
        self.state = State::Return(Err(ClockError::NotFound(id)));
    }

    fn ret(&mut self, r: Result<u8, ClockError>) {
        if self.depth == 0 {
            self.state = State::Done(r);
            return;
        }
        let f = *self.top();
        let writeable = control_writeable(u32::from(f.sel.controls), CX_CLOCK_SELECTOR);
        match f.phase {
            Phase::Main => {
                if success(r) {
                    if self.policy.skip_selector || !writeable {
                        self.pop_return(r);
                    } else {
                        self.state = State::AwaitSet { r };
                    }
                } else if !f.validate || !self.policy.autoclock {
                    self.pop_return(r);
                } else {
                    self.find_others();
                }
            }
            Phase::Others(_) => {
                if r.is_err() {
                    self.state = State::NextOther;
                } else {
                    self.state = State::AwaitOtherSet { r };
                }
            }
        }
    }

    fn next_other(&mut self) {
        let f = *self.top();
        let Phase::Others(mut i) = f.phase else {
            self.pop_return(Err(ClockError::NoValidSource(f.sel.clock_id)));
            return;
        };
        loop {
            if i >= f.sel.nr_in_pins {
                self.pop_return(Err(ClockError::NoValidSource(f.sel.clock_id)));
                return;
            }
            i += 1;
            if i != f.cur {
                break;
            }
        }
        self.top().phase = Phase::Others(i);
        self.state = match f.sel.source(i) {
            Some(child) => State::Enter {
                id: child,
                validate: true,
            },
            None => State::Return(Err(ClockError::NotFound(0))),
        };
    }
}

/// The proof that a walk is sound, turn by turn.
#[cfg(kani)]
impl Walk {
    /// Any state a walk of `graph` can be in, as far as its last open frame
    /// shows.
    pub(crate) fn any(graph: &ClockGraph, policy: WalkPolicy) -> Self {
        let r = if kani::any() {
            Ok(kani::any())
        } else {
            Err(ClockError::NotFound(kani::any()))
        };
        let (id, flag): (u8, bool) = (kani::any(), kani::any());
        let mut stack = [EMPTY_FRAME; MAX_DEPTH];
        for f in &mut stack {
            f.sel = ClockSelector {
                clock_id: kani::any(),
                nr_in_pins: kani::any(),
                sources: kani::any(),
                controls: kani::any(),
                name: 0,
            };
            f.validate = kani::any();
            f.cur = kani::any();
            if kani::any() {
                f.phase = Phase::Others(kani::any());
            }
        }
        let w = Self {
            visited: kani::any(),
            stack,
            depth: kani::any(),
            state: match kani::any::<u8>() {
                0 => State::Enter { id, validate: flag },
                1 => State::AwaitValid { id, external: flag },
                2 => State::AwaitGet,
                3 => State::AwaitSet { r },
                4 => State::AwaitOtherSet { r },
                5 => State::Return(r),
                6 => State::NextOther,
                _ => State::Done(r),
            },
            policy,
        };
        kani::assume(w.is_valid(graph, usize::from(w.depth).saturating_sub(1)));
        w
    }

    /// The `n`th frame, if open, is a selector of the graph, every id found
    /// or to be checked is a source of it, and what is asked about a selector
    /// is asked with one open.
    pub(crate) fn is_valid(&self, graph: &ClockGraph, n: usize) -> bool {
        let depth = usize::from(self.depth);
        let selector = |f: &Frame| graph.selector(f.sel.clock_id).is_some();
        let found =
            |r: Result<u8, ClockError>| r.is_err() || graph.source(r.unwrap_or(0)).is_some();
        depth <= MAX_DEPTH
            && (n >= depth || selector(&self.stack[n]))
            && match self.state {
                State::Enter { .. } => true,
                State::AwaitValid { id, .. } => graph.source(id).is_some(),
                State::AwaitGet | State::NextOther => depth > 0,
                State::AwaitSet { r } | State::AwaitOtherSet { r } => depth > 0 && found(r),
                State::Return(r) | State::Done(r) => found(r),
            }
    }

    /// A turn that keeps the state valid. It needs the last open frame to be;
    /// and as any frame stays so by itself, all of them do.
    pub(crate) fn checked_turn(&mut self, graph: &ClockGraph) -> Option<Action> {
        let n = self.any_frame(graph);
        let action = self.turn(graph);
        assert!(self.is_valid(graph, n));
        action
    }

    /// The same for an answer.
    pub(crate) fn checked_absorb(&mut self, graph: &ClockGraph, answer: Answer) {
        let n = self.any_frame(graph);
        self.absorb(answer);
        assert!(self.is_valid(graph, n));
    }

    fn any_frame(&self, graph: &ClockGraph) -> usize {
        let n = kani::any();
        kani::assume(n < MAX_DEPTH && self.is_valid(graph, n));
        n
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::wire::ac::MAX_PINS;
    use proptest::prelude::*;
    use std::vec::Vec;

    pub(crate) fn src(id: u8, controls: u8) -> ClockEntity {
        ClockEntity::Source(ClockSource {
            clock_id: id,
            attributes: 3,
            controls,
            assoc_terminal: 0,
            name: 0,
        })
    }
    pub(crate) fn sel(id: u8, pins: &[u8], controls: u8) -> ClockEntity {
        let mut sources = [0u8; MAX_PINS];
        sources[..pins.len()].copy_from_slice(pins);
        ClockEntity::Selector(ClockSelector {
            clock_id: id,
            nr_in_pins: pins.len() as u8,
            sources,
            controls,
            name: 0,
        })
    }

    /// Drive a walk with a device: `selector` values, `valid` sources,
    /// whether sets succeed. Returns the result and the actions seen.
    pub(crate) fn drive(
        g: &ClockGraph,
        start: u8,
        policy: WalkPolicy,
        mut selector: impl FnMut(u8) -> Option<u8>,
        mut valid: impl FnMut(u8) -> Option<bool>,
        mut set: impl FnMut(u8, u8) -> bool,
    ) -> (Result<u8, ClockError>, Vec<Action>) {
        let mut w = Walk::new(start, policy);
        let mut a = Answer::Start;
        let mut seen = Vec::new();
        for _ in 0..10_000 {
            let act = w.next(g, a);
            seen.push(act);
            a = match act {
                Action::Done(r) => return (r, seen),
                Action::GetSelector { selector: s } => Answer::Selector(selector(s)),
                Action::SetSelector { selector: s, pin } => Answer::Set(set(s, pin)),
                Action::CheckValid { source } => Answer::Valid(valid(source)),
            };
        }
        panic!("walk did not finish");
    }

    #[test]
    fn selector_follows_current_pin_and_sets_it() {
        let mut g = ClockGraph::new();
        g.push(src(10, 0b0111));
        g.push(src(11, 0b0111));
        g.push(sel(9, &[10, 11], 0b11));
        let (r, acts) = drive(
            &g,
            9,
            WalkPolicy::linux(true, 9),
            |_| Some(2),
            |_| Some(true),
            |_, _| true,
        );
        assert_eq!(r, Ok(11));
        assert_eq!(
            acts[..3],
            [
                Action::GetSelector { selector: 9 },
                Action::CheckValid { source: 11 },
                Action::SetSelector {
                    selector: 9,
                    pin: 2
                }
            ]
        );
    }

    #[test]
    fn invalid_current_source_falls_over_to_another() {
        let mut g = ClockGraph::new();
        g.push(src(10, 0b0111));
        g.push(src(11, 0b0111));
        g.push(sel(9, &[10, 11], 0b11));
        let (r, acts) = drive(
            &g,
            9,
            WalkPolicy::linux(true, 9),
            |_| Some(1),
            |s| Some(s == 11),
            |_, _| true,
        );
        assert_eq!(r, Ok(11));
        assert!(acts.contains(&Action::SetSelector {
            selector: 9,
            pin: 2
        }));
        // Without autoclock the invalid source is the answer.
        let p = WalkPolicy {
            autoclock: false,
            ..WalkPolicy::linux(true, 9)
        };
        let (r, _) = drive(&g, 9, p, |_| Some(1), |s| Some(s == 11), |_, _| true);
        assert_eq!(r, Err(ClockError::NotValid(10)));
        // A read-only selector cannot fall over.
        let mut g2 = ClockGraph::new();
        g2.push(src(10, 0b0111));
        g2.push(src(11, 0b0111));
        g2.push(sel(9, &[10, 11], 0b01));
        let (r, _) = drive(
            &g2,
            9,
            WalkPolicy::linux(true, 9),
            |_| Some(1),
            |s| Some(s == 11),
            |_, _| true,
        );
        assert_eq!(r, Err(ClockError::NoValidSource(9)));
    }

    #[test]
    fn cycles_and_missing_entities() {
        let mut g = ClockGraph::new();
        g.push(sel(1, &[2], 0b11));
        g.push(sel(2, &[1], 0b11));
        let (r, _) = drive(
            &g,
            1,
            WalkPolicy::linux(false, 1),
            |_| Some(1),
            |_| Some(true),
            |_, _| true,
        );
        assert_eq!(r, Err(ClockError::Recursive(1)));
        let (r, _) = drive(
            &g,
            7,
            WalkPolicy::linux(false, 7),
            |_| None,
            |_| None,
            |_, _| true,
        );
        assert_eq!(r, Err(ClockError::NotFound(7)));
        // A source without CLOCK_VALID is valid without asking.
        let mut g = ClockGraph::new();
        g.push(src(5, 0b0011));
        g.push(ClockEntity::Multiplier(ClockMultiplier {
            clock_id: 6,
            source_id: 5,
            controls: 0,
            name: 0,
        }));
        let (r, acts) = drive(
            &g,
            6,
            WalkPolicy::linux(true, 6),
            |_| None,
            |_| None,
            |_, _| true,
        );
        assert_eq!((r, acts.len()), (Ok(5), 1));
    }

    #[test]
    fn denon_single_rate_fallback() {
        let mut g = ClockGraph::new();
        g.push(src(5, 0b0111));
        let p = WalkPolicy {
            single_rate: true,
            ..WalkPolicy::linux(true, 5)
        };
        let (r, _) = drive(&g, 5, p, |_| None, |_| Some(false), |_, _| true);
        assert_eq!(r, Ok(5));
        let (r, _) = drive(
            &g,
            5,
            WalkPolicy::linux(true, 5),
            |_| None,
            |_| Some(false),
            |_, _| true,
        );
        assert_eq!(r, Err(ClockError::NotValid(5)));
    }

    /// A small arbitrary graph: ids 1..=6, selectors over arbitrary ids.
    fn graph_strategy() -> impl Strategy<Value = ClockGraph> {
        proptest::collection::vec(
            (
                1u8..7,
                0u8..3,
                proptest::collection::vec(0u8..8, 1..4),
                0u8..16,
            ),
            0..8,
        )
        .prop_map(|v| {
            let mut g = ClockGraph::new();
            for (id, kind, pins, ctl) in v {
                g.push(match kind {
                    0 => src(id, ctl),
                    1 => sel(id, &pins, ctl),
                    _ => ClockEntity::Multiplier(ClockMultiplier {
                        clock_id: id,
                        source_id: pins[0],
                        controls: ctl,
                        name: 0,
                    }),
                });
            }
            g
        })
    }

    proptest! {
        /// On any graph and any device behaviour the walk ends, never asks
        /// about an entity that is not in the graph, and a success names a
        /// clock source of the graph that is valid when validation was on.
        #[test]
        fn walk_total_and_sound(g in graph_strategy(), start in 0u8..8, validate: bool, autoclock: bool,
                                sels in proptest::collection::vec(proptest::option::of(0u8..4), 16),
                                valids in proptest::collection::vec(proptest::option::of(any::<bool>()), 16),
                                sets in proptest::collection::vec(any::<bool>(), 16)) {
            let p = WalkPolicy { autoclock, ..WalkPolicy::linux(validate, start) };
            let (mut si, mut vi, mut ti) = (0usize, 0usize, 0usize);
            let mut valid_answers: Vec<(u8, bool)> = Vec::new();
            let (r, acts) = drive(&g, start, p,
                |_| { si += 1; sels[(si - 1) % 16] },
                |s| { vi += 1; let v = valids[(vi - 1) % 16]; valid_answers.push((s, v == Some(true))); v },
                |_, _| { ti += 1; sets[(ti - 1) % 16] });
            for a in &acts {
                match *a {
                    Action::GetSelector { selector } | Action::SetSelector { selector, .. } => prop_assert!(g.selector(selector).is_some()),
                    Action::CheckValid { source } => prop_assert!(g.source(source).is_some()),
                    Action::Done(_) => {}
                }
            }
            if let Ok(id) = r {
                let s = g.source(id);
                prop_assert!(s.is_some());
                let s = s.unwrap();
                if validate && control_readable(u32::from(s.controls), cs::CLOCK_VALID) {
                    // The last validity answer for this source was yes.
                    let last = valid_answers.iter().rev().find(|(x, _)| *x == id);
                    prop_assert!(last.is_some_and(|(_, v)| *v));
                }
            }
            // Each entity id is entered at most once: CheckValid per source at most once.
            let mut checks: Vec<u8> = acts.iter().filter_map(|a| match a { Action::CheckValid { source } => Some(*source), _ => None }).collect();
            let n = checks.len();
            checks.sort_unstable();
            checks.dedup();
            prop_assert_eq!(n, checks.len());
        }
    }
}
