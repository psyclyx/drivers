//! Timed combinations across GPIO, interrupt-only and PMIC keys.
//!
//! linux: keycombo_event, keydebug_event_down and keydebug_event_up.
//! Feed transitions in order. A key release observed before the hold
//! worker runs cancels that press. Once delivered, a press has exactly
//! one release. An optional deferred action survives release.
//! The host owns the callbacks, diagnostic policy and wake references.
use crate::{Action, Event, Invalid, Result};
use core::time::Duration;
use hw::Instant;

/// Required key state. Each code can occur only once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Key {
    /// Input event code.
    pub code: u16,
    /// Press required when true, release required when false.
    pub down: bool,
}
/// Work for the input owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// The key combination remained active through the hold interval.
    Press,
    /// A delivered combination broke, or the device stopped.
    Release,
    /// Delayed work scheduled by a press.
    Deferred,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    Holding(Instant),
    Pressed,
}
/// State for one key combination across one or more input sources.
#[derive(Debug)]
pub struct Combo<const N: usize> {
    keys: [Key; N],
    levels: [bool; N],
    hold: Duration,
    delay: Option<Duration>,
    phase: Phase,
    due: Option<Instant>,
    last: Instant,
}
impl<const N: usize> Combo<N> {
    /// All keys begin released. Use `None` to omit the deferred callback.
    pub fn new(keys: [Key; N], hold: Duration, delay: Option<Duration>) -> Result<Self> {
        if !keys.iter().any(|k| k.down)
            || keys
                .iter()
                .enumerate()
                .any(|(i, k)| keys[..i].iter().any(|v| v.code == k.code))
        {
            return Err(Invalid::Combination.into());
        }
        Ok(Self {
            keys,
            levels: [false; N],
            hold,
            delay,
            phase: Phase::Idle,
            due: None,
            last: Instant::ZERO,
        })
    }

    /// Whether the combination is waiting for its hold timer or is held.
    /// Keep delayed work scheduled separately through release.
    pub const fn stay_awake(&self) -> bool {
        !matches!(self.phase, Phase::Idle)
    }

    /// Earliest work deadline. Drain [`Self::service`] while due.
    pub fn deadline(&self) -> Option<Instant> {
        match self.phase {
            Phase::Holding(at) => Some(self.due.map_or(at, |d| d.min(at))),
            _ => self.due,
        }
    }
    fn observe(&mut self, now: Instant) -> Result<()> {
        if now < self.last {
            return Err(Invalid::State.into());
        }
        self.last = now;
        Ok(())
    }

    /// Accept a key from a GPIO button frame. Ignore switches and axes.
    pub fn event(&mut self, now: Instant, event: Event) -> Result<Option<Notice>> {
        if event.action == Action::Key {
            self.key(now, event.code, event.value != 0)
        } else {
            Ok(None)
        }
    }

    /// Accept one digital transition, including an external PMIC key.
    /// Repeated levels and unrelated codes leave the hold timer alone.
    pub fn key(&mut self, now: Instant, code: u16, down: bool) -> Result<Option<Notice>> {
        self.observe(now)?;
        let Some(i) = self.keys.iter().position(|k| k.code == code) else {
            return Ok(None);
        };
        if self.levels[i] == down {
            return Ok(None);
        }
        self.levels[i] = down;
        let matched = self
            .keys
            .iter()
            .zip(&self.levels)
            .all(|(k, &level)| k.down == level);
        if matched {
            self.phase = Phase::Holding(now + self.hold);
            return Ok(None);
        }
        Ok(self.release())
    }
    fn release(&mut self) -> Option<Notice> {
        let old = core::mem::replace(&mut self.phase, Phase::Idle);
        (old == Phase::Pressed).then_some(Notice::Release)
    }
    /// Deliver at most one callback in deadline order. A second press
    /// while a deferred callback is queued does not postpone that work.
    pub fn service(&mut self, now: Instant) -> Result<Option<Notice>> {
        self.observe(now)?;
        let Some(at) = self.deadline().filter(|&at| now >= at) else {
            return Ok(None);
        };
        if self.due == Some(at) {
            self.due = None;
            return Ok(Some(Notice::Deferred));
        }
        self.phase = Phase::Pressed;
        if self.due.is_none() {
            self.due = self.delay.map(|d| now + d);
        }
        Ok(Some(Notice::Press))
    }
    /// Disconnect the input set, release any delivered press and cancel
    /// deferred work. Resample all keys when reattaching.
    pub fn stop(&mut self) -> Option<Notice> {
        self.levels.fill(false);
        self.due = None;
        self.release()
    }
}
