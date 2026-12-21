//! Camera supplies, sensor master clocks and reset/standby timing.
//!
//! Linux techpack camera cam_sensor_util.c cam_sensor_core_power_up,
//! cam_config_mclk_reg and cam_sensor_util_power_down. The order,
//! provider IDs, GPIO polarities, clock rates and delays are supplied
//! by the caller. Program pinmux and inactive levels before starting.
//! Use one sequence per physical client and serialize access to shared
//! providers. Quiesce the target and all users before stopping.
//! Clock requests are minimums. For sensors requiring an exact master
//! clock, reserve an exclusive output and check the requested rate
//! against the provider's supported table and active parent rates
//! before starting. Ensure it cannot be rounded up by another user.
use crate::{Error, Fault, Invalid, Result};
use clock::{Demand, Provider};
use core::time::Duration;
use gpio::{Line, Output};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait::delay};
use regulator::Level;

/// One independent resource operation. The two scripts describe the
/// complete enabled and disabled configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action<I, P> {
    /// Consumer index in [Ports::supplies]. Level one when starting,
    /// zero when stopping. Use [regulator::demand::Switch] for precise
    /// voltage and load requirements.
    Supply(u8),
    /// Optional supply for the sensor master clocks. Level one until
    /// the last clock in this sequence has been withdrawn.
    ClockDomain,
    /// One provider output. Use [Demand::Gate] or a nonzero rate on
    /// startup, and [Demand::Off] on shutdown.
    Clock(I, Demand),
    /// Logical state of an already configured reset, enable, standby
    /// or auxiliary line. Multiple transitions are legal during startup.
    Drive(Line<P>, bool),
}

impl<I: Copy + Eq, P: Copy + Eq> Action<I, P> {
    fn same(self, other: Self) -> bool {
        match (self, other) {
            (Self::Supply(a), Self::Supply(b)) => a == b,
            (Self::ClockDomain, Self::ClockDomain) => true,
            (Self::Clock(a, _), Self::Clock(b, _)) => a == b,
            (Self::Drive(a, _), Self::Drive(b, _)) => a.pin == b.pin,
            _ => false,
        }
    }

    fn compatible(self, other: Self) -> bool {
        match (self, other) {
            (Self::Drive(a, _), Self::Drive(b, _)) => a == b,
            _ => self.same(other),
        }
    }
}

/// A single transition and minimum delay after a confirmed change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step<I, P> {
    /// Resource update.
    pub action: Action<I, P>,
    /// Minimum settling time. Interrupted waits restart in full.
    pub settle: Duration,
}
impl<I, P> Step<I, P> {
    /// A transition with no extra delay.
    #[must_use]
    pub const fn new(action: Action<I, P>) -> Self {
        Self {
            action,
            settle: Duration::ZERO,
        }
    }
    /// Apply a settling time to this step.
    #[must_use]
    pub const fn settle(mut self, delay: Duration) -> Self {
        self.settle = delay;
        self
    }
}

fn validate<I: Copy + Eq, P: Copy + Eq>(
    steps: &[Step<I, P>],
    other: &[Step<I, P>],
    up: bool,
) -> Result<()> {
    let domain = steps
        .iter()
        .position(|s| matches!(s.action, Action::ClockDomain));
    for (index, step) in steps.iter().enumerate() {
        let action = step.action;
        let repeat = up && matches!(action, Action::Drive(_, _));
        if (!repeat && steps[..index].iter().any(|s| action.same(s.action)))
            || !other.iter().any(|s| action.compatible(s.action))
        {
            return Err(Invalid::Power(index).into());
        }
        if let Action::Clock(_, vote) = action
            && (!vote.valid()
                || (vote == Demand::Off) == up
                || domain.is_some_and(|i| (index < i) == up))
        {
            return Err(Invalid::Power(index).into());
        }
    }
    Ok(())
}

/// Persistent power state for one camera client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// All local requests withdrawn.
    Off,
    /// Startup in progress. Resume or unwind.
    Starting,
    /// All requests settled. The target may be probed.
    On,
    /// Shutdown in progress. Resume before any new startup.
    Stopping,
}
hw::staged! {
    State { Off=>Stopped, Starting=>Handoff, On=>Running, Stopping=>Configured }
}

/// Next operation after a provider error or cancellation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    /// Index within the current script.
    pub index: usize,
    /// The provider has acknowledged the change. Only the delay remains.
    pub settling: bool,
}
const FIRST: Progress = Progress {
    index: 0,
    settling: false,
};

/// Durable progress independent of temporary provider borrows.
pub struct Sequence<'a, I, P> {
    up: &'a [Step<I, P>],
    down: &'a [Step<I, P>],
    state: State,
    progress: Progress,
    reached: usize,
    required: usize,
}
impl<'a, I: Copy + Eq, P: Copy + Eq> Sequence<'a, I, P> {
    /// Check both scripts before I/O. Each startup resource must have
    /// exactly one matching shutdown step, including GPIO polarity.
    /// If the clock domain is present it must surround all clock votes.
    pub fn new(up: &'a [Step<I, P>], down: &'a [Step<I, P>]) -> Result<Self> {
        validate(up, down, true)?;
        validate(down, up, false)?;
        let required = up
            .iter()
            .filter_map(|s| match s.action {
                Action::Supply(i) => Some(usize::from(i) + 1),
                _ => None,
            })
            .max()
            .unwrap_or(0);
        Ok(Self {
            up,
            down,
            state: State::Off,
            progress: FIRST,
            reached: 0,
            required,
        })
    }
    /// Current transition or settled state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Incomplete action, including any outstanding settling time.
    pub const fn pending(&self) -> Option<Progress> {
        match self.state {
            State::Starting | State::Stopping => Some(self.progress),
            State::On | State::Off => None,
        }
    }
    /// Prefix of startup operations that may have reached hardware.
    /// Retained throughout shutdown to select the safe unwind steps.
    pub const fn reached(&self) -> usize {
        self.reached
    }
    fn touched(&self, action: Action<I, P>) -> bool {
        self.up[..self.reached]
            .iter()
            .any(|s| s.action.same(action))
    }
}

/// Temporary ports for one operation. Each field pairs the provider
/// with its transport. Reuse the same logical clients and resources
/// through recovery, even if their bus adapters are reconstructed.
pub struct Ports<
    'a,
    S,
    D: ?Sized,
    C: ?Sized,
    G: ?Sized,
    R: ?Sized = (),
    B: ?Sized = (),
    V: ?Sized = (),
    T: ?Sized = (),
> {
    /// Indexed level requests and their supply bank.
    pub supplies: (&'a mut [S], &'a mut R),
    /// Binary clock-domain consumer, such as a GDSC vote. Use
    /// [regulator::FixedLevel] with zero for an unused domain.
    pub domain: (&'a mut D, &'a mut B),
    /// Master clock provider and its voltage transport.
    pub clocks: (&'a mut C, &'a mut V),
    /// Already configured output provider and its bus.
    pub pins: (&'a mut G, &'a mut T),
}

impl<
    S: Level<R>,
    D: Level<B> + ?Sized,
    C: Provider<V> + ?Sized,
    G: Output<T> + ?Sized,
    R: ?Sized,
    B: ?Sized,
    V: ?Sized,
    T: ?Sized,
> Ports<'_, S, D, C, G, R, B, V, T>
where
    G::Pin: Eq,
    G::Error: BusError,
{
    async fn apply(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        action: Action<C::Id, G::Pin>,
        up: bool,
        index: usize,
    ) -> Result<()> {
        let result = match action {
            Action::Supply(n) => self.supplies.0[usize::from(n)]
                .level(self.supplies.1, h, u16::from(up))
                .await
                .map_err(|e| e.bus_kind()),
            Action::ClockDomain => self
                .domain
                .0
                .level(self.domain.1, h, u16::from(up))
                .await
                .map_err(|e| e.bus_kind()),
            Action::Clock(id, vote) => self
                .clocks
                .0
                .request(self.clocks.1, h, id, vote)
                .await
                .map_err(|e| e.bus_kind()),
            Action::Drive(line, active) => line
                .drive(self.pins.0, self.pins.1, h, active)
                .await
                .map_err(|e| e.bus_kind()),
        };
        result.map_err(|kind| match kind {
            Kind::Gone => Error::Gone,
            _ => Fault::Power { step: index, kind }.into(),
        })
    }

    async fn run(
        &mut self,
        sequence: &mut Sequence<'_, C::Id, G::Pin>,
        h: &(impl Sleep + Diag + ?Sized),
        up: bool,
    ) -> Result<()> {
        let steps = if up { sequence.up } else { sequence.down };
        while let Some(step) = steps.get(sequence.progress.index) {
            if up || sequence.touched(step.action) {
                if !sequence.progress.settling {
                    let i = sequence.progress.index;
                    if up {
                        sequence.reached = i + 1;
                    }
                    self.apply(h, step.action, up, i).await?;
                    sequence.progress.settling = true;
                }
                delay(h, step.settle).await;
                sequence.progress.settling = false;
            }
            sequence.progress.index += 1;
        }
        if !up {
            sequence.reached = 0;
        }
        sequence.progress = FIRST;
        enter(
            h,
            &mut sequence.state,
            if up { State::On } else { State::Off },
        );
        Ok(())
    }

    /// Apply startup or continue a partial startup. Restore interrupted
    /// providers and shared managers first. Do not probe the sensor or
    /// start consumers until every required step has settled.
    pub async fn start(
        &mut self,
        sequence: &mut Sequence<'_, C::Id, G::Pin>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.supplies.0.len() < sequence.required {
            return Err(Invalid::Power(sequence.required - 1).into());
        }
        match sequence.state {
            State::On => return Ok(()),
            State::Stopping => return Err(Invalid::State.into()),
            State::Off => enter(h, &mut sequence.state, State::Starting),
            State::Starting => (),
        }
        self.run(sequence, h, true).await
    }

    /// After quiescing all users, unwind a partial startup or withdraw
    /// a live sequence in shutdown order. Finish any interrupted startup
    /// delay first. Include every possibly issued step. Restore failed
    /// providers before retrying. An error retains the affected step
    /// and all remaining resources.
    pub async fn stop(
        &mut self,
        sequence: &mut Sequence<'_, C::Id, G::Pin>,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if sequence.state == State::Off {
            return Ok(());
        }
        if self.supplies.0.len() < sequence.required {
            return Err(Invalid::Power(sequence.required - 1).into());
        }
        if sequence.state != State::Stopping {
            if sequence.state == State::Starting && sequence.progress.settling {
                delay(h, sequence.up[sequence.progress.index].settle).await;
            }
            sequence.progress = FIRST;
            enter(h, &mut sequence.state, State::Stopping);
        }
        self.run(sequence, h, false).await
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn clock_domain_surrounds_all_votes() {
    let id: u16 = kani::any();
    let hz: u64 = kani::any();
    let domain = Step::<u16, u8>::new(Action::ClockDomain);
    let on = Step::new(Action::Clock(id, Demand::Rate(hz)));
    let off = Step::new(Action::Clock(id, Demand::Off));
    let first: bool = kani::any();
    let last: bool = kani::any();
    let up = if first { [domain, on] } else { [on, domain] };
    let down = if last { [off, domain] } else { [domain, off] };
    assert_eq!(Sequence::new(&up, &down).is_ok(), first && last && hz != 0);
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(5)]
fn interrupted_start_with_repeated_gpio() {
    let pin: u8 = kani::any();
    let line = Line {
        pin,
        active_low: kani::any(),
    };
    let rail = Step::<u16, _>::new(Action::Supply(kani::any()));
    let reset = Step::new(Action::Drive(line, true));
    let up = [reset, rail, Step::new(Action::Drive(line, false))];
    let down = [reset, rail];
    let mut seq = Sequence::new(&up, &down).unwrap();
    seq.reached = usize::from(kani::any::<u8>() & 3);
    assert_eq!(seq.touched(reset.action), seq.reached >= 1);
    assert_eq!(seq.touched(rail.action), seq.reached >= 2);
}
