//! GPIO transactions and the QBT ownership state machine.
use crate::{
    Error, Finger, Firmware, Invalid, Origin, Phase, Point, Policy, Result, Unsupported,
    error::{BUSY, STATE, gpio},
    filter::{Change, Slot, Updates},
};
use core::time::Duration;
use gpio::{Gpio, Line, Trigger};
use hw::{Clock, Diag, Instant, error::BusError, lifecycle::enter, time::ms};
use touch::{Frame, SLOTS};

/// Firmware IPC uses the falling edge.
pub const IPC_TRIGGER: Trigger = Trigger::Falling;
/// Both physical edges of the direct detector are significant.
pub const DETECT_TRIGGER: Trigger = Trigger::Both;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources assigned.
    Attached,
    /// Dispatch enabled.
    Running,
    /// Only wake sources remain active.
    Suspended,
    /// GPIO idle and contacts released.
    Stopped,
    /// GPIO state uncertain.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Suspended => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// IRQ delivery gates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Interrupts {
    /// Firmware IPC notifications.
    pub ipc: bool,
    /// Direct detector in place of software touch.
    pub detect: bool,
}

/// Host power-management limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum deferred IRQ work hold.
    pub work: Duration,
    /// Default explicit client hold.
    pub client: Duration,
}

impl Timeouts {
    /// QBT_WORK_WAKELOCK_TIMEOUT_MS and QBT_IOCTL_WAKELOCK_TIMEOUT_MS.
    pub const LINUX: Self = Self {
        work: ms(100),
        client: ms(5000),
    };
}
/// Signals and host policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P> {
    /// Optional direct detector input.
    pub detect: Option<Line<P>>,
    /// Optional aggregate contact output.
    pub intr2: Option<Line<P>>,
    /// Power management hold durations.
    pub timeouts: Timeouts,
}

/// A timed, nested host wake hold. Expiry releases every outstanding
/// acquisition. Each acquisition restarts the deadline.
#[derive(Clone, Copy, Debug, Default)]
pub struct Wake {
    until: Option<Instant>,
    refs: u32,
}
impl Wake {
    /// Outstanding deadline if it has not expired.
    pub fn deadline(self, now: Instant) -> Option<Instant> {
        self.until.filter(|t| *t > now)
    }
    /// Take or refresh a hold. linux: timed_wakelock_acquire.
    pub fn acquire(&mut self, now: Instant, period: Duration) -> Result<Instant> {
        let end = now.saturating_add(period);
        if end <= now {
            return Err(Error::Invalid(Invalid::Hold));
        }
        let current = if self.deadline(now).is_some() {
            self.refs
        } else {
            0
        };
        self.refs = current
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Hold))?;
        self.until = Some(end);
        Ok(end)
    }
    /// Release one hold. Return true if there are no remaining holders.
    pub fn release(&mut self, now: Instant) -> bool {
        if self.deadline(now).is_none() {
            self.clear();
            return true;
        }
        self.refs = self.refs.saturating_sub(1);
        if self.refs == 0 {
            self.clear();
            return true;
        }
        false
    }
    /// Force release, for example at the end of deferred work.
    pub fn clear(&mut self) {
        self.refs = 0;
        self.until = None;
    }
}
/// QBT contact and interrupt state.
#[must_use]
pub struct Controller<P> {
    state: State,
    cfg: Config<P>,
    policy: Policy,
    gates: Interrupts,
    slots: [Slot; SLOTS],
    detector: Option<bool>,
    output: bool,
    hold: Wake,
}
impl<P: Copy> Controller<P> {
    /// Prepare software state. No GPIO is touched.
    pub fn new(cfg: Config<P>) -> Self {
        Self {
            state: State::Attached,
            cfg,
            policy: Policy::DISABLED,
            gates: Interrupts::default(),
            slots: [Slot::default(); SLOTS],
            detector: None,
            output: false,
            hold: Wake::default(),
        }
    }
    /// Current driver state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current delivery gates.
    pub const fn interrupts(&self) -> Interrupts {
        self.gates
    }
    /// Hardware finger detection is present.
    pub const fn connected(&self) -> bool {
        self.cfg.detect.is_some()
    }
    /// Most recently committed logical INTR2 state.
    pub const fn output(&self) -> bool {
        self.output
    }
    /// Software contacts inside the release region.
    pub fn active(&self) -> usize {
        self.slots.iter().filter(|s| s.active()).count()
    }
    /// Current touch processing policy.
    pub const fn policy(&self) -> Policy {
        self.policy
    }
    fn drive<G: Gpio<Pin = P> + ?Sized, H: Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        on: bool,
        force: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if let Some(line) = self.cfg.intr2
            && (force || on != self.output)
        {
            if let Err(e) = line.write(g, on) {
                enter(h, &mut self.state, State::Failed);
                return Err(gpio(e));
            }
            self.output = on;
        }
        Ok(())
    }
    /// Drive the optional output inactive. IRQs remain masked until armed.
    pub fn start<G: Gpio<Pin = P> + ?Sized, H: Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.drive(g, h, false, true)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Set software gates. Mirror them at the interrupt controller. Release
    /// current contacts before switching detection sources.
    pub fn arm(&mut self, gates: Interrupts) -> Result<()> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if gates.detect && !self.connected() {
            return Err(Error::Unsupported(Unsupported::Detector));
        }
        if gates.detect != self.gates.detect {
            if self.active() != 0 || self.detector == Some(true) {
                return Err(BUSY);
            }
            self.detector = None;
        }
        self.gates = gates;
        Ok(())
    }
    /// Replace the software filter between contacts.
    pub fn configure(&mut self, policy: Policy) -> Result<()> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.active() != 0 {
            return Err(BUSY);
        }
        policy.area.expanded()?;
        self.policy = policy;
        Ok(())
    }
    /// Take a nested client wake hold. Use the returned deadline when
    /// programming the host's timer. IRQ work uses [`Timeouts::work`].
    pub fn acquire<H: Clock + ?Sized>(
        &mut self,
        h: &H,
        period: Option<Duration>,
    ) -> Result<Instant> {
        if self.state != State::Running {
            return Err(STATE);
        }
        self.hold
            .acquire(h.now(), period.unwrap_or(self.cfg.timeouts.client))
    }
    /// Release a client hold. Return true if no active hold remains.
    pub fn release<H: Clock + ?Sized>(&mut self, h: &H) -> bool {
        self.hold.release(h.now())
    }
    /// Current client deadline.
    pub fn deadline<H: Clock + ?Sized>(&self, h: &H) -> Option<Instant> {
        self.hold.deadline(h.now())
    }
    /// Enter wake mode. The returned IRQ mask is the wake-capable subset.
    pub fn suspend<H: Diag + Clock + ?Sized>(&mut self, h: &H) -> Result<Interrupts> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.deadline(h).is_some() || self.active() != 0 || self.detector == Some(true) {
            return Err(BUSY);
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(self.gates)
    }
    /// Leave wake mode.
    pub fn resume<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Suspended {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Handle one confirmed firmware falling edge after the host acknowledges it.
    #[inline]
    pub const fn ipc(&self) -> Option<Firmware> {
        if matches!(self.state, State::Running | State::Suspended) && self.gates.ipc {
            Some(Firmware::Ipc)
        } else {
            None
        }
    }
    /// Sample the detector after either edge. Repeated levels are suppressed.
    /// linux: qbt_gpio_work_func and qbt_gpio_report_event.
    #[inline]
    pub fn sample<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &G,
        h: &H,
    ) -> Result<Option<Finger>>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(STATE);
        }
        if !self.gates.detect {
            return Ok(None);
        }
        let line = self
            .cfg
            .detect
            .ok_or(Error::Unsupported(Unsupported::Detector))?;
        let level = line.read(g).map_err(|e| {
            enter(h, &mut self.state, State::Failed);
            gpio(e)
        })?;
        if self.detector.replace(level) == Some(level) {
            return Ok(None);
        }
        Ok(Some(Finger {
            time: h.now(),
            point: Point::default(),
            origin: Origin::Detector,
            phase: if level { Phase::Down } else { Phase::Up },
        }))
    }
    /// Consume one complete touchscreen snapshot. Changes are committed
    /// only once the aggregate INTR2 update succeeds. Slot numbers match
    /// the source frame. A missing slot releases at its last known point.
    #[inline]
    pub fn touch<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        frame: &Frame,
        emit: impl FnMut(Finger),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.apply(
            g,
            h,
            |i| match frame.get(i as u8) {
                None => Change::Release,
                Some(&c) => Change::Touch(c, None),
            },
            emit,
        )
    }
    /// Consume one synchronized set of Type B slot updates. Only changed
    /// slots may emit events. A changed tracking ID produces another
    /// [`Phase::Down`] in an occupied slot within the release region.
    /// Clear contacts before switching to or from [`Self::touch`].
    #[inline]
    pub fn updates<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        updates: &Updates,
        emit: impl FnMut(Finger),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.apply(g, h, |i| updates.slots[i], emit)
    }
    fn apply<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        change: impl Fn(usize) -> Change,
        mut emit: impl FnMut(Finger),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state != State::Running {
            return Err(STATE);
        }
        let policy = self.policy;
        if self.gates.detect || (!policy.events && !policy.intr2) {
            return Ok(());
        }
        let exit = policy.area.expanded()?;
        let mut next = self.slots;
        let mut changes = [None; SLOTS];
        for (i, slot) in next.iter_mut().enumerate() {
            changes[i] = slot.update(policy, exit, change(i))?;
        }
        self.drive(g, h, policy.intr2 && next.iter().any(|s| s.active()), false)?;
        self.slots = next;
        if policy.events {
            let time = h.now();
            for (slot, change) in changes.iter().enumerate() {
                if let Some(phase) = change {
                    emit(Finger {
                        time,
                        point: self.slots[slot].point,
                        origin: Origin::Touch(slot as u8),
                        phase: *phase,
                    });
                }
            }
        }
        Ok(())
    }
    /// Create a low-power wake contact for a verified touch-hub notification.
    /// linux: goog_lptw_notifier_register and qbt_lptw_report_event.
    pub fn low_power<H: Clock + ?Sized>(&self, h: &H, native: Point, down: bool) -> Result<Finger> {
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(STATE);
        }
        Ok(Finger {
            time: h.now(),
            point: self.policy.scale.point(native)?,
            origin: Origin::LowPower,
            phase: if down { Phase::Down } else { Phase::Up },
        })
    }
    /// Release all previously reported contacts and clear the aggregate
    /// output before a source change or a touchscreen reset.
    pub fn clear<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        mut emit: impl FnMut(Finger),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(
            self.state,
            State::Running | State::Suspended | State::Failed
        ) {
            return Err(STATE);
        }
        self.drive(g, h, false, self.state == State::Failed)?;
        let time = h.now();
        if self.detector.take() == Some(true) {
            emit(Finger {
                time,
                point: Point::default(),
                origin: Origin::Detector,
                phase: Phase::Up,
            });
        }
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if slot.release().is_some() && self.policy.events {
                emit(Finger {
                    time,
                    point: slot.point,
                    origin: Origin::Touch(i as u8),
                    phase: Phase::Up,
                });
            }
        }
        Ok(())
    }
    /// Mask delivery and release the host output. Retry after GPIO failure
    /// before allowing another owner to reuse the output.
    pub fn stop<G: Gpio<Pin = P> + ?Sized, H: Diag + Clock + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        emit: impl FnMut(Finger),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state == State::Stopped {
            return Ok(());
        }
        self.gates = Interrupts::default();
        if self.state != State::Attached {
            self.clear(g, h, emit)?;
        }
        self.hold.clear();
        self.policy = Policy::DISABLED;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
