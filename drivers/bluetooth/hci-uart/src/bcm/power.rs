//! Nitrous-compatible external enable and wake lines.
//!
//! linux: nitrous.c, nitrous_rfkill_set_power, toggle_dbo_ff,
//! nitrous_host_wake_isr and ntirous_timesync_isr. The platform owns
//! pin muxing and system wake routing. Host-prepared directions or
//! [`Power::claim`] can precede [`Power::start`].
use crate::{Invalid, Result, Wake, error::gpio, wire::bcm::SleepMode};
use ::gpio::{Direction, Gpio, Interrupt, Line, Trigger};
use core::time::Duration;
use hw::{
    Diag, Instant, Sleep,
    error::BusError,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Platform-supplied logical signals. `enable` true powers the radio.
/// Use push-pull outputs with reliable immediate level readback.
#[derive(Debug, Clone, Copy)]
pub struct Pins<P> {
    /// BT_REG_ON or the active state of the shutdown line.
    pub enable: Line<P>,
    /// Host requests controller activity.
    pub device_wake: Line<P>,
    /// Controller requests host activity, both edges.
    pub host_wake: Line<P>,
    /// Optional rising-edge timestamp signal.
    pub timesync: Option<Line<P>>,
    /// Optional external latch enable for DBO flip-flop pulses.
    pub latch: Option<Line<P>>,
}
impl<P: Copy> Pins<P> {
    /// Program the firmware with the same pin polarities.
    #[must_use]
    pub const fn sleep_mode(self) -> SleepMode {
        SleepMode::linux(!self.device_wake.active_low, !self.host_wake.active_low)
    }
}
/// Power intervals.
#[derive(Debug, Clone, Copy)]
pub struct PowerTiming {
    /// Minimum power-low pulse.
    pub disabled: Duration,
    /// Final rail settling.
    pub settle: Duration,
    /// Each half of a DBO pulse.
    pub latch: Duration,
    /// Hold a wake vote for this long after a host wake falling edge.
    pub host_hold: Duration,
}
impl PowerTiming {
    /// linux: nitrous_rfkill_set_power and NITROUS_RX_AUTOSUSPEND_DELAY.
    pub const LINUX: Self = Self {
        disabled: ms(30),
        settle: ms(10),
        latch: us(1),
        host_hold: ms(1000),
    };
}
/// GPIO power lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerState {
    /// Pins provided, no output changed.
    Attached,
    /// Low pulse in progress.
    Starting,
    /// Radio powered.
    On,
    /// Driving outputs inactive.
    Stopping,
    /// Disabled and settled.
    Off,
    /// A pin transition failed.
    Failed,
}
hw::staged! { PowerState{Attached=>Attached,Starting=>Reset,On=>Running,Stopping=>Running,Off=>Stopped,Failed=>Failed} }

/// Logical event and its monotonic capture time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// HOST_WAKE changed level.
    Host(bool, Instant),
    /// Timestamp edge from the controller.
    Sync(Instant),
}
/// A detached capture associated with one power and IRQ session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    epoch: u64,
    event: Event,
}
impl Irq {
    /// Inspect the captured event without applying it to the power owner.
    #[must_use]
    pub const fn event(self) -> Event {
        self.event
    }
}
/// Independent top half. The GPIO controller acknowledges the IRQ.
#[derive(Debug, Clone, Copy)]
pub struct IrqHandle<P>(Pins<P>, u64);
impl<P: Copy> IrqHandle<P> {
    /// Sample the host wake line at an edge.
    pub fn take_irq<G: Gpio<Pin = P> + ?Sized>(&self, g: &G, at: Instant) -> Result<Irq>
    where
        G::Error: BusError,
    {
        self.sample(at, |pin| g.get(pin))
    }
    /// Capture the physical HOST_WAKE level with the GPIO driver's
    /// independent IRQ handle. The caller acknowledges the pin.
    pub fn sample<E: BusError>(
        &self,
        at: Instant,
        level: impl FnOnce(P) -> core::result::Result<bool, E>,
    ) -> Result<Irq> {
        let line = self.0.host_wake;
        Ok(Irq {
            epoch: self.1,
            event: Event::Host(line.invert_if_needed(level(line.pin).map_err(gpio)?), at),
        })
    }
    /// Capture an active timestamp edge, if the line is wired.
    #[must_use]
    pub fn timesync(&self, at: Instant) -> Option<Irq> {
        self.0.timesync.map(|_| Irq {
            epoch: self.1,
            event: Event::Sync(at),
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Route {
    Idle,
    Changing,
    Armed,
}

/// GPIO and wake ownership. The timestamp queue has the same sixteen
/// entries as TIMESYNC_TIMESTAMP_MAX_QUEUE.
pub struct Power<P> {
    pins: Pins<P>,
    timing: PowerTiming,
    state: PowerState,
    route: Route,
    epoch: u64,
    host_at: Instant,
    sync_at: Instant,
    asserted: bool,
    release: Instant,
    times: [Instant; 16],
    head: usize,
    len: usize,
}
impl<P: Copy + Eq> Power<P> {
    /// Reject aliased physical pins before any transition.
    pub fn new(pins: Pins<P>, timing: PowerTiming) -> Result<Self> {
        let lines = [
            Some(pins.enable),
            Some(pins.device_wake),
            Some(pins.host_wake),
            pins.timesync,
            pins.latch,
        ];
        for (i, current) in lines.iter().enumerate() {
            if let Some(line) = current
                && lines[..i].iter().flatten().any(|p| p.pin == line.pin)
            {
                return Err(Invalid::Wake.into());
            }
        }
        Ok(Self {
            pins,
            timing,
            state: PowerState::Attached,
            route: Route::Idle,
            epoch: 0,
            host_at: Instant::ZERO,
            sync_at: Instant::ZERO,
            asserted: false,
            release: Instant::ZERO,
            times: [Instant::ZERO; 16],
            head: 0,
            len: 0,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> PowerState {
        self.state
    }
    /// Independent interrupt descriptor. Obtain a fresh descriptor after
    /// each start, arm or mask and deliver its captures to this owner only.
    /// Timestamp captures using the same monotonic clock as [`Self::start`].
    #[must_use]
    pub const fn irq_handle(&self) -> IrqHandle<P> {
        IrqHandle(self.pins, self.epoch)
    }
    /// Establish safe directions before the first power cycle. Start
    /// with GPIO mode selected by the pin controller. On Nitrous the
    /// optional BLE DBO output initially drives high. The later pulses
    /// latch changes to BT_REG_ON. Retry if a direction change fails.
    /// linux: nitrous_probe and nitrous_rfkill_set_power.
    pub fn claim<G: Direction<Pin = P, Error: BusError> + Interrupt + ?Sized>(
        &mut self,
        g: &mut G,
    ) -> Result<()> {
        if !matches!(self.state, PowerState::Attached | PowerState::Off) {
            return Err(Invalid::State.into());
        }
        self.mask(g)?;
        self.route = Route::Changing;
        self.pins.host_wake.set_direction(g, None).map_err(gpio)?;
        if let Some(sync) = self.pins.timesync {
            sync.set_direction(g, None).map_err(gpio)?;
        }
        self.pins
            .device_wake
            .output_checked(g, false)
            .map_err(gpio)?;
        self.pins.enable.output_checked(g, false).map_err(gpio)?;
        if let Some(latch) = self.pins.latch {
            latch.output_checked(g, true).map_err(gpio)?;
        }
        self.route = Route::Idle;
        Ok(())
    }
    /// Arm both edges of the host input and, when wired, assertions
    /// of the timestamp input. Call before enabling parent delivery.
    /// Sample immediately so an asserted host cannot be missed. After
    /// failure call [`Self::mask`] before retry or shutdown.
    /// linux: nitrous_lpm_runtime_enable and toggle_timesync.
    pub fn arm<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        now: Instant,
    ) -> Result<()> {
        if self.state != PowerState::On || self.route != Route::Idle || now < self.host_at {
            return Err(Invalid::State.into());
        }
        self.epoch = self.epoch.wrapping_add(1);
        self.host_at = now;
        self.sync_at = self.sync_at.max(now);
        self.route = Route::Changing;
        g.interrupt(self.pins.host_wake.pin, Trigger::Both)
            .map_err(gpio)?;
        if let Some(sync) = self.pins.timesync {
            g.interrupt(sync.pin, sync.trigger(Trigger::Rising))
                .map_err(gpio)?;
        }
        self.check_host(g, now)?;
        self.route = Route::Armed;
        Ok(())
    }
    /// Disable GPIO delivery and allow shutdown. Mask the parent and
    /// synchronize detached IRQ handlers before this operation.
    pub fn mask<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
    ) -> Result<()> {
        self.epoch = self.epoch.wrapping_add(1);
        self.route = Route::Changing;
        g.mask(self.pins.host_wake.pin).map_err(gpio)?;
        if let Some(sync) = self.pins.timesync {
            g.mask(sync.pin).map_err(gpio)?;
        }
        self.route = Route::Idle;
        Ok(())
    }
    /// Whether the optional GPIO interrupt setup completed.
    #[must_use]
    pub fn armed(&self) -> bool {
        self.route == Route::Armed
    }
    /// Close the race between manual RTS and entering suspend.
    /// Serialize with the top half, deliver any queued events first
    /// and check the remaining host latch. A pending edge with a low
    /// logical level still receives the full wake hold. Resume the
    /// transport immediately if this returns true. Keep the GPIO parent
    /// available as a system wake source during suspend.
    pub fn check_host<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        now: Instant,
    ) -> Result<bool> {
        if self.state != PowerState::On || now < self.host_at {
            return Err(Invalid::State.into());
        }
        let line = self.pins.host_wake;
        let pending = g.take_irq(line.pin).map_err(gpio)?;
        let sample = line.read(g).map_err(gpio)?;
        self.update_host(sample, now, pending);
        Ok(pending || self.host_busy(now))
    }
    async fn latch<G: Gpio<Pin = P> + ?Sized, H: Sleep + ?Sized>(
        &self,
        g: &mut G,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if let Some(line) = self.pins.latch {
            line.write_checked(g, false).map_err(gpio)?;
            wait::delay(h, self.timing.latch).await;
            line.write_checked(g, true).map_err(gpio)?;
            wait::delay(h, self.timing.latch).await;
            line.write_checked(g, false).map_err(gpio)?;
        }
        Ok(())
    }
    async fn switch<G: Gpio<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
        on: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !on {
            self.pins
                .device_wake
                .write_checked(g, false)
                .map_err(gpio)?;
        }
        self.pins.enable.write_checked(g, false).map_err(gpio)?;
        self.latch(g, h).await?;
        if on {
            wait::delay(h, self.timing.disabled).await;
            self.pins.enable.write_checked(g, true).map_err(gpio)?;
            self.latch(g, h).await?;
            self.pins.device_wake.write_checked(g, true).map_err(gpio)?;
        }
        wait::delay(h, self.timing.settle).await;
        Ok(())
    }
    /// Assert enable with the required low interval, then request wake.
    /// Call [`Self::stop`] after failure or cancellation.
    pub async fn start<G: Gpio<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.route != Route::Idle
            || !matches!(self.state, PowerState::Attached | PowerState::Off)
        {
            return Err(Invalid::State.into());
        }
        self.epoch = self.epoch.wrapping_add(1);
        enter(h, &mut self.state, PowerState::Starting);
        let r = self.switch(g, h, true).await;
        self.host_at = h.now();
        self.sync_at = self.host_at;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                PowerState::On
            } else {
                PowerState::Failed
            },
        );
        r
    }
    /// Force a known off state, including after a partial startup.
    /// After [`Self::arm`], call [`Self::mask`] first.
    pub async fn stop<G: Gpio<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.route != Route::Idle {
            return Err(Invalid::State.into());
        }
        if self.state == PowerState::Off {
            return Ok(());
        }
        enter(h, &mut self.state, PowerState::Stopping);
        let r = self.switch(g, h, false).await;
        self.asserted = false;
        self.release = Instant::ZERO;
        self.len = 0;
        self.head = 0;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                PowerState::Off
            } else {
                PowerState::Failed
            },
        );
        r
    }
    fn update_host(&mut self, asserted: bool, at: Instant, edge: bool) {
        // Polling an unchanged level must not supersede an earlier edge
        // still pending delivery from the interrupt handler.
        if !edge && asserted == self.asserted {
            return;
        }
        if !asserted {
            self.release = self.release.max(at.saturating_add(self.timing.host_hold));
        }
        self.host_at = at;
        self.asserted = asserted;
    }
    /// Apply an ordered capture. Returns false for a stale session,
    /// out-of-order sample, offline radio or full timestamp FIFO.
    /// Timestamps on the two inputs advance independently. Deliver edges
    /// with equal timestamps in hardware order.
    pub fn on_irq(&mut self, irq: Irq) -> bool {
        if self.state != PowerState::On || self.route == Route::Changing || irq.epoch != self.epoch
        {
            return false;
        }
        match irq.event {
            Event::Host(asserted, at) => {
                if at < self.host_at {
                    return false;
                }
                self.update_host(asserted, at, true);
            }
            Event::Sync(at) => {
                if self.pins.timesync.is_none() || at < self.sync_at || self.len == self.times.len()
                {
                    return false;
                }
                self.sync_at = at;
                self.times[(self.head + self.len) % self.times.len()] = at;
                self.len += 1;
            }
        }
        true
    }
    /// Oldest pending time-sync capture.
    pub fn timestamp(&mut self) -> Option<Instant> {
        if self.len == 0 {
            return None;
        }
        let result = self.times[self.head];
        self.head = (self.head + 1) % self.times.len();
        self.len -= 1;
        Some(result)
    }
    /// Whether an IRQ or its delayed release prevents system sleep.
    #[must_use]
    pub fn host_busy(&self, now: Instant) -> bool {
        self.asserted || now < self.release
    }
    /// Deadline of the remaining receive hold, if the line is no
    /// longer asserted. An asserted line requires another host edge.
    #[must_use]
    pub fn hold_until(&self, now: Instant) -> Option<Instant> {
        (!self.asserted && now < self.release).then_some(self.release)
    }
    /// Lend the two-wire handshake to a [`crate::Port`].
    pub fn wake<'a, G: Gpio<Pin = P> + ?Sized>(&'a mut self, g: &'a mut G) -> WakeLines<'a, P, G> {
        WakeLines { power: self, g }
    }
}
/// Live external handshake, held for one service interval.
pub struct WakeLines<'a, P, G: ?Sized> {
    power: &'a mut Power<P>,
    g: &'a mut G,
}
impl<P: Copy + Eq, G: Gpio<Pin = P> + ?Sized> Wake for WakeLines<'_, P, G>
where
    G::Error: BusError,
{
    fn available(&self) -> bool {
        self.power.state == PowerState::On && self.power.route != Route::Changing
    }
    fn set(&mut self, active: bool) -> Result<()> {
        if !self.available() {
            return Err(Invalid::State.into());
        }
        self.power
            .pins
            .device_wake
            .write_checked(self.g, active)
            .map_err(gpio)
    }
    fn busy(&mut self, now: Instant) -> Result<bool> {
        if !self.available() {
            return Err(Invalid::State.into());
        }
        if now < self.power.host_at {
            return Err(Invalid::State.into());
        }
        let sample = self.power.pins.host_wake.read(self.g).map_err(gpio)?;
        self.power.update_host(sample, now, false);
        Ok(self.power.host_busy(now))
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(18)]
fn ordered_irq_samples() {
    let line = |pin| Line {
        pin,
        active_low: false,
    };
    let pins = Pins {
        enable: line(0u8),
        device_wake: line(1),
        host_wake: line(2),
        timesync: Some(line(3)),
        latch: None,
    };
    let mut p = Power::new(pins, PowerTiming::LINUX).unwrap();
    p.state = PowerState::On;
    p.epoch = kani::any();
    p.host_at = Instant::from_nanos(kani::any());
    p.sync_at = Instant::from_nanos(kani::any());
    let at = Instant::from_nanos(kani::any());
    let active = kani::any();
    let epoch = kani::any();
    let host = p.host_at;
    let sync = p.sync_at;
    let accepted = p.on_irq(Irq {
        epoch,
        event: Event::Host(active, at),
    });
    assert_eq!(accepted, p.epoch == epoch && at >= host);
    assert_eq!(p.asserted, accepted && active);
    assert_eq!(p.host_at, if accepted { at } else { host });
    let queued = p.on_irq(Irq {
        epoch,
        event: Event::Sync(at),
    });
    assert_eq!(queued, p.epoch == epoch && at >= sync);
    assert_eq!(p.timestamp(), queued.then_some(at));
    assert_eq!(p.timestamp(), None);
}
