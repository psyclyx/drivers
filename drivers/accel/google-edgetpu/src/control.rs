//! Firmware policy, service and watchdog operations.
//! linux: edgetpu-kci.c, edgetpu-sw-watchdog.c and edgetpu-device-group.c.
use crate::{
    Controller, Error, Fault, Invalid, Result, State,
    error::{queue, resource},
};
use gcip::{
    image::Target,
    kci::{self, Notice, Request},
    telemetry::Record,
    usage::Report,
};
use gcip_runtime::{Provider, Signals};
use hw::{Barrier, Clock, Diag, DmaBuffer, Hal, Instant, Mmio, lifecycle::enter};

/// Firmware policies safe to change independently of DMA and client lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Policy {
    /// Set minimum and maximum frequencies in kHz, using zero to remove a limit.
    Frequency {
        /// Lower bound.
        min: u32,
        /// Upper bound.
        max: u32,
    },
    /// Firmware thermal control.
    Thermal(bool),
    /// Cooling ceiling in kHz. Zero requests a thermal pause.
    Throttling(u32),
    /// Block firmware changes to bus speed.
    BlockBus(bool),
    /// Firmware trace level. Firmware returns the selected level.
    Tracing(u32),
    /// Version-one current mitigation settings. Absent entries are retained.
    Mitigation([Option<u32>; 7]),
}
impl Policy {
    pub(crate) fn request(self) -> Result<Request<'static>> {
        Ok(match self {
            Self::Frequency { min, max } => {
                if max != 0 && max < min {
                    return Err(Invalid::Config.into());
                }
                Request::Frequency { min, max }
            }
            Self::Thermal(yes) => Request::Thermal(yes),
            Self::Throttling(level) => Request::Throttling(level),
            Self::BlockBus(block) => Request::BlockBus(block),
            Self::Tracing(level) => Request::Tracing(level),
            Self::Mitigation(words) => Request::Mitigation(words),
        })
    }
}

#[derive(Default)]
pub(crate) struct Saved {
    entries: [Option<Policy>; 5],
}
impl Saved {
    pub(crate) fn new(tracing: Option<u32>) -> Self {
        let mut saved = Self::default();
        if let Some(level) = tracing {
            saved.set(Policy::Tracing(level));
        }
        saved
    }
    pub(crate) const COUNT: usize = 5;
    fn blocked(&self) -> bool {
        matches!(self.entries[2], Some(Policy::BlockBus(true)))
    }
    pub(crate) fn set(&mut self, mut value: Policy) {
        let index = match value {
            Policy::Tracing(_) => 0,
            Policy::Thermal(_) => 1,
            // The cooling limit survives the lifetime of the installed image.
            Policy::Throttling(_) => return,
            Policy::BlockBus(_) => 2,
            Policy::Frequency { .. } => 3,
            Policy::Mitigation(_) => 4,
        };
        if let (Policy::Mitigation(update), Some(Policy::Mitigation(old))) =
            (&mut value, self.entries[index])
        {
            for (slot, last) in update.iter_mut().zip(old) {
                *slot = slot.or(last);
            }
        }
        self.entries[index] = Some(value);
    }
    pub(crate) fn get(&self, i: usize) -> Option<Policy> {
        self.entries[i]
    }
}

fn observe(flags: &mut Signals, locked: &mut u16, p: &mut impl Provider, r: kci::Response) {
    if r.notice() == Some(Notice::Lockup) && r.value < 16 {
        *locked |= 1 << r.value;
    }
    flags.accept(Target::Tpu, p, r);
}

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    pub(crate) fn healthy(&self) -> Result<()> {
        if let Some(code) = self.signals.crash() {
            return Err(Fault::Crash(code).into());
        }
        Ok(())
    }
    pub(crate) async fn command<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        request: Request<'_>,
    ) -> Result<u32> {
        let flags = &mut self.signals;
        let locked = &mut self.locked;
        let r = self
            .control
            .control(h, request, |r| observe(flags, locked, p, r))
            .await
            .map_err(queue)?;
        self.healthy()?;
        if r.code != 0 {
            return Err(Fault::Status(r.code).into());
        }
        Ok(r.value)
    }
    /// Consume one asynchronous firmware message, applying any platform
    /// votes before acknowledging them. Retry until the queue is empty.
    pub fn service<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
    ) -> Result<bool> {
        self.running()?;
        let flags = &mut self.signals;
        let locked = &mut self.locked;
        self.control
            .service(h, |r| observe(flags, locked, p, r))
            .map_err(queue)
            .and_then(|ready| self.healthy().map(|()| ready))
            .map_err(|e| self.fail(h, e))
    }
    /// Set the platform frequency floor independently of firmware throttling.
    pub async fn rate_floor<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        self.running()?;
        if khz == 0 {
            return Err(Invalid::Config.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = self.power.set(h, p, khz).await.map_err(resource);
        if result.is_ok() {
            self.image.as_mut().ok_or(Invalid::State)?.rate = Some(khz);
        }
        self.updated(h, result)
    }
    /// Last accepted cooling limit in kHz, including a staged limit.
    pub const fn cooling_limit(&self) -> Option<u32> {
        self.cooling
    }

    /// Supply a cooling ceiling in kHz. Zero requests a thermal pause.
    /// A powered-down device stages the limit for its next handshake.
    pub async fn throttle<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<()> {
        if matches!(
            self.state,
            State::Attached | State::Stopped | State::Suspended
        ) {
            self.cooling = Some(khz);
        } else {
            self.policy(h, p, Policy::Throttling(khz)).await?;
        }
        Ok(())
    }

    // linux: __edgetpu_thermal_set_rate. Never release a pre-existing
    // block. A rejected throttle still owes an unblock. Transport errors
    // or interrupted commands require firmware isolation and restart.
    pub(crate) async fn notify_rate<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        khz: u32,
    ) -> Result<u32> {
        let blocked = self.image.as_ref().ok_or(Invalid::State)?.saved.blocked();
        if !blocked {
            self.command(h, p, Request::BlockBus(true)).await?;
        }
        let result = self.command(h, p, Request::Throttling(khz)).await;
        if !blocked && matches!(result, Ok(_) | Err(Error::Device(Fault::Status(_)))) {
            match self.command(h, p, Request::BlockBus(false)).await {
                Err(Error::Device(Fault::Status(code))) => return Err(Fault::Unblock(code).into()),
                other => {
                    other?;
                }
            }
        }
        result
    }

    /// Set one runtime firmware policy. Returns the response value.
    pub async fn policy<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        policy: Policy,
    ) -> Result<u32> {
        self.running()?;
        let request = policy.request()?;
        enter(h, &mut self.state, State::Updating);
        let result = if let Policy::Throttling(khz) = policy {
            let value = self.notify_rate(h, p, khz).await;
            if value.is_ok() {
                self.cooling = Some(khz);
            }
            value
        } else {
            let value = self.command(h, p, request).await;
            if value.is_ok() {
                self.image.as_mut().ok_or(Invalid::State)?.saved.set(policy);
            }
            value
        };
        self.updated(h, result)
    }
    pub(crate) fn arm(&mut self, h: &(impl Clock + ?Sized)) {
        let t = self.cfg.timeouts;
        let active = self.clients.iter().flatten().any(|s| s.active);
        self.deadline = Some(h.now() + if active { t.active } else { t.dormant });
    }
    /// Next watchdog deadline. The caller schedules `heartbeat` no later
    /// than this time. The owner does not spawn a timer thread.
    pub const fn next_heartbeat(&self) -> Option<Instant> {
        self.deadline
    }
    /// Read a V3 usage report. A full reply confirms liveness even when
    /// firmware rejects the selected metrics version.
    pub async fn usage<'a, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        dst: &'a mut [u8],
    ) -> Result<Report<'a>> {
        self.running()?;
        if dst.len() < kci::USAGE {
            return Err(Invalid::Memory.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = self.command(h, p, Request::Usage(kci::Metrics::V3)).await;
        let result = self.updated(h, result);
        if self.state == State::Running {
            self.arm(h);
        }
        result?;
        self.control.usage(h, dst).map_err(queue)
    }
    /// Poll the software watchdog. When due, request a usage report.
    /// A timeout latches the watchdog and keeps all DMA pinned.
    pub async fn heartbeat<'a, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        dst: &'a mut [u8],
    ) -> Result<Option<Report<'a>>> {
        self.running()?;
        if self.deadline.is_none_or(|t| h.now() < t) {
            return Ok(None);
        }
        match self.usage(h, p, dst).await {
            Err(Error::Timeout { .. }) => {
                self.signals.watchdog();
                Err(self.fail(h, Fault::Watchdog.into()))
            }
            result => result.map(Some),
        }
    }
    /// Consume one complete log entry for a telemetry instance.
    pub fn log(
        &mut self,
        h: &(impl Barrier + ?Sized),
        index: usize,
        out: &mut [u8],
    ) -> Result<Option<Record>> {
        self.running()?;
        self.monitors
            .pair_mut(index)?
            .log
            .log(h, out)
            .map_err(queue)
    }
    /// Copy available firmware trace bytes.
    pub fn trace(
        &mut self,
        h: &(impl Barrier + ?Sized),
        index: usize,
        out: &mut [u8],
    ) -> Result<usize> {
        self.running()?;
        self.monitors
            .pair_mut(index)?
            .trace
            .read(h, out)
            .map_err(queue)
    }
    /// Copy available hardware tracing bytes, if enabled.
    pub fn hardware_trace(&mut self, h: &(impl Barrier + ?Sized), out: &mut [u8]) -> Result<usize> {
        self.running()?;
        self.monitors
            .hardware
            .as_mut()
            .ok_or(Invalid::Config)?
            .ring
            .read(h, out)
            .map_err(queue)
    }
}
