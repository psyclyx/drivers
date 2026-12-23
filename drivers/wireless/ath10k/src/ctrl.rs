//! SNOC lifecycle, interrupt dispatch and asynchronous wrappers.
mod memory;
use crate::{
    Error, Fault, Invalid, Result, Wait,
    ce::{self, Engines},
    error::{BUSY, PROTOCOL, STATE},
    htc::{Htc, Phase, Rx, Service},
    regs,
    target::{Depths, Engine, FRAME, Profile},
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, Segment,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
pub(crate) use memory::overlap;

/// Protocol wait bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// HTC READY, including the second chance after polling the CE.
    pub ready: Bound,
    /// CONNECT_SERVICE responses.
    pub connect: Bound,
    /// HTC credits or CE space.
    pub submit: Bound,
    /// WMI service-ready and unified-ready phases.
    pub firmware: Bound,
    /// HTT version negotiation.
    pub version: Bound,
    /// Vdev or peer confirmation.
    pub operation: Bound,
    /// WMI echo or wake-on-wireless transition.
    pub barrier: Bound,
    /// Plain target suspend.
    pub suspend: Bound,
    /// Source queues empty.
    pub drain: Bound,
}
impl Timeouts {
    /// linux: ath10k_htc_wait_target, ath10k_htc_connect_service,
    /// ath10k_wmi_cmd_send, ath10k_htt_setup and ath10k_core_wait_for_suspend.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(2_000), us(100)),
        connect: Bound::new(ms(1_000), us(100)),
        submit: Bound::new(ms(3_000), us(100)),
        firmware: Bound::new(ms(5_000), us(100)),
        version: Bound::new(ms(3_000), us(100)),
        operation: Bound::new(ms(5_000), us(100)),
        barrier: Bound::new(ms(3_000), us(100)),
        suspend: Bound::new(ms(1_000), us(100)),
        drain: Bound::new(ms(5_000), us(100)),
    };
}

/// Immutable host parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Host-owned ring capacities.
    pub depths: Depths,
    /// Connect a log downlink when supported by the firmware.
    pub log: bool,
    /// Bounded waits.
    pub timeouts: Timeouts,
    /// The target may sleep while no CE interrupt is pending, after
    /// [`Radio::IdlePowerSave`] or [`Setting::Sleep`]. Any other access to
    /// a CE register then faults the bus. Touch them only between an
    /// interrupt and its acknowledgement, and do not probe for removal.
    ///
    /// linux: the note in ath10k_ce_per_engine_service.
    ///
    /// [`Radio::IdlePowerSave`]: crate::wmi::setting::Radio::IdlePowerSave
    /// [`Setting::Sleep`]: crate::wmi::setting::Setting::Sleep
    pub sleeps: bool,
}
impl Config {
    /// WCN3990 SNOC defaults.
    pub const LINUX: Self = Self {
        depths: Depths::LINUX,
        log: false,
        timeouts: Timeouts::LINUX,
        sleeps: false,
    };
    /// ICNSS2 host rings for use with [`Controller::with_profile`].
    pub const ADRASTEA: Self = Self {
        depths: Depths::ADRASTEA,
        sleeps: true,
        ..Self::LINUX
    };
}

/// Control owner lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Resources borrowed. No I/O yet.
    Attached,
    /// Setting up rings after the remote-service handoff.
    Configuring,
    /// HTC endpoint establishment in progress.
    Negotiating,
    /// Transport ready for WMI and HTT.
    Configured,
    /// Initializing resources and data queues.
    Starting,
    /// WLAN operational.
    Running,
    /// Waiting for target sleep acknowledgement.
    Suspending,
    /// Target asleep.
    Suspended,
    /// Waiting for firmware to acknowledge host wake.
    Resuming,
    /// Interrupts masked, awaiting remote stop or isolation.
    Quiesced,
    /// Remote service lost. No more MMIO before isolation and reset.
    Removed,
    /// Remote reset or isolation confirmed.
    Stopped,
    /// Hardware or protocol fault.
    Failed,
}
hw::staged! {
    State{
        Attached=>Attached,Configuring=>Handoff,Negotiating=>Reset,
        Configured=>Configured,Starting=>Handoff,Running=>Running,
        Suspending=>Handoff,Suspended=>Configured,Resuming=>Handoff,
        Quiesced=>Handoff,Removed=>Failed,Stopped=>Stopped,Failed=>Failed,
    }
}

/// Action requested of the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// No intervention.
    None,
    /// Poll this engine for completions.
    Service(Engine),
    /// Mask the host IRQ, stop the remote service and reset the subsystem.
    Restart,
    /// Prevent further device access before releasing memory.
    Isolate,
}

// Every queue owner used with this controller records both the
// reset count and the address of the exclusive read-index table.
// The host must still associate streams in separate address spaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Session {
    epoch: u64,
    indices: hw::BusAddr,
}

/// Host side of the SNOC transport. The caller owns the WLFW service
/// connection, bus clocks, SMMU and physical interrupt lines.
pub struct Controller<M, D> {
    pub(crate) mmio: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    epoch: u64,
    queues: Engines<D>,
    bindings: memory::Bindings,
    pub(crate) wdi: Option<crate::wdi::Lease>,
    pub(crate) htc: Htc,
    cursor: usize,
    fault: Option<Fault>,
    pub(crate) wake_seen: bool,
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate all CE allocations. No hardware or DMA access.
    pub fn new(mmio: M, buffers: ce::Buffers<D>, cfg: Config) -> Result<Self> {
        Self::with_profile(mmio, buffers, cfg, Profile::Ath10k)
    }
    /// Bind the firmware ABI before programming the copy engines.
    /// Use [`Profile::configuration`] in the matching WLFW request.
    pub fn with_profile(
        mmio: M,
        buffers: ce::Buffers<D>,
        cfg: Config,
        profile: Profile,
    ) -> Result<Self> {
        if !profile.valid() {
            return Err(Invalid::Ring.into());
        }
        let t = cfg.timeouts;
        if ![
            t.ready,
            t.connect,
            t.submit,
            t.firmware,
            t.version,
            t.operation,
            t.barrier,
            t.suspend,
            t.drain,
        ]
        .into_iter()
        .all(Bound::is_paced)
        {
            return Err(Invalid::Timing.into());
        }
        Ok(Self {
            mmio,
            bindings: memory::Bindings::default(),
            cfg,
            state: State::Attached,
            epoch: 0,
            queues: Engines::new(buffers, cfg.depths, profile)?,
            htc: Htc::new(),
            wdi: None,
            cursor: 0,
            fault: None,
            wake_seen: false,
        })
    }
    /// Firmware transport selected at attachment.
    pub const fn profile(&self) -> Profile {
        self.queues.profile
    }
    /// Last lifecycle transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current handshake and endpoint assignments.
    pub const fn htc(&self) -> &Htc {
        &self.htc
    }
    /// Last latched engine error.
    pub const fn fault(&self) -> Option<Fault> {
        self.fault
    }
    /// Separate interrupt-context access to CE status only. Mask and
    /// synchronize all parent vectors before removing the remote.
    /// Reacquire the descriptor after every [`Self::after_reset`].
    pub fn irq_handle(&self) -> ce::IrqHandle<M>
    where
        M: Clone,
    {
        ce::IrqHandle(self.mmio.clone(), self.session(), self.cfg.sleeps)
    }
    pub(crate) fn session(&self) -> Session {
        Session {
            epoch: self.epoch,
            indices: self.queues.index_table(),
        }
    }
    pub(crate) fn check_owner(&self, session: Session) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if self.session() != session {
            return Err(STATE);
        }
        Ok(())
    }
    /// Acknowledge the suspend exchange on CE2 and check for wake
    /// without consuming any new event. Mask and synchronize the parent
    /// first. Keep clocks and mappings active throughout this operation.
    /// A wake consumed while waiting for the suspend ACK is retained
    /// even if the wait is cancelled. On `true` resume immediately. On
    /// `false` re-enable the level-sensitive route before platform sleep.
    ///
    /// linux: ath10k_snoc_hif_suspend, ATH10K_SNOC_WAKE_IRQ and
    /// pmo_core_psoc_is_target_wake_up_received in suspend_noirq.
    pub fn wake_pending(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<bool> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if self.state != State::Suspended {
            return Err(STATE);
        }
        let check = || {
            let handle = ce::IrqHandle(&self.mmio, self.session(), self.cfg.sleeps);
            let irq = handle.take_irq(Engine::Event)?;
            if irq.misc != 0 {
                return Err(Fault::Engine(irq.engine as u8, irq.misc).into());
            }
            let ready = self.queues.event_ready(h)?;
            let pending = handle.pending()?;
            Ok(self.wake_seen || ready || pending & Engine::Event.bit() != 0)
        };
        let result = check();
        match result {
            Err(Error::Gone) => self.removed(h),
            Err(Error::Device(fault)) => {
                self.fault = Some(fault);
                enter(h, &mut self.state, State::Failed);
            }
            _ => {}
        }
        result
    }

    /// Apply a captured interrupt on the owning context. During target
    /// sleep a service indication requires resuming before polling.
    /// During a handoff continue the pending suspend or resume operation.
    /// Polling also works without interrupts.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: ce::Irq) -> Escalation {
        if self.state == State::Removed {
            return Escalation::Isolate;
        }
        if self.state == State::Failed {
            return Escalation::Restart;
        }
        if matches!(
            self.state,
            State::Attached | State::Stopped | State::Quiesced
        ) || irq.session != self.session()
        {
            return Escalation::None;
        }
        if irq.misc != 0 {
            self.fault = Some(Fault::Engine(irq.engine as u8, irq.misc));
            enter(h, &mut self.state, State::Failed);
            Escalation::Restart
        } else if irq.host != 0 {
            Escalation::Service(irq.engine)
        } else {
            Escalation::None
        }
    }
    /// Reset and removal escalation for a failed operation.
    #[must_use]
    pub const fn escalation(error: Error) -> Escalation {
        match error {
            Error::Gone => Escalation::Isolate,
            Error::Device(Fault::Rejected(..)) | Error::Invalid(_) | Error::Unsupported(_) => {
                Escalation::None
            }
            Error::Timeout { .. } | Error::Device(_) => Escalation::Restart,
        }
    }

    /// Configure after WLFW has accepted [`crate::target::configuration`]
    /// and entered mission mode. The remote must have reset all host
    /// engines. An error may leave live DMA, so call [`Self::quiesce`] and
    /// isolate before releasing the buffers.
    pub fn configure(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Configuring);
        match self.queues.configure(&self.mmio, h) {
            Ok(()) => {
                enter(h, &mut self.state, State::Negotiating);
                Ok(())
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }

    /// Submit one negotiation step. A returned wait label means to
    /// poll for the corresponding event before the next step. A
    /// completed negotiation returns `None`.
    ///
    /// linux: ath10k_core_start connects HTT before WMI.
    pub fn negotiate(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Option<Wait>> {
        if self.state != State::Negotiating {
            return Err(STATE);
        }
        match self.htc.phase() {
            Phase::ReadyPending => return Ok(Some(Wait::Ready)),
            Phase::Connecting(s) => return Ok(Some(Wait::Connect(s as u16))),
            Phase::Ready => {}
            Phase::Started => return Err(STATE),
        }
        let requested = [
            Service::Htt,
            Service::Htt2,
            Service::Htt3,
            Service::Wmi,
            Service::Log,
        ];
        let next = requested.into_iter().find(|&s| {
            let wanted = match s {
                Service::Htt2 | Service::Htt3 => self.profile().separate_endpoints(),
                Service::Log => self.cfg.log,
                _ => true,
            };
            wanted && self.htc.eid(s).is_none()
        });
        let result = if let Some(service) = next {
            self.htc.connect(service, |id, tx| {
                self.queues.submit(&self.mmio, h, id, tx, None)
            })
        } else {
            self.htc
                .start(|id, tx| self.queues.submit(&self.mmio, h, id, tx, None))
        };
        if result == Err(BUSY) {
            return Ok(Some(Wait::Submit(Service::Control as u16)));
        }
        result?;
        if let Some(service) = next {
            return Ok(Some(Wait::Connect(service as u16)));
        }
        enter(h, &mut self.state, State::Configured);
        Ok(None)
    }

    /// Negotiate HTC with the target. Safe to call again after a
    /// cancelled wait. No connection command is repeated in flight.
    pub async fn start_htc(&mut self, h: &(impl Hal + ?Sized), scratch: &mut [u8]) -> Result<()> {
        if scratch.len() < FRAME {
            return Err(Invalid::Space.into());
        }
        while let Some(label) = self.negotiate(h)? {
            let result = match label {
                Wait::Submit(_) => self.drain(h).await,
                Wait::Ready | Wait::Connect(_) => {
                    let bound = if label == Wait::Ready {
                        self.cfg.timeouts.ready
                    } else {
                        self.cfg.timeouts.connect
                    };
                    self.wait_for(h, scratch, label, bound, |event| match (label, event) {
                        (Wait::Ready, Rx::Ready(_)) => Ok(Some(())),
                        (Wait::Connect(a), Rx::Connected(s, _)) if a == s as u16 => Ok(Some(())),
                        (_, Rx::Credits | Rx::Notice(..)) => Ok(None),
                        _ => Err(PROTOCOL),
                    })
                    .await
                }
                _ => Err(STATE),
            };
            if let Err(e) = result {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        Ok(())
    }

    // A status probe accompanies every control wait, including waits
    // with an entirely DMA-based completion condition. A target that
    // sleeps cannot be asked.
    #[inline]
    pub(crate) fn present(&self) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if !self.cfg.sleeps {
            ce::read(&self.mmio, regs::CE_WRAP_INTR_SUM)?;
        }
        Ok(())
    }
    #[inline]
    fn active(&self) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if let Some(f) = self.fault {
            return Err(f.into());
        }
        match self.state {
            State::Negotiating
            | State::Configured
            | State::Starting
            | State::Running
            | State::Suspending
            | State::Resuming => Ok(()),
            _ => Err(STATE),
        }
    }

    // Only the sleep owner may use the CE transport between request
    // publication and completion. In particular, an ordinary poll
    // after cancellation would steal the pending acknowledgement.
    #[inline]
    fn traffic(&self) -> Result<()> {
        if matches!(self.state, State::Suspending | State::Resuming) {
            return Err(STATE);
        }
        self.active()
    }

    #[inline]
    fn received<'a>(&mut self, id: Engine, bytes: &'a [u8]) -> Result<Option<Rx<'a>>> {
        let (event, credit) = self.htc.receive(id, bytes)?;
        if credit {
            self.queues.release_wmi();
        }
        // A cancelled handshake may already have consumed the only
        // wake notification. Remember it before calling the observer.
        if matches!(self.state, State::Suspending | State::Resuming) && event.requests_wake() {
            self.wake_seen = true;
        }
        Ok(Some(event))
    }

    /// Poll a specific receive CE. The caller may retry a small output
    /// buffer without losing the completion.
    #[inline]
    pub fn poll_engine<'a>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: Engine,
        dst: &'a mut [u8],
    ) -> Result<Option<Rx<'a>>> {
        self.traffic()?;
        if let Some(n) = self.queues.receive(&self.mmio, h, id, dst)? {
            return self.received(id, &dst[..n]);
        }
        Ok(None)
    }

    /// Fair round-robin receive poll. Each call consumes at most one
    /// frame. HTC credit-only records count as work.
    #[inline]
    pub fn poll<'a>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dst: &'a mut [u8],
    ) -> Result<Option<Rx<'a>>> {
        self.traffic()?;
        self.next_frame(h, dst)
    }

    #[inline]
    fn next_frame<'a>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dst: &'a mut [u8],
    ) -> Result<Option<Rx<'a>>> {
        for _ in 0..Engine::RX.len() {
            let id = Engine::RX[self.cursor];
            self.cursor = (self.cursor + 1) % Engine::RX.len();
            if let Some(n) = self.queues.receive(&self.mmio, h, id, dst)? {
                return self.received(id, &dst[..n]);
            }
        }
        Ok(None)
    }

    /// Reclaim CE source descriptors, independent of the firmware's HTT
    /// TX statuses.
    #[inline]
    pub fn reclaim(&mut self, h: &(impl Barrier + ?Sized), id: Engine) -> Result<u32> {
        self.traffic()?;
        self.queues.reclaim(h, id)
    }

    /// Submit one WMI or HTT payload without waiting or queueing on
    /// failure. `Invalid::Busy` means to poll and retry.
    #[inline]
    pub fn send(
        &mut self,
        h: &(impl Barrier + ?Sized),
        service: Service,
        body: &[u8],
    ) -> Result<()> {
        if !matches!(service, Service::Wmi | Service::Htt) {
            return Err(Invalid::Route.into());
        }
        self.traffic()?;
        self.enqueue(h, service, body, None, None)
    }
    #[inline]
    pub(crate) fn send_packet(
        &mut self,
        h: &(impl Barrier + ?Sized),
        body: &[u8; 20],
        prefetch: Segment,
        class: Option<ce::Classifier>,
    ) -> Result<()> {
        self.traffic()?;
        self.enqueue(h, Service::Htt, body, Some(prefetch), class)
    }
    #[inline]
    fn enqueue(
        &mut self,
        h: &(impl Barrier + ?Sized),
        service: Service,
        body: &[u8],
        prefetch: Option<Segment>,
        class: Option<ce::Classifier>,
    ) -> Result<()> {
        self.htc.send(service, body, prefetch, |id, tx| {
            self.queues.submit(&self.mmio, h, id, tx, class)
        })
    }

    /// Wait for a matching event while the caller demultiplexes other
    /// traffic. A non-matching event must be processed before returning
    /// `Ok(None)`, as the workspace will be reused on the next poll.
    pub async fn wait_for<T>(
        &mut self,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        label: Wait,
        bound: Bound,
        inspect: impl FnMut(Rx<'_>) -> Result<Option<T>>,
    ) -> Result<T> {
        self.traffic()?;
        self.wait_control(h, scratch, label, bound, inspect).await
    }

    pub(crate) async fn wait_control<T>(
        &mut self,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        label: Wait,
        bound: Bound,
        mut inspect: impl FnMut(Rx<'_>) -> Result<Option<T>>,
    ) -> Result<T> {
        if scratch.len() < FRAME {
            return Err(Invalid::Space.into());
        }
        self.active()?;
        if !bound.is_paced() {
            return Err(Invalid::Timing.into());
        }
        wait::until(h, label, bound, || {
            let mut probe = || {
                self.present()?;
                match self.next_frame(h, scratch)? {
                    Some(frame) => inspect(frame),
                    None => Ok(None),
                }
            };
            probe().transpose()
        })
        .await?
    }

    /// Wait for credit or descriptor space and deliver any side traffic.
    pub async fn send_wait(
        &mut self,
        h: &(impl Hal + ?Sized),
        service: Service,
        body: &[u8],
        scratch: &mut [u8],
        deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        self.traffic()?;
        self.send_control(h, service, body, scratch, deliver).await
    }

    pub(crate) async fn send_control(
        &mut self,
        h: &(impl Hal + ?Sized),
        service: Service,
        body: &[u8],
        scratch: &mut [u8],
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        if !matches!(service, Service::Wmi | Service::Htt) {
            return Err(Invalid::Route.into());
        }
        if scratch.len() < FRAME {
            return Err(Invalid::Space.into());
        }
        self.active()?;
        wait::until(
            h,
            Wait::Submit(service as u16),
            self.cfg.timeouts.submit,
            || {
                let mut probe = || {
                    self.present()?;
                    match self.enqueue(h, service, body, None, None) {
                        Err(e) if e == BUSY => {
                            if let Some(frame) = self.next_frame(h, scratch)? {
                                deliver(frame)?;
                            }
                            Ok(None)
                        }
                        result => result.map(Some),
                    }
                };
                probe().transpose()
            },
        )
        .await?
    }

    /// Drain the host-to-firmware engines. The caller also waits for any
    /// outstanding HTT packets before initiating system sleep.
    pub async fn drain(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.traffic()?;
        self.drain_control(h).await
    }

    pub(crate) async fn drain_control(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.active()?;
        wait::until(h, Wait::Drain, self.cfg.timeouts.drain, || {
            let mut probe = || {
                self.present()?;
                for id in Engine::TX {
                    self.queues.reclaim(h, id)?;
                }
                Ok(self.queues.ready().then_some(()))
            };
            probe().transpose()
        })
        .await?
    }

    /// Latch an out-of-band crash or surprise removal without any MMIO
    /// or DMA access. Mask all external CE interrupts first and stop
    /// polling their detached handles. Keep every allocation pinned
    /// until both the remote and any IPA transfer engines are isolated.
    /// Call [`Self::after_reset`] only after isolation is confirmed.
    pub fn removed(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Removed);
    }
    /// Mask CE interrupts and prevent further submissions before shutting
    /// down the firmware service. This does not revoke remote DMA rights.
    /// A target that sleeps keeps its own masks, as with Linux: mask the
    /// external interrupts instead.
    pub fn quiesce(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Removed {
            return Err(Error::Gone);
        }
        if matches!(
            self.state,
            State::Stopped | State::Attached | State::Quiesced
        ) {
            return Ok(());
        }
        if !self.cfg.sleeps
            && let Err(e) = self.queues.interrupts(&self.mmio, false)
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Quiesced);
        Ok(())
    }
    /// End the session after the host has reset or isolated the target.
    /// No MMIO, permitting recovery from surprise removal.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.epoch = self.epoch.wrapping_add(1);
        self.queues.release_wmi();
        self.htc = Htc::new();
        self.cursor = 0;
        self.fault = None;
        self.wake_seen = false;
        self.wdi = None;
        self.bindings = memory::Bindings::default();
        enter(h, &mut self.state, State::Stopped);
    }
    /// Return the mappings. Keep them pinned until remote stop or isolation.
    pub fn into_buffers(self) -> ce::Buffers<D> {
        self.queues.into_buffers()
    }
}
