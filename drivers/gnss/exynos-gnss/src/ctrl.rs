//! Kepler handshake and transport.
//!
//! linux: gnss_link_device.c send_betp, rx_work and
//! gnss_keplerctl_device.c kepler_spi_irq_handler.
use crate::{BLOCK, BURST, Error, Fault, Invalid, Result, Wait, padded};
use core::time::Duration;
use gpio::{Direction, Gpio, Interrupt, Level, Line};
use hw::{
    Bound, Clock, Diag, Instant, Kind, Sleep,
    error::BusError,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use spi::{Client, Transfer, Word, Words};

/// Handshake and wake timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Ready IRQ deadline and fallback GPIO poll interval.
    pub ready: Bound,
    /// Minimum AP2GNSS pulse for a read burst.
    pub pulse: Duration,
    /// Host wake vote duration.
    pub wake: Duration,
}
impl Timeouts {
    /// GNSS_RDY_TIMEOUT, rx_work and WAKE_TIME with GPIO polling fallback.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(5000), us(100)),
        pulse: us(100),
        wake: ms(500),
    };
}
/// Logical lines with board-supplied polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pins<P> {
    /// AP2GNSS output.
    pub host: Line<P>,
    /// GNSS2AP input.
    pub ready: Line<P>,
}
/// Fixed transport configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config<P> {
    /// Chip select, SPI mode and frequency limit.
    pub client: Client,
    /// In-memory layout of SPI words.
    pub word: Word,
    /// Logical lines.
    pub pins: Pins<P>,
    /// Handshake bounds.
    pub timeouts: Timeouts,
}
impl<P: Copy + Eq> Config<P> {
    /// Byte-preserving 32-bit words, as on a byte-swapping host.
    pub const fn new(client: Client, pins: Pins<P>) -> Self {
        Self {
            client,
            pins,
            word: Word::Be32,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Check aliases, transfer format and nonzero handshakes.
    pub fn validate(self) -> Result<()> {
        if self.pins.host.pin == self.pins.ready.pin {
            return Err(Invalid::Pins.into());
        }
        if self.client.max_hz == 0
            || self.word.bytes() != 4
            || self.timeouts.ready.poll.is_zero()
            || self.timeouts.ready.limit.is_zero()
            || self.timeouts.pulse.is_zero()
        {
            return Err(Invalid::Timing.into());
        }
        Ok(())
    }
}
/// Lifecycle and bus occupancy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed.
    New,
    /// Either direction can start.
    Running,
    /// AP request held while awaiting the ready signal.
    Requesting,
    /// A full-duplex operation has started.
    Transmitting,
    /// A receive burst has started.
    Receiving,
    /// Wake events only.
    Suspended,
    /// Adapter recovery required.
    Failed,
    /// Host line inactive, wake voting ended.
    Stopped,
}
hw::staged! {State{
    New=>Attached,Running=>Running,Requesting=>Running,
    Transmitting=>Running,Receiving=>Running,Suspended=>Stopped,Failed=>Failed,Stopped=>Stopped
}}
/// Delivery status of the last operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// No payload offered.
    Idle,
    /// GPIO handshake only. No SPI write yet.
    Requested,
    /// SPI operation issued. Transmission may be partial or complete.
    InFlight,
    /// Transfer complete, even if later GPIO work failed.
    Complete,
}
/// Progress retained across adapter failures and cancellation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    /// Exact prefix of received bytes, including completed duplex replies.
    pub bytes: usize,
    /// Transmission state.
    pub tx: Tx,
}
impl Progress {
    const EMPTY: Self = Self {
        bytes: 0,
        tx: Tx::Idle,
    };
}
/// Observed GNSS2AP assertion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    generation: u64,
    captured: Option<Instant>,
}
impl Irq {
    /// Attach the capture time, using the same monotonic clock as the
    /// controller. A delayed event then only satisfies a handshake if
    /// it was captured between request assertion and the deadline.
    pub const fn at(self, observed: Instant) -> Self {
        Self {
            captured: Some(observed),
            ..self
        }
    }
    fn accepts(self, start: Instant, end: Instant) -> bool {
        match self.captured {
            Some(when) => (start..=end).contains(&when),
            None => true,
        }
    }
}
/// Read-only GNSS2AP line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqHandle<P> {
    line: Line<P>,
    generation: u64,
}
impl<P: Copy> IrqHandle<P> {
    fn event(&self) -> Irq {
        Irq {
            generation: self.generation,
            captured: None,
        }
    }

    /// Arm the persistent GNSS2AP level after a drain or before sleep.
    /// Keep the parent masked and synchronized during this worker call.
    /// A returned event requires service with the GPIO still masked.
    pub fn arm<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<Option<Irq>> {
        let outcome = self.line.arm_level(g, true).map_err(gpio_error)?;
        Ok((outcome == Level::Pending).then(|| self.event()))
    }

    /// Mask GPIO delivery and acknowledge the pin. Returns the live
    /// assertion after masking. Preserve any earlier captured event.
    pub fn mask<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<Option<Irq>> {
        Ok(self
            .line
            .mask_level(g)
            .map_err(gpio_error)?
            .then(|| self.event()))
    }

    /// Sample the active level. The host masks the source until serviced.
    pub fn take_irq<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &G,
    ) -> Result<Option<Irq>> {
        self.sample(|pin| g.get(pin))
    }
    /// Read the physical GNSS2AP level through an interrupt-side GPIO
    /// handle. The callback must leave the line direction unchanged.
    pub fn sample<E: BusError>(
        &self,
        read: impl FnOnce(P) -> core::result::Result<bool, E>,
    ) -> Result<Option<Irq>> {
        let high = read(self.line.pin).map_err(gpio_error)?;
        Ok(self.line.invert_if_needed(high).then(|| self.event()))
    }
}
fn gpio_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
fn spi_error(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Spi(k).into(),
    }
}

/// Exclusive owner of the Kepler SPI handshake.
#[must_use]
pub struct Controller<P> {
    cfg: Config<P>,
    state: State,
    generation: u64,
    retired: Option<Instant>,
    request_start: Instant,
    request_end: Instant,
    wake_until: Instant,
    pending: bool,
    progress: Progress,
}
impl<P> Controller<P> {
    /// Start generation of this controller. In-place recovery and
    /// wake-only suspend preserve the generation.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    /// Last transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last transfer's result, also valid after cancellation or recovery.
    pub const fn progress(&self) -> Progress {
        self.progress
    }
    /// Keep the host awake through this instant while running.
    pub const fn wake_until(&self) -> Instant {
        self.wake_until
    }
    /// Whether the host wake vote should remain asserted.
    pub fn wake_active(&self, now: Instant) -> bool {
        now < self.wake_until
    }
    /// End of the current transmit handshake, if any.
    pub const fn request_deadline(&self) -> Option<Instant> {
        if matches!(self.state, State::Requesting) {
            Some(self.request_end)
        } else {
            None
        }
    }
}
impl<P: Copy + Eq> Controller<P> {
    /// Validate before touching any hardware.
    pub fn new(cfg: Config<P>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::New,
            generation: 0,
            retired: None,
            request_start: Instant::ZERO,
            request_end: Instant::ZERO,
            wake_until: Instant::ZERO,
            pending: false,
            progress: Progress::EMPTY,
        })
    }
    /// Transport settings.
    pub const fn config(&self) -> Config<P> {
        self.cfg
    }
    /// Optionally claim pre-muxed pins while the parent IRQ is masked.
    /// Set electrical parameters first. Retry a failed setup before use.
    pub fn configure<G: Direction<Pin = P, Error: BusError> + Interrupt + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let p = self.cfg.pins;
        g.mask(p.ready.pin).map_err(gpio_error)?;
        p.host.set_direction(g, Some(false)).map_err(gpio_error)?;
        p.ready.set_direction(g, None).map_err(gpio_error)
    }
    /// Capture the IRQ pin without borrowing the data path. Refresh
    /// the handle after each successful [`Self::start`].
    pub const fn irq_handle(&self) -> IrqHandle<P> {
        IrqHandle {
            line: self.cfg.pins.ready,
            generation: self.generation,
        }
    }
    /// Record a masked interrupt for the next ready check or receive burst.
    /// Timestamp a queued interrupt with [`Irq::at`] to distinguish old
    /// input from an acknowledgement captured in the current window.
    /// Events timestamped no later than the previous completion are
    /// ignored. Check the live level for arrivals in the same clock tick.
    pub fn on_irq(&mut self, irq: Irq) {
        if irq.generation != self.generation
            || matches!((irq.captured,self.retired),(Some(at),Some(done)) if at<=done)
        {
            return;
        }
        if matches!(self.state, State::Running | State::Suspended)
            || self.state == State::Requesting && irq.accepts(self.request_start, self.request_end)
        {
            self.pending = true;
        }
    }
    /// Work observed by the IRQ owner or currently asserted.
    pub fn available<G: Gpio<Pin = P, Error: BusError> + ?Sized>(&self, g: &G) -> Result<bool> {
        Ok(self.pending || self.cfg.pins.ready.read(g).map_err(gpio_error)?)
    }
    fn drive<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
        asserted: bool,
    ) -> Result<()> {
        self.cfg.pins.host.write(g, asserted).map_err(gpio_error)
    }
    fn restore<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        self.pending = false;
        let ready = self.drive(g, false).and_then(|()| self.available(g));
        enter(
            h,
            &mut self.state,
            if ready.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        ready
    }
    /// Release AP2GNSS and check for data that arrived before attach.
    pub fn start<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        self.retired = None;
        self.restore(g, h)
    }
    /// Enter wake-only mode after draining pending input.
    pub fn suspend<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if self.available(g)? {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Sample the wake line and any interrupt captured during suspension.
    pub fn resume<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let ready = self.available(g)?;
        enter(h, &mut self.state, State::Running);
        Ok(ready)
    }
    /// Release an interrupted handshake after the host has idled SPI.
    pub fn recover<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<bool> {
        if !matches!(
            self.state,
            State::Failed | State::Requesting | State::Receiving | State::Transmitting
        ) {
            return Err(Invalid::State.into());
        }
        self.restore(g, h)
    }
    /// Leave the AP line inactive. Idle the bus first after cancellation.
    pub fn stop<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + ?Sized),
    ) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        self.pending = false;
        let release = self.drive(g, false);
        if release.is_ok() {
            self.wake_until = Instant::ZERO;
        }
        enter(
            h,
            &mut self.state,
            if release.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        release
    }
    fn hold(&mut self, now: Instant) {
        self.wake_until = now.saturating_add(self.cfg.timeouts.wake);
    }
    fn done<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        h: &(impl Diag + Clock + ?Sized),
        result: Result<()>,
        release: bool,
    ) -> Result<usize> {
        let line = if release {
            self.drive(g, false)
        } else {
            Ok(())
        };
        self.retired = Some(h.now());
        let clean = line.is_ok() && matches!(result, Ok(()) | Err(Error::Timeout { .. }));
        enter(
            h,
            &mut self.state,
            if clean { State::Running } else { State::Failed },
        );
        match (result, line) {
            (Err(Error::Gone), _) | (_, Err(Error::Gone)) => Err(Error::Gone),
            (Err(e), _) | (_, Err(e)) => Err(e),
            _ => Ok(self.progress.bytes),
        }
    }
    /// Assert AP2GNSS and arm a fresh ready deadline. Allows an IRQ-driven
    /// owner to sleep before [`Self::finish`]. Use [`Self::recover`] to abort.
    pub fn request<G: Gpio<Pin = P, Error: BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.progress = Progress {
            bytes: 0,
            tx: Tx::Requested,
        };
        self.pending = false;
        self.request_start = h.now();
        self.hold(self.request_start);
        self.request_end = self.cfg.timeouts.ready.deadline(self.request_start);
        enter(h, &mut self.state, State::Requesting);
        if let Err(e) = self.drive(g, true) {
            self.done(g, h, Err(e), true)?;
        }
        Ok(())
    }
    async fn transmit<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        s: &mut S,
        g: &G,
        h: &H,
        tx: &[u8],
        rx: &mut [u8],
    ) -> Result<()> {
        let bound = self
            .cfg
            .timeouts
            .ready
            .with_limit(self.request_end.since(h.now()));
        wait::until(h, Wait::Ready, bound, || {
            // A late worker may consume a timely IRQ, but a line first
            // sampled after the deadline is no longer an acknowledgement.
            if !self.pending && h.now() > self.request_end {
                return None;
            }
            match self.available(g) {
                Ok(false) => None,
                answer => Some(answer),
            }
        })
        .await??;
        self.pending = false;
        enter(h, &mut self.state, State::Transmitting);
        self.progress.tx = Tx::InFlight;
        // linux: misc_write zero-fills the partial final word.
        let prefix = tx.len() & !3;
        let mut tail = [0; 4];
        let last = tx.len() - prefix;
        tail[..last].copy_from_slice(&tx[prefix..]);
        let (head, end) = rx.split_at_mut(prefix);
        let mut ops = [
            Transfer::Duplex(&tx[..prefix], head),
            Transfer::Duplex(&tail, end),
        ];
        let range = usize::from(prefix == 0)..1 + usize::from(last != 0);
        s.transfer_words(h, self.cfg.client, self.cfg.word, &mut ops[range])
            .await
            .map_err(spi_error)?;
        self.progress = Progress {
            bytes: rx.len(),
            tx: Tx::Complete,
        };
        self.hold(h.now());
        Ok(())
    }
    /// Wait through the original deadline, clock one full-duplex message
    /// under a single chip select and release the AP request. A short
    /// destination leaves the request armed. Return the padded reply size.
    pub async fn finish<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        s: &mut S,
        g: &mut G,
        h: &H,
        tx: &[u8],
        rx: &mut [u8],
    ) -> Result<usize> {
        if self.state != State::Requesting {
            return Err(Invalid::State.into());
        }
        let n = length(tx, rx)?;
        let result = self.transmit(s, g, h, tx, &mut rx[..n]).await;
        self.done(g, h, result, true)
    }
    /// Request and finish a single write. Reject size errors before I/O.
    pub async fn exchange<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        s: &mut S,
        g: &mut G,
        h: &H,
        tx: &[u8],
        rx: &mut [u8],
    ) -> Result<usize> {
        length(tx, rx)?;
        self.request(g, h)?;
        self.finish(s, g, h, tx, rx).await
    }
    /// Read at most one [`BURST`] in independent SPI messages. A short
    /// destination ends the burst after the last whole [`BLOCK`]. Return
    /// zero without pulsing AP2GNSS if there is no pending data.
    pub async fn receive<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        s: &mut S,
        g: &mut G,
        h: &H,
        rx: &mut [u8],
    ) -> Result<usize> {
        self.receive_while(s, g, h, rx, |_| true).await
    }
    /// As [`Self::receive`], with a scheduling decision at each complete
    /// block while GNSS2AP remains high. Return false from `keep` to
    /// publish the prefix and allow a waiting writer to run. The callback
    /// receives the completed byte count and must never touch SPI or GPIO.
    /// linux: gnss_link_device.c rx_work, wait_rdy interlock.
    pub async fn receive_while<
        S: Words + ?Sized,
        G: Gpio<Pin = P, Error: BusError> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        s: &mut S,
        g: &mut G,
        h: &H,
        rx: &mut [u8],
        mut keep: impl FnMut(usize) -> bool,
    ) -> Result<usize> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if rx.len() < BLOCK {
            return Err(Invalid::Buffer(BLOCK).into());
        }
        self.progress = Progress::EMPTY;
        match self.available(g) {
            Ok(false) => return Ok(0),
            Ok(true) => self.pending = false,
            Err(e) => return self.done(g, h, Err(e), false),
        }
        enter(h, &mut self.state, State::Receiving);
        if let Err(e) = self.drive(g, true) {
            return self.done(g, h, Err(e), true);
        }
        wait::delay(h, self.cfg.timeouts.pulse).await;
        if let Err(e) = self.drive(g, false) {
            return self.done(g, h, Err(e), true);
        }
        for block in rx.as_chunks_mut::<BLOCK>().0.iter_mut().take(BURST / BLOCK) {
            if let Err(e) = s
                .transfer_words(
                    h,
                    self.cfg.client,
                    self.cfg.word,
                    &mut [Transfer::Read(block, 0)],
                )
                .await
            {
                return self.done(g, h, Err(spi_error(e)), false);
            }
            self.progress.bytes += BLOCK;
            self.hold(h.now());
            match self.available(g) {
                Ok(false) => break,
                Ok(true) if !keep(self.progress.bytes) => break,
                Ok(true) => (),
                Err(e) => return self.done(g, h, Err(e), false),
            }
        }
        self.done(g, h, Ok(()), false)
    }
}
fn length(tx: &[u8], rx: &[u8]) -> Result<usize> {
    let n = padded(tx.len()).ok_or(Invalid::Length(tx.len()))?;
    if rx.len() < n {
        return Err(Invalid::Buffer(n).into());
    }
    Ok(n)
}

#[cfg(kani)]
#[kani::proof]
fn capture_window() {
    let start: u64 = kani::any();
    let deadline: u64 = kani::any();
    kani::assume(start <= deadline);
    let capture: u64 = kani::any();
    let first = Instant::from_nanos(start);
    let end = Instant::from_nanos(deadline);
    let event = Irq {
        generation: 0,
        captured: None,
    }
    .at(Instant::from_nanos(capture));
    assert_eq!(
        event.accepts(first, end),
        capture >= start && capture <= deadline
    );
}
