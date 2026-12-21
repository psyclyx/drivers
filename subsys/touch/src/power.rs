//! Touchscreen power and bus handoff sequencing.
//!
//! A [`Session`] represents one IRQ, one panel and its power votes.
//! Only lend the session a granted bus. The caller must exclude competing
//! workers, including IRQ-driven reports, during an operation. On error
//! or cancellation keep ownership, recover bus transactions and call
//! [`Session::stop`]. A failed stop can itself be retried. The caller
//! must commit an empty [`crate::Frame`] when service is interrupted.

use core::future::Future;
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter};

/// Pin states selected by the worker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// The host owns the bus and can communicate with the powered panel.
    Active,
    /// Park the host pins for deep sleep or a hub takeover. Retain power.
    Sleep,
    /// Put the pins in a safe state for power removal.
    Released,
}

/// Board-independent operations supplied by a pin and power controller.
/// Power changes are idempotent. All methods run in worker context.
pub trait Platform {
    /// Provider's error vocabulary.
    type Error: BusError;
    /// Mask IRQ forwarding, synchronize current handlers and discard
    /// stale GPIO pending state. Return only when safe to change pins.
    fn quiesce<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Commit or withdraw supply requests in electrical order.
    fn supplies<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        on: bool,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Pulse hardware reset and wait for recovery using board timings.
    fn reset<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Select the controller's pin state.
    fn select(&mut self, mode: Mode) -> Result<(), Self::Error>;
    /// Sample the logical attention signal, even while masked.
    fn asserted(&self) -> Result<bool, Self::Error>;
    /// Clear stale GPIO status and enable IRQ forwarding. Return whether
    /// attention is already asserted and the worker must run immediately.
    fn enable(&mut self) -> Result<bool, Self::Error>;
}

/// A failed operation, retaining provider and device detail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<D, P> {
    /// The current state cannot enter this operation.
    State,
    /// Pin, synchronization or power operation failed.
    Platform(P),
    /// A vendor protocol operation failed.
    Panel(D),
}
impl<D: BusError, P: BusError> BusError for Error<D, P> {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::State => Kind::Invalid,
            Self::Panel(e) => e.bus_kind(),
            Self::Platform(e) => e.bus_kind(),
        }
    }
}

/// Controller-specific operations serialized by the worker. The panel
/// implementation borrows any scratch, image or calibration storage.
/// Hardware reset points are chosen by the vendor protocol.
pub trait Panel<B: ?Sized> {
    /// Vendor error vocabulary.
    type Error: BusError;
    /// Cold start, including reset, download or adoption as required.
    fn start<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        platform: &mut P,
    ) -> impl Future<Output = Result<(), Error<Self::Error, P::Error>>>;
    /// Enter sleep with the bus still accessible and IRQ quiesced.
    fn suspend<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        platform: &mut P,
    ) -> impl Future<Output = Result<(), Error<Self::Error, P::Error>>>;
    /// Leave sleep and restore application settings before IRQ delivery.
    fn resume<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        platform: &mut P,
    ) -> impl Future<Output = Result<(), Error<Self::Error, P::Error>>>;
}

/// Electrical and service state. IRQ workers may use the bus only while
/// [`State::Running`] or [`State::Wake`] with ownership confirmed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum State {
    /// No supply requests held.
    #[default]
    Off,
    /// Transition in progress or interrupted. Stop before reusing.
    Busy,
    /// Powered, IRQ quiesced, active pins selected.
    Ready,
    /// Normal report delivery.
    Running,
    /// Gesture sensing, active pins retained and local IRQ armed.
    Wake,
    /// IRQ synchronized, panel asleep and pins parked.
    Asleep,
}
hw::staged! {
State{Off=>Stopped,Busy=>Handoff,Ready=>Configured,Running=>Running,Wake=>Configured,Asleep=>Stopped,}
}

/// Persistent per-panel service state.
#[derive(Default)]
pub struct Session {
    state: State,
}

impl Session {
    /// Begin with the panel off and no outstanding work.
    pub const fn new() -> Self {
        Self { state: State::Off }
    }
    /// Inspect progress after any operation, including cancellation.
    pub const fn state(&self) -> State {
        self.state
    }

    /// Power up for pre-start work such as a firmware check. The caller
    /// can proceed directly to [`Self::start`] when no check is needed.
    pub async fn prepare<H: Sleep + Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        h: &H,
        p: &mut P,
    ) -> Result<(), Error<Kind, P::Error>> {
        if self.state != State::Off {
            return Err(Error::State);
        }
        self.prepare_off(h, p).await.map_err(Error::Platform)
    }
    async fn prepare_off<H: Sleep + Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        h: &H,
        p: &mut P,
    ) -> Result<(), P::Error> {
        enter(h, &mut self.state, State::Busy);
        p.quiesce(h).await?;
        p.supplies(h, true).await?;
        p.select(Mode::Active)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    fn arm<H: Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        target: State,
        h: &H,
        p: &mut P,
    ) -> Result<bool, P::Error> {
        let ready = p.enable()?;
        enter(h, &mut self.state, target);
        Ok(ready)
    }
    /// Start from off or a prepared state. A true result requests
    /// immediate report service, even without a new edge.
    pub async fn start<
        B: ?Sized,
        D: Panel<B> + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Platform + ?Sized,
    >(
        &mut self,
        panel: &mut D,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<bool, Error<D::Error, P::Error>> {
        if self.state == State::Off {
            self.prepare_off(h, p).await.map_err(Error::Platform)?;
        }
        if self.state != State::Ready {
            return Err(Error::State);
        }
        enter(h, &mut self.state, State::Busy);
        panel.start(bus, h, p).await?;
        self.arm(State::Running, h, p).map_err(Error::Platform)
    }
    /// Quiesce reports, put the powered controller to sleep and park
    /// the pins. The caller may now cede bus ownership.
    pub async fn suspend<
        B: ?Sized,
        D: Panel<B> + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Platform + ?Sized,
    >(
        &mut self,
        panel: &mut D,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<(), Error<D::Error, P::Error>> {
        if self.state != State::Running {
            return Err(Error::State);
        }
        enter(h, &mut self.state, State::Busy);
        p.quiesce(h).await.map_err(Error::Platform)?;
        panel.suspend(bus, h, p).await?;
        p.select(Mode::Sleep).map_err(Error::Platform)?;
        enter(h, &mut self.state, State::Asleep);
        Ok(())
    }
    /// Suspend a panel configured to deliver wake gestures. Retain
    /// active pins and bus ownership. Arm system wake routing on the
    /// host after this returns and service a true result immediately.
    pub async fn suspend_wake<
        B: ?Sized,
        D: Panel<B> + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Platform + ?Sized,
    >(
        &mut self,
        panel: &mut D,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<bool, Error<D::Error, P::Error>> {
        if self.state != State::Running {
            return Err(Error::State);
        }
        enter(h, &mut self.state, State::Busy);
        p.quiesce(h).await.map_err(Error::Platform)?;
        panel.suspend(bus, h, p).await?;
        self.arm(State::Wake, h, p).map_err(Error::Platform)
    }

    /// Repeat panel initialization after firmware loss without cycling
    /// shared rails. Release outstanding contacts in the input sink first.
    /// A gesture session resumes its previous sensing policy. Call only
    /// for a panel whose start procedure supports reinitialization.
    pub async fn reload<
        B: ?Sized,
        D: Panel<B> + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Platform + ?Sized,
    >(
        &mut self,
        panel: &mut D,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<bool, Error<D::Error, P::Error>> {
        let next = self.state;
        if !matches!(next, State::Running | State::Wake) {
            return Err(Error::State);
        }
        enter(h, &mut self.state, State::Busy);
        p.quiesce(h).await.map_err(Error::Platform)?;
        panel.start(bus, h, p).await?;
        if next == State::Wake {
            panel.suspend(bus, h, p).await?;
        }
        self.arm(next, h, p).map_err(Error::Platform)
    }

    /// After ownership is restored, wake the controller and re-enable
    /// interrupts. A true result requests immediate report service.
    pub async fn resume<
        B: ?Sized,
        D: Panel<B> + ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Platform + ?Sized,
    >(
        &mut self,
        panel: &mut D,
        bus: &mut B,
        h: &H,
        p: &mut P,
    ) -> Result<bool, Error<D::Error, P::Error>> {
        let wake = self.state == State::Wake;
        if !wake && self.state != State::Asleep {
            return Err(Error::State);
        }
        enter(h, &mut self.state, State::Busy);
        if wake {
            p.quiesce(h).await.map_err(Error::Platform)?;
        }
        p.select(Mode::Active).map_err(Error::Platform)?;
        panel.resume(bus, h, p).await?;
        self.arm(State::Running, h, p).map_err(Error::Platform)
    }
    /// With ownership held, mask the source, release pins and withdraw
    /// power requests. Valid after a cancelled or failed transition.
    pub async fn stop<H: Sleep + Diag + ?Sized, P: Platform + ?Sized>(
        &mut self,
        h: &H,
        p: &mut P,
    ) -> Result<(), P::Error> {
        if self.state != State::Off {
            enter(h, &mut self.state, State::Busy);
            p.quiesce(h).await?;
            p.select(Mode::Released)?;
            p.supplies(h, false).await?;
            enter(h, &mut self.state, State::Off);
        }
        Ok(())
    }
}
