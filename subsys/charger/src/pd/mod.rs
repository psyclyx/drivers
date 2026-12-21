//! USB PD 2.0 and 3.x SPR policy engine.
//!
//! Start with [`Port::worker`] on a powered port whose CC direction,
//! orientation and VBUS are already established. The PHY handles CRC,
//! GoodCRC, bit timing and the hardware retry counter. [`Worker`]
//! handles message IDs, revision negotiation, sink transmit permission,
//! request and power transition deadlines, unsolicited packets and
//! reset. [`Port`] retains all link state between workers.
//!
//! [`Worker::poll`] handles one pending packet without waiting for a new
//! IRQ. A simultaneous reply is retained even when a transmission loses
//! arbitration. Drain [`Fault::Preempted`] before sending again. On a
//! cancelled operation or a lost packet isolate the load, quiesce and
//! recover the PHY and issue a hard reset or detach.
//!
//! linux: `drivers/usb/typec/tcpm/tcpm.c`, `drivers/usb/pd/policy_engine.c`
//! and `google_dc_pps.c`.
use crate::{Error, Fault, Invalid, Limits, Result};
use core::{future::Future, time::Duration};
use hw::{
    Bound, Diag, Instant, Sleep,
    error::BusError,
    lifecycle::enter,
    time::{ms, s, us},
};
use usb_pd::{
    Completion, Frame, Message, Reset, Revision, Roles, Sequence, caps::Caps, power::Request,
};

mod contracts;
mod exchange;
mod sink;
mod source;
mod swap;
pub use contracts::Contract;
pub use sink::Pps;
pub use source::Decision;
pub use swap::{Change, Swap};

/// Hardware reset or loss of synchronization. Takes precedence over
/// simultaneous RX and TX completions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interrupt {
    /// Port disconnected.
    Detach,
    /// Received hard reset or completed hard reset signal.
    Hard,
    /// Fast role swap indication.
    Fast,
    /// Dropped or corrupt hardware packet.
    Loss,
}
/// One atomic PHY report. CC, BC and vendor causes stay with the
/// concrete adapter for independent processing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Report {
    /// Hardware TX outcome if a transmission finished.
    pub tx: Option<Completion>,
    /// Simultaneous incoming packet, if any.
    pub rx: Option<Frame>,
    /// Priority event.
    pub interrupt: Option<Interrupt>,
}
/// Outgoing hardware operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// One complete SOP packet.
    Message(Frame),
    /// Reset signaling with negotiated retry budget.
    Signal(Reset, Revision),
}
/// Source and sink collision avoidance after a PD 3 contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arbitration {
    /// Check Rp for SinkTxOK.
    Sink,
    /// Advertise SinkTxNG before initiating source traffic.
    Block,
    /// Return to SinkTxOK.
    Release,
}
/// Sink disconnect threshold during contract or role transitions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Threshold {
    /// Relax detection while VBUS changes. The target contract is
    /// absent during a power role swap.
    Transition(Option<Contract>),
    /// Restore the implicit Type-C threshold.
    Implicit,
    /// Set the threshold for the newly confirmed agreement.
    Explicit(Contract),
}
/// CC arbitration and VBUS disconnect monitoring. Some controllers
/// integrate these functions with the PHY. Others use a separate PMIC.
pub trait Lines<B: ?Sized> {
    /// Transport failure.
    type Error: BusError;
    /// Apply or sample collision avoidance. Return false while blocked.
    fn arbitrate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: Arbitration,
    ) -> impl Future<Output = core::result::Result<bool, Self::Error>>;
    /// Change the hardware disconnect threshold when this feature is
    /// part of the PHY or a bound supply controller.
    fn threshold<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setting: Threshold,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
/// A running PHY. The host must relay disconnect and hard reset even if
/// no normal packet is pending. Deliver each hardware event exactly once.
pub trait Phy<B: ?Sized>: Lines<B> {
    /// Change automatic GoodCRC fields after negotiation or role swap.
    fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Take the current interrupt report without waiting for a new packet.
    fn poll<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<Report, Self::Error>>;
    /// Submit and wait for the hardware outcome under the PHY deadline.
    /// A collision before submission counts as Discarded.
    fn transmit<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        tx: Tx,
    ) -> impl Future<Output = core::result::Result<Report, Self::Error>>;
}
/// Wire and transition timers.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// tSinkWaitCap.
    pub caps: Bound,
    /// tSenderResponse.
    pub response: Bound,
    /// tPSTransition.
    pub power: Bound,
    /// tSrcTransition.
    pub source: Duration,
    /// tSinkRequest after Wait.
    pub retry: Duration,
    /// tSinkTx.
    pub sink_tx: Duration,
    /// PPS request refresh interval.
    pub refresh: Duration,
    /// Maximum PPS contract lifetime without renewal.
    pub expiry: Duration,
    /// Structured VDM reply timeout.
    pub vdm: Bound,
    /// tVDMBusy holdoff before a structured alternate-mode retry.
    pub vdm_busy: Duration,
    /// Mode entry and exit.
    pub mode: Bound,
    /// tPSSourceOff.
    pub off: Bound,
    /// tPSSourceOn.
    pub on: Bound,
    /// tVCONNSourceOn.
    pub vconn: Bound,
    /// tSwapSourceStart.
    pub start: Duration,
    /// tVCONNStable.
    pub stable: Duration,
}
impl Timeouts {
    /// linux: `include/linux/usb/pd.h` and `google_dc_pps.c`.
    pub const LINUX: Self = Self {
        caps: Bound::new(ms(310), us(200)),
        response: Bound::new(ms(60), us(100)),
        power: Bound::new(ms(500), us(200)),
        source: ms(35),
        retry: ms(100),
        sink_tx: ms(16),
        refresh: s(9),
        expiry: s(10),
        vdm: Bound::new(ms(30), us(100)),
        vdm_busy: ms(100),
        mode: Bound::new(ms(100), us(100)),
        off: Bound::new(ms(920), us(200)),
        on: Bound::new(ms(480), us(200)),
        vconn: Bound::new(ms(100), us(100)),
        start: ms(20),
        stable: ms(50),
    };
}
/// Prevalidated local capabilities and board-independent safety limits.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Local sink PDOs, absent on source-only ports.
    pub sink: Option<Caps>,
    /// Local source PDOs, absent on sink-only ports.
    pub source: Option<Caps>,
    /// Local ceiling for the PD revision.
    pub revision: Revision,
    /// Combined path, device, cable and thermal bounds.
    pub limits: Limits,
    /// Advertise no USB suspend in generated requests.
    pub no_suspend: bool,
    /// Protocol deadlines.
    pub timeouts: Timeouts,
}
/// Protocol lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No cable.
    Detached,
    /// Active operation. Cancellation leaves this marker set.
    Busy,
    /// Ready for another request or interrupt.
    Ready,
    /// Hard reset seen. Restore safe power and reattach.
    Reset,
    /// Hardware fast role swap requires immediate protocol work.
    Fast,
    /// Port requires reset or physical detach.
    Failed,
}
hw::staged! {
    State{
        Detached=>Attached,
        Busy=>Handoff,
        Ready=>Running,
        Reset=>Reset,
        Fast=>Handoff,
        Failed=>Failed,
    }
}
/// One unsolicited or requested packet delivered to the port owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Source advertised new PDOs. [`Port::offers`] was updated.
    Offers(Message),
    /// Partner sink advertisement.
    Sink(Message),
    /// Partner requests a new contract. Decide with [`Worker::answer`].
    Request(Contract),
    /// An invalid request was automatically rejected.
    InvalidRequest,
    /// Local capabilities or a soft reset response was sent.
    Responded(u8),
    /// A role swap request awaits a decision.
    Swap(Swap),
    /// Partner alert. The platform must handle protection trips.
    Alert(usb_pd::status::Alert),
    /// Other traffic, including alternate-mode requests and attention.
    Packet(Frame),
}
/// Per-port persistent protocol state. Keep it across workers, including
/// while the platform suspends. PPS requires a wakeup before expiry.
pub struct Port {
    cfg: Config,
    state: State,
    roles: Roles,
    seq: [Sequence; 3],
    offers: Option<Message>,
    advertised: Option<Message>,
    pdp: Option<u8>,
    contract: Option<Contract>,
    refreshed: Instant,
    retry: Instant,
    queued: Option<Frame>,
    deferred: Option<Frame>,
    proposal: Option<Contract>,
    proposal_at: Instant,
    answering_caps: Option<Instant>,
    swap: Option<Swap>,
    negotiating: bool,
    changing: bool,
    blocked: bool,
    vconn: bool,
    // Invalidate discovery results on detach, reset or loss of sync.
    pub(super) epoch: u64,
    // Managed DP session and whether an active cable is also in mode.
    pub(super) modal: Option<bool>,
}
impl Port {
    /// Reject impossible limits and unusable timer relationships.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.revision == Revision::R1 || (cfg.sink.is_none() && cfg.source.is_none()) {
            return Err(Invalid::Role.into());
        }
        let t = cfg.timeouts;
        if t.refresh.is_zero()
            || t.vdm_busy.is_zero()
            || t.refresh >= t.expiry
            || t.expiry > s(10)
            || t.source >= t.power.limit
            || [
                t.caps, t.response, t.power, t.vdm, t.mode, t.on, t.off, t.vconn,
            ]
            .iter()
            .any(|b| b.limit.is_zero() || b.poll.is_zero())
        {
            return Err(Invalid::Time.into());
        }
        contracts::validate(&cfg)?;
        Ok(Self {
            cfg,
            state: State::Detached,
            roles: Roles {
                host: false,
                source: false,
                revision: cfg.revision,
            },
            seq: [Sequence::default(); 3],
            offers: None,
            advertised: None,
            pdp: None,
            contract: None,
            refreshed: Instant::ZERO,
            retry: Instant::ZERO,
            queued: None,
            deferred: None,
            proposal_at: Instant::ZERO,
            answering_caps: None,
            proposal: None,
            swap: None,
            negotiating: false,
            changing: false,
            blocked: false,
            vconn: false,
            epoch: 0,
            modal: None,
        })
    }
    /// Protocol lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current GoodCRC fields while attached.
    pub const fn roles(&self) -> Roles {
        self.roles
    }
    /// Whether this side supplies VCONN.
    pub const fn vconn(&self) -> bool {
        self.vconn
    }
    /// A managed Alt Mode session owns the mux. Before requesting a data
    /// role swap, exit the mode and return the lanes to USB. A session
    /// using an active cable also keeps VCONN until exit.
    pub const fn in_mode(&self) -> bool {
        self.modal.is_some()
    }
    fn invalidate_mode(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
        self.modal = None;
    }
    pub(super) const fn vdm_busy(&self) -> Duration {
        self.cfg.timeouts.vdm_busy
    }
    /// Current partner advertisement.
    pub const fn offers(&self) -> Option<Message> {
        self.offers
    }
    /// First allowed request time after Wait.
    pub const fn retry_at(&self) -> Instant {
        self.retry
    }
    /// A simultaneous packet needs service.
    pub const fn pending(&self) -> bool {
        self.queued.is_some() || self.deferred.is_some()
    }
    /// Explicit contract only while valid and synchronized.
    pub fn contract(&self, now: Instant) -> Option<Contract> {
        self.contract
            .filter(|_| self.state == State::Ready && !self.expired(now))
    }
    /// Next keepalive deadline for the sink of a PPS contract.
    pub fn refresh_at(&self) -> Option<Instant> {
        if !self.roles.source && self.contract.is_some_and(Contract::pps) {
            Some(self.refreshed + self.cfg.timeouts.refresh)
        } else {
            None
        }
    }
    fn expired(&self, now: Instant) -> bool {
        self.contract.is_some_and(Contract::pps)
            && now.since(self.refreshed) >= self.cfg.timeouts.expiry
    }
    fn clear(&mut self) {
        self.invalidate_mode();
        self.contract = None;
        self.queued = None;
        self.deferred = None;
        self.offers = None;
        self.advertised = None;
        self.pdp = None;
        self.proposal = None;
        self.answering_caps = None;
        self.swap = None;
        self.retry = Instant::ZERO;
        self.seq = [Sequence::default(); 3];
        self.negotiating = false;
        self.changing = false;
        self.blocked = false;
    }
    /// Invalidate all state on physical disconnection. Quiesce the PHY
    /// before reusing it, including after interrupted transfers.
    pub fn detach(&mut self, h: &(impl Diag + ?Sized)) {
        self.clear();
        self.vconn = false;
        enter(h, &mut self.state, State::Detached);
    }
    /// Bind the retained protocol state to a running PHY for a worker call.
    pub fn worker<'a, B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized>(
        &'a mut self,
        phy: &'a mut P,
        b: &'a mut B,
        h: &'a H,
    ) -> Worker<'a, B, P, H> {
        Worker {
            port: self,
            phy,
            b,
            h,
        }
    }
}
/// Exclusive worker for a bound port. All sleeps are protocol delays
/// or bounded waits. The adapter applies its own transport deadlines.
pub struct Worker<'a, B: ?Sized, P: ?Sized, H: ?Sized> {
    pub(super) port: &'a mut Port,
    pub(super) phy: &'a mut P,
    pub(super) b: &'a mut B,
    pub(super) h: &'a H,
}
impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    /// Borrow the persistent state.
    pub fn port(&self) -> &Port {
        self.port
    }
    /// Monotonic time at this worker.
    pub fn now(&self) -> Instant {
        self.h.now()
    }
    fn begin(&mut self, outbound: bool) -> Result<()> {
        let p = &mut *self.port;
        if p.state != State::Ready {
            return Err(Invalid::State.into());
        }
        if p.expired(self.h.now()) {
            p.clear();
            enter(self.h, &mut p.state, State::Failed);
            return Err(Fault::Expired.into());
        }
        if outbound && (p.pending() || p.proposal.is_some() || p.swap.is_some()) {
            return Err(Invalid::Pending.into());
        }
        enter(self.h, &mut p.state, State::Busy);
        Ok(())
    }
    fn finish<T>(&mut self, mut result: Result<T>) -> Result<T> {
        let p = &mut *self.port;
        if p.expired(self.h.now()) && result.is_ok() {
            result = Err(Fault::Expired.into());
        }
        let state = match &result {
            Err(Error::Device(Fault::Detached)) => State::Detached,
            Err(Error::Device(Fault::Reset)) => State::Reset,
            Err(Error::Device(Fault::Fast)) if !p.roles.source && p.contract.is_some() => {
                State::Fast
            }
            Err(
                Error::Gone
                | Error::Device(
                    Fault::Lost
                    | Fault::Fast
                    | Fault::Power
                    | Fault::Phy(_)
                    | Fault::Protocol
                    | Fault::Expired
                    | Fault::Protection,
                ),
            ) => State::Failed,
            Err(_) if p.negotiating || p.blocked => State::Failed,
            _ => State::Ready,
        };
        if state == State::Fast {
            p.invalidate_mode();
            p.contract = None;
            p.queued = None;
            p.deferred = None;
            p.proposal = None;
            p.swap = None;
        } else if state != State::Ready {
            p.clear();
        }
        enter(self.h, &mut p.state, state);
        result
    }
    fn establish(&mut self, c: Contract, started: Instant) {
        self.port.contract = Some(c);
        self.port.refreshed = started;
        self.port.negotiating = false;
        self.port.retry = Instant::ZERO;
    }
    /// Current requested operating point for a fixed or PPS agreement.
    pub fn request_in_force(&self) -> Option<Request> {
        self.port.contract(self.now()).map(|c| c.request)
    }
}
