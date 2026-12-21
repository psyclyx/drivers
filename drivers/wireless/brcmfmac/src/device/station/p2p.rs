//! Wi-Fi Direct firmware control, discovery and group allocation.
//!
//! Before starting, use the primary MAC to subscribe to
//! [`Mask::p2p`](crate::wire::wl::event::Mask::p2p), enable AP/STA
//! concurrency while the MAC is down if needed, and post event buffers.
//! Hold the radio awake through commands and event confirmation. Give
//! the controller exclusive ownership of P2P and reserve the control
//! ring during an outstanding transaction. Supply a callback which
//! services all completions and extracts [`Signal`]s from event DMA.
//!
//! On timeout or cancellation reborrow the same buffers and call the
//! interrupted [`Port::start`], [`Port::finish`] or [`Port::stop`].
//! Do not repeat [`Port::begin`] or [`Port::negotiate`]. After isolating DMA and resetting the
//! radio discard any pending operation via [`Controller::after_reset`].
//! Group credentials, service negotiation and channel policy belong
//! to the host.
//!
//! linux: `wl_cfgp2p.c` wl_cfgp2p_set_firm_p2p, wl_cfgp2p_set_discovery,
//! wl_cfgp2p_init_discovery, wl_cfgp2p_enable_discovery and
//! wl_cfgp2p_deinit_discovery.
mod commands;
mod negotiation;
use super::{
    Completion, Control, Device, Session,
    vif::{self, Owner},
};
use crate::{
    Fault, Invalid, Result, Unsupported,
    wire::wl::{
        Request as Wlc, code,
        p2p::{self, Absence, Element, GroupConfig, Mode, Phase, Role, Search, Signal},
    },
};
use eth::MacAddr;
use hw::{Bound, Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};
pub use negotiation::{Agreement, Negotiation};

// Reserve command and power transitions until the confirming event
// arrives, including the period after the WLC reply was reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::device) enum Lease {
    Idle,
    Active,
    Pending,
}
impl Lease {
    pub(in crate::device) const fn claimed(self) -> bool {
        !matches!(self, Self::Idle)
    }
    pub(in crate::device) const fn pending(self) -> bool {
        matches!(self, Self::Pending)
    }
}

/// Discovery and group command lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No discovery context claimed.
    New,
    /// Starting or retrying discovery initialization.
    Starting,
    /// Accepting requests.
    Ready,
    /// A command or confirming event remains outstanding.
    Changing,
    /// Releasing the discovery context.
    Stopping,
    /// Completely released.
    Stopped,
}
hw::staged! {
    State{New=>Attached,Starting=>Handoff,Ready=>Running,Changing=>Handoff,Stopping=>Handoff,Stopped=>Stopped,}
}

/// One firmware-confirmed group. Use [`Session::with_bss`] on
/// `interface` for client association or group owner AP configuration.
/// Discard cached bindings at every change, deletion and reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// Virtual interface MAC address.
    pub address: MacAddr,
    /// Firmware's data and command interface index.
    pub interface: u8,
    /// Firmware's BSS configuration index.
    pub bss: u8,
    /// Group role.
    pub role: Role,
    /// Group owner disable completed. Only removal remains.
    pub disabled: bool,
}

/// Caller-owned space for one group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot(Option<Binding>);
impl Slot {
    /// Unallocated group.
    pub const EMPTY: Self = Self(None);
}

/// One firmware operation. Slots refer to the caller's group table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// Enter scan, search or listen. Wait for the listen-complete
    /// notification or explicitly change mode before another scan.
    Mode(Mode),
    /// Scan in the previously selected phase. Match partial and final
    /// ESCAN_RESULT events by sync ID independently of command ACK.
    Search(Search<'a>),
    /// Answer discovery requests on the primary AP channel.
    Respond(bool),
    /// Advertise or remove a management element. `None` selects
    /// the discovery BSS, otherwise supply a live group slot.
    Element {
        /// Discovery or group target.
        slot: Option<usize>,
        /// One complete vendor IE.
        element: Element<'a>,
        /// Install if true, delete if false.
        add: bool,
    },
    /// Create a group. The firmware assigns its indices through IF.
    Add {
        /// Free group slot.
        slot: usize,
        /// Host-selected address, unique across interfaces.
        address: MacAddr,
        /// Initial role and primary channel.
        config: GroupConfig,
    },
    /// Change role or operating channel after draining this group's flows.
    Change(usize, GroupConfig),
    /// Verify a group MAC still maps to the expected BSS.
    Verify(usize),
    /// Configure a group owner's notice of absence.
    Absence(usize, Absence),
    /// Enable or disable opportunistic power saving.
    Opportunistic(usize, Option<u8>),
    /// Disable a group owner before removal. Waits for link down.
    Disable(usize),
    /// Delete a group after disconnecting its clients, stopping the
    /// BSS and removing its flow rings. Use [`Self::Disable`] first for
    /// group owners on firmware that supports `p2p_ifdis`.
    Delete(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Check,
    Concurrency,
    Address,
    Enable,
    Identify,
    Initialize,
    Privacy,
    Active,
    Reset,
    Release,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Operation {
    Command,
    Mode(Mode),
    Search(Option<u16>),
    Add(usize, MacAddr, Role),
    Change(usize, Binding, Role),
    Disable(usize, Binding),
    Delete(usize, Binding),
    Verify(Binding),
}
#[derive(Debug)]
struct Pending {
    op: Operation,
    interface: u8,
    signal: Option<Signal>,
}

/// Persistent context for a single radio and its discovery BSS.
#[derive(Debug)]
pub struct Controller<'g> {
    address: MacAddr,
    groups: &'g mut [Slot],
    state: State,
    step: Step,
    owner: Option<Owner>,
    transaction: Option<u16>,
    pending: Option<Pending>,
    air: negotiation::Air,
    bss: Option<u8>,
    mode: Mode,
    bound: Bound,
}
impl<'g> Controller<'g> {
    /// Supply the discovery address, one empty slot per permitted group
    /// and the bound for IF and link-down notifications. An empty table
    /// supports discovery alone.
    pub fn new(address: MacAddr, groups: &'g mut [Slot], bound: Bound) -> Result<Self> {
        if !address.is_valid() || !bound.is_paced() || groups.iter().any(|s| s.0.is_some()) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            address,
            groups,
            state: State::New,
            step: Step::Check,
            owner: None,
            transaction: None,
            pending: None,
            air: negotiation::Air::default(),
            bss: None,
            mode: Mode::Discovery(Phase::Scan),
            bound,
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Discard group and discovery indices after hardware reset.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.groups.fill(Slot::EMPTY);
        self.transaction = None;
        self.pending = None;
        self.clear(h);
    }
    fn clear(&mut self, h: &(impl Diag + ?Sized)) {
        self.bss = None;
        self.air.reset();
        self.step = Step::Check;
        self.owner = None;
        self.mode = Mode::Discovery(Phase::Scan);
        enter(h, &mut self.state, State::Stopped);
    }
    /// Bind the command channel and event callback. Return a signal
    /// only when extracted from this completion's event buffer.
    pub fn port<'c, 'a, M, B, D, N: FnMut(Completion) -> Option<Signal>>(
        &'c mut self,
        device: &'c mut Device<'a, M, B>,
        control: &'c mut Control<D>,
        notify: N,
    ) -> Port<'c, 'g, 'a, M, B, D, N> {
        Port {
            direct: self,
            device,
            control,
            notify,
        }
    }
    fn group(&self, index: usize) -> Result<Binding> {
        self.groups
            .get(index)
            .and_then(|s| s.0)
            .ok_or_else(|| Invalid::State.into())
    }
}

/// Temporary command and completion path.
pub struct Port<'c, 'g, 'a, M, B, D, N> {
    direct: &'c mut Controller<'g>,
    device: &'c mut Device<'a, M, B>,
    control: &'c mut Control<D>,
    notify: N,
}

fn index(bytes: [u8; 4], n: usize) -> Result<u8> {
    let idx = u32::from_le_bytes(bytes);
    if n != 4 || !(1..=255).contains(&idx) {
        return Err(Fault::Response {
            code: code::GET_VAR,
        }
        .into());
    }
    Ok(idx as u8)
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, N: FnMut(Completion) -> Option<Signal>>
    Port<'_, '_, '_, M, B, D, N>
{
    fn check_owner(&self) -> Result<()> {
        if !self.device.direct.claimed()
            || self.direct.owner != Some(Owner::new(self.device, self.control))
        {
            return Err(Invalid::State.into());
        }
        self.device.poll_ready()
    }
    fn ready(&self) -> Result<()> {
        if self.direct.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.check_owner()?;
        self.device.active()?;
        Ok(())
    }
    /// Discovery BSS for matching listen and scan events.
    pub fn bss(&self) -> Result<u8> {
        self.ready()?;
        self.direct.bss.ok_or_else(|| Invalid::State.into())
    }
    /// Read a group only after command and event confirmation.
    pub fn binding(&self, index: usize) -> Result<Binding> {
        self.ready()?;
        self.direct.group(index)
    }
    fn issue(&mut self, h: &(impl Hal + ?Sized)) -> Result<u16> {
        let mut s = self.control.session(self.device, h, 0, |_| {});
        let d = &self.direct;
        let bss = || d.bss.map(u32::from).ok_or(Invalid::State);
        match d.step {
            Step::Check => s.begin(Wlc::get("p2p", &[]), 4),
            Step::Concurrency => s.begin(Wlc::get("apsta", &[]), 4),
            Step::Address => s.begin(Wlc::set("p2p_da_override", &d.address.0), 0),
            Step::Enable | Step::Release => s.begin(
                Wlc::set("p2p_disc", &u32::from(d.step == Step::Enable).to_le_bytes()),
                0,
            ),
            Step::Identify => s.begin(Wlc::get("p2p_dev", &[]), 4),
            Step::Initialize | Step::Reset => s.begin(
                Wlc::set("p2p_state", &Mode::Discovery(Phase::Scan).encode()?).indexed(bss()?),
                0,
            ),
            // linux: wl_cfgp2p_enable_discovery sets AES_ENABLED on
            // the discovery BSS for the probe-response privacy bit.
            Step::Privacy => s.begin(Wlc::set("wsec", &4u32.to_le_bytes()).indexed(bss()?), 0),
            Step::Active => Err(Invalid::State.into()),
        }
    }
    async fn reply(
        &mut self,
        h: &(impl Hal + ?Sized),
        interface: u8,
        out: &mut [u8],
    ) -> Result<usize> {
        if self.direct.transaction.is_none()
            || self.direct.transaction != self.device.command().map(|(_, id, _)| id)
        {
            return Err(Invalid::State.into());
        }
        let mut session = self.control.session(self.device, h, interface, |c| {
            if let Some(signal) = (self.notify)(c) {
                if let Some(p) = &mut self.direct.pending {
                    p.observe(signal);
                } else {
                    self.direct.air.observe(signal);
                }
            }
        });
        let result = session.finish(out).await;
        if !self.control.pending() {
            self.direct.transaction = None;
        }
        result
    }
    async fn step(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.direct.transaction.is_none() {
            self.direct.transaction = Some(self.issue(h)?);
        }
        let mut out = [0; 4];
        let n = match self.reply(h, 0, &mut out).await {
            Err(crate::Error::Device(Fault::Command { status: -23, .. }))
                if self.direct.step == Step::Check =>
            {
                return Err(Unsupported::Direct.into());
            }
            reply => reply?,
        };
        let value = || {
            if n == 4 {
                Ok(u32::from_le_bytes(out))
            } else {
                Err(Fault::Response {
                    code: code::GET_VAR,
                })
            }
        };
        let d = &mut *self.direct;
        d.step = match d.step {
            Step::Check => {
                if value()? != 1 {
                    return Err(Unsupported::Direct.into());
                }
                Step::Concurrency
            }
            Step::Concurrency => {
                if value()? == 0 {
                    return Err(Invalid::State.into());
                }
                Step::Address
            }
            Step::Address => Step::Enable,
            Step::Enable => Step::Identify,
            Step::Identify => {
                d.bss = Some(index(out, n)?);
                Step::Initialize
            }
            Step::Initialize => Step::Privacy,
            Step::Privacy => {
                enter(h, &mut d.state, State::Ready);
                Step::Active
            }
            Step::Reset => Step::Release,
            Step::Release => {
                self.device.direct = Lease::Idle;
                d.clear(h);
                return Ok(());
            }
            Step::Active => return Err(Invalid::State.into()),
        };
        Ok(())
    }
    /// Probe support, set the device address and enable a private
    /// discovery BSS. AP/STA concurrency must already be enabled.
    /// A failed step may be retried or unwound with [`Self::stop`].
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        match self.direct.state {
            State::New | State::Stopped => {
                if self.device.art_busy
                    || self.device.art.is_some()
                    || self.device.direct.claimed()
                    || self.control.pending()
                    || self.device.command().is_some()
                {
                    return Err(Invalid::Busy.into());
                }
                self.device.active()?;
                self.device.direct = Lease::Active;
                self.direct.owner = Some(Owner::new(self.device, self.control));
                enter(h, &mut self.direct.state, State::Starting);
            }
            State::Starting => self.check_owner()?,
            _ => return Err(Invalid::State.into()),
        }
        while self.direct.state == State::Starting {
            self.step(h).await?;
        }
        Ok(())
    }
    /// Release discovery after every group has been removed. A command
    /// already published during [`Self::start`] is drained first. Retry
    /// shutdown if the drained command reports a firmware error.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if matches!(self.direct.state, State::New | State::Stopped) {
            return Ok(());
        }
        self.check_owner()?;
        if self.direct.pending.is_some()
            || self.direct.air.busy()
            || self.direct.groups.iter().any(|s| s.0.is_some())
        {
            return Err(Invalid::Busy.into());
        }
        if self.direct.state == State::Starting && self.direct.transaction.is_some() {
            self.step(h).await?;
        }
        if self.direct.state != State::Stopping {
            self.direct.step = match self.direct.step {
                Step::Check | Step::Concurrency | Step::Address | Step::Enable => {
                    self.device.direct = Lease::Idle;
                    self.direct.clear(h);
                    return Ok(());
                }
                Step::Identify => Step::Release,
                _ => Step::Reset,
            };
            enter(h, &mut self.direct.state, State::Stopping);
        }
        while self.direct.state == State::Stopping {
            self.step(h).await?;
        }
        Ok(())
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Hal + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Enable AP/STA concurrency on the primary MAC. Bring the MAC
    /// down with [`Self::up`] before changing this mode and restore
    /// it afterwards. Skip this step when `apsta` is already enabled.
    pub async fn p2p_concurrency(&mut self, enabled: bool) -> Result<()> {
        if self.bss != 0 || self.interface != 0 {
            return Err(Invalid::State.into());
        }
        self.set_u32("apsta", enabled.into()).await
    }
}
