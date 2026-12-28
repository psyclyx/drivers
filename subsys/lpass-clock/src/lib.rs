//! Clock arbitration for the Qualcomm low-power audio subsystem.
//!
//! ## Layers
//!
//! A [`Provider`] implements hardware votes and clock gating, e.g. via
//! Q6 AFE. A [`Manager`] combines per-user requests. Consumers take a
//! temporary [`Port`] implementing [`Clocks`] for one assigned slot.
//!
//! ## Who owns what
//!
//! Each caller chooses slot assignments, physical clock IDs, frequencies
//! and the lifetime of the underlying provider. One slot corresponds to
//! one independently changing set of clocks. Release it by requesting
//! [`Mask::NONE`].
//!
//! ## Concurrency contract
//!
//! Hold exclusive access to both the provider and manager during
//! transitions. No external clock operation may bypass the manager for
//! its resources. A cancelled or ambiguous request requires a reset.
//!
//! ## Lifecycle
//!
//! Start with a quiescent provider. Acquire hardware before cores,
//! and cores before NPL. Release in reverse order. Handle a known
//! rejection with [`Manager::recover`]. Clear old claims with
//! [`Manager::reset`] after a remote subsystem restart.
//!
//! linux: audio-ext-clk-up.c, bolero-clk-rsc.c and, for the clocks of
//! codec 2.8, lpass-cdc-clk-rsc.c and lpass-bt-swr.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{Diag, Kind, Sleep, lifecycle::enter};
pub mod error;
#[cfg(kani)]
mod proofs;
pub use error::{Error, Fault, Invalid, Result};
/// Diagnostic name.
pub const DEVICE: &str = "lpass-clock";
/// Logical LPASS resources in enable order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Clock {
    /// LPASS macro hardware.
    Macro = 0,
    /// LPASS digital codec hardware.
    Audio = 1,
    /// Transmit core.
    Tx = 2,
    /// Transmit NPL.
    TxNpl = 3,
    /// Receive core.
    Rx = 4,
    /// Receive NPL.
    RxNpl = 5,
    /// Voice activation core.
    Va = 6,
    /// Voice activation NPL.
    VaNpl = 7,
    /// Speaker core.
    Wsa = 8,
    /// Speaker NPL.
    WsaNpl = 9,
    /// Receive core at the transmit rate, on codec 2.8.
    RxTx = 10,
    /// Second speaker core at the transmit rate, on codec 2.8.
    Wsa2Tx = 11,
    /// Bluetooth SoundWire master clock.
    BtSwr = 12,
    /// Bluetooth SoundWire clock at twice the master rate.
    BtSwr2x = 13,
}

impl Clock {
    /// Resource order for acquisition. Reverse for release.
    pub const ORDER: [Self; 14] = [
        Self::Macro,
        Self::Audio,
        Self::Tx,
        Self::TxNpl,
        Self::Rx,
        Self::RxNpl,
        Self::Va,
        Self::VaNpl,
        Self::Wsa,
        Self::WsaNpl,
        Self::RxTx,
        Self::Wsa2Tx,
        Self::BtSwr,
        Self::BtSwr2x,
    ];
    /// Single-resource selection.
    pub const fn mask(self) -> Mask {
        Mask(1 << self as u8)
    }
}
hw::flags! {
    /// Selected LPASS resources.
    pub struct Mask(u16) {
        /// LPASS macro hardware.
        MACRO = 0, "LPASS_HW_MACRO";
        /// LPASS digital codec hardware.
        AUDIO = 1, "LPASS_HW_DCODEC";
        /// Transmit core.
        TX = 2, "TX_CORE_CLK";
        /// Transmit NPL.
        TX_NPL = 3, "TX_NPL_CLK";
        /// Receive core.
        RX = 4, "RX_CORE_CLK";
        /// Receive NPL.
        RX_NPL = 5, "RX_NPL_CLK";
        /// Voice activation core.
        VA = 6, "VA_CORE_CLK";
        /// Voice activation NPL.
        VA_NPL = 7, "VA_NPL_CLK";
        /// Speaker core.
        WSA = 8, "WSA_CORE_CLK";
        /// Speaker NPL.
        WSA_NPL = 9, "WSA_NPL_CLK";
        /// Receive core at the transmit rate.
        RX_TX = 10, "RX_TX_CORE_CLK";
        /// Second speaker core at the transmit rate.
        WSA2_TX = 11, "WSA2_TX_CORE_CLK";
        /// Bluetooth SoundWire master clock.
        BT_SWR = 12, "BT_SWR_MCLK";
        /// Bluetooth SoundWire clock at twice the master rate.
        BT_SWR_2X = 13, "BT_SWR_MCLK_2X";
    }
}

impl Mask {
    /// The LPASS clock manager requires NPL clocks to have a matching
    /// core clock, and the Bluetooth link its master clock before the
    /// doubled one. Neither hardware resource implies the other.
    pub const fn valid(self) -> bool {
        self.0 & !0x3fff == 0 && (self.0 & 0x22a8) & !(self.0 << 1) == 0
    }
    /// Resources to enable before any old resource can be released.
    pub const fn additions(self, next: Self) -> Self {
        next.without(self)
    }
    /// Resources no longer requested.
    pub const fn removals(self, next: Self) -> Self {
        self.without(next)
    }
}
/// Known rejected operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rejection {
    /// Resource that failed.
    pub clock: Clock,
    /// Requested state.
    pub enable: bool,
    /// Provider error.
    pub kind: Kind,
}

/// Physical gate and hardware-vote provider.
///
/// The operation owns its time bound. Success confirms the requested
/// state. Return `Timeout` or `Gone` if completion is ambiguous. Other
/// error classes mean the previous hardware state is still valid.
pub trait Provider {
    /// Check cached votes against this provider before accepting a
    /// request, including one which leaves all physical gates unchanged.
    /// Return false after a provider reset or when ownership is unknown.
    /// A provider without a reset indicator relies on caller notification.
    fn current<H: Diag + ?Sized>(&mut self, _h: &H, _physical: Mask) -> bool {
        true
    }
    /// Change exactly one resource. Keep hardware-vote handles until release.
    fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> impl Future<Output = core::result::Result<(), Kind>>;
}
/// One consumer's independent requested set.
pub trait Clocks {
    /// Current committed request for this consumer.
    fn requested(&self) -> Mask;
    /// Replace the complete request in one ordered transition.
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        desired: Mask,
    ) -> impl Future<Output = Result<()>>;
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No change in progress.
    Ready,
    /// Transition in progress or cancelled.
    Changing,
    /// One provider operation was rejected.
    Rejected,
    /// One operation may have completed remotely.
    Unknown,
}
hw::staged! {
    State {
        Ready => Running,
        Changing => Handoff,
        Rejected => Failed,
        Unknown => Failed,
    }
}
/// Resource ownership for a fixed number of clients.
pub struct Manager<const N: usize> {
    clients: [Mask; N],
    physical: Mask,
    state: State,
}
impl<const N: usize> Manager<N> {
    /// Begin with no active hardware votes.
    pub const fn new() -> Self {
        Self {
            clients: [Mask::NONE; N],
            physical: Mask::NONE,
            state: State::Ready,
        }
    }
    /// Current transition state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last confirmed physical mask. Reset is required if an operation's
    /// outcome is unknown.
    pub const fn physical(&self) -> Mask {
        self.physical
    }
    /// Committed request of one slot.
    pub fn requested(&self, slot: usize) -> Result<Mask> {
        self.clients
            .get(slot)
            .copied()
            .ok_or(Error::Invalid(Invalid::Slot))
    }
    /// Lend a slot and a provider together. Reuse the same slot for all
    /// operations by a given logical client.
    pub fn port<'a, P: Provider + ?Sized>(
        &'a mut self,
        provider: &'a mut P,
        slot: usize,
    ) -> Result<Port<'a, P, N>> {
        self.requested(slot)?;
        Ok(Port {
            manager: self,
            provider,
            slot,
        })
    }
    fn verify<P: Provider + ?Sized, H: Diag + ?Sized>(&mut self, p: &mut P, h: &H) -> Result<()> {
        if p.current(h, self.physical) {
            return Ok(());
        }
        enter(h, &mut self.state, State::Unknown);
        Err(Error::Gone)
    }
    fn aggregate(&self) -> Mask {
        self.clients.iter().copied().fold(Mask::NONE, Mask::with)
    }
    async fn transition<P: Provider + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        next: Mask,
    ) -> Result<()> {
        let rise = self.physical.additions(next);
        let fall = self.physical.removals(next);
        enter(h, &mut self.state, State::Changing);
        let on = Clock::ORDER
            .into_iter()
            .filter(|c| rise.contains(c.mask()))
            .map(|c| (c, true));
        let off = Clock::ORDER
            .into_iter()
            .rev()
            .filter(|c| fall.contains(c.mask()))
            .map(|c| (c, false));
        for (clock, enable) in on.chain(off) {
            if let Err(kind) = p.gate(h, clock, enable).await {
                let unknown = matches!(kind, Kind::Timeout | Kind::Gone);
                enter(
                    h,
                    &mut self.state,
                    if unknown {
                        State::Unknown
                    } else {
                        State::Rejected
                    },
                );
                if kind == Kind::Gone {
                    return Err(Error::Gone);
                }
                return Err(Error::Device(Fault::Gate(Rejection {
                    clock,
                    enable,
                    kind,
                })));
            }
            self.physical = if enable {
                self.physical.with(clock.mask())
            } else {
                self.physical.without(clock.mask())
            };
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Reconcile a partially accepted transaction with all previously
    /// committed requests after a definite provider rejection.
    pub async fn recover<P: Provider + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Rejected {
            return Err(Error::Invalid(Invalid::State));
        }
        self.verify(p, h)?;
        self.transition(p, h, self.aggregate()).await
    }
    /// Discard all claims after the provider and hardware have reset.
    pub fn reset<H: Diag + ?Sized>(&mut self, h: &H) {
        self.clients.fill(Mask::NONE);
        self.physical = Mask::NONE;
        enter(h, &mut self.state, State::Ready);
    }
}
impl<const N: usize> Default for Manager<N> {
    fn default() -> Self {
        Self::new()
    }
}
/// Scoped access to a slot. Dropping the port preserves its request.
pub struct Port<'a, P: ?Sized, const N: usize> {
    manager: &'a mut Manager<N>,
    provider: &'a mut P,
    slot: usize,
}
impl<P: Provider + ?Sized, const N: usize> Clocks for Port<'_, P, N> {
    fn requested(&self) -> Mask {
        self.manager.clients[self.slot]
    }
    async fn request<H: Sleep + Diag + ?Sized>(&mut self, h: &H, desired: Mask) -> Result<()> {
        if self.manager.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        if !desired.valid() {
            return Err(Error::Invalid(Invalid::Mask));
        }
        self.manager.verify(self.provider, h)?;
        if self.requested() == desired {
            return Ok(());
        }
        let mut next = desired;
        for (i, mask) in self.manager.clients.iter().enumerate() {
            if i != self.slot {
                next |= *mask;
            }
        }
        if next != self.manager.physical {
            self.manager.transition(self.provider, h, next).await?;
        }
        self.manager.clients[self.slot] = desired;
        Ok(())
    }
}
