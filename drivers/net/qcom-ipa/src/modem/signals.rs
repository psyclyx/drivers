//! SMP2P power query, setup-ready interrupt and restart handshake.
//! linux: ipa_smp2p_notify, ipa_smp2p_modem_setup_ready_isr and
//! ipa_smp2p_notify_reset. Keep the caller's runtime power vote pinned
//! while [`Clock::held`] returns true, including on transport failure.
use super::transport;
use crate::{Fault, Invalid, Result};
use hw::{Barrier, Hal};
use ipc::Signals;
/// Integration-selected one-bit masks. Independent inbound and outbound
/// words may reuse the same bit positions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lines {
    /// Inbound request for the clock state.
    pub query: u32,
    /// Inbound firmware-ready interrupt. Zero if loaded by the AP.
    pub ready: u32,
    /// Outbound clock-enabled snapshot.
    pub enabled: u32,
    /// Outbound snapshot publication.
    pub valid: u32,
}
impl Lines {
    /// All inbound rising edges consumed by this interface.
    pub const fn mask(self) -> u32 {
        self.query | self.ready
    }
    /// Check singularity and non-overlap in each direction.
    pub const fn valid(self) -> bool {
        self.query.is_power_of_two()
            && (self.ready == 0 || self.ready.is_power_of_two())
            && self.query & self.ready == 0
            && self.enabled.is_power_of_two()
            && self.valid.is_power_of_two()
            && self.valid != self.enabled
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Idle,
    Publish,
    Valid,
    ClearValid,
    ClearEnabled,
}
/// Captured events for the caller.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Events {
    /// Firmware-ready interrupt received.
    pub ready: bool,
    /// Power state requested, including repeated requests.
    pub query: bool,
    /// All enabled events outside this interface.
    pub other: u32,
}
/// A single power snapshot for the current modem lifetime.
#[derive(Debug)]
pub struct Clock {
    lines: Lines,
    phase: Phase,
    enabled: bool,
    pending: u32,
}
impl Clock {
    /// Bind one signal pair. Both output bits must be clear on first use.
    pub fn new(lines: Lines) -> Result<Self> {
        if !lines.valid() {
            return Err(Invalid::Signals.into());
        }
        Ok(Self {
            lines,
            phase: Phase::Idle,
            enabled: false,
            pending: 0,
        })
    }
    /// Current software power vote. A failed publication may already be
    /// visible to the remote and keeps its vote through recovery.
    pub const fn held(&self) -> bool {
        self.enabled
    }
    /// A complete remote-visible snapshot is known.
    pub const fn published(&self) -> Option<bool> {
        if matches!(self.phase, Phase::Valid) {
            Some(self.enabled)
        } else {
            None
        }
    }
    /// Retain incoming edges when the caller polls a shared endpoint.
    pub fn latch(&mut self, edges: u32) {
        self.pending |= edges;
    }
    /// Return and clear events outside this interface, even on failure.
    pub fn other(&mut self) -> u32 {
        let other = self.pending & !self.lines.mask();
        self.pending &= self.lines.mask();
        other
    }
    fn update(
        h: &impl Barrier,
        port: &mut (impl Signals + ?Sized),
        mask: u32,
        set: bool,
    ) -> Result<()> {
        let value = if set { mask } else { 0 };
        if port.update(h, mask, value).map_err(transport)? & mask != value {
            return Err(Fault::Transport.into());
        }
        Ok(())
    }
    /// Publish a report once, including for an unsolicited crash notification.
    /// Preserve the original snapshot on retry. Supply `active` after acquiring
    /// a caller power vote only if IPA is already on.
    pub fn notify(
        &mut self,
        h: &impl Barrier,
        port: &mut (impl Signals + ?Sized),
        active: bool,
    ) -> Result<()> {
        match self.phase {
            Phase::Valid => return Ok(()),
            Phase::ClearValid | Phase::ClearEnabled => return Err(Invalid::Busy.into()),
            Phase::Idle => {
                self.enabled = active;
                self.phase = Phase::Publish;
            }
            Phase::Publish => {}
        }
        Self::update(h, port, self.lines.enabled, self.enabled)?;
        Self::update(h, port, self.lines.valid, true)?;
        self.phase = Phase::Valid;
        Ok(())
    }
    /// Service previously latched events. On failure, retry without taking
    /// another interrupt. Setup and unrelated events remain latched.
    pub fn service(
        &mut self,
        h: &impl Barrier,
        port: &mut (impl Signals + ?Sized),
        active: bool,
    ) -> Result<Events> {
        let query = self.pending & self.lines.query != 0;
        if query {
            self.notify(h, port, active)?;
        }
        let result = Events {
            query,
            ready: self.pending & self.lines.ready != 0,
            other: self.other(),
        };
        self.pending = 0;
        Ok(result)
    }
    /// Poll a shared signal port once. A cancellation before `take`
    /// completes has no effect on this state machine.
    pub async fn poll(
        &mut self,
        h: &impl Hal,
        port: &mut (impl Signals + ?Sized),
        active: bool,
    ) -> Result<Events> {
        if self.pending == 0 {
            let bits = port.take(h).await.map_err(transport)?;
            self.latch(bits);
        }
        self.service(h, port, active)
    }
    /// After a modem reset, withdraw validity before releasing the enabled
    /// state and power vote. Return any unrelated events from a failed poll.
    /// Keep the port and retry on a transport error.
    pub fn reset(&mut self, h: &impl Barrier, port: &mut (impl Signals + ?Sized)) -> Result<u32> {
        if !matches!(self.phase, Phase::Idle | Phase::ClearEnabled) {
            self.phase = Phase::ClearValid;
            Self::update(h, port, self.lines.valid, false)?;
            self.phase = Phase::ClearEnabled;
        }
        if self.phase == Phase::ClearEnabled {
            Self::update(h, port, self.lines.enabled, false)?;
        }
        self.phase = Phase::Idle;
        self.enabled = false;
        let other = self.other();
        self.pending = 0;
        Ok(other)
    }
}
