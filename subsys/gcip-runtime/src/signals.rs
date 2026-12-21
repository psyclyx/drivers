use crate::{Provider, Votes};
use gcip::{
    image::Target,
    kci::{Notice, Response},
};

/// Notification delivered in firmware order. Receipt of a rate floor is
/// a request, subject to resource and thermal policy at the provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// Preserves the raw notice, including unknown codes.
    pub response: Response,
    /// Updated cumulative requests, if this is a power event.
    pub votes: Option<Votes>,
}

/// Coalesced accelerator control state. Firmware has four-bit core masks
/// on this interface and the two processors use small context namespaces.
/// Unknown or larger identifiers remain visible in [Event].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Signals {
    votes: Votes,
    count: u64,
    crash: Option<u32>,
    lockup: Option<u32>,
    telemetry: u16,
    fatal: u128,
    inactive: u128,
}
impl Signals {
    /// Current bandwidth and traffic shaping requests.
    pub const fn votes(&self) -> Votes {
        self.votes
    }
    /// Total reverse requests since initialization.
    pub const fn count(&self) -> u64 {
        self.count
    }
    /// Most recent unrecoverable fault or hardware watchdog.
    pub const fn crash(&self) -> Option<u32> {
        self.crash
    }
    /// Last reported lockup identity.
    pub const fn lockup(&self) -> Option<u32> {
        self.lockup
    }
    /// Consume the pending telemetry source mask.
    pub fn take_telemetry(&mut self) -> u16 {
        core::mem::take(&mut self.telemetry)
    }
    /// Invalidated context IDs. Larger IDs are reported only by event.
    pub const fn fatal(&self) -> u128 {
        self.fatal
    }
    /// Consume client inactivity deadlines.
    pub fn take_inactive(&mut self) -> u128 {
        core::mem::take(&mut self.inactive)
    }
    /// Clear stale indications after destroying a context.
    pub fn retired(&mut self, client: u32) {
        self.fatal &= !bit(client);
        self.inactive &= !bit(client);
    }
    /// A dedicated hardware watchdog IRQ occurred.
    pub fn watchdog(&mut self) {
        self.crash = Some(0x100);
    }
    /// Interpret a reverse command and synchronously pass it to the
    /// provider. Mailbox acknowledgments follow this callback.
    pub fn accept(&mut self, target: Target, p: &mut impl Provider, r: Response) {
        if let Some(event) = self.observe(target, r) {
            p.notify(event);
        }
    }
    /// Record the notification without dispatch. Ordinary replies are
    /// ignored. The high and low frequency fields are in MHz on the wire.
    pub fn observe(&mut self, target: Target, r: Response) -> Option<Event> {
        let mut votes = None;
        let notice = r.notice()?;
        self.count = self.count.saturating_add(1);
        match notice {
            Notice::QosAndScenario => {
                let q = r.qos()?;
                if let Some(value) = q.interconnect {
                    self.votes.interconnect = value;
                }
                if let Some(value) = q.memory {
                    self.votes.memory = value;
                }
                if target == Target::Tpu
                    && let Some(value @ 0..=1) = q.scenario
                {
                    self.votes.scenario = value == 1;
                }
                votes = Some(self.votes);
            }
            Notice::CoherentQos if target == Target::Dsp => {
                self.votes.coherent = (r.value >> 16) * 1000;
                self.votes.dsu = (r.value & 65535) * 1000;
                votes = Some(self.votes);
            }
            Notice::ClientFatal => self.fatal |= bit(r.value),
            Notice::Inactivity => self.inactive |= bit(r.value),
            Notice::Crash if r.value == 4 || r.value == 0x100 => self.crash = Some(r.value),
            Notice::Lockup => self.lockup = Some(r.value),
            Notice::Telemetry => self.telemetry |= r.argument,
            _ => (),
        }
        Some(Event { response: r, votes })
    }
}
const fn bit(client: u32) -> u128 {
    if client < 128 { 1 << client } else { 0 }
}
