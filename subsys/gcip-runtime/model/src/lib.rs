//! Platform simulator for resource ordering, faults and cancellation.
//!
//! The model records physical grants and installed translations. It
//! checks domain isolation and refuses to drop power while clients can
//! still issue DMA. No firmware or simulated OS is required.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use gcip_runtime::{Change, Domain, Event, Grant, Provider, Votes};
use hw::{Hal, Kind, Segment};

/// Platform limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Highest permitted clock request in kHz.
    pub maximum: u32,
    /// Maximum number of simultaneously attached contexts.
    pub domains: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            maximum: u32::MAX,
            domains: 128,
        }
    }
}
/// Failure injected once at a zero-based call number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject before applying.
    Before(Kind),
    /// Hardware side effects complete but the operation returns an error.
    After(Kind),
    /// Cancellation point after all effects.
    Hold,
}
/// Resource provider state and journal.
#[derive(Debug, Default)]
pub struct Platform {
    config: ModelConfig,
    events: Vec<Event>,
    changes: Vec<Change>,
    attached: Vec<Domain>,
    maps: Vec<(Domain, Grant)>,
    block: bool,
    thermal: bool,
    khz: u32,
    votes: Votes,
    fault: Option<(usize, Fault)>,
    gone: bool,
}
impl Platform {
    /// Powered down with empty tables.
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            ..Self::default()
        }
    }
    /// Active limits.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Notify surprise removal.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Inject a one-shot fault after this many additional requests.
    pub fn inject(&mut self, skip: usize, fault: Fault) {
        self.fault = Some((self.changes.len().saturating_add(skip), fault));
    }
    /// Block power reference held.
    pub const fn powered(&self) -> bool {
        self.block
    }
    /// Confirmed clock floor.
    pub const fn rate(&self) -> u32 {
        self.khz
    }
    /// Effective interconnect requests.
    pub const fn votes(&self) -> Votes {
        self.votes
    }
    /// Firmware notifications.
    pub fn events(&self) -> &[Event] {
        &self.events
    }
    /// All requests, including failed attempts.
    pub fn changes(&self) -> &[Change] {
        &self.changes
    }
    /// Active and pending mappings.
    pub fn mappings(&self) -> &[(Domain, Grant)] {
        &self.maps
    }
    /// Is the domain reachable?
    pub fn attached(&self, d: Domain) -> bool {
        self.attached.contains(&d)
    }
    /// Translate a payload, rejecting disabled contexts, MMIO and
    /// disallowed writes.
    pub fn translate(&self, d: Domain, seg: Segment, write: bool) -> Option<u64> {
        if !self.attached(d) || !self.block || self.gone || seg.is_empty() {
            return None;
        }
        let end = seg.addr.0.checked_add(u64::from(seg.len))?;
        self.maps.iter().find_map(|&(domain, g)| {
            if domain == d
                && !g.access().mmio()
                && (!write || g.access().writable())
                && seg.addr.0 >= g.device()
                && end <= g.device() + u64::from(g.bytes())
            {
                Some(g.physical() + (seg.addr.0 - g.device()))
            } else {
                None
            }
        })
    }
    /// All resource references have been dropped.
    pub fn idle(&self) -> bool {
        !self.block
            && !self.thermal
            && self.khz == 0
            && self.attached.is_empty()
            && self.maps.is_empty()
    }
    fn perform(&mut self, change: Change) -> Result<(), Kind> {
        match change {
            Change::Block(true) => self.block = true,
            Change::Block(false) if !self.thermal && self.khz == 0 && self.attached.is_empty() => {
                self.block = false;
                self.votes = Votes::default();
            }
            Change::Thermal(value) if !value || self.block => self.thermal = value,
            Change::Rate(khz) if khz == 0 || self.thermal && khz <= self.config.maximum => {
                self.khz = khz;
            }
            Change::Map(d, g) if self.block && !self.attached(d) => {
                if self.maps.contains(&(d, g)) {
                    return Ok(());
                }
                if self
                    .maps
                    .iter()
                    .any(|&(domain, m)| domain == d && g.conflicts(m))
                {
                    return Err(Kind::Invalid);
                }
                self.maps.push((d, g));
            }
            Change::Unmap(d, g) if !self.attached(d) => self.maps.retain(|&m| m != (d, g)),
            Change::Attach(d) if self.block => {
                if !self.attached(d) {
                    if self.attached.len() >= self.config.domains {
                        return Err(Kind::Device);
                    }
                    self.attached.push(d);
                }
            }
            Change::Detach(d) => self.attached.retain(|&domain| domain != d),
            _ => return Err(Kind::Invalid),
        }
        Ok(())
    }
}
impl Provider for Platform {
    type Error = Kind;
    async fn apply<H: Hal + ?Sized>(&mut self, _: &H, change: Change) -> Result<(), Kind> {
        let call = self.changes.len();
        self.changes.push(change);
        if self.gone {
            return Err(Kind::Gone);
        }
        let fault = self.fault.take_if(|(i, _)| *i == call).map(|(_, f)| f);
        if let Some(Fault::Before(e)) = fault {
            return Err(e);
        }
        self.perform(change)?;
        match fault {
            Some(Fault::After(e)) => Err(e),
            Some(Fault::Hold) => core::future::pending().await,
            _ => Ok(()),
        }
    }
    fn notify(&mut self, event: Event) {
        if let Some(v) = event.votes {
            self.votes = v;
        }
        self.events.push(event);
    }
}
