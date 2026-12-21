//! SERVREG peer models with a mutable registry, versioned pagination,
//! notification acknowledgements and restart barriers.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::Kind;
use ipc::Packet;
use qcom_pdr::{Domain, ServiceState};
use qmi::{
    Header, Message, Status,
    servreg::{
        locator::{self, Entry, List},
        notify::{self, Action},
    },
};
use sim::Presence;
use std::collections::VecDeque;
/// Endpoint service.
#[derive(Clone, Copy, Debug)]
pub enum Service {
    /// Registry database.
    Locator,
    /// One protection domain listener.
    Notify(Domain),
}
/// Initial server behavior.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Bound service.
    pub service: Service,
    /// Entries per reply, at most 32.
    pub page: usize,
    /// Initial state reported to listeners.
    pub state: ServiceState,
    /// Require ACK of each restart phase before replying.
    pub barrier: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            service: Service::Locator,
            page: locator::MAX_ENTRIES,
            state: ServiceState::Up,
            barrier: false,
        }
    }
}
/// One response fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Withhold the response after processing the request.
    Missing,
    /// Return a service rejection without applying the request.
    Reject(u16),
    /// Shorten the packet.
    Short,
    /// Send a stale response before the matching one.
    Stale,
    /// Suppress one page of records without changing the total.
    Empty,
    /// Return records with a contradictory total.
    Count,
    /// Send a database change before the next response.
    Update,
}
/// Mutable service endpoint.
pub struct Model {
    config: ModelConfig,
    present: Presence,
    fault: Option<Fault>,
    gone_at: Option<usize>,
    next: u16,
    barrier: Option<(Header, u16)>,
    /// Backpressure for this many send attempts.
    pub busy: usize,
    /// Transport operations.
    pub accesses: usize,
    /// Database revision.
    pub revision: u16,
    /// Services and domains in lookup order.
    pub entries: Vec<(Vec<u8>, Domain)>,
    /// Requested absolute page offsets.
    pub offsets: Vec<u32>,
    /// Listener or database subscription.
    pub subscribed: bool,
    /// Remote domain state.
    pub state: ServiceState,
    /// Confirmed update transaction IDs.
    pub acknowledgements: Vec<u16>,
    /// All published headers in order.
    pub history: Vec<Header>,
    /// Outgoing messages available for delay and reordering.
    pub queue: VecDeque<Vec<u8>>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create one peer.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        assert!((1..=locator::MAX_ENTRIES).contains(&config.page));
        Self {
            config,
            present: Presence::new(0),
            fault: None,
            gone_at: None,
            next: 0,
            barrier: None,
            busy: 0,
            accesses: 0,
            revision: 1,
            entries: Vec::new(),
            offsets: Vec::new(),
            subscribed: false,
            state: config.state,
            acknowledgements: Vec::new(),
            history: Vec::new(),
            queue: VecDeque::new(),
        }
    }
    /// Create a state notifier for a resolved path.
    #[must_use]
    pub fn listener(domain: Domain) -> Self {
        Self::new(ModelConfig {
            service: Service::Notify(domain),
            ..ModelConfig::default()
        })
    }
    /// Creation parameters.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Change the next response.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the service.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Remove on a one-based transport access.
    pub fn vanish_at(&mut self, access: usize) {
        self.gone_at = Some(access);
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at == Some(self.accesses) {
            self.vanish();
        }
        if self.present.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
    /// Add a registry entry.
    pub fn add(&mut self, service: &[u8], entry: Entry<'_>) {
        self.entries
            .push((service.to_vec(), Domain::new(entry).unwrap()));
    }
    /// Change revision and signal subscribers.
    pub fn updated(&mut self) {
        self.revision = self.revision.wrapping_add(1);
        if self.subscribed {
            let mut bytes = vec![0; qmi::HEADER];
            locator::update(&mut bytes, self.revision).unwrap();
            self.queue.push_back(bytes);
        }
    }
    /// Post a state indication with a distinct service transaction.
    pub fn update(&mut self, state: ServiceState) -> u16 {
        let Service::Notify(domain) = self.config.service else {
            panic!("not a notifier")
        };
        self.next = self.next.wrapping_add(1);
        self.state = state;
        self.queue.push_back(indication(domain, self.next, state));
        self.next
    }
    fn database(
        &mut self,
        msg: Message<'_>,
        status: Status,
        fault: Option<Fault>,
    ) -> Result<Vec<u8>, Kind> {
        let request = locator::Request::parse(msg).map_err(|_| Kind::Invalid)?;
        let mut result = locator::Response::status(status);
        let mut page = Vec::new();
        if status.is_ok() {
            match request {
                locator::Request::Indications(value) => {
                    if let Some(on) = value {
                        self.subscribed = on;
                    }
                }
                locator::Request::Register { domain, services } => {
                    self.entries.retain(|(_, d)| d.name.bytes() != domain);
                    for item in services.iter() {
                        self.add(
                            item.name,
                            Entry {
                                name: domain,
                                ..item
                            },
                        );
                    }
                    self.updated();
                }
                locator::Request::Lookup { service, offset } => {
                    let start = offset.unwrap_or_default();
                    self.offsets.push(start);
                    let mut total = 0u16;
                    for (name, record) in &self.entries {
                        if name != service {
                            continue;
                        }
                        if u32::from(total) >= start
                            && page.len() < self.config.page
                            && fault != Some(Fault::Empty)
                        {
                            page.push(record.entry());
                        }
                        total = total.checked_add(1).ok_or(Kind::Invalid)?;
                    }
                    result.total = Some(if fault == Some(Fault::Count) {
                        0
                    } else {
                        total
                    });
                    result.revision = Some(self.revision);
                    result.domains = Some(List::new(&page).map_err(|_| Kind::Invalid)?);
                }
            }
        }
        let mut bytes = vec![0; locator::MAX_RESPONSE];
        let n = result
            .write(&mut bytes, msg.header)
            .map_err(|_| Kind::Invalid)?;
        bytes.truncate(n);
        Ok(bytes)
    }
    fn notify(
        &mut self,
        msg: Message<'_>,
        domain: Domain,
        status: Status,
    ) -> Result<Option<Vec<u8>>, Kind> {
        let request = notify::Request::parse(msg).map_err(|_| Kind::Invalid)?;
        if request.name != domain.name.bytes() {
            return Err(Kind::Invalid);
        }
        let mut current = None;
        let mut completed = None;
        if status.is_ok() {
            match request.action {
                Action::Register(on) => {
                    self.subscribed = on;
                    current = Some(self.state);
                }
                Action::Query => current = Some(self.state),
                Action::Restart if self.config.barrier && self.subscribed => {
                    let id = self.update(ServiceState::EarlyDown);
                    self.barrier = Some((msg.header, id));
                    return Ok(None);
                }
                Action::Restart => (),
                Action::Acknowledge(id) => {
                    self.acknowledgements.push(id);
                    if let Some((header, expected)) = self.barrier
                        && expected == id
                    {
                        match self.state {
                            ServiceState::EarlyDown | ServiceState::Down => {
                                let next = self.update(if self.state == ServiceState::EarlyDown {
                                    ServiceState::Down
                                } else {
                                    ServiceState::Up
                                });
                                self.barrier = Some((header, next));
                            }
                            _ => {
                                self.barrier = None;
                                completed = Some(header);
                            }
                        }
                    }
                }
            }
        }
        if let Some(header) = completed {
            self.queue.push_back(reply(header, Status::OK, None));
        }
        Ok(Some(reply(msg.header, status, current)))
    }
    /// Process a published QMI request.
    pub fn process(&mut self, raw: &[u8]) -> Result<(), Kind> {
        let msg = Message::parse(raw).map_err(|_| Kind::Invalid)?;
        self.history.push(msg.header);
        let fault = self.fault.take();
        let status = if let Some(Fault::Reject(code)) = fault {
            Status::failure(code)
        } else {
            Status::OK
        };
        let mut bytes = match self.config.service {
            Service::Locator => self.database(msg, status, fault)?,
            Service::Notify(domain) => {
                let Some(response) = self.notify(msg, domain, status)? else {
                    return Ok(());
                };
                response
            }
        };
        match fault {
            Some(Fault::Update) => self.updated(),
            Some(Fault::Missing) => return Ok(()),
            Some(Fault::Short) => bytes.truncate(6),
            Some(Fault::Stale) => {
                let mut old = bytes.clone();
                old[1] ^= 1;
                self.queue.push_back(old);
            }
            _ => (),
        }
        self.queue.push_back(bytes);
        Ok(())
    }
}
/// Construct an asynchronous service update with a distinct QMI header ID.
pub fn indication(domain: Domain, transaction: u16, current: ServiceState) -> Vec<u8> {
    let mut bytes = vec![0; notify::MAX_RECEIVE];
    let n = notify::Update {
        current,
        name: domain.name.bytes(),
        transaction,
    }
    .write(&mut bytes, transaction ^ 0x8000)
    .unwrap();
    bytes.truncate(n);
    bytes
}
/// Construct a response to a listener, query, restart or acknowledgement.
pub fn reply(header: Header, status: Status, current: Option<ServiceState>) -> Vec<u8> {
    let mut bytes = vec![0; notify::MAX_RECEIVE];
    let n = notify::Response { status, current }
        .write(&mut bytes, header)
        .unwrap();
    bytes.truncate(n);
    bytes
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy > 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.process(bytes)?;
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let Some(bytes) = self.queue.front() else {
            return Ok(None);
        };
        let n = bytes.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(bytes);
        self.queue.pop_front();
        Ok(Some(n))
    }
}
