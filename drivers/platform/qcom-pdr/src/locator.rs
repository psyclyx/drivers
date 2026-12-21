//! Paginated domain lookup and database notifications.
//!
//! linux: service-locator.c servreg_loc_send_msg, service_locator_send_msg,
//! store_get_domain_list_response. Offsets are absolute entry counts.
use crate::{
    Domain, Error, Fault, Invalid, Name, Result, State, Wait,
    error::{PAGE, REVISION, STATE, channel, frame},
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use ipc::{
    Packet,
    qmi::{Channel, Step},
};
use qmi::{
    Kind,
    servreg::locator::{self, List, Request, Response},
};
/// Identity of one complete lookup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Requested service.
    pub service: Name,
    /// Database revision when present.
    pub revision: Option<u16>,
    /// Number of valid domain records.
    pub count: u16,
}

/// Registry operation. Name and record bytes are copied during begin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lookup<'a> {
    /// Locate all domains offering this service.
    Resolve(&'a [u8]),
    /// Subscribe to database changes or withdraw a subscription.
    Subscribe(bool),
    /// Publish an authorized domain's service records.
    Publish {
        /// Domain path.
        domain: &'a [u8],
        /// Services offered.
        services: List<'a>,
    },
}
/// Final outcome of a registry operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Database {
    /// Cache was replaced.
    Resolved(Snapshot),
    /// Subscription state changed.
    Subscribed(bool),
    /// Service registration was accepted.
    Published,
}

/// One step on a registry endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Discovery {
    /// Waiting for the next packet.
    Idle,
    /// Exchange or page advanced.
    Progress,
    /// Received a database change indication.
    Updated,
    /// Query completed.
    Complete(Database),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Page {
    pub(crate) offset: u16,
    pub(crate) total: Option<u16>,
    pub(crate) revision: Option<u16>,
}
impl Page {
    const FIRST: Self = Self {
        offset: 0,
        total: None,
        revision: None,
    };
    pub(crate) fn next(
        self,
        total: u16,
        revision: Option<u16>,
        count: usize,
        capacity: usize,
    ) -> Result<Self> {
        if let Some(previous) = self.total
            && (previous != total || self.revision != revision)
        {
            return Err(REVISION);
        }
        if usize::from(total) > capacity {
            return Err(Error::Invalid(Invalid::Capacity(total)));
        }
        if count > locator::MAX_ENTRIES || count == 0 && total != 0 {
            return Err(PAGE);
        }
        let offset = self
            .offset
            .checked_add(count as u16)
            .filter(|&v| v <= total)
            .ok_or(PAGE)?;
        Ok(Self {
            offset,
            total: Some(total),
            revision,
        })
    }
}
#[derive(Clone, Copy)]
enum Task {
    Resolve(Name, Page),
    Subscribe(bool),
    Publish,
}
/// Domain registry session with caller-provided packet and cache memory.
/// Supply [`locator::MAX_RESPONSE`] bytes for arbitrary replies and
/// [`locator::MAX_QUERY`] for simple lookups. Large registrations need
/// [`locator::MAX_REQUEST`] transmit bytes.
#[must_use]
pub struct Locator<'a, T, R> {
    link: Channel<T, R>,
    records: &'a mut [Domain],
    timeout: Bound,
    state: State,
    task: Option<Task>,
    snapshot: Option<Snapshot>,
    invalidated: bool,
    subscribed: bool,
    updated: bool,
}
impl<'a, T: AsMut<[u8]>, R: AsMut<[u8]>> Locator<'a, T, R> {
    /// Attach storage before binding a locator service.
    pub fn new(tx: T, rx: R, records: &'a mut [Domain], timeout: Bound) -> Result<Self> {
        let link = Channel::new(tx, rx).map_err(channel)?;
        Ok(Self {
            link,
            records,
            timeout,
            state: State::Attached,
            task: None,
            snapshot: None,
            invalidated: false,
            subscribed: false,
            updated: false,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Publish no requests until the caller has connected the service.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Whether a registration or lookup is active.
    pub const fn pending(&self) -> bool {
        self.task.is_some()
    }
    /// Last successful indication subscription.
    pub const fn subscribed(&self) -> bool {
        self.subscribed
    }
    /// True once per observed database change or group of changes.
    pub fn take_updated(&mut self) -> bool {
        core::mem::take(&mut self.updated)
    }
    /// Last complete, valid lookup.
    pub const fn snapshot(&self) -> Option<Snapshot> {
        self.snapshot
    }
    /// Records are visible only after all pages were checked and copied.
    pub fn domains(&self) -> Option<&[Domain]> {
        self.snapshot.map(|s| &self.records[..usize::from(s.count)])
    }
    /// Find a domain by its full path.
    pub fn find(&self, path: &[u8]) -> Option<Domain> {
        self.domains()?
            .iter()
            .copied()
            .find(|d| d.name.bytes() == path)
    }
    fn queue(&mut self, h: &(impl Diag + ?Sized), request: Request<'_>) -> Result<()> {
        self.link
            .begin(h, |dst, id| request.write(dst, id))
            .map_err(channel)?;
        Ok(())
    }
    /// Stage the first request. A new lookup invalidates the old cache.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), operation: Lookup<'_>) -> Result<()> {
        if self.state != State::Online || self.pending() {
            return Err(STATE);
        }
        let task = match operation {
            Lookup::Resolve(service) => {
                let name = Name::new(service)?;
                self.queue(
                    h,
                    Request::Lookup {
                        service,
                        offset: Some(0),
                    },
                )?;
                self.snapshot = None;
                Task::Resolve(name, Page::FIRST)
            }
            Lookup::Subscribe(on) => {
                self.queue(h, Request::Indications(Some(on)))?;
                Task::Subscribe(on)
            }
            Lookup::Publish { domain, services } => {
                self.queue(h, Request::Register { domain, services })?;
                Task::Publish
            }
        };
        self.invalidated = false;
        self.task = Some(task);
        Ok(())
    }
    /// Cancel a queued page or operation before publication.
    pub fn cancel(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.link.cancel_unsent(h).map_err(channel)?;
        self.task = None;
        Ok(())
    }
    fn response(&mut self, h: &(impl Diag + ?Sized)) -> Result<Discovery> {
        let task = self.task.take().ok_or(STATE)?;
        let response = Response::parse(self.link.complete(h).map_err(channel)?).map_err(frame)?;
        if !response.status.is_ok() {
            return Err(Error::Device(Fault::Status(response.status)));
        }
        let outcome = match task {
            Task::Publish => {
                self.snapshot = None;
                Database::Published
            }
            Task::Subscribe(on) => {
                self.subscribed = on;
                Database::Subscribed(on)
            }
            Task::Resolve(service, page) => {
                if self.invalidated {
                    return Err(REVISION);
                }
                let total = response.total.ok_or(PAGE)?;
                let next = page.next(
                    total,
                    response.revision,
                    response.domains.map_or(0, List::len),
                    self.records.len(),
                )?;
                if let Some(list) = response.domains {
                    let target =
                        &mut self.records[usize::from(page.offset)..usize::from(next.offset)];
                    for (slot, item) in target.iter_mut().zip(list.iter()) {
                        *slot = Domain::new(item).map_err(|_| PAGE)?;
                    }
                }
                if next.offset < total {
                    self.queue(
                        h,
                        Request::Lookup {
                            service: service.bytes(),
                            offset: Some(u32::from(next.offset)),
                        },
                    )?;
                    self.task = Some(Task::Resolve(service, next));
                    return Ok(Discovery::Progress);
                }
                let snapshot = Snapshot {
                    service,
                    revision: next.revision,
                    count: total,
                };
                self.snapshot = Some(snapshot);
                Database::Resolved(snapshot)
            }
        };
        Ok(Discovery::Complete(outcome))
    }
    fn advance(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Discovery> {
        let mut notice = Ok(Discovery::Progress);
        let progress = self
            .link
            .step(p, h, &mut |msg| {
                if msg.header.kind == Kind::Indication && msg.header.id == locator::UPDATED {
                    notice = locator::updated(msg)
                        .map(|()| Discovery::Updated)
                        .map_err(frame);
                }
            })
            .map_err(channel)?;
        match progress {
            Step::Reply => self.response(h),
            Step::Idle | Step::Blocked => Ok(Discovery::Idle),
            Step::Sent => Ok(Discovery::Progress),
            Step::Notice => {
                let event = notice?;
                if event == Discovery::Updated {
                    self.snapshot = None;
                    self.invalidated = true;
                    self.updated = true;
                }
                Ok(event)
            }
        }
    }
    /// Publish one request or process one incoming message, including
    /// database changes when no lookup is active.
    pub fn step(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Diag + ?Sized),
    ) -> Result<Discovery> {
        if self.state != State::Online {
            return Err(STATE);
        }
        let result = self.advance(p, h);
        if let Err(e) = result
            && !matches!(
                e,
                Error::Device(Fault::Status(_) | Fault::Revision | Fault::Page)
                    | Error::Invalid(Invalid::Capacity(_))
            )
        {
            self.snapshot = None;
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Continue a pending operation without repeating an accepted packet.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Database> {
        if !self.pending() {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, Wait::Lookup, self.timeout);
        loop {
            match self.step(p, h)? {
                Discovery::Complete(outcome) => return wait.ready(Ok(outcome)),
                _ => wait.not_yet_unread().await?,
            }
        }
    }
    /// Execute one registry operation.
    pub async fn execute(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        operation: Lookup<'_>,
    ) -> Result<Database> {
        self.begin(h, operation)?;
        self.finish(p, h).await
    }
    /// Resolve and return all domains offering this service.
    pub async fn lookup(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        service: &[u8],
    ) -> Result<&[Domain]> {
        self.execute(p, h, Lookup::Resolve(service)).await?;
        self.domains().ok_or(STATE)
    }
    /// Stop when no registration or request is active.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Online || self.pending() || self.subscribed {
            return Err(STATE);
        }
        self.disconnect(h);
        Ok(())
    }
    /// Invalidate old results and subscriptions after a service disconnect.
    pub fn disconnect(&mut self, h: &(impl Diag + ?Sized)) {
        self.link.reset(h);
        self.task = None;
        self.snapshot = None;
        self.subscribed = false;
        self.updated = false;
        self.invalidated = false;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Return packet and domain storage after stopping.
    pub fn into_buffers(self) -> (T, R, &'a mut [Domain]) {
        let (tx, rx) = self.link.into_buffers();
        (tx, rx, self.records)
    }
}
