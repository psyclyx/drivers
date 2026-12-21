//! Dynamic sensor IDs from the QSH SUID service. The caller supplies
//! the requested data types and storage for each list. Reuse a directory
//! only with its original controller.
//!
//! linux: Qualcomm sensinghub, sns_suid.proto. Registrations accumulate
//! until a directory disable or session teardown. A list replaces the
//! previous list for the same type. The discovery-complete notification
//! belongs to the whole session and can precede later lookups.
use crate::{
    Command, Controller, Data, Event, Notice, Operation, Outcome, Request, Result, Suid, Ticket,
    Wait,
    error::{BUSY, REQUEST, SEQUENCE, STATE, decode},
    event::Schema,
    request::Lookup,
};
use hw::{Bound, Diag, Sleep, wait::Paced};
use ipc::Packet;

/// One explicit sensor selection. IDs are discovered afresh on each
/// connection. An empty destination retains just the count.
#[derive(Debug)]
pub struct Entry<'a> {
    lookup: Lookup<'a>,
    ids: &'a mut [Suid],
    report: Option<Report>,
}
#[derive(Clone, Copy, Debug)]
struct Report {
    total: usize,
    timestamp: u64,
}
impl<'a> Entry<'a> {
    /// Supply one nonempty type, its update policy and its ID buffer.
    pub const fn new(lookup: Lookup<'a>, ids: &'a mut [Suid]) -> Self {
        Self {
            lookup,
            ids,
            report: None,
        }
    }
    fn replace(&mut self, found: crate::event::Found<'_>, timestamp: u64) -> Result<()> {
        // Validate even entries beyond caller capacity before publishing.
        let count = found
            .sensors()
            .try_fold(0usize, |n, v| v.map(|_| n + 1))
            .map_err(decode)?;
        if self.lookup.default_only && count > 1 {
            return Err(SEQUENCE);
        }
        for (dst, id) in self.ids.iter_mut().zip(found.sensors()) {
            *dst = id.map_err(decode)?;
        }
        self.report = Some(Report {
            total: count,
            timestamp,
        });
        Ok(())
    }
    fn snapshot(&self) -> Option<Snapshot<'_>> {
        let Report { total, timestamp } = self.report?;
        Some(Snapshot {
            ids: &self.ids[..total.min(self.ids.len())],
            total,
            timestamp,
        })
    }
}

/// Most recent complete list. An empty list is an affirmative report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot<'a> {
    /// Retained IDs in firmware order.
    pub ids: &'a [Suid],
    /// Number of IDs reported, including those exceeding local capacity.
    pub total: usize,
    /// Sensor timer ticks attached to this list.
    pub timestamp: u64,
}
impl Snapshot<'_> {
    /// The caller's buffer omitted part of the list.
    pub const fn truncated(self) -> bool {
        self.ids.len() < self.total
    }
}

/// Completion condition for a bounded directory wait.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Until {
    /// Wait for at least one list per requested type.
    Lists,
    /// Also require the service-wide discovery-complete indication.
    Discovered,
}

/// A group of unique data types on one sensor client. Each request needs
/// its own service acknowledgement. One shared subscription slot suffices
/// for all continuous lookups.
#[must_use]
pub struct Directory<'e, 'a> {
    rows: &'e mut [Entry<'a>],
    generation: Option<u64>,
    accepted: usize,
    pending: Option<Ticket>,
}
impl<'e, 'a> Directory<'e, 'a> {
    /// Reject duplicate and wildcard types. A wildcard query can instead
    /// be issued explicitly as a [Command::Lookup].
    pub fn new(rows: &'e mut [Entry<'a>]) -> Result<Self> {
        if rows.is_empty() {
            return Err(REQUEST);
        }
        for (i, row) in rows.iter().enumerate() {
            let name = row.lookup.data_type;
            if name.is_empty()
                || name.as_bytes().contains(&0)
                || rows[..i].iter().any(|r| r.lookup.data_type == name)
            {
                return Err(REQUEST);
            }
        }
        Ok(Self {
            rows,
            generation: None,
            accepted: 0,
            pending: None,
        })
    }
    fn live(&self, c: &Controller<'_>) -> bool {
        self.generation.is_some() && self.generation == c.directory_generation()
    }
    /// Number of requests acknowledged on the active binding.
    pub fn accepted(&self, c: &Controller<'_>) -> usize {
        if self.live(c) { self.accepted } else { 0 }
    }
    /// Completion timestamp in hub ticks, independent of list delivery.
    pub fn discovery(&self, c: &Controller<'_>) -> Option<u64> {
        if self.live(c) {
            c.discovery_time()
        } else {
            None
        }
    }
    /// IDs only become visible after acknowledgement. A lost session
    /// or confirmed disable invalidates all snapshots.
    pub fn get<'s>(&'s self, c: &'s Controller<'_>, data_type: &str) -> Option<Snapshot<'s>> {
        self.rows[..self.accepted(c)]
            .iter()
            .find(|r| r.lookup.data_type == data_type)?
            .snapshot()
    }
    /// Whether registration and the selected wait condition are complete.
    pub fn ready(&self, c: &Controller<'_>, until: Until) -> bool {
        self.accepted(c) == self.rows.len()
            && self.rows.iter().all(|r| r.report.is_some())
            && (until == Until::Lists || c.discovery_time().is_some())
    }
    fn prepare(&mut self, c: &Controller<'_>) -> Result<()> {
        let generation = c.directory_generation().ok_or(STATE)?;
        if self.generation != Some(generation) {
            self.generation = Some(generation);
            self.accepted = 0;
            self.pending = None;
            for row in &mut *self.rows {
                row.report = None;
            }
        }
        if self.pending.map(Operation::Request) != c.pending() {
            return Err(BUSY);
        }
        Ok(())
    }
    /// Feed directory events from the controller's normal notice callback
    /// during unrelated exchanges or unsolicited delivery. Returns true
    /// when this directory consumed the event. A malformed list leaves
    /// the previous complete snapshot intact.
    pub fn observe(&mut self, event: Event<'_>) -> Result<bool> {
        if event.suid != Suid::DIRECTORY || self.generation.is_none() {
            return Ok(false);
        }
        match event.decode(Schema::Opaque).map_err(decode)? {
            Data::Discovered => Ok(true),
            Data::Lookup(found) => {
                let issued = self.accepted + usize::from(self.pending.is_some());
                let Some(row) = self.rows[..issued]
                    .iter_mut()
                    .find(|r| r.lookup.data_type == found.data_type)
                else {
                    return Ok(false);
                };
                row.replace(found, event.timestamp)?;
                Ok(true)
            }
            _ => Ok(false),
        }
    }
    fn deliver(
        &mut self,
        n: Notice<'_>,
        notify: &mut impl FnMut(Notice<'_>),
        error: &mut Result<()>,
    ) {
        if let Notice::Event(e) = n
            && error.is_ok()
        {
            *error = self.observe(e).map(|_| ());
        }
        notify(n);
    }
    /// Register each data type, collecting any early reports. If this
    /// wait is interrupted, call it again with the same controller and
    /// directory. The pending exchange is resumed without another send.
    /// A confirmed reset and fresh start permit explicit rediscovery.
    /// Do not independently finish or cancel this directory's commands.
    pub async fn register<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        p: &mut P,
        h: &H,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        self.prepare(c)?;
        while self.accepted < self.rows.len() {
            let index = self.accepted;
            if self.pending.is_none() {
                let cmd = Command::Lookup(self.rows[index].lookup);
                self.pending = Some(c.begin(h, Request::new(Suid::DIRECTORY, cmd))?);
            }
            let mut seen = Ok(());
            let result = c
                .finish(p, h, &mut |n| self.deliver(n, notify, &mut seen))
                .await;
            match result {
                Ok(Outcome::Accepted(t)) if self.pending == Some(t) => {
                    self.accepted += 1;
                    self.pending = None;
                    seen?;
                }
                Ok(_) => return Err(SEQUENCE),
                Err(e) => {
                    if c.pending().is_none() {
                        self.pending = None;
                        self.rows[index].report = None;
                    }
                    return Err(e);
                }
            }
        }
        Ok(())
    }
    /// Withdraw only the command still waiting for send capacity.
    /// Already accepted registrations remain in force.
    pub fn cancel_unsent<H: Diag + ?Sized>(&mut self, c: &mut Controller<'_>, h: &H) -> Result<()> {
        if !self.live(c)
            || self.pending.is_none()
            || self.pending.map(Operation::Request) != c.pending()
        {
            return Err(STATE);
        }
        c.cancel_unsent(h)?;
        self.pending = None;
        self.rows[self.accepted].report = None;
        Ok(())
    }
    /// Wait for list publication after registration. The supplied bound
    /// is independent of per-request acknowledgement timeouts. A timeout
    /// leaves accepted registrations live. Resume with the same call.
    pub async fn wait<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<'_>,
        p: &mut P,
        h: &H,
        until: Until,
        bound: Bound,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<()> {
        if self.accepted(c) != self.rows.len() {
            return Err(STATE);
        }
        if c.pending().is_some() {
            return Err(BUSY);
        }
        let mut wait = Paced::start(h, Wait::Discovery, bound);
        loop {
            if self.ready(c, until) {
                return wait.ready(Ok(()));
            }
            let mut seen = Ok(());
            c.advance(p, h, &mut |n| self.deliver(n, notify, &mut seen))?;
            seen?;
            if self.ready(c, until) {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn directory_extent_matches_report() {
    let mut ids = [Suid::DIRECTORY; 2];
    let mut e = Entry::new(
        Lookup {
            data_type: "test",
            updates: true,
            default_only: false,
        },
        &mut ids,
    );
    assert!(e.snapshot().is_none());
    let total = kani::any::<usize>();
    let timestamp = kani::any::<u64>();
    e.report = Some(Report { total, timestamp });
    let s = e.snapshot().unwrap();
    assert_eq!(s.timestamp, timestamp);
    assert_eq!(s.ids.len(), total.min(2));
    assert_eq!(s.truncated(), total > 2);
}
