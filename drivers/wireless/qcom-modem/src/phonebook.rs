//! Phonebook manager. Record data borrows each indication and is never
//! retained. Keep rows provisional until [`Progress::result`] succeeds.
//!
//! The modem's row indications have a packet sequence, but no host
//! transaction token. One read runs per client, including after timeout.
//! A refreshed directory invalidates the result and the rest of the
//! selected transfer is still consumed before another read can start.
use crate::{
    Endpoint, Error, Fault, Result, Timeouts,
    controller::private::{Operation, Service},
    error::{CHANGED, CONFIG, CONFLICT, MISMATCH},
};
use hw::Bound;
use qmi::{
    Header, Kind, Message, ServiceError, ServiceResult,
    pbm::{self, records as r},
    radio::{Empty, Failure, Method, Notice},
};
mod commands;
/// Primary through tertiary card and global sessions in the PBM v01 profile.
const SESSIONS: usize = 11;
/// One counted read of an inclusive record interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Requested phonebook and identifiers.
    pub span: r::Span,
    /// Record count reported by the direct response.
    pub expected: Option<u16>,
    /// Unique rows accepted so far.
    pub delivered: u16,
    /// First packet establishes the sequence origin.
    pub next: Option<u16>,
    /// A record, refresh or initialization event invalidated this snapshot.
    pub changed: bool,
}
impl Progress {
    fn new(span: r::Span) -> Self {
        Self {
            span,
            expected: None,
            delivered: 0,
            next: None,
            changed: false,
        }
    }
    fn pending(self) -> bool {
        self.expected != Some(self.delivered)
    }
    /// A completed read is usable only if no conflicting change arrived.
    pub fn result(self) -> Option<Result<u16>> {
        if self.pending() {
            None
        } else if self.changed {
            Some(Err(CHANGED))
        } else {
            Some(Ok(self.delivered))
        }
    }
    fn count(&mut self, n: Option<u16>) -> Result<()> {
        let n = n.ok_or(MISMATCH)?;
        if n < self.delivered || u32::from(n) > width(self.span) {
            return Err(CONFLICT);
        }
        self.expected = Some(n);
        Ok(())
    }
}
fn width(span: r::Span) -> u32 {
    u32::from(span.last) + 1 - u32::from(span.first)
}
fn same_book(a: pbm::Phonebook, b: pbm::Phonebook) -> bool {
    a.session == b.session && a.kind & b.kind != 0
}
/// Asynchronous phonebook events. Text and numbers stay in the current packet.
#[derive(Clone, Copy)]
pub enum Event<'a> {
    /// Transfer rows, including supplementary data.
    Rows(&'a r::Rows<'a>, Progress),
    /// Packet for another transfer or wrong sequence number.
    Stale(r::Batch<'a>),
    /// A record was added, modified or deleted.
    Changed(r::Change),
    /// Card refresh transition.
    Refresh(r::Status),
    /// One phonebook is ready.
    Ready(pbm::Phonebook),
    /// Updated service-number directory.
    Emergency(&'a r::Emergency<'a>),
    /// Ready phonebook masks by session.
    AllReady(r::Available<'a>),
    /// Additional number label change.
    Label(r::LabelEvent<'a>),
    /// Group catalog change.
    Group(r::LabelEvent<'a>),
    /// Physical slot initialization.
    Initialized(u32),
    /// Unknown message or stale reply.
    Other(Header),
}
/// PBM client. `N` bytes track up to `8*N` consecutive record identifiers
/// without retaining any names or numbers. Wider reads can be split.
pub struct Phonebook<const N: usize = 128> {
    seen: [u8; N],
    progress: Option<Progress>,
    staged: Option<r::Span>,
    known: [u16; SESSIONS],
    ready: [u16; SESSIONS],
    mask: u32,
    requested: u32,
    binding: Option<u8>,
    index: Option<u8>,
    query: Option<pbm::Phonebook>,
    changed: bool,
}
impl<const N: usize> Default for Phonebook<N> {
    fn default() -> Self {
        Self {
            seen: [0; N],
            progress: None,
            staged: None,
            known: [0; SESSIONS],
            ready: [0; SESSIONS],
            mask: 0,
            requested: 0,
            binding: None,
            index: None,
            query: None,
            changed: false,
        }
    }
}
impl<const N: usize> Phonebook<N> {
    /// Most recent read, including a pending read.
    pub const fn progress(&self) -> Option<Progress> {
        self.progress
    }
    /// Active subscription index.
    pub const fn binding(&self) -> Option<u8> {
        self.binding
    }
    /// Accepted event mask.
    pub const fn subscriptions(&self) -> u32 {
        self.mask
    }
    /// Whether all specified phonebooks are ready. Unknown and
    /// newer session codes remain discoverable via the raw event.
    pub fn ready(&self, book: pbm::Phonebook) -> Option<bool> {
        let i = usize::from(book.session);
        let known = *self.known.get(i)?;
        (book.kind != 0 && known & book.kind == book.kind)
            .then(|| self.ready[i] & book.kind == book.kind)
    }
    fn status(&mut self, book: pbm::Phonebook, value: Option<bool>) {
        if self.query.is_some_and(|q| same_book(q, book)) {
            self.changed = true;
        }
        let i = usize::from(book.session);
        let Some(known) = self.known.get_mut(i) else {
            return;
        };
        if let Some(ready) = value {
            *known |= book.kind;
            if ready {
                self.ready[i] |= book.kind;
            } else {
                self.ready[i] &= !book.kind;
            }
        } else {
            *known &= !book.kind;
            self.ready[i] &= !book.kind;
        }
    }
    fn invalidate(&mut self, book: pbm::Phonebook, id: Option<u16>) {
        if let Some(v) = &mut self.progress
            && same_book(book, v.span.phonebook)
            && id.is_none_or(|n| (v.span.first..=v.span.last).contains(&n))
        {
            v.changed = true;
        }
    }
    fn start(&mut self, span: r::Span) {
        self.seen.fill(0);
        self.progress = Some(Progress::new(span));
    }
    fn rows(&mut self, v: &r::Rows<'_>) -> ServiceResult<Option<Progress>> {
        let Some(mut progress) = self.progress else {
            return Ok(None);
        };
        let b = v.batch;
        if !progress.pending()
            || b.phonebook != progress.span.phonebook
            || progress.next.is_some_and(|n| n != b.sequence)
        {
            return Ok(None);
        }
        let invalid = ServiceError::Value(1);
        let mut total = progress.delivered;
        let records = b.records;
        // Validate the complete packet before changing either bitmap or count.
        for (i, row) in records.iter().enumerate() {
            let offset = row.id.checked_sub(progress.span.first).ok_or(invalid)?;
            let (index, mask) = location(offset);
            if row.id > progress.span.last
                || self.seen.get(index).is_none_or(|bits| bits & mask != 0)
                || records.iter().take(i).any(|earlier| earlier.id == row.id)
            {
                return Err(invalid);
            }
            total = total.checked_add(1).ok_or(invalid)?;
        }
        if total == progress.delivered || progress.expected.is_some_and(|n| total > n) {
            return Err(invalid);
        }
        let unknown = |id| !records.iter().any(|row| row.id == id);
        if v.names.is_some_and(|s| s.iter().any(|r| unknown(r.id)))
            || v.numbers.is_some_and(|s| s.iter().any(|r| unknown(r.id)))
            || v.groups.is_some_and(|s| s.iter().any(|r| unknown(r.id)))
            || v.emails.is_some_and(|s| s.iter().any(|r| unknown(r.id)))
            || v.visibility
                .is_some_and(|s| s.iter().any(|r| unknown(r.id)))
        {
            return Err(invalid);
        }
        for row in records.iter() {
            let (index, mask) = location(row.id - progress.span.first);
            self.seen[index] |= mask;
        }
        progress.next = Some(b.sequence.wrapping_add(1));
        progress.delivered = total;
        self.progress = Some(progress);
        Ok(Some(progress))
    }
}
fn location(offset: u16) -> (usize, u8) {
    (usize::from(offset / 8), 1u8 << (offset % 8))
}
impl<const N: usize> Endpoint for Phonebook<N> {
    const SERVICE: u32 = pbm::SERVICE;
    type Event<'a> = Event<'a>;
}
impl<const N: usize> Service for Phonebook<N> {
    fn reset(&mut self) {
        *self = Self::default();
    }
    fn draining(&self, t: Timeouts) -> Option<Bound> {
        self.progress
            .is_some_and(Progress::pending)
            .then_some(t.control)
    }
    fn allows(&self, _: u16) -> bool {
        self.progress.is_none_or(|v| !v.pending())
    }
    fn cancelled(&mut self, id: u16) {
        if id == r::Read::ID {
            self.staged = None;
        }
        self.query = None;
    }
    fn sent(&mut self, header: Header) {
        if header.id == r::Read::ID
            && let Some(span) = self.staged.take()
        {
            self.start(span);
        }
        self.changed = false;
    }
    fn rejected(&mut self, id: u16, _: Failure<'_>) -> Result<()> {
        self.query = None;
        if id == r::Read::ID && self.progress.take().is_some_and(|v| v.delivered > 0) {
            return Err(CONFLICT);
        }
        Ok(())
    }
    fn observe(
        &mut self,
        msg: Message<'_>,
        _: Option<Header>,
        notify: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if msg.header.kind != Kind::Indication {
            notify(Event::Other(msg.header));
            return Ok(());
        }
        match msg.header.id {
            r::Records::ID => {
                let v = r::Records.read(msg)?;
                if let Some(progress) = self.rows(&v)? {
                    notify(Event::Rows(&v, progress));
                } else {
                    notify(Event::Stale(v.batch));
                }
            }
            r::Changed::ID => {
                let v = r::Changed.read(msg)?.change;
                self.invalidate(v.phonebook, Some(v.id));
                notify(Event::Changed(v));
            }
            r::Refresh::ID => {
                let v = r::Refresh.read(msg)?.status;
                self.invalidate(v.phonebook, None);
                self.status(v.phonebook, (v.value == r::REFRESH_START).then_some(false));
                notify(Event::Refresh(v));
            }
            r::Ready::ID => {
                let book = r::Ready.read(msg)?.phonebook;
                self.status(book, Some(true));
                notify(Event::Ready(book));
            }
            r::AllReady::ID => {
                let v = r::AllReady.read(msg)?;
                for book in v.sessions.iter() {
                    self.status(book, Some(true));
                }
                notify(Event::AllReady(v));
            }
            r::EmergencyChanged::ID => notify(Event::Emergency(&r::EmergencyChanged.read(msg)?)),
            r::LabelChanged::ID => notify(Event::Label(r::LabelChanged.read(msg)?)),
            r::GroupChanged::ID => notify(Event::Group(r::GroupChanged.read(msg)?)),
            r::SimReady::ID => {
                let slot = r::SimReady.read(msg)?.slot;
                self.ready.fill(0);
                self.known.fill(0);
                self.changed = true;
                if let Some(v) = &mut self.progress {
                    v.changed = true;
                }
                notify(Event::Initialized(slot));
            }
            _ => notify(Event::Other(msg.header)),
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn counted_read_bounds() {
    let span = r::Span {
        phonebook: pbm::Phonebook {
            session: 0,
            kind: 1,
        },
        first: kani::any(),
        last: kani::any(),
    };
    kani::assume(span.first <= span.last);
    let mut p = Progress::new(span);
    p.delivered = kani::any();
    let count = kani::any::<u16>();
    let ok = p.count(Some(count)).is_ok();
    assert_eq!(
        ok,
        count >= p.delivered && u32::from(count) <= u32::from(span.last - span.first) + 1
    );
    assert_eq!(p.result().is_some(), ok && p.delivered == count);
    let offset = kani::any::<u16>();
    let (i, mask) = location(offset);
    assert_eq!(i * 8 + mask.trailing_zeros() as usize, usize::from(offset));
}
