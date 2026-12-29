//! The fences (`synx_global.c`).
use crate::layout::{
    CORES, COUNTS, ENTRIES, HANDLE, HARDWARE, JOINS, KEY, Layout, PARENTS, STATUS, encode, failed,
    index, join,
};
use crate::{Core, Fault, Handle, Invalid, Link, Result, status};

/// How many joins can wait to hear of their parts. Nobody but a firmware
/// joins joins, and each level adds three at most.
const OWED: usize = 32;

/// The table, seen from the application processors.
#[derive(Debug)]
pub struct Table<L> {
    link: L,
    layout: Layout,
    /// Joins that have yet to hear that a part has ended, and how.
    owed: [(u16, u32); OWED],
    owing: usize,
}

/// An entry, read under its lock.
#[derive(Debug, Clone, Copy)]
struct Entry {
    status: u32,
    handle: u32,
    references: u16,
    parts: u16,
    subscribers: u16,
    waiters: u16,
    joins: [u16; PARENTS],
}

impl Entry {
    const fn is_free(&self) -> bool {
        self.references == 0 || self.handle == 0
    }
    /// Not signalled, or some part of it is not.
    const fn is_pending(&self) -> bool {
        self.status == status::ACTIVE || self.parts != 0
    }
}

/// Which entry to look at: by a handle, which has to be the entry's, or as a
/// join that a part names.
#[derive(Debug, Clone, Copy)]
enum Name {
    Handle(Handle),
    Index(u16),
}

impl<L: Link> Table<L> {
    /// Touches nothing. `custom` is the size of an entry, which IPCLite
    /// knows (`ipclite`'s `region().custom`), or 0 for the default.
    pub fn new(link: L, custom: u32) -> Result<Self> {
        let layout = Layout::new(link.len(), custom)?;
        Ok(Self {
            link,
            layout,
            owed: [(0, 0); OWED],
            owing: 0,
        })
    }

    /// Clear the region. After IPCLite's memory is laid out, and before any
    /// of the others is released from reset.
    pub fn start(&mut self) {
        for at in (0..self.link.len() / 4).map(|i| i * 4) {
            self.link.write(at, 0);
        }
        self.owing = 0;
        // Entry 0 is no fence.
        self.link.compare_exchange(0, 0, 1);
    }

    /// What the caller has lent.
    pub const fn link(&mut self) -> &mut L {
        &mut self.link
    }
    /// Give it back.
    pub fn into_link(self) -> L {
        self.link
    }

    // ---- entries -----------------------------------------------------------

    /// Do something with an entry under its lock.
    fn locked<T>(
        &mut self,
        name: Name,
        f: impl FnOnce(&mut Self, usize, Entry) -> Result<T>,
    ) -> Result<T> {
        let i = match name {
            Name::Handle(h) => index(h.0).ok_or(Invalid::Handle)?,
            Name::Index(i) => i,
        };
        let lock = usize::from(i) & 0xff;
        if !self.link.try_lock(lock) {
            return Err(Fault::Lock(lock as u16).into());
        }
        let at = self.layout.entry(i);
        let e = self.read(at);
        let done = match name {
            Name::Handle(h) if e.handle != h.0 || e.is_free() => Err(Invalid::Handle.into()),
            _ => f(self, at, e),
        };
        self.link.unlock(lock);
        done
    }
    fn read(&mut self, at: usize) -> Entry {
        let mut word = |i: usize| self.link.read(at + i * 4);
        let half = |w: u32| [w as u16, (w >> 16) as u16];
        let [references, parts] = half(word(COUNTS));
        let [subscribers, waiters] = half(word(CORES));
        let ([a, b], [c, d]) = (half(word(JOINS)), half(word(JOINS + 1)));
        Entry {
            status: word(STATUS),
            handle: word(HANDLE),
            references,
            parts,
            subscribers,
            waiters,
            joins: [a, b, c, d],
        }
    }
    fn write(&mut self, at: usize, e: &Entry) {
        let both = |low: u16, high: u16| u32::from(low) | u32::from(high) << 16;
        for (i, v) in [
            (STATUS, e.status),
            (HANDLE, e.handle),
            (COUNTS, both(e.references, e.parts)),
            (CORES, both(e.subscribers, e.waiters)),
            (JOINS, both(e.joins[0], e.joins[1])),
            (JOINS + 1, both(e.joins[2], e.joins[3])),
        ] {
            self.link.write(at + i * 4, v);
        }
    }
    /// Take `n` references away and store the entry. If none is left it is
    /// cleared, and its place has to be [given back](Self::free).
    fn put(&mut self, at: usize, mut e: Entry, n: u16) -> bool {
        e.references = e.references.saturating_sub(n);
        if e.references > 0 {
            self.write(at, &e);
            return false;
        }
        for i in 0..self.layout.stride / 4 {
            self.link.write(at + i * 4, 0);
        }
        true
    }
    /// The entry can be taken again. After its lock is given back, so that
    /// whoever takes it finds it clear.
    fn free(&mut self, i: u16) {
        self.change(i, |word, bit| word & !bit);
    }
    /// Change the bit of an entry (`ipclite_global_test_and_set_bit()`).
    /// Returns whether it was set.
    fn change(&mut self, i: u16, f: impl Fn(u32, u32) -> u32) -> bool {
        let (at, bit) = (usize::from(i) / 32 * 4, 1 << (i % 32));
        let mut old = self.link.read(at);
        loop {
            let seen = self.link.compare_exchange(at, old, f(old, bit));
            if seen == old {
                return old & bit != 0;
            }
            old = seen;
        }
    }

    // ---- making and releasing ----------------------------------------------

    /// A new fence (`synx_alloc_global_handle()`). `key` is for clients that
    /// check who gives them a handle; 0 is none.
    ///
    /// It takes one reference, which [`release`](Self::release) gives back.
    pub fn create(&mut self, key: u64) -> Result<Handle> {
        self.make(key, 0)
    }
    /// With `parts` to wait for, which have a reference of their own.
    fn make(&mut self, key: u64, parts: u16) -> Result<Handle> {
        let i = self.take()?;
        let handle = Handle(encode(i, Core::Apps as u32));
        let made = self.locked(Name::Index(i), |t, at, e| {
            let clear = |t: &mut Self, w: usize| t.link.read(at + w * 4) == 0;
            let rest = clear(t, KEY) && clear(t, KEY + 1);
            if e.status != 0 || e.handle != 0 || e.references != 0 || e.joins[0] != 0 {
                return Err(Fault::Dirty(i).into());
            }
            if !rest || e.subscribers != 0 {
                return Err(Fault::Dirty(i).into());
            }
            t.write(
                at,
                &Entry {
                    status: status::ACTIVE,
                    handle: handle.0,
                    references: 1 + u16::from(parts != 0),
                    parts,
                    subscribers: Core::Apps.bit() as u16,
                    waiters: 0,
                    joins: [0; PARENTS],
                },
            );
            t.link.write(at + HARDWARE * 4, 0);
            t.link.write(at + KEY * 4, key as u32);
            t.link.write(at + KEY * 4 + 4, (key >> 32) as u32);
            Ok(handle)
        });
        // A dirty entry stays taken. This one has not been looked at.
        if matches!(made, Err(crate::Error::Device(Fault::Lock(_)))) {
            self.free(i);
        }
        made
    }
    /// The first free entry, now taken (`synx_global_alloc_index()`).
    fn take(&mut self) -> Result<u16> {
        for w in 0..ENTRIES / 32 {
            loop {
                let word = self.link.read(w * 4);
                if word == u32::MAX {
                    break;
                }
                let i = (w * 32) as u16 + word.trailing_ones() as u16;
                if !self.change(i, |word, bit| word | bit) {
                    return Ok(i);
                }
            }
        }
        Err(Invalid::TableFull.into())
    }

    /// A fence that another processor has made, by its number. Takes a
    /// reference (`synx_global_get_ref()`). Once per fence: the caller keeps
    /// a list of those it has.
    pub fn import(&mut self, number: u32) -> Result<Handle> {
        let handle = Handle(number);
        self.locked(Name::Handle(handle), |t, at, mut e| {
            e.references = e.references.checked_add(1).ok_or(Invalid::Handle)?;
            t.write(at, &e);
            Ok(handle)
        })
    }

    /// The key a fence was made with.
    pub fn key(&mut self, handle: Handle) -> Result<u64> {
        self.locked(Name::Handle(handle), |t, at, _| {
            let mut word = |i: usize| u64::from(t.link.read(at + (KEY + i) * 4));
            Ok(word(0) | word(1) << 32)
        })
    }

    /// Give the reference back (`synx_util_destroy_coredata()`). A fence that
    /// others need stays.
    pub fn release(&mut self, handle: Handle) -> Result<()> {
        let gone = self.locked(Name::Handle(handle), |t, at, mut e| {
            e.subscribers &= !(Core::Apps.bit() as u16);
            Ok(t.put(at, e, 1))
        })?;
        if gone {
            self.free(handle.0 as u16);
        }
        Ok(())
    }

    // ---- waiting -----------------------------------------------------------

    /// How it has ended. `None` if it has not (`synx_global_get_status()`).
    pub fn status(&mut self, handle: Handle) -> Result<Option<u32>> {
        self.locked(Name::Handle(handle), |_, _, e| {
            Ok((!e.is_pending()).then_some(e.status))
        })
    }

    /// The same, and if it has not ended, this side is told when it does: by
    /// a message from whoever ends it, or by [`Link::tell`] if that is this
    /// side (`synx_global_test_status_set_wait()`). Once for each call that
    /// returns `None` with nothing told in between.
    pub fn wait(&mut self, handle: Handle) -> Result<Option<u32>> {
        self.locked(Name::Handle(handle), |t, at, mut e| {
            if !e.is_pending() {
                return Ok(Some(e.status));
            }
            e.waiters |= Core::Apps.bit() as u16;
            t.write(at, &e);
            Ok(None)
        })
    }

    // ---- signalling --------------------------------------------------------

    /// End a fence (`synx_global_update_status_core()`). `status` is one of
    /// [`status`]'s or above [`RESERVED`](status::RESERVED).
    ///
    /// All who wait are told, and joins that this was the last part of end
    /// too. If a lock is not to be had along the way, what is left is done by
    /// the next call of this or of [`recover`](Self::recover).
    pub fn signal(&mut self, handle: Handle, status: u32) -> Result<()> {
        if !matches!(status, status::SUCCESS..=status::CRASHED) && status <= status::RESERVED {
            return Err(Invalid::Status(status).into());
        }
        // What was in the way before has its own error; this one's is first.
        let before = self.pass_on();
        self.room()?;
        let was = self.locked(Name::Handle(handle), |t, at, mut e| {
            if e.parts != 0 {
                return Err(Invalid::Joined.into());
            }
            if e.status != status::ACTIVE {
                return Err(Invalid::Signalled.into());
            }
            let was = e;
            e.status = status;
            e.waiters = 0;
            t.write(at, &e);
            Ok(was)
        })?;
        self.announce(&was, status);
        self.pass_on().and(before)
    }
    /// Is there room to note the joins of one more fence?
    const fn room(&self) -> Result<()> {
        if self.owing + PARENTS > OWED {
            return Err(crate::Error::Device(Fault::Depth));
        }
        Ok(())
    }
    /// Tell the waiters, and note the joins. There is [room](Self::room).
    fn announce(&mut self, e: &Entry, status: u32) {
        for core in Core::ALL {
            if u32::from(e.waiters) & core.bit() != 0 {
                self.link.tell(core, Handle(e.handle), status);
            }
        }
        // The first on top: news travel in the order that Linux has.
        for join in e.joins.into_iter().rev().filter(|j| *j != 0) {
            // The others wrote it, so it can be anything.
            if usize::from(join) < ENTRIES && self.owing < OWED {
                self.owed[self.owing] = (join, status);
                self.owing += 1;
            }
        }
    }
    /// Tell joins of their parts until nothing is left. What cannot be
    /// locked stays for the next time. The newest is first, so that the list
    /// grows with the depth and not with the width.
    fn pass_on(&mut self) -> Result<()> {
        let (mut stuck, mut result) = (0, Ok(()));
        while self.owing > stuck {
            self.owing -= 1;
            let next = self.owed[self.owing];
            let ended = self.room().and_then(|()| self.part_ended(next.0, next.1));
            match ended {
                Ok(Some((e, status))) => self.announce(&e, status),
                Ok(None) => {}
                Err(e) => {
                    self.owed[self.owing] = self.owed[stuck];
                    self.owed[stuck] = next;
                    self.owing += 1;
                    stuck += 1;
                    result = result.and(Err(e));
                }
            }
        }
        result
    }
    /// A part of a join has ended. Returns the join if it was the last.
    fn part_ended(&mut self, i: u16, part: u32) -> Result<Option<(Entry, u32)>> {
        let (ended, gone) = self.locked(Name::Index(i), |t, at, mut e| {
            // Nothing waits for it: somebody has not kept to the rules.
            if e.is_free() || e.parts == 0 {
                return Ok((None, false));
            }
            e.parts -= 1;
            e.status = join(e.status, part);
            if e.parts != 0 {
                t.write(at, &e);
                return Ok((None, false));
            }
            let was = e;
            e.waiters = 0;
            // The parts had a reference.
            let gone = t.put(at, e, 1);
            Ok((Some((was, was.status)), gone))
        })?;
        if gone {
            self.free(i);
        }
        Ok(ended)
    }

    // ---- joins ---------------------------------------------------------------

    /// A fence that ends when all of `parts` have (`synx_global_merge()`). If
    /// one fails it ends as that one did. This side needs a reference to each
    /// part only during the call.
    pub fn merge(&mut self, parts: &[Handle], key: u64) -> Result<Handle> {
        let alike = |(i, p): (usize, &Handle)| parts[..i].contains(p);
        if parts.len() < 2 || parts.len() >= ENTRIES || parts.iter().enumerate().any(alike) {
            return Err(Invalid::Parts.into());
        }
        // Sees most mistakes before anything has changed.
        for p in parts {
            self.locked(Name::Handle(*p), |_, _, e| {
                let full = e.is_pending() && !e.joins.contains(&0);
                let full = full.then_some(Invalid::Parents);
                full.map_or(Ok(()), |e| Err(e.into()))
            })?;
        }
        // One more part than there are, so that it cannot end before all of
        // them are here.
        let whole = self.make(key, parts.len() as u16 + 1)?;
        let index = whole.0 as u16;
        let (mut ended, mut so_far) = (1, status::ACTIVE);
        let mut failure = Ok(());
        for p in parts {
            let part = self.locked(Name::Handle(*p), |t, at, mut e| {
                if !e.is_pending() {
                    return Ok(Some(e.status));
                }
                let free = e.joins.iter_mut().find(|j| **j == 0);
                *free.ok_or(Invalid::Parents)? = index;
                t.write(at, &e);
                Ok(None)
            });
            match part {
                Ok(None) => {}
                Ok(Some(status)) => {
                    ended += 1;
                    so_far = join(so_far, status);
                }
                // It will not end this, so count it as if it had.
                Err(e) => {
                    ended += 1;
                    so_far = status::ERROR;
                    failure = failure.and(Err(e));
                }
            }
        }
        let gone = self.locked(Name::Handle(whole), |t, at, mut e| {
            e.parts = e.parts.saturating_sub(ended);
            if e.status == status::ACTIVE || failed(so_far) && !failed(e.status) {
                e.status = so_far;
            }
            // The last of its parts was here already, and the reference
            // that they have goes with it.
            let n = u16::from(e.parts == 0) + u16::from(failure.is_err());
            Ok(t.put(at, e, n))
        })?;
        if gone {
            self.free(index);
        }
        failure.map(|()| whole)
    }

    // ---- hardware fences -------------------------------------------------------

    /// The fence processor has a part in this fence, as `hardware` in its own
    /// table (`synx_global_test_status_update_coredata()`). With `waits` it
    /// wants to be told, otherwise it is the one that signals. It gets a
    /// reference of its own. If the fence has ended this says how, and
    /// nothing has changed.
    pub fn link_hardware(
        &mut self,
        handle: Handle,
        hardware: u32,
        waits: bool,
    ) -> Result<Option<u32>> {
        self.locked(Name::Handle(handle), |t, at, mut e| {
            if !e.is_pending() {
                return Ok(Some(e.status));
            }
            e.references = e.references.checked_add(1).ok_or(Invalid::Handle)?;
            let soccp = Core::Soccp.bit() as u16;
            e.subscribers |= soccp;
            if waits {
                e.waiters |= soccp;
            }
            t.write(at, &e);
            t.link.write(at + HARDWARE * 4, hardware);
            Ok(None)
        })
    }

    /// `core` was to signal this fence and cannot: do it in its place, and
    /// give its reference back (`synx_global_recover_index()`). The driver of
    /// the hardware fences asks for this when it signals for a dead fence
    /// processor.
    pub fn stand_in(&mut self, core: Core, handle: Handle, status: u32) -> Result<()> {
        if core == Core::Apps {
            return Err(Invalid::Core.into());
        }
        if status <= status::ACTIVE {
            return Err(Invalid::Status(status).into());
        }
        let before = self.pass_on();
        self.give_up(core, Name::Handle(handle), status)?;
        self.pass_on().and(before)
    }
    /// Take away the reference that `core` has, if it has one, and end the
    /// fence if it still can. Returns the hardware fence that waited for it.
    fn give_up(&mut self, core: Core, name: Name, status: u32) -> Result<Option<u32>> {
        self.room()?;
        let bit = core.bit() as u16;
        let (was, gone, waited) = self.locked(name, |t, at, mut e| {
            if e.is_free() || e.subscribers & bit == 0 {
                return Ok((None, None, None));
            }
            let theirs = t.link.read(at + HARDWARE * 4);
            let waited = e.waiters & bit != 0 && e.is_pending();
            e.subscribers &= !bit;
            // It hears nothing any more.
            e.waiters &= !bit;
            let mut was = None;
            if e.parts == 0 && e.status == status::ACTIVE {
                was = Some(e);
                (e.status, e.waiters) = (status, 0);
            }
            let gone = t.put(at, e, 1).then_some(e.handle as u16);
            Ok((was, gone, waited.then_some(theirs)))
        })?;
        if let Some(i) = gone {
            self.free(i);
        }
        if let Some(e) = was {
            self.announce(&e, status);
        }
        Ok(waited)
    }

    /// A processor has crashed and is in reset, and IPCLite has recovered
    /// from that, so its locks are free. Every fence it had a reference to
    /// loses that, and ends with [`CRASHED`](status::CRASHED), whether the
    /// processor was to signal it or waited for it. A join goes on waiting
    /// for its parts.
    ///
    /// For the fence processor `hardware` gets the numbers of its own
    /// fences that waited for one of these. Signal them there.
    ///
    /// If this fails, call it again: it goes on where it was.
    pub fn recover(&mut self, core: Core, mut hardware: impl FnMut(u32)) -> Result<()> {
        if core == Core::Apps {
            return Err(Invalid::Core.into());
        }
        let mut result = self.pass_on();
        // Changes nothing, but it is fully ordered: the bits that the dead one
        // has set are seen from here on.
        self.change(0, |word, _| word);
        for i in 1..ENTRIES as u16 {
            let word = self.link.read(usize::from(i) / 32 * 4);
            if word >> (i % 32) & 1 == 0 {
                continue;
            }
            match self.give_up(core, Name::Index(i), status::CRASHED) {
                Ok(Some(theirs)) if core == Core::Soccp => hardware(theirs),
                Ok(_) => {}
                Err(e) => result = result.and(Err(e)),
            }
            result = result.and(self.pass_on());
        }
        // Only what is left now counts.
        self.pass_on().and(result)
    }
}
