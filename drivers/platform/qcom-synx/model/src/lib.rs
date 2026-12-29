//! The synx region as the other processors see it, and their firmware.
//!
//! [`Region`] keeps this side's writes back until a lock or an atomic
//! operation orders them, and shows the others an arbitrary part of them
//! before; what the others write reaches this side as late. It notes every
//! access that breaks the rules: an entry changed without its lock, the
//! bitmap changed other than atomically, a message sent or a second lock
//! taken while one is held.
//!
//! [`Firmware`] is another processor. Its sources are not public. It does
//! what the vendor's Linux driver (`synx_global.c`), which has the same
//! table, does with it: a join is told how its last *part* ended, not how
//! the part's own parts did.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use qcom_synx::{Core, ENTRIES, Handle, Link};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::rc::Rc;

/// Bytes of the region on the phone (`IPCMEM_GLOBAL_PARTITION`, less its
/// header).
pub const LEN: usize = 252 * 1024;
/// The size of an entry on the phone.
pub const STRIDE: u32 = 0x30;
/// Where the table starts.
const TABLE: usize = 520;

/// A message, or this side's note to itself.
pub type Told = (Core, u32, u32);

/// Something the others do at the most inconvenient time.
type Meanwhile = VecDeque<Box<dyn FnOnce()>>;

struct State {
    seen: Vec<u32>,
    pending: BTreeMap<usize, u32>,
    stale: BTreeMap<usize, u32>,
    dice: u64,
    locks: [Option<Core>; 256],
    jammed: BTreeSet<usize>,
    told: Vec<Told>,
    started: bool,
    wrong: Vec<String>,
    accesses: usize,
}

impl State {
    fn roll(&mut self) -> bool {
        self.dice ^= self.dice << 13;
        self.dice ^= self.dice >> 7;
        self.dice ^= self.dice << 17;
        self.dice >> 20 & 1 == 0
    }
    fn order(&mut self) {
        for (at, v) in core::mem::take(&mut self.pending) {
            self.seen[at] = v;
        }
        self.stale.clear();
    }
    fn mine(&self) -> Option<usize> {
        self.locks.iter().position(|l| *l == Some(Core::Apps))
    }
}

/// The region, the locks and the messages. Clones are the same.
#[derive(Clone)]
pub struct Region {
    state: Rc<RefCell<State>>,
    meanwhile: Rc<RefCell<Meanwhile>>,
}

impl core::fmt::Debug for Region {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Region").finish_non_exhaustive()
    }
}

impl Region {
    /// `len` bytes full of rubbish.
    #[must_use]
    pub fn new(len: usize, seed: u64) -> Self {
        Self {
            state: Rc::new(RefCell::new(State {
                seen: vec![0xa5a5_a5a5; len / 4],
                pending: BTreeMap::new(),
                stale: BTreeMap::new(),
                dice: seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1,
                locks: [None; 256],
                jammed: BTreeSet::new(),
                told: vec![],
                started: false,
                wrong: vec![],
                accesses: 0,
            })),
            meanwhile: Rc::default(),
        }
    }
    /// The region of the phone.
    #[must_use]
    pub fn phone(seed: u64) -> Self {
        Self::new(LEN, seed)
    }
    /// The next time this side takes a lock, `what` happens just before.
    pub fn meanwhile(&self, what: impl FnOnce() + 'static) {
        self.meanwhile.borrow_mut().push_back(Box::new(what));
    }
    fn others(&self) {
        let next = self.meanwhile.borrow_mut().pop_front();
        if let Some(f) = next {
            f();
        }
    }
    /// Messages since the last call.
    #[must_use]
    pub fn told(&self) -> Vec<Told> {
        core::mem::take(&mut self.state.borrow_mut().told)
    }
    /// The rules that were broken.
    #[must_use]
    pub fn wrong(&self) -> Vec<String> {
        core::mem::take(&mut self.state.borrow_mut().wrong)
    }
    /// How often the region was read or written by this side.
    #[must_use]
    pub fn accesses(&self) -> usize {
        self.state.borrow().accesses
    }
    /// Nobody gets this lock any more, or everybody again.
    pub fn jam(&self, lock: usize, jammed: bool) {
        let mut s = self.state.borrow_mut();
        if jammed {
            s.jammed.insert(lock);
        } else {
            s.jammed.remove(&lock);
        }
    }
    /// `core` has crashed, and `IPCLite` frees its locks.
    pub fn crash(&self, core: Core) {
        for l in &mut self.state.borrow_mut().locks {
            *l = l.filter(|c| *c != core);
        }
    }
    /// The word as the others see it.
    #[must_use]
    pub fn remote(&self, at: usize) -> u32 {
        let mut s = self.state.borrow_mut();
        if let Some(v) = s.pending.get(&(at / 4)).copied()
            && s.roll()
        {
            s.seen[at / 4] = v;
            s.pending.remove(&(at / 4));
        }
        s.seen[at / 4]
    }
    /// One of the others writes.
    pub fn set_remote(&self, at: usize, value: u32) {
        let mut s = self.state.borrow_mut();
        let old = core::mem::replace(&mut s.seen[at / 4], value);
        s.stale.entry(at / 4).or_insert(old);
    }
    /// The entries that are taken, without the first.
    #[must_use]
    pub fn taken(&self) -> Vec<u16> {
        let set = |i: &u16| self.remote(usize::from(*i) / 32 * 4) >> (i % 32) & 1 != 0;
        (1..ENTRIES as u16).filter(set).collect()
    }
    /// An entry as the others see it, unless this side has its lock.
    #[must_use]
    pub fn entry(&self, i: u16) -> [u32; 12] {
        let base = TABLE + usize::from(i) * STRIDE as usize;
        core::array::from_fn(|w| self.remote(base + w * 4))
    }
    fn set_entry(&self, i: u16, e: &[u32; 12]) {
        let base = TABLE + usize::from(i) * STRIDE as usize;
        for (w, v) in e.iter().enumerate() {
            self.set_remote(base + w * 4, *v);
        }
    }
}

impl Link for Region {
    fn len(&self) -> usize {
        self.state.borrow().seen.len() * 4
    }
    fn read(&mut self, at: usize) -> u32 {
        let mut s = self.state.borrow_mut();
        s.accesses += 1;
        let i = at / 4;
        if let Some(v) = s.pending.get(&i) {
            return *v;
        }
        if s.stale.contains_key(&i) && s.roll() {
            s.stale.remove(&i);
        }
        s.stale.get(&i).copied().unwrap_or(s.seen[i])
    }
    fn write(&mut self, at: usize, value: u32) {
        let mut s = self.state.borrow_mut();
        s.accesses += 1;
        if s.started {
            let lock = at.checked_sub(TABLE).map(|o| (o / STRIDE as usize) & 0xff);
            if lock.is_none() || s.mine() != lock {
                s.wrong.push(format!("{at:#x} written without its lock"));
            }
            s.pending.insert(at / 4, value);
        } else {
            // Nobody listens before the first atomic operation.
            s.seen[at / 4] = value;
        }
    }
    fn compare_exchange(&mut self, at: usize, current: u32, new: u32) -> u32 {
        self.others();
        let mut s = self.state.borrow_mut();
        s.accesses += 1;
        s.order();
        s.started = true;
        let old = s.seen[at / 4];
        if old == current {
            s.seen[at / 4] = new;
        }
        old
    }
    fn try_lock(&mut self, lock: usize) -> bool {
        self.others();
        let mut s = self.state.borrow_mut();
        if s.mine().is_some() {
            s.wrong.push(format!("lock {lock} taken under another"));
        }
        if s.jammed.contains(&lock) || s.locks[lock].is_some() {
            return false;
        }
        s.order();
        s.locks[lock] = Some(Core::Apps);
        true
    }
    fn unlock(&mut self, lock: usize) {
        let mut s = self.state.borrow_mut();
        if s.locks[lock] != Some(Core::Apps) {
            s.wrong.push(format!("lock {lock} is not this side's"));
        }
        s.order();
        s.locks[lock] = None;
    }
    fn tell(&mut self, core: Core, handle: Handle, status: u32) {
        let mut s = self.state.borrow_mut();
        if let Some(l) = s.mine() {
            s.wrong.push(format!("a message under lock {l}"));
        }
        s.told.push((core, handle.number(), status));
    }
}

/// Another processor with the same table.
#[derive(Debug, Clone)]
pub struct Firmware {
    region: Region,
    /// Which.
    pub core: Core,
}

/// Words of an entry, by halves where there are two.
const REFERENCES: u32 = 1;
const PART: u32 = 1 << 16;

impl Firmware {
    /// It comes up.
    #[must_use]
    pub fn new(region: &Region, core: Core) -> Self {
        Self {
            region: region.clone(),
            core,
        }
    }
    /// Take a lock and keep it.
    pub fn hold(&self, lock: usize) {
        let l = &mut self.region.state.borrow_mut().locks[lock];
        assert_eq!(*l, None, "taken");
        *l = Some(self.core);
    }
    /// Change an entry under its lock.
    fn with<T>(&self, i: u16, f: impl FnOnce(&mut [u32; 12]) -> T) -> T {
        let lock = usize::from(i) & 0xff;
        self.hold(lock);
        let mut e = self.region.entry(i);
        let t = f(&mut e);
        if e[2] as u16 == 0 {
            e = [0; 12];
        }
        self.region.set_entry(i, &e);
        self.region.state.borrow_mut().locks[lock] = None;
        if e[1] == 0 {
            let at = usize::from(i) / 32 * 4;
            let word = self.region.remote(at);
            self.region.set_remote(at, word & !(1 << (i % 32)));
        }
        t
    }
    const fn bit(&self) -> u32 {
        1 << self.core as u32
    }
    /// A new fence.
    #[must_use]
    pub fn create(&self) -> u32 {
        let free = |i: &u16| self.region.remote(usize::from(*i) / 32 * 4) >> (i % 32) & 1 == 0;
        let i = (1..ENTRIES as u16).find(free).expect("room");
        let at = usize::from(i) / 32 * 4;
        let word = self.region.remote(at);
        self.region.set_remote(at, word | 1 << (i % 32));
        let handle = 1 << 20 | (self.core as u32) << 16 | u32::from(i);
        self.with(i, |e| {
            assert_eq!(e[1..7], [0; 6], "a free entry is clear");
            *e = [0; 12];
            (e[0], e[1], e[2], e[3]) = (1, handle, REFERENCES, self.bit());
        });
        handle
    }
    /// Take a reference to somebody's fence. Whether the others note that is
    /// theirs: `noted` says it.
    pub fn import(&self, handle: u32, noted: bool) {
        self.with(handle as u16, |e| {
            assert_eq!(e[1], handle);
            e[2] += REFERENCES;
            if noted {
                e[3] |= self.bit();
            }
        });
    }
    /// Give it back.
    pub fn release(&self, handle: u32) {
        self.with(handle as u16, |e| {
            assert_eq!(e[1], handle);
            e[2] -= REFERENCES;
            e[3] &= !self.bit();
        });
    }
    /// Ask to be told. `false` if there is nothing to wait for.
    #[must_use]
    pub fn wait(&self, handle: u32) -> bool {
        self.with(handle as u16, |e| {
            assert_eq!(e[1], handle);
            let pending = e[0] == 1 || e[2] >= PART;
            if pending {
                e[3] |= self.bit() << 16;
            }
            pending
        })
    }
    /// End a fence. Returns whether it was not ended before.
    pub fn signal(&self, handle: u32, status: u32) -> bool {
        self.update(handle as u16, status, false)
    }
    fn update(&self, i: u16, status: u32, part: bool) -> bool {
        let failed = |s: u32| (3..=64).contains(&s);
        let done = self.with(i, |e| {
            if part {
                e[2] -= PART;
                if e[0] == 1 || failed(status) {
                    e[0] = status;
                }
                if e[2] >= PART {
                    return None;
                }
            } else if e[0] != 1 || e[2] >= PART {
                return None;
            } else {
                e[0] = status;
            }
            let was = *e;
            e[3] &= 0xffff;
            if part {
                e[2] -= REFERENCES;
            }
            Some(was)
        });
        let Some(e) = done else { return false };
        for core in Core::ALL {
            if core != self.core && e[3] >> 16 >> core as u32 & 1 != 0 {
                let mut s = self.region.state.borrow_mut();
                s.told.push((core, e[1], e[0]));
            }
        }
        for join in [e[4], e[4] >> 16, e[5], e[5] >> 16] {
            if join as u16 != 0 {
                self.update(join as u16, status, true);
            }
        }
        true
    }
}
