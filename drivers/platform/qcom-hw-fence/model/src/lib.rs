//! The `SoCCP`, the interrupt controller and the clients' hardware.
//!
//! [`Memory`] keeps the kernel's writes back until a fence and shows the
//! `SoCCP` an arbitrary part of them before. The `SoCCP` works in small steps,
//! one whenever the kernel issues a fence or tries a lock, so that they meet
//! in the middle of everything. It finds the memory's parts by the vendor
//! driver's arithmetic, written down here a second time.
//!
//! Its firmware is not in the sources. What it does with a transmit queue is
//! what the vendor driver does itself when it signals a fence. How it cleans
//! up after its own crash is a guess that the driver does not rely on: see
//! [`Soccp::reboot`].
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod memory;

pub use memory::{BASE, Memory, Rule};

use hw::{Barrier, Clock, DmaBuffer, Fence, Instant};
use qcom_hw_fence::{Client, Config, Platform};
use sim::{Ctx, Device, Presence, Sim, SimMmio, Width, regfile::DwordRegs};
use std::cell::{Cell, RefCell, RefMut};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::rc::Rc;

/// The fence protocol's part of the interrupt controller.
const PROTOCOL: usize = 4 * 0xc_0000;
const APPS: u32 = 3;
const SOCCP: u32 = 24;
const THEIRS: u32 = 2;
const SIGNALLED: u32 = 1;
const CONTROLLER: u32 = 1 << 31;

/// One of the clients: number, interrupt route, and where its area is.
#[derive(Debug, Clone, Copy)]
struct Place {
    number: u32,
    id: u32,
    signal: u32,
    /// Offsets of the transmit and receive queue's headers and data.
    headers: [usize; 2],
    data: [usize; 2],
    bytes: usize,
    receives: bool,
}

/// What the `SoCCP` has to do.
#[derive(Debug, Clone, Copy)]
enum Task {
    /// Read the control queue.
    Control,
    /// Read a client's transmit queue.
    Client(u32),
    /// Mark a fence.
    Signal { index: usize, error: u32 },
    /// One of a join's children is done.
    Child { join: usize, error: u32 },
    /// Tell a client.
    Tell {
        client: u32,
        index: usize,
        error: u32,
    },
    /// Give the reference back.
    Drop(usize),
}

/// How a client was told.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Told {
    /// Its number.
    pub client: u32,
    /// The fence's handle.
    pub handle: u32,
    /// And error.
    pub error: u32,
}

/// The processor and what surrounds it.
#[derive(Debug)]
pub struct Soccp {
    mem: Memory,
    fences: usize,
    table: usize,
    places: Vec<Place>,
    tasks: VecDeque<Task>,
    holds: Option<usize>,
    /// It runs.
    pub up: bool,
    /// It has read the memory since it was started.
    pub ready: bool,
    /// The kernel keeps it awake.
    pub awake: bool,
    /// It answers no control messages.
    pub mute: bool,
    /// The code with which it refuses to change its power state.
    pub refuse: u32,
    /// It does nothing more once it has the next lock.
    pub die_with_lock: bool,
    presence: Presence,
    enabled: BTreeSet<(u32, u32)>,
    clears: BTreeSet<u32>,
    pending: VecDeque<u32>,
    /// Interrupts to clients: number in the interrupt controller, signal.
    pub rings: BTreeMap<(u32, u32), usize>,
    /// What must not happen, and did.
    pub wrong: Vec<String>,
    /// Steps it has made.
    pub steps: usize,
}

/// `BIT(31)` marks a fence of this table.
const fn index_of(handle: u32) -> usize {
    (handle & 0xffff) as usize
}

impl Soccp {
    fn new(mem: Memory, cfg: &Config) -> Self {
        let ids = [(4, 0), (21, 0), (3, 21), (9, 0), (20, 0), (12, 0)];
        let receivers: u8 = cfg.shares[..5].iter().map(|s| s.clients).sum();
        let table = 8640 + 64 * usize::from(receivers);
        let fences = cfg.fences as usize;
        let mut at = (table + 128 * fences).div_ceil(4096) * 4096;
        let mut places = vec![];
        for (share, (id, first)) in cfg.shares.iter().zip(ids) {
            let queues = if share.receives { 2 } else { 1 };
            let bytes = 64 * usize::from(share.entries);
            let start = 64 + 192 * queues;
            for i in 0..share.clients {
                places.push(Place {
                    number: places.len() as u32 + 1,
                    id,
                    signal: first + u32::from(i),
                    headers: [at + 64, at + 256],
                    data: [at + start, at + start + bytes],
                    bytes,
                    receives: share.receives,
                });
                at += (start + queues * bytes).div_ceil(4096) * 4096;
            }
        }
        Self {
            mem,
            fences,
            table,
            places,
            tasks: VecDeque::new(),
            holds: None,
            up: false,
            ready: false,
            awake: false,
            mute: false,
            refuse: 0,
            die_with_lock: false,
            presence: Presence::new(0x40_0000),
            enabled: BTreeSet::new(),
            clears: BTreeSet::new(),
            pending: VecDeque::new(),
            rings: BTreeMap::new(),
            wrong: vec![],
            steps: 0,
        }
    }

    fn check(&mut self, ok: bool, what: &str) {
        // One is enough, and there can be many.
        if !ok && self.wrong.len() < 8 {
            self.wrong.push(what.to_owned());
        }
    }

    // ---- queues ----------------------------------------------------------

    /// Read one message from the queue with this header.
    fn pop(&mut self, header: usize, data: usize, bytes: usize) -> Option<[u32; 16]> {
        let r = |at| self.mem.remote(at);
        let (read, write) = (r(header + 64), r(header + 128));
        if read == write {
            return None;
        }
        // The header describes the queue.
        let own = [data as u32, bytes as u32, 64];
        let start = r(header + 4).wrapping_sub(BASE.0 as u32);
        let said = [start, r(header + 12), r(header + 16)];
        let m = core::array::from_fn(|i| r(data + (read as usize + i) * 4));
        let next = if (read as usize + 16) * 4 >= bytes {
            0
        } else {
            read + 16
        };
        self.mem.set_remote(header + 64, next);
        self.check(own == said, "a queue header is wrong");
        self.check(m[0] == 64 && m[1] >> 16 == 0x100, "a message is torn");
        Some(m)
    }

    fn push(&self, header: usize, data: usize, bytes: usize, m: &[u32; 16]) -> bool {
        let r = |at| self.mem.remote(at);
        let (read, write) = (r(header + 64), r(header + 128));
        let size = (bytes / 4) as u32;
        let next = (write + 16) % size;
        if next == read {
            return false;
        }
        for (i, w) in m.iter().enumerate() {
            self.mem.set_remote(data + (write as usize + i) * 4, *w);
        }
        self.mem.set_remote(header + 128, next);
        true
    }

    // ---- the fence table -------------------------------------------------

    const fn entry(&self, index: usize) -> usize {
        self.table + index * 128
    }

    /// The clients' receive queues: lock, header, data.
    fn receive(&self) -> impl Iterator<Item = (usize, usize, core::ops::Range<usize>)> + '_ {
        let all = self.places.iter().filter(|p| p.receives);
        all.map(|p| {
            let lock = 8640 + (p.number as usize - 1) * 64;
            (lock, p.headers[1], p.data[1]..p.data[1] + p.bytes)
        })
    }

    /// Whose lock a write needs, and what it may not overtake.
    fn rules(&self) -> Vec<(core::ops::Range<usize>, Rule)> {
        let mut all = vec![];
        for i in 0..self.fences {
            let e = self.entry(i);
            all.push((e..e + 40, Rule::Lock(e + 40)));
            all.push((e + 48..e + 128, Rule::Lock(e + 40)));
        }
        for (lock, header, data) in self.receive() {
            all.push((header..header + 192, Rule::Lock(lock)));
            all.push((data.clone(), Rule::Lock(lock)));
            all.push((data, Rule::After(header + 64..header + 68)));
        }
        for p in &self.places {
            let data = p.data[0]..p.data[0] + p.bytes;
            all.push((data, Rule::After(p.headers[0] + 64..p.headers[0] + 68)));
        }
        all.push((448..448 + 4096, Rule::After(128..132)));
        let answers = 448 + 4096..448 + 2 * 4096;
        all.push((320..324, Rule::After(answers)));
        all
    }

    /// Somebody looks at everything while the kernel is in the middle of it.
    fn peek(&mut self) {
        if !self.up {
            return;
        }
        for i in 0..self.fences {
            let e = self.entry(i);
            if self.mem.unordered(e..e + 128).is_none() {
                continue;
            }
            let made = self.mem.unordered(e..e + 4).is_some() && self.mem.remote(e) == 1;
            if made && self.mem.unordered(e..e + 4).is_none() {
                let rest = self.mem.unordered(e + 4..e + 40);
                self.check(rest.is_none(), "an entry is valid before it is complete");
            }
            let free = self.mem.remote(e + 40) == 0;
            let rest = self.mem.unordered(e..e + 128);
            self.check(
                !free || rest.is_none_or(|at| at / 8 == (e + 40) / 8),
                "a lock is free too early",
            );
        }
        let mut queues: Vec<_> = self.receive().map(|(_, h, d)| (h, d)).collect();
        queues.extend(
            self.places
                .iter()
                .map(|p| (p.headers[0], p.data[0]..p.data[0] + p.bytes)),
        );
        queues.push((64, 448..448 + 4096));
        for (header, data) in queues {
            // The index may come early. Then the message must be there.
            let before = self.mem.unordered(header + 128..header + 132);
            let _ = self.mem.remote(header + 128);
            let shown =
                before.is_some() && self.mem.unordered(header + 128..header + 132).is_none();
            let rest = self.mem.unordered(data);
            self.check(!shown || rest.is_none(), "an index overtakes its message");
        }
        for broken in self.mem.broken() {
            self.check(false, &broken);
        }
    }

    /// Interrupts overtake what is not ordered.
    fn rung_early(&mut self) {
        let locks: Vec<_> = (0..self.fences).map(|i| self.entry(i) + 40).collect();
        let mut from = 0;
        let mut early = None;
        // Free locks may come later.
        for lock in (8640..self.table).step_by(64).chain(locks) {
            early = early.or(self.mem.unordered(from..lock));
            from = lock + 4;
        }
        let early = early.or(self.mem.unordered(from..usize::MAX));
        self.check(early.is_none(), "an interrupt overtakes a write");
    }

    /// Entries in use.
    #[must_use]
    pub fn used(&self) -> usize {
        let on = |i: &usize| self.mem.read_u32_le(self.entry(*i)) != 0;
        (0..self.fences).filter(on).count()
    }

    /// Take the lock for the next step, or see that it is there.
    fn has(&mut self, at: usize) -> bool {
        if self.holds == Some(at) {
            return true;
        }
        if self.mem.remote(at) == 0 {
            self.mem.set_remote(at, THEIRS);
            self.holds = Some(at);
            if self.die_with_lock {
                self.up = false;
            }
        }
        false
    }

    fn let_go(&mut self) {
        if let Some(at) = self.holds.take() {
            let mine = self.mem.remote(at) == THEIRS;
            self.mem.set_remote(at, 0);
            self.check(mine, "somebody took the lock away");
        }
    }

    /// One step. The kernel calls this by issuing fences.
    pub fn step(&mut self) {
        if !self.up {
            return;
        }
        let Some(task) = self.tasks.pop_front() else {
            return;
        };
        self.steps += 1;
        if !self.work(task) {
            self.tasks.push_front(task);
        }
    }

    /// False if a lock is missing.
    fn work(&mut self, task: Task) -> bool {
        match task {
            Task::Control => self.control(),
            Task::Client(number) => {
                let p = self.places[number as usize - 1];
                if let Some(m) = self.pop(p.headers[0], p.data[0], p.bytes) {
                    self.tasks.push_front(task);
                    let index = index_of(m[6]);
                    let e = self.entry(index);
                    let same = (2..6).all(|i| self.mem.remote(e + i * 4) == m[i]);
                    let fresh = same && self.mem.remote(e) == 1 && m[1] as u16 == 1;
                    self.check(fresh, "a client signals a fence that is none");
                    let error = m[12];
                    self.tasks.push_front(Task::Signal { index, error });
                }
            }
            Task::Signal { index, error } => {
                let e = self.entry(index);
                if !self.has(e + 40) {
                    return false;
                }
                let r = |at| self.mem.remote(e + at);
                let first = r(48) & SIGNALLED == 0;
                let mut then = vec![];
                if first {
                    for i in 0..r(80).min(3) as usize {
                        let join = r(56 + i * 8) as usize;
                        then.push(Task::Child { join, error });
                    }
                    then.extend(self.tell_all(index, error));
                    self.mem.set_remote(e + 4, error);
                    self.mem.set_remote(e + 80, 0);
                    self.mem.set_remote(e + 48, r(48) | SIGNALLED);
                }
                then.push(Task::Drop(index));
                self.let_go();
                self.first(then);
            }
            Task::Child { join, error } => {
                let e = self.entry(join);
                if !self.has(e + 40) {
                    return false;
                }
                let r = |at| self.mem.remote(e + at);
                let (error, left) = (r(4) | error, r(84));
                let live = r(0) == 1 && r(32) == u32::MAX && left > 0;
                self.mem.set_remote(e + 4, error);
                self.mem.set_remote(e + 84, left.wrapping_sub(1));
                let mut then = vec![];
                if left == 1 {
                    then = self.tell_all(join, error);
                    then.push(Task::Drop(join));
                }
                self.check(live, "a child of a join that is none");
                self.let_go();
                self.first(then);
            }
            Task::Tell {
                client,
                index,
                error,
            } => {
                let p = self.places[client as usize - 1];
                // The display reads the table, and the front end has no
                // queue.
                if p.receives && p.id != 21 {
                    if !self.has(8640 + (client as usize - 1) * 64) {
                        return false;
                    }
                    let mut m = [0; 16];
                    m[0] = 64;
                    m[1] = 0x100 << 16 | 1;
                    m[6] = 1 << 31 | index as u32;
                    m[12] = error;
                    let e = self.entry(index);
                    for (i, w) in m.iter_mut().enumerate().take(6).skip(2) {
                        *w = self.mem.remote(e + i * 4);
                    }
                    self.push(p.headers[1], p.data[1], p.bytes, &m);
                    self.let_go();
                }
                self.interrupt(SOCCP, p.id, p.signal);
            }
            Task::Drop(index) => {
                let e = self.entry(index);
                if !self.has(e + 40) {
                    return false;
                }
                let have = self.mem.remote(e + 112);
                let left = have & !CONTROLLER;
                self.check(have != left, "the reference was given back before");
                self.mem.set_remote(e + 112, left);
                if left == 0 {
                    self.mem.set_remote(e, 0);
                }
                self.let_go();
            }
        }
        true
    }

    fn first(&mut self, tasks: Vec<Task>) {
        for t in tasks.into_iter().rev() {
            self.tasks.push_front(t);
        }
    }

    fn tell_all(&self, index: usize, error: u32) -> Vec<Task> {
        let e = self.entry(index);
        let who = self.mem.remote(e + 24);
        let waits = |p: &&Place| who & 1 << p.number != 0;
        let tell = |p: &Place| Task::Tell {
            client: p.number,
            index,
            error,
        };
        self.places.iter().filter(waits).map(tell).collect()
    }

    fn control(&mut self) {
        while let Some(m) = self.pop(64, 448, 4096) {
            if self.mute {
                self.ready |= matches!(m[1] as u16, 3 | 4);
                continue;
            }
            let mut answer = m;
            match m[1] as u16 {
                kind @ (3 | 4) => {
                    self.check(!self.ready, "told twice of the memory");
                    self.ready = true;
                    if kind == 4 {
                        self.leftovers();
                    }
                }
                0x21 => {
                    self.check(self.ready, "a vote before the start");
                    answer[2] = self.refuse;
                    if self.refuse == 0 {
                        self.awake = m[5] != 0;
                    }
                }
                _ => self.check(false, "an unknown message"),
            }
            self.say(&answer);
        }
    }

    /// Put a message in the kernel's control queue and interrupt it.
    pub fn say(&mut self, m: &[u32; 16]) {
        let sent = self.push(256, 448 + 4096, 4096, m);
        self.check(sent, "the kernel does not read");
        self.interrupt(SOCCP, APPS, 0);
    }

    /// Tell the kernel that a fence failed for a client.
    pub fn complain(&mut self, client: u32, handle: u32, error: u32) {
        let mut m = [0; 16];
        (m[0], m[1], m[6]) = (64, 0x100 << 16 | 2, handle);
        (m[10], m[12]) = (client, error);
        let e = self.entry(index_of(handle));
        for (i, w) in m.iter_mut().enumerate().take(6).skip(2) {
            *w = self.mem.remote(e + i * 4);
        }
        self.say(&m);
    }

    /// After a crash the kernel has signalled all there was.
    fn leftovers(&self) {
        for i in 0..self.fences {
            let e = self.entry(i);
            let have = self.mem.remote(e + 112);
            if self.mem.remote(e) == 1 && have & CONTROLLER != 0 {
                self.mem.set_remote(e + 112, have & !CONTROLLER);
                if have == CONTROLLER {
                    self.mem.set_remote(e, 0);
                }
            }
        }
    }

    // ---- crashes ---------------------------------------------------------

    /// Stop in the middle of whatever it does.
    pub fn crash(&mut self) {
        self.up = false;
    }

    /// Come up, now or again. It gives its references to old fences back
    /// when the kernel says that this is after a crash. The vendor driver
    /// leaves them to it, but does not say when it takes care of them.
    pub fn reboot(&mut self) {
        self.tasks.clear();
        self.holds = None;
        self.die_with_lock = false;
        self.pending.clear();
        (self.up, self.ready, self.awake) = (true, false, false);
        self.mem.rules(self.rules());
    }

    // ---- interrupts ------------------------------------------------------

    fn interrupt(&mut self, from: u32, to: u32, signal: u32) {
        let id = from << 16 | signal;
        let on = self.enabled.contains(&(to, id));
        if to == APPS && signal == 0 {
            self.check(on, "the kernel does not listen");
            if !self.pending.contains(&id) {
                self.pending.push_back(id);
            }
        } else if to == SOCCP {
            if from == APPS && signal == 0 {
                self.tasks.push_back(Task::Control);
            } else if let Some(p) = self.place(from, signal) {
                self.rung(p.number);
            }
        } else {
            // The display's side is the kernel's to set up. Others do that
            // themselves.
            self.check(to != 21 || on, "the display does not listen");
            *self.rings.entry((to, signal)).or_default() += 1;
        }
    }

    fn place(&self, id: u32, signal: u32) -> Option<Place> {
        let is = |p: &&Place| (p.id, p.signal) == (id, signal);
        self.places.iter().find(is).copied()
    }

    // ---- the clients' hardware -------------------------------------------

    /// The client's hardware interrupts the `SoCCP`.
    pub fn rung(&mut self, client: u32) {
        self.rung_early();
        let awake = self.awake && self.up;
        self.check(awake || !self.up, "a client signals while nobody votes");
        self.tasks.push_back(Task::Client(client));
    }

    /// The client's hardware is done with a job.
    pub fn done(&mut self, client: u32, handle: u32, error: u32) {
        let p = self.places[client as usize - 1];
        let e = self.entry(index_of(handle));
        let mut m = [0; 16];
        (m[0], m[1], m[6], m[12]) = (64, 0x100 << 16 | 1, handle, error);
        for (i, w) in m.iter_mut().enumerate().take(6).skip(2) {
            // It was given these by its driver.
            *w = self.mem.read_u32_le(e + i * 4);
        }
        let sent = self.push(p.headers[0], p.data[0], p.bytes, &m);
        self.check(sent, "the transmit queue is full");
        self.rung(client);
    }

    /// The client's hardware reads its receive queue.
    pub fn read(&mut self, client: u32) -> Vec<Told> {
        let p = self.places[client as usize - 1];
        let mut all = vec![];
        while p.receives
            && let Some(m) = self.pop(p.headers[1], p.data[1], p.bytes)
        {
            all.push(Told {
                client,
                handle: m[6],
                error: m[12],
            });
        }
        all
    }

    /// Break an index of a client's transmit queue.
    pub fn go_mad(&self, client: u32) {
        let p = self.places[client as usize - 1];
        self.mem.set_remote(p.headers[0] + 64, 7);
    }

    /// Nothing is left to do.
    #[must_use]
    pub fn idle(&self) -> bool {
        !self.up || self.tasks.is_empty()
    }
}

impl DwordRegs for Soccp {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        // Only the kernel's own frame is ever read.
        let ours = offset == PROTOCOL + APPS as usize * 0x1000 + 0x10;
        self.check(ours, "read from a strange register");
        let id = self.pending.front().copied();
        // What was written before the interrupt is there after it.
        self.mem.order_reads();
        if self.clears.contains(&APPS) {
            self.pending.pop_front();
        }
        id.unwrap_or(u32::MAX)
    }
    fn write_dword(&mut self, _: &mut Ctx, offset: usize, value: u32) {
        let Some(at) = offset.checked_sub(PROTOCOL) else {
            return self.check(false, "wrote to another protocol");
        };
        let client = (at / 0x1000) as u32;
        match at % 0x1000 {
            0x08 => {
                self.clears.insert(client);
            }
            0x0c => {
                self.rung_early();
                self.interrupt(client, value >> 16, value & 0xffff);
            }
            0x14 => {
                self.enabled.insert((client, value));
            }
            _ => self.check(false, "wrote to a strange register"),
        }
    }
}

/// The same, on the bus.
#[derive(Debug, Clone)]
pub struct Bus(Rc<RefCell<Soccp>>);

impl Device for Bus {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        let mut s = self.0.borrow_mut();
        match s.presence.guard(offset, width) {
            Some(gone) => gone,
            None => s.read_dwords(cx, offset, width),
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        let mut s = self.0.borrow_mut();
        if s.presence.accepts(offset, width) {
            s.write_dwords(cx, offset, width, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.0.borrow().pending.is_empty()
    }
}

/// The processor the driver runs on.
pub struct Host {
    /// Virtual time and the registers.
    pub sim: Sim<Bus>,
    /// The shared memory.
    pub mem: Memory,
    soccp: Rc<RefCell<Soccp>>,
    /// The `SoCCP` works while the kernel does. Without, only when told to.
    pub busy: Cell<bool>,
}

impl Host {
    /// Everything off.
    #[must_use]
    pub fn new(cfg: &Config, seed: u64) -> Self {
        let mem = Memory::new(cfg.bytes(), seed);
        let soccp = Rc::new(RefCell::new(Soccp::new(mem.clone(), cfg)));
        Self {
            sim: Sim::new(Bus(soccp.clone()), BASE),
            mem,
            soccp,
            busy: Cell::new(true),
        }
    }
    /// The registers.
    #[must_use]
    pub fn frames(&self) -> SimMmio<Bus> {
        self.sim.mmio()
    }
    /// Look at the `SoCCP`, or do something to it.
    #[must_use]
    pub fn soccp(&self) -> RefMut<'_, Soccp> {
        self.soccp.borrow_mut()
    }
    /// The memory as the driver sees it. Trying a lock gives the `SoCCP` time.
    #[must_use]
    pub fn memory(&self) -> Tried {
        Tried(self.mem.clone(), self.soccp.clone())
    }
    /// Let the `SoCCP` finish.
    pub fn settle(&self) {
        self.mem.order();
        for _ in 0..100_000 {
            if self.soccp().idle() {
                // Time has passed.
                self.mem.order_reads();
                return;
            }
            self.soccp().step();
        }
        panic!("the SoCCP never finishes");
    }
    /// The number the driver should use for a client.
    #[must_use]
    pub const fn number(client: Client) -> u32 {
        match client {
            Client::Gpu => 1,
            Client::Display(i) => 2 + i as u32,
            Client::Validation(i) => 8 + i as u32,
            Client::Ipe => 15,
            Client::Vpu => 16,
            Client::Ife => 17,
        }
    }
}

impl Barrier for Host {
    fn fence(&self, fence: Fence) {
        if self.busy.get() {
            // It looks before the order is there, and may look after.
            self.soccp().step();
        }
        self.soccp().peek();
        if fence == Fence::DmaRead {
            self.mem.order_reads();
        } else if fence == Fence::DmaWrite {
            self.mem.order_writes();
        } else {
            self.mem.order();
        }
        if self.busy.get() {
            self.soccp().step();
        }
    }
}

impl Clock for Host {
    fn now(&self) -> Instant {
        self.sim.now()
    }
}

/// The shared memory, whose locks somebody else also takes.
#[derive(Debug, Clone)]
pub struct Tried(Memory, Rc<RefCell<Soccp>>);

impl DmaBuffer for Tried {
    fn bus_addr(&self) -> hw::BusAddr {
        self.0.bus_addr()
    }
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_bytes(offset, dst);
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.0.write_bytes(offset, src);
    }
    fn zero(&mut self, offset: usize, len: usize) {
        self.0.zero(offset, len);
    }
}

impl qcom_hw_fence::Shared for Tried {
    fn compare_exchange(&self, at: usize, current: u32, new: u32) -> u32 {
        let old = self.0.compare_exchange(at, current, new);
        if old != current {
            self.1.borrow_mut().step();
        }
        old
    }
}

/// A clock that ticks once per look, and a count of the events sent.
#[derive(Debug, Clone, Default)]
pub struct Ticks {
    now: Rc<Cell<u64>>,
    /// Locks given back.
    pub events: Rc<Cell<usize>>,
}

impl Platform for Ticks {
    fn time(&self) -> u64 {
        self.now.set(self.now.get() + 1);
        self.now.get()
    }
    fn unlocked(&self) {
        self.events.set(self.events.get() + 1);
    }
}
