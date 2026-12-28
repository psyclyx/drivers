//! IPCLite as the other processors see it.
//!
//! There are no registers. What matters is memory: which words the others
//! see, and when. [`Memory`] keeps this side's writes back until a fence and
//! shows the others an arbitrary part of them before, so a missing fence is
//! seen as a message that is not there yet or a table of contents with
//! holes. [`Peer`] is a firmware that finds its queues through the table of
//! contents alone, written from `ipclite.h` and not from the driver.
//!
//! The firmware's side of a crash is not in the sources: that it empties its
//! own halves of the queues and adds one to the status when it comes back is
//! what `ipclite_recover_v0()` leaves for it to do.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use hw::{Barrier, BusAddr, DmaBuffer, Fence};
use qcom_ipclite::{Bell, Shared, Signal, To};
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;

/// Where the memory is on the phone (`global_sync_region`).
pub const BASE: BusAddr = BusAddr(0xd7a0_0000);

#[derive(Debug)]
struct State {
    /// What the others see.
    seen: Vec<u8>,
    /// Written by this side and not yet ordered, oldest first.
    pending: Vec<(usize, u8)>,
    /// Decides which part of `pending` shows early.
    dice: u64,
    fences: usize,
}

impl State {
    fn roll(&mut self) -> u64 {
        self.dice ^= self.dice << 13;
        self.dice ^= self.dice >> 7;
        self.dice ^= self.dice << 17;
        self.dice
    }
    fn own(&self, at: usize) -> u8 {
        let late = self.pending.iter().rev().find(|(o, _)| *o == at);
        late.map_or(self.seen[at], |(_, v)| *v)
    }
    fn flush(&mut self) {
        for (at, v) in core::mem::take(&mut self.pending) {
            self.seen[at] = v;
        }
    }
    /// The word that is being looked at may arrive early, ahead of others.
    fn leak(&mut self, at: usize) {
        let mine = |o: usize| o / 4 == at / 4;
        if self.pending.iter().any(|p| mine(p.0)) && self.roll() & 1 == 0 {
            for i in 0..self.pending.len() {
                let (o, v) = self.pending[i];
                if mine(o) {
                    self.seen[o] = v;
                }
            }
            self.pending.retain(|p| !mine(p.0));
        }
    }
}

/// Memory that several processors share. Clones are the same memory.
#[derive(Debug, Clone)]
pub struct Memory(Rc<RefCell<State>>);

impl Memory {
    /// Full of rubbish, as after a warm reset.
    #[must_use]
    pub fn new(len: usize, seed: u64) -> Self {
        Self(Rc::new(RefCell::new(State {
            seen: vec![0xa5; len],
            pending: vec![],
            dice: seed | 1,
            fences: 0,
        })))
    }
    /// The word that the others see now, with this side's
    /// last write to it or without, as the dice say.
    #[must_use]
    pub fn remote(&self, at: usize) -> u32 {
        let mut s = self.0.borrow_mut();
        s.leak(at);
        u32::from_le_bytes(s.seen[at..at + 4].try_into().expect("four bytes"))
    }
    /// One of the others writes. Its own order is its own business.
    pub fn set_remote(&self, at: usize, value: u32) {
        let mut s = self.0.borrow_mut();
        s.seen[at..at + 4].copy_from_slice(&value.to_le_bytes());
    }
    /// One of the others takes the lock at `at`, if it is free.
    #[must_use]
    pub fn exchange_remote(&self, at: usize, current: u32, new: u32) -> bool {
        let free = self.remote(at) == current;
        if free {
            self.set_remote(at, new);
        }
        free
    }
    /// Fences issued so far.
    #[must_use]
    pub fn fences(&self) -> usize {
        self.0.borrow().fences
    }
}

impl Barrier for Memory {
    fn fence(&self, fence: Fence) {
        let mut s = self.0.borrow_mut();
        s.fences += 1;
        if fence != Fence::DmaRead {
            s.flush();
        }
    }
}

impl DmaBuffer for Memory {
    fn bus_addr(&self) -> BusAddr {
        BASE
    }
    fn len(&self) -> usize {
        self.0.borrow().seen.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        let s = self.0.borrow();
        for (i, d) in dst.iter_mut().enumerate() {
            *d = s.own(offset + i);
        }
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        let mut s = self.0.borrow_mut();
        for (i, v) in src.iter().enumerate() {
            // Before a big clear is worth a list, nobody listens.
            if src.len() > 4096 {
                s.seen[offset + i] = *v;
            } else {
                s.pending.push((offset + i, *v));
            }
        }
    }
    fn zero(&mut self, offset: usize, len: usize) {
        let mut s = self.0.borrow_mut();
        s.flush();
        s.seen[offset..offset + len].fill(0);
    }
}

impl Shared for Memory {
    fn compare_exchange(&self, at: usize, current: u32, new: u32) -> u32 {
        self.update(at, |v| if v == current { new } else { v })
    }
    fn fetch_add(&self, at: usize, value: u32) -> u32 {
        self.update(at, |v| v.wrapping_add(value))
    }
}

impl Memory {
    fn update(&self, at: usize, f: impl FnOnce(u32) -> u32) -> u32 {
        let mut s = self.0.borrow_mut();
        s.flush();
        let old = u32::from_le_bytes(s.seen[at..at + 4].try_into().expect("four bytes"));
        s.seen[at..at + 4].copy_from_slice(&f(old).to_le_bytes());
        old
    }
}

/// Who was interrupted, `None` for everybody, and by which signal.
pub type Ring = (Option<u32>, u32);

/// Signals that were raised.
#[derive(Debug, Clone, Default)]
pub struct Wires(Rc<RefCell<Vec<Ring>>>);

impl Bell for Wires {
    fn ring(&mut self, to: To, signal: Signal) {
        let to = match to {
            To::One(h) => Some(h as u32),
            To::All => None,
        };
        self.0.borrow_mut().push((to, signal as u32));
    }
}

impl Wires {
    /// All since the last call.
    #[must_use]
    pub fn take(&self) -> Vec<Ring> {
        self.0.take()
    }
}

/// What a processor makes of the table of contents.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Broken {
    /// `init_done` is not set.
    NotYet,
    /// The checksum is wrong.
    Checksum,
    /// It is not in a pair with this one.
    NoPair,
}

/// Another processor's firmware.
#[derive(Debug)]
pub struct Peer {
    memory: Memory,
    /// Its number.
    pub id: u32,
    /// Where its partition with the application processors is.
    base: usize,
    /// Messages it has taken.
    pub inbox: Vec<u64>,
    /// Everything it has laid out: offset, length.
    pub spans: BTreeMap<usize, usize>,
    locks: usize,
    sent: Cell<u32>,
}

impl Peer {
    /// Come up, now or again after a crash.
    pub fn boot(memory: &Memory, id: u32) -> Result<Self, Broken> {
        let r = |at| memory.remote(at);
        if r(4) != 1 {
            return Err(Broken::NotYet);
        }
        let sum = (1..12).fold(0, |x, i| x ^ r(i * 4));
        if r(0) != !sum {
            return Err(Broken::Checksum);
        }
        let [_, global, info, entries, _, atomic] =
            [0, 1, 2, 3, 4, 5].map(|i| r(48 + i * 4) as usize);
        let mut spans = BTreeMap::new();
        spans.insert(0, 0x1000);
        for e in [global, atomic] {
            assert_eq!(spans.insert(r(e) as usize, r(e + 4) as usize), None);
        }
        let size = r(info + 4) as usize;
        let mut base = None;
        for i in 0..r(info) as usize {
            let e = entries + i * size;
            assert_eq!(spans.insert(r(e) as usize, r(e + 4) as usize), None);
            if r(e + 12) == 0 && r(e + 16) == id {
                base = Some(r(e) as usize);
            }
        }
        let locks = r(atomic) as usize;
        let me = Self {
            memory: memory.clone(),
            id,
            base: base.ok_or(Broken::NoPair)?,
            inbox: vec![],
            spans,
            locks: locks + r(locks + 4) as usize,
            sent: Cell::new(0),
        };
        // Its own halves: where it reads the first queue and writes the
        // second.
        memory.set_remote(me.index(0), 0);
        memory.set_remote(me.index(3), 0);
        let status = me.base + 28;
        memory.set_remote(status, r(status) + 1);
        Ok(me)
    }
    fn index(&self, i: usize) -> usize {
        self.base + self.memory.remote(self.base + 4) as usize + i * 4
    }
    fn queue(&self, second: usize) -> (usize, u32) {
        let at = self.base + 12 + second * 8;
        (
            self.base + self.memory.remote(at) as usize,
            self.memory.remote(at + 4),
        )
    }
    /// Take up to `most` messages.
    pub fn take(&mut self, most: usize) -> usize {
        let (at, len) = self.queue(0);
        for n in 0..most {
            let (tail, head) = (
                self.memory.remote(self.index(0)),
                self.memory.remote(self.index(1)),
            );
            if tail == head {
                return n;
            }
            let word = |i: u32| u64::from(self.memory.remote(at + (tail + i) as usize));
            self.inbox.push(word(0) | word(4) << 32);
            self.memory.set_remote(self.index(0), (tail + 8) % len);
        }
        most
    }
    /// Send one, if there is room.
    pub fn send(&self, message: u64) -> bool {
        let (at, len) = self.queue(1);
        let (tail, head) = (
            self.memory.remote(self.index(2)),
            self.memory.remote(self.index(3)),
        );
        if (head + 8) % len == tail {
            return false;
        }
        self.memory.set_remote(at + head as usize, message as u32);
        self.memory
            .set_remote(at + head as usize + 4, (message >> 32) as u32);
        self.memory.set_remote(self.index(3), (head + 8) % len);
        self.sent.set(self.sent.get() + 1);
        true
    }
    /// Write nonsense where it says how far it is.
    pub fn go_mad(&self, index: u32) {
        self.memory.set_remote(self.index(0), index);
        self.memory.set_remote(self.index(3), index);
    }
    /// Take a lock.
    #[must_use]
    pub fn lock(&self, i: usize) -> bool {
        self.memory
            .exchange_remote(self.locks + i * 4, 0, self.id + 1)
    }
    /// Give it back.
    pub fn unlock(&self, i: usize) {
        assert!(
            self.memory
                .exchange_remote(self.locks + i * 4, self.id + 1, 0)
        );
    }
    /// Note the hardware lock as its own.
    pub fn own_hwlock(&self) {
        self.memory.set_remote(0x100, self.id);
    }
}
