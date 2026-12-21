//! Message assembly and channel routing.
//!
//! Call [`Controller::pump`] from the IRQ worker. Endpoint reads
//! consume only fully assembled messages. A stalled channel can fill
//! the caller's slots, so size this pool for the active channel mix.
use crate::{Controller, Error, Fault, Invalid, Lane, Result};
use cpif::{Assembler, Header, Mode, Protocol};
use hw::{Barrier, DmaBuffer};
use ipc::{Datagram, Packet};

/// One caller-supplied message buffer.
pub struct Slot<'a> {
    join: Assembler<'a>,
    complete: Option<(u8, u64)>,
}
impl<'a> Slot<'a> {
    /// Store at most one complete or partial message.
    pub const fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            join: Assembler::new(bytes),
            complete: None,
        }
    }
    fn reset(&mut self) {
        self.join.reset();
        self.complete = None;
    }
    fn free(&self) -> bool {
        self.complete.is_none() && self.join.pending().is_none()
    }
}
/// Bounded reassembly pool and a scratch buffer for one fragment body.
#[must_use]
pub struct Inbox<'s, 'a> {
    slots: &'s mut [Slot<'a>],
    scratch: &'s mut [u8],
    generation: Option<(u64, Mode)>,
    serial: u64,
    lane: usize,
}
impl<'s, 'a> Inbox<'s, 'a> {
    /// Register the message and fragment storage.
    pub fn new(slots: &'s mut [Slot<'a>], scratch: &'s mut [u8]) -> Result<Self> {
        if slots.is_empty() || scratch.is_empty() || slots.iter().any(|s| s.join.capacity() == 0) {
            return Err(Invalid::Layout.into());
        }
        let mut inbox = Self {
            slots,
            scratch,
            generation: None,
            serial: 0,
            lane: 0,
        };
        inbox.reset();
        Ok(inbox)
    }
    /// Drop complete and partial messages before changing link modes or epochs.
    pub fn reset(&mut self) {
        for s in &mut *self.slots {
            s.reset();
        }
        self.generation = None;
        self.serial = 0;
        self.lane = 0;
    }
    /// Number of deliverable messages.
    pub fn queued(&self) -> usize {
        self.slots.iter().filter(|s| s.complete.is_some()).count()
    }
    /// In-progress fragment groups in slot order.
    pub fn partial(&self) -> impl Iterator<Item = (Protocol, u8, u8)> + '_ {
        self.slots.iter().filter_map(|s| s.join.pending())
    }
    /// Discard an incomplete group after an error on its lane.
    pub fn discard(&mut self, ch: u8, id: u8) -> bool {
        if let Some(slot) = self
            .slots
            .iter_mut()
            .find(|s| s.join.pending().is_some_and(|(_, c, i)| c == ch && i == id))
        {
            slot.reset();
            return true;
        }
        false
    }
    fn bind(&mut self, epoch: u64, mode: Mode) -> Result<()> {
        let old = self.generation.get_or_insert((epoch, mode));
        if *old != (epoch, mode) {
            return Err(Invalid::Stale.into());
        }
        Ok(())
    }
    fn select(&self, h: Header) -> Result<Option<usize>> {
        let bytes = h.payload_len();
        if bytes > self.scratch.len() {
            return Err(Invalid::Buffer(bytes).into());
        }
        if let Some(id) = h.control().id() {
            let key = (h.layout().protocol, h.channel(), id);
            if let Some(i) = self
                .slots
                .iter()
                .position(|s| s.join.pending() == Some(key))
            {
                let s = &self.slots[i].join;
                let need = s.received().saturating_add(bytes);
                if need > s.capacity() {
                    return Err(Invalid::Buffer(need).into());
                }
                return Ok(Some(i));
            }
        }
        let mut available = false;
        for (i, s) in self.slots.iter().enumerate() {
            if s.join.capacity() >= bytes {
                available = true;
                if s.free() {
                    return Ok(Some(i));
                }
            }
        }
        if available {
            Ok(None)
        } else {
            Err(Invalid::Buffer(bytes).into())
        }
    }
    fn push(&mut self, i: usize, h: Header) -> Result<()> {
        let frame = h
            .frame(&self.scratch[..h.payload_len()])
            .map_err(Fault::Wire)?;
        let slot = &mut self.slots[i];
        if slot.join.push(frame).map_err(Fault::Wire)?.is_some() {
            self.serial = self.serial.wrapping_add(1);
            slot.complete = Some((h.channel(), self.serial));
        }
        Ok(())
    }
    fn oldest(&self, filter: Option<u8>) -> Option<(usize, u8)> {
        self.slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let (ch, order) = s.complete?;
                filter
                    .is_none_or(|c| c == ch)
                    .then_some((self.serial.wrapping_sub(order), i, ch))
            })
            .max_by_key(|&(age, _, _)| age)
            .map(|(_, i, ch)| (i, ch))
    }
    /// Inspect the oldest completed payload, optionally by channel.
    pub fn peek(&self, filter: Option<u8>) -> Option<(u8, &[u8])> {
        let (i, ch) = self.oldest(filter)?;
        Some((ch, self.slots[i].join.completed()?))
    }
    /// Consume the oldest completion. Short output leaves it queued.
    pub fn receive(&mut self, filter: Option<u8>, dst: &mut [u8]) -> Result<Option<(u8, usize)>> {
        let Some((i, ch)) = self.oldest(filter) else {
            return Ok(None);
        };
        let slot = &mut self.slots[i];
        let data = slot.join.completed().ok_or(Invalid::State)?;
        let n = data.len();
        dst.get_mut(..n)
            .ok_or(Invalid::Buffer(n))?
            .copy_from_slice(data);
        slot.reset();
        Ok(Some((ch, n)))
    }
}

impl<D: DmaBuffer> Controller<D> {
    /// Accept one fragment if both queue data and a reassembly slot
    /// are available. Errors leave the original frame in the queue.
    pub fn pump_one(
        &mut self,
        b: &(impl Barrier + ?Sized),
        inbox: &mut Inbox<'_, '_>,
        lane: Lane,
    ) -> Result<bool> {
        self.can_receive()?;
        inbox.bind(self.epoch, self.mode)?;
        let Some(h) = self.peek(b, lane)? else {
            return Ok(false);
        };
        let Some(i) = inbox.select(h)? else {
            return Ok(false);
        };
        self.copy_body(b, lane, h, inbox.scratch)?;
        inbox.push(i, h)?;
        self.release(b, lane, h.wire_len() as u32)?;
        Ok(true)
    }
    /// Round-robin over active lanes. Count fragments, including partial
    /// messages. Stop after a full pass without progress.
    pub fn pump(
        &mut self,
        b: &(impl Barrier + ?Sized),
        inbox: &mut Inbox<'_, '_>,
        budget: usize,
    ) -> Result<usize> {
        self.can_receive()?;
        let count = if self.cfg.map.priority.is_some() {
            3
        } else {
            2
        };
        let mut idle = 0;
        let mut done = 0;
        while done < budget && idle < count {
            let lane = Lane::ALL[inbox.lane % count];
            inbox.lane = (inbox.lane + 1) % count;
            if self.pump_one(b, inbox, lane)? {
                done += 1;
                idle = 0;
            } else {
                idle += 1;
            }
        }
        Ok(done)
    }
    /// Borrow the channel-addressed endpoint. Receive work is done by
    /// [`Self::pump`], on a caller-selected budget.
    pub fn port<'p, 's, 'a, B: Barrier + ?Sized>(
        &'p mut self,
        b: &'p B,
        inbox: &'p mut Inbox<'s, 'a>,
    ) -> Result<Port<'p, 's, 'a, D, B>> {
        self.can_receive()?;
        inbox.bind(self.epoch, self.mode)?;
        Ok(Port {
            controller: self,
            b,
            inbox,
        })
    }
    /// Borrow a single service channel. Unrelated messages remain queued.
    pub fn channel<'p, 's, 'a, B: Barrier + ?Sized>(
        &'p mut self,
        b: &'p B,
        inbox: &'p mut Inbox<'s, 'a>,
        ch: u8,
    ) -> Result<Channel<'p, 's, 'a, D, B>> {
        self.class(ch).ok_or(Invalid::Channel(ch))?;
        Ok(Channel {
            port: self.port(b, inbox)?,
            ch,
        })
    }
}

/// Channel-addressed message endpoint.
pub struct Port<'p, 's, 'a, D, B: ?Sized> {
    controller: &'p mut Controller<D>,
    b: &'p B,
    inbox: &'p mut Inbox<'s, 'a>,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Datagram for Port<'_, '_, '_, D, B> {
    type Address = u8;
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.controller.epoch())
    }
    fn try_send_to(&mut self, ch: u8, bytes: &[u8]) -> Result<bool> {
        self.controller.send(self.b, ch, bytes)
    }
    fn try_recv_from(&mut self, dst: &mut [u8]) -> Result<Option<(u8, usize)>> {
        self.inbox.receive(None, dst)
    }
}
/// Message endpoint bound to one logical channel.
pub struct Channel<'p, 's, 'a, D, B: ?Sized> {
    port: Port<'p, 's, 'a, D, B>,
    ch: u8,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Packet for Channel<'_, '_, '_, D, B> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.port.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.port.try_send_to(self.ch, bytes)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>> {
        Ok(self
            .port
            .inbox
            .receive(Some(self.ch), bytes)?
            .map(|(_, n)| n))
    }
}
