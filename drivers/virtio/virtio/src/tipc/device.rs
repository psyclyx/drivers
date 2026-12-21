//! TIPC channel routing and ownership of queued messages and object IDs.
use super::{
    bus,
    ctrl::{Controller, LIMIT, STATE},
    queue::{BAD, Buffers, Queue},
    session::Session,
    table::Info,
    wire::{self, Control, Header, Object, Response},
};
use crate::error::{Error, Fault, Invalid, Result};
use hw::{Barrier, Diag, DmaBuffer};
use trusty::{Id, Request, Trusty};
pub(super) const CHANNEL: Error = Error::Invalid(Invalid::TrustyChannel);
pub(super) const OFFLINE: Error = Error::Device(Fault::TrustyOffline);
const OBJECT: Error = Error::Invalid(Invalid::TrustyObject);
/// Opaque channel token. The local address also distinguishes a reused slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    index: usize,
    local: u32,
}
impl Channel {
    /// Local routing address.
    pub const fn address(self) -> u32 {
        self.local
    }
}
/// Peer state for a caller-owned channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Reserved, no connection requested.
    Available,
    /// A single connect request is on the wire.
    Connecting,
    /// Connected, with the remote limits in the response.
    Connected(Response),
    /// Secure service rejected the request.
    Rejected(u32),
    /// Peer closed this channel or went offline.
    Disconnected,
}
#[derive(Clone, Copy)]
struct Endpoint {
    local: u32,
    status: Status,
    head: Option<u16>,
    tail: Option<u16>,
}
#[derive(Clone, Copy)]
struct Received {
    header: Header,
    next: Option<u16>,
}
#[derive(Clone, Copy)]
struct Loan {
    id: u64,
    released: bool,
}
/// Size of a received IPC frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    /// Bytes excluding header and objects.
    pub bytes: usize,
    /// Object trailer count.
    pub objects: usize,
    /// Protocol flags.
    pub flags: u16,
}

/// One device instance. `R` and `T` are ring capacities, `C` is the
/// number of local channels and `L` bounds outstanding object transfers.
/// Use `L = 0` for a data-only service.
pub struct Device<D, const R: usize, const T: usize, const C: usize, const L: usize> {
    info: Info,
    owner: Option<Id>,
    released: bool,
    rx: Queue<D, R>,
    tx: Queue<D, T>,
    in_flight: Option<u32>,
    pub(super) online: bool,
    next: u32,
    channels: [Option<Endpoint>; C],
    inbox: [Option<Received>; R],
    loans: [Option<Loan>; L],
}
impl<D: DmaBuffer, const R: usize, const T: usize, const C: usize, const L: usize>
    Device<D, R, T, C, L>
{
    /// Validate geometry and initialize private ring memory.
    pub fn new(info: Info, rx: Buffers<D, R>, tx: Buffers<D, T>) -> Result<Self> {
        let bytes = info.message_bytes();
        let align = info.config.alignment;
        Ok(Self {
            rx: Queue::new(rx, info.rx, 0, info.features, bytes, align)?,
            tx: Queue::new(tx, info.tx, 1, info.features, bytes, align)?,
            info,
            owner: None,
            released: false,
            in_flight: None,
            online: false,
            next: wire::MIN_LOCAL,
            channels: [None; C],
            inbox: [None; R],
            loans: [None; L],
        })
    }
    /// Recover both rings and all message allocations after releasing the
    /// device. Construct a fresh device over them to negotiate a new table.
    pub fn into_buffers(self) -> (Buffers<D, R>, Buffers<D, T>) {
        (self.rx.into_buffers(), self.tx.into_buffers())
    }
    /// Grant pages, post all RX slots, then publish the queue configuration.
    /// In case of partial failure, retry or stop the table and release this
    /// device. linux: _find_vq and tipc_virtio_probe.
    pub fn bind<const N: usize>(
        &mut self,
        c: &mut Controller<D, N>,
        t: &mut impl Trusty,
        h: &(impl Barrier + ?Sized),
    ) -> Result<()> {
        if self.released {
            return Err(STATE);
        }
        self.owner = Some(c.reserve(self.info, self.owner)?);
        let rx = self.rx.bind(t, h)?;
        let tx = self.tx.bind(t, h)?;
        self.rx.post(h)?;
        c.publish(self.info, rx, tx)
    }
    /// Reclaim each mapped object after quiescence. Outstanding attachments
    /// remain the caller's grants and can now be taken for reclaim.
    pub fn release<const N: usize>(
        &mut self,
        c: &mut Controller<D, N>,
        t: &mut impl Trusty,
        h: &(impl Barrier + ?Sized),
    ) -> Result<()> {
        let index = c.removable(self.owner, self.info)?;
        self.tx.release(t, h)?;
        self.rx.release(t, h)?;
        self.released = true;
        self.owner = None;
        self.online = false;
        for loan in self.loans.iter_mut().flatten() {
            loan.released = true;
        }
        c.unbind(index);
        Ok(())
    }
    /// Borrow the data path only while this instance and table are active.
    pub fn session<'a, const N: usize, S: Trusty, H: Barrier + Diag + ?Sized>(
        &'a mut self,
        c: &'a Controller<D, N>,
        t: &'a mut S,
        h: &'a H,
    ) -> Result<Session<'a, D, S, H, R, T, C, L>> {
        if !c.active(self.owner) {
            return Err(STATE);
        }
        Ok(Session {
            d: self,
            t,
            h,
            timeouts: c.config.timeouts,
        })
    }
    /// Take one object known to have been released, in any order.
    pub fn take_release(&mut self) -> Option<Id> {
        for slot in &mut self.loans {
            if let Some(Loan { released: true, id }) = *slot {
                *slot = None;
                return Some(Id(id));
            }
        }
        None
    }
    fn notify(&mut self) -> Option<u32> {
        if self.in_flight.is_none() {
            self.in_flight = if core::mem::take(&mut self.rx.need_kick) {
                Some(self.info.rx.notify)
            } else if core::mem::take(&mut self.tx.need_kick) {
                Some(self.info.tx.notify)
            } else {
                None
            };
        }
        self.in_flight
    }
    #[inline]
    pub(super) fn flush(
        &mut self,
        t: &mut impl Trusty,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<bool> {
        // At most one previous request plus the two coalesced queue notifications.
        while let Some(ring) = self.notify() {
            if t.pending()
                .is_some_and(|r| r != Request::kick(self.info.notify, ring))
            {
                return Ok(false);
            }
            let Some(code) = t.try_notify(h, self.info.notify, ring).map_err(bus)? else {
                return Ok(false);
            };
            super::ctrl::status(code)?;
            self.in_flight = None;
        }
        Ok(true)
    }
    fn by_addr(&mut self, local: u32) -> Option<&mut Endpoint> {
        self.channels
            .iter_mut()
            .flatten()
            .find(|c| c.local == local)
    }
    fn endpoint(&self, ch: Channel) -> Result<&Endpoint> {
        self.channels
            .get(ch.index)
            .and_then(Option::as_ref)
            .filter(|v| v.local == ch.local)
            .ok_or(CHANNEL)
    }
    pub(super) fn status(&self, ch: Channel) -> Result<Status> {
        Ok(self.endpoint(ch)?.status)
    }
    pub(super) fn allocate(&mut self) -> Result<Channel> {
        if !self.online {
            return Err(OFFLINE);
        }
        let index = self
            .channels
            .iter()
            .position(Option::is_none)
            .ok_or(LIMIT)?;
        for _ in 0..=C {
            let local = self.next;
            self.next = if local == wire::ANY - 1 {
                wire::MIN_LOCAL
            } else {
                local + 1
            };
            if self.by_addr(local).is_none() {
                self.channels[index] = Some(Endpoint {
                    local,
                    status: Status::Available,
                    head: None,
                    tail: None,
                });
                return Ok(Channel { index, local });
            }
        }
        Err(LIMIT)
    }
    fn give_back(&mut self, id: u64) -> Result<()> {
        let loan = self
            .loans
            .iter_mut()
            .flatten()
            .find(|l| l.id == id && !l.released)
            .ok_or(BAD)?;
        loan.released = true;
        Ok(())
    }
    fn control(&mut self, msg: Control<'_>) -> Result<()> {
        match msg {
            Control::Online => self.online = true,
            Control::Offline => {
                self.online = false;
                for ep in self.channels.iter_mut().flatten() {
                    ep.status = Status::Disconnected;
                }
            }
            Control::Response(r) => {
                if let Some(ep) = self.by_addr(r.target)
                    && ep.status == Status::Connecting
                {
                    ep.status = if r.status != 0 {
                        Status::Rejected(r.status)
                    } else if r.remote == wire::ANY || r.remote == wire::CTRL {
                        return Err(BAD);
                    } else {
                        Status::Connected(r)
                    };
                }
            }
            Control::Disconnect(target) => {
                if let Some(ep) = self.by_addr(target) {
                    ep.status = Status::Disconnected;
                }
            }
            Control::Release(id) => self.give_back(id)?,
            Control::Connect(_) => return Err(BAD),
        }
        Ok(())
    }
    fn accept(&mut self, i: u16, hdr: Header) -> Result<bool> {
        if hdr.size() > self.info.message_bytes() {
            return Err(BAD);
        }
        if hdr.dst == wire::CTRL {
            if hdr.count != 0 || hdr.len as usize > wire::MAX_CONTROL {
                return Err(BAD);
            }
            let mut data = [0; wire::MAX_CONTROL];
            let n = self.rx.copy(i, hdr, &mut data, &mut [])?;
            self.control(Control::read(&data[..n]).ok_or(BAD)?)?;
            return Ok(false);
        }
        let Some(ep) = self.by_addr(hdr.dst) else {
            return Ok(false);
        };
        let Status::Connected(r) = ep.status else {
            return Ok(false);
        };
        if hdr.src != r.remote {
            return Err(BAD);
        }
        let tail = ep.tail.replace(i);
        if tail.is_none() {
            ep.head = Some(i);
        }
        if let Some(last) = tail {
            self.inbox[last as usize].as_mut().ok_or(BAD)?.next = Some(i);
        }
        self.inbox[i as usize] = Some(Received {
            header: hdr,
            next: None,
        });
        Ok(true)
    }
    /// Process no more than one queue's worth of completions per call.
    /// Recycle malformed frames too, without losing a descriptor.
    #[inline]
    pub(super) fn service(
        &mut self,
        t: &mut impl Trusty,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<()> {
        let ready = self.flush(t, h)?;
        self.tx.reap(h)?;
        for _ in 0..self.rx.size() {
            let Some((i, header)) = self.rx.receive(h)? else {
                break;
            };
            let held = header.ok_or(BAD).and_then(|v| self.accept(i, v));
            if held != Ok(true) {
                self.rx.recycle(h, i)?;
            }
            held?;
        }
        if ready {
            self.flush(t, h)?;
        }
        Ok(())
    }
    #[inline]
    fn command(&mut self, h: &(impl Barrier + ?Sized), local: u32, c: Control<'_>) -> Result<bool> {
        let mut b = [0; wire::MAX_CONTROL];
        let n = c
            .write(&mut b)
            .ok_or(Error::Invalid(Invalid::TrustyService))?;
        self.tx.transmit(
            h,
            Header::new(local, wire::CTRL, n, 0).ok_or(LIMIT)?,
            &b[..n],
            &[],
        )
    }
    pub(super) fn connect(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ch: Channel,
        name: &[u8],
    ) -> Result<bool> {
        if self.status(ch)? != Status::Available {
            return Err(CHANNEL);
        }
        if !self.online {
            return Err(OFFLINE);
        }
        if !self.command(h, ch.local, Control::Connect(name))? {
            return Ok(false);
        }
        self.channels[ch.index].as_mut().ok_or(CHANNEL)?.status = Status::Connecting;
        Ok(true)
    }
    pub(super) fn close(&mut self, h: &(impl Barrier + ?Sized), ch: Channel) -> Result<bool> {
        let target = match self.status(ch)? {
            Status::Connected(r) => Some(r.remote),
            Status::Connecting => Some(0),
            _ => None,
        };
        if let Some(remote) = target
            && self.online
            && !self.command(h, ch.local, Control::Disconnect(remote))?
        {
            return Ok(false);
        }
        let mut head = self.channels[ch.index].take().ok_or(CHANNEL)?.head;
        while let Some(i) = head {
            head = self.inbox[i as usize].take().ok_or(BAD)?.next;
            self.rx.recycle(h, i)?;
        }
        Ok(true)
    }
    #[inline]
    pub(super) fn send(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ch: Channel,
        data: &[u8],
        objects: &[Object],
    ) -> Result<bool> {
        let Status::Connected(r) = self.status(ch)? else {
            return Err(OFFLINE);
        };
        let header = Header::new(ch.local, r.remote, data.len(), objects.len()).ok_or(LIMIT)?;
        if header.size() > self.info.message_bytes()
            || r.max_size != 0 && header.len as u32 > r.max_size
        {
            return Err(LIMIT);
        }
        if !objects.is_empty() {
            if self.loans.iter().filter(|v| v.is_none()).count() < objects.len() {
                return Err(LIMIT);
            }
            for (i, obj) in objects.iter().enumerate() {
                if obj.size == 0
                    || objects[..i].iter().any(|v| v.id == obj.id)
                    || self.loans.iter().flatten().any(|v| v.id == obj.id)
                {
                    return Err(OBJECT);
                }
            }
        }
        if !self.tx.transmit(h, header, data, objects)? {
            return Ok(false);
        }
        if !objects.is_empty() {
            let slots = self.loans.iter_mut().filter(|v| v.is_none());
            for (slot, obj) in slots.zip(objects) {
                *slot = Some(Loan {
                    id: obj.id,
                    released: false,
                });
            }
        }
        Ok(true)
    }
    #[inline]
    pub(super) fn peek(&self, ch: Channel) -> Result<Option<Message>> {
        let ep = self.endpoint(ch)?;
        let Some(i) = ep.head else {
            return if matches!(ep.status, Status::Connected(_)) {
                Ok(None)
            } else {
                Err(OFFLINE)
            };
        };
        let hdr = self.inbox[i as usize].ok_or(BAD)?.header;
        Ok(Some(Message {
            bytes: hdr.payload().ok_or(BAD)?,
            objects: hdr.count as usize,
            flags: hdr.flags,
        }))
    }
    #[inline]
    pub(super) fn recv(
        &mut self,
        h: &(impl Barrier + ?Sized),
        ch: Channel,
        out: &mut [u8],
        objects: &mut [Object],
    ) -> Result<Option<Message>> {
        let Some(message) = self.peek(ch)? else {
            return Ok(None);
        };
        let ep = self.channels[ch.index].as_mut().ok_or(CHANNEL)?;
        let i = ep.head.ok_or(BAD)?;
        let frame = self.inbox[i as usize].ok_or(BAD)?;
        self.rx.copy(i, frame.header, out, objects)?;
        self.rx.recycle(h, i)?;
        ep.head = frame.next;
        if ep.head.is_none() {
            ep.tail = None;
        }
        self.inbox[i as usize] = None;
        Ok(Some(message))
    }
}
