//! Local port bindings and packet storage. No transport ownership.
use crate::{Error, Fault, Invalid, Result};
use qrtr::{Address, Header, Service};
/// Borrow one receive buffer. Use equally sized buffers on each port.
pub struct Slot<'a> {
    storage: &'a mut [u8],
    meta: Option<(Header, usize)>,
}
impl<'a> Slot<'a> {
    /// Empty queue entry.
    pub fn new(storage: &'a mut [u8]) -> Self {
        Self {
            storage,
            meta: None,
        }
    }
}
/// Local port. Either a server, a connectionless socket, or a client
/// connected by the controller to a particular remote endpoint.
pub struct Endpoint<'a> {
    pub(crate) port: u32,
    pub(crate) departed: bool,
    pub(crate) service: Option<Service>,
    pub(crate) peer: Option<Address>,
    pub(crate) confirm: Option<Address>,
    slots: &'a mut [Slot<'a>],
    first: usize,
    count: usize,
}
impl<'a> Endpoint<'a> {
    /// Allocate a port. Connections are established after startup.
    pub fn new(port: u32, slots: &'a mut [Slot<'a>]) -> Self {
        Self {
            port,
            departed: false,
            service: None,
            peer: None,
            confirm: None,
            slots,
            first: 0,
            count: 0,
        }
    }
    /// Advertise a service whenever the router handshakes.
    pub fn serving(mut self, service: Service) -> Self {
        self.service = Some(service);
        self
    }
    /// Bound port number.
    pub const fn port(&self) -> u32 {
        self.port
    }
    /// Connected peer for a client port.
    pub const fn peer(&self) -> Option<Address> {
        self.peer
    }
    /// Number of queued input datagrams.
    pub const fn pending(&self) -> usize {
        self.count
    }
    /// Next source and original unpadded length.
    pub fn peek(&self) -> Option<(Address, usize)> {
        if self.count == 0 {
            return None;
        }
        self.slots[self.first].meta.map(|(h, n)| (h.source, n))
    }
    pub(crate) fn valid(&self) -> bool {
        !self.slots.is_empty()
            && self
                .slots
                .iter()
                .all(|s| !s.storage.is_empty() && s.storage.len() == self.slots[0].storage.len())
            && self.service.is_none_or(|s| s.id != 0)
            && Address::new(0, self.port).is_data()
    }
    pub(crate) fn clear(&mut self) {
        self.peer = None;
        self.confirm = None;
        self.first = 0;
        self.departed = false;
        self.count = 0;
        for s in &mut *self.slots {
            s.meta = None;
        }
    }
    pub(crate) fn remove(&mut self, dead: impl Fn(Address) -> bool) {
        if self.peer.is_some_and(&dead) {
            self.clear();
            self.departed = true;
            return;
        }
        if self.confirm.is_some_and(&dead) {
            self.confirm = None;
        }
        if self.count == 0 {
            return;
        }
        self.slots.rotate_left(self.first);
        self.first = 0;
        let mut kept = 0;
        for i in 0..self.count {
            if self.slots[i].meta.is_some_and(|(h, _)| dead(h.source)) {
                self.slots[i].meta = None;
            } else {
                self.slots.swap(kept, i);
                kept += 1;
            }
        }
        self.count = kept;
    }
    pub(crate) fn push(&mut self, h: Header, b: &[u8]) -> Result<bool> {
        if self.count == self.slots.len() {
            return Ok(false);
        }
        let i = (self.first + self.count) % self.slots.len();
        let entry = &mut self.slots[i];
        let dst = entry
            .storage
            .get_mut(..b.len())
            .ok_or(Error::Device(Fault::Overflow))?;
        dst.copy_from_slice(b);
        entry.meta = Some((h, b.len()));
        self.count += 1;
        Ok(true)
    }
    pub(crate) fn pop(&mut self, b: &mut [u8]) -> Result<Option<(Address, usize)>> {
        if self.count == 0 {
            return Ok(None);
        }
        let entry = &mut self.slots[self.first];
        let (h, n) = entry.meta.ok_or(Error::Invalid(Invalid::State))?;
        if h.confirm && self.confirm.is_some() {
            return Ok(None);
        }
        let dst = b.get_mut(..n).ok_or(Error::Invalid(Invalid::Length))?;
        dst.copy_from_slice(&entry.storage[..n]);
        if h.confirm {
            self.confirm = Some(h.source);
        }
        entry.meta = None;
        self.first = (self.first + 1) % self.slots.len();
        self.count -= 1;
        Ok(Some((h.source, n)))
    }
}
