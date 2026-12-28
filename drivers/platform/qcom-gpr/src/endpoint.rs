//! Disjoint port selectors with caller-owned receive slots.
use crate::{Result, error::STORAGE};
use gpr::{Header, service};

/// Selector over the 32-bit host port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    /// A single port.
    Port(u32),
    /// First and last port of a dynamic range.
    Range(u32, u32),
    /// Every port that no other endpoint selects.
    Rest,
}
impl Route {
    /// Reject an empty range.
    pub const fn valid(self) -> bool {
        !matches!(self, Self::Range(first, last) if first > last)
    }
    /// Bounds of an explicit selector.
    const fn bounds(self) -> Option<(u32, u32)> {
        match self {
            Self::Port(port) => Some((port, port)),
            Self::Range(first, last) => Some((first, last)),
            Self::Rest => None,
        }
    }
    /// Does an explicit selector name this port? [`Route::Rest`] never does.
    pub const fn names(self, port: u32) -> bool {
        match self.bounds() {
            Some((first, last)) => first <= port && port <= last,
            None => false,
        }
    }
    /// Whether two valid selectors compete for a port.
    pub const fn overlaps(self, other: Self) -> bool {
        match (self.bounds(), other.bounds()) {
            (Some((a, b)), Some((c, d))) => a <= d && c <= b,
            (None, None) => true,
            _ => false,
        }
    }
}
/// Ports of the vendor kernel: readiness and memory maps, then resources.
pub const AUDIO: [Route; 2] = [Route::Port(service::CORE), Route::Port(service::PRM)];
/// User-space graphs. The vendor packet service takes unclaimed ports.
pub const USER: [Route; 1] = [Route::Rest];
/// One preserved incoming datagram.
pub struct Slot<'a> {
    storage: &'a mut [u8],
    packet: Option<(Header, usize)>,
}
impl<'a> Slot<'a> {
    /// Lend an empty packet buffer. Larger packets stay in router scratch.
    pub fn new(storage: &'a mut [u8]) -> Self {
        Self {
            storage,
            packet: None,
        }
    }
    fn clear(&mut self) {
        if let Some((_, len)) = self.packet.take() {
            self.storage[..len].fill(0);
        }
    }
}
/// Local endpoint. An empty slot slice selects direct reception only.
pub struct Endpoint<'a> {
    routes: &'a [Route],
    slots: &'a mut [Slot<'a>],
    first: usize,
    count: usize,
}
impl<'a> Endpoint<'a> {
    /// Bind this endpoint to all matching local addresses.
    pub fn new(routes: &'a [Route], slots: &'a mut [Slot<'a>]) -> Self {
        Self {
            routes,
            slots,
            first: 0,
            count: 0,
        }
    }
    /// Active address selectors.
    pub const fn routes(&self) -> &[Route] {
        self.routes
    }
    /// Queue occupancy, excluding router scratch.
    pub const fn pending(&self) -> usize {
        self.count
    }
    /// Maximum packets queued outside scratch.
    pub const fn capacity(&self) -> usize {
        self.slots.len()
    }
    pub(crate) fn names(&self, port: u32) -> bool {
        self.routes.iter().any(|route| route.names(port))
    }
    pub(crate) fn rest(&self) -> bool {
        self.routes.contains(&Route::Rest)
    }
    pub(crate) fn valid(&self) -> bool {
        !self.routes.is_empty()
            && self.routes.iter().all(|r| r.valid())
            && self.slots.iter().all(|s| s.storage.len() >= gpr::HEADER)
    }
    pub(crate) fn overlaps(&self, other: &Self) -> bool {
        self.routes
            .iter()
            .any(|r| other.routes.iter().any(|o| r.overlaps(*o)))
    }
    pub(crate) fn clear(&mut self) {
        for slot in &mut *self.slots {
            slot.clear();
        }
        self.first = 0;
        self.count = 0;
    }
    pub(crate) fn peek(&self) -> Option<(Header, usize)> {
        self.slots.get(self.first)?.packet
    }
    pub(crate) fn push(&mut self, header: Header, bytes: &[u8]) -> bool {
        if self.count >= self.capacity() {
            return false;
        }
        let next = (self.first + self.count) % self.capacity();
        let slot = &mut self.slots[next];
        let Some(out) = slot.storage.get_mut(..bytes.len()) else {
            return false;
        };
        out.copy_from_slice(bytes);
        slot.packet = Some((header, bytes.len()));
        self.count += 1;
        true
    }
    pub(crate) fn pop(&mut self, out: &mut [u8]) -> Result<Option<usize>> {
        let Some((_, n)) = self.peek() else {
            return Ok(None);
        };
        let slot = &mut self.slots[self.first];
        out.get_mut(..n)
            .ok_or(STORAGE)?
            .copy_from_slice(&slot.storage[..n]);
        slot.clear();
        self.first = (self.first + 1) % self.capacity();
        self.count -= 1;
        Ok(Some(n))
    }
}
