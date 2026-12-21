//! Disjoint service and port selectors with caller-owned receive slots.
use crate::{Result, error::STORAGE};
use apr::{Address, Header, domain, service};

/// One application service and a masked port value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Local APR service number.
    pub service: u8,
    /// Port bits to compare.
    pub mask: u16,
    /// Required value of those bits. Other bits must be zero.
    pub value: u16,
}
impl Route {
    /// Every host port in a service.
    pub const fn service(service: u8) -> Self {
        Self {
            service,
            mask: 0,
            value: 0,
        }
    }
    /// A single host port.
    pub const fn port(service: u8, port: u16) -> Self {
        Self {
            service,
            mask: u16::MAX,
            value: port,
        }
    }
    /// Check service range and normalized mask.
    pub const fn valid(self) -> bool {
        Address::new(domain::APPS, self.service, self.value).valid() && self.value & !self.mask == 0
    }
    /// Test a local address.
    pub const fn matches(self, address: Address) -> bool {
        address.domain == domain::APPS
            && address.service == self.service
            && address.port & self.mask == self.value
    }
    /// Whether two valid selectors share a possible host address.
    pub const fn overlaps(self, other: Self) -> bool {
        self.service == other.service && (self.value ^ other.value) & self.mask & other.mask == 0
    }
}
/// AVCS, AFE, ADM and ASM share a Q6 audio controller.
pub const AUDIO: [Route; 4] = [
    Route::service(service::CORE),
    Route::service(service::AFE),
    Route::service(service::ADM),
    Route::service(service::ASM),
];
/// All ADSP voice sessions.
pub const VOICE: [Route; 3] = [
    Route::service(service::MVM),
    Route::service(service::CVS),
    Route::service(service::CVP),
];
/// One ADSP voice session across manager, stream and processor services.
pub const fn voice(port: u16) -> [Route; 3] {
    [
        Route::port(service::MVM, port),
        Route::port(service::CVS, port),
        Route::port(service::CVP, port),
    ]
}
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
    pub(crate) fn accepts(&self, addr: Address) -> bool {
        self.routes.iter().any(|route| route.matches(addr))
    }
    pub(crate) fn valid(&self) -> bool {
        !self.routes.is_empty()
            && self.routes.iter().all(|r| r.valid())
            && self.slots.iter().all(|s| s.storage.len() >= apr::HEADER)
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
