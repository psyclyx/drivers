//! Byte-accurate long APDU reassembly with one coverage bit per byte.
//! The modem supplies the key in its direct response. A fragment may
//! arrive first, so early data is provisional and inaccessible.
use crate::{
    Error, Invalid, Result,
    error::{CONFIG, CONFLICT, MISMATCH},
};
use qmi::{
    ServiceError, ServiceResult,
    uim::{
        channel::{Pending, Response},
        extended::Part,
    },
};
/// Progress of the last APDU exchange. Direct responses use the packet
/// buffer and return immediately to [`Self::Idle`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Reception {
    /// No long APDU in progress.
    #[default]
    Idle,
    /// Command published without a response descriptor.
    Sent,
    /// Fragments received before the matching response.
    Early(Pending),
    /// Descriptor confirmed, additional fragments expected.
    Receiving(Pending),
    /// Complete response available through [`super::Cards::response`].
    Ready(Pending),
    /// No reassembly storage or the response exceeds caller capacity.
    /// Consume fragments directly through the event callback.
    Streaming(Pending),
    /// Conflicting data was received. The stored bytes have been erased.
    Invalid(Pending),
}
/// How the service treated one incoming fragment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Disposition {
    /// Arrived before a matching descriptor.
    Early,
    /// Accepted into the response buffer, possibly an identical duplicate.
    Accepted,
    /// Final missing bytes accepted.
    Complete,
    /// Caller responsible for reassembly.
    External,
    /// No matching operation, or a late duplicate of a completed transfer.
    Stale,
}
struct Storage<'a> {
    bytes: &'a mut [u8],
    map: &'a mut [u8],
}
impl Storage<'_> {
    fn clear(&mut self) {
        self.bytes.fill(0);
        self.map.fill(0);
    }
    fn seen(&self, index: usize) -> bool {
        self.map[index / 8] & (1 << (index % 8)) != 0
    }
    fn write(&mut self, offset: usize, data: &[u8]) -> Option<usize> {
        let mut new = 0;
        for (i, &byte) in data.iter().enumerate() {
            let index = offset + i;
            if self.seen(index) {
                if self.bytes[index] != byte {
                    return None;
                }
            } else {
                self.map[index / 8] |= 1 << (index % 8);
                self.bytes[index] = byte;
                new += 1;
            }
        }
        Some(new)
    }
}
#[derive(Default)]
pub(super) struct Assembly<'a> {
    storage: Option<Storage<'a>>,
    pub(super) state: Reception,
    received: usize,
}
impl<'a> Assembly<'a> {
    pub(super) fn new(bytes: &'a mut [u8], map: &'a mut [u8]) -> Result<Self> {
        if bytes.len() < 2 || bytes.len() > usize::from(u16::MAX) {
            return Err(CONFIG);
        }
        if map.len() < bytes.len().div_ceil(8) {
            return Err(Error::Invalid(Invalid::Storage));
        }
        let mut storage = Storage { bytes, map };
        storage.clear();
        Ok(Self {
            storage: Some(storage),
            ..Self::default()
        })
    }
    pub(super) fn clear(&mut self) {
        if let Some(storage) = self.storage.as_mut() {
            storage.clear();
        }
        self.state = Reception::Idle;
        self.received = 0;
    }
    pub(super) fn start(&mut self) {
        self.clear();
        self.state = Reception::Sent;
    }
    pub(super) fn waiting(&self) -> bool {
        matches!(self.state, Reception::Receiving(_))
    }
    fn fits(&self, size: u16) -> bool {
        self.storage
            .as_ref()
            .is_some_and(|s| s.bytes.len() >= usize::from(size))
    }
    pub(super) fn announce(&mut self, key: Pending) -> Result<()> {
        if key.size < 2 {
            return Err(MISMATCH);
        }
        if self.state == Reception::Invalid(key) {
            return Err(CONFLICT);
        }
        if self.state != Reception::Early(key) {
            self.clear();
        }
        self.state = if !self.fits(key.size) {
            Reception::Streaming(key)
        } else if self.received == usize::from(key.size) {
            Reception::Ready(key)
        } else {
            Reception::Receiving(key)
        };
        Ok(())
    }
    pub(super) fn part(&mut self, v: Part<'_>) -> ServiceResult<Disposition> {
        let key = Pending {
            token: v.token,
            size: v.size,
        };
        let range = v
            .range()
            .filter(|_| key.size >= 2)
            .ok_or(ServiceError::Value(1))?;
        let early = match self.state {
            Reception::Sent if self.fits(v.size) => true,
            Reception::Sent => return Ok(Disposition::External),
            Reception::Early(expected) if expected == key => true,
            Reception::Streaming(expected) if expected == key => return Ok(Disposition::External),
            Reception::Receiving(expected) if expected == key => false,
            _ => return Ok(Disposition::Stale),
        };
        let storage = self.storage.as_mut().ok_or(ServiceError::Value(1))?;
        let Some(new) = storage.write(range.start, v.data.0) else {
            self.clear();
            self.state = Reception::Invalid(key);
            return Err(ServiceError::Value(1));
        };
        self.received += new;
        if early {
            self.state = Reception::Early(key);
            Ok(Disposition::Early)
        } else if self.received == usize::from(key.size) {
            self.state = Reception::Ready(key);
            Ok(Disposition::Complete)
        } else {
            Ok(Disposition::Accepted)
        }
    }
    pub(super) fn response(&self) -> Option<Response<'_>> {
        let Reception::Ready(key) = self.state else {
            return None;
        };
        let data = self.storage.as_ref()?.bytes.get(..usize::from(key.size))?;
        Some(Response {
            data: Some(qmi::radio::Octets(data)),
            long: None,
        })
    }
}
impl Drop for Assembly<'_> {
    fn drop(&mut self) {
        self.clear();
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn both_card_status_bytes_required() {
    let mut data = [0; 2];
    let mut map = [0; 1];
    let mut assembly = Assembly::new(&mut data, &mut map).unwrap();
    let key = Pending {
        size: 2,
        token: kani::any(),
    };
    assembly.start();
    assembly.announce(key).unwrap();
    let x = u16::from(kani::any::<bool>());
    let a = [kani::any::<u8>()];
    let b = [kani::any::<u8>()];
    let part = Part {
        token: key.token,
        size: 2,
        offset: x,
        data: qmi::radio::Octets(&a),
    };
    assert_eq!(assembly.part(part), Ok(Disposition::Accepted));
    assert_eq!(assembly.part(part), Ok(Disposition::Accepted));
    assert!(assembly.response().is_none());
    assert_eq!(
        assembly.part(Part {
            offset: 1 - x,
            data: qmi::radio::Octets(&b),
            ..part
        }),
        Ok(Disposition::Complete)
    );
    let bytes = assembly.response().unwrap().data.unwrap().0;
    assert_eq!(bytes[usize::from(x)], a[0]);
    assert_eq!(bytes[usize::from(1 - x)], b[0]);
}
