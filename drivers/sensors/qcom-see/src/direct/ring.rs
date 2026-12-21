//! Android SensorDirectChannel shared-memory reader.
//!
//! Each producer publication advances the slot index and a nonzero
//! 32-bit sequence independently. Sequence rollover need not coincide
//! with the first slot. The host never writes a consumer index.
use super::{RECORD, Token};
use crate::{Binary32, Error, Fault, Result, error::SEQUENCE};
use hw::{Barrier, ByteSource, DmaBuffer, Fence};

/// One copied Android direct-report event. The application chooses the
/// union interpretation from the accepted sensor type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Nonzero publication sequence.
    pub counter: u32,
    /// Stream handle and sensor type.
    pub token: Token,
    /// Firmware-produced time in nanoseconds.
    pub timestamp_ns: i64,
    /// Sensor-specific union, including integer values and status bytes.
    pub data: [u8; 64],
    /// Reserved words preserved from the device.
    pub reserved: [u32; 4],
}
impl Report {
    /// Parse a complete, stable little-endian record.
    pub fn parse(bytes: &[u8; RECORD]) -> Result<Self> {
        let src = bytes.as_slice();
        let token = Token {
            handle: src.u32_at(4).cast_signed(),
            kind: src.u32_at(8).cast_signed(),
        };
        let counter = src.u32_at(12);
        if src.u32_at(0) != RECORD as u32 || !token.valid() || counter == 0 {
            return Err(Error::Device(Fault::Record));
        }
        let mut data = [0; 64];
        data.copy_from_slice(&src[24..88]);
        Ok(Self {
            counter,
            token,
            timestamp_ns: src.u64_at(16).cast_signed(),
            data,
            reserved: core::array::from_fn(|i| src.u32_at(88 + 4 * i)),
        })
    }
    /// Read a member of the binary32 view, preserving NaNs and infinities.
    pub fn float(&self, index: usize) -> Option<Binary32> {
        let v = self.data.as_chunks::<4>().0.get(index)?;
        Some(Binary32::from_bits(u32::from_le_bytes(*v)))
    }
    /// Read a member of the signed 64-bit view.
    pub fn integer(&self, index: usize) -> Option<i64> {
        self.data
            .as_chunks::<8>()
            .0
            .get(index)
            .map(|b| i64::from_le_bytes(*b))
    }
}

/// Outcome of one direct ring read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    /// No new event is visible at the consumer position.
    Empty,
    /// A producer update raced the copy. Service the ring again later.
    Retry,
    /// The oldest available event, including any gap before it.
    Event {
        /// Number of intervening events overwritten since the last read.
        lost: u32,
        /// Stable local copy.
        report: Report,
    },
}

// Counter domain is 1..=u32::MAX. The initial value zero is reserved.
const fn advance(value: u32, count: u32) -> u32 {
    let left = u32::MAX - value;
    if count > left {
        count - left
    } else {
        value + count
    }
}
const fn distance(first: u32, last: u32) -> u32 {
    if last >= first {
        last - first
    } else {
        u32::MAX - (first - last)
    }
}

/// The caller initializes every slot to zero before sharing the buffer.
#[derive(Clone, Copy, Debug)]
pub(super) struct Cursor {
    slot: u32,
    counter: u32,
    slots: u32,
}
impl Cursor {
    pub(super) const fn new(bytes: u32) -> Self {
        Self {
            slot: 0,
            counter: 1,
            slots: bytes / RECORD as u32,
        }
    }
    fn at(self, delta: u32) -> usize {
        // Both terms are bounded by u32::MAX / RECORD. Binary search
        // may probe one complete ring ahead for the wrap boundary.
        let sum = self.slot + delta;
        let slot = if sum >= self.slots {
            sum - self.slots
        } else {
            sum
        };
        slot as usize * RECORD
    }
    fn consume(&mut self, slot: usize, observed: u32) {
        self.slot = (slot / RECORD) as u32 + 1;
        if self.slot == self.slots {
            self.slot = 0;
        }
        self.counter = advance(observed, 1);
    }
    // With the original slot stable, every other slot is either a
    // successor of the root or one generation older. Find the first
    // older slot. A fully overwritten ring starts at the root itself.
    fn oldest(self, root: u32, mut read: impl FnMut(u32) -> u32) -> Result<u32> {
        let (mut lo, mut hi) = (1, self.slots);
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            let seq = read(mid);
            if seq == advance(root, mid) {
                lo = mid + 1;
            } else if seq == advance(root, u32::MAX - (self.slots - mid)) {
                hi = mid;
            } else {
                return Err(SEQUENCE);
            }
        }
        Ok(lo)
    }
    pub(super) fn poll(&mut self, d: &impl DmaBuffer, h: &(impl Barrier + ?Sized)) -> Result<Read> {
        let root = self.at(0);
        let load = |offset| {
            d.sync_for_cpu(offset + 12, 4);
            let seq = d.read_u32_le(offset + 12);
            h.fence(Fence::DmaRead);
            seq
        };
        let seen = load(root);
        if seen == 0 {
            return Ok(Read::Empty);
        }
        let ahead = distance(self.counter, seen);
        if ahead == u32::MAX - self.slots {
            return Ok(Read::Empty);
        }
        // The consumer must observe the ring at least once per half
        // sequence range. Reject inconsistent slot / sequence pairs.
        if ahead > i32::MAX as u32 || !ahead.is_multiple_of(self.slots) {
            return Err(SEQUENCE);
        }
        let (at, lost) = if ahead == 0 {
            (root, 0)
        } else {
            let first = self.oldest(seen, |delta| load(self.at(delta)));
            if load(root) != seen {
                return Ok(Read::Retry);
            }
            let first = first?;
            (self.at(first), ahead - self.slots + first)
        };
        let expected = advance(self.counter, lost);
        if at != root && load(at) != expected {
            return Ok(Read::Retry);
        }
        d.sync_for_cpu(at, RECORD);
        h.fence(Fence::DmaRead);
        let mut bytes = [0; RECORD];
        d.read_bytes(at, &mut bytes);
        h.fence(Fence::DmaRead);
        if load(at) != expected || bytes.as_slice().u32_at(12) != expected {
            return Ok(Read::Retry);
        }
        // A bad record is consumed exactly once. The following valid
        // record remains reachable even if the producer stops.
        self.consume(at, expected);
        Ok(Read::Event {
            lost,
            report: Report::parse(&bytes)?,
        })
    }
}

#[cfg(kani)]
#[kani::proof]
fn publication_wrap() {
    let count: u32 = kani::any();
    let delta: u32 = kani::any();
    kani::assume(count != 0 && delta < u32::MAX);
    let next = advance(count, delta);
    assert_ne!(next, 0);
    assert_eq!(distance(count, next), delta);
}
#[cfg(kani)]
#[kani::proof]
fn record_bounds() {
    let bytes: u32 = kani::any();
    let mut c = Cursor::new(bytes);
    c.slot = kani::any();
    let delta: u32 = kani::any();
    kani::assume(c.slot < c.slots && delta <= c.slots);
    let offset = c.at(delta);
    assert!(offset + RECORD <= bytes as usize);
    assert_eq!(offset % RECORD, 0);
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn recover_first_remaining() {
    let slots: u32 = kani::any();
    let root: u32 = kani::any();
    let cut: u32 = kani::any();
    kani::assume(root > 0 && slots >= 1 && slots <= 16 && cut >= 1 && cut <= slots);
    let cursor = Cursor {
        slots,
        slot: 0,
        counter: 1,
    };
    let oldest = cursor.oldest(root, |i| {
        assert!(i > 0 && i < slots);
        if i < cut {
            advance(root, i)
        } else {
            advance(root, u32::MAX - (slots - i))
        }
    });
    assert_eq!(oldest, Ok(cut));
}
