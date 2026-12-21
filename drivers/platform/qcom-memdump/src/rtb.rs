//! Qualcomm register trace buffer (msm_rtb.c).
//!
//! One owner serializes writes and excludes recursion in the clock and DMA
//! providers. Use an uncached, contiguous mapping. Keep it pinned through
//! minidump withdrawal. Supply only events authorized for crash capture.
use crate::{
    Invalid, Result,
    mini::{Entry, Name},
};
use hw::{Barrier, DmaBuffer, Fence, Segment};

/// Packed `msm_rtb_layout` record size.
pub const BYTES: usize = 40;
/// Largest supported allocation.
pub const MAX_BYTES: usize = 1 << 20;
/// Metadata occupies the caller field in place of a program counter.
pub const NO_PC: u8 = 0x80;

/// Linux `logk_event_type` discriminants.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Register read.
    Read = 1,
    /// Register write.
    Write = 2,
    /// Log buffer entry.
    Log = 3,
    /// CPU hotplug.
    Hotplug = 4,
    /// Context identifier.
    Context = 5,
    /// Clock correlation.
    Timestamp = 6,
    /// L2 indirect register read.
    L2Read = 7,
    /// L2 indirect register write.
    L2Write = 8,
    /// Interrupt.
    Irq = 9,
}
impl Event {
    /// Bit in the runtime event filter. NO_PC does not affect selection.
    pub const fn bit(self) -> u32 {
        1 << self as u8
    }
}
/// One discrete event in producer order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Event class.
    pub event: Event,
    /// Caller or event-specific low word.
    pub caller: u64,
    /// Set when `caller` contains data.
    pub no_pc: bool,
    /// Payload.
    pub data: u64,
}

/// Nonblocking counters corresponding to `sched_clock` and `get_cycles`.
pub trait Counter {
    /// Nanoseconds.
    fn nanos(&mut self) -> u64;
    /// Hardware ticks.
    fn cycles(&mut self) -> u64;
}

fn capacity(bytes: usize, lanes: usize) -> Result<u32> {
    if !(2 * BYTES..=MAX_BYTES).contains(&bytes) || !bytes.is_multiple_of(4) {
        return Err(Invalid::Size.into());
    }
    // Linux rounds the number of whole records down to a power of two.
    let n = 1u32 << (bytes / BYTES).ilog2();
    if !lanes.is_power_of_two() || lanes > n as usize / 2 {
        return Err(Invalid::Capacity.into());
    }
    Ok(n)
}
fn reserve(next: &mut u32, step: u32, mask: u32) -> (Option<u32>, u32) {
    let mut index = *next;
    // A time anchor precedes the first record of each lap, even lap zero.
    let anchor = if index & mask < index.wrapping_sub(step) & mask {
        let saved = index;
        index = index.wrapping_add(step);
        Some(saved)
    } else {
        None
    };
    *next = index.wrapping_add(step);
    (anchor, index)
}

/// A shared ring (N=1) or N interleaved per-CPU rings. Each lane needs
/// disjoint slots and room for both a wrap marker and an event.
pub struct Trace<'a, D, const N: usize = 1> {
    d: &'a mut D,
    mask: u32,
    next: [u32; N],
    filter: u32,
    frozen: bool,
}

impl<'a, D: DmaBuffer, const N: usize> Trace<'a, D, N> {
    /// Validate the whole physical extent before clearing it, including
    /// unused tail space. The initial filter selects LOGK_LOGBUF.
    pub fn new(h: &(impl Barrier + ?Sized), d: &'a mut D) -> Result<Self> {
        let len = d.len();
        let entries = capacity(len, N)?;
        let base = d.bus_addr().0;
        if base == 0 || !base.is_multiple_of(8) || base.checked_add(len as u64).is_none() {
            return Err(Invalid::Address.into());
        }
        d.zero(0, len);
        d.sync_for_device(0, len);
        h.fence(Fence::Full);
        Ok(Self {
            d,
            mask: entries - 1,
            next: core::array::from_fn(|n| n as u32),
            filter: Event::Log.bit(),
            frozen: false,
        })
    }
    /// Number of live slots across all lanes.
    pub const fn entries(&self) -> u32 {
        self.mask + 1
    }
    /// Describe the complete allocation for `mini::Controller::publish`.
    pub fn entry(&self, virtual_addr: u64) -> Result<Entry> {
        if virtual_addr == 0 || virtual_addr.checked_add(self.d.len() as u64).is_none() {
            return Err(Invalid::Address.into());
        }
        Ok(Entry {
            name: Name::new("KRTB_BUF")?,
            virtual_addr,
            payload: Segment::new(self.d.bus_addr(), self.d.len() as u32),
        })
    }
    /// Set the event mask. Zero pauses capture without moving a cursor.
    pub fn set_filter(&mut self, mask: u32) {
        self.filter = mask;
    }

    fn emit(
        &mut self,
        h: &(impl Barrier + ?Sized),
        clock: &mut (impl Counter + ?Sized),
        index: u32,
        s: Sample,
    ) {
        let at = (index & self.mask) as usize * BYTES;
        self.d.write_bytes(
            at,
            &[
                0xff,
                0xaa,
                0xff,
                s.event as u8 | if s.no_pc { NO_PC } else { 0 },
            ],
        );
        self.d.write_u64_le(at + 8, s.caller);
        self.d.write_u32_le(at + 4, index);
        self.d.write_u64_le(at + 16, s.data);
        self.d.write_u64_le(at + 24, clock.nanos());
        self.d.write_u64_le(at + 32, clock.cycles());
        self.d.sync_for_device(at, BYTES);
        h.fence(Fence::Full);
    }
    /// Publish a record and any required time anchor. Return the wrapping
    /// event index or `None` for an excluded event.
    pub fn log(
        &mut self,
        h: &(impl Barrier + ?Sized),
        clock: &mut (impl Counter + ?Sized),
        lane: usize,
        s: Sample,
    ) -> Result<Option<u32>> {
        if self.frozen {
            return Err(Invalid::State.into());
        }
        let next = self.next.get_mut(lane).ok_or(Invalid::Index)?;
        if self.filter & s.event.bit() == 0 {
            return Ok(None);
        }
        let (anchor, index) = reserve(next, N as u32, self.mask);
        if let Some(idx) = anchor {
            let nanos = clock.nanos();
            self.emit(
                h,
                clock,
                idx,
                Sample {
                    event: Event::Timestamp,
                    caller: nanos & 0xffff_ffff,
                    data: nanos >> 32,
                    no_pc: true,
                },
            );
        }
        self.emit(h, clock, index, s);
        Ok(Some(index))
    }
    /// Stop accepting events before crash capture. This leaves the
    /// directory and the pinned allocation intact.
    pub fn freeze(&mut self, h: &(impl Barrier + ?Sized)) {
        self.frozen = true;
        h.fence(Fence::Full);
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn trace_lanes_do_not_alias() {
        let entries: u32 = kani::any();
        let step: u32 = kani::any();
        kani::assume(entries.is_power_of_two() && entries <= 16384);
        kani::assume(step.is_power_of_two() && step <= entries / 2);
        let old: u32 = kani::any();
        let mut next = old;
        let mask = entries - 1;
        let (anchor, at) = reserve(&mut next, step, mask);
        assert!(anchor.is_some() == (old & mask < step));
        if let Some(marker) = anchor {
            assert!(marker == old && (marker & mask) != (at & mask));
        }
        assert!(next == at.wrapping_add(step));
        assert!(at & (step - 1) == old & (step - 1));
        assert!(next & (step - 1) == old & (step - 1));
        assert!((at & mask) >= step);
        assert!((at & mask) as usize * BYTES + BYTES <= MAX_BYTES);
    }
    #[kani::proof]
    fn trace_buffer_fits() {
        let lanes: usize = kani::any();
        let bytes: usize = kani::any();
        if let Ok(n) = capacity(bytes, lanes) {
            let slots = n as usize;
            assert!(slots.is_power_of_two() && slots >= lanes * 2);
            assert!(slots * BYTES <= bytes && 2 * slots * BYTES > bytes);
            assert!(n <= 16384 && lanes.is_power_of_two());
        }
    }
}
