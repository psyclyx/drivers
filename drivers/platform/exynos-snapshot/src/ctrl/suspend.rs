//! DSS suspend ring with 48-bit device power callback durations.
//! The producer supplies opaque name cookies. No record is a host pointer.
//! Use only with the diagnostic layout in debug-snapshot-log.h.
use super::{Controller, State};
use crate::{Event, Fault, Invalid, Item, Kind, Result, Unsupported, events::Array};
use hw::{Barrier, BusAddr, DmaBuffer, Fence};

/// DSS_FLAG_IN.
pub const IN: i32 = 1;
/// DSS_FLAG_OUT.
pub const OUT: i32 = 3;

/// One start or end marker in retained memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Local-clock nanoseconds at publication.
    pub time: u64,
    /// Action or driver name cookie.
    pub action: u64,
    /// Device name cookie or the producer's empty-string cookie.
    pub device: u64,
    /// DSS_FLAG_IN or DSS_FLAG_OUT.
    pub flag: i32,
    /// Power management event.
    pub event: i32,
    /// Core recording the event.
    pub cpu: u8,
    /// Duration stored in a callback's start record. Zero is also used
    /// for an unfinished callback.
    pub delta: u64,
}
/// One outstanding device callback. Consume on the issuing controller
/// before changing boot or dropping the event reservation.
#[derive(Debug)]
#[must_use]
pub struct Callback {
    base: BusAddr,
    sequence: u64,
    index: u16,
    entry: Entry,
}
impl Callback {
    /// Firmware ring index of this callback's start.
    pub const fn index(&self) -> u16 {
        self.index
    }
    fn finish(self, time: u64) -> Result<u64> {
        time.checked_sub(self.entry.time)
            .filter(|d| d >> 48 == 0)
            .ok_or(Invalid::Record.into())
    }
}
/// Work between two consecutive suspend action markers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Number of intervening callback starts.
    pub callbacks: u16,
    /// Sum of their durations, or elapsed wall time when there were none.
    /// Parallel callbacks can contribute more than the wall time.
    pub nanos: u64,
}

impl crate::Format {
    /// Convert a suspend record byte offset from `Controller::record`
    /// to the corresponding firmware array index.
    pub fn suspend_index(self, offset: usize) -> Option<u16> {
        let array = self.array(Kind::Suspend);
        let index = offset.checked_sub(array.offset)? / usize::from(array.stride);
        let index = u16::try_from(index).ok()?;
        (array.address(0, index)? == offset).then_some(index)
    }
}

fn sample(d: &impl DmaBuffer, h: &(impl Barrier + ?Sized), at: usize, cpus: u8) -> Result<Entry> {
    d.sync_for_cpu(at, Kind::Suspend.stride());
    let cpu = u8::try_from(d.read_u16_le(at + 32)).map_err(|_| Invalid::Cpu)?;
    let entry = Entry {
        time: d.read_u64_le(at),
        action: d.read_u64_le(at + 8),
        device: d.read_u64_le(at + 16),
        flag: d.read_u32_le(at + 24).cast_signed(),
        event: d.read_u32_le(at + 28).cast_signed(),
        cpu,
        delta: (u64::from(d.read_u16_le(at + 34)) << 32) | u64::from(d.read_u32_le(at + 36)),
    };
    h.fence(Fence::DmaRead);
    if cpu >= cpus {
        return Err(Invalid::Cpu.into());
    }
    if !matches!(entry.flag, IN | OUT) {
        return Err(Invalid::Record.into());
    }
    Ok(entry)
}

fn span(depth: u16, first: u16, last: u16) -> Option<u16> {
    if first >= depth || last >= depth || last == first {
        return None;
    }
    Some(if last > first {
        last - first
    } else {
        depth - (first - last)
    })
}

impl<D: DmaBuffer> Controller<'_, D> {
    fn suspend_ring(&self) -> Result<(usize, Array)> {
        if self.state == State::Stopped {
            return Err(Invalid::State.into());
        }
        let format = self.cfg.events.ok_or(Unsupported::Disabled)?;
        if !format.enabled(Kind::Suspend) {
            return Err(Unsupported::Disabled.into());
        }
        let i = self.plan.get(Item::Events).ok_or(Invalid::Region)?;
        Ok((i, format.array(Kind::Suspend)))
    }
    /// Fetch a suspend entry while running or from a quiescent retained
    /// image. Call before `start` to read a preceding boot. Use its layout.
    pub fn suspend_entry(&self, h: &(impl Barrier + ?Sized), index: u16) -> Result<Entry> {
        let (i, array) = self.suspend_ring()?;
        let at = array.address(0, index).ok_or(Invalid::Record)?;
        sample(&self.regions[i].memory, h, at, self.cfg.cpus)
    }
    /// Publish an IN record. Preserve the returned handle even if the
    /// callback migrates to another core or finishes out of order.
    pub fn begin_callback(
        &mut self,
        h: &(impl Barrier + ?Sized),
        cpu: u8,
        time: u64,
        driver: u64,
        device: u64,
        event: i32,
    ) -> Result<Callback> {
        self.require(State::Running)?;
        let (i, array) = self.suspend_ring()?;
        if device == 0 {
            return Err(Invalid::Record.into());
        }
        let at = self.record(
            h,
            cpu,
            time,
            Event::Suspend {
                action: driver,
                device,
                flag: IN,
                event,
                delta: 0,
            },
        )?;
        Ok(Callback {
            base: self.regions[i].memory.bus_addr(),
            sequence: self.suspend_count,
            index: ((at - array.offset) / usize::from(array.stride)) as u16,
            entry: Entry {
                time,
                action: driver,
                device,
                flag: IN,
                event,
                cpu,
                delta: 0,
            },
        })
    }
    /// Complete the original record in place. Reject an overwritten slot
    /// even when another core logged an identical event there.
    pub fn end_callback(
        &mut self,
        h: &(impl Barrier + ?Sized),
        callback: Callback,
        time: u64,
    ) -> Result<u64> {
        self.require(State::Running)?;
        let (i, array) = self.suspend_ring()?;
        let d = &mut self.regions[i].memory;
        if d.bus_addr() != callback.base
            || self.suspend_count.wrapping_sub(callback.sequence) >= u64::from(array.depth)
        {
            return Err(Fault::Changed.into());
        }
        let at = array.address(0, callback.index).ok_or(Invalid::Record)?;
        if sample(d, h, at, self.cfg.cpus)? != callback.entry {
            return Err(Fault::Changed.into());
        }
        let delta = callback.finish(time)?;
        d.write_u16_le(at + 34, (delta >> 32) as u16);
        d.write_u32_le(at + 36, delta as u32);
        d.sync_for_device(at + 34, 6);
        h.fence(Fence::DmaWrite);
        Ok(delta)
    }

    /// Reconstruct an action ending at `last` from the firmware indices.
    /// Supply its preceding marker and ensure the interval fits in one
    /// ring. Complete the callbacks first when measuring a live system.
    pub fn suspend_timing(
        &self,
        h: &(impl Barrier + ?Sized),
        first: u16,
        last: u16,
    ) -> Result<Timing> {
        let (i, array) = self.suspend_ring()?;
        let count = span(array.depth, first, last).ok_or(Invalid::Record)?;
        let read = |index| {
            let at = array.address(0, index).ok_or(Invalid::Record)?;
            sample(&self.regions[i].memory, h, at, self.cfg.cpus)
        };
        let start = read(first)?;
        let end = read(last)?;
        if end.flag != OUT {
            return Err(Invalid::Record.into());
        }
        let mut nanos = 0;
        if count == 1 {
            nanos = end.time.checked_sub(start.time).ok_or(Invalid::Record)?;
        } else {
            let mut index = first;
            for _ in 1..count {
                index = if index + 1 == array.depth {
                    0
                } else {
                    index + 1
                };
                let call = read(index)?;
                if call.flag != IN {
                    return Err(Invalid::Record.into());
                }
                // Fewer than 2^16 records, each delta is 48 bits.
                nanos += call.delta;
            }
        }
        Ok(Timing {
            callbacks: count - 1,
            nanos,
        })
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn suspend_interval_bounds() {
        let depth: u16 = kani::any();
        let a: u16 = kani::any();
        let b: u16 = kani::any();
        if let Some(count) = span(depth, a, b) {
            assert!(count > 0 && count < depth && a < depth && b < depth);
            let end = u32::from(a) + u32::from(count);
            assert!(end == u32::from(b) || end == u32::from(b) + u32::from(depth));
            let callback_delta: u64 = kani::any();
            kani::assume(callback_delta < 1 << 48);
            assert!(callback_delta.checked_mul(u64::from(count - 1)).is_some());
        } else {
            assert!(a >= depth || b >= depth || a == b);
        }
    }
}
