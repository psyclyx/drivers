//! An optional CPU data cache in front of bus memory.
//!
//! Without it the simulated CPU and the device share one copy of memory, as
//! on a coherent system, and `sync_for_*` only leave a trace. With it
//! ([`Bus::set_cpu_cache`]) [`SimDma`](crate::SimDma) reads and writes go
//! through write-back cache lines, and the two views differ until the driver
//! says otherwise:
//!
//! * a CPU write reaches the device at `sync_for_device`, a whole line at a
//!   time, so a line both sides write loses one of the writes;
//! * a CPU read returns the line as first fetched until `sync_for_cpu`.
//!   A line that was not written is then dropped. A written line that lies
//!   wholly inside the range is dropped with the CPU's writes; one that
//!   straddles its edge is written back first (Linux's arm64
//!   `dcache_inval_poc`).
//!
//! Lines never leave the cache by themselves. A model asks
//! [`Bus::unclean`] whether what it is about to read is still in the cache.

use super::{Bus, BusAddr};
use std::collections::BTreeMap;

struct Line {
    data: Vec<u8>,
    /// Which bytes the CPU wrote since the line was last clean.
    written: Vec<bool>,
}

impl Line {
    fn dirty(&self) -> bool {
        self.written.contains(&true)
    }
}

/// Lines by region base and line number within the region.
pub(super) struct CpuCache {
    bytes: usize,
    lines: BTreeMap<(u64, usize), Line>,
}

impl Bus {
    /// Put a write-back CPU cache with lines of `line` bytes (a power of
    /// two) in front of memory. It starts empty.
    pub fn set_cpu_cache(&mut self, line: usize) {
        assert!(line.is_power_of_two());
        self.cache = Some(CpuCache {
            bytes: line,
            lines: BTreeMap::new(),
        });
    }

    /// Has the CPU written any byte of this physical range without
    /// `sync_for_device`? Always `false` without a CPU cache.
    #[must_use]
    pub fn unclean(&self, addr: BusAddr, len: usize) -> bool {
        let Some(cache) = &self.cache else {
            return false;
        };
        let Some((&base, _)) = self.regions.range(..=addr.0).next_back() else {
            return false;
        };
        let start = (addr.0 - base) as usize;
        let mut lines = cache
            .lines
            .range((base, start / cache.bytes)..=(base, (start + len) / cache.bytes));
        lines.any(|(&(_, n), line)| {
            let at = n * cache.bytes;
            let bytes = line.written.iter().enumerate();
            bytes
                .filter(|(_, w)| **w)
                .any(|(i, _)| (start..start + len).contains(&(at + i)))
        })
    }

    /// The parts of `offset..offset + len` in each line of the region.
    fn pieces(
        line: usize,
        offset: usize,
        len: usize,
    ) -> impl Iterator<Item = (usize, usize, usize)> {
        let end = offset + len;
        let mut at = offset;
        std::iter::from_fn(move || {
            (at < end).then(|| {
                let n = at / line;
                let stop = end.min((n + 1) * line);
                let piece = (n, at - n * line, stop - at);
                at = stop;
                piece
            })
        })
    }

    fn line(&mut self, base: u64, n: usize) -> &mut Line {
        let region = &self.regions[&base];
        let cache = self.cache.as_mut().expect("checked by the caller");
        let bytes = cache.bytes;
        cache.lines.entry((base, n)).or_insert_with(|| {
            let start = n * bytes;
            let data = region[start..region.len().min(start + bytes)].to_vec();
            Line {
                written: vec![false; data.len()],
                data,
            }
        })
    }

    fn write_back(&mut self, base: u64, n: usize) {
        let cache = self.cache.as_mut().expect("checked by the caller");
        let bytes = cache.bytes;
        if let Some(line) = cache.lines.get_mut(&(base, n)).filter(|l| l.dirty()) {
            line.written.fill(false);
            let region = self.regions.get_mut(&base).expect("lines are of regions");
            region[n * bytes..n * bytes + line.data.len()].copy_from_slice(&line.data);
        }
    }

    pub(super) fn cpu_read(&mut self, base: BusAddr, offset: usize, dst: &mut [u8]) {
        let Some(bytes) = self.cache.as_ref().map(|c| c.bytes) else {
            dst.copy_from_slice(&self.region(base)[offset..offset + dst.len()]);
            return;
        };
        let mut done = 0;
        for (n, at, len) in Self::pieces(bytes, offset, dst.len()) {
            dst[done..done + len].copy_from_slice(&self.line(base.0, n).data[at..at + len]);
            done += len;
        }
    }

    pub(super) fn cpu_write(&mut self, base: BusAddr, offset: usize, src: &[u8]) {
        let Some(bytes) = self.cache.as_ref().map(|c| c.bytes) else {
            self.region_mut(base)[offset..offset + src.len()].copy_from_slice(src);
            return;
        };
        let mut done = 0;
        for (n, at, len) in Self::pieces(bytes, offset, src.len()) {
            let line = self.line(base.0, n);
            line.data[at..at + len].copy_from_slice(&src[done..done + len]);
            line.written[at..at + len].fill(true);
            done += len;
        }
    }

    pub(super) fn cpu_zero(&mut self, base: BusAddr, offset: usize, len: usize) {
        if self.cache.is_none() {
            self.region_mut(base)[offset..offset + len].fill(0);
        } else {
            self.cpu_write(base, offset, &vec![0; len]);
        }
    }

    pub(super) fn cpu_clean(&mut self, base: BusAddr, offset: usize, len: usize) {
        if let Some(bytes) = self.cache.as_ref().map(|c| c.bytes) {
            for (n, _, _) in Self::pieces(bytes, offset, len) {
                self.write_back(base.0, n);
            }
        }
    }

    pub(super) fn cpu_invalidate(&mut self, base: BusAddr, offset: usize, len: usize) {
        if let Some(bytes) = self.cache.as_ref().map(|c| c.bytes) {
            for (n, _, piece) in Self::pieces(bytes, offset, len) {
                if piece < bytes {
                    self.write_back(base.0, n);
                }
                if let Some(cache) = &mut self.cache {
                    cache.lines.remove(&(base.0, n));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::{DMA_BASE, DmaBuffer, FlatRegs, Sim};

    fn sim() -> Sim<FlatRegs> {
        let sim = Sim::new(FlatRegs::new(4), DMA_BASE);
        sim.with_bus(|b| b.set_cpu_cache(64));
        sim
    }

    #[test]
    fn a_write_is_private_until_cleaned() {
        let sim = sim();
        let mut d = sim.alloc(256, 64);
        let at = d.bus_addr();
        d.write_u32_le(60, 7);
        d.write_u32_le(64, 8);
        assert_eq!(sim.with_bus(|b| b.read_u32_le(at.offset(60))), 0);
        assert!(sim.with_bus(|b| b.unclean(at.offset(60), 4)));
        assert!(!sim.with_bus(|b| b.unclean(at.offset(56), 4)));
        d.sync_for_device(60, 4);
        assert_eq!(sim.with_bus(|b| b.read_u32_le(at.offset(60))), 7);
        assert!(sim.with_bus(|b| b.unclean(at, 256)));
        d.sync_for_device(0, 256);
        assert!(!sim.with_bus(|b| b.unclean(at, 256)));
        assert_eq!(sim.with_bus(|b| b.read_u32_le(at.offset(64))), 8);
    }

    #[test]
    fn a_read_is_stale_until_invalidated() {
        let sim = sim();
        let d = sim.alloc(64, 64);
        assert_eq!(d.read_u32_le(4), 0);
        sim.with_bus(|b| b.write_u32_le(d.bus_addr().offset(4), 9));
        assert_eq!(d.read_u32_le(4), 0);
        d.sync_for_cpu(4, 4);
        assert_eq!(d.read_u32_le(4), 9);
    }

    #[test]
    fn a_shared_line_loses_the_device_write() {
        let sim = sim();
        let mut d = sim.alloc(64, 64);
        d.write_u32_le(0, 1);
        sim.with_bus(|b| b.write_u32_le(d.bus_addr().offset(4), 9));
        d.sync_for_device(0, 4);
        assert_eq!(sim.with_bus(|b| b.read_u32_le(d.bus_addr().offset(4))), 0);
    }
}
