//! The GPU's caches in front of memory that is not coherent with them.
//!
//! Streams and shaders go through the load-store caches (LSC) and L2, the
//! MCU and the page table walker through L2 alone. Lines never leave by
//! themselves, so a missing flush always shows.

use crate::violation::Violation;
use hw::BusAddr;
use mali_csf::regs::command;
use sim::Bus;
use std::collections::{BTreeMap, btree_map::Entry};

pub(crate) const LINE: u64 = 64;

type Bytes = [u8; LINE as usize];

struct Line {
    data: Bytes,
    /// Memory when the line was filled.
    origin: Bytes,
    dirty: bool,
}

/// Who accesses memory.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Unit {
    /// Firmware and page table walker.
    Mcu,
    /// Command streams.
    Stream,
    /// Shader cores and the tiler.
    Core,
}

/// The bus refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BusFault;

#[derive(Default)]
pub(crate) struct Caches {
    l2: BTreeMap<u64, Line>,
    lsc: BTreeMap<u64, Line>,
    pub(crate) log: Vec<Violation>,
}

/// The parts of a range in each line: line address, offset in it, length.
fn pieces(pa: u64, len: usize) -> impl Iterator<Item = (u64, usize, usize)> {
    let end = pa + len as u64;
    let mut at = pa;
    std::iter::from_fn(move || {
        (at < end).then(|| {
            let line = at & !(LINE - 1);
            let stop = end.min(line + LINE);
            let piece = (line, (at - line) as usize, (stop - at) as usize);
            at = stop;
            piece
        })
    })
}

fn load(bus: &Bus, line: u64) -> Result<Bytes, BusFault> {
    let mut data = [0; LINE as usize];
    bus.try_read(BusAddr(line), &mut data)
        .map_err(|_| BusFault)?;
    Ok(data)
}

impl Caches {
    pub(crate) fn note(&mut self, v: Violation) {
        if !self.log.contains(&v) {
            self.log.push(v);
        }
    }

    fn fill(&mut self, bus: &Bus, unit: Unit, line: u64) -> Result<&mut Line, BusFault> {
        let l2 = match self.l2.entry(line) {
            Entry::Occupied(e) => e.into_mut(),
            Entry::Vacant(e) => {
                let data = load(bus, line)?;
                e.insert(Line {
                    data,
                    origin: data,
                    dirty: false,
                })
            }
        };
        Ok(match unit {
            Unit::Mcu => l2,
            Unit::Stream | Unit::Core => self.lsc.entry(line).or_insert_with(|| Line {
                data: l2.data,
                origin: l2.origin,
                dirty: false,
            }),
        })
    }

    pub(crate) fn read(
        &mut self,
        bus: &Bus,
        unit: Unit,
        cached: bool,
        pa: u64,
        dst: &mut [u8],
    ) -> Result<(), BusFault> {
        let mut done = 0;
        for (line, at, len) in pieces(pa, dst.len()) {
            let memory = load(bus, line)?;
            let here = line + at as u64;
            if bus.unclean(BusAddr(here), len) {
                self.note(Violation::Unclean(here));
            }
            let dst = &mut dst[done..done + len];
            if cached {
                let entry = self.fill(bus, unit, line)?;
                dst.copy_from_slice(&entry.data[at..at + len]);
                let stale = !entry.dirty && dst != &memory[at..at + len];
                if stale && !self.dirty_line(line) {
                    self.note(Violation::StaleLine(here));
                }
            } else {
                self.check_alias(line, at, len, &memory);
                dst.copy_from_slice(&memory[at..at + len]);
            }
            done += len;
        }
        Ok(())
    }

    pub(crate) fn write(
        &mut self,
        bus: &mut Bus,
        unit: Unit,
        cached: bool,
        pa: u64,
        src: &[u8],
    ) -> Result<(), BusFault> {
        let mut done = 0;
        for (line, at, len) in pieces(pa, src.len()) {
            let src = &src[done..done + len];
            if cached {
                let entry = self.fill(bus, unit, line)?;
                entry.data[at..at + len].copy_from_slice(src);
                entry.dirty = true;
            } else {
                let memory = load(bus, line)?;
                self.check_alias(line, at, len, &memory);
                bus.try_write(BusAddr(line + at as u64), src)
                    .map_err(|_| BusFault)?;
            }
            done += len;
        }
        Ok(())
    }

    /// An uncached access must not meet a cached copy that differs.
    fn check_alias(&mut self, line: u64, at: usize, len: usize, memory: &Bytes) {
        let range = at..at + len;
        let differs = [&self.lsc, &self.l2]
            .iter()
            .filter_map(|c| c.get(&line))
            .any(|l| l.data[range.clone()] != memory[range.clone()]);
        if differs {
            self.note(Violation::MixedCacheability(line + at as u64));
        }
    }

    fn dirty_line(&self, line: u64) -> bool {
        [&self.lsc, &self.l2]
            .iter()
            .any(|c| c.get(&line).is_some_and(|l| l.dirty))
    }

    /// The first dirty line that overlaps the range.
    pub(crate) fn dirty(&self, pa: u64, len: usize) -> Option<u64> {
        pieces(pa, len)
            .map(|(line, _, _)| line)
            .find(|line| self.dirty_line(*line))
    }

    /// Carry out a flush: the payload of `command::flush_caches`.
    pub(crate) fn flush(&mut self, bus: &mut Bus, payload: u32) {
        let (l2, lsc) = (payload & 0xf, payload >> 4 & 0xf);
        if lsc & command::CACHE_CLEAN != 0 {
            for (at, line) in &mut self.lsc {
                if core::mem::take(&mut line.dirty) {
                    // L2 holds every line LSC does, unless it was dropped
                    // under it.
                    let below = self.l2.entry(*at).or_insert(Line {
                        data: line.data,
                        origin: line.origin,
                        dirty: true,
                    });
                    below.data = line.data;
                    below.dirty = true;
                }
            }
        }
        if lsc & command::CACHE_INV != 0 {
            self.lsc.clear();
        }
        if l2 & command::CACHE_CLEAN != 0 {
            let mut over = Vec::new();
            for (at, line) in self.l2.iter_mut().filter(|(_, l)| l.dirty) {
                line.dirty = false;
                let newer = load(bus, *at) != Ok(line.origin);
                if newer || bus.unclean(BusAddr(*at), LINE as usize) {
                    over.push(Violation::WritebackOverCpu(*at));
                }
                line.origin = line.data;
                // Memory that is gone takes no write.
                let _ = bus.try_write(BusAddr(*at), &line.data);
            }
            for v in over {
                self.note(v);
            }
        }
        if l2 & command::CACHE_INV != 0 {
            self.l2.clear();
        }
    }

    /// Lose everything. Returns the first dirty line and their number.
    pub(crate) fn power_off(&mut self) -> Option<(u64, usize)> {
        let mut dirty: Vec<u64> = [&self.lsc, &self.l2]
            .iter()
            .flat_map(|c| c.iter().filter(|(_, l)| l.dirty).map(|(at, _)| *at))
            .collect();
        dirty.sort_unstable();
        dirty.dedup();
        self.lsc.clear();
        self.l2.clear();
        dirty.first().map(|first| (*first, dirty.len()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const CLEAN_INV: u32 = 0x33;

    fn bus() -> (Bus, u64) {
        let mut bus = Bus::new(BusAddr(0x1000));
        let pa = bus.alloc(4096, 4096).0;
        (bus, pa)
    }

    #[test]
    fn writes_need_both_levels_flushed() {
        let (mut bus, pa) = bus();
        let mut c = Caches::default();
        c.write(&mut bus, Unit::Stream, true, pa + 60, &[1; 8])
            .unwrap();
        assert_eq!(bus.read_u32_le(BusAddr(pa + 60)), 0);
        c.flush(&mut bus, 0x01);
        assert_eq!(bus.read_u32_le(BusAddr(pa + 60)), 0, "still in LSC");
        assert_eq!(c.dirty(pa, 4096), Some(pa));
        c.flush(&mut bus, 0x11);
        assert_eq!(bus.read_u32_le(BusAddr(pa + 60)), 0x0101_0101);
        assert_eq!(c.dirty(pa, 4096), None);
        assert_eq!(c.log, []);
    }

    #[test]
    fn stale_lines_are_noticed_until_invalidated() {
        let (mut bus, pa) = bus();
        let mut c = Caches::default();
        let mut b = [0; 4];
        c.read(&bus, Unit::Stream, true, pa, &mut b).unwrap();
        bus.write_u32_le(BusAddr(pa), 5);
        c.read(&bus, Unit::Stream, true, pa, &mut b).unwrap();
        assert_eq!(b, [0; 4]);
        assert_eq!(c.log, [Violation::StaleLine(pa)]);
        c.flush(&mut bus, CLEAN_INV);
        c.read(&bus, Unit::Stream, true, pa, &mut b).unwrap();
        assert_eq!(b, [5, 0, 0, 0]);
    }

    #[test]
    fn a_late_write_back_destroys_newer_contents() {
        let (mut bus, pa) = bus();
        let mut c = Caches::default();
        c.write(&mut bus, Unit::Mcu, true, pa, &[1; 4]).unwrap();
        bus.write_u32_le(BusAddr(pa + 32), 7);
        c.flush(&mut bus, CLEAN_INV);
        assert_eq!(c.log, [Violation::WritebackOverCpu(pa)]);
        assert_eq!(bus.read_u32_le(BusAddr(pa + 32)), 0);
    }

    #[test]
    fn mixed_attributes_are_noticed() {
        let (mut bus, pa) = bus();
        let mut c = Caches::default();
        c.write(&mut bus, Unit::Mcu, true, pa, &[1; 4]).unwrap();
        c.read(&bus, Unit::Mcu, false, pa, &mut [0; 4]).unwrap();
        assert_eq!(c.log, [Violation::MixedCacheability(pa)]);
        assert_eq!(c.power_off(), Some((pa, 1)));
    }

    proptest! {
        /// Whatever is flushed when, streams read back what they wrote, and
        /// after a last flush memory has it.
        #[test]
        fn caches_are_invisible_to_their_own_side(
            ops in proptest::collection::vec((0_u64..500, 1_usize..12, any::<u8>(), 0_u32..0x100), 1..60),
        ) {
            let (mut bus, pa) = bus();
            let mut c = Caches::default();
            let mut flat = vec![0_u8; 512];
            for (at, len, value, flush) in ops {
                c.write(&mut bus, Unit::Stream, true, pa + at, &vec![value; len]).unwrap();
                flat[at as usize..at as usize + len].fill(value);
                // Dropping without cleaning loses data by design.
                let cleans = flush & 0x11 == 0x11;
                if cleans {
                    c.flush(&mut bus, flush);
                }
                let mut seen = vec![0; 512];
                c.read(&bus, Unit::Stream, true, pa, &mut seen).unwrap();
                prop_assert_eq!(&seen, &flat);
            }
            c.flush(&mut bus, CLEAN_INV);
            prop_assert_eq!(&bus.region(BusAddr(pa))[..512], &flat[..]);
            prop_assert_eq!(&c.log, &[]);
        }
    }
}
