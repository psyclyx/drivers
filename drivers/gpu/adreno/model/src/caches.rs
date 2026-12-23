//! The caches between the shader core, the render backend and memory. Both
//! are indexed by *device virtual* address, so what they hold outlives a
//! table switch, and neither writes anything back until told to. The switch
//! itself tells the colour cache to.

use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug)]
struct Word {
    value: u32,
    dirty: bool,
}

/// One cache, in dwords.
#[derive(Debug, Default)]
pub(crate) struct Cache {
    words: BTreeMap<u64, Word>,
}

impl Cache {
    pub(crate) fn get(&self, iova: u64) -> Option<u32> {
        self.words.get(&iova).map(|w| w.value)
    }
    pub(crate) fn fill(&mut self, iova: u64, value: u32) {
        let dirty = false;
        self.words.entry(iova).or_insert(Word { value, dirty });
    }
    pub(crate) fn store(&mut self, iova: u64, value: u32) {
        let dirty = true;
        self.words.insert(iova, Word { value, dirty });
    }
    /// Everything memory does not have yet, in address order.
    pub(crate) fn unwritten(&self) -> Vec<(u64, u32)> {
        let dirty = self.words.iter().filter(|(_, w)| w.dirty);
        dirty.map(|(at, w)| (*at, w.value)).collect()
    }
    pub(crate) fn dirty(&self) -> bool {
        self.words.values().any(|w| w.dirty)
    }
    pub(crate) fn clean(&mut self) {
        self.words.values_mut().for_each(|w| w.dirty = false);
    }
    /// Drop everything, written or not.
    pub(crate) fn clear(&mut self) {
        self.words.clear();
    }
    pub(crate) fn is_empty(&self) -> bool {
        self.words.is_empty()
    }
}
