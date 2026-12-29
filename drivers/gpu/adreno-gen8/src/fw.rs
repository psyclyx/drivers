//! The GMU's firmware image (`gen80200_gmu.bin`): a list of blocks
//! (`struct gmu_block_header`), some with data, some that only ask for
//! memory or give a version (`gen8_gmu_parse_fw()`, `gen8_gmu_load_fw()`).
//!
//! The image is not signed. Whoever can write the file runs code on the GMU.
use crate::{Invalid, Result};

/// Bytes of a block's header.
const HEADER: usize = 16;

/// Instruction memory, in the GMU's address space.
pub const ITCM: Range = Range::new(0, 0x4000);
/// Data memory.
pub const DTCM: Range = Range::new(0x1000_4000, 0x4000);
/// Main memory the GMU caches.
pub const CACHED: Range = Range::new(0x4000, 0x00ff_c000);
/// Main memory it does not cache.
pub const UNCACHED: Range = Range::new(0x6000_0000, 0x2000_0000);
/// More of that.
pub const UNCACHED_MORE: Range = Range::new(0xc000_0000, 0x2000_0000);

/// A range of the GMU's address space (`gen8_gmu_vma`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Range {
    /// First byte.
    pub va: u32,
    /// Bytes.
    pub len: u32,
}

impl Range {
    /// A range.
    #[must_use]
    pub const fn new(va: u32, len: u32) -> Self {
        Self { va, len }
    }
    /// Is `inner` inside?
    #[must_use]
    pub const fn contains(self, inner: Self) -> bool {
        inner.va >= self.va && inner.len <= self.len && inner.va - self.va <= self.len - inner.len
    }
}

/// `GMU_FIELD_*`.
const PREALLOC: u32 = 1;
const VERSION_CORE: u32 = 2;
const VERSION_HFI: u32 = 6;
const PREALLOC_PERSISTENT: u32 = 7;

/// One block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block<'a> {
    /// Bytes to put at `va`.
    Data {
        /// Where, in the GMU's space.
        va: u32,
        /// What. Whole words.
        bytes: &'a [u8],
    },
    /// The firmware wants memory here.
    Memory(Range),
    /// A version: core, its variant, power, its variant, messages.
    Version {
        /// Which of the five, from 0.
        part: u8,
        /// Its value.
        value: u32,
    },
    /// Something for later kernels.
    Other,
}

/// `struct gmu_core_device::ver`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Versions {
    /// Core firmware, variant, power firmware, variant, message protocol.
    pub parts: [u32; 5],
}

impl Versions {
    /// Minor version of the message protocol. Newer than 4 answers with an
    /// error code beside the result (`GMU_VER_MINOR()`).
    #[must_use]
    pub const fn hfi_minor(&self) -> u32 {
        self.parts[4] >> 16 & 0xfff
    }
}

/// A checked image: every block is whole, and lies where the GMU has an
/// address for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image<'a> {
    file: &'a [u8],
}

impl<'a> Image<'a> {
    /// Check a file.
    pub fn parse(file: &'a [u8]) -> Result<Self> {
        let mut at = 0;
        let mut code = false;
        while at < file.len() {
            let bad = Invalid::Firmware { at };
            let (block, next) = step(file, at).ok_or(bad)?;
            match block {
                Block::Data { va, bytes } => {
                    let range = Range::new(va, bytes.len() as u32);
                    let known = [ITCM, DTCM, CACHED, UNCACHED, UNCACHED_MORE];
                    if !known.iter().any(|r| r.contains(range)) || !va.is_multiple_of(4) {
                        return Err(bad.into());
                    }
                    code |= ITCM.contains(range);
                }
                // Memory elsewhere belongs to a range Linux leaves alone
                // (`gmu_core_process_prealloc()`).
                Block::Memory(range)
                    if range.len == 0 || range.va.checked_add(range.len).is_none() =>
                {
                    return Err(bad.into());
                }
                _ => {}
            }
            at = next;
        }
        // Something has to be there when the processor leaves reset.
        if !code {
            return Err(Invalid::Firmware { at }.into());
        }
        Ok(Self { file })
    }

    /// Its blocks, in order.
    pub fn blocks(&self) -> impl Iterator<Item = Block<'a>> + 'a {
        let file = self.file;
        let mut at = 0;
        core::iter::from_fn(move || {
            let (block, next) = step(file, at)?;
            at = next;
            Some(block)
        })
    }

    /// Main memory the firmware wants. Back each with zeroed pages. Requests
    /// for its own two memories are left out.
    pub fn regions(&self) -> impl Iterator<Item = Range> + 'a {
        self.blocks().filter_map(|b| match b {
            Block::Memory(r)
                if [CACHED, UNCACHED, UNCACHED_MORE]
                    .iter()
                    .any(|v| v.contains(r)) =>
            {
                Some(r)
            }
            _ => None,
        })
    }

    /// The first page of uncached space above everything the image names,
    /// where the driver's own buffers go.
    #[must_use]
    pub fn free_va(&self) -> u32 {
        self.free_in(UNCACHED)
    }
    /// The same in the cached space.
    pub(crate) fn free_cached_va(&self) -> u32 {
        self.free_in(CACHED)
    }
    fn free_in(&self, space: Range) -> u32 {
        let end = |r: Range| {
            if space.contains(r) { r.va + r.len } else { 0 }
        };
        let used = self.blocks().map(|b| match b {
            Block::Memory(r) => end(r),
            Block::Data { va, bytes } => end(Range::new(va, bytes.len() as u32)),
            _ => 0,
        });
        used.fold(space.va, u32::max).next_multiple_of(0x1000)
    }

    /// The versions it carries. Zero where it carries none; Linux then reads
    /// them from the GMU's memory, which this driver does not need to.
    #[must_use]
    pub fn versions(&self) -> Versions {
        let mut v = Versions::default();
        for b in self.blocks() {
            if let Block::Version { part, value } = b {
                v.parts[usize::from(part)] = value;
            }
        }
        v
    }
}

/// The block at `at` and where the next one starts.
fn step(file: &[u8], at: usize) -> Option<(Block<'_>, usize)> {
    let rest = file.get(at..)?;
    let head = rest.get(..HEADER)?;
    let word = |i: usize| u32::from_le_bytes([head[i], head[i + 1], head[i + 2], head[i + 3]]);
    let (va, size, kind, value) = (word(0), word(4), word(8), word(12));
    let next = at + HEADER;
    if size != 0 {
        let len = size as usize;
        let bytes = rest.get(HEADER..HEADER.checked_add(len)?)?;
        return size
            .is_multiple_of(4)
            .then_some((Block::Data { va, bytes }, next + len));
    }
    let block = match kind {
        PREALLOC | PREALLOC_PERSISTENT => Block::Memory(Range::new(va, value)),
        VERSION_CORE..=VERSION_HFI => Block::Version {
            part: (kind - VERSION_CORE) as u8,
            value,
        },
        _ => Block::Other,
    };
    Some((block, next))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    extern crate std;
    use std::vec::Vec;

    fn block(va: u32, kind: u32, value: u32, data: &[u8]) -> Vec<u8> {
        let mut v: Vec<u8> = [va, data.len() as u32, kind, value]
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .collect();
        v.extend(data);
        v
    }

    #[test]
    fn an_image() {
        let f = [
            block(0, 6, 0x1005_0002, &[]),
            block(0x6000_0000, 1, 0x3000, &[]),
            block(0x1000_4000, 1, 0x4000, &[]),
            block(0x4000, 7, 0x2_0000, &[]),
            block(0, 0, 0, &[1, 2, 3, 4]),
            block(0x6000_0000, 0, 0, &[5; 8]),
        ]
        .concat();
        let i = Image::parse(&f).unwrap();
        assert_eq!(i.versions().hfi_minor(), 5);
        assert_eq!(
            i.regions().collect::<Vec<_>>(),
            [
                Range::new(0x6000_0000, 0x3000),
                Range::new(0x4000, 0x2_0000)
            ]
        );
        assert_eq!(i.free_va(), 0x6000_3000);
        assert_eq!(i.blocks().count(), 6);
    }

    #[test]
    fn what_is_refused() {
        let code = block(0, 0, 0, &[0; 4]);
        let at = |f: &[u8]| Image::parse(f).unwrap_err();
        // Nothing to run.
        assert_eq!(at(&[]), Invalid::Firmware { at: 0 }.into());
        for bad in [
            block(0x5000_0000, 0, 0, &[0; 4]), // no such memory
            block(0x3ffc, 0, 0, &[0; 8]),      // across two memories
            block(2, 0, 0, &[0; 4]),
            block(0, 0, 0, &[0; 3]),
            block(0xffff_f000, 1, 0x2000, &[]),
            code[..12].to_vec(),
            block(0, 0, 0, &[0; 8])[..20].to_vec(),
        ] {
            let f = [code.clone(), bad].concat();
            assert_eq!(at(&f), Invalid::Firmware { at: 20 }.into());
        }
    }

    proptest! {
        #[test]
        fn any_file_parses_or_not(f in proptest::collection::vec(any::<u8>(), 0..200)) {
            if let Ok(i) = Image::parse(&f) {
                prop_assert!(i.blocks().count() * HEADER <= f.len());
            }
        }
    }
}
