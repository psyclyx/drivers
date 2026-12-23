//! Firmware images: a parser of the model's own, so that a loader's mistakes
//! do not cancel out, and a builder of synthetic images.
//!
//! linux: panthor_fw_load(), kbase_csf_firmware_load_init()

/// First word of an image.
pub const MAGIC: u32 = 0xc3f1_3a6e;

/// Section flags.
pub mod flags {
    /// Readable by the MCU.
    pub const READ: u32 = 1 << 0;
    /// Writable.
    pub const WRITE: u32 = 1 << 1;
    /// Executable.
    pub const EXEC: u32 = 1 << 2;
    /// The cache mode, two bits.
    pub const CACHE_MASK: u32 = 3 << 3;
    /// Cache mode 1: cached. All others are uncached on this chip.
    pub const CACHED: u32 = 1 << 3;
    /// Cache mode 3.
    pub const CACHED_COHERENT: u32 = 3 << 3;
    /// For protected mode only.
    pub const PROTECTED: u32 = 1 << 5;
    /// Shared with the host.
    pub const SHARED: u32 = 1 << 30;
    /// Bytes without file contents are zero.
    pub const ZERO: u32 = 1 << 31;
}

/// A section.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Section {
    /// See [`flags`].
    pub flags: u32,
    /// First MCU address.
    pub start: u32,
    /// End, exclusive.
    pub end: u32,
    /// File contents, from `start` on.
    pub data: Vec<u8>,
}

/// A parsed image.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Image {
    /// Minor and major version of the format.
    pub format: (u8, u8),
    /// The header's version hash.
    pub version: u32,
    /// In file order.
    pub sections: Vec<Section>,
    /// Type and size of the entries that are not sections.
    pub others: Vec<(u8, u8)>,
}

fn word(bytes: &[u8], at: usize) -> Result<u32, String> {
    let b = bytes
        .get(at..at + 4)
        .ok_or_else(|| format!("truncated at {at:#x}"))?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

impl Image {
    /// Parse, or say what is wrong.
    pub fn parse(file: &[u8]) -> Result<Self, String> {
        if word(file, 0)? != MAGIC {
            return Err("bad magic".into());
        }
        let format = word(file, 4)?;
        let (minor, major) = (format as u8, (format >> 8) as u8);
        if major != 0 {
            return Err(format!("format {major}.{minor}"));
        }
        let version = word(file, 8)?;
        let end = word(file, 0x10)? as usize;
        let (mut at, mut sections, mut others) = (0x14, Vec::new(), Vec::new());
        while at < end {
            let header = word(file, at)?;
            let (kind, size) = (header as u8, (header >> 8) as u8);
            if size < 4 || !size.is_multiple_of(4) || at + usize::from(size) > end {
                return Err(format!("entry at {at:#x} has size {size}"));
            }
            match kind {
                0 => {
                    let s = Self::section(file, at, usize::from(size))?;
                    // An empty one is in order, and nothing to load.
                    // linux: panthor_fw_load_section_entry()
                    if s.end > s.start {
                        sections.push(s);
                    }
                }
                1..=4 | 6..=9 => others.push((kind, size)),
                _ if header >> 31 == 1 => others.push((kind, size)),
                _ => return Err(format!("unknown entry {kind} at {at:#x}")),
            }
            at += usize::from(size);
        }
        let image = Self {
            format: (minor, major),
            version,
            sections,
            others,
        };
        if image.shared().is_none() {
            return Err("no shared section at 0x04000000".into());
        }
        Ok(image)
    }

    fn section(file: &[u8], at: usize, size: usize) -> Result<Section, String> {
        if size < 0x18 {
            return Err(format!("section at {at:#x} is short"));
        }
        let [flags, start, end, from, to] =
            [4, 8, 12, 16, 20].map(|o| word(file, at + o).unwrap_or_default());
        if start > end || (start | end) & 0xfff != 0 {
            return Err(format!("section {start:#x}..{end:#x}"));
        }
        let data = file
            .get(from as usize..to as usize)
            .ok_or_else(|| format!("section {start:#x}: data {from:#x}..{to:#x}"))?;
        if data.len() > (end - start) as usize {
            return Err(format!("section {start:#x}: too much data"));
        }
        Ok(Section {
            flags,
            start,
            end,
            data: data.to_vec(),
        })
    }

    /// The section shared with the host.
    #[must_use]
    pub fn shared(&self) -> Option<&Section> {
        self.sections
            .iter()
            .find(|s| s.start == 0x0400_0000 && s.flags & flags::SHARED != 0)
    }
}

/// Builds an image with the layout of a real one. Sizes are smaller, and
/// the "code" is a pattern.
#[derive(Clone, Debug)]
pub struct Builder {
    /// Group slots.
    pub groups: u32,
    /// Queues per group.
    pub queues: u32,
    /// Interface version, in `GLB_VERSION`'s format.
    pub version: u32,
    /// More entries, header word included, placed after the sections.
    pub entries: Vec<Vec<u32>>,
}

impl Default for Builder {
    fn default() -> Self {
        Self {
            groups: 8,
            queues: 8,
            version: 0x0208_0000,
            entries: vec![
                // A configuration option, and an unknown optional entry.
                vec![
                    1 | 32 << 8 | 1 << 30 | 1 << 31,
                    0x0041_10bc,
                    0,
                    3,
                    0x2067_6f4c,
                    0x6272_6576,
                    0x7469_736f,
                    0x79,
                ],
                vec![5 | 8 << 8 | 1 << 31, 0],
            ],
        }
    }
}

impl Builder {
    /// The shared section's preset control blocks.
    fn interface(&self) -> Vec<u8> {
        let mut words = vec![0_u32; 0x2000 / 4];
        let mut put = |at: u32, v: u32| words[at as usize / 4] = v;
        let group_stride = 0x40 + 12 * self.queues;
        put(0x08, 0x0400_2000);
        put(0x0c, 0x0400_6000);
        put(0x10, self.groups);
        put(0x14, group_stride);
        put(0x1c, 0x71);
        for g in 0..self.groups {
            let group = 0x1000 + g * group_stride;
            put(group + 4, 0x0400_3000 + g * 0x80);
            put(group + 8, 0x0400_7000 + g * 0x40);
            put(group + 0x14, self.queues);
            put(group + 0x18, 12);
            for q in 0..self.queues {
                let stream = group + 0x40 + q * 12;
                let n = g * self.queues + q;
                put(stream + 4, 0x0400_8000 + n * 0x80);
                put(stream + 8, 0x0400_c000 + n * 0x100);
            }
        }
        words.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    /// The image.
    #[must_use]
    pub fn build(&self) -> Vec<u8> {
        use flags::{CACHED, CACHED_COHERENT, EXEC, PROTECTED, READ, SHARED, WRITE, ZERO};
        let pattern = |seed: u32, len: u32| -> Vec<u8> {
            (0..len / 4)
                .flat_map(|i| (seed ^ i.wrapping_mul(0x9e37_79b9)).to_le_bytes())
                .collect()
        };
        let vectors = pattern(0xea00_0000, 0x80);
        let initial = pattern(0xda7a_0000, 0x1400);
        let outputs = 0xc000 + self.groups * self.queues * 0x100;
        let shared = (0x0400_0000 + outputs).next_multiple_of(0x1000);
        let sections: [(u32, u32, u32, Vec<u8>); 7] = [
            (READ | CACHED, 0x0040_0000, 0x0040_2000, vectors.clone()),
            (
                READ | CACHED,
                0x0041_0000,
                0x0041_2000,
                pattern(0xc0f6, 0x1100),
            ),
            (READ | CACHED, 0, 0x2000, vectors),
            (
                READ | EXEC | CACHED,
                0x0080_0000,
                0x0080_4000,
                pattern(0xc0de, 0x3a00),
            ),
            (
                READ | WRITE | CACHED | ZERO,
                0x0200_0000,
                0x0200_4000,
                initial,
            ),
            (
                READ | WRITE | CACHED | PROTECTED,
                0x0300_0000,
                0x0300_2000,
                Vec::new(),
            ),
            (
                READ | WRITE | CACHED_COHERENT | SHARED | ZERO,
                0x0400_0000,
                shared,
                self.interface(),
            ),
        ];

        let entries: usize = self.entries.iter().map(|e| e.len() * 4).sum();
        let end = 0x14 + sections.len() * 32 + entries;
        let mut words = vec![MAGIC, 3, self.version, 0, end as u32];
        let mut data: Vec<u8> = Vec::new();
        for (index, (flags, start, stop, bytes)) in sections.iter().enumerate() {
            let from = end + data.len();
            data.extend(bytes);
            let range = [from as u32, (end + data.len()) as u32];
            words.extend([32 << 8, *flags, *start, *stop, range[0], range[1]]);
            // An empty name and `virtual_exe_start` behind it.
            words.extend([0, index as u32]);
        }
        words.extend(self.entries.iter().flatten());
        let mut file: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        file.extend(data);
        file
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn damaged_images_never_panic(at in 0_usize..0x180, v: u32) {
            let mut file = Builder::default().build();
            file[at..at + 4].copy_from_slice(&v.to_le_bytes());
            let _ = Image::parse(&file);
        }
    }

    #[test]
    fn a_built_image_parses() {
        let image = Image::parse(&Builder::default().build()).unwrap();
        assert_eq!(image.sections.len(), 7);
        assert_eq!(image.others, [(1, 32), (5, 8)]);
        assert_eq!(image.version, 0x0208_0000);
        assert_eq!(image.sections[0].data, image.sections[2].data);
    }

    #[test]
    fn damage_is_noticed() {
        let good = Builder::default().build();
        let bad = |at: usize, v: u32| {
            let mut file = good.clone();
            file[at..at + 4].copy_from_slice(&v.to_le_bytes());
            Image::parse(&file)
        };
        assert!(bad(0, 0).is_err());
        assert!(bad(4, 0x0103).is_err());
        assert!(bad(0x14, 0x0000_2005).is_err(), "unknown and not optional");
        assert!(bad(0x14, 0x0000_0000).is_err(), "no size");
        assert!(bad(0x1c, 0x0040_0010).is_err(), "not on a page");
        assert!(bad(0x28, u32::MAX).is_err(), "data outside the file");
        assert!(bad(0x20, 0x0040_0000).is_err(), "empty");
        assert!(Image::parse(&good[..0x100]).is_err());
    }
}
