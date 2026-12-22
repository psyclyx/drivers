//! The CSF firmware image: a header, then entries, of which the sections are
//! what must be loaded.
//!
//! [`Image::parse`] checks everything once. After that the accessors cannot
//! fail and every range they return lies inside the file.
//!
//! linux: `panthor_fw.c` `panthor_fw_load()`,
//! `panthor_fw_load_section_entry()`; kbase
//! `mali_kbase_csf_firmware.c` `kbase_csf_firmware_load_init()`

/// Where the host interface section must start in the MCU's address space.
/// linux: `CSF_MCU_SHARED_REGION_START`
pub const SHARED_START: u32 = 0x0400_0000;
/// First four bytes. linux: `CSF_FW_BINARY_HEADER_MAGIC`
pub const MAGIC: u32 = 0xc3f1_3a6e;
const HEADER: usize = 0x14;
const PAGE: u32 = 0x1000;

hw::flags! {
    /// Section flags, without the cache mode, which is a field.
    pub struct SectionFlags(u32) {
        /// Readable by the MCU.
        READ = 0, "CSF_FW_BINARY_IFACE_ENTRY_RD";
        /// Writable by the MCU.
        WRITE = 1, "CSF_FW_BINARY_IFACE_ENTRY_WR";
        /// Executable by the MCU.
        EXECUTE = 2, "CSF_FW_BINARY_IFACE_ENTRY_EX";
        /// Used only in protected mode.
        PROTECTED = 5, "CSF_FW_BINARY_IFACE_ENTRY_PROT";
        /// Also accessed by the host.
        SHARED = 30, "CSF_FW_BINARY_IFACE_ENTRY_SHARED";
        /// Zero whatever the file has no bytes for.
        ZERO = 31, "CSF_FW_BINARY_IFACE_ENTRY_ZERO";
    }
}
const CACHE_MODE: u32 = 3 << 3;
const KNOWN: u32 = 0b111 | CACHE_MODE | 1 << 5 | 1 << 30 | 1 << 31;

/// Why an image was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Malformed {
    /// Not a CSF firmware image.
    Magic(u32),
    /// A header format other than 0.x.
    Version {
        /// Major version.
        major: u8,
        /// Minor version.
        minor: u8,
    },
    /// Something at this file offset runs past the end.
    Truncated {
        /// Where it starts.
        at: usize,
    },
    /// An entry whose offset or length is not a multiple of four, or that is
    /// shorter than its own header.
    Entry {
        /// Its file offset.
        at: usize,
    },
    /// An entry of an unknown kind that is not marked optional.
    Kind {
        /// Its file offset.
        at: usize,
        /// Its type.
        kind: u8,
    },
    /// A section with unknown flags.
    Flags {
        /// Its file offset.
        at: usize,
        /// The flags.
        flags: u32,
    },
    /// A section whose addresses are unaligned or reversed, or that has more
    /// bytes than room.
    Range {
        /// Its file offset.
        at: usize,
    },
    /// Two sections that share an address.
    Overlap {
        /// File offset of the second.
        at: usize,
    },
    /// No shared section at [`SHARED_START`].
    NoInterface,
}

/// One region of the MCU's address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Section<'a> {
    /// What the MCU may do with it.
    pub flags: SectionFlags,
    /// Map it cached? Other modes are non-cacheable without coherency.
    pub cached: bool,
    /// First address.
    pub va: u32,
    /// Bytes, a multiple of 4 KiB and not zero.
    pub len: u32,
    /// Its initial contents, at most `len` bytes.
    pub data: &'a [u8],
}

impl Section<'_> {
    /// Is this the host interface?
    #[must_use]
    pub const fn is_interface(&self) -> bool {
        self.va == SHARED_START
    }
    /// Is it only for protected mode, which this driver refuses?
    #[must_use]
    pub const fn is_protected(&self) -> bool {
        self.flags.contains(SectionFlags::PROTECTED)
    }
}

/// A checked image.
#[derive(Debug, Clone, Copy)]
pub struct Image<'a> {
    bytes: &'a [u8],
    end: usize,
    /// Header minor version.
    pub minor: u8,
    /// Hash identifying the build.
    pub version_hash: u32,
}

fn word(bytes: &[u8], at: usize) -> Result<u32, Malformed> {
    at.checked_add(4)
        .and_then(|end| bytes.get(at..end))
        .and_then(|b| b.try_into().ok())
        .map(u32::from_le_bytes)
        .ok_or(Malformed::Truncated { at })
}

/// The entry at `at`: its section if it is one, and where the next starts.
pub(crate) fn entry(
    bytes: &[u8],
    end: usize,
    at: usize,
) -> Result<(Option<Section<'_>>, usize), Malformed> {
    let head = word(&bytes[..end], at)?;
    let (kind, len) = (head as u8, (head >> 8) as u8 as usize);
    if !at.is_multiple_of(4) || !len.is_multiple_of(4) || len < 4 {
        return Err(Malformed::Entry { at });
    }
    let next = at + len;
    if next > end {
        return Err(Malformed::Truncated { at });
    }
    match kind {
        0 => Ok((section(bytes, &bytes[..next], at)?, next)),
        // Configuration, unit test, trace buffer, timeline, build info,
        // function list, fault counter, core dump: nothing to load.
        1..=4 | 6..=9 => Ok((None, next)),
        _ if head >> 31 != 0 => Ok((None, next)),
        kind => Err(Malformed::Kind { at, kind }),
    }
}

/// `None` for a section that covers nothing.
fn section<'a>(file: &'a [u8], entry: &[u8], at: usize) -> Result<Option<Section<'a>>, Malformed> {
    let flags = word(entry, at + 4)?;
    let (va, va_end) = (word(entry, at + 8)?, word(entry, at + 12)?);
    let (from, to) = (word(entry, at + 16)?, word(entry, at + 20)?);
    if flags & !KNOWN != 0 {
        return Err(Malformed::Flags { at, flags });
    }
    if va % PAGE != 0 || va_end % PAGE != 0 || va_end < va || to < from || to - from > va_end - va {
        return Err(Malformed::Range { at });
    }
    let data = file
        .get(from as usize..to as usize)
        .ok_or(Malformed::Truncated { at })?;
    Ok((va_end > va).then_some(Section {
        flags: SectionFlags(flags & !CACHE_MODE),
        cached: flags & CACHE_MODE == 1 << 3,
        va,
        len: va_end - va,
        data,
    }))
}

impl<'a> Image<'a> {
    /// Check a whole image.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Malformed> {
        let magic = word(bytes, 0)?;
        if magic != MAGIC {
            return Err(Malformed::Magic(magic));
        }
        let version = word(bytes, 4)?;
        let (minor, major) = (version as u8, (version >> 8) as u8);
        if major != 0 {
            return Err(Malformed::Version { major, minor });
        }
        let version_hash = word(bytes, 8)?;
        let end = word(bytes, 0x10)? as usize;
        if end < HEADER || end > bytes.len() {
            return Err(Malformed::Truncated { at: 0x10 });
        }
        let image = Self {
            bytes,
            end,
            minor,
            version_hash,
        };
        let (mut at, mut interface) = (HEADER, false);
        while at < end {
            let (found, next) = entry(bytes, end, at)?;
            if let Some(s) = found {
                if image
                    .sections_until(at)
                    .any(|o| s.va < o.va + o.len && o.va < s.va + s.len)
                {
                    return Err(Malformed::Overlap { at });
                }
                if s.is_interface() {
                    if !s.flags.contains(SectionFlags::SHARED) || s.is_protected() {
                        return Err(Malformed::NoInterface);
                    }
                    interface = true;
                }
            }
            at = next;
        }
        if interface {
            Ok(image)
        } else {
            Err(Malformed::NoInterface)
        }
    }

    fn sections_until(&self, end: usize) -> impl Iterator<Item = Section<'a>> + Clone + use<'a> {
        let (bytes, limit) = (self.bytes, self.end);
        let mut at = HEADER;
        core::iter::from_fn(move || {
            while at < end {
                let (found, next) = entry(bytes, limit, at).ok()?;
                at = next;
                if found.is_some() {
                    return found;
                }
            }
            None
        })
    }

    /// Every section, in file order, protected ones included.
    pub fn sections(&self) -> impl Iterator<Item = Section<'a>> + Clone + use<'a> {
        self.sections_until(self.end)
    }

    /// Bytes of memory the sections this driver loads take.
    #[must_use]
    pub fn footprint(&self) -> u64 {
        self.sections()
            .filter(|s| !s.is_protected())
            .map(|s| u64::from(s.len))
            .sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::{vec, vec::Vec};

    fn build(sections: &[(u32, u32, u32, &[u8])]) -> Vec<u8> {
        let end = HEADER + sections.len() * 28;
        let mut out = vec![0u8; HEADER];
        out[..4].copy_from_slice(&MAGIC.to_le_bytes());
        out[4] = 3;
        out[0x10..].copy_from_slice(&(end as u32).to_le_bytes());
        let mut data = end as u32;
        for (flags, va, va_end, bytes) in sections {
            let to = data + bytes.len() as u32;
            for w in [28 << 8, *flags, *va, *va_end, data, to, 0] {
                out.extend(w.to_le_bytes());
            }
            data = to;
        }
        for (.., bytes) in sections {
            out.extend(*bytes);
        }
        out
    }
    const IFACE: (u32, u32, u32, &[u8]) = (
        3 | 1 << 30 | 1 << 31,
        SHARED_START,
        SHARED_START + 0x1_0000,
        &[],
    );

    #[test]
    fn sections_come_back_as_written() {
        let f = build(&[
            (1 | 1 << 3, 0, 0x1000, b"boot"),
            IFACE,
            (1 << 5, 0x3000, 0x5000, &[]),
        ]);
        let i = Image::parse(&f).unwrap();
        let s: Vec<_> = i.sections().collect();
        assert_eq!(s.len(), 3);
        assert!(s[0].cached && s[0].data == b"boot" && s[0].len == 0x1000);
        assert!(s[1].is_interface() && !s[1].cached);
        assert!(s[2].is_protected());
        assert_eq!(i.footprint(), 0x1_1000);
    }

    #[test]
    fn each_defect_is_named() {
        let parse = |s: &[(u32, u32, u32, &[u8])]| Image::parse(&build(s)).map(|_| ());
        let at = HEADER;
        assert_eq!(parse(&[]), Err(Malformed::NoInterface));
        assert_eq!(
            parse(&[(1, SHARED_START, SHARED_START + PAGE, &[])]),
            Err(Malformed::NoInterface)
        );
        assert_eq!(
            parse(&[(1, 8, PAGE, &[]), IFACE]),
            Err(Malformed::Range { at })
        );
        assert_eq!(
            parse(&[(1, PAGE, 0, &[]), IFACE]),
            Err(Malformed::Range { at })
        );
        assert_eq!(
            parse(&[(1, 0, PAGE, &[0; 4097]), IFACE]),
            Err(Malformed::Range { at })
        );
        assert_eq!(
            parse(&[(1 << 9, 0, PAGE, &[]), IFACE]),
            Err(Malformed::Flags { at, flags: 1 << 9 })
        );
        assert_eq!(
            parse(&[
                IFACE,
                (1, SHARED_START + 0xf000, SHARED_START + 0x1_1000, &[])
            ]),
            Err(Malformed::Overlap { at: at + 28 })
        );
        let mut f = build(&[IFACE]);
        f[HEADER] = 5;
        assert_eq!(
            Image::parse(&f).unwrap_err(),
            Malformed::Kind { at, kind: 5 }
        );
        f[HEADER + 3] = 0x80;
        assert_eq!(Image::parse(&f).unwrap_err(), Malformed::NoInterface);
        f[HEADER + 1] = 0;
        assert_eq!(Image::parse(&f).unwrap_err(), Malformed::Entry { at });
    }

    proptest! {
        /// Whatever is done to an image, parsing neither panics nor hangs,
        /// and what is accepted stays in bounds.
        #[test]
        fn damaged_images_are_safe(
            hits in prop::collection::vec((any::<prop::sample::Index>(), any::<u8>()), 0..12),
            cut in any::<prop::sample::Index>(),
            keep in any::<bool>(),
        ) {
            let mut f = build(&[(1 | 1 << 3, 0, 0x1000, b"boot"), IFACE, (5, 0x3000, 0x5000, &[7; 99])]);
            for (i, v) in hits { let n = i.index(f.len()); f[n] = v; }
            if !keep { let n = cut.index(f.len()); f.truncate(n); }
            if let Ok(i) = Image::parse(&f) {
                for s in i.sections() {
                    prop_assert!(s.len > 0 && s.len % PAGE == 0);
                    prop_assert!(s.data.len() <= s.len as usize);
                }
            }
        }
    }

    /// The real images, when `GPU_FW_DIR` names a directory that has them.
    #[test]
    fn real_images_parse() {
        let Ok(dir) = std::env::var("GPU_FW_DIR") else {
            std::eprintln!("GPU_FW_DIR is unset: real images not checked");
            return;
        };
        let mut seen = 0;
        for e in std::fs::read_dir(&dir).unwrap() {
            let path = e.unwrap().path();
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            if !name.starts_with("mali_csffw") {
                continue;
            }
            let bytes = std::fs::read(&path).unwrap();
            let i = Image::parse(&bytes).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            assert!(i.sections().any(|s| s.va == 0), "{name}: no vectors");
            std::println!(
                "{name}: {} sections, {:#x} bytes",
                i.sections().count(),
                i.footprint()
            );
            seen += 1;
        }
        assert!(seen > 0, "no mali_csffw images in {dir}");
    }
}
