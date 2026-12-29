//! The ACPI I/O Virtualization Reporting Structure (AMD IOMMU
//! specification §5; Linux `init.c` `struct ivhd_header`, `struct
//! ivhd_entry`, `struct ivmd_header`, `check_ivrs_checksum()`,
//! `get_highest_supported_ivhd_type()`, `find_last_devid_from_ivhd()`,
//! `ivhd_entry_length()`, `init_iommu_from_acpi()`,
//! `init_memory_definitions()`).
//!
//! A pure codec over the bytes the embedder found through its ACPI tables
//! (`RSDT`/`XSDT` → signature `IVRS`). Nothing here touches hardware; a
//! malformed table is an error value, never a panic or an endless walk
//! (Linux loops forever on a zero-length block or an unknown variable-length
//! device entry; these are errors here).
//!
//! ```
//! use amd_iommu::wire::ivrs::{DeviceEntry, Ivrs};
//! # let bytes = amd_iommu::wire::ivrs::example();
//! let ivrs = Ivrs::parse(&bytes)?;
//! assert_eq!(ivrs.target_ivhd_type(), Some(0x11));
//! let unit = ivrs.units().next().unwrap();
//! assert_eq!(unit.mmio_base, 0xfed8_0000);
//! assert!(matches!(unit.entries().next(), Some(Ok(DeviceEntry::All { .. }))));
//! assert_eq!(ivrs.last_devid(0)?, Some(0xffff));
//! # Ok::<(), amd_iommu::wire::ivrs::IvrsError>(())
//! ```

use core::fmt;

/// `IVRS_HEADER_LENGTH`: the ACPI header, `IVinfo` and 8 reserved bytes.
pub const IVRS_HEADER_LENGTH: usize = 48;
/// `ACPI_SIG_IVRS`.
pub const IVRS_SIGNATURE: [u8; 4] = *b"IVRS";
/// `IOMMU_IVINFO_OFFSET`.
pub const IVINFO_OFFSET: usize = 36;
/// `IOMMU_IVINFO_EFRSUP`: IVHD type 11h/40h EFR images are valid.
pub const IVINFO_EFRSUP: u32 = 1 << 0;
/// `IOMMU_IVINFO_DMA_REMAP`: firmware used DMA remapping before the OS.
pub const IVINFO_DMA_REMAP: u32 = 1 << 1;
/// `ACPI_IVHD_TYPE_MAX_SUPPORTED`.
pub const IVHD_TYPE_MAX_SUPPORTED: u8 = 0x40;

/// `IVHD_FLAG_HT_TUN_EN_MASK`.
pub const IVHD_FLAG_HT_TUN_EN: u8 = 0x01;
/// `IVHD_FLAG_PASSPW_EN_MASK`.
pub const IVHD_FLAG_PASSPW_EN: u8 = 0x02;
/// `IVHD_FLAG_RESPASSPW_EN_MASK`.
pub const IVHD_FLAG_RESPASSPW_EN: u8 = 0x04;
/// `IVHD_FLAG_ISOC_EN_MASK`.
pub const IVHD_FLAG_ISOC_EN: u8 = 0x08;

/// `IVMD_FLAG_UNITY_MAP`.
pub const IVMD_FLAG_UNITY_MAP: u8 = 0x01;
/// `IVMD_FLAG_IR`.
pub const IVMD_FLAG_IR: u8 = 0x02;
/// `IVMD_FLAG_IW`.
pub const IVMD_FLAG_IW: u8 = 0x04;
/// `IVMD_FLAG_EXCL_RANGE`.
pub const IVMD_FLAG_EXCL_RANGE: u8 = 0x08;

/// `IVHD_SPECIAL_IOAPIC`.
pub const IVHD_SPECIAL_IOAPIC: u8 = 1;
/// `IVHD_SPECIAL_HPET`.
pub const IVHD_SPECIAL_HPET: u8 = 2;

/// Why a table did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IvrsError {
    /// Fewer bytes than a header, or than the header's `length` claims.
    Truncated {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
    /// The signature is not `IVRS`.
    Signature([u8; 4]),
    /// The bytes do not sum to zero (Linux "IVRS invalid checksum").
    Checksum(u8),
    /// A block shorter than its own header, or one that runs past the end
    /// of the table.
    Block {
        /// Offset of the block in the table.
        offset: usize,
        /// Its type.
        kind: u8,
    },
    /// An IVHD device entry that runs past its block, or of a
    /// variable-length type with no known length (Linux would loop on it).
    Entry {
        /// Offset of the entry in its block.
        offset: usize,
        /// Its type.
        kind: u8,
    },
}

impl fmt::Display for IvrsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Truncated { need, have } => {
                write!(f, "truncated: need {need} bytes, have {have}")
            }
            Self::Signature(s) => write!(f, "signature {s:02x?} is not IVRS"),
            Self::Checksum(c) => write!(f, "IVRS invalid checksum (off by {c:#04x})"),
            Self::Block { offset, kind } => {
                write!(f, "block of type {kind:#04x} at {offset:#x} is malformed")
            }
            Self::Entry { offset, kind } => {
                write!(
                    f,
                    "IVHD device entry of type {kind:#04x} at {offset:#x} is malformed"
                )
            }
        }
    }
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn u64_at(b: &[u8], o: usize) -> u64 {
    u64::from(u32_at(b, o)) | (u64::from(u32_at(b, o + 4)) << 32)
}

/// A parsed IVRS table, borrowing its bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ivrs<'a> {
    bytes: &'a [u8],
}

impl<'a> Ivrs<'a> {
    /// Check the header (signature, length, checksum) of the table at the
    /// start of `bytes`. Bytes past the header's `length` are ignored.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, IvrsError> {
        if bytes.len() < IVRS_HEADER_LENGTH {
            return Err(IvrsError::Truncated {
                need: IVRS_HEADER_LENGTH,
                have: bytes.len(),
            });
        }
        let sig = [bytes[0], bytes[1], bytes[2], bytes[3]];
        if sig != IVRS_SIGNATURE {
            return Err(IvrsError::Signature(sig));
        }
        let len = u32_at(bytes, 4) as usize;
        if len < IVRS_HEADER_LENGTH || len > bytes.len() {
            return Err(IvrsError::Truncated {
                need: len.max(IVRS_HEADER_LENGTH),
                have: bytes.len(),
            });
        }
        let bytes = &bytes[..len];
        let sum = bytes.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        if sum != 0 {
            return Err(IvrsError::Checksum(sum));
        }
        Ok(Self { bytes })
    }

    /// The table's bytes (exactly `length` of them).
    #[must_use]
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
    /// The header's `revision`.
    #[must_use]
    pub fn revision(&self) -> u8 {
        self.bytes[8]
    }
    /// `IVinfo` (`amd_iommu_ivinfo`).
    #[must_use]
    pub fn ivinfo(&self) -> u32 {
        u32_at(self.bytes, IVINFO_OFFSET)
    }
    /// IVHD type 11h/40h EFR images are valid (`IOMMU_IVINFO_EFRSUP`).
    #[must_use]
    pub fn efr_supported(&self) -> bool {
        self.ivinfo() & IVINFO_EFRSUP != 0
    }
    /// The virtual address size `IVinfo` reports (`IOMMU_IVINFO_VASIZE`,
    /// bits 21:15); 0 means "not reported" (Linux then assumes 64).
    #[must_use]
    pub fn va_size(&self) -> u8 {
        (self.ivinfo() >> 15 & 0x7f) as u8
    }
    /// The physical address size `IVinfo` reports (bits 14:8).
    #[must_use]
    pub fn pa_size(&self) -> u8 {
        (self.ivinfo() >> 8 & 0x7f) as u8
    }

    /// Every block, in table order.
    #[must_use]
    pub fn blocks(&self) -> Blocks<'a> {
        Blocks {
            bytes: self.bytes,
            offset: IVRS_HEADER_LENGTH,
        }
    }

    /// Linux `get_highest_supported_ivhd_type()`: walking the IVHD blocks
    /// while their type is at most 40h, the type of the last one describing
    /// the same IOMMU (device id) as the first. `None` if the table has no
    /// block or the first is malformed.
    #[must_use]
    pub fn target_ivhd_type(&self) -> Option<u8> {
        let mut blocks = self.blocks();
        let Ok(Block::Ivhd(first)) = blocks.next()? else {
            return None;
        };
        let mut last = first.kind;
        for b in blocks {
            match b {
                Ok(Block::Ivhd(h)) if h.kind <= IVHD_TYPE_MAX_SUPPORTED => {
                    if h.devid == first.devid {
                        last = h.kind;
                    }
                }
                _ => break,
            }
        }
        Some(last)
    }

    /// The IVHD blocks of the [target type](Self::target_ivhd_type), one
    /// per IOMMU (Linux `init_iommu_all()`), stopping at the first
    /// malformed block.
    pub fn units(&self) -> impl Iterator<Item = Ivhd<'a>> + use<'a> {
        let target = self.target_ivhd_type();
        self.blocks()
            .map_while(Result::ok)
            .filter_map(move |b| match b {
                Block::Ivhd(h) if Some(h.kind) == target => Some(h),
                _ => None,
            })
    }

    /// The memory definitions (IVMD blocks), stopping at the first
    /// malformed block (Linux `init_memory_definitions()`).
    pub fn memory_definitions(&self) -> impl Iterator<Item = Ivmd> + use<'a> {
        self.blocks().map_while(Result::ok).filter_map(|b| match b {
            Block::Ivmd(m) => Some(m),
            _ => None,
        })
    }

    /// Linux `find_last_devid_acpi()`: the highest device id an IOMMU of
    /// the target type in PCI segment `segment` handles (`0xffff` with an
    /// "all devices" entry), which sizes the device table. `None` if no
    /// such IOMMU names one.
    pub fn last_devid(&self, segment: u16) -> Result<Option<u16>, IvrsError> {
        let target = self.target_ivhd_type();
        let mut last: Option<u16> = None;
        for b in self.blocks() {
            if let Block::Ivhd(h) = b?
                && Some(h.kind) == target
                && h.segment == segment
                && let Some(d) = h.last_devid()?
            {
                last = Some(last.map_or(d, |l| l.max(d)));
            }
        }
        Ok(last)
    }
}

/// Iterator over the blocks of an IVRS table. A block shorter than four
/// bytes, or than its type's header, or one that runs past the table ends
/// the walk with an error.
#[derive(Debug, Clone)]
pub struct Blocks<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> Blocks<'a> {
    /// A walk of `bytes` from `offset`, for proofs and fuzzers that skip
    /// the header.
    #[must_use]
    pub const fn from_offset(bytes: &'a [u8], offset: usize) -> Self {
        Self { bytes, offset }
    }

    /// Where the next block starts.
    #[must_use]
    pub const fn offset(&self) -> usize {
        self.offset
    }
}

impl<'a> Iterator for Blocks<'a> {
    type Item = Result<Block<'a>, IvrsError>;

    fn next(&mut self) -> Option<Self::Item> {
        let at = self.offset;
        if at >= self.bytes.len() {
            return None;
        }
        let rest = &self.bytes[at..];
        let kind = rest[0];
        let len = if rest.len() >= 4 {
            u16_at(rest, 2) as usize
        } else {
            0
        };
        let min = match kind {
            0x10 => 24,
            0x11 | 0x40 => 40,
            0x20..=0x22 => 32,
            _ => 4,
        };
        if len < min || len > rest.len() {
            self.offset = self.bytes.len();
            return Some(Err(IvrsError::Block { offset: at, kind }));
        }
        self.offset = at + len;
        let b = &rest[..len];
        Some(Ok(match kind {
            0x10 | 0x11 | 0x40 => Block::Ivhd(Ivhd::decode(b, min)),
            0x20..=0x22 => Block::Ivmd(Ivmd::decode(b)),
            _ => Block::Unknown { kind, bytes: b },
        }))
    }
}

/// One IVRS block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block<'a> {
    /// An I/O virtualization hardware definition: one IOMMU (types 10h,
    /// 11h, 40h).
    Ivhd(Ivhd<'a>),
    /// An I/O virtualization memory definition (types 20h, 21h, 22h).
    Ivmd(Ivmd),
    /// Any other type, with its bytes (header included).
    Unknown {
        /// The type.
        kind: u8,
        /// The block.
        bytes: &'a [u8],
    },
}

/// An IVHD block (`struct ivhd_header`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ivhd<'a> {
    /// The type: 10h, 11h or 40h.
    pub kind: u8,
    /// Feature enables the firmware recommends (`IVHD_FLAG_*`; Linux
    /// `iommu->acpi_flags`, applied by `iommu_init_flags()`).
    pub flags: u8,
    /// The IOMMU's own PCI requester id.
    pub devid: u16,
    /// Offset of the IOMMU's capability block in its configuration space.
    pub cap_ptr: u16,
    /// The register base.
    pub mmio_base: u64,
    /// The PCI segment it serves.
    pub segment: u16,
    /// IOMMU info (MSI number, unit id).
    pub info: u16,
    /// Type 10h: feature reporting; 11h/40h: attributes (bit 0 `HATDis`).
    pub efr_attr: u32,
    /// Types 11h/40h: an image of the MMIO EFR (valid with `IVinfo.EFRSup`).
    pub efr: Option<u64>,
    /// Types 11h/40h: an image of EFR2.
    pub efr2: Option<u64>,
    entries: &'a [u8],
}

impl<'a> Ivhd<'a> {
    fn decode(b: &'a [u8], header: usize) -> Self {
        let long = header == 40;
        Self {
            kind: b[0],
            flags: b[1],
            devid: u16_at(b, 4),
            cap_ptr: u16_at(b, 6),
            mmio_base: u64_at(b, 8),
            segment: u16_at(b, 16),
            info: u16_at(b, 18),
            efr_attr: u32_at(b, 20),
            efr: long.then(|| u64_at(b, 24)),
            efr2: long.then(|| u64_at(b, 32)),
            entries: &b[header..],
        }
    }

    /// The device entries (after the block's header).
    #[must_use]
    pub fn entries(&self) -> Entries<'a> {
        Entries {
            bytes: self.entries,
            offset: 0,
        }
    }

    /// Host address translation is disabled by firmware (types 11h/40h,
    /// `IOMMU_IVHD_ATTR_HATDIS_SHIFT`; Linux "Host Address Translation is
    /// not supported").
    #[must_use]
    pub fn host_translation_disabled(&self) -> bool {
        self.kind != 0x10 && self.efr_attr & 1 != 0
    }

    /// Linux `find_last_devid_from_ivhd()`: the highest device id the
    /// entries name (`0xffff` for an "all devices" entry); `None` if none
    /// names one.
    pub fn last_devid(&self) -> Result<Option<u16>, IvrsError> {
        let mut last: Option<u16> = None;
        for e in self.entries() {
            let d = match e? {
                DeviceEntry::All { .. } => return Ok(Some(0xffff)),
                DeviceEntry::Select { devid, .. }
                | DeviceEntry::RangeEnd { devid }
                | DeviceEntry::Alias { devid, .. }
                | DeviceEntry::ExtSelect { devid, .. } => devid,
                _ => continue,
            };
            last = Some(last.map_or(d, |l| l.max(d)));
        }
        Ok(last)
    }

    /// The device ranges the entries cover, with their DTE setting flags
    /// (Linux `init_iommu_from_acpi()`: start/end pairs folded, "all"
    /// spanning `0..=last_devid`, aliases resolved). Special devices and
    /// ACPI HID devices come back as single-device ranges.
    #[must_use]
    pub fn ranges(&self, last_devid: u16) -> Ranges<'a> {
        Ranges {
            entries: self.entries(),
            last_devid,
            start: None,
        }
    }
}

/// `ivhd_entry_length()`: types below 80h are `4 << (type >> 6)` bytes; an
/// ACPI HID entry (F0h) is 22 plus its UID length; anything else has no
/// known length.
#[must_use]
pub fn entry_length(entry: &[u8]) -> Option<usize> {
    let kind = *entry.first()?;
    if kind < 0x80 {
        Some(4 << (kind >> 6))
    } else if kind == IVHD_DEV_ACPI_HID {
        entry.get(21).map(|l| usize::from(*l) + 22)
    } else {
        None
    }
}

/// `IVHD_DEV_ALL`.
pub const IVHD_DEV_ALL: u8 = 0x01;
/// `IVHD_DEV_SELECT`.
pub const IVHD_DEV_SELECT: u8 = 0x02;
/// `IVHD_DEV_SELECT_RANGE_START`.
pub const IVHD_DEV_SELECT_RANGE_START: u8 = 0x03;
/// `IVHD_DEV_RANGE_END`.
pub const IVHD_DEV_RANGE_END: u8 = 0x04;
/// `IVHD_DEV_ALIAS`.
pub const IVHD_DEV_ALIAS: u8 = 0x42;
/// `IVHD_DEV_ALIAS_RANGE`.
pub const IVHD_DEV_ALIAS_RANGE: u8 = 0x43;
/// `IVHD_DEV_EXT_SELECT`.
pub const IVHD_DEV_EXT_SELECT: u8 = 0x46;
/// `IVHD_DEV_EXT_SELECT_RANGE`.
pub const IVHD_DEV_EXT_SELECT_RANGE: u8 = 0x47;
/// `IVHD_DEV_SPECIAL`.
pub const IVHD_DEV_SPECIAL: u8 = 0x48;
/// `IVHD_DEV_ACPI_HID`.
pub const IVHD_DEV_ACPI_HID: u8 = 0xf0;

/// Iterator over an IVHD block's device entries. A malformed entry yields
/// an error and ends the walk.
#[derive(Debug, Clone)]
pub struct Entries<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> Entries<'a> {
    /// The entries in `bytes`, for proofs and fuzzers.
    #[must_use]
    pub const fn from_bytes(bytes: &'a [u8]) -> Self {
        Self { bytes, offset: 0 }
    }
}

impl<'a> Iterator for Entries<'a> {
    type Item = Result<DeviceEntry<'a>, IvrsError>;

    fn next(&mut self) -> Option<Self::Item> {
        let at = self.offset;
        if at >= self.bytes.len() {
            return None;
        }
        let rest = &self.bytes[at..];
        let kind = rest[0];
        let len = match entry_length(rest) {
            Some(l) if l <= rest.len() => l,
            _ => {
                self.offset = self.bytes.len();
                return Some(Err(IvrsError::Entry { offset: at, kind }));
            }
        };
        self.offset = at + len;
        Some(Ok(DeviceEntry::decode(&rest[..len])))
    }
}

/// One IVHD device entry (`struct ivhd_entry`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceEntry<'a> {
    /// Every device of the segment (`IVHD_DEV_ALL`).
    All {
        /// DTE setting flags (`ACPI_DEVFLAG_*`).
        flags: u8,
    },
    /// One device (`IVHD_DEV_SELECT`).
    Select {
        /// The requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
    },
    /// The first device of a range ended by [`RangeEnd`](Self::RangeEnd).
    RangeStart {
        /// The first requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
    },
    /// The last device of the open range.
    RangeEnd {
        /// The last requester id.
        devid: u16,
    },
    /// A device whose requests arrive with another id (`IVHD_DEV_ALIAS`).
    Alias {
        /// The device.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
        /// The id its requests carry.
        to: u16,
    },
    /// The first device of an aliased range (`IVHD_DEV_ALIAS_RANGE`).
    AliasRange {
        /// The first requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
        /// The id the range's requests carry.
        to: u16,
    },
    /// One device with extended flags (`IVHD_DEV_EXT_SELECT`).
    ExtSelect {
        /// The requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
        /// Extended flags (`ACPI_DEVFLAG_ATSDIS`).
        ext: u32,
    },
    /// The first device of a range with extended flags.
    ExtRange {
        /// The first requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
        /// Extended flags.
        ext: u32,
    },
    /// An I/O APIC or HPET and the requester id it uses (`IVHD_DEV_SPECIAL`).
    Special {
        /// The I/O APIC id or HPET number.
        handle: u8,
        /// The requester id.
        devid: u16,
        /// `IVHD_SPECIAL_IOAPIC` or `IVHD_SPECIAL_HPET`.
        variety: u8,
        /// DTE setting flags.
        flags: u8,
    },
    /// An ACPI namespace device (`IVHD_DEV_ACPI_HID`, type 40h blocks).
    AcpiHid {
        /// The requester id.
        devid: u16,
        /// DTE setting flags.
        flags: u8,
        /// The `_HID`, NUL-padded.
        hid: [u8; 8],
        /// The `_CID`.
        cid: u64,
        /// UID format (0 none, 1 integer, 2 string).
        uid_format: u8,
        /// The UID bytes.
        uid: &'a [u8],
    },
    /// Any other (reserved or padding) entry, with its bytes.
    Other {
        /// The type.
        kind: u8,
        /// The entry.
        bytes: &'a [u8],
    },
}

impl<'a> DeviceEntry<'a> {
    fn decode(e: &'a [u8]) -> Self {
        let kind = e[0];
        let devid = u16_at(e, 1);
        let flags = e[3];
        let ext = if e.len() >= 8 { u32_at(e, 4) } else { 0 };
        match kind {
            IVHD_DEV_ALL => Self::All { flags },
            IVHD_DEV_SELECT => Self::Select { devid, flags },
            IVHD_DEV_SELECT_RANGE_START => Self::RangeStart { devid, flags },
            IVHD_DEV_RANGE_END => Self::RangeEnd { devid },
            IVHD_DEV_ALIAS => Self::Alias {
                devid,
                flags,
                to: (ext >> 8) as u16,
            },
            IVHD_DEV_ALIAS_RANGE => Self::AliasRange {
                devid,
                flags,
                to: (ext >> 8) as u16,
            },
            IVHD_DEV_EXT_SELECT => Self::ExtSelect { devid, flags, ext },
            IVHD_DEV_EXT_SELECT_RANGE => Self::ExtRange { devid, flags, ext },
            IVHD_DEV_SPECIAL => Self::Special {
                handle: ext as u8,
                devid: (ext >> 8) as u16,
                variety: (ext >> 24) as u8,
                flags,
            },
            IVHD_DEV_ACPI_HID => {
                let mut hid = [0u8; 8];
                hid.copy_from_slice(&e[4..12]);
                Self::AcpiHid {
                    devid,
                    flags,
                    hid,
                    cid: u64_at(e, 12),
                    uid_format: e[20],
                    uid: &e[22..],
                }
            }
            _ => Self::Other { kind, bytes: e },
        }
    }
}

/// Devices an IVHD block covers, as [`Ivhd::ranges`] folds them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Covered {
    /// First requester id.
    pub first: u16,
    /// Last requester id (inclusive).
    pub last: u16,
    /// DTE setting flags (`ACPI_DEVFLAG_*`, low byte).
    pub flags: u8,
    /// Extended flags.
    pub ext: u32,
    /// The id the range's requests carry, if aliased.
    pub alias: Option<u16>,
}

/// Iterator behind [`Ivhd::ranges`].
#[derive(Debug, Clone)]
pub struct Ranges<'a> {
    entries: Entries<'a>,
    last_devid: u16,
    start: Option<(u16, u8, u32, Option<u16>)>,
}

impl Iterator for Ranges<'_> {
    type Item = Result<Covered, IvrsError>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let e = match self.entries.next()? {
                Ok(e) => e,
                Err(err) => return Some(Err(err)),
            };
            let one = |devid, flags, ext, alias| Covered {
                first: devid,
                last: devid,
                flags,
                ext,
                alias,
            };
            let c = match e {
                DeviceEntry::All { flags } => Covered {
                    first: 0,
                    last: self.last_devid,
                    flags,
                    ext: 0,
                    alias: None,
                },
                DeviceEntry::Select { devid, flags }
                | DeviceEntry::Special { devid, flags, .. }
                | DeviceEntry::AcpiHid { devid, flags, .. } => one(devid, flags, 0, None),
                DeviceEntry::ExtSelect { devid, flags, ext } => one(devid, flags, ext, None),
                DeviceEntry::Alias { devid, flags, to } => one(devid, flags, 0, Some(to)),
                DeviceEntry::RangeStart { devid, flags } => {
                    self.start = Some((devid, flags, 0, None));
                    continue;
                }
                DeviceEntry::ExtRange { devid, flags, ext } => {
                    self.start = Some((devid, flags, ext, None));
                    continue;
                }
                DeviceEntry::AliasRange { devid, flags, to } => {
                    self.start = Some((devid, flags, 0, Some(to)));
                    continue;
                }
                DeviceEntry::RangeEnd { devid } => {
                    // linux: an end without a start uses devid_start = 0.
                    let (first, flags, ext, alias) = self.start.take().unwrap_or((0, 0, 0, None));
                    Covered {
                        first: first.min(devid),
                        last: devid,
                        flags,
                        ext,
                        alias,
                    }
                }
                DeviceEntry::Other { .. } => continue,
            };
            return Some(Ok(c));
        }
    }
}

/// An IVMD block (`struct ivmd_header`): memory devices keep using (unity
/// mapped) or that bypasses translation (an exclusion range, which Linux
/// treats as unity mapped read/write).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ivmd {
    /// 20h: all devices, 21h: one device, 22h: a device range.
    pub kind: u8,
    /// `IVMD_FLAG_*`.
    pub flags: u8,
    /// The device (21h) or the first of the range (22h).
    pub devid: u16,
    /// The last device of the range (22h).
    pub aux: u16,
    /// PCI segment.
    pub segment: u16,
    /// First byte.
    pub start: u64,
    /// Length in bytes.
    pub length: u64,
}

impl Ivmd {
    fn decode(b: &[u8]) -> Self {
        Self {
            kind: b[0],
            flags: b[1],
            devid: u16_at(b, 4),
            aux: u16_at(b, 6),
            segment: u16_at(b, 8),
            start: u64_at(b, 16),
            length: u64_at(b, 24),
        }
    }

    /// Linux `init_unity_map_range()`: the device range and the
    /// page-aligned `[start, end)` to identity-map with its permissions
    /// (read, write), or `None` for a block Linux ignores (neither unity
    /// nor exclusion). An exclusion range is mapped read/write.
    #[must_use]
    pub fn unity_map(&self, last_devid: u16) -> Option<UnityMap> {
        if self.flags & (IVMD_FLAG_UNITY_MAP | IVMD_FLAG_EXCL_RANGE) == 0 {
            return None;
        }
        let (first, last) = match self.kind {
            0x20 => (0, last_devid),
            0x21 => (self.devid, self.devid),
            0x22 => (self.devid, self.aux),
            _ => return None,
        };
        let align = |a: u64| a.checked_add(0xfff).map_or(!0xfff, |x| x & !0xfff);
        let start = align(self.start);
        let end = start.saturating_add(align(self.length));
        let (read, write) = if self.flags & IVMD_FLAG_EXCL_RANGE != 0 {
            (true, true)
        } else {
            (
                self.flags & IVMD_FLAG_IR != 0,
                self.flags & IVMD_FLAG_IW != 0,
            )
        };
        Some(UnityMap {
            first,
            last,
            start,
            end,
            read,
            write,
        })
    }
}

/// An identity mapping firmware requires ([`Ivmd::unity_map`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnityMap {
    /// First device.
    pub first: u16,
    /// Last device (inclusive).
    pub last: u16,
    /// First byte (page aligned).
    pub start: u64,
    /// One past the last byte (page aligned).
    pub end: u64,
    /// Reads allowed.
    pub read: bool,
    /// Writes allowed.
    pub write: bool,
}

/// A requester id as Linux prints it (`bus:dev.fn`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Bdf(pub u16);

impl fmt::Display for Bdf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:02x}:{:02x}.{:x}",
            self.0 >> 8,
            (self.0 >> 3) & 0x1f,
            self.0 & 7
        )
    }
}

impl fmt::Debug for Bdf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

/// The requester id of `bus:dev.func` (`PCI_BUILD_BDF`).
#[must_use]
pub const fn devid(bus: u8, dev: u8, func: u8) -> u16 {
    ((bus as u16) << 8) | (((dev & 0x1f) as u16) << 3) | (func & 7) as u16
}

/// A well-formed table as QEMU 11 builds it for `-device amd-iommu` on q35
/// (`hw/i386/acpi-build.c` `build_amd_iommu()`, with a bus walk that found
/// nothing, so one "all devices" entry): `IVinfo` with `EFRSup` and a
/// 40-bit physical address size, an IVHD type 10h and an IVHD type 11h
/// carrying QEMU's EFR, both for the IOMMU function `00:03.0` with its
/// registers at `0xfed80000`; plus (not QEMU's) an IVMD asking that device
/// `00:04.0` keep `0x9f000..0xa0000` identity-mapped read/write, for
/// examples and tests.
#[must_use]
pub fn example() -> [u8; 152] {
    const LEN: usize = 152;
    let mut t = [0u8; LEN];
    t[0..4].copy_from_slice(b"IVRS");
    t[4..8].copy_from_slice(&(LEN as u32).to_le_bytes());
    t[8] = 1;
    t[10..16].copy_from_slice(b"BOCHS ");
    t[36..40].copy_from_slice(&(IVINFO_EFRSUP | (40 << 8)).to_le_bytes());
    let ivhd = |t: &mut [u8], at: usize, kind: u8, flags: u8, len: u16| {
        t[at] = kind;
        t[at + 1] = flags;
        t[at + 2..at + 4].copy_from_slice(&len.to_le_bytes());
        t[at + 4..at + 6].copy_from_slice(&devid(0, 3, 0).to_le_bytes());
        t[at + 6..at + 8].copy_from_slice(&0x40u16.to_le_bytes());
        t[at + 8..at + 16].copy_from_slice(&0xfed8_0000u64.to_le_bytes());
    };
    // IVHD 10h: HtTunEn, IotlbSup, PrefSup, PPRSup; 24-byte header, "all".
    ivhd(&mut t, 48, 0x10, 0x01 | 0x10 | 0x40 | 0x80, 28);
    // Feature reporting: GTSup, GASup (QEMU also shifts HATS/GATS of 48 past
    // bit 31 of this 32-bit field, which leaves nothing).
    t[68..72].copy_from_slice(&((1u32 << 2) | (1 << 6)).to_le_bytes());
    t[72] = IVHD_DEV_ALL;
    // IVHD 11h: 40-byte header with the EFR image, "all".
    ivhd(&mut t, 76, 0x11, 0x01 | 0x10, 44);
    let efr: u64 = 1 | 2 | (1 << 4) | (1 << 6) | (1 << 7) | (1 << 8) | (2 << 10) | (2 << 12);
    t[100..108].copy_from_slice(&efr.to_le_bytes());
    t[116] = IVHD_DEV_ALL;
    // IVMD 21h.
    t[120] = 0x21;
    t[121] = IVMD_FLAG_UNITY_MAP | IVMD_FLAG_IR | IVMD_FLAG_IW;
    t[122..124].copy_from_slice(&32u16.to_le_bytes());
    t[124..126].copy_from_slice(&devid(0, 4, 0).to_le_bytes());
    t[136..144].copy_from_slice(&0x9_f000u64.to_le_bytes());
    t[144..152].copy_from_slice(&0x1000u64.to_le_bytes());
    let sum = t.iter().fold(0u8, |s, b| s.wrapping_add(*b));
    t[9] = 0u8.wrapping_sub(sum);
    t
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn qemu_table_parses() {
        let t = example();
        let ivrs = Ivrs::parse(&t).unwrap();
        assert!(ivrs.efr_supported());
        assert_eq!(ivrs.pa_size(), 40);
        assert_eq!(ivrs.target_ivhd_type(), Some(0x11));
        let units: Vec<_> = ivrs.units().collect();
        assert_eq!(units.len(), 1);
        let u = units[0];
        assert_eq!((u.kind, u.devid, u.cap_ptr), (0x11, devid(0, 3, 0), 0x40));
        assert_eq!(u.mmio_base, 0xfed8_0000);
        assert_eq!(u.efr.map(|e| e >> 10 & 3), Some(2));
        assert!(!u.host_translation_disabled());
        assert_eq!(u.last_devid(), Ok(Some(0xffff)));
        assert_eq!(ivrs.last_devid(0), Ok(Some(0xffff)));
        assert_eq!(ivrs.last_devid(1), Ok(None));
        let r: Vec<_> = u.ranges(0xffff).collect();
        assert_eq!(
            r,
            [Ok(Covered {
                first: 0,
                last: 0xffff,
                flags: 0,
                ext: 0,
                alias: None
            })]
        );
        let blocks: Vec<_> = ivrs.blocks().collect();
        assert_eq!(blocks.len(), 3);
        let Ok(Block::Ivmd(m)) = blocks[2] else {
            panic!("IVMD")
        };
        assert_eq!(
            m.unity_map(0xffff),
            Some(UnityMap {
                first: devid(0, 4, 0),
                last: devid(0, 4, 0),
                start: 0x9_f000,
                end: 0xa_0000,
                read: true,
                write: true
            })
        );
        assert_eq!(ivrs.memory_definitions().count(), 1);
    }

    #[test]
    fn malformed_tables_are_errors() {
        let mut t = example();
        t[9] = t[9].wrapping_add(1);
        assert!(matches!(Ivrs::parse(&t), Err(IvrsError::Checksum(_))));
        assert!(matches!(
            Ivrs::parse(&t[..20]),
            Err(IvrsError::Truncated { .. })
        ));
        let mut t = example();
        t[0] = b'X';
        assert!(matches!(Ivrs::parse(&t), Err(IvrsError::Signature(_))));
        // A zero-length block: an error, not Linux's endless loop.
        let mut body = [0u8; 8];
        body[0] = 0x10;
        let mut b = Blocks::from_offset(&body, 0);
        assert_eq!(
            b.next(),
            Some(Err(IvrsError::Block {
                offset: 0,
                kind: 0x10
            }))
        );
        assert_eq!(b.next(), None);
        // An unknown variable-length entry.
        let e = [0x81u8, 0, 0, 0];
        let mut it = Entries::from_bytes(&e);
        assert_eq!(
            it.next(),
            Some(Err(IvrsError::Entry {
                offset: 0,
                kind: 0x81
            }))
        );
        assert_eq!(it.next(), None);
    }

    #[test]
    fn entries_and_ranges() {
        let mut e = Vec::new();
        e.extend_from_slice(&[IVHD_DEV_SELECT, 0x08, 0x00, 0x00]); // 00:01.0
        e.extend_from_slice(&[IVHD_DEV_SELECT_RANGE_START, 0x00, 0x01, 0x40]); // 01:00.0, LINT0
        e.extend_from_slice(&[IVHD_DEV_RANGE_END, 0xff, 0x01, 0x00]); // 01:1f.7
        e.extend_from_slice(&[IVHD_DEV_ALIAS_RANGE, 0x00, 0x02, 0x00, 0, 0x10, 0x00, 0]); // 02:.. -> 00:02.0
        e.extend_from_slice(&[IVHD_DEV_RANGE_END, 0xff, 0x02, 0x00]);
        e.extend_from_slice(&[IVHD_DEV_SPECIAL, 0, 0, 0xd7, 0x21, 0xa0, 0x00, 1]); // IOAPIC 0x21 at 00:14.0
        e.extend_from_slice(&[IVHD_DEV_EXT_SELECT, 0x18, 0x00, 0x00, 0, 0, 0, 0x10]);
        let mut hid = [0u8; 24];
        hid[0] = IVHD_DEV_ACPI_HID;
        hid[1..3].copy_from_slice(&0x00a5u16.to_le_bytes());
        hid[4..12].copy_from_slice(b"AMDI0020");
        hid[20] = 2;
        hid[21] = 2;
        hid[22..24].copy_from_slice(b"ID");
        e.extend_from_slice(&hid);
        let es: Vec<_> = Entries::from_bytes(&e).map(Result::unwrap).collect();
        assert_eq!(es.len(), 8);
        assert_eq!(
            es[5],
            DeviceEntry::Special {
                handle: 0x21,
                devid: 0xa0,
                variety: IVHD_SPECIAL_IOAPIC,
                flags: 0xd7
            }
        );
        assert!(matches!(es[7], DeviceEntry::AcpiHid { devid: 0xa5, uid, .. } if uid == b"ID"));
        let mut block = Vec::from([0x10u8, 0, 0, 0]);
        block.extend_from_slice(&[0; 20]);
        block.extend_from_slice(&e);
        let len = block.len() as u16;
        block[2..4].copy_from_slice(&len.to_le_bytes());
        let Some(Ok(Block::Ivhd(h))) = Blocks::from_offset(&block, 0).next() else {
            panic!("IVHD")
        };
        assert_eq!(h.last_devid(), Ok(Some(0x2ff)));
        let r: Vec<_> = h.ranges(0x2ff).map(Result::unwrap).collect();
        assert_eq!(
            r[0],
            Covered {
                first: 8,
                last: 8,
                flags: 0,
                ext: 0,
                alias: None
            }
        );
        assert_eq!(
            r[1],
            Covered {
                first: 0x100,
                last: 0x1ff,
                flags: 0x40,
                ext: 0,
                alias: None
            }
        );
        assert_eq!(
            r[2],
            Covered {
                first: 0x200,
                last: 0x2ff,
                flags: 0,
                ext: 0,
                alias: Some(0x10)
            }
        );
        assert_eq!(r[3].first, 0xa0);
        assert_eq!(r[4].ext, 0x1000_0000);
        assert_eq!(r.len(), 6);
    }

    #[test]
    fn unity_maps() {
        let m = Ivmd {
            kind: 0x22,
            flags: IVMD_FLAG_UNITY_MAP | IVMD_FLAG_IR,
            devid: 0x10,
            aux: 0x17,
            segment: 0,
            start: 0x9_f123,
            length: 0x10,
        };
        assert_eq!(
            m.unity_map(0xffff),
            Some(UnityMap {
                first: 0x10,
                last: 0x17,
                start: 0xa_0000,
                end: 0xa_1000,
                read: true,
                write: false
            })
        );
        let excl = Ivmd {
            kind: 0x20,
            flags: IVMD_FLAG_EXCL_RANGE,
            ..m
        };
        let u = excl.unity_map(0xff).unwrap();
        assert!(u.read && u.write && u.first == 0 && u.last == 0xff);
        assert_eq!(Ivmd { flags: 0, ..m }.unity_map(0), None);
        assert_eq!(std::format!("{}", Bdf(devid(0, 0x14, 0))), "00:14.0");
    }
}
