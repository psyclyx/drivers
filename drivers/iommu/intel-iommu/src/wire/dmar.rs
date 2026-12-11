//! The ACPI DMA Remapping Reporting table (VT-d §8; Linux
//! `include/acpi/actbl1.h` `struct acpi_table_dmar` and its subtables,
//! `dmar.c` `parse_dmar_table()`, `dmar_walk_remapping_entries()`,
//! `dmar_parse_one_drhd()`, `dmar_parse_one_rmrr()`).
//!
//! A pure codec over the bytes the embedder found through its ACPI tables
//! (`RSDT`/`XSDT` → signature `DMAR`). Nothing here touches hardware; a
//! malformed table is an error value, never a panic or an endless walk.
//!
//! ```
//! use intel_iommu::wire::dmar::{Dmar, Structure};
//! # let bytes = intel_iommu::wire::dmar::example();
//! let dmar = Dmar::parse(&bytes)?;
//! assert_eq!(dmar.host_address_width(), 39);
//! for s in dmar.structures() {
//!     if let Structure::Drhd(unit) = s? {
//!         assert_eq!(unit.address, 0xfed9_0000);
//!         assert!(unit.include_all());
//!     }
//! }
//! # Ok::<(), intel_iommu::wire::dmar::DmarError>(())
//! ```

use core::fmt;

use super::caps::SourceId;

/// The common ACPI table header plus the DMAR fields
/// (`sizeof(struct acpi_table_dmar)`).
pub const DMAR_HEADER_LEN: usize = 48;
/// `ACPI_SIG_DMAR`.
pub const DMAR_SIGNATURE: [u8; 4] = *b"DMAR";
/// `ACPI_DMAR_INTR_REMAP`.
pub const ACPI_DMAR_INTR_REMAP: u8 = 1 << 0;
/// `ACPI_DMAR_X2APIC_OPT_OUT`.
pub const ACPI_DMAR_X2APIC_OPT_OUT: u8 = 1 << 1;
/// `ACPI_DMAR_INCLUDE_ALL`: the DRHD covers every device of its segment
/// not claimed by another DRHD.
pub const ACPI_DMAR_INCLUDE_ALL: u8 = 1 << 0;
/// `PAGE_SHIFT` on x86, for Linux's "Invalid DMAR haw" check.
const PAGE_SHIFT: u8 = 12;

/// Why a table did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmarError {
    /// Fewer bytes than a header, or than the header's `length` claims.
    Truncated {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
    /// The signature is not `DMAR`.
    Signature([u8; 4]),
    /// The bytes do not sum to zero.
    Checksum(u8),
    /// The host address width is below `PAGE_SHIFT - 1` ("Invalid DMAR haw").
    Width(u8),
    /// A remapping structure runs past the end of the table ("Record passes
    /// table end").
    RecordPastEnd {
        /// Offset of the structure.
        offset: usize,
    },
    /// A remapping structure too short for its type.
    RecordTooShort {
        /// Offset of the structure.
        offset: usize,
        /// Its type.
        kind: u16,
    },
    /// A device scope entry that is shorter than its header or runs past
    /// its structure.
    Scope {
        /// Offset of the entry within the structure.
        offset: usize,
    },
}

impl fmt::Display for DmarError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Truncated { need, have } => {
                write!(f, "truncated: need {need} bytes, have {have}")
            }
            Self::Signature(s) => write!(f, "signature {s:02x?} is not DMAR"),
            Self::Checksum(c) => write!(f, "checksum off by {c:#04x}"),
            Self::Width(w) => write!(f, "invalid host address width {}", u16::from(w) + 1),
            Self::RecordPastEnd { offset } => write!(f, "record at {offset:#x} passes table end"),
            Self::RecordTooShort { offset, kind } => {
                write!(f, "record of type {kind} at {offset:#x} too short")
            }
            Self::Scope { offset } => write!(f, "malformed device scope at {offset:#x}"),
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

/// A parsed DMAR table, borrowing its bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dmar<'a> {
    bytes: &'a [u8],
}

impl<'a> Dmar<'a> {
    /// Check the header (signature, length, checksum, width) of the table
    /// at the start of `bytes`. Bytes past the header's `length` are
    /// ignored.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, DmarError> {
        if bytes.len() < DMAR_HEADER_LEN {
            return Err(DmarError::Truncated {
                need: DMAR_HEADER_LEN,
                have: bytes.len(),
            });
        }
        let sig = [bytes[0], bytes[1], bytes[2], bytes[3]];
        if sig != DMAR_SIGNATURE {
            return Err(DmarError::Signature(sig));
        }
        let len = u32_at(bytes, 4) as usize;
        if len < DMAR_HEADER_LEN || len > bytes.len() {
            return Err(DmarError::Truncated {
                need: len.max(DMAR_HEADER_LEN),
                have: bytes.len(),
            });
        }
        let bytes = &bytes[..len];
        let sum = bytes.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        if sum != 0 {
            return Err(DmarError::Checksum(sum));
        }
        let width = bytes[36];
        if width < PAGE_SHIFT - 1 {
            return Err(DmarError::Width(width));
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
    /// The OEM id.
    #[must_use]
    pub fn oem_id(&self) -> [u8; 6] {
        let mut id = [0; 6];
        id.copy_from_slice(&self.bytes[10..16]);
        id
    }
    /// The host address width in bits (`width + 1`, Linux "Host address
    /// width %d").
    #[must_use]
    pub fn host_address_width(&self) -> u16 {
        u16::from(self.bytes[36]) + 1
    }
    /// The flags (`ACPI_DMAR_INTR_REMAP`, `ACPI_DMAR_X2APIC_OPT_OUT`, ...).
    #[must_use]
    pub fn flags(&self) -> u8 {
        self.bytes[37]
    }
    /// The remapping structures, in table order.
    #[must_use]
    pub fn structures(&self) -> Structures<'a> {
        Structures {
            bytes: self.bytes,
            offset: DMAR_HEADER_LEN,
        }
    }
    /// The hardware units (DRHDs), skipping everything else and stopping at
    /// the first malformed structure.
    pub fn units(&self) -> impl Iterator<Item = Drhd<'a>> + use<'a> {
        self.structures()
            .map_while(Result::ok)
            .filter_map(|s| match s {
                Structure::Drhd(d) => Some(d),
                _ => None,
            })
    }
}

/// Iterator over the remapping structures (`dmar_walk_remapping_entries()`).
///
/// A zero-length structure ends the walk ("Avoid looping forever on bad
/// ACPI tables"); one that passes the table end yields an error and ends
/// it. One shorter than its 4-byte header does too. Types Linux does not know (7 and up) come back as
/// [`Structure::Unknown`] ("continue for forward compatibility").
#[derive(Debug, Clone)]
pub struct Structures<'a> {
    bytes: &'a [u8],
    offset: usize,
}

#[cfg(kani)]
impl<'a> Structures<'a> {
    /// A walk of `bytes` from `offset`, for proofs that skip the header.
    pub(crate) const fn from_offset(bytes: &'a [u8], offset: usize) -> Self {
        Self { bytes, offset }
    }
}

impl<'a> Iterator for Structures<'a> {
    type Item = Result<Structure<'a>, DmarError>;

    fn next(&mut self) -> Option<Self::Item> {
        let at = self.offset;
        if at + 4 > self.bytes.len() {
            return None;
        }
        let kind = u16_at(self.bytes, at);
        let len = u16_at(self.bytes, at + 2) as usize;
        if len == 0 {
            self.offset = self.bytes.len();
            return None;
        }
        // Shorter than its own header: Linux would step into the middle of
        // this record; stop with an error instead.
        if len < 4 {
            self.offset = self.bytes.len();
            return Some(Err(DmarError::RecordTooShort { offset: at, kind }));
        }
        if at + len > self.bytes.len() {
            self.offset = self.bytes.len();
            return Some(Err(DmarError::RecordPastEnd { offset: at }));
        }
        self.offset = at + len;
        let rec = &self.bytes[at..at + len];
        Some(Structure::decode(kind, rec).ok_or(DmarError::RecordTooShort { offset: at, kind }))
    }
}

/// One remapping structure (`enum acpi_dmar_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Structure<'a> {
    /// Type 0: a DMA remapping hardware unit.
    Drhd(Drhd<'a>),
    /// Type 1: reserved memory a device keeps using (an RMRR).
    Rmrr(Rmrr<'a>),
    /// Type 2: root ports with ATS.
    Atsr(Atsr<'a>),
    /// Type 3: a unit's NUMA proximity domain.
    Rhsa(Rhsa),
    /// Type 4: an ACPI namespace device.
    Andd(Andd<'a>),
    /// Type 5: SoC-integrated address translation caches.
    Satc(Satc<'a>),
    /// Any other type, with its bytes (header included).
    Unknown {
        /// The type.
        kind: u16,
        /// The structure.
        bytes: &'a [u8],
    },
}

impl<'a> Structure<'a> {
    fn decode(kind: u16, rec: &'a [u8]) -> Option<Self> {
        let len = rec.len();
        Some(match kind {
            0 if len >= 16 => Self::Drhd(Drhd {
                flags: rec[4],
                size: rec[5],
                segment: u16_at(rec, 6),
                address: u64_at(rec, 8),
                scopes: Scopes::new(&rec[16..]),
            }),
            1 if len >= 24 => Self::Rmrr(Rmrr {
                segment: u16_at(rec, 6),
                base: u64_at(rec, 8),
                end: u64_at(rec, 16),
                scopes: Scopes::new(&rec[24..]),
            }),
            2 if len >= 8 => Self::Atsr(Atsr {
                flags: rec[4],
                segment: u16_at(rec, 6),
                scopes: Scopes::new(&rec[8..]),
            }),
            3 if len >= 20 => Self::Rhsa(Rhsa {
                base: u64_at(rec, 8),
                proximity_domain: u32_at(rec, 16),
            }),
            4 if len >= 8 => Self::Andd(Andd {
                device_number: rec[7],
                name: &rec[8..],
            }),
            5 if len >= 8 => Self::Satc(Satc {
                flags: rec[4],
                segment: u16_at(rec, 6),
                scopes: Scopes::new(&rec[8..]),
            }),
            0..=5 => return None,
            _ => Self::Unknown { kind, bytes: rec },
        })
    }
}

/// A DMA remapping hardware unit definition (`struct acpi_dmar_hardware_unit`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drhd<'a> {
    /// Flags (`ACPI_DMAR_INCLUDE_ALL`).
    pub flags: u8,
    /// Register set size: `2^size` 4 KiB pages.
    pub size: u8,
    /// PCI segment.
    pub segment: u16,
    /// Register base address.
    pub address: u64,
    /// The devices it covers (when not `INCLUDE_ALL`).
    pub scopes: Scopes<'a>,
}

impl Drhd<'_> {
    /// Covers every device of the segment no other unit lists.
    #[must_use]
    pub const fn include_all(&self) -> bool {
        self.flags & ACPI_DMAR_INCLUDE_ALL != 0
    }
    /// Bytes of register space (`1 << (size + 12)`, `dmaru->reg_size`);
    /// saturates for sizes beyond 51.
    #[must_use]
    pub const fn register_bytes(&self) -> u64 {
        if self.size >= 52 {
            u64::MAX
        } else {
            1 << (self.size as u32 + 12)
        }
    }
}

/// A reserved memory region (`struct acpi_dmar_reserved_memory`): memory
/// the listed devices DMA to without the OS's involvement (USB legacy
/// emulation, integrated graphics stolen memory), which Linux keeps
/// identity-mapped for them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rmrr<'a> {
    /// PCI segment.
    pub segment: u16,
    /// First byte (4 KiB aligned).
    pub base: u64,
    /// Last byte (`end_address`, inclusive).
    pub end: u64,
    /// The devices that use it.
    pub scopes: Scopes<'a>,
}

/// Root ports whose devices may use ATS (`struct acpi_dmar_atsr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Atsr<'a> {
    /// Flags (`ACPI_DMAR_ALL_PORTS`).
    pub flags: u8,
    /// PCI segment.
    pub segment: u16,
    /// The root ports.
    pub scopes: Scopes<'a>,
}

/// A unit's proximity domain (`struct acpi_dmar_rhsa`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rhsa {
    /// The unit's register base.
    pub base: u64,
    /// Its proximity domain.
    pub proximity_domain: u32,
}

/// An ACPI namespace device (`struct acpi_dmar_andd`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Andd<'a> {
    /// The enumeration id device scopes refer to.
    pub device_number: u8,
    /// The object name, NUL-terminated within the structure (Linux rejects
    /// one that is not: "ANDD object name is not NUL-terminated").
    pub name: &'a [u8],
}

impl<'a> Andd<'a> {
    /// The name up to its NUL, or `None` if it has none.
    #[must_use]
    pub fn name(&self) -> Option<&'a [u8]> {
        self.name
            .iter()
            .position(|b| *b == 0)
            .map(|n| &self.name[..n])
    }
}

/// SoC-integrated address translation caches (`struct acpi_dmar_satc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Satc<'a> {
    /// Flags (`ATC_REQUIRED`).
    pub flags: u8,
    /// PCI segment.
    pub segment: u16,
    /// The devices.
    pub scopes: Scopes<'a>,
}

/// The device scope entries of a structure (`struct acpi_dmar_device_scope`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scopes<'a> {
    bytes: &'a [u8],
}

impl<'a> Scopes<'a> {
    const fn new(bytes: &'a [u8]) -> Self {
        Self { bytes }
    }
    /// Scope entries in `bytes`, for proofs.
    #[cfg(kani)]
    pub(crate) const fn from_bytes(bytes: &'a [u8]) -> Self {
        Self { bytes }
    }
    /// Iterate the entries.
    #[must_use]
    pub fn iter(&self) -> ScopeIter<'a> {
        ScopeIter {
            bytes: self.bytes,
            offset: 0,
        }
    }
}

impl<'a> IntoIterator for &Scopes<'a> {
    type Item = Result<DeviceScope<'a>, DmarError>;
    type IntoIter = ScopeIter<'a>;
    fn into_iter(self) -> ScopeIter<'a> {
        self.iter()
    }
}

impl<'a> IntoIterator for Scopes<'a> {
    type Item = Result<DeviceScope<'a>, DmarError>;
    type IntoIter = ScopeIter<'a>;
    fn into_iter(self) -> ScopeIter<'a> {
        self.iter()
    }
}

/// Iterator over device scope entries; a malformed entry yields an error
/// and ends the walk.
#[derive(Debug, Clone)]
pub struct ScopeIter<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> Iterator for ScopeIter<'a> {
    type Item = Result<DeviceScope<'a>, DmarError>;

    fn next(&mut self) -> Option<Self::Item> {
        let at = self.offset;
        if at >= self.bytes.len() {
            return None;
        }
        let rest = &self.bytes[at..];
        let len = if rest.len() >= 2 { rest[1] as usize } else { 0 };
        // Header (6 bytes) plus whole (device, function) pairs.
        if rest.len() < 6 || len < 6 || len > rest.len() || (len - 6) % 2 != 0 {
            self.offset = self.bytes.len();
            return Some(Err(DmarError::Scope { offset: at }));
        }
        self.offset = at + len;
        Some(Ok(DeviceScope {
            kind: ScopeKind::from_raw(rest[0]),
            flags: rest[2],
            enumeration_id: rest[4],
            start_bus: rest[5],
            path: &rest[6..len],
        }))
    }
}

/// What a device scope entry names (`enum acpi_dmar_scope_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScopeKind {
    /// A PCI endpoint.
    Endpoint,
    /// A PCI-PCI bridge: everything below it.
    Bridge,
    /// An I/O APIC (enumeration id = its APIC id).
    IoApic,
    /// An HPET block (enumeration id = its number).
    Hpet,
    /// An ACPI namespace device (enumeration id = an ANDD's device number).
    Namespace,
    /// Anything else.
    Other(u8),
}

impl ScopeKind {
    /// From the `entry_type` byte.
    #[must_use]
    pub const fn from_raw(b: u8) -> Self {
        match b {
            1 => Self::Endpoint,
            2 => Self::Bridge,
            3 => Self::IoApic,
            4 => Self::Hpet,
            5 => Self::Namespace,
            o => Self::Other(o),
        }
    }
}

/// One device scope entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceScope<'a> {
    /// What it names.
    pub kind: ScopeKind,
    /// Flags.
    pub flags: u8,
    /// I/O APIC id, HPET number or ANDD device number.
    pub enumeration_id: u8,
    /// The bus the path starts on.
    pub start_bus: u8,
    /// `(device, function)` pairs (`struct acpi_dmar_pci_path`), raw.
    pub path: &'a [u8],
}

impl DeviceScope<'_> {
    /// The path's `(device, function)` hops.
    pub fn hops(&self) -> impl Iterator<Item = (u8, u8)> + '_ {
        self.path.as_chunks::<2>().0.iter().map(|p| (p[0], p[1]))
    }

    /// The requester id the path ends at, following each hop but the last
    /// through a bridge: `secondary(bus, dev, func)` returns the secondary
    /// bus number of the bridge at that address (its configuration space
    /// `PCI_SECONDARY_BUS`), or `None` if there is none (Linux
    /// `dmar_match_pci_path()` gives up the same way). `None` for an empty
    /// path.
    pub fn resolve(&self, mut secondary: impl FnMut(u8, u8, u8) -> Option<u8>) -> Option<SourceId> {
        let mut bus = self.start_bus;
        let mut hops = self.hops().peekable();
        while let Some((dev, func)) = hops.next() {
            if hops.peek().is_none() {
                return Some(SourceId::new(bus, dev, func));
            }
            bus = secondary(bus, dev, func)?;
        }
        None
    }
}

/// A well-formed table as QEMU's q35 with `-device intel-iommu` builds it
/// (`hw/i386/acpi-build.c` `build_dmar_q35()`: one `INCLUDE_ALL` DRHD at
/// `0xfed90000`, host address width 39, interrupt remapping flagged, an
/// I/O APIC scope), for examples and tests.
#[must_use]
pub fn example() -> [u8; 72] {
    let mut t = [0u8; 72];
    t[0..4].copy_from_slice(b"DMAR");
    t[4..8].copy_from_slice(&72u32.to_le_bytes());
    t[8] = 1;
    t[10..16].copy_from_slice(b"BOCHS ");
    t[36] = 38; // host address width 39
    t[37] = ACPI_DMAR_INTR_REMAP;
    // DRHD: type 0, length 24, INCLUDE_ALL, size 0, segment 0, address.
    t[48..50].copy_from_slice(&0u16.to_le_bytes());
    t[50..52].copy_from_slice(&24u16.to_le_bytes());
    t[52] = ACPI_DMAR_INCLUDE_ALL;
    t[56..64].copy_from_slice(&0xfed9_0000u64.to_le_bytes());
    // I/O APIC scope: type 3, length 8, enumeration id 0, bus 0xff, path 00:14.0.
    t[64] = 3;
    t[65] = 8;
    t[68] = 0;
    t[69] = 0xff;
    t[70] = 0;
    t[71] = 0;
    let sum = t.iter().fold(0u8, |s, b| s.wrapping_add(*b));
    t[9] = 0u8.wrapping_sub(sum);
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qemu_table_parses() {
        let t = example();
        let d = Dmar::parse(&t).unwrap();
        assert_eq!(d.host_address_width(), 39);
        assert_eq!(d.flags(), ACPI_DMAR_INTR_REMAP);
        let units: std::vec::Vec<_> = d.units().collect();
        assert_eq!(units.len(), 1);
        assert_eq!(units[0].address, 0xfed9_0000);
        assert_eq!(units[0].register_bytes(), 4096);
        let scopes: std::vec::Vec<_> = units[0].scopes.iter().collect();
        assert_eq!(scopes.len(), 1);
        let s = scopes[0].unwrap();
        assert_eq!(s.kind, ScopeKind::IoApic);
        assert_eq!(s.resolve(|_, _, _| None), Some(SourceId::new(0xff, 0, 0)));
    }

    #[test]
    fn malformed_tables_are_errors() {
        let mut t = example();
        t[9] = t[9].wrapping_add(1);
        assert!(matches!(Dmar::parse(&t), Err(DmarError::Checksum(_))));
        assert!(matches!(
            Dmar::parse(&t[..20]),
            Err(DmarError::Truncated { .. })
        ));
        let mut t = example();
        t[0] = b'X';
        assert!(matches!(Dmar::parse(&t), Err(DmarError::Signature(_))));
    }

    #[test]
    fn bridges_are_followed() {
        let path = [2u8, 0, 0, 1];
        let s = DeviceScope {
            kind: ScopeKind::Endpoint,
            flags: 0,
            enumeration_id: 0,
            start_bus: 0,
            path: &path,
        };
        assert_eq!(
            s.resolve(|bus, dev, func| (bus == 0 && dev == 2 && func == 0).then_some(5)),
            Some(SourceId::new(5, 0, 1))
        );
        assert_eq!(s.resolve(|_, _, _| None), None);
    }
}
