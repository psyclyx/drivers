//! SMP2P v1. linux: struct smp2p_smem_item, qcom_smp2p_negotiate.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::{Barrier, DmaBuffer, Fence};
/// Protocol signature "$SMP".
pub const MAGIC: u32 = 0x504d_5324;
/// Version 1 offers restart acknowledgment.
pub const VERSION: u8 = 1;
/// Same layout. A restart of the peer clears the signals it had set.
/// linux: SMP2P_VERSION_2.
pub const VERSION_2: u8 = 2;
/// SMP2P_FEATURE_SSR_ACK.
pub const SSR_ACK: u32 = 1;
/// Remote signals completion of a restart by toggling bit 0.
pub const RESTART_DONE: u32 = 1;
/// Local acknowledgment mirrors it at bit 1.
pub const RESTART_ACK: u32 = 2;
/// Maximum entries per processor.
pub const MAX: usize = 16;
const FIRST: usize = 20;
const ENTRY: usize = 20;
/// Unpadded V1 SMEM allocation size.
pub const SIZE: usize = FIRST + ENTRY * MAX;
const BAD: Error = Error::Device(Fault::Entries);
/// Zero-padded name. An empty default is reserved for vacant slots.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Name([u8; 16]);
impl Name {
    /// Validate and pad a nonempty C string without its terminating null.
    pub fn new(bytes: &[u8]) -> Result<Self> {
        if bytes.is_empty() || bytes.len() >= 16 || bytes.contains(&0) {
            return Err(Error::Invalid(Invalid::Name));
        }
        let mut name = Self::default();
        name.0[..bytes.len()].copy_from_slice(bytes);
        Ok(name)
    }
    /// Name without padding.
    pub fn bytes(&self) -> &[u8] {
        &self.0[..self.0.iter().position(|&v| v == 0).unwrap_or(16)]
    }
    pub(crate) const fn empty(self) -> bool {
        self.0[0] == 0
    }
}
/// Named 32-bit signal bank.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Entry {
    /// Service or client name.
    pub name: Name,
    /// Current signal levels.
    pub value: u32,
}

impl Entry {
    /// Construct an initial output.
    pub fn new(name: &[u8], value: u32) -> Result<Self> {
        Ok(Self {
            name: Name::new(name)?,
            value,
        })
    }
}
/// Validated input state. The remote may add names later.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    entries: [Entry; MAX],
    count: u8,
    /// Protocol version of the peer.
    pub version: u8,
    /// Peer protocol capabilities.
    pub features: u32,
    /// Restart signaling flags.
    pub flags: u32,
}
impl Snapshot {
    /// Currently published entries.
    pub fn entries(&self) -> &[Entry] {
        &self.entries[..usize::from(self.count)]
    }
    /// Lookup by validated name.
    pub fn value(&self, name: Name) -> Option<u32> {
        self.entries()
            .iter()
            .find(|e| e.name == name)
            .map(|e| e.value)
    }
    /// Read a complete version 1 snapshot. Returns None until the version is
    /// published. The remote's local ID must be this endpoint's remote ID.
    pub fn read(
        mem: &impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        local: u16,
        remote: u16,
    ) -> Result<Option<Self>> {
        Self::read_up_to(mem, h, local, remote, VERSION)
    }
    /// Like [`Snapshot::read`], accepting protocol versions up to `newest`.
    pub fn read_up_to(
        mem: &impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        local: u16,
        remote: u16,
        newest: u8,
    ) -> Result<Option<Self>> {
        let bad = Error::Device(Fault::Header);
        if mem.len() < FIRST {
            return Err(bad);
        }
        mem.sync_for_cpu(4, 4);
        let v = mem.read_u32_le(4);
        let version = match v as u8 {
            0 => return Ok(None),
            n if n <= newest => n,
            other => return Err(Error::Unsupported(Unsupported::Version(other))),
        };
        h.fence(Fence::DmaRead);
        mem.sync_for_cpu(0, FIRST);
        if mem.read_u32_le(0) != MAGIC
            || mem.read_u16_le(8) != remote
            || mem.read_u16_le(10) != local
        {
            return Err(bad);
        }
        let total = usize::from(mem.read_u16_le(12));
        let count = usize::from(mem.read_u16_le(14));
        if total == 0 || total > MAX || count > total || FIRST + total * ENTRY > mem.len() {
            return Err(BAD);
        }
        h.fence(Fence::DmaRead);
        let mut state = Self {
            version,
            features: v >> 8,
            flags: mem.read_u32_le(16),
            count: count as u8,
            entries: [Entry::default(); MAX],
        };
        mem.sync_for_cpu(FIRST, count * ENTRY);
        for index in 0..count {
            let addr = FIRST + index * ENTRY;
            let mut raw = [0; 16];
            mem.read_bytes(addr, &mut raw);
            let name = Name::new(Name(raw).bytes()).map_err(|_| BAD)?;
            if state.entries[..index].iter().any(|e| e.name == name) {
                return Err(BAD);
            }
            state.entries[index] = Entry {
                name,
                value: mem.read_u32_le(addr + 16),
            };
        }
        // Reinitialization invalidates the entry set.
        h.fence(Fence::DmaRead);
        mem.sync_for_cpu(4, 4);
        if mem.read_u32_le(4) as u8 != version {
            return Ok(None);
        }
        Ok(Some(state))
    }
}
pub(crate) fn validate(entries: &[Entry]) -> Result<()> {
    if entries.len() > MAX {
        return Err(Error::Invalid(Invalid::Count));
    }
    for (i, entry) in entries.iter().enumerate() {
        if entry.name.empty() || entries[..i].iter().any(|e| e.name == entry.name) {
            return Err(Error::Invalid(Invalid::Name));
        }
    }
    Ok(())
}
pub(crate) fn publish(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    local: u16,
    remote: u16,
    version: u8,
    features: u32,
    entries: &[Entry],
) {
    mem.write_u32_le(4, 0);
    mem.sync_for_device(4, 4);
    h.fence(Fence::DmaWrite);
    mem.zero(0, SIZE);
    mem.write_u32_le(0, MAGIC);
    mem.write_u16_le(8, local);
    mem.write_u16_le(10, remote);
    mem.write_u16_le(12, MAX as u16);
    mem.write_u16_le(14, entries.len() as u16);
    for (i, entry) in entries.iter().enumerate() {
        let addr = FIRST + i * ENTRY;
        mem.write_bytes(addr, &entry.name.0);
        mem.write_u32_le(addr + 16, entry.value);
    }
    mem.sync_for_device(0, SIZE);
    h.fence(Fence::DmaWrite);
    set_features(mem, version, features);
}
pub(crate) fn set_features(mem: &mut impl DmaBuffer, version: u8, features: u32) {
    mem.write_u32_le(4, features << 8 | u32::from(version) | u32::from(VERSION));
    mem.sync_for_device(4, 4);
}
pub(crate) const fn replace(old: u32, mask: u32, value: u32) -> u32 {
    (old & !mask) | (value & mask)
}
pub(crate) fn update(
    mem: &mut impl DmaBuffer,
    offset: usize,
    mask: u32,
    value: u32,
) -> (u32, bool) {
    mem.sync_for_cpu(offset, 4);
    let old = mem.read_u32_le(offset);
    let next = replace(old, mask, value);
    if old != next {
        mem.write_u32_le(offset, next);
        mem.sync_for_device(offset, 4);
    }
    (next, old != next)
}
pub(crate) const fn value_offset(index: u8) -> usize {
    FIRST + ENTRY * index as usize + 16
}
