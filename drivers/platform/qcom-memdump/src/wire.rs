//! LP64 little-endian table layout. linux: memory_dump.h and
//! memory_dump_v2.c, mem_dump_alloc and register_dump_table_entry.
use crate::{Invalid, Result};
use hw::{BusAddr, DmaBuffer, Segment};
/// MSM_DUMP_MAKE_VERSION(2, 0).
pub const VERSION: u32 = 2 << 20;
/// MAX_NUM_ENTRIES. This is a count, not a bound on a client's ID.
pub const MAX_ENTRIES: usize = 0x150;
/// Size of msm_dump_entry in bytes.
pub const ENTRY: usize = 48;
/// Size of msm_dump_table including all entries.
pub const TABLE: usize = 8 + MAX_ENTRIES * ENTRY;
/// Size of msm_dump_data including its ABI tail padding.
pub const HEADER: usize = 64;
/// Start of the records following the root and apps tables.
pub const FIRST: usize = 2 * TABLE;
/// Bytes in an msm_dump_data name field including its terminator.
pub const NAME: usize = 32;
/// Firmware alignment for the complete reservation.
pub const PAGE: usize = 4096;
/// Identifier of the applications processor subtable.
pub const APPS: u32 = 0;
/// Identifier for a CPU subsystem register capture.
pub const CPUSS: u32 = 0xef;
/// MSM_DUMP_TYPE_DATA.
pub const DATA: u32 = 0;
/// MSM_DUMP_TYPE_TABLE.
pub const DIRECTORY: u32 = 1;

/// A firmware-assigned record ID and its authorized output size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<'a> {
    /// Client ID, independent of the entry index.
    pub id: u32,
    /// Firmware-visible identifier, at most 31 bytes.
    pub name: &'a str,
    /// Reserved payload bytes.
    pub bytes: u32,
}
impl Record<'_> {
    fn end(self, at: usize) -> Result<usize> {
        if self.name.len() >= NAME || self.name.as_bytes().contains(&0) {
            return Err(Invalid::Name.into());
        }
        if self.bytes == 0 || !self.bytes.is_multiple_of(4) {
            return Err(Invalid::Size.into());
        }
        advance(at, self.bytes)
    }
}
pub(crate) fn advance(at: usize, bytes: u32) -> Result<usize> {
    at.checked_add(HEADER)
        .and_then(|start| start.checked_add(bytes as usize))
        .ok_or_else(|| Invalid::Size.into())
}
pub(crate) fn align(n: usize) -> Result<usize> {
    n.checked_next_multiple_of(PAGE)
        .ok_or_else(|| Invalid::Size.into())
}
/// Exact page-rounded reservation size, including both complete tables.
/// No implicit padding is inserted between consecutive payloads.
pub fn required(records: &[Record<'_>]) -> Result<usize> {
    if records.len() > MAX_ENTRIES {
        return Err(Invalid::Capacity.into());
    }
    let end = records.iter().try_fold(FIRST, |at, r| r.end(at))?;
    align(end)
}
/// Check the entire physical reservation, including its last page.
pub(crate) fn address(base: BusAddr, bytes: usize) -> Result<()> {
    if base.0 == 0 || !base.is_aligned(PAGE as u64) || base.0.checked_add(bytes as u64).is_none() {
        return Err(Invalid::Address.into());
    }
    Ok(())
}
/// One payload's position in the reserved area.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot<'a> {
    /// Metadata supplied by the client.
    pub record: Record<'a>,
    /// Offset from the beginning of the reservation to the payload.
    pub offset: usize,
    /// Physical segment excluding the msm_dump_data header.
    pub payload: Segment,
}
/// Used after checking the complete layout in the constructor.
pub(crate) fn slot<'a>(records: &[Record<'a>], base: BusAddr, index: usize) -> Result<Slot<'a>> {
    let record = *records.get(index).ok_or(Invalid::Index)?;
    let start = records[..index]
        .iter()
        .try_fold(FIRST, |at, r| advance(at, r.bytes))?;
    let offset = start.checked_add(HEADER).ok_or(Invalid::Size)?;
    let addr = base.0.checked_add(offset as u64).ok_or(Invalid::Address)?;
    Ok(Slot {
        record,
        offset,
        payload: Segment::new(BusAddr(addr), record.bytes),
    })
}
fn entry(d: &mut impl DmaBuffer, table: usize, index: usize, id: u32, kind: u32, addr: u64) {
    let at = table + 8 + index * ENTRY;
    d.write_u32_le(at, id);
    d.write_u32_le(at + 36, kind);
    d.write_u64_le(at + 40, addr);
}
/// linux: init_memory_dump. Finish every referenced object before
/// incrementing either count. The caller owns an exclusive reservation.
pub(crate) fn prepare(d: &mut impl DmaBuffer, records: &[Record<'_>], bytes: usize) {
    d.zero(0, bytes);
    let base = d.bus_addr().0;
    d.write_u32_le(0, VERSION);
    d.write_u32_le(TABLE, VERSION);
    let mut at = FIRST;
    for (i, r) in records.iter().enumerate() {
        // msm_dump_data: version, magic, name, address, length, reserved.
        if !r.name.is_empty() {
            d.write_bytes(at + 8, r.name.as_bytes());
        }
        d.write_u64_le(at + 40, base + (at + HEADER) as u64);
        d.write_u64_le(at + 48, u64::from(r.bytes));
        entry(d, TABLE, i, r.id, DATA, base + at as u64);
        at += HEADER + r.bytes as usize;
    }
    d.write_u32_le(TABLE + 4, records.len() as u32);
    entry(d, 0, 0, APPS, DIRECTORY, base + TABLE as u64);
    d.write_u32_le(4, 1);
}
