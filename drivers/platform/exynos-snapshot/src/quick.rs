//! Firmware quick-dump directory. Linux debug-snapshot-qd.c.
//! Only configured DSS allocations and selected event arrays can appear.
use crate::{
    Format,
    events::KINDS,
    wire::{ITEMS, Item, MAGIC, Span},
};
use hw::DmaBuffer;
/// Size of dbg_snapshot_qd_region.
pub const ENTRY: usize = 64;
/// DSS_QD_MAX_NUM_ENTRIES.
pub const ENTRIES: usize = 48;
/// Full zero-terminated table.
pub const SIZE: usize = ENTRY * ENTRIES;
/// Bytes including the terminating NUL.
pub const NAME: usize = 16;
/// Event log array.
pub const STRUCT: u32 = 2;
/// Whole reserved item.
pub const BINARY: u32 = 5;
const _: () = assert!(ITEMS.len() + KINDS.len() < ENTRIES);

fn put(d: &mut impl DmaBuffer, i: usize, name: &str, span: Span, attr: u32) {
    let at = i * ENTRY;
    // strlcpy to the two fixed fields. Some DSS item names have 16 bytes.
    let key = &name.as_bytes()[..name.len().min(NAME - 1)];
    d.write_bytes(at, key);
    if attr == STRUCT {
        d.write_bytes(at + NAME, key);
    }
    d.write_u64_le(at + 32, span.virt);
    d.write_u64_le(at + 40, span.phys.0);
    d.write_u64_le(at + 48, span.bytes as u64);
    d.write_u32_le(at + 56, attr);
    d.write_u32_le(at + 60, MAGIC | i as u32);
}
pub(crate) fn build(
    d: &mut impl DmaBuffer,
    maps: &[Option<Span>; ITEMS.len()],
    format: Option<Format>,
) {
    d.zero(0, SIZE);
    let mut i = 0;
    for item in ITEMS {
        if item != Item::Events
            && let Some(s) = maps[item as usize]
        {
            put(d, i, item.name(), s, BINARY);
            i += 1;
        }
    }
    if let (Some(f), Some(s)) = (format, maps[Item::Events as usize]) {
        for k in KINDS {
            if f.enabled(k) {
                let a = f.array(k);
                let off = a.offset as u64;
                let region = Span {
                    phys: s.phys.offset(off),
                    virt: s.virt + off,
                    bytes: a.bytes(),
                };
                put(d, i, k.name(), region, STRUCT);
                i += 1;
            }
        }
    }
    d.sync_for_device(0, SIZE);
}
