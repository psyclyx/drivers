//! Kani bounded proofs for the pure codecs (run with
//! `scripts/kani.sh -p halos-scsi`).

use crate::capacity::{Capacity, ReadCapacity10, ReadCapacity16};
use crate::cdb::{Cdb, Command};
use crate::lun::Lun;
use crate::sense::{Sense, SenseKey, fixed_sense};
use crate::status::Status;

/// READ/WRITE (10) and (16) CDBs decode back to the LBA, block count and
/// FUA bit they were built from.
#[kani::proof]
fn read_write_cdb_roundtrip() {
    let lba: u64 = kani::any();
    let blocks: u32 = kani::any();
    let fua: bool = kani::any();
    let c = Command::read16(lba, blocks, fua, 512);
    assert_eq!(c.cdb.lba(), Some(lba));
    assert_eq!(c.cdb.blocks(), Some(blocks));
    assert_eq!(c.cdb.fua(), fua);
    assert_eq!(Cdb::from_bytes(c.cdb.as_bytes()), c.cdb);
    let lba32: u32 = kani::any();
    let n16: u16 = kani::any();
    let c = Command::write10(lba32, n16, fua, 512);
    assert_eq!(c.cdb.lba(), Some(u64::from(lba32)));
    assert_eq!(c.cdb.blocks(), Some(u32::from(n16)));
    assert_eq!(c.data_len, u32::from(n16) * 512);
}

/// A fixed-format sense block normalises to the key and codes it encodes,
/// and `normalize` handles every 18-byte input without panicking.
#[kani::proof]
#[kani::unwind(20)]
fn sense_normalize() {
    let key: u8 = kani::any();
    kani::assume(key < 16);
    let asc: u8 = kani::any();
    let ascq: u8 = kani::any();
    let k = SenseKey::from_raw(key);
    assert_eq!(k.raw(), key);
    let b = fixed_sense(k, asc, ascq);
    let s = Sense::normalize(&b).unwrap();
    assert_eq!(s.sense_key, k);
    assert_eq!(s.asc, asc);
    assert_eq!(s.ascq, ascq);
    let raw: [u8; 18] = kani::any();
    let _ = Sense::normalize(&raw);
}

/// READ CAPACITY data round-trips and the capacity fix-ups only ever
/// subtract one block.
#[kani::proof]
fn capacity_roundtrip_and_fixups() {
    let lba: u32 = kani::any();
    let len: u32 = kani::any();
    let r = ReadCapacity10 {
        last_lba: lba,
        block_len: len,
    };
    assert_eq!(ReadCapacity10::parse(&r.to_bytes()), Some(r));
    let lba64: u64 = kani::any();
    let fix: bool = kani::any();
    let heur: bool = kani::any();
    let c = Capacity::from_last_lba(lba64, len, fix, heur);
    assert!(c.blocks <= lba64.saturating_add(1));
    // At most one block is taken off, and never the last one.
    assert!(c.blocks >= lba64.max(1));
    if !fix && !(heur && lba64 & 1 != 0) {
        assert_eq!(c.blocks, lba64.saturating_add(1));
    }
    let exp: u8 = kani::any();
    let la: u16 = kani::any();
    kani::assume(exp < 16 && la < 0x4000);
    let r = ReadCapacity16 {
        last_lba: lba64,
        block_len: len,
        protection: None,
        lbs_per_pbs_exp: exp,
        lowest_aligned: la,
        lbpme: fix,
        lbprz: heur,
    };
    assert_eq!(ReadCapacity16::parse(&r.to_bytes()), Some(r));
}

/// `int_to_scsilun`/`scsilun_to_int` are inverses and status bytes round-trip.
#[kani::proof]
#[kani::unwind(10)]
fn lun_and_status_roundtrip() {
    let l: u64 = kani::any();
    assert_eq!(Lun::from_u64(l).to_u64(), l);
    let s: u8 = kani::any();
    assert_eq!(Status::from_raw(s).raw(), s);
}

#[kani::proof]
fn security_protocol_fields() {
    let protocol: u8 = kani::any();
    let specific: u16 = kani::any();
    let len: u32 = kani::any();
    let input = Command::security_protocol_in(protocol, specific, len);
    let output = Command::security_protocol_out(protocol, specific, len);
    assert_eq!(input.cdb.opcode(), 0xa2);
    assert_eq!(output.cdb.opcode(), 0xb5);
    assert_eq!(input.cdb.len, 12);
    assert_eq!(output.cdb.len, 12);
    assert_eq!(input.cdb.allocation_length(), Some(len));
    assert_eq!(output.cdb.allocation_length(), None);
    let b = output.cdb.bytes;
    assert_eq!(b[1], protocol);
    assert_eq!(u16::from_be_bytes([b[2], b[3]]), specific);
    assert_eq!(u32::from_be_bytes([b[6], b[7], b[8], b[9]]), len);
    assert_eq!(b[4], 0);
    assert_eq!(output.data_len, len);
}
#[kani::proof]
fn unmap_extent_and_bound() {
    let extent = crate::unmap::Extent {
        lba: kani::any(),
        blocks: kani::any(),
    };
    let capacity: u64 = kani::any();
    assert_eq!(crate::unmap::Extent::decode(&extent.bytes()), extent);
    let end = u128::from(extent.lba) + u128::from(extent.blocks);
    assert_eq!(
        extent.fits(capacity),
        extent.blocks != 0 && end <= u128::from(capacity)
    );
}

#[kani::proof]
fn vpd_discard_requires_complete_limits() {
    let mut page = [0u8; 64];
    let sent: u8 = kani::any();
    let length: u16 = kani::any();
    let blocks: u32 = kani::any();
    let count: u32 = kani::any();
    let word: u32 = kani::any();
    page[1] = crate::vpd::BLOCK_LIMITS;
    page[2..4].copy_from_slice(&length.to_be_bytes());
    page[20..24].copy_from_slice(&blocks.to_be_bytes());
    page[24..28].copy_from_slice(&count.to_be_bytes());
    page[32..36].copy_from_slice(&word.to_be_bytes());
    let parsed = crate::vpd::BlockLimits::parse(&page, usize::from(sent)).and_then(|p| p.unmap);
    assert_eq!(
        parsed.is_some(),
        sent == 64 && length >= 60 && blocks > 0 && count > 0
    );
    if let Some(p) = parsed {
        assert_eq!(p.blocks, blocks);
        assert_eq!(p.descriptors, count);
        assert_eq!(
            p.alignment,
            (word >= 0x8000_0000).then_some(word & 0x7fff_ffff)
        );
    }
}

/// Any accepted suffix takes a nonempty, representable command.
/// The remaining span has the same ending LBA, so the same property
/// holds for every subsequent command.
#[kani::proof]
fn transfer_chunk_bounds() {
    use crate::transfer::{Limits, Operation};
    let shift = 9 + u32::from(kani::any::<u8>() & 3);
    let block_len = 1u32 << shift;
    let blocks: u64 = kani::any();
    let maximum: u32 = kani::any();
    let transport: u32 = kani::any();
    let op = if kani::any() {
        Operation::Read
    } else {
        Operation::Write
    };
    let fua = kani::any();
    let lba: u64 = kani::any();
    let bytes: u64 = kani::any();
    let limits = Limits {
        capacity: Capacity { blocks, block_len },
        maximum,
    };
    let plan = limits.plan(op, lba, bytes, transport, fua);
    let count = bytes >> shift;
    let valid = bytes != 0
        && count << shift == bytes
        && lba < blocks
        && count <= blocks - lba
        && transport >= block_len;
    assert_eq!(plan.is_ok(), valid);
    if let Ok(mut p) = plan {
        assert_eq!(p.remaining(), count);
        let c = p.next().unwrap();
        let n = c.cdb.blocks().unwrap();
        assert!(n > 0);
        assert!(maximum == 0 || n <= maximum);
        assert!(n <= transport >> shift);
        assert_eq!(c.cdb.lba(), Some(lba));
        assert_eq!(c.cdb.fua(), fua);
        assert_eq!(c.data_len, n << shift);
        assert!(c.data_len <= transport);
        assert_eq!(lba + u64::from(n) + p.remaining(), lba + count);
        assert!(lba + count <= blocks);
    }
}
