//! Kani bounded proofs for the pure codecs (run with
//! `scripts/kani.sh -p pure-scsi`).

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
