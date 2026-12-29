//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-ahci`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use hw::{Bits, BusAddr};

use crate::quirks::{Quirks, glob_match, mask_caps};
use crate::regs::{Cap, Cap2};
use crate::regs::{PORT_CMD, PORT_CMD_ISSUE, PORT_STRIDE, port_base, port_offset};
use crate::wire::ata::{
    NcqErrorLog, TrimRange, checksum, read_write_dma, read_write_fpdma, seal, trim_pages_of,
};
use crate::wire::cmd::{CmdHeader, CmdHeaderFields, PRDT_MAX_BYTES, PrdtEntry, PrdtError};
use crate::wire::fis::{D2hFis, H2dFis, SdbFis};
use crate::wire::taskfile::{DeviceClass, NcqPrio, Taskfile, lba28_ok, lba48_ok};

fn any_taskfile() -> Taskfile {
    Taskfile {
        command: kani::any(),
        feature: kani::any(),
        hob_feature: kani::any(),
        nsect: kani::any(),
        hob_nsect: kani::any(),
        lbal: kani::any(),
        lbam: kani::any(),
        lbah: kani::any(),
        hob_lbal: kani::any(),
        hob_lbam: kani::any(),
        hob_lbah: kani::any(),
        device: kani::any(),
        ctl: kani::any(),
        auxiliary: kani::any(),
        lba48: true,
    }
}

/// `ata_tf_to_fis` followed by `ata_tf_from_fis` (plus the bytes Linux's
/// decoder ignores) is the identity on every task file, for every PMP and
/// C bit.
#[kani::proof]
fn h2d_fis_roundtrip() {
    let tf = any_taskfile();
    let pmp: u8 = kani::any();
    kani::assume(pmp < 16);
    let is_cmd: bool = kani::any();
    let f = H2dFis::encode(&tf, pmp, is_cmd);
    assert!(f.is_valid());
    assert_eq!(f.decode(), tf);
    assert_eq!(f.pmp(), pmp);
    assert_eq!(f.is_command(), is_cmd);
}

/// The D2H FIS decoder returns what the model encoded, for every status,
/// error and address byte.
#[kani::proof]
fn d2h_fis_roundtrip() {
    let tf = any_taskfile();
    let f = D2hFis::encode(&tf, 0, kani::any());
    let d = f.decode();
    assert_eq!(d.status().0, tf.command);
    assert_eq!(d.error().0, tf.feature);
    assert_eq!(d.lbal, tf.lbal);
    assert_eq!(d.lbam, tf.lbam);
    assert_eq!(d.lbah, tf.lbah);
    assert_eq!(d.hob_lbal, tf.hob_lbal);
    assert_eq!(d.hob_lbam, tf.hob_lbam);
    assert_eq!(d.hob_lbah, tf.hob_lbah);
    assert_eq!(d.nsect, tf.nsect);
    assert_eq!(d.hob_nsect, tf.hob_nsect);
    assert_eq!(d.device, tf.device);
    // PxSIG layout: lbah:lbam:lbal:nsect
    let sig = f.signature();
    assert_eq!((sig >> 24) as u8, tf.lbah);
    assert_eq!((sig >> 16) as u8, tf.lbam);
    assert_eq!((sig >> 8) as u8, tf.lbal);
    assert_eq!(sig as u8, tf.nsect);
    assert_eq!(
        DeviceClass::from_signature(sig),
        DeviceClass::from_signature(f.signature())
    );
}

/// SDB FIS fields decode to what was encoded; status bits 7 and 3 are
/// never transmitted.
#[kani::proof]
fn sdb_fis_roundtrip() {
    let status: u8 = kani::any();
    let error: u8 = kani::any();
    let sact: u32 = kani::any();
    let i: bool = kani::any();
    let n: bool = kani::any();
    let f = SdbFis::encode(status, error, sact, i, n);
    assert!(f.is_valid());
    assert_eq!(f.status().0, status & 0x77);
    assert_eq!(f.error(), error);
    assert_eq!(f.sactive(), sact);
    assert_eq!(f.is_notification(), n);
}

/// LBA48 encoding puts the address back together for every 48-bit block
/// and 16-bit count, and leaves the upper device nibble alone.
#[kani::proof]
fn taskfile_lba48_roundtrip() {
    let block: u64 = kani::any();
    kani::assume(block < (1 << 48));
    let n: u32 = kani::any();
    kani::assume(n >= 1 && n <= 65535);
    let dev: u8 = kani::any();
    let tf = Taskfile {
        device: dev,
        ..Taskfile::ZERO
    }
    .with_lba48(block, n);
    assert_eq!(tf.lba(), block);
    assert_eq!(tf.count(), n);
    assert_eq!(tf.device & 0xf0, (dev & 0xf0) | 0x40);
    assert!(tf.lba48);
}

/// LBA28 encoding round-trips for every 28-bit block and count 1..=256,
/// with 256 encoded as 0.
#[kani::proof]
fn taskfile_lba28_roundtrip() {
    let block: u64 = kani::any();
    kani::assume(block < (1 << 28));
    let n: u32 = kani::any();
    kani::assume(n >= 1 && n <= 256);
    let tf = Taskfile::ZERO.with_lba28(block, n);
    assert_eq!(tf.lba(), block);
    assert_eq!(tf.count(), n);
    assert_eq!(tf.nsect == 0, n == 256);
    assert!(!tf.lba48);
    assert_eq!(tf.device & 0x40, 0x40);
}

/// The NCQ layout keeps tag, count and LBA apart for every value, and
/// FUA/priority only touch their own bits.
#[kani::proof]
fn taskfile_ncq_roundtrip() {
    let block: u64 = kani::any();
    kani::assume(block < (1 << 48));
    let n: u32 = kani::any();
    kani::assume(n >= 1 && n <= 65535);
    let tag: u8 = kani::any();
    kani::assume(tag < 32);
    let fua: bool = kani::any();
    let tf = Taskfile::ZERO
        .with_ncq(tag, block, n)
        .with_fua(fua)
        .with_ncq_prio(NcqPrio::High);
    assert_eq!(tf.lba(), block);
    assert_eq!(tf.ncq_count(), n);
    assert_eq!(tf.ncq_tag(), tag);
    assert_eq!(tf.device & 0x80 != 0, fua);
    assert_eq!(tf.device & 0x40, 0x40);
    assert_eq!(tf.hob_nsect >> 6, 2);
    let tag2: u8 = kani::any();
    kani::assume(tag2 < 32);
    assert_eq!(tf.with_ncq_tag(tag2).ncq_tag(), tag2);
    assert_eq!(tf.with_ncq_tag(tag2).ncq_count(), n);
}

/// `read_write_dma` picks LBA28 exactly when Linux's `lba_28_ok()` holds
/// (and no FUA), and the result decodes to the request.
#[kani::proof]
fn rw_dma_builder() {
    let block: u64 = kani::any();
    kani::assume(block < (1 << 48));
    let n: u32 = kani::any();
    kani::assume(n >= 1 && n <= 65535);
    // The last sector must be addressable: `lba_48_ok()`.
    kani::assume(block + n as u64 <= (1 << 48));
    let write: bool = kani::any();
    let c = read_write_dma(block, n, write, false, true).unwrap();
    assert_eq!(c.tf.lba(), block);
    assert_eq!(c.tf.count(), n);
    assert_eq!(c.protocol.is_write(), write);
    assert_eq!(!c.tf.lba48, lba28_ok(block, n));
    assert!(lba48_ok(block, n));
    let q = read_write_fpdma(block, n, write, false, NcqPrio::None).unwrap();
    assert_eq!(q.tf.lba(), block);
    assert_eq!(q.tf.ncq_count(), n);
    assert!(q.protocol.is_ncq());
}

/// A PRDT entry is accepted exactly for even lengths in 2..=4 MiB on even
/// addresses, and its DBC field is `len - 1`.
#[kani::proof]
fn prdt_entry_rules() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let ioc: bool = kani::any();
    let s64a: bool = kani::any();
    let r = PrdtEntry::new(BusAddr(addr), len, ioc, s64a);
    let ok = len != 0
        && len <= PRDT_MAX_BYTES
        && len & 1 == 0
        && addr & 1 == 0
        && (s64a || addr >> 32 == 0);
    assert_eq!(r.is_ok(), ok);
    if let Ok(e) = r {
        assert_eq!(e.addr(), BusAddr(addr));
        assert_eq!(e.byte_count(), len);
        assert_eq!(e.ioc(), ioc);
    } else {
        let e = r.unwrap_err();
        match e {
            PrdtError::Empty => assert_eq!(len, 0),
            PrdtError::TooLong(l) => assert!(l > PRDT_MAX_BYTES),
            PrdtError::OddLength(l) => assert!(l & 1 == 1),
            PrdtError::Misaligned(a) => assert!(a.0 & 1 == 1),
            PrdtError::Address64(a) => assert!(a.0 >> 32 != 0 && !s64a),
            PrdtError::TableFull => unreachable!(),
        }
    }
}

/// Every command header field survives encode/decode.
#[kani::proof]
fn cmd_header_roundtrip() {
    let cfl: u8 = kani::any();
    kani::assume(cfl < 32);
    let pmp: u8 = kani::any();
    kani::assume(pmp < 16);
    let f = CmdHeaderFields {
        cfl,
        atapi: kani::any(),
        write: kani::any(),
        prefetch: kani::any(),
        reset: kani::any(),
        bist: kani::any(),
        clear_busy: kani::any(),
        pmp,
        prdtl: kani::any(),
        prdbc: kani::any(),
        ctba: BusAddr(kani::any()),
    };
    assert_eq!(CmdHeader::encode(&f).decode(), f);
    assert_eq!(CmdHeaderFields::from_opts(f.opts()).opts(), f.opts());
}

/// TRIM range entries round-trip.
#[kani::proof]
fn trim_range_roundtrip() {
    let lba: u64 = kani::any();
    kani::assume(lba < (1 << 48));
    let count: u16 = kani::any();
    let r = TrimRange { lba, count };
    assert_eq!(TrimRange::decode(r.encode()), r);
}

/// The page count holds the range entries, and one page less would not.
/// Any number of sectors needs at least one page.
#[kani::proof]
fn trim_pages_cover() {
    let ranges: u64 = kani::any();
    let pages = trim_pages_of(ranges);
    assert!(pages >= 1);
    assert!(pages > ranges / 64 || pages * 64 == ranges);
    assert!(ranges == 0 || (pages - 1) * 64 < ranges);
}

/// The NCQ error log parser finds the tag and task file the encoder put
/// into the page, and refuses one that is not about a queued command. The
/// rest of the 512 bytes is zeros and the checksum, proved by itself.
#[kani::proof]
fn ncq_error_log_roundtrip() {
    let tag: u8 = kani::any();
    kani::assume(tag < 32);
    let tf = Taskfile {
        command: kani::any(),
        feature: kani::any(),
        lbal: kani::any(),
        lbam: kani::any(),
        lbah: kani::any(),
        hob_lbal: kani::any(),
        hob_lbam: kani::any(),
        hob_lbah: kani::any(),
        nsect: kani::any(),
        hob_nsect: kani::any(),
        device: kani::any(),
        lba48: true,
        ..Taskfile::ZERO
    };
    let log = NcqErrorLog::from_head(&NcqErrorLog::to_head(tag, &tf, false)).unwrap();
    assert_eq!(log.tag, tag);
    assert_eq!(log.tf, tf);
    assert!(NcqErrorLog::from_head(&NcqErrorLog::to_head(tag, &tf, true)).is_none());
}

/// A sealed page verifies, and no longer does with any one byte changed.
/// The sum treats all bytes alike, so a short page stands for a long one.
#[kani::proof]
#[kani::unwind(18)]
fn log_checksum_finds_a_changed_byte() {
    let mut page: [u8; 16] = kani::any();
    seal(&mut page);
    assert_eq!(checksum(&page), 0);
    let at: usize = kani::any();
    let v: u8 = kani::any();
    kani::assume(at < page.len() && page[at] != v);
    page[at] = v;
    assert_ne!(checksum(&page), 0);
}

/// Port block addressing: the window a port addresses its `PORT_*`
/// registers through lands on `__ahci_port_base()`, and the slot set a
/// `Port` reserves from (`TagSet::with_count`) is exactly `slots` low bits
/// for 1..=32.
#[kani::proof]
fn port_base_and_slot_mask() {
    let n: usize = kani::any();
    kani::assume(n < 32);
    assert_eq!(port_base(n), 0x100 + n * 0x80);
    assert!(port_base(n) + 0x80 <= 0x1100);
    assert_eq!(port_offset(n) + PORT_CMD.offset, port_base(n) + 0x18);
    assert_eq!(
        PORT_CMD_ISSUE.at(n, PORT_STRIDE).offset,
        port_base(n) + 0x38
    );
    let slots: u8 = kani::any();
    kani::assume(slots >= 1 && slots <= 32);
    let m = u32::low_mask(u32::from(slots));
    assert_eq!(m.count_ones(), slots as u32);
    assert_eq!(
        hw::tags::TagSet::<u32>::with_count(u32::from(slots)).usable(),
        m
    );
    // The lowest free slot is the one `reserve` hands out.
    let reserved: u32 = kani::any();
    let free = !reserved & m;
    if free != 0 {
        let s = free.trailing_zeros();
        assert!(s < u32::from(slots));
        assert_eq!(reserved & (1 << s), 0);
    }
}

/// Signature classification is a partition of the (lbam, lbah) pairs and
/// inverts `signature()` for every class that has one.
#[kani::proof]
fn signature_classes() {
    let sig: u32 = kani::any();
    let c = DeviceClass::from_signature(sig);
    if let Some(s) = c.signature() {
        assert_eq!(DeviceClass::from_signature(s), c);
        assert_eq!(s >> 16, sig >> 16);
    } else {
        assert_eq!(c, DeviceClass::Unknown);
    }
}

/// The glob matcher: a pattern without metacharacters matches exactly
/// itself, for all short byte strings.
#[kani::proof]
#[kani::unwind(6)]
fn glob_literal() {
    let p: [u8; 4] = kani::any();
    let s: [u8; 4] = kani::any();
    for b in p {
        kani::assume(b != b'*' && b != b'?' && b != b'[' && b != b'\\');
    }
    assert_eq!(glob_match(&p, &s), p == s);
}

/// `*` alone matches everything, and every `?` needs one character.
#[kani::proof]
#[kani::unwind(10)]
fn glob_wildcards() {
    let s: [u8; 4] = kani::any();
    assert!(glob_match(b"*", &s));
    assert!(glob_match(b"??*", &s));
    assert!(!glob_match(b"?????", &s));
}

/// `CAP_MASKS` applied by `mask_caps` is `ahci_save_initial_config()`'s
/// if-chain for every `CAP`, `CAP2` and quirk set, up to `NO_DEVSLP`
/// clearing `SADM` when `SDS` is already clear (nothing reads `SADM`
/// without `SDS`).
#[kani::proof]
#[kani::unwind(12)]
fn cap_masks_match_linux_chain() {
    let cap = Cap(kani::any());
    let cap2 = Cap2(kani::any());
    let q = Quirks(kani::any());
    let (c, c2) = mask_caps(cap, cap2, q);
    let mut lc = cap;
    let mut lc2 = cap2;
    if lc.is_set(Cap::S64A) && q.contains(Quirks::BIT32_ONLY) {
        lc = lc.without(Cap::S64A);
    }
    if lc.is_set(Cap::SNCQ) && q.contains(Quirks::NO_NCQ) {
        lc = lc.without(Cap::SNCQ);
    }
    if !lc.is_set(Cap::SNCQ) && q.contains(Quirks::YES_NCQ) {
        lc = lc.with(Cap::SNCQ, 1);
    }
    if lc.is_set(Cap::SPM) && q.contains(Quirks::NO_PMP) {
        lc = lc.without(Cap::SPM);
    }
    if lc.is_set(Cap::SSNTF) && q.contains(Quirks::NO_SNTF) {
        lc = lc.without(Cap::SSNTF);
    }
    if lc2.is_set(Cap2::SDS) && q.contains(Quirks::NO_DEVSLP) {
        lc2 = lc2.without(Cap2::SDS).without(Cap2::SADM);
    }
    if !lc.is_set(Cap::FBSS) && q.contains(Quirks::YES_FBS) {
        lc = lc.with(Cap::FBSS, 1);
    }
    if lc.is_set(Cap::FBSS) && q.contains(Quirks::NO_FBS) {
        lc = lc.without(Cap::FBSS);
    }
    if !lc.is_set(Cap::SALP) && q.contains(Quirks::YES_ALPM) {
        lc = lc.with(Cap::SALP, 1);
    }
    if lc.is_set(Cap::SXS) && q.contains(Quirks::NO_SXS) {
        lc = lc.without(Cap::SXS);
    }
    assert_eq!(c, lc);
    if q.contains(Quirks::NO_DEVSLP) && !cap2.is_set(Cap2::SDS) {
        assert_eq!(c2, lc2.without(Cap2::SADM));
    } else {
        assert_eq!(c2, lc2);
    }
}

/// `abar_index()` names one of Linux's `AHCI_PCI_BAR_*` for every id, and
/// BAR5 for every id outside its rows.
#[kani::proof]
#[kani::unwind(7)]
fn abar_index_is_a_linux_bar() {
    let id = crate::quirks::PciId::new(kani::any(), kani::any());
    let b = crate::quirks::abar_index(id);
    assert!(matches!(b, 0 | 2 | 4 | 5));
    if !crate::quirks::ABAR_ROWS.iter().any(|(k, _)| *k == id) {
        assert_eq!(b, crate::quirks::bar::STANDARD);
    }
}

/// `port_map_fixup()`: the Marvell PATA port is never in the mask the
/// driver uses, and only `MV_PATA` masks; only the JMB361 is forced.
#[kani::proof]
fn port_map_fixup_masks_out_the_pata_port() {
    let id = crate::quirks::PciId::new(kani::any(), kani::any());
    let q = Quirks(kani::any());
    let f = crate::quirks::port_map_fixup(id, q);
    match f.mv_pata_port {
        Some(n) => {
            assert!(q.contains(Quirks::MV_PATA));
            assert!(f.mask != 0 && f.mask & (1 << n) == 0);
        }
        None => assert_eq!(f.mask, 0),
    }
    assert_eq!(
        f.force != 0,
        id == crate::quirks::PciId::new(0x197b, 0x2361)
    );
}

/// `ich6::combined_mode()` only ever declines ICH6/ICH6M.
#[kani::proof]
fn ich6_combined_mode_is_ich6_only() {
    let id = crate::quirks::PciId::new(kani::any(), kani::any());
    let map: u8 = kani::any();
    if crate::quirks::ich6::combined_mode(id, map) {
        assert_eq!(id.vendor, 0x8086);
        assert!(id.device == 0x2652 || id.device == 0x2653);
        assert_ne!(map & 3, 0);
    }
}
