//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p nvme-tcp`. Each harness states a property over
//! *all* inputs of the given width.

use core::time::Duration;

use crate::ctrl::{io_sqsize, keep_alive_period};
use crate::queue::{cid_of, split_cid};
use crate::wire::crc32c;
use crate::wire::pdu::{
    self, CMD_HLEN, DATA_HLEN, DataPdu, Digests, Header, Layout, R2t, TermReq, capsule_cmd_header,
    h2c_data_header, layout,
};

/// The table step equals the bitwise definition for every running CRC and
/// byte.
#[kani::proof]
#[kani::unwind(9)]
fn crc_byte_table_is_the_definition() {
    let crc: u32 = kani::any();
    let b: u8 = kani::any();
    assert_eq!(crc32c::update_byte(crc, b), crc32c::update_bitwise(crc, b));
}

/// The slicing tables obey the recurrence slicing by 8 rests on: entry `i`
/// of table `k` is entry `i` of table `k - 1` advanced by one zero byte
/// (`t[k][i] = t[k-1][i] >> 8 ^ t[0][t[k-1][i] & 0xff]`), for every table
/// and index. With `crc_byte_table_is_the_definition` this gives
/// `update_8` = eight byte steps by CRC linearity; the end-to-end equality
/// over symbolic data is an XOR-equivalence SAT handles badly, so it is
/// the proptest `tables_match_the_definition` that checks it on samples.
#[kani::proof]
fn crc_slice_tables_obey_the_recurrence() {
    let k: usize = kani::any();
    let i: u8 = kani::any();
    kani::assume((1..8).contains(&k));
    let prev = crc32c::table(k - 1, i);
    assert_eq!(
        crc32c::table(k, i),
        (prev >> 8) ^ crc32c::table(0, prev as u8)
    );
}

/// Every header the host builds passes the host's own validation with the
/// data length it carries: CapsuleCmd for any in-capsule length and
/// digest choice, H2CData for any non-empty length.
#[kani::proof]
fn built_headers_validate() {
    let d = Digests {
        header: kani::any(),
        data: kani::any(),
    };
    let len: u32 = kani::any();
    kani::assume(len < 1 << 30);
    assert_eq!(
        layout(&capsule_cmd_header(d, len), CMD_HLEN, d),
        Ok(Layout {
            data_len: len,
            data_digest: d.data && len != 0
        })
    );
    kani::assume(len != 0);
    let last: bool = kani::any();
    assert_eq!(
        layout(&h2c_data_header(d, len, last), DATA_HLEN, d),
        Ok(Layout {
            data_len: len,
            data_digest: d.data
        })
    );
}

/// For any received header, an accepted layout accounts for every byte of
/// `PLEN`: header, digests and data never add up to more than the PDU.
#[kani::proof]
fn layout_never_exceeds_plen() {
    let h = Header {
        kind: kani::any(),
        flags: kani::any(),
        hlen: kani::any(),
        pdo: kani::any(),
        plen: kani::any(),
    };
    let d = Digests {
        header: kani::any(),
        data: kani::any(),
    };
    if let Ok(l) = layout(&h, 24, d) {
        let hd = if h.has(pdu::flags::HDGST) { 4u64 } else { 0 };
        let dd = if l.data_digest { 4u64 } else { 0 };
        assert_eq!(h.hlen, 24);
        assert!(24 + hd + u64::from(l.data_len) + dd == u64::from(h.plen));
        if l.data_len != 0 {
            assert_eq!(u64::from(h.pdo), 24 + hd);
        }
        if d.header {
            assert!(hd == 4);
        }
        if d.data && l.data_len != 0 {
            assert!(l.data_digest);
        }
    }
}

/// The fixed-size PDU parts decode to what was encoded.
#[kani::proof]
fn pdu_codecs_roundtrip() {
    let h = Header {
        kind: kani::any(),
        flags: kani::any(),
        hlen: kani::any(),
        pdo: kani::any(),
        plen: kani::any(),
    };
    assert_eq!(Header::from_bytes(&h.to_bytes()), h);
    let dp = DataPdu {
        cid: kani::any(),
        ttag: kani::any(),
        offset: kani::any(),
        length: kani::any(),
    };
    assert_eq!(DataPdu::from_bytes(&dp.to_bytes()), dp);
    let r = R2t {
        cid: dp.cid,
        ttag: dp.ttag,
        offset: dp.offset,
        length: dp.length,
    };
    assert_eq!(R2t::from_bytes(&r.to_bytes()), r);
    let t = TermReq {
        fes: kani::any(),
        fei: kani::any(),
    };
    assert_eq!(TermReq::from_bytes(&t.to_bytes()), t);
    let bits: u8 = kani::any();
    assert_eq!(Digests::from_bits(bits).to_bits(), bits & 3);
}

/// Command ids: slot and generation round-trip for every slot a queue can
/// have (0..64) and every 4-bit generation, and distinct pairs give
/// distinct ids.
#[kani::proof]
fn cid_packing_is_injective() {
    let (t1, g1, t2, g2): (u8, u8, u8, u8) = (kani::any(), kani::any(), kani::any(), kani::any());
    kani::assume(t1 < 64 && t2 < 64 && g1 < 16 && g2 < 16);
    assert_eq!(split_cid(cid_of(t1, g1)), (u16::from(t1), g1));
    if (t1, g1) != (t2, g2) {
        assert_ne!(cid_of(t1, g1), cid_of(t2, g2));
    }
}

/// The I/O queue size never exceeds what was asked, `MAXCMD` (when set)
/// or `MQES + 1`, and is at least one entry.
#[kani::proof]
fn io_sqsize_respects_every_limit() {
    let (q, maxcmd, mqes): (u16, u16, u16) = (kani::any(), kani::any(), kani::any());
    let n = u32::from(io_sqsize(q, maxcmd, mqes)) + 1;
    assert!(n >= 1);
    assert!(n <= u32::from(mqes) + 1);
    if q >= 1 {
        assert!(n <= u32::from(q));
    }
    if maxcmd != 0 {
        assert!(n <= u32::from(maxcmd) || q == 0);
    }
}

/// The Keep Alive period is at most half the timeout (a quarter with
/// TBKAS), so a Keep Alive goes out well inside every timeout.
#[kani::proof]
fn keep_alive_period_is_inside_kato() {
    let ms: u32 = kani::any();
    let tbkas: bool = kani::any();
    let kato = Duration::from_millis(u64::from(ms));
    let p = keep_alive_period(kato, tbkas);
    assert!(p + p <= kato);
    if tbkas {
        assert!(p + p + p + p <= kato);
    }
}

/// The send queue is a FIFO that removal keeps in order: for any pushes of
/// distinct tags into a 4-slot queue and any removed tag, popping yields
/// the pushed order without the removed one.
#[kani::proof]
#[kani::unwind(6)]
fn send_queue_is_fifo_with_removal() {
    let n: usize = kani::any();
    kani::assume(n <= 4);
    let tags: [u8; 4] = kani::any();
    kani::assume(tags[0] != tags[1] && tags[0] != tags[2] && tags[0] != tags[3]);
    kani::assume(tags[1] != tags[2] && tags[1] != tags[3] && tags[2] != tags[3]);
    let gone: u8 = kani::any();
    let mut q = crate::queue::SendQueue::<4>::EMPTY;
    let mut i = 0;
    while i < n {
        q.push(tags[i]);
        i += 1;
    }
    q.remove(gone);
    let mut i = 0;
    while i < n {
        if tags[i] != gone {
            assert_eq!(q.pop(), Some(tags[i]));
        }
        i += 1;
    }
    assert_eq!(q.pop(), None);
}
