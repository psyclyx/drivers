//! Kani bounded proofs for the codecs of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p nvme-spec`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust. The first seven moved here from `halos-nvme` with the codecs.

use crate::admin::{Abort, Identify};
use crate::fabrics::{Connect, ConnectResult, PropertyGet, PropertySet};
use crate::features::NumberOfQueues;
use crate::identify::Lbaf;
use crate::nvm::{DsmRange, ReadWrite};
use crate::sgl::{SglDescriptor, SglType};
use crate::{Cqe, Sqe, Status};

/// Setting the command id touches exactly bytes 2..4 and reads back.
#[kani::proof]
#[kani::unwind(65)]
fn sqe_cid_roundtrip_preserves_other_bytes() {
    let raw: [u8; 64] = kani::any();
    let cid: u16 = kani::any();
    let s = Sqe(raw).with_cid(cid);
    assert_eq!(s.cid(), cid);
    let mut i = 0;
    while i < 64 {
        if i != 2 && i != 3 {
            assert_eq!(s.0[i], raw[i]);
        }
        i += 1;
    }
}

/// Every CQE field decodes to what was encoded, for all values.
#[kani::proof]
fn cqe_roundtrip() {
    let cid: u16 = kani::any();
    let sq_id: u16 = kani::any();
    let sq_head: u16 = kani::any();
    let st: u16 = kani::any();
    kani::assume(st < 0x8000);
    let phase: bool = kani::any();
    let result: u64 = kani::any();
    let c = Cqe::new(cid, sq_id, sq_head, Status(st), phase, result);
    assert_eq!(c.cid(), cid);
    assert_eq!(c.sq_id(), sq_id);
    assert_eq!(c.sq_head(), sq_head);
    assert_eq!(c.status(), Status(st));
    assert_eq!(c.phase(), phase);
    assert_eq!(c.result_u64(), result);
}

/// The status word round-trips through the phase-tagged encoding and the
/// SCT/SC/CRD accessors partition the bits.
#[kani::proof]
fn status_word_roundtrip() {
    let word: u16 = kani::any();
    let s = Status::from_cqe_word(word);
    assert_eq!(s.to_cqe_word(Cqe::phase_of(word)), word);
    assert_eq!(s.sct_raw(), ((word >> 9) & 7) as u8);
    assert_eq!(s.sc(), ((word >> 1) & 0xff) as u8);
    assert!(s.crd() <= 3);
    assert_eq!(s.with_crd(s.crd()), s);
    assert!(!s.is_success() || s.sc() == 0);
}

/// Number of Queues round-trips for every pair of counts.
#[kani::proof]
fn number_of_queues_roundtrip() {
    let nsq: u16 = kani::any();
    let ncq: u16 = kani::any();
    kani::assume(nsq >= 1 && ncq >= 1);
    let q = NumberOfQueues { nsq, ncq };
    assert_eq!(NumberOfQueues::from_dword(q.to_dword()), q);
    assert!(q.usable_pairs() <= nsq && q.usable_pairs() <= ncq);
}

/// Admin command encoders are inverted by their decoders.
#[kani::proof]
fn admin_encoders_roundtrip() {
    let sqid: u16 = kani::any();
    let cid: u16 = kani::any();
    let a = Abort { sqid, cid };
    assert_eq!(Abort::decode(&a.encode()), Some(a));
    let cns: u8 = kani::any();
    let nsid: u32 = kani::any();
    let cntid: u16 = kani::any();
    let csi: u8 = kani::any();
    let i = Identify {
        cns,
        nsid,
        cntid,
        csi,
    };
    assert_eq!(Identify::decode(&i.encode()), Some(i));
}

/// Read/Write encoding is inverted by decoding for every field value.
#[kani::proof]
fn rw_roundtrip() {
    let nsid: u32 = kani::any();
    let slba: u64 = kani::any();
    let nlb: u32 = kani::any();
    kani::assume(nlb >= 1 && nlb <= 65536);
    let control: u16 = kani::any();
    let dsm: u8 = kani::any();
    let dspec: u16 = kani::any();
    let reftag: u32 = kani::any();
    let lbat: u16 = kani::any();
    let lbatm: u16 = kani::any();
    let rw = ReadWrite {
        nsid,
        slba,
        nlb,
        control,
        dsm,
        dspec,
        reftag,
        lbat,
        lbatm,
    };
    let s = rw.read().unwrap();
    assert_eq!(ReadWrite::decode(&s), Some(rw));
    assert_eq!(s.cdw12() & 0xffff, nlb - 1);
}

/// Fixed-size descriptor encodings are bijective.
#[kani::proof]
fn descriptor_roundtrips() {
    let addr: u64 = kani::any();
    let length: u32 = kani::any();
    let t: u8 = kani::any();
    let sub: u8 = kani::any();
    kani::assume(sub <= 0xf);
    kani::assume(t <= 5);
    let d = SglDescriptor {
        addr,
        length,
        kind: SglType::from_nibble(t),
        subtype: sub,
    };
    assert_eq!(SglDescriptor::from_bytes(d.to_bytes()), d);
    let cattr: u32 = kani::any();
    let r = DsmRange {
        cattr,
        nlb: length,
        slba: addr,
    };
    assert_eq!(DsmRange::from_bytes(r.to_bytes()), r);
    let ms: u16 = kani::any();
    let ds: u8 = kani::any();
    let rp: u8 = kani::any();
    kani::assume(rp <= 3);
    let l = Lbaf { ms, ds, rp };
    assert_eq!(Lbaf::from_bytes(l.to_bytes()), l);
}

/// The fabrics commands decode to what was encoded, for every field value
/// and command id, and are never mistaken for one another.
#[kani::proof]
fn fabrics_roundtrip() {
    let c = Connect {
        recfmt: kani::any(),
        qid: kani::any(),
        sqsize: kani::any(),
        cattr: kani::any(),
        kato_ms: kani::any(),
    };
    let cid: u16 = kani::any();
    let s = c.encode().with_cid(cid);
    assert_eq!(Connect::decode(&s), Some(c));
    assert_eq!(s.cid(), cid);
    assert_eq!(PropertyGet::decode(&s), None);
    let g = PropertyGet {
        offset: kani::any(),
        wide: kani::any(),
    };
    assert_eq!(PropertyGet::decode(&g.encode()), Some(g));
    assert_eq!(PropertySet::decode(&g.encode()), None);
    let p = PropertySet {
        offset: kani::any(),
        wide: kani::any(),
        value: kani::any(),
    };
    assert_eq!(PropertySet::decode(&p.encode()), Some(p));
    assert_eq!(Connect::decode(&p.encode()), None);
}

/// A Connect completion's DW0 decodes to what a target encoded, for every
/// controller id and flag pair.
#[kani::proof]
fn connect_result_roundtrip() {
    let r = ConnectResult {
        cntlid: kani::any(),
        auth_required: kani::any(),
        secure_concat_required: kani::any(),
    };
    assert_eq!(ConnectResult::from_result(r.to_result()), r);
}
