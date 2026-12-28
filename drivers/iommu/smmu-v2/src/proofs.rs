//! Wire invariants.
use crate::Stream;
#[kani::proof]
fn overlap() {
    let a = Stream {
        id: kani::any(),
        mask: kani::any(),
    };
    let b = Stream {
        id: kani::any(),
        mask: kani::any(),
    };
    assert_eq!(a.overlaps(b), b.overlaps(a));
    assert_eq!(a.normalized().overlaps(b), a.overlaps(b));
    if a.overlaps(b) {
        let hit = Stream::exact(a.normalized().id | b.normalized().id);
        assert!(hit.overlaps(a) && hit.overlaps(b));
    }
}
#[kani::proof]
fn tlbi_layout() {
    let asid: u16 = kani::any();
    let va: u64 = kani::any::<u64>() & 0x0000_ffff_ffff_ffff;
    let op = crate::wire::invalidate_va(asid, va);
    assert_eq!(op >> 48, u64::from(asid));
    assert_eq!((op << 16) >> 4, va & !4095);
}

#[kani::proof]
fn geometry() {
    let ids = crate::Ids {
        id0: kani::any(),
        id1: kani::any(),
        id2: kani::any(),
    };
    let bytes: usize = kani::any();
    if let Ok(caps) = ids.decode(bytes) {
        assert!(caps.banks > caps.s2 && caps.banks <= 128);
        assert!(caps.bank(caps.banks) <= bytes);
        assert!(caps.ias <= 48 && caps.oas <= 48 && caps.pa <= 48);
        let bank: u8 = kani::any();
        if let Ok(cfg) = caps.domain(bank, true, false) {
            assert!(cfg.ias <= 39 && cfg.asid <= 128 && cfg.oas <= caps.pa);
        }
    }
}
#[kani::proof]
fn hardware_translation() {
    let par: u64 = kani::any();
    let va: u64 = kani::any();
    if let Ok(pa) = crate::wire::translated(par, va) {
        assert_eq!(par & 1, 0);
        assert_eq!(pa & 4095, va & 4095);
        assert_eq!(pa >> 12, (par >> 12) & 0x000f_ffff_ffff);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn policy_agreement() {
    use crate::{Actlr, Ids, Policy};
    let caps = Ids {
        id0: 1 << 30 | 1 << 27 | 13 << 9 | 8,
        id1: 1 << 28 | 4,
        id2: 1 << 15 | 1 << 12 | 5 << 8 | 2 << 4 | 2,
    }
    .decode(0x8000)
    .unwrap();
    let key = || Stream {
        id: kani::any::<u16>() & 8191,
        mask: kani::any::<u16>() & 8191,
    };
    let stream = key();
    let a = Actlr {
        stream: key(),
        value: kani::any::<u16>().into(),
    };
    let b = Actlr {
        stream: key(),
        value: kani::any::<u16>().into(),
    };
    let base = Policy::DEFAULT;
    let result = base.for_group(caps, &[stream], &[a, b]);
    assert_eq!(result, base.for_group(caps, &[stream], &[b, a]));
    let x = a.stream.overlaps(stream);
    let y = b.stream.overlaps(stream);
    assert_eq!(result.is_err(), x && y && a.value != b.value);
    if let Ok(p) = result {
        assert_eq!(
            p.actlr,
            if x {
                Some(a.value)
            } else if y {
                Some(b.value)
            } else {
                None
            }
        );
    }
}

#[kani::proof]
fn invalidation_plan_covers_the_request() {
    use crate::Tlbi;
    use iommu::arm::Request;
    let r = Request {
        asid: kani::any(),
        iova: kani::any(),
        size: kani::any(),
        leaf_size: kani::any(),
        leaf: kani::any(),
        uniform: kani::any(),
    };
    let ias: u8 = kani::any();
    kani::assume(ias >= 25 && ias <= 48);
    match Tlbi::plan(&r, ias) {
        Tlbi::Leaves {
            asid,
            iova,
            step,
            count,
        } => {
            assert!(r.leaf && r.uniform && asid == r.asid && iova == r.iova);
            assert!(count >= 1 && u64::from(count) <= Tlbi::LEAVES);
            // No operand overflows, and they end where the request does.
            assert_eq!(u64::from(count) * step, r.size);
            assert!(iova % 4096 == 0 && iova + r.size <= 1 << ias);
        }
        Tlbi::Asid(asid) => assert_eq!(asid, r.asid),
        Tlbi::All => unreachable!(),
    }
}

#[kani::proof]
fn external_roots_stay_in_the_bank() {
    use crate::Root;
    use iommu::arm::{DomainConfig, Tcr};
    let root = Root {
        ttbr0: kani::any(),
        contextidr: 0,
        tcr: Tcr {
            tsz: kani::any(),
            tg: kani::any(),
            irgn: kani::any(),
            orgn: kani::any(),
            sh: kani::any(),
            ips: kani::any(),
        },
        mair: 0,
    };
    let bank = DomainConfig {
        asid: 1,
        ias: 39,
        oas: 40,
        coherent_walk: kani::any(),
    };
    if root.fits(bank) {
        let base = root.ttbr0 & 0x0000_ffff_ffff_ffff;
        assert!(base < 1 << 40 && base % 4096 == 0);
        assert!(root.tcr.tsz >= 25 && root.tcr.tsz <= 39);
        assert_eq!(root.tcr.tg, 0);
        assert_eq!(base | u64::from(root.asid()) << 48, root.ttbr0);
    }
}

#[kani::proof]
fn switched_asids_never_meet_a_static_one() {
    let ids = crate::Ids {
        id0: kani::any(),
        id1: kani::any(),
        id2: kani::any(),
    };
    if let Ok(caps) = ids.decode(kani::any()) {
        let (bank, other): (u8, u8) = (kani::any(), kani::any());
        let (asid, bits): (u16, u8) = (kani::any(), kani::any());
        if bank != other
            && let Ok(fixed) = caps.domain(other, true, false)
        {
            assert!(!caps.asid_free(bank, fixed.asid, bits));
        }
        if caps.asid_free(bank, asid, bits) && bits < 16 {
            assert!(u32::from(asid) < 1 << bits);
        }
    }
}

#[kani::proof]
fn qtb_requests_stay_in_their_fields() {
    use crate::Query;
    let write: bool = kani::any();
    let q = Query {
        sid: kani::any(),
        iova: kani::any(),
        access: if write {
            iommu::Access::Write
        } else {
            iommu::Access::Read
        },
        privileged: kani::any(),
        instruction: kani::any(),
    };
    let [stream, kind, iova] = q.fields();
    // Neither a secure stream nor another access domain or snoop mode.
    assert_eq!(stream, u64::from(q.sid & 1023));
    assert_eq!(kind & 7 == 1, write);
    assert_eq!(kind & !(1 << 13 | 1 << 12 | 1), 1 << 3 | 4 << 8);
    assert_eq!(kind & 1 << 13 != 0, q.privileged);
    assert_eq!(kind & 1 << 12 != 0, q.instruction);
    assert_eq!(iova, q.iova);
}
