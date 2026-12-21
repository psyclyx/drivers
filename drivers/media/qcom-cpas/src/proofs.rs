//! Register fields, bandwidth arithmetic and topology safety.
use crate::{Bandwidth, Clock, Merge, Node, Path, Policy, Port, Revision, SlaveFault, Votes};

#[kani::proof]
fn fault_registers() {
    let words: [u32; 8] = kani::any();
    let f = SlaveFault {
        words,
        control: 0,
        valid: true,
    };
    assert_eq!(
        f.address(),
        ((u64::from(words[5]) << 32) | u64::from(words[4])) & 0xffff_ffff_ffff
    );
    assert_eq!(f.user(), (u64::from(words[7]) << 32) | u64::from(words[6]));
    assert!(f.extid() < 1 << 18);
    assert!(f.code() <= 7 && f.opcode() <= 7 && f.space() <= 63 && f.size() <= 7);
    assert_eq!(u32::from(f.opcode()), (words[0] & 0x70) >> 4);
}

#[kani::proof]
fn revision_ports() {
    let (camera, cpas) = (kani::any(), kani::any());
    let rev = Revision::identify(camera, cpas);
    let yes = matches!(camera, 0x0005_0200 | 0x0005_0405)
        && matches!(cpas, 0x1000_0000 | 0x1001_0000)
        || camera == 0x0005_0400 && cpas == 0x1000_0000;
    assert_eq!(rev.is_some(), yes);
    if let Some(r) = rev {
        assert!(r.qos(Port::Cdm).is_some() && r.qos(Port::Tfe0).is_some());
        assert_eq!(r.qos(Port::Tfe2).is_some(), camera == 0x0005_0405);
        assert_eq!(
            r.qos(Port::Ope).unwrap().thresholds.is_some(),
            camera == 0x0005_0400
        );
    }
}

fn traffic() -> Bandwidth {
    Bandwidth {
        camera: kani::any(),
        average: kani::any(),
        peak: kani::any(),
    }
}
#[kani::proof]
fn normalized_idempotent() {
    let v = traffic();
    let b = v.normalized();
    assert_eq!(b.normalized(), b);
    assert_eq!(b.camera == 0, b.average == 0);
    assert!(b.camera >= v.camera && b.average >= v.average && b.peak == v.peak);
}

#[kani::proof]
fn interleaved_overflow() {
    let a = traffic();
    let b = traffic();
    let sum = a.plus(b, Merge::Interleave);
    let fit = a.camera <= u64::MAX - b.camera / 2
        && a.average <= u64::MAX - b.average
        && a.peak <= u64::MAX - b.peak;
    assert_eq!(sum.is_ok(), fit);
    if let Ok(s) = sum {
        assert_eq!(s.camera - a.camera, b.camera / 2);
        assert_eq!(s.average - a.average, b.average);
        assert_eq!(s.peak - a.peak, b.peak);
    }
}

#[kani::proof]
fn clock_headroom() {
    let c = Clock {
        width: 16,
        margin: 25,
        minimum: 0,
    };
    let need = kani::any::<u64>();
    let required = u128::from(need) + u128::from(need / 4);
    let rate = c.rate(need, 0);
    assert_eq!(rate.is_ok(), required <= u128::from(u64::MAX));
    if let Ok(hz) = rate {
        assert!(u128::from(hz) * 16 >= required);
        assert!(u128::from(hz) * 16 - required < 16);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn one_leaf_isolation() {
    let client = kani::any::<u8>();
    let parent = kani::any::<u8>();
    let leaf = Node::Leaf {
        client,
        parent,
        factor: 0,
    };
    let root = Node::Port {
        merge: Merge::Sum,
        peak: true,
        factor: 1,
    };
    let v = Votes::new([leaf, root], Policy::LINUX);
    assert_eq!(v.is_ok(), parent == 1 && client < 64);
    if let Ok(mut votes) = v {
        let node = kani::any::<u8>();
        let other = kani::any::<u8>();
        let path = Path {
            node,
            rate: traffic(),
        };
        let change = votes.change(other, Some(1), &[path]);
        assert_eq!(change.is_ok(), other == client && node == 0);
        if let Ok(t) = change {
            assert_eq!(t.before().clients(), 0);
            assert_eq!(t.after().clients(), 1u64 << client);
        }
    }
}

#[kani::proof]
fn temporary_reservation_covers_both_traffic_vectors() {
    use interconnect::Bandwidth;
    let a = Bandwidth {
        average: kani::any(),
        peak: kani::any(),
    };
    let b = Bandwidth {
        average: kani::any(),
        peak: kani::any(),
    };
    let r = crate::publish::reserve(a, b);
    assert!(r.average >= a.average && r.average >= b.average);
    assert!(r.peak >= a.peak && r.peak >= b.peak);
    assert!(r.average == a.average || r.average == b.average);
    assert!(r.peak == a.peak || r.peak == b.peak);
}

#[kani::proof]
#[kani::unwind(5)]
fn dynamic_level_ceiling_and_fallback() {
    let f: u64 = kani::any();
    let d = crate::publish::Dynamic::new(&[(100, 10), (200, 30), (250, 40)], &[(10, 2), (40, 5)])
        .unwrap();
    let expected = match f {
        0..=100 => 2,
        101..=200 => 3,
        201..=250 => 5,
        _ => 7,
    };
    assert!(d.level(f) == expected);
}

#[kani::proof]
fn decoder_fuses() {
    let disable = kani::any();
    let pixel = kani::any();
    let mode = crate::Tfe2::from_words(disable, pixel).pixel_pipe();
    assert_eq!(mode.is_none(), disable != 0);
    assert_eq!(mode == Some(true), disable | pixel == 0);
    assert_eq!(mode == Some(false), disable == 0 && pixel != 0);
}
