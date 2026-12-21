use crate::{Completion, Header, Revision, Roles, Sequence};
#[kani::proof]
fn header() {
    let rev = match kani::any::<u8>() {
        0 => Revision::R1,
        1 => Revision::R2,
        _ => Revision::R3,
    };
    let h = Header {
        kind: kani::any(),
        id: kani::any(),
        roles: Roles {
            source: kani::any(),
            host: kani::any(),
            revision: rev,
        },
    };
    let count = kani::any();
    let extended = kani::any();
    if let Ok(word) = h.encode(count, extended) {
        assert_eq!(Header::decode(word), Ok((h, count, extended)));
        assert!(usize::from(count) * 4 + 2 <= crate::MAX_MESSAGE);
    }
}
#[kani::proof]
fn sequence() {
    let id = kani::any::<u8>() & 7;
    let mut s = Sequence {
        next: id,
        last: None,
    };
    s.complete(Completion::Discarded);
    assert_eq!(s.id(), id);
    s.complete(Completion::Sent);
    assert_eq!(s.id(), (id + 1) % 8);
}

#[kani::proof]
fn offer() {
    let word = kani::any::<u32>();
    if let Ok(pdo) = crate::power::Offer::decode(word) {
        assert_eq!(pdo.encode(), Ok(word));
    }
}

#[kani::proof]
fn structured_headers() {
    let raw = kani::any::<u32>();
    if let Ok(v) = crate::vdm::Vdm::decode(raw) {
        assert_eq!(v.encode(), Ok(raw));
        assert_ne!(raw & 0x8000, 0);
        assert_ne!(v.svid, 0);
        assert!(v.position < 8 && v.command < 32);
    }
}

#[kani::proof]
fn mismatch_operating_current() {
    let offer = crate::power::Offer::Fixed {
        mv: 5000,
        ma: 3000,
        flags: 0,
    };
    let (operating, needed) = (kani::any(), kani::any());
    let r = crate::power::Request {
        draw: crate::power::Draw::Current(operating, needed),
        position: 1,
        usb: false,
        no_suspend: true,
        mismatch: kani::any(),
    };
    if let Ok(word) = r.encode(offer) {
        assert!(operating <= 3000);
        assert!(needed <= 3000 || r.mismatch);
        assert_eq!(((word >> 10) & 1023) * 10, operating);
        assert_eq!((word & 1023) * 10, needed);
    }
}

#[kani::proof]
fn pps_telemetry() {
    let raw = kani::any::<u32>();
    let report = crate::status::Pps(raw);
    if let Some(mv) = report.mv() {
        assert_eq!(mv / 20, raw & 0xffff);
    }
    if let Some(ma) = report.ma() {
        assert_eq!(ma / 50, (raw >> 16) & 255);
    }
}
