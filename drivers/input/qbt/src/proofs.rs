//! Contact geometry and event safety.
use crate::{Area, Firmware, Point, Radius, Scale, Wake};
use hw::Instant;
#[kani::proof]
fn release_includes_entry() {
    let [left, top, right, bottom, x, y]: [u16; 6] = kani::any();
    let area = Area {
        left,
        top,
        right,
        bottom,
    };
    let p = Point { x, y };
    let expanded = area.expanded();
    assert_eq!(expanded.is_ok(), left <= right && top <= bottom);
    if area.contains(p) {
        assert!(expanded.unwrap().contains(p));
    }
}
#[kani::proof]
fn axis_thresholds() {
    let [x, y, dx, dy]: [u16; 4] = kani::any();
    let r = Radius { x: dx, y: dy };
    let from = Point { x: 0, y: 0 };
    let to = Point { x, y };
    assert_eq!(r.moved(from, to), x > dx || y > dy);
    assert_eq!(r.moved(to, from), r.moved(from, to));
}
#[kani::proof]
fn exact_downscale() {
    let x: u16 = kani::any();
    assert_eq!(Scale::new(2, 1).unwrap().axis(x).unwrap(), x >> 1);
    assert_eq!(Scale::UNITY.axis(x).unwrap(), x);
}
#[kani::proof]
fn centered_region() {
    let left: u16 = kani::any();
    let right: u16 = kani::any();
    let source: u16 = kani::any();
    let area = Area {
        left,
        right,
        top: 0,
        bottom: 0,
    };
    let width = u32::from(left) + u32::from(right);
    assert_eq!(
        Scale::centered(source, area).is_ok(),
        source != 0 && left <= right && width != 0 && width <= 65535
    );
}
#[kani::proof]
fn firmware_abi() {
    let n: u32 = kani::any();
    let event = Firmware::parse(&n.to_le_bytes());
    assert_eq!(event.is_ok(), (1..=3).contains(&n));
    if let Ok(e) = event {
        assert_eq!(e.encode(), n.to_le_bytes());
    }
}
#[kani::proof]
fn hold_expiration() {
    let now = Instant::from_nanos(kani::any());
    let mut wake = Wake::default();
    if let Ok(end) = wake.acquire(now, hw::time::ns(4)) {
        assert!(end > now);
        assert_eq!(wake.deadline(now), Some(end));
        assert_eq!(wake.deadline(end), None);
        assert!(wake.release(end));
    }
}

#[kani::proof]
fn sparse_index_and_last_write() {
    use crate::filter::{Change, Updates};
    let [a, b]: [u8; 2] = kani::any();
    let mut changes = Updates::new();
    let wrote = changes.record(a, None).is_ok();
    assert_eq!(wrote, usize::from(a) < touch::SLOTS);
    if let Some(event) = changes.slots.get(usize::from(b)) {
        assert_eq!(matches!(event, Change::Release), a == b);
    }
    if wrote {
        let id: u16 = kani::any();
        changes
            .record(
                a,
                Some(touch::Active {
                    tracking_id: id,
                    contact: touch::Contact::default(),
                }),
            )
            .unwrap();
        assert!(matches!(changes.slots[usize::from(a)],Change::Touch(_,Some(value)) if value==id));
    }
}

#[kani::proof]
fn tracking_identity_precedes_motion_suppression() {
    use crate::Phase;
    use crate::filter::{Change, Policy, Slot};
    let [old, new]: [u16; 2] = kani::any();
    let mut slot = Slot::default();
    let p = Policy {
        radius: Some(Radius { x: 0, y: 0 }),
        ..Policy::DISABLED
    };
    let mut update = |id| {
        slot.update(
            p,
            p.area,
            Change::Touch(touch::Contact::default(), Some(id)),
        )
        .unwrap()
    };
    assert_eq!(update(old), Some(Phase::Down));
    assert_eq!(
        update(new),
        if new == old { None } else { Some(Phase::Down) }
    );
}
