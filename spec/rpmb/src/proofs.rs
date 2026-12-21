//! Bounded verification of wire headers and all address/count limits.
use crate::*;

#[kani::proof]
fn rpmb_integer_fields() {
    let opcode: u16 = kani::any();
    let Some(message) = Message::from_raw(opcode) else {
        return;
    };
    let (start, count, counter, result): (u16, u16, u32, u16) = kani::any();
    let f = Frame::new(message, start, count, [0; 16], counter, result);
    assert_eq!(f.message(), Some(message));
    assert_eq!(f.counter(), counter);
    assert_eq!(f.address(), start);
    assert_eq!(f.count(), count);
    assert_eq!(f.result(), result);
    assert_eq!(f.authenticated().len(), MAC_BYTES);
    assert_eq!(f.data().len(), BLOCK);
}

#[kani::proof]
fn rpmb_region_bounds() {
    let geometry = Geometry {
        medium: Medium::Ufs(kani::any()),
        capacity: kani::any(),
        read: kani::any(),
        write: kani::any(),
    };
    let (start, count, write): (u16, u16, bool) = kani::any();
    if geometry.check(start, count, write).is_ok() {
        assert_ne!(count, 0);
        assert!(count <= if write { geometry.write } else { geometry.read });
        let last = u64::from(start) + u64::from(count) - 1;
        assert!(last <= u64::from(u16::MAX) && last < u64::from(geometry.capacity));
        assert!(matches!(geometry.medium, Medium::Ufs(0..=3)));
    }
}

#[kani::proof]
fn rpmb_read_framing() {
    let medium = if kani::any() {
        Medium::Emmc
    } else {
        Medium::Ufs(1)
    };
    let (start, count): (u16, u16) = kani::any();
    let geometry = Geometry {
        medium,
        capacity: 1 << 16,
        read: u16::MAX,
        write: 32,
    };
    let request = [Frame::read(medium, start, count, [0; 16])];
    let plan = Plan::new(geometry, &request, usize::from(count));
    assert_eq!(
        plan.is_ok(),
        count > 0 && u32::from(start) + u32::from(count) <= 1 << 16
    );
    if let Ok(plan) = plan {
        assert_eq!(plan.scratch(), usize::from(count) * 512);
    }
}
