//! Symbolic wire checks.
use crate::{Doorbell, IrqHandle, wire};
use hw::MsiMsg;

#[kani::proof]
fn doorbell_codec() {
    let n: u16 = kani::any();
    assert_eq!(wire::encode(n).0, u32::from(n) | 0x1_0000);
}
#[kani::proof]
fn mapping_fits() {
    let base: u64 = kani::any();
    let size: u64 = kani::any();
    let address: u64 = kani::any();
    if let Ok(db) = Doorbell::new(base, size, address) {
        assert_eq!(base + u64::from(db.offset()), address);
        assert!(address + 4 <= base + size);
        assert!(db.matches(base as u32 | 4, (base >> 32) as u32));
        assert_eq!(db.physical(base), Some(address));
    }
}
#[kani::proof]
fn route() {
    let base = MsiMsg {
        address: kani::any(),
        data: kani::any(),
    };
    let n: u8 = kani::any();
    let i: u8 = kani::any();
    if let Ok(route) = IrqHandle::route(base, n, 0) {
        assert!(matches!(n, 2 | 4 | 8 | 16));
        let msg = route.message(i);
        assert_eq!(msg.is_some(), i < n);
        if let Some(msg) = msg {
            assert_eq!(msg.data, base.data + u32::from(i));
            let irq = route.take_irq(msg).unwrap();
            assert_eq!(irq.index(), i);
        }
    }
}
