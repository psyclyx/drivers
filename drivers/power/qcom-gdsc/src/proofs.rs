use crate::{
    Status,
    regs::{CLK_DIS_WAIT, HW_CONTROL, SW_OVERRIDE, takeover},
};
#[kani::proof]
fn preserves_vote() {
    let raw: u32 = kani::any();
    let cycles: u8 = kani::any();
    let handoff = takeover(raw, Some(cycles));
    assert_eq!(handoff.is_some(), cycles < 16);
    if let Some(value) = handoff {
        assert_eq!(
            (value ^ raw) & !(CLK_DIS_WAIT | SW_OVERRIDE | HW_CONTROL),
            0
        );
        assert_eq!(Status::decode(value).clock_wait, cycles);
        assert_eq!(value & (HW_CONTROL | SW_OVERRIDE), 0);
    }
}
#[kani::proof]
fn inherited() {
    let raw: u32 = kani::any();
    let before = Status::decode(raw);
    let after = Status::decode(takeover(raw, None).unwrap());
    assert_eq!(before.requested, after.requested);
    assert_eq!(before.retained, after.retained);
    assert_eq!(before.clock_wait, after.clock_wait);
    assert!(!after.hardware);
}
