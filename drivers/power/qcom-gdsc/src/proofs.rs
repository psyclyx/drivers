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
/// Only a core with every companion released counts as running.
#[kani::proof]
fn graphics_core_open() {
    let gdscr: u32 = kani::any();
    let resets: [u32; 3] = kani::any();
    let domain: u32 = kani::any();
    let running = crate::layout::open(gdscr, resets, domain);
    if running {
        assert!(Status::decode(gdscr).powered && Status::decode(gdscr).requested);
        assert!(resets.iter().all(|r| r & 1 == 0));
        assert!(domain & 0x11 == 0);
    }
    // Unrelated bits never matter.
    let noise: u32 = kani::any();
    assert_eq!(
        running,
        crate::layout::open(
            gdscr ^ (noise & 0x7fff_fffe),
            resets.map(|r| r ^ (noise & !1)),
            domain ^ (noise & !0x11)
        )
    );
}
/// Power-up waits touch their two fields and nothing else.
#[kani::proof]
fn ramp_waits() {
    use crate::regs::{EN_FEW_WAIT, EN_REST_WAIT, ramp};
    let raw: u32 = kani::any();
    let [rest, few]: [u8; 2] = kani::any();
    let value = ramp(raw, [rest, few]);
    assert_eq!(value.is_some(), rest < 16 && few < 16);
    if let Some(v) = value {
        assert_eq!((v ^ raw) & !(EN_REST_WAIT | EN_FEW_WAIT), 0);
        assert_eq!((v & EN_REST_WAIT) >> 20, u32::from(rest));
        assert_eq!((v & EN_FEW_WAIT) >> 16, u32::from(few));
        let (old, new) = (Status::decode(raw), Status::decode(v));
        assert_eq!(old, new);
    }
}
