//! Link, UTMI, PIPE and crossbar recovery across interrupted starts.
mod common;
use common::{bring_up, check_stop, world};
use exynos_usbdrd::{
    Error, Fault, State,
    regs::{blk as b, combo as c, eusb as e, tca as t},
};
use exynos_usbdrd_model::{BLK, COMBO, EUSB, Fault as F, TCA, resources};
use hw::time::us;
use sim::Access;
use usb_pd::typec::Orientation;

const LINK: usize = BLK + b::LINK_CLKRST.offset;

#[test]
fn interrupted_link_reset_holds_clocks_and_preserves_sibling_fields() {
    let (s, mut phy) = world();
    let mut ops = resources(&s);
    assert_eq!(
        s.run_within(us(1002), phy.start(&s, Orientation::Cc2, false, &mut ops)),
        None
    );
    assert!(phy.link_reset_pending());
    s.with_device(|m, _| {
        assert_eq!(m.votes(), 7);
        assert_eq!(m.get(BLK, b::LINK_CLKRST), 1);
        m.set(BLK, b::LINK_CLKRST, 0x31);
    });
    s.clear_trace();
    assert_eq!(s.run_within(us(7), phy.stop(&s, &mut ops)), None);
    assert!(phy.link_reset_pending());
    assert_eq!(s.trace().len(), 0);
    assert_eq!(s.run_within(us(1), phy.stop(&s, &mut ops)), None);
    assert!(!phy.link_reset_pending());
    s.with_device(|m, _| assert_eq!(m.get(BLK, b::LINK_CLKRST), 0x30));
    assert!(s.trace().iter().all(|a| matches!(
        a,
        Access::Write { offset: LINK, .. } | Access::Read { offset: LINK, .. }
    )));
    check_stop(&s, &mut phy);
    assert_eq!(
        s.trace()
            .iter()
            .filter(|a| matches!(a, Access::Write { offset: LINK, .. }))
            .count(),
        1
    );
}

#[test]
fn rejected_link_release_is_retryable_and_removal_requires_no_registers() {
    for removed in [false, true] {
        let (s, mut phy) = world();
        let mut ops = resources(&s);
        assert_eq!(
            s.run_within(us(1005), phy.start(&s, Orientation::Cc1, false, &mut ops)),
            None
        );
        s.with_device(|m, _| m.inject(F::Ignore(LINK)));
        assert!(matches!(
            s.run(phy.stop(&s, &mut ops)),
            Err(Error::Device(Fault::Readback { offset: LINK, .. }))
        ));
        assert!(phy.link_reset_pending());
        s.with_device(|m, _| assert_eq!(m.votes(), 7));
        if removed {
            s.with_device(|m, _| m.vanish());
            s.clear_trace();
            s.run(phy.release_removed(&s, &mut ops)).unwrap();
            assert_eq!(s.trace().len(), 0);
        } else {
            s.with_device(|m, _| m.clear());
            check_stop(&s, &mut phy);
            s.run(phy.start(&s, Orientation::Cc1, false, &mut ops))
                .unwrap();
            check_stop(&s, &mut phy);
        }
        assert!(!phy.link_reset_pending());
        assert_eq!(phy.state(), State::Stopped);
    }
}

#[test]
fn failed_reset_edges_are_observed_before_calibration() {
    for offset in [
        LINK,
        EUSB + e::RST_CTRL.offset,
        COMBO + c::PHY_RST_CTRL.offset,
    ] {
        let (s, mut phy) = world();
        s.with_device(|m, _| m.inject(F::Ignore(offset)));
        let result = s.run(phy.start(&s, Orientation::Cc1, true, &mut resources(&s)));
        assert!(
            matches!(result, Err(Error::Device(Fault::Readback { .. }))),
            "{offset:#x} {result:?}"
        );
        s.with_device(|m, _| {
            assert_eq!(m.writes().len(), 0);
            m.clear();
        });
        check_stop(&s, &mut phy);
    }
}

#[test]
fn interrupted_utmi_reset_keeps_clock_for_ese1() {
    let (s, mut phy) = world();
    let mut ops = resources(&s);
    s.run(phy.start(&s, Orientation::Cc1, false, &mut ops))
        .unwrap();
    let start = s.now();
    assert_eq!(s.run_within(us(30), phy.reset_eusb(&s)), None);
    assert_eq!(s.with_device(|m, _| m.get(EUSB, e::CMN_CTRL)) & 1, 1);
    check_stop(&s, &mut phy);
    assert_eq!(s.now().since(start), us(3548));
    assert_eq!(s.with_device(|m, _| m.get(EUSB, e::CMN_CTRL)) & 1, 0);
}

#[test]
fn failed_crossbar_cleanup_retains_ownership_and_merges_sibling_masks() {
    let (s, mut phy) = world();
    bring_up(&s, &mut phy);
    s.with_device(|m, _| m.set(TCA, t::INTR_EN, 0x801));
    assert_eq!(s.run_within(us(1), phy.low_power(&s, true)), None);
    s.with_device(|m, _| {
        assert_eq!(m.get(TCA, t::INTR_EN), 0x803);
        m.set(TCA, t::INTR_EN, 0x403);
        m.inject(F::Ignore(TCA + t::INTR_EN.offset));
    });
    assert!(matches!(
        s.run(phy.stop(&s, &mut resources(&s))),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    s.with_device(|m, _| {
        assert_ne!(m.votes() & 16, 0);
        m.clear();
    });
    check_stop(&s, &mut phy);
    s.with_device(|m, _| assert_eq!(m.get(TCA, t::INTR_EN), 0x401));
}
