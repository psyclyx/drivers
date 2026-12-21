//! Ramps outlive dropped bus transactions and interrupted compensation.
mod common;

use common::{Bridge, World, bring_up, world_with};
use hw::time::us;
use pm8008::{Drive, Fault, Invalid, Rail, State, regs};
use pm8008_model::{Fault as Inject, ModelConfig, chip_enabled, misc, output};
use spmi_model::{Injection, PauseAfter};

const LDO: Rail = Rail::L1;
const OLD: u32 = 528_000;
const NEW: u32 = 1_008_000;

fn active() -> World {
    let (s, mut b, mut c) = world_with(ModelConfig {
        enabled: LDO.bit(),
        chip_enabled: true,
        stepper: [3; 7],
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(c.detected().unwrap().ramp(LDO, OLD, NEW), us(100));
    (s, b, c)
}
fn actual(b: &mut Bridge) -> u32 {
    let out = output(&mut b.bus_mut().bus, LDO);
    u32::from(u16::from_le_bytes([
        out.byte(regs::LDO_VSET_LB),
        out.byte(regs::LDO_VSET_LB + 1),
    ])) * 1000
}

#[test]
fn cancel_during_rollback_keeps_the_reverse_ramp() {
    let (s, mut b, mut c) = active();
    assert!(
        s.run_within(us(1), c.set_voltage(&mut b, &s, LDO, NEW, NEW))
            .is_none()
    );
    s.advance(us(99));
    let before = s.now();
    assert!(s.run_within(us(30), c.restore(&mut b, &s)).is_none());
    assert_eq!(actual(&mut b), OLD);
    assert!(s.run_within(us(69), c.restore(&mut b, &s)).is_none());
    assert_eq!(c.state(), State::Updating);
    assert_eq!(c.stop(&s), Err(Invalid::State.into()));
    assert_eq!(c.suspend(&s), Err(Invalid::State.into()));
    assert!(c.inputs().is_err());
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(before), us(100));
    assert_eq!(c.settings(LDO).unwrap().uv, OLD);
    c.stop(&s).unwrap();
}

#[test]
fn restore_cannot_reverse_a_live_voltage_early() {
    let (s, mut b, mut c) = active();
    let before = s.now();
    assert!(
        s.run_within(us(31), c.set_voltage(&mut b, &s, LDO, NEW, NEW))
            .is_none()
    );
    assert!(s.run_within(us(68), c.restore(&mut b, &s)).is_none());
    assert_eq!(actual(&mut b), NEW);
    assert_eq!(c.state(), State::Updating);
    assert!(s.run(c.set_enabled(&mut b, &s, LDO, false)).is_err());
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(before), us(200));
    assert_eq!(actual(&mut b), OLD);
}

#[test]
fn unknown_write_and_readback_restart_the_full_ramp() {
    // The first operation reaches the target but its completion never
    // returns. Lose the response during compensation in the same way.
    for ack in 1..=2 {
        let (s, b, mut c) = active();
        let mut paused = PauseAfter::new(b, ack);
        assert!(
            s.run_within(us(200), c.set_voltage(&mut paused, &s, LDO, NEW, NEW))
                .is_none()
        );
        let mut b = paused.into_inner();
        assert_eq!(actual(&mut b), NEW);
        assert!(s.run_within(us(99), c.restore(&mut b, &s)).is_none());
        assert_eq!(actual(&mut b), NEW);
        // A fresh read precedes the compensating write and verification.
        let mut paused = PauseAfter::new(b, ack + 1);
        assert!(s.run_within(us(200), c.restore(&mut paused, &s)).is_none());
        let mut b = paused.into_inner();
        assert_eq!(actual(&mut b), OLD);
        let before = s.now();
        s.run(c.restore(&mut b, &s)).unwrap();
        assert_eq!(s.now().since(before), us(100));
        assert_eq!(c.state(), State::Active);
    }
}

#[test]
fn torn_low_byte_can_move_farther_than_the_requested_step() {
    for fault in [Inject::LostHigh, Inject::NakHigh] {
        let (s, mut b, mut c) = active();
        s.run(c.set_voltage(&mut b, &s, LDO, NEW, NEW)).unwrap();
        // 0x03f0 to 0x0400 mV becomes 0x0300 when the high byte is lost.
        output(&mut b.bus_mut().bus, LDO).inject(fault);
        let before = s.now();
        assert!(
            s.run(c.set_voltage(&mut b, &s, LDO, 1_024_000, 1_024_000))
                .is_err()
        );
        assert_eq!(actual(&mut b), 768_000);
        assert!(s.run_within(us(49), c.restore(&mut b, &s)).is_none());
        assert_eq!(actual(&mut b), 768_000);
        s.run(c.restore(&mut b, &s)).unwrap();
        assert_eq!(s.now().since(before), us(100));
        assert_eq!(actual(&mut b), NEW);
    }
}

#[test]
fn torn_compensation_does_not_commit_or_skip_the_next_ramp() {
    let (s, mut b, mut c) = active();
    assert!(
        s.run_within(us(1), c.set_voltage(&mut b, &s, LDO, NEW, NEW))
            .is_none()
    );
    output(&mut b.bus_mut().bus, LDO).inject(Inject::LostHigh);
    assert_eq!(s.run(c.restore(&mut b, &s)), Err(Fault::Readback(1).into()));
    assert_eq!(actual(&mut b), 784_000);
    assert_eq!(c.state(), State::Updating);
    assert!(s.run_within(us(46), c.restore(&mut b, &s)).is_none());
    assert_eq!(actual(&mut b), 784_000);
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(actual(&mut b), OLD);
    assert_eq!(c.settings(LDO).unwrap().uv, OLD);
}

#[test]
fn ignored_mode_writes_are_detected_in_both_directions() {
    let (s, mut b, mut c) = bring_up();
    let ignore = Inject::Discard(regs::LDO_MODE_CTL1);
    output(&mut b.bus_mut().bus, LDO).inject(ignore);
    let field = spmi::Peripheral::new(1, LDO.page())
        .unwrap()
        .address(regs::LDO_MODE_CTL1);
    assert_eq!(
        s.run(c.set_mode(&mut b, &s, LDO, Drive::Idle)),
        Err(Fault::Field(field).into())
    );
    assert_eq!(c.state(), State::Updating);
    s.run(c.restore(&mut b, &s)).unwrap();
    let mut paused = PauseAfter::new(b, 2);
    assert!(
        s.run_within(us(1), c.set_mode(&mut paused, &s, LDO, Drive::Idle))
            .is_none()
    );
    let mut b = paused.into_inner();
    output(&mut b.bus_mut().bus, LDO).inject(ignore);
    assert_eq!(
        s.run(c.restore(&mut b, &s)),
        Err(Fault::Field(field).into())
    );
    assert_eq!(c.state(), State::Updating);
    assert!(c.stop(&s).is_err());
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(
        output(&mut b.bus_mut().bus, LDO).byte(regs::LDO_MODE_CTL1),
        0xa7
    );
}

#[test]
fn firmware_vote_handoff_requires_a_verified_chip_gate() {
    let (s, mut b, mut c) = world_with(ModelConfig {
        enabled: LDO.bit(),
        ..ModelConfig::default()
    });
    let ignore = Injection::Ignore(regs::MISC_CHIP_ENABLE);
    misc(&mut b.bus_mut().bus).inject(ignore);
    assert!(s.run(c.start(&mut b, &s)).is_err());
    assert_eq!(c.state(), State::Updating);
    assert!(c.settings(LDO).is_none());
    misc(&mut b.bus_mut().bus).inject(ignore);
    assert!(s.run(c.restore(&mut b, &s)).is_err());
    assert!(!chip_enabled(&mut b.bus_mut().bus));
    assert!(c.stop(&s).is_err());
    s.run(c.restore(&mut b, &s)).unwrap();
    assert!(c.settings(LDO).unwrap().enabled);
    assert!(chip_enabled(&mut b.bus_mut().bus));
    c.stop(&s).unwrap();
    assert!(chip_enabled(&mut b.bus_mut().bus));
}

#[test]
fn lost_output_or_gate_release_blocks_handoff() {
    let (s, mut b, mut c) = bring_up();
    assert!(
        s.run_within(us(1), c.set_enabled(&mut b, &s, LDO, true))
            .is_none()
    );
    output(&mut b.bus_mut().bus, LDO).inject(Inject::Discard(regs::LDO_ENABLE));
    assert!(s.run(c.restore(&mut b, &s)).is_err());
    assert!(chip_enabled(&mut b.bus_mut().bus));
    assert!(c.stop(&s).is_err());
    misc(&mut b.bus_mut().bus).inject(Injection::Ignore(regs::MISC_CHIP_ENABLE));
    assert!(s.run(c.restore(&mut b, &s)).is_err());
    assert_eq!(c.state(), State::Updating);
    assert!(chip_enabled(&mut b.bus_mut().bus));
    assert_eq!(
        output(&mut b.bus_mut().bus, LDO).byte(regs::LDO_ENABLE),
        0x40
    );
    s.run(c.restore(&mut b, &s)).unwrap();
    assert!(!chip_enabled(&mut b.bus_mut().bus));
    c.stop(&s).unwrap();
}

#[test]
fn interrupted_disable_cannot_expose_an_unsettled_reenable() {
    let (s, mut b, mut c) = world_with(ModelConfig {
        stepper: [3; 7],
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.set_enabled(&mut b, &s, LDO, true)).unwrap();
    misc(&mut b.bus_mut().bus).inject(Injection::Ignore(regs::MISC_CHIP_ENABLE));
    assert!(s.run(c.set_enabled(&mut b, &s, LDO, false)).is_err());
    let before = s.now();
    assert!(s.run_within(us(51), c.restore(&mut b, &s)).is_none());
    assert_eq!(c.state(), State::Updating);
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(before), us(111));
    assert!(c.settings(LDO).unwrap().enabled);
    s.run(c.set_enabled(&mut b, &s, LDO, false)).unwrap();
    assert!(!chip_enabled(&mut b.bus_mut().bus));
    c.stop(&s).unwrap();
}
