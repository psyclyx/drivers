//! Gauge recharge requests, high duty cycle and aggregate cooling.
use charger::{
    Load, Point,
    secondary::{Feed, Role, Supply},
};
use core::pin::pin;
use hw::{exec::step, time::ms};
use qcom_smb5::{
    Charge, Controller, Error, Fault, Invalid, Recharge, State,
    feedback::Feedback,
    regs::{
        ADC_ITERM, ADC_RECHARGE, AICL_STATUS, CHG_ENABLE, CHG_STATUS, CHGR_CFG2, FCC, INHIBIT,
        RECHARGE_SAMPLES, RECHARGE_SOC, SAFETY_TIMER,
    },
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
use thermal::Cooling;
const SOC: Charge = Charge {
    recharge: Recharge::Percent(80),
    ..PROFILE
};
const TABLE: &[u16] = &[1200, 800, 500];
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = qcom_smb5_model::bus();
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    (h, b, c)
}
fn page(b: &mut TargetBus) -> &mut [u8; 256] {
    &mut b.target::<Page>(BANK.charger).unwrap().regs
}
fn terminated() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let (h, mut b, mut c) = setup();
    h.run(c.configure(&mut b, &h, SOC)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    page(&mut b)[CHG_STATUS as usize] = 5;
    b.log.clear();
    (h, b, c)
}

#[test]
fn cancellation_and_reconfiguration_cannot_shorten_recharge() {
    let (h, mut b, mut c) = terminated();
    let start = h.now();
    assert_eq!(h.run_within(ms(7), c.force_recharge(&mut b, &h)), None);
    assert!(c.recharge_pending());
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    h.run(c.stop(&mut b, &h)).unwrap();
    h.run(c.start(&mut b, &h)).unwrap();
    h.run(c.configure(&mut b, &h, SOC)).unwrap();
    assert!(c.recharge_pending());
    h.advance_to(start + ms(49));
    assert!(step(pin!(c.enable(&mut b, &h, true))).is_pending());
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    h.run(c.enable(&mut b, &h, true)).unwrap();
    assert_eq!(h.now(), start + ms(50));
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 1);
    assert!(!c.recharge_pending());
}

#[test]
fn lost_disable_response_times_from_confirmed_inhibit() {
    let (h, mut b, mut c) = terminated();
    h.run(c.force_recharge(&mut b, &h)).unwrap();
    let write = b
        .log
        .iter()
        .position(|(p, r, w, _)| *p == BANK.charger && *r == CHG_ENABLE && *w)
        .unwrap()
        + 1;
    // Cancel after the inhibit or its readback reached the target.
    for index in [write, write + 1] {
        let (h, mut b, mut c) = terminated();
        let mut pause = spmi_model::PauseAfter::new(&mut b, index);
        assert!(step(pin!(c.force_recharge(&mut pause, &h))).is_pending());
        assert!(c.recharge_pending());
        assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
        h.advance(ms(32));
        let recovered = h.now();
        h.run(c.enable(&mut b, &h, true)).unwrap();
        assert_eq!(h.now(), recovered + ms(50));
        assert!(!c.recharge_pending());
    }
}

#[test]
fn ignored_inhibit_and_unexpected_reenable_require_fresh_holds() {
    let (h, mut b, mut c) = terminated();
    let mismatch = Err(Error::Device(Fault::Readback(CHG_ENABLE)));
    b.target::<Page>(BANK.charger).unwrap().stuck = Some(CHG_ENABLE);
    assert_eq!(h.run(c.force_recharge(&mut b, &h)), mismatch);
    assert!(c.recharge_pending());
    b.target::<Page>(BANK.charger).unwrap().stuck = None;
    let start = h.now();
    assert_eq!(h.run_within(ms(30), c.enable(&mut b, &h, true)), None);
    page(&mut b)[CHG_ENABLE as usize] |= 1;
    assert_eq!(h.run(c.enable(&mut b, &h, true)), mismatch);
    assert_eq!(h.now(), start + ms(50));
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    assert!(c.recharge_pending());
    h.run(c.enable(&mut b, &h, true)).unwrap();
    assert_eq!(h.now(), start + ms(100));
    assert!(!c.recharge_pending());
}

#[test]
fn pending_enable_rechecks_temperature_after_the_hold() {
    let (h, mut b, mut c) = terminated();
    assert!(step(pin!(c.force_recharge(&mut b, &h))).is_pending());
    let start = h.now();
    page(&mut b)[qcom_smb5::regs::CHG_TEMP as usize] = 8;
    assert_eq!(
        h.run(c.enable(&mut b, &h, true)),
        Err(Fault::Temperature(8).into())
    );
    assert_eq!(h.now(), start + ms(50));
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
}

#[test]
fn gauge_side_controls() {
    let (h, mut b, mut c) = setup();
    h.run(c.configure(&mut b, &h, SOC)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    assert_eq!(
        h.run(c.feedback(&mut b, &h)),
        Ok(Feedback {
            done: false,
            limited: false,
            recharge: Some(80),
            secondary: None
        })
    );
    assert_eq!(
        h.run(c.force_recharge(&mut b, &h)),
        Err(Invalid::State.into())
    );
    h.run(c.recharge_percent(&mut b, &h, 93)).unwrap();
    assert_eq!(page(&mut b)[RECHARGE_SOC as usize], 237);
    assert_eq!(c.profile().unwrap().recharge, Recharge::Percent(93));
    assert!(h.run(c.recharge_percent(&mut b, &h, 255)).is_err());
    page(&mut b)[CHG_STATUS as usize] = 5;
    let at = c.high_duty_irq(h.now()).unwrap();
    assert_eq!(at.since(h.now()), ms(60));
    assert_eq!(
        h.run(c.feedback(&mut b, &h)),
        Ok(Feedback {
            done: true,
            limited: true,
            recharge: Some(93),
            secondary: None
        })
    );
    h.advance(ms(60));
    assert!(!h.run(c.feedback(&mut b, &h)).unwrap().limited);
    b.target::<Page>(BANK.dcdc).unwrap().regs[AICL_STATUS as usize] = 64;
    assert!(h.run(c.feedback(&mut b, &h)).unwrap().limited);
    let start = h.now();
    h.run(c.force_recharge(&mut b, &h)).unwrap();
    assert!(h.now().since(start) >= ms(50));
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 1);
    assert!(!h.run(c.feedback(&mut b, &h)).unwrap().done);
    page(&mut b)[CHG_STATUS as usize] = 5;
    {
        let mut f = pin!(c.force_recharge(&mut b, &h));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
}
#[test]
fn vote_limits_both_branches() {
    let (h, mut b, mut c) = setup();
    h.run(c.configure(&mut b, &h, PROFILE)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    assert!(c.governor(&[1000, 900, 950]).is_err());
    assert!(c.governor(&[1000, 123]).is_err());
    let mut governor = c.governor(TABLE).unwrap();
    assert_eq!(Cooling::<TargetBus>::maximum(&governor), 4);
    assert_eq!(
        h.run(governor.cool(&mut b, &h, 5)),
        Err(Error::Invalid(Invalid::Range))
    );
    h.run(governor.cool(&mut b, &h, 1)).unwrap();
    assert_eq!(Cooling::<TargetBus>::current(&governor), 1);
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 1);
    assert_eq!(page(&mut b)[FCC as usize], 24);
    assert_eq!(c.profile().unwrap().current_ma, 1200);
    assert!(c.governor(&[1000, 900]).is_err());
    h.run(c.configure(
        &mut b,
        &h,
        Charge {
            current_ma: 750,
            ..PROFILE
        },
    ))
    .unwrap();
    let feed = Feed {
        supply: Supply::Usb,
        point: Point {
            uv: 5_000_000,
            ua: 1_500_000,
        },
    };
    let total = Load {
        input_ua: 1_400_000,
        charge_ua: 1_200_000,
        float_uv: 4_200_000,
    };
    assert!(c.allocation(Role::Parallel, feed, total, 500).is_ok());
    assert!(
        c.allocation(
            Role::Parallel,
            feed,
            Load {
                charge_ua: 1_200_001,
                ..total
            },
            500
        )
        .is_err()
    );
    h.run(c.governor(TABLE).unwrap().cool(&mut b, &h, 3))
        .unwrap();
    assert_eq!(c.profile().unwrap().current_ma, 500);
    h.run(c.configure(&mut b, &h, PROFILE)).unwrap();
    assert_eq!(page(&mut b)[FCC as usize], 10);
    h.run(c.enable(&mut b, &h, true)).unwrap();
    h.run(c.governor(TABLE).unwrap().cool(&mut b, &h, 4))
        .unwrap();
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    assert_eq!(c.profile(), None);
    assert_eq!(
        h.run(c.configure(&mut b, &h, PROFILE)),
        Err(Invalid::Conflict.into())
    );
    assert!(h.run(c.enable(&mut b, &h, true)).is_err());
    h.run(c.governor(TABLE).unwrap().cool(&mut b, &h, 0))
        .unwrap();
    assert_eq!(c.profile(), Some(PROFILE));
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    h.run(c.enable(&mut b, &h, true)).unwrap();
    assert_eq!(page(&mut b)[FCC as usize], 30);
}
#[test]
fn latch_failure_does_not_publish_vote() {
    let (h, mut b, mut c) = setup();
    h.run(c.configure(&mut b, &h, PROFILE)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    b.target::<Page>(BANK.charger).unwrap().stuck = Some(FCC);
    let mut g = c.governor(TABLE).unwrap();
    assert_eq!(
        h.run(g.cool(&mut b, &h, 2)),
        Err(Fault::Readback(FCC).into())
    );
    assert_eq!(c.cooling_level(), 0);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
}
#[test]
fn safety_thresholds_must_latch() {
    for r in [
        ADC_ITERM,
        ADC_RECHARGE,
        CHGR_CFG2,
        INHIBIT,
        RECHARGE_SAMPLES,
        SAFETY_TIMER,
        RECHARGE_SOC,
    ] {
        let (h, mut b, mut c) = setup();
        b.target::<Page>(BANK.charger).unwrap().stuck = Some(r);
        let profile = if r == RECHARGE_SOC { SOC } else { PROFILE };
        assert_eq!(
            h.run(c.configure(&mut b, &h, profile)),
            Err(Fault::Readback(r).into())
        );
        assert_eq!(c.profile(), None);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    }
}
#[test]
fn repeated_cutoff_survives_handoff() {
    let (h, mut b, mut c) = setup();
    for level in [4, 3] {
        h.run(c.governor(TABLE).unwrap().cool(&mut b, &h, level))
            .unwrap();
        page(&mut b)[CHG_ENABLE as usize] = 1;
        let handoff = h.run(c.start(&mut b, &h)).unwrap();
        assert!(handoff.charging);
        h.run(c.governor(TABLE).unwrap().cool(&mut b, &h, level))
            .unwrap();
        assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    }
}
#[test]
fn ambiguous_power_and_stale_profile() {
    let (h, mut b, mut c) = setup();
    h.run(c.configure(&mut b, &h, SOC)).unwrap();
    for path in [0, 1, 0x18, 0x19, 0x51] {
        b.target::<Page>(BANK.dcdc).unwrap().regs[qcom_smb5::regs::POWER_PATH as usize] = path;
        assert_eq!(
            h.run(c.enable(&mut b, &h, true)),
            Err(Fault::Input(path).into())
        );
    }
    b.target::<Page>(BANK.charger).unwrap().stuck = Some(RECHARGE_SOC);
    assert_eq!(
        h.run(c.recharge_percent(&mut b, &h, 94)),
        Err(Fault::Readback(RECHARGE_SOC).into())
    );
    assert_eq!(c.profile(), None);
    assert_eq!(h.run(c.feedback(&mut b, &h)).unwrap().recharge, Some(80));
}
