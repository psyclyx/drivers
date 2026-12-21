//! Post-termination overshoot, withdrawal and interrupted PMIC votes.
use core::{pin::pin, time::Duration};
use hw::{exec::step, time::s};
use proptest::prelude::*;
use qcom_smb5::{
    Controller, Error, Fault, Input, Invalid,
    feedback::termination::{Decision, Gauge, Policy},
    regs::{CHG_ENABLE, CHG_STATUS, CMD_IL, RT_STS},
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::{PauseAfter, TargetBus};

const FULL: Gauge = Gauge {
    percent: 100,
    counter_bp: 10_000,
    learned_uah: 3_500_000,
    battery_uv: 4_099_000,
    float_uv: 4_100_000,
};
const HIGH: Gauge = Gauge {
    counter_bp: 10_076,
    battery_uv: 4_101_000,
    ..FULL
};
const POLICY: Policy = Policy::LINUX;
type World = (Sim<FlatRegs>, TargetBus, Controller);

fn page(b: &mut TargetBus, p: Peripheral) -> &mut [u8; 256] {
    &mut b.target::<Page>(p).unwrap().regs
}
fn set_paths(b: &mut TargetBus, usb: bool, dc: bool) {
    page(b, BANK.usb)[RT_STS as usize] = u8::from(usb) << 4;
    page(b, BANK.dc)[RT_STS as usize] = u8::from(dc) << 4;
}

fn terminated() -> World {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = qcom_smb5_model::bus();
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    h.run(c.configure(&mut b, &h, PROFILE)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    page(&mut b, BANK.charger)[CHG_STATUS as usize] = 0x85;
    set_paths(&mut b, true, true);
    page(&mut b, BANK.usb)[CMD_IL as usize] = 0x80;
    page(&mut b, BANK.dc)[CMD_IL as usize] = 0x26;
    b.log.clear();
    (h, b, c)
}

fn baseline(first: Gauge) -> World {
    let (h, mut b, mut c) = terminated();
    c.set_termination_guard(Some(POLICY)).unwrap();
    let start = h.now();
    let vote = h.run(c.monitor_termination(&mut b, &h, FULL)).unwrap();
    assert_eq!(
        vote,
        Decision {
            next: Some(start + s(300)),
            usb: false,
            dc: false,
            pending: false
        }
    );
    h.advance(s(299));
    c.set_termination_guard(Some(POLICY)).unwrap();
    assert_eq!(h.run(c.monitor_termination(&mut b, &h, HIGH)), Ok(vote));
    h.advance(s(1));
    let vote = h.run(c.monitor_termination(&mut b, &h, first)).unwrap();
    assert_eq!(vote.next, Some(start + s(600)));
    assert!(!vote.usb && !vote.dc);
    h.advance(s(300));
    assert!(!b.log.iter().any(|t| t.2));
    b.log.clear();
    (h, b, c)
}

#[test]
fn optional_guard_rejects_invalid_settings_and_gauge_values() {
    let (h, mut b, mut c) = terminated();
    assert_eq!(c.termination_vote(), None);
    assert_eq!(
        h.run(c.monitor_termination(&mut b, &h, FULL)),
        Err(Error::Invalid(Invalid::State))
    );
    for settings in [
        Policy {
            entry: Duration::ZERO,
            ..POLICY
        },
        Policy {
            exit: Duration::ZERO,
            ..POLICY
        },
        Policy {
            jump_bp: 0,
            ..POLICY
        },
        Policy {
            release_bp: 75,
            ..POLICY
        },
        Policy {
            suspend_bp: 10_001,
            ..POLICY
        },
    ] {
        assert_eq!(
            c.set_termination_guard(Some(settings)),
            Err(Error::Invalid(Invalid::Range))
        );
    }
    assert_eq!(b.log.len(), 0);
    c.set_termination_guard(Some(POLICY)).unwrap();
    let before = c.termination_vote();
    for bad in [
        Gauge {
            percent: 101,
            ..FULL
        },
        Gauge {
            counter_bp: -22,
            ..FULL
        },
        Gauge {
            counter_bp: 0,
            ..FULL
        },
        Gauge {
            battery_uv: 0,
            ..FULL
        },
        Gauge {
            float_uv: 0,
            ..FULL
        },
        Gauge {
            learned_uah: 0,
            ..FULL
        },
    ] {
        assert_eq!(
            h.run(c.monitor_termination(&mut b, &h, bad)),
            Err(Error::Invalid(Invalid::Range))
        );
        assert_eq!(c.termination_vote(), before);
    }
    c.set_termination_guard(None).unwrap();
    assert!(!b.log.iter().any(|t| t.2));
}

#[test]
fn suspend_requires_both_counter_and_voltage_then_release_never_enables() {
    for (usb, dc) in [(true, true), (true, false), (false, true)] {
        let (h, mut b, mut c) = baseline(FULL);
        set_paths(&mut b, usb, dc);
        let vote = h.run(c.monitor_termination(&mut b, &h, HIGH)).unwrap();
        assert_eq!(
            vote,
            Decision {
                next: Some(h.now() + s(60)),
                usb,
                dc,
                pending: false
            }
        );
        assert_eq!(
            page(&mut b, BANK.usb)[CMD_IL as usize],
            0x80 | u8::from(usb)
        );
        assert_eq!(page(&mut b, BANK.dc)[CMD_IL as usize], 0x26 | u8::from(dc));
        assert_eq!(page(&mut b, BANK.charger)[CHG_ENABLE as usize], 1);
        let blocked = Err(Error::Invalid(Invalid::Conflict));
        assert_eq!(c.set_termination_guard(None), blocked);
        assert_eq!(h.run(c.force_recharge(&mut b, &h)), blocked);
        assert!(!c.recharge_pending());
        assert_eq!(h.run(c.enable(&mut b, &h, true)), blocked);
        if usb {
            assert_eq!(h.run(c.usb(&mut b, &h, Input::Current(500))), blocked);
        }
        if dc {
            assert_eq!(h.run(c.dc(&mut b, &h, 500)), blocked);
        }
        h.advance(s(60));
        let edge = Gauge {
            counter_bp: 10_050,
            ..FULL
        };
        let vote = h.run(c.monitor_termination(&mut b, &h, edge)).unwrap();
        assert_eq!((vote.usb, vote.dc), (usb, dc));
        h.advance_to(vote.next.unwrap());
        b.log.clear();
        let below = Gauge {
            counter_bp: 10_049,
            ..FULL
        };
        let vote = h.run(c.monitor_termination(&mut b, &h, below)).unwrap();
        assert_eq!(
            vote,
            Decision {
                next: Some(h.now() + s(300)),
                usb: false,
                dc: false,
                pending: false
            }
        );
        assert!(!b.log.iter().any(|t| t.2));
        if usb {
            assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize], 0x81);
        }
        if dc {
            assert_eq!(page(&mut b, BANK.dc)[CMD_IL as usize], 0x27);
        }
    }
}

#[test]
fn strict_overshoot_edges_jump_filter_and_capacity_rebase() {
    for (first, second) in [
        (
            FULL,
            Gauge {
                counter_bp: 10_075,
                ..HIGH
            },
        ),
        (
            FULL,
            Gauge {
                battery_uv: FULL.float_uv,
                ..HIGH
            },
        ),
        (
            Gauge {
                battery_uv: HIGH.battery_uv,
                ..FULL
            },
            HIGH,
        ),
        (
            FULL,
            Gauge {
                counter_bp: 10_101,
                ..HIGH
            },
        ),
        (
            FULL,
            Gauge {
                learned_uah: FULL.learned_uah + 1,
                ..HIGH
            },
        ),
        (
            FULL,
            Gauge {
                counter_bp: i32::MAX,
                ..HIGH
            },
        ),
    ] {
        let (h, mut b, mut c) = baseline(first);
        let vote = h.run(c.monitor_termination(&mut b, &h, second)).unwrap();
        assert!(!vote.usb && !vote.dc);
        assert!(!b.log.iter().any(|t| t.2));
    }
    let (h, mut b, mut c) = baseline(FULL);
    let edge = Gauge {
        counter_bp: 10_100,
        ..HIGH
    };
    assert!(h.run(c.monitor_termination(&mut b, &h, edge)).unwrap().usb);
}
#[test]
fn charger_state_pack_and_detach_clear_votes_without_resume() {
    for reset in 0..3 {
        let (h, mut b, mut c) = baseline(FULL);
        assert!(h.run(c.monitor_termination(&mut b, &h, HIGH)).unwrap().usb);
        b.log.clear();
        let mut reading = FULL;
        match reset {
            0 => set_paths(&mut b, false, false),
            1 => reading.percent = 99,
            _ => page(&mut b, BANK.charger)[CHG_STATUS as usize] = 3,
        }
        let vote = h.run(c.monitor_termination(&mut b, &h, reading)).unwrap();
        assert_eq!(
            vote,
            Decision {
                usb: false,
                dc: false,
                next: None,
                pending: false
            }
        );
        assert!(!b.log.iter().any(|t| t.2));
        c.set_termination_guard(None).unwrap();
    }
}
#[test]
fn suspend_fault_still_attempts_the_other_path() {
    for (bad, other) in [(BANK.usb, BANK.dc), (BANK.dc, BANK.usb)] {
        let (h, mut b, mut c) = baseline(FULL);
        b.target::<Page>(bad).unwrap().stuck = Some(CMD_IL);
        assert_eq!(
            h.run(c.monitor_termination(&mut b, &h, HIGH)),
            Err(Error::Device(Fault::Readback(CMD_IL)))
        );
        assert_eq!(page(&mut b, other)[CMD_IL as usize] & 1, 1);
        assert!(c.termination_vote().unwrap().pending);
        assert_eq!(
            h.run(c.monitor_termination(&mut b, &h, FULL)),
            Err(Error::Invalid(Invalid::State))
        );
        b.target::<Page>(bad).unwrap().stuck = None;
        h.run(c.stop(&mut b, &h)).unwrap();
        h.run(c.start(&mut b, &h)).unwrap();
        let vote = h.run(c.finish_termination(&mut b, &h)).unwrap();
        assert!(!vote.pending && vote.usb && vote.dc);
        assert_eq!(page(&mut b, bad)[CMD_IL as usize] & 1, 1);
    }
}
#[test]
fn cancellation_across_observation_and_suspend() {
    let (h, mut b, mut c) = baseline(FULL);
    h.run(c.monitor_termination(&mut b, &h, HIGH)).unwrap();
    let n = b.log.len();
    for cut in 1..=n {
        let (h, mut b, mut c) = baseline(FULL);
        let mut delayed = PauseAfter::new(&mut b, cut);
        assert!(step(pin!(c.monitor_termination(&mut delayed, &h, HIGH))).is_pending());
        let vote = c.termination_vote().unwrap();
        if vote.pending {
            assert!(vote.usb && vote.dc);
            assert_eq!(
                h.run(c.usb(&mut b, &h, Input::Current(500))),
                Err(Error::Invalid(Invalid::Conflict))
            );
            h.run(c.finish_termination(&mut b, &h)).unwrap();
        } else {
            assert!(!b.log.iter().any(|t| t.2));
            h.run(c.monitor_termination(&mut b, &h, HIGH)).unwrap();
        }
        assert!(!c.termination_vote().unwrap().pending);
        assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize], 0x81);
        assert_eq!(page(&mut b, BANK.dc)[CMD_IL as usize], 0x27);
    }
    println!("{n} termination transfers");
}

proptest! {
    #[test]
    fn rounded_relative_threshold(reference in 9500_i32..=10_500,delta in 1_i32..=101) {
        let (h,mut b,mut c)=baseline(Gauge{counter_bp:reference,..FULL});
        let vote=h.run(c.monitor_termination(&mut b,&h,Gauge{counter_bp:reference+delta,..HIGH})).unwrap();
        let upper=(reference*10075+5000)/10000;
        prop_assert_eq!(vote.usb && vote.dc,delta<=100 && reference+delta>upper);
    }
}

#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    {
        let f = c.monitor_termination(&mut b, &h, FULL);
        hw::testing::assert_send(&f);
        println!("termination monitor {}", size_of_val(&f));
    }
    {
        let f = c.finish_termination(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("termination finish {}", size_of_val(&f));
    }
}
