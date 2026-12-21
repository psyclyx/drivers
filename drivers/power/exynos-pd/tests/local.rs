//! Power loss, lock relatching, trusted save/restore and restart.
mod common;
use common::{fast, pmu, world, world_with};
use core::num::NonZeroU32;
use exynos_pd::{
    Bank, Banks, Config, Controller, Cpu, Domain, Error, Fault, Hint, Invalid, State, Unit, Wait,
    regs::{CONTROLLER_OPTION, PLL_STABLE},
};
use exynos_pd_model::{Firmware, Injection, ModelConfig, banks};
use hw::{Reg, time::us};
use proptest::prelude::*;
const USB_PLL: Reg<u32> = Reg::new(0x10c);
const USB_MUX: Reg<u32> = Reg::new(0x650);
const CONTROL: u32 = 0x1100_0100;
#[test]
fn power_loss() {
    let mut total = 0;
    for &id in Domain::ALL {
        assert_eq!(Domain::from_cal_id(id.cal_id()), Some(id));
        let h = world(id);
        h.with_device(|d, _| d.set(id.cmu(), CONTROLLER_OPTION, CONTROL));
        let mut pmu = pmu(&h);
        let views = banks(&h, |u| id.uses(u));
        let map = Banks::new(&views).unwrap();
        let mut storage = vec![0; id.words()];
        total += storage.len();
        let mut ctrl = Controller::new(
            Config {
                timeouts: fast(),
                ..Config::new(id)
            },
            &mut storage,
        )
        .unwrap();
        let mut fw = Firmware(&h);
        ctrl.start(&map, &pmu, &h).unwrap();
        assert_eq!(ctrl.state(), State::On);
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, false)).unwrap();
        assert_eq!(ctrl.state(), State::Off);
        if id.words() != 0 {
            assert_eq!(
                ctrl.retained(id.cmu(), CONTROLLER_OPTION),
                Some(CONTROL),
                "{id:?}"
            );
            assert_eq!(h.with_device(|d, _| d.word(id.cmu(), CONTROLLER_OPTION)), 0);
        }
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, true)).unwrap();
        assert_eq!(ctrl.state(), State::On);
        assert!(ctrl.powered(&pmu).unwrap());
        if id.words() != 0 {
            assert_eq!(
                h.with_device(|d, _| d.word(id.cmu(), CONTROLLER_OPTION)),
                CONTROL,
                "{id:?}"
            );
        }
    }
    assert_eq!(total, 2014);
}
#[test]
fn secure_and_relock() {
    let id = Domain::Hsi0;
    let h = world(id);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| id.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut storage = vec![0; id.words()];
    let cfg = Config {
        domain: id,
        secure_id: NonZeroU32::new(0x33),
        timeouts: fast(),
    };
    let mut ctrl = Controller::new(cfg, &mut storage).unwrap();
    let mut fw = Firmware(&h);
    let debug = Reg::new(0x7000);
    let sys = Reg::new(0x104);
    h.with_device(|d, _| {
        d.set(Unit::CmuHsi0, USB_PLL, 0xa0fa_0401);
        d.set(Unit::CmuHsi0, USB_MUX, 0x10);
        d.set(Unit::SysHsi0, sys, u32::MAX);
        d.set(Unit::CmuHsi0, debug, 0x26);
        d.inject(Injection::Secure(-5));
    });
    ctrl.start(&map, &pmu, &h).unwrap();
    assert_eq!(
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, false)),
        Err(Error::Device(Fault::Firmware(-5)))
    );
    assert_eq!(ctrl.state(), State::SaveSecure);
    assert_eq!(
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, true)),
        Err(Error::Invalid(Invalid::State))
    );
    h.with_device(|d, _| d.inject(Injection::Power(id)));
    let r = h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, false));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Off,
            ..
        })
    ));
    assert_eq!(ctrl.state(), State::WaitOff);
    h.with_device(|d, _| d.release());
    h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, false)).unwrap();
    assert_eq!(ctrl.retained(Unit::SysHsi0, sys), Some(u32::MAX));
    h.with_device(|d, _| {
        assert_eq!(d.calls.len(), 2);
        assert_eq!(d.calls[1], [0x8200_0410, 0, 0x33, 2, 0, 0, 0, 0]);
        d.inject(Injection::Lock(Unit::CmuHsi0));
    });
    assert!(matches!(
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, true)),
        Err(Error::Timeout {
            waiting_for: Wait::Lock,
            ..
        })
    ));
    assert_eq!(ctrl.state(), State::Restoring);
    h.with_device(|d, _| {
        assert_eq!(d.word(Unit::CmuHsi0, USB_PLL) & PLL_STABLE.mask(), 0);
        d.release();
    });
    h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, true)).unwrap();
    h.with_device(|d, _| {
        assert_eq!(d.calls.len(), 3);
        assert_eq!(d.calls[2], [0x8200_0410, 1, 0x33, 2, 0, 0, 0, 0]);
        assert_eq!(d.word(Unit::CmuHsi0, USB_PLL), 0xa0fa_0401);
        assert_eq!(d.word(Unit::CmuHsi0, USB_MUX), 16);
        assert_eq!(d.word(Unit::SysHsi0, sys), u32::MAX);
        assert_eq!(d.word(Unit::CmuHsi0, debug), 0);
    });
}
#[test]
fn cancel_and_resume() {
    let h = world_with(ModelConfig::default());
    let mut pmu = pmu(&h);
    let id = Domain::Dpub;
    let views = banks(&h, |u| id.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut storage = vec![0; id.words()];
    let mut ctrl = Controller::new(Config::new(id), &mut storage).unwrap();
    let mut fw = Firmware(&h);
    ctrl.start(&map, &pmu, &h).unwrap();
    assert_eq!(ctrl.state(), State::Off);
    assert!(
        h.run_within(us(1), ctrl.set(&map, &mut pmu, &mut fw, &h, true))
            .is_none()
    );
    assert_eq!(ctrl.state().pending(), Some(true));
    h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, true)).unwrap();
    assert_eq!(ctrl.state(), State::On);
    h.with_device(|d, _| {
        assert_eq!(d.writes.len(), 1);
        d.vanish();
    });
    assert_eq!(
        h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, false)),
        Err(Error::Gone)
    );
}
#[test]
fn preflight() {
    let h = world(Domain::Hsi0);
    let views = banks(&h, |u| u == Unit::CmuHsi0);
    let map = Banks::new(&views).unwrap();
    assert!(matches!(
        map.check(Domain::Hsi0),
        Err(Error::Invalid(Invalid::Missing(Unit::SysHsi0)))
    ));
    assert!(Bank::new(Unit::CmuHsi0, h.mmio(), 1).is_err());
    let dup = [0, 1].map(|_| Bank::new(Unit::CmuHsi0, h.mmio(), 65536).unwrap());
    assert!(Banks::new(&dup).is_err());
    assert!(matches!(
        Controller::new(Config::new(Domain::Hsi0), &mut []),
        Err(Error::Invalid(Invalid::Storage(125)))
    ));
    assert_eq!(h.records().len(), 0);
}
#[test]
fn hints() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let cpu = Cpu::new(8, 7).unwrap();
    assert_eq!(cpu.inform.offset, 0x87c);
    assert_eq!(cpu.status.offset, 0x1604);
    h.with_device(|d, _| d.set_pmu(cpu.status, 1));
    assert!(cpu.powered(&pmu).unwrap());
    cpu.set(&mut pmu, Hint::Sicd).unwrap();
    assert!(cpu.hint(&pmu).unwrap().last_core());
    cpu.set(&mut pmu, Hint::C1).unwrap();
    assert!(!cpu.hint(&pmu).unwrap().last_core());
}
proptest! {
    #[test]
    fn abi(slot in any::<u8>(),core in any::<u8>(),id in any::<u16>()){
        prop_assert_eq!(Cpu::new(core,slot).is_some(),core<=8&&slot<=8);
        let binding=0xb138_0000|u32::from(id);
        prop_assert_eq!(Domain::from_cal_id(binding).map(Domain::cal_id),(id<26).then_some(binding));
        prop_assert!(Domain::from_cal_id(u32::from(id)).is_none());
    }
}

#[test]
fn reconcile_unlatched_and_uncertain_power_requests_in_both_directions() {
    let id = Domain::Hsi0;
    for lost_reply in [false, true] {
        let h = world(id);
        let mut pmu = pmu(&h);
        let views = banks(&h, |u| id.uses(u));
        let map = Banks::new(&views).unwrap();
        let mut storage = vec![0; id.words()];
        let mut ctrl = Controller::new(
            Config {
                domain: id,
                secure_id: NonZeroU32::new(1),
                timeouts: fast(),
            },
            &mut storage,
        )
        .unwrap();
        let mut fw = Firmware(&h);
        let offset = id.config().offset;
        h.with_device(|d, _| {
            d.set_pmu(id.config(), 0x21);
            d.set(id.cmu(), CONTROLLER_OPTION, CONTROL);
        });
        ctrl.start(&map, &pmu, &h).unwrap();
        for on in [false, true] {
            h.with_device(|d, _| {
                d.inject(if lost_reply {
                    Injection::ReplyLost(offset)
                } else {
                    Injection::Unlatched(offset)
                });
            });
            let error = if lost_reply {
                Fault::Transport(hw::Kind::Device)
            } else {
                Fault::Readback(offset)
            };
            assert_eq!(
                h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, on)),
                Err(error.into())
            );
            assert_eq!(
                ctrl.state(),
                if on { State::WaitOn } else { State::WaitOff }
            );
            h.advance(us(20));
            h.run(ctrl.set(&map, &mut pmu, &mut fw, &h, on)).unwrap();
            assert_eq!(ctrl.powered(&pmu), Ok(on));
            assert_eq!(
                h.with_device(|d, _| d.pmu(id.config())),
                0x20 | u32::from(on)
            );
        }
        h.with_device(|d, _| {
            assert_eq!(d.writes.iter().filter(|(o, _)| *o == offset).count(), 2);
            assert_eq!(d.calls.len(), 2);
            assert_eq!(d.word(id.cmu(), CONTROLLER_OPTION), CONTROL);
        });
    }
}
