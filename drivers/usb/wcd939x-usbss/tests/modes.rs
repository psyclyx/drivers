//! Mode requests, surge recovery and arbitrary sequences.
mod common;
use common::{ADDRESS, World};
use hw::time::ms;
use i2c_model::PauseAfter;
use proptest::prelude::*;
use wcd939x_usbss::{
    Cable, Config, Invalid, Mode, Orientation, Recovered, State, Timeouts, regs::Reg,
};
use wcd939x_usbss_model::{Fault as F, ModelConfig};

#[test]
fn modes_set_the_pulldowns() {
    let mut w = World::up();
    w.request(Mode::Lpd);
    let detecting = [
        (Reg::PmpOut1, 0x28),
        (Reg::BiasTop, 0x20),
        (Reg::DpBias, 0xce),
        (Reg::DnBias, 0xce),
        (Reg::Mg1Bias, 0xce),
        (Reg::Mg2Bias, 0xce),
        (Reg::SwitchEnable, 0x98),
        (Reg::SsCntl, 0x0d),
    ];
    w.expect(&detecting);
    w.request(Mode::Usb);
    w.expect(&[
        (Reg::PmpOut1, 0x08),
        (Reg::BiasTop, 0),
        (Reg::DpBias, 0xcf),
        (Reg::Mg1Bias, 0xcf),
    ]);
    w.request(Mode::LpdContinuous);
    w.expect(&[
        (Reg::PmpOut1, 0x28),
        (Reg::BiasTop, 0),
        (Reg::DpBias, 0xcf),
        (Reg::Mg1Bias, 0xce),
    ]);
    w.request(Mode::Standby);
    assert!(w.c.in_standby());
    w.expect(&[
        (Reg::PmpOut1, 0x08),
        (Reg::SwitchEnable, 0x80),
        (Reg::SsCntl, 0x1d),
    ]);
    let (before, transfers) = (w.h.now(), w.b.transfers);
    w.request(Mode::Standby);
    assert_eq!(w.b.transfers, transfers);
    w.request(Mode::LpdUsb);
    assert_eq!(w.h.now(), before + ms(10));
    w.expect(&detecting);
}

#[test]
fn a_cable_wakes_the_switch_and_restores_the_pulldowns() {
    let mut w = World::up();
    w.request(Mode::Lpd);
    w.request(Mode::Standby);
    w.attach(Cable::Usb);
    assert!(!w.c.in_standby());
    w.expect(&[(Reg::DpBias, 0xcf), (Reg::BiasTop, 0), (Reg::SsCntl, 0x0d)]);
}

#[test]
fn a_surge_is_found_and_undone() {
    for cable in [Cable::Headset, Cable::Aux(Orientation::Cc2), Cable::Charger] {
        let mut w = World::up();
        assert_eq!(go!(w.check()), Err(Invalid::State.into()));
        w.attach(cable);
        assert_eq!(go!(w.check()), Ok(false));
        let before = w.chip().all();
        w.chip().surge();
        assert_eq!(go!(w.check()), Ok(true));
        assert_eq!(
            go!(w.recover()),
            Ok(Recovered {
                codec: cable == Cable::Headset
            })
        );
        assert_eq!(w.chip().all(), before);
        assert_eq!(w.chip().hot(), 0);
        assert_eq!(go!(w.check()), Ok(false));
        w.chip().inject(Some(F::Stuck));
        assert_eq!(go!(w.check()), Ok(true));
    }
    let mut w = World::up();
    w.attach(Cable::Usb);
    w.request(Mode::Standby);
    assert_eq!(go!(w.check()), Err(Invalid::State.into()));
}

#[test]
fn a_dropped_operation_is_repaired_by_start() {
    let mut reference = World::up();
    let wanted = reference.chip().all();
    for cut in 1.. {
        let World { h, b, mut c } = World::up();
        let mut b = PauseAfter::new(b, cut);
        let done = h
            .run_within(ms(100), async {
                c.attach(&mut b, &h, Cable::Headset).await?;
                c.swap_ground(&mut b, &h, true).await?;
                c.detach(&mut b, &h, Cable::Headset).await
            })
            .is_some();
        let mut w = World {
            h,
            b: b.into_inner(),
            c,
        };
        if done {
            assert!(cut > 40, "{cut} transfers");
            break;
        }
        assert_eq!(w.c.state(), State::Configuring, "cut={cut}");
        w.start();
        for (&(reg, want), (_, got)) in wanted.iter().zip(w.chip().all()) {
            let headset_only = matches!(
                reg,
                Reg::DelayL
                    | Reg::DelayR
                    | Reg::DelayMic
                    | Reg::RatioL
                    | Reg::RatioR
                    | Reg::AudCoefLK5
                    | Reg::AudCoefRK5
                    | Reg::GndCoefLK2
                    | Reg::GndCoefLK4
                    | Reg::GndCoefRK2
                    | Reg::GndCoefRK4
            );
            assert!(headset_only || want == got, "cut={cut} {reg:?} {got:#x}");
        }
        assert_eq!(w.chip().hot(), 0, "cut={cut}");
    }
}

fn cable() -> impl Strategy<Value = Cable> {
    prop_oneof![
        Just(Cable::Usb),
        Just(Cable::Charger),
        Just(Cable::Aux(Orientation::Cc1)),
        Just(Cable::Aux(Orientation::Cc2)),
        Just(Cable::Headset),
        Just(Cable::Jack),
    ]
}
proptest! {
    /// Whatever the order, no closed switch moves, and a surge anywhere
    /// is undone completely.
    #[test]
    fn any_sequence_survives_a_surge(ops in proptest::collection::vec((cable(), 0u8..4, any::<u8>()), 1..12)) {
        let cfg = Config { timeouts: Timeouts { polls: 2, ..Timeouts::LINUX }, ..Config::new(ADDRESS) };
        let mut w = World::new(cfg, ModelConfig::default());
        w.start();
        for (cable, kind, arg) in ops {
            let result = match kind {
                0 | 1 => go!(w.attach(cable)),
                2 => go!(w.detach(cable)),
                _ => match Mode::from_cell(arg) {
                    Some(mode) => go!(w.request(mode)),
                    None => go!(w.swap_ground(arg & 1 == 0)),
                },
            };
            prop_assert!(matches!(result, Ok(()) | Err(wcd939x_usbss::Error::Invalid(_))));
            prop_assert_eq!(w.c.state(), State::Running);
        }
        let before = w.chip().all();
        w.chip().surge();
        let _ = go!(w.recover()).unwrap();
        prop_assert_eq!(w.chip().hot(), 0);
        for ((reg, a), (_, b)) in before.into_iter().zip(w.chip().all()) {
            prop_assert_eq!(a, b, "{:?}", reg);
        }
    }
}
