//! Shared gate, resets, per-lane timing and fault recovery.
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{Channel, Config, Profile, Settle};
use exynos_csiphy_model::{BIAS, ModelConfig, PhyModel, SYSREG};
use hw::Window;
use sim::DMA_BASE;
fn link(phy: Phy) -> Link {
    Link::new(Lanes::new(phy, &[0, 1]).unwrap(), 1_200_000_000).unwrap()
}
fn world() -> Sim<PhyModel> {
    Sim::new(
        PhyModel::new(ModelConfig {
            reset_n: 0x2010,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

use exynos_csiphy::{Bank, Controller, Error, Fault, Invalid, Parameter, State, Trim, regs as r};
use exynos_csiphy_model::{Fault as Injection, STRIDE};
use hw::{Instant, Mmio, time::us};
use probe::query;
use sim::{Sim, SimMmio};

fn channels<const N: usize>(
    s: &Sim<PhyModel>,
    profiles: [Profile; N],
) -> [Channel<Window<Window<SimMmio<PhyModel>>>>; N] {
    core::array::from_fn(|i| {
        Channel::contiguous(
            profiles[i],
            Window::new(s.mmio(), i * STRIDE),
            Some(2 + i as u8),
        )
    })
}
fn shared(s: &Sim<PhyModel>) -> [Window<SimMmio<PhyModel>>; 2] {
    [Window::new(s.mmio(), BIAS), Window::new(s.mmio(), SYSREG)]
}

#[test]
fn dual_v54_shares_common_words_and_preserves_sysreg() {
    let s = world();
    let [bias, system] = shared(&s);
    let mut votes = Vec::new();
    let mut c = Controller::new(
        channels(&s, [Profile::Gs54, Profile::Dc54R2]),
        bias,
        system,
        |on| {
            votes.push(on);
            Ok(())
        },
        Config::default(),
    )
    .unwrap();
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    c.power_on(&s, 0).unwrap();
    assert_eq!(c.power_on(&s, 0), Err(Invalid::State.into()));
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    s.run(c.start(&s, 0, link(Phy::Dphy), Settle::Lpe5))
        .unwrap();
    s.run(c.start(&s, 1, link(Phy::Cphy), Settle::Lpp5))
        .unwrap();
    assert_eq!(c.active(), 3);
    assert_eq!(c.state(1), Ok(State::Running));
    assert_eq!(c.plan(0).unwrap().unwrap().timing.cycles, 59);
    assert_eq!(s.now(), Instant::ZERO + us(800));
    s.with_device(|m, cx| {
        assert_eq!(m.word(SYSREG, r::RESET_N), 0x201c);
        assert!(m.ready(cx.now(), 0, Profile::Gs54, link(Phy::Dphy), Some(2)));
        assert!(m.ready(cx.now(), 1, Profile::Dc54R2, link(Phy::Cphy), Some(3)));
        assert_eq!(m.word(0x100, r::TIME0), 0x13b);
        assert_eq!(m.word(0x200, r::DESKEW0), 1);
        assert_eq!(m.word(STRIDE + 0x100, r::TIME0), 4);
        assert_eq!(m.word(STRIDE + 0x100, r::CRC2), 0x33);
        assert_eq!(m.word(STRIDE + 0x200, r::ANA.at(1, 4)), 0xb640);
        assert_eq!(m.word(BIAS, r::BIAS_MODE), 0x40);
        assert_eq!(m.enabled(STRIDE), None);
    });
    let t = s.records();
    assert_eq!(query::count_writes(&t, BIAS + 8), 1);
    assert_eq!(query::count_writes(&t, BIAS + 0x10), 1);
    assert_eq!(query::count_writes(&t, STRIDE), 0);
    let at = |off, v| t[query::find_write(&t, off, |word| word == v).unwrap()].at;
    assert_eq!(at(BIAS, 0x10) - at(0, 0), us(200));
    assert_eq!(at(SYSREG, 0x2014) - at(0x200, 1), us(200));
    c.stop(&s, 0).unwrap();
    assert_eq!(c.active(), 2);
    s.with_device(|m, cx| {
        assert_eq!(m.word(SYSREG, r::RESET_N), 0x2018);
        assert!(m.ready(cx.now(), 1, Profile::Dc54R2, link(Phy::Cphy), Some(3)));
    });
    c.stop(&s, 1).unwrap();
    c.stop(&s, 1).unwrap();
    assert_eq!(c.active(), 0);
    assert_eq!(c.plan(0), Ok(None));
    assert_eq!(votes, [true, false]);
}

#[test]
fn v8_rejects_different_modes_until_last_release() {
    let s = world();
    let [bias, system] = shared(&s);
    let mut c = Controller::new(
        channels(&s, [Profile::Dc80; 2]),
        bias,
        system,
        |_| Ok(()),
        Config::default(),
    )
    .unwrap();
    let l = Link::new(Lanes::new(Phy::Dphy, &[0, 1, 2, 3]).unwrap(), 2_600_000_000).unwrap();
    s.run(c.start(&s, 0, l, Settle::Lpe4)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(0x300, r::ANA.at(4, 4)), 0x4000);
        assert_eq!(m.word(0x400, r::ANA.at(4, 4)), 0x2000);
        assert_eq!(m.word(0x400, r::ANA.at(2, 4)), 0x202);
        assert_eq!(m.word(BIAS, r::BIAS_EXT.at(1, 4)), 0);
        assert_eq!(m.word(BIAS, r::BIAS_MODE), 0x200);
    });
    s.clear_trace();
    assert_eq!(
        s.run(c.start(&s, 1, link(Phy::Cphy), Settle::Lpe4)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    s.run(c.start(&s, 1, l, Settle::Lpe4)).unwrap();
    assert_eq!(query::count_writes(&s.records(), BIAS), 0);
    c.stop(&s, 1).unwrap();
    c.stop(&s, 0).unwrap();
    s.run(c.start(&s, 1, link(Phy::Cphy), Settle::Lpe4))
        .unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.word(STRIDE + 0x200, r::CRC0), 0x1000);
        assert_eq!(m.word(STRIDE + 0x200, r::CRC2), 0x23);
        assert_eq!(m.word(STRIDE + 0x200, r::CDR), 0x80);
        assert_eq!(m.word(BIAS, r::BIAS_EXT.at(1, 4)), 0x10);
        assert_eq!(m.word(BIAS, r::BIAS_MODE), 0x240);
        assert!(!m.ready(cx.now(), 1, Profile::Dc80, l, Some(3)));
    });
    c.stop(&s, 1).unwrap();
}

#[test]
fn sparse_51_preserves_other_bits_and_skips_delays() {
    let s = world();
    let [bias, system] = shared(&s);
    s.mmio().write32(0x8b0, 0xaaaa_1234);
    s.mmio().write32(0x8ac, 0x7);
    let mut c = Controller::new(
        channels(&s, [Profile::D51]),
        bias,
        system,
        |_| Ok(()),
        Config::default(),
    )
    .unwrap();
    let l = Link::new(link(Phy::Dphy).lanes(), 5_000_000_000).unwrap();
    s.run(c.start(&s, 0, l, Settle::Cycles(17))).unwrap();
    s.with_device(|m, cx| {
        assert!(m.ready(cx.now(), 0, Profile::D51, l, Some(2)));
        assert_eq!(m.word(0x800, r::LEGACY_SETTLE), 0xaaaa_1211);
        assert_eq!(m.word(0x800, r::LEGACY_MODE), 3);
        assert_eq!(m.word(0x400, r::LEGACY_DELAY), 0x20);
        assert_eq!(m.word(0x400, r::LEGACY_DESKEW), 1);
    });
    assert_eq!(s.now(), Instant::ZERO);
    c.stop(&s, 0).unwrap();
}

#[test]
fn v52_stepping_selects_clock_bank_and_line_thresholds() {
    for stepping in 0..=3 {
        let s = world();
        let [bias, system] = shared(&s);
        let p = Profile::D52 {
            stepping,
            combo: true,
        };
        let mut c = Controller::new(
            channels(&s, [p]),
            bias,
            system,
            |_| Ok(()),
            Config::default(),
        )
        .unwrap();
        for (r, rx) in [(80, 0x9000), (4500, 0x9260), (4501, 0x8260)] {
            let l = Link::new(link(Phy::Dphy).lanes(), r * 1_000_000).unwrap();
            s.run(c.start(&s, 0, l, Settle::Cycles(9))).unwrap();
            let (clk, data) = if stepping & 1 == 0 {
                (0, 0x100)
            } else {
                (0x500, 0)
            };
            s.with_device(|m, cx| {
                assert!(m.ready(cx.now(), 0, p, l, Some(2)));
                assert_eq!(
                    m.word(clk, r::ANA.at(2, 4)),
                    if r == 80 && stepping >= 2 { 0x305 } else { 5 }
                );
                assert_eq!(
                    m.word(data, r::ANA.at(1, 4)),
                    if stepping >= 2 { rx } else { 0x9000 }
                );
                assert_eq!(
                    m.word(data, r::ANA.at(2, 4)),
                    if data == 0 { 0x8085 } else { 5 }
                );
                assert_eq!(
                    m.word(data, r::ANA.at(7, 4)),
                    if data == 0 { 0 } else { 0x40 }
                );
                assert_eq!(m.word(data, r::DESKEW0), u32::from(r > 80));
            });
            c.stop(&s, 0).unwrap();
        }
    }
}

#[test]
fn split_54_uses_only_mapped_slices_and_applies_checked_trim() {
    let s = world();
    let [bias, system] = shared(&s);
    let mut c = Controller::new(
        channels(&s, [Profile::Gs54Split]),
        bias,
        system,
        |_| Ok(()),
        Config {
            external_bias: true,
            ..Config::default()
        },
    )
    .unwrap();
    let trim = Trim {
        bank: Bank::Data(1),
        parameter: Parameter::Analog(2),
        mask: 0x70,
        value: 0x30,
    };
    for bad in [
        Trim {
            bank: Bank::Data(2),
            ..trim
        },
        Trim {
            parameter: Parameter::Recovery,
            ..trim
        },
        Trim { value: 8, ..trim },
        Trim {
            bank: Bank::Clock,
            parameter: Parameter::Analog(7),
            ..trim
        },
    ] {
        assert_eq!(
            s.run(c.start_with(&s, 0, link(Phy::Dphy), Settle::Lpp5, &[trim, bad])),
            Err(Invalid::Trim.into())
        );
    }
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    s.run(c.start_with(&s, 0, link(Phy::Dphy), Settle::Lpp5, &[trim]))
        .unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(0, r::ANA.at(2, 4)), 0x8082);
        assert_eq!(m.word(0x100, r::ANA.at(2, 4)), 0x80b2);
        assert_eq!(m.word(0x200, r::ANA.at(2, 4)), 2);
    });
    let t = s.records();
    assert_eq!(query::count_writes(&t, BIAS), 0);
    assert_eq!(query::count_writes(&t, 0x300), 0);
    c.stop(&s, 0).unwrap();
}

#[test]
fn stuck_control_readbacks_hold_isolation_vote_for_recovery() {
    for (off, mask, why) in [
        (BIAS + 8, 0xffff, Fault::Bias(0)),
        (0x100, 1, Fault::Slice(0)),
        (SYSREG, 4, Fault::Reset(0x2010)),
    ] {
        let s = world();
        let [bias, system] = shared(&s);
        let mut c = Controller::new(
            channels(&s, [Profile::Gs54]),
            bias,
            system,
            |_| Ok(()),
            Config::default(),
        )
        .unwrap();
        s.with_device(|m, _| m.inject(Injection::Stuck(off, mask)));
        assert_eq!(
            s.run(c.start(&s, 0, link(Phy::Dphy), Settle::Lpe5)),
            Err(Error::Device(why))
        );
        assert_eq!(c.active(), 1);
        assert_eq!(c.state(0), Ok(State::Failed));
        s.with_device(|m, _| m.inject(Injection::Recover));
        c.stop(&s, 0).unwrap();
        s.run(c.start(&s, 0, link(Phy::Dphy), Settle::Lpe5))
            .unwrap();
        c.stop(&s, 0).unwrap();
    }
}

#[test]
fn interrupted_calibration_can_be_quiesced_after_either_delay() {
    for elapsed in [80, 310] {
        let s = world();
        let [bias, system] = shared(&s);
        let mut c = Controller::new(
            channels(&s, [Profile::Dc54; 2]),
            bias,
            system,
            |_| Ok(()),
            Config::default(),
        )
        .unwrap();
        assert_eq!(
            s.run_within(
                us(elapsed),
                c.start(&s, 0, link(Phy::Cphy), Settle::Cycles(9))
            ),
            None
        );
        assert_eq!(c.state(0), Ok(State::Configuring));
        assert_eq!(c.active(), 1);
        assert_eq!(
            s.run(c.start(&s, 1, link(Phy::Cphy), Settle::Cycles(9))),
            Err(Invalid::Busy.into())
        );
        c.stop(&s, 0).unwrap();
        s.with_device(|m, _| assert_eq!(m.enabled(0x200), None));
        s.run(c.start(&s, 1, link(Phy::Cphy), Settle::Cycles(9)))
            .unwrap();
        c.stop(&s, 1).unwrap();
    }
}

#[test]
fn removal_releases_vote_without_a_second_register_access() {
    let s = world();
    let [bias, system] = shared(&s);
    let mut c = Controller::new(
        channels(&s, [Profile::Gs54]),
        bias,
        system,
        |_| Ok(()),
        Config::default(),
    )
    .unwrap();
    s.run(c.start(&s, 0, link(Phy::Dphy), Settle::Lpe5))
        .unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.stop(&s, 0), Err(Error::Gone));
    s.clear_trace();
    c.stop(&s, 0).unwrap();
    assert_eq!(c.power_on(&s, 0), Err(Error::Gone));
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    assert_eq!(c.active(), 0);
}

#[test]
fn invalid_channels_and_port_ids_do_not_touch_hardware() {
    let s = world();
    let ch = |bit| Channel::contiguous(Profile::Gs54, s.mmio(), Some(bit));
    let attach = |a, b| {
        Controller::new(
            [ch(a), ch(b)],
            s.mmio(),
            s.mmio(),
            |_| Ok(()),
            Config::default(),
        )
    };
    assert!(matches!(
        attach(1, 1),
        Err(Error::Invalid(Invalid::Reset(1)))
    ));
    assert!(matches!(
        attach(1, 32),
        Err(Error::Invalid(Invalid::Reset(32)))
    ));
    assert!(matches!(
        attach(1, 3).unwrap().power_on(&s, 2),
        Err(Error::Invalid(Invalid::Port(2)))
    ));
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
}

#[test]
fn pmu_monitor_handles_external_lanes_and_gate_failures() {
    use exynos_pmu::{Config as PmuConfig, Controller as Pmu, Gate};
    use exynos_pmu_model::{Firmware, PmuModel};
    let p = Sim::new(PmuModel::default(), DMA_BASE);
    let mut pmu = Pmu::new(
        p.mmio(),
        Firmware(&p),
        PmuConfig {
            cpus: [0; 8],
            enables: [0; 2],
        },
    );
    let gate = |on| {
        if on {
            pmu.acquire(Gate::Camera)
        } else {
            pmu.release(Gate::Camera)
        }
        .map_err(|_| -5)
    };
    let s = world();
    let [bias, system] = shared(&s);
    let mut c = Controller::new(
        channels(&s, [Profile::External; 2]),
        bias,
        system,
        gate,
        Config::default(),
    )
    .unwrap();
    p.with_device(|m, _| m.inject(-9));
    assert_eq!(c.power_on(&s, 0), Err(Error::Device(Fault::Power(-5))));
    assert_eq!(c.active(), 0);
    c.power_on(&s, 0).unwrap();
    c.power_on(&s, 1).unwrap();
    c.stop(&s, 0).unwrap();
    p.with_device(|m, _| assert_eq!(m.calls, [Gate::Camera.request(true); 2]));
    p.with_device(|m, _| m.inject(-9));
    assert_eq!(c.stop(&s, 1), Err(Error::Device(Fault::Power(-5))));
    assert_eq!(c.active(), 2);
    assert_eq!(c.state(1), Ok(State::Powered));
    c.stop(&s, 1).unwrap();
    p.with_device(|m, _| assert_eq!(&m.calls[2..], &[Gate::Camera.request(false); 2]));
    assert_eq!(query::count(&s.records(), |r| r.io().is_some()), 0);
    assert!(!pmu.enabled(Gate::Camera).unwrap());
}
