//! Resource arbitration, LPASS loss and policy validation.
mod common;
use bolero::{
    Bank, Bcl, Controller, Divider, Error, Family, Fault, Input, Invalid, Root, State, Unsupported,
    Version, regs as r,
};
use bolero_model::{Fault as Inject, Model, ModelConfig, Supply, windows};
use common::{config, mic, start, world, world_with};
use hw::{
    Kind, NopHal,
    testing::ZeroMmio,
    time::{ms, us},
};
use lpass_clock::{Clock, Clocks, Manager, Mask};
use sim::{DMA_BASE, Sim};
#[test]
fn revision_and_setup() {
    for version in [Version::V2p0, Version::V2p1] {
        let mut cfg = config();
        if version == Version::V2p0 {
            cfg.bcl = Some(Bcl {
                group: 1,
                sid: 11,
                ppid: 0xab,
            });
        }
        let (s, mut d) = world_with(cfg, version);
        assert_eq!(d.state(), State::Attached);
        assert_eq!(s.records().len(), 0);
        let (mut manager, mut supply) = start(&s, &mut d);
        assert_eq!(d.detected().unwrap().version, version);
        assert_eq!(manager.physical(), cfg.hardware);
        assert_eq!(
            s.run(d.stop(&mut manager.port(&mut supply, 1).unwrap(), &s)),
            Err(Error::Invalid(Invalid::Slot))
        );
        s.with_device(|v, _| {
            assert_eq!(v.value(r::TX0_TX_PATH_SEC7), 0x0a);
            assert_eq!(v.value(r::RX_RX2_RX_PATH_SEC7), 2);
            for i in 0..3 {
                assert_eq!(v.value(r::RX_RX0_RX_PATH_CFG3.at(i, r::PATH)), 2);
                assert_eq!(
                    v.value(r::VA_TOP_CSR_SWR_MIC_CTL0.at(i, 4)),
                    if version == Version::V2p1 { 0xcc } else { 0 }
                );
            }
            let b = cfg.bcl.unwrap();
            assert_eq!(v.value(r::RX_BCL_VBAT_DECODE_CTL1), 2 >> b.group);
            assert_eq!(
                v.value(r::RX_BCL_VBAT_DECODE_CFG1.at(usize::from(b.group), 8)),
                b.sid
            );
            assert_eq!(
                v.value(r::RX_BCL_VBAT_DECODE_CFG1.at(1 - usize::from(b.group), 4)),
                b.ppid
            );
            assert_eq!(v.unpowered, 0);
        });
        s.run(d.stop(&mut manager.port(&mut supply, 0).unwrap(), &s))
            .unwrap();
        assert_eq!(d.state(), State::Stopped);
        assert!(manager.physical().is_empty());
    }
}
#[test]
fn malformed_platform_and_unknown_id() {
    let s = Sim::new(
        Model::new(ModelConfig {
            id: [0xff, 0xff],
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    for cfg in [
        bolero::Config {
            hardware: Mask::VA,
            ..config()
        },
        bolero::Config {
            npl: Mask::TX,
            ..config()
        },
        bolero::Config {
            bcl: Some(Bcl {
                sid: 16,
                group: 0,
                ppid: 1,
            }),
            ..config()
        },
    ] {
        assert!(matches!(
            Controller::new(windows(s.mmio()), cfg),
            Err(Error::Invalid(Invalid::Config))
        ));
    }
    let mut d = Controller::new(windows(s.mmio()), config()).unwrap();
    let mut supply = Supply::new(&s, lpass_clock_model::ModelConfig::default());
    let mut manager = Manager::<1>::new();
    assert_eq!(
        s.run(d.start(&mut manager.port(&mut supply, 0).unwrap(), &s)),
        Err(Error::Unsupported(Unsupported::Version(0xffff)))
    );
    assert!(manager.physical().is_empty());
    assert_eq!(d.state(), State::Failed);
}
#[test]
fn voice_migrates_and_lpi_keeps_vote() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    s.run(
        manager
            .port(&mut supply, 1)
            .unwrap()
            .request(&s, Mask::AUDIO),
    )
    .unwrap();
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let va = mic(Bank::Va, 1, Input::Dmic(0));
    s.run(d.record(&mut slot, &s, va)).unwrap();
    let voice = config().hardware | Mask::VA | Mask::VA_NPL;
    assert_eq!(slot.requested(), voice);
    s.run(d.receive_link(&mut slot, &s, Some(Family::Integer)))
        .unwrap();
    assert_eq!(
        slot.requested(),
        config().hardware | Mask::TX | Mask::TX_NPL
    );
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    assert_eq!(slot.requested(), voice);
    s.run(d.stop_recording(&mut slot, &s, va.path)).unwrap();
    s.run(d.stop(&mut slot, &s)).unwrap();
    assert_eq!(manager.physical(), Mask::AUDIO);
    s.run(
        manager
            .port(&mut supply, 1)
            .unwrap()
            .request(&s, Mask::NONE),
    )
    .unwrap();
    assert!(manager.physical().is_empty());
    assert!(supply.provider.requests.windows(4).any(|r| r
        == [
            (Clock::Tx, true),
            (Clock::TxNpl, true),
            (Clock::VaNpl, false),
            (Clock::Va, false)
        ]));
    assert!(supply.provider.requests.windows(4).any(|r| r
        == [
            (Clock::Va, true),
            (Clock::VaNpl, true),
            (Clock::TxNpl, false),
            (Clock::Tx, false)
        ]));
    s.with_device(|v, _| {
        assert_eq!(v.value(r::VA_TOP_CSR_TOP_CFG0) & 2, 0);
        assert_eq!(v.value(r::VA_CLK_RST_CTRL_FS_CNT_CONTROL), 0);
    });
}
#[test]
fn native_mux_and_resets() {
    let (s, mut d) = world();
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    for _ in 0..2 {
        s.run(d.receive_link(&mut slot, &s, Some(Family::Native)))
            .unwrap();
        assert!(s.with_device(|x, _| x.native()));
        assert_eq!(
            slot.requested(),
            config().hardware | Mask::RX | Mask::RX_NPL
        );
        assert!(
            s.run(d.receive_link(&mut slot, &s, Some(Family::Integer)))
                .is_err()
        );
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
            .unwrap();
        assert!(slot.requested().contains(Mask::VA | Mask::RX));
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Tx)))
            .unwrap();
        assert!(slot.requested().contains(Mask::TX | Mask::RX));
        s.run(d.capture_link(&mut slot, &s, None)).unwrap();
        s.run(d.receive_link(&mut slot, &s, None)).unwrap();
        assert!(!s.with_device(|x, _| x.native()));
    }
    s.with_device(|x, _| {
        assert_eq!(x.resets, [0, 1, 1]);
        assert_eq!(x.glitches, 0);
    });
    s.run(d.stop(&mut slot, &s)).unwrap();
}
#[test]
fn absent_and_rejected_mux() {
    let (s, _) = world();
    let mut w = windows(s.mmio());
    w.rx_mux = None;
    let mut d = Controller::new(w, config()).unwrap();
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    assert_eq!(
        s.run(d.receive_link(&mut slot, &s, Some(Family::Native))),
        Err(Error::Unsupported(Unsupported::Mux))
    );
    assert_eq!(d.state(), State::Running);
    s.run(d.stop(&mut slot, &s)).unwrap();
    let mut d = Controller::new(windows(s.mmio()), config()).unwrap();
    s.run(d.start(&mut slot, &s)).unwrap();
    s.with_device(|v, _| v.inject(Some(Inject::Mux)));
    assert_eq!(
        s.run(d.receive_link(&mut slot, &s, Some(Family::Native))),
        Err(Error::Device(Fault::Source))
    );
    assert_eq!(d.state(), State::Failed);
}
#[test]
fn dedicated_and_tx_host() {
    let mut cfg = config();
    cfg.rx_root = Root::Dedicated;
    cfg.capture_bus = Bank::Tx;
    cfg.frame_sync = false;
    let (s, mut d) = world_with(cfg, Version::V2p0);
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    assert_eq!(
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Va))),
        Err(Error::Invalid(Invalid::Link))
    );
    s.run(d.capture_link(&mut slot, &s, Some(Bank::Tx)))
        .unwrap();
    s.run(d.receive_link(&mut slot, &s, Some(Family::Integer)))
        .unwrap();
    assert!(slot.requested().contains(Mask::TX | Mask::RX));
    s.with_device(|v, _| {
        assert_eq!(v.value(r::TX_CLK_RST_CTRL_FS_CNT_CONTROL), 1);
        assert_eq!(v.value(r::VA_CLK_RST_CTRL_FS_CNT_CONTROL), 0);
        assert_eq!(v.value(r::TX_CLK_RST_CTRL_SWR_CONTROL), 1);
        assert_eq!(v.resets, [1, 1, 0]);
    });
    assert_eq!(
        s.run(d.stop(&mut slot, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    s.run(d.capture_link(&mut slot, &s, None)).unwrap();
    s.run(d.stop(&mut slot, &s)).unwrap();
}
#[test]
fn rejected_and_lost_votes() {
    for error in [Kind::Gone, Kind::Device, Kind::Timeout] {
        let (s, mut d) = world();
        let (mut manager, mut supply) = start(&s, &mut d);
        supply.provider.inject(Some((2, error)));
        let got = s.run(d.receive_link(
            &mut manager.port(&mut supply, 0).unwrap(),
            &s,
            Some(Family::Integer),
        ));
        let expected = if error == Kind::Gone {
            Error::Gone
        } else {
            Error::Device(Fault::Clock(error))
        };
        assert_eq!(got, Err(expected));
        assert_eq!(d.state(), State::Failed);
        let count = s.records().len();
        d.offline(&s);
        assert!(d.detected().is_none());
        assert!(
            s.records()[count..]
                .iter()
                .all(|entry| !matches!(entry.record, probe::Record::Mmio(_)))
        );
        supply.restart();
        manager.reset(&s);
        s.run(d.start(&mut manager.port(&mut supply, 0).unwrap(), &s))
            .unwrap();
        assert_eq!(s.with_device(|v, _| v.glitches), 0);
    }
}
#[test]
fn cancellation_preserves_transition() {
    let (s, mut d) = world();
    let mut supply = Supply::new(
        &s,
        lpass_clock_model::ModelConfig {
            latency: ms(100),
            ..Default::default()
        },
    );
    let mut manager = Manager::<1>::new();
    let mut slot = manager.port(&mut supply, 0).unwrap();
    assert!(s.run_within(us(1), d.start(&mut slot, &s)).is_none());
    assert_eq!(d.state(), State::Starting);
    assert_eq!(
        s.run(d.start(&mut slot, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    d.offline(&s);
    manager.reset(&s);
    supply.restart();
    s.run(d.start(&mut manager.port(&mut supply, 0).unwrap(), &s))
        .unwrap();
}
#[test]
fn divider_and_futures() {
    for n in [2, 3, 4, 6, 8, 16] {
        let hz = 9_600_000 / n;
        assert_eq!(Divider::from_hz(hz).unwrap().hz(), hz);
    }
    assert_eq!(Divider::from_hz(16_000), None);
    let io = ZeroMmio;
    let mut d = Controller::new(windows(&io), config()).unwrap();
    let mut manager = Manager::<1>::new();
    let mut supply = lpass_clock_model::Model::new(lpass_clock_model::ModelConfig::default());
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let a = mic(Bank::Va, 0, Input::Dmic(3));
    {
        let f = d.start(&mut slot, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = d.receive_link(&mut slot, &NopHal, Some(Family::Native));
        hw::testing::assert_send(&f);
        println!("receive {}", size_of_val(&f));
    }
    {
        let f = d.capture_link(&mut slot, &NopHal, Some(Bank::Va));
        hw::testing::assert_send(&f);
        println!("capture {}", size_of_val(&f));
    }
    {
        let f = d.record(&mut slot, &NopHal, a);
        hw::testing::assert_send(&f);
        println!("record {}", size_of_val(&f));
    }
    {
        let f = d.stop_recording(&mut slot, &NopHal, a.path);
        hw::testing::assert_send(&f);
        println!("stop_recording {}", size_of_val(&f));
    }
    {
        let f = d.suspend(&mut slot, &NopHal);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = d.resume(&mut slot, &NopHal);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = d.stop(&mut slot, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn retention_preserves_gates_and_other_clients() {
    for version in [Version::V2p0, Version::V2p1] {
        let (s, mut d) = world_with(config(), version);
        let (mut m, mut p) = start(&s, &mut d);
        let mut slot = m.port(&mut p, 0).unwrap();
        assert_eq!(
            s.run(d.resume(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
            .unwrap();
        assert_eq!(
            s.run(d.suspend(&mut slot, &s)),
            Err(Error::Invalid(Invalid::Busy))
        );
        s.run(d.capture_link(&mut slot, &s, None)).unwrap();
        let capture = mic(Bank::Va, 0, Input::Dmic(0));
        s.run(d.record(&mut slot, &s, capture)).unwrap();
        assert_eq!(
            s.run(d.suspend(&mut slot, &s)),
            Err(Error::Invalid(Invalid::Busy))
        );
        s.run(d.stop_recording(&mut slot, &s, capture.path))
            .unwrap();
        let mut peer = m.port(&mut p, 1).unwrap();
        s.run(peer.request(&s, Mask::AUDIO)).unwrap();
        assert_eq!(
            s.run(d.suspend(&mut peer, &s)),
            Err(Error::Invalid(Invalid::Slot))
        );
        let mut slot = m.port(&mut p, 0).unwrap();
        s.run(d.suspend(&mut slot, &s)).unwrap();
        assert_eq!(d.state(), State::Suspended);
        let before = s.records().len();
        assert_eq!(
            s.run(d.suspend(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(d.stop(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(d.start(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(d.capture_link(&mut slot, &s, Some(Bank::Tx))),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(m.physical(), Mask::AUDIO);
        assert_eq!(
            s.run(d.resume(&mut m.port(&mut p, 1).unwrap(), &s)),
            Err(Error::Invalid(Invalid::Slot))
        );
        assert_eq!(s.records().len(), before);
        let mut slot = m.port(&mut p, 0).unwrap();
        s.run(d.resume(&mut slot, &s)).unwrap();
        s.run(d.capture_link(&mut slot, &s, Some(Bank::Tx)))
            .unwrap();
        s.run(d.capture_link(&mut slot, &s, None)).unwrap();
        s.run(d.stop(&mut slot, &s)).unwrap();
        assert_eq!(m.physical(), Mask::AUDIO);
        s.run(m.port(&mut p, 1).unwrap().request(&s, Mask::NONE))
            .unwrap();
        assert!(m.physical().is_empty());
        s.with_device(|dev, _| {
            assert_eq!(dev.resets, [0, 0, 1]);
            assert_eq!(dev.unpowered, 0);
        });
    }
}
#[test]
fn resume_rejects_lost_register_state() {
    for replacement in [false, true] {
        let (s, mut d) = world();
        let (mut m, mut p) = start(&s, &mut d);
        let mut slot = m.port(&mut p, 0).unwrap();
        s.run(d.suspend(&mut slot, &s)).unwrap();
        s.with_device(|dev, _| {
            if replacement {
                *dev = Model::new(ModelConfig::new(Version::V2p0));
            } else {
                dev.reset();
            }
        });
        assert_eq!(
            s.run(d.resume(&mut slot, &s)),
            Err(Error::Device(Fault::Retention))
        );
        assert_eq!(d.state(), State::Failed);
        assert_eq!(slot.requested(), config().hardware);
        d.offline(&s);
        m.reset(&s);
        p.restart();
        let id = s.run(d.start(&mut m.port(&mut p, 0).unwrap(), &s)).unwrap();
        assert_eq!(
            id.version,
            if replacement {
                Version::V2p0
            } else {
                Version::V2p1
            }
        );
    }
}
#[test]
fn cancelled_suspend_or_resume_requires_restart() {
    for resume in [false, true] {
        let (s, mut d) = world();
        let mut p = Supply::new(
            &s,
            lpass_clock_model::ModelConfig {
                latency: ms(1),
                ..Default::default()
            },
        );
        let mut m = Manager::<1>::new();
        let mut slot = m.port(&mut p, 0).unwrap();
        s.run(d.start(&mut slot, &s)).unwrap();
        if resume {
            s.run(d.suspend(&mut slot, &s)).unwrap();
            assert!(s.run_within(us(1200), d.resume(&mut slot, &s)).is_none());
        } else {
            assert!(s.run_within(us(1200), d.suspend(&mut slot, &s)).is_none());
        }
        assert_eq!(d.state(), State::Changing);
        assert_eq!(
            s.run(d.resume(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(
            s.run(d.suspend(&mut slot, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(m.state(), lpass_clock::State::Changing);
        d.offline(&s);
        m.reset(&s);
        p.restart();
        s.run(d.start(&mut m.port(&mut p, 0).unwrap(), &s)).unwrap();
    }
}
#[test]
fn used_links_keep_their_state() {
    let mut cfg = config();
    cfg.reset_links = false;
    let (s, mut d) = world_with(cfg, Version::V2p1);
    let (mut manager, mut supply) = start(&s, &mut d);
    let mut slot = manager.port(&mut supply, 0).unwrap();
    s.run(d.receive_link(&mut slot, &s, Some(Family::Integer)))
        .unwrap();
    s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
        .unwrap();
    s.with_device(|x, _| {
        assert_eq!(x.resets, [0, 0, 0]);
        assert_eq!(x.value(r::RX_CLK_RST_CTRL_SWR_CONTROL), 1);
        assert_eq!(x.value(r::VA_CLK_RST_CTRL_SWR_CONTROL), 1);
    });
    s.run(d.capture_link(&mut slot, &s, None)).unwrap();
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    s.run(d.stop(&mut slot, &s)).unwrap();
}
