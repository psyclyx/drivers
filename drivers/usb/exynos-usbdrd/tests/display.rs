//! Lane allocation, transmitters and link retraining.
mod common;
use common::{DP, bring_up, check_stop, config, world, world_with};
use dp::{Drive, Lanes, Link, Rate, alt::Pin};
use exynos_usbdrd::{
    Display, Error, Invalid, Mux, Reference, State, Unsupported, Wait,
    regs::{blk as b, combo as c, tca as t},
};
use exynos_usbdrd_model::{BLK, COMBO, Fault as F, ModelConfig, TCA, resources};
use hw::time::ms;
use usb_pd::typec::Orientation;
const LEVELS: [Drive; 4] = [
    Drive::request(8),
    Drive::request(5),
    Drive::request(3),
    Drive::request(6),
];

#[test]
fn train_mixed_usb_dp_and_fallback() {
    let (s, mut p) = world();
    bring_up(&s, &mut p);
    let initial = s.with_device(|m, _| [m.cr(0x22), m.cr(0x1002), m.cr(0x10eb), m.cr(0x5c)]);
    s.run(p.configure_dp(&s, DP)).unwrap();
    assert_eq!(s.run(p.drive(&s, LEVELS)), Err(Invalid::State.into()));
    s.run(p.activate_dp(&s)).unwrap();
    assert_eq!(p.display(), Some(DP));
    assert_eq!(p.mux(), Mux::UsbDp);
    assert_eq!(
        s.run(p.disable_pipe(&s, &mut resources(&s))),
        Err(Invalid::State.into())
    );
    assert_eq!(s.run(p.retune_usb(&s)), Err(Invalid::State.into()));
    s.run(p.drive(&s, LEVELS)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(BLK, b::LINK_CLKRST) & 2, 2);
        assert_eq!(m.get(TCA, t::GEN_STATUS) & 3, 3);
        assert_eq!(m.get(COMBO, c::DP_AUX_CONFIG0) & 512, 512);
        assert_eq!(m.get(COMBO, c::DP_CONFIG1), 0x7f14_430e);
        assert_eq!(m.get(COMBO, c::DP_CONFIG17) & 15, 0);
        assert_eq!(m.get(COMBO, c::DP_CONFIG2), 0x1_c001);
        assert_eq!(m.get(COMBO, c::DP_CONFIG3), 0xa000);
        assert_eq!(m.get(COMBO, c::DP_CONFIG4), 0x3_0f83);
        assert_eq!(m.get(COMBO, c::DP_CONFIG5), 0xb400);
        assert_eq!(m.get(COMBO, c::DP_CONFIG6), 0x1_2e66);
        assert_eq!(m.get(COMBO, c::DP_CONFIG7), 0x130);
        assert_eq!(m.get(COMBO, c::DP_CONFIG8), 0x251d);
        assert_eq!(m.get(COMBO, c::DP_CONFIG9), 8 | (6 << 8));
        assert_eq!(m.get(COMBO, c::DP_CONFIG10), 0);
        assert_eq!(m.get(COMBO, c::DP_CONFIG11) & 0xff0, 0xf00);
        assert_eq!(m.get(COMBO, c::DP_CONFIG12), 0x30f);
        assert_eq!(m.get(COMBO, c::DP_CONFIG13), 12);
        assert_eq!(m.cr(0x5c), 0x404);
        assert_eq!(m.cr(0x1005), 0x70);
        assert_eq!(m.cr(0x1105), 0x70);
    });
    let lower = Display {
        link: Link::new(Rate::Rbr, Lanes::One),
        ..DP
    };
    s.run(p.configure_dp(&s, lower)).unwrap();
    s.run(p.activate_dp(&s)).unwrap();
    s.run(p.drive(&s, LEVELS)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(COMBO, c::DP_CONFIG1), 0x7f1c_410e);
        assert_eq!(m.get(COMBO, c::DP_CONFIG17) & 15, 15);
        assert_eq!(m.get(COMBO, c::DP_CONFIG5), 0);
        assert_eq!(m.get(COMBO, c::DP_CONFIG8), 31 | (21 << 8));
        assert_eq!(m.cr(0x1005), 0x40);
    });
    s.run(p.leave_dp(&s)).unwrap();
    assert_eq!(p.mux(), Mux::Usb);
    assert_eq!(p.display(), None);
    s.with_device(|m, _| {
        assert_eq!(
            [m.cr(0x22), m.cr(0x1002), m.cr(0x10eb), m.cr(0x5c)],
            initial
        );
        assert_eq!(m.get(COMBO, c::DP_AUX_CONFIG0), 0);
        assert_eq!(m.get(COMBO, c::DP_CONFIG13), 15);
        assert_eq!(m.cr(0x1005), 0);
    });
    check_stop(&s, &mut p);
}

#[test]
fn all_pins_and_orientations_preserve_analogue_settings() {
    for port in [Orientation::Cc1, Orientation::Cc2] {
        let (s, mut p) = world();
        s.run(p.start(&s, port, true, &mut resources(&s))).unwrap();
        let save = || {
            s.with_device(|m, _| {
                [0x1002, 0x1003, 0x1302, 0x1303, 0x10eb, 0x22].map(|addr| m.cr(addr))
            })
        };
        let before = save();
        for pin in [Pin::C, Pin::D, Pin::E, Pin::F] {
            let four = pin.lanes() == Lanes::Four;
            let cfg = Display {
                pin,
                link: Link::new(Rate::Hbr3, pin.lanes()),
                boost: false,
            };
            s.run(p.configure_dp(&s, cfg)).unwrap();
            s.run(p.activate_dp(&s)).unwrap();
            s.run(p.drive(&s, LEVELS)).unwrap();
            assert_eq!(p.mux(), if four { Mux::Dp } else { Mux::UsbDp });
            s.with_device(|m, _| {
                assert_eq!(m.get(BLK, b::LINK_CLKRST) & 2, if four { 0 } else { 2 });
                assert_eq!(
                    m.get(TCA, t::GEN_STATUS) & 4,
                    if port == Orientation::Cc2 { 4 } else { 0 }
                );
                if four {
                    assert_eq!(m.get(COMBO, c::DP_CONFIG8), 0x333e_251d);
                    assert_eq!(m.get(COMBO, c::DP_CONFIG12), 0xfff);
                    assert_eq!(m.cr(0x1305), 0x70);
                }
            });
            s.run(p.leave_dp(&s)).unwrap();
            assert_eq!(save(), before);
            s.with_device(|m, _| assert_eq!(m.get(BLK, b::LINK_CLKRST) & 2, 2));
        }
        check_stop(&s, &mut p);
    }
}

#[test]
fn reject_incompatible_modes_before_touching_mux() {
    let (s, mut p) = world();
    assert_eq!(s.run(p.configure_dp(&s, DP)), Err(Invalid::State.into()));
    bring_up(&s, &mut p);
    let bad = Display {
        link: Link::new(Rate::Hbr, Lanes::Four),
        ..DP
    };
    assert_eq!(s.run(p.configure_dp(&s, bad)), Err(Invalid::Lanes.into()));
    s.run(p.configure_dp(&s, DP)).unwrap();
    s.run(p.activate_dp(&s)).unwrap();
    let other = Display { pin: Pin::E, ..DP };
    assert_eq!(s.run(p.configure_dp(&s, other)), Err(Invalid::State.into()));
    check_stop(&s, &mut p);
    let mut cfg = config();
    cfg.reference = Reference::Mhz26;
    let (s, mut p) = world_with(&cfg, ModelConfig::default());
    bring_up(&s, &mut p);
    assert_eq!(
        s.run(p.configure_dp(&s, DP)),
        Err(Unsupported::Reference.into())
    );
    check_stop(&s, &mut p);
}

#[test]
fn bounded_display_handshakes() {
    for (fault, what) in [
        (F::TxRequest, Wait::TxRequest),
        (F::TxAck, Wait::TxAck),
        (F::Crossbar, Wait::Display),
        (F::NoAck(0x5c), Wait::CrAck),
    ] {
        let (s, mut p) = world();
        bring_up(&s, &mut p);
        s.with_device(|m, _| m.inject(fault));
        let r = s
            .run_within(ms(5), p.configure_dp(&s, DP))
            .expect("bounded");
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..})if waiting_for==what),
            "{fault:?} {r:?}"
        );
        assert_eq!(p.state(), State::Failed);
        check_stop(&s, &mut p);
    }
}
