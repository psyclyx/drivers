//! Core programming, rollback and speed policy.
mod common;
use common::*;
use dp::alt::Pin;
use dwc3_exynos::{
    Config, Controller, Error, Fault, Flags, Invalid, Resource as R, Route, State, Unsupported,
    Version, regs as r,
};
use dwc3_exynos_model::{Fault as Inject, ModelConfig, resources};
use hw::{Mmio, testing::ZeroMmio, time::us};
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;

#[test]
fn usb31_link_workarounds_and_host_handoff() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    assert_eq!(c.version(), Some(Version::Dwc31(0x3139_302a)));
    assert_eq!(reg(&s, r::GSBUSCFG0.offset), 0x2222_000e);
    assert_eq!(
        reg(&s, r::GUCTL.offset),
        0x34 << 22 | 1 << 21 | 1 << 17 | 1 << 14 | 0x237
    );
    assert_eq!(reg(&s, r::GUCTL1.offset), 1 << 21);
    assert_eq!(reg(&s, r::GUSB2PHYCFG.offset), 0x2540);
    assert_eq!(
        reg(&s, r::GUSB3PIPECTL.offset),
        1 << 27 | 1 << 25 | 0x0102_0003
    );
    assert_eq!(reg(&s, r::GFLADJ.offset), 0x8c80_009b);
    assert_eq!(reg(&s, r::GCTL.offset) & 0x3c00, 0x1400);
    assert_eq!(reg(&s, r::LSKIPFREQ.offset), 0x0d90_0000);
    assert_eq!(reg(&s, r::PDWC3_LLUCTL.offset), 0x008b_8480);
    assert_eq!(reg(&s, r::BU31RHBDBG.offset), 8);
    s.with_device(|m, _| {
        let handoff = m
            .requests()
            .iter()
            .find(|q| q.resource == R::Transport)
            .unwrap()
            .host
            .unwrap();
        assert_eq!(handoff.dma_bits, 36);
        assert!(handoff.broken_port_ped && handoff.usb3_lpm && handoff.disable_usb2_lpm);
    });
    let mut op = resources(&s);
    s.run(c.switch(&s, &mut op, Some(DEVICE))).unwrap();
    assert_eq!(reg(&s, r::PDWC3_LLUCTL.offset) & (1 << 10), 0);
    assert_eq!(reg(&s, r::GSBUSCFG0.offset), 0x2222_000f);
    s.run(c.connected(&mut op, Some(Speed::High))).unwrap();
    s.with_device(|m, _| assert!(m.held().contains(&R::Reduced)));
    s.run(c.connected(&mut op, None)).unwrap();
    s.mmio().write(r::DCTL, r::Device(0x5400));
    let now = s.now();
    s.run(c.stop(&s, &mut op)).unwrap();
    assert!(s.now() >= now + us(70));
    assert_eq!(reg(&s, r::DCTL.offset) & 0x5400, 0x4000);
    clean(&s);
}

#[test]
fn revision_families() {
    for (id, n) in [
        (0x5533_190a, 0),
        (0x5533_210a, 0),
        (0x5533_220a, 0),
        (0x5533_250a, 0),
        (0x5533_330a, 0),
        (0x3331_0000, 0x3137_302a),
        (0x3331_0000, 0x3138_302a),
    ] {
        let mut cfg = config();
        cfg.flags |= Flags::ADJUST_SOF | Flags::DISABLE_SLPM;
        let mut model = ModelConfig::default();
        model.core.snpsid = id;
        model.core.ver_number = n;
        let (s, mut c) = world_with(cfg, model);
        bring_up(&s, &mut c);
        let legacy = n == 0 && id < 0x5533_220a;
        assert_eq!(
            reg(&s, r::GRXTHRCFG.offset),
            if legacy { 0x2318_0000 } else { 0 }
        );
        assert_eq!(
            reg(&s, r::GUSB2PHYCFG.offset),
            if legacy { 0x2448 } else { 0x2440 }
        );
        assert_eq!(reg(&s, r::GCTL.offset) & 0x400, 0);
        let pipe = reg(&s, r::GUSB3PIPECTL.offset);
        assert_eq!(pipe >> 19 & 7, u32::from(legacy));
        assert_eq!(
            pipe >> 28 & 1,
            u32::from(id >= 0x5533_250a || n == 0x3137_302a)
        );
        if n == 0x3137_302a {
            assert_eq!(reg(&s, r::GUCTL.offset) >> 22, 15);
            assert_eq!(reg(&s, r::GSBUSCFG1.offset), 8 << 8);
            assert_eq!(reg(&s, r::PDWC3_LLUCTL.offset), 0xb_8400);
        }
        s.run(c.stop(&s, &mut resources(&s))).unwrap();
        clean(&s);
    }
}

#[test]
fn display_reservations_do_not_reset_an_unchanged_consumer() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    let dp = Route {
        usb: None,
        display: Some(Pin::D),
        ..HOST
    };
    s.run(c.switch(&s, &mut op, Some(dp))).unwrap();
    assert!(c.pipe_enabled() && c.version().is_none());
    assert_eq!(
        s.run(c.suspend(&s, &mut op, WAKE)),
        Err(Invalid::State.into())
    );
    let mixed = Route {
        usb: HOST.usb,
        ..dp
    };
    s.run(c.switch(&s, &mut op, Some(mixed))).unwrap();
    let count = s.with_device(|m, _| m.requests().len());
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    s.run(c.switch(&s, &mut op, Some(mixed))).unwrap();
    s.with_device(|m, _| {
        assert!(
            m.requests()[count..]
                .iter()
                .all(|q| q.resource == R::Display)
        );
    });
    let four = Route {
        display: Some(Pin::C),
        ..mixed
    };
    s.run(c.switch(&s, &mut op, Some(four))).unwrap();
    assert_eq!(c.route().unwrap().effective().unwrap().maximum, Speed::High);
    assert_eq!(
        s.run(c.restart_pipe(&s, &mut op)),
        Err(Invalid::State.into())
    );
    let flipped = Route {
        orientation: Orientation::Cc2,
        ..HOST
    };
    s.run(c.switch(&s, &mut op, Some(flipped))).unwrap();
    s.run(c.switch(&s, &mut op, None)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| {
        for (r, n) in [(R::Core, 3), (R::Domain, 2), (R::Pipe, 2)] {
            assert_eq!(
                m.requests()
                    .iter()
                    .filter(|q| q.resource == r && q.enable)
                    .count(),
                n
            );
        }
    });
    clean(&s);
}

#[test]
fn invalid_and_fixed_roles() {
    assert!(matches!(
        Controller::new(ZeroMmio, Config::new(64)),
        Err(Error::Invalid(Invalid::Field))
    ));
    let mut model = ModelConfig::default();
    model.core.hwparams[0] &= !3;
    let (s, mut c) = world_with(config(), model);
    let mut op = resources(&s);
    assert_eq!(
        s.run(c.start(&s, &mut op, Route { usb: None, ..HOST })),
        Err(Invalid::Empty.into())
    );
    assert_eq!(
        s.run(c.start(&s, &mut op, HOST)),
        Err(Unsupported::Role { mode: 0 }.into())
    );
    assert_eq!(c.state(), State::Failed);
    clean(&s);
    let mut model = ModelConfig::default();
    model.core.snpsid = 0x3332_0000;
    let (s, mut c) = world_with(config(), model);
    assert_eq!(
        s.run(c.start(&s, &mut resources(&s), HOST)),
        Err(Unsupported::Core { id: 0x3332_0000 }.into())
    );
    clean(&s);
}

#[test]
fn provider_unwind_and_release_retry() {
    for r in [
        R::Domain,
        R::Active,
        R::Clocks,
        R::Access,
        R::Phy,
        R::Pipe,
        R::Awake,
        R::Performance,
        R::Core,
        R::Port,
        R::Transport,
    ] {
        let (s, mut c) = world();
        s.with_device(|m, _| m.inject(Inject::Refuse(r, true)));
        assert_eq!(
            s.run(c.start(&s, &mut resources(&s), HOST)),
            Err(Fault::Resource {
                resource: r,
                enable: true
            }
            .into())
        );
        clean(&s);
        s.run(c.stop(&s, &mut resources(&s))).unwrap();
        bring_up(&s, &mut c);
        s.with_device(|m, _| m.inject(Inject::Refuse(r, false)));
        assert_eq!(
            s.run(c.stop(&s, &mut resources(&s))),
            Err(Fault::Resource {
                resource: r,
                enable: false
            }
            .into())
        );
        s.run(c.stop(&s, &mut resources(&s))).unwrap();
        clean(&s);
    }
}

#[test]
fn register_write_loss_prevents_child_start() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::GFLADJ.offset)));
    assert!(matches!(
        s.run(c.start(&s, &mut resources(&s), HOST)),
        Err(Error::Device(Fault::Readback { offset: 0xc630, .. }))
    ));
    s.with_device(|m, _| assert!(!m.requests().iter().any(|q| q.resource == R::Transport)));
    clean(&s);
}
