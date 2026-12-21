//! Clock and lane routing, role changes and wake behaviour.
mod common;
use common::*;
use dwc3_msm::{
    Bandwidth, Config, Error, Fault, Invalid, Link, Quirks, Resource as R, Revision, Route,
    Session, State, Suspend, Wait, Wake, ctrl, regs as r,
};
use dwc3_msm_model::{Fault as Inject, resources};
use hw::{ArrayMmio, Mmio, NopHal, time::us};

#[test]
fn role_switch_and_restart_reprogram_the_port() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    s.run(c.switch(&s, &mut op, Some(GADGET))).unwrap();
    c.connected().unwrap();
    let m = s.mmio();
    assert_ne!(m.read(r::HS_PHY_CTRL) & 1 << 20, 0);
    assert_ne!(m.read(r::SS_PHY_CTRL) & 1 << 24, 0);
    assert_eq!(m.read(r::PWR_EVNT_IRQ_MASK), 0x2004);
    assert_eq!(m.read(r::GENERAL_CFG) & 2, 2);
    assert_eq!(m.read(r::DATA_FIFO_ADDR_EN), 0xff);
    assert_eq!(m.read(r::GUCTL1) & 0x100, 0);
    assert_eq!(m.read(r::LU3LFPSRXTIM), 0x6_0005);
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    assert_eq!(c.connected(), Err(Invalid::State.into()));
    assert_eq!(m.read(r::HS_PHY_CTRL) & 1 << 20, 0);
    assert_ne!(m.read(r::GUCTL1) & 0x100, 0);
    assert_ne!(m.read(r::GUSB2PHYCFG) & 0x100, 0);
    assert_eq!(m.read(r::GUSB3PIPECTL) & 1 << 17, 0);
    s.run(c.restart(&s, &mut op)).unwrap();
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    s.run(c.switch(&s, &mut op, None)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(
            m.requests()
                .iter()
                .filter(|r| r.resource == R::Transport && r.enable)
                .count(),
            3
        );
        assert_eq!(
            m.requests()
                .iter()
                .filter(|r| r.resource == R::Vbus && r.enable)
                .count(),
            2
        );
        assert_eq!(m.held(), []);
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}

#[test]
fn usb2_mux_ahb_and_ss_only_rejections() {
    let ahb = ArrayMmio::<8>::new();
    ctrl::configure_bridge(&NopHal, &ahb).unwrap();
    assert_eq!(ahb.read(r::TOP_CFG), 0x11);
    ctrl::configure_bridge(&NopHal, &ahb).unwrap();
    let (s, mut c) = world_with(
        Config {
            quirks: Quirks::DIS_ENBLSLPM,
            ..config()
        },
        model(),
    );
    bring_up(
        &s,
        &mut c,
        Session {
            route: Route::Usb2,
            ..HOST
        },
    );
    assert_eq!(s.mmio().read(r::GENERAL_CFG) & 0x109, 9);
    assert_eq!(s.mmio().read(r::GUCTL1) & 0x100, 0);
    assert_eq!(
        s.run(c.suspend(&s, &mut resources(&s), SLEEP)),
        Err(Invalid::Link.into())
    );
    let sleep = Suspend {
        link: Link::High,
        usb2: Wake::Power,
        usb3: Wake::None,
    };
    s.run(c.suspend(&s, &mut resources(&s), sleep)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.held().contains(&R::SsPhy));
        assert_eq!(m.reg(r::PWR_EVNT_IRQ_MASK.offset), 0x20);
        m.event(0x20, false);
    });
    assert!(s.irq_asserted());
    assert!(s.run(c.resume(&s, &mut resources(&s))).unwrap().activity);
    assert_eq!(s.mmio().read(r::GUSB2PHYCFG) & 0x140, 0);
    s.with_device(|m, _| {
        let vote = m
            .requests()
            .iter()
            .rev()
            .find(|r| r.resource == R::Bandwidth)
            .unwrap();
        assert_eq!(vote.bandwidth, Bandwidth::Svs);
    });
    clean(&s, &mut c);
}

#[test]
fn w1c_owner_preserves_unknown_events_and_resolves_both_edges() {
    for revision in [Revision::Usb3, Revision::Usb31, Revision::Usb31A170] {
        let (s, mut c) = world_with(
            Config {
                revision,
                ..config()
            },
            model(),
        );
        bring_up(&s, &mut c, GADGET);
        let irq = c.irq_handle();
        c.connected().unwrap();
        for u3 in [true, false] {
            s.with_device(|m, _| m.event(0x600c, u3));
            assert!(s.irq_asserted());
            let event = irq.take_irq().unwrap();
            assert_eq!(event.events, 0x200c);
            let notice = c.on_irq(event);
            assert!(notice.wake_gadget && notice.activity);
            assert_eq!(c.in_p3(), u3);
            assert!(!s.irq_asserted());
            assert_eq!(s.mmio().read(r::PWR_EVNT_IRQ_STAT).raw(), 0x4000);
        }
        assert_eq!(irq.take_irq().unwrap().events, 0);
        clean(&s, &mut c);
    }
}

#[test]
fn explicit_suspend_gates_clocks_and_restores_wake_routing() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    bring_up(&s, &mut c, HOST);
    s.run(c.performance(&mut op, false)).unwrap();
    s.run(c.suspend(&s, &mut op, SLEEP)).unwrap();
    assert_eq!(c.state(), State::Suspended);
    assert!(c.in_p3());
    s.with_device(|m, _| {
        for r in [R::WakeRouting, R::HsSleep, R::SsSleep, R::Sleep, R::Gdsc] {
            assert!(m.held().contains(&r));
        }
        for r in [R::CoreClock, R::Xo, R::Iface, R::PowerIrq, R::CoreIrq] {
            assert!(!m.held().contains(&r));
        }
        assert_ne!(m.reg(r::GUSB3PIPECTL.offset) & (1 << 22), 0);
        m.event(8, false);
    });
    let notice = s.run(c.resume(&s, &mut op)).unwrap();
    assert_eq!(notice.p3, Some(false));
    assert_eq!(s.mmio().read(r::GUSB3PIPECTL) & 0x42_0000, 0);
    assert_eq!(s.mmio().read(r::GUSB2PHYCFG) & 0x140, 0x100);
    s.with_device(|m, _| assert!(!m.held().contains(&R::Latency)));
    s.run(c.performance(&mut op, true)).unwrap();
    clean(&s, &mut c);
}

#[test]
fn host_wrapper_wakeup_keeps_ss_active() {
    let (s, mut c) = world_with(Config::new(Revision::Usb3), model());
    bring_up(&s, &mut c, HOST);
    assert_ne!(s.mmio().read(r::GUSB3PIPECTL) & (1 << 17), 0);
    s.advance(us(20));
    let sleep = Suspend {
        link: Link::Super,
        usb2: Wake::Power,
        usb3: Wake::Power,
    };
    s.run(c.suspend(&s, &mut resources(&s), sleep)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(r::PWR_EVNT_IRQ_MASK.offset), 0x102c);
        assert!(!m.held().contains(&R::SsSleep));
        assert!(m.held().contains(&R::PowerIrq));
        m.event(0x1008, false);
    });
    assert!(s.irq_asserted());
    let wake = s.run(c.resume(&s, &mut resources(&s))).unwrap();
    assert!(wake.activity);
    assert!(!s.irq_asserted());
    assert_eq!(s.mmio().read(r::PWR_EVNT_IRQ_MASK), 4);
    clean(&s, &mut c);
}

#[test]
fn stalled_sleep_rolls_back_without_gating_the_domain() {
    for (fault, label) in [(Inject::StuckP3, Wait::P3), (Inject::StuckL2, Wait::L2)] {
        let (s, mut c) = world();
        bring_up(&s, &mut c, HOST);
        s.with_device(|m, _| m.inject(fault));
        let err = s.run(c.suspend(&s, &mut resources(&s), SLEEP)).unwrap_err();
        assert!(matches!(err,Error::Timeout{waiting_for,..} if waiting_for==label));
        assert_eq!(c.state(), State::Running);
        s.with_device(|m, _| {
            assert!(m.held().contains(&R::CoreIrq));
            assert!(!m.held().contains(&R::Quiesced));
            m.clear_faults();
        });
        s.run(c.suspend(&s, &mut resources(&s), SLEEP)).unwrap();
        clean(&s, &mut c);
    }
}

#[test]
fn refuse_each_cold_vote_or_release_then_retry_stop() {
    for session in [HOST, GADGET] {
        let (s, mut c) = world();
        bring_up(&s, &mut c, session);
        clean(&s, &mut c);
        let steps = s.with_device(|m, _| m.requests().to_vec());
        for req in steps {
            let (s, mut c) = world();
            s.with_device(|m, _| m.inject(Inject::Refuse(req.resource, req.enable)));
            let mut op = resources(&s);
            let result = s.run(async {
                c.start(&s, &mut op, session).await?;
                c.stop(&s, &mut op).await
            });
            assert_eq!(
                result,
                Err(Fault::Resource {
                    resource: req.resource,
                    enable: req.enable
                }
                .into())
            );
            assert_eq!(c.state(), State::Failed);
            clean(&s, &mut c);
        }
    }
}

#[test]
fn refuse_each_retention_change_then_reclaim_all_votes() {
    let (s, mut c) = world();
    bring_up(&s, &mut c, HOST);
    let start = s.with_device(|m, _| m.requests().len());
    s.run(c.suspend(&s, &mut resources(&s), SLEEP)).unwrap();
    s.run(c.resume(&s, &mut resources(&s))).unwrap();
    let steps = s.with_device(|m, _| m.requests()[start..].to_vec());
    clean(&s, &mut c);
    for req in steps {
        let (s, mut c) = world();
        bring_up(&s, &mut c, HOST);
        s.with_device(|m, _| m.inject(Inject::Refuse(req.resource, req.enable)));
        let mut op = resources(&s);
        let err = s
            .run(async {
                c.suspend(&s, &mut op, SLEEP).await?;
                c.resume(&s, &mut op).await
            })
            .unwrap_err();
        assert_eq!(
            err,
            Fault::Resource {
                resource: req.resource,
                enable: req.enable
            }
            .into()
        );
        clean(&s, &mut c);
    }
}

#[test]
fn lost_vbus_override_fails_before_child_start() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Inject::DropWrite(r::SS_PHY_CTRL.offset)));
    let err = s.run(c.start(&s, &mut resources(&s), GADGET)).unwrap_err();
    assert!(matches!(err, Error::Device(Fault::Readback { .. })));
    s.with_device(|m, _| {
        assert!(!m.requests().iter().any(|r| r.resource == R::Transport));
        assert_eq!(m.held(), []);
    });
    clean(&s, &mut c);
}

#[test]
fn power_event_cannot_escape_its_clock_and_role_session() {
    let (s, mut c) = world();
    let mut op = resources(&s);
    bring_up(&s, &mut c, GADGET);
    let stale = c.irq_handle();
    s.with_device(|m, _| m.event(0x2008, false));
    let old = stale.take_irq().unwrap();
    assert_eq!(old.notice.p3, Some(false));
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    let none = dwc3_msm::Notice::decode(0, false);
    assert_eq!(c.on_irq(old), none);
    let fresh = c.irq_handle();
    s.with_device(|m, _| m.event(4, true));
    let entry = fresh.take_irq().unwrap();
    assert_eq!(c.on_irq(entry).p3, Some(true));
    s.run(c.suspend(&s, &mut op, SLEEP)).unwrap();
    assert_eq!(c.on_irq(old), none);
    assert!(c.in_p3());
    s.with_device(|m, _| m.event(8, false));
    s.run(c.resume(&s, &mut op)).unwrap();
    assert!(!c.in_p3());
    assert_eq!(c.on_irq(entry), none);
    assert!(!c.in_p3());
    clean(&s, &mut c);
}
