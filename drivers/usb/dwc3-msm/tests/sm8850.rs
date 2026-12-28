//! The SM8850 row: a later DWC USB 3.1 core behind an eUSB2 PHY.
mod common;
use common::*;
use dwc3_msm::{
    Config, Link, Quirks, Resource as R, Revision, Role, Suspend, Wake, ctrl,
    gsi::Layout,
    regs as r,
    wake::{Pins, Utmi},
};
use dwc3_msm_model::resources;
use hw::{
    ArrayMmio, Mmio,
    irq::Trigger::{High, Rising},
    time::{ms, us},
};
use probe::{
    audit,
    fault::{Faulty, Removal},
};

fn row(revision: Revision) -> Config {
    Config {
        quirks: Quirks::DIS_U3_SUSPHY
            .with(Quirks::DIS_SENDING_CM_L1)
            .with(Quirks::EUSB2)
            .with(Quirks::RESUME_OPMODE),
        dbm: false,
        revision,
        ..config()
    }
}

/// A port that suspended itself raises no second event.
fn strict() -> dwc3_msm_model::ModelConfig {
    dwc3_msm_model::ModelConfig {
        l2_once: true,
        ..model()
    }
}

#[test]
fn the_release_number_selects_the_row() {
    let ver = |s: &[u8; 4]| u32::from_be_bytes(*s);
    for (text, want) in [
        (b"160*", Revision::Usb31),
        (b"170*", Revision::Usb31A170),
        (b"180*", Revision::Usb31A180),
        (b"190*", Revision::Usb31A180),
        (b"200*", Revision::Usb31A200),
    ] {
        assert_eq!(Revision::identify(0x3331_0000, ver(text)), Some(want));
    }
    assert_eq!(Revision::identify(0x5533_330b, 0), Some(Revision::Usb3));
    assert_eq!(Revision::identify(0x3332_0000, 0), None);
}

#[test]
fn a_host_gets_the_later_workarounds_and_a_gadget_does_not() {
    let (s, mut c) = world_with(row(Revision::Usb31A200), strict());
    bring_up(&s, &mut c, HOST);
    let m = s.mmio();
    assert_eq!(m.read(r::GUCTL1), 0x20_0500);
    assert_eq!(m.read(r::GUCTL3), 1 << 16);
    assert_eq!(m.read(r::GUSB2PHYCFG), 0x4140);
    assert_eq!(m.read(r::LU3LFPSRXTIM), 0);
    s.run(c.switch(&s, &mut resources(&s), Some(GADGET)))
        .unwrap();
    assert_eq!(m.read(r::GUCTL1), 0);
    assert_eq!(m.read(r::GUCTL3), 0);
    assert_eq!(m.read(r::GUSB2PHYCFG), 0);
    clean(&s, &mut c);
}

#[test]
fn a_port_that_suspended_itself_is_not_waited_for() {
    for idle in [us(0), us(100)] {
        let (s, mut c) = world_with(row(Revision::Usb31A200), strict());
        bring_up(&s, &mut c, HOST);
        s.advance(idle);
        s.run_within(ms(1), c.suspend(&s, &mut resources(&s), SLEEP))
            .expect("bounded")
            .unwrap();
        s.with_device(|m, _| {
            assert_ne!(m.reg(r::GUCTL5.offset) & 1 << 29, 0);
            assert!(m.held().contains(&R::HsSleep));
        });
        s.run_within(ms(1), c.resume(&s, &mut resources(&s)))
            .expect("bounded")
            .unwrap();
        // The vendor driver also leaves autonomous suspend off after this.
        assert_eq!(s.mmio().read(r::GUSB2PHYCFG) & 0x140, 0x100);
        assert_eq!(s.mmio().read(r::GUCTL5), 0);
        clean(&s, &mut c);
    }
}

#[test]
fn the_interface_switch_and_the_offload_offsets_match_the_phone() {
    let tcsr = ArrayMmio::<1>::new();
    assert!(!ctrl::interface_enabled(&tcsr).unwrap());
    tcsr.write(r::USB_INT_DYN_EN_DIS, 0xf);
    assert!(ctrl::interface_enabled(&tcsr).unwrap());
    assert!(Layout::SM8850.valid(3));
    assert!(!Layout::SM8850.valid(5));
}

#[test]
fn embedded_lines_rise_at_any_speed() {
    let pins = Pins {
        utmi: Some(Utmi::Embedded { dp: 14, dm: 15 }),
        pipe: Some(17),
    };
    for (role, link, trigger) in [
        (Role::Host, Link::Low, Rising),
        (Role::Host, Link::Full, Rising),
        (Role::Host, Link::High, Rising),
        (Role::Host, Link::Empty, High),
        (Role::Host, Link::Super, High),
        (Role::Device, Link::High, Rising),
        (Role::Device, Link::Super, Rising),
    ] {
        let session = dwc3_msm::Session { role, ..HOST };
        let plan = pins.plan(session, Suspend { link, ..SLEEP }).unwrap();
        assert_eq!(
            plan.collect::<Vec<_>>(),
            [(14, trigger), (15, trigger), (17, High)]
        );
    }
    let aliased = Pins {
        utmi: Some(Utmi::Embedded { dp: 14, dm: 14 }),
        ..pins
    };
    assert!(aliased.plan(HOST, SLEEP).is_err());
}

#[test]
fn audits_and_removal() {
    let run = |k| {
        let s = world_with(row(Revision::Usb31A200), strict()).0;
        let removal = Removal::after(k);
        let mmio = Faulty::new(s.mmio(), &removal);
        let result = s
            .run_within(ms(250), async {
                let mut c = dwc3_msm::Controller::new(&mmio, row(Revision::Usb31A200));
                let mut op = resources(&s);
                let sleep = Suspend {
                    usb2: Wake::Phy,
                    ..SLEEP
                };
                let result = async {
                    c.start(&s, &mut op, HOST).await?;
                    c.suspend(&s, &mut op, sleep).await?;
                    c.resume(&s, &mut op).await.map(|_| ())
                }
                .await;
                result.and(c.stop(&s, &mut op).await)
            })
            .expect("bounded");
        if removal.lost_reads() > 0 {
            assert_eq!(result, Err(dwc3_msm::Error::Gone), "k={k}");
        } else {
            result.unwrap();
            let records = s.records();
            assert!(audit::fences(&records, r::MSM).next().is_none());
            assert!(audit::sync(&records, r::MSM).next().is_none());
        }
        s.with_device(|m, _| assert_eq!(m.held(), [], "k={k}"));
        removal.accesses()
    };
    let n = run(u64::MAX);
    println!("{n} accesses");
    for k in 0..=n {
        run(k);
    }
}
