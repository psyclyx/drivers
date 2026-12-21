//! xHCI state save, port wake, resume and link power management.
mod common;
use common::{Harness, fast};
use hw::{
    Bound, Mmio,
    time::{ms, us},
};
use probe::fault::{Faulty, Removal};
use proptest::prelude::*;
use xhci::{
    Command, Config, Controller, Error, Invalid, LinkState, Portsc, Quirks, Result, Resume,
    SavedState, SuspendedPorts, Wait,
    lpm::{BESL_US, Latency, Usb2Lpm, Usb3Lpm, Usb3Plan},
    power::wake_bits,
    regs::{Iman, InterrupterRegs as Ir, PortRegs, Porthlpmc, PortpmscUsb2, port_regs},
    wire::usb::EndpointDescriptor,
};
use xhci_model::audit::assert_audit_clean;
use xhci_model::{DeviceSpeed, Fault, ModelConfig, Record};

fn world(q: Quirks) -> Harness {
    let mut h = Harness::with_timeouts(ModelConfig::default(), q, 2, 16, &fast());
    h.sim.clone().run(h.bring_up()).unwrap();
    h
}

#[test]
fn retained_both_links_and_live_controller() {
    let mut h = world(Quirks::WRITE_64_HI_LO.with(Quirks::SUSPEND_DELAY));
    let s = h.sim.clone();
    h.attach(1, DeviceSpeed::High);
    s.run(h.wait_port_event(1)).unwrap();
    let hs = s.run(h.enumerate_checked(1)).unwrap();
    h.attach(3, DeviceSpeed::Super);
    s.run(h.wait_port_event(3)).unwrap();
    let ss = s.run(h.enumerate_checked(3)).unwrap();
    for id in [1, 3] {
        h.ctrl.port(id).clear_changes(Portsc::CHANGE_MASK);
    }
    s.run(h.loopback(&hs, b"before", false)).unwrap();
    let secondary = h.ctrl.interrupter_window(s.mmio(), 1);
    secondary.write(Ir::IMAN, Iman(2));
    let mut image = SavedState::<2>::empty();
    let mut ports = SuspendedPorts::default();
    s.run(h.ctrl.suspend_ports(&s, &mut ports, |id| id != 2))
        .unwrap();
    for id in [1, 3] {
        assert!(ports.suspended().contains(id));
        let v = h.ctrl.port(id).read();
        assert_eq!(v.link_state(), LinkState::U3);
        assert!(v.is_set(Portsc::WDE) && v.is_set(Portsc::WOE) && !v.is_set(Portsc::WCE));
    }
    assert!(h.ctrl.port(4).read().is_set(Portsc::WCE));
    assert!(!h.ctrl.port(2).read().is_set(Portsc::WOE));
    s.run(h.ctrl.suspend(&s, &mut h.cmd_ring, &mut image))
        .unwrap();
    assert!(image.saved() && !image.needs_reset());
    assert_eq!(h.cmd_ring.ring().index().enqueue(), 0);
    s.with_device(|m, _| {
        assert!(!m.is_running());
        m.gate_power();
        m.remote_wake(1);
        m.remote_wake(3);
    });
    assert_eq!(
        s.run(h.ctrl.resume(&s, &mut image, false)),
        Ok(Resume::Retained)
    );
    assert_eq!(secondary.read(Ir::IMAN), Iman(2));
    s.run(h.ctrl.wait_port_event(&s)).unwrap();
    let before = s.now();
    let active = s.run(h.ctrl.resume_ports(&s, &mut ports)).unwrap();
    assert!(s.now() - before >= ms(20));
    assert!(!ports.pending());
    assert!(active.contains(1) && active.contains(3));
    for id in [1, 3] {
        let v = h.ctrl.port(id).read();
        assert_eq!(v.link_state(), LinkState::U0);
        assert!(!v.is_set(Portsc::WOE) && !v.is_set(Portsc::PLC));
    }
    assert_eq!(
        s.run(h.ctrl.resume(&s, &mut image, false)),
        Err(Invalid::SuspendImage.into())
    );
    s.run(h.command(Command::NoOp)).unwrap();
    s.run(h.loopback(&hs, b"after", true)).unwrap();
    s.run(h.loopback(&ss, b"super", false)).unwrap();
    s.with_device(|m, _| {
        assert!(m.is_running());
        assert!(m.records.contains(&Record::Saved) && m.records.contains(&Record::Restored));
    });
    assert_audit_clean(&s, h.ctrl.capabilities());
}

#[test]
fn bulk_and_dropped_links_during_host_wake() {
    let mut h = world(Quirks::NONE);
    let s = h.sim.clone();
    for (id, speed) in [(1, DeviceSpeed::High), (3, DeviceSpeed::Super)] {
        h.attach(id, speed);
        s.run(h.wait_port_event(id)).unwrap();
        s.run(h.ctrl.port(id).reset(&s)).unwrap();
    }
    let mut ports = SuspendedPorts::default();
    assert_eq!(
        s.run(h.ctrl.suspend_ports(&s, &mut ports, |_| true)),
        Err(Invalid::Busy.into())
    );
    assert!(!ports.pending());
    s.run(h.ctrl.suspend_ports(&s, &mut ports, |_| false))
        .unwrap();
    h.detach(3);
    let active = s.run(h.ctrl.resume_ports(&s, &mut ports)).unwrap();
    assert!(active.contains(1) && !active.contains(3));
    assert_eq!(h.ctrl.port(1).read().link_state(), LinkState::U0);
    assert!(h.ctrl.port(3).read().is_set(Portsc::CSC));
}

#[test]
fn save_restore_failures_and_reset_selection() {
    for (fault, quirks, power_lost) in [
        (None, Quirks::RESET_ON_RESUME, false),
        (Some(Fault::StallSave), Quirks::SNPS_BROKEN_SUSPEND, false),
        (None, Quirks::NONE, true),
        (Some(Fault::LoseContext), Quirks::NONE, false),
    ] {
        let mut h = world(quirks);
        let s = h.sim.clone();
        if let Some(f) = fault {
            s.with_device(|m, _| m.inject(f));
        }
        let mut image = SavedState::<1>::empty();
        s.run(h.ctrl.suspend(&s, &mut h.cmd_ring, &mut image))
            .unwrap();
        assert_eq!(image.needs_reset(), quirks != Quirks::NONE);
        assert_eq!(
            s.run(h.ctrl.resume(&s, &mut image, power_lost)),
            Ok(Resume::Reset)
        );
        s.with_device(|m, _| assert!(!m.is_running()));
        h.intr.reset();
        s.run(h.init_and_run()).unwrap();
        s.run(h.command(Command::NoOp)).unwrap();
    }
}

#[test]
fn stalled_css_crs_and_pls_are_bounded() {
    for (fault, label) in [
        (Fault::StallSave, Wait::Save),
        (Fault::StallRestore, Wait::Restore),
        (Fault::StallLink, Wait::U3),
    ] {
        let mut t = fast();
        t.save = Bound::new(ms(1), us(100));
        t.restore = t.save;
        t.link_resume = t.save;
        let mut h = Harness::with_timeouts(ModelConfig::default(), Quirks::NONE, 1, 16, &t);
        let s = h.sim.clone();
        s.run(h.bring_up()).unwrap();
        h.attach(3, DeviceSpeed::Super);
        s.run(h.wait_port_event(3)).unwrap();
        s.with_device(|m, _| m.inject(fault));
        let result = s
            .run_within(ms(30), async {
                let mut image = SavedState::<1>::empty();
                let mut ports = SuspendedPorts::default();
                h.ctrl.suspend_ports(&s, &mut ports, |_| false).await?;
                h.ctrl.suspend(&s, &mut h.cmd_ring, &mut image).await?;
                h.ctrl.resume(&s, &mut image, false).await
            })
            .unwrap();
        assert!(matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==label));
    }
}

#[test]
fn never_discards_pending_commands_or_unused_image_slots() {
    let mut h = world(Quirks::NONE);
    let s = h.sim.clone();
    let mut image = SavedState::<3>::empty();
    assert_eq!(
        s.run(h.ctrl.suspend(&s, &mut h.cmd_ring, &mut image)),
        Err(Invalid::SuspendImage.into())
    );
    h.cmd_ring.submit(&s, Command::NoOp).unwrap();
    assert_eq!(
        s.run(
            h.ctrl
                .suspend(&s, &mut h.cmd_ring, &mut SavedState::<1>::empty())
        ),
        Err(Invalid::Busy.into())
    );
    assert_eq!(h.cmd_ring.outstanding(), 1);
    s.with_device(|m, _| assert!(m.is_running()));
}

#[test]
fn usb2_l1_fields_and_capabilities() {
    for blc in [false, true] {
        let cfg = ModelConfig {
            usb2_besl: blc,
            u2_latency: 1000,
            ..ModelConfig::default()
        };
        let mut h = Harness::new(cfg, Quirks::NONE, 1, 16);
        let s = h.sim.clone();
        s.run(h.bring_up()).unwrap();
        let p = h.ctrl.port(1);
        let plan = p
            .usb2_plan(
                2,
                Usb2Lpm {
                    besl: true,
                    baseline: Some(3),
                    deep: Some(9),
                    timeout_us: 768,
                    ..Usb2Lpm::LINUX
                },
            )
            .unwrap();
        assert_eq!(plan.hird(), if blc { 3 } else { 9 });
        assert_eq!(plan.max_exit_latency(), if blc { 300 } else { 0 });
        s.run(p.set_usb2_lpm(&s, Some(plan))).unwrap();
        let pm = PortpmscUsb2(p.portpmsc());
        assert_eq!(pm.get(PortpmscUsb2::L1_DEVICE_SLOT), 2);
        assert!(pm.is_set(PortpmscUsb2::HLE) && pm.is_set(PortpmscUsb2::RWE));
        if blc {
            let v = port_regs(&h.ctrl.op(), 1).read(PortRegs::PORTHLPMC);
            assert_eq!(v.get(Porthlpmc::L1_TIMEOUT), 3);
            assert_eq!(v.get(Porthlpmc::BESLD), 9);
            assert_eq!(v.get(Porthlpmc::HIRDM), 1);
        }
        s.run(p.set_usb2_lpm(&s, None)).unwrap();
        assert_eq!(p.portpmsc(), 0);
        assert_eq!(
            h.ctrl.port(3).usb2_plan(2, Usb2Lpm::LINUX),
            Err(Invalid::LinkPower.into())
        );
    }
    let h = world(Quirks::HW_LPM_DISABLE);
    assert_eq!(
        h.ctrl.port(1).usb2_plan(1, Usb2Lpm::LINUX),
        Err(Invalid::LinkPower.into())
    );
}

#[test]
fn usb3_timeouts_esit_and_tier_policy() {
    let h = world(Quirks::LPM_SUPPORT);
    let p = h.ctrl.port(3);
    let link = Usb3Lpm {
        u1: Some(Latency {
            sel: 9_501,
            mel: 7_001,
            pel: 9_100,
        }),
        u2: Some(Latency {
            sel: 350_000,
            mel: 300_000,
            pel: 102_999,
        }),
        ..Usb3Lpm::default()
    };
    let q = h.ctrl.quirks();
    let plan = link.plan(q, 2, []);
    assert_eq!(
        (plan.u1(), plan.u2(), plan.max_exit_latency()),
        (10, 2, 300)
    );
    p.set_usb3_lpm(plan).unwrap();
    assert_eq!(p.portpmsc(), 0x20a);
    let int = EndpointDescriptor {
        attributes: 3,
        interval: 1,
        ..EndpointDescriptor::default()
    };
    let selective = link.plan(q, 2, [int]);
    assert_eq!(
        (selective.u1(), selective.u2(), selective.max_exit_latency()),
        (10, 0, 8)
    );
    let device = Usb3Lpm {
        device_only: true,
        ..link
    }
    .plan(q, 2, []);
    assert_eq!((device.u1(), device.u2()), (255, 255));
    let intel = q.with(Quirks::INTEL_HOST);
    let plan = link.plan(intel, 2, [int]);
    assert_eq!((plan.u1(), plan.u2()), (255, 0));
    assert_eq!(link.plan(intel, 4, []), Usb3Plan::default());
    assert_eq!(link.plan(Quirks::NONE, 2, []), Usb3Plan::default());
    p.set_usb3_lpm(Usb3Plan::default()).unwrap();
    assert_eq!(p.portpmsc(), 0);
}

#[test]
fn secondary_rejects_primary_busy_and_crossing_tables() {
    let h = world(Quirks::WRITE_64_HI_LO);
    let s = h.sim.clone();
    let ring = || xhci::EventRing::new(s.alloc(4096, 4096), 256).unwrap();
    for n in [0, 2] {
        let result = h.ctrl.secondary(s.mmio(), n, ring(), s.alloc(64, 64));
        assert_eq!(result.err(), Some(Invalid::Interrupter(n).into()));
    }
    let split = xhci::EventRing::new(s.alloc(8192, 4096), 256).unwrap();
    assert!(
        h.ctrl
            .secondary(s.mmio(), 1, split, s.alloc(64, 64))
            .is_err()
    );
    let mut secondary = h
        .ctrl
        .secondary(s.mmio(), 1, ring(), s.alloc(64, 64))
        .unwrap();
    let first = secondary.start(&s, false).unwrap();
    assert_eq!(secondary.start(&s, true), Err(Invalid::Busy.into()));
    // Simulate a damaged remote consumer pointer. Cleanup must never
    // index past the owned ring.
    let regs = h.ctrl.interrupter_window(s.mmio(), 1);
    regs.write(Ir::ERDP, xhci::regs::Erdp(0xdead_0000));
    secondary.stop(&s).unwrap();
    assert_eq!(secondary.start(&s, true).unwrap(), first);
    secondary.stop(&s).unwrap();
    secondary.stop(&s).unwrap();
    assert_audit_clean(&s, h.ctrl.capabilities());
}

#[test]
fn removal_during_every_power_access() {
    let run = |k| {
        let cfg = ModelConfig {
            usb2_ports: 1,
            usb3_ports: 1,
            context_latency: us(10),
            halt_delay: us(10),
            cnr_delay: us(10),
            legacy: None,
            ..ModelConfig::default()
        };
        let mut h = Harness::new(cfg, Quirks::NONE, 1, 8);
        let s = h.sim.clone();
        s.run(h.bring_up()).unwrap();
        let removal = Removal::after(k);
        let result = s
            .run_within(ms(100), async {
                let ctrl =
                    Controller::new(Faulty::new(s.mmio(), &removal), Config::new(Quirks::NONE))?;
                let mut image = SavedState::<1>::empty();
                let mut ports = SuspendedPorts::default();
                ctrl.port(1).set_usb2_lpm(&s, None).await?;
                ctrl.port(2).set_usb3_lpm(Usb3Plan::default())?;
                let secondary = xhci::EventRing::new(s.alloc(256, 256), 16)?;
                let mut remote = ctrl.secondary(ctrl.mmio(), 1, secondary, s.alloc(64, 64))?;
                remote.start(&s, true)?;
                remote.stop(&s)?;
                ctrl.suspend_ports(&s, &mut ports, |_| true).await?;
                ctrl.suspend(&s, &mut h.cmd_ring, &mut image).await?;
                s.with_device(|m, _| m.gate_power());
                ctrl.resume(&s, &mut image, false).await?;
                ctrl.resume_ports(&s, &mut ports).await?;
                Result::Ok(())
            })
            .unwrap();
        if removal.lost_reads() > 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
        }
        removal.accesses()
    };
    let n = run(u64::MAX);
    for k in 0..=n {
        run(k);
    }
}

proptest! {
    #[test]
    fn retained_slots_require_an_unchanged_enabled_root(raw in any::<u32>()) {
        let reject = (1 << 3) | (1 << 4) | (1 << 17) | (1 << 19)
            | (1 << 21) | (1 << 24) | (1 << 31);
        prop_assert_eq!(Portsc(raw).retains_slot(), raw & (reject | 3) == 3);
    }

    #[test]
    fn wake_writes_are_neutral(raw in any::<u32>(),enabled in any::<bool>()){
        let v=wake_bits(Portsc(raw),enabled);
        prop_assert_eq!(v.0 & (Portsc::RW1CS | Portsc::RW1S),0);
        prop_assert_eq!(v.is_set(Portsc::WCE),enabled&&raw&1==0);
        prop_assert_eq!(v.is_set(Portsc::WDE),enabled&&raw&1!=0);
        prop_assert_eq!(v.is_set(Portsc::WOE),enabled);
    }
    #[test]
    fn usb2_hird_or_besl(delay in any::<u16>(),baseline in 0u8..16,blc in any::<bool>()){
        let p=Usb2Lpm{besl:true,baseline:Some(baseline),..Usb2Lpm::LINUX}.plan(1,blc,delay).unwrap();
        let host=BESL_US.iter().filter(|&&v|v<delay).count()as u8;
        prop_assert_eq!(p.hird(),if blc {baseline}else{(baseline+host).min(15)});
        prop_assert_eq!(p.max_exit_latency(),if blc{BESL_US[usize::from(baseline)]}else{0});
    }
    #[test]
    fn usb3_plan_rounding(mel in 0u32..65_536_000,sel in 1u32..300_000){
        let p=Usb3Lpm{u1:Some(Latency{mel,sel,pel:0}),..Usb3Lpm::default()}.plan(Quirks::LPM_SUPPORT,2,[]);
        let expected=if mel>65_535_000||sel>255_000{0}else if sel>127_000{255}else{sel.div_ceil(1000)as u8};
        prop_assert_eq!(p.u1(),expected);
        prop_assert_eq!(p.max_exit_latency(),if expected==0{0}else{mel.div_ceil(1000)as u16});
    }
}
