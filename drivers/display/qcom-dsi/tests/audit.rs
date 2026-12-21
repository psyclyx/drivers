//! Register ordering and surprise removal on every access boundary.
use dsi_model::{CLIENT, LINK};
use probe::{Faulty, Removal, audit};
use qcom_dsi::{Config, Controller, Error, regs::DSI};
use qcom_dsi_model::Host;
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Host>, Result<(), Error>) {
    let s = Sim::new(Host::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c =
                Controller::with_dma(m, Config::new(LINK, 12, 8), s.alloc(256, 8), s.clone())?;
            c.stop(&s).await?;
            c.reset_phy(&s).await?;
            c.start(&s)?;
            c.interrupts(true)?;
            CLIENT.pps(&mut c, &s, &[42; 128]).await?;
            let mut more = CLIENT;
            more.flags.last = false;
            more.write(&mut c, &s, &[0x29]).await?;
            CLIENT.brightness(&mut c, &s, 0x1234).await?;
            CLIENT.read(&mut c, &s, 0x52, &mut [0; 2]).await?;
            c.stream(&s, true)?;
            s.with_device(|host, _| host.vblank());
            c.take_irq()?;
            c.mode_set(&s, LINK.with_vfp_refresh(30).unwrap())?;
            s.with_device(|host, _| host.vblank());
            c.take_irq()?;
            CLIENT.read(&mut c, &s, 0x52, &mut [0; 2]).await?;
            more.write(&mut c, &s, &[0x28]).await?;
            c.flush(&s).await?;
            c.stream(&s, false)?;
            c.drain(&s).await?;
            c.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, DSI).count(), 0);
    assert_eq!(audit::sync(&trace, DSI).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn lost_enables_cannot_commit_a_host_transition() {
    use qcom_dsi::regs::{CTRL, INT_CTRL};
    for reg in [CTRL, INT_CTRL] {
        let s = Sim::new(Host::default(), DMA_BASE);
        let blocked = Faulty::new(s.mmio(), probe::fault::DropWrites { offset: reg.offset });
        let mut c = Controller::new(blocked, Config::new(LINK, 12, 8)).unwrap();
        s.run(c.stop(&s)).unwrap();
        if reg.offset == CTRL.offset {
            assert!(c.start(&s).is_err());
            assert!(c.stream(&s, true).is_err());
        } else {
            c.start(&s).unwrap();
            assert!(c.interrupts(true).is_err());
        }
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn lost_mask_or_gate_blocks_bootloader_takeover() {
    use hw::Mmio;
    use qcom_dsi::regs::{CTRL, INT_CTRL};
    for (reg, value) in [
        (CTRL, 7),
        (INT_CTRL, 1 << 17),
        (qcom_dsi::regs::CLK_CTRL, 0),
    ] {
        let s = Sim::new(Host::default(), DMA_BASE);
        s.mmio().write(reg, value);
        let blocked = Faulty::new(s.mmio(), probe::fault::DropWrites { offset: reg.offset });
        let mut c = Controller::new(blocked, Config::new(LINK, 12, 8)).unwrap();
        assert!(s.run(c.stop(&s)).is_err());
        assert!(c.start(&s).is_err());
    }
}

#[test]
fn lost_video_gate_does_not_release_the_source() {
    struct DropVideoOff(core::cell::Cell<bool>);
    impl probe::fault::Plan for DropVideoOff {
        fn write(&self, _: u64, offset: usize, _: hw::regmap::Width, value: u64) -> Option<u64> {
            if offset == qcom_dsi::regs::CTRL.offset {
                match value & 7 {
                    7 => self.0.set(true),
                    5 if self.0.get() => return None,
                    _ => {}
                }
            }
            Some(value)
        }
    }
    let s = Sim::new(Host::default(), DMA_BASE);
    let blocked = Faulty::new(s.mmio(), DropVideoOff(core::cell::Cell::new(false)));
    let mut c = Controller::new(blocked, Config::new(LINK, 12, 8)).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    c.stream(&s, true).unwrap();
    assert!(c.stream(&s, false).is_err());
    assert_ne!(c.state(), qcom_dsi::State::Running);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn lost_clock_restore_keeps_original_handoff_gates() {
    use hw::Mmio;
    use qcom_dsi::regs::CLK_CTRL;
    struct LoseOnce(core::cell::Cell<bool>);
    impl probe::fault::Plan for LoseOnce {
        fn write(&self, _: u64, offset: usize, _: hw::regmap::Width, value: u64) -> Option<u64> {
            if offset == CLK_CTRL.offset && value == 0x40 && self.0.replace(false) {
                None
            } else {
                Some(value)
            }
        }
    }
    let s = Sim::new(Host::default(), DMA_BASE);
    s.mmio().write(CLK_CTRL, 0x40);
    let blocked = Faulty::new(s.mmio(), LoseOnce(core::cell::Cell::new(true)));
    let mut c = Controller::new(blocked, Config::new(LINK, 12, 8)).unwrap();
    assert!(s.run(c.stop(&s)).is_err());
    assert!(c.start(&s).is_err());
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.mmio().read(CLK_CTRL), 0x40);
}
