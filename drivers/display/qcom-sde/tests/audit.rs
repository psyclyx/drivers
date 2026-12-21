//! Register ordering and surprise removal on every access boundary.
use fb::{Format, Geometry};
use hw::{BusAddr, Segment};
use probe::{Faulty, Removal, audit};
use qcom_sde::{
    Config, Error, Frame, Pipe, Plane,
    color::{Hsic, Profile},
    regs::SDE,
};
use qcom_sde_model::{Display, bind};
use scanout::{Image, Layer};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, secure: bool) -> (Sim<Display>, Result<(), Error>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            if secure {
                use hw::{DmaBuffer, Window, dma::memory::Protected};
                use qcom_sde::{Controller, Domain, security::UI_STAGE};
                use scm::display::Purpose;
                let mut c = Controller::with_streams(
                    &m,
                    Window::new(&m, qcom_sde_model::BUS),
                    Config::new(dsi_model::LINK, 0),
                    s.alloc(4096, 4096),
                    &[3],
                )?;
                c.reset(&s).await?;
                c.configure(&s)?;
                let d = s.alloc(1024, 1024);
                s.with_device(|m, _| m.map(&d, true)).unwrap();
                let area = Segment::new(d.bus_addr(), 1024);
                let layer = Layer::full(Image::rgb(
                    Geometry::new(16, 16, 64, Format::Argb8888).unwrap(),
                    area,
                ));
                let frame = Frame {
                    planes: &[Plane::new(Pipe::Dma, &layer, UI_STAGE)],
                    ..Frame::BLACK
                };
                let mut mon = scm_model::display::Monitor::endpoint(&s);
                let mut bank = scm_model::display::Bank::default();
                c.enter_direct(&s, &mut mon, &mut bank, Purpose::Ui).await?;
                c.commit_protected(&s, &frame, Domain::Ui, &[Protected::new(d, area)], None)
                    .await?;
                return c.stop_direct(&s, &mut mon, &mut bank).await;
            }
            let mut c = bind(&m, Config::new(dsi_model::LINK, 0))?;
            c.reset(&s).await?;
            c.configure(&s)?;
            let image = Image::rgb(
                Geometry::new(16, 16, 64, Format::Argb8888).unwrap(),
                Segment::new(BusAddr(4096), 1024),
            );
            let l = Layer::full(image);
            let planes = [Plane::new(Pipe::Vig, &l, 0)];
            c.commit_color(
                &s,
                &Frame {
                    planes: &planes,
                    ..Frame::BLACK
                },
                &Profile {
                    histogram: true,
                    hsic: Hsic {
                        hue: 42,
                        ..Hsic::default()
                    },
                    ..Profile::default()
                },
            )
            .await?;
            assert!(c.read_histogram(&mut [0; 256])?);
            c.stop(&s).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    check(false);
}
#[test]
fn protected_audit_and_removal() {
    check(true);
}
fn check(secure: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, secure);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SDE).count(), 0);
    assert_eq!(audit::sync(&trace, SDE).count(), 0);
    assert!(plan.accesses() > 2);
    s.with_device(|m, _| assert_eq!(m.violations(), []));
    println!("secure={secure} {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, secure).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn lost_interrupt_enable_requires_recovery_before_fetch() {
    use qcom_sde::{
        State, Tear,
        regs::{
            INTF_TEAR_MDP_VSYNC_SEL, INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_TEAR_CHECK_EN, INTR_EN,
            TEAR_INTR_EN,
        },
    };
    for reg in [
        INTR_EN,
        TEAR_INTR_EN,
        INTF_TEAR_TEAR_CHECK_EN,
        INTF_TEAR_MDP_VSYNC_SEL,
        INTF_TEAR_SYNC_CONFIG_VSYNC,
    ] {
        let s = Sim::new(Display::default(), DMA_BASE);
        let blocked = Faulty::new(s.mmio(), probe::fault::DropWrites { offset: reg.offset });
        let mut cfg = Config::new(dsi_model::LINK, 0);
        cfg.link.traffic = dsi::Traffic::Command;
        cfg.tear = Some(Tear::new(19_200_000, 2));
        let mut c = bind(&blocked, cfg).unwrap();
        s.run(c.reset(&s)).unwrap();
        assert!(c.configure(&s).is_err());
        assert!(c.submit(&s, &Frame::BLACK).is_err());
        assert_eq!(c.state(), State::Failed);
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn lost_histogram_arm_does_not_publish_a_frame() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let blocked = Faulty::new(
        s.mmio(),
        probe::fault::DropWrites {
            offset: qcom_sde::regs::HIST_INTR_EN.offset,
        },
    );
    let mut c = bind(&blocked, Config::new(dsi_model::LINK, 0)).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    let profile = Profile {
        histogram: true,
        ..Profile::default()
    };
    assert!(c.submit_color(&s, &Frame::BLACK, &profile).is_err());
    assert!(!c.pending());
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn ignored_frame_mask_blocks_stop_during_takeover() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let cfg = Config::new(dsi_model::LINK, 0);
    {
        let mut source = bind(s.mmio(), cfg).unwrap();
        s.run(source.reset(&s)).unwrap();
        source.configure(&s).unwrap();
        s.run(source.commit(&s, &Frame::BLACK)).unwrap();
    }
    let blocked = Faulty::new(
        s.mmio(),
        probe::fault::DropWrites {
            offset: qcom_sde::regs::INTR_EN.offset,
        },
    );
    let mut c = bind(&blocked, cfg).unwrap();
    assert!(c.handoff(&s).unwrap());
    assert!(s.run(c.stop(&s)).is_err());
    assert_eq!(c.state(), qcom_sde::State::Failed);
}

#[test]
fn lost_tear_or_repetition_gate_cannot_release_the_frame() {
    use probe::fault::{DropWrites, Plan};
    use qcom_sde::regs::{
        INTF_TEAR_AUTOREFRESH_CONFIG, INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_TEAR_CHECK_EN,
    };
    struct Switched(core::cell::Cell<Option<DropWrites>>);
    impl Plan for Switched {
        fn write(&self, n: u64, offset: usize, width: hw::regmap::Width, v: u64) -> Option<u64> {
            self.0
                .get()
                .map_or(Some(v), |drop| drop.write(n, offset, width, v))
        }
    }
    let control = Switched(core::cell::Cell::new(None));
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), &control);
    let mut cfg = Config::new(dsi_model::LINK, 0);
    cfg.link.traffic = dsi::Traffic::Command;
    cfg.tear = Some(qcom_sde::Tear::new(19_200_000, 2));
    let mut c = bind(&m, cfg).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    control.0.set(Some(DropWrites {
        offset: INTF_TEAR_SYNC_CONFIG_VSYNC.offset,
    }));
    assert!(c.external_tear(false).is_err());
    c.autorefresh(5).unwrap();
    control.0.set(Some(DropWrites {
        offset: INTF_TEAR_AUTOREFRESH_CONFIG.offset,
    }));
    assert!(c.autorefresh(0).is_err());
    assert!(c.submit(&s, &Frame::BLACK).is_err());
    assert!(s.run(c.stop(&s)).is_err());
    control.0.set(Some(DropWrites {
        offset: INTF_TEAR_TEAR_CHECK_EN.offset,
    }));
    assert!(s.run(c.stop(&s)).is_err());
    control.0.set(None);
    s.run(c.stop(&s)).unwrap();
    s.run(c.reset(&s)).unwrap();
}
