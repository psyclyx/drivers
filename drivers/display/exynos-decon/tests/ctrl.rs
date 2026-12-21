//! Trigger ordering, interface routing and recovery.
mod common;
use common::{config, solid, timing, world};
use dsi_model::CHANNEL;
use exynos_decon::{
    Engine, Error, Fault, Frame, Invalid, Output, Source, State, Stop, Trigger, Wait, Window,
    regs::{
        CON_WIN, DATA_PATH_CON_0, DATA_PATH_CON_1, DPIF_CRC_DATA_B, DPIF_CRC_DATA_G,
        DPIF_CRC_DATA_R, DPIF_SEL, DSC_CONTROL1, DSC_CONTROL3, DSC_PPS00_03, DSIMIF_SEL,
        HW_TRIG_MASK_DECON, INT_PEND_RESOURCE_CONFLICT, OF_SIZE_0, OF_SIZE_1, OF_SIZE_2,
        OF_SPLIT_IDX, SRAM_EN_OF_SEC_0, TRIG_CON,
    },
};
use exynos_decon_model::{CONTROL, Display, ModelConfig, SHARED, Stall, bind, gamut};
use gs_cm4::{Mode, Resolution, Scan, Te};
use hw::{Fence, NopHal, testing::ZeroMmio};
use scanout::Rect;
use sim::{DMA_BASE, Sim};
#[test]
fn displayport_raster_and_refresh_validation() {
    use exynos_decon::{Timing, Unsupported};
    let mode = dsi_model::LINK.mode;
    for output in [Output::Dp0, Output::Dp1] {
        let t = Timing::displayport(mode, output, true).unwrap();
        assert_eq!((t.width, t.height, t.refresh), (800, 480, 60));
        assert_eq!(t.trigger, Trigger::Video);
        assert!(t.ten_bit);
        assert_eq!(t.route(), 8);
        t.validate(Engine::Auxiliary).unwrap();
    }
    assert_eq!(
        Timing::displayport(mode, Output::Dsi1, false),
        Err(Error::Unsupported(Unsupported::Route))
    );
    let make = |m| Timing::displayport(m, Output::Dp0, false);
    assert_eq!(
        make(fb::Mode {
            interlace: true,
            ..mode
        }),
        Err(Error::Unsupported(Unsupported::Mode))
    );
    for bad in [
        fb::Mode {
            clock_khz: 0,
            ..mode
        },
        fb::Mode {
            clock_khz: u32::MAX,
            ..mode
        },
        fb::Mode {
            hsync_end: mode.hsync_start,
            ..mode
        },
        fb::Mode {
            vtotal: mode.vsync_end - 1,
            ..mode
        },
    ] {
        assert_eq!(make(bad), Err(Error::Invalid(Invalid::Timing)));
    }
}

#[test]
fn cm4_dual_encoder_and_partial() {
    let mut cfg = config();
    cfg.timing = timing(Resolution::Wqhd);
    cfg.pll_sleep = true;
    cfg.wake_lead_us = Some(100);
    let (s, mut c) = world(cfg);
    let layer = solid(cfg.timing);
    c.pll_awake(true).unwrap();
    c.pll_awake(false).unwrap();
    s.run(c.commit(&s, &Frame::new(&[layer]))).unwrap();
    let expected = Mode {
        resolution: Resolution::Wqhd,
        scan: Scan::Variable(Te::Hz240),
    }
    .link(CHANNEL)
    .compression
    .unwrap()
    .pack()
    .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(SHARED, DSIMIF_SEL), 15);
        assert_eq!(d.reg(SHARED, DSIMIF_SEL.at(1, 0x1000)), 0);
        assert_eq!(d.reg(0, DATA_PATH_CON_0), 0xb1);
        assert_eq!(d.reg(0, OF_SIZE_0), 2856 * 65536 + 214);
        assert_eq!(d.reg(0, OF_SIZE_1), 214);
        assert_eq!(d.reg(0, OF_SIZE_2), 42 * 65536 + 214);
        assert_ne!(d.reg(0, TRIG_CON) & HW_TRIG_MASK_DECON, 0);
        for i in 0..2 {
            let base = SHARED + i * 0x1000;
            assert_eq!(d.reg(base, DSC_CONTROL1), 0x222);
            assert_eq!(d.reg(base, DSC_CONTROL3), 0x1000 + 214);
            for (index, chunk) in expected[..88].as_chunks::<4>().0.iter().enumerate() {
                assert_eq!(d.reg(base, DSC_PPS00_03.at(index, 4)).to_be_bytes(), *chunk);
            }
        }
    });
    s.run(c.wait_frame(&s)).unwrap();
    let small = [Window::new(
        4,
        Source::Channel(8),
        Rect::from_size(1280, 84),
    )];
    let frame = Frame {
        region: Some(Rect::new(0, 42, 1280, 84)),
        ..Frame::new(&small)
    };
    s.run(c.commit(&s, &frame)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(0, OF_SIZE_0), 84 * 65536 + 216);
        assert_eq!(d.reg(SHARED, DSC_PPS00_03.at(1, 4)) & 0xffff, 84);
        assert_eq!(d.reg(CONTROL, CON_WIN.at(4, 0x1000)), 0x91);
        assert_eq!(d.reg(CONTROL, CON_WIN), 0);
    });
    s.run(c.wait_frame(&s)).unwrap();
    let next = timing(Resolution::Fhd);
    c.mode_set(next).unwrap();
    s.run(c.commit(&s, &Frame::new(&[solid(next)]))).unwrap();
    assert_eq!(c.count(), Ok(3));
    s.with_device(|d, _| assert_eq!(d.reg(0, OF_SIZE_0), 2142 * 65536 + 160));
    assert_eq!(s.run(c.stop(&s)), Ok(Stop::Frame));
}
#[test]
fn masked_te_holds_previous_frame() {
    let s = Sim::new(
        Display::new(ModelConfig {
            automatic_te: false,
            stall: None,
        }),
        DMA_BASE,
    );
    let mut cfg = config();
    cfg.timing.trigger = Trigger::Te0;
    let mut c = bind(s.mmio(), cfg).unwrap();
    c.configure(&s).unwrap();
    for (old, new) in [(0, 0x1122), (0x1122, 0x3322)] {
        let win = Window::new(0, Source::Color(0xff00_0000 | new), cfg.timing.bounds());
        c.submit(&s, &Frame::new(&[win])).unwrap();
        assert!(!c.poll(&s).unwrap());
        assert_eq!(
            c.submit(&s, &Frame::new(&[win])),
            Err(Error::Invalid(Invalid::Pending))
        );
        s.with_device(|d, _| {
            assert_eq!(d.sample(20, 20, |_, _, _| 0), old);
            d.te();
            assert_eq!(d.sample(20, 20, |_, _, _| 0), new);
        });
        assert!(c.poll(&s).unwrap());
        let irq = c.irq_handle().take_irq().unwrap();
        assert!(irq.started() && irq.done());
        assert!(c.on_irq(&s, irq).unwrap());
        assert!(!s.irq_asserted());
    }
    assert_eq!(
        probe::query::fences(&s.records())
            .filter(|(_, f)| *f == Fence::DmaWrite)
            .count(),
        2
    );
}
#[test]
fn firmware_and_selectors() {
    let mut cfg = config();
    cfg.engine = Engine::Secondary;
    cfg.timing.output = Output::Dp1;
    let (s, mut c) = world(cfg);
    s.run(c.commit(&s, &Frame::new(&[solid(cfg.timing)])))
        .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(SHARED, DPIF_SEL.at(1, 0x1000)), 2);
        d.set(SHARED, DPIF_CRC_DATA_R.at(1, 0x1000), u32::MAX);
        d.set(SHARED, DPIF_CRC_DATA_G.at(1, 0x1000), 2);
        d.set(SHARED, DPIF_CRC_DATA_B.at(1, 0x1000), 3);
    });
    let mut adopted = exynos_decon::Controller::new(c.into_registers(), cfg).unwrap();
    assert_eq!(adopted.adopt(&s), Ok(1));
    adopted.crc_enable(true).unwrap();
    assert_eq!(adopted.crc(), Ok([u32::MAX, 2, 3]));
    adopted.crc_enable(false).unwrap();
    s.run(adopted.stop(&s)).unwrap();
}
#[test]
fn wb_dual_and_concurrent() {
    for output in [Output::Writeback, Output::Dual1, Output::Dsi0] {
        let mut cfg = config();
        cfg.timing.output = output;
        cfg.capture = output == Output::Dsi0;
        cfg.timing.trigger = Trigger::Software;
        let (s, mut c) = world(cfg);
        s.run(c.commit(&s, &Frame::new(&[solid(cfg.timing)])))
            .unwrap();
        s.with_device(|d, _| match output {
            Output::Writeback => assert_eq!(d.reg(0, DATA_PATH_CON_0), 4),
            Output::Dual1 => {
                assert_eq!(d.reg(0, OF_SPLIT_IDX), 400);
                assert_eq!(d.reg(0, OF_SIZE_1), 400);
                assert_eq!(d.reg(SHARED, DSIMIF_SEL), 1);
                assert_eq!(d.reg(SHARED, DSIMIF_SEL.at(1, 0x1000)), 0);
            }
            _ => {
                assert_eq!(d.reg(0, DATA_PATH_CON_0), 5);
                assert_eq!(d.reg(0, DATA_PATH_CON_1), 0x20);
                assert_eq!(d.reg(0, SRAM_EN_OF_SEC_0.at(4, 4)), 1);
            }
        });
    }
}
#[test]
fn invalid_transaction_is_inert() {
    let cfg = config();
    let (s, mut c) = world(cfg);
    let mut bad = solid(cfg.timing);
    bad.index = 2;
    s.clear_trace();
    assert_eq!(
        c.submit(&s, &Frame::new(&[solid(cfg.timing), bad])),
        Err(Error::Invalid(Invalid::Window))
    );
    assert_eq!(s.records().len(), 0);
    let frame = Frame {
        region: Some(Rect::new(-1, 0, 16, 32)),
        ..Frame::new(&[])
    };
    assert_eq!(c.submit(&s, &frame), Err(Error::Invalid(Invalid::Region)));
    assert_eq!(s.records().len(), 0);
}
#[test]
fn faults_and_recovery() {
    let cfg = config();
    let (s, mut c) = world(cfg);
    let windows = [solid(cfg.timing)];
    let frame = Frame::new(&windows);
    for (fault, expected) in [
        (Stall::Reset, Wait::Reset),
        (Stall::Run, Wait::Run),
        (Stall::Shadow, Wait::Shadow),
    ] {
        s.with_device(|d, _| d.inject(Some(fault)));
        let r = if fault == Stall::Reset {
            s.run(c.reset(&s))
        } else {
            s.run(c.commit(&s, &frame))
        };
        assert!(matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==expected));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|d, _| d.inject(None));
        s.run(c.recover(&s)).unwrap();
    }
    s.run(c.commit(&s, &frame)).unwrap();
    s.with_device(|d, _| d.raise(0, INT_PEND_RESOURCE_CONFLICT));
    assert_eq!(s.run(c.wait_frame(&s)), Err(Error::Device(Fault::Conflict)));
    s.with_device(|d, _| d.inject(Some(Stall::Drain)));
    assert_eq!(s.run(c.stop(&s)), Ok(Stop::Immediate));
    c.configure(&s).unwrap();
    s.run(c.commit(&s, &frame)).unwrap();
    s.with_device(|d, _| d.inject(Some(Stall::Halt)));
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Halt,
            ..
        })
    ));
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
}
#[test]
fn futures() {
    let mut c = bind(ZeroMmio, config()).unwrap();
    let h = NopHal::new();
    let f = Frame::new(&[]);
    let mut cg = gamut(ZeroMmio).unwrap();
    {
        let f = c.reset(&h);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = c.commit(&h, &f);
        hw::testing::assert_send(&f);
        println!("commit {}", size_of_val(&f));
    }
    {
        let f = c.finish(&h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = c.wait_frame(&h);
        hw::testing::assert_send(&f);
        println!("wait_frame {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.recover(&h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
    {
        let f = cg.upload(&h, hw::Segment::default());
        hw::testing::assert_send(&f);
        println!("upload {}", size_of_val(&f));
    }
}

#[test]
fn conflict_preempts_shadow_timeout() {
    let cfg = config();
    let (s, mut c) = world(cfg);
    s.with_device(|d, _| d.inject(Some(Stall::Shadow)));
    c.submit(&s, &Frame::new(&[solid(cfg.timing)])).unwrap();
    s.with_device(|d, _| d.raise(0, INT_PEND_RESOURCE_CONFLICT));
    assert_eq!(s.run(c.finish(&s)), Err(Error::Device(Fault::Conflict)));
    assert_eq!(c.state(), State::Failed);
    assert!(s.irq_asserted());
    assert_eq!(
        c.irq_handle().take_irq().unwrap().extra,
        INT_PEND_RESOURCE_CONFLICT
    );
    assert!(!s.irq_asserted());
}

#[test]
fn interrupted_frame_and_immediate_stop_exclude_late_events() {
    for (fault, cut) in [(Stall::Drain, 1), (Stall::Halt, 52)] {
        for pending in [false, true] {
            let cfg = config();
            let (s, mut c) = world(cfg);
            let windows = [solid(cfg.timing)];
            let frame = Frame::new(&windows);
            s.run(c.commit(&s, &frame)).unwrap();
            if pending {
                c.submit(&s, &frame).unwrap();
            }
            let event = c.irq_handle().take_irq().unwrap();
            assert!(event.done());
            s.with_device(|d, _| d.inject(Some(fault)));
            assert_eq!(s.run_within(hw::time::us(cut), c.stop(&s)), None);
            assert!(!c.on_irq(&s, event).unwrap());
            assert!(c.submit(&s, &frame).is_err());
            assert!(s.run(c.finish(&s)).is_err());
            assert_eq!(c.pending(), pending);
            s.with_device(|d, _| d.inject(None));
            s.run(c.stop(&s)).unwrap();
            assert_eq!(c.state(), State::Stopped);
            assert!(!c.pending());
            assert!(!c.on_irq(&s, event).unwrap());
            c.configure(&s).unwrap();
            s.run(c.commit(&s, &frame)).unwrap();
        }
    }
}
