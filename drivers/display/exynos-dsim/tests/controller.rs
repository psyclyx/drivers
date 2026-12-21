//! Complete host and panel transactions over four apertures.
mod common;
use common::{config, host};
use dsi::{Client, Dsi, Flags, Traffic, ty};
use dsi_model::{CHANNEL, CLIENT, Panel};
use exynos_dsim::{
    Clock, Ddi, Dither, Error, Fault, Instance, Invalid, State, Unsupported, Wait,
    ctrl::Pattern,
    io::Submit,
    regs::{
        CLK_CTRL, CMD_CONFIG, CONFIG, CPRS_CTRL, DISP_DPU_MIPI_PHY_CON, FRAME_DONE, GNR_CON0,
        GO_ENABLE, INTSRC, NONCONT, PHY_READY, PLL_CON, PLL_EN, PLL_STAT0, RESOL, RX_DONE, RX_TE,
        SWRST, THRESHOLD, TIME_CON1, UNDER_RUN, VERSION,
    },
};
use exynos_dsim_model::{Host, ModelConfig, SYS, Stall, bind};
use hw::{Mmio, NopHal, testing::ZeroMmio};
use sim::{DMA_BASE, Sim};
const HELD: Client = Client {
    channel: CHANNEL,
    flags: Flags {
        last: false,
        ..Flags::LP
    },
};
#[test]
fn link_and_firmware_handoff() {
    let mut cfg = config();
    cfg.instance = Instance::Secondary;
    cfg.invert = 0x0a;
    cfg.swap_clk = true;
    let sim = Sim::new(Host::default(), DMA_BASE);
    let m = sim.mmio();
    let mut ctrl = bind(m.clone(), cfg).unwrap();
    assert_eq!(ctrl.state(), State::Attached);
    assert_eq!(sim.records().len(), 0);
    sim.run(ctrl.configure(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Ready);
    assert_eq!(m.read32(SYS + DISP_DPU_MIPI_PHY_CON.offset) & 3, 2);
    sim.with_device(|dev, _| {
        assert_eq!(dev.phy(PLL_CON) & PLL_EN, PLL_EN);
        assert_eq!(dev.phy(PLL_STAT0), 1);
        assert_eq!(dev.phy(TIME_CON1), 0x1536);
        for i in 0..5 {
            assert_eq!(dev.phy(GNR_CON0.at(i, 0x100)) & PHY_READY, PHY_READY);
        }
        assert_eq!(dev.reg(CONFIG) & 31, 31);
        assert_eq!(dev.reg(CLK_CTRL) & NONCONT, 0);
        assert_eq!(dev.reg(RESOL), 480 << 16 | 0x320);
    });
    sim.run(ctrl.start(&sim)).unwrap();
    let mut adopted = bind(m, cfg).unwrap();
    assert_eq!(
        sim.run(adopted.configure(&sim)),
        Err(Error::Invalid(Invalid::Busy))
    );
    sim.with_device(|d, _| d.set(RESOL, 0));
    assert_eq!(adopted.adopt(&sim), Err(Error::Device(Fault::Handoff)));
    sim.with_device(|d, _| d.set(RESOL, 480 << 16 | 0x320));
    adopted.adopt(&sim).unwrap();
    assert_eq!(adopted.state(), State::Running);
    sim.run(adopted.stop(&sim)).unwrap();
    sim.with_device(|d, _| {
        assert_eq!(d.phy(PLL_STAT0), 0);
        assert_eq!(d.reg(SWRST), 0);
    });
}
#[test]
fn packet_go_bta_and_irq_ownership() {
    let (s, mut c) = host(config());
    c.interrupts(true).unwrap();
    let irq = c.irq_handle();
    s.run(HELD.write(&mut c, &s, &[0x11])).unwrap();
    s.run(HELD.write(&mut c, &s, &[0x51, 0x21, 0xff])).unwrap();
    assert_eq!(c.pending(), (2, 4));
    s.with_device(|m, _| {
        assert_eq!(m.link.bus.log.len(), 0);
        assert_eq!(m.reg(CMD_CONFIG) & GO_ENABLE, GO_ENABLE);
    });
    assert_eq!(s.run(c.suspend(&s)), Err(Error::Invalid(Invalid::Busy)));
    s.run(CLIENT.write(&mut c, &s, &[0x29])).unwrap();
    s.with_device(|m, _| {
        let log = &m.link.bus.log;
        assert_eq!(log.len(), 3);
        assert!(!log[0].flags.last);
        assert!(log[2].flags.last);
    });
    let mut buf = [0; 2];
    assert_eq!(
        c.submit(CLIENT.message(ty::DCS_READ, &[0x52]), 2),
        Ok(Submit::Started)
    );
    s.with_device(|m, _| m.raise(FRAME_DONE | RX_TE | UNDER_RUN));
    assert!(s.irq_asserted());
    let event = irq.take_irq().unwrap();
    assert!(event.done && event.te && event.underrun && !event.video);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| assert_eq!(m.reg(INTSRC) & RX_DONE, RX_DONE));
    assert_eq!(c.poll(&mut [0; 1]), Err(Error::Invalid(Invalid::Length)));
    assert_eq!(c.poll(&mut buf), Ok(Some(2)));
    assert_eq!(buf, [0x21, 0xff]);
    let ack = Client {
        channel: CHANNEL,
        flags: Flags {
            ack: true,
            ..Flags::HS
        },
    };
    s.run(ack.write(&mut c, &s, &[0x28])).unwrap();
    s.with_device(|d, _| {
        let l = d.link.bus.log.last().unwrap();
        assert!(l.flags.ack && !l.flags.lp);
    });
}
#[test]
fn payload_boundaries_and_flush_before_read() {
    let (s, mut c) = host(config());
    s.run(HELD.generic(&mut c, &s, &[1; 1500])).unwrap();
    s.run(HELD.generic(&mut c, &s, &[2; 625])).unwrap();
    assert_eq!(c.pending(), (1, 628));
    s.run(CLIENT.read(&mut c, &s, 0x0a, &mut [0])).unwrap();
    assert_eq!(c.pending(), (0, 0));
    s.run(CLIENT.generic(&mut c, &s, &[0xff; 2048])).unwrap();
    assert_eq!(
        s.run(CLIENT.generic(&mut c, &s, &[0; 2049])),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(
        s.run(CLIENT.read(&mut c, &s, 1, &mut [0; 253])),
        Err(Error::Invalid(Invalid::Length))
    );
    let expected = (0u8..252)
        .map(|i| if i < 4 { 255 } else { i })
        .collect::<Vec<_>>();
    s.with_device(|m, _| {
        m.link
            .bus
            .target::<Panel>(CHANNEL)
            .unwrap()
            .replies
            .insert(0x54, expected.clone());
    });
    let mut reply = [0; 252];
    assert_eq!(s.run(CLIENT.read(&mut c, &s, 0x54, &mut reply)), Ok(252));
    assert_eq!(reply.as_slice(), expected);
    for _ in 0..32 {
        s.run(HELD.write(&mut c, &s, &[0x29])).unwrap();
    }
    assert_eq!(c.pending(), (0, 0));
}
#[test]
fn malformed_responses_do_not_overwrite_the_destination() {
    let (s, mut c) = host(config());
    for (words, error) in [
        (vec![0x0010_0002], Fault::Response(dsi::Error::Ack(0x1000))),
        (vec![0x41], Fault::Response(dsi::Error::Channel)),
        (vec![0x031c], Fault::Fifo),
        (vec![0x0121, 0], Fault::Fifo),
        (vec![0x0921 | 0x40], Fault::Response(dsi::Error::Channel)),
    ] {
        s.with_device(|m, _| m.next_rx = Some(words));
        let mut dst = [0; 2];
        assert_eq!(
            s.run(CLIENT.read(&mut c, &s, 1, &mut dst)),
            Err(Error::Device(error))
        );
        assert_eq!(c.state(), State::Failed);
        s.run(c.recover(&s)).unwrap();
    }
    s.run(CLIENT.write(&mut c, &s, &[0x29])).unwrap();
}
#[test]
fn phy_and_packet_timeouts() {
    for (what, label) in [
        (Stall::Pll, Wait::Pll),
        (Stall::Lane, Wait::Lane),
        (Stall::Reset, Wait::Reset),
        (Stall::Clock, Wait::HighSpeed),
    ] {
        let s = Sim::new(Host::default(), DMA_BASE);
        let mut c = bind(s.mmio(), config()).unwrap();
        s.with_device(|m, _| m.inject(Some(what)));
        let r = s.run(async {
            c.configure(&s).await?;
            c.start(&s).await
        });
        assert!(matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==label));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.inject(None));
        s.run(c.stop(&s)).unwrap();
    }
    let (s, mut c) = host(config());
    s.with_device(|m, _| m.inject(Some(Stall::Tx)));
    assert!(matches!(
        s.run(CLIENT.write(&mut c, &s, &[0x11])),
        Err(Error::Timeout {
            waiting_for: Wait::Tx,
            ..
        })
    ));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.inject(Some(Stall::Rx)));
    assert!(matches!(
        s.run(CLIENT.read(&mut c, &s, 0x0a, &mut [0])),
        Err(Error::Timeout {
            waiting_for: Wait::Rx,
            ..
        })
    ));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.inject(Some(Stall::Ulps)));
    assert!(matches!(
        s.run(c.suspend(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Ulps,
            ..
        })
    ));
}
#[test]
fn ulps_hop_and_restart() {
    for ddi in [Ddi::Normal, Ddi::Samsung] {
        let mut cfg = config();
        cfg.ddi = ddi;
        cfg.pll_sleep = true;
        let (s, mut c) = host(cfg);
        let hop = Clock::calculate(24_576_000, 1369, 20).unwrap();
        c.hop(hop).unwrap();
        assert_eq!(
            c.submit(CLIENT.command(&[0x11]), 0),
            Err(Error::Invalid(Invalid::Busy))
        );
        c.finish_hop().unwrap();
        assert_eq!(c.config().clock, hop);
        let restart = Clock::calculate(24_576_000, 1288, 20).unwrap();
        assert_eq!(
            c.hop(restart),
            Err(Error::Unsupported(Unsupported::Hopping))
        );
        s.run(c.reclock(&s, restart)).unwrap();
        s.run(c.suspend(&s)).unwrap();
        assert_eq!(c.state(), State::Ulps);
        s.run(c.resume(&s)).unwrap();
        assert_eq!(c.state(), State::Running);
        s.run(CLIENT.write(&mut c, &s, &[0x29])).unwrap();
        c.pattern(Some(Pattern::ColorBar)).unwrap();
        c.pattern(None).unwrap();
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn compressed_partial_window_and_mode_change() {
    let mut cfg = config();
    let link = &mut cfg.mode.link;
    link.traffic = Traffic::Command;
    link.continuous = false;
    link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 24,
        },
        id: 0,
        version: dsc::Version::V1_2,
        profile: dsc::Profile::PreScr,
    });
    cfg.clock.dither = Some(Dither {
        mfr: 2,
        mrr: 3,
        filter: 1,
        icp: 2,
        afc_disable: false,
        extafc: 1,
        fsel: true,
        rsel: 1,
        feed: false,
        mask_output: false,
    });
    let (s, mut c) = host(cfg);
    assert_eq!(c.timing().threshold, 272);
    assert_eq!(c.timing().transfers, 480);
    let pps = cfg.mode.link.compression.unwrap().pack().unwrap();
    s.run(CLIENT.pps(&mut c, &s, &pps)).unwrap();
    assert_eq!(c.window(300, 240), Err(Error::Invalid(Invalid::Timing)));
    c.window(400, 240).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(CPRS_CTRL), 9);
        assert_eq!(m.reg(THRESHOLD), 136);
        assert_eq!(m.reg(RESOL), 240 << 16 | 0x88);
    });
    let mut next = cfg.mode;
    next.link.mode.clock_khz *= 2;
    c.mode_set(next).unwrap();
    assert_ne!(
        c.timing().te[1],
        exynos_dsim::Timing::calculate(cfg.mode, 1368).unwrap().te[1]
    );
    s.with_device(|m, _| assert_eq!(m.reg(RESOL), 480 << 16 | 0x110));
}
#[test]
fn invalid_config_and_removal() {
    let mut cfg = config();
    let initial = ModelConfig {
        version: 0x3000,
        stall: Some(Stall::Clock),
    };
    let sim = Sim::new(Host::with_config(dsi_model::bus(), initial), DMA_BASE);
    cfg.clock.pll.p = 0;
    assert!(matches!(
        bind(sim.mmio(), cfg),
        Err(Error::Invalid(Invalid::Pll))
    ));
    cfg = config();
    cfg.mode.link.lanes = 0;
    assert!(matches!(
        bind(sim.mmio(), cfg),
        Err(Error::Invalid(Invalid::Timing))
    ));
    sim.with_device(|d, _| {
        d.inject(None);
        assert_eq!(d.config(), &initial);
        assert_eq!(d.reg(VERSION), initial.version);
    });
    let mut c = bind(sim.mmio(), config()).unwrap();
    assert_eq!(
        sim.run(c.configure(&sim)),
        Err(Error::Unsupported(Unsupported::Version(0x3000)))
    );
    sim.with_device(|d, _| d.vanish());
    assert_eq!(c.version(), Err(Error::Gone));
}
#[test]
fn futures() {
    let mut c = bind(&ZeroMmio, config()).unwrap();
    let h = NopHal::new();
    let mut bytes = [0; 2];
    {
        let f = c.configure(&h);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.transfer(&h, CLIENT.message(ty::DCS_READ, &[0x52]), &mut bytes);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&h);
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.reclock(&h, config().clock);
        hw::testing::assert_send(&f);
        println!("reclock {}", size_of_val(&f));
    }
    {
        let f = c.recover(&h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn cancelled_link_transitions_block_transfers_until_shutdown() {
    use hw::time::us;
    for fault in [Stall::Reset, Stall::Ulps, Stall::Clock] {
        let cfg = config();
        let s = Sim::new(Host::default(), DMA_BASE);
        let mut c = bind(s.mmio(), cfg).unwrap();
        s.run(c.configure(&s)).unwrap();
        if fault != Stall::Clock {
            s.run(c.start(&s)).unwrap();
        }
        s.with_device(|m, _| m.inject(Some(fault)));
        let result = match fault {
            Stall::Reset => s.run_within(us(3), c.stop(&s)),
            Stall::Ulps => s.run_within(us(3), c.suspend(&s)),
            Stall::Clock => s.run_within(us(3), c.start(&s)),
            _ => unreachable!(),
        };
        assert_eq!(result, None);
        assert_eq!(
            c.submit(CLIENT.command(&[0x11]), 0),
            Err(Error::Invalid(Invalid::State)),
            "{fault:?}"
        );
        assert!(c.mode_set(cfg.mode).is_err());
        assert!(c.interrupts(true).is_err());
        s.with_device(|m, _| m.inject(None));
        s.run(c.stop(&s)).unwrap();
        s.run(c.configure(&s)).unwrap();
        s.run(c.start(&s)).unwrap();
        s.run(CLIENT.write(&mut c, &s, &[0x11])).unwrap();
    }
}

#[test]
fn normal_stop_keeps_running_video_clocked_until_idle() {
    use exynos_dsim::regs::{INTMSK, IRQ_MASK, TX_HS};
    let (s, mut c) = host(config());
    c.interrupts(true).unwrap();
    s.with_device(|m, _| m.inject(Some(Stall::Idle)));
    assert_eq!(s.run_within(hw::time::us(3), c.stop(&s)), None);
    s.with_device(|m, _| {
        assert_eq!(m.reg(CLK_CTRL) & TX_HS, TX_HS);
        assert_eq!(m.reg(INTMSK) & IRQ_MASK, 0);
        m.inject(None);
    });
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn interrupt_recovery_does_not_publish_a_cancelled_function_reset() {
    let (s, mut c) = host(config());
    c.interrupts(true).unwrap();
    s.run(HELD.write(&mut c, &s, &[0x11])).unwrap();
    s.with_device(|m, _| m.inject(Some(Stall::Reset)));
    assert_eq!(s.run_within(hw::time::us(3), c.recover(&s)), None);
    assert_eq!(
        c.submit(CLIENT.command(&[0x29]), 0),
        Err(Error::Invalid(Invalid::State))
    );
    s.with_device(|m, _| m.inject(None));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.link.bus.log.len(), 0);
        m.raise(FRAME_DONE);
    });
    assert!(s.irq_asserted());
    assert!(c.irq_handle().take_irq().unwrap().done);
}

#[test]
fn interrupted_ulps_exit_honors_mark_time_before_powerdown() {
    for ddi in [Ddi::Normal, Ddi::Samsung] {
        let mut cfg = config();
        cfg.ddi = ddi;
        let (s, mut c) = host(cfg);
        c.interrupts(true).unwrap();
        s.run(c.suspend(&s)).unwrap();
        assert_eq!(c.state(), State::Ulps);
        let start = s.now();
        assert_eq!(s.run_within(hw::time::us(4), c.resume(&s)), None);
        s.run(c.stop(&s)).unwrap();
        let min = if ddi == Ddi::Samsung {
            cfg.timeouts.samsung_wake
        } else {
            cfg.timeouts.wake
        };
        assert!(s.now().since(start) >= min);
        s.run(c.configure(&s)).unwrap();
        s.run(c.start(&s)).unwrap();
        s.with_device(|d, _| d.raise(RX_TE));
        assert!(s.irq_asserted());
    }
}

#[test]
fn stopped_after_cancelled_ulps_does_not_leave_sleeping_lanes_on_restart() {
    use exynos_dsim::regs::{DPHY_STATUS, ULPS_CLK, ULPS_DATA};
    for ddi in [Ddi::Normal, Ddi::Samsung] {
        let mut cfg = config();
        cfg.ddi = ddi;
        let (s, mut c) = host(cfg);
        s.with_device(|m, _| m.inject(Some(Stall::Idle)));
        assert_eq!(s.run_within(hw::time::us(4), c.suspend(&s)), None);
        s.with_device(|d, _| {
            assert_ne!(d.reg(DPHY_STATUS) & ULPS_CLK, 0);
            d.inject(None);
        });
        s.run(c.stop(&s)).unwrap();
        s.run(c.configure(&s)).unwrap();
        s.run(c.start(&s)).unwrap();
        s.with_device(|d, _| assert_eq!(d.reg(DPHY_STATUS) & (ULPS_CLK | ULPS_DATA), 0));
    }
}

#[test]
fn suspended_interrupt_policy_applies_only_after_ready() {
    let (s, mut c) = host(config());
    for enable in [true, false] {
        s.run(c.suspend(&s)).unwrap();
        let n = s.records().len();
        c.interrupts(enable).unwrap();
        assert_eq!(s.records().len(), n);
        s.run(c.resume(&s)).unwrap();
        s.with_device(|m, _| m.raise(FRAME_DONE));
        assert_eq!(s.irq_asserted(), enable);
        assert!(c.irq_handle().take_irq().unwrap().done);
        assert!(!s.irq_asserted());
    }
}
