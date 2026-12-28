//! The v2.10 host with the v7.2 PHY and 3 nm PLL, set up for the panel of the
//! OnePlus 15.
use dsi::{Format, Link, Mode, Traffic, link::Lanes};
use dsi_model::{CLIENT, bus};
use hw::{
    Window,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit, query};
use proptest::prelude::*;
use qcom_dsi::{
    CommandWindow, Config, Controller, Core, Error, Fault, Invalid, PhyState, PllState, State,
    Unsupported, Wait,
    pll::Spread,
    power::{Gates, Index, Power},
    regs::{
        COMMAND_COMPRESSION, COMMAND_COMPRESSION2, COMMAND_MODE_MDP_CTRL, COMMAND_MODE_MDP_CTRL2,
        DMA_SCHEDULE_CTRL2, DSI, HS_TIMER_CTRL, LANE_SWAP_CTRL, STREAM_CTRL, STREAM_TOTAL,
        TRIG_CTRL, VBIF_CTRL,
    },
    v7::{
        self, Drive, Lane, PLL_OFFSET, Phy, Timeouts,
        pll::{Clocks, Pixel},
        regs,
    },
};
use qcom_dsi_model::{
    PhyFault, PhyModelConfig,
    v7::{Link as Board, MISC, PHY, PhyV7Model},
};
use sim::{DMA_BASE, Sim};

const BIT: u32 = 1_363_200_000;
const LANE: Lane = Lane {
    config: [0, 0, 0x0a],
    rx: 3,
};
const CFG: v7::Config = v7::Config {
    pads: Lanes::STRAIGHT,
    count: 4,
    timing: [
        0x00, 0x2c, 0x0c, 0x0c, 0x1d, 0x1a, 0x0c, 0x0c, 0x0b, 0x02, 0x04, 0x00, 0x24, 0x11,
    ],
    lanes: [
        LANE,
        LANE,
        LANE,
        LANE,
        Lane {
            config: [0, 0, 0x8a],
            rx: 0,
        },
    ],
    drive: Drive::Strong,
    bit: BIT,
    timeouts: Timeouts::LINUX,
};
const RATE: Clocks = Clocks {
    bit: BIT,
    bpp: 30,
    lanes: 4,
    spread: Some(Spread {
        frequency: 31_500,
        ppm: 4800,
        center: false,
    }),
};
const PPS: dsc::Config = dsc::Config {
    geometry: dsc::Geometry {
        width: 1272,
        height: 2772,
        slice_width: 636,
        slice_height: 22,
    },
    version: dsc::Version::V1_2,
    profile: dsc::Profile::Deep,
    id: 0,
};
const LINK: Link = Link {
    mode: Mode {
        clock_khz: 627_110,
        hdisplay: 1272,
        hsync_start: 1298,
        hsync_end: 1300,
        htotal: 1326,
        vdisplay: 2772,
        vsync_start: 2830,
        vsync_end: 2832,
        vtotal: 2874,
        interlace: false,
        phsync: false,
        pvsync: false,
        width_mm: 71,
        height_mm: 157,
    },
    channel: dsi_model::CHANNEL,
    lanes: 4,
    format: Format::Rgb888,
    traffic: Traffic::Command,
    continuous: false,
    eot: true,
    compression: Some(PPS),
};
fn host() -> Config {
    Config {
        core: Core::V2_10,
        slices: 2,
        external_te: true,
        source_paced: true,
        ..Config::new(LINK, 0x18, 0x0c)
    }
}
const STATE: Error = Error::Invalid(Invalid::State);
const BUSY: Error = Error::Invalid(Invalid::Busy);

#[test]
fn panel_rate_locks_with_the_dividers_of_linux() {
    let s = Sim::new(PhyV7Model::default(), DMA_BASE);
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    s.go(phy.enable(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::LANE_CTRL0), 0x1f);
        assert_eq!(
            (m.get(regs::LANE_CFG0), m.get(regs::LANE_CFG1)),
            (0x21, 0x84)
        );
        assert_eq!(m.get(regs::GLBL_HSTX_STR_CTRL_0), 0xff);
        assert_eq!(m.get(regs::GLBL_RESCODE_OFFSET_TOP_CTRL), 0x3c);
        assert_eq!(m.get(regs::TIMING_CTRL.at(13, 4)), 0x11);
        assert_eq!(m.get(regs::LN_LPRX_CTRL), 3);
        assert_eq!(m.get(regs::LN_LPRX_CTRL.at(1, 0x80)), 0);
        assert_eq!(m.get(regs::LN_CFG2.at(4, 0x80)), 0x8a);
        assert_eq!(m.get(regs::LN_TX_DCTRL.at(3, 0x80)), 0x46);
    });
    let plan = s.go(phy.lock(&s, &pll, RATE)).unwrap();
    assert_eq!((plan.vco, plan.out, plan.bit), (u64::from(BIT), 0, 1));
    // 35.5 times twice the reference.
    assert_eq!(plan.fixed, 35 << 18 | 1 << 17);
    assert_eq!(
        plan.pixel,
        Pixel {
            source: 0,
            divider: 5,
            ratio: [2, 3]
        }
    );
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::CLK_CFG0), 0x51);
        assert_eq!(m.get(regs::CLK_CFG1), 0x30);
        assert_eq!(m.get(regs::CTRL_3), 4);
        assert_eq!(m.pll(regs::PLL_SSC_CONTROL), 2);
        assert_eq!(m.pll(regs::PLL_CLOCK_INVERTERS_1), 0x20);
        assert_eq!(m.pll(regs::PLL_VCO_CONFIG_1), 8);
        assert_eq!(m.pll(regs::PLL_IFILT), 0x3f);
    });
    phy.resync().unwrap();
    s.with_device(|m, _| assert_eq!(m.get(regs::CLK_CFG1), 0x20));
    let rates = phy.clock_rates(&pll).unwrap();
    assert_eq!(rates, plan.nominal());
    // The generator behind it makes the pixel rate of the whole link.
    assert_eq!(u64::from(rates.pixel) * 2 / 3, u64::from(BIT) * 4 / 30);
    s.go(phy.reset_lanes(&s)).unwrap();
    assert_eq!(s.go(phy.disable(&s)), Err(Error::Device(Fault::Pll)));
    assert_eq!(phy.retime(CFG.timing, BIT), Err(STATE));
    s.go(phy.unlock(&s, &pll)).unwrap();
    s.go(phy.disable(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::CTRL_0), 0);
        assert_eq!(m.get(regs::GLBL_DIGTOP_SPARE10), 0);
    });
    // The rate for 60 Hz.
    phy.retime([3; 14], 1_112_600_000).unwrap();
    s.go(phy.enable(&s)).unwrap();
    assert_eq!(
        s.go(phy.lock(&s, &pll, RATE)),
        Err(Error::Invalid(Invalid::Rate))
    );
    let slow = Clocks {
        bit: 1_112_600_000,
        ..RATE
    };
    s.go(phy.lock(&s, &pll, slow)).unwrap();
}

#[test]
fn failures_leave_the_pll_off_and_can_be_retried() {
    let s = Sim::new(
        PhyV7Model::new(PhyModelConfig {
            ready: false,
            ..PhyModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut phy = Phy::new(s.mmio(), CFG).unwrap();
    let pll = Window::new(s.mmio(), PLL_OFFSET);
    let waited = |r: Result<(), Error>, label| {
        assert!(
            matches!(r, Err(Error::Timeout { waiting_for, .. }) if waiting_for == label),
            "{r:?}"
        );
    };
    waited(s.go(phy.enable(&s)), Wait::Reference);
    assert_eq!(phy.state(), PhyState::Failed);
    s.go(phy.disable(&s)).unwrap();
    s.with_device(|m, _| {
        m.inject(PhyFault::Reference(true));
        m.inject(PhyFault::IgnoreDivider);
        m.inject(PhyFault::Unlock);
    });
    s.go(phy.enable(&s)).unwrap();
    waited(s.go(phy.lock(&s, &pll, RATE)).map(|_| ()), Wait::Lock);
    assert_eq!(phy.pll_state(), PllState::Idle);
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::PLL_CNTRL), 0);
        assert_eq!(m.get(regs::CTRL_0) & 32, 0);
        m.inject(PhyFault::Recover);
        m.inject(PhyFault::IgnoreDivider);
    });
    assert_eq!(
        s.go(phy.lock(&s, &pll, RATE)),
        Err(Error::Device(Fault::Clock))
    );
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.go(phy.lock(&s, &pll, RATE)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::MissReset(4)));
    s.go(phy.reset_lanes(&s)).unwrap();
    s.with_device(|m, _| m.inject(PhyFault::Stuck));
    waited(s.go(phy.ulps(&s, true)), Wait::Ulps);
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.with_device(|m, _| m.inject(PhyFault::IgnoreStop));
    assert_eq!(s.go(phy.unlock(&s, &pll)), Err(Error::Device(Fault::Pll)));
    assert_eq!(phy.pll_state(), PllState::Stopping);
    s.with_device(|m, _| m.inject(PhyFault::Recover));
    s.go(phy.unlock(&s, &pll)).unwrap();
    s.go(phy.disable(&s)).unwrap();
    // A cancelled start is repeated from the vote.
    assert!(s.run_within(us(100), phy.enable(&s)).is_none());
    s.go(phy.enable(&s)).unwrap();
    // And a cancelled lock is unlocked first.
    s.with_device(|m, _| m.inject(PhyFault::Unlock));
    assert!(s.run_within(us(50), phy.lock(&s, &pll, RATE)).is_none());
    assert_eq!(s.go(phy.disable(&s)), Err(Error::Device(Fault::Pll)));
    s.go(phy.unlock(&s, &pll)).unwrap();
    s.go(phy.disable(&s)).unwrap();
}

#[test]
fn compressed_command_stream() {
    let s = Sim::new(Board::new(bus()), DMA_BASE);
    let mut c = Controller::with_dma(s.mmio(), host(), s.alloc(256, 8), s.clone()).unwrap();
    s.go(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.go(CLIENT.pps(&mut c, &s, &PPS.pack().unwrap())).unwrap();
    s.with_device(|b, _| {
        let h = &b.host;
        // Two slices in one packet, six bytes per clock, ten bits.
        assert_eq!(h.get(STREAM_CTRL), 1273 << 16 | 0x39);
        assert_eq!(h.get(STREAM_TOTAL), 0x0ad4_00d4);
        assert_eq!(h.get(COMMAND_COMPRESSION), 0x3901);
        assert_eq!(h.get(COMMAND_COMPRESSION2), 636);
        assert_eq!(h.get(COMMAND_MODE_MDP_CTRL), 9);
        assert_eq!(h.get(COMMAND_MODE_MDP_CTRL2), 0x11_0000);
        assert_eq!(h.get(HS_TIMER_CTRL), 0x4_9c3c);
        assert_eq!(h.get(TRIG_CTRL), 0x8000_0004);
        assert_eq!(h.get(VBIF_CTRL), 7);
        assert_eq!(h.get(LANE_SWAP_CTRL), 0);
    });
    c.set_command_window(Some(CommandWindow { line: 1, lines: 10 }));
    s.go(CLIENT.brightness(&mut c, &s, 5)).unwrap();
    s.with_device(|b, _| assert_eq!(b.host.windows, 0));
    c.stream(&s, true).unwrap();
    // The display processor starts frames by itself.
    assert_eq!(c.frame(), Err(STATE));
    let from = s.trace().len();
    s.go(CLIENT.brightness(&mut c, &s, 6)).unwrap();
    let trace = s.trace();
    let writes = |r: usize| {
        query::writes(&trace[from..], r)
            .map(|(_, v)| v)
            .collect::<Vec<_>>()
    };
    assert_eq!(writes(DMA_SCHEDULE_CTRL2.offset), [0x000a_0ad5, 0]);
    assert_eq!(writes(TRIG_CTRL.offset), [0x8000_000c, 0x8000_0004]);
    s.with_device(|b, _| assert_eq!(b.host.windows, 1));
    c.set_command_window(None);
    s.go(CLIENT.brightness(&mut c, &s, 7)).unwrap();
    s.with_device(|b, _| assert_eq!(b.host.windows, 1));

    // The wide bus is only known for command streams.
    let mut video = host();
    video.link.traffic = Traffic::Burst;
    assert_eq!(
        Controller::new(s.mmio(), video).err(),
        Some(Error::Unsupported(Unsupported::Compression))
    );
}

fn session(plan: &Removal, whole: bool) -> (Sim<Board>, Result<(), Error>) {
    let s = Sim::new(Board::new(bus()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut host = Controller::new(&m, host())?;
            let mut phy = Phy::new(Window::new(&m, PHY), CFG)?;
            let pll = Window::new(&m, PHY + PLL_OFFSET);
            let mut power = Power::new(Window::new(&m, MISC), Index::Dsi0);
            host.stop(&s).await?;
            phy.enable(&s).await?;
            phy.reset_lanes(&s).await?;
            phy.lock(&s, &pll, RATE).await?;
            phy.resync()?;
            host.start(&s)?;
            host.set_command_window(Some(CommandWindow { line: 1, lines: 10 }));
            host.stream(&s, true)?;
            CLIENT.brightness(&mut host, &s, 9).await?;
            host.stream(&s, false)?;
            power.gates(&s, Gates::LINUX)?;
            host.suspend(&s, &mut phy, &mut power).await?;
            phy.unlock(&s, &pll).await?;
            host.collapse(&s, &mut phy, &mut power)?;
            phy.settle_ulps(&s).await?;
            let kept = s.with_device(|d, _| d.collapse());
            assert!(kept || !whole);
            host.restore(&s, &mut phy, &mut power).await?;
            phy.lock(&s, &pll, RATE).await?;
            host.resume(&s, &mut phy, &mut power).await?;
            assert!(!s.with_device(|d, _| d.phy.early() || d.phy.clamped()));
            host.stop(&s).await?;
            phy.unlock(&s, &pll).await?;
            phy.disable(&s).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = session(&plan, true);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, DSI).count(), 0);
    assert_eq!(audit::sync(&trace, DSI).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match session(&removal, false).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn collapse_needs_the_unvote_interval_and_a_masked_reset() {
    let s = Sim::new(Board::new(bus()), DMA_BASE);
    let mut host = Controller::new(s.mmio(), host()).unwrap();
    let mut phy = Phy::new(Window::new(s.mmio(), PHY), CFG).unwrap();
    let pll = Window::new(s.mmio(), PHY + PLL_OFFSET);
    let mut power = Power::new(Window::new(s.mmio(), MISC), Index::Dsi0);
    s.go(host.stop(&s)).unwrap();
    s.go(phy.enable(&s)).unwrap();
    s.go(phy.lock(&s, &pll, RATE)).unwrap();
    phy.resync().unwrap();
    host.start(&s).unwrap();
    s.go(host.suspend(&s, &mut phy, &mut power)).unwrap();
    assert!(!s.with_device(|b, _| b.collapse()));
    // Not with the PLL on.
    assert_eq!(host.collapse(&s, &mut phy, &mut power), Err(STATE));
    s.go(phy.unlock(&s, &pll)).unwrap();
    host.collapse(&s, &mut phy, &mut power).unwrap();
    assert_eq!(phy.state(), PhyState::Clamped);
    let start = s.now();
    s.go(phy.settle_ulps(&s)).unwrap();
    assert_eq!(s.now().since(start), us(2));
    assert_eq!(s.go(phy.disable(&s)), Err(BUSY));
    assert!(s.with_device(|b, _| b.collapse()));
    // Give up the link instead of using it again.
    s.go(host.abort_sleep(&s, &mut phy, &mut power)).unwrap();
    assert_eq!(host.state(), State::Stopped);
    s.go(phy.unlock(&s, &pll)).unwrap();
    s.go(phy.disable(&s)).unwrap();
}

#[test]
fn rejected_settings() {
    let m = hw::testing::ZeroMmio;
    let mut cfg = CFG;
    cfg.count = 5;
    assert_eq!(Phy::new(m, cfg).err(), Some(Error::Invalid(Invalid::Link)));
    cfg = CFG;
    cfg.timeouts.common.lock.poll = us(0);
    assert_eq!(
        Phy::new(m, cfg).err(),
        Some(Error::Invalid(Invalid::Timing))
    );
    for (bit, bpp, lanes) in [
        (27_000_000, 24, 4),
        (BIT + 4, 24, 4),
        (BIT, 0, 4),
        (BIT, 12, 4),
        (BIT, 24, 0),
    ] {
        let clocks = Clocks {
            bit,
            bpp,
            lanes,
            spread: None,
        };
        assert_eq!(clocks.plan(), Err(Error::Invalid(Invalid::Rate)));
    }
}

proptest! {
    #[test]
    fn plans(bit in 0..u32::MAX / 8, bpp in prop::sample::select(vec![16u8, 18, 24, 30]), lanes in 1..=4u8, center: bool) {
        let clocks = Clocks {
            bit: bit * 8,
            bpp,
            lanes,
            spread: Some(Spread { frequency: 31_500, ppm: 4800, center }),
        };
        if let Ok(p) = clocks.plan() {
            prop_assert!((599_940_000..=5_000_000_000).contains(&p.vco));
            let r = p.nominal();
            prop_assert_eq!(r.bit, clocks.bit);
            // At most one hertz lost in each division.
            let pixel = u64::from(r.pixel) * u64::from(p.pixel.ratio[0]) / u64::from(p.pixel.ratio[1]);
            let want = u64::from(clocks.bit) * u64::from(lanes) / u64::from(bpp);
            prop_assert!(pixel.abs_diff(want) <= 2, "{} {}", pixel, want);
        }
    }
}

#[test]
fn futures() {
    use hw::testing::{ZeroMmio, assert_send};
    let h = &hw::NopHal;
    let mut host = Controller::new(ZeroMmio, host()).unwrap();
    let mut phy = Phy::new(ZeroMmio, CFG).unwrap();
    let mut power = Power::new(ZeroMmio, Index::Dsi0);
    macro_rules! sizes {
        ($($name:literal $f:expr;)+) => {$({
            let f = $f;
            assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        })+};
    }
    sizes! {
        "enable" phy.enable(h);
        "lock" phy.lock(h, &ZeroMmio, RATE);
        "unlock" phy.unlock(h, &ZeroMmio);
        "ulps" phy.ulps(h, true);
        "disable" phy.disable(h);
        "suspend" host.suspend(h, &mut phy, &mut power);
        "restore" host.restore(h, &mut phy, &mut power);
        "resume" host.resume(h, &mut phy, &mut power);
    }
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
