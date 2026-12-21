//! Single-link scanout from panel bias and LP11 through ESD recovery.
mod common;
#[path = "stack/handoff.rs"]
mod handoff;
use common::{ARB, PAD, model, power};
use dsi::{Link, ty};
use dsi_model::{CHANNEL, LINK};
use hw::{Window, time::ms};
use mdss_panel::{
    Cabc, Controller, Error, Fault, Invalid,
    backlight::{Curve, Point, Scale},
    power::{Retention, State},
};
use mdss_panel_model::{Chip, Glass, bus, config, hs, lp};
use qcom_dsi::{
    Config as HostConfig, Controller as Dsi, Phy, PhyConfig,
    phy::Lane,
    pll::Clocks,
    regs::{DMA_CMD_LENGTH, DMA_SCHEDULE_CTRL, VIDEO_COMPRESSION},
};
use qcom_dsi_model::{Host, PLL_OFFSET, PhyModel};
use qcom_sde::{
    Frame,
    color::{Hsic, Profile},
    regs::DSC_ENC,
};
use qcom_sde_model::{Display, bind};
use qcom_spmi_model::windows;
use qpnp::{Pin, pins::Mode};
use sim::{DMA_BASE, Sim};

const SELECT: [u8; 11] = [0x39, 1, 0, 0, 0, 0, 4, 255, 0x78, 7, 0];
const RESTORE: [u8; 11] = [0x39, 1, 0, 0, 0, 0, 4, 255, 0x78, 7, 11];
const DSC: dsc::Config = dsc::Config {
    geometry: dsc::Geometry {
        width: 800,
        height: 480,
        slice_width: 400,
        slice_height: 40,
    },
    version: dsc::Version::V1_1,
    profile: dsc::Profile::Rgb444,
    id: 0,
};
const BASE: Link = Link {
    mode: dsi::Mode {
        clock_khz: (LINK.mode.htotal as u32 * 526 * 90) / 1000,
        vtotal: 526,
        vsync_start: LINK.mode.vsync_start + 1,
        vsync_end: LINK.mode.vsync_end + 1,
        ..LINK.mode
    },
    compression: Some(DSC),
    ..LINK
};
const HOST: HostConfig = HostConfig::new(BASE, 12, 8);
fn lane_config() -> PhyConfig {
    PhyConfig {
        pads: HOST.pads,
        count: BASE.lanes,
        lanes: [Lane::default(); 5],
        timing: [5; 12],
        external: false,
        timeouts: qcom_dsi::PhyTimeouts::LINUX,
    }
}

fn compare_scan(host: &Sim<Host>, display: &Sim<Display>, timing: qcom_sde::Timing) {
    host.with_device(|d, _| {
        let line = 1 + (d.active_total() & 0xffff);
        let height = 1 + (d.active_total() >> 16);
        assert_eq!(line, timing.horizontal >> 16);
        assert_eq!(line * height, timing.period);
        assert_eq!(d.get(VIDEO_COMPRESSION) >> 16, 400);
        let glass = d.link.bus.target::<Glass>(CHANNEL).unwrap();
        assert_eq!(glass.panel.pps, Some(DSC.pack().unwrap()));
        assert!(glass.panel.display && !glass.panel.sleeping);
    });
    display.with_device(|d, _| assert_ne!(d.active(DSC_ENC), 0));
}

#[test]
fn preflight_and_failed_upload() {
    let host = Sim::new(Host::new(bus(Chip::Nt36672c)), DMA_BASE);
    let mut dsi = Dsi::new(host.mmio(), HOST).unwrap();
    host.run(dsi.stop(&host)).unwrap();
    dsi.start(&host).unwrap();
    let cfg = config();
    let mut c = Controller::new(&cfg).unwrap();
    c.prepared(&host);
    let bad = Link { lanes: 0, ..BASE };
    assert_eq!(
        host.run(c.enable_link(&mut dsi, &host, &bad)),
        Err(Error::Invalid(Invalid::Link))
    );
    host.with_device(|d, _| assert_eq!(d.link.bus.log.len(), 0));
    // This FIFO-only adapter cannot carry a PPS. The panel must be reset.
    assert_eq!(
        host.run(c.enable_link(&mut dsi, &host, &BASE)),
        Err(Error::Device(Fault::Bus(hw::Kind::Unsupported)))
    );
    assert_eq!(c.state(), mdss_panel::State::Failed);
    assert_eq!(
        host.run(c.post_enable(&mut dsi, &host)),
        Err(Error::Invalid(Invalid::State))
    );
}

#[test]
fn bias_lp11_video_retention_and_esd() {
    let pmic = Sim::new(model(), DMA_BASE);
    let registers = pmic.mmio();
    let mut spmi = qcom_spmi::Controller::new(windows(&registers), ARB);
    spmi.start(&pmic).unwrap();
    let mut reset = pmic
        .run(Pin::probe(&mut spmi, &pmic, qpnp_model::BANK, 2))
        .unwrap();
    pmic.run(reset.configure(&mut spmi, &pmic, Mode::Output(false), PAD))
        .unwrap();
    let mut rails = [qcom_lcdb::Controller::new(qcom_lcdb_model::CONFIG).unwrap()];
    pmic.run(rails[0].start(&mut spmi, &pmic)).unwrap();
    let mut light = qcom_wled::Controller::new(qcom_wled::Config {
        source: qcom_wled::Source::Cabc1,
        ..qcom_wled_model::CONFIG
    })
    .unwrap();
    pmic.run(light.start(&mut spmi, &pmic)).unwrap();
    let mut p = power();
    let lane = Sim::new(PhyModel::default(), DMA_BASE);
    let pll = Window::new(lane.mmio(), PLL_OFFSET);
    let mut phy = Phy::new(lane.mmio(), lane_config()).unwrap();
    let host = Sim::new(Host::new(bus(Chip::Ili7807s)), DMA_BASE);
    let display = Sim::new(Display::default(), DMA_BASE);
    let mut cfg = config();
    cfg.before = hs(&SELECT);
    cfg.cabc[1] = lp(&[
        0x39, 0, 0, 0, 0, 0, 4, 255, 0x78, 7, 0, 0x29, 0, 0, 0, 0, 0, 2, 0x53, 0x2c, 0x29, 1, 0, 0,
        0, 0, 2, 0x55, 1,
    ]);
    cfg.pre_off = hs(&SELECT);
    cfg.read_on = hs(&SELECT);
    cfg.read_off = hs(&RESTORE);
    cfg.pps_delay = ms(3);
    cfg.off_delay = ms(2);
    let mut panel = Controller::new(&cfg).unwrap();

    for (cycle, retention) in [Retention::Keep, Retention::Off, Retention::Off]
        .into_iter()
        .enumerate()
    {
        let fault = cycle == 1;
        let start = pmic.now();
        pmic.run(p.pre_prepare(&mut rails, &mut reset, &mut spmi, &pmic))
            .unwrap();
        assert_eq!(rails[0].state(), qcom_lcdb::State::Active);
        if fault {
            assert_eq!(pmic.now().since(start), ms(3));
            assert!(!pmic.run(reset.get(&mut spmi, &pmic)).unwrap());
        }

        let mut dsi = Dsi::with_dma(host.mmio(), HOST, host.alloc(256, 8), host.clone()).unwrap();
        host.run(dsi.stop(&host)).unwrap();
        host.run(dsi.reset_phy(&host)).unwrap();
        lane.run(phy.enable(&lane)).unwrap();
        let rates = Clocks::video(&BASE, None).unwrap();
        lane.run(phy.lock(&lane, &pll, rates)).unwrap();
        dsi.start(&host).unwrap();
        pmic.run(p.prepare(&mut panel, &mut reset, &mut spmi, &pmic))
            .unwrap();
        assert!(pmic.run(reset.get(&mut spmi, &pmic)).unwrap());
        let start = host.now();
        host.run(panel.enable_link(&mut dsi, &host, &BASE)).unwrap();
        assert!(host.now().since(start) >= ms(8));
        host.with_device(|d, _| {
            let pps = d.link.bus.log.last().unwrap();
            assert_eq!(pps.kind, ty::PPS);
            assert!(pps.flags.lp && pps.flags.last);
        });

        let mut source = bind(display.mmio(), qcom_sde::Config::new(BASE, 1)).unwrap();
        display.run(source.reset(&display)).unwrap();
        source.configure(&display).unwrap();
        let color = Profile {
            hsic: Hsic {
                hue: 7,
                ..Hsic::default()
            },
            ..Profile::default()
        };
        source
            .submit_color(&display, &Frame::BLACK, &color)
            .unwrap();
        dsi.stream(&host, true).unwrap();
        display.run(source.finish(&display)).unwrap();
        host.run(panel.post_enable(&mut dsi, &host)).unwrap();
        compare_scan(&host, &display, source.timing());
        let curve = Curve {
            normal: Point {
                brightness: 2500,
                level: 3000,
            },
            peak: Point {
                brightness: 3500,
                level: 4000,
            },
        };
        let start = pmic.now();
        let level = pmic
            .run(panel.prepare_level(
                &pmic,
                3000,
                curve,
                Scale {
                    thermal: 0,
                    ..Scale::FULL
                },
            ))
            .unwrap();
        assert_eq!(level, 0);
        assert_eq!(pmic.now(), start);
        let level = pmic
            .run(panel.prepare_level(
                &pmic,
                3000,
                curve,
                Scale {
                    thermal: 2000,
                    gain: 512,
                    sv: 32_768,
                },
            ))
            .unwrap();
        assert_eq!(pmic.now().since(start), cfg.light_delay);
        assert_eq!(level, 600);
        pmic.run(light.brightness(&mut spmi, &pmic, level)).unwrap();
        assert_eq!(light.level(), 600);
        let start = pmic.now();
        let peak = pmic
            .run(panel.prepare_level(&pmic, 3200, curve, Scale::FULL))
            .unwrap();
        assert_eq!(peak, 3700);
        assert_eq!(pmic.now(), start);
        assert_eq!(
            pmic.run(light.brightness(&mut spmi, &pmic, peak)).unwrap(),
            3700
        );
        host.run(panel.cabc(&mut dsi, &host, Cabc::Ui)).unwrap();
        assert_eq!(dsi.pending_bytes(), 0);
        host.with_device(|d, _| {
            assert_eq!(d.get(DMA_CMD_LENGTH), 24);
            let tail = d.link.bus.log.last_chunk::<3>().unwrap();
            assert!(tail.iter().all(|m| m.flags.lp));
            assert!(!tail[0].flags.last && !tail[1].flags.last && tail[2].flags.last);
        });

        assert_eq!(BASE.mode.vrefresh(), 90);
        for hz in [60, 45, 90] {
            let link = BASE.with_vfp_refresh(hz).unwrap();
            assert_eq!(link.mode.vrefresh(), hz);
            assert_eq!(Clocks::video(&link, None).unwrap(), rates);
            dsi.mode_set(&host, link).unwrap();
            source.mode_set(&display, link).unwrap();
            display.run(source.commit(&display, &Frame::BLACK)).unwrap();
            host.with_device(|d, _| d.vblank());
            assert!(dsi.take_irq().unwrap().unwrap().video);
            compare_scan(&host, &display, source.timing());
            host.run(panel.check(&mut dsi, &host)).unwrap();
            host.with_device(|d, _| {
                assert_eq!(d.get(DMA_SCHEDULE_CTRL), (1 << 28) | 0x201);
                let glass = d.link.bus.target::<Glass>(CHANNEL).unwrap();
                assert_eq!(glass.page, 11);
                assert_eq!(glass.cabc, 1);
            });
        }

        if fault {
            host.with_device(|d, _| {
                d.link.bus.target::<Glass>(CHANNEL).unwrap().panel.display = false;
            });
            assert_eq!(
                host.run(panel.check(&mut dsi, &host)),
                Err(Error::Device(Fault::Status(0x98)))
            );
            host.with_device(|d, _| {
                assert_eq!(d.link.bus.target::<Glass>(CHANNEL).unwrap().page, 11);
            });
        }
        pmic.run(light.brightness(&mut spmi, &pmic, 0)).unwrap();
        if !fault {
            host.run(panel.pre_disable(&mut dsi, &host)).unwrap();
        }
        display.run(source.stop(&display)).unwrap();
        dsi.stream(&host, false).unwrap();
        if !fault {
            let start = host.now();
            host.run(panel.disable(&mut dsi, &host)).unwrap();
            assert!(host.now().since(start) >= ms(7));
        }
        pmic.run(p.unprepare_panel(&mut panel, retention, &mut reset, &mut spmi, &pmic))
            .unwrap();
        host.run(dsi.drain(&host)).unwrap();
        host.run(dsi.stop(&host)).unwrap();
        lane.run(phy.unlock(&lane, &pll)).unwrap();
        phy.disable(&lane).unwrap();
        if retention == Retention::Off {
            assert!(!pmic.run(reset.get(&mut spmi, &pmic)).unwrap());
            pmic.run(p.off(&mut rails, &mut spmi, &pmic)).unwrap();
            assert_eq!(rails[0].state(), qcom_lcdb::State::Idle);
        } else {
            assert_eq!(p.state(), State::Retained);
            assert_eq!(rails[0].state(), qcom_lcdb::State::Active);
            assert!(pmic.run(reset.get(&mut spmi, &pmic)).unwrap());
        }
    }
    assert_eq!(p.held(), 0);
    pmic.run(light.stop(&mut spmi, &pmic)).unwrap();
    pmic.run(rails[0].stop(&mut spmi, &pmic)).unwrap();
}
