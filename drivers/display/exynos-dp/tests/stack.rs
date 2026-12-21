//! External providers run on independent virtual clocks. Only tested
//! driver interfaces connect the USB/DP PHY, link source and DMA engine.
mod common;
use common::*;
use dp::Lanes;
use dp::Link;
use dp::alt::Pin;
use exynos_dp::{Config, Depth, Request, Video, regs as r};
use exynos_dp_model::{Fault, ModelConfig, resources};
use exynos_usbdrd as phy;
use exynos_usbdrd_model::{PhyModel, resources as phy_resources, windows};
use fb::Edid;
use hw::{BusAddr, DmaBuffer, Segment};
use pl330_model::Pl330Model;
use sim::{DMA_BASE, Sim};

#[test]
fn shared_combo_phy_drives_each_training_attempt_and_restores_usb() {
    let phy_sim = Sim::new(
        PhyModel::new(exynos_usbdrd_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut usb = phy::Controller::new(
        windows(phy_sim.mmio()),
        phy::Config::new(phy::Revision::V701, phy::Reference::Mhz19_2, phy::Boot::Rom),
    )
    .unwrap();
    phy_sim
        .run(usb.start(
            &phy_sim,
            usb_pd::typec::Orientation::Cc2,
            true,
            &mut phy_resources(&phy_sim),
        ))
        .unwrap();
    let cfg = Config {
        pin: Pin::D,
        source: Link {
            lanes: Lanes::Two,
            ..SOURCE
        },
        ..config()
    };
    let (s, mut dp) = world_with(&cfg, ModelConfig::default());
    s.with_device(|m, _| m.inject(Fault::ClockRate(dp::Rate::Hbr2)));
    {
        let mut reserve = async |op: Request| {
            match op {
                Request::Configure(link) => {
                    let settings = phy::Display {
                        pin: cfg.pin,
                        link,
                        boost: true,
                    };
                    phy_sim.run(usb.configure_dp(&phy_sim, settings)).unwrap();
                }
                Request::Activate => {
                    phy_sim.run(usb.activate_dp(&phy_sim)).unwrap();
                }
                Request::Drive(levels) => {
                    phy_sim.run(usb.drive(&phy_sim, levels)).unwrap();
                }
                Request::Reserve(_, false) => {
                    phy_sim.run(usb.leave_dp(&phy_sim)).unwrap();
                }
                _ => {}
            }
            s.with_device(|m, cx| m.resource(cx.now(), op))
        };
        s.run(dp.start(&s, &mut reserve)).unwrap();
        s.run(dp.probe(&s)).unwrap();
        let mut block = [0; 128];
        s.run(dp.read_edid(&s, 0, &mut block)).unwrap();
        let preferred = Edid::new(&block[..]).unwrap().preferred_mode().unwrap();
        let t = s.run(dp.train(&s, &mut reserve)).unwrap();
        assert_eq!(t.attempts, 2);
        s.run(dp.video(&s, Video::rgb(preferred, Depth::Eight), None))
            .unwrap();
        dp.stop_video(&s).unwrap();
        s.run(dp.stop(&s, &mut reserve)).unwrap();
    }
    assert_eq!(usb.mux(), phy::Mux::Usb);
    phy_sim
        .run(usb.stop(&phy_sim, &mut phy_resources(&phy_sim)))
        .unwrap();
    phy_sim.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
    clean(&s, &mut dp);
}

#[test]
fn pl330_playback_recycles_the_previous_period() {
    const LINE: u8 = 5;
    let (s, mut dp) = world();
    stream(&s, &mut dp);
    let dma = Sim::new(
        Pl330Model::new(pl330_model::ModelConfig::default()),
        BusAddr(0x3_0000_0000),
    );
    let (m, ext) = pl330_model::windows(dma.mmio());
    let cfg = pl330::Config {
        channels: 1,
        quirks: pl330::Quirks::SAMSUNG,
        ..pl330::Config::new(512)
    };
    let mut engine = pl330::Controller::new(m, Some(ext), dma.alloc(512, 64), cfg).unwrap();
    dma.run(engine.start(&dma)).unwrap();
    let token = engine.allocate(Some(LINE)).unwrap();
    let mut play = playback();
    let mut data = dma.alloc(256, 64);
    let input = (0u8..=255).collect::<Vec<_>>();
    data.write_bytes(0, &input);
    data.sync_for_device(0, 256);
    play.ring.buffer = Segment::new(data.bus_addr(), 256);
    let fifo = play.peripheral().unwrap();
    dma.with_device(|m, _| m.connect(LINE, fifo, &[]));
    dma.run(dp.start_audio(&dma, &mut engine.channel(token).unwrap(), play))
        .unwrap();
    let irq = engine.irq_handle().unwrap();
    for i in 0..6 {
        assert_eq!(s.with_device(|m, _| m.get(r::AUDIO_CONTROL) >> 30), 1);
        dma.with_device(|m, _| m.request(LINE, 16));
        let events = irq.take_irq().unwrap();
        assert_eq!(engine.on_irq(&dma, events).unwrap().periods, 1);
        let done = dp.completed(&engine.channel(token).unwrap()).unwrap();
        assert_eq!(done.addr, play.ring.buffer.addr.offset((i % 4) * 64));
        assert_eq!(done.len, 64);
    }
    dma.run(dp.stop_audio(&dma, &mut engine.channel(token).unwrap()))
        .unwrap();
    engine.release(token).unwrap();
    dma.run(engine.stop(&dma)).unwrap();
    dma.with_device(|m, _| {
        assert_eq!(m.output(LINE), [&input[..], &input[..128]].concat());
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
    dp.stop_video(&s).unwrap();
    s.run(dp.stop(&s, &mut resources(&s))).unwrap();
}
