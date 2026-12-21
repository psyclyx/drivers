//! Clip a DMA window, stage DQE and both encoders, then deliver TE through DSIM.
mod common;
use dsi_model::CHANNEL;
use exynos_decon::{
    Config, Frame, QualityUpdate, Source, Window,
    quality::Matrix,
    regs::{DQE_LINEAR_MATRIX_COEFF0, DQE_TOP_IMG_SIZE, DSC_PPS00_03, OF_SIZE_0, OF_SIZE_1},
};
use exynos_decon_model::{Display, ModelConfig, QUALITY, SHARED, bind, quality};
use exynos_dpp::{Channel, Config as InputConfig, Frame as Input};
use exynos_dpp_model::Engine;
use exynos_dsim::{
    Clock, Config as HostConfig, Instance, Mode as HostMode,
    regs::{FRAME_DONE, NUM_OF_TRANSFER, RESOL, RX_TE},
};
use exynos_dsim_model::Host;
use gs_cm4::{Controller, LaneRate, Mode, Resolution, Revision, Scan, Settings, Te};
use gs_cm4_model::Glass;
use hw::DmaBuffer;
use scanout::{Image, Layer, Plane, Rect};
use sim::{DMA_BASE, Sim};

fn glass(mode: Mode) -> HostConfig {
    HostConfig::new(
        Instance::Secondary,
        HostMode {
            te_idle_us: Mode::IDLE_US,
            te_variation: Mode::VARIATION,
            ..HostMode::new(mode.link(CHANNEL))
        },
        Clock::calculate(24_576_000, LaneRate::Standard as u16, 20).unwrap(),
    )
}
#[test]
fn staged_scanout() {
    let mode = Mode {
        resolution: Resolution::Wqhd,
        scan: Scan::Variable(Te::Hz240),
    };
    let t = common::timing(mode.resolution);
    let cfg = Config {
        timing: t,
        quality: true,
        ..common::config()
    };
    let s = Sim::new(
        Display::new(ModelConfig {
            automatic_te: false,
            stall: None,
        }),
        DMA_BASE,
    );
    let mut mixer = bind(s.mmio(), cfg).unwrap();
    mixer.configure(&s).unwrap();
    let mut dqe = quality(s.mmio());
    dqe.configure(1280, 2856).unwrap();
    let matrix = Matrix {
        coefficients: [-1; 9],
        offsets: [0; 3],
    };
    dqe.matrix(true, Some(&matrix)).unwrap();
    let bus = Sim::new(Host::new(Glass::bus(CHANNEL)), DMA_BASE);
    let mut host = exynos_dsim_model::bind(bus.mmio(), glass(mode)).unwrap();
    let mut panel = Controller::new(gs_cm4::Config::new(CHANNEL, Revision::Evt1)).unwrap();
    panel.prepared(&bus);
    bus.run(async {
        host.configure(&bus).await.unwrap();
        host.start(&bus).await.unwrap();
        host.interrupts(true).unwrap();
        panel.identify(&mut host, &bus).await.unwrap();
        panel
            .enable(&mut host, &bus, Settings::new(mode))
            .await
            .unwrap();
    });
    let input = Sim::new(Engine::default(), DMA_BASE);
    let ch = Channel::Graphics(8);
    let mut dpp = exynos_dpp_model::bind(input.mmio(), InputConfig::new(ch)).unwrap();
    input.run(dpp.configure(&input)).unwrap();
    let mut data = input.alloc(64 * 128 * 4, 64);
    data.write_u32_le((38 * 64 + 3) * 4, 0xffab_9321);
    let plane = Plane::prepare(&data, 0, 64 * 128 * 4, 256).unwrap();
    let mut layer = Layer::full(Image::rgb(
        fb::Geometry::packed(64, 128, fb::Format::Argb8888).unwrap(),
        plane.data,
    ));
    layer.dst = Rect::new(40, 50, 64, 128);
    let partial = mode.resolution.damage(Rect::new(45, 100, 4, 17)).unwrap();
    assert_eq!(partial, Rect::new(0, 84, 1280, 42));
    let pps = mode.link(CHANNEL).compression.unwrap().pack().unwrap();
    for (area, words) in [(t.bounds(), 214), (partial, 216), (t.bounds(), 216)] {
        let h = area.height();
        let crop = Input::linear(&layer).partial(ch, area).unwrap().unwrap();
        let frame = crop.frame();
        let back = Window::new(
            0,
            Source::Color(0xff00_00ff),
            Rect::from_size(area.width(), h),
        );
        let top = Window::new(4, Source::Channel(8), frame.layer.dst);
        bus.run(panel.window(&mut host, &bus, area)).unwrap();
        host.window(area.width() as u16, h as u16).unwrap();
        dqe.window(area).unwrap();
        dpp.submit(&input, &frame).unwrap();
        mixer
            .submit(
                &s,
                &Frame {
                    region: Some(area),
                    quality: QualityUpdate {
                        pipeline: true,
                        ..Default::default()
                    },
                    ..Frame::new(&[back, top])
                },
            )
            .unwrap();
        assert!(!mixer.poll(&s).unwrap());
        bus.with_device(|d, _| d.raise(RX_TE));
        assert!(host.irq_handle().take_irq().unwrap().te);
        input.with_device(|d, _| d.trigger());
        s.with_device(|d, _| d.te());
        assert!(mixer.poll(&s).unwrap());
        let irq = mixer.irq_handle().take_irq().unwrap();
        assert!(mixer.on_irq(&s, irq).unwrap());
        s.with_device(|d, _| {
            let rgb = d.sample(43, 88 - area.y1.cast_unsigned(), |id, x, y| {
                assert_eq!(id, 8);
                input.with_device(|source, cx| source.sample(cx, x, y).unwrap())
            });
            assert_eq!(rgb, 0xab_9321);
            assert_eq!(d.reg(0, OF_SIZE_0), (h << 16) | words);
            assert_eq!(d.reg(0, OF_SIZE_1), words);
            for i in 0..2 {
                assert_eq!(
                    d.reg(SHARED + i * 0x1000, DSC_PPS00_03.at(1, 4)) & 0xffff,
                    h
                );
            }
            assert_eq!(d.reg(QUALITY, DQE_TOP_IMG_SIZE), (h << 16) + 1280);
            assert_eq!(d.reg(QUALITY, DQE_LINEAR_MATRIX_COEFF0), u32::MAX);
        });
        input.with_device(|d, _| d.complete());
        input.run(dpp.finish(&input)).unwrap();
        bus.with_device(|d, _| {
            assert_eq!(d.reg(RESOL), (h << 16) + 432);
            assert_eq!(d.reg(NUM_OF_TRANSFER), h);
            let target = &d.link.bus.target::<Glass>(CHANNEL).unwrap().panel;
            assert_eq!(target.pps, Some(pps));
            assert_eq!(
                target.pages,
                Some([
                    area.y1.cast_unsigned() as u16,
                    area.y2.cast_unsigned() as u16 - 1
                ])
            );
            assert_eq!(target.columns, Some([0, 1279]));
            d.raise(FRAME_DONE);
        });
        assert!(host.irq_handle().take_irq().unwrap().done);
    }
    s.run(mixer.stop(&s)).unwrap();
    input.run(dpp.stop(&input)).unwrap();
    bus.run(panel.disable(&mut host, &bus)).unwrap();
    bus.run(host.stop(&bus)).unwrap();
}
