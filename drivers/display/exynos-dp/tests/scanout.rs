//! One preferred EDID mode drives the fetcher, mixer and LINK.
mod common;
use common::{S, clean, train, world};
use exynos_decon::{Engine, Frame, Output, Source, Timing, Window, regs as d};
use exynos_decon_model::{Display, ModelConfig, SHARED, Stall};
use exynos_dp::{Depth, Video, regs as r};
use exynos_dpp::{Channel, Config, Frame as Input};
use fb::{Edid, Mode};
use hw::{DmaBuffer, Instant, time::ns};
use scanout::{Image, Layer, Plane, Rect};
use sim::{DMA_BASE, Sim};

fn leading_edge(start: Instant, mode: Mode, frame: u64) -> Instant {
    let lines = frame * u64::from(mode.vtotal) + u64::from(mode.vsync_start);
    let pixels = lines * u64::from(mode.htotal);
    start + ns((pixels * 1_000_000).div_ceil(u64::from(mode.clock_khz)))
}

fn check_raster(s: &S, out: &Sim<Display>, t: Timing, mode: Mode) {
    let dimensions = out.with_device(|m, _| {
        assert_eq!(
            m.reg(
                SHARED,
                d::DPIF_SEL.at(usize::from(t.output == Output::Dp1), 0x1000)
            ),
            4
        );
        assert_eq!(m.reg(0, d::DATA_PATH_CON_0) & 255, 8);
        m.reg(0, d::BLD_BG_IMG_SIZE_PRI)
    });
    s.with_device(|m, _| {
        assert_eq!(dimensions, m.get(r::VACTIVE) << 16 | m.get(r::HACTIVE));
        assert_eq!(m.get(r::MVID), mode.clock_khz);
        assert_eq!(m.get(r::HTOTAL), u32::from(mode.htotal));
        assert_eq!(m.get(r::VTOTAL), u32::from(mode.vtotal));
        assert_eq!(m.get(r::VIDEO_BIST) & 8, 0);
    });
}

#[test]
fn preferred_mode_pixel_mix_and_frame_interrupts() {
    for output in [Output::Dp0, Output::Dp1] {
        let (s, mut dp) = world();
        train(&s, &mut dp);
        let mut base = [0; 128];
        s.run(dp.read_edid(&s, 0, &mut base)).unwrap();
        let mode = Edid::new(&base[..]).unwrap().preferred_mode().unwrap();
        let timing = Timing::displayport(mode, output, false).unwrap();
        let out = Sim::new(
            Display::new(ModelConfig {
                stall: Some(Stall::Frame),
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut mixer = exynos_decon_model::bind(
            out.mmio(),
            exynos_decon::Config::new(Engine::Auxiliary, timing, 0x11),
        )
        .unwrap();
        mixer.configure(&out).unwrap();
        let input = Sim::new(exynos_dpp_model::Engine::default(), DMA_BASE);
        let mut dpp =
            exynos_dpp_model::bind(input.mmio(), Config::new(Channel::Graphics(8))).unwrap();
        input.run(dpp.configure(&input)).unwrap();
        let mut data = input.alloc(4096, 64);
        let back = Window::new(0, Source::Color(0xff00_00ff), timing.bounds());
        let mut start = Instant::ZERO;
        for (index, pixel) in [(0, 0x0022_3344), (1, 0x00ab_cdef)] {
            data.write_u32_le((4 * 32 + 2) * 4, pixel | 0xff00_0000);
            let plane = Plane::prepare(&data, 0, 4096, 128).unwrap();
            let mut layer = Layer::full(Image::rgb(
                fb::Geometry::packed(32, 32, fb::Format::Argb8888).unwrap(),
                plane.data,
            ));
            layer.dst = Rect::new(20, 30, 32, 32);
            dpp.submit(&input, &Input::linear(&layer)).unwrap();
            let top = Window::new(4, Source::Channel(8), layer.dst);
            out.run(mixer.commit(&out, &Frame::new(&[back, top])))
                .unwrap();
            let accepted = mixer.irq_handle().take_irq().unwrap();
            assert!(accepted.started());
            assert!(!mixer.on_irq(&out, accepted).unwrap());
            input.with_device(|m, _| m.trigger());
            if index == 0 {
                s.run(dp.video(&s, Video::rgb(mode, Depth::Eight), None))
                    .unwrap();
                start = s.now();
                check_raster(&s, &out, timing, mode);
            }
            let value = out.with_device(|m, _| {
                m.sample(22, 34, |channel, x, y| {
                    assert_eq!(channel, 8);
                    input.with_device(|m, cx| m.sample(cx, x, y).unwrap())
                })
            });
            assert_eq!(value, pixel);
            input.with_device(|m, _| m.complete());
            out.with_device(|m, _| m.complete());
            assert!(
                dpp.on_irq(&input, dpp.irq_handle().take_irq().unwrap())
                    .unwrap()
            );
            assert!(
                mixer
                    .on_irq(&out, mixer.irq_handle().take_irq().unwrap())
                    .unwrap()
            );
            let edge = leading_edge(start, mode, index);
            s.advance_to(Instant::from_nanos(edge.as_nanos() - 1));
            assert!(!s.irq_asserted());
            s.advance(ns(1));
            assert!(s.irq_asserted());
            assert!(
                dp.on_irq(dp.irq_handle().take_irq().unwrap())
                    .unwrap()
                    .vsync
            );
            assert!(!s.irq_asserted());
        }
        assert_eq!(mixer.count().unwrap(), 2);
        dp.stop_video(&s).unwrap();
        s.advance_to(leading_edge(start, mode, 3));
        assert!(!s.irq_asserted());
        out.run(mixer.stop(&out)).unwrap();
        input.run(dpp.stop(&input)).unwrap();
        clean(&s, &mut dp);
    }
}

#[test]
fn delayed_w1c_coalesces_and_rearms_without_clock_drift() {
    let (s, mut dp) = world();
    common::stream(&s, &mut dp);
    let start = s.now();
    let mode = common::mode().mode;
    let irq = dp.irq_handle();
    s.advance_to(leading_edge(start, mode, 20_000));
    assert!(dp.on_irq(irq.take_irq().unwrap()).unwrap().vsync);
    assert!(!s.irq_asserted());
    let next = leading_edge(start, mode, 20_001);
    s.advance_to(Instant::from_nanos(next.as_nanos() - 1));
    assert!(!s.irq_asserted());
    s.advance(ns(1));
    assert!(dp.on_irq(irq.take_irq().unwrap()).unwrap().vsync);
    clean(&s, &mut dp);
}
