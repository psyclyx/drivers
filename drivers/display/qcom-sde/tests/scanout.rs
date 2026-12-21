//! Register and DMA conformance over both display ports.
use dsi::Traffic;
use dsi_model::LINK;
use fb::{Format as Rgb, Geometry};
use hw::{BusAddr, DmaBuffer, Segment};
use proptest::prelude::*;
use qcom_sde::{
    Color, Config, Controller, Dither, Error, Fault, Fill, Footprint, Frame, Invalid, Layout,
    Memory, Packing, Pipe, Plane, Scaler, State, Tap, Tear, Unsupported, Wait,
    corner::{Band, Mask},
    regs::{
        CSC_MATRIX, CSC_PRE_BIAS, CSC_PRE_CLAMP, CTL_DSC_ACTIVE, CTL_FETCH_PIPE_ACTIVE, CTL_LAYER,
        CTL_LAYER_EXT2, DSC_ENC, DSC_RC_BUF_THRESH, DSC_SLICE, INTF_ACTIVE_V_END_F0,
        INTF_DISPLAY_HCTL, INTF_HSYNC_CTL, INTF_MISR_SIGNATURE, INTF_STATUS,
        INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_SYNC_WRCOUNT, INTF_VSYNC_PERIOD_F0, INTR_STATUS,
        LM_MISR_SIGNATURE, PP_DITHER_MATRIX, QSEED3_SRC_SIZE_UV, SDE_HW_RC_REG1, SDE_HW_RC_REG7,
        SSPP_CREQ_LUT_0, SSPP_MULTIRECT_OPMODE, SSPP_SAFE_LUT, SSPP_SRC_YSTRIDE0, SSPP_SRC1_ADDR,
        SSPP_UBWC_ERROR_STATUS, SSPP_VIG_CSC_10_OP_MODE, TEAR_INTR_STATUS, VBIF_XIN_SRC_ERR,
    },
};
use qcom_sde_model::{BUS, Display, ModelConfig, Stall, bind};
use scanout::{Alpha, Blend, Format, Image, Layer, Plane as Map, Rect};
use sim::{DMA_BASE, Sim};
const CFG: Config = Config::new(LINK, 0);
fn rgb(w: u32, h: u32, addr: u64) -> Layer {
    Layer::full(Image::rgb(
        Geometry::new(w, h, w * 4, Rgb::Argb8888).unwrap(),
        Segment::new(BusAddr(addr), w * h * 4),
    ))
}
fn dsc_cfg() -> Config {
    let mut cfg = CFG;
    cfg.link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        profile: dsc::Profile::Rgb444,
        version: dsc::Version::V1_1,
        id: 0,
    });
    cfg
}
#[test]
fn live_composition() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    assert_eq!(s.records(), [] as [probe::record::Stamped; 0]);
    assert_eq!(c.configure(&s), Err(Error::Invalid(Invalid::State)));
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    let mut buffer = s.alloc(64, 16);
    buffer.write_u32_le(4, 0xff12_3456);
    buffer.write_u32_le(8, 0xffab_cdef);
    buffer.write_u32_le(32, 0x80ff_0000);
    buffer.write_u32_le(48, 0xff00_00ff);
    let map = Map::prepare(&buffer, 0, 64, 16).unwrap();
    let mut base = rgb(4, 4, map.data.addr.0);
    base.src = Rect::new(1, 0, 2, 1);
    base.dst = Rect::new(0, 0, 4, 2);
    base.transform.reflect_x = true;
    let mut fg = rgb(1, 1, map.data.addr.0 + 32);
    fg.dst = Rect::new(1, 1, 1, 1);
    let mut top = rgb(1, 1, map.data.addr.0 + 48);
    top.dst = Rect::new(3, 1, 1, 1);
    let mut coverage = Plane::new(Pipe::Dma, &fg, 1);
    coverage.blend = Blend {
        alpha: Alpha::Coverage,
        opacity: 255,
    };
    let planes = [
        coverage,
        Plane::new(Pipe::Vig, &base, 0),
        Plane::new(Pipe::Dma, &top, 2),
    ];
    let fills = [Fill {
        rect: Rect::new(3, 1, 1, 1),
        color: Color {
            red: 1023,
            alpha: 128,
            ..Color::BLACK
        },
        stage: 4,
        exterior: false,
    }];
    let frame = Frame {
        planes: &planes,
        fills: &fills,
        ..Frame::BLACK
    };
    c.submit(&s, &frame).unwrap();
    assert_eq!(c.submit(&s, &frame), Err(Error::Invalid(Invalid::Busy)));
    assert!(s.irq_asserted());
    s.run(c.finish(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert!(!s.irq_asserted());
    s.with_device(|d, cx| {
        assert_eq!(d.active(CTL_LAYER), 1 | (2 << 18));
        assert_eq!(d.active(CTL_LAYER_EXT2), 3 << 8);
        assert_eq!(d.active(SSPP_MULTIRECT_OPMODE.at(1, 0x20000)), 3);
        assert_eq!(d.active(SSPP_SRC_YSTRIDE0.at(1, 0x20000)), 0x0004_0004);
        assert_eq!(d.sample(cx, 0, 0), Some(0xab_cdef));
        assert_eq!(d.sample(cx, 2, 0), Some(0x12_3456));
        assert_eq!(d.sample(cx, 1, 1), Some(0xd5_6677));
        assert_eq!(d.sample(cx, 3, 1), Some(0x80_007f));
        assert_eq!(d.sample(cx, 800, 0), None);
    });
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.sample(cx, 3, 1), Some(0));
        assert_eq!(d.active(CTL_FETCH_PIPE_ACTIVE), 0);
    });
    s.run(c.stop(&s)).unwrap();
    map.complete(&buffer).unwrap();
}
#[test]
fn yuv() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    let image = Image {
        width: 640,
        height: 480,
        format: Format::Nv12,
        planes: [
            Map::new(Segment::new(BusAddr(0x10000), 640 * 480), 640),
            Map::new(Segment::new(BusAddr(0x60000), 640 * 240), 640),
            Map::EMPTY,
            Map::EMPTY,
        ],
    };
    let mut l = Layer::full(image);
    l.dst = Rect::from_size(320, 240);
    let sc = Scaler::calculate(&l).unwrap();
    assert_eq!(sc.phase, [1 << 22, 1 << 22, 1 << 21, 1 << 21]);
    let planes = [Plane::new(Pipe::Vig, &l, 0)];
    s.run(c.commit(
        &s,
        &Frame {
            planes: &planes,
            ..Frame::BLACK
        },
    ))
    .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.active(CSC_MATRIX), 596);
        assert_eq!(d.active(CSC_PRE_CLAMP), (64 << 16) + 940);
        assert_eq!(d.active(CSC_PRE_BIAS), 0xffc0);
        assert_eq!(d.active(SSPP_VIG_CSC_10_OP_MODE), 3);
        assert_eq!(d.active(SSPP_SRC1_ADDR), 0x60000);
        assert_eq!(d.active(QSEED3_SRC_SIZE_UV), (240 << 16) + 320);
        assert_eq!(d.active(SSPP_CREQ_LUT_0), 0x6677_7777);
    });
    assert_eq!(
        Frame {
            planes: &[Plane::new(Pipe::Dma, &l, 0)],
            ..Frame::BLACK
        }
        .validate(c.timing().bounds),
        Err(Error::Unsupported(Unsupported::Pipe))
    );
}
#[test]
fn validate_before_writes() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    let oversized = rgb(2, 2, 0x1_0000_0000 - 15);
    let ok = rgb(2, 2, 4096);
    let mut primary = Plane::new(Pipe::Dma, &ok, 1);
    let invalid = Plane::new(Pipe::Vig, &oversized, 2);
    let count = s.records().len();
    assert!(
        c.submit(
            &s,
            &Frame {
                planes: &[primary, invalid],
                ..Frame::BLACK
            }
        )
        .is_err()
    );
    assert!(
        c.submit(
            &s,
            &Frame {
                planes: &[primary, primary],
                ..Frame::BLACK
            }
        )
        .is_err()
    );
    primary.stage = 5;
    assert!(
        c.submit(
            &s,
            &Frame {
                planes: &[primary],
                ..Frame::BLACK
            }
        )
        .is_err()
    );
    assert_eq!(s.records().len(), count);
    assert_eq!(
        Memory::calculate(&rgb(2, 2, 0x1_0000_0000 - 16).image, Layout::Linear)
            .unwrap()
            .addresses[0],
        0xffff_fff0
    );
}
#[test]
fn tiled() {
    let grid = Footprint::calculate(Format::Nv12, Layout::Ubwc, 1920, 1080).unwrap();
    assert_eq!(grid.pitch, [1920, 1920, 64, 64]);
    assert_eq!(grid.bytes, [2_088_960, 1_044_480, 12288, 8192]);
    let mut image = Image {
        width: 1920,
        height: 1080,
        format: Format::Nv12,
        planes: [Map::EMPTY; 4],
    };
    image.planes[0] = Map::new(Segment::new(BusAddr(4096), grid.total), 0);
    let mem = Memory::calculate(&image, Layout::Ubwc).unwrap();
    assert_eq!(mem.addresses, [16384, 2_113_536, 4096, 2_105_344]);
    image.planes[0].data.len -= 1;
    assert!(Memory::calculate(&image, Layout::Ubwc).is_err());
    assert_eq!(
        Footprint::calculate(Format::P010, Layout::Tp10, 1920, 1080)
            .unwrap()
            .pitch[0],
        2560
    );
    assert_eq!(
        Packing::calculate(Format::Nv21, Layout::Ubwc),
        Err(Error::Unsupported(Unsupported::Layout))
    );
}

#[test]
fn command_and_irq() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut cfg = dsc_cfg();
    cfg.link.traffic = Traffic::Command;
    assert_eq!(cfg.validate(), Err(Error::Invalid(Invalid::Tear)));
    cfg.tear = Some(Tear::new(19_200_000, 2));
    let mut c = bind(s.mmio(), cfg).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    assert_eq!(c.timing().divisor, 609);
    c.external_tear(false).unwrap();
    let irq = c.irq_handle();
    s.with_device(|d, _| {
        assert_eq!(d.reg(INTF_TEAR_SYNC_CONFIG_VSYNC), 609 + (1 << 19));
        assert_eq!(d.reg(INTF_TEAR_SYNC_WRCOUNT), 485);
        assert_eq!(d.reg(DSC_SLICE), (400 << 16) + 40);
        assert_eq!(d.reg(DSC_RC_BUF_THRESH.at(13, 4)), 126);
        assert_eq!(d.reg(DSC_ENC) >> 20, 4);
        d.raise(1 << 20 | 1 << 8, 1 << 22);
        d.inject(Some(Stall::Flush));
    });
    c.submit(&s, &Frame::BLACK).unwrap();
    let old = irq.take_irq().unwrap();
    assert!(!c.on_irq(&s, old).unwrap());
    s.with_device(|d, _| {
        d.inject(None);
        d.latch();
    });
    let event = irq.take_irq().unwrap();
    assert!(event.pulse() && event.complete(true));
    assert!(c.on_irq(&s, event).unwrap());
    assert!(!c.on_irq(&s, event).unwrap());
    s.with_device(|d, _| {
        assert_eq!(d.reg(INTR_STATUS), 1 << 20);
        assert_eq!(d.reg(TEAR_INTR_STATUS), 1 << 22);
    });
    c.autorefresh(2).unwrap();
    assert_eq!(
        c.submit(&s, &Frame::BLACK),
        Err(Error::Invalid(Invalid::Busy))
    );
    c.autorefresh(0).unwrap();
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn display_and_dsi_timings() {
    use qcom_dsi::regs::{VIDEO_MODE_ACTIVE_H, VIDEO_MODE_TOTAL};
    for cfg in [CFG, dsc_cfg()] {
        let s = Sim::new(Display::default(), DMA_BASE);
        let mut c = bind(s.mmio(), cfg).unwrap();
        s.run(c.reset(&s)).unwrap();
        c.configure(&s).unwrap();
        let bus = Sim::new(qcom_dsi_model::Host::default(), DMA_BASE);
        let mut host =
            qcom_dsi::Controller::new(bus.mmio(), qcom_dsi::Config::new(cfg.link, 12, 8)).unwrap();
        bus.run(host.stop(&bus)).unwrap();
        host.start(&bus).unwrap();
        host.stream(&bus, true).unwrap();
        s.run(c.commit(&s, &Frame::BLACK)).unwrap();
        let (total, horiz) =
            bus.with_device(|h, _| (h.get(VIDEO_MODE_TOTAL), h.get(VIDEO_MODE_ACTIVE_H)));
        s.with_device(|d, _| {
            let width = (total & 0xffff) + 1;
            assert_eq!(d.active(INTF_HSYNC_CTL) >> 16, width);
            assert_eq!(d.active(INTF_VSYNC_PERIOD_F0), width * ((total >> 16) + 1));
            assert_eq!(d.active(INTF_DISPLAY_HCTL), horiz - (1 << 16));
            assert_eq!(d.active(INTF_ACTIVE_V_END_F0), 512 * width - 1);
            assert_eq!(
                d.active(CTL_DSC_ACTIVE),
                u32::from(cfg.link.compression.is_some())
            );
        });
        s.run(c.stop(&s)).unwrap();
        bus.run(host.stop(&bus)).unwrap();
    }
}
#[test]
fn modeset_and_signature() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut cfg = CFG;
    cfg.dither = Some(Dither::BAYER);
    let mut c = bind(s.mmio(), cfg).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    for tap in [Tap::Mixer, Tap::Interface] {
        c.signature(&s, tap, 2);
    }
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    let mut next = LINK;
    next.mode.clock_khz *= 2;
    c.mode_set(&s, next).unwrap();
    assert_eq!(c.timing().refresh, 120);
    let layer = rgb(1, 1, 4096);
    s.run(c.commit(
        &s,
        &Frame {
            planes: &[Plane::new(Pipe::Dma, &layer, 1)],
            ..Frame::BLACK
        },
    ))
    .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.active(PP_DITHER_MATRIX), 0xa280);
        assert_eq!(d.active(SSPP_SAFE_LUT.at(1, 0x20000)), 0xfe00);
        d.set(LM_MISR_SIGNATURE, 0x1234);
        d.set(INTF_MISR_SIGNATURE, u32::MAX);
    });
    assert_eq!(s.run(c.crc(&s, Tap::Mixer)), Ok(0x1234));
    assert_eq!(s.run(c.crc(&s, Tap::Interface)), Ok(u32::MAX));
    assert_eq!(c.position().unwrap().frame, 2);
}
#[test]
fn corners() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.run(c.reset(&s)).unwrap();
    c.configure(&s).unwrap();
    let mut mask = Mask {
        columns: 4,
        widths: [200; 4],
        top: Some(Band {
            row: 20,
            offsets: [0, 1, 2, 3],
        }),
        bottom: Some(Band {
            row: 450,
            offsets: [4, 5, 6, 7],
        }),
        base: 2712,
        data: &[1, 2, 3, 4, 5, 6, 7, 0xf_dead_beef],
    };
    c.corners(Some(&mask)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.mask(2719), 0xf_dead_beef);
        assert_eq!(d.reg(SDE_HW_RC_REG1), 0xf11);
        assert_eq!(d.reg(SDE_HW_RC_REG7), 2716 + (2717 << 16));
    });
    mask.base += 1;
    assert_eq!(c.corners(Some(&mask)), Err(Error::Invalid(Invalid::Corner)));
    mask.base = 0;
    mask.data = &[1 << 36; 8];
    assert_eq!(c.corners(Some(&mask)), Err(Error::Invalid(Invalid::Corner)));
}
#[test]
fn surprise_frames() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.with_device(|d, _| d.set(INTF_STATUS, 1));
    assert_eq!(s.run(c.reset(&s)), Err(Error::Invalid(Invalid::Busy)));
    assert!(c.handoff(&s).unwrap());
    s.run(c.recover(&s)).unwrap();
    s.with_device(|d, _| d.raise(1 << 26, 0));
    assert_eq!(c.poll(&s), Err(Error::Device(Fault::Underrun)));
    assert_eq!(c.state(), State::Failed);
    s.run(c.recover(&s)).unwrap();
    s.with_device(|d, _| d.set(VBIF_XIN_SRC_ERR.at(1, BUS), 0x21));
    assert_eq!(c.check_bus(), Err(Error::Device(Fault::Bus(1))));
    s.with_device(|d, _| {
        assert_eq!(d.reg(VBIF_XIN_SRC_ERR.at(1, BUS)), 0x20);
        d.set(SSPP_UBWC_ERROR_STATUS.at(1, 0x20000), 8);
    });
    assert_eq!(c.check_bus(), Err(Error::Device(Fault::Compression(8))));
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
}
#[test]
fn model_configuration() {
    let cfg = ModelConfig {
        revision: 0x6005_0001,
        stall: Some(Stall::Reset),
    };
    let s = Sim::new(Display::new(cfg), DMA_BASE);
    let c = bind(s.mmio(), CFG).unwrap();
    assert_eq!(
        c.revision(),
        Err(Error::Unsupported(Unsupported::Revision(cfg.revision)))
    );
    s.with_device(|d, _| {
        d.inject(None);
        assert_eq!(d.config(), &cfg);
    });
}

#[test]
fn lost_events() {
    use hw::{Bound, time::us};
    for stall in [
        Stall::Reset,
        Stall::Flush,
        Stall::Frame,
        Stall::Halt,
        Stall::Drain,
    ] {
        let s = Sim::new(Display::default(), DMA_BASE);
        let mut cfg = CFG;
        let short = Bound::new(us(10), us(2));
        cfg.timeouts.reset = short;
        cfg.timeouts.frame = short;
        cfg.timeouts.halt = short;
        let mut c = bind(s.mmio(), cfg).unwrap();
        s.with_device(|d, _| d.inject(Some(stall)));
        let err = s
            .run(async {
                c.reset(&s).await?;
                c.configure(&s)?;
                c.commit(&s, &Frame::BLACK).await?;
                c.stop(&s).await
            })
            .unwrap_err();
        let expected = match stall {
            Stall::Halt => Wait::Halt,
            Stall::Drain => Wait::Drain,
            Stall::Flush | Stall::Frame => Wait::Frame,
            Stall::Reset => Wait::Reset,
        };
        assert!(matches!(err,Error::Timeout{waiting_for,..}if waiting_for==expected));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|d, _| d.inject(None));
        s.run(c.recover(&s)).unwrap();
        s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    }
}
#[test]
fn futures() {
    use hw::{NopHal, testing::ZeroMmio};
    let mut c = Controller::new(ZeroMmio, ZeroMmio, CFG).unwrap();
    let h = NopHal;
    let frame = Frame::BLACK;
    {
        let f = c.reset(&h);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = c.commit(&h, &frame);
        hw::testing::assert_send(&f);
        println!("commit {}", size_of_val(&f));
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
proptest! {
    #[test]
    fn grids(w in 1..8192_u32,h in 1..8192_u32){
        for(layout,f)in[(Layout::Ubwc,Format::Nv12),(Layout::Ubwc,Format::P010),(Layout::Tp10,Format::P010),(Layout::Ubwc,Format::Rgb(Rgb::Abgr8888))]{
            let g=Footprint::calculate(f,layout,w*2,h*2);
            if let Ok(g)=g{
                prop_assert!(g.bytes.iter().all(|v|v.trailing_zeros()>=12));
                prop_assert!(g.pitch.iter().all(|v|*v<=65535));
                prop_assert_eq!(g.total,g.bytes.iter().sum::<u32>());
            }
        }
    }
}

#[test]
fn ubwc_multirect() {
    use qcom_sde::{Multirect, pipe::multirect};
    let mut first = rgb(1280, 32, 0x1000);
    first.image.format = Format::Rgb(Rgb::Abgr8888);
    let grid = Footprint::calculate(first.image.format, Layout::Ubwc, 1280, 32).unwrap();
    first.image.planes[0].data.len = grid.total;
    let mut second = first;
    second.image.planes[0].data.addr = BusAddr(0x0010_0000);
    for y in [39, 40] {
        second.dst = Rect::new(0, y, 1280, 32);
        let primary = Plane {
            layout: Layout::Ubwc,
            ..Plane::new(Pipe::Dma, &first, 0)
        };
        let aux = Plane {
            layout: Layout::Ubwc,
            ..Plane::new(Pipe::Dma, &second, 1)
        };
        if y == 39 {
            assert_eq!(
                multirect(primary, aux),
                Err(Error::Invalid(Invalid::Multirect))
            );
            continue;
        }
        assert_eq!(multirect(primary, aux), Ok(Multirect::TimeDivision));
        let mut cfg = CFG;
        cfg.link.mode.hdisplay = 1280;
        cfg.link.mode.hsync_start = 1320;
        cfg.link.mode.hsync_end = 1340;
        cfg.link.mode.htotal = 1440;
        let sim = Sim::new(Display::default(), DMA_BASE);
        let mut ctl = bind(sim.mmio(), cfg).unwrap();
        sim.run(ctl.reset(&sim)).unwrap();
        ctl.configure(&sim).unwrap();
        sim.run(ctl.commit(
            &sim,
            &Frame {
                planes: &[primary, aux],
                ..Frame::BLACK
            },
        ))
        .unwrap();
        sim.with_device(|d, _| {
            assert_eq!(d.active(SSPP_MULTIRECT_OPMODE.at(1, 0x20000)), 7);
            assert_eq!(
                d.active(qcom_sde::regs::SSPP_SRC2_ADDR.at(1, 0x20000)),
                0x1000
            );
            assert_eq!(
                d.active(qcom_sde::regs::SSPP_SRC3_ADDR.at(1, 0x20000)),
                0x0010_0000
            );
        });
    }
}
#[test]
fn layouts() {
    let ok = |f, l| Packing::calculate(f, l).unwrap().format;
    assert_ne!(ok(Format::Nv21, Layout::Tiled) & (1 << 31), 0);
    assert_eq!(ok(Format::P010, Layout::Ubwc) & 0x60000, 0x40000);
    assert_eq!(ok(Format::P010, Layout::Tp10) & 0x60000, 0x20000);
    let mut config = CFG;
    config.tear = Some(Tear::new(1, 3));
    config.link.traffic = Traffic::Command;
    assert_eq!(config.validate(), Err(Error::Invalid(Invalid::Tear)));
    config = dsc_cfg();
    config.link.compression.as_mut().unwrap().version = dsc::Version::V1_2;
    assert_eq!(config.validate(), Err(Error::Invalid(Invalid::Compression)));
}

#[test]
fn cancelled_drain_blocks_frames_and_old_completion() {
    for stall in [Stall::Drain, Stall::Halt] {
        for pending in [false, true] {
            let s = Sim::new(Display::default(), DMA_BASE);
            let mut c = bind(s.mmio(), CFG).unwrap();
            s.run(c.reset(&s)).unwrap();
            c.configure(&s).unwrap();
            s.run(c.commit(&s, &Frame::BLACK)).unwrap();
            if pending {
                c.submit(&s, &Frame::BLACK).unwrap();
            }
            let irq = c.irq_handle().take_irq().unwrap();
            if pending {
                assert!(irq.complete(false));
            }
            s.with_device(|d, _| d.inject(Some(stall)));
            assert_eq!(s.run_within(hw::time::us(1), c.stop(&s)), None);
            assert!(!c.on_irq(&s, irq).unwrap());
            assert_eq!(c.pending(), pending);
            assert!(c.submit(&s, &Frame::BLACK).is_err());
            assert!(s.run(c.finish(&s)).is_err());
            assert_eq!(c.pending(), pending);
            s.with_device(|d, _| d.inject(None));
            s.run(c.stop(&s)).unwrap();
            assert_eq!(c.state(), State::Stopped);
            assert!(!c.pending());
            assert!(!c.on_irq(&s, irq).unwrap());
            s.run(c.reset(&s)).unwrap();
            c.configure(&s).unwrap();
            s.run(c.commit(&s, &Frame::BLACK)).unwrap();
        }
    }
}
