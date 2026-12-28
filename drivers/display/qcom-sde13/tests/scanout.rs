//! Register images, composition across the seam and recovery.
#![allow(clippy::decimal_bitwise_operands)]
mod common;
use common::LINK;
use dsi::Traffic;
use fb::{Format as Rgb, Geometry};
use hw::{BusAddr, DmaBuffer, Segment};
use qcom_sde13::{
    Color, Config, Controller, Error, Fault, Fill, Frame, Invalid, Layout, Pipe, Pipes, Plane,
    State, Tear, Unsupported, Wait, compression,
    regs::{
        CTL_DSC_ACTIVE, CTL_FETCH_PIPE_ACTIVE, CTL_LAYER_ACTIVE, CTL_TOP, DSC_CFG,
        DSC_CMN_MAIN_CNF, DSC_CTL, DSC_FLATNESS_QP, DSC_HRD_DELAYS, DSC_MAIN_CONF, DSC_MISC_SIZE,
        DSC_PICTURE_SIZE, DSC_RC_BUF_THRESH, DSC_RC_CONFIG, DSC_RC_MAX_QP, DSC_RC_MIN_QP,
        DSC_RC_OFFSETS_1, DSC_RC_OFFSETS_3, DSC_RC_RANGE_BPG_OFFSETS, DSC_SLICE_SIZE,
        DSC1_RC_MIN_QP, ENC_DF_CTRL, ENCODER, INTF_CONFIG2, INTF_MUX, INTF_TEAR_MDP_VSYNC_SEL,
        INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_SYNC_THRESH, INTF_TEAR_SYNC_WRCOUNT,
        INTF_TEAR_TEAR_CHECK_EN, INTF_TEAR_VSYNC_INIT_VAL, LM_BLEND0_CONST_ALPHA,
        LM_BLEND0_FG_SRC_SEL, LM_BLEND0_OP, LM_OP_MODE, LM_OUT_SIZE, LM1_BLEND0_FG_SRC_SEL, MIXER,
        PIPE, PPB_FIFO_SIZE_CFG, SSPP_CDP_CNTL, SSPP_CREQ_LUT_0, SSPP_SRC_FORMAT, SSPP_SRC_OP_MODE,
        SSPP_SRC_YSTRIDE0, SSPP_SRC0_ADDR, SSPP_UBWC_ERROR_STATUS, SSPP_UBWC_STATIC_CTRL, STAGE,
        UBWC_PREDICTION_MODE, UBWC_STATIC, VBIF_IN_RD_LIM_CONF0, VBIF_OUT_AXI_AMEMTYPE_CONF0,
        VBIF_XIN_HALT_CTRL0, VBIF_XIN_SRC_ERR, VBIF_XINL_QOS_LVL_REMAP, WRAPPER,
    },
};
use qcom_sde13_model::{BUS, Display, Stall, bind};
use scanout::{Alpha, Blend, Format, Image, Layer, Plane as Map, Rect};
use sim::{DMA_BASE, Sim, SimMmio};

const CFG: Config = Config::new(LINK, 3);
const STATE: Error = Error::Invalid(Invalid::State);
const BUSY: Error = Error::Invalid(Invalid::Busy);
type Engine = Controller<SimMmio<Display>, hw::Window<SimMmio<Display>>>;
fn ready() -> (Sim<Display>, Engine) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    (s, c)
}
fn rgb(w: u32, h: u32, addr: u64) -> Layer {
    Layer::full(Image::rgb(
        Geometry::new(w, h, w * 4, Rgb::Argb8888).unwrap(),
        Segment::new(BusAddr(addr), w * h * 4),
    ))
}

#[test]
fn production_panel_register_image() {
    let (s, mut c) = ready();
    s.with_device(|d, _| {
        for (r, v) in [
            (UBWC_STATIC, 0x103e),
            (UBWC_PREDICTION_MODE, 1),
            (CTL_TOP, 0xf002_0000),
            (CTL_DSC_ACTIVE, 3),
            (PPB_FIFO_SIZE_CFG, 636),
            (PPB_FIFO_SIZE_CFG.at(1, MIXER), 636),
            (DSC_CMN_MAIN_CNF, 0x83),
            // Three lines of latency, buffer end 1199, full index precision.
            (ENC_DF_CTRL.at(1, ENCODER), 3 | 1 << 12 | 1199 << 18),
            // Version 1.2, prediction, 8 bpp, 11 line bits, RGB, ten bits.
            (
                DSC_MAIN_CONF.at(1, ENCODER),
                2 << 28 | 1 << 20 | 128 << 10 | 11 << 6 | 1 << 4 | 10,
            ),
            (DSC_PICTURE_SIZE, 2772 << 16 | 1272),
            (DSC_SLICE_SIZE, 22 << 16 | 636),
            (DSC_MISC_SIZE, 636),
            (DSC_RC_OFFSETS_1, 13),
            (DSC_FLATNESS_QP, 7 | 16 << 5 | 8 << 10),
            (DSC_RC_CONFIG, 6 | 15 << 8 | 15 << 13 | 3 << 20 | 3 << 24),
            (DSC_RC_BUF_THRESH, 0x382a_1c0e),
            (DSC_RC_BUF_THRESH.at(3, 4), 126 << 8 | 125),
            // Minimum quantizers 0, 4, 5, 5 and 7.
            (DSC_RC_MIN_QP, 4 << 5 | 5 << 10 | 5 << 15 | 7 << 20),
            (DSC1_RC_MIN_QP, 4 << 5 | 5 << 10 | 5 << 15 | 7 << 20),
            (DSC_RC_MAX_QP, 8 | 8 << 5 | 9 << 10 | 10 << 15 | 11 << 20),
            // Offsets 2, 0, 0, -2 and -4.
            (DSC_RC_RANGE_BPG_OFFSETS, 2 | 62 << 18 | 60 << 24),
            (DSC_CFG, 0x3001),
            (DSC_CFG.at(1, WRAPPER), 0x3001),
            (DSC_CTL, 0),
            (DSC_CTL.at(1, WRAPPER), 1),
            (INTF_CONFIG2, 0x1001),
            (INTF_MUX, 0),
            (INTF_TEAR_MDP_VSYNC_SEL, 0),
            // 19.2 MHz over 2874 lines at 165 Hz.
            (INTF_TEAR_SYNC_CONFIG_VSYNC, 1 << 19 | 40),
            (INTF_TEAR_VSYNC_INIT_VAL, 2772),
            (INTF_TEAR_SYNC_THRESH, 0x0004_0004),
            (INTF_TEAR_SYNC_WRCOUNT, 2777),
            (INTF_TEAR_TEAR_CHECK_EN, 9),
        ] {
            assert_eq!(d.reg(r), v, "{:#x}", r.offset);
        }
        assert_eq!(d.reg(DSC_HRD_DELAYS) & 0xffff, 512);
        assert_eq!(d.reg(DSC_RC_OFFSETS_3) & 0xffff, 6144);
        // Memory type three, read limit 40 and level five for the clients
        // 1, 5, 9, 13, 14 and 15 only.
        assert_eq!(d.bus(VBIF_OUT_AXI_AMEMTYPE_CONF0), 0x0030_0030);
        assert_eq!(d.bus(VBIF_OUT_AXI_AMEMTYPE_CONF0.at(1, 4)), 0x3330_0030);
        assert_eq!(d.bus(VBIF_IN_RD_LIM_CONF0.at(3, 4)), 0x2828_2800);
        assert_eq!(d.bus(VBIF_XINL_QOS_LVL_REMAP.at(5, 4)), 0x5550_0050);
        assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 0);
        assert_eq!(d.forced(), 0);
    });
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, _| {
        // The panel's signal joins after the first start.
        assert_eq!(d.active(INTF_TEAR_SYNC_CONFIG_VSYNC), 1 << 19 | 40);
        assert_eq!(d.reg(INTF_TEAR_SYNC_CONFIG_VSYNC), 3 << 19 | 40);
        assert_eq!(d.active(CTL_LAYER_ACTIVE), 3);
        assert_eq!(d.active(LM_OUT_SIZE.at(1, MIXER)), 2772 << 16 | 636);
        assert_eq!(d.active(LM_OP_MODE), 0);
        assert_eq!(d.active(LM_OP_MODE.at(1, MIXER)), 1 << 31);
        assert_eq!(d.active(LM1_BLEND0_FG_SRC_SEL.at(10, STAGE)), 0xc0c0);
        assert_eq!(d.late(), [] as [usize; 0]);
    });
}

#[test]
fn composition_across_the_seam() {
    let (s, mut c) = ready();
    let mut buffer = s.alloc(256, 64);
    // Four columns in one row, then one translucent pixel.
    for (i, v) in [
        0xff10_2030,
        0xff40_5060,
        0xff70_8090,
        0xffa0_b0c0,
        0x80ff_0000,
    ]
    .into_iter()
    .enumerate()
    {
        buffer.write_u32_le(i * 4, v);
    }
    let map = Map::prepare(&buffer, 0, 256, 16).unwrap();
    let addr = map.data.addr.0;
    let mut base = rgb(4, 1, addr);
    base.dst = Rect::new(634, 9, 4, 1);
    base.transform.reflect_x = true;
    let mut dot = rgb(1, 1, addr + 16);
    dot.dst = Rect::new(636, 9, 1, 1);
    let planes = [
        Plane {
            blend: Blend {
                alpha: Alpha::Coverage,
                opacity: 255,
            },
            ..Plane::new(Pipe::Dma5, &dot, 3)
        },
        Plane::new(Pipe::Dma2, &base, 0),
    ];
    let fills = [
        // Dims everything except the two columns at the seam by half.
        Fill {
            stage: 7,
            rect: Rect::new(635, 0, 2, 20),
            color: Color {
                alpha: 128,
                ..Color::BLACK
            },
            exterior: true,
        },
    ];
    let frame = Frame {
        planes: &planes,
        fills: &fills,
        border: Color {
            green: 1000,
            ..Color::BLACK
        },
    };
    c.submit(&s, &frame).unwrap();
    assert_eq!(c.submit(&s, &frame), Err(BUSY));
    assert_eq!(c.autorefresh(1), Err(BUSY));
    assert!(s.irq_asserted());
    s.go(c.finish(&s)).unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(c.state(), State::Running);
    let wide = |v: u32| v << 2 | v >> 6;
    s.with_device(|d, cx| {
        let at = |x| d.sample(cx, x, 9).unwrap();
        assert_eq!(at(635), [0x70, 0x80, 0x90].map(wide));
        // Half red over 40 50 60 on the first column of the right mixer.
        assert_eq!(at(636), [0x282, 0xa0, 0xc0]);
        // The dimmed neighbours are half of a0 b0 c0 and of 10 20 30.
        assert_eq!(at(634), [319, 351, 384]);
        assert_eq!(at(637), [0x20, 0x40, 0x60]);
        // The border shows where no layer is, on both mixers.
        assert_eq!(d.sample(cx, 635, 10), Some([0, 1000, 0]));
        assert_eq!(d.sample(cx, 0, 0), Some([0, 498, 0]));
        assert_eq!(d.sample(cx, 1271, 2771), Some([0, 498, 0]));
        assert_eq!(d.sample(cx, 1272, 0), None);
        assert_eq!(d.sample(cx, 0, 2772), None);
        assert_eq!(d.active(CTL_FETCH_PIPE_ACTIVE), 0b10_0100);
        assert_eq!(d.active(LM_BLEND0_FG_SRC_SEL), 0xc002);
        assert_eq!(d.active(LM_BLEND0_FG_SRC_SEL.at(3, STAGE)), 0xc005);
        assert_eq!(d.active(LM_BLEND0_OP.at(3, STAGE)), 0x4000_0602);
        assert_eq!(d.active(LM_BLEND0_CONST_ALPHA.at(3, STAGE)), 0x03ff_0000);
    });
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.sample(cx, 636, 9), Some([0; 3]));
        assert_eq!(d.active(CTL_FETCH_PIPE_ACTIVE), 0);
    });
    s.go(c.stop(&s)).unwrap();
    map.complete(&buffer).unwrap();
}

#[test]
fn deep_and_compressed_buffers() {
    let (s, mut c) = ready();
    let mut deep = s.alloc(64, 64);
    // Blue 1, green 512, red 1022 in ARGB order.
    deep.write_u32_le(0, 3 << 30 | 1022 << 20 | 512 << 10 | 1);
    let map = Map::prepare(&deep, 0, 64, 64).unwrap();
    let image = Image {
        width: 1,
        height: 1,
        format: Format::Rgb(Rgb::Argb2101010),
        planes: [map, Map::EMPTY, Map::EMPTY, Map::EMPTY],
    };
    let deep_layer = Layer::full(image);
    let size = qcom_sde13::Footprint::calculate(1272, 2772).unwrap();
    let tiled = Layer::full(Image {
        width: 1272,
        height: 2772,
        format: Format::Rgb(Rgb::Abgr8888),
        planes: [
            Map::new(Segment::new(BusAddr(0x1000_0000), size.total), 0),
            Map::EMPTY,
            Map::EMPTY,
            Map::EMPTY,
        ],
    });
    let mut planes = [
        Plane {
            layout: Layout::Ubwc,
            ..Plane::new(Pipe::Dma0, &tiled, 0)
        },
        Plane::new(Pipe::Dma1, &deep_layer, 1),
    ];
    s.go(c.commit(
        &s,
        &Frame {
            planes: &planes,
            ..Frame::BLACK
        },
    ))
    .unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.sample(cx, 0, 0), Some([1022, 512, 1]));
        assert_eq!(d.active(SSPP_SRC_FORMAT) >> 30, 2);
        assert_eq!(d.active(SSPP_SRC_OP_MODE), 1 << 31 | 1);
        assert_eq!(d.active(SSPP_UBWC_STATIC_CTRL), 3 << 30);
        assert_eq!(d.active(SSPP_CDP_CNTL), 0xf);
        assert_eq!(d.active(SSPP_CDP_CNTL.at(1, PIPE)), 9);
        assert_eq!(d.active(SSPP_CREQ_LUT_0), 0x4455_6666);
        assert_eq!(
            d.active(SSPP_SRC_YSTRIDE0),
            size.pitch[0] | size.pitch[2] << 16
        );
        // Tiles follow the metadata.
        assert!(d.active(SSPP_SRC0_ADDR) > 0x1000_0000);
    });
    planes[0].layout = Layout::Linear;
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    assert!(matches!(
        c.submit(&s, &frame),
        Err(Error::Invalid(Invalid::Layer(_)))
    ));
    map.complete(&deep).unwrap();
}

#[test]
fn rejected_scenes_leave_the_registers_alone() {
    let mut cfg = CFG;
    cfg.pipes = Pipes::NONE.with(Pipe::Dma0);
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), cfg).unwrap();
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    let layer = rgb(16, 16, 4096);
    let mut wide = rgb(16, 16, 4096);
    wide.dst = Rect::new(0, 0, 32, 16);
    let mut opaque = rgb(16, 16, 4096);
    opaque.image.format = Format::Rgb(Rgb::Xrgb8888);
    let before = s.records().len();
    let one = Plane::new(Pipe::Dma0, &layer, 0);
    let pipe = Error::Unsupported(Unsupported::Pipe);
    let blend = Error::Invalid(Invalid::Blend);
    let cases: [(&[Plane<'_>], Error); 6] = [
        (&[Plane::new(Pipe::Dma1, &layer, 0)], pipe),
        (&[one, Plane { stage: 1, ..one }], pipe),
        (&[one, one], blend),
        (&[Plane { stage: 11, ..one }], blend),
        (
            &[Plane::new(Pipe::Dma0, &wide, 0)],
            Error::Invalid(Invalid::Layer(scanout::Invalid::Scale)),
        ),
        (
            &[Plane {
                blend: Blend {
                    alpha: Alpha::Coverage,
                    opacity: 9,
                },
                ..Plane::new(Pipe::Dma0, &opaque, 0)
            }],
            blend,
        ),
    ];
    for (planes, e) in cases {
        let frame = Frame {
            planes,
            ..Frame::BLACK
        };
        assert_eq!(c.submit(&s, &frame), Err(e));
    }
    let fills = [Fill {
        stage: 1,
        rect: Rect::new(1200, 0, 100, 10),
        color: Color::BLACK,
        exterior: false,
    }];
    let frame = Frame {
        fills: &fills,
        ..Frame::BLACK
    };
    assert_eq!(c.submit(&s, &frame), Err(blend));
    assert_eq!(s.records().len(), before);
}

#[test]
fn rejected_configurations() {
    let check = |cfg: Config| cfg.validate().map(|_| ()).unwrap_err();
    let mode = Error::Unsupported(Unsupported::Mode);
    let mut video = CFG;
    video.link.traffic = Traffic::Burst;
    assert_eq!(check(video), mode);
    let mut plain = CFG;
    plain.link.compression = None;
    assert_eq!(check(plain), mode);
    let mut single = CFG;
    single
        .link
        .compression
        .as_mut()
        .unwrap()
        .geometry
        .slice_width = 1272;
    assert_eq!(check(single), mode);
    let mut old = CFG;
    old.link.compression.as_mut().unwrap().version = dsc::Version::V1_1;
    assert_eq!(check(old), mode);
    for cfg in [
        Config { bank: 1, ..CFG },
        Config {
            pipes: Pipes::NONE,
            ..CFG
        },
    ] {
        assert_eq!(check(cfg), Error::Invalid(Invalid::Config));
    }
    let tear = Tear {
        clock_hz: 1000,
        ..Tear::PANEL
    };
    assert_eq!(check(Config { tear, ..CFG }), Error::Invalid(Invalid::Tear));
    assert_eq!(compression::initial_lines(LINK.compression.unwrap()), Ok(3));
    let s = Sim::new(Display::new(0xc000_0000), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    assert_eq!(
        s.go(c.reset(&s)),
        Err(Error::Unsupported(Unsupported::Revision(0xc000_0000)))
    );
}

#[test]
fn refresh_change_between_frames() {
    let (s, mut c) = ready();
    let mut slow = LINK;
    // The same totals at 60 Hz.
    slow.mode.clock_khz = 228_640;
    c.retime(&s, slow).unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(INTF_TEAR_SYNC_CONFIG_VSYNC), 1 << 19 | 111));
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    c.retime(&s, LINK).unwrap();
    assert_eq!(c.timing().refresh, 165);
    s.with_device(|d, _| assert_eq!(d.reg(INTF_TEAR_SYNC_CONFIG_VSYNC), 3 << 19 | 40));
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    let mut other = LINK;
    other.lanes = 3;
    assert_eq!(
        c.retime(&s, other),
        Err(Error::Unsupported(Unsupported::Mode))
    );
    c.autorefresh(2).unwrap();
    assert_eq!(c.retime(&s, slow), Err(BUSY));
    assert_eq!(c.submit(&s, &Frame::BLACK), Err(BUSY));
    c.autorefresh(0).unwrap();
    c.external_tear(false).unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(INTF_TEAR_SYNC_CONFIG_VSYNC), 1 << 19 | 40));
    assert_eq!(c.position().unwrap().frame, 2);
}

#[test]
fn lifecycle_order() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    assert_eq!(s.records().len(), 0);
    assert!(!c.handoff(&s).unwrap());
    assert_eq!(s.go(c.configure(&s)), Err(STATE));
    assert_eq!(c.submit(&s, &Frame::BLACK), Err(STATE));
    assert_eq!(c.poll(&s), Err(STATE));
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    assert_eq!(c.autorefresh(1), Err(STATE));
    assert_eq!(s.go(c.finish(&s)), Err(STATE));
    assert_eq!(s.go(c.reset(&s)), Err(STATE));
    s.go(c.stop(&s)).unwrap();
    s.go(c.stop(&s)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 0xe222);
        assert_eq!(d.reg(DSC_CTL.at(1, WRAPPER)), 15);
        assert_eq!(d.reg(INTF_MUX), 0xf000f);
    });
}

/// The bootloader shows its logo through a video pipe.
#[test]
fn firmware_display_is_drained_before_reset() {
    let s = Sim::new(Display::default(), DMA_BASE);
    s.with_device(|d, _| {
        d.set(INTF_TEAR_TEAR_CHECK_EN, 1);
        d.set(CTL_FETCH_PIPE_ACTIVE, 1 << 17);
    });
    let mut c = bind(s.mmio(), CFG).unwrap();
    assert_eq!(s.go(c.reset(&s)), Err(BUSY));
    assert!(c.handoff(&s).unwrap());
    assert_eq!(s.go(c.reset(&s)), Err(STATE));
    s.go(c.stop(&s)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 0xe222 | 1 << 4);
        assert_eq!(d.reg(CTL_FETCH_PIPE_ACTIVE), 0);
    });
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    // The client of the foreign pipe is not ours to release.
    s.with_device(|d, _| assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 1 << 4));
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
}

#[test]
fn timeouts_and_recovery() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    let inject = |v| s.with_device(|d, _| d.inject(v));
    let timeout = |r: Result<(), Error>, label| match r {
        Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, label),
        r => panic!("{r:?}"),
    };
    inject(Some(Stall::Reset));
    timeout(s.go(c.reset(&s)), Wait::Reset);
    inject(None);
    s.go(c.recover(&s)).unwrap();
    s.go(c.stop(&s)).unwrap();
    s.go(c.reset(&s)).unwrap();
    inject(Some(Stall::Halt));
    s.with_device(|d, _| d.set(qcom_sde13::regs::VBIF_XIN_HALT_CTRL1.at(1, BUS), 0));
    timeout(s.go(c.configure(&s)), Wait::Halt);
    inject(None);
    for stall in [Stall::Flush, Stall::Frame] {
        s.go(c.recover(&s)).unwrap();
        inject(Some(stall));
        timeout(s.go(c.commit(&s, &Frame::BLACK)), Wait::Frame);
        assert!(c.pending());
        assert_eq!(c.state(), State::Failed);
        inject(None);
    }
    s.go(c.recover(&s)).unwrap();
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
}

#[test]
fn faults_hold_the_frame() {
    let (s, mut c) = ready();
    let irq = c.irq_handle();
    c.submit(&s, &Frame::BLACK).unwrap();
    s.with_device(|d, _| d.raise(false, true, 0));
    let event = irq.take_irq().unwrap();
    assert!(event.pulse() && !event.torn());
    assert_eq!(c.on_irq(&s, event), Err(Error::Device(Fault::Underrun)));
    assert!(c.pending());
    // A late event cannot complete it.
    s.with_device(|d, _| d.raise(true, false, 0));
    assert_eq!(c.on_irq(&s, irq.take_irq().unwrap()), Ok(false));
    s.go(c.recover(&s)).unwrap();
    assert!(!c.pending());

    c.submit(&s, &Frame::BLACK).unwrap();
    s.with_device(|d, _| d.set(VBIF_XIN_SRC_ERR.at(1, BUS), 1 << 14 | 1));
    assert_eq!(s.go(c.finish(&s)), Err(Error::Device(Fault::Bus(1 << 14))));
    // The error of the foreign client stays for its owner.
    s.with_device(|d, _| assert_eq!(d.bus(VBIF_XIN_SRC_ERR), 1));
    s.go(c.recover(&s)).unwrap();
    s.with_device(|d, _| d.set(SSPP_UBWC_ERROR_STATUS.at(4, PIPE), 6));
    assert_eq!(
        c.submit(&s, &Frame::BLACK),
        Err(Error::Device(Fault::Compression(6)))
    );
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.go(c.commit(&s, &Frame::BLACK)), Err(Error::Gone));
    assert_eq!(s.go(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn cancelled_configuration_restarts() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.go(c.reset(&s)).unwrap();
    s.with_device(|d, _| d.inject(Some(Stall::Halt)));
    {
        let mut f = core::pin::pin!(c.configure(&s));
        assert!(hw::exec::step(f.as_mut()).is_pending());
    }
    assert_eq!(c.state(), State::Reset);
    s.with_device(|d, _| {
        assert_eq!(d.forced(), 0x3f);
        d.inject(None);
    });
    s.go(c.configure(&s)).unwrap();
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, _| assert_eq!(d.forced(), 0));
}

#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut c = Controller::new(hw::testing::ZeroMmio, hw::testing::ZeroMmio, CFG).unwrap();
    macro_rules! size {
        ($name:literal, $f:expr) => {{
            let f = $f;
            hw::testing::assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        }};
    }
    size!("reset", c.reset(&h));
    size!("configure", c.configure(&h));
    size!("commit", c.commit(&h, &Frame::BLACK));
    size!("stop", c.stop(&h));
    size!("recover", c.recover(&h));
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
