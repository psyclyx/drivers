//! The monitor and writeback paths beside the panel.
#![allow(clippy::decimal_bitwise_operands)]
mod common;
use common::LINK;
use fb::{Format as Rgb, Geometry, Mode};
use hw::{BusAddr, DmaBuffer, Segment, time::ms};
use probe::{Faulty, Removal, audit, fault::DropWrites};
use qcom_sde13::{
    Blank, Color, Config, Error, Fault, Fill, Frame, Invalid, Layout, Monitor, Pipe, Pipes, Plane,
    Raster, Settings, Setup, Stage, Target, Timeouts, Unsupported, Wait, Writeback,
    regs::{
        CTL, CTL_INTF_ACTIVE, CTL_LAYER_ACTIVE, CTL_MERGE_3D_ACTIVE, CTL_TOP, CTL_WB_ACTIVE,
        INTF0_CONFIG, INTF0_CONFIG2, INTF0_HSYNC_CTL, INTF0_MUX, INTF0_PANEL_FORMAT,
        INTF0_POLARITY_CTL, INTF0_TIMING_ENGINE_EN, INTF0_VSYNC_PERIOD_F0, INTR_EN, MERGE,
        MERGE_3D_MODE, PAIR, PIPE, PPB_FIFO_SIZE_CFG, SDE, SSPP_QOS_CTRL, SSPP_SAFE_LUT,
        VBIF_IN_WR_LIM_CONF0, VBIF_XIN_HALT_CTRL0, VBIF_XIN_SRC_ERR, VBIF_XINL_QOS_LVL_REMAP,
        WB_DST_FORMAT, WB_DST_YSTRIDE0, WB_MUX, WB_OUT_IMAGE_SIZE, WB_OUT_SIZE, WB_OUT_XY,
    },
};
use qcom_sde13_model::{Display, Stall, bind, monitor, writeback};
use scanout::{Format, Image, Layer, Plane as Map, Rect};
use sim::{DMA_BASE, Sim, SimMmio};

type Bus = hw::Window<SimMmio<Display>>;
const BUSY: Error = Error::Invalid(Invalid::Busy);
const STATE: Error = Error::Invalid(Invalid::State);
/// CTA-861 mode 97, 3840 x 2160 at 60 Hz.
const UHD: Mode = Mode {
    clock_khz: 594_000,
    hdisplay: 3840,
    hsync_start: 4016,
    hsync_end: 4104,
    htotal: 4400,
    vdisplay: 2160,
    vsync_start: 2168,
    vsync_end: 2178,
    vtotal: 2250,
    interlace: false,
    phsync: true,
    pvsync: true,
    width_mm: 0,
    height_mm: 0,
};
/// CTA-861 mode 1 with negative pulses.
const VGA: Mode = Mode {
    clock_khz: 25_175,
    hdisplay: 640,
    hsync_start: 656,
    hsync_end: 752,
    htotal: 800,
    vdisplay: 480,
    vsync_start: 490,
    vsync_end: 492,
    vtotal: 525,
    phsync: false,
    pvsync: false,
    ..UHD
};
const OUTSIDE: Pipes = Pipes::NONE.with(Pipe::Dma2).with(Pipe::Dma3);
const COPY: Pipes = Pipes::NONE.with(Pipe::Dma4).with(Pipe::Dma5);
const fn settings(mode: Mode, wide: bool) -> Settings {
    Settings {
        mode,
        wide,
        bank: 3,
        pipes: OUTSIDE,
        timeouts: Timeouts::LINUX,
    }
}
const SETUP: Setup = Setup {
    bank: 3,
    pipes: COPY,
    timeouts: Timeouts::LINUX,
};
fn world() -> Sim<Display> {
    Sim::new(Display::default(), DMA_BASE)
}
fn on(s: &Sim<Display>, mode: Mode, wide: bool) -> Monitor<SimMmio<Display>, Bus> {
    let mut c = monitor(s.mmio(), settings(mode, wide)).unwrap();
    s.go(c.start(s, &Frame::BLACK)).unwrap();
    s.go(c.finish(s)).unwrap();
    c
}
fn writer(s: &Sim<Display>) -> Writeback<SimMmio<Display>, Bus> {
    let mut c = writeback(s.mmio(), SETUP).unwrap();
    s.go(c.start(s)).unwrap();
    c
}
const fn image(w: u32, h: u32, format: Rgb, map: Map) -> Image {
    Image {
        width: w,
        height: h,
        format: Format::Rgb(format),
        planes: [map, Map::EMPTY, Map::EMPTY, Map::EMPTY],
    }
}
const fn fill(stage: u8, rect: Rect, red: u16, green: u16) -> Fill {
    Fill {
        stage,
        rect,
        color: Color {
            red,
            green,
            ..Color::BLACK
        },
        exterior: false,
    }
}

#[test]
fn rasters() {
    let r = Raster::calculate(&UHD, true).unwrap();
    assert_eq!(
        r,
        Raster {
            hsync: 2200 << 16 | 44,
            period: 2250 * 2200,
            pulse: 10 * 2200,
            columns: 2199 << 16 | 280,
            start: 90 * 2200 + 280,
            end: 2250 * 2200 - 1,
            last: 90 * 2200 + 280 + 2160 * 2200 - 1,
            polarity: 0,
        }
    );
    let r = Raster::calculate(&VGA, false).unwrap();
    assert_eq!((r.hsync, r.columns), (800 << 16 | 96, 799 << 16 | 160));
    assert_eq!((r.polarity, r.pulse), (3, 1600));
    let odd = Mode { htotal: 801, ..VGA };
    assert!(Raster::calculate(&odd, false).is_ok());
    let mode = Err(Error::Unsupported(Unsupported::Mode));
    assert_eq!(Raster::calculate(&odd, true), mode);
    let interlace = Mode {
        interlace: true,
        ..VGA
    };
    assert_eq!(Raster::calculate(&interlace, false), mode);
    let timing = Err(Error::Invalid(Invalid::Timing));
    assert_eq!(Raster::calculate(&Mode { htotal: 0, ..VGA }, false), timing);
}

#[test]
fn rejected_settings() {
    let s = world();
    let wide = Mode {
        hdisplay: 5124,
        hsync_start: 5130,
        hsync_end: 5140,
        htotal: 5160,
        ..UHD
    };
    let mut none = settings(VGA, false);
    none.pipes = Pipes::NONE;
    let mut bank = settings(VGA, false);
    bank.bank = 1;
    for (cfg, e) in [
        (settings(wide, true), Invalid::Timing),
        (none, Invalid::Config),
        (bank, Invalid::Config),
    ] {
        assert_eq!(monitor(s.mmio(), cfg).err(), Some(Error::Invalid(e)));
    }
    let none = Setup {
        pipes: Pipes::NONE,
        ..SETUP
    };
    assert!(writeback(s.mmio(), none).is_err());
}

#[test]
fn uhd_monitor_beside_the_panel() {
    let s = world();
    let mut cfg = Config::new(LINK, 3);
    cfg.pipes = Pipes::NONE.with(Pipe::Dma0).with(Pipe::Dma1);
    let mut panel = bind(s.mmio(), cfg).unwrap();
    s.go(panel.reset(&s)).unwrap();
    s.go(panel.configure(&s)).unwrap();
    s.go(panel.commit(&s, &Frame::BLACK)).unwrap();
    let mut c = on(&s, UHD, true);
    s.with_device(|d, _| {
        for (r, v) in [
            (CTL_TOP.at(1, CTL), 0xf000_0000),
            (CTL_INTF_ACTIVE.at(1, CTL), 1),
            (CTL_INTF_ACTIVE, 2),
            (CTL_MERGE_3D_ACTIVE.at(1, CTL), 2),
            (CTL_LAYER_ACTIVE.at(1, CTL), 12),
            (MERGE_3D_MODE.at(1, MERGE), 3),
            (PPB_FIFO_SIZE_CFG.at(1, PAIR), 1920),
            (INTF0_HSYNC_CTL, 2200 << 16 | 44),
            (INTF0_VSYNC_PERIOD_F0, 4_950_000),
            (INTF0_CONFIG, 3 << 29),
            (INTF0_CONFIG2, 0x1000_0011),
            (INTF0_PANEL_FORMAT, 0x213f),
            (INTF0_POLARITY_CTL, 0),
            (INTF0_MUX, 2),
            (INTF0_TIMING_ENGINE_EN, 1),
        ] {
            assert_eq!(d.reg(r), v, "{:#x}", r.offset);
        }
    });
    let mut buffer = s.alloc(64, 64);
    for (i, v) in [0xff10_2030, 0xff40_5060].into_iter().enumerate() {
        buffer.write_u32_le(i * 4, v);
    }
    let map = Map::prepare(&buffer, 0, 64, 64).unwrap();
    let mut two = Layer::full(image(2, 1, Rgb::Argb8888, map));
    two.dst = Rect::new(1919, 5, 2, 1);
    let planes = [Plane::new(Pipe::Dma2, &two, 1)];
    let fills = [fill(0, Rect::from_size(3840, 2160), 500, 7)];
    let frame = Frame {
        planes: &planes,
        fills: &fills,
        ..Frame::BLACK
    };
    c.submit(&s, &frame).unwrap();
    assert_eq!(c.submit(&s, &frame), Err(BUSY));
    // The panel continues while the monitor waits for its blank.
    s.go(panel.commit(&s, &Frame::BLACK)).unwrap();
    assert!(c.pending());
    s.go(c.finish(&s)).unwrap();
    let wide = |v: u32| v << 2 | v >> 6;
    s.with_device(|d, cx| {
        let at = |x, y| d.sample_path(cx, 1, x, y);
        assert_eq!(at(1919, 5), Some([0x10, 0x20, 0x30].map(wide)));
        assert_eq!(at(1920, 5), Some([0x40, 0x50, 0x60].map(wide)));
        assert_eq!(at(1921, 5), Some([500, 7, 0]));
        assert_eq!(at(0, 0), Some([500, 7, 0]));
        assert_eq!(at(3839, 2159), Some([500, 7, 0]));
        assert_eq!(at(3840, 0), None);
        assert_eq!(d.sample(cx, 0, 0), Some([0; 3]));
        // Landscape row of the safe table for the monitor's pipe.
        assert_eq!(d.other(1, SSPP_SAFE_LUT.at(2, PIPE)), 0xfff0);
        assert_eq!(d.late(), [] as [usize; 0]);
    });
    let p = c.position().unwrap();
    assert!(p.frame >= 2);
    assert_eq!(p.underruns, 0);
    s.go(c.stop(&s)).unwrap();
    map.complete(&buffer).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(INTF0_TIMING_ENGINE_EN), 0);
        assert_eq!(d.reg(INTF0_MUX), 0xf000f);
        assert_eq!(d.reg(MERGE_3D_MODE.at(1, MERGE)), 0);
        // Only the monitor's clients stay halted.
        assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 1 << 9 | 1 << 13);
        // The panel keeps its interrupts.
        assert_eq!(d.reg(INTR_EN), 1 << 26);
    });
    s.go(panel.commit(&s, &Frame::BLACK)).unwrap();
    // The path starts again.
    s.go(c.start(&s, &frame)).unwrap();
    s.go(c.finish(&s)).unwrap();
    s.go(c.stop(&s)).unwrap();
    s.go(panel.stop(&s)).unwrap();
}

#[test]
fn small_monitor_on_one_mixer() {
    let s = world();
    let mut c = on(&s, VGA, false);
    let fills = [fill(4, Rect::new(630, 470, 10, 10), 1023, 1)];
    let frame = Frame {
        fills: &fills,
        ..Frame::BLACK
    };
    c.submit(&s, &frame).unwrap();
    s.go(c.finish(&s)).unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.sample_path(cx, 1, 639, 479), Some([1023, 1, 0]));
        assert_eq!(d.sample_path(cx, 1, 629, 479), Some([0; 3]));
        assert_eq!(d.sample_path(cx, 1, 640, 0), None);
        assert_eq!(d.other(1, CTL_LAYER_ACTIVE.at(1, CTL)), 4);
        assert_eq!(d.other(1, CTL_MERGE_3D_ACTIVE.at(1, CTL)), 0);
        assert_eq!(d.reg(INTF0_POLARITY_CTL), 3);
        assert_eq!(d.reg(INTF0_CONFIG2), 0x1000_0010);
    });
    // Foreign pipes are refused.
    let layer = Layer::full(Image::rgb(
        Geometry::new(4, 4, 16, Rgb::Argb8888).unwrap(),
        Segment::new(BusAddr(4096), 64),
    ));
    let planes = [Plane::new(Pipe::Dma0, &layer, 0)];
    let foreign = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    let pipe = Error::Unsupported(Unsupported::Pipe);
    assert_eq!(c.submit(&s, &foreign), Err(pipe));
    s.go(c.stop(&s)).unwrap();
}

#[test]
fn monitor_events() {
    let s = world();
    let mut c = on(&s, VGA, false);
    let irq = c.irq_handle();
    let quiet = Blank {
        vsync: false,
        underrun: false,
        latched: true,
    };
    assert_eq!(irq.take_irq().unwrap(), quiet);
    c.submit(&s, &Frame::BLACK).unwrap();
    // A blank before the update was consumed releases nothing.
    let early = Blank {
        vsync: true,
        underrun: false,
        latched: false,
    };
    assert_eq!(c.on_irq(&s, early), Ok(false));
    assert!(c.pending());
    s.go(c.finish(&s)).unwrap();
    assert_eq!(s.go(c.finish(&s)), Err(STATE));
    let under = Blank {
        underrun: true,
        ..quiet
    };
    assert_eq!(c.on_irq(&s, under), Err(Error::Device(Fault::Underrun)));
    assert_eq!(c.state(), Stage::Failed);
    assert_eq!(c.submit(&s, &Frame::BLACK), Err(STATE));
    assert_eq!(s.go(c.start(&s, &Frame::BLACK)), Err(STATE));
    s.go(c.stop(&s)).unwrap();
    assert_eq!(c.on_irq(&s, under), Ok(false));
    // Errors of the path's own clients only.
    s.go(c.start(&s, &Frame::BLACK)).unwrap();
    s.go(c.finish(&s)).unwrap();
    s.with_device(|d, _| d.set(VBIF_XIN_SRC_ERR.at(1, qcom_sde13_model::BUS), 1 << 1));
    c.submit(&s, &Frame::BLACK).unwrap();
    s.with_device(|d, _| d.set(VBIF_XIN_SRC_ERR.at(1, qcom_sde13_model::BUS), 1 << 9));
    assert_eq!(s.go(c.finish(&s)), Err(Error::Device(Fault::Bus(1 << 9))));
    s.go(c.stop(&s)).unwrap();
}

#[test]
fn stalls() {
    let timeout = |r: Result<(), Error>, w: Wait| {
        assert!(
            matches!(r, Err(Error::Timeout { waiting_for, .. }) if waiting_for == w),
            "{r:?}"
        );
    };
    for (stall, wait) in [(Stall::Reset, Wait::Reset), (Stall::Halt, Wait::Halt)] {
        let s = world();
        s.with_device(|d, _| d.inject(Some(stall)));
        let mut c = monitor(s.mmio(), settings(VGA, false)).unwrap();
        timeout(s.go(c.start(&s, &Frame::BLACK)), wait);
        let mut w = writeback(s.mmio(), SETUP).unwrap();
        timeout(s.go(w.start(&s)), wait);
        // Buffers stay with the device until the clients have stopped.
        timeout(s.go(c.stop(&s)), wait);
        assert_eq!(c.state(), Stage::Failed);
        s.with_device(|d, _| d.inject(None));
        s.go(c.stop(&s)).unwrap();
        s.go(w.stop(&s)).unwrap();
        assert_eq!((c.state(), w.state()), (Stage::Stopped, Stage::Stopped));
    }
    for stall in [Stall::Flush, Stall::Frame] {
        let s = world();
        let mut c = on(&s, VGA, false);
        s.with_device(|d, _| d.inject(Some(stall)));
        c.submit(&s, &Frame::BLACK).unwrap();
        timeout(s.go(c.finish(&s)), Wait::Frame);
        assert!(c.pending());
        // Without a pixel clock the bus halt still ends the accesses.
        s.go(c.stop(&s)).unwrap();
        assert!(!c.pending());
        s.with_device(|d, _| d.inject(None));
        s.go(c.start(&s, &Frame::BLACK)).unwrap();
        s.go(c.finish(&s)).unwrap();
    }
}

#[test]
fn running_engine_is_not_taken_over() {
    let s = world();
    s.with_device(|d, _| d.set(INTF0_TIMING_ENGINE_EN, 1));
    let mut c = monitor(s.mmio(), settings(VGA, false)).unwrap();
    assert_eq!(s.go(c.start(&s, &Frame::BLACK)), Err(BUSY));
    assert_eq!(c.state(), Stage::Attached);
}

#[test]
fn composition_in_memory() {
    let s = world();
    let mut c = writer(&s);
    let mut source = s.alloc(64, 64);
    source.write_u32_le(0, 0xff10_2030);
    source.write_u32_le(4, 0xff40_5060);
    let from = Map::prepare(&source, 0, 64, 64).unwrap();
    let mut two = Layer::full(image(2, 1, Rgb::Argb8888, from));
    two.dst = Rect::new(1, 1, 2, 1);
    let planes = [Plane::new(Pipe::Dma4, &two, 1)];
    let fills = [fill(0, Rect::from_size(4, 3), 1023, 0)];
    let frame = Frame {
        planes: &planes,
        fills: &fills,
        ..Frame::BLACK
    };
    for (format, red, pixels) in [
        (Rgb::Xrgb8888, 0xffff_0000, [0xff10_2030, 0xff40_5060]),
        (Rgb::Abgr8888, 0xff00_00ff, [0xff30_2010, 0xff60_5040]),
        (Rgb::Rgbx8888, 0xff00_00ff, [0x1020_30ff, 0x4050_60ff]),
        (
            Rgb::Argb2101010,
            0xfff0_0000,
            [
                3 << 30 | 0x40 << 20 | 0x80 << 10 | 0xc0,
                3 << 30 | 0x101 << 20 | 0x141 << 10 | 0x181,
            ],
        ),
    ] {
        let mut copy = s.alloc(4096, 64);
        for i in 0..1024 {
            copy.write_u32_le(i * 4, 0x1234_5678);
        }
        let to = Map::prepare(&copy, 0, 4096, 256).unwrap();
        let whole = image(8, 6, format, to);
        // Four by three pixels at column two and row one.
        let target = Target {
            image: &whole,
            rect: Rect::new(2, 1, 4, 3),
        };
        s.go(c.write(&s, &frame, &target)).unwrap();
        assert!(!c.pending());
        to.complete(&copy).unwrap();
        let at = |x: usize, y: usize| copy.read_u32_le(y * 256 + x * 4);
        assert_eq!([at(3, 2), at(4, 2)], pixels, "{format:?}");
        assert_eq!([at(2, 1), at(5, 3), at(2, 2)], [red; 3], "{format:?}");
        for (x, y) in [(1, 1), (6, 1), (2, 0), (2, 4)] {
            assert_eq!(at(x, y), 0x1234_5678);
        }
    }
    from.complete(&source).unwrap();
    s.with_device(|d, _| {
        for (r, v) in [
            (CTL_TOP.at(2, CTL), 0xf000_0000),
            (CTL_WB_ACTIVE.at(2, CTL), 4),
            (CTL_INTF_ACTIVE.at(2, CTL), 0),
            (CTL_LAYER_ACTIVE.at(2, CTL), 16),
            // Opaque ten-bit pixels.
            (WB_DST_FORMAT, 1 << 21 | 0x0002_77ff),
            (WB_DST_YSTRIDE0, 256),
            (WB_OUT_IMAGE_SIZE, 6 << 16 | 8),
            (WB_OUT_SIZE, 3 << 16 | 4),
            (WB_OUT_XY, 1 << 16 | 2),
            (WB_MUX, 4),
            // No deadline, so no danger signal.
            (SSPP_QOS_CTRL.at(4, PIPE), 0),
            (SSPP_SAFE_LUT.at(4, PIPE), 0xffff),
        ] {
            assert_eq!(d.other(2, r), v, "{:#x}", r.offset);
        }
        // Client 6: level three and 32 writes. Clients 14 and 15: level three.
        assert_eq!(d.bus(VBIF_XINL_QOS_LVL_REMAP), 3 << 24);
        assert_eq!(d.bus(VBIF_XINL_QOS_LVL_REMAP.at(15, 4)), 0x3300_0000);
        assert_eq!(d.bus(VBIF_IN_WR_LIM_CONF0.at(1, 4)), 0x20 << 16);
    });
    s.go(c.stop(&s)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(WB_MUX), 15);
        assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 1 << 6 | 1 << 14 | 1 << 15);
    });
}

#[test]
fn wide_composition_uses_both_mixers() {
    let s = world();
    let mut c = writer(&s);
    let copy = s.alloc(3000 * 4 * 2, 64);
    let to = Map::prepare(&copy, 0, 3000 * 4 * 2, 12_000).unwrap();
    let whole = image(3000, 2, Rgb::Argb8888, to);
    let fills = [fill(0, Rect::new(1499, 0, 2, 2), 1023, 1023)];
    let frame = Frame {
        fills: &fills,
        ..Frame::BLACK
    };
    s.go(c.write(&s, &frame, &Target::new(&whole))).unwrap();
    to.complete(&copy).unwrap();
    let at = |x: usize| copy.read_u32_le(12_000 + x * 4);
    assert_eq!(
        [1498, 1499, 1500, 1501, 2999].map(at),
        [
            0xff00_0000,
            0xffff_ff00,
            0xffff_ff00,
            0xff00_0000,
            0xff00_0000
        ]
    );
    s.with_device(|d, _| {
        assert_eq!(d.other(2, CTL_LAYER_ACTIVE.at(2, CTL)), 48);
        assert_eq!(d.other(2, MERGE_3D_MODE.at(2, MERGE)), 3);
    });
}

#[test]
fn writeback_order_and_faults() {
    let s = world();
    let copy = s.alloc(4096, 64);
    let to = Map::prepare(&copy, 0, 4096, 64).unwrap();
    let whole = image(16, 16, Rgb::Argb8888, to);
    let target = Target::new(&whole);
    let mut c = writeback(s.mmio(), SETUP).unwrap();
    assert_eq!(c.submit(&s, &Frame::BLACK, &target), Err(STATE));
    assert_eq!(c.poll(&s), Err(STATE));
    s.go(c.start(&s)).unwrap();
    assert_eq!(s.go(c.start(&s)), Err(STATE));
    assert_eq!(c.poll(&s), Ok(false));
    let outside = Target {
        image: &whole,
        rect: Rect::new(4, 0, 16, 16),
    };
    let bad = Error::Invalid(Invalid::Mapping);
    assert_eq!(c.submit(&s, &Frame::BLACK, &outside), Err(bad));
    // The scene is as large as the destination rectangle.
    let fills = [fill(0, Rect::new(8, 0, 9, 1), 1, 1)];
    let big = Frame {
        fills: &fills,
        ..Frame::BLACK
    };
    let blend = Error::Invalid(Invalid::Blend);
    assert_eq!(c.submit(&s, &big, &target), Err(blend));
    s.with_device(|d, _| d.inject(Some(Stall::Frame)));
    c.submit(&s, &Frame::BLACK, &target).unwrap();
    assert_eq!(c.submit(&s, &Frame::BLACK, &target), Err(BUSY));
    assert!(c.pending());
    s.go(c.stop(&s)).unwrap();
    s.go(c.start(&s)).unwrap();
    assert!(matches!(
        s.go(c.write(&s, &Frame::BLACK, &target)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    s.with_device(|d, _| d.inject(None));
    s.go(c.stop(&s)).unwrap();
    s.go(c.start(&s)).unwrap();
    s.go(c.write(&s, &Frame::BLACK, &target)).unwrap();
    s.with_device(|d, _| d.set(VBIF_XIN_SRC_ERR.at(1, qcom_sde13_model::BUS), 1 << 6));
    assert_eq!(
        c.submit(&s, &Frame::BLACK, &target),
        Err(Error::Device(Fault::Bus(1 << 6)))
    );
    s.go(c.stop(&s)).unwrap();
    to.complete(&copy).unwrap();
}

#[test]
fn cancellation() {
    // Drop every operation at each of its waits, then stop.
    let mut cuts = 0;
    for steps in 1..40 {
        let s = world();
        s.with_device(|d, _| d.inject(Some(Stall::Halt)));
        let mut c = monitor(s.mmio(), settings(VGA, false)).unwrap();
        {
            let mut f = core::pin::pin!(c.start(&s, &Frame::BLACK));
            for _ in 0..steps {
                if hw::exec::step(f.as_mut()).is_ready() {
                    break;
                }
                cuts += 1;
            }
        }
        s.with_device(|d, _| d.inject(None));
        s.go(c.stop(&s)).unwrap();
        s.go(c.start(&s, &Frame::BLACK)).unwrap();
        c.pending().then(|| s.go(c.finish(&s)).unwrap());
        {
            let mut f = core::pin::pin!(c.stop(&s));
            assert!(hw::exec::step(f.as_mut()).is_pending());
        }
        assert_eq!(c.state(), Stage::Stopping);
        s.go(c.stop(&s)).unwrap();
    }
    assert!(cuts > 0);
}

fn both(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = world();
    let m = Faulty::new(s.mmio(), plan);
    let copy = s.alloc(4096, 64);
    let to = Map::prepare(&copy, 0, 4096, 64).unwrap();
    let whole = image(16, 16, Rgb::Argb8888, to);
    let layer = Layer::full(image(16, 16, Rgb::Argb8888, to));
    let planes = [Plane::new(Pipe::Dma3, &layer, 0)];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    let r = s
        .run_within(ms(2000), async {
            let mut c = monitor(&m, settings(VGA, false))?;
            c.start(&s, &frame).await?;
            c.finish(&s).await?;
            c.submit(&s, &Frame::BLACK)?;
            c.finish(&s).await?;
            c.position()?;
            let mut w = writeback(&m, SETUP)?;
            w.start(&s).await?;
            w.write(&s, &Frame::BLACK, &Target::new(&whole)).await?;
            c.stop(&s).await?;
            w.stop(&s).await
        })
        .expect("hung");
    (s, r)
}

#[test]
fn audit_and_removal_of_both_paths() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = both(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SDE).count(), 0);
    assert_eq!(audit::sync(&trace, SDE).count(), 0);
    println!("{} accesses of both paths", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match both(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

#[test]
fn lost_interrupt_enable() {
    let s = world();
    let blocked = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: INTR_EN.offset,
        },
    );
    let mask = Err(Error::Device(Fault::InterruptMask));
    let mut c = monitor(&blocked, settings(VGA, false)).unwrap();
    assert_eq!(s.go(c.start(&s, &Frame::BLACK)), mask);
    let mut w = writeback(&blocked, SETUP).unwrap();
    assert_eq!(s.go(w.start(&s)), mask);
}

#[test]
fn compressed_sources() {
    // The writer accepts no compressed destination, but the planes can be.
    let s = world();
    let mut c = on(&s, VGA, false);
    let size = qcom_sde13::Footprint::calculate(64, 64).unwrap();
    let tiled = Layer::full(image(
        64,
        64,
        Rgb::Abgr8888,
        Map::new(Segment::new(BusAddr(0x1000_0000), size.total), 0),
    ));
    let planes = [Plane {
        layout: Layout::Ubwc,
        ..Plane::new(Pipe::Dma2, &tiled, 0)
    }];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    c.submit(&s, &frame).unwrap();
    s.go(c.finish(&s)).unwrap();
    s.go(c.stop(&s)).unwrap();
}

#[test]
fn path_futures() {
    let h = hw::NopHal::new();
    let z = hw::testing::ZeroMmio;
    let mut c = Monitor::new(z, z, settings(UHD, true)).unwrap();
    let mut w = Writeback::new(z, z, SETUP).unwrap();
    let whole = image(16, 16, Rgb::Argb8888, Map::EMPTY);
    let target = Target::new(&whole);
    macro_rules! size {
        ($name:literal, $f:expr) => {{
            let f = $f;
            hw::testing::assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        }};
    }
    size!("monitor start", c.start(&h, &Frame::BLACK));
    size!("monitor finish", c.finish(&h));
    size!("monitor stop", c.stop(&h));
    size!("writeback start", w.start(&h));
    size!("writeback write", w.write(&h, &Frame::BLACK, &target));
    size!("writeback stop", w.stop(&h));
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
