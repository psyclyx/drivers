//! Scaled layers and YUV on the video pipes.
#![allow(clippy::decimal_bitwise_operands)]
mod common;
use common::LINK;
use fb::{Format as Rgb, Mode};
use hw::{BusAddr, DmaBuffer, Segment, regmap::lookup, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_sde13::{
    Config, Controller, Error, Fault, Footprint, Frame, Invalid, Layout, Pipe, Pipes, Plane,
    Settings, Setup, Target, Timeouts, Unsupported,
    regs::{
        CTL, CTL_FETCH_PIPE_ACTIVE, CTL_PIPE_ACTIVE, LM_BLEND0_FG_SRC_SEL, PIPE, SDE,
        VBIF_IN_RD_LIM_CONF0, VBIF_XIN_HALT_CTRL0, VIG_CDP_CNTL, VIG_CREQ_LUT_0, VIG_CREQ_LUT_1,
        VIG_CSC_10_OP_MODE, VIG_CSC_COEFF_0, VIG_CSC_COEFF_1, VIG_CSC_COEFF_2, VIG_CSC_COEFF_3,
        VIG_CSC_COEFF_4, VIG_CSC_PRE_BIAS_0, VIG_CSC_PRE_BIAS_2, VIG_CSC_PRE_CLAMP_0, VIG_QOS_CTRL,
        VIG_QSEED3_DE_LPF_BLEND, VIG_QSEED3_DST_SIZE, VIG_QSEED3_OP_MODE,
        VIG_QSEED3_PHASE_STEP_UV_H, VIG_QSEED3_PHASE_STEP_UV_V, VIG_QSEED3_PHASE_STEP_Y_H,
        VIG_QSEED3_PHASE_STEP_Y_V, VIG_QSEED3_PRELOAD, VIG_QSEED3_SRC_SIZE_UV,
        VIG_QSEED3_SRC_SIZE_Y_RGB_A, VIG_SRC_FORMAT, VIG_SRC_OP_MODE, VIG_SRC_UNPACK_PATTERN,
        VIG_SRC_YSTRIDE0, VIG_SRC_YSTRIDE1, VIG_SRC0_ADDR, VIG_SRC1_ADDR, VIG_SRC2_ADDR,
        VIG_SRC3_ADDR, VIG_UBWC_ERROR_STATUS, VIG_UBWC_STATIC_CTRL,
    },
    scaler::{Conversion, Scaler},
};
use qcom_sde13_model::{BUS, Display, bind, monitor, writeback};
use scanout::{Format, Image, Layer, Matrix, Plane as Map, Range, Rect, Transform};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

const CFG: Config = {
    let mut c = Config::new(LINK, 3);
    c.pipes = Pipes::VIDEO.with(Pipe::Dma0);
    c
};
const BAD: Error = Error::Unsupported(Unsupported::Pipe);
const SCALE: Error = Error::Invalid(Invalid::Layer(scanout::Invalid::Scale));
type Engine = Controller<SimMmio<Display>, hw::Window<SimMmio<Display>>>;
fn ready() -> (Sim<Display>, Engine) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    (s, c)
}
/// A scaled layer of the whole image.
const fn layer(image: Image, dst: Rect) -> Layer {
    Layer {
        dst,
        matrix: Matrix::Bt709,
        ..Layer::full(image)
    }
}
const fn image(w: u32, h: u32, format: Format, planes: [Map; 3]) -> Image {
    Image {
        width: w,
        height: h,
        format,
        planes: [planes[0], planes[1], planes[2], Map::EMPTY],
    }
}
/// Addresses of a picture that no test samples.
const fn blank(w: u32, h: u32, format: Format) -> Image {
    let map = Map::new(Segment::new(BusAddr(0x1000_0000), 0x200_0000), w * 2);
    image(w, h, format, [map; 3])
}
const fn only<'a>(planes: &'a [Plane<'a>]) -> Frame<'a> {
    Frame {
        planes,
        ..Frame::BLACK
    }
}

/// 1080p video over the width of the panel.
#[test]
fn film_register_image() {
    let (s, mut c) = ready();
    let y = Map::new(Segment::new(BusAddr(0x1000_0000), 2048 * 1080), 2048);
    let uv = Map::new(Segment::new(BusAddr(0x1100_0000), 2048 * 540), 2048);
    let film = layer(
        image(1920, 1080, Format::Nv12, [y, uv, Map::EMPTY]),
        Rect::new(0, 100, 1272, 716),
    );
    s.go(c.commit(&s, &only(&[Plane::new(Pipe::Vig1, &film, 2)])))
        .unwrap();
    s.with_device(|d, _| {
        for (r, v) in [
            // Eight bits, two samples of two bytes, YUV, tight, chroma in
            // its own plane and 4:2:0.
            (
                VIG_SRC_FORMAT,
                0x3f | 1 << 9 | 1 << 12 | 1 << 15 | 1 << 17 | 2 << 19 | 3 << 23,
            ),
            (VIG_SRC_UNPACK_PATTERN, 0x0201),
            (VIG_SRC_OP_MODE, 1 << 31),
            (VIG_SRC0_ADDR, 0x1000_0000),
            (VIG_SRC1_ADDR, 0x1100_0000),
            (VIG_SRC2_ADDR, 0),
            (VIG_SRC_YSTRIDE0, 2048),
            (VIG_SRC_YSTRIDE1, 2048),
            // 1.5094 columns and 1.5084 lines, half of it for chroma.
            (VIG_QSEED3_PHASE_STEP_Y_H, 3_165_512),
            (VIG_QSEED3_PHASE_STEP_Y_V, 3_163_301),
            (VIG_QSEED3_PHASE_STEP_UV_H, 1_582_756),
            (VIG_QSEED3_PHASE_STEP_UV_V, 1_581_650),
            (VIG_QSEED3_PRELOAD, 0x0204_0204),
            (VIG_QSEED3_SRC_SIZE_Y_RGB_A, 1080 << 16 | 1920),
            (VIG_QSEED3_SRC_SIZE_UV, 540 << 16 | 960),
            (VIG_QSEED3_DST_SIZE, 716 << 16 | 1272),
            (VIG_QSEED3_DE_LPF_BLEND, 0x3ff0_0000),
            // Bilinear for luma and chroma, eight bits.
            (
                VIG_QSEED3_OP_MODE,
                1 | 1 << 12 | 1 << 14 | 3 << 16 | 3 << 24 | 1 << 31,
            ),
            (VIG_CSC_10_OP_MODE, 3),
            (VIG_CREQ_LUT_0, 0x6666_6666),
            (VIG_CREQ_LUT_1, 0x0011_2233),
            (VIG_QOS_CTRL, 1),
            (VIG_CDP_CNTL, 9),
        ] {
            assert_eq!(d.active(r.at(1, PIPE)), v, "{:#x}", r.offset);
        }
        assert_eq!(d.active(CTL_FETCH_PIPE_ACTIVE), 1 << 17);
        assert_eq!(d.active(CTL_PIPE_ACTIVE), 1 << 17);
        // Type one is VIG.
        let stage = LM_BLEND0_FG_SRC_SEL.at(2, qcom_sde13::regs::STAGE);
        assert_eq!(d.active(stage), 0xc041);
        // Clients 0, 4, 8 and 12 beside client 1.
        assert_eq!(d.bus(VBIF_IN_RD_LIM_CONF0), 0x2828);
        assert_eq!(d.bus(VBIF_IN_RD_LIM_CONF0.at(3, 4)), 0x28);
        assert_eq!(d.late(), [] as [usize; 0]);
    });
    s.go(c.stop(&s)).unwrap();
    s.with_device(|d, _| assert_eq!(d.bus(VBIF_XIN_HALT_CTRL0), 0x1113));
}

/// The table of Linux for limited BT.601.
#[test]
fn conversion_register_image() {
    let (s, mut c) = ready();
    let mut film = layer(blank(64, 64, Format::Nv21), Rect::from_size(64, 64));
    film.matrix = Matrix::Bt601;
    s.go(c.commit(&s, &only(&[Plane::new(Pipe::Vig0, &film, 0)])))
        .unwrap();
    s.with_device(|d, _| {
        // linux: sde_csc10_YUV2RGB_601L, its values shifted by seven.
        let q = |v: u32| v >> 7 & 0x1fff;
        for (r, v) in [
            (VIG_CSC_COEFF_0, q(0x12a00)),
            (VIG_CSC_COEFF_1, q(0x19880) | q(0x12a00) << 16),
            (VIG_CSC_COEFF_2, q(0xffff_9b80) | q(0xffff_3000) << 16),
            (VIG_CSC_COEFF_3, q(0x12a00) | q(0x20480) << 16),
            (VIG_CSC_COEFF_4, 0),
            (VIG_CSC_PRE_CLAMP_0, 0x40 << 16 | 0x3ac),
            (VIG_CSC_PRE_BIAS_0, 0xffc0),
            (VIG_CSC_PRE_BIAS_2, 0xfe00),
        ] {
            assert_eq!(d.active(r), v, "{:#x}", r.offset);
        }
        // The chroma needs the scaler without any scaling.
        assert_eq!(d.active(VIG_QSEED3_OP_MODE) & 1, 1);
        assert_eq!(d.active(VIG_QSEED3_PHASE_STEP_Y_H), 1 << 21);
    });
}

/// A white and a red half in any format, 8 x 4 pixels.
fn halves(s: &Sim<Display>, format: Format) -> (SimDma<Display>, Image) {
    let mut b = s.alloc(4096, 64);
    let base = b.bus_addr().0;
    // Luma, Cb and Cr of BT.709.
    let part = |x: usize| {
        if x < 4 {
            [235u8, 128, 128]
        } else {
            [63, 102, 240]
        }
    };
    let (dx, dy) = format.subsampling();
    let (dx, dy) = (dx as usize, dy as usize);
    let wide = format == Format::P010;
    let mut put = |at: usize, v: u8| {
        if wide {
            b.write_u8(at * 2, 0);
            b.write_u8(at * 2 + 1, v);
        } else {
            b.write_u8(at, v);
        }
    };
    // Rows of 64 samples, planes 16 rows apart.
    for y in 0..4 {
        for x in 0..8 {
            let [luma, blue, red] = part(x);
            let row = y * 64;
            match format {
                Format::Yuyv | Format::Uyvy => {
                    let n = usize::from(format == Format::Uyvy);
                    put(row + 2 * x + n, luma);
                    put(row + 2 * x + 1 - n, if x % 2 == 0 { blue } else { red });
                }
                _ => put(row + x, luma),
            }
            if x % dx != 0 || y % dy != 0 {
                continue;
            }
            let at = 1024 + y / dy * 64 + x / dx * 2;
            match format {
                Format::Nv12 | Format::Nv16 | Format::P010 => {
                    put(at, blue);
                    put(at + 1, red);
                }
                Format::Nv21 | Format::Nv61 => {
                    put(at, red);
                    put(at + 1, blue);
                }
                Format::Yuv420 | Format::Yvu420 => {
                    let second = [red, blue][usize::from(format == Format::Yvu420)];
                    let first = [blue, red][usize::from(format == Format::Yvu420)];
                    put(1024 + y / dy * 64 + x / dx, first);
                    put(1536 + y / dy * 64 + x / dx, second);
                }
                _ => {}
            }
        }
    }
    b.sync_for_device(0, 4096);
    let unit = if wide { 2 } else { 1 };
    let plane = |at: u64| {
        Map::new(
            Segment::new(BusAddr(base + at * u64::from(unit)), 512 * unit),
            64 * unit,
        )
    };
    let planes = [plane(0), plane(1024), plane(1536)];
    (b, image(8, 4, format, planes))
}

#[test]
fn every_format_shows_the_same_picture() {
    let (s, mut c) = ready();
    let mut seen: Option<Vec<_>> = None;
    for format in [
        Format::Nv12,
        Format::Nv21,
        Format::Nv16,
        Format::Nv61,
        Format::P010,
        Format::Yuyv,
        Format::Uyvy,
        Format::Yuv420,
        Format::Yvu420,
    ] {
        let (_memory, picture) = halves(&s, format);
        // Twice the size, with the edge at the seam of the mixers.
        let film = layer(picture, Rect::new(628, 10, 16, 8));
        s.go(c.commit(&s, &only(&[Plane::new(Pipe::Vig3, &film, 0)])))
            .unwrap();
        let rows: Vec<_> = s.with_device(|d, cx| {
            (0..16 * 8)
                .map(|i| d.sample(cx, 628 + i % 16, 10 + i / 16).unwrap())
                .collect()
        });
        assert_eq!(rows[0], [1019; 3], "{format:?}");
        assert_eq!([rows[8], rows[127]], [[1022, 2, 0]; 2], "{format:?}");
        // A mixture between the halves.
        assert!((100..1000).contains(&rows[7][1]), "{format:?}");
        assert_eq!(
            &rows,
            seen.get_or_insert_with(|| rows.clone()),
            "{format:?}"
        );
    }
}

#[test]
fn scaled_and_mirrored_rgb() {
    let (s, mut c) = ready();
    let mut b = s.alloc(256, 64);
    // Black, red, black, red, black, red, black, red.
    for x in 0..8 {
        b.write_u32_le(x * 4, 0xff00_0000 | if x % 2 == 1 { 0xff_0000 } else { 0 });
    }
    b.sync_for_device(0, 256);
    let map = Map::new(Segment::new(b.bus_addr(), 256), 256);
    let format = Format::Rgb(Rgb::Argb8888);
    let picture = image(8, 1, format, [map, Map::EMPTY, Map::EMPTY]);
    let mut show = |src: Rect, dst: Rect, reflect_x: bool, pipe: Pipe| {
        let l = Layer {
            src,
            transform: Transform {
                reflect_x,
                ..Transform::IDENTITY
            },
            ..layer(picture, dst)
        };
        s.go(c.commit(&s, &only(&[Plane::new(pipe, &l, 0)])))
            .unwrap();
        s.with_device(|d, cx| {
            let row = (dst.x1..dst.x2)
                .map(|x| d.sample(cx, x.cast_unsigned(), 0).unwrap()[0])
                .collect::<Vec<_>>();
            (row, d.active(VIG_QSEED3_OP_MODE.at(0, PIPE)))
        })
    };
    let pair = Rect::from_size(2, 1);
    let alpha = 1 << 10 | 1 << 14;
    let bilinear = 1 | 3 << 16 | 1 << 29 | 1 << 31;
    assert_eq!(
        show(pair, Rect::from_size(4, 1), false, Pipe::Vig0),
        (vec![0, 511, 1023, 1023], alpha | bilinear)
    );
    assert_eq!(
        show(pair, Rect::from_size(4, 1), true, Pipe::Vig0).0,
        [1023, 511, 0, 0]
    );
    // Every second pixel from the second one on.
    assert_eq!(
        show(
            Rect::new(1, 0, 6, 1),
            Rect::new(7, 0, 3, 1),
            false,
            Pipe::Vig0
        )
        .0,
        [1023; 3]
    );
    // One to one leaves the scaler off, as on a DMA pipe.
    let whole = Rect::from_size(8, 1);
    let direct = show(whole, whole, false, Pipe::Vig0);
    assert_eq!(direct.1, alpha);
    assert_eq!(direct.0, show(whole, whole, false, Pipe::Dma0).0);
}

#[test]
fn compressed_film() {
    let (s, mut c) = ready();
    for (format, layout, src) in [
        (Format::Nv12, Layout::Ubwc, 0x3f | 1 << 17),
        (Format::P010, Layout::Ubwc, 0x3f | 1 << 18 | 1 << 14),
        (Format::P010, Layout::Tp10, 0x3f | 1 << 17 | 1 << 14),
    ] {
        let size = Footprint::image(format, layout, 1920, 1080).unwrap();
        let data = Map::new(Segment::new(BusAddr(0x1000_0000), size.total), 0);
        let film = layer(
            image(1920, 1080, format, [data, Map::EMPTY, Map::EMPTY]),
            Rect::from_size(1272, 716),
        );
        let plane = Plane {
            layout,
            ..Plane::new(Pipe::Vig2, &film, 0)
        };
        s.go(c.commit(&s, &only(&[plane]))).unwrap();
        s.with_device(|d, _| {
            let at = |r: hw::Reg<u32>| d.active(r.at(2, PIPE));
            let common = 1 << 9 | 1 << 12 | 1 << 15 | 2 << 19 | 3 << 23 | 2 << 30;
            assert_eq!(at(VIG_SRC_FORMAT), src | common);
            assert_eq!(at(VIG_SRC_OP_MODE), 1 << 31 | 1);
            assert_eq!(at(VIG_UBWC_STATIC_CTRL), 0);
            assert_eq!(at(VIG_CDP_CNTL), 0xf);
            let [luma, chroma, first, second] = size.pitch;
            assert_eq!(at(VIG_SRC_YSTRIDE0), luma | first << 16);
            assert_eq!(at(VIG_SRC_YSTRIDE1), chroma | second << 16);
            // Luma metadata and tiles, then those of chroma.
            let order = [VIG_SRC2_ADDR, VIG_SRC0_ADDR, VIG_SRC3_ADDR, VIG_SRC1_ADDR].map(at);
            assert_eq!(order[0], 0x1000_0000);
            assert!(order.is_sorted() && order[3] < 0x1000_0000 + size.total);
        });
    }
    // The formats have one layout each.
    let layouts = Err(Error::Unsupported(Unsupported::Layout));
    for (format, layout) in [
        (Format::Nv12, Layout::Tp10),
        (Format::Nv21, Layout::Ubwc),
        (Format::Yuyv, Layout::Ubwc),
        (Format::Rgb(Rgb::Abgr8888), Layout::Tp10),
    ] {
        assert_eq!(Footprint::image(format, layout, 64, 64), layouts);
    }
    s.with_device(|d, _| d.set(VIG_UBWC_ERROR_STATUS.at(2, PIPE), 5));
    let fault = Err(Error::Device(Fault::Compression(5)));
    assert_eq!(c.submit(&s, &Frame::BLACK), fault);
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
}

#[test]
fn rejected_layers() {
    let (s, mut c) = ready();
    let film = blank(640, 480, Format::Nv12);
    let full = layer(film, Rect::from_size(640, 480));
    let mut check = |pipe, l: &Layer| c.submit(&s, &only(&[Plane::new(pipe, l, 0)]));
    // DMA pipes have neither scaler nor conversion.
    assert_eq!(check(Pipe::Dma0, &full), Err(BAD));
    let rgb = blank(64, 64, Format::Rgb(Rgb::Argb8888));
    let rgb = Image {
        planes: [Map::new(rgb.planes[0].data, 256); 4],
        ..rgb
    };
    let scaled = layer(rgb, Rect::from_size(65, 64));
    assert_eq!(check(Pipe::Dma0, &scaled), Err(SCALE));
    // Four times smaller and twenty times larger, no more.
    for (w, h) in [(159, 480), (640, 119)] {
        assert_eq!(
            check(Pipe::Vig0, &layer(film, Rect::from_size(w, h))),
            Err(SCALE)
        );
    }
    let mut tiny = layer(film, Rect::from_size(41, 40));
    tiny.src = Rect::from_size(2, 2);
    assert_eq!(check(Pipe::Vig0, &tiny), Err(SCALE));
    let mut odd = full;
    odd.src = Rect::new(1, 0, 638, 480);
    let chroma = Error::Invalid(Invalid::Layer(scanout::Invalid::Chroma));
    assert_eq!(check(Pipe::Vig0, &odd), Err(chroma));
    let mut cinema = full;
    cinema.matrix = Matrix::DciP3;
    let format = Err(Error::Unsupported(Unsupported::Format));
    assert_eq!(check(Pipe::Vig0, &cinema), format);
    let mut turned = full;
    turned.transform.rotate = true;
    turned.dst = Rect::from_size(480, 640);
    assert_eq!(check(Pipe::Vig0, &turned), Err(BAD));
    let mut wide = layer(blank(5124, 480, Format::Nv12), Rect::from_size(1272, 480));
    // More than 4:1 before the width of a line matters.
    assert_eq!(check(Pipe::Vig0, &wide), Err(SCALE));
    wide.image.width = 16384;
    wide.src = Rect::from_size(640, 480);
    let extent = Error::Invalid(Invalid::Layer(scanout::Invalid::Extent));
    assert_eq!(check(Pipe::Vig0, &wide), Err(extent));
    s.with_device(|d, _| assert_eq!(d.reg(VIG_SRC_FORMAT), 0));
    // The widest line of a pipe.
    let bounds = Rect::from_size(3840, 2160);
    for (w, ok) in [(5120, true), (5122, false)] {
        let film = layer(blank(w, 480, Format::Nv12), Rect::from_size(3840, 480));
        let planes = [Plane::new(Pipe::Vig0, &film, 0)];
        assert_eq!(only(&planes).validate(bounds, Pipes::VIDEO).is_ok(), ok);
    }
    // The panel does not own every pipe.
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut small = bind(s.mmio(), Config::new(LINK, 3)).unwrap();
    s.go(small.reset(&s)).unwrap();
    s.go(small.configure(&s)).unwrap();
    let planes = [Plane::new(Pipe::Vig0, &full, 0)];
    assert_eq!(small.submit(&s, &only(&planes)), Err(BAD));
}

/// 640 x 480 with 60 Hz.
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
    interlace: false,
    phsync: false,
    pvsync: false,
    width_mm: 0,
    height_mm: 0,
};

/// The monitor and the writer scale with the pipes they own.
#[test]
fn film_on_the_other_paths() {
    let (s, mut panel) = ready();
    let (_memory, picture) = halves(&s, Format::Nv12);
    let mut outside = monitor(
        s.mmio(),
        Settings {
            mode: VGA,
            wide: false,
            bank: 3,
            pipes: Pipes::NONE.with(Pipe::Vig1),
            timeouts: Timeouts::LINUX,
        },
    )
    .unwrap();
    // Twenty times, and exactly half.
    let film = layer(picture, Rect::new(100, 100, 160, 80));
    let planes = [Plane::new(Pipe::Vig1, &film, 0)];
    s.go(outside.start(&s, &only(&planes))).unwrap();
    s.go(outside.finish(&s)).unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.sample_path(cx, 1, 100, 100), Some([1019; 3]));
        assert_eq!(d.sample_path(cx, 1, 259, 179), Some([1022, 2, 0]));
        assert_eq!(d.sample_path(cx, 1, 260, 179), Some([0; 3]));
        assert_eq!(d.other(1, CTL_FETCH_PIPE_ACTIVE.at(1, CTL)), 1 << 17);
    });
    let mut writer = writeback(
        s.mmio(),
        Setup {
            bank: 3,
            pipes: Pipes::NONE.with(Pipe::Vig2),
            timeouts: Timeouts::LINUX,
        },
    )
    .unwrap();
    s.go(writer.start(&s)).unwrap();
    let copy = s.alloc(4096, 64);
    let to = Map::prepare(&copy, 0, 4096, 64).unwrap();
    let whole = image(
        4,
        2,
        Format::Rgb(Rgb::Xrgb8888),
        [to, Map::EMPTY, Map::EMPTY],
    );
    // Half the size.
    let film = layer(picture, Rect::from_size(4, 2));
    let planes = [Plane::new(Pipe::Vig2, &film, 0)];
    s.go(writer.write(&s, &only(&planes), &Target::new(&whole)))
        .unwrap();
    to.complete(&copy).unwrap();
    let row = [0, 4, 8, 12].map(|at| copy.read_u32_le(64 + at));
    assert_eq!(row, [0xfffe_fefe, 0xfffe_fefe, 0xffff_0000, 0xffff_0000]);
    s.with_device(|d, _| {
        // No deadline, no request priorities.
        assert_eq!(d.other(2, VIG_CREQ_LUT_0.at(2, PIPE)), 0);
        assert_eq!(d.other(2, VIG_QOS_CTRL.at(2, PIPE)), 0);
    });
    s.go(writer.stop(&s)).unwrap();
    s.go(outside.stop(&s)).unwrap();
    s.go(panel.stop(&s)).unwrap();
}

/// A target cannot be YUV, although the packing of sources knows it.
#[test]
fn no_yuv_destination() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let setup = Setup {
        bank: 3,
        pipes: Pipes::NONE.with(Pipe::Vig0),
        timeouts: Timeouts::LINUX,
    };
    let mut c = writeback(s.mmio(), setup).unwrap();
    s.go(c.start(&s)).unwrap();
    let whole = blank(64, 64, Format::Nv12);
    assert_eq!(
        c.submit(&s, &Frame::BLACK, &Target::new(&whole)),
        Err(Error::Unsupported(Unsupported::Format))
    );
}

fn run(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let film = layer(blank(64, 64, Format::P010), Rect::from_size(100, 100));
    let planes = [Plane::new(Pipe::Vig3, &film, 0)];
    let r = s
        .run_within(ms(1000), async {
            let mut c = bind(&m, CFG)?;
            c.reset(&s).await?;
            c.configure(&s).await?;
            c.commit(&s, &only(&planes)).await?;
            c.stop(&s).await
        })
        .expect("hung");
    (s, r)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, SDE).count(), 0);
    assert_eq!(audit::sync(&trace, SDE).count(), 0);
    println!("{} accesses with a video pipe", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

/// The map names each register of a DMA pipe for the video pipes too.
#[test]
fn register_names() {
    let mut count = 0;
    for row in SDE.iter().filter(|r| r.name.starts_with("SSPP_")) {
        for pipe in Pipe::ALL {
            let r = pipe.register(hw::Reg::new(row.offset));
            let hit = lookup(SDE, r.offset).unwrap();
            let prefix = if pipe.video().is_some() {
                "VIG_"
            } else {
                "SSPP_"
            };
            assert_eq!(
                hit.reg.name.strip_prefix(prefix),
                row.name.strip_prefix("SSPP_")
            );
            assert_eq!(hit.index, pipe.video().unwrap_or(pipe as usize));
            count += 1;
        }
    }
    assert_eq!(count, 320);
    assert_eq!(BUS & 0xffff, 0);
}

proptest! {
    /// Coefficients follow from the luma weights of the standards.
    #[test]
    fn conversions(matrix in 0usize..3, limited: bool) {
        let (kr, kb) = [(0.299, 0.114), (0.2126, 0.0722), (0.2627, 0.0593)][matrix];
        let matrix = [Matrix::Bt601, Matrix::Bt709, Matrix::Bt2020][matrix];
        let range = if limited { Range::Limited } else { Range::Full };
        let c = Conversion::calculate(matrix, range).unwrap();
        let (y, uv) = if limited { (255.0 / 219.0, 255.0 / 224.0) } else { (1.0, 1.0) };
        let kg = 1.0 - kr - kb;
        let rows = [
            y, 0.0, 2.0 * (1.0 - kr) * uv,
            y, -2.0 * (1.0 - kb) * kb / kg * uv, -2.0 * (1.0 - kr) * kr / kg * uv,
            y, 2.0 * (1.0 - kb) * uv, 0.0,
        ];
        for (got, want) in c.matrix.into_iter().zip(rows) {
            prop_assert!((f64::from(got) - want * 512.0).abs() < 1.01, "{got} {want}");
        }
    }

    /// The last output starts inside the source, and no step is lost to
    /// rounding by a whole pixel.
    #[test]
    fn steps_stay_inside(
        w in 1u32..2560, h in 1u32..2048, up in 1u32..2000, down in 1u32..2000,
    ) {
        let dst = Rect::from_size(up, down);
        let l = layer(blank(w * 2, h * 2, Format::Nv12), dst);
        let fits = |s: u32, d: u32| s <= d * 4 && d <= s * 20;
        let ok = fits(w * 2, up) && fits(h * 2, down);
        let r = Scaler::calculate(&l);
        prop_assert_eq!(r.is_ok(), ok);
        if let Ok(r) = r {
            let ends = [(up, w * 2), (down, h * 2), (up, w), (down, h)];
            for (step, (n, size)) in r.steps.into_iter().zip(ends) {
                let last = (u64::from(step) * u64::from(n - 1)) >> 21;
                prop_assert!(last < u64::from(size));
                let end = (u64::from(step) * u64::from(n)) >> 21;
                prop_assert!(end + 1 >= u64::from(size));
                prop_assert!(step < 1 << 24);
            }
        }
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
