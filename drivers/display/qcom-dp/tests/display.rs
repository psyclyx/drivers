//! This source and the monitor path of the display engine in one system.
mod common;
use common::{BEST, Bounded, clean_board, config, video};
use hw::{Instant, Window};
use qcom_dp::{Controller, Error, Invalid, Pin, Request, State, regs};
use qcom_dp_model::{Board, Monitor as Sink, PHY};
use qcom_sde13::{
    Frame, Monitor, Pipe, Pipes, Plane, Settings,
    regs::{
        CTL, CTL_PIPE_ACTIVE, INTF0_ACTIVE_HCTL, INTF0_CONFIG2, INTF0_DISPLAY_V_START_F0,
        INTF0_HSYNC_CTL, INTF0_POLARITY_CTL, INTF0_TIMING_ENGINE_EN, INTF0_VSYNC_PERIOD_F0,
        INTF0_VSYNC_PULSE_WIDTH_F0,
    },
};
use qcom_sde13_model::{Display, monitor};
use scanout::{Format, Image, Layer, Matrix, Plane as Map, Rect};
use sim::{Ctx, DMA_BASE, Device, Sim, SimMmio, Width};

/// Place of the source and its PHY in the simulated mapping.
const DP: usize = 0x40_0000;

/// Display engine and source with what connects them: the pixel clock, the
/// raster and the width of the bus.
struct Rig {
    engine: Display,
    source: Board,
    errors: Vec<&'static str>,
}
impl Rig {
    fn rule(&mut self, ok: bool, what: &'static str) {
        if !ok {
            self.errors.push(what);
        }
    }
    fn running(&self) -> bool {
        self.engine.reg(INTF0_TIMING_ENGINE_EN) & 1 != 0
    }
    /// The engine and the source describe the same raster. The engine ends
    /// each line and frame with its last pixel, so its back porch holds the
    /// front porch too. linux: drm_mode_to_intf_timing_params.
    fn agree(&self) -> bool {
        let e = |r| self.engine.reg(r);
        let d = |r| self.source.get(r);
        let wide = d(regs::MMSS_DP_INTF_CONFIG) >> 4 & 1;
        let line = e(INTF0_HSYNC_CTL) >> 16;
        let (total, sync, size) = (
            d(regs::DP_TOTAL_HOR_VER),
            d(regs::DP_HSYNC_VSYNC_WIDTH_POLARITY),
            d(regs::DP_ACTIVE_HOR_VER),
        );
        let columns = e(INTF0_ACTIVE_HCTL);
        let first = columns & 0xffff;
        line << wide == total & 0xffff
            && e(INTF0_VSYNC_PERIOD_F0) == line * (total >> 16)
            && (e(INTF0_HSYNC_CTL) & 0xffff) << wide == sync & 0x7fff
            && e(INTF0_VSYNC_PULSE_WIDTH_F0) == line * (sync >> 16 & 0x7fff)
            && e(INTF0_POLARITY_CTL) & 3 == (sync >> 15 & 1) | sync >> 31 << 1
            && first << wide == (total & 0xffff) - (size & 0xffff)
            && ((columns >> 16) + 1 - first) << wide == size & 0xffff
            && e(INTF0_DISPLAY_V_START_F0) == line * ((total >> 16) - (size >> 16)) + first
            && e(INTF0_CONFIG2) & 1 == wide
    }
    fn resource(&mut self, now: Instant, r: Request) -> bool {
        if let Request::Pixel(_, false) = r {
            self.rule(!self.running(), "the raster lost its clock");
        }
        self.source.resource(now, r)
    }
}
impl Device for Rig {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        match o.checked_sub(DP) {
            Some(o) => self.source.mmio_read(cx, o, w),
            None => self.engine.mmio_read(cx, o, w),
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if let Some(o) = o.checked_sub(DP) {
            return self.source.mmio_write(cx, o, w, v);
        }
        let before = self.running();
        self.engine.mmio_write(cx, o, w, v);
        if self.running() && !before {
            self.rule(self.source.held.pixel.is_some(), "a raster without a clock");
            self.rule(self.source.get(regs::DP_STATE_CTRL) == 1 << 7, "no stream");
            self.rule(self.agree(), "two rasters");
        }
    }
    fn irq_asserted(&self) -> bool {
        self.engine.irq_asserted()
    }
}

type Mem = SimMmio<Rig>;
type Source = Controller<Window<Mem>, Window<Mem>>;
type Engine = Monitor<Mem, Window<Mem>>;
fn rig() -> Sim<Rig> {
    Sim::new(
        Rig {
            engine: Display::default(),
            source: Board::new(Sink::new(BEST)),
            errors: vec![],
        },
        DMA_BASE,
    )
}
fn source(s: &Sim<Rig>, pin: Pin, flipped: bool) -> Source {
    let at = |o| Window::new(s.mmio(), DP + o);
    Controller::new(at(0), at(PHY), config(pin, flipped)).unwrap()
}
fn provider(s: &Sim<Rig>) -> impl AsyncFnMut(Request) -> bool {
    async move |r| s.with_device(|d, cx| d.resource(cx.now(), r))
}
/// Train the link and start its stream.
fn link(s: &Sim<Rig>, c: &mut Source) {
    s.go(c.start(s, &mut provider(s))).unwrap();
    s.go(c.probe(s)).unwrap();
    s.go(c.train(s, &mut provider(s))).unwrap();
    s.go(c.start_video(s, &mut provider(s), video())).unwrap();
}
fn engine(s: &Sim<Rig>, wide: bool) -> Engine {
    let cfg = Settings {
        mode: video().mode,
        wide,
        bank: 3,
        pipes: Pipes::NONE.with(Pipe::Vig0).with(Pipe::Dma1),
        timeouts: qcom_sde13::Timeouts::LINUX,
    };
    monitor(s.mmio(), cfg).unwrap()
}
fn verify(s: &Sim<Rig>) {
    s.with_device(|d, _| {
        assert_eq!(d.errors, [] as [&str; 0]);
        clean_board(&d.source);
    });
}

/// A film on the whole monitor, a retrained link, and an orderly end.
#[test]
fn film_on_the_monitor() {
    let s = rig();
    let mut out = source(&s, Pin::C, false);
    let mut picture = engine(&s, true);
    // White over red in limited BT.709, two rows each.
    let mut b = s.alloc(256, 64);
    for (at, v) in [(0, 0xebeb_ebeb), (32, 0x3f3f_3f3f)] {
        for i in 0..8 {
            hw::DmaBuffer::write_u32_le(&mut b, at + i * 4, v);
        }
    }
    for (at, v) in [(128, 0x8080_8080), (144, 0xf066_f066)] {
        for i in 0..4 {
            hw::DmaBuffer::write_u32_le(&mut b, at + i * 4, v);
        }
    }
    hw::DmaBuffer::sync_for_device(&b, 0, 256);
    let base = hw::DmaBuffer::bus_addr(&b).0;
    let map = |at| Map::new(hw::Segment::new(hw::BusAddr(base + at), 64), 16);
    let image = Image {
        width: 16,
        height: 4,
        format: Format::Nv12,
        planes: [map(0), map(128), Map::EMPTY, Map::EMPTY],
    };
    let mut layer = Layer::full(image);
    layer.matrix = Matrix::Bt709;
    layer.dst = Rect::new(1800, 1000, 320, 80);
    let planes = [Plane::new(Pipe::Vig0, &layer, 0)];
    let film = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    for round in 0..2 {
        link(&s, &mut out);
        s.go(picture.start(&s, &film)).unwrap();
        s.go(picture.finish(&s)).unwrap();
        s.with_device(|d, cx| {
            let at = |x, y| d.engine.sample_path(cx, 1, x, y);
            // Both sides of the seam at column 1920.
            for x in [1800, 1919, 1920, 2119] {
                assert_eq!(at(x, 1000), Some([1019; 3]), "round {round}");
                assert_eq!(at(x, 1079), Some([1022, 2, 0]));
            }
            assert_eq!(at(1799, 1000), Some([0; 3]));
            assert_eq!(at(3839, 2159), Some([0; 3]));
            assert_eq!(at(3840, 0), None);
            assert_eq!(d.engine.other(1, CTL_PIPE_ACTIVE.at(1, CTL)), 1 << 16);
        });
        // The sink loses the link. The raster runs on.
        s.with_device(|d, _| d.source.monitor.drop_link());
        assert!(s.go(out.maintain(&s)).unwrap());
        s.go(async {
            picture.submit(&s, &Frame::BLACK)?;
            picture.finish(&s).await
        })
        .unwrap();
        assert_eq!(out.trouble().unwrap(), qcom_dp::Trouble::default());
        s.go(out.idle_video(&s)).unwrap();
        assert_eq!((out.state(), out.video()), (State::Idle, None));
        let state = Err(Error::Invalid(Invalid::State));
        assert_eq!(s.go(out.idle_video(&s)), state);
        s.with_device(|d, _| assert_eq!(d.source.held.pixel, Some(297_000)));
        s.go(picture.stop(&s)).unwrap();
        s.go(out.stop_video(&s, &mut provider(&s))).unwrap();
        assert_eq!(out.state(), State::Trained);
        s.go(out.stop(&s, &mut provider(&s))).unwrap();
        verify(&s);
    }
}

/// The cable goes. The engine stops while the clock still runs, then the
/// source returns everything, from the idle pattern or from a stream.
#[test]
fn unplug() {
    for idle in [false, true] {
        let s = rig();
        let mut out = source(&s, Pin::E, true);
        let mut picture = engine(&s, true);
        link(&s, &mut out);
        s.go(picture.start(&s, &Frame::BLACK)).unwrap();
        s.go(picture.finish(&s)).unwrap();
        if idle {
            s.go(out.idle_video(&s)).unwrap();
        }
        s.go(picture.stop(&s)).unwrap();
        s.go(out.stop(&s, &mut provider(&s))).unwrap();
        assert!(out.released());
        verify(&s);
    }
}

/// The rig notices a wrong order and two different rasters.
#[test]
fn the_connection_is_checked() {
    let run = |wide: bool, early: bool| {
        let s = rig();
        let mut out = source(&s, Pin::C, false);
        let mut picture = engine(&s, wide);
        if !early {
            link(&s, &mut out);
        }
        s.go(picture.start(&s, &Frame::BLACK)).unwrap();
        if !early {
            s.go(out.stop_video(&s, &mut provider(&s))).unwrap();
        }
        s.with_device(|d, _| core::mem::take(&mut d.errors))
    };
    assert_eq!(run(true, false), ["the raster lost its clock"]);
    assert_eq!(
        run(false, false),
        ["two rasters", "the raster lost its clock"]
    );
    assert_eq!(run(true, true)[0], "a raster without a clock");
}
