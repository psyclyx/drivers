//! Frames of all three paths whose votes change in hardware.
mod common;
use common::LINK;
use fb::Mode;
use hw::Kind;
use probe::{Faulty, Removal, audit};
use qcom_sde13::{
    Config, Error, Flush, Frame, Invalid, Pipe, Pipes, Settings, Setup, Target, Timeouts,
    Unsupported, Wait,
    regs::{
        CTL, CTL_CESTA_FLUSH, CTL_PREPARE, HYP, HYP_CTL_CESTA_RESERVE, INTF0_RSCC_PANIC_CTRL,
        INTF0_RSCC_PANIC_EXT_VFP_START, INTF0_RSCC_PANIC_LEVEL, SDE,
    },
};
use qcom_sde13_model::{Display, Stall, VOTE, bind, monitor, writeback};
use scanout::{Format, Image, Plane as Map};
use sim::{DMA_BASE, Sim};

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
/// Words of `halos-qcom-cesta` for a first and for a later frame.
const fn first(client: u8) -> Flush {
    Flush {
        client,
        word: 0x8001_0007,
        wait: true,
    }
}
const fn next(client: u8) -> Flush {
    Flush {
        client,
        word: 0x4000_0001,
        wait: false,
    }
}
fn panel() -> Config {
    Config {
        pipes: Pipes::NONE.with(Pipe::Dma0),
        ..Config::new(LINK, 3)
    }
}
const MONITOR: Settings = Settings {
    mode: UHD,
    wide: true,
    bank: 3,
    pipes: Pipes::NONE.with(Pipe::Dma2),
    timeouts: Timeouts::LINUX,
};
const WRITER: Setup = Setup {
    bank: 3,
    pipes: Pipes::NONE.with(Pipe::Dma4),
    timeouts: Timeouts::LINUX,
};
fn world() -> Sim<Display> {
    Sim::new(Display::default(), DMA_BASE)
}

#[test]
fn panel_frames() {
    let s = world();
    let mut c = bind(s.mmio(), panel()).unwrap();
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(s.go(c.hand_over(&s, &first(1))), state);
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    let t = s.now();
    s.go(c.hand_over(&s, &first(1))).unwrap();
    assert!(s.now() - t >= VOTE);
    s.with_device(|d, _| {
        assert_eq!(d.reg(HYP_CTL_CESTA_RESERVE), 2);
        assert_eq!(d.reg(CTL_CESTA_FLUSH.at(1, 4)), 0x8001_0007);
        // The vote client replaces the prepare request.
        d.inject(Some(Stall::Flush));
    });
    c.submit(&s, &Frame::BLACK).unwrap();
    let busy = Err(Error::Invalid(Invalid::Busy));
    assert_eq!(s.go(c.hand_over(&s, &next(1))), busy);
    s.with_device(|d, _| {
        assert_eq!(d.reg(CTL_PREPARE), 0);
        d.inject(None);
        d.latch();
    });
    s.go(c.finish(&s)).unwrap();
    let t = s.now();
    s.go(c.hand_over(&s, &next(1))).unwrap();
    assert_eq!(s.now(), t, "nothing to wait for");
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
    let mode = Err(Error::Unsupported(Unsupported::Mode));
    assert_eq!(c.autorefresh(1), mode);
    for client in [0, 9] {
        let bad = Err(Error::Invalid(Invalid::Config));
        assert_eq!(s.go(c.hand_over(&s, &next(client))), bad);
    }
    s.go(c.stop(&s)).unwrap();
    s.go(c.hand_over(&s, &first(1))).unwrap();
}
#[test]
fn monitor_frames() {
    let s = world();
    let mut c = monitor(s.mmio(), MONITOR).unwrap();
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(s.go(c.hand_over(&s, &first(2))), state);
    for _ in 0..2 {
        s.go(c.arrange(&s)).unwrap();
        s.with_device(|d, _| {
            assert_eq!(d.reg(INTF0_RSCC_PANIC_CTRL), 1);
            // 81 lines of 7.4 us make 600 us.
            assert_eq!(d.reg(INTF0_RSCC_PANIC_LEVEL), 2250 - 81 - 3);
            assert_eq!(d.reg(INTF0_RSCC_PANIC_EXT_VFP_START), u32::MAX);
        });
        assert_eq!(s.go(c.arrange(&s)), state);
        s.go(c.hand_over(&s, &first(2))).unwrap();
        s.go(c.start(&s, &Frame::BLACK)).unwrap();
        s.go(c.finish(&s)).unwrap();
        s.go(c.hand_over(&s, &next(2))).unwrap();
        c.submit(&s, &Frame::BLACK).unwrap();
        s.go(c.finish(&s)).unwrap();
        s.go(c.stop(&s)).unwrap();
        s.with_device(|d, _| {
            assert_eq!(d.reg(INTF0_RSCC_PANIC_CTRL), 0);
            assert_eq!(d.reg(HYP_CTL_CESTA_RESERVE.at(1, HYP)), 4);
        });
        s.go(c.hand_over(&s, &first(2))).unwrap();
    }
    // A plain start still works, and a prepared path can be stopped.
    s.go(c.start(&s, &Frame::BLACK)).unwrap();
    s.go(c.stop(&s)).unwrap();
    s.go(c.arrange(&s)).unwrap();
    s.go(c.stop(&s)).unwrap();
    // No line is left for a change in a raster this small.
    let tiny = Mode {
        vdisplay: 4,
        vsync_start: 5,
        vsync_end: 6,
        vtotal: 7,
        ..UHD
    };
    let mut c = monitor(
        s.mmio(),
        Settings {
            mode: tiny,
            ..MONITOR
        },
    )
    .unwrap();
    let mode = Err(Error::Unsupported(Unsupported::Mode));
    assert_eq!(s.go(c.arrange(&s)), mode);
}
#[test]
fn written_frames() {
    let s = world();
    let mut c = writeback(s.mmio(), WRITER).unwrap();
    let state = Err(Error::Invalid(Invalid::State));
    assert_eq!(s.go(c.hand_over(&s, &first(3))), state);
    s.go(c.start(&s)).unwrap();
    let buffer = s.alloc(4 * 4 * 4, 64);
    let map = Map::prepare(&buffer, 0, 64, 16).unwrap();
    let image = Image {
        width: 4,
        height: 4,
        format: Format::Rgb(fb::Format::Argb8888),
        planes: [map, Map::EMPTY, Map::EMPTY, Map::EMPTY],
    };
    for f in [first(3), next(3)] {
        s.go(c.hand_over(&s, &f)).unwrap();
        s.go(c.write(&s, &Frame::BLACK, &Target::new(&image)))
            .unwrap();
    }
    s.with_device(|d, _| {
        assert_eq!(d.reg(CTL_CESTA_FLUSH.at(2, CTL).at(3, 4)), 0x4000_0001);
        assert_eq!(d.reg(HYP_CTL_CESTA_RESERVE.at(2, HYP)), 8);
    });
    s.go(c.stop(&s)).unwrap();
    map.complete(&buffer).unwrap();
}
#[test]
fn a_silent_client() {
    let s = world();
    let mut c = bind(s.mmio(), panel()).unwrap();
    s.go(c.reset(&s)).unwrap();
    s.go(c.configure(&s)).unwrap();
    s.with_device(|d, _| d.inject(Some(Stall::Votes)));
    assert!(matches!(
        s.go(c.hand_over(&s, &first(1))),
        Err(Error::Timeout {
            waiting_for: Wait::Votes,
            ..
        })
    ));
    // Nothing was submitted. The path can go on or stop.
    s.with_device(|d, _| d.inject(None));
    s.go(c.hand_over(&s, &first(1))).unwrap();
    s.go(c.commit(&s, &Frame::BLACK)).unwrap();
}
fn run(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = world();
    let m = Faulty::new(s.mmio(), plan);
    let r = s.go(async {
        let mut c = bind(&m, panel())?;
        c.reset(&s).await?;
        c.configure(&s).await?;
        c.hand_over(&s, &first(1)).await?;
        c.commit(&s, &Frame::BLACK).await?;
        let mut c = monitor(&m, MONITOR)?;
        c.arrange(&s).await?;
        c.hand_over(&s, &first(2)).await?;
        c.start(&s, &Frame::BLACK).await?;
        c.finish(&s).await?;
        c.hand_over(&s, &next(2)).await?;
        c.submit(&s, &Frame::BLACK)?;
        c.finish(&s).await?;
        c.stop(&s).await?;
        c.hand_over(&s, &first(2)).await
    });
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
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "k={k}"),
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
