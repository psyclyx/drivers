//! A second picture above the one of the firmware.
use fb::{Format, Geometry};
use hw::{Barrier, DmaBuffer, Fence, Segment};
use qcom_sde::{
    Config, Error, Frame, Invalid, Pipe, Plane, Unsupported,
    overlay::{Event, Overlay},
    regs::{CTL_FETCH_PIPE_ACTIVE, CTL_FLUSH, CTL_LAYER, CTL_LAYER_EXT2, INTR_EN, INTR_STATUS},
};
use qcom_sde_model::{Display, Stall, bind};
use scanout::{Image, Layer, Rect};
use sim::{Access, DMA_BASE, Sim, SimDma, SimMmio};

const DONE: Event = Event {
    done: true,
    underrun: false,
};

fn image(s: &Sim<Display>, pixel: u32) -> (SimDma<Display>, Layer) {
    let mut d = s.alloc(1024, 64);
    for i in 0..256 {
        d.write_u32_le(i * 4, pixel);
    }
    d.sync_for_device(0, 1024);
    s.fence(Fence::DmaWrite);
    s.with_device(|m, _| m.map(&d, false)).unwrap();
    let geometry = Geometry::new(16, 16, 64, Format::Xrgb8888).unwrap();
    let l = Layer::full(Image::rgb(geometry, Segment::new(d.bus_addr(), 1024)));
    (d, l)
}
/// The firmware of the phone uses stage one over a border.
fn firmware(s: &Sim<Display>, layer: &Layer) {
    let mut owner = bind(s.mmio(), Config::new(dsi_model::LINK, 1)).unwrap();
    s.run(owner.reset(s)).unwrap();
    owner.configure(s).unwrap();
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, layer, 1)],
        ..Frame::BLACK
    };
    s.run(owner.commit(s, &frame)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(CTL_LAYER), 0x0100_0002);
        m.set(INTR_EN, 0);
        m.set(CTL_FETCH_PIPE_ACTIVE, 0);
        m.complete();
    });
}
fn at(s: &Sim<Display>, x: u32, y: u32) -> Option<u32> {
    s.with_device(|m, cx| m.sample(cx, x, y))
}
type Host = Overlay<SimMmio<Display>>;
fn setup() -> (Sim<Display>, Host, SimDma<Display>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let (old, a) = image(&s, 0x12_3456);
    firmware(&s, &a);
    let begin = s.trace().len();
    let o = Overlay::new(s.mmio(), true).unwrap();
    assert!(
        s.trace()[begin..]
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
    assert_eq!((o.stage(), o.pending()), (2, false));
    (s, o, old)
}

#[test]
fn pictures_come_and_go_and_the_first_one_stays() {
    let (s, mut o, _old) = setup();
    let (_b, mut b) = image(&s, 0xab_cdef);
    let (_c, mut c) = image(&s, 0x01_0203);
    for l in [&mut b, &mut c] {
        l.src = Rect::from_size(16, 8);
        l.dst = Rect::from_size(16, 8);
    }
    for _ in 0..3 {
        for (layer, pixel) in [(&b, 0xab_cdef), (&c, 0x01_0203)] {
            o.show(&s, Plane::new(Pipe::Dma, layer, 2)).unwrap();
            assert!(s.irq_asserted());
            assert_eq!(o.service(&s).unwrap(), DONE);
            assert!(!s.irq_asserted());
            assert_eq!(at(&s, 0, 0), Some(pixel));
            assert_eq!(at(&s, 15, 7), Some(pixel));
            // Below it is the other one.
            assert_eq!(at(&s, 0, 8), Some(0x12_3456));
        }
        o.hide(&s).unwrap();
        assert_eq!(o.service(&s).unwrap(), DONE);
        assert_eq!(at(&s, 0, 0), Some(0x12_3456));
    }
    s.with_device(|m, _| assert_eq!(m.violations(), []));
}

#[test]
fn a_frame_that_began_too_early_does_not_count() {
    let (s, mut o, _old) = setup();
    let (_b, b) = image(&s, 0xab_cdef);
    s.with_device(|m, _| m.inject(Some(Stall::Flush)));
    o.show(&s, Plane::new(Pipe::Dma, &b, 2)).unwrap();
    s.with_device(|m, _| m.complete());
    assert_eq!(o.service(&s).unwrap(), Event::default());
    assert!(o.pending());
    assert_eq!(at(&s, 0, 0), Some(0x12_3456));
    // Nor may there be another change meanwhile.
    let busy = Err(Error::Invalid(Invalid::Busy));
    assert_eq!(o.show(&s, Plane::new(Pipe::Dma, &b, 2)), busy);
    assert_eq!(o.hide(&s), busy);
    s.with_device(|m, _| {
        m.inject(None);
        m.latch();
        m.raise(1 << 26, 0);
    });
    let event = o.service(&s).unwrap();
    assert!(event.done && event.underrun);
    assert_eq!(at(&s, 0, 0), Some(0xab_cdef));
}

#[test]
fn the_next_owner_ends_what_was_left() {
    let (s, mut o, _old) = setup();
    let (_b, b) = image(&s, 0xab_cdef);
    o.show(&s, Plane::new(Pipe::Dma, &b, 2)).unwrap();
    drop(o);
    let mut o = Overlay::new(s.mmio(), true).unwrap();
    assert!(o.shown().unwrap());
    o.hide(&s).unwrap();
    assert!(o.service(&s).unwrap().done);
    assert!(!o.shown().unwrap());
    assert_eq!(at(&s, 0, 0), Some(0x12_3456));
}

#[test]
fn what_does_not_fit_changes_nothing() {
    let (s, mut o, _old) = setup();
    let (_b, b) = image(&s, 0xab_cdef);
    let mut far = b;
    far.dst = Rect::new(8000, 0, 8016, 16);
    let begin = s.trace().len();
    for plane in [
        Plane::new(Pipe::Vig, &b, 2),
        Plane::new(Pipe::Dma, &b, 1),
        Plane::new(Pipe::Dma, &far, 2),
    ] {
        assert!(o.show(&s, plane).is_err());
    }
    assert!(
        s.trace()[begin..]
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
    s.with_device(|m, _| m.set(CTL_LAYER_EXT2, 1 << 8));
    let mode = Error::Unsupported(Unsupported::Mode);
    assert_eq!(Overlay::new(s.mmio(), true).err(), Some(mode));
    s.with_device(|m, _| {
        m.set(CTL_LAYER_EXT2, 0);
        m.set(CTL_FLUSH, 1);
        m.set(INTR_STATUS, 0);
    });
    // Somebody else's change is on its way.
    assert_eq!(o.hide(&s), Err(Error::Invalid(Invalid::Busy)));
}
