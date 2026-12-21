//! Continuous video from read-only takeover to first frame retirement.
use fb::{Format, Geometry};
use hw::{
    Barrier, DmaBuffer, Fence, Segment,
    dma::{HostDma, memory::Protected},
};
use probe::{Faulty, Removal, audit, fault::DropWrites};
use qcom_sde::{
    Config, Dither, Error, Fault, Frame, Invalid, Pipe, Plane, State,
    regs::{
        CTL_FLUSH, CTL_LAYER, CTL_START, DSC_RANGE_BPG_OFFSET, HIST_INTR_EN, INTF_DISPLAY_HCTL,
        INTF_STATUS, INTR_EN, PA_OPMODE, PP_DITHER_MATRIX, SDE, SSPP_SRC_ADDR_SW_STATUS,
        SSPP_SRC_YSTRIDE0, SSPP_SRC0_ADDR, SSPP_UBWC_ERROR_STATUS, VBIF_OUT_AXI_AMEMTYPE_CONF0,
        VBIF_XIN_SRC_ERR,
    },
};
use qcom_sde_model::{BUS, Display, bind};
use scanout::{Image, Layer};
use sim::{Access, DMA_BASE, Sim, SimDma};

const DENIED: Error = Error::Invalid(Invalid::Protection);

fn config() -> Config {
    let mut cfg = Config::new(dsi_model::LINK, 1);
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
    cfg.dither = Some(Dither::BAYER);
    cfg
}

fn image(s: &Sim<Display>, pixel: u32) -> (SimDma<Display>, Layer) {
    let mut d = s.alloc(1024, 64);
    d.write_u32_le(0, pixel);
    d.sync_for_device(0, 1024);
    // Publish the image before the firmware side takes ownership.
    s.fence(Fence::DmaWrite);
    s.with_device(|m, _| m.map(&d, false)).unwrap();
    let geometry = Geometry::new(16, 16, 64, Format::Argb8888).unwrap();
    let l = Layer::full(Image::rgb(geometry, Segment::new(d.bus_addr(), 1024)));
    (d, l)
}

fn firmware(s: &Sim<Display>, frame: &Frame<'_>) {
    let mut owner = bind(s.mmio(), config()).unwrap();
    s.run(owner.reset(s)).unwrap();
    owner.configure(s).unwrap();
    s.run(owner.commit(s, frame)).unwrap();
    s.with_device(|m, _| {
        m.complete();
        m.set(INTR_EN, 0);
    });
}

fn readonly(s: &Sim<Display>, start: usize) {
    assert!(
        s.trace()[start..]
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
}

#[test]
fn retain_pixels_and_frame_events_until_replacement_retires() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let (old, a) = image(&s, 0xff12_3456);
    let (new, b) = image(&s, 0xffab_cdef);
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &a, 0)],
        ..Frame::BLACK
    };
    firmware(&s, &frame);
    let mut c = bind(s.mmio(), config()).unwrap();
    let begin = s.trace().len();
    assert!(c.handoff(&s).unwrap());
    c.adopt(&s, &frame, core::slice::from_ref(&old)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert!(!c.pending());
    assert!(!s.irq_asserted());
    readonly(&s, begin);
    c.arm_interrupts(&s).unwrap();
    assert!(s.irq_asserted());
    assert!(!c.poll(&s).unwrap());
    s.with_device(|m, cx| assert_eq!(m.sample(cx, 0, 0), Some(0x12_3456)));
    c.mode_set(&s, config().link.with_vfp_refresh(30).unwrap())
        .unwrap();
    let next = Frame {
        planes: &[Plane::new(Pipe::Dma, &b, 0)],
        ..Frame::BLACK
    };
    c.submit(&s, &next).unwrap();
    assert!(s.irq_asserted());
    assert!(c.pending());
    s.run(c.finish(&s)).unwrap();
    drop(old);
    s.with_device(|m, cx| {
        assert_eq!(m.violations(), []);
        assert_eq!(m.sample(cx, 0, 0), Some(0xab_cdef));
    });
    s.run(c.stop(&s)).unwrap();
    drop(new);
}

#[test]
fn coverage_and_protection_checked_before_accepting_ownership() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let (old, a) = image(&s, 0xff12_3456);
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &a, 0)],
        ..Frame::BLACK
    };
    firmware(&s, &frame);
    let mut c = bind(s.mmio(), config()).unwrap();
    let begin = s.trace().len();
    let short = HostDma::new([0; 1023], old.bus_addr());
    assert_eq!(c.adopt(&s, &frame, &[short]), Err(DENIED));
    let one = HostDma::new([0; 1024], old.bus_addr());
    let two = HostDma::new([0; 1024], old.bus_addr());
    assert_eq!(c.adopt(&s, &frame, &[one, two]), Err(DENIED));
    let device_only = Protected::new((), Segment::new(old.bus_addr(), 1024));
    assert_eq!(c.adopt(&s, &frame, &[device_only]), Err(DENIED));
    assert_eq!(s.trace().len(), begin);
    s.with_device(|m, _| m.set(SSPP_SRC_ADDR_SW_STATUS, 1));
    assert_eq!(
        c.adopt(&s, &frame, core::slice::from_ref(&old)),
        Err(DENIED)
    );
    assert_eq!(c.state(), State::Attached);
    readonly(&s, begin);
    s.with_device(|m, _| m.set(SSPP_SRC_ADDR_SW_STATUS, 0));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn stale_registers_or_faults_do_not_mutate_firmware_state() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let (old, a) = image(&s, 0xff12_3456);
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &a, 0)],
        ..Frame::BLACK
    };
    firmware(&s, &frame);
    let mut c = bind(s.mmio(), config()).unwrap();
    assert!(c.handoff(&s).unwrap());
    let begin = s.trace().len();
    for (r, bit) in [
        (INTF_STATUS, 1),
        (CTL_FLUSH, 1),
        (CTL_START, 1),
        (HIST_INTR_EN, 1 << 12),
        (PA_OPMODE, 1 << 20),
        (PP_DITHER_MATRIX.at(3, 4), 1),
        (INTF_DISPLAY_HCTL, 1),
        (DSC_RANGE_BPG_OFFSET.at(14, 4), 1),
        (CTL_LAYER, 1),
        (SSPP_SRC0_ADDR, 4),
        (SSPP_SRC_YSTRIDE0, 4),
        (SSPP_UBWC_ERROR_STATUS, 1),
        (VBIF_OUT_AXI_AMEMTYPE_CONF0.at(1, BUS), 1),
        (VBIF_XIN_SRC_ERR.at(1, BUS), 1),
    ] {
        let previous = s.with_device(|m, _| m.reg(r));
        s.with_device(|m, _| m.set(r, previous ^ bit));
        assert!(
            c.adopt(&s, &frame, core::slice::from_ref(&old)).is_err(),
            "{r:?}"
        );
        assert_eq!(c.state(), State::Handoff);
        s.with_device(|m, _| {
            assert_eq!(m.reg(r), previous ^ bit);
            m.set(r, previous);
        });
    }
    s.with_device(|m, _| m.raise(1 << 26, 0));
    assert_eq!(
        c.adopt(&s, &frame, core::slice::from_ref(&old)),
        Err(Error::Device(Fault::Underrun))
    );
    readonly(&s, begin);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.state(), State::Ready);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn interrupts_can_be_armed_only_after_a_matching_takeover() {
    let s = Sim::new(Display::default(), DMA_BASE);
    firmware(&s, &Frame::BLACK);
    let blocked = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: INTR_EN.offset,
        },
    );
    let mut c = bind(&blocked, config()).unwrap();
    assert_eq!(c.arm_interrupts(&s), Err(Error::Invalid(Invalid::State)));
    c.adopt(&s, &Frame::BLACK, &[] as &[SimDma<Display>])
        .unwrap();
    assert_eq!(
        c.arm_interrupts(&s),
        Err(Error::Device(Fault::InterruptMask))
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn takeover_audit_and_removal() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let (old, a) = image(&s, 0xff12_3456);
    let frame = Frame {
        planes: &[Plane::new(Pipe::Vig, &a, 0)],
        ..Frame::BLACK
    };
    firmware(&s, &frame);
    let begin = s.trace().len();
    let run = |plan: &Removal| {
        let m = Faulty::new(s.mmio(), plan);
        let mut c = bind(&m, config()).unwrap();
        let result = c.adopt(&s, &frame, core::slice::from_ref(&old));
        assert_eq!(
            c.state(),
            if result.is_ok() {
                State::Running
            } else {
                State::Attached
            }
        );
        result
    };
    let plan = Removal::after(u64::MAX);
    run(&plan).unwrap();
    assert_eq!(audit::fences(&s.records(), SDE).count(), 0);
    assert_eq!(audit::sync(&s.records(), SDE).count(), 0);
    println!("{} takeover reads", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(run(&Removal::after(k)), Err(Error::Gone), "k={k}");
    }
    readonly(&s, begin);
}
