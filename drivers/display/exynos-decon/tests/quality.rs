//! Color tables, tone control and DMA.
use exynos_decon::{
    Error, Invalid, Wait,
    gamut::BYTES,
    quality::{Adaptive, Curve, Dither, Equalize, Histogram, Matrix},
    regs::{
        DQE_ATC_CONTROL, DQE_ATC_GT_CONTROL, DQE_ATC_THRESHOLD, DQE_CGC_DITHER, DQE_CGC_LUT_B,
        DQE_CGC_LUT_R, DQE_DEGAMMA_POSX, DQE_DEGAMMA_POSY, DQE_DISP_DITHER,
        DQE_GAMMA_MATRIX_COEFF0, DQE_HIST, DQE_HIST_BIN, DQE_LINEAR_MATRIX_COEFF0, DQE_RCD,
        DQE_REGAMMA2_LUT, DQE_TOP_LPD_ATC_CON,
    },
};
use exynos_decon_model::{COLOR, Display, QUALITY, Stall, gamut, quality};
use hw::{DmaBuffer, Fence, Segment};
use scanout::{Plane, Rect};
use sim::{DMA_BASE, Sim};
#[test]
fn color_stages() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut d = quality(s.mmio());
    d.configure(1920, 1080).unwrap();
    let matrix = Matrix {
        coefficients: [-1; 9],
        offsets: [-2, 3, -4],
    };
    let curve = Curve {
        x: core::array::from_fn(|i| (2 * i) as u16),
        y: [11; 33],
    };
    d.matrix(true, Some(&matrix)).unwrap();
    d.matrix(false, Some(&matrix)).unwrap();
    d.degamma(Some(&curve)).unwrap();
    for i in 0..3 {
        d.regamma(i, Some(&[curve; 3])).unwrap();
    }
    let dither = Dither {
        temporal: true,
        frame_control: true,
        offset: 2,
        tables: 5,
    };
    d.output(Some(dither), None, true).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(QUALITY, DQE_GAMMA_MATRIX_COEFF0), 0x3fff_3fff);
        assert_eq!(m.reg(QUALITY, DQE_LINEAR_MATRIX_COEFF0), u32::MAX);
        assert_eq!(m.reg(QUALITY, DQE_DEGAMMA_POSX.at(16, 4)), 64);
        assert_eq!(m.reg(QUALITY, DQE_DEGAMMA_POSY), 0x000b_000b);
        assert_eq!(m.reg(QUALITY, DQE_REGAMMA2_LUT.at(101, 4)), 11);
        assert_eq!(m.reg(QUALITY, DQE_CGC_DITHER), 0xb7);
        assert_eq!(m.reg(QUALITY, DQE_DISP_DITHER), 0);
        assert_eq!(m.reg(QUALITY, DQE_RCD), 1);
    });
}
#[test]
fn histogram_and_power() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut d = quality(s.mmio());
    d.configure(480, 800).unwrap();
    let h = Histogram {
        region: Some(Rect::new(40, 40, 120, 360)),
        block: Some(Rect::new(50, 50, 25, 30)),
        weights: [100, 400, 12],
        threshold: 100,
        post: true,
        luma: true,
    };
    d.histogram(3, Some(&h)).unwrap();
    assert!(d.histogram(4, Some(&h)).is_err());
    let reg = DQE_HIST_BIN.at(3, 0x600);
    s.with_device(|m, _| {
        assert_eq!(m.reg(QUALITY, DQE_HIST.at(3, 0x600)), 31);
        m.set(QUALITY, reg, 0x1234_5678);
        m.set(QUALITY, reg.at(127, 4), u32::MAX);
        m.set(QUALITY, DQE_TOP_LPD_ATC_CON.at(44, 4), 0xcafe);
    });
    let mut bins = [0; 256];
    d.bins(3, &mut bins).unwrap();
    assert_eq!(&bins[..2], &[0x5678, 0x1234]);
    assert_eq!(bins[255], u16::MAX);
    let mut history = [0; 45];
    d.save(&mut history).unwrap();
    assert_eq!(history[44], 0xcafe);
    history[0] = 0x456;
    d.restore(&history).unwrap();
    s.with_device(|m, _| assert_eq!(m.reg(QUALITY, DQE_TOP_LPD_ATC_CON), 0x456));
}
#[test]
fn adaptive_tone() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut d = quality(s.mmio());
    d.configure(1080, 2400).unwrap();
    let mut atc = Adaptive {
        gains: [120, 150, 100],
        dither: true,
        weights: [8, 10],
        local: Some(2),
        alternate: true,
        mode: 1,
        post: true,
        range: [120, 840],
        upgrade: false,
        ambient: 220,
        backlight: 64,
        step: 3,
        scale: 2,
        thresholds: [1, 2, 3],
        limit: 400,
        shift: 2,
        ratio: 256,
        equalize: Some(Equalize {
            step: 2,
            weight: 4,
            minimum: [1; 4],
            maximum: [16; 4],
        }),
    };
    d.adaptive(Some(&atc)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(QUALITY, DQE_ATC_CONTROL), 1);
        assert_eq!(m.reg(QUALITY, DQE_ATC_GT_CONTROL), 0x0002_0041);
        assert_eq!(m.reg(QUALITY, DQE_ATC_THRESHOLD), 0x39);
    });
    atc.thresholds[0] = 4;
    assert_eq!(d.adaptive(Some(&atc)), Err(Error::Invalid(Invalid::Color)));
    d.adaptive(None).unwrap();
    assert!(!d.dimming().unwrap());
}
#[test]
fn gamut_transfer() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut cg = gamut(s.mmio()).unwrap();
    let mut d = s.alloc(BYTES as usize, 64);
    d.write_u16_le(0, 0x1234);
    d.write_u16_le(6, 0x5678);
    d.write_u16_le(d.len() - 2, 0x99aa);
    let p = Plane::prepare(&d, 0, BYTES, 6).unwrap();
    s.run(cg.upload(&s, p.data)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(COLOR, DQE_CGC_LUT_R), 0x5678_1234);
        assert_eq!(m.reg(COLOR, DQE_CGC_LUT_B.at(2456, 4)), 0x99aa);
    });
    assert!(probe::query::fences(&s.records()).any(|(_, f)| f == Fence::DmaWrite));
    cg.disable().unwrap();
    assert!(cg.submit(&s, Segment::new(DMA_BASE, BYTES - 1)).is_err());
    s.with_device(|m, _| m.inject(Some(Stall::Cgc)));
    assert!(matches!(
        s.run(cg.upload(&s, p.data)),
        Err(Error::Timeout {
            waiting_for: Wait::Cgc,
            ..
        })
    ));
    assert!(cg.pending());
    assert_eq!(cg.disable(), Err(Error::Invalid(Invalid::Pending)));
}

#[test]
fn latch_dma_fault_until_disabled() {
    use exynos_decon::{Fault, regs::CGC_IRQ};
    use exynos_decon_model::TRANSFER;
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut cg = gamut(s.mmio()).unwrap();
    s.with_device(|m, _| m.inject(Some(Stall::Cgc)));
    cg.submit(&s, Segment::new(DMA_BASE, BYTES)).unwrap();
    s.with_device(|m, _| {
        m.set(TRANSFER, CGC_IRQ, 1 << 19);
        m.set(COLOR, exynos_decon::regs::DQE_CGC_CON, 0);
    });
    for _ in 0..2 {
        assert_eq!(cg.poll(), Err(Error::Device(Fault::Cgc(1 << 19))));
    }
    cg.disable().unwrap();
    assert!(!cg.pending());
}

#[test]
fn window_retains_tone_grid() {
    use exynos_decon::regs::{
        DQE_ATC_CDF_DIV, DQE_ATC_PARTIAL_IBSI_P1, DQE_TOP_FRM_PXL_NUM, DQE_TOP_FRM_SIZE,
        DQE_TOP_IMG_SIZE,
    };
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut q = quality(s.mmio());
    let full = Rect::from_size(1280, 2856);
    let crop = Rect::new(0, 84, 1280, 42);
    let bad = Err(Error::Invalid(Invalid::Region));
    assert_eq!(q.window(crop), bad);
    q.configure(1280, 2856).unwrap();
    let grid = exynos_decon::quality::Grid::calculate(1280, 2856).unwrap();
    let t = s.records().len();
    assert_eq!(q.window(Rect::new(1, 0, 1280, 42)), bad);
    assert_eq!(q.window(Rect::new(0, 42, 0, 42)), bad);
    assert_eq!(s.records().len(), t);
    for area in [crop, full] {
        q.window(area).unwrap();
        s.with_device(|d, _| {
            let size = (area.height() << 16) | area.width();
            assert_eq!(d.reg(QUALITY, DQE_TOP_IMG_SIZE), size);
            assert_eq!(d.reg(QUALITY, DQE_TOP_FRM_SIZE), size);
            assert_eq!(
                d.reg(QUALITY, DQE_TOP_FRM_PXL_NUM),
                area.height() * area.width()
            );
            assert_eq!(d.reg(QUALITY, DQE_ATC_CDF_DIV), grid.cdf);
            assert_eq!(d.reg(QUALITY, DQE_ATC_PARTIAL_IBSI_P1), grid.primary);
        });
    }
}
