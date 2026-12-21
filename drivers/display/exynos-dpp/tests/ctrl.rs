//! DMA behavior, shadowing, color, IRQ and lifecycle tests.
mod common;
use common::{config, rgb, world, yuv};
use exynos_dpp::{
    Channel, Error, Fault, Frame, Invalid, State, Wait,
    hdr::{Curve, Eotf, Gamut, Hdr, Tone},
    regs::{
        DPP_COM_CSC_COEF0, DPP_COM_CSC_CON, DPP_COM_IMG_SIZE, DPP_COM_SCL_CTRL,
        DPP_COM_SCL_H_RATIO, DPP_H_COEF, DPP_V_COEF, HDR_EOTF_LUT_VS, HDR_GM_OFF, HDR_HDR_CON,
        HDR_OETF_LUT_TS, HDR_TM_YMIX_TF, IDMA_DEADLOCK_IRQ, IDMA_FRAME_DONE_IRQ, RCD_BLOCK_VALUE,
        RDMA_BLOCK_OFFSET, RDMA_ENABLE, RDMA_SRC_WIDTH,
    },
};
use exynos_dpp_model::{COLOR, CORE, Engine, FILTER, Stall, bind};
use hw::{DmaBuffer, Fence, NopHal, testing::ZeroMmio};
use scanout::{Format, Matrix, Plane, Range, Rect};
use sim::{DMA_BASE, Sim};

#[test]
fn crop_flip_padding_and_irq() {
    let (s, mut c) = world(Channel::Graphics(2));
    let mut data = s.alloc(64 * 272, 64);
    data.write_u32_le(4 * 272 + 23 * 4, 0x7f12_3456);
    let mut layer = rgb();
    layer.image.planes[0] = Plane::prepare(&data, 0, data.len() as u32, 272).unwrap();
    layer.src = Rect::new(8, 4, 16, 20);
    layer.transform.reflect_x = true;
    layer.dst = Rect::new(2, 1, 16, 20);
    c.submit(&s, &Frame::linear(&layer)).unwrap();
    assert_eq!(
        c.submit(&s, &Frame::linear(&layer)),
        Err(Error::Invalid(Invalid::State))
    );
    let irq = c.irq_handle();
    assert!(!c.poll(&s).unwrap());
    s.with_device(|d, cx| {
        assert_eq!(d.reg(0, RDMA_SRC_WIDTH), 68);
        d.trigger();
        assert_eq!(d.sample(cx, 0, 0), Some(0x7f12_3456));
        assert_eq!(d.sample(cx, 16, 0), None);
        d.complete();
    });
    assert!(s.irq_asserted());
    let event = irq.take_irq().unwrap();
    assert!(event.done());
    assert!(!s.irq_asserted());
    assert!(c.on_irq(&s, event).unwrap());
    assert_eq!(c.state(), State::Ready);
    assert!(probe::query::fences(&s.records()).any(|(_, f)| f == Fence::DmaWrite));
}
#[test]
fn writeback() {
    let (s, mut c) = world(Channel::Writeback);
    let data = s.alloc(64 * 64 * 4, 64);
    let mut layer = rgb();
    layer.image.planes[0] = Plane::prepare(&data, 0, data.len() as u32, 256).unwrap();
    c.submit(&s, &Frame::linear(&layer)).unwrap();
    s.with_device(|d, cx| {
        d.trigger();
        assert!(d.store(cx, 63, 63, 0x0102_0304));
        d.complete();
    });
    s.run(c.finish(&s)).unwrap();
    layer.image.planes[0].complete(&data).unwrap();
    assert_eq!(data.read_u32_le(data.len() - 4), 0x0102_0304);
    let fences = probe::query::fences(&s.records())
        .map(|(_, v)| v)
        .collect::<Vec<_>>();
    assert_eq!(fences, [Fence::DmaWrite, Fence::DmaRead]);
    let mut l = yuv();
    l.matrix = Matrix::Bt709;
    l.range = Range::Full;
    c.submit(&s, &Frame::linear(&l)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(CORE, DPP_COM_CSC_CON), 7);
        assert_ne!(d.reg(CORE, DPP_COM_CSC_COEF0), 0);
    });
}
#[test]
fn corner_occlusion() {
    let (s, mut c) = world(Channel::Corner);
    let mut layer = rgb();
    layer.image.format = Format::Rgb(fb::Format::C8);
    layer.image.planes[0].pitch = 64;
    let mut frame = Frame::linear(&layer);
    frame.block = Some(Rect::new(0, 4, 64, 56));
    c.submit(&s, &frame).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(0, RCD_BLOCK_VALUE), 0xff00_0000);
        assert_eq!(d.reg(0, RDMA_BLOCK_OFFSET), 4 << 16);
        d.complete();
    });
    s.run(c.finish(&s)).unwrap();
}
#[test]
fn rotation_and_filters() {
    let (s, mut c) = world(Channel::Video(5));
    let mut l = yuv();
    l.dst = Rect::new(8, 16, 32, 192);
    l.transform.rotate = true;
    l.matrix = Matrix::Bt2020;
    c.submit(&s, &Frame::linear(&l)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(CORE, DPP_COM_IMG_SIZE), 128 << 16 | 64);
        assert_eq!(d.reg(CORE, DPP_COM_CSC_CON), 8);
        assert_eq!(d.reg(CORE, DPP_COM_SCL_CTRL), 0x11);
        assert_eq!(d.reg(CORE, DPP_COM_SCL_H_RATIO), 2 << 20);
        for (base, n) in [(DPP_H_COEF, 8), (DPP_V_COEF, 4)] {
            for phase in 0..9 {
                let sum: i32 = (0..n)
                    .map(|tap| {
                        let raw = d.reg(FILTER + 0x1000, base.at(9 * tap + phase, 4));
                        (raw << 21).cast_signed() >> 21
                    })
                    .sum();
                assert_eq!(sum, 512);
            }
        }
    });
}
#[test]
fn hdr_stages() {
    let (s, mut c) = world(Channel::Video(1));
    let layer = rgb();
    let eotf = Eotf {
        curve: Curve {
            x: [2; 40],
            y: [200; 40],
        },
        scaler: 64,
        lookup: true,
    };
    let gamut = Gamut {
        coefficients: [-12; 9],
        offsets: [-5; 3],
    };
    let tone = Tone {
        luma: [500; 3],
        mix: [1, 2, 3, 4],
        curve: Curve {
            x: [1; 48],
            y: [2; 48],
        },
    };
    let oetf = Curve {
        x: [100; 48],
        y: [10; 48],
    };
    let bad = Hdr {
        tone: Some(&tone),
        ..Hdr::default()
    };
    let mut f = Frame::linear(&layer);
    f.hdr = Some(&bad);
    s.clear_trace();
    assert_eq!(c.submit(&s, &f), Err(Error::Invalid(Invalid::Hdr)));
    assert_eq!(s.records().len(), 0);
    let good = Hdr {
        eotf: Some(&eotf),
        gamut: Some(&gamut),
        oetf: Some(&oetf),
        ..bad
    };
    f.hdr = Some(&good);
    c.submit(&s, &f).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(COLOR, HDR_HDR_CON), 0x1113_0001);
        assert_eq!(d.reg(COLOR, HDR_EOTF_LUT_VS.at(19, 4)), 200 * 0x1_0001);
        assert_eq!(d.reg(COLOR, HDR_GM_OFF), 0x3ffb);
        assert_eq!(d.reg(COLOR, HDR_TM_YMIX_TF.at(3, 4)), 4);
        assert_eq!(d.reg(COLOR, HDR_OETF_LUT_TS.at(23, 4)), 100 * 0x1_0001);
    });
}
#[test]
fn stalls_and_recovery() {
    let (s, mut c) = world(Channel::Graphics(1));
    for (stall, label) in [(Stall::Dma, Wait::DmaReset), (Stall::Core, Wait::CoreReset)] {
        s.with_device(|d, _| d.inject(Some(stall)));
        assert!(
            matches!(s.run(c.reset(&s)),Err(Error::Timeout{waiting_for,..}) if waiting_for==label)
        );
        assert_eq!(c.state(), State::Failed);
        s.with_device(|d, _| d.inject(None));
        s.run(c.recover(&s)).unwrap();
    }
    c.submit(&s, &Frame::linear(&rgb())).unwrap();
    s.with_device(|d, _| {
        d.inject(Some(Stall::Frame));
        d.trigger();
        d.complete();
    });
    assert!(matches!(
        s.run(c.finish(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    s.run(c.recover(&s)).unwrap();
    c.submit(&s, &Frame::linear(&rgb())).unwrap();
    s.with_device(|d, _| d.raise(IDMA_DEADLOCK_IRQ | IDMA_FRAME_DONE_IRQ, 0, 0));
    assert!(matches!(c.poll(&s), Err(Error::Device(Fault::Dma(_)))));
    s.run(c.recover(&s)).unwrap();
    c.submit(&s, &Frame::linear(&rgb())).unwrap();
    s.with_device(|d, _| d.raise(0, 2, 9));
    assert_eq!(c.poll(&s), Err(Error::Device(Fault::Core(9))));
}
#[test]
fn warm_reset_and_removal() {
    let s = Sim::new(Engine::default(), DMA_BASE);
    let mut c = bind(s.mmio(), config(Channel::Graphics(0))).unwrap();
    s.with_device(|d, _| d.raise(IDMA_DEADLOCK_IRQ, 0, 0));
    s.run(c.configure(&s)).unwrap();
    assert_eq!(
        probe::query::count_writes(&s.records(), RDMA_ENABLE.offset),
        2
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.submit(&s, &Frame::linear(&rgb())), Err(Error::Gone));
}
#[test]
fn futures() {
    let mut c = bind(ZeroMmio, config(Channel::Graphics(0))).unwrap();
    let h = NopHal::new();
    {
        let f = c.reset(&h);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = c.configure(&h);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.finish(&h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.recover(&h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
