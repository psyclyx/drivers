//! Register ordering and surprise removal on every access boundary.
use exynos_decon::{
    Error, Fault, Invalid,
    quality::{
        Dqe, Histogram, Secure,
        histogram::{BYTES, Path, STRIDE},
    },
    regs::{DQE_HIST, DQE_HIST_BIN, DQE_HIST_WEIGHT_0},
};
use exynos_decon_model::{
    Display, QUALITY, Stall,
    histogram::{BASE, secure},
    quality,
};
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, testing::ZeroMmio};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use scanout::Rect;
use sim::{DMA_BASE, Sim};
use smccc_model::Model;

fn config() -> Histogram {
    Histogram {
        region: Some(Rect::new(2, 1, 80, 62)),
        block: Some(Rect::new(10, 4, 30, 32)),
        weights: [33, 71, 512],
        threshold: 1023,
        luma: true,
        post: false,
    }
}
fn seed(d: &mut Display, id: usize) {
    d.set(QUALITY, DQE_HIST.at(id, STRIDE), 1 << 31);
    for i in 0..128 {
        let value = (i * 2) as u32;
        let word = if i == 127 {
            u32::MAX
        } else {
            value | ((value + 1) << 16)
        };
        d.set(QUALITY, DQE_HIST_BIN.at(id, STRIDE).at(i, 4), word);
    }
}

fn run(plan: &Removal) -> (Sim<Display>, Result<(), Error>) {
    let s = Sim::new(Display::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        s.with_device(|d, _| seed(d, 2));
        let mut dqe = secure(&s, &m);
        dqe.configure(1920, 1080)?;
        dqe.secure_histogram(2, Some(&config()))?;
        let mut scratch = s.alloc(BYTES, 64);
        scratch.write_bytes(0, &[0x7e; BYTES]);
        let mut out = [0; 256];
        let path = dqe.secure_bins(&s, 2, &mut scratch, &mut out)?;
        assert_eq!(path, Path::Dma);
        assert_eq!(out[253], 253);
        assert_eq!(&out[254..], &[u16::MAX; 2]);
        s.with_device(|d, _| {
            assert_eq!(d.reg(QUALITY, DQE_HIST.at(2, STRIDE)), 0x8000_0017);
            assert_eq!(
                d.calls.last().unwrap(),
                &[0x8200_2014, 0x102, scratch.bus_addr().0, 512, 0, 0, 0, 0]
            );
        });
        dqe.secure_histogram(2, None)?;
        s.with_device(|d, _| assert_eq!(d.reg(QUALITY, DQE_HIST.at(2, STRIDE)), 1 << 31));

        Ok(())
    })();
    (s, result)
}
#[test]
fn secure_audit() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &[]).count(), 0);
    assert_eq!(audit::sync(&trace, &[]).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn compare_registers() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut secure = secure(&s, s.mmio());
    let direct = quality(s.mmio());
    let mut first = [0; 256];
    let mut second = [0; 256];
    let mut scratch = s.alloc(512, 64);
    for id in 0..4 {
        s.with_device(|d, _| {
            seed(d, usize::from(id));
            d.inject(Some(Stall::Bulk));
        });
        direct.bins(id, &mut first).unwrap();
        assert_eq!(
            secure.secure_bins(&s, id, &mut scratch, &mut second),
            Ok(Path::Registers)
        );
        assert_eq!(first, second);
        s.with_device(|d, _| {
            assert_eq!(d.calls.len(), 130);
            assert_eq!(
                d.calls[1],
                [
                    0x8200_2013,
                    BASE.0 + 0x3800 + u64::from(id) * 0x600,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0
                ]
            );
            d.calls.clear();
        });
    }
}
#[test]
fn address_width_and_extent() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut dqe = secure(&s, s.mmio());
    let mut out = [0; 256];
    s.with_device(|d, _| seed(d, 0));
    for (pa, n) in [
        (0x1000, 511),
        (1u64 << 32, 512),
        (0xffff_fe04, 512),
        (0x1001, 512),
    ] {
        let mut buf = HostDma::new(vec![0; n], BusAddr(pa));
        assert_eq!(
            dqe.secure_bins(&s, 0, &mut buf, &mut out),
            Ok(Path::Registers)
        );
        assert_eq!(out[15], 15);
    }
    s.with_device(|d, _| assert!(d.calls.iter().all(|r| r[0] == 0x8200_2013)));
    let s = Sim::new(Display::default(), BusAddr(0xffff_fe00));
    let mut dqe = secure(&s, s.mmio());
    s.with_device(|d, _| seed(d, 3));
    assert_eq!(
        dqe.secure_bins(&s, 3, &mut s.alloc(512, 4), &mut out),
        Ok(Path::Dma)
    );
}
#[test]
fn rejection() {
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut dqe = secure(&s, s.mmio());
    let bad = Err(Error::Invalid(Invalid::Color));
    assert_eq!(dqe.secure_histogram(0, Some(&config())), bad);
    dqe.configure(100, 70).unwrap();
    assert_eq!(dqe.secure_histogram(4, None), bad);
    let mut cfg = config();
    cfg.threshold += 1;
    assert_eq!(dqe.secure_histogram(1, Some(&cfg)), bad);
    s.with_device(|d, _| {
        assert_eq!(d.calls.len(), 0);
        d.inject(Some(Stall::Protected));
    });
    assert_eq!(
        dqe.secure_histogram(1, Some(&config())),
        Err(Error::Device(Fault::Secure(0xffff_fffd)))
    );
    s.with_device(|d, _| {
        assert_eq!(d.calls.len(), 2);
        assert_eq!(d.reg(QUALITY, DQE_HIST.at(1, STRIDE)), 0);
        d.vanish();
    });
    assert_eq!(dqe.secure_histogram(1, None), Err(Error::Gone));
}
#[test]
fn transport_error() {
    let mut model = Model::default();
    model.replies.push_back(Err(Kind::Device));
    let mut dqe = Dqe::new(ZeroMmio, Secure::new(model, BASE, 0).unwrap());
    let mut buf = HostDma::new([0; 512], DMA_BASE);
    let mut out = [77; 256];
    assert_eq!(
        dqe.secure_bins(&NopHal, 0, &mut buf, &mut out),
        Err(Error::Device(Fault::Transport(Kind::Device)))
    );
    assert_eq!(out, [77; 256]);
    assert_eq!(dqe.into_registers().1.into_monitor().calls.len(), 1);
}
proptest! {
    #[test]
    fn check_mapping(pa in prop_oneof![any::<u64>(),0..1u64<<32],dqe in 0..5u8) {
        let valid=dqe<2 && pa.is_multiple_of(4)&&pa<=0xffff_b400;
        prop_assert_eq!(Secure::new(Model::default(),BusAddr(pa),dqe).is_ok(),valid);
    }
    #[test]
    fn fields(id in 0..4u8,vals in prop::array::uniform3(0..2048u16),threshold in 0..1024u16,prior in 0..u32::MAX) {
        let s=Sim::new(Display::default(),DMA_BASE);
        let mut dqe=secure(&s,s.mmio());
        dqe.configure(320,240).unwrap();
        let ctrl=DQE_HIST.at(usize::from(id),STRIDE);
        s.with_device(|d,_|d.set(QUALITY,ctrl,prior));
        let cfg=Histogram{weights:vals,threshold,..config()};
        dqe.secure_histogram(id,Some(&cfg)).unwrap();
        s.with_device(|d,_|{
            assert_eq!(d.reg(QUALITY,ctrl),(prior&!0x1f)|0x17);
            assert_eq!(d.reg(QUALITY,DQE_HIST_WEIGHT_0.at(usize::from(id),STRIDE)),u32::from(vals[0])|(u32::from(vals[1])<<16));
        });
    }
}
