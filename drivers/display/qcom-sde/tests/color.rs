//! DSPP0 transfer tables, shared picture controls and one-shot counters.
use proptest::prelude::*;
use qcom_sde::{
    Config, Controller, Dither, Error, Frame, Invalid,
    color::{
        Axes, Gamma, Hold, Hsic, InverseGamma, MemoryColor, PictureDither, Point, Polynomial,
        Profile, Protect, SixZone,
    },
    regs::{
        CTL_DSPP_0_FLUSH, CTL_FLUSH, HIST_INTR_EN, HIST_INTR_STATUS, IGC_DITHER, IGC_OPMODE,
        MEMCOL_PWL0, MEMCOL_PWL2, PA_DITH, PA_DITH_MATRIX, PA_HIST_CTRL, PA_LUTV, PA_LUTV_CTRL,
        PA_OPMODE, PA_PWL_HOLD, PCC_COEFF, PCC_OP_MODE, PGC_OP_MODE, PP_DITHER, SZ_THRESHOLDS,
    },
};
use qcom_sde_model::{Display, Stall, bind};
use sim::{DMA_BASE, Sim};

const CFG: Config = Config::new(dsi_model::LINK, 0);
const DONE: u32 = 1 << 12;

fn world() -> Sim<Display> {
    Sim::new(Display::default(), DMA_BASE)
}
fn bring_up(s: &Sim<Display>) -> Controller<impl hw::Mmio + Clone, impl hw::Mmio> {
    let mut c = bind(s.mmio(), CFG).unwrap();
    s.run(c.reset(s)).unwrap();
    c.configure(s).unwrap();
    c
}

#[test]
fn load_and_retain() {
    let s = world();
    let mut c = bring_up(&s);
    let input =
        core::array::from_fn(|i| core::array::from_fn(|j| u16::try_from(i * 1000 + j).unwrap()));
    let output = core::array::from_fn(|i| {
        core::array::from_fn(|j| u32::try_from((j << 16) + (i << 10) + j).unwrap())
    });
    let values = core::array::from_fn(|i| u16::try_from(i * 4).unwrap());
    let curve = core::array::from_fn(|i| Point {
        hue: u32::try_from(i).unwrap(),
        sat_value: u32::try_from(i * 1027).unwrap(),
    });
    let pcc = Polynomial {
        constant: [1, 2, 3],
        r: [4, 5, 6],
        g: [7, 8, 9],
        b: [10, 11, 12],
        rg: [13, 14, 15],
        rb: [16, 17, 18],
        gb: [19, 20, 21],
        rgb: [22, 23, 24],
        rr: [25, 26, 27],
        gg: [28, 29, 30],
        bb: [31, 32, 33],
    };
    let dither = PictureDither {
        matrix: Dither::BAYER.matrix,
        strength: 11,
        offset: true,
    };
    let profile = Profile {
        inverse_gamma: Some(InverseGamma {
            channels: &input,
            strength: 12,
        }),
        gamma: Some(Gamma {
            channels: &output,
            round: true,
        }),
        pcc: Some(&pcc),
        value_lut: Some(&values),
        dither: Some(&dither),
        six_zone: Some(SixZone {
            axes: Axes::HUE | Axes::VAL,
            threshold: 0x89ab_cdef,
            adjust: Point {
                hue: 139,
                sat_value: 247,
            },
            hold: Hold {
                saturation: 3,
                value: 1,
            },
            curve: &curve,
        }),
        ..Profile::default()
    };
    s.with_device(|d, _| d.inject(Some(Stall::Flush)));
    c.submit_color(&s, &Frame::BLACK, &profile).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.active(PA_OPMODE), 0);
        assert_eq!(d.reg(CTL_FLUSH) & 0x2008, 0x2008);
        assert_eq!(d.reg(CTL_DSPP_0_FLUSH), 0);
        assert_eq!(d.gamma()[0], [] as [u32; 0]);
        assert_eq!(d.reg(IGC_OPMODE), 1);
        d.inject(None);
        d.latch();
    });
    assert_eq!(
        c.submit_color(&s, &Frame::BLACK, &profile),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(c.finish(&s)).unwrap();
    for i in 0..2 {
        s.with_device(|d, _| {
            assert_eq!(
                d.active(CTL_FLUSH) & 0x2008,
                if i == 0 { 0x2008 } else { 0 }
            );
            for (term, n) in (1_u32..=33).enumerate() {
                assert_eq!(d.active(PCC_COEFF.at(term, 4)), n);
            }
            for n in 0..3 {
                assert_eq!(d.inverse_gamma()[n], input[n]);
                assert_eq!(d.gamma()[n], output[n]);
            }
            assert_eq!(d.active(IGC_DITHER), 12);
            assert_eq!(d.active(PGC_OP_MODE), 3);
            assert_eq!(d.active(PCC_OP_MODE), 1);
            assert_eq!(d.active(PA_OPMODE), 0xa010_0000);
            assert_eq!(d.active(PA_PWL_HOLD), 0x7000);
            assert_eq!(d.active(PA_DITH), 0xb3);
            assert_eq!(d.active(PA_DITH_MATRIX), 0xa280);
            assert_eq!(d.active(PP_DITHER), 0);
            assert_eq!(d.active(SZ_THRESHOLDS), 0x89ab_cdef);
            assert_eq!(d.active(SZ_THRESHOLDS.at(1, 4)), 139);
            assert_eq!(d.active(SZ_THRESHOLDS.at(2, 4)), 247);
            assert_eq!(d.six_zone().len(), 384);
            for (point, &pair) in curve.iter().zip(d.six_zone()) {
                assert_eq!(pair, (point.hue, point.sat_value));
            }
            assert_eq!(d.active(PA_LUTV_CTRL), 1);
            for (j, v) in values.as_chunks::<2>().0.iter().enumerate() {
                let pair = d.active(PA_LUTV.at(j, 4));
                assert_eq!(pair & 65535, u32::from(v[0]));
                assert_eq!(pair >> 16, u32::from(v[1]));
            }
        });
        if i == 0 {
            s.run(c.commit(&s, &Frame::BLACK)).unwrap();
        }
    }
    s.run(c.commit_color(&s, &Frame::BLACK, &Profile::default()))
        .unwrap();
    s.with_device(|d, _| {
        for reg in [
            PA_OPMODE,
            PA_LUTV_CTRL,
            PA_DITH,
            PCC_OP_MODE,
            PGC_OP_MODE,
            IGC_OPMODE,
        ] {
            assert_eq!(d.active(reg), 0);
        }
    });
}

#[test]
fn histogram_irq_lock_ack_and_rearm() {
    let s = world();
    let mut c = bring_up(&s);
    let irq = c.irq_handle();
    let mut bins = [7; 256];
    let data = core::array::from_fn(|i| u32::try_from(i * 0x10101).unwrap());
    let profile = Profile {
        histogram: true,
        ..Profile::default()
    };
    s.with_device(|d, _| {
        assert!(!d.histogram(&data));
        d.set(HIST_INTR_EN, 2);
        d.set(HIST_INTR_STATUS, 2 | DONE);
    });
    assert_eq!(
        c.read_histogram(&mut bins),
        Err(Error::Invalid(Invalid::State))
    );
    c.submit_color(&s, &Frame::BLACK, &profile).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(HIST_INTR_EN), 2 | DONE);
        assert!(d.histogram(&data));
    });
    let event = irq.take_irq().unwrap();
    assert!(event.histogram && event.complete(false));
    assert!(!c.read_histogram(&mut bins).unwrap());
    assert_eq!(bins, [7; 256]);
    assert!(c.on_irq(&s, event).unwrap());
    s.with_device(|d, _| {
        assert!(!d.histogram(&[6; 256]));
        assert_eq!(d.reg(PA_HIST_CTRL), 1);
        assert_eq!(d.reg(HIST_INTR_EN), 2);
        assert_eq!(d.reg(HIST_INTR_STATUS), 2);
        d.set(HIST_INTR_STATUS, 0);
    });
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    assert!(c.read_histogram(&mut bins).unwrap());
    assert_eq!(bins, data);
    assert!(!s.irq_asserted());
    s.with_device(|d, _| {
        assert_eq!(d.reg(HIST_INTR_EN), 2 | DONE);
        assert_eq!(d.reg(PA_HIST_CTRL), 0);
        assert!(d.histogram(&[3; 256]));
    });
    assert!(s.irq_asserted());
    assert!(!c.poll(&s).unwrap());
    assert!(!s.irq_asserted());
    assert!(c.read_histogram(&mut bins).unwrap());
    assert_eq!(bins, [3; 256]);
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    s.run(c.recover(&s)).unwrap();
    assert_eq!(
        c.read_histogram(&mut bins),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.commit(&s, &Frame::BLACK)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(HIST_INTR_EN), 2);
        assert_eq!(d.reg(PA_HIST_CTRL), 0);
        assert!(!d.histogram(&data));
    });
}

#[test]
fn validate_before_writes() {
    let s = world();
    let mut c = bring_up(&s);
    let mut values = [0; 256];
    values[255] = 1024;
    let mut input = [[0; 256]; 3];
    input[2][254] = 4096;
    let mut curve = [Point::default(); 384];
    curve[382].hue = 1 << 26;
    let zone = SixZone {
        axes: Axes::SAT,
        threshold: 0,
        adjust: Point::default(),
        hold: Hold::default(),
        curve: &curve,
    };
    let region = MemoryColor {
        hold: Hold {
            saturation: 0,
            value: 4,
        },
        ..MemoryColor::default()
    };
    let dither = PictureDither {
        matrix: [16; 16],
        ..PictureDither::default()
    };
    let start = s.records().len();
    let p = Profile::default();
    for profile in [
        Profile {
            hsic: Hsic {
                hue: 4096,
                ..Hsic::default()
            },
            ..p
        },
        Profile {
            protect: Protect(64),
            ..p
        },
        Profile {
            six_zone: Some(zone),
            ..p
        },
        Profile {
            six_zone: Some(SixZone {
                axes: Axes(8),
                ..zone
            }),
            ..p
        },
        Profile {
            value_lut: Some(&values),
            ..p
        },
        Profile {
            inverse_gamma: Some(InverseGamma {
                channels: &input,
                strength: 8,
            }),
            ..p
        },
        Profile {
            sky: Some(&region),
            ..p
        },
        Profile {
            dither: Some(&dither),
            ..p
        },
    ] {
        assert_eq!(
            c.submit_color(&s, &Frame::BLACK, &profile),
            Err(Error::Invalid(Invalid::Color))
        );
    }
    assert_eq!(s.records().len(), start);
}

#[test]
fn send_size() {
    use hw::{NopHal, testing::ZeroMmio};
    let mut c = Controller::new(ZeroMmio, ZeroMmio, CFG).unwrap();
    let profile = Profile::default();
    let f = c.commit_color(&NopHal, &Frame::BLACK, &profile);
    hw::testing::assert_send(&f);
    println!("commit_color {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn qualifiers(enabled in 0..8u8,protect in 0..64u8,codes in 0..16u8,holds in 0..4096u32) {
        let s=world();
        let mut c=bring_up(&s);
        let region=|n:u32|MemoryColor{
            adjust:[n+1,n+2,n+3],hue:n+4,saturation:n+5,value:n+6,gain:n+7,
            hold:Hold{
                saturation:u8::try_from((holds>>(4*n))&3).unwrap(),
                value:u8::try_from((holds>>(4*n+2))&3).unwrap(),
            },
        };
        let mem=[region(0),region(1),region(2)];
        let profile=Profile{
            skin:(enabled&1!=0).then_some(&mem[0]),sky:(enabled&2!=0).then_some(&mem[1]),
            foliage:(enabled&4!=0).then_some(&mem[2]),
            hsic:Hsic{hue:u16::from(codes&1),saturation:u16::from(codes&2),value:codes&4,contrast:codes&8},
            protect:Protect(protect),
            ..Profile::default()
        };
        s.run(c.commit_color(&s,&Frame::BLACK,&profile)).unwrap();
        s.with_device(|d,_|{
            let op=d.active(PA_OPMODE);
            assert_eq!((op>>25)&15,u32::from(codes));
            assert_eq!(op&(1<<20)!=0,codes|enabled|protect!=0);
            for (i,bit) in [22,23,24,18,17,3].into_iter().enumerate(){
                assert_eq!(op&(1<<bit)!=0,protect&(1<<i)!=0);
            }
            for (i,&bit) in [5,7,6].iter().enumerate() {
                let present=enabled&(1<<i)!=0;
                assert_eq!(op&(1<<bit)!=0,present);
                let region=if present{mem[i]}else{MemoryColor::default()};
                let values=[region.adjust[0],region.adjust[1],region.hue,region.saturation,region.value];
                for(j,v)in values.into_iter().enumerate() {
                    assert_eq!(d.active(MEMCOL_PWL0.at(i*5+j,4)),v);
                }
                assert_eq!(d.active(MEMCOL_PWL2.at(i*2,4)),region.adjust[2]);
                assert_eq!(d.active(MEMCOL_PWL2.at(i*2+1,4)),region.gain);
                assert_eq!(d.active(PA_PWL_HOLD)>>(i*4)&15,if present {holds>>(i*4)&15} else {0});
            }
        });
    }
}
