//! Convention negotiation, busy and interrupted-call behavior.
use hw::{Bound, BusAddr, NopHal, dma::HostDma, time::ms};
use proptest::prelude::*;
use qcom_scm::{
    Config, Controller, Error, Fault, Invalid, State, Unsupported, Wait,
    wire::{self, EXT_BYTES},
};
use qcom_scm_model::{Conduit, Injection, Model, ModelConfig};
use scm::{
    Arg, Mode, Reply, Request,
    memory::{Grant, HLOS, RW, Region, WLAN, WLAN_CE, assign},
    service::{self, Pas},
};
use sim::{DMA_BASE, Sim};
use smccc::Width;
fn world(width: Width) -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig {
            width,
            available: true,
        }),
        DMA_BASE,
    )
}
type Device<'a> = Controller<Conduit<'a, sim::SimMmio<Model>>, sim::SimDma<Model>>;
fn start(s: &Sim<Model>, cfg: Config) -> Device<'_> {
    let mut c = Controller::new(Conduit::new(s, s.mmio()), s.alloc(EXT_BYTES, 64), cfg);
    c.start(s).unwrap();
    c
}
#[test]
fn width_and_arguments() {
    for w in [Width::Smc64, Width::Smc32] {
        let s = world(w);
        let mut c = start(&s, Config::probe(3));
        assert_eq!(c.width(), Some(w));
        let n = if w == Width::Smc64 { 1 } else { 2 };
        s.with_device(|d, _| {
            assert_eq!(d.frames.len(), n);
            assert_eq!(d.frames[0].1, [0xc200_0601, 1, 0x0200_0601, 0, 0, 0, 0, 0]);
        });
        for i in 0..=10 {
            let args = core::array::from_fn::<_, 10, _>(|k| Arg::Value(k as u64 + 10));
            let r = Request::from_slice(service::HDCP, &args[..i]).unwrap();
            s.run(c.call(&s, &r)).unwrap();
            s.with_device(|d, _| {
                assert!(d.valid);
                let inv = d.requests.last().unwrap();
                assert_eq!(&inv.arguments, r.words());
                assert_eq!(inv.info, r.arginfo());
                assert_eq!(inv.function.width(), w);
            });
        }
        c.stop(&s).unwrap();
        assert_eq!(
            c.try_call(&s, &Pas(2).start()),
            Err(Error::Invalid(Invalid::State))
        );
    }
}
#[test]
fn no_legacy_fallback() {
    let s = Sim::new(
        Model::new(ModelConfig {
            width: Width::Smc32,
            available: false,
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(EXT_BYTES, 64),
        Config::probe(1),
    );
    assert_eq!(
        c.start(&s),
        Err(Error::Unsupported(Unsupported::Convention))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn interrupt_continuation() {
    let s = world(Width::Smc64);
    let mut c = start(&s, Config::probe(1));
    let cookies = [0x2001, 0x4003, 0x8005];
    s.with_device(|d, _| {
        for x in cookies {
            d.inject(Injection::Interrupt(x));
        }
        d.inject(Injection::Response([5, 6, 7]));
    });
    let r = service::ice_config(12, BusAddr(0x8000), 100, 3, 8, 20);
    assert_eq!(
        s.run(c.call(&s, &r)),
        Err(Error::Device(Fault::Interrupted))
    );
    assert_eq!(c.state(), State::Interrupted);
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.try_call(&s, &r), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.resume(&s), Ok(Reply([5, 6, 7])));
    assert_eq!(c.state(), State::Running);
    s.with_device(|d, _| {
        assert!(d.valid);
        assert_eq!(d.frames.len(), 5);
        for (i, &cookie) in cookies.iter().enumerate() {
            assert_eq!(d.frames[i + 2].1[6], cookie);
            assert_eq!(&d.frames[i + 2].1[1..6], &d.frames[1].1[1..6]);
        }
        assert_eq!(d.requests.len(), 2);
    });
}
#[test]
fn interrupted_probe() {
    let s = world(Width::Smc64);
    let mut c = Controller::new(Conduit::new(&s, s.mmio()), s.alloc(8, 8), Config::probe(0));
    s.with_device(|d, _| d.inject(Injection::Interrupt(4)));
    assert_eq!(c.start(&s), Err(Error::Device(Fault::Interrupted)));
    assert_eq!(c.resume(&s), Ok(Reply([1, 0, 0])));
    assert_eq!(c.state(), State::Failed);
    c.start(&s).unwrap();
    assert_eq!(c.width(), Some(Width::Smc64));
}
#[test]
fn busy_retry_and_cancel() {
    let s = world(Width::Smc64);
    let mut cfg = Config::probe(3);
    cfg.timeouts.busy = Bound::new(ms(20), ms(5));
    let mut c = start(&s, cfg);
    let r = Pas(3).start();
    for request in [
        r.with_mode(Mode::Once),
        r.with_mode(Mode::Fast),
        service::ice_config(0, BusAddr(0x8000), 100, 3, 8, 10),
        service::ice_clear(0, 10),
    ] {
        s.with_device(|d, _| d.inject(Injection::Busy));
        let before = s.now();
        assert_eq!(s.run(c.call(&s, &request)), Err(Error::Device(Fault::Busy)));
        assert_eq!(before, s.now());
    }
    s.with_device(|d, _| d.inject(Injection::Busy));
    assert!(s.run_within(ms(1), c.call(&s, &r)).is_none());
    assert_eq!(c.state(), State::Running);
    let before = s.now();
    s.with_device(|d, _| {
        for _ in 0..2 {
            d.inject(Injection::Busy);
        }
    });
    s.run(c.call(&s, &r)).unwrap();
    assert_eq!(s.now() - before, ms(10));
    s.with_device(|d, _| {
        for _ in 0..5 {
            d.inject(Injection::Busy);
        }
    });
    assert!(matches!(
        s.run(c.call(&s, &r)),
        Err(Error::Timeout {
            waiting_for: Wait::Busy,
            ..
        })
    ));
    s.run(c.call(&s, &r)).unwrap();
}
#[test]
fn gpu_aperture_outlasts_one_exhausted_busy_bound() {
    // LINUX paces 21 retries over 630 ms, then the vendor GPU driver
    // repeats the call once.
    for (rejections, ok) in [(0, true), (1, true), (22, true), (44, false)] {
        let s = world(Width::Smc64);
        let mut c = start(&s, Config::probe(1));
        s.with_device(|d, _| {
            d.requests.clear();
            d.frames.clear();
            for _ in 0..rejections {
                d.inject(Injection::Busy);
            }
        });
        let r = s.run(scm::aperture::set(&mut c, &s, 0));
        assert_eq!(r.is_ok(), ok, "{rejections}: {r:?}");
        s.with_device(|d, _| {
            assert!(d.valid);
            assert_eq!(d.frames.len(), rejections + usize::from(ok));
            for (_, f) in &d.frames {
                assert_eq!(
                    f,
                    &[
                        0x4200_0c1b,
                        4,
                        0xffff_0000,
                        0xffff_ffff,
                        0xffff_ffff,
                        0xffff_ffff,
                        0,
                        0
                    ]
                );
            }
        });
        assert_eq!(c.state(), State::Running);
    }
}
#[test]
fn scratch_and_status() {
    let s = world(Width::Smc32);
    let mut c = Controller::new(Conduit::new(&s, s.mmio()), s.alloc(4, 8), Config::probe(1));
    c.start(&s).unwrap();
    let r = service::ice_config(0, BusAddr(0x8000), 64, 0, 0, 0);
    assert_eq!(c.try_call(&s, &r), Err(Error::Invalid(Invalid::Scratch)));
    assert_eq!(
        c.try_call(&s, &Pas(1).init(BusAddr(1 << 32))),
        Err(Error::Unsupported(Unsupported::Width))
    );
    s.with_device(|d, _| {
        d.inject(Injection::Status(-2));
        d.inject(Injection::Response([u64::MAX, 3, 4]));
    });
    assert_eq!(
        c.try_call(&s, &Pas(2).shutdown()),
        Err(Error::Device(Fault::Firmware(-2)))
    );
    assert_eq!(
        c.try_call(&s, &Pas(2).start()),
        Ok(Reply([0xffff_ffff, 3, 4]))
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(
        c.try_call(&s, &r.with_mode(Mode::Fast)),
        Err(Error::Invalid(Invalid::Scratch))
    );
    assert_eq!(c.try_call(&s, &Pas(1).shutdown()), Err(Error::Gone));
}
#[test]
fn wlan_assignment_with_indirect_list() {
    let s = world(Width::Smc64);
    let mut c = start(&s, Config::probe(1));
    let mut scratch = s.alloc(192, 64);
    let mut vm = 1 << HLOS;
    let area = [Region {
        base: 0x8000_0000,
        size: 0x10_0000,
    }];
    let grants = [
        Grant {
            vmid: WLAN,
            permissions: RW,
        },
        Grant {
            vmid: WLAN_CE,
            permissions: RW,
        },
    ];
    s.run(assign(&mut c, &s, &mut scratch, &area, &mut vm, &grants))
        .unwrap();
    assert_eq!(vm, (1 << WLAN) | (1 << WLAN_CE));
    s.with_device(|d, cx| {
        let r = d.requests.last().unwrap();
        let a = r.arguments;
        assert_eq!(r.info, 0x1117);
        assert_eq!(cx.read_u64_le(BusAddr(a[0])), area[0].base);
        assert_eq!(cx.read_u32_le(BusAddr(a[2])), u32::from(HLOS));
        assert_eq!(cx.read_u32_le(BusAddr(a[4] + 24)), u32::from(WLAN_CE));
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = Controller::new(
        smccc_model::Model::default(),
        HostDma::new([0; EXT_BYTES], BusAddr(0x8000)),
        Config::probe(1),
    );
    let r = Pas(1).shutdown();
    {
        let f = c.call(&h, &r);
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn convention_bounds(addr:u64,value:u64){
    let r=Request::new(service::HDCP,[Arg::Value(value);10]);
    let frame=wire::frame(&r,Width::Smc32,BusAddr(addr));
    let valid=addr.is_multiple_of(8)&&addr<=u64::from(u32::MAX)-55&&u32::try_from(value).is_ok();
    prop_assert_eq!(frame.is_ok(),valid);
 }
}
