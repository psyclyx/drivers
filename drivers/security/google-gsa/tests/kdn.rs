//! KDN service, volatile reset, sizing, cancellation and DMA lifetime.
use google_gsa::{Config, Controller, Error, Fault, Invalid, State, wire};
use google_gsa_model::{Fault as Inject, Gsa};
use gsa::kdn::{Operation, Service, Slot, Update, Wrapped};
use hw::{Bound, BusAddr, exec::step, time::ms};
use proptest::prelude::*;
use sim::{Sim, SimDma, SimMmio};
type Client = Controller<SimMmio<Gsa>, SimDma<Gsa>>;
const BASE: BusAddr = BusAddr(0x5_1234_5000);
const CFG: Config = Config {
    reply: Bound::new(ms(3), ms(1)),
};

fn world(n: usize) -> (Sim<Gsa>, Client) {
    let s = Sim::new(Gsa::default(), BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(n, 8), CFG).unwrap();
    c.start(&s).unwrap();
    s.run(c.kdn(&s, Operation::Configure)).unwrap();
    (s, c)
}

fn clean(s: &Sim<Gsa>) {
    s.with_device(|_, cx| assert!(cx.bus().region(BASE).iter().all(|b| *b == 0)));
}
fn program() -> Operation<'static> {
    Operation::Update(Update::Program(
        Slot::new(14).unwrap(),
        Wrapped::new(&[0x21; 96]).unwrap(),
    ))
}

#[test]
fn key_lifetime_and_request_words() {
    let (s, mut c) = world(128);
    let slot = Slot::new(14).unwrap();
    assert_eq!(
        s.run(c.kdn(&s, program())),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.acquire(&s)).unwrap();
    s.run(c.kdn(&s, program())).unwrap();
    clean(&s);
    s.with_device(|d, _| {
        assert_eq!(d.keys.live, 1 << 14);
        d.keys.host_reset();
        assert_eq!(d.keys.live, 0);
        assert_eq!(d.keys.retained, 1 << 14);
        d.keys.child = [0x96; 32];
    });
    let mut child = [0; 32];
    s.run(c.kdn(
        &s,
        Operation::Derive(Wrapped::new(&[1; 16]).unwrap(), &mut child),
    ))
    .unwrap();
    assert_eq!(child, [0x96; 32]);
    clean(&s);
    s.run(c.release(&s)).unwrap();
    s.run(c.kdn(&s, Operation::Restore)).unwrap();
    s.with_device(|d, _| assert_eq!(d.keys.live, 1 << 14));
    s.run(c.acquire(&s)).unwrap();
    s.run(c.kdn(&s, Operation::Update(Update::Evict(slot))))
        .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.keys.live | d.keys.retained, 0);
        assert_eq!(
            d.log,
            [
                (75, vec![2, 0]),
                (150, vec![]),
                (73, vec![0x1234_5000, 5, 96, 96, 14]),
                (72, vec![0x1234_5000, 5, 32, 16, 0]),
                (151, vec![]),
                (74, vec![]),
                (150, vec![]),
                (73, vec![0x1234_5000, 5, 0, 0, 14])
            ]
        );
    });
}

#[test]
fn insufficient_staging_never_posts() {
    let (s, mut c) = world(31);
    s.run(c.acquire(&s)).unwrap();
    let mut child = [0x33; 32];
    for op in [
        program(),
        Operation::Derive(Wrapped::new(&[2; 4]).unwrap(), &mut child),
    ] {
        assert_eq!(s.run(c.kdn(&s, op)), Err(Invalid::Length.into()));
    }
    assert_eq!(child, [0x33; 32]);
    s.with_device(|d, _| assert_eq!(d.log.len(), 2));
    clean(&s);
}

#[test]
fn untrusted_response_cannot_publish_output() {
    for fault in [
        Inject::Overrun,
        Inject::Reject(123),
        Inject::Tag,
        Inject::Words,
    ] {
        let (s, mut c) = world(128);
        s.run(c.acquire(&s)).unwrap();
        s.with_device(|d, _| {
            d.keys.child = [1; 32];
            d.fault = Some(fault);
        });
        let mut child = [0x44; 32];
        let r = s.run(c.kdn(
            &s,
            Operation::Derive(Wrapped::new(&[0xab; 128]).unwrap(), &mut child),
        ));
        assert_eq!(child, [0x44; 32]);
        if fault == Inject::Reject(123) {
            assert_eq!(r, Err(Fault::Remote(123).into()));
            assert_eq!(c.state(), State::Ready);
        } else {
            assert_eq!(r, Err(Fault::Reply.into()));
            assert_eq!(c.state(), State::Failed);
            s.with_device(|d, _| d.reset());
            c.after_reset(&s);
        }
        clean(&s);
    }
}

#[test]
fn late_response_no_replay_and_staging_cleared() {
    let (s, mut c) = world(128);
    s.run(c.acquire(&s)).unwrap();
    s.with_device(|d, _| d.fault = Some(Inject::Stall));
    {
        let mut f = core::pin::pin!(c.kdn(&s, program()));
        assert!(step(f.as_mut()).is_pending());
    }
    assert!(c.kdn_pending());
    assert_eq!(
        s.run(c.kdn(&s, Operation::Restore)),
        Err(Invalid::State.into())
    );
    assert!(matches!(
        s.run(c.finish_kdn(&s)),
        Err(Error::Timeout { .. })
    ));
    assert!(c.kdn_pending());
    s.with_device(|d, cx| {
        assert_eq!(d.keys.live, 1 << 14);
        assert_eq!(&cx.bus().region(BASE)[..96], &[0x21; 96]);
        assert_eq!(d.log.len(), 3);
        d.complete();
    });
    s.run(c.finish_kdn(&s)).unwrap();
    assert!(!c.kdn_pending());
    assert_eq!(s.run(c.finish_kdn(&s)), Err(Invalid::State.into()));
    clean(&s);
    s.with_device(|d, _| {
        assert_eq!(d.log.len(), 3);
        d.fault = Some(Inject::Stall);
    });
    let mut out = [1; 32];
    assert!(matches!(
        s.run(c.kdn(
            &s,
            Operation::Derive(Wrapped::new(&[0x11; 80]).unwrap(), &mut out)
        )),
        Err(Error::Timeout { .. })
    ));
    s.with_device(|d, _| d.complete());
    s.run(c.recover(&s)).unwrap();
    assert_eq!(out, [1; 32]);
    clean(&s);
}

#[test]
fn futures() {
    let h = hw::NopHal;
    let mut c = Controller::new(
        hw::testing::ZeroMmio,
        hw::dma::HostDma::new([0; 128], BASE),
        CFG,
    )
    .unwrap();
    {
        let f = c.kdn(&h, program());
        hw::testing::assert_send(&f);
        println!("kdn {}", size_of_val(&f));
    }
    let f = c.finish_kdn(&h);
    hw::testing::assert_send(&f);
    println!("finish_kdn {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn kdn_argument_bounds(addr in prop_oneof![0u64..1<<36,(1u64<<36)-128..(1u64<<36)+64,any::<u64>()],n in 0usize..256,s in any::<u8>()){
        let slot=Slot::new(s);
        let cap=if slot.is_none(){n.max(32)}else{n};
        let valid=n<=128&&(n!=0||slot.is_some())&&addr<1<<36&&addr+cap as u64<=1<<36;
        let r=wire::kdn_data(addr,n,slot);
        prop_assert_eq!(r.is_ok(),valid);
        if let Ok([a,b,c,d,e])=r{
            prop_assert_eq!(u64::from(a)|(u64::from(b)<<32),addr);
            prop_assert_eq!((c as usize,d as usize,e),(cap,n,if s<15{u32::from(s)}else{0}));
        }
    }
}
