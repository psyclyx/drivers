//! Firmware requests, late completions and GSC DMA.
use google_gsa::{Config, Controller, Datagram, Error, Fault, Image, Invalid, State, Wait, wire};
use google_gsa_model::{Fault as Inject, Gsa};
use hw::{Bound, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const CFG: Config = Config {
    reply: Bound::new(ms(5), ms(1)),
};
#[test]
fn authentication() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
    c.start(&s).unwrap();
    let header = [0x62; 4096];
    let phys = 0x5_2345_6000;
    assert_eq!(
        s.run(c.load(&s, Image::Aoc, &header, phys)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.acquire(&s)).unwrap();
    s.with_device(|d, _| d.inject(Inject::Reject(2)));
    assert_eq!(
        s.run(c.load(&s, Image::Aoc, &header, phys)),
        Err(Error::Device(Fault::Remote(2)))
    );
    assert_eq!(c.state(), State::Ready);
    s.run(c.load(&s, Image::Aoc, &header, phys)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.header, header);
        assert_eq!(d.body, phys);
        assert_eq!(d.log[2].0, 90);
        assert!(d.awake);
    });
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::State)));
    s.run(c.release(&s)).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn lengths() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(2048, 8), CFG).unwrap();
    c.start(&s).unwrap();
    s.run(c.acquire(&s)).unwrap();
    assert_eq!(
        s.run(c.datagram(&s, 0, Datagram::Read(&mut [0; 8]))),
        Err(Error::Invalid(Invalid::Direction))
    );
    assert_eq!(
        s.run(c.datagram(&s, 0, Datagram::Write(&[0; 2049]))),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(
        s.run(c.call(&s, 1, 0, &[], &mut [0; 2049])),
        Err(Error::Invalid(Invalid::Length))
    );
    s.with_device(|d, _| assert_eq!(d.log.len(), 1));
}
#[test]
fn traffic() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
    c.start(&s).unwrap();
    s.run(c.acquire(&s)).unwrap();
    s.run(c.datagram(&s, 2, Datagram::Write(&[8; 2048])))
        .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.datagram, [8; 2048]);
        d.reply = vec![3, 4];
        d.status = u32::MAX;
    });
    let mut read = [9; 4];
    s.run(c.datagram(&s, 0x8000_0002, Datagram::Read(&mut read)))
        .unwrap();
    assert_eq!(read, [3, 4, 0, 0]);
    let mut out = [0xee; 5];
    let r = s.run(c.call(&s, 5, 99, &[6, 7, 8], &mut out)).unwrap();
    assert_eq!(out, [3, 4, 0xee, 0xee, 0xee]);
    assert_eq!((r.length, r.status), (2, u32::MAX));
    s.with_device(|d, _| assert_eq!(d.datagram, [6, 7, 8]));
}
#[test]
fn late_completion() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, _| d.inject(Inject::Stall));
    assert!(matches!(
        s.run(c.acquire(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(c.state(), State::Pending);
    assert_eq!(s.run(c.acquire(&s)), Err(Error::Invalid(Invalid::State)));
    s.with_device(|d, _| {
        assert_eq!(d.log.len(), 1);
        d.complete();
    });
    s.run(c.recover(&s)).unwrap();
    assert!(c.acquired());
    s.run(c.release(&s)).unwrap();
}
#[test]
fn untrusted_counts() {
    for fault in [Inject::Words, Inject::Tag, Inject::Overrun] {
        let s = Sim::new(Gsa::default(), DMA_BASE);
        let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
        c.start(&s).unwrap();
        s.run(c.acquire(&s)).unwrap();
        s.with_device(|d, _| d.inject(fault));
        let mut out = [0xab; 9];
        assert_eq!(
            s.run(c.call(&s, 1, 2, &[2, 3], &mut out)),
            Err(Error::Device(Fault::Reply))
        );
        assert_eq!(out, [0xab; 9]);
        assert_eq!(c.state(), State::Failed);
        s.with_device(|d, _| d.reset());
        c.after_reset(&s);
        c.start(&s).unwrap();
        assert!(!c.acquired());
    }
}
proptest! {
#[test]
fn size(args in prop::collection::vec(any::<u32>(),0..20)){
if let Ok(req)=wire::request(90,&args){
prop_assert_eq!(req[1] as usize,args.len());prop_assert_eq!(&req[2..2+args.len()],&args[..]);
}else{prop_assert!(args.len()>14);}
}
}
#[test]
fn futures() {
    let h = hw::NopHal;
    let mut c = Controller::new(
        hw::testing::ZeroMmio,
        hw::dma::HostDma::new([0; 4096], DMA_BASE),
        CFG,
    )
    .unwrap();
    let mut out = [0; 32];
    {
        let f = c.sjtag_status(&h);
        hw::testing::assert_send(&f);
        println!("sjtag_status {}", size_of_val(&f));
    }
    {
        let f = c.acquire(&h);
        hw::testing::assert_send(&f);
        println!("acquire {}", size_of_val(&f));
    }
    {
        let f = c.load(&h, Image::Aoc, &[0; 4096], 0);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
    {
        let f = c.call(&h, 0, 1, &[], &mut out);
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
    {
        let f = c.datagram(&h, 0x8000_0000, Datagram::Read(&mut out));
        hw::testing::assert_send(&f);
        println!("datagram {}", size_of_val(&f));
    }
}

#[test]
fn sjtag_reads_each_snapshot_without_a_dma_lease() {
    use gsa::sjtag::Access;
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
    assert_eq!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Invalid(Invalid::State))
    );
    c.start(&s).unwrap();
    let idle = s.run(c.sjtag_status(&s)).unwrap();
    assert_eq!((idle.consent, idle.status.access()), (None, Access::Locked));
    s.with_device(|d, _| {
        assert_eq!(d.log, [(100, vec![])]);
        assert!(!d.awake);
        d.sjtag = [1, 0x110, 42];
    });
    let live = s.run(c.sjtag_status(&s)).unwrap();
    assert_eq!(
        (live.consent, live.status.access(), live.ticks),
        (Some(true), Access::Authenticated, 42)
    );
    s.with_device(|d, _| d.sjtag[1] |= 0x2000_0000);
    assert_eq!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Device(Fault::Sjtag(0x2000_0110)))
    );
    s.with_device(|d, _| d.inject(Inject::Stall));
    assert!(matches!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.with_device(|d, _| {
        d.complete();
        d.sjtag = [0, 0x10, 3];
    });
    s.run(c.recover(&s)).unwrap();
    let after = s.run(c.sjtag_status(&s)).unwrap();
    assert_eq!((after.consent, after.ticks), (Some(false), 3));
    assert!(!c.acquired());
    c.stop(&s).unwrap();
}

#[test]
fn sjtag_validates_the_exact_reply_width() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), CFG).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, _| d.inject(Inject::Overrun));
    assert_eq!(s.run(c.sjtag_status(&s)), Err(Error::Device(Fault::Reply)));
    assert_eq!(c.state(), State::Failed);
}
