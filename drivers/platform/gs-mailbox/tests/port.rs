//! Both directions, backpressure, masks and coalescing.
use gs_mailbox::{Config, Error, Invalid, Mailbox, Wait, channel};
use gs_mailbox_model::Model;
use hw::{Bound, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
#[test]
fn masking() {
    for cfg in [Config::AOC, Config::GSA] {
        let s = Sim::new(Model::new(cfg), DMA_BASE);
        let mut p = Mailbox::new(s.mmio(), cfg).unwrap();
        p.enable(9).unwrap();
        s.with_device(|m, _| {
            m.data[0] = u32::MAX;
            m.raise(7);
        });
        assert!(s.irq_asserted());
        assert_eq!(p.shared_word(&s, 0), Ok(u32::MAX));
        assert_eq!(
            p.shared_word(&s, cfg.words),
            Err(Error::Invalid(Invalid::Length))
        );
        assert_eq!(p.pending(), Ok(7));
        let event = p.take(&s, 1).unwrap().unwrap();
        assert_eq!(event.pending, 1);
        assert_eq!(event.data()[0], u32::MAX);
        assert_eq!(event.data().len(), usize::from(cfg.words));
        assert_eq!(p.pending(), Ok(6));
        assert!(!s.irq_asserted());
        let saved = p.suspend(8).unwrap();
        assert_eq!((saved, p.enabled()), (9, Ok(8)));
        p.ack(6).unwrap();
        p.enable(saved).unwrap();
        assert_eq!(p.pending(), Ok(0));
    }
}
#[test]
fn no_clobber() {
    let s = Sim::new(Model::new(Config::AOC), DMA_BASE);
    let mut p = Mailbox::new(s.mmio(), Config::AOC).unwrap();
    assert_eq!(p.post(&s, 1, &[42]), Ok(true));
    assert_eq!(p.post(&s, 2, &[4]), Ok(false));
    p.notify(&s, 4).unwrap();
    p.notify(&s, 4).unwrap();
    let bound = Bound::new(ms(4), ms(1));
    assert!(matches!(
        s.run(p.send(&s, 8, &[], bound)),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    s.with_device(|m, _| {
        assert_eq!(m.consume(4), 4);
        assert_eq!(m.drain(), 1);
        assert_eq!(m.data[0], 42);
    });
    assert!(matches!(
        s.run(p.receive(&s, 8, bound)),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(p.post(&s, 2, &[0; 9]), Err(Error::Invalid(Invalid::Length)));
}
proptest! {
#[test]
fn loopback(data in any::<[u32;16]>(),i in 0u8..16){
let s=Sim::new(Model::new(Config::GSA),DMA_BASE);
let mut p=Mailbox::new(s.mmio(),Config::GSA).unwrap();
let bit=channel(i).unwrap();
s.with_device(|m,_|m.echo=true);
prop_assert_eq!(p.post(&s,bit,&data),Ok(true));
let e=p.take(&s,bit).unwrap().unwrap();
prop_assert_eq!(e.data(),&data[..]);
prop_assert_eq!(p.pending(),Ok(0));
}
}
#[test]
fn futures() {
    let mut p = Mailbox::new(hw::testing::ZeroMmio, Config::AOC).unwrap();
    let h = hw::NopHal;
    let bound = Bound::new(ms(2), ms(1));
    {
        let f = p.send(&h, 1, &[0], bound);
        hw::testing::assert_send(&f);
        println!("send {}", size_of_val(&f));
    }
    {
        let f = p.receive(&h, 1, bound);
        hw::testing::assert_send(&f);
        println!("receive {}", size_of_val(&f));
    }
}

#[test]
fn shifted() {
    use gs_mailbox::Half;
    use gs_mailbox_model::ModelConfig;
    let cfg = ModelConfig {
        port: Config::DBGC,
        half: Half::High,
        echo: true,
    };
    let s = Sim::new(Model::with_config(cfg), DMA_BASE);
    let mut p = Mailbox::with_receive_half(s.mmio(), cfg.port, cfg.half).unwrap();
    p.enable(0x0100).unwrap();
    p.notify(&s, 0x8100).unwrap();
    assert_eq!(p.pending(), Ok(0x8100));
    assert!(s.irq_asserted());
    assert_eq!(p.take(&s, 0x0100).unwrap().unwrap().pending, 0x0100);
    assert!(!s.irq_asserted());
    p.ack(0x8000).unwrap();
    assert_eq!(p.pending(), Ok(0));
    s.with_device(|m, _| m.vanish());
    assert_eq!(p.notify(&s, 1), Err(Error::Gone));
}
proptest! {
    #[test]
    fn half(bits in any::<u16>(),upper in any::<bool>()){
        use gs_mailbox::Half;
        let half=if upper{Half::High}else{Half::Low};
        let placed=half.place(bits);
        prop_assert_eq!(placed,if upper{u32::from(bits)*65536}else{u32::from(bits)});
        prop_assert_eq!(half.extract(placed),bits);
    }
}
