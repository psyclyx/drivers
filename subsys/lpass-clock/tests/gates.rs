//! Vote aggregation, resource switching and failed transactions.
use hw::{Kind, NopHal, time::ms};
use lpass_clock::{Clock, Clocks, Error, Fault, Invalid, Manager, Mask, State};
use lpass_clock_model::{Model, ModelConfig};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
#[test]
fn shared_hardware_and_make_before_break() {
    let s = sim();
    let mut manager = Manager::<2>::new();
    let mut provider = Model::new(ModelConfig::default());
    let tx = Mask::TX | Mask::TX_NPL | Mask::AUDIO;
    let rx = Mask::RX | Mask::RX_NPL | Mask::AUDIO;
    s.run(manager.port(&mut provider, 0).unwrap().request(&s, tx))
        .unwrap();
    s.run(
        manager
            .port(&mut provider, 1)
            .unwrap()
            .request(&s, Mask::AUDIO),
    )
    .unwrap();
    assert_eq!(manager.physical(), tx);
    s.run(manager.port(&mut provider, 0).unwrap().request(&s, rx))
        .unwrap();
    s.run(
        manager
            .port(&mut provider, 0)
            .unwrap()
            .request(&s, Mask::NONE),
    )
    .unwrap();
    assert_eq!(manager.physical(), Mask::AUDIO);
    s.run(
        manager
            .port(&mut provider, 1)
            .unwrap()
            .request(&s, Mask::NONE),
    )
    .unwrap();
    assert_eq!(provider.active, Mask::NONE);
    assert_eq!(
        provider.requests,
        [
            (Clock::Audio, true),
            (Clock::Tx, true),
            (Clock::TxNpl, true),
            (Clock::Rx, true),
            (Clock::RxNpl, true),
            (Clock::TxNpl, false),
            (Clock::Tx, false),
            (Clock::RxNpl, false),
            (Clock::Rx, false),
            (Clock::Audio, false)
        ]
    );
}
#[test]
fn invalid_request_preserves_claim() {
    let s = sim();
    let mut manager = Manager::<1>::new();
    let mut p = Model::new(ModelConfig::default());
    assert!(manager.port(&mut p, 1).is_err());
    let mut port = manager.port(&mut p, 0).unwrap();
    s.run(port.request(&s, Mask::MACRO)).unwrap();
    for mask in [
        Mask::VA_NPL,
        Mask::TX_NPL,
        Mask::WSA_NPL,
        Mask::RX_NPL,
        Mask::BT_SWR_2X,
        Mask(1 << 15),
    ] {
        assert_eq!(
            s.run(port.request(&s, mask)),
            Err(Error::Invalid(Invalid::Mask))
        );
        assert_eq!(port.requested(), Mask::MACRO);
    }
    assert_eq!(p.requests.len(), 1);
}
#[test]
fn restore_after_rejection_at_any_gate() {
    let s = sim();
    let old = Mask::AUDIO | Mask::TX | Mask::TX_NPL;
    let new = Mask::MACRO | Mask::VA | Mask::VA_NPL;
    for n in 0..6 {
        let mut manager = Manager::<1>::new();
        let mut p = Model::new(ModelConfig::default());
        s.run(manager.port(&mut p, 0).unwrap().request(&s, old))
            .unwrap();
        p.inject(Some((p.requests.len() + n, Kind::Device)));
        let result = s.run(manager.port(&mut p, 0).unwrap().request(&s, new));
        assert!(matches!(result, Err(Error::Device(Fault::Gate(_)))));
        assert_eq!(manager.requested(0), Ok(old));
        assert_eq!(manager.physical(), p.active);
        assert_eq!(manager.state(), State::Rejected);
        s.run(manager.recover(&mut p, &s)).unwrap();
        assert_eq!(manager.physical(), old);
        assert_eq!(p.active, old);
    }
}
#[test]
fn cancellation_requires_restart() {
    let s = sim();
    let mut manager = Manager::<1>::new();
    let mut p = Model::new(ModelConfig {
        latency: ms(2),
        ..ModelConfig::default()
    });
    let desired = Mask::AUDIO | Mask::TX;
    assert_eq!(
        s.run_within(ms(3), manager.port(&mut p, 0).unwrap().request(&s, desired)),
        None
    );
    assert_eq!(manager.state(), State::Changing);
    assert_eq!(manager.physical(), Mask::AUDIO);
    assert_eq!(
        s.run(manager.recover(&mut p, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    p.restart();
    manager.reset(&s);
    s.run(manager.port(&mut p, 0).unwrap().request(&s, desired))
        .unwrap();
    assert_eq!(p.active, desired);
}
#[test]
fn removal_sweep() {
    let all = Mask(0x3fff);
    let s = sim();
    for k in 0..28 {
        let mut manager = Manager::<1>::new();
        let mut p = Model::new(ModelConfig {
            remove: Some(k),
            ..ModelConfig::default()
        });
        let mut port = manager.port(&mut p, 0).unwrap();
        let r = s.run_within(ms(1), async {
            port.request(&s, all).await?;
            port.request(&s, Mask::NONE).await
        });
        assert_eq!(r, Some(Err(Error::Gone)));
        assert_eq!(manager.state(), State::Unknown);
        assert_eq!(p.requests.len(), k + 1);
    }
}
#[test]
fn futures() {
    let mut manager = Manager::<2>::new();
    let mut p = Model::new(ModelConfig::default());
    let mut port = manager.port(&mut p, 0).unwrap();
    {
        let f = port.request(&NopHal, Mask::AUDIO);
        hw::testing::assert_send(&f);
        println!("request {}", size_of_val(&f));
    }
    {
        let f = manager.recover(&mut p, &NopHal);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn clients_are_independent(old in 0u16..=0x3fff,new in 0u16..=0x3fff,keep in 0u16..=0x3fff){
 let complete=|bits:u16|Mask(bits|((bits&0x22a8)>>1));
 let s=sim();
 let mut manager=Manager::<2>::new();
 let mut p=Model::new(ModelConfig::default());
 s.run(manager.port(&mut p,1).unwrap().request(&s,complete(keep))).unwrap();
 for mask in [complete(old),complete(new),Mask::NONE]{
 s.run(manager.port(&mut p,0).unwrap().request(&s,mask)).unwrap();
 prop_assert_eq!(manager.physical(),p.active);
 prop_assert_eq!(p.active,mask|complete(keep));
 }
 }
}

#[test]
fn aggregate_cache_cannot_conceal_provider_restart() {
    for slot in [0, 1] {
        let s = sim();
        let mut manager = Manager::<2>::new();
        let mut provider = Model::new(ModelConfig::default());
        s.run(
            manager
                .port(&mut provider, 0)
                .unwrap()
                .request(&s, Mask::AUDIO),
        )
        .unwrap();
        provider.restart();
        assert_eq!(
            s.run(
                manager
                    .port(&mut provider, slot)
                    .unwrap()
                    .request(&s, Mask::AUDIO)
            ),
            Err(Error::Gone)
        );
        assert_eq!(manager.state(), State::Unknown);
        assert_eq!(manager.requested(1), Ok(Mask::NONE));
        assert_eq!(manager.physical(), Mask::AUDIO);
        assert_eq!(provider.requests.len(), 1);
        manager.reset(&s);
        s.run(
            manager
                .port(&mut provider, slot)
                .unwrap()
                .request(&s, Mask::AUDIO),
        )
        .unwrap();
        assert_eq!(provider.active, Mask::AUDIO);
        assert_eq!(provider.requests.len(), 2);
    }
}
