//! Protocol claim, suspend and interrupt behavior.
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send, assert_sync},
};
use proptest::prelude::*;
use qcom_ipcc::{Config, Controller, Error, Fault, Invalid, Route, client, signal};
use qcom_ipcc_model::{Fault as Injection, Model};
use sim::{DMA_BASE, Sim};

#[test]
fn explicit_clear_and_independent_routes() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::MPROC).unwrap();
    let glink = Route::new(client::LPASS, signal::GLINK_QMP);
    let smp = Route::new(client::LPASS, signal::SMP2P);
    assert_eq!(c.enable(glink, true), Err(Error::Invalid(Invalid::State)));
    c.start(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.mode, 0x90);
        m.raise(smp);
        m.raise(glink);
        m.raise(glink);
    });
    assert!(!s.irq_asserted());
    c.enable(glink, true).unwrap();
    assert!(s.irq_asserted());
    let irq = c.irq_handle().unwrap();
    assert_eq!(irq.pending(), Ok(Some(glink)));
    assert_eq!(irq.take_irq(), Ok(Some(glink)));
    assert_eq!(irq.take_irq(), Ok(None));
    assert!(!s.irq_asserted());
    c.enable(smp, true).unwrap();
    assert_eq!(irq.take_irq(), Ok(Some(smp)));
    c.enable(glink, false).unwrap();
    assert!(!c.enabled(glink));
    let bell = c.doorbell(glink).unwrap();
    assert_eq!(bell.route(), glink);
    bell.notify(&s);
    s.with_device(|m, _| {
        assert_eq!(m.sent, [glink]);
        m.reset();
    });
    c.restore().unwrap();
    s.with_device(|m, _| {
        assert!(m.enabled(smp) && !m.enabled(glink));
        assert_eq!(m.mode, 0x90);
    });
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert!(!m.enabled(smp));
        assert_eq!(m.mode, 0x91);
    });
}
#[test]
fn invalid_routes_removal_and_mode_failure() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::MPROC).unwrap();
    s.with_device(|m, _| m.inject(Some(Injection::ReadOnly)));
    assert_eq!(c.start(&s), Err(Error::Device(Fault::Config)));
    s.with_device(|m, _| m.inject(Some(Injection::Unexpected(0xdead_beef))));
    c.start(&s).unwrap();
    assert_eq!(
        c.enable(Route::new(0, 4), true),
        Err(Error::Invalid(Invalid::Route))
    );
    assert!(matches!(
        c.doorbell(Route::new(25, 0)),
        Err(Error::Invalid(Invalid::Route))
    ));
    let irq = c.irq_handle().unwrap();
    assert_eq!(
        irq.take_irq(),
        Err(Error::Device(Fault::Signal(0xdead_beef)))
    );
    assert_eq!(irq.pending(), Ok(None));
    s.with_device(|m, _| m.vanish());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
    assert_eq!(c.restore(), Err(Error::Gone));
}
#[test]
fn handles() {
    let mut c = Controller::new(ZeroMmio, Config::COMPUTE).unwrap();
    c.start(&NopHal).unwrap();
    let bell = c.doorbell(Route::new(16, 31)).unwrap();
    assert_sync(&bell);
    assert_send(&bell);
    assert_send(&c.irq_handle().unwrap());
}
proptest! {
#[test]
fn round_trip(client in any::<u16>(),signal in any::<u16>()){
let route=Route::new(client,signal);
let id=route.packed();
prop_assert_eq!(id.to_le_bytes(),[signal as u8,(signal>>8)as u8,client as u8,(client>>8)as u8]);
prop_assert_eq!(Route::decode(id),(id!=u32::MAX).then_some(route));
}
#[test]
fn mask_replay(client in 0u16..25,signal in 0u16..32,on in any::<bool>()){
let s=Sim::new(Model::default(),DMA_BASE);
let mut c=Controller::new(s.mmio(),Config::COMPUTE).unwrap();
let r=Route::new(client,signal);
c.start(&s).unwrap();c.enable(r,on).unwrap();
s.with_device(|m,_|m.reset());
c.restore().unwrap();
prop_assert_eq!(c.enabled(r),on);prop_assert_eq!(s.with_device(|m,_|m.enabled(r)),on);
}
}
