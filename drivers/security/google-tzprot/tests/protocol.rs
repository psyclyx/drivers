//! Remote rejection and continuation under lost replies.
use google_tzprot::{
    Config, Controller, Error, Fault, Invalid, Phase, Request, Wait, wire::RESPONSE,
};
use google_tzprot_model::{Injection, Model, ModelConfig};
use hw::{Bound, NopHal, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn settings() -> Config {
    let mut cfg = Config::LINUX;
    cfg.timeouts.packet = Bound::new(ms(4), ms(1));
    cfg
}
const REQUEST: Request = Request::Protection {
    id: 4,
    enabled: true,
};
#[test]
fn state_and_bins() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut c = Controller::new(Model::default(), settings()).unwrap();
    s.run(c.protect(&s, 4, true)).unwrap();
    let mut out = [0; 256];
    s.run(c.histogram(&s, 1, 3, &mut out)).unwrap();
    assert_eq!(out, core::array::from_fn(|i| i as u16));
    assert!(c.into_port().protected.contains(&4));
}
#[test]
fn delayed() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let model = Model::new(ModelConfig {
        latency: 9,
        busy: 2,
        ..ModelConfig::default()
    });
    let mut c = Controller::new(model, settings()).unwrap();
    assert_eq!(s.run_within(ms(1), c.call(&s, REQUEST)), None);
    assert_eq!(c.phase(), Phase::Queued);
    assert_eq!(c.cancel_unsent(&s), Ok(REQUEST));
    assert!(matches!(
        s.run(c.call(&s, REQUEST)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert_eq!(c.pending(), Some(REQUEST));
    assert_eq!(
        s.run(c.protect(&s, 1, false)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(c.phase(), Phase::Waiting);
    s.run(c.protect(&s, 4, true)).unwrap();
    assert_eq!(c.phase(), Phase::Ready);
    assert_eq!(c.into_port().requests, [REQUEST]);
}
#[test]
fn remote_refusal() {
    let mut endpoint = Model::default();
    endpoint.inject(Injection::Refuse(-13));
    let mut c = Controller::new(endpoint, settings()).unwrap();
    c.begin(&NopHal, REQUEST).unwrap();
    assert!(c.try_send(&NopHal).unwrap());
    assert_eq!(
        c.try_recv(&NopHal),
        Err(Error::Device(Fault::Status((-13_i32).cast_unsigned())))
    );
    assert_eq!(c.phase(), Phase::Ready);
    assert!(c.into_port().protected.is_empty());
}
#[test]
fn framing() {
    for fault in [Injection::Short, Injection::Command] {
        let mut endpoint = Model::default();
        endpoint.inject(fault);
        let mut c = Controller::new(endpoint, settings()).unwrap();
        c.begin(&NopHal, REQUEST).unwrap();
        c.try_send(&NopHal).unwrap();
        assert_eq!(c.try_recv(&NopHal), Err(Error::Device(Fault::Reply)));
        assert_eq!(c.phase(), Phase::Failed);
        assert_eq!(c.pending(), Some(REQUEST));
    }
}
#[test]
fn gone() {
    let mut endpoint = Model::default();
    endpoint.vanish();
    let mut c = Controller::new(endpoint, settings()).unwrap();
    c.begin(&NopHal, REQUEST).unwrap();
    assert_eq!(c.try_send(&NopHal), Err(Error::Gone));
    assert_eq!(c.phase(), Phase::Failed);
}
#[test]
fn futures() {
    let mut c = Controller::new(ipc_model::Queue::new(1, 1024), settings()).unwrap();
    let mut bins = [0; 256];
    {
        let f = c.protect(&NopHal, 3, true);
        hw::testing::assert_send(&f);
        println!("protect {}", size_of_val(&f));
    }
    {
        let f = c.histogram(&NopHal, 0, 1, &mut bins);
        hw::testing::assert_send(&f);
        println!("histogram {}", size_of_val(&f));
    }
    {
        let f = c.finish(&NopHal);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn request(id in any::<u32>(),on in any::<bool>(),dqe in any::<u8>(),channel in any::<u8>()){
for (r,words) in [(Request::Protection{id,enabled:on},[0,id,u32::from(on)]),(Request::Histogram{dqe,channel},[1,u32::from(dqe)*256+u32::from(channel),0])]{
let expected=words.map(u32::to_le_bytes);
prop_assert_eq!(&r.encode()[..],expected.as_flattened());
prop_assert_eq!(Request::read(expected.as_flattened()),Some(r));
}
}
#[test]
fn reject(n in 0..=RESPONSE,code in any::<u32>(),valid in any::<bool>()){
let mut b=[0u8;RESPONSE];
b[..4].copy_from_slice(&(if valid{0x8000_0000}else{code}).to_le_bytes());
prop_assert_eq!(REQUEST.check(&b[..n]).is_ok(),n==RESPONSE&&(valid||code==0x8000_0000));
}
}
