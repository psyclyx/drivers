//! Control order, register sharing and proxy handoff.
use probe::query;
use proptest::prelude::*;
use qcom_refgen::{
    Config, Controller, Error, Fault, Invalid, Snapshot, State,
    regs::{REFGEN_REG_BG_CTRL, REFGEN_REG_BIAS_EN, REFGEN_REG_PWRDWN_CTRL5},
};
use qcom_refgen_model::{Fault as Inject, Model, ModelConfig};
use regulator::Level;
use sim::{DMA_BASE, Sim};
#[test]
fn split() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::Split);
    assert_eq!(c.set_enabled(&s, true), Err(Invalid::State.into()));
    let boot = c.start(&s).unwrap();
    assert!(!boot.enabled());
    assert!(query::only_reads(&s.records()));
    c.set_enabled(&s, true).unwrap();
    assert!(c.status().unwrap().enabled());
    c.set_enabled(&s, true).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(c.status(), Ok(boot));
    let bg = REFGEN_REG_BG_CTRL.offset;
    let bias = REFGEN_REG_BIAS_EN.offset;
    let trace = s.records();
    assert_eq!(query::count_writes(&trace, bg), 2);
    assert_eq!(query::count_writes(&trace, bias), 2);
    let a = query::find_write(&trace, bg, |v| v == 0x47).unwrap();
    let b = query::find_write(&trace, bias, |v| v == 0x27).unwrap();
    let off = query::find_write(&trace, bias, |v| v == 0x26).unwrap();
    let last = query::find_write(&trace, bg, |v| v == 0x45).unwrap();
    assert!(a < b && b < off && off < last);
}
#[test]
fn kona() {
    let s = Sim::new(
        Model::new(ModelConfig {
            layout: Config::Kona,
            control: 0x91,
            bias: 0,
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), Config::Kona);
    assert!(c.start(&s).unwrap().enabled());
    assert_eq!(
        s.run(c.level(&mut (), &s, 2)),
        Err(Invalid::Level(2).into())
    );
    s.run(c.level(&mut (), &s, 0)).unwrap();
    assert_eq!(c.state(), State::Disabled);
    c.stop(&s).unwrap();
    let trace = s.records();
    assert_eq!(
        query::writes(&trace, REFGEN_REG_PWRDWN_CTRL5.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>(),
        [0x90, 0x91]
    );
    assert_eq!(query::count_writes(&trace, REFGEN_REG_BIAS_EN.offset), 0);
}
#[test]
fn partial() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::Split);
    let boot = c.start(&s).unwrap();
    s.with_device(|d, _| d.inject(Some(Inject::Bias)));
    assert_eq!(c.set_enabled(&s, true), Err(Fault::Readback(8).into()));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|d, _| d.inject(None));
    c.stop(&s).unwrap();
    assert_eq!(c.status(), Ok(boot));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.start(&s), Err(Error::Gone));
}
#[test]
fn send() {
    let mut c = Controller::new(hw::testing::ZeroMmio, Config::Split);
    let h = hw::NopHal::new();
    let mut unit = ();
    c.start(&h).unwrap();
    {
        let f = c.level(&mut unit, &h, 1);
        hw::testing::assert_send(&f);
        println!("level {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn split_fields(bg in any::<u32>(),bias in any::<u32>(),on in any::<bool>()){
let s=Snapshot::decode(Config::Split,bg,bias);
prop_assert_eq!(s.enabled(),((bg>>1)&3)==3&&bias%8==7);
prop_assert_eq!(s,Snapshot::decode(Config::Split,bg^!6,bias^!7));
prop_assert_eq!(Snapshot::decode(Config::Kona,bg,bias).enabled(),bg%2!=0);
prop_assert_eq!(Snapshot::request(Config::Split,on).enabled(),on);
prop_assert_eq!(Snapshot::request(Config::Kona,on).enabled(),on);
}
}
