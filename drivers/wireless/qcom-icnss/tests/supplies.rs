//! Two radio clients on one physical RPM regulator.
mod common;
use common::*;
use hci_uart::qca;
use hci_uart_model::{Model as Serial, ModelConfig, Pins, Profile};
use hw::time::us;
use qcom_icnss::{Boot, Error, Invalid, Rail, Resource, power::Supply};
use qcom_icnss_model::{Platform, WLAN};
use qcom_rpm_regulator::{Config, Controller, Generation, Key, Scope, State, Type};
use qcom_rpm_regulator_model::{Model, SWITCHER};
use qmi::wlfw::Mode;
use regulator::{
    LinearRange,
    demand::{Consumer, Demand},
};
use rpm::Set::Active;

const RANGES: &[LinearRange] = &[LinearRange::new(500_000, 0, 60, 10_000)];
const V: Resource = Resource::Voltage(Rail::CxMx, 700_000, 820_000);
struct Shared {
    wlan: Supply,
    rail: Controller<2>,
    fw: Model,
}
impl Shared {
    fn new(s: &S) -> Self {
        let cfg = Config {
            ty: Type::Ldo(Generation::Pmic5),
            ..SWITCHER
        };
        let mut this = Self {
            rail: Controller::new(cfg),
            fw: Model::new(cfg),
            wlan: Supply::new(Rail::CxMx),
        };
        s.run(this.rail.start(&mut this.fw, s)).unwrap();
        this
    }
    async fn bt(&mut self, s: &S, rail: qca::Supply, level: qca::Level) -> bool {
        assert_eq!(rail, qca::Supply::CORE);
        let request = level.demand(Some((720_000, 800_000)), Some(7000));
        let mut slot = self.rail.consumer(0, Scope::Both, RANGES, 10_000).unwrap();
        slot.demand(&mut self.fw, s, request).await.is_ok()
    }
    async fn change(&mut self, s: &S, resource: Resource, on: bool) -> qcom_icnss::Result<()> {
        let mut slot = self.rail.consumer(1, Scope::Both, RANGES, 10_000).unwrap();
        self.wlan
            .change(&mut slot, &mut self.fw, s, resource, on)
            .await
    }
    async fn wifi(&mut self, s: &S, p: &mut Platform, r: Resource, on: bool) -> bool {
        if r.rail() == Some(Rail::CxMx) {
            self.change(s, r, on).await.is_ok()
        } else {
            p.change(r, on)
        }
    }
    fn check(&self, uv: u32, mode: u32) {
        assert_eq!(self.fw.value(Active, Key::Enable), Some(1));
        assert_eq!(self.fw.value(Active, Key::Voltage), Some(uv));
        assert_eq!(self.fw.value(Active, Key::LdoMode), Some(mode));
    }
}

#[test]
fn wireless_clients_share_the_same_supply_and_transport() {
    let (s, mut m, mut p) = world();
    let mut shared = Shared::new(&s);
    let mut work = Work::new();
    let mut wlan = work.controller(&config());
    let plan = qca::Plan {
        present: qca::Supply::CORE,
        retention: qca::Supply::CORE,
        enable: None,
        status: None,
    };
    let mut bt = qca::Power::new(plan, qca::PowerTiming::LINUX).unwrap();
    let mut u = Serial::new(ModelConfig::new(Profile::Qualcomm));
    let mut pins = Pins::default();
    s.run(bt.start(&mut u, &s, &mut pins, &mut async |r, l| {
        shared.bt(&s, r, l).await
    }))
    .unwrap();
    shared.check(720_000, 4);
    s.run(wlan.start(&mut m, &s, WLAN, &mut async |r, on| {
        shared.wifi(&s, &mut p, r, on).await
    }))
    .unwrap();
    shared.check(720_000, 7);
    s.run(bt.retention(&s, true, &mut async |r, l| shared.bt(&s, r, l).await))
        .unwrap();
    shared.check(700_000, 4);
    assert_eq!(
        s.run(wlan.wait_ready(&mut m, &s, &mut async |r, on| {
            shared.wifi(&s, &mut p, r, on).await
        }))
        .unwrap(),
        Boot::Ready
    );
    shared.check(500_000, 4);
    s.run(wlan.enable(
        &mut m,
        &s,
        &mut async |r, on| shared.wifi(&s, &mut p, r, on).await,
        &CONFIG,
        Mode::Mission,
    ))
    .unwrap();
    shared.check(500_000, 4);
    assert_eq!(
        shared.wlan.demand(),
        Demand {
            enabled: true,
            voltage: Some((0, 820_000)),
            load_ua: Some(0)
        }
    );
    s.run(bt.retention(&s, false, &mut async |r, l| shared.bt(&s, r, l).await))
        .unwrap();
    shared.check(720_000, 4);
    s.run(bt.stop(&mut u, &s, &mut pins, &mut async |r, l| {
        shared.bt(&s, r, l).await
    }))
    .unwrap();
    shared.check(500_000, 4);
    s.run(wlan.stop(&mut m, &s, &mut async |r, on| {
        shared.wifi(&s, &mut p, r, on).await
    }))
    .unwrap();
    assert_eq!(shared.wlan.demand(), Demand::OFF);
    assert_eq!(shared.fw.value(Active, Key::Enable), None);
    s.run(wlan.after_reset(&s, &mut async |r, on| shared.wifi(&s, &mut p, r, on).await))
        .unwrap();
    assert_eq!(p.held, []);
}

#[test]
fn interrupted_voltage_change_reverts_before_retry() {
    let (s, _, _) = world();
    let mut shared = Shared::new(&s);
    s.run(shared.change(&s, V, true)).unwrap();
    let on = Resource::Supply(Rail::CxMx);
    s.run(shared.change(&s, on, true)).unwrap();
    let active = shared.wlan.demand();
    assert!(s.run_within(us(1), shared.change(&s, V, false)).is_none());
    assert_eq!(shared.wlan.demand(), active);
    assert_eq!(shared.rail.state(), State::Changing);
    assert_eq!(shared.fw.value(Active, Key::Voltage), Some(500_000));
    s.run(shared.rail.restore(&mut shared.fw, &s)).unwrap();
    assert_eq!(shared.fw.value(Active, Key::Voltage), Some(700_000));
    s.run(shared.change(&s, V, false)).unwrap();
    assert_eq!(shared.wlan.demand(), active.relaxed());
    s.run(shared.change(&s, on, false)).unwrap();
    assert_eq!(shared.wlan.demand(), Demand::OFF);
}

#[test]
fn routing_and_rpc_failures_preserve_commitment() {
    let (s, _, _) = world();
    let mut shared = Shared::new(&s);
    for invalid in [
        Resource::Sequencer,
        Resource::Supply(Rail::Chain1),
        Resource::Load(Rail::CxMx, 0),
        Resource::Voltage(Rail::CxMx, 5, 4),
    ] {
        assert_eq!(
            s.run(shared.change(&s, invalid, true)),
            Err(Error::Invalid(Invalid::Plan))
        );
    }
    assert_eq!(shared.fw.backend.sent.len(), 0);
    shared.fw.backend.fail = Some((0, hw::Kind::Gone));
    assert_eq!(s.run(shared.change(&s, V, true)), Err(Error::Gone));
    assert_eq!(shared.wlan.demand(), Demand::OFF);
    s.run(shared.rail.restore(&mut shared.fw, &s)).unwrap();
    s.run(shared.change(&s, V, true)).unwrap();
    assert_eq!(shared.wlan.demand().voltage, Some((700_000, 820_000)));
}
