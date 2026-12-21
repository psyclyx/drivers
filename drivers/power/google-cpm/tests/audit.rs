//! Complete PPS handoff over a shared USI controller.
use charger::{
    Input,
    pd::{Port, Pps},
};
use exynos_usi::regs::HSI2C;
use exynos_usi_model::{I2C_CONFIG, ModelConfig, UsiModel};
use google_cpm::{Controller, Hardware, State};
use google_cpm_model::{TEST, request};
use hw::{Kind, error::BusError, time::s};
use i2c_model::Indexed;
use ln8411::adapter::Converter;
use ln8411_model::{CONFIG as LN, Pump};
use max77759::{Mode, Orientation, policy::Link};
use max77759_model::{ADDRESS, CONFIG as TCPC, Port as Device, Target};
use max77779::{
    Charger,
    adapter::{Bypass, Primary},
    paths::{Config, Router, Timeouts},
};
use max77779_model::CHG;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn world() -> UsiModel {
    let mut model = UsiModel::new(ModelConfig {
        protocol: I2C_CONFIG.protocol,
    });
    let mut tc = Device::default();
    tc.regs[max77759::regs::CC_STATUS as usize] = 0x13;
    tc.vbus(5000);
    let mut partner = charger_model::Partner::default();
    partner.advertise();
    tc.partner = Some(partner);
    model.i2c = max77779_model::ModelConfig::default()
        .bus()
        .with(
            LN.addr,
            Indexed::new(Pump::new(ln8411_model::ModelConfig::default())),
        )
        .with(ADDRESS, Target::new(tc));
    model
}
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn run(removal: &Removal) -> (Sim<UsiModel>, Result<(), Kind>) {
    let h = Sim::new(world(), DMA_BASE);
    let regs = Faulty::new(h.mmio(), removal);
    let result = h
        .run_within(s(2), async {
            let mut bus = exynos_usi::Controller::new(regs, I2C_CONFIG).map_err(kind)?;
            bus.start(&h).await.map_err(kind)?;
            let mut tc = max77759::Controller::new(TCPC);
            tc.start(&mut bus, &h).await.map_err(kind)?;
            tc.role(&mut bus, &h, Mode::Sink).await.map_err(kind)?;
            tc.orient(&mut bus, &h, Orientation::Cc1)
                .await
                .map_err(kind)?;
            let mut link = Link {
                controller: &mut tc,
                line: Orientation::Cc1,
                cable: false,
                notify: |_| {},
            };
            let mut port = Port::new(charger_model::config()).unwrap();
            let mut worker = port.worker(&mut link, &mut bus, &h);
            worker.attach(false, false, false).await.map_err(kind)?;
            worker.discover(false).await.map_err(kind)?;
            let fixed = worker.port().best_fixed(0).unwrap();
            let contract = worker.request(fixed).await.map_err(kind)?;
            let mut pps = Pps::new(&mut port, &mut link, 3, fixed).unwrap();
            let mut router = Router::new(Charger::new(CHG), Config::new(Timeouts::LINUX));
            let mut buck = Primary {
                router: &mut router,
                outputs: &mut (),
                bypass: Bypass::Internal,
                protection: None,
            };
            let mut converter = ln8411::Controller::new(LN).unwrap();
            let mut pump = Converter {
                controller: &mut converter,
                ramp: None,
            };
            let mut c = Controller::new(TEST).unwrap();
            let mut hw =
                Hardware::single(&mut bus, &mut buck, &mut pump, Input::Usb, Some(&mut pps));
            hw.start(&mut c, &h, None).await.map_err(kind)?;
            let mut req = request(h.now(), Input::Usb);
            req.usb.as_mut().unwrap().fixed = contract.point().unwrap();
            let active = hw.service(&mut c, &h, req).await.map_err(kind)?;
            assert_eq!(active.state, State::Direct);
            h.advance(active.next.unwrap().since(h.now()));
            let update = hw.service(&mut c, &h, req).await.map_err(kind)?;
            assert_eq!(update.state, State::Direct);
            hw.stop(&mut c, &h).await.map_err(kind)?;
            bus.stop(&h);
            Ok(())
        })
        .expect("hung");
    (h, result)
}
fn audit_run() -> u64 {
    let plan = Removal::after(u64::MAX);
    let (h, result) = run(&plan);
    result.unwrap();
    let records = h.records();
    assert_eq!(audit::fences(&records, HSI2C).count(), 0);
    assert_eq!(audit::sync(&records, HSI2C).count(), 0);
    assert!(plan.accesses() > 2);
    println!("PPS path {} accesses", plan.accesses());
    plan.accesses()
}
#[test]
fn shared_adapter() {
    assert!(audit_run() > 2);
}
#[test]
fn surprise_removal() {
    for k in 0..=audit_run() {
        let cut = Removal::after(k);
        match run(&cut).1 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
