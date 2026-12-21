//! Register ordering and surprise removal on every access boundary.
use adapter::regs::HSI2C;
use exynos_usi as adapter;
use exynos_usi_model::{ModelConfig, UsiModel};
use max77759::{Alarm, Controller, DataPath, Error, Mode, Tx};
use max77759_model::{CONFIG, Port, ROLES, packet};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config = exynos_usi_model::I2C_CONFIG;
const PMIC: i2c::Addr = i2c::Addr::new(0x66);
fn model(op: u8) -> UsiModel {
    let mut dev = UsiModel::new(ModelConfig {
        protocol: CFG.protocol,
    });
    let mut port = Port::default();
    if op == 2 {
        port.regs[max77759::regs::CC_STATUS as usize] = 0x13;
        port.vbus(5000);
        let mut peer = charger_model::Partner::default();
        peer.advertise();
        port.partner = Some(peer);
    }
    let maxq = max77759_model::Maxq {
        response: [0x85, 0x30, 0, 7, 9],
        ..max77759_model::Maxq::default()
    };
    dev.i2c = port.bus().with(PMIC, i2c_model::Indexed::new(maxq));
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn protocol(e: charger::Error) -> Error {
    assert_eq!(e, charger::Error::Gone);
    Error::Gone
}
fn run(plan: &Removal, op: u8) -> (Sim<UsiModel>, Result<(), Error>) {
    let s = Sim::new(model(op), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            match op {
                0 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.configure(&mut b, &s, ROLES, 0x21).await?;
                    c.send(&mut b, &s, Tx::Message(packet())).await?;
                }
                1 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.role(&mut b, &s, Mode::Sink).await?;
                    c.alarm(&mut b, &s, Some(Alarm::High(5000))).await?;
                    c.data_path(&mut b, &s, DataPath::Detect).await?;
                    c.status(&mut b, &s).await?;
                }
                2 => {
                    let mut ctrl = Controller::new(CONFIG);
                    ctrl.start(&mut b, &s).await?;
                    ctrl.role(&mut b, &s, Mode::Sink).await?;
                    ctrl.orient(&mut b, &s, max77759::Orientation::Cc1).await?;
                    let mut link = max77759::policy::Link {
                        controller: &mut ctrl,
                        line: max77759::Orientation::Cc1,
                        cable: false,
                        notify: |_| {},
                    };
                    let mut port = charger::pd::Port::new(charger_model::config()).unwrap();
                    let mut w = port.worker(&mut link, &mut b, &s);
                    w.attach(false, false, false).await.map_err(protocol)?;
                    w.discover(false).await.map_err(protocol)?;
                    let req = w.port().best_fixed(0).unwrap();
                    w.request(req).await.map_err(protocol)?;
                }
                3 => {
                    let mut ctrl = Controller::new(CONFIG);
                    ctrl.start(&mut b, &s).await?;
                    let raw = ctrl
                        .raw(&mut b, &s, max77759::connector::Channels::SbuOnly)
                        .await?;
                    let mut mailbox =
                        max77759::maxq::Mailbox::new(PMIC, max77759::maxq::Timeouts::LINUX);
                    mailbox.begin(&mut b, &s, raw).await?;
                    mailbox.finish(&mut b, &s, || true).await?;
                }
                4 => {
                    let mut c = Controller::with_boost_protection(
                        CONFIG,
                        max77759::boost::Config::linux(8250),
                    )?;
                    c.start(&mut b, &s).await?;
                    c.boost(&mut b, &s, true).await?;
                    s.with_device(|dev, _| {
                        let port = &mut dev
                            .i2c
                            .target_mut::<max77759_model::Target>(max77759_model::ADDRESS)
                            .unwrap()
                            .device;
                        port.vbus(9500);
                        port.source_high(true);
                    });
                    c.take_irq(&mut b, &s).await?;
                    assert_eq!(c.boost_state(), Some(max77759::boost::State::Tripped(9500)));
                    s.with_device(|dev, _| {
                        let port = &mut dev
                            .i2c
                            .target_mut::<max77759_model::Target>(max77759_model::ADDRESS)
                            .unwrap()
                            .device;
                        port.source_high(false);
                        port.vbus(0);
                    });
                    c.rearm_boost(&mut b, &s).await?;
                }
                _ => unreachable!(),
            }
            b.stop(&s);
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn audit_and_removal(op: u8) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, op);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, op).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn packet_transfer() {
    audit_and_removal(0);
}
#[test]
fn monitor() {
    audit_and_removal(1);
}
#[test]
fn policy_handshake() {
    audit_and_removal(2);
}
#[test]
fn connector_and_companion() {
    audit_and_removal(3);
}
#[test]
fn external_boost() {
    audit_and_removal(4);
}
