//! Register ordering and surprise removal on every access boundary.
use adapter::regs::GENI;
use charger::{
    Load, Point,
    secondary::{Bus, Device, Feed, Grant, Role, Supply},
};
use core::cell::Cell;
use hw::{
    Bound,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use qcom_geni as adapter;
use qcom_geni_model::{GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use smb1396::secondary::{Converter, Topology};
use smb1396::{Controller, Error, Path, Pump, Request};
use smb1396_model::{CONFIG, ROUTING, bus};
use std::rc::Rc;
const CFG: adapter::Config =
    adapter::Config::holi(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);
fn model(line: Rc<Cell<bool>>) -> GeniModel {
    let mut dev = GeniModel::new(ModelConfig::new(3));
    let (targets, probe) = bus(smb1396_model::ModelConfig::default());
    probe.connect(move || line.get());
    dev.i2c = targets;
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal, lease: bool) -> (Sim<GeniModel>, Result<(), Error>) {
    let line = Rc::new(Cell::new(!lease));
    let s = Sim::new(model(line.clone()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            {
                let mut bridge = qcom_i2c_pmic::Controller::new(&mut b, ROUTING).unwrap();
                let mut pumps = Controller::new(CONFIG)?;
                if lease {
                    let auth = Grant::split(
                        Role::Battery,
                        Feed {
                            supply: Supply::Pps,
                            point: Point {
                                uv: 8_500_000,
                                ua: 3_000_000,
                            },
                        },
                        Load {
                            float_uv: 4_300_000,
                            input_ua: 3_000_000,
                            charge_ua: 5_000_000,
                        },
                        Load {
                            float_uv: 4_200_000,
                            input_ua: 300_000,
                            charge_ua: 500_000,
                        },
                    )
                    .unwrap();
                    let mut pair = Converter {
                        controller: &mut pumps,
                        topology: Topology::Battery,
                        paired: true,
                        bound: Bound::new(ms(2), us(100)),
                    };
                    let mut io = Bus {
                        control: &mut (),
                        device: &mut bridge,
                    };
                    pair.prepare(&mut io, &s, auth).await?;
                    line.set(true);
                    pair.enable(&mut io, &s, auth).await?;
                    pair.check(&mut io, &s, auth).await?;
                    line.set(false);
                    pair.stop(&mut io, &s).await?;
                } else {
                    pumps.start(&mut bridge, &s).await?;
                    pumps
                        .apply(
                            &mut bridge,
                            &s,
                            Request::for_path(Path::Direct(3_000_000), 3_000_000),
                        )
                        .await?;
                    pumps.status(&mut bridge, &s, Pump::Primary).await?;
                    pumps.stop(&mut bridge, &s).await?;
                }
            }
            b.stop(&s).await.map_err(transport)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    sweep(false);
}
#[test]
fn handoff_and_removal() {
    sweep(true);
}
fn sweep(lease: bool) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, lease);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GENI).count(), 0);
    assert_eq!(audit::sync(&trace, GENI).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, lease).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
