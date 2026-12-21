//! Register ordering and surprise removal on every access boundary.
use gs_acpm::{Kind, regs::MBOX};
use gs_acpm_model::{CONFIG, Firmware, bind};
use gs_cooling::{
    Config, Controller, Error, Levels,
    power::{Dynamic, Power, Sample},
};
use gs_dvfs::{
    cpu::{Change, Cluster, Clusters, Config as Cpu, Services},
    opp::{Limits, Table},
};
use gs_dvfs_model::{Plugin, domain};
use gs_tmu::pi::{Gains, Pi};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use thermal::{Connection, Cooling};
fn transport(e: gs_acpm::Error) -> Error {
    assert_eq!(e, gs_acpm::Error::Gone);
    Error::Gone
}
fn frequency(e: gs_dvfs::Error) -> Error {
    assert_eq!(e, gs_dvfs::Error::Gone);
    Error::Gone
}
fn setup() -> Firmware<Plugin> {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(1, Kind::Queue, 8, 4, true);

    fw
}

fn run(plan: &Removal) -> (Sim<Firmware<Plugin>>, Result<(), Error>) {
    let s = Sim::new(setup(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut ipc = bind(&m, CONFIG).map_err(transport)?;
            ipc.start(&s).map_err(transport)?;
            let mut queue = ipc.channel::<4, _>(1, &s).map_err(transport)?;
            let mut service = Services {
                bus: &mut queue,
                idle: &mut (),
                monitored: 3,
            };
            let table = Table::new(domain(0), Limits::OPEN).unwrap();
            let mut cpu = Cluster::new(
                table,
                Cpu {
                    cpus: 3,
                    need_awake: false,
                    require_tmu: true,
                    resume: None,
                },
            )
            .unwrap();
            cpu.start(&mut service, &s).await.map_err(frequency)?;
            cpu.apply(&mut service, &s, Change::Target(2))
                .await
                .map_err(frequency)?;
            let points: Vec<_> = table.points().collect();
            let levels = Levels::new(&points)?;
            let mut ctrl = Controller::new(Config {
                cpu: cpu.id(),
                levels,
                link: None,
            });
            ctrl.start(&s)?;
            let power = Power::new(levels, 2, Dynamic::Coefficient(200), None)?;
            let sample = Sample {
                current_khz: table.highest().khz,
                temperature_mc: 97_000,
                online: 2,
            };
            let mut pi = Pi::new(Gains {
                over: 10,
                under: 10,
                integral: 1,
                max_q10: 0,
                cutoff: 0,
                sustainable: 220,
            })
            .unwrap();
            let budget = pi.update(
                true,
                sample.temperature_mc,
                None,
                85_000,
                power.state_power(0, sample)?,
            );
            assert_eq!(budget.mw, 88);
            let state = power.power_state(budget.mw, sample)?;
            assert_eq!(state, 2);
            let mut cpus = [cpu];
            ctrl.cool(
                &mut Connection {
                    provider: &mut Clusters::new(&mut cpus).unwrap(),
                    bus: &mut service,
                },
                &s,
                state,
            )
            .await?;
            assert_eq!(cpus[0].status().unwrap().rate, table.lowest().khz);
            ctrl.stop(
                &mut Connection {
                    provider: &mut Clusters::new(&mut cpus).unwrap(),
                    bus: &mut service,
                },
                &s,
            )
            .await?;
            assert_eq!(cpus[0].status().unwrap().rate, table.highest().khz);
            cpus[0].stop(&s).map_err(frequency)?;
            ipc.stop(&s).map_err(transport)?;

            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MBOX).count(), 0);
    assert_eq!(audit::sync(&trace, MBOX).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
