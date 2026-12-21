//! Register ordering and surprise removal on every access boundary.
use gs_acpm::{Kind, regs::MBOX};
use gs_acpm_model::{CONFIG, Firmware, bind};
use gs_dvfs::{Controller, Error};
use gs_dvfs_model::{Plugin, domain};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn transport(e: gs_acpm::Error) -> Error {
    assert_eq!(e, gs_acpm::Error::Gone);
    Error::Gone
}
fn setup() -> Firmware<Plugin> {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(1, Kind::Queue, 8, 4, true);
    fw.add(2, Kind::Buffer, 2, 1, true);
    fw
}

fn run(plan: &Removal) -> (Sim<Firmware<Plugin>>, Result<(), Error>) {
    let s = Sim::new(setup(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut ipc = bind(&m, CONFIG).map_err(transport)?;
            ipc.start(&s).map_err(transport)?;
            let mut c = Controller::new(domain(1), true);
            let mut queue = ipc.channel::<4, _>(1, &s).map_err(transport)?;
            c.start(&mut queue, &s).await?;
            c.set_rate(&mut queue, &s, 375_000).await?;
            let mut table = ipc.table(2, &s).map_err(transport)?;
            c.request(&mut table, 750_000)?;
            assert_eq!(c.rates(&table)?.running, 750_000);
            c.release(&mut table)?;
            c.stop(&s)?;
            exercise(&mut ipc.channel::<4, _>(1, &s).map_err(transport)?, &s).await?;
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

async fn exercise(b: &mut impl ipc::Rpc<4>, h: &(impl hw::Sleep + hw::Diag)) -> Result<(), Error> {
    use clock::{Demand, Provider};
    use gs_dvfs::{
        cpu::{Change, Cluster, Config as Cpu, Services},
        devfreq::{Config, Manager},
        opp::{Limits, Table},
    };
    let t = Table::new(domain(0), Limits::OPEN)?;
    let mut cluster = Cluster::new(
        t,
        Cpu {
            cpus: 2,
            need_awake: true,
            require_tmu: true,
            resume: None,
        },
    )?;
    let mut pinned = cpuidle::exynos::Pinned(2);
    let mut services = Services {
        bus: b,
        idle: &mut pinned,
        monitored: 2,
    };
    cluster.start(&mut services, h).await?;
    cluster.apply(&mut services, h, Change::Target(2)).await?;
    cluster.stop(h)?;
    let mut d = Manager::new(
        [t],
        [Config {
            fvp: Some(7),
            publish_max: true,
            ..Config::OPEN
        }],
        &[],
    )?;
    d.start(b, h).await?;
    d.request(b, h, 0, Demand::from_khz(1_300_000)).await?;
    d.suspend(b, h).await?;
    d.resume(b, h).await?;
    d.request(b, h, 0, Demand::Off).await?;
    d.stop(h)
}
