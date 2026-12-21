//! Read a firmware table, request an OPP and release the fast vote.
use gs_dvfs::{Controller, Map};
use gs_dvfs::{
    cpu::{Change, Cluster, Config, Services},
    opp::{Limits, Table},
};
use gs_dvfs_model::{Plugin, VOLTAGES};
use hw::{NopHal, hal::block_on};
fn main() {
    let domain = Map::new(&VOLTAGES, 2).unwrap().domain(0).unwrap();
    let mut driver = Controller::new(domain, true);
    let mut plugin = Plugin::default();
    block_on(driver.start(&mut plugin, &NopHal), || panic!()).unwrap();
    let point = domain.select(1_100_000, 1_600_000).unwrap();
    driver.request(&mut plugin, point.khz).unwrap();
    assert_eq!(driver.rates(&plugin).unwrap().running, point.khz);
    println!("DVFS {} kHz, {} µV", point.khz, point.uv);
    driver.release(&mut plugin).unwrap();
    driver.stop(&NopHal).unwrap();
    let mut cluster = Cluster::new(
        Table::new(domain, Limits::OPEN).unwrap(),
        Config {
            cpus: 1,
            need_awake: false,
            require_tmu: true,
            resume: None,
        },
    )
    .unwrap();
    let mut services = Services {
        bus: &mut plugin,
        idle: &mut (),
        monitored: 1,
    };
    block_on(
        async {
            cluster.start(&mut services, &NopHal).await.unwrap();
            cluster
                .apply(&mut services, &NopHal, Change::Target(2))
                .await
                .unwrap();
            let capped = cluster
                .apply(&mut services, &NopHal, Change::Junction(Some(1)))
                .await
                .unwrap();
            assert_eq!(capped.rate, 1_000_000);
            println!("ACME {} kHz under thermal cap", capped.rate);
        },
        || panic!(),
    );
    cluster.stop(&NopHal).unwrap();
}
