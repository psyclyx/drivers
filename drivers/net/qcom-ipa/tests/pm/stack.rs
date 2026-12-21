//! Production IPA power manager with Qualcomm ICC and RPM clock owners.
use super::{Level, Power, TABLE, Vote, loaded};
use hw::{Kind, time::ms};
use qcom_icc::{
    Config, Controller, Path, State,
    holi::{MASTER_IPA, SLAVE_EBI, SLAVE_OCIMEM},
};
use qcom_icc_model::Model;
use qcom_rpmcc::{Clock, Config as Policy, Controller as Clocks, State as ClockState};
use rpm::{Set, Value};
use sim::{DMA_BASE, Sim};
fn exercise(mut manager: Power, failure: Option<usize>) -> usize {
    let h = Sim::new(Model::default(), DMA_BASE);
    let memory = Sim::new(Model::default(), DMA_BASE);
    let mut bus = rpm_model::Model::default();
    let mut clocks = Clocks::new(Policy::LINUX);
    let mut fabric = Controller::<_, _, 2>::new(memory.mmio(), h.mmio(), Config::HOLI).unwrap();
    let routes = [
        Path::new(MASTER_IPA, SLAVE_EBI).unwrap(),
        Path::new(MASTER_IPA, SLAVE_OCIMEM).unwrap(),
    ];
    h.run_within(ms(1000), async {
        clocks.start(&mut bus, &h).await.unwrap();
        fabric.start(&mut bus, &mut clocks, &h).await.unwrap();
        fabric.sync(&mut bus, &mut clocks, &h).await.unwrap();
        clocks.sync(&mut bus, &h).await.unwrap();
        let begin = bus.sent.len();
        bus.fail = failure.map(|n| (begin + n, Kind::Device));
        let mut retries = 0;
        for (goal, throughput) in [
            (Level::Svs, 60),
            (Level::Turbo, 400),
            (Level::Svs2, 20),
            (Level::Off, 0),
        ] {
            if goal == Level::Off {
                manager.deactivate(0).unwrap();
            }
            manager.throughput(2, throughput).unwrap();
            assert_eq!(manager.begin().unwrap().level, goal);
            while let Some(v) = manager.pending() {
                let r = match v {
                    Vote::Clock(_) => {
                        manager
                            .clock(&mut bus, &mut clocks, &h, Clock::Ipa.id())
                            .await
                    }
                    Vote::Path { index, .. } => {
                        let mut port = fabric
                            .port(&mut clocks, index, routes[index], true)
                            .unwrap();
                        manager.path(&mut bus, &mut port, &h, index).await
                    }
                };
                if r.is_err() {
                    retries += 1;
                    assert_eq!(manager.pending(), Some(v));
                    assert_eq!(retries, 1);
                    if clocks.state() == ClockState::Failed {
                        clocks.restore(&mut bus, &h).await.unwrap();
                    }
                    if fabric.state() == State::Failed {
                        fabric.restore(&mut bus, &mut clocks, &h).await.unwrap();
                    }
                }
            }
            assert!(manager.settled());
            let point = TABLE.point(goal);
            let value = Value::Word((point.hz / 1000) as u32);
            for set in [Set::Active, Set::Sleep] {
                assert_eq!(
                    bus.get(set, Clock::Ipa.resource(), Clock::Ipa.key()),
                    Some(value)
                );
            }
            for (index, request) in fabric.clients().iter().enumerate() {
                if goal == Level::Off {
                    assert_eq!(*request, None);
                } else {
                    let route = request.unwrap();
                    assert_eq!(route.path, routes[index]);
                    assert_eq!(route.bandwidth, point.paths[index]);
                }
            }
        }
        assert_eq!(retries, usize::from(failure.is_some()));
        let total = bus.sent.len() - begin;
        fabric.stop(&mut bus, &mut clocks, &h).await.unwrap();
        clocks.stop(&mut bus, &h).await.unwrap();
        total
    })
    .expect("provider recovery hung")
}
#[test]
fn recover_each_clock_or_fabric_vote_without_committing_early() {
    let count = exercise(loaded(), None);
    println!("IPA ICC + RPMCC {count} votes");
    assert!(count > 8);
    for n in 0..count {
        exercise(loaded(), Some(n));
    }
}
