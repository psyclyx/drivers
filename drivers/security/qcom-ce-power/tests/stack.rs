//! Shared secure and host clock with a live interconnect path.
use hw::{Kind, time::ms};
use qcom_ce_power::{
    Client, Clock, Clocks, Config, Controller, Order, Recovery, State, Vote, plan::HOST,
};
use qcom_icc::{
    Config as FabricConfig, Controller as Icc, Path, State as FabricState,
    holi::{MASTER_CRYPTO_CORE0, SLAVE_EBI},
};
use qcom_icc_model::Model;
use qcom_rpmcc::{Clock as Output, Config as Policy, Controller as Rpmcc, State as ClockState};
use rpm::{Set, Value};
use sim::{DMA_BASE, Sim};

fn exercise(early: bool, fail: Option<usize>) -> usize {
    let h = Sim::new(Model::default(), DMA_BASE);
    let memory = Sim::new(Model::default(), DMA_BASE);
    let mut bus = rpm_model::Model::default();
    let mut cc = Rpmcc::new(Policy::LINUX);
    let mut fabric = Icc::<_, _, 1>::new(memory.mmio(), h.mmio(), FabricConfig::HOLI).unwrap();
    let mut share = clock::Manager::<u16, 24>::new();
    let route = Path::new(MASTER_CRYPTO_CORE0, SLAVE_EBI).unwrap();
    let id = Output::Ce1.id();
    let mut cfg = Config::host(Clocks::branches(Clock::gate(id), id, id));
    cfg.clocks.source = Some(Clock::rate(id, 120_000_000));
    if early {
        cfg.order = Order::BusFirst;
    }
    let mut host = Controller::new(cfg).unwrap();
    let mut secure = Controller::new(Config::secure(Clocks::branches(
        Clock::rate(id, 160_000_000),
        id,
        id,
    )))
    .unwrap();
    let user = Client::new(0).unwrap();
    h.run_within(ms(1000), async {
        cc.start(&mut bus, &h).await.unwrap();
        fabric
            .start(&mut bus, &mut share.port(&mut cc, 0), &h)
            .await
            .unwrap();
        fabric
            .sync(&mut bus, &mut share.port(&mut cc, 0), &h)
            .await
            .unwrap();
        cc.sync(&mut bus, &h).await.unwrap();
        let initial = bus.sent.len();
        bus.fail = fail.map(|n| (initial + n, Kind::Device));
        let mut errors = 0;
        for (which, on, khz, path) in [
            (1, true, 120_000, true),
            (2, true, 160_000, true),
            (1, false, 160_000, false),
            (1, true, 160_000, true),
            (2, false, 120_000, true),
            (1, false, 0, false),
        ] {
            let c = if which == 1 { &mut host } else { &mut secure };
            if on {
                c.acquire(&h, user).unwrap();
            } else {
                c.release(&h, user).unwrap();
            }
            while let Some(v) = c.pending() {
                let issued = match v {
                    Vote::Clock(_) => c.clock(&mut bus, &mut share.port(&mut cc, which), &h).await,
                    Vote::Path(_) => {
                        let mut clocks = share.port(&mut cc, 0);
                        let mut port = fabric.port(&mut clocks, 0, route, true).unwrap();
                        c.path(&mut bus, &mut port, &h).await
                    }
                };
                if issued.is_err() {
                    errors += 1;
                    assert_eq!(errors, 1);
                    assert_eq!(c.state(), State::Failed);
                    assert_eq!(c.held(user), !on);
                    if cc.state() == ClockState::Failed {
                        cc.restore(&mut bus, &h).await.unwrap();
                    }
                    share.recover(&mut cc, &mut bus, &h).await.unwrap();
                    if fabric.state() == FabricState::Failed {
                        fabric
                            .restore(&mut bus, &mut share.port(&mut cc, 0), &h)
                            .await
                            .unwrap();
                    }
                    c.recover(&h, Recovery::Apply).unwrap();
                    assert_eq!(c.pending(), Some(v));
                }
            }
            assert_eq!(c.ready(user), on);
            let ce = Output::Ce1;
            for set in [Set::Active, Set::Sleep] {
                assert_eq!(
                    bus.get(set, ce.resource(), ce.key()),
                    Some(Value::Word(khz))
                );
            }
            assert_eq!(
                fabric.clients()[0].map(|r| r.bandwidth),
                path.then_some(HOST)
            );
        }
        let count = bus.sent.len() - initial;
        assert_eq!(errors, usize::from(fail.is_some()));
        fabric
            .stop(&mut bus, &mut share.port(&mut cc, 0), &h)
            .await
            .unwrap();
        cc.stop(&mut bus, &h).await.unwrap();
        count
    })
    .expect("clock and fabric recovery timed out")
}
#[test]
fn shared_ce_clock_and_memory_path() {
    for early in [false, true] {
        let count = exercise(early, None);
        println!("RPM votes {count}");
        assert!(count > 8);
        for n in 0..count {
            exercise(early, Some(n));
        }
    }
}
