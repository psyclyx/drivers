//! Provider removal and real GLINK message RAM ordering.
use hw::time::ms;
use qcom_ce_power::{Client, Clock, Clocks, Config, Controller, Error, State};
use qcom_ce_power_model::{Model, ModelConfig};
use qcom_rpm::Controller as Rpm;
use qcom_rpm_model::{CONFIG, link};
use qcom_rpmcc::{Clock as Output, Config as Policy, Controller as Rpmcc};
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn provider_removal() {
    for remove in 0..=10 {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut m = Model::new(ModelConfig {
            remove: Some(remove),
            ack: ms(1),
        });
        let mut gates = Clocks::branches(Clock::gate(4u16), 5, 6);
        gates.source = Some(Clock::rate(9, 180_000_000));
        let mut c = Controller::new(Config::host(gates)).unwrap();
        let user = Client::new(0).unwrap();
        let result = h
            .run_within(ms(20), async {
                c.acquire(&h, user)?;
                m.apply(&h, &mut c).await?;
                c.release(&h, user)?;
                m.apply(&h, &mut c).await
            })
            .expect("vote timeout");
        if remove < 10 {
            assert_eq!(result, Err(Error::Gone));
            assert_eq!(c.state(), State::Failed);
            assert_eq!(m.trace.len(), remove + 1);
        } else {
            result.unwrap();
            assert!(m.idle());
        }
    }
}
#[test]
fn secure_clock_over_rpm_glink_ipcc() {
    // The fixture audits sync and fences, then removes the controller
    // at each shared RAM or IPCC access under a virtual deadline.
    link::sweep(&async |port, h| {
        let mut bytes = [0; 320];
        let mut endpoint = Rpm::<1>::new(CONFIG, &mut bytes, &mut []).map_err(|e| e.kind())?;
        endpoint.start(h).map_err(|e| e.kind())?;
        let mut bus = endpoint.bus(port);
        let mut cc = Rpmcc::new(Policy {
            bootstrap_memory: false,
            handoff: false,
            keep_alive: false,
        });
        cc.start(&mut bus, h).await.map_err(|e| e.kind())?;
        cc.sync(&mut bus, h).await.map_err(|e| e.kind())?;
        let id = Output::Ce1.id();
        let mut c = Controller::new(Config::secure(Clocks::branches(
            Clock::rate(id, 100_000_000),
            id,
            id,
        )))
        .unwrap();
        let user = Client::new(2).unwrap();
        c.acquire(h, user).unwrap();
        c.clock(&mut bus, &mut cc, h).await.map_err(|e| e.kind())?;
        assert!(c.ready(user));
        assert_eq!(cc.votes(Output::Ce1).active, 100_000);
        c.release(h, user).unwrap();
        c.clock(&mut bus, &mut cc, h).await.map_err(|e| e.kind())?;
        assert_eq!(c.state(), State::Stopped);
        cc.stop(&mut bus, h).await.map_err(|e| e.kind())?;
        endpoint.stop(h).map_err(|e| e.kind())
    });
}
