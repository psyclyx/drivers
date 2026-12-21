//! Version discovery, remote latency request and ADSP wake vote.
use qcom_dsprm::{
    Change, Config, Controller, Event, Profile, Qos, Timeouts, Votes,
    wire::{Latency, Message},
};
use qcom_dsprm_model::{Host, Model};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut remote = Model::default();
    let mut host = Host::default();
    let mut c = Controller::new(
        Config {
            qos: Some(Qos {
                latency_us: 55,
                max_hold_ms: 30,
                ticks_per_ms: Qos::TICKS_PER_MS,
            }),
            ..Config::LINUX
        },
        Profile::EMPTY,
    )
    .unwrap();
    s.run(c.start(&mut remote, &s, &mut host)).unwrap();
    remote.post(Message::Latency(Latency::Enable(1000)));
    assert_eq!(
        c.step(&mut remote, &s, &mut host),
        Ok(Event::Latency(Some(1000)))
    );
    host.tick = 1000;
    assert_eq!(c.step(&mut remote, &s, &mut host), Ok(Event::Latency(None)));
    println!("CDSP version {} latency {:?}", c.version(), host.latency);
    c.stop(&s, &mut host).unwrap();
    let mut power = Model::power();
    let mut votes = Votes::new(Timeouts::LINUX.vote).unwrap();
    for change in [
        Change::Acquire,
        Change::Acquire,
        Change::Release,
        Change::Release,
    ] {
        let n = s.run(votes.adjust(&mut power, &s, change)).unwrap();
        println!("ADSP holds {n}, vote {}", power.voted);
    }
    assert_eq!(power.received.len(), 2);
}
