//! Fill the budget until one has to give way.
use qcom_mmrm::{CANOE, Domain, Ledger, Priority, Request};
fn main() {
    // The rates and corners a clock controller would report.
    let rates = [
        (480_000_000, 64),
        (630_000_000, 128),
        (716_000_000, 192),
        (841_000_000, 256),
    ];
    let mut ledger = Ledger::new(&CANOE);
    for (domain, id, blocks) in [
        (Domain::Camera, 73, 1),
        (Domain::Camera, 64, 1),
        (Domain::Camera, 103, 3),
        (Domain::Camera, 108, 3),
        (Domain::Camera, 113, 3),
        (Domain::Vision, 3, 1),
        (Domain::Display, 68, 1),
    ] {
        let clock = ledger
            .register(domain, id, Priority::High, &rates, None)
            .unwrap();
        let request = Request {
            blocks,
            ..Request::rate(841_000_000)
        };
        let answer = ledger.propose(clock, request).unwrap();
        if let Some(change) = answer.throttle {
            println!(
                "slow {:?} from {} to {} Hz",
                change.client, change.from, change.to
            );
        }
        println!(
            "{domain:?} clock {id}: {} mA of {}",
            answer.current, CANOE.limit
        );
        ledger.commit(answer).unwrap();
    }
    println!("rail corner {}", ledger.corner());
}
