//! Program an initiator and feed a transaction through its read path.
use exynos_bts::{Config, Controller, Latency};
use exynos_bts_model::{Model, PROFILE, Pressure, Transfer};
fn main() {
    let s = sim::Sim::new(Model::default(), sim::DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::Ip(&[Some(PROFILE)]));
    c.select(
        &s,
        0,
        Latency {
            bus1_mhz: 400,
            ns: 800,
        },
    )
    .unwrap();
    c.start(&s).unwrap();
    let request = Transfer {
        write: false,
        priority: 2,
        elapsed: 320,
        external: false,
        pressure: Pressure::Busy,
    };
    s.with_device(|m, _| {
        let decision = m.classify(3, request).unwrap();
        assert!(decision.urgent);
        assert_eq!(decision.limit, 4);
        println!("{decision:?}");
    });
}
