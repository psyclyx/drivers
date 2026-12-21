//! Drive a secure-service client through the real register framing,
//! discovery, DMA argument area and continuation path under simulation.
use crate::{CONDUIT, Conduit, Model};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_scm::{Config, Controller, wire::EXT_BYTES};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
/// Executor with a simulated SCM endpoint.
pub type Host = Sim<Model>;
/// Production controller over a fault-injecting monitor.
pub type Firmware<'a> = Controller<Conduit<'a, Faulty<SimMmio<Model>, &'a Removal>>, SimDma<Model>>;
/// Preserve the error class across driver vocabularies.
pub fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
/// Discover the firmware, run a service client, then stop the conduit.
/// Install a service responder through [`Model::respond_with`].
pub async fn exercise<'a>(
    s: &'a Host,
    plan: &'a Removal,
    run: impl AsyncFnOnce(&mut Firmware<'a>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut c = Controller::new(
        Conduit::new(s, Faulty::new(s.mmio(), plan)),
        s.alloc(EXT_BYTES, 64),
        Config::probe(4),
    );
    c.start(s).map_err(kind)?;
    run(&mut c).await?;
    c.stop(s).map_err(kind)
}
/// Run the scenario once for DMA and fence audits, then again for
/// removal at each register access. Return the healthy access count.
pub fn sweep(run: &impl AsyncFn(&Host, &Removal) -> Result<(), Kind>) -> u64 {
    let session = |plan: &Removal| {
        let s = Sim::new(Model::default(), DMA_BASE);
        let r = s
            .run_within(ms(5000), run(&s, plan))
            .expect("SCM service hung");
        (s, r)
    };
    let total = Removal::after(u64::MAX);
    let (s, r) = session(&total);
    r.unwrap();
    assert!(s.with_device(|m, _| m.valid));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&trace, CONDUIT).count(), 0);
    assert!(total.accesses() > 0);
    for k in 0..=total.accesses() {
        let removal = Removal::after(k);
        match session(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
    total.accesses()
}
