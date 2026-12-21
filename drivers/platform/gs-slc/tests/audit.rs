//! Register ordering and surprise removal on every access boundary.
use gs_acpm::{Kind, regs::MBOX};
use gs_acpm_model::{CONFIG, Firmware, bind};
use gs_slc::{Controller, Error, Granule};
use gs_slc_model::Plugin;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn setup() -> Firmware<Plugin> {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(1, Kind::Queue, 8, 8, true);
    fw
}
fn transport(e: gs_acpm::Error) -> Error {
    assert_eq!(e, gs_acpm::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<Firmware<Plugin>>, Result<(), Error>) {
    let s = Sim::new(setup(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut ipc = bind(&m, CONFIG).map_err(transport)?;
            ipc.start(&s).map_err(transport)?;
            let mut b = ipc.channel::<8, _>(1, &s).map_err(transport)?;
            let mut c = Controller::new(Granule::Kib8);
            c.start(&mut b, &s).await?;
            let key = c.allocate(&mut b, &s, gs_slc_model::CONFIG).await?;
            c.enable(&mut b, &s, key).await?;
            let event = c.check(&mut b, &s).await?.unwrap();
            assert_eq!(event.bytes, 262_144);
            c.free(&mut b, &s, key).await?;
            c.stop(&s)?;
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
