//! Register ordering and surprise removal on every access boundary.
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_hwkm::Error;
use qcom_hwkm::{Config, Controller, Master, Profile, Wrapped};
use qcom_hwkm_model::{ICE_BASE, Model, ModelConfig, SLAVE_BASE};
use sim::{DMA_BASE, Sim};
fn profile() -> Profile {
    let host = Sim::new(
        qcom_ice_model::IceModel::new(qcom_ice_model::ModelConfig::default()),
        DMA_BASE,
    );
    Profile::discover(&host.mmio().window(qcom_ice_model::HOST)).unwrap()
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let p = profile();
            let mut master = Master::new(m.window(0));
            let mut c = Controller::new(m.window(SLAVE_BASE), m.window(ICE_BASE), p, Config::HOLI);
            c.start(&mut master, &s).await?;
            let key = Wrapped::parse(&[0; 68])?;
            let binding = p.binding(0, 4096).unwrap();
            c.program(&s, binding, &key).await?;
            let mut software = [0; 32];
            c.derive_secret(&s, &key, &mut software).await?;
            c.stop(&s).await?;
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
    assert_eq!(audit::fences(&trace, qcom_hwkm_model::map()).count(), 0);
    assert_eq!(audit::sync(&trace, qcom_hwkm_model::map()).count(), 0);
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
