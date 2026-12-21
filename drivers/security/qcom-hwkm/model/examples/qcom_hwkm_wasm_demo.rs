//! Exercise host capability discovery and both storage derivations
//! with a synthetic blob.
use hw::Mmio;
use qcom_hwkm::{Config, Profile, Wrapped};
use qcom_hwkm_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn profile() -> Profile {
    let host = Sim::new(
        qcom_ice_model::IceModel::new(qcom_ice_model::ModelConfig::default()),
        DMA_BASE,
    );
    Profile::discover(&host.mmio().window(qcom_ice_model::HOST)).unwrap()
}
fn main() -> qcom_hwkm::Result<()> {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    s.run(async {
        let p = profile();
        let (mut master, mut c) = qcom_hwkm_model::attach(&s, p, Config::HOLI);
        c.start(&mut master, &s).await?;
        let key = Wrapped::parse(&[0; 68])?;
        let binding = p.binding(0, 4096).unwrap();
        c.program(&s, binding, &key).await?;
        let mut software = [0; 32];
        c.derive_secret(&s, &key, &mut software).await?;
        c.stop(&s).await?;
        s.with_device(|d, _| {
            assert_eq!(d.config().software, software);
            assert_eq!(d.violations(), 0);
            assert_eq!(d.permissions(), [0; 5]);
            assert!(!d.valid(10));
            println!(
                "HWKM checked {} commands for {} host slots",
                d.commands().len(),
                c.slots()
            );
        });
        Ok(())
    })
}
