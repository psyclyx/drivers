//! Display traffic crossing the multimedia, system and memory fabrics.
use qcom_icc::{
    Bandwidth, Config, Controller, Fabric, Path, Request,
    holi::{MASTER_MDP_PORT0, SLAVE_EBI},
};
use qcom_icc_model::{Clocks, Model, Service};
use rpm::Set;
use sim::{DMA_BASE, Sim};
fn main() {
    let mem = Sim::new(Model::default(), DMA_BASE);
    let sys = Sim::new(Model::default(), DMA_BASE);
    let mut icc = Controller::<_, _, 1>::new(mem.mmio(), sys.mmio(), Config::HOLI).unwrap();
    let mut fw = Service::default();
    let mut clocks = Clocks::default();
    let request = Request {
        path: Path::new(MASTER_MDP_PORT0, SLAVE_EBI).unwrap(),
        bandwidth: Bandwidth::kbps(300_000, 600_000),
        active_only: true,
    };
    mem.run(icc.start(&mut fw, &mut clocks, &mem)).unwrap();
    mem.run(icc.set(&mut fw, &mut clocks, &mem, 0, Some(request)))
        .unwrap();
    for f in Fabric::ALL {
        println!("{f:?} {} Hz", icc.sent().rate(f, Set::Active));
    }
    mem.run(icc.stop(&mut fw, &mut clocks, &mem)).unwrap();
}
