//! Clock levels and bandwidth for a camera front end.
use hw::NopHal;
use qcom_crm::Controller;
use qcom_crm_model::{Model, ModelConfig};
use rpmh::{
    bcm,
    crm::{Client, Crm, Resource, Vote},
};
use sim::{DMA_BASE, Sim};
fn main() {
    let cfg = ModelConfig::CAMERA;
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(s.mmio(), cfg.platform);
    c.start(&NopHal::new()).unwrap();
    println!("version {:?}, {:?}", c.version(), c.parameters());
    let bw = bcm::Vote { x: 100, y: 200 }.arbitrated();
    s.run_within(hw::time::ms(50), async {
        for (resource, data) in [(Resource::Level, 5), (Resource::Bandwidth, bw)] {
            let vote = Vote {
                client: Client::Hardware(1),
                resource,
                index: 0,
                state: 1,
                data,
            };
            c.vote(&s, vote).await.unwrap();
        }
        c.apply(&s, 1).await.unwrap();
    })
    .unwrap();
    s.with_device(|d, _| {
        println!(
            "level {:?}, bandwidth {:#x?}",
            d.held(1, 0, 0, 1),
            d.held(1, 1, 0, 1)
        );
    });
}
