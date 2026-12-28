//! Give the GPU memory bandwidth and take it away again.
use cmd_db::Db;
use interconnect::{Bandwidth, Path};
use qcom_icc_rpmh::{Direct, Noc, Scope, Voter, id, qos};
use qcom_icc_rpmh_model::{Window, database};
use rpmh::{Set, bcm::Vote};
use sim::{DMA_BASE, Sim};
fn main() {
    let table = database(&[], None);
    let db = Db::new(table.as_slice()).unwrap();
    let s = Sim::new(Window::new(0x15_3080, true), DMA_BASE);
    let mut rsc = rpmh_model::Model::default();
    let mut icc = Direct::<4>::new(Voter::Apps);
    icc.bind(0, id::MASTER_GFX3D, id::SLAVE_EBI1, Scope::ACTIVE)
        .unwrap();
    s.run_within(hw::time::ms(10), async {
        icc.start(&mut rsc, &s, &db).await.unwrap();
        icc.hold(&mut rsc, &s, Some(Noc::Gem)).await.unwrap();
        println!("{} QoS ports", qos::apply(&s.mmio(), Noc::Gem).unwrap());
        icc.hold(&mut rsc, &s, None).await.unwrap();
        icc.sync(&mut rsc, &s).await.unwrap();
        for bw in [Bandwidth::kbps(8_000_000, 12_000_000), Bandwidth::ZERO] {
            icc.port(0).request(&mut rsc, &s, bw).await.unwrap();
            let vote = |set| icc.sent("MC0", set).map(Vote::decode);
            println!("MC0 {:?}, asleep {:?}", vote(Set::Active), vote(Set::Sleep));
        }
    })
    .unwrap();
}
