//! Control one pair of clocks in both power sets.
use clock::Demand;
use qcom_rpmcc::{Clock, Config, Controller};
use qcom_rpmcc_model::Model;
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut c = Controller::new(Config::LINUX);
    let mut b = Model::default();
    s.run(async {
        c.start(&mut b, &s).await.unwrap();
        c.set(&mut b, &s, Clock::Snoc.id(), Demand::Rate(150_000_000))
            .await
            .unwrap();
        c.sync(&mut b, &s).await.unwrap();
        assert_eq!(c.votes(Clock::Snoc).active, 150_000);
        println!("SNOC {:?} kHz", c.votes(Clock::Snoc));
        c.stop(&mut b, &s).await.unwrap();
    });
}
