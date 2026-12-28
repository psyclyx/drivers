//! Turn a radio buffer on and off and scale the IP accelerator.
use clock::Demand;
use cmd_db::Db;
use hw::NopHal;
use qcom_rpmhcc::{Clock, Controller, Output};
use qcom_rpmhcc_model::{Model, database};
use rpmh::Set;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let table = database(&[]);
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Model::default();
    let mut c = Controller::new();
    c.start(&NopHal::new(), &Db::new(table.as_slice()).unwrap())
        .unwrap();
    s.run_within(hw::time::ms(10), async {
        c.set(&mut b, &s, 7, Demand::Gate).await.unwrap();
        c.set(&mut b, &s, 12, Demand::Rate(100_000_000))
            .await
            .unwrap();
    })
    .unwrap();
    let rate = Output::decode(7).unwrap().rate(76_800_000).unwrap();
    println!("RF buffer 1 at {rate} Hz, {:?}", c.votes(Clock::C1a));
    println!("IPA {:?}", c.votes(Clock::Ipa));
    assert!(b.on(Clock::C1a, Set::Active) && !b.on(Clock::C1a, Set::Sleep));
}
