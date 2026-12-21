//! Configure the receiver, negotiate EPP power, then stop.
use i2c_model::SimI2c;
use ra9530::Controller;
use ra9530_model::{CONFIG, ModelConfig, RECEIVER, Radio};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = SimI2c::new(Radio::new(ModelConfig::default()).bus());
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(async {
        c.start(&mut b, &s).await.unwrap();
        c.receive(&mut b, &s, RECEIVER).await.unwrap();
        let power = c.negotiate(&mut b, &s, 15_000).await.unwrap();
        assert_eq!(power, 15_000);
        println!("EPP {power} mW");
        c.stop(&mut b, &s).await.unwrap();
    });
}
