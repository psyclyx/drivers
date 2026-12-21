//! Submit a synthetic bandwidth request over the firmware protocol.
use qcom_rpm::Controller;
use qcom_rpm_model::{CONFIG, Firmware};
use rpm::{Resource, Set, Vote};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut bytes = [0; 128];
    let mut c = Controller::<1>::new(CONFIG, &mut bytes, &mut []).unwrap();
    let mut fw = Firmware::default();
    c.start(&s).unwrap();
    s.run(c.write(
        &mut fw,
        &s,
        Set::Active,
        Resource::new(*b"mas\0", 3),
        &[Vote::wide(0x7762, 120_000_000)],
    ))
    .unwrap();
    c.stop(&s).unwrap();
    println!("{} acknowledged vote", fw.votes.sent.len());
}
