//! Program limits and observe charger state in the model.
use qcom_smb5::{Controller, Input, Phase, Standard};
use qcom_smb5_model::{CONFIG, PROFILE, wired};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let (mut b, output) = wired();
    let mut c = Controller::new(CONFIG);
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.configure(&mut b, &s, PROFILE)).unwrap();
    s.run(c.usb(&mut b, &s, Input::Standard(Standard::Usb2High)))
        .unwrap();
    s.run(c.enable(&mut b, &s, true)).unwrap();
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert_eq!(status.phase, Phase::Fast);
    println!(
        "Charger {:?}, USB limit {} mA",
        status.phase, status.actual_ma
    );
    assert!(output.signals().charging);
    assert!(s.run(c.gate(&mut b, &s)).unwrap().inhibited());
    let now = s.now();
    let until = c.high_duty_irq(now).unwrap();
    assert!(s.run(c.feedback(&mut b, &s)).unwrap().limited);
    s.advance_to(until);
    assert!(!s.run(c.feedback(&mut b, &s)).unwrap().limited);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert!(!output.signals().charging);
}
