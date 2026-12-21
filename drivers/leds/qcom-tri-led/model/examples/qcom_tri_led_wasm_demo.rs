//! LED current gates driven by a simulated PWM bank.
use pwm::Signal;
use qcom_lpg_model::{CONFIG as BANK, WAVE, bus, sample};
use qcom_tri_led::{Controller, Mode};
use qcom_tri_led_model::{CONFIG, LED, Model, attach};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    attach(&mut b, false);
    let mut bank = qcom_lpg::Controller::new(BANK).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    let Signal::Modulated { pattern, .. } = WAVE else {
        unreachable!()
    };
    s.run(bank.start(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.apply(
        &mut b,
        &mut bank,
        &s,
        [
            Some(Mode::Breath(pattern)),
            Some(Mode::Brightness(64)),
            None,
        ],
    ))
    .unwrap();
    assert_eq!(b.target::<Model>(LED).unwrap().enabled(), 3);
    for step in 0..8 {
        println!(
            "{} ms, PWM counts {:?}",
            step * 60,
            [1, 0].map(|i| sample(&mut b, BANK, i, step * 60).unwrap().1)
        );
    }
    s.run(c.stop(&mut b, &mut bank, &s)).unwrap();
    s.run(bank.stop(&mut b, &s)).unwrap();
}
