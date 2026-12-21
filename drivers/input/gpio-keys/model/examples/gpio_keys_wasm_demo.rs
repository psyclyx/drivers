//! Detect one physical tap across bouncing GPIO transitions.
use gpio_keys::Controller;
use gpio_keys_model::{Model, ModelConfig};
use hw::time::ms;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        active_low: [true],
        delay: ms(1),
    });
    let mut keys = Controller::new(pins.buttons([28])).unwrap();
    assert_eq!(s.run(keys.start(&mut pins, &mut (), &s)).unwrap(), [None]);
    for down in [true, false, true] {
        assert!(pins.press(0, down, keys.route(0).unwrap()));
        keys.on_irq(0, s.now()).unwrap();
        s.advance(ms(1));
    }
    s.advance_to(keys.deadline().unwrap());
    let key = s.run(keys.service(&mut pins, &mut (), &s)).unwrap()[0].unwrap();
    assert_eq!(key.value, 1);
    assert_eq!(keys.stop(&s)[0].unwrap().value, 0);
    println!("key {} pressed and released", key.code);
}
