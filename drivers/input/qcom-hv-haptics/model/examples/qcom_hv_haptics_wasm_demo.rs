//! Buzz, then play a waveform longer than the FIFO.
use qcom_hv_haptics::{Controller, Event, Rate, Timeouts};
use qcom_hv_haptics_model::{CONFIG, PAGES, bus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let (mut b, block) = bus();
    let mut c = Controller::new(PAGES, CONFIG, Timeouts::LINUX).unwrap();
    println!("{:?}", s.run(c.start(&mut b, &s)).unwrap());
    s.run(c.vibrate(&mut b, &s, 255)).unwrap();
    s.run(c.halt(&mut b, &s)).unwrap();
    let wave: Vec<i8> = (0..20_000).map(|i| (i % 100) as i8).collect();
    s.run(c.play(&mut b, &s, 3600, Rate::Khz24, &wave)).unwrap();
    let mut interrupts = 0;
    loop {
        block.borrow_mut().consume(4000);
        interrupts += 1;
        if s.run(c.interrupt(&mut b, &s, &wave)).unwrap() == Event::Done {
            break;
        }
    }
    let same = block.borrow().played == wave;
    println!("{interrupts} interrupts, complete {same}");
}
