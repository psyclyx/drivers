//! Two observations of a subsystem that sleeps across the sample point.
use qcom_sleep_stats::{Binding, Config, Controller, Record, Slot, Source};
use qcom_sleep_stats_model::Model;
use rpmh_stats::item;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mem = s.alloc(64, 64);
    let mut producer = Model::new(DMA_BASE, 300);
    let source = Source {
        partition: Some(4),
        item: item::COMPUTE,
    };
    let mut slots = [Slot::new(Binding {
        source,
        offset: 0,
        len: 32,
    })];
    let mut c = Controller::new(&mut slots, Config::new(1000)).unwrap();
    producer.write(
        &s,
        0,
        Record {
            version: 1,
            count: 5,
            last_entered: 200,
            last_exited: 120,
            accumulated: 90,
        },
    );
    c.start(&s, &mem).unwrap();
    for tick in [300, 350] {
        producer.tick = tick;
        s.run(c.collect(&s, &mem, || producer.read(&s))).unwrap();
        let sample = c.sample(source).unwrap();
        println!("asleep {:?}, {:?}", sample.total, sample.change);
    }
    c.stop(&s);
}
