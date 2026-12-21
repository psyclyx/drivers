//! Read identity and page an address using the direct adapter.
use soundwire::{Address, Client, Id, Number};
use soundwire_model::{Memory, Model, ModelConfig, Peripheral};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let n = Number::new(2).unwrap();
    let mut model = Model::new(ModelConfig::default());
    let mut d = Peripheral::new(
        n,
        Id::from_raw(0x2211_3344_5510).unwrap(),
        Memory::default(),
    );
    d.paging = true;
    model.attach(d);
    let client = Client(n);
    let id = s.run(client.identify(&mut model, &s)).unwrap();
    let a = Address::new(0x14005, true).unwrap();
    s.run(client.transfer(&mut model, &s, a, Some(25))).unwrap();
    let read = s.run(client.transfer(&mut model, &s, a, None)).unwrap();
    assert_eq!(read, 25);
    println!(
        "SoundWire manufacturer {:#x}, part {:#x}, register {:#x} = {read}",
        id.manufacturer,
        id.part,
        a.full()
    );
}
