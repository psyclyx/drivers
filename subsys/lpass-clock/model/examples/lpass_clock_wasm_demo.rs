//! A pin controller and audio macro share an LPASS hardware vote.
use lpass_clock::{Clocks, Manager, Mask};
use lpass_clock_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut manager = Manager::<2>::new();
    let mut provider = Model::new(ModelConfig::default());
    for (slot, mask) in [
        (0, Mask::AUDIO),
        (1, Mask::AUDIO | Mask::VA | Mask::VA_NPL),
        (1, Mask::NONE),
        (0, Mask::NONE),
    ] {
        let mut client = manager.port(&mut provider, slot).unwrap();
        s.run(client.request(&s, mask)).unwrap();
        assert_eq!(provider.active, manager.physical());
    }
    assert_eq!(provider.requests.len(), 6);
    println!("LPASS votes {:?}", provider.requests);
}
