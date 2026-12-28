//! Open the channel, switch the debug clock and send a message.
use clock::{Demand, Provider};
use qcom_aoss::DebugClock;
use qcom_aoss_model::{Model, ModelConfig, controller};
use rpmh::aoss::Aoss;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut c = controller(s.mmio(), &s).unwrap();
    s.run_within(hw::time::s(5), async {
        c.start(&s).await.unwrap();
        let mut debug = DebugClock::new();
        debug.request(&mut c, &s, (), Demand::Gate).await.unwrap();
        c.send(&s, b"{class: ddr, action: freqsync}").await.unwrap();
        debug.request(&mut c, &s, (), Demand::Off).await.unwrap();
    })
    .unwrap();
    s.with_device(|d, _| {
        for m in &d.messages {
            println!("{m}");
        }
        assert_eq!(d.messages.len(), 3);
    });
}
