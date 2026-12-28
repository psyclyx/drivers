//! Vote for a rail, then let the system sleep and wake.
use qcom_rpmh_rsc::Controller;
use qcom_rpmh_rsc_model::{Model, ModelConfig};
use rpmh::{Command, Rpmh, Set};
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::new(ModelConfig::APPS), DMA_BASE);
    let mut c = Controller::<_, 8, 8>::new(h.mmio(), ModelConfig::APPS.platform).unwrap();
    let found = c.start(&h).unwrap();
    println!("{} TCSes of {} commands", found.tcs, found.commands);
    h.run(async {
        c.write(&h, Set::Sleep, &[Command::new(0x3_0000, 0)])
            .await?;
        c.write(&h, Set::Active, &[Command::new(0x3_0000, 5)])
            .await?;
        c.flush(&h, None).await
    })
    .unwrap();
    println!("vote took {:?}", h.now());
    h.with_device(|d, _| {
        assert_eq!(d.resources[&0x3_0000], 5);
        d.sleep();
        println!("asleep at level {}", d.resources[&0x3_0000]);
        d.wake();
        println!("awake at level {}", d.resources[&0x3_0000]);
        assert_eq!(d.violations, [""; 0]);
    });
}
