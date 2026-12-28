//! Start both radios of a synthetic board, recover a link and stop.
use hw::time::ms;
use qcom_wcn_power::{Controller, PmuPin, Side, canoe};
use qcom_wcn_power_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Model::new(ModelConfig::new(&canoe::WLAN, &canoe::BLUETOOTH));
    let mut c = Controller::new(canoe::CONFIG).unwrap();
    s.run_within(ms(5000), async {
        c.configure(&mut b, &s).await?;
        c.wlan_on(&mut b, &s).await?;
        c.retrain(&mut b, &s).await?;
        c.bluetooth_on(&mut b, &s).await?;
        let pin = PmuPin {
            name: "VDDD_WLCX_0P9",
            wake: Some(870),
            sleep: Some(600),
        };
        println!("{} AOP requests", c.trim(&mut b, &s, &[pin]).await?);
        c.wlan_ready(&mut b, &s).await?;
        println!(
            "WLAN {:?}, Bluetooth {:?}",
            c.state(Side::Wlan),
            c.state(Side::Bluetooth)
        );
        c.bluetooth_off(&mut b, &s).await?;
        c.wlan_off(&mut b, &s).await
    })
    .unwrap()
    .unwrap();
    assert!(b.dark() && b.violations.is_empty());
}
